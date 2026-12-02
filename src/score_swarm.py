#!/usr/bin/env python3
import csv
import json
import math
import re
import sys
from pathlib import Path

GRID = 0.5


def median(values):
    values = sorted(v for v in values if v is not None)
    return values[len(values) // 2] if values else None


def read_params(run):
    params = {}
    path = run / "params.yaml"
    if path.exists():
        for line in path.read_text().splitlines():
            if ":" in line and not line.strip().startswith("#"):
                key, _, value = line.partition(":")
                try:
                    params[key.strip()] = float(value.split("#")[0])
                except ValueError:
                    pass
    return params


def load_drone(folder):
    node = int(folder.name.split("_")[1])
    rows = []
    with open(folder / "flight.csv") as handle:
        for r in csv.DictReader(handle):
            try:
                rows.append({"t": float(r["sim_s"]), "wall": float(r["wall_s"]), "x": float(r["east_m"]), "y": float(r["north_m"]), "z": float(r["alt_m"]), "armed": int(r["armed"]), "state": r["state"], "batt": r["battery_left_s"], "conn": r["connected"], "yaw": float(r.get("yaw_deg") or 0.0)})
            except (ValueError, KeyError, TypeError):
                continue
    reports = []
    path = folder / "reports.jsonl"
    if path.exists():
        reports = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    summary = json.loads((folder / "summary.json").read_text()) if (folder / "summary.json").exists() else {}
    events = (folder / "events.log").read_text().splitlines() if (folder / "events.log").exists() else []
    return {"node": node, "rows": rows, "reports": reports, "summary": summary, "events": events}


def flights(rows):
    out = []
    start = None
    last = None
    for r in rows:
        up = r["armed"] == 1 and r["z"] > 1.0
        if up and start is None:
            start = r["t"]
        if up:
            last = r["t"]
        if not up and start is not None and last is not None and r["t"] - last > 5.0:
            out.append((start, last))
            start = None
    if start is not None and last is not None:
        out.append((start, last))
    return out


def in_view(r, x, y, hfov=2.0):
    if r["z"] <= 5.0:
        return False
    width = 2.0 * r["z"] * math.tan(hfov / 2.0)
    along = width * 0.75
    yaw = math.radians(r["yaw"])
    dn, de = y - r["y"], x - r["x"]
    fwd = dn * math.cos(yaw) + de * math.sin(yaw)
    side = -dn * math.sin(yaw) + de * math.cos(yaw)
    return abs(fwd) <= along / 2.0 and abs(side) <= width / 2.0


def survivor_holds(run, drones, truth):
    where = {}
    for roi in truth.get("rois", []):
        if roi.get("type") == "survivor":
            m = roi["marker"]
            where[m["aruco_id"]] = (m["enu"][0], m["enu"][1])
    rows_of = {d["node"]: d["rows"] for d in drones}
    holds = []
    gcs_log = run / "gcs" / "events.log"
    lines = gcs_log.read_text().splitlines() if gcs_log.exists() else []
    open_hold = {}
    for line in lines:
        parts = line.split(None, 2)
        if len(parts) < 3:
            continue
        t = float(parts[0])
        hit = re.search(r"arm paused: drone (\d+) stays over survivor marker (\d+)", parts[2])
        if hit:
            open_hold[int(hit.group(2))] = {"kind": "arm pause", "drone": int(hit.group(1)), "marker": int(hit.group(2)), "start": t}
        hit = re.search(r"drone (\d+) takes over the hold over survivor marker (\d+) from drone (\d+)", parts[2])
        if hit and int(hit.group(2)) in open_hold:
            h = open_hold.pop(int(hit.group(2)))
            h.update(end=t, why=f"handed to drone {hit.group(1)}")
            holds.append(h)
            open_hold[int(hit.group(2))] = {"kind": "arm pause", "drone": int(hit.group(1)), "marker": int(hit.group(2)), "start": t}
        hit = re.search(r"arm resumes the sweep after .* survivor marker (\d+) \((.*)\)", parts[2])
        if hit and int(hit.group(1)) in open_hold:
            h = open_hold.pop(int(hit.group(1)))
            h.update(end=t, why=hit.group(2))
            holds.append(h)
    for h in open_hold.values():
        h.update(end=None, why="still holding at the end of the log")
        holds.append(h)
    for d in drones:
        start = None
        for line in d["events"]:
            parts = line.split(None, 2)
            if len(parts) < 3:
                continue
            t = float(parts[0])
            hit = re.search(r"on station over survivor marker (\d+)", parts[2])
            if hit:
                start = {"kind": "scout watch", "drone": d["node"], "marker": int(hit.group(1)), "start": t}
            hit = re.search(r"left survivor marker (\d+) after .*\((.*)\)", parts[2])
            if hit and start is not None:
                start.update(end=t, why=hit.group(2))
                holds.append(start)
                start = None
        if start is not None:
            start.update(end=None, why="still holding at the end of the log")
            holds.append(start)
    for h in holds:
        site = where.get(h["marker"])
        rows = [r for r in rows_of.get(h["drone"], []) if r["t"] >= h["start"] and (h["end"] is None or r["t"] <= h["end"])]
        h["held_s"] = round(((h["end"] if h["end"] is not None else (rows[-1]["t"] if rows else h["start"])) - h["start"]), 1)
        if site and rows:
            h["max_dist_m"] = round(max(math.hypot(r["x"] - site[0], r["y"] - site[1]) for r in rows), 1)
            h["in_view_pct"] = round(100.0 * sum(1 for r in rows if in_view(r, *site)) / len(rows), 1)
    return sorted(holds, key=lambda h: h["start"])


def main():
    run = Path(sys.argv[1])
    params = read_params(run)
    r_safe = params.get("R_SAFE", 20.0)
    t_max_s = params.get("T_MAX_BATTERY", 20.0) * 60.0
    truth = json.loads((run / "ground_truth.json").read_text()) if (run / "ground_truth.json").exists() else {"rois": []}
    gcs = json.loads((run / "gcs" / "deliveries.json").read_text()) if (run / "gcs" / "deliveries.json").exists() else {}
    fleet = json.loads((run / "fleet.json").read_text()) if (run / "fleet.json").exists() else {}
    drones = [load_drone(d) for d in sorted(run.glob("drone_*"), key=lambda p: int(p.name.split("_")[1]))]
    pads = gcs.get("pads") or []

    grid = {}
    for d in drones:
        g = {}
        for r in d["rows"]:
            g[int(round(r["t"] / GRID))] = r
        grid[d["node"]] = g

    min_sep = {"m": None, "pair": None, "t": None, "states": None}
    below = 0.0
    episodes = []
    open_eps = {}
    keys = sorted(set().union(*[set(g) for g in grid.values()])) if grid else []
    nodes = [d["node"] for d in drones]
    for k in keys:
        air = []
        for n in nodes:
            r = grid[n].get(k)
            if r and r["armed"] == 1 and r["z"] > 1.0 and r["state"] != "killed":
                air.append((n, r))
        close = False
        for a in range(len(air)):
            for b in range(a + 1, len(air)):
                (na, p), (nb, q) = air[a], air[b]
                d3 = math.dist((p["x"], p["y"], p["z"]), (q["x"], q["y"], q["z"]))
                if min_sep["m"] is None or d3 < min_sep["m"]:
                    min_sep = {"m": d3, "pair": [na, nb], "t": round(p["t"], 1), "states": [p["state"], q["state"]]}
                if d3 < r_safe:
                    close = True
                    key = (na, nb)
                    ep = open_eps.get(key)
                    if ep is None or k * GRID - ep["t_last"] > 1.0:
                        ep = {"t": round(k * GRID, 1), "pair": [na, nb], "min": d3, "states": [p["state"], q["state"]], "pos": [[round(p["x"]), round(p["y"]), round(p["z"])], [round(q["x"]), round(q["y"]), round(q["z"])]], "t_last": k * GRID}
                        open_eps[key] = ep
                        episodes.append(ep)
                    ep["t_last"] = k * GRID
                    if d3 < ep["min"]:
                        ep["min"] = d3
                        ep["at_min"] = {"t": round(k * GRID, 1), "states": [p["state"], q["state"]], "pos": [[round(p["x"]), round(p["y"]), round(p["z"])], [round(q["x"]), round(q["y"]), round(q["z"])]]}
        if close:
            below += GRID
    close_calls = [{**{k: v for k, v in e.items() if k != "t_last"}, "min": round(e["min"], 1), "dur_s": round(e["t_last"] - e["t"] + GRID, 1)} for e in episodes]

    per = []
    takeoffs = []
    landings = []
    over = []
    rtfs = []
    for d in drones:
        f = flights(d["rows"])
        for s, e in f:
            takeoffs.append(s)
            landings.append(e)
            if e - s > t_max_s:
                over.append(d["node"])
        rows = d["rows"]
        if len(rows) > 20 and rows[-1]["wall"] > rows[0]["wall"]:
            rtfs.append((rows[-1]["t"] - rows[0]["t"]) / (rows[-1]["wall"] - rows[0]["wall"]))
        last = rows[-1] if rows else None
        pad = pads[d["node"] - 1] if len(pads) >= d["node"] else d["summary"].get("pad")
        states = []
        for r in rows:
            if not states or states[-1][1] != r["state"]:
                states.append((round(r["t"]), r["state"]))
        panel_kill = None
        for line in d["events"]:
            parts = line.split(None, 2)
            if len(parts) == 3 and "kill order received" in parts[2]:
                panel_kill = float(parts[0])
                break
        per.append({
            "node": d["node"],
            "panel_kill_s": panel_kill,
            "flights": [[round(s), round(e), round(e - s)] for s, e in f],
            "longest_flight_s": round(max((e - s for s, e in f), default=0.0)),
            "final_state": d["summary"].get("final_state", last["state"] if last else None),
            "final_armed": None if last is None else bool(last["armed"]),
            "final_alt_m": None if last is None else round(last["z"], 1),
            "final_distance_from_pad_m": None if last is None or not pad else round(math.hypot(last["x"] - pad[0], last["y"] - pad[1]), 1),
            "hard_stops": d["summary"].get("hard_stops"),
            "exit_code": d["summary"].get("exit_code"),
            "fault": d["summary"].get("fault") or (f"killed from the panel at {panel_kill:.1f} s" if panel_kill is not None else None),
            "camera_frames": d["summary"].get("camera_frames"),
            "detected": d["summary"].get("detected"),
            "rx_ok": d["summary"].get("rx_ok"),
            "rx_bad": d["summary"].get("rx_bad"),
            "max_x": round(max((r["x"] for r in rows), default=0.0)),
            "states": states,
        })

    seen = {}
    for d in drones:
        for rep in d["reports"]:
            m = rep["marker"]
            if m not in seen or rep["t"] < seen[m]["t"]:
                seen[m] = {"t": rep["t"], "t_first": rep.get("t_first"), "by": d["node"], "x": rep["x"], "y": rep["y"]}
    delivered = {int(r["marker"]): r for r in gcs.get("delivered", [])}
    images = {int(k): v for k, v in (gcs.get("images") or {}).items()}
    last_landing = max(landings) if landings else 0.0
    sites = []
    for roi in truth.get("rois", []):
        m = roi["marker"]["aruco_id"]
        px, py = roi["marker"]["enu"][0], roi["marker"]["enu"][1]
        appear = roi.get("appear_s", 0.0)
        row = {"marker": m, "type": roi.get("type"), "x": round(px), "y": round(py), "appear_s": round(appear, 1), "appeared_while_flying": appear < last_landing}
        if m in seen:
            s = seen[m]
            row.update(seen_s=round(s["t"], 1), seen_by=s["by"], wait_s=round(s["t"] - appear, 1), position_error_m=round(math.hypot(s["x"] - px, s["y"] - py), 2))
        if m in delivered:
            r = delivered[m]
            row.update(delivered_s=r["t"], report_latency_s=r["latency_s"], via=r.get("via"), gcs_error_m=round(math.hypot(r["x"] - px, r["y"] - py), 2))
        if m in images:
            row.update(image_latency_s=images[m].get("latency_s"))
        sites.append(row)
    truth_ids = {roi["marker"]["aruco_id"] for roi in truth.get("rois", [])}

    conn = {"samples": 0, "arm_whole": 0, "arm_frac": 0.0, "mission_frac": 0.0}
    radio_log = run / "radio" / "radio_log.jsonl"
    radio_last = {}
    if radio_log.exists():
        started = False
        for line in radio_log.read_text().splitlines():
            try:
                row = json.loads(line)
            except ValueError:
                continue
            radio_last = row
            k = int(round(row["t"] / GRID))
            states = {}
            for n in nodes:
                r = grid[n].get(k) or grid[n].get(k - 1) or grid[n].get(k + 1)
                if r:
                    states[n] = r
            arm = [n for n, r in states.items() if r["state"] == "arm"]
            mission = [n for n, r in states.items() if r["state"] in ("arm", "ferry") or (r["state"] == "scout" and r["z"] > 5.0)]
            if arm:
                started = True
            if not started or row["t"] > (gcs.get("t") or 1e9):
                continue
            if not arm and not mission:
                continue
            linked = set(row.get("connected", []))
            conn["samples"] += 1
            if arm:
                frac = sum(1 for n in arm if n in linked) / len(arm)
                conn["arm_frac"] += frac
                conn["arm_whole"] += frac >= 1.0
            if mission:
                conn["mission_frac"] += sum(1 for n in mission if n in linked) / len(mission)
    samples = max(1, conn["samples"])

    in10 = [s for s in sites if s.get("report_latency_s") is not None and s["report_latency_s"] <= 10.0]
    img10 = [s for s in sites if s.get("image_latency_s") is not None and s["image_latency_s"] <= 10.0]
    result = {
        "run": run.name,
        "label": fleet.get("label"),
        "params": params,
        "plan": gcs.get("plan"),
        "vehicles": len(drones),
        "env": fleet.get("env"),
        "role_faults_fired": fleet.get("role_faults_fired"),
        "panel_kills": [{"node": p["node"], "t": p["panel_kill_s"]} for p in per if p["panel_kill_s"] is not None],
        "stopped_by_wall_cap": (run / "mission.log").exists() and "wall limit reached" in (run / "mission.log").read_text(),
        "wall_time_min": fleet.get("wall_time_min"),
        "real_time_factor": round(median(rtfs), 3) if rtfs else None,
        "first_takeoff_s": round(min(takeoffs)) if takeoffs else None,
        "last_landing_s": round(last_landing),
        "mission_end_s": gcs.get("t"),
        "launches": gcs.get("launches"),
        "landings": gcs.get("landings"),
        "dead_seen_by_gcs": gcs.get("dead"),
        "sites_total": len(sites),
        "sites_appeared_while_flying": sum(1 for s in sites if s["appeared_while_flying"]),
        "sites_found": len(seen.keys() & truth_ids),
        "sites_delivered": sum(1 for s in sites if "delivered_s" in s),
        "reports_within_10s": len(in10),
        "images_delivered": sum(1 for s in sites if "image_latency_s" in s),
        "images_within_10s": len(img10),
        "false_reports": sorted(m for m in seen if m not in truth_ids),
        "wait_median_s": median([s.get("wait_s") for s in sites]),
        "latency_median_s": median([s.get("report_latency_s") for s in sites]),
        "latency_max_s": max((s["report_latency_s"] for s in sites if s.get("report_latency_s") is not None), default=None),
        "position_error_mean_m": round(sum(s["gcs_error_m"] for s in sites if "gcs_error_m" in s) / max(1, sum(1 for s in sites if "gcs_error_m" in s)), 2),
        "whole_arm_connected_pct": round(100.0 * conn["arm_whole"] / samples, 1),
        "arm_connected_pct": round(100.0 * conn["arm_frac"] / samples, 1),
        "mission_drones_connected_pct": round(100.0 * conn["mission_frac"] / samples, 1),
        "min_separation": dict(min_sep, m=None if min_sep["m"] is None else round(min_sep["m"], 1)),
        "below_r_safe_s": round(below, 1),
        "close_calls": close_calls,
        "over_battery": sorted(set(over)),
        "longest_flight_s": max((p["longest_flight_s"] for p in per), default=0),
        "hard_stops": sum(p["hard_stops"] or 0 for p in per),
        "still_airborne": [p["node"] for p in per if p["final_armed"] and (p["final_alt_m"] or 0) > 1.0],
        "landed_off_pad": [p["node"] for p in per if p["final_distance_from_pad_m"] is not None and p["final_distance_from_pad_m"] > 3.0 and not str(p["fault"] or "")],
        "agent_exit_codes": fleet.get("agent_exit_codes"),
        "radio_stats": radio_last.get("stats"),
        "survivor_holds": survivor_holds(run, drones, truth),
        "sites": sites,
        "drones": per,
    }
    (run / "score.json").write_text(json.dumps(result, indent=1))
    short = {k: v for k, v in result.items() if k not in ("sites", "drones", "close_calls", "env")}
    short["close_calls"] = len(close_calls)
    print(json.dumps(short, indent=1))


if __name__ == "__main__":
    main()
