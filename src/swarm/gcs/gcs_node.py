import json
import os
import select
import signal
import socket
import struct
import sys
import time
import traceback
from pathlib import Path

from ..common.iolog import Writer
from ..common.runtime import load_runtime
from ..common.states import GCS_ID, STATE_NAMES
from ..common.teamlog import TeamLog, read_path
from .tower import Tower

PORT = int(os.environ.get("SWARM_RADIO_PORT", "47800"))
REPORT_WAIT_FOR_IMAGE_S = 30.0
IMAGE_SETTLE_S = 3.0
UNSEEN_GIVE_UP_S = 90.0
UNCONFIRMED_EXIT = 4
MAX_ERRORS_IN_ROW = 200


def flush_reports(gcs, team, run_dir, written, now, final=False):
    for marker, rep in gcs.delivered.items():
        img = gcs.images.get(marker)
        have = img is not None and bool(img.get("data"))
        if marker in written and (written[marker] or not have):
            continue
        if marker not in written and img is None and not final and now - rep["t"] < REPORT_WAIT_FOR_IMAGE_S:
            continue
        if have and now - img["t"] < IMAGE_SETTLE_S and not final:
            continue
        written[marker] = have
        vehicles = read_path(run_dir, marker, rep["detector"], rep.get("via"))
        image_latency = img.get("latency_s") if have else None
        team.report(rep["t"], marker, f"gcs/images/marker_{marker}.jpg" if have else None, vehicles, rep["x"], rep["y"], rep["t_detect"], rep["latency_s"],
                    round(img["t"], 2) if have else None, image_latency, img.get("capture") if have else None)


def main():
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "images").mkdir(exist_ok=True)
    settings, geometry, manifest = load_runtime()
    gcs = Tower(settings, geometry)
    plan = geometry.summary()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    sock.bind(("127.0.0.1", 0))
    radio = ("127.0.0.1", PORT)
    writer = Writer("gcs-io")
    events_path = out_dir / "events.log"
    writer.replace(out_dir / "plan.json", json.dumps(plan, indent=1))
    now = 0.0
    t0 = None
    last_step = -1.0
    last_pos = 0.0
    last_state = 0.0
    seen_events = 0
    saved = set()
    done_wall = None
    team = TeamLog(writer, out_dir.parent / "team_log", "mission_log.jsonl", rewritable=True)
    reported = {}
    closed = {"done": False}

    def write_reports(final=False):
        flush_reports(gcs, team, out_dir.parent, reported, now, final)

    def close(event, note):
        if closed["done"]:
            return
        closed["done"] = True
        write_reports(True)
        team.mission(now, event, note)
        writer.drain(60.0)

    def on_term(signum, frame):
        close("abort", "the run was stopped before every drone had landed")
        sys.exit(0)

    signal.signal(signal.SIGTERM, on_term)
    writer.stdout(f"gcs up: plan {plan}\n")
    errors = errors_in_row = 0
    while True:
        try:
            wall = time.time()
            if wall - last_pos >= 0.2:
                last_pos = wall
                sock.sendto(b"P" + struct.pack("<Bdfff", GCS_ID, now, settings.gcs[0], settings.gcs[1], 0.0), radio)
            frames = []
            ready, _, _ = select.select([sock], [], [], 0.02)
            if ready:
                for _ in range(500):
                    try:
                        data, _ = sock.recvfrom(65535, socket.MSG_DONTWAIT)
                    except BlockingIOError:
                        break
                    if data[:1] == b"F":
                        frames.append(data[1:])
                    elif data[:1] == b"R" and len(data) >= 5:
                        gcs.on_range_notice(now, struct.unpack("<f", data[1:5])[0])
                    elif data[:1] == b"T":
                        t = struct.unpack("<d", data[1:9])[0]
                        if t > now:
                            now = t
                            if t0 is None:
                                t0 = now
                                writer.stdout(f"gcs clock starts at sim {t0:.1f} s\n")
                                team.mission(t0, "start", json.dumps({"vehicles": geometry.vehicles, "plan": plan}))
            if t0 is None:
                continue
            if now - last_step >= 0.05 or frames:
                last_step = now
                for msg in gcs.step(now, frames):
                    sock.sendto(b"F" + bytes([GCS_ID]) + gcs.encode(msg), radio)
                errors_in_row = 0
            while seen_events < len(gcs.events):
                t, node, text = gcs.events[seen_events]
                seen_events += 1
                line = f"{t:9.2f}  gcs  {text}\n"
                writer.line(events_path, line)
                writer.stdout(line)
            for marker, img in gcs.images.items():
                if marker not in saved and img.get("data"):
                    saved.add(marker)
                    writer.blob(out_dir / "images" / f"marker_{marker}.jpg", bytes(img["data"]))
            write_reports()
            if wall - last_state >= 0.5:
                last_state = wall
                drones = {}
                role_map = gcs.role_map()
                for i, e in gcs.table.items():
                    if i == GCS_ID:
                        continue
                    drones[str(i)] = {"x": round(e["x"], 1), "y": round(e["y"], 1), "z": round(e["z"], 1), "state": STATE_NAMES[e["state"]] if e["state"] < len(STATE_NAMES) else "?", "batt": round(e["batt"]), "age": round(now - e["t_info"], 1), "role": role_map.get(i, "")}
                if gcs.g.summary() != plan:
                    plan = gcs.g.summary()
                    writer.replace(out_dir / "plan.json", json.dumps(plan, indent=1))
                state = {
                    "t": round(now, 1), "t0": round(t0, 1), "mission_t": round(now - t0, 1), "members": gcs.members, "scouts": [], "joiner": gcs.joiner, "leaving": gcs.leaving, "land": gcs.land,
                    "holds": gcs.holds, "u": round(gcs.u, 1), "v": round(gcs.v, 2), "ended": gcs.ended, "dead": sorted(gcs.dead), "faulty": sorted(gcs.faulty), "drones": drones,
                    "delivered": [{k: v for k, v in d.items()} for d in gcs.delivered.values()],
                    "images": {str(m): {k: v for k, v in img.items() if k != "data"} for m, img in gcs.images.items()},
                    "launches": gcs.launches, "landings": gcs.landings, "kills_seen": gcs.kills_seen, "plan": plan, "rep": gcs.rep, "ber_est": gcs.ber_est,
                    "rx_ok": gcs.rx_ok, "rx_bad": gcs.rx_bad, "gcs": list(settings.gcs), "extent": list(settings.extent), "holds_xy": geometry.holds, "pads": list(settings.pads),
                    "events": [f"{t - t0:7.1f}  {text}" for t, _, text in gcs.events[-14:]], "io": writer.stats(),
                }
                writer.replace(out_dir / "state.json", json.dumps(state))
                airborne = [i for i, d in drones.items() if d["state"] not in ("pad", "landed", "dead") and d["age"] < (30.0 if int(i) in gcs.dead else UNSEEN_GIVE_UP_S)]
                silent_members = [i for i in gcs.members if str(i) not in drones or drones[str(i)]["age"] >= UNSEEN_GIVE_UP_S]
                if gcs.ended and not airborne and len(silent_members) == len(gcs.members):
                    if done_wall is None:
                        done_wall = wall
                        writer.stdout("gcs: mission over and nothing airborne\n")
                    elif wall - done_wall > 20.0:
                        writer.replace(out_dir / "deliveries.json", json.dumps(state, indent=1))
                        unknown = sorted(int(i) for i, d in drones.items() if d["state"] not in ("pad", "landed", "dead"))
                        unconfirmed = sorted(set(unknown) - set(gcs.dead))
                        grounded = "every drone on the ground" if not unknown else f"drones {unknown} went silent in the air and are not confirmed on the ground"
                        close("end" if not unconfirmed else "unconfirmed", f"{len(gcs.delivered)} sites reported, {len(gcs.images)} images, {grounded}")
                        writer.drain(120.0)
                        return 0 if not unconfirmed else UNCONFIRMED_EXIT
                else:
                    done_wall = None
                writer.replace(out_dir / "deliveries.json", json.dumps(state, indent=1))
        except Exception:
            errors_in_row += 1
            errors += 1
            last = traceback.format_exc().strip().splitlines()[-1]
            if errors == 1:
                writer.stdout(traceback.format_exc())
            writer.stdout(f"gcs error {errors} ({errors_in_row} in a row) at sim {now:.1f} s, step skipped: {last}\n")
            writer.line(events_path, f"{now:9.2f}  gcs  internal error, step skipped: {last}\n")
            if errors_in_row >= MAX_ERRORS_IN_ROW:
                close("abort", f"ground station stopped after {errors_in_row} errors in a row: {last}")
                return 3
            time.sleep(0.01)


if __name__ == "__main__":
    sys.exit(main())
