#!/usr/bin/env python3
import csv
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch, Rectangle

ROLES = [
    ("In the arm", ("join", "arm"), "#2a78d6"),
    ("Scouting, carrying a report or watching a survivor", ("scout", "ferry", "watch"), "#eb6834"),
    ("Take-off, transit, landing", ("takeoff", "leave", "home", "hold", "descend", "final"), "#1baf7a"),
    ("Emergency, divert, killed", ("emergency", "divert", "killed", "dead"), "#e34948"),
]
TEXT = "#0b0b0b"
MUTED = "#52514e"
GRID = "#e4e3df"
SURFACE = "#fcfcfb"


def role_of(state):
    for k, (_, states, color) in enumerate(ROLES):
        if state in states:
            return k
    return None


def main():
    run = Path(sys.argv[1])
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else run / "swarm_plot.png"
    gcs = json.loads((run / "gcs" / "deliveries.json").read_text()) if (run / "gcs" / "deliveries.json").exists() else {}
    truth = json.loads((run / "ground_truth.json").read_text()) if (run / "ground_truth.json").exists() else {"rois": []}
    score = json.loads((run / "score.json").read_text()) if (run / "score.json").exists() else {}
    drones = {}
    for folder in sorted(run.glob("drone_*"), key=lambda p: int(p.name.split("_")[1])):
        rows = []
        with open(folder / "flight.csv") as handle:
            for r in csv.DictReader(handle):
                try:
                    rows.append((float(r["sim_s"]), float(r["east_m"]), float(r["north_m"]), float(r["alt_m"]), r["state"], int(r["armed"])))
                except (ValueError, KeyError, TypeError):
                    continue
        drones[int(folder.name.split("_")[1])] = rows

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "text.color": TEXT, "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED, "axes.edgecolor": GRID})
    fig = plt.figure(figsize=(16, 7.6), facecolor=SURFACE)
    ax = fig.add_axes([0.04, 0.09, 0.40, 0.80], facecolor=SURFACE)
    tl = fig.add_axes([0.50, 0.09, 0.48, 0.80], facecolor=SURFACE)

    ext = gcs.get("extent") or [-250, 250, -250, 250]
    ax.add_patch(Rectangle((ext[0], ext[2]), ext[1] - ext[0], ext[3] - ext[2], fill=False, ec=MUTED, lw=1, ls="--"))
    for rows in drones.values():
        seg = []
        last_role = None
        for t, x, y, z, st, armed in rows[::3]:
            role = role_of(st) if (armed and z > 1.0) or st == "killed" else None
            if role != last_role and seg:
                if last_role is not None:
                    xs, ys = zip(*seg)
                    ax.plot(xs, ys, color=ROLES[last_role][2], lw=1.0, alpha=0.75, solid_capstyle="round")
                seg = seg[-1:]
            seg.append((x, y))
            last_role = role
        if seg and last_role is not None and len(seg) > 1:
            xs, ys = zip(*seg)
            ax.plot(xs, ys, color=ROLES[last_role][2], lw=1.0, alpha=0.75)
    g = gcs.get("gcs") or [-365, 0]
    ax.plot([g[0]], [g[1]], marker="s", ms=9, color=TEXT, zorder=5)
    ax.annotate("Ground station", (g[0], g[1]), xytext=(6, -14), textcoords="offset points", color=TEXT)
    delivered = {int(d["marker"]) for d in gcs.get("delivered", [])}
    for roi in truth.get("rois", []):
        m = roi["marker"]["aruco_id"]
        x, y = roi["marker"]["enu"][0], roi["marker"]["enu"][1]
        hit = m in delivered
        ax.plot([x], [y], marker="*", ms=14, mfc=TEXT if hit else SURFACE, mec=TEXT, mew=1.2, zorder=6)
        ax.annotate(f"{m} ({roi.get('appear_s', 0):.0f} s)", (x, y), xytext=(6, 4), textcoords="offset points", fontsize=8, color=MUTED)
    ax.set_aspect("equal")
    ax.set_xlim(min(ext[0], g[0]) - 30, ext[1] + 20)
    ax.set_ylim(ext[2] - 40, ext[3] + 40)
    ax.set_xlabel("east (m)")
    ax.set_ylabel("north (m)")
    ax.grid(color=GRID, lw=0.6)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_title("Where each drone flew (filled star = site reported to the ground station, hollow = missed)", loc="left", fontsize=10, color=TEXT)

    nodes = sorted(drones)
    t_end = 0.0
    for k, n in enumerate(nodes):
        rows = drones[n]
        if not rows:
            continue
        t_end = max(t_end, rows[-1][0])
        start = rows[0][0]
        cur = role_of(rows[0][4]) if rows[0][5] and rows[0][3] > 1.0 else None
        for i in range(1, len(rows) + 1):
            r = rows[i] if i < len(rows) else None
            role = None if r is None else (role_of(r[4]) if (r[5] and r[3] > 1.0) or r[4] == "killed" else None)
            if r is None or role != cur:
                end = rows[i - 1][0] if r is None else r[0]
                if cur is not None and end > start:
                    tl.barh(k, end - start, left=start, height=0.62, color=ROLES[cur][2], lw=0)
                if r is not None:
                    start = r[0]
                    cur = role
    for roi in truth.get("rois", []):
        tl.axvline(roi.get("appear_s", 0), color=GRID, lw=0.8, zorder=0)
    for d in gcs.get("delivered", []):
        tl.plot([d["t"]], [-0.9], marker="v", ms=6, color=TEXT)
    tl.set_yticks(range(len(nodes)))
    tl.set_yticklabels([f"drone {n}" for n in nodes])
    tl.invert_yaxis()
    tl.set_ylim(len(nodes) - 0.4, -1.5)
    tl.set_xlabel("simulation time (s); grey lines = site appears, triangles = report reaches ground station")
    tl.grid(axis="x", color=GRID, lw=0.6)
    for s in tl.spines.values():
        s.set_visible(False)
    tl.set_title("What each drone was doing over time", loc="left", fontsize=10, color=TEXT)
    handles = [Patch(color=c, label=name) for name, _, c in ROLES]
    fig.legend(handles=handles, loc="upper center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 0.995))
    label = score.get("label") or run.name
    p = score.get("params") or {}
    head = f"{label}: R_SAFE {p.get('R_SAFE', '?'):g} m, R_COMM {p.get('R_COMM', '?'):g} m, T_MAX {p.get('T_MAX_BATTERY', '?'):g} min, {len(nodes)} drones" if p else label
    if score:
        ms = score.get("min_separation") or {}
        head += f"  |  reported {score.get('sites_delivered')}/{score.get('sites_total')}, inside 10 s {score.get('reports_within_10s')}, closest pair {ms.get('m')} m, below R_SAFE {score.get('below_r_safe_s')} s"
    fig.text(0.04, 0.935, head, fontsize=11, color=TEXT, weight="bold")
    fig.savefig(out, dpi=110, facecolor=SURFACE)
    print(out)


if __name__ == "__main__":
    main()
