import json
import math
import os
import select
import socket
import struct
import sys
import time
import traceback
from pathlib import Path

from ..common.iolog import Writer
from .radio import Radio
from ..common.teamlog import CommsLog

PORT = int(os.environ.get("SWARM_RADIO_PORT", "47800"))
MAX_ERRORS_IN_ROW = 200


def main():
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)
    r_comm = float(os.environ.get("SWARM_R_COMM", "50"))
    bitrate = float(os.environ.get("SWARM_BITRATE", "250000"))
    radio = Radio(r_comm, bitrate, int(os.environ.get("SWARM_SEED", "1")))
    r_gcs = float(os.environ.get("SWARM_R_COMM_GCS", "0") or 0)
    if r_gcs > 0.0 and abs(r_gcs - r_comm) > 0.01:
        radio.r_gcs = r_gcs
    radio.ber = float(os.environ.get("SWARM_BER", "0"))
    schedule = sorted(json.loads(os.environ.get("SWARM_SCHEDULE", "[]")), key=lambda s: s["t"])
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    sock.bind(("127.0.0.1", PORT))
    addr = {}
    now = 0.0
    writer = Writer("radio-io")
    log_path = out_dir / "radio_log.jsonl"
    events_path = out_dir / "radio_events.log"
    next_log = 0.0
    last_tick = 0.0
    t0 = None
    comms = CommsLog(writer, out_dir.parent / "team_log")
    next_flush = 0.0
    next_range_notice = 0.0

    def announce_range(targets):
        notice = b"R" + struct.pack("<f", float(radio.r_comm))
        for a in targets:
            try:
                sock.sendto(notice, a)
            except OSError:
                pass

    def note(text):
        writer.line(events_path, f"{now:9.2f}  {text}\n")
        writer.stdout(f"{now:9.2f}  radio: {text}\n")

    note(f"radio up on port {PORT}: R_COMM {r_comm} m" + (f" between drones, {radio.r_gcs} m to the ground station" if radio.r_gcs else "") + f", BER {radio.ber}, {bitrate:.0f} bit/s")
    errors = errors_in_row = 0
    while True:
        try:
            ready, _, _ = select.select([sock], [], [], 0.005)
            if ready:
                for _ in range(400):
                    try:
                        data, src = sock.recvfrom(65535, socket.MSG_DONTWAIT)
                    except BlockingIOError:
                        break
                    kind = data[:1]
                    if kind == b"P":
                        node, sim_t, x, y, z = struct.unpack("<Bdfff", data[1:22])
                        if addr.get(node) != src:
                            announce_range([src])
                        addr[node] = src
                        radio.set_pos(node, x, y, z)
                        if sim_t > now:
                            now = sim_t
                            if t0 is None:
                                t0 = now
                    elif kind == b"F":
                        node = data[1]
                        radio.send(now, node, data[2:])
                    elif kind == b"C":
                        try:
                            cmd = json.loads(data[1:].decode())
                        except Exception:
                            continue
                        if "ber" in cmd:
                            radio.ber = max(0.0, min(1.0, float(cmd["ber"])))
                            note(f"BER set to {radio.ber}")
                        if "r_comm" in cmd:
                            radio.r_comm = float(cmd["r_comm"])
                            note(f"R_COMM set to {radio.r_comm}")
                            announce_range(addr.values())
                        if "kill" in cmd:
                            node = int(cmd["kill"])
                            radio.off.add(node)
                            if node in addr:
                                sock.sendto(b"K", addr[node])
                            note(f"kill sent to drone {node}")
                        if "mute" in cmd:
                            radio.off.add(int(cmd["mute"]))
                            note(f"drone {cmd['mute']} radio switched off")
                        if "unmute" in cmd:
                            radio.off.discard(int(cmd["unmute"]))
                            note(f"drone {cmd['unmute']} radio switched on")
                        if "dead" in cmd:
                            radio.off.add(int(cmd["dead"]))
                        if cmd.get("stop"):
                            note("stop requested")
                            comms.flush(now, True)
                            writer.drain(60.0)
                            return 0
            while schedule and t0 is not None and schedule[0]["t"] <= now:
                s = schedule.pop(0)
                if "ber" in s:
                    radio.ber = float(s["ber"])
                    note(f"scheduled: BER set to {radio.ber}")
                if "r_comm" in s:
                    radio.r_comm = float(s["r_comm"])
                    note(f"scheduled: R_COMM set to {radio.r_comm}")
                    announce_range(addr.values())
            for dst, src_node, data in radio.deliver(now):
                comms.frame(now, src_node, dst, data)
                if dst in addr:
                    try:
                        sock.sendto(b"F" + data, addr[dst])
                    except OSError:
                        pass
            paths = comms.take_paths()
            if paths is not None:
                writer.replace(out_dir / "report_paths.json", paths)
            if now >= next_flush:
                next_flush = now + 1.0
                comms.flush(now)
            if now >= next_range_notice:
                next_range_notice = now + 5.0
                announce_range(addr.values())
            wall = time.time()
            if wall - last_tick >= 0.05:
                last_tick = wall
                tick = b"T" + struct.pack("<d", now)
                for node, a in addr.items():
                    try:
                        sock.sendto(tick, a)
                    except OSError:
                        pass
            if now >= next_log and addr:
                next_log = now + 1.0
                live = [n for n in radio.pos if n not in radio.off]
                seen = radio.connected(0, live) if 0 in radio.pos else set()
                links = []
                for a in live:
                    for b in live:
                        if a < b and math.dist(radio.pos[a], radio.pos[b]) <= radio.reach(a, b):
                            links.append([a, b])
                row = {"t": round(now, 2), "ber": radio.ber, "r_comm": radio.r_comm, **({"r_comm_gcs": radio.r_gcs} if radio.r_gcs else {}), "off": sorted(radio.off), "pos": {str(n): [round(v, 1) for v in p] for n, p in radio.pos.items()}, "links": links, "connected": sorted(seen), "stats": dict(radio.stats)}
                row["io"] = writer.stats()
                line = json.dumps(row)
                writer.line(log_path, line + "\n")
                writer.replace(out_dir / "radio_state.json", line)
        except Exception:
            errors_in_row += 1
            errors += 1
            last = traceback.format_exc().strip().splitlines()[-1]
            if errors == 1:
                writer.stdout(traceback.format_exc())
            note(f"internal error {errors} ({errors_in_row} in a row), step skipped: {last}")
            if errors_in_row >= MAX_ERRORS_IN_ROW:
                note("radio stopped: too many errors in a row")
                comms.flush(now, True)
                writer.drain(60.0)
                return 3
            time.sleep(0.01)
        else:
            errors_in_row = 0


if __name__ == "__main__":
    sys.exit(main())
