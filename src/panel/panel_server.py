import argparse
import json
import os
import re
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

RADIO_PORT = int(os.environ.get("SWARM_RADIO_PORT", "47800"))
PANEL_PORT = int(os.environ.get("SWARM_PANEL_PORT", "8047"))
ALLOWED = {"kill": int, "mute": int, "unmute": int, "ber": float, "r_comm": float}
EVIDENCE_DEADLINE_S = 10.0
IMAGE_NAME = re.compile(r"marker_[0-9]+\.jpg")
PARALLEL = Path(os.environ.get("SWARM_PARALLEL_DIR", str(Path(__file__).resolve().parents[1] / "parallel")))


def read_json(path):
    try:
        return json.loads(Path(path).read_text())
    except Exception:
        return None


def clean_command(raw):
    if not isinstance(raw, dict) or len(raw) != 1:
        raise ValueError("send exactly one command")
    key, value = next(iter(raw.items()))
    if key not in ALLOWED:
        raise ValueError(f"unknown command {key}")
    value = ALLOWED[key](value)
    if key == "ber" and not 0.0 <= value <= 1.0:
        raise ValueError("ber must be between 0 and 1")
    if key == "r_comm" and not 1.0 <= value <= 100.0:
        raise ValueError("r_comm must be between 1 and 100 m")
    if key in ("kill", "mute", "unmute") and not 1 <= value <= 250:
        raise ValueError("drone number out of range")
    return {key: value}


def on_time(delay):
    return isinstance(delay, (float, int)) and delay <= EVIDENCE_DEADLINE_S


class Panel:
    def __init__(self, run_dir, read_only=False):
        self.run_dir = Path(run_dir)
        self.dir = self.run_dir / "panel"
        self.read_only = read_only
        if not read_only:
            self.dir.mkdir(parents=True, exist_ok=True)
        self.commands = self.dir / "commands.jsonl"
        self.applied = self.dir / "applied.jsonl"
        self.lock = threading.Lock()

    def sim_time(self):
        state = read_json(self.run_dir / "gcs" / "state.json") or {}
        return state.get("t"), state.get("mission_t")

    def request(self, raw, source="panel"):
        cmd = clean_command(raw)
        if self.read_only:
            raise ValueError("this panel is view only")
        t, mission_t = self.sim_time()
        row = {"wall": round(time.time(), 2), "sim_t": t, "mission_t": mission_t, "source": source, "cmd": cmd}
        with self.lock:
            with open(self.commands, "a") as f:
                f.write(json.dumps(row) + "\n")
        return row

    def rows(self, path):
        try:
            return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
        except Exception:
            return []

    def snapshot(self):
        gcs = read_json(self.run_dir / "gcs" / "state.json") or {}
        radio = read_json(self.run_dir / "radio" / "radio_state.json") or {}
        requested = self.rows(self.commands)
        applied = self.rows(self.applied)
        delivered = gcs.get("delivered") or []
        images = gcs.get("images") or {}
        sites = []
        for report in delivered:
            marker = report["marker"]
            image = images.get(str(marker))
            name = f"marker_{marker}.jpg"
            available = image is not None and (self.run_dir / "gcs" / "images" / name).is_file()
            sites.append({
                **report,
                "report_on_time": on_time(report.get("latency_s")),
                "image": image,
                "image_on_time": image is not None and on_time(image.get("latency_s")),
                "image_url": f"/image/{name}" if available else None,
            })
        live = [n for n in (radio.get("pos") or {}) if int(n) not in set(radio.get("off") or []) and int(n) != 0]
        connected = [n for n in (radio.get("connected") or []) if n != 0]
        stats = radio.get("stats") or {}
        received = stats.get("bits_delivered")
        bridge_age = self.age(self.dir / "bridge.json")
        metrics = {
            "mission_t": gcs.get("mission_t"),
            "sites_delivered": len(delivered),
            "sites_inside_10s": sum(site["report_on_time"] for site in sites),
            "sites_with_images": sum(site["image"] is not None for site in sites),
            "sites_complete_inside_10s": sum(site["report_on_time"] and site["image_on_time"] for site in sites),
            "connected": len(connected),
            "radios_on": len(live),
            "ber_set": radio.get("ber"),
            "ber_measured": round((stats.get("bits_flipped") or 0) / received, 5) if received else None,
            "ber_estimated_by_gcs": round(gcs["ber_est"], 5) if isinstance(gcs.get("ber_est"), (int, float)) else None,
            "r_comm": radio.get("r_comm"),
            "dead": gcs.get("dead") or [],
            "kills_seen": gcs.get("kills_seen") or [],
            "launches": gcs.get("launches"),
            "landings": gcs.get("landings"),
            "ended": gcs.get("ended"),
            "frames_sent": stats.get("frames_sent"),
            "frames_delivered": stats.get("frames_delivered"),
            "frames_corrupted": stats.get("frames_corrupted"),
            "state_age_s": self.age(self.run_dir / "gcs" / "state.json"),
            "bridge_alive": bridge_age is not None and bridge_age < 5.0,
        }
        return {
            "run": self.run_dir.name, "gcs": gcs, "radio": radio, "sites": sites, "metrics": metrics,
            "requested": requested[-30:], "applied": applied[-30:],
            "pending": max(0, len(requested) - len(applied)),
            "read_only": self.read_only, "stopped": (self.run_dir / "stop").exists(),
        }

    def age(self, path):
        try:
            return round(time.time() - Path(path).stat().st_mtime, 1)
        except OSError:
            return None


def bridge(panel, stop=None, port=RADIO_PORT, poll_s=0.2):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    done = len(panel.rows(panel.applied))
    beat = 0.0
    while stop is None or not stop.is_set():
        rows = panel.rows(panel.commands)
        for row in rows[done:]:
            done += 1
            try:
                cmd = clean_command(row.get("cmd"))
            except ValueError as err:
                out = dict(row, applied=False, error=str(err))
            else:
                sock.sendto(b"C" + json.dumps(cmd).encode(), ("127.0.0.1", port))
                t, mission_t = panel.sim_time()
                out = dict(row, applied=True, applied_wall=round(time.time(), 2), applied_sim_t=t, applied_mission_t=mission_t)
            with open(panel.applied, "a") as f:
                f.write(json.dumps(out) + "\n")
            print(f"panel bridge: {json.dumps(out)}", flush=True)
        now = time.time()
        if now - beat > 1.0:
            beat = now
            tmp = panel.dir / "bridge.json.tmp"
            tmp.write_text(json.dumps({"wall": round(now, 1), "forwarded": done}))
            os.replace(tmp, panel.dir / "bridge.json")
        if (panel.run_dir / "stop").exists():
            return
        time.sleep(poll_s)


def make_handler(panel, page):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, code, body, kind="application/json"):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path.startswith("/state"):
                self.reply(200, json.dumps(panel.snapshot()))
            elif self.path.startswith("/image/"):
                name = self.path.split("/")[-1].split("?")[0]
                path = panel.run_dir / "gcs" / "images" / name
                if IMAGE_NAME.fullmatch(name) and path.is_file():
                    self.reply(200, path.read_bytes(), "image/jpeg")
                else:
                    self.reply(404, "{}")
            elif self.path in ("/", "/index.html"):
                self.reply(200, page, "text/html; charset=utf-8")
            else:
                self.reply(404, "{}")

        def do_POST(self):
            if not self.path.startswith("/cmd"):
                return self.reply(404, "{}")
            try:
                raw = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))) or b"{}")
                row = panel.request(raw)
            except (ValueError, TypeError) as err:
                return self.reply(400, json.dumps({"error": str(err)}))
            self.reply(200, json.dumps(row))

    return Handler


def serve(panel, host, port):
    page = (Path(__file__).resolve().parent / "panel.html").read_text()
    server = ThreadingHTTPServer((host, port), make_handler(panel, page))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def find_run(arg):
    path = Path(arg)
    if (path / "gcs").exists() or (path / "radio").exists():
        return path
    runs = sorted((PARALLEL / arg / "test" / "stage2" / "runs").glob(f"{arg}_*"))
    if runs:
        return runs[-1]
    if path.exists():
        return path
    raise SystemExit(f"no run found for {arg}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run")
    parser.add_argument("--mode", choices=["auto", "bridge", "serve", "both", "send"], default="auto")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=PANEL_PORT)
    parser.add_argument("--cmd", default="")
    parser.add_argument("--view-only", action="store_true")
    args = parser.parse_args()
    panel = Panel(find_run(args.run), read_only=args.view_only)
    mode = args.mode
    if mode == "auto":
        mode = "bridge" if os.environ.get("SWARM_RUN_DIR") else "serve"
    if mode == "send":
        print(json.dumps(panel.request(json.loads(args.cmd), source="command line")))
        return 0
    if mode in ("serve", "both"):
        serve(panel, args.host, args.port)
        print(f"panel for {panel.run_dir.name}: http://{args.host}:{args.port}/", flush=True)
    if mode in ("bridge", "both"):
        print(f"panel bridge watching {panel.commands}", flush=True)
        bridge(panel)
        return 0
    while True:
        time.sleep(3600)


if __name__ == "__main__":
    sys.exit(main())
