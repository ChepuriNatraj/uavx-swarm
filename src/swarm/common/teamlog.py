import json
import os
from pathlib import Path

from ..comms import codec

MANIFEST = Path(os.environ.get("UAVSIM_MANIFEST", "/tmp/uavsim/rescue/manifest.json"))
TYPES = {1: "beacon", 2: "custody", 3: "ack"}


def load_names():
    names = {0: "gcs"}
    try:
        manifest = json.loads(MANIFEST.read_text())
        for i, v in enumerate(manifest["vehicles"]):
            names[i + 1] = v["name"]
    except Exception:
        pass
    return names


class TeamLog:
    def __init__(self, writer, folder, filename, rewritable=False):
        self.writer = writer
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.path = self.folder / filename
        self.names = load_names()
        self.rewritable = rewritable
        self.lines = []
        self.report_line = {}

    def emit(self, line, marker=None):
        if not self.rewritable:
            self.writer.line(self.path, line)
            return
        if marker is not None and marker in self.report_line:
            self.lines[self.report_line[marker]] = line
        else:
            if marker is not None:
                self.report_line[marker] = len(self.lines)
            self.lines.append(line)
        self.writer.replace(self.path, "".join(self.lines))

    def name(self, node):
        return self.names.get(int(node), f"drone_{int(node)}")

    def write(self, kind, sim_time, **fields):
        row = {"kind": kind, "sim_time": round(float(sim_time), 3)}
        row.update(fields)
        self.emit(json.dumps(row) + "\n", fields.get("marker_id") if kind == "report" else None)

    def mission(self, sim_time, event, note=""):
        self.write("mission", sim_time, event=event, note=note)

    def report(self, sim_time, marker, image, vehicles, x, y, t_detect, latency_s, image_sim_time, image_latency_s=None, image_taken_by=None):
        self.write("report", sim_time, marker_id=int(marker), image=image, vehicles=[self.name(v) for v in vehicles], position={"enu": [round(x, 1), round(y, 1), 0.0]},
                   detected_sim_time=round(t_detect, 2), report_latency_s=latency_s, image_sim_time=image_sim_time, image_latency_s=image_latency_s,
                   image_taken_by=None if image_taken_by is None else self.name(image_taken_by))


class CommsLog:
    def __init__(self, writer, folder):
        self.log = TeamLog(writer, folder, "comms_log.jsonl")
        self.buckets = {}
        self.cache = {}
        self.paths = {}
        self.paths_dirty = False

    def classify(self, data):
        hit = self.cache.get(data)
        if hit is not None:
            return hit
        got = codec.decode_frame(data)
        if got is None:
            out = ("corrupt", None, None)
        else:
            body = got[0]
            kind = body[0] if body else 0
            label = TYPES.get(kind, "corrupt")
            marker = None
            origin = None
            if kind == 2 and len(body) >= 7:
                marker = int(body[4])
                label = "report" if body[3] & 1 == 0 else "image_chunk"
                origin = int(body[1])
            elif kind == 3 and len(body) >= 6:
                marker = int(body[4])
            out = (label, marker, origin)
        if len(self.cache) > 400:
            self.cache.clear()
        self.cache[data] = out
        return out

    def frame(self, sim_time, src, dst, data):
        label, marker, origin = self.classify(data)
        if label == "report":
            path = self.paths.setdefault(marker, [])
            if src not in path:
                path.append(int(src))
                self.paths_dirty = True
            self.log.write("comms", sim_time, **{"from": self.log.name(src), "to": self.log.name(dst), "type": "report", "summary": f"site report for marker {marker}, {len(data)} bytes on air"})
            return
        window = 10.0 if label == "beacon" else 1.0
        key = (int(src), int(dst), label, marker)
        b = self.buckets.get(key)
        if b is None:
            self.buckets[key] = {"t0": sim_time, "n": 1, "bytes": len(data), "window": window}
        else:
            b["n"] += 1
            b["bytes"] += len(data)

    def flush(self, sim_time, everything=False):
        for key in list(self.buckets):
            b = self.buckets[key]
            if everything or sim_time - b["t0"] >= b["window"]:
                src, dst, label, marker = key
                what = {"beacon": "position and state beacons", "image_chunk": f"image chunks for marker {marker}", "ack": f"custody acknowledgements for marker {marker}", "corrupt": "frames with bit errors that failed decoding"}.get(label, label)
                self.log.write("comms", b["t0"], **{"from": self.log.name(src), "to": self.log.name(dst), "type": label, "summary": f"{b['n']} {what} in {max(0.0, sim_time - b['t0']):.1f} s, {b['bytes']} bytes"})
                del self.buckets[key]

    def take_paths(self):
        if not self.paths_dirty:
            return None
        self.paths_dirty = False
        return json.dumps({str(m): p for m, p in self.paths.items()})


def read_path(run_dir, marker, detector, via):
    order = []
    try:
        data = json.loads((Path(run_dir) / "radio" / "report_paths.json").read_text())
        order = [int(v) for v in data.get(str(marker), [])]
    except Exception:
        order = []
    order = [v for v in order if v != 0]
    if detector not in order:
        order.insert(0, detector)
    if via and via != 0 and via not in order:
        order.append(via)
    if via and via != 0 and via in order:
        order = order[:order.index(via) + 1]
    return order
