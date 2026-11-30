import csv
import io
import os
import queue
import sys
import threading
import time
from pathlib import Path


def csv_line(row):
    buf = io.StringIO()
    csv.writer(buf).writerow(row)
    return buf.getvalue()


class Writer:
    def __init__(self, name="writer"):
        self.q = queue.SimpleQueue()
        self.files = {}
        self.latest = {}
        self.latest_lock = threading.Lock()
        self.pending = 0
        self.pending_lock = threading.Lock()
        self.max_pending = 0
        self.max_lag_s = 0.0
        self.errors = 0
        self.stall_plan = self.read_stall_plan()
        threading.Thread(target=self.run, name=name, daemon=True).start()

    def read_stall_plan(self):
        spec = os.environ.get("SWARM_IO_STALL", "")
        epoch = os.environ.get("SWARM_EPOCH", "")
        if not spec or not epoch:
            return None
        at, _, dur = spec.partition(":")
        return {"start": float(epoch) + float(at), "dur": float(dur or 40.0), "done": False}

    def put(self, item):
        with self.pending_lock:
            self.pending += 1
            self.max_pending = max(self.max_pending, self.pending)
        self.q.put((time.time(), item))

    def line(self, path, text):
        self.put(("line", str(path), text))

    def row(self, path, row):
        self.put(("line", str(path), csv_line(row)))

    def stdout(self, text):
        self.put(("stdout", None, text))

    def replace(self, path, data):
        path = str(path)
        with self.latest_lock:
            fresh = path not in self.latest
            self.latest[path] = data
        if fresh:
            self.put(("replace", path, None))

    def blob(self, path, data):
        self.put(("blob", str(path), data))

    def drain(self, timeout=60.0):
        done = threading.Event()
        self.put(("mark", None, done))
        return done.wait(timeout)

    def stats(self):
        return {"max_pending": self.max_pending, "max_lag_s": round(self.max_lag_s, 2), "errors": self.errors}

    def maybe_stall(self):
        plan = self.stall_plan
        if plan and not plan["done"] and time.time() >= plan["start"]:
            plan["done"] = True
            time.sleep(plan["dur"])

    def handle(self, kind, path, data):
        if kind == "mark":
            data.set()
            return
        self.maybe_stall()
        if kind == "stdout":
            sys.stdout.write(data)
            sys.stdout.flush()
        elif kind == "line":
            f = self.files.get(path)
            if f is None:
                f = open(path, "a", buffering=1)
                self.files[path] = f
            f.write(data)
        elif kind == "replace":
            with self.latest_lock:
                data = self.latest.pop(path, None)
            if data is None:
                return
            tmp = path + ".tmp"
            mode = "wb" if isinstance(data, (bytes, bytearray)) else "w"
            with open(tmp, mode) as f:
                f.write(data)
            os.replace(tmp, path)
        elif kind == "blob":
            Path(path).write_bytes(data)

    def run(self):
        while True:
            queued, (kind, path, data) = self.q.get()
            try:
                self.handle(kind, path, data)
            except Exception:
                self.errors += 1
            self.max_lag_s = max(self.max_lag_s, time.time() - queued)
            with self.pending_lock:
                self.pending -= 1
