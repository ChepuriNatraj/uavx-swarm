import heapq
import math
import random

import numpy as np

from ..common.states import GCS_ID


class Radio:
    def __init__(self, r_comm, bitrate_bps, seed=0):
        self.r_comm = r_comm
        self.r_gcs = 0.0
        self.bitrate = bitrate_bps
        self.ber = 0.0
        self.link = None
        self.delay_s = 0.0
        self.pos = {}
        self.off = set()
        self.busy = {}
        self.queue = []
        self.count = 0
        self.rng = random.Random(seed)
        self.np_rng = np.random.default_rng(seed)
        self.stats = {
            "frames_sent": 0, "frames_delivered": 0, "frames_corrupted": 0,
            "bits_sent": 0, "bits_delivered": 0, "bits_flipped": 0,
        }

    def set_pos(self, node, x, y, z):
        self.pos[node] = (x, y, z)

    def reach(self, a, b):
        if self.r_gcs > 0.0 and (a == GCS_ID or b == GCS_ID):
            return self.r_gcs
        return self.r_comm

    def in_range(self, a, b):
        return math.dist(self.pos[a], self.pos[b]) <= self.reach(a, b)

    def send(self, now, src, data):
        if src in self.off or src not in self.pos:
            return 0
        bits = len(data) * 8
        done = max(now + self.delay_s, self.busy.get(src, 0.0)) + bits / self.bitrate
        self.busy[src] = done
        self.stats["frames_sent"] += 1
        self.stats["bits_sent"] += bits
        origin = self.pos[src]
        reach = 0
        for node, p in self.pos.items():
            if node == src or node in self.off:
                continue
            dist = math.dist(origin, p)
            if dist <= self.reach(src, node):
                heapq.heappush(self.queue, (done + 0.002, self.count, node, src, data, dist))
                self.count += 1
                reach += 1
        return reach

    def corrupt(self, data, ber=None):
        ber = self.ber if ber is None else ber
        nbits = len(data) * 8
        if ber <= 0.0:
            return data, 0
        k = int(self.np_rng.binomial(nbits, min(1.0, ber)))
        if k == 0:
            return data, 0
        value = int.from_bytes(data, "big")
        if k > nbits // 8:
            mask = 0
            draws = self.np_rng.random(nbits) < ber
            for byte in np.packbits(draws).tobytes():
                mask = (mask << 8) | byte
            mask >>= (-nbits) % 8
            value ^= mask
            k = int(draws.sum())
        else:
            for p in self.rng.sample(range(nbits), k):
                value ^= 1 << p
        return value.to_bytes(len(data), "big"), k

    def deliver(self, now):
        out = []
        while self.queue and self.queue[0][0] <= now:
            _, _, dst, src, data, dist = heapq.heappop(self.queue)
            if dst in self.off:
                continue
            if self.link is None:
                ber = self.ber
            else:
                ber = self.link.combine(self.link.ber(dist, self.reach(src, dst)), self.ber)
            data, flipped = self.corrupt(data, ber)
            if flipped:
                self.stats["frames_corrupted"] += 1
                self.stats["bits_flipped"] += flipped
            self.stats["frames_delivered"] += 1
            self.stats["bits_delivered"] += len(data) * 8
            out.append((dst, src, data))
        return out

    def connected(self, root, nodes):
        if root in self.off or root not in self.pos:
            return set()
        seen = {root}
        frontier = [root]
        nodes = [n for n in nodes if n in self.pos and n not in self.off]
        while frontier:
            a = frontier.pop()
            for b in nodes:
                if b not in seen and math.dist(self.pos[a], self.pos[b]) <= self.reach(a, b):
                    seen.add(b)
                    frontier.append(b)
        return seen
