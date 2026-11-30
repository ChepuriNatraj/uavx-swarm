import math

from . import codec
from .codec import Ack, Cust, K_CHUNK, K_REPORT
from ..common.geometry import Geometry
from ..common.states import AIRBORNE, GCS_ID, PAD

GOSSIP_ROWS = 24
REFORM_SETTLE_S = 3.0
GOSSIP_TRIM_ROWS = 6
GOSSIP_RELAY_LAG_S = 0.25


class Node:
    def __init__(self, node_id, settings, geometry):
        self.id = node_id
        self.s = settings
        self.g = geometry
        self.now = 0.0
        self.pos = (settings.gcs[0], settings.gcs[1], 0.0)
        self.events = []
        self.out = []
        self.seq = 0
        self.hops = 255
        self.table = {}
        self.store = {}
        self.rep = 1
        self.ber_est = 0.0
        self.last_rx = None
        self.last_frame = -1e9
        self.hear_since = -1e9
        self.rx_ok = 0
        self.rx_bad = 0
        self.quality = 1.0
        self.slow_q = 1.0
        self.poor = False
        self.loss_f = 1.0
        self.loss_hold = -1e9
        self.trim_hold = -1e9
        self.gossip_i = 0
        self.refused_range = None
        self.reform_from = -1e9
        self.reform_until = -1e9

    def log(self, text):
        self.events.append((round(self.now, 2), self.id, text))

    def on_range_notice(self, now, r_comm):
        if abs(float(r_comm) - self.s.r_comm) <= 0.01:
            return False
        self.now = now
        try:
            settings = self.s.retarget(r_comm)
            geometry = Geometry(settings).keep_holds_of(self.g)
        except (ValueError, ArithmeticError, OSError) as problem:
            if self.refused_range != r_comm:
                self.refused_range = r_comm
                self.log(f"radio range {float(r_comm):.0f} m cannot be planned ({problem}); keeping the plan for {self.s.r_comm:.0f} m")
            return False
        self.refused_range = None
        if now >= self.reform_until:
            self.reform_from = now
            self.reform_until = now + self.g.far / self.s.speed + self.s.regroup_s
        self.s, self.g = settings, geometry
        self.log(f"radio range changed to {self.s.r_comm:.0f} m: plan recomputed, arm {self.g.m}, hop {self.g.hop:.0f} m")
        return True

    def heard_since_range_change(self, e):
        return e["t_direct"] > self.reform_from + REFORM_SETTLE_S

    def encode(self, msg):
        return codec.encode_frame(codec.pack_message(msg), self.rep)

    def receive(self, now, data):
        self.last_frame = now
        got = codec.decode_frame(data)
        if got is None:
            self.rx_bad += 1
            self.quality *= 0.93
            self.slow_q *= 0.99
            return None
        body, rep, est = got
        try:
            msg = codec.unpack_message(body)
        except Exception:
            self.rx_bad += 1
            return None
        if msg is None:
            self.rx_bad += 1
            return None
        self.ber_est = 0.7 * self.ber_est + 0.3 * est
        self.rx_ok += 1
        self.quality = 0.93 * self.quality + 0.07
        self.slow_q = 0.99 * self.slow_q + 0.01
        if self.last_rx is None or now - self.last_rx > 2.4:
            self.hear_since = now
        self.last_rx = now
        return msg

    def choose_rep(self, now):
        if self.last_rx is not None and now - self.last_rx > 2.5:
            self.rep = 5
        elif self.ber_est < 4e-4:
            self.rep = 1
        elif self.ber_est < 6e-3:
            self.rep = 3
        else:
            self.rep = 5

    def loss_factor(self, now):
        s = self.s
        loss = max(0.0, 1.0 - self.slow_q)
        if loss > 0.5:
            self.loss_f = 1.0
            self.loss_hold = -1e9
            return 1.0
        want = 1.0 if loss <= 0.1 else min(s.adapt_max, math.log(1e-6) / math.log(loss) / 6.0)
        if want > self.loss_f:
            self.loss_f = want
            self.loss_hold = now + s.adapt_dwell_s
        elif want < self.loss_f and now >= self.loss_hold:
            self.loss_f = want
        return self.loss_f

    def trimmed(self, now):
        if self.rep >= 5 and self.ber_est > 0.04:
            self.trim_hold = now + self.s.adapt_dwell_s
        return now < self.trim_hold

    def deaf(self, now):
        limit = self.g.deaf_s * self.loss_factor(now)
        if self.last_rx is None or now - self.last_rx > limit:
            return True
        if self.poor and self.quality > 0.6:
            self.poor = False
        elif not self.poor and self.quality < 0.3:
            self.poor = True
        return self.poor

    def entry(self, node):
        e = self.table.get(node)
        if e is None:
            e = {"x": 0.0, "y": 0.0, "z": 0.0, "state": PAD, "batt": 0.0, "t_info": -1e9, "t_direct": -1e9, "d_direct": 1e9, "hops": 255}
            self.table[node] = e
        return e

    def others(self):
        for node, e in self.table.items():
            if node != GCS_ID and node != self.id:
                yield node, e

    def track(self, e, x, y, t):
        dt = t - e["t_info"]
        if 0.2 <= dt <= 3.0:
            e["vx"] = max(-12.0, min(12.0, (x - e["x"]) / dt))
            e["vy"] = max(-12.0, min(12.0, (y - e["y"]) / dt))
        elif dt > 3.0:
            e["vx"] = e["vy"] = 0.0

    def note_beacon(self, now, b):
        e = self.entry(b.src)
        self.track(e, b.x, b.y, now)
        e.update(x=b.x, y=b.y, z=b.z, state=b.state, batt=b.batt, t_info=now, t_direct=now, hops=b.hops)
        e["d_direct"] = math.dist(self.pos, (b.x, b.y, b.z))
        for node, x, y, z, state, batt, age in b.gossip:
            if node == self.id:
                continue
            row = self.entry(node)
            t = now - age - GOSSIP_RELAY_LAG_S
            if t > row["t_info"] + 0.3:
                self.track(row, x, y, t)
                row.update(x=x, y=y, z=z, state=state, batt=batt, t_info=t)

    def update_hops(self, now):
        best = 255
        for node, e in self.table.items():
            if now - e["t_direct"] <= 1.6 and e["hops"] < best:
                best = e["hops"]
        self.hops = 255 if best >= 254 else best + 1

    def gossip(self, now):
        rows = []
        for node, e in self.table.items():
            age = now - e["t_info"]
            if node != self.id and node != GCS_ID and age < self.g.gossip_keep_s:
                rows.append((node, e["x"], e["y"], e["z"], e["state"], e["batt"], age))
        rows.sort(key=lambda r: (r[4] not in AIRBORNE, r[0]))
        if self.rep >= 5 and self.ber_est > 0.04 and len(rows) > GOSSIP_TRIM_ROWS:
            self.gossip_i = (self.gossip_i + GOSSIP_TRIM_ROWS) % len(rows)
            rows = (rows + rows)[self.gossip_i:self.gossip_i + GOSSIP_TRIM_ROWS]
        return rows[:GOSSIP_ROWS]

    def cust_take(self, now, ckind, marker, cap, idx, total, payload):
        item = {"total": total, "payload": payload, "done": False, "handed": False, "last_tx": -1e9, "t0": now}
        if ckind == K_REPORT:
            m, x, y, t_detect, tot, det = codec.unpack_report(payload)
            item.update(x=x, y=y, t_detect=t_detect, det=det, total=tot)
        self.store[(ckind, marker, cap, idx)] = item
        return item

    def on_cust(self, now, c):
        if not codec.valid_custody(c, self.s.n_sites):
            return
        item = self.store.get((c.ckind, c.marker, c.cap, c.idx))
        if item is not None:
            if c.hops < self.hops:
                item["handed"] = True
            elif c.hops > self.hops and (item["done"] or item["handed"]):
                self.out.append(Ack(src=self.id, hops=self.hops, ckind=c.ckind, marker=c.marker, idx=c.idx, cap=c.cap))
            return
        if self.hops < c.hops:
            self.cust_take(now, c.ckind, c.marker, c.cap, c.idx, c.total, c.payload)

    def on_ack(self, now, a):
        item = self.store.get((a.ckind, a.marker, a.cap, a.idx))
        if item is not None and a.hops < self.hops:
            item["handed"] = True
            if a.src == GCS_ID:
                item["done"] = True

    def apply_masks(self, plan):
        for (ckind, marker, cap, idx), item in self.store.items():
            if item["done"]:
                continue
            if ckind == K_REPORT and (plan.delivered >> marker) & 1:
                item["done"] = True
            elif ckind == K_CHUNK:
                if (plan.images >> marker) & 1:
                    item["done"] = True
                else:
                    for m, lead, bitmap in plan.acks:
                        if m == marker and lead == cap and (bitmap >> idx) & 1:
                            item["done"] = True

    def pump(self, now, budget=16):
        if self.hops >= 255:
            return
        for key in sorted(self.store):
            item = self.store[key]
            if item["done"] or now - item["last_tx"] < (3.0 if item["handed"] else 0.4):
                continue
            self.out.append(Cust(src=self.id, hops=self.hops, ckind=key[0], marker=key[1], cap=key[2], idx=key[3], total=item["total"], payload=item["payload"]))
            item["last_tx"] = now
            budget -= 1
            if budget <= 0:
                break
