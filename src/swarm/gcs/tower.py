import math

from ..comms import codec
from ..drone import landing
from . import recall, sweep
from ..comms.codec import Ack, Beacon, K_CHUNK, K_REPORT, Plan, T_BEACON, T_CUST
from ..comms.node import Node
from ..common import roles
from ..common.states import ARM, DEAD, DESCEND, DIVERT, EMERG, FINAL, GCS_ID, HOLD, HOME, JOIN, LANDED, LEAVE, NAVLOST, PAD, TAKEOFF, state_name

OUT_OF_ARM = (HOME, DESCEND, HOLD, FINAL, LANDED, EMERG, PAD, DEAD, DIVERT, NAVLOST)
LOW_NEAR_PADS = (TAKEOFF, JOIN, ARM, FINAL, EMERG)
LEAVE_UNSEEN_GAP_S = 20.0
ROOT_PULL_IN_S = 45.0


class Tower(Node):
    def __init__(self, settings, geometry):
        super().__init__(GCS_ID, settings, geometry)
        self.hops = 0
        self.last_step = None
        self.last_beacon = -1e9
        self.force_beacon = False
        self.plan_seq = 0
        self.epoch = 1
        self.members = []
        self.target_m = geometry.m
        self.started = False
        self.u = 0.0
        self.dir = 1.0
        self.v = 0.0
        self.off = False
        self.regroup_until = -1e9
        self.joiner = 0
        self.joiner_t = 0.0
        self.leaving = 0
        self.leaving_t = 0.0
        self.last_leave_t = -1e9
        self.leave_hold_until = -1e9
        self.gate_since = {}
        self.land = 0
        self.land_t = 0.0
        self.settle_until = -1e9
        self.holds = [0] * len(geometry.holds)
        self.faulty = set()
        self.dead = set()
        self.root = None
        self.root_ref = 0.0
        self.was_deaf = False
        self.kills_seen = []
        self.launches = 0
        self.landings = 0
        self.ended = False
        self.end_t = None
        self.sweep_frozen = False
        self.end_why = None
        self.delivered = {}
        self.images = {}
        self.chunks = {}
        self.watch = None
        self.watch_queue = []
        self.watched = set()
        self.watch_log = []
        self.role_seen = {}

    def on_range_notice(self, now, r_comm):
        if super().on_range_notice(now, r_comm):
            if not self.started:
                self.target_m = self.g.m
            self.regroup_until = max(self.regroup_until, self.reform_until)
            self.root = None
            self.force_beacon = True

    def make_plan(self):
        delivered = images = 0
        for marker in self.delivered:
            delivered |= 1 << marker
        for marker in self.images:
            images |= 1 << marker
        acks = []
        for marker, captures in self.chunks.items():
            if marker not in self.images:
                lead = max(captures, key=lambda cap: len(captures[cap]["got"]))
                bitmap = 0
                for idx in captures[lead]["got"]:
                    bitmap |= 1 << idx
                acks.append((marker, lead, bitmap))
        return Plan(epoch=self.epoch, seq=self.plan_seq, u=self.u, v=self.v, off=self.off, ended=self.ended, joiner=self.joiner, leaving=self.leaving, land=self.land,
                    members=tuple(self.members), holds=tuple(self.holds), delivered=delivered, images=images, acks=tuple(acks[:3]), age=0.0)

    def step(self, now, frames):
        dt = 0.0 if self.last_step is None else max(0.0, min(1.0, now - self.last_step))
        self.last_step = now
        self.now = now
        for data in frames:
            msg = self.receive(now, data)
            if msg is None:
                continue
            if msg.kind == T_BEACON:
                self.on_beacon(now, msg)
            elif msg.kind == T_CUST:
                self.on_custody(now, msg)
        self.choose_rep(now)
        if self.deaf(now) and self.last_rx is not None:
            if not self.was_deaf:
                self.was_deaf = True
                self.log("ground station hears nobody: decisions frozen")
            self.v = 0.0
            recall.decide_recall(self, now)
        else:
            if self.was_deaf:
                self.was_deaf = False
                self.log("ground station hears drones again: decisions resume")
                self.settle_until = now + self.s.land_settle_s
                self.root = None
                self.regroup_until = max(self.regroup_until, now + 15.0)
            self.control(now)
            sweep.advance(self, now, dt)
        if now - self.last_beacon >= self.s.beacon_s or (self.force_beacon and now - self.last_beacon >= 0.1):
            self.force_beacon = False
            self.last_beacon = now
            self.plan_seq += 1
            self.seq += 1
            self.out.append(Beacon(src=GCS_ID, seq=self.seq, x=self.s.gcs[0], y=self.s.gcs[1], z=0.0, state=0, batt=0, hops=0, tomb=0, tomb_epoch=self.epoch,
                                   gossip=self.gossip(now), plan=self.make_plan()))
        out, self.out = self.out, []
        return out

    def on_beacon(self, now, b):
        self.note_beacon(now, b)
        if b.src in self.dead and b.state == PAD:
            self.dead.discard(b.src)
            self.log(f"drone {b.src} is back on its pad and usable again")
        if b.state == DEAD and b.src not in self.dead:
            self.remove(b.src, "it reports a crash", dead=True)
        if b.tomb and b.tomb_epoch == self.epoch & 0xFFFF:
            for i in list(self.members):
                if (b.tomb >> i) & 1:
                    self.remove(i, f"reported dead by drone {b.src}", dead=True)

    def on_custody(self, now, c):
        if not codec.valid_custody(c, self.s.n_sites):
            return
        if c.ckind == K_CHUNK:
            capture = self.chunks.setdefault(c.marker, {}).setdefault(c.cap, {"total": c.total, "got": {}})
            if capture["total"] != c.total:
                return
        self.out.append(Ack(src=GCS_ID, hops=0, ckind=c.ckind, marker=c.marker, idx=c.idx, cap=c.cap))
        if c.ckind == K_REPORT:
            if c.marker not in self.delivered:
                marker, x, y, t_detect, total, det = codec.unpack_report(c.payload)
                age = max(0.0, now - t_detect)
                self.delivered[marker] = {"marker": marker, "x": x, "y": y, "latency_s": round(age, 2), "t": round(now, 2), "detector": det, "via": c.src, "chunks": total, "t_detect": t_detect}
                self.log(f"report for marker {marker} received {age:.1f} s after detection (found by drone {det}, last hop {c.src})")
                early = self.images.get(marker)
                if early is not None and early["latency_s"] is None:
                    early["latency_s"] = round(max(0.0, early["t"] - t_detect), 2)
                sweep.queue_survivor(self, now, marker, x, y, det)
                self.force_beacon = True
        elif c.ckind == K_CHUNK and c.marker not in self.images:
            got = capture["got"]
            got.setdefault(c.idx, c.payload)
            if len(got) == capture["total"]:
                rep = self.delivered.get(c.marker)
                latency = None if rep is None else round(now - rep["t_detect"], 2)
                self.images[c.marker] = {"t": round(now, 2), "latency_s": latency, "bytes": sum(len(v) for v in got.values()), "data": b"".join(got[k] for k in sorted(got)), "capture": c.cap}
                self.log(f"image for marker {c.marker} complete ({len(got)} chunks, taken by drone {c.cap})" + ("" if latency is None else f", {latency:.1f} s after detection"))
                self.force_beacon = True

    def role(self, i):
        e = self.table.get(i)
        state = e["state"] if e is not None else None
        guard = self.watch["holder"] if self.watch is not None else None
        return roles.role_of(i, state, self.members, len(self.g.gates), self.joiner, self.leaving, guard, self.dead)

    def role_map(self):
        return {i: self.role(i) for i in self.table if i != GCS_ID}

    def announce_roles(self):
        now_roles = {i: roles.arm_role(k, len(self.members), len(self.g.gates)) for k, i in enumerate(self.members)}
        for name in (roles.ROOT, roles.TIP):
            old = [i for i, r in self.role_seen.items() if r == name]
            new = [i for i, r in now_roles.items() if r == name]
            if new and new != old:
                self.log(f"drone {new[0]} is now the {name}" + (f" (was drone {old[0]})" if old else ""))
        self.role_seen = now_roles

    def remove(self, i, why, dead=False):
        if i in self.members:
            label = roles.arm_role(self.members.index(i), len(self.members), len(self.g.gates))
            self.members.remove(i)
            self.epoch += 1
            self.force_beacon = True
            self.log(f"drone {i} ({label}) removed from the arm: {why}; arm is now {self.members}; {roles.ROLE_INFO[label]['on_loss']}")
        if dead:
            self.dead.add(i)
            self.kills_seen.append((round(self.now, 1), i))
            self.regroup_until = self.now + 40.0
        if self.leaving == i:
            self.leaving = 0

    def set_leaving(self, now, i, why):
        self.last_leave_t = now
        self.leaving = i
        self.leaving_t = now
        self.force_beacon = True
        self.log(f"drone {i} told to leave the arm ({why})")

    def ready_pool(self, now):
        out = []
        for i, e in sorted(self.table.items()):
            if i == GCS_ID or i in self.faulty or i in self.dead or i in self.members or i == self.joiner:
                continue
            if e["state"] == PAD and now - e["t_direct"] < 6.0 and e["batt"] >= self.s.t_max_s - 2.0:
                out.append(i)
        return out

    def battery_order(self, now):
        return sorted((self.table[i]["batt"] - (now - self.table[i]["t_info"]), i) for i in self.members if i in self.table)

    def relief_due(self, now):
        g = self.g
        rows = self.battery_order(now)
        if len(rows) < self.target_m:
            return False
        pool = sum(1 for i, e in self.others() if i not in self.members and i not in self.dead and i not in self.faulty)
        interval = g.ground_s / max(1, pool)
        for j, (batt, i) in enumerate(rows):
            if batt - g.reserve_s - j * interval <= 20.0:
                return True
        return False

    def control(self, now):
        if self.started and not self.ended:
            self.target_m = sweep.elastic_target(self)
        self.check_members(now)
        self.check_leaving(now)
        self.check_joiner(now)
        landing.finish_landing(self, now)
        landing.release_holds(self, now)
        landing.assign_holds(self, now)
        recall.decide_recall(self, now)
        if self.joiner == 0 and self.land == 0 and not self.low_near_pads(now):
            self.dispatch(now, launch_ok=not landing.final_in_air(self, now))
        recall.release_next(self, now)
        self.announce_roles()

    def check_members(self, now):
        s, g = self.s, self.g
        for i in list(self.members):
            e = self.table.get(i)
            if e is None:
                continue
            if e["state"] in OUT_OF_ARM:
                self.remove(i, f"it reports state {state_name(e['state'])}", dead=e["state"] == DEAD)
            elif e["state"] == LEAVE and e["z"] >= g.z_in - 4.0:
                self.remove(i, "it has climbed out of the line")
            elif e["state"] == LEAVE and now - e["t_info"] > (g.leave_limit(self.members.index(i)) if self.ended else 6.0):
                self.leave_hold_until = now + LEAVE_UNSEEN_GAP_S
                self.remove(i, "no news of its climb in time")
            elif i == self.members[0] and e["state"] in (ARM, JOIN):
                if now < self.reform_until:
                    if not self.heard_since_range_change(e) or now < self.regroup_until:
                        self.root = None
                        continue
                    self.reform_until = -1e9
                if self.root != i:
                    self.root = i
                    grace = s.fail_notice_s if now - e["t_direct"] <= 1.5 else s.regroup_s
                    self.root_ref = now + grace - s.fail_notice_s
                quiet = now - max(e["t_direct"], self.root_ref)
                need = s.fail_notice_s * self.loss_factor(now)
                far = math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1], e["z"]) > g.hop_gcs + 5.0
                if far and quiet <= need + ROOT_PULL_IN_S:
                    continue
                if quiet > need and now - e["t_info"] > need:
                    self.remove(i, "root silent" + (" and still out of range" if far else ""), dead=True)

    def check_leaving(self, now):
        if not self.leaving:
            return
        if self.leaving not in self.members:
            self.leaving = 0
        elif now - self.leaving_t > 45.0:
            self.leave_hold_until = now + LEAVE_UNSEEN_GAP_S
            self.remove(self.leaving, "did not confirm leaving in 45 s")

    def check_joiner(self, now):
        if not self.joiner:
            return
        e = self.table.get(self.joiner)
        if e is not None and e["state"] == JOIN and now - e["t_direct"] < 2.0:
            self.members.insert(0, self.joiner)
            self.epoch += 1
            self.force_beacon = True
            self.log(f"drone {self.joiner} joined at the root; arm is now {self.members}")
            self.joiner = 0
        elif now - self.joiner_t > 80.0:
            self.faulty.add(self.joiner)
            self.log(f"drone {self.joiner} (joiner) did not join in time; marked faulty; {roles.ROLE_INFO[roles.JOINER]['on_loss']}")
            self.joiner = 0

    def low_near_pads(self, now):
        s, g = self.s, self.g
        return any(now - e["t_info"] < 5.0 and e["state"] in LOW_NEAR_PADS and 1.0 < e["z"] < g.z_in - 5.0
                   and math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1]) < g.bubble for i, e in self.others())

    def dispatch(self, now, launch_ok=True):
        g = self.g
        waiting = landing.waiting_to_land(self, now)
        pool = self.ready_pool(now)
        if not self.ended and self.leaving == 0 and self.members:
            rows = self.battery_order(now)
            for j, (left, i) in enumerate(rows):
                if left <= g.reserve_s + 35.0 * j:
                    self.set_leaving(now, rows[0][1], "battery: must start home now")
                    break
        short = len(self.members) < self.target_m
        want_launch = (not self.ended and (self.watch is None or short) and bool(pool)
                       and (short or (self.leaving == 0 and len(self.members) == self.target_m and self.relief_due(now))))
        if waiting and waiting[0][0] < 150.0:
            landing.grant_land(self, now, waiting[0][1])
        elif want_launch and launch_ok:
            self.joiner = pool[0]
            self.joiner_t = now
            self.launches += 1
            self.force_beacon = True
            self.log(f"drone {pool[0]} (spare) cleared for takeoff to join the arm ({len(self.members)} of {self.target_m} in place)")
        elif waiting:
            landing.grant_land(self, now, waiting[0][1])
