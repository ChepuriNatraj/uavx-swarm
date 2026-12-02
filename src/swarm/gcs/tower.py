import math

from ..comms import codec
from ..drone import landing
from . import recall, sweep
from ..comms.codec import Ack, Beacon, K_CHUNK, K_REPORT, Plan, T_BEACON, T_CUST
from ..comms.node import Node
from ..common.states import ARM, DEAD, DESCEND, DIVERT, EMERG, FINAL, GCS_ID, HOLD, HOME, JOIN, LANDED, LEAVE, PAD, TAKEOFF, state_name

OUT_OF_ARM = (HOME, DESCEND, HOLD, FINAL, LANDED, EMERG, PAD, DEAD, DIVERT)
LOW_NEAR_PADS = (TAKEOFF, JOIN, ARM, FINAL, EMERG)
LEAVE_UNSEEN_GAP_S = 20.0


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
        self.plan_trail = []
        self.u_hist = []
        self.rewind = None
        self.joiner = 0
        self.joiner_t = 0.0
        self.swap_for = 0
        self.swaps = 0
        self.swapping = {}
        self.swap_ready = {}
        self.swap_t = {}
        self.leaving = 0
        self.leaving_t = 0.0
        self.last_leave_t = -1e9
        self.leave_hold_until = -1e9
        self.gate_since = {}
        self.land = 0
        self.land_t = 0.0
        self.landing = {}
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
                    members=tuple(self.members), holds=tuple(self.holds), delivered=delivered, images=images, acks=tuple(acks[:3]), age=0.0, swap=self.swap_for if self.joiner else 0)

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

    def remove(self, i, why, dead=False):
        if i in self.members:
            self.members.remove(i)
            self.epoch += 1
            self.force_beacon = True
            self.log(f"drone {i} removed from the arm: {why}; arm is now {self.members}")
        if dead:
            self.dead.add(i)
            self.kills_seen.append((round(self.now, 1), i))
            self.regroup_until = self.now + 40.0
            e = self.table.get(i)
            if self.s.turn_back_s > 0.0 and self.started and not self.ended and e is not None and e["x"] > self.s.extent[0] and self.u_hist:
                back_t = e["t_info"] - self.s.turn_back_s
                older = [u for when, u in self.u_hist if when <= back_t]
                target = older[-1] if older else self.u_hist[0][1]
                if abs(target - self.u) > 2.0 and (self.rewind is None or abs(target - self.u) > abs(self.rewind["target"] - self.u)):
                    self.rewind = {"target": target, "dir": self.dir if self.rewind is None else self.rewind["dir"]}
                    self.log(f"turning the sweep back {abs(target - self.u):.0f} m along the tip path to re-search the ground drone {i} covered before it went silent")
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
            if i == GCS_ID or i in self.faulty or i in self.dead or i in self.members or i == self.joiner or i in self.swapping:
                continue
            if e["state"] == PAD and now - e["t_direct"] < 6.0 and e["batt"] >= self.s.t_max_s - 2.0:
                out.append(i)
        return out

    def battery_order(self, now):
        return sorted((self.table[i]["batt"] - (now - self.table[i]["t_info"]), i) for i in self.members if i in self.table)

    def swap_lead(self, i):
        s, g = self.s, self.g
        e = self.table.get(i)
        far = g.far if e is None else math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1])
        return g.z_dead / s.climb_ms + far / s.speed + (g.z_dead - s.alt) / s.descend_ms + 25.0

    def relief_due(self, now):
        s, g = self.s, self.g
        rows = self.battery_order(now)
        if len(rows) < self.target_m:
            return False
        if self.s.top_relief:
            if len(self.swapping) >= self.s.top_relief_max:
                return False
            taken = set(self.swapping.values())
            for r, (batt, i) in enumerate(rows):
                if i in taken:
                    continue
                due = min(left - g.reserve_s - 35.0 * (j - r) for j, (left, _) in enumerate(rows) if j >= r)
                return due - self.swap_lead(i) <= self.s.top_relief_lead_s
            return False
        pool = sum(1 for i, e in self.others() if i not in self.members and i not in self.dead and i not in self.faulty)
        interval = g.ground_s / max(1, pool) if s.battery_swap else 35.0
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
        low, low_not_landing = self.low_near_pads(now)
        two_at_once = self.s.par_land > 1
        if self.joiner == 0 and self.land == 0 and (not low or (two_at_once and not low_not_landing)):
            self.dispatch(now, launch_ok=not low and not landing.landing_now(self, now))
        recall.release_next(self, now)

    def hand_over(self, i):
        j = self.swap_ready.pop(i, 0)
        if not j or self.swapping.get(j) != i:
            self.remove(i, "it has climbed out of the line")
            return
        k = self.members.index(i)
        self.members[k] = j
        self.epoch += 1
        self.swaps += 1
        self.force_beacon = True
        if self.leaving == i:
            self.leaving = 0
        del self.swapping[j]
        if self.joiner == j:
            self.joiner, self.swap_for = 0, 0
        self.log(f"drone {j} takes slot {k} from drone {i} (relief from the top); arm is now {self.members}")

    def check_members(self, now):
        s, g = self.s, self.g
        for i in list(self.members):
            e = self.table.get(i)
            if e is None:
                continue
            if i in self.swap_ready and (e["state"] == HOME or (e["state"] == LEAVE and e["z"] >= g.z_in - 4.0)):
                self.hand_over(i)
                continue
            if e["state"] in OUT_OF_ARM:
                self.remove(i, f"it reports state {state_name(e['state'])}")
            elif e["state"] == LEAVE and e["z"] >= g.z_in - 4.0:
                self.remove(i, "it has climbed out of the line")
            elif e["state"] == LEAVE and now - e["t_info"] > (g.leave_limit(self.members.index(i)) if self.ended or i in self.swap_ready else 6.0):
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
                if quiet > need and now - e["t_info"] > need:
                    self.remove(i, "root silent", dead=True)

    def check_leaving(self, now):
        if not self.leaving:
            return
        if self.leaving not in self.members:
            self.leaving = 0
        elif now - self.leaving_t > 45.0:
            self.leave_hold_until = now + LEAVE_UNSEEN_GAP_S
            self.remove(self.leaving, "did not confirm leaving in 45 s")

    def next_target(self, now):
        taken = set(self.swapping.values())
        for batt, i in self.battery_order(now):
            if i not in taken and i != self.leaving:
                return i
        return 0

    def swap_step(self, now):
        for j, x in list(self.swapping.items()):
            e = self.table.get(j)
            if x not in self.members:
                nx = self.next_target(now) if self.joiner in (0, j) else 0
                if nx:
                    self.swapping[j] = nx
                    self.log(f"drone {x} left before its swap: drone {j} now heads for drone {nx}")
                    if self.joiner in (0, j):
                        self.joiner, self.swap_for, self.joiner_t = j, nx, now
                        self.force_beacon = True
                continue
            o = self.table.get(x)
            if e is not None and o is not None and e["state"] == JOIN and now - e["t_info"] < 15.0 and now - o["t_info"] < 15.0 and math.hypot(e["x"] - o["x"], e["y"] - o["y"]) < 80.0:
                if self.leaving == 0 and o["state"] == ARM:
                    self.set_leaving(now, x, f"battery swap: drone {j} is beside it")
                    self.swap_ready[x] = j
            elif now - self.swap_t.get(j, now) > 300.0 or (e is not None and e["state"] not in (TAKEOFF, JOIN, PAD) and now - self.swap_t.get(j, now) > 20.0):
                self.log(f"drone {j} dropped from the swap for drone {x} (state {state_name(e['state']) if e else '?'})")
                del self.swapping[j]
                if self.joiner == j:
                    self.joiner, self.swap_for = 0, 0
        if self.joiner in self.swapping:
            e = self.table.get(self.joiner)
            if now - self.joiner_t > 15.0 and e is not None and e["z"] > 12.0:
                self.joiner, self.swap_for = 0, 0
                self.force_beacon = True
            return True
        return False

    def check_joiner(self, now):
        if self.s.top_relief and self.swap_step(now):
            return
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
            self.log(f"drone {self.joiner} did not join in time; marked faulty")
            self.joiner = 0

    def low_near_pads(self, now):
        s, g = self.s, self.g
        low = low_not_landing = False
        for i, e in self.others():
            if now - e["t_info"] < 5.0 and e["state"] in LOW_NEAR_PADS and 1.0 < e["z"] < g.z_in - 5.0:
                if math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1]) < g.bubble:
                    low = True
                    if e["state"] != FINAL:
                        low_not_landing = True
        return low, low_not_landing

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
            landing.grant_first(self, now, waiting)
        elif want_launch and launch_ok:
            self.joiner = pool[0]
            self.joiner_t = now
            self.swap_for = 0
            if self.s.top_relief and not short and self.members:
                self.swap_for = self.next_target(now)
                self.swapping[pool[0]] = self.swap_for
                self.swap_t[pool[0]] = now
                self.log(f"drone {pool[0]} launched to replace drone {self.swap_for} in its slot")
            self.launches += 1
            self.force_beacon = True
            self.log(f"drone {pool[0]} cleared for takeoff to join the arm ({len(self.members)} of {self.target_m} in place)")
        elif waiting:
            landing.grant_first(self, now, waiting)
