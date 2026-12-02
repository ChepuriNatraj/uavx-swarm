import math

from ..comms import codec
from . import failsafe, formation, guards, landing, recovery
from ..comms.codec import Beacon, K_CHUNK, K_REPORT, Plan, T_ACK, T_BEACON, T_CUST
from ..comms.node import Node
from ..common.states import AIRBORNE, ARM, DEAD, DESCEND, DIVERT, EMERG, FINAL, HOLD, HOME, IN_FIELD, JOIN, LANDED, LEAVE, NAVLOST, ON_GROUND, PAD, TAKEOFF, state_name


class Drone(Node):
    def __init__(self, node_id, settings, geometry, pad):
        super().__init__(node_id, settings, geometry)
        self.pad = pad
        self.state = PAD
        self.state_t = 0.0
        self.setpoint = {"mode": "idle"}
        self.armed = False
        self.vel_est = (0.0, 0.0)
        self.last_step = None
        self.last_beacon = -1e9
        self.trigger = False
        self.plan = Plan()
        self.plan_t0 = -1e9
        self.cut_t = None
        self.u_frozen = 0.0
        self.u_geo = 0.0
        self.ready = True
        self.faulty = False
        self.takeoff_t = None
        self.landed_t = None
        self.flights = 0
        self.max_flight_s = 0.0
        self.hard_stops = 0
        self.join_ready = False
        self.entered = False
        self.gate_fill = False
        self.retreat = 0.0
        self.fenced = False
        self.nbr = None
        self.nbr_ref = 0.0
        self.tomb = 0
        self.ghosts = []
        self.deaf_t = None
        self.deaf_side = 1.0
        self.deaf_step = 0.0
        self.deaf_anchor = None
        self.divert_down = False
        self.divert_off = None
        self.leave_xy = None
        self.recall_due_t = None
        self.recall_block_t = None
        self.over_gate = False
        self.hold_idx = None
        self.detected = {}
        self.health = failsafe.Health()
        self.nav_home = False
        self.role = None

    def set_state(self, state, why=""):
        if state != self.state:
            self.log(f"{state_name(self.state)} -> {state_name(state)}" + (f" ({why})" if why else ""))
            self.state = state
            self.state_t = self.now
            self.trigger = True

    def battery_left(self, now):
        if self.takeoff_t is None:
            return self.s.t_max_s if self.ready and failsafe.launch_ok(self) else 0.0
        timer = self.s.t_max_s - (now - self.takeoff_t)
        real = failsafe.battery_real_left(self, now) if self.s.failsafes else None
        if real is None or real >= timer:
            return timer
        if not self.health.real_note and real < timer - 30.0:
            self.health.real_note = True
            self.log(f"battery failsafe: the real battery ({self.health.pct:.0f} %) runs out in {real:.0f} s, before the {timer:.0f} s timer; flying by the real battery")
        return real

    def connected(self, now):
        return self.plan.seq > 0 and now - self.plan_t0 < self.s.cutoff_s

    def u_now(self, now):
        if self.connected(now):
            u = self.plan.u + self.plan.v * (now - self.plan_t0)
            self.u_frozen = max(0.0, min(self.g.path_len, u))
        return self.u_frozen

    def members(self):
        return [i for i in self.plan.members if not (self.tomb >> i) & 1]

    def dist_xy(self, p):
        return math.hypot(self.pos[0] - p[0], self.pos[1] - p[1])

    def add_ghost(self, e, now):
        self.ghosts.append((e["x"], e["y"], now))

    def home_time(self):
        s, g = self.s, self.g
        return g.home_dist(self.pos[0], self.pos[1]) / s.speed + max(0.0, g.z_in - self.pos[2]) / s.climb_ms + (g.z_in - s.land_alt) / s.descend_ms + 15.0

    def on_beacon(self, now, b):
        self.note_beacon(now, b)
        if b.plan is not None and b.plan.key() > self.plan.key() and all(0 < i <= self.g.vehicles for i in b.plan.members):
            if b.plan.epoch != self.plan.epoch:
                recovery.note_new_epoch(self, now, b.plan.members)
            self.plan = b.plan
            self.plan_t0 = now - b.plan.age
            self.trigger = True
            self.apply_masks(self.plan)
        if b.tomb and b.tomb_epoch == self.plan.epoch & 0xFFFF:
            recovery.merge_tombs(self, now, b.tomb)

    def step(self, now, tel, frames, detections):
        dt = 0.0 if self.last_step is None else max(0.0, min(1.0, now - self.last_step))
        self.last_step = now
        self.now = now
        if dt > 0.0:
            self.vel_est = ((tel["x"] - self.pos[0]) / dt, (tel["y"] - self.pos[1]) / dt)
        failsafe.sense(self, now, tel, dt)
        self.pos = (tel["x"], tel["y"], tel["z"])
        self.armed = tel["armed"]
        for data in frames:
            msg = self.receive(now, data)
            if msg is None:
                continue
            if msg.kind == T_BEACON:
                self.on_beacon(now, msg)
            elif msg.kind == T_CUST:
                self.on_cust(now, msg)
            elif msg.kind == T_ACK:
                self.on_ack(now, msg)
        self.update_hops(now)
        self.choose_rep(now)
        for det in detections:
            self.add_detection(now, det)
        self.think(now, dt)
        self.maybe_beacon(now)
        self.pump(now)
        out, self.out = self.out, []
        return self.setpoint, out

    def add_detection(self, now, det):
        marker = det["marker"]
        image = det.get("image", b"")
        chunks = [image[k:k + codec.CHUNK_BYTES] for k in range(0, len(image), codec.CHUNK_BYTES)]
        if not 0 <= marker < self.s.n_sites or not 0 < len(chunks) <= codec.MAX_CHUNKS:
            self.log(f"detection of marker {marker} with {len(image)} image bytes cannot be reported; ignored")
            return
        if marker in self.detected or (self.plan.delivered >> marker) & 1 and (self.plan.images >> marker) & 1:
            return
        self.detected[marker] = now
        if not (self.plan.delivered >> marker) & 1:
            self.cust_take(now, K_REPORT, marker, 0, 0, len(chunks), codec.pack_report(marker, det["x"], det["y"], det.get("t", now), len(chunks), self.id))
        for k, chunk in enumerate(chunks):
            self.cust_take(now, K_CHUNK, marker, self.id, k, len(chunks), chunk)
        self.log(f"marker {marker} detected at x={det['x']:.0f} y={det['y']:.0f}; report and {len(chunks)} image chunks queued")

    def maybe_beacon(self, now):
        since = now - self.last_beacon
        idle = self.state in ON_GROUND
        period = 1.0 if idle else 0.6
        if idle and self.state_t != now:
            self.trigger = False
        if since >= period or (self.trigger and since >= 0.15):
            self.trigger = False
            self.last_beacon = now
            self.seq += 1
            plan = None
            if self.plan.seq > 0:
                plan = Plan(**{**self.plan.__dict__, "age": now - self.plan_t0})
            state = TAKEOFF if self.state == JOIN and not self.join_ready else self.state
            self.out.append(Beacon(src=self.id, seq=self.seq, x=self.pos[0], y=self.pos[1], z=self.pos[2], state=state, batt=self.battery_left(now), hops=self.hops,
                                   tomb=self.tomb, tomb_epoch=self.plan.epoch, gossip=self.gossip(now), plan=plan))

    def goto(self, x, y, z, vx=0.0, vy=0.0):
        if self.pos[2] > 3.0 and self.state not in (PAD, LANDED, TAKEOFF, FINAL) and guards.row_yield(self, x, y, z):
            x, y, z = self.pos[0], self.pos[1], self.pos[2]
            vx = vy = 0.0
        if self.state in IN_FIELD and not self.gate_fill:
            x, y, vx, vy = guards.fence_clamp(self, x, y, vx, vy)
        else:
            self.fenced = False
        if self.state not in (PAD, LANDED):
            x, y, vx, vy = guards.notch_brake(self, x, y, vx, vy)
        self.setpoint = {"mode": "goto", "x": x, "y": y, "z": z, "vx": vx, "vy": vy}

    def start_leave(self, why):
        self.over_gate = False
        self.leave_xy = (self.pos[0], self.pos[1])
        self.set_state(LEAVE, why)

    def finish_flight(self, now, on_pad):
        if self.takeoff_t is not None:
            self.max_flight_s = max(self.max_flight_s, now - self.takeoff_t)
        self.takeoff_t = None
        self.landed_t = now
        self.ready = False
        self.hold_idx = None
        if not on_pad:
            self.faulty = True
        self.nav_home = False
        self.health.rc_home = False
        self.set_state(LANDED, "on the pad" if on_pad else "landed away from the pad")

    def think(self, now, dt):
        s, g = self.s, self.g
        batt = self.battery_left(now)
        conn = self.connected(now)
        if conn:
            self.cut_t = None
        elif self.cut_t is None:
            self.cut_t = now
        cut_for = 0.0 if self.cut_t is None else now - self.cut_t
        failsafe.check(self, now)
        st = self.state
        if st in AIRBORNE and st not in (FINAL, EMERG, TAKEOFF, DEAD) and batt <= s.hard_stop_s + max(0.0, self.pos[2] - g.z_in - 5.0) / s.descend_ms:
            self.hard_stops += 1
            self.set_state(EMERG, "battery hard stop")
            st = EMERG
        if st == PAD:
            self.on_pad(now, conn)
        elif st == TAKEOFF:
            self.climb_out(now)
        elif st == JOIN:
            formation.fly_join(self, now, batt, conn)
        elif st == ARM:
            formation.fly_arm(self, now, dt, batt, conn, cut_for)
        elif st == DIVERT:
            recovery.fly_divert(self, now)
        elif st == LEAVE:
            landing.fly_leave(self, now, dt, conn)
        elif st == HOME:
            landing.fly_home(self, now, conn, cut_for)
        elif st == DESCEND:
            landing.fly_descend(self, now)
        elif st == HOLD:
            landing.fly_hold(self, now, conn, cut_for)
        elif st == FINAL:
            landing.fly_final(self, now)
        elif st == NAVLOST:
            failsafe.fly_navlost(self, now)
        elif st == DEAD:
            failsafe.fly_dead(self, now)
        elif st == EMERG:
            self.setpoint = {"mode": "land"}
            if self.pos[2] < 0.4 and not self.armed:
                self.finish_flight(now, on_pad=self.dist_xy(self.pad) < 3.0)
        elif st == LANDED:
            self.setpoint = {"mode": "idle"}
            if not self.faulty and self.landed_t is not None and now - self.landed_t >= s.swap_s:
                self.ready = True
                self.hold_idx = None
                self.set_state(PAD, "battery swapped")

    def on_pad(self, now, conn):
        self.setpoint = {"mode": "idle"}
        if conn and self.plan.joiner == self.id and self.ready and not self.faulty and failsafe.launch_ok(self):
            self.takeoff_t = now
            failsafe.note_takeoff(self, now)
            self.flights += 1
            self.join_ready = False
            self.retreat = 0.0
            self.set_state(TAKEOFF, "cleared for takeoff as arm")

    def climb_out(self, now):
        top = self.s.alt
        self.setpoint = {"mode": "takeoff", "z": top}
        if self.pos[2] >= top - 1.5:
            self.set_state(JOIN)
        elif now - self.state_t > 75.0:
            self.faulty = True
            self.ready = False
            self.setpoint = {"mode": "land"}
            if self.armed or self.pos[2] > 0.4:
                self.set_state(EMERG, "takeoff failed: landing where it is")
            else:
                self.takeoff_t = None
                self.set_state(LANDED, "takeoff failed")
