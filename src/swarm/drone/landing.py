import math

from . import formation, guards
from ..gcs import recall
from ..common.states import ARM, DEAD, DESCEND, FINAL, GCS_ID, HOLD, HOME, JOIN, LANDED, LEAVE, PAD, TAKEOFF

HOLD_CLAIM_M = 14.0
LANDING_TIMEOUT_S = 110.0


def near_hold(g, e):
    return [k for k, h in enumerate(g.holds) if math.hypot(e["x"] - h[0], e["y"] - h[1]) < HOLD_CLAIM_M]


def fly_leave(d, now, dt, conn):
    s, g = d.s, d.g
    top = g.z_in
    if guards.leave_threat(d, now):
        top = s.alt
    elif guards.blocked_above(d, now, top):
        top = d.pos[2]
    mem = d.members()
    recall_due = d.plan.ended or now >= g.mission_end_s
    if d.id in mem and recall_due:
        d.leave_xy = (d.pos[0], d.pos[1])
        d.goto(d.pos[0], d.pos[1], top)
    elif d.id in mem and conn:
        tx, ty, vx, vy, k = formation.arm_target(d, now, dt, mem, conn, False)
        d.leave_xy = (tx, ty)
        vx, vy = formation.feed_forward(d, tx, ty, vx, vy)
        d.goto(tx, ty, top, vx, vy)
    else:
        d.goto(d.leave_xy[0], d.leave_xy[1], top)
    if d.pos[2] >= g.z_in - 2.0:
        d.set_state(HOME)


def pick_hold_alone(d, now):
    s, g = d.s, d.g
    taken = set()
    waiting_lower = False
    for node, e in d.others():
        if now - e["t_info"] > 5.0 or e["state"] not in (HOME, DESCEND, HOLD, FINAL):
            continue
        taken.update(near_hold(g, e))
        if e["state"] == HOME and math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1]) < HOLD_CLAIM_M and node < d.id:
            waiting_lower = True
    if d.deaf(now):
        used = set()
        for node, e in d.others():
            if now - e["t_info"] > s.hold_mem_s or e["state"] not in (DESCEND, HOLD, HOME):
                continue
            used.update(near_hold(g, e))
        for k, owner in enumerate(d.plan.holds):
            if owner and owner != d.id and k < len(g.holds):
                used.add(k)
        order = [(d.id + k) % len(g.holds) for k in range(len(g.holds))]
        spare = [k for k in order if k not in used]
        d.hold_idx = spare[0] if spare else order[0]
        return
    free = [k for k in range(len(g.holds)) if k not in taken]
    if free and not waiting_lower:
        d.hold_idx = free[0]


def fly_home(d, now, conn, cut_for):
    s, g = d.s, d.g
    if d.id in d.plan.holds:
        d.hold_idx = d.plan.holds.index(d.id)
    elif conn and d.hold_idx is not None and d.hold_idx < len(d.plan.holds) and d.plan.holds[d.hold_idx] not in (0, d.id):
        d.hold_idx = None
    top = g.z_in
    if not d.over_gate and s.fence_holds and d.hold_idx is not None and d.pos[0] <= g.lane_x + 2.0 and g.home_waypoint(d.pos[0], d.pos[1]) == s.gcs:
        d.over_gate = True
    if s.fence_holds and s.lane_wait and d.hold_idx is None and not d.over_gate and d.pos[0] <= g.lane_x + 2.0 and guards.gate_taken(d, now):
        d.goto(g.lane_x, s.gcs[1], top)
        if cut_for > 12.0:
            pick_hold_alone(d, now)
        return
    if guards.must_yield(d, now):
        d.goto(d.pos[0], d.pos[1], top)
        return
    if not d.over_gate:
        wx, wy = g.door_waypoint((d.pos[0], d.pos[1]), g.home_waypoint(d.pos[0], d.pos[1]))
        d.goto(wx, wy, top)
        if d.dist_xy(s.gcs) < 5.0:
            d.over_gate = True
        return
    if d.hold_idx is None:
        wx, wy = g.door_waypoint((d.pos[0], d.pos[1]), s.gcs)
        d.goto(wx, wy, top)
        if cut_for > 12.0:
            pick_hold_alone(d, now)
        return
    hx, hy = g.holds[d.hold_idx]
    if guards.hold_busy(d, now, hx, hy):
        d.goto(d.pos[0], d.pos[1], top)
        return
    wx, wy = g.door_waypoint((d.pos[0], d.pos[1]), (hx, hy))
    d.goto(wx, wy, top)
    if d.dist_xy((hx, hy)) < 4.0:
        d.set_state(DESCEND)


def fly_descend(d, now):
    hx, hy = d.g.holds[d.hold_idx]
    d.goto(hx, hy, guards.descend_floor(d, now, hx, hy))
    if d.pos[2] <= d.s.land_alt + 1.5:
        d.set_state(HOLD)


def own_turn_to_land(d, now):
    s = d.s
    busy = False
    first = True
    for node, e in d.others():
        age = now - e["t_info"]
        remembered = (e["state"] == HOLD and age <= s.hold_mem_s) or (e["state"] == FINAL and age <= 20.0)
        if age > 5.0 and not remembered:
            continue
        if e["state"] in (FINAL, TAKEOFF, JOIN) and e["z"] > 1.0:
            busy = True
        if e["state"] == HOLD and node < d.id:
            first = False
    return first and not busy and now - d.hear_since >= 8.0


def fly_hold(d, now, conn, cut_for):
    s = d.s
    hx, hy = d.g.holds[d.hold_idx]
    d.goto(hx, hy, s.land_alt)
    if conn and d.plan.land == d.id:
        d.set_state(FINAL, "cleared to land")
    elif not conn and cut_for > 20.0:
        if d.deaf(now):
            if cut_for > 20.0 + 45.0 * d.hold_idx:
                d.set_state(FINAL, "hearing nobody: landing by own turn")
        elif own_turn_to_land(d, now):
            d.set_state(FINAL, "no ground station: landing by own turn")


def fly_final(d, now):
    s = d.s
    if d.dist_xy(d.pad) > 1.5 and d.setpoint.get("mode") != "land" and now - d.state_t < 60.0:
        wx, wy = d.g.door_waypoint((d.pos[0], d.pos[1]), d.pad)
        d.goto(wx, wy, s.land_alt)
    else:
        d.setpoint = {"mode": "land"}
    if d.pos[2] < 0.4 and not d.armed:
        d.finish_flight(now, on_pad=d.dist_xy(d.pad) < 3.0)


def release_holds(t, now):
    for k, i in enumerate(t.holds):
        if i:
            e = t.table.get(i)
            if e is None or e["state"] in (LANDED, PAD, ARM, JOIN) or now - e["t_info"] > 60.0:
                t.holds[k] = 0
            elif t.s.hold_free_final and e["state"] == FINAL and now - e["t_info"] < 3.0 and k < len(t.g.holds):
                hx, hy = t.g.holds[k]
                if math.hypot(e["x"] - hx, e["y"] - hy) >= t.g.sep:
                    t.holds[k] = 0
                    t.force_beacon = True


def assign_holds(t, now):
    s, g = t.s, t.g
    recall.forget_gate_waits(t)
    for i, e in sorted(t.table.items(), key=lambda kv: kv[1]["batt"]):
        if i == GCS_ID or e["state"] not in (LEAVE, HOME, DESCEND, HOLD) or now - e["t_info"] > 15.0 or i in t.holds:
            continue
        if e["state"] == HOME and e["z"] < g.z_in - 6.0:
            continue
        if e["state"] in (LEAVE, HOME) and math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1]) > 150.0:
            continue
        free = [k for k in range(len(t.holds)) if t.holds[k] == 0]
        already_there = [k for k in near_hold(g, e) if k in free] if e["state"] in (DESCEND, HOLD) else []
        if free:
            t.holds[(already_there or free)[0]] = i
            t.force_beacon = True
        else:
            recall.hand_over_hold(t, now, i, e)


def finish_landing(t, now):
    if t.land:
        e = t.table.get(t.land)
        if t.s.par_land > 1 and (e is None or e["state"] in (FINAL, DEAD)):
            t.landing[t.land] = t.land_t
            t.land = 0
        elif e is None or e["state"] in (LANDED, PAD) or now - t.land_t > LANDING_TIMEOUT_S:
            if e is not None and e["state"] in (LANDED, PAD):
                t.landings += 1
            t.land = 0
    for i in list(t.landing):
        e = t.table.get(i)
        down = e is not None and e["state"] in (LANDED, PAD)
        if down or now - t.landing[i] > LANDING_TIMEOUT_S:
            if down:
                t.landings += 1
            del t.landing[i]


def waiting_to_land(t, now):
    waiting = [(e["batt"], i) for i, e in t.others() if e["state"] == HOLD and now - e["t_info"] < 6.0]
    waiting.sort()
    return waiting


def point_to_segment(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    length2 = ax * ax + ay * ay
    f = 0.0 if length2 <= 1e-9 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / length2))
    return math.hypot(p[0] - a[0] - f * ax, p[1] - a[1] - f * ay)


def segment_gap(a, b, c, d):
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    d1, d2, d3, d4 = cross(c, d, a), cross(c, d, b), cross(a, b, c), cross(a, b, d)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)):
        return 0.0
    return min(point_to_segment(a, c, d), point_to_segment(b, c, d), point_to_segment(c, a, b), point_to_segment(d, a, b))


def landing_now(t, now):
    out = dict(t.landing)
    if t.land:
        out[t.land] = t.land_t
    for node, e in t.others():
        if e["state"] == FINAL and e["z"] > 1.0 and now - e["t_info"] < 20.0:
            out.setdefault(node, now)
    return out


def clear_of_other_landings(t, now, i):
    s = t.s
    if now < t.settle_until or not 1 <= i <= len(s.pads):
        return False
    others = landing_now(t, now)
    others.pop(i, None)
    me = t.table.get(i)
    if len(others) >= s.par_land or me is None:
        return False
    my_pad = s.pads[i - 1]
    for node in others:
        if not 1 <= node <= len(s.pads):
            return False
        pad = s.pads[node - 1]
        if math.dist(my_pad, pad) < s.par_pad_gap_m:
            return False
        e = t.table.get(node)
        start = (e["x"], e["y"]) if e is not None else pad
        if segment_gap((me["x"], me["y"]), my_pad, start, pad) < s.par_clear_m:
            return False
    return True


def grant_first(t, now, waiting):
    if t.s.par_land <= 1:
        grant_land(t, now, waiting[0][1])
        return
    for _, i in waiting:
        if clear_of_other_landings(t, now, i):
            grant_land(t, now, i, checked=True)
            return


def grant_land(t, now, i, checked=False):
    if not checked:
        if now < t.settle_until:
            return
        for node, e in t.others():
            if node != i and e["state"] == FINAL and e["z"] > 1.0 and now - e["t_info"] < 20.0:
                return
    t.land = i
    t.land_t = now
    t.force_beacon = True
    t.log(f"drone {i} cleared to land")
