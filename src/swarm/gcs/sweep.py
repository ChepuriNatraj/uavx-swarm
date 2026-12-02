import math

from ..common.states import DESCEND, FINAL, HOLD, HOME, LEAVE

TRAIL_SAMPLES = 6
TRACK_KEEP_S = 60.0


def elastic_target(t):
    s, g = t.s, t.g
    fit = 99
    want = 0
    look = 0.0
    while look <= s.elastic_fit_s:
        length = g.arm_len(g.u_ahead(t.u, t.dir, s.tip_speed * look))
        fit = min(fit, g.cap_len(length))
        if look <= s.elastic_want_s:
            want = max(want, g.need_len(length))
        look += 5.0
    return max(1, min(s.elastic_max, fit, max(g.m, want)))


def nearest_slot(t, x, y):
    mem = [i for i in t.members if i != t.leaving and i not in t.dead]
    if not mem:
        return None, 1e9
    slots = t.g.slots(len(mem), t.u, t.off)
    k = min(range(len(mem)), key=lambda j: math.hypot(slots[j][0] - x, slots[j][1] - y))
    return mem[k], math.hypot(slots[k][0] - x, slots[k][1] - y)


def queue_survivor(t, now, marker, x, y, det):
    if marker in t.s.survivor_markers and marker not in t.watched and all(q["marker"] != marker for q in t.watch_queue):
        t.watch_queue.append({"marker": marker, "x": x, "y": y, "det": det, "t_report": now})


def update_survivor_pause(t, now):
    s = t.s
    w = t.watch
    if w is not None:
        why = None
        holder, gap = nearest_slot(t, w["x"], w["y"])
        if t.ended:
            why = "mission over"
        elif s.survivor_hold_s >= 0.0 and now - w["t"] >= s.survivor_hold_s:
            why = "hold time over"
        elif holder is None or gap > s.survivor_reach_m:
            why = f"no arm slot within {s.survivor_reach_m:.0f} m of it after drone {w['holder']} left"
        elif holder != w["holder"]:
            t.log(f"drone {holder} takes over the hold over survivor marker {w['marker']} from drone {w['holder']} (slot {gap:.0f} m from it)")
            w["holder"] = holder
        if why:
            t.watch_log.append({"marker": w["marker"], "by": w["holder"], "found_by": w["det"], "role": "arm", "t_detect": None, "t_station": round(w["t"], 1), "on_station_s": round(now - w["t"], 1), "end": why})
            t.log(f"arm resumes the sweep after {now - w['t']:.0f} s over survivor marker {w['marker']} ({why})")
            t.watch = None
            t.force_beacon = True
    while t.watch is None and t.watch_queue:
        q = t.watch_queue.pop(0)
        if t.ended or s.survivor_hold_s == 0.0:
            continue
        holder, gap = nearest_slot(t, q["x"], q["y"])
        if holder is None or gap > s.survivor_reach_m:
            t.log(f"no arm slot within {s.survivor_reach_m:.0f} m of survivor marker {q['marker']} (nearest {gap:.0f} m); arm keeps sweeping")
            continue
        t.watch = dict(q, t=now, holder=holder, members=tuple(t.members))
        t.watched.add(q["marker"])
        t.force_beacon = True
        extra = "" if holder == q["det"] else f" (found by drone {q['det']})"
        t.log(f"arm paused: drone {holder} stays over survivor marker {q['marker']}" + ("" if s.survivor_hold_s < 0.0 else f" for {s.survivor_hold_s:.0f} s") + extra)


def corner_speed(t, n):
    s, g = t.s, t.g
    pts = []
    turn = 0.0
    look = 0.0
    while look <= s.corner_look_m:
        u = t.u + t.dir * look
        if u < 0.0 or u > g.path_len:
            turn = math.pi
            break
        pts.append(g.slots(n, u, t.off)[-1])
        look += 4.0
    heads = []
    for a, b in zip(pts, pts[1:]):
        if math.dist(a, b) > 0.5:
            heads.append(math.atan2(b[1] - a[1], b[0] - a[0]))
    for h in heads[1:]:
        turn = max(turn, abs((h - heads[0] + math.pi) % (2.0 * math.pi) - math.pi))
    if turn < 0.26:
        return s.tip_speed
    k = math.sin(min(turn, math.pi / 2.0))
    return max(3.0, min(s.tip_speed, math.sqrt(2.0 * s.corner_accel * s.corner_allow_m / k)))


def slot_for(t, k, count, u, off):
    g = t.g
    return g.arm_point(u, g.slot_radii(count, g.arm_len(u), off)[k])


def slot_at(t, k, count, delay):
    g = t.g
    return slot_for(t, k, count, max(0.0, min(g.path_len, t.u - t.v * delay)), t.off)


def past_plans(t, start, end):
    inside = [p for p in t.plan_trail if start <= p[0] <= end]
    if len(inside) <= TRAIL_SAMPLES + 1:
        return inside
    step = (len(inside) - 1) / TRAIL_SAMPLES
    return [inside[int(round(j * step))] for j in range(TRAIL_SAMPLES + 1)]


def off_track(t, now, k, count, e, age):
    slot = slot_at(t, k, count, age)
    best = math.hypot(e["x"] - slot[0], e["y"] - slot[1])
    plan_delay = t.s.plan_hop_s * (k + 1)
    if plan_delay > 0.0:
        heard = now - age
        for when, u, off in past_plans(t, heard - plan_delay, heard):
            slot = slot_for(t, k, count, u, off)
            best = min(best, math.hypot(e["x"] - slot[0], e["y"] - slot[1]))
    return best


def remember_plan(t, now):
    if t.s.plan_hop_s > 0.0:
        t.plan_trail.append((now, t.u, t.off))
        while t.plan_trail and now - t.plan_trail[0][0] > TRACK_KEEP_S:
            t.plan_trail.pop(0)


def arm_lag(t, now, stale_scale):
    g = t.g
    mem = t.members
    lag = 0.0
    stale = False
    for k, i in enumerate(mem):
        e = t.table.get(i)
        if e is None:
            stale = True
            continue
        age = now - e["t_info"]
        if t.s.tip_gcs_grace and k == len(mem) - 1 and k >= 2 and age > g.stale_limit(k) * stale_scale:
            if age > g.stale_limit(k) * stale_scale + t.s.tip_grace_s:
                stale = True
            continue
        if age > g.stale_limit(k) * stale_scale:
            stale = True
            continue
        lag = max(lag, off_track(t, now, k, len(mem), e, age))
    return lag, stale


def recall_sweep_check(t, now):
    s = t.s
    if t.sweep_frozen:
        return
    n_left = len(t.members)
    far = 0.0
    for i in t.members:
        e = t.table.get(i)
        if e is not None:
            far = max(far, math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1]))
    for j, o in t.others():
        if o["state"] in (LEAVE, HOME, HOLD, DESCEND, FINAL) and now - o["t_info"] < 30.0:
            n_left += 1
    finish = now + s.land_slot_s * n_left + far / s.speed + s.recall_sweep_margin_s
    if finish >= s.t_cap_s:
        t.sweep_frozen = True
        t.log(f"recall sweep stops: landing queue of {n_left} would end at {finish:.0f} s")


def advance(t, now, dt):
    s, g = t.s, t.g
    update_survivor_pause(t, now)
    mem = t.members
    if not mem:
        t.v = 0.0
        return
    stale_scale = 3.0 if t.trimmed(now) else 1.0
    lag, stale = arm_lag(t, now, stale_scale)
    if now < t.regroup_until and not stale and lag < 20.0 and all(now - t.table[i]["t_info"] < 5.0 * stale_scale for i in mem):
        t.regroup_until = -1e9
    if not t.started:
        pool = t.ready_pool(now)
        if len(mem) >= t.target_m or (not pool and t.joiner == 0) or now > 400.0 or (s.sweep_start_n > 0 and len(mem) >= s.sweep_start_n):
            t.started = True
            t.log(f"arm of {len(mem)} in place: sweep starts")
    if t.ended and s.recall_sweep:
        recall_sweep_check(t, now)
    keep = s.sweep_after_recall or (s.recall_sweep and not t.sweep_frozen)
    if stale or now < t.regroup_until or not t.started or (t.ended and not keep) or t.watch is not None:
        factor = 0.0
    else:
        factor = max(0.15, min(1.0, 1.0 - (lag - s.lag_slow_m) / s.lag_span_m))
        factor = min(factor, corner_speed(t, len(mem)) / s.tip_speed)
    rewind_sign = 0.0
    if t.rewind is not None and not t.ended:
        rewind_sign = 1.0 if t.rewind["target"] > t.u else -1.0
        if rewind_sign * (t.rewind["target"] - t.u) <= 0.5:
            t.dir = t.rewind["dir"]
            t.rewind = None
            rewind_sign = 0.0
            t.log("turn-back finished: sweep resumes its direction")
        else:
            t.dir = rewind_sign
    t.v = t.dir * s.tip_speed * factor
    t.u += t.v * dt
    if rewind_sign and t.rewind is not None and rewind_sign * (t.u - t.rewind["target"]) >= 0.0:
        t.u = t.rewind["target"]
        t.dir = t.rewind["dir"]
        t.rewind = None
        t.log("turn-back finished: sweep resumes its direction")
    if t.u >= g.path_len and t.dir > 0:
        t.u = g.path_len
        t.dir = -1.0
        t.off = not t.off
    elif t.u <= 0.0 and t.dir < 0:
        t.u = 0.0
        t.dir = 1.0
        t.off = not t.off
    t.u = max(0.0, min(g.path_len, t.u))
    t.u_hist.append((now, t.u))
    while t.u_hist and now - t.u_hist[0][0] > 150.0:
        t.u_hist.pop(0)
    remember_plan(t, now)
