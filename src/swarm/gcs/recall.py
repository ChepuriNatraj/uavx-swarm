import math

from ..common.states import ARM, DESCEND, FINAL, HOLD, HOME, JOIN, LEAVE

TOWER_LOST_S = 10.0
HEAR_QUALITY = 0.6
ARM_SEEN_S = 8.0
OUTER_WAIT_S = 60.0
LEAVE_GAP_S = 9.0
GATE_M = 15.0
GATE_WAIT_S = 10.0
FAR_FROM_HOLD_M = 20.0
FRESH_OWNER_S = 2.0
FENCE_INBOUND = 3


def decide_recall(t, now):
    s, g = t.s, t.g
    if t.ended:
        return
    why = None
    if now >= g.mission_end_s:
        why = f"time limit: recall at {g.mission_end_s:.0f} s leaves the landing budget before the {s.t_cap_s:.0f} s cap"
    elif len(t.delivered) >= s.n_sites and len(t.images) >= s.n_sites and t.watch is None and not t.watch_queue:
        why = f"all {s.n_sites} sites reported with images"
    if why:
        t.ended = True
        t.end_t = now
        t.end_why = why
        t.log(f"mission over ({why}): recalling the arm one drone at a time, lowest battery first")


def lowest_battery(t):
    return min(t.members, key=lambda i: t.table[i]["batt"] if i in t.table else 1e9)


def way_home_clear(t, now, leaver):
    s, g = t.s, t.g
    e = t.table[leaver]
    mine = math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1])
    clear = True
    for j, o in t.others():
        if j != leaver and o["state"] in (LEAVE, HOME) and now - o["t_info"] < 20.0:
            if math.hypot(o["x"] - s.gcs[0], o["y"] - s.gcs[1]) - s.speed * (now - o["t_info"]) > mine - 3.0 * g.sep:
                clear = False
    if now - t.last_leave_t < 9.0:
        clear = False
    return clear


def release_next(t, now):
    if t.leaving != 0 or not t.members:
        return
    if t.ended and now < t.leave_hold_until:
        return
    if t.ended:
        leaver, why = lowest_battery(t), "mission over"
        if t.s.recall_outer_first and t.members[-1] in t.table:
            low = t.table.get(leaver)
            if low is None or low["batt"] - (now - low["t_info"]) > t.g.home_s + t.s.land_reserve_s + t.s.land_slot_s * len(t.members):
                leaver = t.members[-1]
    elif len(t.members) > t.target_m and t.watch is None:
        leaver, why = lowest_battery(t), "relieved"
    else:
        return
    if leaver in t.table and way_home_clear(t, now, leaver):
        t.set_leaving(now, leaver, why)


def leave_without_tower(d, now, cut_for, deaf):
    s, g = d.s, d.g
    if not (now >= g.mission_end_s or d.plan.ended) or cut_for < TOWER_LOST_S:
        d.recall_due_t = None
        return False
    if deaf or d.quality < HEAR_QUALITY:
        return False
    if d.recall_due_t is None:
        d.recall_due_t = now
    mine = d.dist_xy(s.gcs)
    inbound = sum(1 for node, e in d.others() if e["state"] in (LEAVE, HOME, DESCEND, HOLD, FINAL) and now - e["t_info"] < 20.0)
    if inbound >= max(1, len(g.holds) - 1, FENCE_INBOUND if s.fence_holds else 1):
        return False
    for node, e in d.others():
        age = now - e["t_info"]
        theirs = math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1])
        if e["state"] in (LEAVE, HOME) and age < 20.0:
            if theirs - s.speed * age > mine - 3.0 * g.sep:
                d.recall_block_t = now
                return False
        elif e["state"] in (ARM, JOIN) and age < ARM_SEEN_S and now - d.recall_due_t < OUTER_WAIT_S:
            if theirs > mine + 1.0 or (abs(theirs - mine) <= 1.0 and node < d.id):
                return False
    if d.recall_block_t is not None and now - d.recall_block_t < LEAVE_GAP_S:
        return False
    return True


def at_gate(t, e):
    return e["state"] == HOME and math.hypot(e["x"] - t.s.gcs[0], e["y"] - t.s.gcs[1]) < GATE_M


def forget_gate_waits(t):
    for i in list(t.gate_since):
        e = t.table.get(i)
        if e is None or i in t.holds or not at_gate(t, e):
            del t.gate_since[i]


def hand_over_hold(t, now, i, e):
    s, g = t.s, t.g
    if not (t.ended and at_gate(t, e) and now - t.gate_since.setdefault(i, now) >= GATE_WAIT_S):
        return
    far = []
    for k, owner in enumerate(t.holds):
        o = t.table.get(owner)
        if o is not None and o["state"] == HOME and now - o["t_info"] < FRESH_OWNER_S:
            away = math.hypot(o["x"] - s.gcs[0], o["y"] - s.gcs[1])
            if away > g.hold_r + FAR_FROM_HOLD_M:
                far.append((away, k))
    if far:
        k = max(far)[1]
        t.log(f"drone {t.holds[k]} gives its hold slot to drone {i} waiting at the gate")
        t.holds[k] = i
        t.force_beacon = True
