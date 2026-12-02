import math

from . import guards, recovery
from ..common import roles
from ..gcs import recall
from ..common.states import AIRBORNE, ARM, DIVERT, EMERG, HOME, JOIN, LEAVE, PAD, TAKEOFF

SILENT_RADIO_S = 20.0


def radial(d, e):
    return d.g.arm_arc(d.u_geo, e["x"], e["y"])


def arm_radii(d, mem, length, now):
    s, g = d.s, d.g
    edge = s.extent[0]
    if d.gate_fill and d.pos[0] < edge:
        d.gate_fill = False
    if d.gate_fill:
        d.entered = False
    elif d.state == ARM and d.pos[0] >= edge + 2.0:
        d.entered = True
    outside, inside = [], []
    for j in mem:
        if j == d.id:
            out = not d.entered
        else:
            e = d.table.get(j)
            out = e is not None and (s.stay_sticky or d.trimmed(now) or now - e["t_info"] < 6.0) and e["x"] < edge and e["state"] in (ARM, JOIN)
        (outside if out else inside).append(j)
    n_gates = len(g.gates)
    at_gates = outside[:n_gates]
    in_field = outside[n_gates:] + inside
    full = g.slot_radii(n_gates + len(in_field), length, d.plan.off)
    where = {j: g.gates[i] for i, j in enumerate(at_gates)}
    where.update({j: full[n_gates + i] for i, j in enumerate(in_field)})
    return [where[j] for j in mem]


def arm_target(d, now, dt, mem, conn, deaf):
    s, g = d.s, d.g
    k = mem.index(d.id)
    u = d.u_now(now)
    d.u_geo = u
    direction, length = g.arm_dir(u)
    radii = arm_radii(d, mem, length, now)
    gap_min = g.sep_min
    r = radii[k]
    floor = g.r1_min + k * g.sep_min if k else min(g.r1_min, radii[0])
    if conn:
        here = g.arm_arc(u, d.pos[0], d.pos[1])
        d.retreat = max(0.0, min(d.retreat - s.speed * dt, r - here))
    elif not deaf and d.cut_t is not None and now - d.cut_t > 0.0 and now >= d.reform_until:
        d.retreat += 0.7 * s.speed * dt
    r = min(r, max(floor, r - d.retreat))
    if k + 1 < len(mem):
        outer = d.table.get(mem[k + 1])
        if outer is not None and now - outer["t_info"] < 2.5 and outer["state"] in (ARM, JOIN, LEAVE):
            r = min(r, radial(d, outer) - gap_min)
            n = 0
            while n < 60 and r > 4.0 and math.dist(g.arm_point(u, r), (outer["x"], outer["y"])) < g.sep_min + 2.0:
                r -= 2.0
                n += 1
    inner_id = mem[k - 1] if k > 0 else (d.plan.joiner if d.plan.joiner and d.plan.joiner != d.id else 0)
    if inner_id:
        inner = d.table.get(inner_id)
        if inner is not None and now - inner["t_info"] < 2.5 and inner["state"] in (ARM, JOIN, TAKEOFF) and inner["z"] > 5.0:
            r = max(r, radial(d, inner) + gap_min)
            n = 0
            while n < 60 and math.dist(g.arm_point(u, r), (inner["x"], inner["y"])) < g.sep_min + 2.0:
                r += 2.0
                n += 1
    r = max(r, 4.0)
    if d.entered:
        r = max(r, g.s0)
    if s.leash_m > 0.0 and k > 0:
        inner = d.table.get(mem[k - 1])
        if inner is not None and now - inner["t_info"] < 2.5 and inner["state"] == ARM and inner["z"] > 5.0:
            limit = s.r_comm - s.leash_m
            n = 0
            while n < 80 and r - 2.0 >= 4.0 and math.dist(g.arm_point(u, r), (inner["x"], inner["y"])) > limit:
                r -= 2.0
                n += 1
    tx, ty = g.arm_point(u, r)
    neighbours = [mem[k - 1]] if k > 0 else []
    if k + 1 < len(mem):
        neighbours.append(mem[k + 1])
    for nb in neighbours:
        o = d.table.get(nb)
        if o is None or now - o["t_info"] > s.guard_age_s or o["z"] < 5.0 or o["state"] not in (ARM, JOIN, LEAVE):
            continue
        ahead = math.hypot(tx - o["x"], ty - o["y"])
        if ahead < g.sep_min and ahead < math.hypot(d.pos[0] - o["x"], d.pos[1] - o["y"]):
            return d.pos[0], d.pos[1], 0.0, 0.0, k
    vx = vy = 0.0
    if conn and d.retreat <= 0.0 and abs(d.plan.v) > 0.1:
        u2 = max(0.0, min(g.path_len, u + d.plan.v * 0.5))
        length2 = g.arm_dir(u2)[1]
        r2 = arm_radii(d, mem, length2, now)[k]
        p1 = g.arm_point(u, radii[k])
        p2 = g.arm_point(u2, r2)
        vx = (p2[0] - p1[0]) / 0.5
        vy = (p2[1] - p1[1]) / 0.5
    return tx, ty, vx, vy, k


def feed_forward(d, tx, ty, vx, vy):
    s = d.s
    if s.ff_blend_m <= 0.0:
        return vx, vy
    speed = math.hypot(vx, vy)
    if speed > s.tip_speed:
        vx, vy = vx / speed * s.tip_speed, vy / speed * s.tip_speed
    k = max(0.0, 1.0 - d.dist_xy((tx, ty)) / s.ff_blend_m)
    return vx * k, vy * k


def avoid_blocks(d, now, mem, tx, ty, vx, vy, z):
    g = d.g
    d.ghosts = [gh for gh in d.ghosts if now - gh[2] < 12.0]
    blocks = list(d.ghosts)
    for node, e in d.others():
        if node not in mem and now - e["t_info"] < 2.5 and e["state"] in (LEAVE, HOME, EMERG) and abs(e["z"] - z) < g.sep:
            blocks.append((e["x"], e["y"], now))
    for bx, by, _ in blocks:
        gap = math.hypot(bx - tx, by - ty)
        if gap < g.sep:
            if gap < 1.0:
                direction = g.arm_local_dir(d.u_now(now), d.pos[0], d.pos[1])
                tx, ty = bx - direction[1] * g.sep, by + direction[0] * g.sep
            else:
                tx, ty = bx + (tx - bx) / gap * g.sep, by + (ty - by) / gap * g.sep
            vx = vy = 0.0
            break
    return tx, ty, vx, vy


def stay_above_lower(d, now, z):
    g = d.g
    for node, e in d.others():
        if now - e["t_info"] < 4.0 and e["state"] in AIRBORNE and e["z"] < d.pos[2] - 3.0:
            if math.hypot(e["x"] - d.pos[0], e["y"] - d.pos[1]) < g.sep + 5.0:
                z = d.pos[2]
    return z


def watch_outer_neighbour(d, now, mem, k, tx, ty):
    s, g = d.s, d.g
    if k + 1 >= len(mem):
        d.nbr = None
        return
    j = mem[k + 1]
    e = d.entry(j)
    if now < d.reform_until:
        if not d.heard_since_range_change(e):
            d.nbr = None
            return
        d.reform_until = -1e9
    if d.nbr != j:
        d.nbr = j
        grace = s.fail_notice_s if now - e["t_direct"] <= 1.5 else s.regroup_s
        d.nbr_ref = now + grace - s.fail_notice_s
    quiet = now - max(e["t_direct"], d.nbr_ref)
    need = s.fail_notice_s * d.loss_factor(now)
    if math.hypot(e["x"] - d.pos[0], e["y"] - d.pos[1]) > max(g.hop + 3.0, s.r_comm - 4.0):
        need = s.regroup_s
    if quiet > need and now - e["t_info"] > need and d.dist_xy((tx, ty)) < 12.0 and e["state"] in (ARM, JOIN, TAKEOFF, PAD) and not d.plan.ended and d.plan.leaving != j:
        d.tomb |= 1 << j
        d.trigger = True
        d.add_ghost(e, now)
        lost = roles.arm_role(k + 1, len(mem), len(g.gates))
        d.log(f"outer neighbour {j} ({lost}) silent for {min(quiet, now - e['t_direct']):.1f} s: marked dead")


def watch_inner_neighbour(d, now, mem, k, tx, ty, conn, cut_for):
    s, g = d.s, d.g
    if conn or k < 2 or d.plan.ended:
        return
    j = mem[k - 1]
    e = d.entry(j)
    if e["x"] >= s.extent[0]:
        return
    if math.hypot(e["x"] - d.pos[0], e["y"] - d.pos[1]) > max(g.hop + 3.0, s.r_comm - 4.0):
        return
    need = s.fail_notice_s * d.loss_factor(now)
    quiet = now - e["t_direct"]
    if cut_for > need and quiet > need and now - e["t_info"] > need and d.dist_xy((tx, ty)) < 12.0 and e["state"] == ARM and d.plan.leaving != j:
        d.tomb |= 1 << j
        d.trigger = True
        d.add_ghost(e, now)
        d.gate_fill = True
        lost = roles.arm_role(k - 1, len(mem), len(g.gates))
        d.log(f"cut off from the ground station and inner neighbour {j} ({lost}) silent for {quiet:.1f} s: marked dead, moving in to its slot")


def fly_join(d, now, batt, conn):
    s, g = d.s, d.g
    mem = [i for i in d.members() if i != d.id]
    d.entered = False
    d.u_geo = d.u_now(now)
    length = g.arm_dir(d.u_geo)[1]
    if d.id in d.plan.members and conn:
        d.set_state(ARM, "joined the arm at the root")
        return
    if mem:
        root = d.table.get(mem[0])
        first = g.slot_radii(len(mem), length, d.plan.off)[0]
        r_root = radial(d, root) if root is not None and now - root["t_info"] < 3.0 else first
        r_root = min(r_root, first)
        r_wait = max(4.0, min(g.slot_radii(len(mem) + 1, length, d.plan.off)[0], r_root - g.sep))
    else:
        r_wait = g.slot_radii(1, length, d.plan.off)[0]
    tx, ty = g.arm_point(d.u_geo, r_wait)
    tz = s.alt
    d.goto(tx, ty, tz)
    d.join_ready = d.dist_xy((tx, ty)) < 6.0 and abs(d.pos[2] - tz) < 3.0
    if d.join_ready:
        d.trigger = d.trigger or (now - d.last_beacon > 0.3)
    if now - d.state_t > 90.0 or (conn and d.plan.joiner != d.id and now - d.state_t > 8.0) or batt <= d.home_time() + s.land_reserve_s:
        d.start_leave("join not confirmed")


def fly_arm(d, now, dt, batt, conn, cut_for):
    s = d.s
    mem = d.members()
    deaf = d.deaf(now) and now >= d.reform_until
    if d.id not in mem:
        if conn or (d.tomb >> d.id) & 1:
            d.start_leave("no longer an arm member")
            recovery.step_aside(d, now)
            return
        mem = mem + [d.id]
    if conn and d.plan.leaving == d.id:
        d.start_leave("relieved by the tower")
        return
    if not conn and recall.leave_without_tower(d, now, cut_for, deaf):
        d.start_leave("mission over and the link to the tower is lost")
        return
    if batt <= d.home_time() + s.land_reserve_s + 30.0:
        if deaf:
            d.set_state(DIVERT, "battery rule while deaf: landing in the emergency field")
        else:
            d.start_leave("battery rule")
        return
    tx, ty, vx, vy, k = arm_target(d, now, dt, mem, conn, deaf)
    role = roles.arm_role(k, len(mem), len(d.g.gates))
    if role != d.role:
        d.log(f"my role is now {role} (slot {k + 1} of {len(mem)}): {roles.ROLE_INFO[role]['job']}")
        d.role = role
    if deaf:
        tx, ty = recovery.deaf_station(d, now)
        vx = vy = 0.0
        if now - d.deaf_t > SILENT_RADIO_S and now - d.last_frame > SILENT_RADIO_S:
            d.set_state(DIVERT, "no radio frames at all for 20 s: landing in the emergency field")
            return
    elif d.deaf_t is not None:
        d.log(f"hearing others again after {now - d.deaf_t:.0f} s")
        d.deaf_t = None
        d.nbr = None
    z = s.alt
    tx, ty, vx, vy = avoid_blocks(d, now, mem, tx, ty, vx, vy, z)
    tx, ty, held = guards.guard_path(d, now, mem, tx, ty, z)
    tx, ty, bumped = guards.arm_bump(d, now, tx, ty)
    tx, ty, held_again = guards.guard_path(d, now, mem, tx, ty, z)
    if held or bumped or held_again:
        vx = vy = 0.0
    if not deaf and d.pos[2] > z + 3.0:
        z = stay_above_lower(d, now, z)
    vx, vy = feed_forward(d, tx, ty, vx, vy)
    d.goto(tx, ty, z, vx, vy)
    if not deaf:
        watch_outer_neighbour(d, now, mem, k, tx, ty)
        watch_inner_neighbour(d, now, mem, k, tx, ty, conn, cut_for)
