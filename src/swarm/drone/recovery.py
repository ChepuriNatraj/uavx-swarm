import math

from . import guards
from ..common.states import AIRBORNE, ARM


def sweep_side(d, now, direction):
    g = d.g
    u = d.u_now(now)
    ahead = g.tip_point(u + (1.0 if d.plan.v >= 0 else -1.0) * 5.0)
    here = g.tip_point(u)
    return (ahead[0] - here[0]) * -direction[1] + (ahead[1] - here[1]) * direction[0]


def step_aside(d, now):
    g = d.g
    direction = g.arm_local_dir(d.u_now(now), d.pos[0], d.pos[1])
    perp = (-direction[1], direction[0])
    side = 1.0 if sweep_side(d, now, direction) > 0 else -1.0
    d.leave_xy = g.clamp_to_fence(d.pos[0] - side * perp[0] * (g.sep + 5.0), d.pos[1] - side * perp[1] * (g.sep + 5.0), d.s.fence_margin_m)


def deaf_station(d, now):
    s, g = d.s, d.g
    if d.deaf_t is None:
        d.deaf_t = now
        direction = g.arm_local_dir(d.u_now(now), d.pos[0], d.pos[1])
        d.deaf_side = -1.0 if sweep_side(d, now, direction) > 0 else 1.0
        d.deaf_anchor = (d.pos[0], d.pos[1], direction)
        d.deaf_side, d.deaf_step = deaf_pick(d, now, d.pos[0], d.pos[1], direction)
        if s.deaf_step_cap > 0.0:
            d.deaf_step = min(d.deaf_step, s.deaf_step_cap)
        d.log("hearing nobody: stepping off the line and holding")
    ax, ay, direction = d.deaf_anchor
    return ax - direction[1] * d.deaf_step * d.deaf_side, ay + direction[0] * d.deaf_step * d.deaf_side


def deaf_pick(d, now, bx, by, direction):
    s, g = d.s, d.g
    taken = []
    for node, e in d.others():
        if now - e["t_info"] > s.hold_mem_s or e["state"] not in AIRBORNE:
            continue
        if abs(e["z"] - d.pos[2]) < g.sep:
            taken.append((e["x"], e["y"]))
            if e["state"] == ARM and math.hypot(e["x"] - bx, e["y"] - by) < 3.0 * g.sep + 10.0:
                their_dir = g.arm_local_dir(d.u_now(now), e["x"], e["y"])
                for side in (1.0, -1.0):
                    qx = e["x"] - their_dir[1] * (g.sep + 5.0) * side
                    qy = e["y"] + their_dir[0] * (g.sep + 5.0) * side
                    taken.append(guards.fence_point(d, qx, qy))
    steps = (g.sep + 5.0, 20.0, 10.0)
    if s.deaf_step_cap > 0.0:
        steps = tuple(sorted({min(x, s.deaf_step_cap) for x in steps}, reverse=True))
    best = None
    for step in steps:
        for side in (d.deaf_side, -d.deaf_side):
            px, py = guards.fence_point(d, bx - direction[1] * step * side, by + direction[0] * step * side)
            gap = min((math.hypot(px - ox, py - oy) for ox, oy in taken), default=1e9)
            if gap >= g.sep:
                return side, step
            if best is None or gap > best[0]:
                best = (gap, side, step)
    here = min((math.hypot(bx - ox, by - oy) for ox, oy in taken), default=1e9)
    if here >= best[0]:
        return d.deaf_side, 0.0
    return best[1], best[2]


def note_new_epoch(d, now, new_members):
    for i in d.plan.members:
        e = d.table.get(i)
        if i not in new_members and i != d.id and e is not None and e["state"] == ARM and now - e["t_info"] > 2.0:
            if not any(math.hypot(gh[0] - e["x"], gh[1] - e["y"]) < 5.0 for gh in d.ghosts):
                d.add_ghost(e, now)
    keep = 0
    for i in new_members:
        keep |= 1 << i
    d.tomb &= keep


def merge_tombs(d, now, tomb):
    mask = 0
    for i in d.plan.members:
        mask |= 1 << i
    if (tomb & mask | d.tomb) == d.tomb:
        return
    fresh = (tomb & mask) & ~d.tomb
    d.tomb |= tomb & mask
    d.trigger = True
    for i in d.plan.members:
        if (fresh >> i) & 1 and i in d.table:
            d.add_ghost(d.table[i], now)


def fly_divert(d, now):
    s, g = d.s, d.g
    px, py = g.divert_point(d.id)
    zd = g.z_dead + (g.sep if d.id % 2 == 0 else 0.0)
    if d.pos[2] < zd - 2.0 and d.dist_xy((px, py)) > 6.0 and not d.divert_down:
        if d.divert_off is None:
            gx, gy = d.pos[0] - s.gcs[0], d.pos[1] - s.gcs[1]
            gd = max(1.0, math.hypot(gx, gy))
            side = 1.0 if d.id % 2 else -1.0
            d.divert_off = g.clamp_to_fence(d.pos[0] - gy / gd * (g.sep + 15.0) * side, d.pos[1] + gx / gd * (g.sep + 15.0) * side, s.fence_margin_m)
        if now - d.state_t < 15.0 and d.dist_xy(d.divert_off) > 3.0:
            wx, wy = g.door_waypoint((d.pos[0], d.pos[1]), d.divert_off)
            d.goto(wx, wy, d.pos[2])
        elif now - d.state_t < 27.0 and guards.divert_threat(d, now):
            d.goto(d.pos[0], d.pos[1], d.pos[2])
        else:
            d.goto(d.pos[0], d.pos[1], zd)
    elif d.dist_xy((px, py)) > 3.0 and not d.divert_down:
        if guards.divert_block(d, now, zd):
            d.goto(d.pos[0], d.pos[1], d.pos[2])
        else:
            wx, wy = g.door_waypoint((d.pos[0], d.pos[1]), (px, py))
            d.goto(wx, wy, zd)
    else:
        d.divert_down = True
        d.setpoint = {"mode": "land"}
        if d.pos[2] < 0.4 and not d.armed:
            d.finish_flight(now, on_pad=False)
