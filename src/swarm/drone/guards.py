import math

from ..common.states import AIRBORNE, ARM, DESCEND, DIVERT, FINAL, HOLD, HOME, JOIN, LEAVE, TAKEOFF


def row_yield(d, x, y, z):
    s, g = d.s, d.g
    now = d.now
    px, py, pz = d.pos
    dx, dy, dz = x - px, y - py, z - pz
    dh = math.hypot(dx, dy)
    near_pad = math.dist((px, py), s.gcs) < g.pad_far + 12.0
    for node, e in d.others():
        if node < d.id:
            continue
        if now - e["t_info"] > 2.5 or e["state"] not in AIRBORNE or e["z"] < 3.0:
            continue
        if near_pad and e["state"] in (TAKEOFF, FINAL):
            continue
        ox, oy, oz = e["x"], e["y"], e["z"]
        ovx, ovy = e.get("vx", 0.0), e.get("vy", 0.0)
        age = now - e["t_info"]
        ox += ovx * age
        oy += ovy * age
        dnow = math.dist((px, py, pz), (ox, oy, oz))
        if dnow > s.r_safe + 2.0 + 2.0 * s.speed * 3.0:
            continue
        best = dnow
        for k in range(1, 7):
            t = 0.5 * k
            fh = min(1.0, s.speed * t / dh) if dh > 0.01 else 0.0
            fz = min(1.0, s.climb_ms * t / abs(dz)) if abs(dz) > 0.01 else 0.0
            mx, my, mz = px + dx * fh, py + dy * fh, pz + dz * fz
            best = min(best, math.dist((mx, my, mz), (ox + ovx * t, oy + ovy * t, oz)))
        if best < s.r_safe + 2.0 and best < dnow - 0.5:
            return True
    return False


def fence_clamp(d, x, y, vx, vy):
    s = d.s
    x0, x1, y0, y1 = s.extent
    if x0 < d.pos[0] < x1 and y0 < d.pos[1] < y1:
        d.fenced = True
    if not d.fenced:
        return x, y, vx, vy
    m = s.fence_margin_m
    cx = min(max(x, x0 + m), x1 - m)
    cy = min(max(y, y0 + m), y1 - m)
    ex, ey = d.vel_est
    need_x = ex * ex / (2.0 * s.fence_brake) + 1.0
    need_y = ey * ey / (2.0 * s.fence_brake) + 1.0
    if ex > 0.0 and x1 - m - d.pos[0] < need_x:
        cx = min(cx, d.pos[0])
    elif ex < 0.0 and d.pos[0] - x0 - m < need_x:
        cx = max(cx, d.pos[0])
    if ey > 0.0 and y1 - m - d.pos[1] < need_y:
        cy = min(cy, d.pos[1])
    elif ey < 0.0 and d.pos[1] - y0 - m < need_y:
        cy = max(cy, d.pos[1])
    if cx != x:
        vx = 0.0
    if cy != y:
        vy = 0.0
    return cx, cy, vx, vy


def notch_brake(d, x, y, vx, vy):
    s = d.s
    if not s.fence_holds:
        return x, y, vx, vy
    gy = s.gcs[1]
    front = min(s.gcs[0] + s.apron_front_m, s.extent[0])
    m = s.hold_fence_margin_m
    band = max(0.0, s.apron_half_m - m)
    if d.pos[0] < front - 1.0:
        return x, y, vx, vy
    ex = d.vel_est[0]
    if ex < -0.5 and d.pos[0] - ex * ex / (2.0 * s.fence_brake) - 1.0 < front + m:
        if abs(d.pos[1] - gy) <= band + 1.0:
            if abs(y - gy) > band:
                y = min(max(y, gy - band), gy + band)
                vy = 0.0
        elif x < d.pos[0]:
            x = d.pos[0]
            vx = 0.0
    if abs(y - gy) > band and x < front + m - 0.01:
        x = front + m
        vx = 0.0
    return x, y, vx, vy


def fence_point(d, x, y):
    s = d.s
    if not d.fenced:
        return x, y
    x0, x1, y0, y1 = s.extent
    m = s.fence_margin_m
    return min(max(x, x0 + m), x1 - m), min(max(y, y0 + m), y1 - m)


def guard_path(d, now, mem, tx, ty, z):
    s, g = d.s, d.g
    px, py = d.pos[0], d.pos[1]
    dx, dy = tx - px, ty - py
    length = math.hypot(dx, dy)
    held = False
    for node, e in d.others():
        if node in mem or e["state"] not in AIRBORNE or e["state"] in (JOIN, TAKEOFF):
            continue
        age = now - e["t_info"]
        tombed = (d.tomb >> node) & 1
        if tombed and age > (s.silent_guard_s if s.silent_guard_s > 0.0 else 2.5):
            continue
        if (age > s.guard_age_s and not (tombed and s.silent_guard_s > 0.0)) or abs(e["z"] - z) >= g.sep or abs(e["z"] - d.pos[2]) >= g.sep:
            continue
        ex, ey = e["x"], e["y"]
        rad = g.sep + (max(s.deaf_step_cap, 0.0) if tombed and age > 2.5 else 0.0)
        dist = math.hypot(ex - px, ey - py)
        if dist < rad:
            if dist > 0.5 and length >= 1.0 and dx * (px - ex) + dy * (py - ey) > 0.0:
                continue
            tx, ty = px, py
            held = True
            dx, dy = tx - px, ty - py
            length = math.hypot(dx, dy)
            continue
        if length < 1.0:
            continue
        ux, uy = dx / length, dy / length
        along = (ex - px) * ux + (ey - py) * uy
        off = abs((ex - px) * uy - (ey - py) * ux)
        if off < rad and 0.0 < along < length + rad:
            stop = max(0.0, along - math.sqrt(max(0.0, rad * rad - off * off)) - 1.0)
            if stop < length:
                tx, ty = px + ux * stop, py + uy * stop
                length = stop
                dx, dy = tx - px, ty - py
                held = True
    return tx, ty, held


def arm_bump(d, now, tx, ty):
    s, g = d.s, d.g
    px, py = d.pos[0], d.pos[1]
    bumped = False
    ax = ay = 0.0
    deficit = 0.0
    near = []
    for node, e in d.others():
        if e["state"] not in (ARM, JOIN):
            continue
        if now - e["t_info"] > s.guard_age_s or abs(e["z"] - d.pos[2]) >= g.sep:
            continue
        if (d.tomb >> node) & 1 and now - e["t_info"] > 2.5:
            continue
        dist = math.hypot(px - e["x"], py - e["y"])
        if dist >= g.sep + 20.0:
            continue
        near.append((e["x"], e["y"], dist))
        if dist < g.sep_min:
            w = g.sep_min - dist
            if dist < 0.5:
                ux, uy = (1.0, 0.0) if d.id > node else (-1.0, 0.0)
            else:
                ux, uy = (px - e["x"]) / dist, (py - e["y"]) / dist
            ax += ux * w
            ay += uy * w
            deficit = max(deficit, w)
    if deficit > 0.0:
        n = math.hypot(ax, ay)
        if n < 0.3 * deficit:
            direction = g.arm_local_dir(d.u_now(now), px, py)
            side = 1.0 if d.id % 2 else -1.0
            ax, ay = -direction[1] * side, direction[0] * side
            n = 1.0
        return px + ax / n * (deficit + 4.0), py + ay / n * (deficit + 4.0), True
    for ex, ey, dist in near:
        after = math.hypot(tx - ex, ty - ey)
        if after < dist and (dist < g.sep_min + 2.0 or after < g.sep_min + 2.0):
            tx, ty = px, py
            bumped = True
    return tx, ty, bumped


def blocked_above(d, now, top):
    s, g = d.s, d.g
    for node, e in d.others():
        if now - e["t_info"] > 4.0 or e["state"] not in AIRBORNE:
            continue
        if e["z"] <= d.pos[2] + 3.0 or e["z"] > top + g.sep:
            continue
        if math.hypot(e["x"] - d.pos[0], e["y"] - d.pos[1]) < g.sep + 12.0 + s.speed * (now - e["t_info"]):
            if e["z"] - d.pos[2] < g.sep + 6.0:
                return True
    return False


def leave_threat(d, now):
    s, g = d.s, d.g
    px, py = d.pos[0], d.pos[1]
    for node, e in d.others():
        if e["state"] not in (HOME, LEAVE):
            continue
        age = now - e["t_info"]
        if age > 6.0 or e["z"] <= d.pos[2] + 2.0:
            continue
        if math.hypot(e["x"] - px, e["y"] - py) < g.sep + 5.0 + s.speed * age:
            return True
        gx, gy = s.gcs[0] - e["x"], s.gcs[1] - e["y"]
        seg = math.hypot(gx, gy)
        if seg < 1.0:
            continue
        ux, uy = gx / seg, gy / seg
        along = (px - e["x"]) * ux + (py - e["y"]) * uy
        off = abs((px - e["x"]) * uy - (py - e["y"]) * ux)
        if off < g.sep + 8.0 and -g.sep < along < min(seg, g.sep + s.speed * (age + s.leave_look_s)):
            return True
    return False


def must_yield(d, now):
    s, g = d.s, d.g
    if d.over_gate:
        return False
    mine = d.dist_xy(s.gcs)
    for node, e in d.others():
        if e["state"] != HOME:
            continue
        age = now - e["t_info"]
        if age > 6.0 or abs(e["z"] - d.pos[2]) >= g.sep:
            continue
        if math.hypot(e["x"] - d.pos[0], e["y"] - d.pos[1]) > g.sep + 20.0 + s.speed * age:
            continue
        theirs = math.hypot(e["x"] - s.gcs[0], e["y"] - s.gcs[1])
        if not s.fence_holds and node in d.plan.holds and theirs < 8.0:
            continue
        if theirs < mine - 0.5 or (abs(theirs - mine) <= 0.5 and node < d.id):
            return True
    return False


def gate_taken(d, now):
    s, g = d.s, d.g
    if g.lane_x is None:
        return False
    for node, e in d.others():
        if e["state"] != HOME or now - e["t_info"] > 6.0 or abs(e["z"] - d.pos[2]) >= g.sep:
            continue
        if e["x"] < g.lane_x - 1.0 and abs(e["y"] - s.gcs[1]) < g.sep and e["x"] < d.pos[0]:
            return True
    return False


def parked_age(d, e):
    return d.s.hold_mem_s if e["state"] in (HOLD, DESCEND) else 3.0


def hold_busy(d, now, hx, hy):
    g = d.g
    mine = d.dist_xy((hx, hy))
    if mine > g.sep + 30.0:
        return False
    for node, e in d.others():
        if now - e["t_info"] > parked_age(d, e) or e["state"] not in AIRBORNE:
            continue
        theirs = math.hypot(e["x"] - hx, e["y"] - hy)
        if e["z"] > d.pos[2] - g.sep and theirs < 14.0 and (theirs < mine or (abs(theirs - mine) <= 0.5 and node < d.id)):
            return True
    return False


def descend_floor(d, now, hx, hy):
    s, g = d.s, d.g
    floor = s.land_alt
    for node, e in d.others():
        if now - e["t_info"] > parked_age(d, e) or e["state"] not in AIRBORNE or e["z"] >= d.pos[2]:
            continue
        if math.hypot(e["x"] - hx, e["y"] - hy) < 14.0 or math.hypot(e["x"] - d.pos[0], e["y"] - d.pos[1]) < g.sep:
            floor = max(floor, e["z"] + g.sep)
    return min(floor, g.z_in + g.sep)


def divert_block(d, now, zd):
    g = d.g
    for node, e in d.others():
        if node > d.id or e["state"] != DIVERT:
            continue
        if now - e["t_info"] > 40.0 or abs(e["z"] - zd) >= g.sep:
            continue
        if math.hypot(e["x"] - d.pos[0], e["y"] - d.pos[1]) < g.sep + 10.0:
            return True
    return False


def divert_threat(d, now):
    s, g = d.s, d.g
    for node, e in d.others():
        if e["state"] not in (HOME, LEAVE, DESCEND):
            continue
        age = now - e["t_info"]
        if age > 40.0 or e["z"] <= d.pos[2] + 2.0:
            continue
        if math.hypot(e["x"] - d.pos[0], e["y"] - d.pos[1]) < g.sep + 10.0 + s.speed * min(age, 12.0):
            return True
    return False
