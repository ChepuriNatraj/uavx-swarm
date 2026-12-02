import math

LANE_SNAP_M = 4.0


def point_to_segment(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    length2 = ax * ax + ay * ay
    f = 0.0 if length2 <= 1e-9 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / length2))
    return math.hypot(p[0] - a[0] - f * ax, p[1] - a[1] - f * ay)


def in_geofence(s, x, y, margin=0.0):
    gx, gy = s.gcs
    x0, x1, y0, y1 = s.extent
    front = min(gx + s.apron_front_m, x0)
    if front + margin <= x <= x1 - margin and y0 + margin <= y <= y1 - margin:
        return True
    return gx - s.apron_back_m + margin <= x <= front + margin and abs(y - gy) <= s.apron_half_m - margin


class Geometry:
    def __init__(self, s):
        self.s = s
        self.sep = s.r_safe + 5.0
        self.sep_min = s.r_safe + 3.0
        self.hop = min(0.95 * s.r_comm, s.r_comm - s.link_margin_m)
        self.hop_gcs = min(0.95 * s.gcs_range, s.gcs_range - s.link_margin_m)
        self.vehicles = len(s.pads)
        self._sweep_path()
        self._apron()
        self._gates()
        self._timing()
        self._arm_size()
        self._holds()
        self._recall_time()

    def _sweep_path(self):
        s = self.s
        xmin, xmax, ymin, ymax = s.extent
        i = s.inset
        self.entry = (xmin, s.gcs[1])
        self.corners = [(xmin + i, ymax - i), (xmax - i, ymax - i), (xmax - i, ymin + i), (xmin + i, ymin + i)]
        self.legs = [math.dist(self.corners[k], self.corners[k + 1]) for k in range(len(self.corners) - 1)]
        self.path_len = sum(self.legs)
        lens = [self.arm_len(k * 5.0) for k in range(int(self.path_len / 5.0) + 1)]
        self.far, self.near = max(lens), min(lens)

    def _apron(self):
        s = self.s
        self.pad_far = max(math.dist(s.gcs, p) for p in s.pads) if s.pads else 0.0
        self.pad_clear = self.pad_far + self.sep
        self.r1_max = math.sqrt(max(1.0, self.hop_gcs ** 2 - s.alt ** 2))
        self.r1_min = min(self.pad_clear, self.r1_max)
        self.bubble = min(self.pad_far + self.sep_min, self.r1_min - 1.5)
        self.z_in = s.alt + self.sep
        self.z_dead = self.z_in + self.sep
        self.deaf_s = 2.4

    def _gates(self):
        s = self.s
        edge = s.extent[0] - s.gcs[0]
        last_outside = edge - self.sep_min - 2.0
        gates = [min(self.r1_max, last_outside)]
        while gates[-1] + self.hop < edge + 5.0:
            nxt = min(gates[-1] + self.hop, last_outside)
            if nxt <= gates[-1] + 0.5:
                break
            gates.append(nxt)
        moved = False
        for k in range(len(gates) - 1, 0, -1):
            if gates[k] - gates[k - 1] < self.sep:
                gates[k - 1] = gates[k] - self.sep - 1.0
                moved = True
        if moved:
            self.bubble = min(self.bubble, gates[0] - 3.0)
        self.gates = gates
        climb = math.sqrt(max(1.0, self.hop ** 2))
        self.s0 = max(edge + 5.0, gates[-1] + climb)

    def _timing(self):
        s = self.s
        self.home_s = self.far / s.speed + self.sep / s.climb_ms + 15.0
        self.reserve_s = self.home_s + s.land_reserve_s + 60.0
        self.usable_s = max(60.0, s.t_max_s - self.reserve_s)
        self.ground_s = self.home_s + 45.0 + s.swap_s

    def _arm_size(self):
        n = len(self.gates)
        self.need = n + max(1, math.ceil(max(0.0, self.far - self.s0) / self.hop) + 1)
        self.radio_need = self.need
        if self.s.cover_spacing_m > 0.0:
            self.need = max(self.need, min(self.s.elastic_max, math.ceil(self.far / self.s.cover_spacing_m)))
        self.safe_cap = self.cap_len(self.near)
        m = min(self.need, self.safe_cap)
        while m > 1 and m + self.spares_for(m) > self.vehicles:
            m -= 1
        self.m = m
        self.reach = self.s0 + max(0, m - n - 1) * self.hop
        self.clipped = self.reach < self.far - 1.0
        longest = max(m, self.s.elastic_max)
        self.gossip_keep_s = max(12.0, self.s.stale_base_s + self.s.stale_hop_s * (longest + 2))

    def _holds(self):
        s = self.s
        low_link = math.sqrt(max(1.0, self.hop_gcs ** 2 - s.land_alt ** 2)) - 1.0
        self._fence_holds(low_link)

    def _fence_holds(self, low_link):
        s = self.s
        gx, gy = s.gcs
        x0, x1, y0, y1 = s.extent
        m = s.hold_fence_margin_m
        gap = self.sep_min
        xa = min(gx + s.apron_front_m, x0) + m
        xb = max(xa, x0 - 10.0)
        sides = []
        for sign in (1.0, -1.0):
            room = (y1 - m - gy) if sign > 0 else (gy - y0 - m)
            lane = self.sep + s.hold_lane_extra_m
            ys = [lane + k for k in range(int(max(0.0, min(room, lane + 160.0) - lane)) + 1)]
            cands = []
            for k in range(int(xb - xa) + 1):
                x = xa + k
                for dy in ys:
                    y = gy + sign * dy
                    if all(math.hypot(x - px, y - py) >= gap for px, py in s.pads):
                        cands.append((math.hypot(x - gx, y - gy), x, y))
            cands.sort()
            chosen = []
            for limit in (low_link, float("inf")):
                for r, x, y in cands:
                    if len(chosen) >= s.holds_per_side or r > limit:
                        break
                    if (x, y) in chosen or not self._hold_fits((x, y), chosen + [q for c in sides for q in c], gap):
                        continue
                    chosen.append((x, y))
                if chosen:
                    break
            sides.append(chosen)
        self.holds = []
        for k in range(max(len(c) for c in sides)):
            for c in sides:
                if k < len(c):
                    self.holds.append(c[k])
        if len(self.holds) < 2:
            self.holds = [(xa, gy + self.sep + s.hold_lane_extra_m), (xa, gy - self.sep - s.hold_lane_extra_m)]
        self.hold_r = max(math.dist(s.gcs, h) for h in self.holds)
        self.lane_x = max(h[0] for h in self.holds) + self.sep

    def _hold_fits(self, p, chosen, gap):
        ends = [self.s.gcs] + list(self.s.pads)
        for q in chosen:
            if math.dist(p, q) < self.sep + 3.0:
                return False
            for e in ends:
                if point_to_segment(q, e, p) < gap or point_to_segment(p, e, q) < gap:
                    return False
        return True

    def segment_inside(self, a, b, margin=0.5):
        s = self.s
        gx, gy = s.gcs
        x0, x1, y0, y1 = s.extent
        xs = min(gx + s.apron_front_m, x0) + margin
        eps = 1e-9

        def in_a(p):
            return xs - eps <= p[0] <= x1 - margin and y0 + margin <= p[1] <= y1 - margin

        def in_b(p):
            return gx - s.apron_back_m + margin <= p[0] <= xs + eps and abs(p[1] - gy) <= s.apron_half_m - margin

        if a[0] >= xs and b[0] >= xs:
            return in_a(a) and in_a(b)
        if a[0] <= xs and b[0] <= xs:
            return in_b(a) and in_b(b)
        f = (xs - a[0]) / (b[0] - a[0])
        p = (xs, a[1] + f * (b[1] - a[1]))
        east, west = (a, b) if a[0] > xs else (b, a)
        return in_a(east) and in_a(p) and in_b(west) and in_b(p)

    def door_waypoint(self, pos, target):
        s = self.s
        if self.segment_inside(pos, target):
            return target
        gx, gy = s.gcs
        front = min(gx + s.apron_front_m, s.extent[0])
        m = s.hold_fence_margin_m
        half = max(0.0, s.apron_half_m - m)
        y = pos[1] if pos[0] >= front else target[1]
        return (front + m, min(max(y, gy - half), gy + half))

    def clamp_to_fence(self, x, y, margin):
        s = self.s
        if in_geofence(s, x, y, margin):
            return x, y
        x0, x1, y0, y1 = s.extent
        front = min(s.gcs[0] + s.apron_front_m, x0)
        return min(max(x, front + margin), x1 - margin), min(max(y, y0 + margin), y1 - margin)

    def home_waypoint(self, x, y):
        gx, gy = self.s.gcs
        if x > self.lane_x and abs(y - gy) > LANE_SNAP_M:
            return (self.lane_x, gy)
        return (gx, gy)

    def home_dist(self, x, y):
        wx, wy = self.home_waypoint(x, y)
        return math.hypot(x - wx, y - wy) + math.dist((wx, wy), self.s.gcs)

    def _recall_time(self):
        s = self.s
        xmin, xmax, ymin, ymax = s.extent
        corridor = max(abs(ymax), abs(ymin)) + 35.0
        outer_route = 60.0 + math.hypot(xmin - 10.0 - s.gcs[0], corridor) + (xmax - xmin)
        self.outer_home_s = (outer_route + self.sep + 120.0) / s.speed + 20.0
        self.land_budget_s = max(self.home_s, self.outer_home_s) + s.land_slot_s * self.m + s.cap_margin_s
        self.land_by_s = s.until_found_max_s if s.until_found else s.t_cap_s
        self.mission_end_s = self.land_by_s - self.land_budget_s

    def keep_holds_of(self, other):
        still_in_range = math.hypot(other.hold_r, self.s.land_alt) <= self.hop_gcs
        if still_in_range or len(other.holds) != len(self.holds):
            self.holds = other.holds
            self.hold_r = other.hold_r
            self.lane_x = other.lane_x
        return self

    def full_fleet(self):
        return self.radio_need + self.spares_for(self.radio_need)

    def spares_for(self, m):
        return max(2, math.ceil(m * self.ground_s / self.usable_s) + 1)

    def cap_len(self, length):
        return len(self.gates) + max(1, int((length - self.s0) / self.sep_min) - 1)

    def need_len(self, length):
        return len(self.gates) + max(1, math.ceil(max(0.0, length - self.s0) / self.hop) + 1)

    def divert_point(self, node):
        s = self.s
        gx, gy = s.gcs
        x0, x1, y0, y1 = s.extent
        m = max(s.hold_fence_margin_m, 10.0)
        xa = min(gx + s.apron_front_m, x0) + m
        start = max(abs(h[1] - gy) for h in self.holds) + 2.0 * self.sep
        room = min(y1 - m - gy, gy - y0 - m)
        per_col = max(1, int((room - start) / self.sep) + 1)
        col, row = divmod((node - 1) // 2, per_col)
        side = 1.0 if node % 2 else -1.0
        x = min(xa + col * self.sep, max(xa, x0 - m))
        return (x, gy + side * min(start + row * self.sep, room))

    def tip_point(self, u):
        u = max(0.0, min(self.path_len, u))
        last = len(self.legs) - 1
        for k in range(len(self.legs)):
            if u <= self.legs[k] or k == last:
                a, b = self.corners[k], self.corners[k + 1]
                f = u / self.legs[k] if self.legs[k] else 0.0
                f = max(0.0, min(1.0, f))
                return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
            u -= self.legs[k]

    def arm_path(self, u):
        tip = self.tip_point(u)
        g = self.s.gcs
        xmin = self.s.extent[0]
        if tip[0] <= xmin + 1.0:
            return g, None, tip
        f = (xmin - g[0]) / (tip[0] - g[0])
        if g[1] + f * (tip[1] - g[1]) == g[1]:
            return g, None, tip
        return g, self.entry, tip

    def arm_len(self, u):
        g, q, tip = self.arm_path(u)
        return math.dist(g, tip) if q is None else math.dist(g, q) + math.dist(q, tip)

    def arm_point(self, u, r):
        g, q, tip = self.arm_path(u)
        if q is None:
            d = math.dist(g, tip)
            return (g[0] + r * (tip[0] - g[0]) / d, g[1] + r * (tip[1] - g[1]) / d)
        a = math.dist(g, q)
        if r <= a:
            return (g[0] + r * (q[0] - g[0]) / a, g[1] + r * (q[1] - g[1]) / a)
        b = math.dist(q, tip)
        return (q[0] + (r - a) * (tip[0] - q[0]) / b, q[1] + (r - a) * (tip[1] - q[1]) / b)

    def arm_arc(self, u, x, y):
        g, q, tip = self.arm_path(u)
        if q is None:
            d = math.dist(g, tip)
            return ((x - g[0]) * (tip[0] - g[0]) + (y - g[1]) * (tip[1] - g[1])) / d
        a = math.dist(g, q)
        b = math.dist(q, tip)
        t1 = min(a, ((x - g[0]) * (q[0] - g[0]) + (y - g[1]) * (q[1] - g[1])) / a)
        t2 = max(0.0, ((x - q[0]) * (tip[0] - q[0]) + (y - q[1]) * (tip[1] - q[1])) / b)
        p1 = (g[0] + t1 * (q[0] - g[0]) / a, g[1] + t1 * (q[1] - g[1]) / a)
        p2 = (q[0] + t2 * (tip[0] - q[0]) / b, q[1] + t2 * (tip[1] - q[1]) / b)
        if math.dist((x, y), p1) <= math.dist((x, y), p2):
            return t1
        return a + t2

    def arm_dir(self, u):
        g, q, tip = self.arm_path(u)
        o = g if q is None else q
        dx, dy = tip[0] - o[0], tip[1] - o[1]
        d = math.hypot(dx, dy)
        return (dx / d, dy / d), self.arm_len(u)

    def arm_local_dir(self, u, x, y):
        g, q, tip = self.arm_path(u)
        if q is None:
            return self.arm_dir(u)[0]
        a = math.dist(g, q)
        if self.arm_arc(u, x, y) < a - 1e-6:
            return ((q[0] - g[0]) / a, (q[1] - g[1]) / a)
        return self.arm_dir(u)[0]

    def slot_radii(self, m, length, off):
        if m <= 0:
            return []
        gates = self.gates[:m]
        inside = m - len(gates)
        if inside <= 0:
            return list(gates)
        if inside == 1:
            return list(gates) + [self.s0]
        end = max(self.s0, min(length, self.s0 + (inside - 1) * self.hop))
        gap = (end - self.s0) / (inside - 1)
        shift = 0.0
        if off and gap > self.s.swath:
            shift = max(0.0, min(gap / 2.0, gap - self.sep_min))
        return list(gates) + [self.s0] + [self.s0 + k * gap - shift for k in range(1, inside)]

    def slots(self, m, u, off):
        return [self.arm_point(u, r) for r in self.slot_radii(m, self.arm_len(u), off)]

    def u_ahead(self, u, direction, dist):
        p = u + direction * dist
        if p > self.path_len:
            p = 2.0 * self.path_len - p
        if p < 0.0:
            p = -p
        return max(0.0, min(self.path_len, p))

    def stale_limit(self, hop_index):
        s = self.s
        if s.stale_hop_s <= 0.0:
            return s.stale_floor_s
        return max(s.stale_floor_s, s.stale_base_s + s.stale_hop_s * (hop_index + 1))

    def leave_limit(self, hop_index):
        s = self.s
        return max(6.0, s.stale_base_s + s.stale_hop_s * (hop_index + 1) + 3.0)

    def feasibility(self):
        notes = []
        level = "full"
        if self.need > self.safe_cap:
            notes.append(f"a full-reach arm needs {self.need} drones but R_SAFE allows {self.safe_cap} on the shortest arm")
        if self.clipped:
            level = "partial"
            notes.append(f"the connected arm of {self.m} reaches {self.reach:.0f} m of the {self.far:.0f} m to the farthest corner; ground beyond its reach is searched only while the arm stretches, up to {self.s.elastic_max} drones")
        if self.m + self.spares_for(self.m) > self.vehicles:
            level = "not possible"
            notes.append(f"{self.vehicles} drones cannot keep even an arm of {self.m} in the air for the whole mission")
        if self.usable_s <= self.home_s + 120.0:
            level = "not possible"
            notes.append(f"the battery leaves {self.usable_s:.0f} s of mission time against {self.home_s:.0f} s to fly home from the far corner")
        return {"coverage": level, "notes": notes}

    def summary(self):
        s = self.s
        split = {"r_comm_gcs": s.gcs_range, "gates_m": [round(x, 1) for x in self.gates], "first_inside_m": round(self.s0, 1)} if s.r_comm_gcs > 0.0 else {}
        return {
            **split,
            "r_comm": s.r_comm, "r_safe": s.r_safe, "t_max_s": s.t_max_s, "n_sites": s.n_sites, "vehicles": self.vehicles,
            "arm": self.m, "arm_needed_for_full_reach": self.radio_need, "arm_needed_for_camera_cover": self.need, "cover_spacing_m": s.cover_spacing_m, "arm_cap_from_r_safe": self.safe_cap,
            "reach_m": round(self.reach, 1), "far_m": round(self.far, 1), "clipped": self.clipped,
            "scouts": 0, "spares": self.vehicles - self.m,
            "usable_flight_s": round(self.usable_s), "ground_cycle_s": round(self.ground_s),
            "transit_alt_m": self.z_in, "holds": len(self.holds),
            "mission_end_s": round(self.mission_end_s), "t_cap_s": s.t_cap_s, "extent": list(s.extent),
            "feasibility": self.feasibility(),
        }
