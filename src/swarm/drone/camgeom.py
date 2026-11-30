import bisect
import math
import threading


def ground_point(north, east, alt, roll, pitch, yaw, u, v, width, height, hfov, max_off_nadir=math.radians(70.0)):
    vals = (north, east, alt, roll, pitch, yaw, u, v, width, height, hfov)
    if not all(math.isfinite(x) for x in vals) or alt <= 0.0 or width <= 0 or height <= 0:
        return None
    focal = (width / 2.0) / math.tan(hfov / 2.0)
    fwd = -(v - height / 2.0) / focal
    rgt = (u - width / 2.0) / focal
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    bx, by, bz = fwd, rgt, 1.0
    x1, y1, z1 = bx, cr * by - sr * bz, sr * by + cr * bz
    x2, y2, z2 = cp * x1 + sp * z1, y1, -sp * x1 + cp * z1
    dn, de, dd = cy * x2 - sy * y2, sy * x2 + cy * y2, z2
    norm = math.sqrt(dn * dn + de * de + dd * dd)
    if dd <= 0.0 or dd / norm < math.cos(max_off_nadir):
        return None
    t = alt / dd
    return north + t * dn, east + t * de


def _lerp_angle(a, b, k):
    d = (b - a + math.pi) % (2.0 * math.pi) - math.pi
    return a + k * d


class PoseHistory:
    def __init__(self, keep_s=5.0):
        self.keep_s = keep_s
        self.times = []
        self.poses = []
        self.lock = threading.Lock()

    def add(self, t, pose):
        if t is None or any(p is None for p in pose):
            return
        with self.lock:
            if self.times and t <= self.times[-1]:
                if t == self.times[-1]:
                    self.poses[-1] = tuple(pose)
                return
            self.times.append(t)
            self.poses.append(tuple(pose))
            cut = bisect.bisect_left(self.times, t - self.keep_s)
            if cut:
                del self.times[:cut]
                del self.poses[:cut]

    def at(self, t, max_gap=0.5):
        with self.lock:
            if not self.times or t < self.times[0] or t > self.times[-1] + max_gap:
                return None
            i = bisect.bisect_right(self.times, t)
            if i >= len(self.times):
                return self.poses[-1]
            t0, t1 = self.times[i - 1], self.times[i]
            if t1 - t0 > max_gap:
                return None
            p0, p1 = self.poses[i - 1], self.poses[i]
        k = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        n, e, a = (p0[j] + k * (p1[j] - p0[j]) for j in range(3))
        return (n, e, a, _lerp_angle(p0[3], p1[3], k), _lerp_angle(p0[4], p1[4], k), _lerp_angle(p0[5], p1[5], k))
