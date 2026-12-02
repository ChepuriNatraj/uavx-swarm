import collections
import statistics

from ..common.states import AIRBORNE, DEAD, DESCEND, DIVERT, EMERG, FINAL, HOLD, HOME, LEAVE, NAVLOST

NAV_NONE, NAV_VISION, NAV_GPS, NAV_RTK = 0, 1, 2, 3
NAV_NAMES = {NAV_NONE: "none", NAV_VISION: "vision", NAV_GPS: "GPS", NAV_RTK: "RTK"}
RETURNING = (LEAVE, HOME, DESCEND, HOLD, FINAL)
NO_ACTION = (EMERG, DEAD, NAVLOST, DIVERT)


class Health:
    def __init__(self):
        self.nav = None
        self.nav_seen = None
        self.nav_since = 0.0
        self.nav_lost_t = None
        self.nav_back_t = None
        self.climb_to = None
        self.rc = None
        self.rc_bad_t = None
        self.rc_home = False
        self.pct = None
        self.pct0 = None
        self.pct0_t = None
        self.samples = collections.deque(maxlen=13)
        self.pct_note = False
        self.real_note = False
        self.crit_note = False
        self.fc = True
        self.tilt = 0.0
        self.vz = 0.0
        self.crash_t = None
        self.crashed = False


def sense(d, now, tel, dt):
    h = d.health
    nav = tel.get("nav")
    if nav is not None:
        nav = int(nav)
        if h.nav is None:
            h.nav = h.nav_seen = nav
            h.nav_since = now
        if nav != h.nav_seen:
            h.nav_seen = nav
            h.nav_since = now
        if nav > h.nav:
            need = d.s.nav_back_s
        elif nav == NAV_VISION:
            need = d.s.nav_vision_confirm_s
        else:
            need = d.s.nav_confirm_s
        if nav != h.nav and now - h.nav_since >= need:
            note_nav(d, now, h.nav, nav)
            h.nav = nav
    rc = tel.get("rc")
    h.rc = None if rc is None else bool(rc)
    if h.rc is False:
        h.rc_bad_t = now if h.rc_bad_t is None else h.rc_bad_t
    else:
        h.rc_bad_t = None
    pct = tel.get("batt_pct")
    h.pct = None if pct is None or pct < 0 else float(pct)
    if h.pct is not None and h.pct0 is not None and (not h.samples or now - h.samples[-1][0] >= 5.0):
        h.samples.append((now, h.pct))
    h.fc = bool(tel.get("fc", True))
    h.tilt = float(tel.get("tilt", 0.0))
    if "vz" in tel:
        h.vz = float(tel["vz"])
    elif dt > 0.0:
        h.vz = (tel["z"] - d.pos[2]) / dt


def note_nav(d, now, old, new):
    if old == NAV_RTK and new == NAV_GPS:
        d.log("RTK lost: mission continues on GPS")
    elif new < old:
        d.log(f"navigation source {NAV_NAMES[old]} -> {NAV_NAMES[new]}")
    else:
        d.log(f"navigation source back: {NAV_NAMES[old]} -> {NAV_NAMES[new]}")


def battery_real_left(d, now):
    h, s = d.health, d.s
    if h.pct is None or h.pct0 is None or d.takeoff_t is None or now - h.pct0_t < s.batt_rate_after_s or len(h.samples) < 3:
        return None
    pts = list(h.samples)
    slopes = [(a[1] - b[1]) / (b[0] - a[0]) for a, b in zip(pts, pts[1:]) if b[0] > a[0]]
    rate = max(statistics.median(slopes), 0.5 * 100.0 / s.t_max_s)
    return max(0.0, (h.pct - s.batt_crit_pct) / rate)


def note_takeoff(d, now):
    h, s = d.health, d.s
    h.pct0 = h.pct0_t = None
    h.samples.clear()
    h.real_note = h.crit_note = False
    if h.pct is None:
        return
    if h.pct >= s.batt_full_pct:
        h.pct0, h.pct0_t = h.pct, now
    elif not h.pct_note:
        h.pct_note = True
        d.log(f"battery reads {h.pct:.0f} % at take-off (the swap is not visible to the autopilot): real-battery failsafe off for this flight, timer only")


def launch_ok(d):
    h = d.health
    if not d.s.failsafes:
        return True
    return (h.nav is None or h.nav >= NAV_GPS) and h.rc is not False and not h.crashed


def check(d, now):
    s, h = d.s, d.health
    if not s.failsafes:
        return
    st = d.state
    if st not in AIRBORNE or st == DEAD:
        return
    if d.armed and d.pos[2] > 2.0:
        bad = h.tilt > s.crash_tilt_deg or (h.vz < -s.crash_sink_ms and st != EMERG)
        if bad:
            h.crash_t = now if h.crash_t is None else h.crash_t
            if now - h.crash_t >= s.crash_confirm_s:
                why = f"tilt {h.tilt:.0f} deg" if h.tilt > s.crash_tilt_deg else f"falling at {-h.vz:.1f} m/s"
                crash(d, now, f"motor or ESC failure ({why})")
                return
        else:
            h.crash_t = None
    if not h.fc:
        crash(d, now, f"flight controller silent for {s.fc_silent_s:.0f} s")
        return
    if h.pct is not None and h.pct0 is not None and h.pct <= s.batt_crit_pct and st not in (EMERG, FINAL):
        if not h.crit_note:
            h.crit_note = True
            d.log(f"battery critical at {h.pct:.0f} %: landing where it is")
        d.hard_stops += 1
        d.set_state(EMERG, "battery failsafe: critical")
        return
    if h.nav == NAV_NONE and st not in (EMERG, DEAD, NAVLOST, FINAL) and d.pos[2] > 2.0:
        h.nav_lost_t = now
        h.nav_back_t = None
        h.climb_to = d.pos[2] + s.nav_climb_m
        d.set_state(NAVLOST, f"all navigation lost: climbing {s.nav_climb_m:.0f} m to {h.climb_to:.0f} m and holding")
        return
    elif h.nav == NAV_VISION and st not in NO_ACTION and st not in RETURNING:
        d.nav_home = True
        d.start_leave("GPS lost: going home on vision")
        return
    if h.rc_bad_t is not None and now - h.rc_bad_t >= s.rc_lost_s and st not in NO_ACTION and st not in RETURNING:
        h.rc_home = True
        d.start_leave(f"RC failsafe: no RC for {now - h.rc_bad_t:.0f} s, going home")
        return


def fly_navlost(d, now):
    s, h = d.s, d.health
    d.setpoint = {"mode": "climb", "z": h.climb_to}
    if h.nav is not None and h.nav >= NAV_VISION:
        h.nav_back_t = now if h.nav_back_t is None else h.nav_back_t
        if now - h.nav_back_t >= s.nav_back_s:
            d.nav_home = True
            d.start_leave(f"navigation back on {NAV_NAMES[h.nav]} after {now - h.nav_lost_t:.0f} s: going home")
            return
    else:
        h.nav_back_t = None
    if now - h.nav_lost_t >= s.nav_lost_land_s:
        d.set_state(EMERG, f"navigation lost for {s.nav_lost_land_s:.0f} s: landing where it is")


def crash(d, now, why):
    h = d.health
    h.crashed = True
    d.faulty = True
    d.ready = False
    d.set_state(DEAD, f"crash: {why}; motors cut, telling the swarm")
    d.setpoint = {"mode": "kill"}


def fly_dead(d, now):
    d.setpoint = {"mode": "kill"} if d.armed else {"mode": "idle"}
