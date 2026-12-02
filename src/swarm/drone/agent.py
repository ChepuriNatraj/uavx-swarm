import collections
import json
import math
import os
import select
import socket
import struct
import sys
import threading
import time
import traceback
from pathlib import Path

from pymavlink import mavutil

from .drone import Drone
from .camgeom import PoseHistory, ground_point
from ..common.iolog import Writer
from ..common.runtime import load_runtime
from ..common.states import AIRBORNE, LANDED, PAD, STATE_NAMES

PORT = int(os.environ.get("SWARM_RADIO_PORT", "47800"))
INDEX = int(os.environ.get("AGENT_INDEX", "0"))
NODE = INDEX + 1
RUN_DIR = Path(os.environ.get("SWARM_RUN_DIR", "."))
FAULT = os.environ.get("AGENT_FAULT", "")
HFOV_RAD = 2.0
CAM_FIXED = False
CAMERAS = {"iris_cam3wide_fixed": {"hfov": math.radians(102.0), "fixed": True}}
FRAME_MAX_AGE_S = float(os.environ.get("AGENT_FRAME_MAX_AGE_S", "1.5"))
CAM_MAX_ALT = float(os.environ.get("AGENT_CAM_MAX_ALT", "28"))
CONFIRM_FRAMES = 3
BURST_GAP_S = 3.0
N_MARKERS = 10
MAP_SPACING_M = float(os.environ.get("AGENT_MAP_SPACING_M", "0"))
MAP_JPEG_QUALITY = int(os.environ.get("AGENT_MAP_JPEG_QUALITY", "80"))
GCS_SYSID = 255
SIM_FAULTS = {
    "gps": [("SIM_GPS1_ENABLE", 0, 1)],
    "rc": [("SIM_RC_FAIL", 1, 0)],
}


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.north = None
        self.east = None
        self.alt = None
        self.yaw = None
        self.roll = 0.0
        self.pitch = 0.0
        self.boot_ms = None
        self.armed = False
        self.mode = ""
        self.texts = []
        self.clock = None
        self.history = PoseHistory()
        self.vz = 0.0
        self.gps_fix = None
        self.ekf_flags = None
        self.batt_pct = None
        self.rc_ok = None
        self.hb_clock = None

    def snapshot(self):
        with self.lock:
            return (self.north, self.east, self.alt, self.yaw, self.boot_ms, self.armed, self.mode)

    def pose(self):
        with self.lock:
            return (self.north, self.east, self.alt, self.roll, self.pitch, self.yaw)

    def health(self, fc_silent_s):
        with self.lock:
            fc = self.hb_clock is None or self.clock is None or self.clock - self.hb_clock < fc_silent_s
            return {"nav": nav_level(self.gps_fix, self.ekf_flags), "rc": self.rc_ok, "batt_pct": self.batt_pct, "fc": fc,
                    "tilt": math.degrees(max(abs(self.roll or 0.0), abs(self.pitch or 0.0))), "vz": self.vz}


def nav_level(fix, flags):
    if fix is None:
        return None
    pos_ok = flags is None or (bool(flags & mavutil.mavlink.EKF_POS_HORIZ_ABS) and not flags & mavutil.mavlink.EKF_CONST_POS_MODE)
    if not pos_ok:
        return 0
    if fix >= 5:
        return 3
    if fix >= 3:
        return 2
    return 1 if flags is not None else 0


class Link:
    def __init__(self, endpoint, sysid, state):
        self.sysid = sysid
        self.state = state
        self.link = mavutil.mavlink_connection(endpoint, source_system=GCS_SYSID)
        self.link.wait_heartbeat(timeout=180)
        self.comp = self.link.target_component or 1
        self.alive = True
        self.silent = False
        self.send_lock = threading.Lock()
        self.params = {}
        for msg_id in (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE):
            self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 100000)
        for msg_id in (mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT):
            self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 500000)
        self.overriding = False
        threading.Thread(target=self.reader, daemon=True).start()

    def reader(self):
        while self.alive:
            try:
                msg = self.link.recv_match(blocking=True, timeout=1.0)
            except Exception:
                time.sleep(0.2)
                continue
            if msg is None:
                continue
            kind = msg.get_type()
            with self.state.lock:
                if kind == "LOCAL_POSITION_NED":
                    self.state.north = msg.x
                    self.state.east = msg.y
                    self.state.alt = -msg.z
                    self.state.vz = -msg.vz
                    self.state.boot_ms = msg.time_boot_ms
                    if self.state.yaw is not None:
                        self.state.history.add(self.state.clock, (msg.x, msg.y, -msg.z, self.state.roll, self.state.pitch, self.state.yaw))
                elif kind == "ATTITUDE":
                    self.state.yaw = msg.yaw
                    self.state.roll = msg.roll
                    self.state.pitch = msg.pitch
                elif kind == "HEARTBEAT" and msg.get_srcSystem() == self.sysid:
                    self.state.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self.state.mode = mavutil.mode_string_v10(msg)
                    self.state.hb_clock = self.state.clock
                elif kind == "GPS_RAW_INT":
                    self.state.gps_fix = msg.fix_type
                elif kind == "EKF_STATUS_REPORT":
                    self.state.ekf_flags = msg.flags
                elif kind == "SYS_STATUS":
                    self.state.batt_pct = None if msg.battery_remaining < 0 else float(msg.battery_remaining)
                    rc_bit = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_RC_RECEIVER
                    if msg.onboard_control_sensors_present & rc_bit and msg.onboard_control_sensors_enabled & rc_bit:
                        self.state.rc_ok = bool(msg.onboard_control_sensors_health & rc_bit)
                    else:
                        self.state.rc_ok = None
                elif kind == "STATUSTEXT":
                    self.state.texts.append(msg.text)
                elif kind == "PARAM_VALUE":
                    self.params[msg.param_id] = msg.param_value

    def heartbeat(self):
        if self.silent:
            return
        with self.send_lock:
            self.link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def command(self, cmd, *params):
        if self.silent:
            return
        p = list(params) + [0] * (7 - len(params))
        with self.send_lock:
            self.link.mav.command_long_send(self.sysid, self.comp, cmd, 0, *p)

    def set_param(self, name, value):
        with self.send_lock:
            self.link.mav.param_set_send(self.sysid, self.comp, name.encode(), float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    def set_mode(self, name):
        if self.silent:
            return
        with self.send_lock:
            self.link.set_mode(self.link.mode_mapping()[name])

    def goto(self, east, north, alt, ve=0.0, vn=0.0):
        if self.silent:
            return
        if abs(ve) > 0.05 or abs(vn) > 0.05:
            mask = 0b0000110111000000
        else:
            mask = 0b0000110111111000
        with self.send_lock:
            self.link.mav.set_position_target_local_ned_send(0, self.sysid, self.comp, mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask, north, east, -alt, vn, ve, 0, 0, 0, 0, 0, 0)

    def rc_throttle(self, pwm):
        if self.silent:
            return
        self.overriding = True
        with self.send_lock:
            self.link.mav.rc_channels_override_send(self.sysid, self.comp, 1500, 1500, int(pwm), 1500, 65535, 65535, 65535, 65535)

    def rc_release(self):
        if not self.overriding:
            return
        self.overriding = False
        with self.send_lock:
            self.link.mav.rc_channels_override_send(self.sysid, self.comp, 0, 0, 0, 0, 0, 0, 0, 0)

    def camera_down(self):
        self.command(mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL, -90, 0, 0, 0, 0, 0, mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)

    def force_disarm(self):
        p = [0, 21196, 0, 0, 0, 0, 0]
        with self.send_lock:
            self.link.mav.command_long_send(self.sysid, self.comp, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, *p)


def make_camera(topic, state, out_dir, queue, writer, log):
    import cv2
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image

    class Camera(Node):
        def __init__(self):
            super().__init__(f"swarm_camera_{INDEX}")
            self.frames = 0
            self.map_last = None
            self.sightings = {}
            self.reported = set()
            dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            params = cv2.aruco.DetectorParameters()
            params.minMarkerPerimeterRate = 0.02
            params.adaptiveThreshWinSizeMin = 3
            params.adaptiveThreshWinSizeMax = 23
            params.adaptiveThreshWinSizeStep = 4
            self.detector = cv2.aruco.ArucoDetector(dictionary, params)
            camera_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=50) if os.environ.get("AGENT_CAMERA_RELIABLE", "1") == "1" else qos_profile_sensor_data
            self.pending = collections.deque(maxlen=15)
            self.stale_drops = 0
            self.pose_fallbacks = 0
            self.proj_fallbacks = 0
            self.pending_cv = threading.Condition()
            self.create_subscription(Image, topic, self.enqueue, camera_qos)
            threading.Thread(target=self.work, daemon=True).start()
            self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)

        def enqueue(self, msg):
            with self.pending_cv:
                self.pending.append((msg, state.pose()))
                self.pending_cv.notify()

        def work(self):
            while True:
                with self.pending_cv:
                    while not self.pending:
                        self.pending_cv.wait()
                    msg, pose = self.pending.popleft()
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if state.clock is not None and state.clock - stamp > FRAME_MAX_AGE_S:
                    self.stale_drops += 1
                    continue
                try:
                    self.on_image(msg, pose)
                except Exception:
                    traceback.print_exc()

        def on_clock(self, msg):
            state.clock = msg.clock.sec + msg.clock.nanosec * 1e-9

        def on_image(self, msg, pose=None):
            self.frames += 1
            img_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            timed = state.history.at(img_t)
            if timed is None:
                self.pose_fallbacks += 1
                timed = pose if pose is not None else state.pose()
            north, east, alt, roll, pitch, yaw = timed
            if not CAM_FIXED:
                roll = pitch = 0.0
            if north is None or alt is None or yaw is None or alt < 5.0 or alt > CAM_MAX_ALT:
                return
            channels = len(msg.data) // (msg.width * msg.height)
            frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, channels)
            if msg.encoding.startswith("rgb"):
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if self.frames % 400 == 0:
                ok_frame, buf = cv2.imencode(".jpg", frame)
                if ok_frame:
                    writer.blob(out_dir / "images" / f"frame_{self.frames:05d}.jpg", buf.tobytes())
            if MAP_SPACING_M > 0 and (self.map_last is None or math.hypot(north - self.map_last[0], east - self.map_last[1]) >= MAP_SPACING_M):
                ok_map, buf_map = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, MAP_JPEG_QUALITY])
                if ok_map:
                    self.map_last = (north, east)
                    map_name = f"map_{self.frames:06d}.jpg"
                    map_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                    writer.blob(out_dir / "map" / map_name, buf_map.tobytes())
                    writer.row(out_dir / "map_frames.csv", [map_name, f"{map_stamp:.2f}", f"{north:.2f}", f"{east:.2f}", f"{alt:.2f}", f"{math.degrees(yaw):.2f}", msg.width, msg.height])
            corners, ids, _ = self.detector.detectMarkers(gray)
            if ids is None:
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            for quad, marker in zip(corners, ids.flatten()):
                marker = int(marker)
                if marker < 0 or marker >= N_MARKERS:
                    continue
                pts = quad.reshape(4, 2)
                u, v = pts.mean(axis=0)
                side = float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))
                hit = ground_point(north, east, alt, roll, pitch, yaw, u, v, msg.width, msg.height, HFOV_RAD)
                if hit is None:
                    self.proj_fallbacks += 1
                    hit = ground_point(north, east, alt, 0.0, 0.0, yaw, u, v, msg.width, msg.height, HFOV_RAD, max_off_nadir=math.radians(89.0))
                if hit is None:
                    continue
                est_north, est_east = hit
                writer.row(out_dir / "detections.csv", [f"{stamp:.2f}", marker, f"{u:.1f}", f"{v:.1f}", f"{side:.1f}", f"{north:.2f}", f"{east:.2f}", f"{alt:.2f}", f"{math.degrees(yaw):.1f}", f"{est_east:.2f}", f"{est_north:.2f}", f"{math.degrees(roll):.2f}", f"{math.degrees(pitch):.2f}"])
                seen = self.sightings.setdefault(marker, {"first": stamp, "last": stamp, "n": 0, "east": [], "north": []})
                if marker not in self.reported and stamp - seen["last"] > BURST_GAP_S:
                    seen.update(first=stamp, n=0, east=[], north=[])
                seen["last"] = stamp
                seen["n"] += 1
                seen["east"].append(est_east)
                seen["north"].append(est_north)
                if seen["n"] == 1:
                    log(f"marker {marker} first seen, {side:.0f} px wide, near x={est_east:.0f} y={est_north:.0f}")
                if seen["n"] >= CONFIRM_FRAMES and marker not in self.reported:
                    half = int(max(24, min(120, side * 0.9)))
                    cx, cy = int(round(u)), int(round(v))
                    x0, y0 = max(0, cx - half), max(0, cy - half)
                    crop = gray[y0:min(msg.height, cy + half), x0:min(msg.width, cx + half)]
                    thumb = cv2.resize(crop, (48, 48), interpolation=cv2.INTER_AREA)
                    ok, jpg = cv2.imencode(".jpg", thumb, [cv2.IMWRITE_JPEG_QUALITY, 55])
                    if not ok or len(jpg) == 0:
                        continue
                    queue.append({"marker": marker, "x": float(np.median(seen["east"])), "y": float(np.median(seen["north"])), "t": seen["first"], "t_confirm": stamp, "t_first": seen["first"], "image": jpg.tobytes()})
                    self.reported.add(marker)
                    try:
                        shot = frame.copy()
                        cv2.aruco.drawDetectedMarkers(shot, [quad], np.array([[marker]]))
                        ok_shot, png = cv2.imencode(".png", shot)
                        if ok_shot:
                            writer.blob(out_dir / "images" / f"marker_{marker}.png", png.tobytes())
                        writer.blob(out_dir / "images" / f"marker_{marker}_thumb.jpg", jpg.tobytes())
                    except Exception:
                        traceback.print_exc()

    rclpy.init()
    camera = Camera()
    threading.Thread(target=rclpy.spin, args=(camera,), daemon=True).start()
    return camera


def main():
    settings, geometry, manifest = load_runtime()
    global N_MARKERS, CAM_MAX_ALT, HFOV_RAD, CAM_FIXED
    N_MARKERS = settings.n_sites
    if "AGENT_CAM_MAX_ALT" not in os.environ:
        CAM_MAX_ALT = max(28.0, settings.alt + 12.0)
    vehicle = manifest["vehicles"][INDEX]
    cam = CAMERAS.get(vehicle.get("type", ""))
    if cam is None and "fixed" in vehicle.get("type", ""):
        raise SystemExit(f"no camera calibration for fixed-camera vehicle type {vehicle.get('type')}")
    if cam is not None:
        HFOV_RAD, CAM_FIXED = cam["hfov"], cam["fixed"]
    if os.environ.get("AGENT_CAM_HFOV_DEG"):
        HFOV_RAD = math.radians(float(os.environ["AGENT_CAM_HFOV_DEG"]))
    if os.environ.get("AGENT_CAM_FIXED"):
        CAM_FIXED = os.environ["AGENT_CAM_FIXED"] == "1"
    out_dir = RUN_DIR / f"drone_{NODE}"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "images").mkdir(exist_ok=True)
    if MAP_SPACING_M > 0:
        (out_dir / "map").mkdir(exist_ok=True)
    writer = Writer(f"agent{NODE}-io")
    events_path = out_dir / "events.log"
    flight_path = out_dir / "flight.csv"
    reports_path = out_dir / "reports.jsonl"
    writer.row(flight_path, ["sim_s", "wall_s", "east_m", "north_m", "alt_m", "yaw_deg", "mode", "armed", "state", "battery_left_s", "hops", "connected", "rep"])
    writer.row(out_dir / "detections.csv", ["stamp_s", "marker_id", "u_px", "v_px", "side_px", "north_m", "east_m", "alt_m", "yaw_deg", "est_x_east_m", "est_y_north_m", "roll_deg", "pitch_deg"])
    if MAP_SPACING_M > 0:
        writer.row(out_dir / "map_frames.csv", ["file", "stamp_s", "north_m", "east_m", "alt_m", "yaw_deg", "width_px", "height_px"])
    state = State()
    clock = {"t": 0.0}

    def log(text):
        line = f"{clock['t']:9.2f}  d{NODE}  {text}\n"
        writer.line(events_path, line)
        writer.stdout(line)

    drone = Link(vehicle["endpoints"]["mavlink"], vehicle["sysid"], state)
    queue = []
    topic = [s for s in vehicle["capabilities"]["sensors"] if s["kind"] == "camera.rgb"][0]["ros"]["topic"]
    camera = make_camera(topic, state, out_dir, queue, writer, log)
    pad = settings.pads[INDEX]
    brain = Drone(NODE, settings, geometry, pad)
    brain.ready = False
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 << 20)
    sock.bind(("127.0.0.1", 0))
    radio = ("127.0.0.1", PORT)
    fault = None
    if FAULT:
        parts = FAULT.split(":")
        fault = {"kind": parts[0], "at": float(parts[1]) if len(parts) > 1 else 0.0, "until": float(parts[2]) if len(parts) > 2 else None, "done": False}

    while state.snapshot()[0] is None or state.clock is None:
        drone.heartbeat()
        time.sleep(0.2)
    clock["t"] = state.clock
    log(f"connected to {vehicle['name']} ({vehicle.get('type', '?')}, camera HFOV {math.degrees(HFOV_RAD):.1f} deg, {'fixed mount' if CAM_FIXED else 'gimbal'}); pad x={pad[0]:.0f} y={pad[1]:.0f}; plan {json.dumps(geometry.summary())}")
    wanted = {"FS_GCS_ENABLE": 5.0, "WP_SPD": settings.speed}
    if settings.failsafes:
        wanted["FS_EKF_ACTION"] = 2.0
    for name, value in json.loads(os.environ.get("SWARM_AP_PARAMS", "{}")).items():
        wanted[name] = float(value)
    for _ in range(20):
        for name, value in wanted.items():
            drone.set_param(name, value)
        drone.heartbeat()
        time.sleep(1.0)
        if all(abs(drone.params.get(n, -999) - v) < 0.05 for n, v in wanted.items()):
            break
    log("autopilot settings read back: " + ", ".join(f"{n}={drone.params.get(n)}" for n in wanted))
    ready = False
    for attempt in range(900):
        drone.set_mode("GUIDED")
        drone.heartbeat()
        time.sleep(0.5)
        drone.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        time.sleep(1.5)
        if state.snapshot()[5]:
            ready = True
            break
    if not ready:
        log("could not arm: " + " | ".join(state.texts[-5:]))
    else:
        drone.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        log(f"autopilot ready after {attempt + 1} arming tries; waiting on the pad for the tower")
    brain.ready = ready
    brain.faulty = not ready

    last_step = -1.0
    last_pos_wall = 0.0
    last_cmd = {"mode": "", "wall": 0.0, "key": None}
    seen_events = 0
    silent_radio = False
    killed = False
    ground_alt = state.snapshot()[2] or 0.0
    took_off_wall = None
    wall0 = time.time()
    wall_limit = float(os.environ.get("AGENT_WALL_LIMIT_S", "86400"))
    stall = {"t": time.time(), "boot": state.snapshot()[4]}
    stall_wall_s = float(os.environ.get("AGENT_STALL_WALL_S", "25"))
    stall_sim_s = float(os.environ.get("AGENT_STALL_SIM_S", "8"))
    done = {"v": False}

    def watchdog():
        while not done["v"]:
            time.sleep(0.5)
            drone.heartbeat()
            snap = state.snapshot()
            wall_gap = time.time() - stall["t"]
            boot_now, boot_then = snap[4], stall["boot"]
            sim_gap = (boot_now - boot_then) / 1000.0 if boot_now is not None and boot_then is not None else 0.0
            if wall_gap > stall_wall_s and sim_gap > stall_sim_s and snap[5] and (snap[2] or 0) > 1.0 and not killed:
                log(f"watchdog: main loop stalled for {wall_gap:.0f} s wall and {sim_gap:.1f} s sim; landing where it is")
                for _ in range(600):
                    drone.set_mode("LAND")
                    time.sleep(0.5)
                    if not state.snapshot()[5]:
                        break
                writer.drain(30.0)
                os._exit(4)

    threading.Thread(target=watchdog, daemon=True).start()

    def apply(sp):
        wall = time.time()
        mode = sp.get("mode", "idle")
        north, east, alt, yaw, boot_ms, armed, ap_mode = state.snapshot()
        key = (mode, round(sp.get("x", 0.0), 1), round(sp.get("y", 0.0), 1), round(sp.get("z", 0.0), 1), round(sp.get("vx", 0.0), 1), round(sp.get("vy", 0.0), 1))
        if mode != "climb":
            drone.rc_release()
        if mode == "idle":
            return
        if mode == "climb":
            if not armed:
                return
            if wall - last_cmd["wall"] >= 0.2 or last_cmd["mode"] != "climb":
                if ap_mode != "ALT_HOLD" and (last_cmd["mode"] != "climb" or wall - last_cmd.get("mode_wall", 0.0) >= 1.0):
                    last_cmd["mode_wall"] = wall
                    drone.set_mode("ALT_HOLD")
                last_cmd.update(mode="climb", wall=wall, key=key)
                drone.rc_throttle(1500 + max(-150.0, min(250.0, 60.0 * (sp["z"] - (alt - ground_alt)))))
            return
        if mode == "kill":
            if armed and (wall - last_cmd["wall"] >= 1.0 or last_cmd["mode"] != "kill"):
                last_cmd.update(mode="kill", wall=wall, key=key)
                drone.force_disarm()
            return
        if mode == "takeoff":
            if wall - last_cmd["wall"] < 1.5 and last_cmd["mode"] == "takeoff":
                return
            last_cmd.update(mode="takeoff", wall=wall)
            if not armed:
                drone.set_mode("GUIDED")
                drone.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            elif alt - ground_alt < sp["z"] - 1.5:
                if ap_mode != "GUIDED":
                    drone.set_mode("GUIDED")
                drone.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, sp["z"])
            return
        if mode == "goto":
            if key == last_cmd["key"] and wall - last_cmd["wall"] < 0.5:
                return
            if ap_mode != "GUIDED" and armed:
                drone.set_mode("GUIDED")
            last_cmd.update(mode="goto", wall=wall, key=key)
            drone.goto(sp["x"], sp["y"], sp["z"] + ground_alt * 0.0, sp.get("vx", 0.0), sp.get("vy", 0.0))
            return
        if mode == "land":
            if wall - last_cmd["wall"] < 1.0 and last_cmd["mode"] == "land":
                return
            last_cmd.update(mode="land", wall=wall)
            if armed and ap_mode != "LAND":
                drone.set_mode("LAND")

    code = 0
    try:
        while True:
            wall = time.time()
            north, east, alt, yaw, boot_ms, armed, ap_mode = state.snapshot()
            stall["t"] = wall
            stall["boot"] = boot_ms
            now = state.clock
            clock["t"] = now
            frames = []
            ready_socks, _, _ = select.select([sock], [], [], 0.03)
            if ready_socks:
                for _ in range(300):
                    try:
                        data, _ = sock.recvfrom(65535, socket.MSG_DONTWAIT)
                    except BlockingIOError:
                        break
                    if data[:1] == b"F" and not silent_radio:
                        frames.append(data[1:])
                    elif data[:1] == b"R" and len(data) >= 5:
                        brain.on_range_notice(now, struct.unpack("<f", data[1:5])[0])
                    elif data[:1] == b"K" and not killed:
                        killed = True
                        log("kill order received: forced disarm")
                        drone.force_disarm()
                        drone.silent = True
            if killed:
                kill_wall = time.time()
                while time.time() - kill_wall < 40:
                    n2, e2, a2 = state.snapshot()[0:3]
                    writer.row(flight_path, [f"{state.clock:.2f}", f"{time.time():.2f}", f"{e2:.2f}", f"{n2:.2f}", f"{a2:.2f}", "", state.snapshot()[6], int(state.snapshot()[5]), "killed", "", "", "", ""])
                    time.sleep(0.2)
                log(f"after the kill: armed={state.snapshot()[5]} altitude={state.snapshot()[2]:.1f} m")
                code = 5
                break
            if wall - last_pos_wall >= 0.1 and not silent_radio:
                last_pos_wall = wall
                sock.sendto(b"P" + struct.pack("<Bdfff", NODE, now, east, north, max(0.0, alt)), radio)
            if now - last_step < 0.08 and not frames:
                continue
            last_step = now
            dets = []
            while queue:
                d = queue.pop(0)
                dets.append(d)
                writer.line(reports_path, json.dumps({k: v for k, v in d.items() if k != "image"} | {"image_bytes": len(d["image"]), "detected_by": NODE}) + "\n")
            tel = {"x": east, "y": north, "z": max(0.0, alt - 0.0), "armed": armed}
            if settings.failsafes:
                tel.update(state.health(settings.fc_silent_s))
            sp, out = brain.step(now, tel, frames, dets)
            apply(sp)
            if brain.state in AIRBORNE and took_off_wall is None and alt > 3.0:
                took_off_wall = wall
                if not CAM_FIXED:
                    drone.camera_down()
            if brain.state in (PAD, LANDED):
                took_off_wall = None
            if not silent_radio:
                for msg in out:
                    sock.sendto(b"F" + bytes([NODE]) + brain.encode(msg), radio)
            while seen_events < len(brain.events):
                t, _, text = brain.events[seen_events]
                seen_events += 1
                log(text)
            writer.row(flight_path, [f"{now:.2f}", f"{wall:.2f}", f"{east:.2f}", f"{north:.2f}", f"{alt:.2f}", f"{math.degrees(yaw or 0.0):.1f}", ap_mode, int(armed), STATE_NAMES[brain.state], f"{brain.battery_left(now):.0f}", brain.hops, int(brain.connected(now)), brain.rep])
            if fault and not fault["done"] and brain.takeoff_t is not None and now - brain.takeoff_t >= fault["at"]:
                fault["done"] = True
                log(f"injected fault: {fault['kind']}")
                if fault["kind"] == "disarm":
                    killed = True
                    drone.force_disarm()
                    drone.silent = True
                    sock.sendto(b"C" + json.dumps({"dead": NODE}).encode(), radio)
                elif fault["kind"] == "exit":
                    os._exit(3)
                elif fault["kind"] == "freeze":
                    while True:
                        time.sleep(3600)
                elif fault["kind"] == "mute":
                    silent_radio = True
                    fault["unmute_at"] = None if fault["until"] is None else brain.takeoff_t + fault["until"]
                elif fault["kind"] in SIM_FAULTS:
                    for name, on, off in SIM_FAULTS[fault["kind"]]:
                        drone.set_param(name, on)
                    fault["clear_at"] = None if fault["until"] is None else brain.takeoff_t + fault["until"]
                elif fault["kind"] == "motor":
                    drone.force_disarm()
            if fault and fault.get("clear_at") is not None and now >= fault["clear_at"]:
                fault["clear_at"] = None
                for name, on, off in SIM_FAULTS[fault["kind"]]:
                    drone.set_param(name, off)
                log(f"injected fault cleared: {fault['kind']}")
            if silent_radio and fault and fault.get("unmute_at") is not None and now >= fault["unmute_at"]:
                silent_radio = False
                log("radio back on")
            if wall - wall0 > wall_limit:
                log("wall time limit reached")
                code = 7
                break
            if os.path.exists(RUN_DIR / "stop") and brain.state in (PAD, LANDED):
                break
    except Exception:
        log("agent error: " + traceback.format_exc().splitlines()[-1])
        traceback.print_exc()
        code = 6
        if state.snapshot()[5] and (state.snapshot()[2] or 0) > 1.0:
            for _ in range(600):
                drone.set_mode("LAND")
                drone.heartbeat()
                time.sleep(0.5)
                if not state.snapshot()[5]:
                    break
    north, east, alt = state.snapshot()[0:3]
    summary = {
        "node": NODE, "vehicle": vehicle["name"], "pad": list(pad), "final_state": STATE_NAMES[brain.state], "final_position": [round(east, 2), round(north, 2), round(alt, 2)],
        "final_distance_from_pad_m": round(math.hypot(east - pad[0], north - pad[1]), 2), "final_armed": bool(state.snapshot()[5]), "flights": brain.flights, "longest_flight_s": round(brain.max_flight_s, 1),
        "hard_stops": brain.hard_stops, "camera_frames": camera.frames, "camera_stale_drops": camera.stale_drops, "camera_pose_fallbacks": camera.pose_fallbacks, "camera_projection_fallbacks": camera.proj_fallbacks, "detected": sorted(brain.detected), "rx_ok": brain.rx_ok, "rx_bad": brain.rx_bad, "fault": FAULT, "exit_code": code, "params": {k: drone.params.get(k) for k in wanted},
        "wall_min": round((time.time() - wall0) / 60, 1), "io": writer.stats(),
    }
    writer.replace(out_dir / "summary.json", json.dumps(summary, indent=1))
    log(f"agent done, code {code}")
    done["v"] = True
    writer.drain(120.0)
    return code


if __name__ == "__main__":
    result = main()
    sys.stdout.flush()
    os._exit(result if isinstance(result, int) else 0)
