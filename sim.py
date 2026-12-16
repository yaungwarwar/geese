"""SITL + MAVLink helpers for the Geese demo (used by geese_ctl.py and test_geese.py).

One connection, no threads: every wait goes through Vehicle.pump(), which reads messages and sends a
GCS heartbeat 10x per second (otherwise FS_GCS_ENABLE would see "link lost" and send the drone home).
"""
import math
import os
import subprocess
import time
from pathlib import Path

from pymavlink import mavutil

import factory

HERE = Path(__file__).resolve().parent


def find_ardupilot():
    """$ARDUPILOT, else an ardupilot/ folder next to this folder or any parent folder, else ~/ardupilot."""
    if os.environ.get("ARDUPILOT"):
        return Path(os.environ["ARDUPILOT"])
    for parent in HERE.parents:
        if (parent / "ardupilot" / "Tools" / "autotest").is_dir():
            return parent / "ardupilot"
    return Path.home() / "ardupilot"


ARDUPILOT = find_ardupilot()
MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9,
         "GEESE": 101}
MODE_NAMES = {v: k for k, v in MODES.items()}


def start_sitl(rundir, speedup=1, overrides=None, wipe=True):
    """Start ArduCopter SITL in rundir (scripts/ linked there). Ports: 5760 (us), 5762 / 5763 (Mission Planner)."""
    rundir = Path(rundir)
    rundir.mkdir(parents=True, exist_ok=True)
    link = rundir / "scripts"
    if not link.exists():
        link.symlink_to(HERE / "scripts")
    over = rundir / "override.parm"
    over.write_text("".join(f"{k} {v}\n" for k, v in (overrides or {}).items()))
    defaults = ",".join(str(p) for p in (ARDUPILOT / "Tools/autotest/default_params/copter.parm",
                                         HERE / "geese.parm", over))
    binary = ARDUPILOT / "build/sitl/bin/arducopter"
    if not binary.exists():
        raise SystemExit(f"No SITL binary at {binary}. Build it (./waf configure --board sitl && ./waf copter) "
                         "or set ARDUPILOT=/path/to/ardupilot")
    cmd = [str(binary), "--model", "quad", "-I0", "--speedup", str(speedup),
           "--home", factory.HOME_ARG, "--defaults", defaults]
    if wipe:
        cmd.append("--wipe")
    log = open(rundir / "sitl.log", "w")
    proc = subprocess.Popen(cmd, cwd=rundir, stdout=log, stderr=subprocess.STDOUT)
    time.sleep(1.0)
    return proc


def ne_of(lat, lon):
    lat0, lon0 = factory.HOME[0], factory.HOME[1]
    n = math.radians(lat - lat0) * 6378137.0
    e = math.radians(lon - lon0) * 6378137.0 * math.cos(math.radians(lat0))
    return n, e


class Vehicle:
    def __init__(self, conn="tcp:127.0.0.1:5760", log=print):
        self.log = log
        for _ in range(30):
            try:
                self.m = mavutil.mavlink_connection(conn, source_system=255, source_component=190)
                break
            except OSError:
                time.sleep(0.5)
        else:
            raise SystemExit(f"cannot connect to {conn}")
        self.last_hb = 0.0
        self.rc = None               # {channel: pwm} sent as RC override 10x per second (a pilot's sticks)
        self.mode = None
        self.armed = False
        self.t = 0.0                 # simulated time, s (from GLOBAL_POSITION_INT)
        self.n = self.e = self.alt = 0.0
        self.used_mah = 0.0
        self.remaining_pct = None
        self.seq = None
        self.photos = 0
        self.photo_ne = []           # where the photos were taken (n, e)
        self.texts = []              # (t, text)
        self.track = []              # (t, n, e, alt, mode, used_mah)
        self.wait(lambda: self.mode is not None, 60, "heartbeat")
        self.sysid = self.m.target_system
        for msg_id, hz in ((mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10),
                           (mavutil.mavlink.MAVLINK_MSG_ID_BATTERY_STATUS, 2),
                           (mavutil.mavlink.MAVLINK_MSG_ID_MISSION_CURRENT, 2)):
            self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, int(1e6 / hz))

    # ------------------------------------------------------------------ receive
    def pump(self, timeout=0.05):
        now = time.time()
        if now - self.last_hb > 0.1:
            self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            if self.rc:
                ch = [self.rc.get(i, 0) for i in range(1, 9)]   # 0 = not overridden
                self.m.mav.rc_channels_override_send(self.m.target_system or 1, 1, *ch)
            self.last_hb = now
        msg = self.m.recv_match(blocking=True, timeout=timeout)
        while msg is not None:
            self._handle(msg)
            msg = self.m.recv_match(blocking=False)

    def _handle(self, msg):
        t = msg.get_type()
        if t == "HEARTBEAT" and msg.get_srcComponent() == 1 and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
            if msg.custom_mode != self.mode and self.mode is not None:
                self.log(f"  [{self.t:6.1f}s] mode {MODE_NAMES.get(self.mode, self.mode)} -> "
                         f"{MODE_NAMES.get(msg.custom_mode, msg.custom_mode)}")
            self.mode = msg.custom_mode
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif t == "GLOBAL_POSITION_INT":
            if msg.lat == 0 and msg.lon == 0:
                return          # no GPS fix yet
            self.t = msg.time_boot_ms / 1000.0
            self.n, self.e = ne_of(msg.lat / 1e7, msg.lon / 1e7)
            self.alt = msg.relative_alt / 1000.0
            self.track.append((self.t, self.n, self.e, self.alt, self.mode, self.used_mah))
        elif t == "BATTERY_STATUS":
            if msg.current_consumed >= 0:
                self.used_mah = msg.current_consumed
            if msg.battery_remaining >= 0:
                self.remaining_pct = msg.battery_remaining
        elif t == "MISSION_CURRENT":
            self.seq = msg.seq
        elif t == "CAMERA_FEEDBACK":
            self.photos += 1
            self.photo_ne.append(ne_of(msg.lat / 1e7, msg.lng / 1e7))
        elif t == "STATUSTEXT":
            self.texts.append((self.t, msg.text))
            self.log(f"  [{self.t:6.1f}s] {msg.text}")

    def wait(self, cond, timeout_wall, what="condition"):
        end = time.time() + timeout_wall
        while time.time() < end:
            self.pump()
            if cond():
                return True
        raise TimeoutError(f"timed out waiting for {what}")

    def wait_sim(self, seconds):
        end = self.t + seconds
        self.wait(lambda: self.t >= end, seconds + 120, f"{seconds} s of sim time")

    def text_seen(self, part, since=0.0):
        return any(part in txt and t >= since for t, txt in self.texts)

    # ------------------------------------------------------------------ send
    def command(self, cmd, *params):
        p = list(params) + [0] * (7 - len(params))
        self.m.mav.command_long_send(self.m.target_system or 1, 1, cmd, 0, *p)

    def set_param(self, name, value, tries=5):
        for _ in range(tries):
            self.m.mav.param_set_send(self.m.target_system, 1, name.encode(), float(value),
                                      mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            end = time.time() + 2
            while time.time() < end:
                msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
                self.pump(0.01)
                if msg and msg.param_id == name and abs(msg.param_value - float(value)) < 1e-3:
                    return
        raise RuntimeError(f"could not set {name}")

    def set_mode(self, name_or_num):
        num = MODES.get(name_or_num, name_or_num)
        for _ in range(10):
            self.m.mav.set_mode_send(self.m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, num)
            try:
                self.wait(lambda: self.mode == num, 2, f"mode {name_or_num}")
                return
            except TimeoutError:
                pass
        raise RuntimeError(f"vehicle refused mode {name_or_num}")

    def arm(self, timeout_wall=90):
        end = time.time() + timeout_wall
        while time.time() < end:
            self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            try:
                self.wait(lambda: self.armed, 2, "arm")
                return
            except TimeoutError:
                pass          # EKF / GPS not ready yet: try again
        raise RuntimeError("could not arm (pre-arm checks?)")

    def upload_mission(self):
        rows = factory.mission_items()
        items = [(16, 0, 0, 0, 0, factory.HOME[0], factory.HOME[1], 0, mavutil.mavlink.MAV_FRAME_GLOBAL)]
        for cmd, p1, p2, p3, p4, n, e, alt in rows:
            if n is None:
                lat = lon = 0.0
            else:
                lat, lon = factory.ne_to_latlon(n, e)
            frame = (mavutil.mavlink.MAV_FRAME_MISSION if cmd == 177
                     else mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)
            items.append((cmd, p1, p2, p3, p4, lat, lon, alt, frame))
        self.m.mav.mission_count_send(self.m.target_system, 1, len(items), 0)
        sent = set()
        end = time.time() + 20
        while time.time() < end:
            msg = self.m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                                    blocking=True, timeout=0.5)
            self.pump(0.01)
            if msg is None:
                continue
            if msg.get_type() == "MISSION_ACK":
                if msg.type == 0 and len(sent) == len(items):
                    return
                raise RuntimeError(f"mission upload failed (ack {msg.type})")
            cmd, p1, p2, p3, p4, lat, lon, alt, frame = items[msg.seq]
            self.m.mav.mission_item_int_send(self.m.target_system, 1, msg.seq, frame, cmd, 0, 1,
                                             p1, p2, p3, p4, int(lat * 1e7), int(lon * 1e7), alt, 0)
            sent.add(msg.seq)
        raise RuntimeError("mission upload timed out")

    def start_patrol(self):
        # boot finished and geese.lua running (mission storage is not ready in the first seconds)
        self.wait(lambda: self.text_seen("GEESE: loaded"), 90, "geese.lua to load")
        self.upload_mission()
        self.arm()
        self.set_mode("AUTO")
        # AUTO starts the TAKEOFF item only after a throttle-up; SITL copter.parm has AUTO_OPTIONS
        # to allow arming/takeoff in AUTO, but send MISSION_START too to be sure
        self.command(mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0)
