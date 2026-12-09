"""LitterVision car dashboard: camera + sensors + drive + servos in one window.

  * Camera   - ESP32 WiFi bridge, TCP 192.168.4.1:8080 (join the "ESP32-BRIDGE" WiFi first).
  * Car      - ESP32-S3 "AI_Car" over Bluetooth LE (drive, servos, distance, MPU-6050).

Both links connect (and reconnect) on their own, so start the dashboard first and power things on later.

Install:  pip install bleak opencv-python pillow numpy
Run:      py dashboard.py
Keys:     Arrow keys / W A S D drive (release to stop), Esc quits. One speed slider sets all wheels.
"""
import asyncio
import json
import math
import queue
import signal
import socket
import statistics
import struct
import os
import subprocess
import sys
import textwrap
import threading
import time
import traceback
import tkinter as tk
from dataclasses import asdict, replace
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk
from tkinter import font as tkfont

import cv2
import numpy as np
from bleak import BleakClient, BleakScanner
from PIL import Image, ImageTk

from helpers.ball_detector import DetectorWorker, draw_detections, summarize
from helpers.ball_delivery import Delivery
from helpers.car_dims import DIMS_FILE, CarDims, load_dims, save_dims
from helpers.goal_area import (Goal, drop_inside_cm, forward, heading_to, in_frame, in_goal, keepout, reading_outside_goal,
                               release_pose, way_round)
from helpers.goal_guard import GoalGuardCar, GoalGuardPlayer
from helpers.travel import RoundingCar
from helpers.fence import body_at, fence_of
from helpers.work_area import LENGTH_CM, WIDTH_CM, WorkArea, inset, load_area_settings, save_area_settings
from helpers.sim_camera import SimCamera, SimDetector
from helpers.sim_clock import SimClock
from helpers.sim_world import SimWorld, overlap
from helpers.gripper_warmup import GripperWarmup
from helpers.front_distance import ARM_REACHED_SHOULDER, GRIPPER_AHEAD_CM, front_distance
from helpers.ball_approach import Approach, BallTracker, Reading, Telemetry
from helpers.camera_calibration import Calibration
from helpers.idle_wheels import IdleWheels
from helpers import wall_markers
from helpers.marker_calibration import MarkerCalibration, draw_marker, find_marker, load_wheels, save_wheels
from helpers.ball_distance import (CALIB_FILE, CalibrationError, DistanceModel, ball_angle_deg, draw_guides, draw_spot_marker, load_model,
                                   save_model, ball_position)
from helpers.elbow_limit import elbow_window
from helpers.floor import Floor, dot_offset, load_zero, save_zero, tilt_words
from helpers.grab_spot import SPOT_FILE, GrabSpot, GrabSpotError, load_spot, save_spot
from helpers.mpu_log import MpuLog
from helpers.path_settings import (RANGES, CHOICES, ASSISTS, BRAKE_CM, ROLL_AHEAD_CM, ROLL_LAG_CM, ROLL_MIN_CM, SPEEDS, SWITCH, TRUSTS,
                                   Odometer, PathSettings, load_settings, save_settings, wheels_disagree)
from helpers.calibration import (SEARCH_NUMBERS, SEARCH_SWITCHES, load_goal, load_motion, load_rails, load_search, load_speed,
                                 MOTION as MOTION_RANGES, save_motion,
                                 save_goal, save_search, save_speed)
from helpers.paths import DATA_DIR, calibration_file, constants_file, data_file
from helpers.search_memory import VIEW_CM, MOVING_NEAR_CM, SearchMemory
from helpers import arena_route
from helpers.arena_site import DROP_MOST_CM, GOAL_RADIUS as ARENA_GOAL_RADIUS, SPACINGS as ARENA_SPACINGS, ArenaSite
from helpers.recorder import DEFAULT_RATE, RATES, FrameRecorder
from helpers.sensor_watch import SensorWatch
from helpers import touchpad
from helpers.moves import (MAX_DRIVE_CM, MAX_REPEATS, MAX_TURN_DEG, MAX_WAIT_S, MOVES_DIR, REPEAT_PAUSE_S, LogTail, MoveFileError,
                   MovePlayer, Readings, RepeatPlayer, arm_step, describe_step, drive_step, front_text, load_move, new_move,
                   save_move, turn_step, validate_move, wait_step, forward_cm)

# ---------------------------------------------------------------- settings
# Camera (ESP32 WiFi bridge)
CAMERA_HOST = "192.168.4.1"
CAMERA_PORT = 8080
CAMERA_WIFI_NAME = "ESP32-BRIDGE"
CAMERA_ROTATE = "none"            # none | cw | ccw | 180   (also selectable in the UI)
CAPTURE_DIR = Path(__file__).resolve().parent / "captures"
RECORD_TEXT, STOP_RECORD_TEXT = "● Record", "■ Stop"
RECORD_DIR = DATA_DIR / "recordings"    # the Record button: one folder of the camera's frames per recording (not kept in git)

# Car (ESP32-S3 over BLE)
CAR_NAME = "AI_Car"
CAR_ADDRESS_FILE = data_file("ai_car_address.txt")   # the car's Bluetooth address, saved after the first connection
CHAR_UUID = "87654321-4321-4321-4321-BA0987654321"           # commands (write)
DISTANCE_CHAR_UUID = "11223344-5566-7788-99AA-BBCCDDEEFF00"  # distance cm, "-1" = no echo
MPU_CHAR_UUID = "22334455-6677-8899-AABB-CCDDEEFF0011"       # "yaw,pitch,roll,gx,gy,gz,ax,ay,az"
ENCODER_CHAR_UUID = "33445566-7788-99AA-BBCC-DDEEFF001122"   # "leftTicks,rightTicks,leftCm,rightCm,leftCm/s,rightCm/s"
SERVO_STATUS_CHAR_UUID = "44556677-8899-AABB-CCDD-EEFF00112233"   # "armV,gripperV,armSagMv,gripperSagMv,armState,gripperState"
TOF_CHAR_UUID = "55667788-99AA-BBCC-DDEE-FF0011223344"        # gripper VL53L0X: mm, "-1" = nothing in range, "NA" = sensor not found
TOF_WAITING = "Gripper: waiting"


def make_client(target, timeout):
    """A BleakClient for the car that reads its services from the car on every connection. Windows otherwise keeps the list it saw
    the first time, and a channel added to the firmware later (the gripper sensor) is then 'not found' until the car is forgotten."""
    return BleakClient(target, timeout=timeout, winrt={"use_cached_services": False})


async def subscribe_all(client, pairs):
    """Subscribe to each (uuid, handler) of the car; one that fails does not stop the others. Returns {uuid: reason} of the failures."""
    failed = {}
    for uuid, handler in pairs:
        try:
            await client.start_notify(uuid, handler)
        except Exception as e:
            failed[uuid] = str(e) or type(e).__name__
    return failed
PICK_MOVE = "pick"                # Collect's moves as chosen when its window opens (Dashboard/moves): the pick-up move ...
RELEASE_MOVE = "release"          # ... and the one it plays to put the ball down after bringing it back
TOF_STALE_S = 1.5                 # no gripper reading for this long = show "no new readings" (the car sends about ten a second)
TOF_NEAR_MM = 80                 # this close or closer = something is in the jaws (picked), as fits the gripper with the 2.5:1 gears. The VL53L0X reads about 30-50 mm for anything closer than its 30 mm blind zone (a 1 cm object read 40)
# The S3's ADC reads a few percent high, so the displayed servo-supply voltage is multiplied by these (arm, gripper).
# To set one: meter voltage / voltage the dashboard shows now (gripper: 5.175 / 5.44 = 0.951).
RAIL_DISPLAY_SCALE = load_rails()                      # (arm, gripper), from calibration/servo_rails.json

SERVO_NAMES = ["Gripper", "Elbow", "Shoulder", "Servo 4"]
SERVO_MIN_ANGLES = [0, 80, 40, 0]         # hard limits: keep in sync with SERVO_ANGLE_MIN / SERVO_ANGLE_MAX in AI_Car.ino (it clamps too)
SERVO_MAX_ANGLES = [180, 180, 170, 180]
SERVO_RANGE_DEFAULT = [(0, 180), (80, 180), (40, 170), (0, 180)]   # each servo slider's range at start-up; adjustable in the UI
SERVO_RANGE_GAP = 5                       # the two ends of the range slider stay at least this far apart
SERVO_DEFAULT_ANGLES = [90, 120, 90, 90]   # keep in sync with SERVO_DEFAULTS in AI_Car.ino (elbow at 90 hits the ultrasonic sensor)
SERVO_CLOSED_ANGLES = [180, 135, 40, 90]    # the "All closed" button: gripper shut, shoulder at 40, elbow as low as it may there
SERVO_OPEN_ANGLES = [0, 100, 150, 90]       # the "All open" button: gripper open, the arm reached down to pick something up
WARMUP_MAX_WAIT_S = 60            # the gripper warm-up: the longest pause between two moves ...
WARMUP_MAX_TIMES = 100            # ... and the most rounds (0 = until it is stopped)
# speeds and waits: calibration/motion.json; what "Edit settings" saved in the simulation is in data/sim/ instead
MOTION = load_motion(calibration_file("motion.json") if calibration_file("motion.json").exists() else None)
Approach.SETTLE_S = MOTION["camera_settle_s"]
SERVO_SPEED = 60                  # default deg/s
SERVO_MEMORY_FILE = data_file("servo_last_angles.json")   # where each servo was left (so a restart starts from there)
CAR_SPEED_DEFAULT = MOTION["drive_speed_pct"]    # wheel speed in percent for driving straight (forward / backward)
CAR_TURN_SPEED_DEFAULT = MOTION["turn_speed_pct"]    # wheel speed in percent for turning on the spot
CAR_SPEED_MIN = 20                # below this the wheels usually stall

# Path map (dead reckoning: gyro heading + wheel-encoder distance; falls back to drive time x speed without encoders)
CM_PER_S_AT_100 = 30.0            # fallback only (no encoder data): car speed at 100% wheel speed - calibrate with "Test drive"
ENCODER_LIVE_S = 1.0              # encoder data older than this is treated as missing
ENCODER_MAX_JUMP_CM = 1000.0      # sanity limit only: a car reboot disconnects BLE, which already resets the baseline.
                                  # (60 cm used to drop real driving when BLE notifications were delayed for ~1 s)
                                  # (if the wheels only hum, the dashboard raises these by itself - stall detection)
ARM_POSE_TOL_DEG = 3              # the servo sliders this close to a pose's angles count as that pose
APPROACH_SLOW_CM = 25.0           # an obstacle nearer than the stop distance, this and the drive: drive slowly, and not further
FAST_BRAKE_CM = 18.0              # during a fast drive, brake when something is nearer than the stop distance and this
SLOW_BRAKE_CM = 6.0               # during a slow drive, look again when something new is nearer than the stop distance and this
MIN_ROOM_CM = 2.0                 # less room than this in front of the stop distance: the car is at the obstacle
CAR_LENGTH_CM, CAR_WIDTH_CM = 34.0, 16.0     # the car with the arm all closed, as drawn on the path map
ARM_BEYOND_SENSOR_CM = 3.0                   # the closed arm's tip is this far in front of the distance sensor
SENSOR_AHEAD_CM = CAR_LENGTH_CM / 2 - ARM_BEYOND_SENSOR_CM      # the sensor, ahead of the point the car turns about
HAND_BRAKE_CM = 25.0              # driving by hand it brakes this far before the stop distance (it rolls 10-20 cm more) ...
APPROACH_REACH_CM = 40.0          # ... and then creeps the rest with its own drives, never further than this beyond it
HAND_BRAKE_SETTLE_S, HAND_PRESS_SETTLE_S = 0.9, 0.4      # the car comes to rest before that reading (after braking / a press)
DRIVE_OVER_CM = 1.5               # a drive of the car's own ends about this much past what it was asked
HAND_SLOW_PCT = 50                # further out, hand driving near an obstacle is limited to this speed ...
HAND_CLEAR_CM = 5.0               # ... which is given back only this much beyond where it was taken
HAND_FRESH_S = 1.0                           # a distance reading older than this proves nothing
MIN_FAST_CM = 10.0                # a fast part shorter than this is not worth it: it overshoots (3 cm at 100% went 8)
ARRIVE_LAST_CM = 1.0              # Collect's last point (where it releases a ball: the goal area leaves 2 cm to spare) is reached this closely
REVERSE_MOST_CM = 30.0            # in an arena a point behind, no farther than this, is backed to instead of turning round
SEARCH_ARRIVE_CM = 12.0           # a place only to look from (an arena's search node) needs no better than this
LINED_UP_DEG = 5.0                # Collect needs no stop before a place it is to arrive at, pointing this close to the way wanted
WALL_WIDE_CM, WALL_THICK_CM = 14.0, 3.0      # how an obstacle is drawn on the map, across the way and along it
SAME_OBSTACLE_CM = 10.0           # two sightings this close together are one obstacle
OBSTACLE_SETTLE_S = 1.0           # after stopping for one, its place is taken again once the car has come to rest
OBSTACLE_SEEN_CM = 60.0           # ... if the sensor still sees something this close
BACK_SPEED_RATIO = 1.0            # reverse speed / forward speed (measure it: a 10% gap = ~5% error on the way home)
TEST_DRIVE_S = 3.0                # length of the calibration drive
SERVO_SEND_INTERVAL = 0.06        # seconds between live commands while dragging

# Flip to -1 if a direction shows backwards for how the MPU is mounted.
YAW_SIGN = 1                      # +1: turning the car left gives a positive heading
PITCH_SIGN = -1                   # shown: positive = front tilted up; the car sends the opposite (seen with its back raised)
ROLL_SIGN = 1                     # +1: positive = leaning right

DIST_WARN_CM = 50                 # amber below this
DIST_STOP_CM = 20                 # red below this

# ---------------------------------------------------------------- theme
BG = "#0d1117"
CARD = "#161b22"
CARD_HI = "#21262d"
LINE = "#30363d"
TEXT = "#e6edf3"
MUTED = "#8b949e"
ACCENT = "#2f81f7"
GOOD = "#3fb950"
WARN = "#d29922"
TEMP_COLOUR = "#f0883e"
BAD = "#f85149"
FONT = "Segoe UI"

ROTATIONS = {"none": None, "cw": cv2.ROTATE_90_CLOCKWISE, "ccw": cv2.ROTATE_90_COUNTERCLOCKWISE, "180": cv2.ROTATE_180}
MAGIC = b"\xa5\x5a\xc3\x3c"       # frame = MAGIC | uint32 LE length | JPEG
MAX_FRAME = 300_000


# ---------------------------------------------------------------- camera
def extract_frames(buf):
    """Pull every complete JPEG out of buf (bytearray, modified in place). Returns (jpegs, bad_count)."""
    jpegs, bad = [], 0
    while True:
        i = buf.find(MAGIC)
        if i == -1:
            if len(buf) > 3:
                del buf[:-3]
            break
        if len(buf) < i + 8:
            del buf[:i]
            break
        (length,) = struct.unpack_from("<I", buf, i + 4)
        if length == 0 or length > MAX_FRAME:
            del buf[:i + 4]
            bad += 1
            continue
        if len(buf) < i + 8 + length:
            del buf[:i]
            break
        jpeg = bytes(buf[i + 8:i + 8 + length])
        del buf[:i + 8 + length]
        if jpeg[:2] != b"\xff\xd8" or jpeg[-2:] != b"\xff\xd9":
            bad += 1
            continue
        jpegs.append(jpeg)
    return jpegs, bad


def log_error(where):
    """An error caught in one of the repeating loops: printed, and added to data/errors.log, so that it can be found afterwards."""
    text = f"{time.strftime('%Y-%m-%d %H:%M:%S')} error in {where}:\n{traceback.format_exc()}\n"
    print(text, file=sys.stderr)
    try:
        with open(data_file("errors.log"), "a", encoding="utf-8") as out:
            out.write(text)
    except OSError:
        pass


WAY_COLOUR = "#ff4fd8"       # the way an arena's algorithm found, on the path map
# a search point in an arena, once it has had its turn: colour, mark, what the legend says
POINT_STATES = {"searched": ("#1f6feb", "✓", "searched"), "seen": ("#6e7681", "s", "skipped, floor already seen"),
                "missed": ("#da3633", "✕", "not reached")}


def show_only(frame, keep):
    """Of a row of packed controls show only those in `keep` (None: all of them), in their old order."""
    if not hasattr(frame, "all_packed"):
        frame.all_packed = [(widget, widget.pack_info()) for widget in frame.pack_slaves()]
    for widget, _ in frame.all_packed:
        widget.pack_forget()
    for widget, info in frame.all_packed:
        if keep is None or widget in keep:
            widget.pack(**{key: value for key, value in info.items() if key != "in"})
    frame.configure(height=1)             # an emptied row takes no room


class CameraWorker(threading.Thread):
    """Connects to the bridge, keeps the newest decoded frame, reconnects forever."""

    def __init__(self, host, port):
        super().__init__(daemon=True)
        self.host, self.port = host, port
        self.stop_event = threading.Event()
        self.rotate = ROTATIONS.get(CAMERA_ROTATE)
        self.lock = threading.Lock()
        self.frame_rgb = None        # newest frame (RGB ndarray)
        self.frame_id = 0
        self.last_jpeg = None        # camera's exact JPEG, for saving
        self.recorder = None         # a helpers.recorder.FrameRecorder while the Record button is on; gets every frame
        self.fps = 0.0
        self.link_kbps = 0.0         # WiFi throughput actually received (KB/s)
        self.connected = False
        self.message = "Starting..."
        self.silent_hint = ""        # set when the bridge answered but sent nothing
        self._wifi_checked = 0.0
        self._wifi_ssid = None

    def snapshot(self):
        with self.lock:
            return self.frame_id, self.frame_rgb

    def _publish(self, jpeg, rgb):
        """A new frame arrived: keep it as the newest, and hand the camera's exact JPEG to the recorder if one is running."""
        with self.lock:
            self.frame_rgb = rgb
            self.last_jpeg = jpeg
            self.frame_id += 1
        recorder = self.recorder
        if recorder is not None:
            recorder.offer(jpeg)

    @staticmethod
    def _read_wifi_ssid():
        """Windows WiFi network name; '' if disconnected; None if it can't be read."""
        try:
            out = subprocess.run(["netsh", "wlan", "show", "interfaces"], capture_output=True, text=True,
                                 timeout=4, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)).stdout
        except Exception:
            return None
        state = ssid = ""
        for line in out.splitlines():
            key, _, value = line.partition(":")
            key, value = key.strip().lower(), value.strip()
            if key == "state":
                state = value.lower()
            elif key == "ssid":
                ssid = value
        if not state:
            return None
        return ssid if state == "connected" else ""

    def _waiting_message(self):
        """Say what we're waiting for, based on which WiFi the PC is on (re-checked every 3 s)."""
        if time.monotonic() - self._wifi_checked > 3:
            self._wifi_checked = time.monotonic()
            self._wifi_ssid = self._read_wifi_ssid()
        ssid = self._wifi_ssid
        if ssid is None:
            return f"No camera - waiting for {self.host} (retrying)"
        if ssid == "":
            return f"WiFi not connected - join '{CAMERA_WIFI_NAME}' (retrying)"
        if ssid != CAMERA_WIFI_NAME:
            return f"On WiFi '{ssid}' - join '{CAMERA_WIFI_NAME}' (retrying)"
        return f"On {CAMERA_WIFI_NAME} - waiting for the bridge to answer (retrying)"

    def run(self):
        while not self.stop_event.is_set():
            try:
                if not self.silent_hint:
                    self.message = f"Connecting to {self.host}:{self.port} ..."
                sock = socket.create_connection((self.host, self.port), timeout=2)
            except OSError:
                self.connected = False
                self.fps = 0.0
                self.message = self.silent_hint or self._waiting_message()
                self.stop_event.wait(1.0)  # retry every second: picks the bridge up as soon as it appears
                continue
            self._stream(sock)
            self.connected = False
            self.fps = 0.0
            self.stop_event.wait(0.5)

    def _stream(self, sock):
        sock.settimeout(0.5)
        self.connected = True
        self.message = "Waiting for frames..."
        buf = bytearray()
        last_data = time.monotonic()
        count, mark = 0, time.monotonic()
        nbytes = 0
        try:
            while not self.stop_event.is_set():
                try:
                    data = sock.recv(65536)
                    if not data:
                        break
                    buf.extend(data)
                    nbytes += len(data)
                    last_data = time.monotonic()
                except socket.timeout:
                    if time.monotonic() - last_data > 6:
                        # The bridge accepts only ONE viewer at a time, and sends nothing if the camera is off.
                        self.silent_hint = ("Bridge connected but no frames - close other camera viewers "
                                            "(camera_yolo.py etc.) and check the camera")
                        self.message = self.silent_hint
                        break
                    continue
                if len(buf) > 2_000_000:
                    del buf[:-200_000]
                jpegs, _bad = extract_frames(buf)
                if not jpegs:
                    continue
                jpeg = jpegs[-1]  # only the newest matters
                img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    continue
                rot = self.rotate
                if rot is not None:
                    img = cv2.rotate(img, rot)
                rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                self._publish(jpeg, rgb)
                count += len(jpegs)
                self.silent_hint = ""
                self.message = "Live"
                now = time.monotonic()
                if now - mark >= 1:
                    self.fps = count / (now - mark)
                    self.link_kbps = nbytes / 1000 / (now - mark)
                    count, nbytes, mark = 0, 0, now
        except OSError:
            self.message = "Camera connection lost - reconnecting"
        finally:
            sock.close()


# ---------------------------------------------------------------- dead reckoning (gyro + wheel encoders)
def wrap180(angle):
    """Wrap an angle in degrees into [-180, 180)."""
    return (angle + 180.0) % 360.0 - 180.0


class PathTracker:
    """Estimates where the car is: heading from the gyro, distance from the wheel encoders
    (or, if the encoders are not reporting, from drive time x speed).

    Map frame: the car starts at (0, 0) facing +y ("up"). Heading is in degrees, + = turning left (counter-clockwise).
    `corners` is the recorded route: the origin plus the point where every straight drive ended. Driving back through
    them in reverse order retraces the path.
    """
    MIN_MOVE_CM = 2.0
    CORNER_MERGE_CM = 3.0
    POINT_SPACING_CM = 1.0
    MAX_POINTS = 20000
    MAX_EXTRAPOLATE_S = 0.2

    def __init__(self, cm_per_s_100=CM_PER_S_AT_100):
        self.cm_per_s_100 = cm_per_s_100
        self.recording = True
        self.yaw = 0.0                 # unwrapped gyro yaw, degrees
        self.gz = 0.0                  # latest turning speed (deg/s), used to predict the heading between readings
        self.yaw_time = 0.0
        self._last_wrapped = None
        self.cmd = "S"
        self.enc_last = None           # last encoder distance (cm, average of both wheels), None = no baseline yet
        self.enc_time = 0.0            # when the last encoder reading arrived
        self.reset()

    @property
    def heading(self):
        return self.yaw - self.yaw_ref

    def heading_now(self, now):
        """Heading predicted for time `now`: the gyro reading plus how far we have turned since it was taken."""
        age = min(max(now - self.yaw_time, 0.0), self.MAX_EXTRAPOLATE_S)
        return self.heading + self.gz * age

    def reset(self):
        """Forget the path: here becomes (0, 0), and the way the car faces becomes heading 0."""
        self.yaw_ref = self.yaw
        self.x = self.y = 0.0
        self.total_cm = 0.0
        self.points = [(0.0, 0.0, "out")]
        self.corners = [(0.0, 0.0)]
        self.obstacles = []            # [x, y, heading it was seen at] of what stopped a path: the near side of each
        self.phase = "out"             # "out" while exploring, "back" while returning
        self.cmd = "S"
        self._moving, self._val = False, 0.0
        self._corner_pending, self._stop_since = False, None   # a straight drive ended; its corner is recorded once the car has stopped

    def feed_yaw(self, wrapped, resync=False, gz=0.0, now=None):
        """New gyro heading from the car (wrapped to -180..180). resync = the car's yaw was zeroed or it rebooted."""
        if self._last_wrapped is None or resync:
            keep = 0.0 if self._last_wrapped is None else self.heading
            self.yaw = wrapped
            self.yaw_ref = self.yaw - keep       # the map heading does not jump
        else:
            self.yaw += wrap180(wrapped - self._last_wrapped)
        self._last_wrapped = wrapped
        self.gz = gz
        self.yaw_time = time.monotonic() if now is None else now

    def add_obstacle(self, distance_cm):
        """The front sensor sees something `distance_cm` away: note where that is on the map. Returns the entry."""
        h = math.radians(self.heading)
        away = SENSOR_AHEAD_CM + distance_cm
        wall = [self.x - math.sin(h) * away, self.y + math.cos(h) * away, self.heading]
        for old in self.obstacles:
            if math.hypot(old[0] - wall[0], old[1] - wall[1]) <= SAME_OBSTACLE_CM:
                old[:] = wall                      # seen again: the newest sighting counts
                return old
        self.obstacles.append(wall)
        return wall

    def set_command(self, cmd):
        """Call whenever a drive command (U D L R S) is sent to the car."""
        if cmd == self.cmd:
            return
        if cmd != "S":
            self.settle_corner()        # a new move starts: whatever was pending ended where the car is now
        self._close_segment()
        self.cmd = cmd
        self._moving, self._val = cmd in ("U", "D"), 0.0

    def _close_segment(self):
        # The stop command is sent before the car has actually stopped: it coasts on for 10-15 cm. Recording the corner
        # right now put every corner that far short of where the drive really ended (and the return then aimed at points
        # up to 15 cm off, giving diagonal legs). So it is only marked as pending here; settle_corner() records it.
        if self.recording and self._moving and abs(self._val) >= self.MIN_MOVE_CM:
            self._corner_pending, self._stop_since = True, None
        self._moving = False

    def settle_corner(self):
        """Record where the last straight drive really ended (after the car has stopped rolling)."""
        if not self._corner_pending:
            return
        self._corner_pending, self._stop_since = False, None
        lx, ly = self.corners[-1]
        if math.hypot(self.x - lx, self.y - ly) >= self.CORNER_MERGE_CM:
            self.corners.append((self.x, self.y))

    def encoders_live(self, now=None):
        now = time.monotonic() if now is None else now
        return self.enc_last is not None and now - self.enc_time <= ENCODER_LIVE_S

    def feed_encoder(self, avg_cm, now=None):
        """New encoder reading: avg_cm = signed distance of the car since the car's counters were zeroed
        (average of both wheels, + = forward). Turning in place cancels out (one wheel +, one -)."""
        now = time.monotonic() if now is None else now
        last, self.enc_last, self.enc_time = self.enc_last, avg_cm, now
        if last is None or abs(avg_cm - last) > ENCODER_MAX_JUMP_CM:
            return                     # first reading, or the car rebooted / counters were reset: new baseline
        self._advance(avg_cm - last, now)
        if self._corner_pending:       # the car has stopped once the wheels stay still for a moment
            if abs(avg_cm - last) < 0.15:
                if self._stop_since is None:
                    self._stop_since = now
                elif now - self._stop_since >= 0.35:
                    self.settle_corner()
            else:
                self._stop_since = None

    def update(self, dt, speed_pct, now=None):
        """Advance the position estimate by dt seconds of whatever the car is currently doing.
        Does nothing while the encoders are reporting (feed_encoder moves the position then)."""
        if self.cmd not in ("U", "D") or dt <= 0 or self.encoders_live(now):
            return
        d = self.cm_per_s_100 * speed_pct / 100.0 * dt * (1 if self.cmd == "U" else -BACK_SPEED_RATIO)
        self._advance(d, now)

    def _advance(self, d, now=None):
        """Move the car d cm (+ forward, - backward) along its current heading."""
        if d == 0:
            return
        h = math.radians(self.heading if now is None else self.heading_now(now))
        self.x += -math.sin(h) * d
        self.y += math.cos(h) * d
        self._val += d
        self.total_cm += abs(d)
        lx, ly, _ = self.points[-1]
        if math.hypot(self.x - lx, self.y - ly) >= self.POINT_SPACING_CM:
            self.points.append((self.x, self.y, self.phase))
            if len(self.points) > self.MAX_POINTS:
                del self.points[: self.MAX_POINTS // 10]


def straighten(corners, min_turn_deg=12.0):
    """Drop recorded corners where the route hardly changes direction (the drive was only interrupted there), so the
    return drives straight through instead of stopping and turning by a few degrees."""
    pts = list(corners)
    if len(pts) < 3:
        return pts
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, b, c = out[-1], pts[i], pts[i + 1]
        h1 = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        h2 = math.degrees(math.atan2(c[1] - b[1], c[0] - b[0]))
        if abs(wrap180(h2 - h1)) >= min_turn_deg:
            out.append(b)
    out.append(pts[-1])
    return out


def return_steps(corners):
    """Drive back through the recorded corners, newest first, always forward; then face the way we started."""
    corners = straighten(corners)
    steps = [["goto", x, y] for x, y in reversed(corners[:-1])]
    if steps:
        steps.append(["turn_to", 0.0])
    return steps


def plan_steps(waypoints):
    """Drive through the waypoints clicked on the map (map cm). Each leg is re-aimed from where the car really is."""
    return [["goto", x, y] for x, y in waypoints]


def remaining_along_heading(x, y, heading_deg, tx, ty):
    """How far ahead of the car (along its heading; 0 = up/+y, + = left) the point (tx, ty) still is; negative once passed."""
    h = math.radians(heading_deg)
    return (tx - x) * -math.sin(h) + (ty - y) * math.cos(h)


def arm_pose(angles):
    """Which pose the arm stands in, from the four servo sliders: "closed", "default" or "other"."""
    for pose, wanted in (("closed", SERVO_CLOSED_ANGLES), ("default", SERVO_DEFAULT_ANGLES)):
        if all(abs(a - b) <= ARM_POSE_TOL_DEG for a, b in zip(angles, wanted)):
            return pose
    return "other"


def servo_commands(index, angle, speed, last_angle=None):
    """The commands that move one servo: V<i> <angle> <speed>. For the first command since the car started (its servos are
    idle) pass the angle the arm was left at: the car is told with H<i> first and then glides from there instead of snapping."""
    commands = [f"V{index} {angle} {speed}"]
    if last_angle is not None:
        commands.insert(0, f"H{index} {last_angle}")
    return commands


class PathRunner:
    """Drives a list of steps on its own, re-aiming before every leg.

    Steps: ["goto", x, y]          turn towards the point (gyro), then drive until the estimate is there
           ["turn_to", heading]    in-place turn: the car turns itself by the angle (Y command, closed loop on its gyro)
           ["move", cm, x, y]      (made from a goto) the straight drive to the point, in one or more drives
           ["approach", stop]      creep up to what the front sensor sees, as far as the stop distance (see approach())
    The car stops each drive by itself on its wheel encoders (the M command), so no Bluetooth delay makes it run past: fast
    while far from the point, slow for the last part (see helpers/path_settings.py). tick(now, gz) must be called every ~30 ms.
    car: drive(cm, pct, assist), cancel(), drive_busy(), drive_ok(), drive_why(), wheels(). send(cmd) sends other commands.
    Near an obstacle it does not rely on reacting (the car rolls on after a stop sent over Bluetooth): it drives slowly and
    only as far as the room in front of the stop distance, which depends on the arm's pose (get_pose).
    """
    TURN_TOL_DEG = 2.0          # for a single turn (the buttons, Collect, Moves); a path takes its tolerance from the settings
    SETTLE_S = MOTION["turn_settle_s"]          # wait for the car to stop before judging a turn
    DRIVE_SETTLE_S = MOTION["drive_settle_s"]   # ... and for the last wheel readings after a drive
    MAX_CORRECTIONS = 2         # the car already turns to within about 1.5 degrees; this only catches a missed turn
    MAX_DRIVES = 4              # drives towards one point before it is left as it is
    MAX_RE_AIMS = 2             # times Collect's last point, missed to the side, is aimed at again
    TURN_TIMEOUT_S = 15.0
    TURN_MOVING_DPS = 10.0      # the car counts as turning faster than this ...
    TURN_QUIET_S = MOTION["turn_quiet_s"]       # ... and as done once it has been slower than that for this long
    SAMPLE_S = 0.5              # while a drive runs, the log gets a line this often
    BRAKE_SETTLE_S = 0.9        # after braking for an obstacle: the car needs longer to come to rest

    def __init__(self, tracker, send, get_dist, car=None, get_settings=PathSettings, on_finish=None, get_pose=lambda: "other"):
        self.tracker, self.send, self.get_dist = tracker, send, get_dist
        self.get_pose = get_pose
        self.drive_fast, self.drive_clear = False, None      # the running drive: fast? and the room expected at its end
        self.car, self.get_settings = car, get_settings
        self.on_finish = on_finish
        self.active = False
        self.status = "Idle"
        self.label = ""
        self.path = False                # a planned path or the way back (not a single turn)
        self.steps, self.idx, self.state = [], 0, "idle"
        self.legs_done = self.legs_total = 0
        self.last_turn_error = None
        self.turn_started, self.turn_moved, self.quiet_since = 0.0, False, None
        self.started = self.sample_at = 0.0
        self.target = None               # the point the car is driving to
        self.drives, self.reversed, self.re_aims = 0, False, 0
        self.drive_cm, self.drive_from, self.drive_left = 0.0, None, 0.0
        self.wall = None                 # (time to look again, the obstacle that stopped the car)
        self.via = set()                 # points of a Return that only lead round the goal area: no corner of the route
        self.log_file = data_file("path_runner_log.txt")   # everything a path did, to see where it goes wrong

    def _log(self, now, text):
        tr = self.tracker
        try:
            with open(self.log_file, "a", encoding="utf-8") as f:
                f.write(f"{time.strftime('%H:%M:%S')} {now:9.2f}  pos=({tr.x:7.1f},{tr.y:7.1f}) "
                        f"heading={tr.heading_now(now):7.1f}  {text}\n")
        except OSError:
            pass

    def _begin_turn(self, now, target):
        """Ask the car to turn by the remaining angle on its own (it runs the loop on its gyro, no Bluetooth delay)."""
        err = wrap180(target - self.tracker.heading_now(now))
        extra = self.get_settings().turn_extra_deg if self.path else 0.0        # the car stops about this much short
        asked = err + math.copysign(extra, err)
        self._log(now, f"TURN start: to {target:.1f}, error {err:.1f} (the car turns by itself: Y{asked:.1f})")
        self.send(f"Y{asked:.1f}")
        self.turn_started, self.turn_moved, self.quiet_since = now, False, None
        self.turn_from = self.tracker.heading_now(now)
        self.state = "fwturn"

    def _turn_tolerance(self):
        return self.get_settings().turn_within_deg if self.path else self.TURN_TOL_DEG

    def start(self, steps, label, now, path=False):
        if not steps:
            self.status = f"{label}: nothing to do"
            return False
        self.steps = [list(s) for s in steps]
        self.re_aims = 0
        self.idx, self.label, self.state, self.path = 0, label, "next", path
        self.legs_done, self.legs_total = 0, sum(1 for s in steps if s[0] == "goto")
        self.last_turn_error, self.target, self.started = None, None, now
        self.wall = None
        self.via = set()
        self.active = True
        self.status = f"{label}: starting"
        self._log(now, f"START {label}: " + ", ".join(
            "goto(%.0f,%.0f)" % (s[1], s[2]) if s[0] == "goto" else "%s(%.0f)" % (s[0], s[1]) for s in steps))
        if path:
            self._log(now, f"SETTINGS {self.get_settings().describe()}")
            self._log(now, f"arm {self.get_pose()}: stop {self._stop_cm():g} cm from an obstacle")
        return True

    def approach(self, now, rest):
        """Once the car has rested `rest` seconds: creep up to what the front sensor sees, as far as the stop distance, with
        the car's own drives. (Hand driving hands over to this near an obstacle.)"""
        self.start([["approach", self._stop_cm()]], "Approach", now)
        self._log(now, f"arm {self.get_pose()}: stop {self._stop_cm():g} cm from an obstacle")
        self.state, self.settle_until = "rest", now + rest
        self.status = "Creeping up to the obstacle (let go to stop)"

    def abort(self, reason):
        if not self.active:
            return
        self._log(time.monotonic(), f"ABORT: {reason}")
        self.active, self.state = False, "idle"
        self.tracker.set_command("S")
        self.send("S")
        self.status = f"{self.label} stopped: {reason}"
        if self.on_finish:
            self.on_finish(False)

    def _finish(self, now):
        self.active, self.state = False, "idle"
        self.send("S")
        extra = f" (turn error {self.last_turn_error:+.1f}°)" if self.last_turn_error is not None else ""
        self.status = f"{self.label}: done{extra}"
        if self.path:
            end = "" if self.target is None else (f"; ended {math.hypot(self.target[0] - self.tracker.x, self.target[1] - self.tracker.y):.1f}"
                                                  f" cm from the last point")
            self._log(now, f"DONE {self.label} in {now - self.started:.1f} s{end}")
        if self.on_finish:
            self.on_finish(True)

    # -- obstacles --
    TRAVEL_STOP_CM = 20.0      # while Collect travels it stops at least this short: room to turn and step round
    DROP_STOP_CM = 6.0         # on the last stretch to the goal node of a drop point: balls let go before lie just past the node
    drop_trip = False

    def _stop_cm(self):
        cm = self.get_settings().stop_cm(self.get_pose())
        if getattr(self, "label", "") == "Bring back" and self.drop_trip and self.idx + 2 >= len(self.steps):
            return min(cm, self.DROP_STOP_CM)         # a ball let go before lies just past the node: the node is still to be reached
        if getattr(self, "label", "") != "Bring back" or getattr(self, "close_quarters", lambda: False)():
            return cm
        return max(cm, self.TRAVEL_STOP_CM)

    def _stop_for_obstacle(self, now, distance):
        wall = self.tracker.add_obstacle(distance)
        self.wall = (now + OBSTACLE_SETTLE_S, wall)
        self._log(now, f"OBSTACLE {distance:.0f} cm ahead (arm {self.get_pose()}, stop distance {self._stop_cm():g} cm), "
                       f"drawn at ({wall[0]:.1f},{wall[1]:.1f})")
        self.abort("obstacle ahead")
        if self.label == "Approach":                    # not a failure: this is where it was to go
            self.status = f"Stopped {distance:.0f} cm before the obstacle (limit {self._stop_cm():g} cm)"

    def _brake(self, now, distance, why):
        """Stop the running drive and look again: the next drive is planned with the obstacle in mind."""
        self.send("S")
        self.car.cancel()
        self._log(now, f"BRAKE: {why}, {distance:.0f} cm ahead")
        self.state, self.settle_until = "drive_settle", now + self.BRAKE_SETTLE_S

    # -- driving to a point --
    loose = False                # this travel's last point is only a place to look from: near it will do
    look = None                  # look(now, key) -> True while the car should keep standing before it leaves for the next point

    def _remaining(self, now):
        tr = self.tracker
        return remaining_along_heading(tr.x, tr.y, tr.heading_now(now), *self.target)

    def _arrive_cm(self):
        """How close counts as at the point: the setting, but for the last point of Collect's travel (before the turn to the way
        wanted there, where a ball is released from) no more than ARRIVE_LAST_CM."""
        cm = self.get_settings().arrive_cm
        if self.label == "Bring back" and self.idx + 2 == len(self.steps):
            return max(cm, SEARCH_ARRIVE_CM) if self.loose else min(cm, ARRIVE_LAST_CM)
        return cm

    def _next_drive(self, now):
        """The next straight drive towards the point, or the end of this leg."""
        s = self.get_settings()
        left = self._remaining(now)
        ahead = self.get_dist()
        room = None if ahead is None else ahead - self._stop_cm()       # how far the car may still go
        creeping, travelling = self.label == "Approach", self.label == "Bring back"
        arrive = self._arrive_cm()
        if creeping and ahead is None:
            return self.abort("no distance reading")
        if left > arrive and room is not None and room < MIN_ROOM_CM:
            if self.drives:
                self._log(now, f"no room left to the point ({left:.1f} cm to go)")
            return self._stop_for_obstacle(now, ahead)
        if abs(left) <= arrive or (left < 0 and self.reversed) or self.drives >= self.MAX_DRIVES:
            return self._end_leg(now, left)
        quick = left - s.slow_within_cm                # how much of it may be driven fast
        if travelling and ahead is not None:
            quick = min(quick, ahead - BRAKE_CM)       # Collect: fast until what is ahead reads this, however far the point
        if left < 0:
            self.reversed = True                       # went past: back up once
            kind, cm, pct = "back", left, s.slow_pct
        elif quick >= max(MIN_FAST_CM, arrive) and not creeping:
            kind, cm, pct = "fast", quick, s.fast_pct
        else:
            kind, cm, pct = "slow", left, s.slow_pct
        if cm > 0 and room is not None and room < cm + APPROACH_SLOW_CM and not (travelling and kind == "fast"):
            # something stands within reach of this drive: creep, and never further than the room there is
            kind, pct = ("up to the obstacle" if room < left else "slow"), s.slow_pct
            cm = min(left, max(room - DRIVE_OVER_CM, 0.5))
        self.drive_fast = kind == "fast"
        self.drive_clear = None if ahead is None or cm < 0 else ahead - cm
        if self.drives == 0:
            self.tracker.set_command("U" if cm >= 0 else "D")    # the map: one straight stretch, its end becomes a corner
        self.drive_cm, self.drive_from, self.drive_left = cm, self.car.wheels(), left
        if not self.car.drive(round(cm, 1), pct, s.assist_mode()):
            return self.abort("could not start the drive")
        self.drives += 1
        self.state, self.sample_at = "driving", now + self.SAMPLE_S
        self._log(now, f"DRIVE {kind}: {cm:.1f} cm at {pct}% ({left:.1f} cm to the point, straight assist {s.assist})")

    # -- Collect slows down without stopping --
    def _roll_on(self, now, ahead):
        """Change the running fast drive into the slow one for what is left, never farther than the room before what is ahead:
        a new drive sent while one runs only changes the car's speed. False when that cannot be done."""
        s = self.get_settings()
        cm = self._remaining(now) - ROLL_LAG_CM
        if ahead is not None:
            cm = min(cm, ahead - self._stop_cm() - DRIVE_OVER_CM)
        cm = round(cm, 1)
        if cm < ROLL_MIN_CM or not self.car.drive(cm, s.slow_pct, s.assist_mode()):
            return False
        self.drive_fast, self.drive_clear = False, None if ahead is None else ahead - cm
        self.drive_cm, self.drive_from, self.drive_left = cm, self.car.wheels(), self._remaining(now)
        self._log(now, f"DRIVE slow, rolling on: {cm:.1f} cm at {s.slow_pct}% ({self.drive_left:.1f} cm to the point)")
        return True

    def _slow_when_nearly_there(self, now):
        gone = self.drive_left - self._remaining(now)
        if self.drive_cm - gone > min(ROLL_AHEAD_CM, self.drive_cm / 2):
            return
        ahead = self.get_dist()
        short = self.drive_left - self.drive_cm > self.get_settings().slow_within_cm + 0.5
        if short and (ahead is None or ahead > BRAKE_CM + ROLL_AHEAD_CM):
            return                      # cut short by something that is gone: it ends, and the next drive may be fast again
        self._roll_on(now, ahead)

    def _wheel_change(self):
        now = self.car.wheels()
        if now is None or self.drive_from is None:
            return None
        return now[0] - self.drive_from[0], now[1] - self.drive_from[1]

    def _log_drive_end(self, now):
        change = self._wheel_change()
        text = f"DRIVE end: asked {self.drive_cm:.1f} cm"
        s = self.get_settings()
        if change is not None:
            text += f", wheels L {change[0]:+.1f} R {change[1]:+.1f} cm"
        text += f", now {self._remaining(now):.1f} cm to the point"
        if change is not None and wheels_disagree(*change, s):
            believed = "the lower count" if s.trust == "lower" else f"the {s.trust} wheel"
            text += f"; THE WHEELS DISAGREE (trusting {believed})"
        self._log(now, text)

    def _end_leg(self, now, left):
        tr = self.tracker
        tr.set_command("S")
        tr.settle_corner()                             # the car is standing still: the corner is where it is
        away = math.hypot(self.target[0] - tr.x, self.target[1] - tr.y)
        reached = abs(left) <= self._arrive_cm()
        word = f"reached: {away:.1f} cm from it" if reached else f"still {away:.1f} cm from it"
        self._log(now, f"POINT {self.legs_done} of {self.legs_total} {word} ({left:+.1f} cm along the way) after {self.drives} drives")
        if self.label == "Return" and len(tr.corners) >= 2 and self.target not in self.via:
            # The car has reached this corner of the way back: it is no longer part of the route still to undo. If the return
            # is stopped (an obstacle, the stop button) and started again, it carries on from here instead of driving back to
            # corners it has already passed.
            tr.corners.pop()
        if (self.label == "Bring back" and not self.loose and self.idx + 2 == len(self.steps) and abs(left) <= self._arrive_cm()
                and away > self._arrive_cm() + 1e-6 and self.re_aims < self.MAX_RE_AIMS):
            # nothing is left along the heading but the car stands to the side of the point (a turn ended a little off, and a long
            # leg made that centimetres): a ball is released from here, so it is aimed at again
            self.re_aims += 1
            self._log(now, f"POINT {self.legs_done} of {self.legs_total} is {away:.1f} cm to the side: aiming at it again")
            self.steps.insert(self.idx + 1, ["goto", self.target[0], self.target[1]])
        self.idx += 1
        self.state = "next"

    def settle_obstacle(self, now):
        """Once the car that stopped for an obstacle has come to rest, take the obstacle's place again: distance and position
        then belong to the same moment. Call this also while nothing is running."""
        if self.wall is None or now < self.wall[0]:
            return
        (_, wall), self.wall = self.wall, None
        d = self.get_dist()
        if d is None or d > OBSTACLE_SEEN_CM or wall not in self.tracker.obstacles:
            return
        self.tracker.obstacles.remove(wall)
        wall = self.tracker.add_obstacle(d)
        self._log(now, f"OBSTACLE after stopping: {d:.0f} cm ahead, drawn at ({wall[0]:.1f},{wall[1]:.1f})")

    def tick(self, now, gz):
        if not self.active:
            return
        tr = self.tracker
        if self.state == "next":
            if self.idx >= len(self.steps):
                self._finish(now)
                return
            step = self.steps[self.idx]
            if step[0] == "goto" and self.look is not None and self.look(now, (self.legs_done, step[1], step[2])):
                return                                 # standing a moment, for the wall markers to be read
            if step[0] == "goto":                      # re-aim from where the car is now
                dx, dy = step[1] - tr.x, step[2] - tr.y
                dist = math.hypot(dx, dy)
                self.legs_done += 1
                self.target = (step[1], step[2])
                if dist <= self._arrive_cm():
                    self._log(now, f"POINT {self.legs_done} of {self.legs_total} already reached: {dist:.1f} cm from it")
                    self.idx += 1
                    return
                bearing = math.degrees(math.atan2(-dx, dy))      # 0 = up, + = left
                self._log(now, f"AIM at corner ({step[1]:.1f},{step[2]:.1f}): distance {dist:.1f} cm, bearing {bearing:.1f}")
                if self.label == "Bring back" and dist <= REVERSE_MOST_CM and getattr(self, "close_quarters", lambda: False)()                         and abs(wrap180(bearing - tr.heading_now(now))) > 90.0:
                    # just behind: the tail is pointed at it (a small turn) and it is backed to; no half turn, no new markers
                    self._log(now, f"BACKING to it: {dist:.1f} cm behind")
                    self.steps[self.idx:self.idx + 1] = [["turn_to", wrap180(bearing + 180.0)], ["move", dist, step[1], step[2]]]
                    self.status = f"{self.label}: leg {self.legs_done}/{self.legs_total}"
                    return
                again = []
                if self.look is not None and abs(wrap180(bearing - tr.heading_now(now))) > self._turn_tolerance():
                    again = [["relook", step[1], step[2]]]       # the turn faces another way: another marker may be in view
                self.steps[self.idx:self.idx + 1] = [["turn_to", bearing], *again, ["move", dist, step[1], step[2]]]
                self.status = f"{self.label}: leg {self.legs_done}/{self.legs_total}"
                return
            if step[0] == "relook":                    # turned: stand for a look, and turn again if that moved the car
                if self.look(now, ("turned", self.legs_done)):
                    return
                del self.steps[self.idx]               # the "move" is next
                dx, dy = step[1] - tr.x, step[2] - tr.y
                dist = math.hypot(dx, dy)
                if dist <= self._arrive_cm():
                    self._log(now, f"POINT {self.legs_done} of {self.legs_total} already reached: {dist:.1f} cm from it")
                    del self.steps[self.idx]
                    return
                bearing = math.degrees(math.atan2(-dx, dy))
                if abs(wrap180(bearing - tr.heading_now(now))) > self._turn_tolerance():
                    self._log(now, f"AIM again at ({step[1]:.1f},{step[2]:.1f}): distance {dist:.1f} cm, bearing {bearing:.1f}")
                    self.steps.insert(self.idx, ["turn_to", bearing])      # once: no further look for this leg
                return
            if step[0] == "approach":                  # towards what the sensor sees now, but not endlessly far
                d = self.get_dist()
                if d is None:
                    return self.abort("no distance reading")
                d = min(d, self._stop_cm() + APPROACH_REACH_CM)
                hr = math.radians(tr.heading_now(now))
                self.target = (tr.x - math.sin(hr) * d, tr.y + math.cos(hr) * d)
                self.drives, self.reversed = 0, False
                self._next_drive(now)
            elif step[0] == "move":
                self.target = (step[2], step[3])
                self.drives, self.reversed = 0, False
                self._next_drive(now)
            else:                                      # turn_to
                err = wrap180(step[1] - tr.heading_now(now))
                if abs(err) <= self._turn_tolerance():
                    self.last_turn_error = err
                    self.idx += 1
                    return
                self.corrections = 0
                self._begin_turn(now, step[1])
        elif self.state == "rest":
            if now >= self.settle_until:
                self.state = "next"
        elif self.state == "driving":
            if self.drive_cm > 0:
                d, stop = self.get_dist(), self._stop_cm()
                if d is not None:
                    if self.drive_fast:
                        if self.label == "Bring back":
                            if d < BRAKE_CM and not self._roll_on(now, d):
                                return self._brake(now, d, "something close during a fast drive")
                        elif d < stop + FAST_BRAKE_CM:
                            return self._brake(now, d, "something close during a fast drive")
                    elif d < stop - 1.0:
                        self._log_drive_end(now)
                        return self._stop_for_obstacle(now, d)
                    elif d < stop + SLOW_BRAKE_CM and (self.drive_clear is None or self.drive_clear > stop + 2 * SLOW_BRAKE_CM):
                        return self._brake(now, d, "something new during a slow drive")
            if self.car.drive_busy():
                if self.drive_fast and self.label == "Bring back":
                    self._slow_when_nearly_there(now)
                if now >= self.sample_at:
                    self.sample_at = now + self.SAMPLE_S
                    change = self._wheel_change()
                    wheels = "" if change is None else f"wheels L {change[0]:+.1f} R {change[1]:+.1f} cm since this drive began"
                    d = self.get_dist()
                    front = "front: no echo" if d is None else f"front {d:.0f} cm"
                    self._log(now, f"  driving: {wheels}; {front} (stops at {self._stop_cm():g})")
                return
            if not self.car.drive_ok():
                self._log_drive_end(now)
                self.abort(f"the drive did not finish: {self.car.drive_why()}")
                return
            self.state, self.settle_until = "drive_settle", now + self.DRIVE_SETTLE_S
        elif self.state == "drive_settle":
            if now >= self.settle_until:
                self._log_drive_end(now)
                self._next_drive(now)
        elif self.state == "fwturn":                   # the car is turning itself: wait until it has stopped
            if now - self.turn_started > self.TURN_TIMEOUT_S:
                self.abort("turn timed out")
                return
            if abs(gz) > self.TURN_MOVING_DPS:
                self.turn_moved, self.quiet_since = True, None
            elif now - self.turn_started >= 0.4 and (self.turn_moved or now - self.turn_started >= 1.5):
                if self.quiet_since is None:
                    self.quiet_since = now
                elif now - self.quiet_since >= self.TURN_QUIET_S:
                    self._log(now, "TURN car stopped")
                    self.state, self.settle_until = "settle", now + self.SETTLE_S
        elif self.state == "settle":
            if now < self.settle_until:
                return
            tol = self._turn_tolerance()
            err = wrap180(self.steps[self.idx][1] - tr.heading_now(now))
            if abs(err) > tol * 1.5 and self.corrections < self.MAX_CORRECTIONS:
                self.corrections += 1
                self._log(now, f"TURN check: error {err:.1f} -> correction {self.corrections}")
                self._begin_turn(now, self.steps[self.idx][1])
                return
            turned = wrap180(tr.heading_now(now) - self.turn_from)
            self._log(now, f"TURN done: error {err:.1f}" + ("  (ACCEPTED after the corrections ran out)" if abs(err) > tol * 1.5 else "")
                      + f", the last turn moved {turned:+.1f} deg by the gyro")
            self.last_turn_error = err
            self.idx += 1
            self.state = "next"


class PathWindow:
    """The map: estimated path (blue = going out, green = coming back), click to plan waypoints. It fits everything into view
    by itself until you zoom (two fingers apart or together, Ctrl + wheel, or + / -) or drag it (two fingers moving together,
    or the held button); Fit goes back to that."""
    ZOOM_STEP = 1.2             # one press of + or -
    PINCH_STEP = 1.35           # one notch of Ctrl + wheel; a pinch sends many small parts of one
    PAN_PX = 0.8                # how far the map is dragged, in pixels, for one unit of scrolling (a notch is 120)
    TOUCH_POLL_MS = 10
    TOUCH_LOG_BYTES = 500_000
    CLOSEST_CM = 15.0           # half the height or width of the view, zoomed all the way in ...
    FARTHEST_CM = 2000.0        # ... and out
    DRAG_PX = 5                 # the pointer must move this far for a press to be a drag instead of a click
    GOAL_RADIUS_CM, GOAL_LEAST_CM, GOAL_MOST_CM = 10.0, 8.0, 100.0
    BALL_DRAWN_CM = 2.5         # a paper ball's radius on the map
    BALL_AREA_CM, BALL_AREA_MOST_CM = 12.0, 30.0       # the radius of the light blue area drawn round a ball that was seen: least, most
    BALL_CLICK_PX = 10          # a click this near a ball (or within 6 cm) takes it away
    DIM_FIELDS = ((("length", "Body length"), ("width", "width"), ("claw", "claw ahead"), ("ultrasonic", "ultrasonic")),
                  (("gripper_sensor", "Gripper sensor"), ("camera", "camera"), ("fov", "view \u00b0"), ("camera_range", "sees to")))

    def __init__(self, app, touch_log=None, host=None, controls=None, tabbed=False):
        """A window of its own; or, given `host` (the simulation's single window), the map fills it, the ball and goal controls go
        into `controls`, the car's dimensions open under the map and the path settings are not shown."""
        self.app = app
        embedded = self._embedded = host is not None and not tabbed
        self.touch_log = Path(touch_log) if touch_log else data_file("touchpad_log.txt")     # every gesture, to check them
        self.touch = None
        self.sim = getattr(app, "sim", None)
        self.click_mode = self._back_mode = "path" if self.sim is None else "ball"      # what a click on the map does
        if embedded or tabbed:
            win = self.win = tk.Frame(host, bg=BG)
            win.pack(fill="both", expand=True)
        else:
            win = self.win = tk.Toplevel(app.root)
            win.title("Path map - gyro heading + wheel-encoder distance")
            win.configure(bg=BG)
            win.geometry(f"660x{min(920, win.winfo_screenheight() - 90)}+80+20")
            win.minsize(580, 700)
            win.protocol("WM_DELETE_WINDOW", self.close)
        self.waypoints = []
        self._plan_note = ""
        self.tf = None
        self._last_draw = 0.0

        self.canvas = tk.Canvas(win, height=180, bg="#0a0e14", highlightbackground=LINE, highlightthickness=1)
        self.canvas.pack(fill="both", expand=True, padx=12, pady=(12, 6))
        self.canvas.bind("<ButtonPress-1>", self._press)
        self.canvas.bind("<B1-Motion>", self._drag)
        self.canvas.bind("<ButtonRelease-1>", self._release)
        # these are what Tk itself reports; on Windows the touchpad's messages are read directly instead (see _hook_touch)
        self.canvas.bind("<MouseWheel>", lambda e: self._gesture(False, False, e.delta, e.x, e.y) or "break")
        self.canvas.bind("<Shift-MouseWheel>", lambda e: self._gesture(True, False, -e.delta, e.x, e.y) or "break")
        self.canvas.bind("<Control-MouseWheel>", lambda e: self._pinch(e) or "break")
        self.view = None                 # None = fitted; else (centre x, centre y, half the shorter side) in cm
        self._held = None                # where a press began, while the button is down
        zoom = tk.Frame(self.canvas, bg="#0a0e14")
        zoom.place(relx=1.0, x=-8, y=8, anchor="ne")
        self.zoom_in_button = app._button(zoom, "+", lambda: self.zoom(self.ZOOM_STEP))
        self.zoom_out_button = app._button(zoom, "\u2212", lambda: self.zoom(1 / self.ZOOM_STEP))
        self.fit_button = app._button(zoom, "Fit", self.fit)
        for button in (self.zoom_in_button, self.zoom_out_button, self.fit_button):
            button.configure(width=3, padx=4, pady=1, cursor="hand2")
            button.pack(side="left", padx=(3, 0))
        self.canvas.bind("<Button-3>", self._right_click)
        self.canvas.bind("<Configure>", lambda e: self.refresh(force=True))
        drawer = tk.Frame(win, bg=BG) if embedded else None            # the car's dimensions, shown on request
        self._build_goal_controls(controls if embedded else win, drawer)

        info = tk.Frame(win, bg=BG)
        info.pack(fill="x", padx=12)
        self.pos_var = tk.StringVar(value="")
        self.status_var = tk.StringVar(value="")
        tk.Label(info, textvariable=self.pos_var, bg=BG, fg=TEXT, font=(FONT, 10, "bold"), justify="left").pack(anchor="w")
        tk.Label(info, textvariable=self.status_var, bg=BG, fg=MUTED, font=(FONT, 10)).pack(anchor="w")
        hint = ("Click to add a ball (Add ball) or a path point (Plan path); drag to draw an obstacle (Add obstacle). Right-click "
                "removes a ball or obstacle, else the last point." if embedded else
                "Click the map to plan waypoints (right-click removes the last one). Two fingers apart or together zoom, two "
                "fingers moving drag the map. Drive by hand and the path is recorded.")
        self.hint_label = tk.Label(info, text=hint, bg=BG, fg=MUTED, font=(FONT, 9), wraplength=420 if embedded else 550,
                                   justify="left")
        self.hint_label.pack(anchor="w")

        row1 = tk.Frame(win, bg=BG)
        row1.pack(fill="x", padx=12, pady=(8, 12 if embedded else 0))
        self.settings_button = self.clear_path_button = None
        if embedded:
            self.settings_button = app._button(row1, "Car settings", lambda: self._toggle_drawer(drawer))
            self.settings_button.pack(side="left", padx=(0, 12))
        app._button(row1, "Return to start", self._return).pack(side="left")
        if embedded:                    # a map click adds a ball unless Plan path is on; STOP, beside Collect, ends a path too
            self.plan_button = app._button(row1, "Plan path", self._toggle_plan_mode)
            self.plan_button.pack(side="left", padx=(6, 0))
        self.run_button = app._button(row1, "Run path" if embedded else "Run planned path", self._run_plan)
        self.run_button.pack(side="left", padx=6)
        if embedded:
            self.clear_path_button = app._button(row1, "Clear path", self._clear_both)
            self.clear_path_button.pack(side="left")
            self._show_mode()
        else:
            app._button(row1, "ABORT", app.path_abort, danger=True).pack(side="left")
            app._button(row1, "Clear path (here = origin)", app.path_clear).pack(side="right")
            app._button(row1, "Clear plan", self.clear_plan).pack(side="right", padx=6)
            sim_row = tk.Frame(win, bg=BG)
            sim_row.pack(fill="x", padx=12, pady=(4, 0))
            app._button(sim_row, "Run simulation in this arena", lambda: app.run_simulation(this_arena=True)).pack(side="left")
        # how paths are driven: not shown in the simulation, but its values are still read from these boxes
        settings = tk.Frame(win, bg=BG) if embedded or tabbed else win      # on the tab: folded away until asked for
        self.settings_frame = settings
        if tabbed:
            self.fold_button = app._button(row1, "Drive settings\u2026", self.toggle_settings)
            self.fold_button.pack(side="left", padx=(6, 0))
        self._build_settings(settings)

        row2 = tk.Frame(settings, bg=BG)
        row2.pack(fill="x", padx=12, pady=(8, 12))
        tk.Label(row2, text="Car speed at 100% (cm/s)", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.speed_var = tk.StringVar(value=f"{app.tracker.cm_per_s_100:.1f}")
        entry = tk.Entry(row2, textvariable=self.speed_var, width=7, bg=CARD_HI, fg=TEXT, insertbackground=TEXT,
                         relief="flat", highlightthickness=1, highlightbackground=LINE)
        entry.pack(side="left", padx=6)
        entry.bind("<Return>", lambda e: self.apply_speed())
        entry.bind("<FocusOut>", lambda e: self.apply_speed())
        app._button(row2, f"Test drive {TEST_DRIVE_S:.0f} s (calibrate)", app.path_test_drive).pack(side="left", padx=6)
        self._hook_touch()

    def toggle_settings(self):
        """On the tab: show or fold away how paths are driven."""
        if self.settings_frame.winfo_manager():
            self.settings_frame.pack_forget()
            self.fold_button.configure(text="Drive settings\u2026")
        else:
            self.settings_frame.pack(fill="x", side="bottom", before=self.canvas)
            self.fold_button.configure(text="Hide drive settings")

    # -- the goal area, and in the simulation the balls and the car's dimensions --
    def _build_goal_controls(self, win, drawer=None):
        app = self.app
        self.ball_button = self.random_button = self.clear_balls_button = self.perfect_button = self.lands_var = None
        self.plan_button = None                          # made with the path buttons, under the simulation's map
        self.obstacle_button = self.temp_obstacle_button = self.random_blocks_button = None
        self._controls_for = None
        self._drawing = None                             # (corner, corner) of an obstacle being dragged out
        self.dim_vars, self.dim_boxes = {}, []

        def row(parent=win):
            frame = tk.Frame(parent, bg=BG)
            frame.pack(fill="x", padx=12, pady=(0, 5))
            return frame

        def label(parent, text, **pack):
            tk.Label(parent, text=text, bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left", **pack)

        def entry(parent, var, command):
            box = tk.Entry(parent, textvariable=var, width=4, justify="center", bg=CARD_HI, fg=TEXT, insertbackground=TEXT,
                           relief="flat", highlightthickness=1, highlightbackground=LINE)
            box.pack(side="left", padx=3)
            box.bind("<Return>", lambda e: command())
            box.bind("<FocusOut>", lambda e: command())
            return box

        self._build_arena_controls(win, row, label, self._embedded)
        first = row()
        if self.sim is not None:
            self.ball_button = app._button(first, "Add ball", self._toggle_ball_mode)
            self.ball_button.pack(side="left", padx=(0, 6))
            self.temp_obstacle_button = app._button(first, "Add temp obstacle", self._toggle_temp_obstacle_mode)
            self.temp_obstacle_button.pack(side="left", padx=(0, 6))
        self.goal_button = app._button(first, "Place goal", self._choose_goal_place)
        self.goal_button.pack(side="left")
        label(first, "radius", padx=(8, 0))
        self.radius_var = tk.StringVar(master=win, value=f"{self.GOAL_RADIUS_CM:g}")
        goal = getattr(app, "goal", None)
        if goal is not None:
            self.radius_var.set(f"{goal.radius:g}")
        entry(first, self.radius_var, self.apply_radius)
        label(first, "cm")
        self.remove_goal_button = app._button(first, "Remove goal", lambda: app.set_goal(None))
        self.remove_goal_button.pack(side="left", padx=(8, 0))
        self.default_goal_button = app._button(first, "Save as default goal", self._save_default_goal)
        self.default_goal_button.pack(side="left", padx=(8, 0))

        def area_row():
            frame = row()
            on, length, width = getattr(app, "area_settings", (False, LENGTH_CM, WIDTH_CM))
            self.area_var = tk.BooleanVar(master=win, value=getattr(app, "work_area", None) is not None)
            self.area_box = tk.Checkbutton(
                frame, text="Work area", variable=self.area_var, command=self.apply_area, bg=BG, fg=TEXT, selectcolor=CARD_HI,
                activebackground=BG, activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0, font=(FONT, 9), cursor="hand2")
            self.area_box.pack(side="left")
            self.area_length_var = tk.StringVar(master=win, value=f"{length:g}")
            self.area_width_var = tk.StringVar(master=win, value=f"{width:g}")
            self.area_boxes = []
            for text, var in (("length", self.area_length_var), ("width", self.area_width_var)):
                label(frame, text, padx=(8, 0))
                box = entry(frame, var, self.apply_area)
                box.configure(width=5)
                self.area_boxes.append(box)
            label(frame, "cm")

        if self.sim is None:
            area_row()
            return self._show_mode()
        second = row()
        self.random_button = app._button(second, "5 random balls", self._random_balls)
        self.random_button.pack(side="left")
        self.clear_balls_button = app._button(second, "Clear", self._clear_balls)
        self.clear_balls_button.pack(side="left", padx=6)
        self.obstacle_button = app._button(second, "Add obstacle", self._toggle_obstacle_mode)
        self.obstacle_button.pack(side="left")
        self.random_blocks_button = app._button(second, "3 random obstacles", self._random_blocks)
        self.random_blocks_button.pack(side="left", padx=(6, 0))
        area_row()
        for fields in self.DIM_FIELDS:
            frame = row(drawer)
            for name, text in fields:
                label(frame, text, padx=(0, 0))
                var = self.dim_vars[name] = tk.StringVar(master=win, value=f"{getattr(app.dims, name):g}")
                self.dim_boxes.append(entry(frame, var, self.apply_dims))
        self.lands_var = tk.StringVar(master=win, value=self._lands_text())
        tk.Label(drawer, textvariable=self.lands_var, bg=BG, fg=ACCENT, font=(FONT, 9, "bold")).pack(anchor="w", padx=12, pady=(0, 8))
        self._show_mode()
        self._fit_controls(bool(getattr(app, "arena_on", False) and getattr(getattr(app, "arena_site", None), "shown", False)))

    def build_perfect(self, parent):
        """The tick that takes the pretend car's and camera's imperfections away, in a row of the simulation's window."""
        self.perfect_var = tk.BooleanVar(master=parent, value=self.sim.perfect)
        self.perfect_button = tk.Checkbutton(
            parent, text="Perfect car and camera", variable=self.perfect_var,
            command=lambda: setattr(self.sim, "perfect", bool(self.perfect_var.get())), bg=BG, fg=TEXT, selectcolor=CARD_HI,
            activebackground=BG, activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0, font=(FONT, 9), cursor="hand2")
        self.perfect_button.pack(side="right")

    def apply_area(self):
        """Take the work area's tick and sizes from the boxes; a size outside 1 to 20 m is put back as it was. Not while Collect runs:
        the places it has searched are cells of the area as it was."""
        _on, length, width = getattr(self.app, "area_settings", (False, LENGTH_CM, WIDTH_CM))
        if getattr(self.app, "arena_on", False) and self.app.arena_site.shown:
            self.area_var.set(True)
            self.app.runner.status = "In an arena the work area is the arena itself"
            return self.refresh(force=True)
        collect = getattr(self.app, "collect_window", None)
        if collect is not None and collect.active:
            self.area_length_var.set(f"{length:g}")
            self.area_width_var.set(f"{width:g}")
            self.area_var.set(getattr(self.app, "work_area", None) is not None)
            self.app.runner.status = "The work area cannot be changed while Collect is running"
            self.refresh(force=True)
            return
        sizes = []
        for var, kept in ((self.area_length_var, length), (self.area_width_var, width)):
            try:
                value = float(var.get().replace(",", "."))
            except ValueError:
                value = kept
            sizes.append(value if 100.0 <= value <= 2000.0 else kept)
        on = bool(self.area_var.get())
        if (on, *sizes) != (_on, length, width) or on != (getattr(self.app, "work_area", None) is not None):
            self.app.set_work_area(on, *sizes)
        self.area_length_var.set(f"{sizes[0]:g}")
        self.area_width_var.set(f"{sizes[1]:g}")
        self.refresh(force=True)

    def _toggle_drawer(self, drawer):
        if drawer.winfo_manager():
            drawer.pack_forget()
        else:
            drawer.pack(fill="x")
        on = bool(drawer.winfo_manager())
        self.settings_button.configure(bg=ACCENT if on else CARD_HI, fg=BG if on else TEXT)

    def _show_mode(self):
        for button, mode in ((self.ball_button, "ball"), (self.plan_button, "path"), (self.goal_button, "goal"),
                             (self.obstacle_button, "obstacle"), (self.temp_obstacle_button, "temp_obstacle"),
                             (self.arena_start_button, "arena_start"), (self.arena_goal_button, "arena_goal"),
                             (getattr(self, "arena_drop_button", None), "arena_drop"),
                             (getattr(self, "arena_marker_button", None), "arena_marker"),
                             (getattr(self, "arena_search_button", None), "arena_search")):
            if button is not None:
                on = self.click_mode == mode
                button.configure(bg=ACCENT if on else CARD_HI, fg=BG if on else TEXT)

    def _toggle_ball_mode(self):
        self.click_mode = "path" if self.click_mode == "ball" else "ball"
        self._show_mode()

    def _toggle_obstacle_mode(self):
        self.click_mode = "ball" if self.click_mode == "obstacle" else "obstacle"
        self._show_mode()

    def _toggle_temp_obstacle_mode(self):
        self.click_mode = "ball" if self.click_mode == "temp_obstacle" else "temp_obstacle"
        if self.click_mode == "temp_obstacle":
            self.app.runner.status = "Drag on the map to draw a temporary obstacle (right-click removes it)"
        self._show_mode()
        self.refresh(force=True)

    def _random_blocks(self):
        self.sim.place_random_obstacles(3)
        self.refresh(force=True)

    def _toggle_plan_mode(self):
        self.click_mode = "ball" if self.click_mode == "path" else "path"
        self._show_mode()

    # -- a measured arena --
    def _build_arena_controls(self, win, row, label, embedded=False):
        app = self.app
        self.arena_mode_var = self.arena_start_button = self.arena_goal_button = None
        self._arena_cache, self._start_drag = None, None
        site = getattr(app, "arena_site", None)
        if site is None:
            return
        first = row()
        self.arena_mode_var = tk.StringVar(master=win, value="arena" if app.arena_on else "open")
        label(first, "Map:")
        for text, value in (("Arena", "arena"), ("Open floor", "open")):
            tk.Radiobutton(first, text=text, value=value, variable=self.arena_mode_var, command=self._arena_mode_chosen, bg=BG,
                           fg=TEXT, selectcolor=CARD_HI, activebackground=BG, activeforeground=TEXT, highlightthickness=0, bd=0,
                           takefocus=0, font=(FONT, 9), cursor="hand2").pack(side="left", padx=(4, 0))
        self.arena_load_button = app._button(first, "Load arena", self._load_arena)
        self.arena_load_button.pack(side="left", padx=(8, 0))
        self.arena_start_button = app._button(first, "Set start", lambda: self._arena_click("arena_start"))
        self.arena_start_button.pack(side="left", padx=(6, 0))
        self.arena_goal_button = app._button(first, "Set goal", lambda: self._arena_click("arena_goal"))
        self.arena_goal_button.pack(side="left", padx=(6, 0))
        extra = tk.Frame(win) if embedded else row()
        self.arena_drop_button = app._button(extra, "Set drop point", lambda: self._arena_click("arena_drop"))
        self.arena_drop_button.pack(side="left")
        label(extra, "   Marker")
        self.marker_var = tk.StringVar(master=win, value="14")
        ttk.Combobox(extra, textvariable=self.marker_var, values=[str(n) for n in range(10, 16)], width=4,
                     state="readonly").pack(side="left", padx=3)
        self.arena_marker_button = app._button(extra, "Place marker", lambda: self._arena_click("arena_marker"))
        self.arena_marker_button.pack(side="left", padx=(3, 0))
        self.drop_note = tk.StringVar(master=win, value="")
        tk.Label(extra, textvariable=self.drop_note, bg=BG, fg=WARN, font=(FONT, 8), width=1, anchor="w").pack(
            side="left", fill="x", expand=True, padx=(8, 0))
        typed = tk.Frame(win) if embedded else row()          # (the simulation's window is short: these two rows are not shown there)
        label(typed, "Marker place, cm of the arena:  x")
        self.marker_x, self.marker_y = tk.StringVar(master=win), tk.StringVar(master=win)
        for var in (self.marker_x, self.marker_y):
            tk.Entry(typed, textvariable=var, width=6, bg=CARD, fg=TEXT, insertbackground=TEXT, relief="flat").pack(side="left", padx=3)
            if var is self.marker_x:
                label(typed, " y")
        app._button(typed, "Move marker", self.move_marker).pack(side="left", padx=(6, 0))
        app._button(typed, "Measure it from here", self.measure_marker).pack(side="left", padx=(6, 0))
        label(typed, "   or corner diagonal")
        self.marker_diag = tk.StringVar(master=win)
        tk.Entry(typed, textvariable=self.marker_diag, width=5, bg=CARD, fg=TEXT, insertbackground=TEXT, relief="flat").pack(side="left", padx=3)
        app._button(typed, "Set diagonal", self.move_marker_diagonal).pack(side="left")
        point = tk.Frame(win) if embedded else row()
        label(point, "Own search point, cm of the arena:  x")
        self.point_x, self.point_y = tk.StringVar(master=win), tk.StringVar(master=win)
        for var in (self.point_x, self.point_y):
            tk.Entry(point, textvariable=var, width=6, bg=CARD, fg=TEXT, insertbackground=TEXT, relief="flat").pack(side="left", padx=3)
            if var is self.point_x:
                label(point, " y")
        app._button(point, "Add / remove", self.add_search_point).pack(side="left", padx=(6, 0))
        self.arena_search_button = app._button(point, "Click on the map", lambda: self._arena_click("arena_search"))
        self.arena_search_button.pack(side="left", padx=(6, 0))
        label(point, "  (snaps to the nearest graph node; adding one that is there takes it away)")
        label(typed, "  (the number is the Marker box above; the map shows how far outside the tape each one is)")
        self.marker_var.trace_add("write", lambda *_: self._fill_marker_entries())
        self._fill_marker_entries()
        second = row()
        label(second, "Ball search: every")
        self.spacing_var = tk.StringVar(master=win, value=str(site.spacing))
        spacing = ttk.Combobox(second, textvariable=self.spacing_var, values=[str(s) for s in ARENA_SPACINGS], width=4, state="readonly")
        spacing.pack(side="left", padx=3)
        spacing.bind("<<ComboboxSelected>>", lambda e: self.apply_search_choice())
        label(second, "cm, order by")
        self.method_var = tk.StringVar(master=win, value=arena_route.METHODS[site.method])
        self.method_box = ttk.Combobox(second, textvariable=self.method_var, values=list(arena_route.METHODS.values()), width=24,
                                       state="readonly")
        self.method_box.pack(side="left", padx=3)
        self.method_box.bind("<<ComboboxSelected>>", lambda e: self.apply_search_choice())
        third = row()
        label(third, "To the goal and back by")
        self.algorithm_var = tk.StringVar(master=win, value=arena_route.WAYS[site.algorithm])
        self.algorithm_box = ttk.Combobox(third, textvariable=self.algorithm_var, values=list(arena_route.WAYS.values()), width=18,
                                          state="readonly")
        self.algorithm_box.pack(side="left", padx=3)
        self.algorithm_box.bind("<<ComboboxSelected>>", lambda e: self.apply_search_choice())
        fixes = third if embedded else row()                  # (the simulation's window is short: one row less there)
        self.wall_fix_var = tk.BooleanVar(master=win, value=False)
        tk.Checkbutton(fixes, text="Correct position from wall markers", variable=self.wall_fix_var,
                       command=app._wall_fix_toggled, bg=BG, fg=TEXT, selectcolor=CARD_HI, activebackground=BG,
                       activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0, font=(FONT, 9),
                       cursor="hand2").pack(side="left", padx=(12 if embedded else 0, 0))
        self.wall_fix_text = tk.StringVar(master=win, value="")
        tk.Label(fixes, textvariable=self.wall_fix_text, bg=BG, fg=MUTED, font=(FONT, 8), width=1, anchor="w").pack(
            side="left", fill="x", expand=True, padx=(8, 0))
        shows = row()
        label(shows, "Show:")
        self.arena_view_var = tk.StringVar(master=win, value="both")
        for text, value in (("arena picture", "picture"), ("searched floor", "searched"), ("both", "both")):
            tk.Radiobutton(shows, text=text, value=value, variable=self.arena_view_var, command=lambda: self.refresh(force=True),
                           bg=BG, fg=TEXT, selectcolor=CARD_HI, activebackground=BG, activeforeground=TEXT, highlightthickness=0,
                           bd=0, takefocus=0, font=(FONT, 9), cursor="hand2").pack(side="left", padx=(4, 0))
        if embedded:                                        # the simulation's window is short: the drop-point controls share this row
            extra.configure(bg=BG)
            extra.pack(in_=shows, side="left", fill="x", expand=True, padx=(12, 0))
        self.arena_info_var = tk.StringVar(master=win, value="")
        tk.Label(win, textvariable=self.arena_info_var, bg=BG, fg=MUTED, font=(FONT, 8), anchor="w", justify="left").pack(
            fill="x", padx=12)
        self._show_arena_info()

    def _arena_view(self):
        var = getattr(self, "arena_view_var", None)
        return "both" if var is None else var.get()

    def _covered(self, memory):
        """The share of the arena's own floor (not what stands on it) that the camera has looked at, 0 to 1."""
        site = self.app.arena_site
        size, arena = memory.cell_cm, site.arena
        corners = [site.to_map(p) for p in ((0, 0), (arena.width, 0), (arena.width, arena.length), (0, arena.length))]
        low = memory.cell_of(min(x for x, _ in corners), min(y for _, y in corners))
        high = memory.cell_of(max(x for x, _ in corners), max(y for _, y in corners))
        key = (site.start, low, high, size)
        if getattr(self, "_floor_cells", (None,))[0] != key:
            floor = []
            solid = [np.float32(polygon) for polygon in site.obstacles_map()]
            for i in range(low[0], high[0] + 1):
                for j in range(low[1], high[1] + 1):
                    centre = memory.center((i, j))
                    if site.contains(centre) and not any(cv2.pointPolygonTest(p, (float(centre[0]), float(centre[1])), False) >= 0
                                                         for p in solid):
                        floor.append((i, j))
            self._floor_cells = (key, floor)
        floor = self._floor_cells[1]
        return sum(cell in memory.cells for cell in floor) / len(floor) if floor else 0.0

    def _fit_controls(self, in_arena):
        """In an arena the goal, the obstacles and the work area come from the arena: their controls are put away."""
        goal_row = self.goal_button.master
        if not hasattr(goal_row, "all_packed"):
            goal_row.all_packed = [(widget, widget.pack_info()) for widget in goal_row.pack_slaves()]
        open_goal = [widget for widget, _ in goal_row.all_packed if widget is not self.temp_obstacle_button]
        arena_goal = [widget for widget in (self.ball_button, self.temp_obstacle_button) if widget is not None]
        show_only(goal_row, arena_goal if in_arena else open_goal)
        if self.random_button is not None:
            show_only(self.random_button.master, [self.random_button, self.clear_balls_button] if in_arena else None)
        show_only(self.area_box.master, [] if in_arena else None)
        if self.sim is not None:
            if not in_arena and self.click_mode == "temp_obstacle":
                self.click_mode = "ball"
                self._show_mode()
            if hasattr(self, "hint_label"):
                self.hint_label.configure(text=(
                    "Click to add a ball (Add ball) or a path point (Plan path); drag to draw a temporary obstacle (Add temp "
                    "obstacle). Right-click removes a ball or temporary obstacle, else the last point." if in_arena else
                    "Click to add a ball (Add ball) or a path point (Plan path); drag to draw an obstacle (Add obstacle). Right-click "
                    "removes a ball or obstacle, else the last point."))

    def _draw_way(self, c, px):
        """The way being driven, as the chosen algorithm found it: from the car through the points still to come."""
        runner, tr = self.app.runner, self.app.tracker
        if not runner.active:
            return
        ahead = [(step[1], step[2]) for step in runner.steps[runner.idx:] if step[0] == "goto"]
        if not ahead:
            return
        points = [px(tr.x, tr.y)] + [px(x, y) for x, y in ahead]
        c.create_line(*[v for point in points for v in point], fill=WAY_COLOUR, width=4, capstyle="round", tags=("arena_way",))
        for x, y in points[1:]:
            c.create_oval(x - 4, y - 4, x + 4, y + 4, fill=WAY_COLOUR, outline="#ffffff", tags=("arena_way",))
        c.create_text(8, 8, anchor="nw", fill=WAY_COLOUR, font=(FONT, 9, "bold"), tags=("arena_way",),
                      text=f"pink: the way by {arena_route.WAYS[self.app.arena_site.algorithm]}")

    def _arena_mode_chosen(self):
        if not self.app.set_arena_mode(self.arena_mode_var.get() == "arena"):
            self.arena_mode_var.set("arena" if self.app.arena_on else "open")
        self._show_arena_info()
        self.refresh(force=True)

    def _collecting(self):
        collect = getattr(self.app, "collect_window", None)
        return collect is not None and collect.active

    def _load_arena(self):
        if self._collecting():
            self.app.runner.status = "The arena cannot be changed while Collect is running"
            return
        picture = filedialog.askopenfilename(parent=self.win, title="The arena's top-view picture",
                                             filetypes=[("Pictures", "*.jpg *.jpeg *.png"), ("All files", "*.*")])
        if not picture:
            return
        graph = filedialog.askopenfilename(parent=self.win, title="The arena's graph file", filetypes=[("Graph (JSON)", "*.json")])
        if graph:
            self.load_arena(picture, graph)

    def load_arena(self, picture, graph):
        """Take these two files as the arena. False, with the reason in the status, when they do not do."""
        site = self.app.arena_site
        try:
            with Image.open(picture) as image:
                size = image.size
            site.load(picture, graph, size)
        except (OSError, ValueError) as error:
            self.app.runner.status = f"Arena not loaded: {error}"
            self.refresh(force=True)
            return False
        self._arena_cache = None
        if self.sim is not None:
            self.sim.temp_obstacles.clear()
        self.app.runner.status = "Arena loaded: set the start and the goal"
        self.app.arena_on = True
        self.arena_mode_var.set("arena")
        self.app.apply_arena()
        self.fit()
        self._show_arena_info()
        return True

    def _arena_click(self, mode):
        site = self.app.arena_site
        if site.arena is None or self._collecting():
            self.app.runner.status = "Load an arena first" if site.arena is None else "Not while Collect is running"
            return
        if self.click_mode == mode:
            self.click_mode = self._back_mode
        else:
            if self.click_mode not in ("arena_start", "arena_goal", "arena_drop", "arena_marker", "arena_search"):
                self._back_mode = self.click_mode
            self.click_mode = mode
            self.app.arena_on = True
            self.arena_mode_var.set("arena")
            self.app.runner.status = ("Click where the car starts and drag the way it faces" if mode == "arena_start"
                                      else "Click where the goal is" if mode == "arena_goal"
                                      else "Click outside the arena for the drop point (inside: remove it)" if mode == "arena_drop"
                                      else "Click near a graph node to add a search point (again: remove it)" if mode == "arena_search"
                                      else "Click where the marker stands (on it again: remove it)")
        self._show_mode()
        self.refresh(force=True)

    def set_arena_start(self, a, b):
        """a, b: map places of the press and the release of a drag: the start, and the way the car faces (a click: away)."""
        site = self.app.arena_site
        here, there = site.from_map(a), site.from_map(b)
        heading = arena_route.heading_of(here, there) if math.dist(here, there) > 5.0 else 0.0
        try:
            site.set_start(here, heading)
        except ValueError as error:
            self.app.runner.status = str(error)
        else:
            self.app.runner.status = "Start set" + ("" if site.goal is not None else ": now set the goal")
        self.click_mode = self._back_mode
        self._after_arena_change()

    def set_arena_goal(self, place):
        site = self.app.arena_site
        try:
            site.set_goal(site.from_map(place), self.app.dims)
        except ValueError as error:
            self.app.runner.status = f"Goal not set: {error}"
        else:
            self.app.runner.status = "Goal set"
        self.click_mode = self._back_mode
        self._after_arena_change()

    def set_arena_drop(self, place):
        site = self.app.arena_site
        try:
            site.set_drop(site.from_map(place), self.app.dims)
        except ValueError as error:
            self.app.runner.status = f"Drop point not set: {error}"
            self.drop_note.set(self.app.runner.status)
        else:
            self.app.runner.status = ("Drop point removed" if site.drop is None else
                                      f"Drop point at x {site.drop[0]:.0f}, y {site.drop[1]:.0f} cm of the arena, "
                                      f"{math.dist(site.drop, site.goal):.0f} cm from the goal node: place a marker behind it")
            self.drop_note.set(self.app.runner.status)
        self.click_mode = self._back_mode
        self._after_arena_change()

    def _marker_layout(self):
        site = self.app.arena_site
        path = data_file("arena") / "wall_markers.json"
        return path, wall_markers.load_layout(path, site.arena.width, site.arena.length)[0]

    def _pick_marker(self, place):
        """A click on a drawn marker chooses it (its x, y go in the boxes to edit) instead of adding a path point."""
        site = getattr(self.app, "arena_site", None)
        if site is None or not (self.app.arena_on and site.shown):
            return False
        where = site.from_map(place)
        near = [(math.dist(p, where), n) for n, p in self._marker_layout()[1].items() if math.dist(p, where) <= 6.0]
        if not near:
            return False
        number = min(near)[1]
        if self.click_mode == "arena_marker" and number == int(self.marker_var.get()):
            return False                                   # the same one again: place/remove as before
        self.marker_var.set(str(number))
        self.click_mode = self._back_mode if self.click_mode == "arena_marker" else self.click_mode
        self.drop_note.set(f"Marker {number} chosen: change x, y and press Move marker, or press Place marker and click its new place")
        self._after_arena_change()
        return True

    def _fill_marker_entries(self):
        try:
            place = self._marker_layout()[1].get(int(self.marker_var.get()))
        except (ValueError, AttributeError):
            return
        self.marker_diag.set("" if place is None else self._diagonal(place))
        self.marker_x.set("" if place is None else f"{place[0]:g}")
        self.marker_y.set("" if place is None else f"{place[1]:g}")

    def add_search_point(self):
        site = self.app.arena_site
        if site.arena is None or self._collecting():
            self.drop_note.set("Load an arena first" if site.arena is None else "Not while Collect is running")
            return
        try:
            place = (float(self.point_x.get()), float(self.point_y.get()))
        except ValueError:
            self.drop_note.set("Type the x and y of the search point first, in cm")
            return
        try:
            site.use_dims(self.app.dims)
            message, node = site.toggle_search_point(place)
        except ValueError as error:
            self.drop_note.set(f"Search point not added: {error}")
            return
        self.point_x.set(f"{node[0]:g}")
        self.point_y.set(f"{node[1]:g}")
        self.app.runner.status = message
        self.drop_note.set(message)
        self._show_arena_info()
        self.refresh(force=True)

    def click_search_point(self, place):
        """A click adds a search point at the nearest graph node, or takes away one clicked on again. The mode stays on."""
        site = self.app.arena_site
        try:
            site.use_dims(self.app.dims)
            message, node = site.toggle_search_point(site.from_map(place))
        except ValueError as error:
            message = f"Search point not added: {error}"
        else:
            self.point_x.set(f"{node[0]:g}")
            self.point_y.set(f"{node[1]:g}")
        self.app.runner.status = message
        self.drop_note.set(message)
        self._show_arena_info()
        self.refresh(force=True)

    def _corner(self, place):
        site = self.app.arena_site
        return (0.0 if place[0] < site.arena.width / 2 else float(site.arena.width),
                0.0 if place[1] < site.arena.length / 2 else float(site.arena.length))

    def _diagonal(self, place):
        """The straight distance from the nearest tape corner, when the marker is outside it on both sides, else ''."""
        corner = self._corner(place)
        if (place[0] - corner[0]) * (1 if corner[0] else -1) <= 0 or (place[1] - corner[1]) * (1 if corner[1] else -1) <= 0:
            return ""
        return f"{math.dist(place, corner):.0f}"

    def move_marker_diagonal(self):
        """Put the chosen marker on the diagonal out from the nearest tape corner, this far (cm) from the corner."""
        site, number = self.app.arena_site, int(self.marker_var.get())
        try:
            d = float(self.marker_diag.get())
            where = (float(self.marker_x.get()), float(self.marker_y.get()))
        except ValueError:
            self.drop_note.set("Type the diagonal in cm")
            return
        corner = self._corner(where)
        step = d / math.sqrt(2.0)
        self.marker_x.set(f"{corner[0] + (step if corner[0] else -step):.1f}")
        self.marker_y.set(f"{corner[1] + (step if corner[1] else -step):.1f}")
        self.move_marker()

    def measure_marker(self):
        """Put the chosen marker where the camera sees it from the car's place on the map: stand the car where the map is right
        (the start, or the goal node), facing the marker, and press. Nothing to measure with a ruler."""
        site, number = self.app.arena_site, int(self.marker_var.get())
        camera = getattr(self.app, "camera", None)
        _, rgb = camera.snapshot() if camera is not None else (None, None)
        if rgb is None:
            self.drop_note.set("No camera picture")
            return
        seen = wall_markers.sight(wall_markers.see(rgb), number, rgb.shape[1], self.app.dims.fov)
        if seen is None:
            self.drop_note.set(f"Marker {number} is not in the picture (or too small): face it from nearer")
            return
        ahead, right = seen
        t = self.app.tracker
        h = math.radians(t.heading)
        place = (t.x - ahead * math.sin(h) + right * math.cos(h), t.y + ahead * math.cos(h) + right * math.sin(h))
        self.marker_x.set(f"{site.from_map(place)[0]:.1f}")
        self.marker_y.set(f"{site.from_map(place)[1]:.1f}")
        self.move_marker()
        self.drop_note.set(f"Marker {number} measured: {ahead:.0f} cm ahead, {right:+.0f} cm to the right of the car; {self.drop_note.get()}")

    def move_marker(self):
        """Put the chosen marker at the typed x, y (arena cm; a negative x or y is outside the tape)."""
        site, number = self.app.arena_site, int(self.marker_var.get())
        try:
            where = (round(float(self.marker_x.get()), 1), round(float(self.marker_y.get()), 1))
        except ValueError:
            self.drop_note.set("Type the x and y in cm")
            return
        path, markers = self._marker_layout()
        markers[number] = where
        wall_markers.save_layout(path, site.arena.width, site.arena.length, markers)
        far = "" if site.drop is None else f", {math.dist(where, site.drop):.0f} cm from the drop point"
        self.app.runner.status = f"Marker {number} moved to x {where[0]:g}, y {where[1]:g} cm of the arena{far}"
        self.drop_note.set(self.app.runner.status)
        self.app._wall_fix_toggled()
        self._after_arena_change()

    def set_arena_marker(self, place):
        site, number = self.app.arena_site, int(self.marker_var.get())
        path, markers = self._marker_layout()
        where = tuple(round(v, 1) for v in site.from_map(place))
        if number in markers and math.dist(markers[number], where) < 6.0:
            del markers[number]
            self.app.runner.status = f"Marker {number} removed"
        else:
            markers[number] = where
            far = "" if site.drop is None else f", {math.dist(where, site.drop):.0f} cm from the drop point"
            self.app.runner.status = f"Marker {number} at x {where[0]:.0f}, y {where[1]:.0f} cm of the arena{far}"
        wall_markers.save_layout(path, site.arena.width, site.arena.length, markers)
        self.drop_note.set(self.app.runner.status)
        self.click_mode = self._back_mode
        self.app._wall_fix_toggled()                       # read the places again
        self._after_arena_change()

    def _draw_drop_guide(self, c, px):
        """While the drop point is being placed: the ring it must lie between, round the goal node."""
        site = self.app.arena_site
        c.delete("drop_guide")
        if self.click_mode != "arena_drop" or site.goal is None:
            return
        x0, y0 = px(*site.goal_map())
        for cm, text in ((math.ceil(site.stop_short()), "least"), (DROP_MOST_CM, "most")):
            r = abs(px(site.goal_map()[0] + cm, site.goal_map()[1])[0] - x0)
            c.create_oval(x0 - r, y0 - r, x0 + r, y0 + r, outline=WARN, dash=(4, 4), width=2, tags=("drop_guide",))
            c.create_text(x0, y0 - r - 7, text=f"{cm:g} cm ({text})", fill=WARN, font=(FONT, 8, "bold"), tags=("drop_guide",))
        c.create_text(8, 28, anchor="nw", fill=WARN, font=(FONT, 9, "bold"), tags=("drop_guide",),
                      text="click between the two rings, outside the arena")

    def _draw_drop_distances(self, c, px):
        """The drop point: the goal node to it, and it to the marker behind it, as measured lines with their cm."""
        site = self.app.arena_site
        c.delete("drop_line")
        if site.drop is None or site.goal is None or not self.app.arena_on:
            return
        legs = [(site.goal, site.drop)]
        far = math.dist(site.goal, site.drop)
        layout = self._marker_layout()[1]
        behind = [(math.dist(place, site.drop), place) for place in layout.values()
                  if math.dist(place, site.goal) > far and math.dist(place, site.drop) <= 60.0]
        if behind:
            legs.append((site.drop, min(behind)[1]))
        for a, b in legs:
            (x1, y1), (x2, y2) = px(*site.to_map(a)), px(*site.to_map(b))
            c.create_line(x1, y1, x2, y2, fill=WARN, width=2, dash=(6, 3), tags=("drop_line",))
            c.create_text((x1 + x2) / 2 + 22, (y1 + y2) / 2, text=f"{math.dist(a, b):.0f} cm", fill=WARN, anchor="w",
                          font=(FONT, 9, "bold"), tags=("drop_line",))
        x, y = px(*site.to_map(site.drop))
        c.create_oval(x - 4, y - 4, x + 4, y + 4, fill=WARN, outline="#ffffff", tags=("drop_line",))
        c.create_text(x - 8, y, text="drop", fill=WARN, anchor="e", font=(FONT, 8, "bold"), tags=("drop_line",))

    def _draw_markers(self, c, px):
        site = self.app.arena_site
        path = data_file("arena") / "wall_markers.json"
        c.delete("wall_marker")
        if not (self.app.arena_on and site.shown and path.exists()):
            return
        for number, place in self._marker_layout()[1].items():
            x, y = px(*site.to_map(place))
            c.create_rectangle(x - 7, y - 7, x + 7, y + 7, fill="#ffffff", outline="#000000", tags=("wall_marker",))
            c.create_text(x, y, text=str(number), fill="#000000", font=(FONT, 7, "bold"), tags=("wall_marker",))
            out_x = max(-place[0], place[0] - site.arena.width, 0.0)
            out_y = max(-place[1], place[1] - site.arena.length, 0.0)
            c.create_text(x + 10, y + 9, anchor="nw", fill="#ffffff", font=(FONT, 7), tags=("wall_marker",),
                          text=f"{out_x:.0f} out" if not out_y else (f"{out_y:.0f} out" if not out_x else
                                                                  f"{out_x:.0f} / {out_y:.0f} out, diagonal {math.hypot(out_x, out_y):.0f}"))

    def _after_arena_change(self):
        self._arena_cache = None
        self.app.apply_arena()
        self._fill_marker_entries()
        self._show_mode()
        self._show_arena_info()
        self.fit()

    def apply_search_choice(self):
        site = self.app.arena_site
        if self._collecting():
            self.spacing_var.set(str(site.spacing))
            self.method_var.set(arena_route.METHODS[site.method])
            self.algorithm_var.set(arena_route.WAYS[site.algorithm])
            self.app.runner.status = "The search cannot be changed while Collect is running"
            return
        site.spacing = int(self.spacing_var.get())
        site.method = next(key for key, name in arena_route.METHODS.items() if name == self.method_var.get())
        site.algorithm = next(key for key, name in arena_route.WAYS.items() if name == self.algorithm_var.get())
        if site.arena is not None:
            site.save()
        self._show_arena_info()
        self.refresh(force=True)

    def _show_arena_info(self):
        """How long the search is by each method, so that they can be compared."""
        site = self.app.arena_site
        self._arena_route = []
        if site.arena is None:
            self.arena_info_var.set("No arena loaded.")
            return
        if not site.ready:
            self.arena_info_var.set("Set the start and the goal.")
            return
        site.use_dims(self.app.dims)
        lengths = []
        for key, name in arena_route.METHODS.items():
            places, _turns, cm = site.search_points(key)
            if key == "exact" and len(places) - 1 > arena_route.EXACT_MOST:
                name = f"{name} (in groups)"                  # too many points to be sure of the best order of all
            lengths.append(f"{name}: {cm / 100:.1f} m")
            if key == site.method:
                self._arena_route = places
        if not self._arena_route:
            self._arena_route = site.search_points()[0]
        self.arena_info_var.set(f"{len(self._arena_route)} search points.  " + "   ".join(lengths[:2]) + "\n" + "   ".join(lengths[2:]))

    def _draw_arena(self, c, px, w, h):
        """The arena's picture with the fine graph on it, turned and moved into the map's frame; the search graph and order."""
        site = self.app.arena_site
        arena = site.arena
        with_picture = self._arena_view() != "searched"
        key = (self.tf, site.start, str(site.picture), with_picture)
        if self._arena_cache is None or self._arena_cache[0] != key:
            base = None
            if site.picture is not None and with_picture:
                try:
                    with Image.open(site.picture) as image:
                        base = np.array(image.convert("RGB").resize((int(arena.width * 3), int(arena.length * 3))))
                except OSError:
                    base = None
            if base is None:
                base = np.full((int(arena.length * 3), int(arena.width * 3), 3), 200 if with_picture else 40, np.uint8)
            height = base.shape[0]
            for a, b in arena.edges:
                ends = [(int(x * 3), int(height - y * 3)) for x, y in (arena.nodes[a], arena.nodes[b])]
                cv2.line(base, ends[0], ends[1], (70, 150, 90), 1, cv2.LINE_AA)
            for (x, y), turn in zip(arena.nodes, arena.turns):          # small orange: the car can only pass, not turn there
                cv2.circle(base, (int(x * 3), int(height - y * 3)), 4 if turn else 2, (25, 100, 45) if turn else (255, 140, 0),
                           -1, cv2.LINE_AA)
            corners = [(0.0, arena.length), (arena.width, arena.length), (0.0, 0.0)]           # top left, top right, bottom left
            source = np.float32([(0, 0), (base.shape[1], 0), (0, base.shape[0])])
            target = np.float32([px(*site.to_map(corner)) for corner in corners])
            matrix = cv2.getAffineTransform(source, target)
            background = tuple(int(BG[i:i + 2], 16) for i in (1, 3, 5))
            warped = cv2.warpAffine(base, matrix, (w, h), flags=cv2.INTER_LINEAR, borderValue=background)
            self._arena_cache = (key, ImageTk.PhotoImage(Image.fromarray(warped), master=c))
        c.create_image(0, 0, anchor="nw", image=self._arena_cache[1], tags=("arena",))
        coarse = site.coarse()
        for a, b in coarse.edges:
            c.create_line(*px(*site.to_map(coarse.nodes[a])), *px(*site.to_map(coarse.nodes[b])), fill="#0b5d1e", width=2,
                          tags=("arena_search",))
        collect = getattr(self.app, "collect_window", None)
        states = getattr(collect, "point_states", {})
        for place in getattr(self, "_arena_route", []):
            x, y = px(*place)
            state = states.get(collect.point_key(place)) if states else None
            if state is None:                                     # not come to yet
                c.create_oval(x - 5, y - 5, x + 5, y + 5, fill="#0b5d1e", outline="#ffffff", tags=("arena_point",))
                continue
            colour, mark, _ = POINT_STATES[state]
            c.create_oval(x - 8, y - 8, x + 8, y + 8, fill=colour, outline="#ffffff", tags=("arena_point", f"point_{state}"))
            c.create_text(x, y, text=mark, fill="#ffffff", font=(FONT, 8, "bold"), tags=("arena_point",))
        if states:
            counts = [f"{mark} {words}: {sum(1 for s in states.values() if s == name)}"
                      for name, (_, mark, words) in POINT_STATES.items()]
            c.create_text(8, h - 8, anchor="sw", fill=TEXT, font=(FONT, 9, "bold"), tags=("point_legend",),
                          text="search points   " + "    ".join(counts))
        queue = getattr(getattr(self.app, "collect_window", None), "_arena_current", None)
        if queue is not None:
            x, y = px(*queue[0])
            c.create_oval(x - 9, y - 9, x + 9, y + 9, outline="#a371f7", width=3, tags=("arena_next",))

    def _choose_goal_place(self):
        """The next click places the goal area (pressing again changes your mind)."""
        if self.click_mode == "goal":
            self.click_mode = self._back_mode
        else:
            self._back_mode, self.click_mode = self.click_mode, "goal"
        self._show_mode()

    def radius(self):
        try:
            cm = float(self.radius_var.get().replace(",", "."))
        except ValueError:
            return self.GOAL_RADIUS_CM
        return min(max(cm, self.GOAL_LEAST_CM), self.GOAL_MOST_CM) if math.isfinite(cm) else self.GOAL_RADIUS_CM

    def _save_default_goal(self):
        """The goal as it is now (or none) is the one every new start begins with."""
        goal = getattr(self.app, "goal", None)
        try:
            save_goal(self.app.goal_file, None if goal is None else (goal.x, goal.y, goal.radius))
        except OSError as error:
            self.app.runner.status = f"Could not save the default goal: {error}"
        else:
            self.app.runner.status = ("Saved: the goal area now starts at x %.0f, y %.0f cm, radius %.0f cm" % (goal.x, goal.y, goal.radius)
                                      if goal is not None else "Saved: the program now starts without a goal area")
        self.refresh(force=True)

    def apply_radius(self):
        cm, goal = self.radius(), getattr(self.app, "goal", None)
        self.radius_var.set(f"{cm:g}")
        if goal is not None and goal.radius != cm:
            self.app.set_goal(Goal(goal.x, goal.y, cm))

    def _random_balls(self):
        if getattr(self.app, "arena_on", False) and self.app.arena_site.ready:
            self._random_arena_balls(5)
            return self.refresh(force=True)
        self.sim.place_random(5)
        self.refresh(force=True)

    def _random_arena_balls(self, n):
        """Balls on the arena itself, clear of the obstacles, the goal and the car."""
        site, sim = self.app.arena_site, self.sim
        placed = 0
        for _ in range(5000):
            if placed == n:
                return
            spot = (sim.random.uniform(12.0, site.arena.width - 12.0), sim.random.uniform(12.0, site.arena.length - 12.0))
            ball = list(site.to_map(spot))
            near = [corner for dx, dy in ((12, 0), (-12, 0), (0, 12), (0, -12), (0, 0)) for corner in [(ball[0] + dx, ball[1] + dy)]]
            if (any(sim.obstacle_at(p) is not None or sim.temp_obstacle_at(p) is not None for p in near)
                    or math.dist(ball, site.goal_map()) < 40.0
                    or math.dist(ball, (sim.x, sim.y)) < 35.0 or any(math.dist(ball, other) < 15.0 for other in sim.balls)):
                continue
            sim.balls.append(ball)
            placed += 1

    def _clear_balls(self):
        """Take the balls and the obstacles off the pretend floor (an arena's own obstacles stay)."""
        self.sim.balls.clear()
        self.sim.temp_obstacles.clear()
        if not (getattr(self.app, "arena_on", False) and self.app.arena_site.shown):
            self.sim.obstacles.clear()
        self.sim.touched = False
        collect = getattr(self.app, "collect_window", None)
        if collect is not None:
            collect.point_states = {}
        self.refresh(force=True)

    def _lands_text(self):
        inside = drop_inside_cm(self.app.dims)
        where = f"{inside:g} cm inside" if inside >= 0 else f"{-inside:g} cm outside"
        return f"Released into the goal area, the ball lands {where} its edge."

    def apply_dims(self):
        old, values = self.app.dims, {}
        for name, var in self.dim_vars.items():
            try:
                value = float(var.get().replace(",", "."))
            except ValueError:
                continue
            if 0 < value < (150 if name == "fov" else 1000):
                values[name] = value
        new = replace(old, **values)
        if new != old:
            self.app.set_dims(new)
        for name, var in self.dim_vars.items():
            var.set(f"{getattr(self.app.dims, name):g}")           # as kept
        self.lands_var.set(self._lands_text())
        self.refresh(force=True)

    # -- how paths are driven (see helpers/path_settings.py) --
    SETTING_ROWS = (
        ("Stop before an obstacle:", "stop_closed_cm", "cm arm closed,", "stop_default_cm", "cm arm default,",
         "stop_other_cm", "cm else"),
        ("By hand: slow to 50% when closer than", "hand_slow_cm", "cm beyond the stop distance (0 = never)"),
        ("Drive at", ("fast_pct", SPEEDS), "% until", "slow_within_cm", "cm from a point, then at", ("slow_pct", SPEEDS), "%"),
        ("A point is reached within", "arrive_cm", "cm.  Turn if over", "turn_within_deg", "° off, asking",
         "turn_extra_deg", "° extra"),
        ("Wheels differ by over", "differ_cm", "cm and", "differ_pct", "%: trust the", ("trust", TRUSTS), "wheel"),
        ("Straight assist", ("assist", ASSISTS), "   Hand driving stops at obstacles", ("manual_guard", SWITCH)),
    )

    def _build_settings(self, win):
        # a read-only box keeps its own pale colours unless the style says otherwise: its text could not be read
        style = ttk.Style(win)
        style.configure("Dark.TCombobox", fieldbackground=CARD_HI, background=CARD_HI, foreground=TEXT, arrowcolor=TEXT)
        style.map("Dark.TCombobox", fieldbackground=[("readonly", CARD_HI)], foreground=[("readonly", TEXT)],
                  selectbackground=[("readonly", CARD_HI)], selectforeground=[("readonly", TEXT)])
        self.setting_vars = {}
        for parts in self.SETTING_ROWS:
            row = tk.Frame(win, bg=BG)
            row.pack(fill="x", padx=12, pady=(5, 0))
            for part in parts:
                if isinstance(part, tuple):                      # a choice
                    name, options = part
                    var = self.setting_vars[name] = tk.StringVar(master=win)
                    box = ttk.Combobox(row, textvariable=var, values=[str(o) for o in options], state="readonly",
                                       width=max(len(str(o)) for o in options) + 1, font=(FONT, 9), style="Dark.TCombobox")
                    box.pack(side="left", padx=3)
                    box.bind("<<ComboboxSelected>>", lambda e: self.apply_settings())
                elif part.endswith(("_cm", "_deg", "_pct")):     # a number
                    var = self.setting_vars[part] = tk.StringVar(master=win)
                    entry = tk.Entry(row, textvariable=var, width=4, justify="center", bg=CARD_HI, fg=TEXT, insertbackground=TEXT,
                                     relief="flat", highlightthickness=1, highlightbackground=LINE)
                    entry.pack(side="left", padx=3)
                    entry.bind("<Return>", lambda e: self.apply_settings())
                    entry.bind("<FocusOut>", lambda e: self.apply_settings())
                else:
                    tk.Label(row, text=part, bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self._show_settings()

    def _show_settings(self):
        for name, var in self.setting_vars.items():
            value = getattr(self.app.path_settings, name)
            var.set(f"{value:g}" if isinstance(value, float) else str(value))

    def apply_settings(self):
        self.app.apply_path_settings(**{name: var.get() for name, var in self.setting_vars.items()})
        self._show_settings()                                    # as kept: a value out of range was brought inside it

    def _run_plan(self):
        self.apply_settings()                                    # a number still being typed counts
        if self.sim is not None and not self.waypoints and not self.app.runner.active:
            self.click_mode = "path"                             # nothing to drive yet: start planning, and say how
            self._show_mode()
            self.app.runner.status = "Click the map to place the path points, then press Run path"
            return
        fence = self.app.fence()
        if fence is not None and self.waypoints:                 # a point the car may not stand at is moved to the nearest that it may
            kept = [fence.clamp(point) for point in self.waypoints]
            moved = sum(1 for was, now in zip(self.waypoints, kept) if now is None or math.dist(was, now) > 0.5)
            self.waypoints = [point for point in kept if point is not None]
            self._plan_note = f"{moved} point{'' if moved == 1 else 's'} moved inside the work area" if moved else ""
        self.app.path_run_plan(self.waypoints)

    def _return(self):
        self.apply_settings()
        self.app.path_return()

    def close(self):
        self.app.path_window = None
        self.release_touch()
        self.win.destroy()

    # -- the touchpad --
    def _hook_touch(self):
        try:
            self.canvas.update_idletasks()
            self.touch = touchpad.TouchHook(self.canvas.winfo_id())
        except OSError:
            self.touch = None                    # Tk's own events are used then (no sideways scrolling)
        else:
            self.win.after(self.TOUCH_POLL_MS, self._touch_loop)

    def release_touch(self):
        if self.touch is not None:
            self.touch.detach()
            self.touch = None

    def _touch_loop(self):
        if self.touch is None:
            return
        self._poll_touch()
        self.win.after(self.TOUCH_POLL_MS, self._touch_loop)

    def _poll_touch(self):
        """Apply the gestures that have arrived since the last look."""
        if self.touch is None:
            return
        events = self.touch.take()
        if not events:
            return
        left, top = self.canvas.winfo_rootx(), self.canvas.winfo_rooty()
        lines = []
        for sideways, ctrl, delta, x, y in events:
            self._gesture(sideways, ctrl, delta, x - left, y - top)
            lines.append(f"{'sideways' if sideways else 'vertical'} {delta:+d}{' with Ctrl' if ctrl else ''} -> "
                         f"{'zoom' if ctrl else 'drag'}")
        self._log_touch(lines)

    def _log_touch(self, lines):
        try:
            if self.touch_log.exists() and self.touch_log.stat().st_size > self.TOUCH_LOG_BYTES:
                self.touch_log.unlink()
        except OSError:
            pass
        for line in lines:
            append_log(self.touch_log, line)

    def _gesture(self, sideways, ctrl, delta, x, y):
        """One scroll from the touchpad (or a wheel) at the pixel (x, y). With Ctrl it is a pinch: zoom. Otherwise two fingers
        moving together: the map is dragged with them (scrolling up moves it down, scrolling right moves it left)."""
        if ctrl:
            self.zoom(self.PINCH_STEP ** (delta / 120.0), at=(x, y))
        elif sideways:
            self._two_finger_move(-delta * self.PAN_PX, 0)
        else:
            self._two_finger_move(0, delta * self.PAN_PX)

    def _pinch(self, event):
        self._gesture(False, True, event.delta, event.x, event.y)

    def _two_finger_move(self, dx, dy):
        """Drag the map by (dx, dy) pixels."""
        if self.tf is None:
            return
        cx, cy, scale, w, h = self.tf
        self.view = (cx - dx / scale, cy + dy / scale, min(w, h) / 2 / scale)
        self.refresh(force=True)

    def apply_speed(self):
        try:
            value = float(self.speed_var.get())
            if value > 0:
                self.app.tracker.cm_per_s_100 = value
                speed_file = getattr(self.app, "speed_file", None)
                if speed_file is not None:
                    try:
                        save_speed(speed_file, value)
                    except OSError:
                        pass
        except ValueError:
            pass

    def _clear_both(self):
        """The simulation's one Clear path: the planned points and the driven path (here becomes the start)."""
        self.clear_plan()
        self.app.path_clear()

    def clear_plan(self):
        self._plan_note = ""
        self.waypoints = []
        self.refresh(force=True)

    def _undo_waypoint(self):
        if self.waypoints:
            self.waypoints.pop()
            self.refresh(force=True)

    def _place_at(self, event):
        """The map place (cm) under the pointer."""
        cx, cy, scale, w, h = self.tf
        return cx + (event.x - w / 2) / scale, cy - (event.y - h / 2) / scale

    def _ball_at(self, place):
        """The pretend ball at this map place, near enough to be meant; None when there is none."""
        if self.sim is None:
            return None
        near = max(6.0, self.BALL_CLICK_PX / self.tf[2])
        there = [ball for ball in self.sim.balls if math.dist(ball, place) <= near]
        return min(there, key=lambda ball: math.dist(ball, place), default=None)

    def _right_click(self, event):
        """On a ball or a removable obstacle: remove it. Anywhere else: remove the last planned point."""
        if self.tf is None:
            return self._undo_waypoint()
        place = self._place_at(event)
        ball = self._ball_at(place)
        if ball is not None:
            self.sim.balls.remove(ball)
            return self.refresh(force=True)
        if self.sim is not None:
            temp = self.sim.temp_obstacle_at(place)
            if temp is not None:
                self.sim.temp_obstacles.pop(temp)
                return self.refresh(force=True)
            in_arena = getattr(self.app, "arena_on", False) and getattr(self.app, "arena_site", None) is not None \
                and self.app.arena_site.shown
            if not in_arena:
                block = self.sim.obstacle_at(place)
                if block is not None:
                    self.sim.obstacles.pop(block)
                    return self.refresh(force=True)
        self._undo_waypoint()

    def _click(self, event):
        if self.tf is None:
            return
        place = self._place_at(event)
        if self.click_mode in ("path", "ball", "arena_marker") and self._pick_marker(place):
            return
        if self.click_mode == "arena_goal":
            return self.set_arena_goal(place)
        if self.click_mode == "arena_drop":
            return self.set_arena_drop(place)
        if self.click_mode == "arena_marker":
            return self.set_arena_marker(place)
        if self.click_mode == "arena_search":
            return self.click_search_point(place)
        if self.click_mode == "goal":
            self.app.set_goal(Goal(*place, self.radius()))
            self.click_mode = self._back_mode
            self._show_mode()
        elif self.click_mode == "ball":
            ball = self._ball_at(place)
            if ball is None:
                self.sim.balls.append(list(place))
            else:
                self.sim.balls.remove(ball)
        else:
            self.waypoints.append(place)
        self.refresh(force=True)

    # -- looking around the map --
    def zoom(self, factor, at=None):
        """Magnify the map by `factor` (less than 1 = out) about the pixel `at`, which stays where it is; else the middle."""
        if self.tf is None:
            return
        cx, cy, scale, w, h = self.tf
        x, y = at if at is not None else (w / 2, h / 2)
        place = cx + (x - w / 2) / scale, cy - (y - h / 2) / scale
        half = min(max(min(w, h) / 2 / scale / factor, self.CLOSEST_CM), self.FARTHEST_CM)
        new = min(w, h) / 2 / half
        self.view = (place[0] - (x - w / 2) / new, place[1] + (y - h / 2) / new, half)
        self.refresh(force=True)

    def fit(self):
        self.view = None
        self.refresh(force=True)

    def _press(self, event):
        if self.click_mode == "arena_start" and self.tf is not None:    # a drag from the start says the way the car faces
            self._start_drag, self._held = self._place_at(event), None
            return
        if self.click_mode in ("obstacle", "temp_obstacle") and self.tf is not None:
            place = self._place_at(event)
            self._drawing, self._held = (place, place), None
            return
        self._held = None if self.tf is None else (event.x, event.y, self.tf, False)

    def _drag(self, event):
        if self._drawing is not None:
            self._drawing = (self._drawing[0], self._place_at(event))
            return self.refresh(force=True)
        if self._held is None:
            return
        x, y, (cx, cy, scale, w, h), dragged = self._held
        if not dragged and max(abs(event.x - x), abs(event.y - y)) < self.DRAG_PX:
            return
        self._held = (x, y, (cx, cy, scale, w, h), True)
        self.view = (cx - (event.x - x) / scale, cy + (event.y - y) / scale, min(w, h) / 2 / scale)
        self.refresh(force=True)

    def _release(self, event):
        if self._start_drag is not None:
            a, self._start_drag = self._start_drag, None
            return self.set_arena_start(a, self._place_at(event))
        if self._drawing is not None:
            mode = self.click_mode
            (a, b), self._drawing = (self._drawing[0], self._place_at(event)), None
            if abs(a[0] - b[0]) >= 5.0 and abs(a[1] - b[1]) >= 5.0:
                if mode == "temp_obstacle":
                    self.sim.add_temp_obstacle(a, b)
                else:
                    self.sim.add_obstacle(a, b)
            return self.refresh(force=True)
        held, self._held = self._held, None
        if held is not None and not held[3]:             # it never became a drag: a click, which places a point
            self._click(event)

    def _arm_down(self):
        if getattr(self, "sim", None) is not None:
            return self.sim.arm_down()
        scales = getattr(self.app, "servo_scales", None)
        return bool(scales) and int(scales[2].get()) >= ARM_REACHED_SHOULDER

    @staticmethod
    def _grid_step(span):
        for step in (5, 10, 20, 25, 50, 100, 200, 250, 500, 1000):
            if span / step <= 10:
                return step
        return 2000

    def refresh(self, force=False):
        drawn = time.perf_counter()          # real time: a faster simulation must not redraw more often
        if not force and drawn - self._last_draw < 0.1:
            return
        self._last_draw = drawn
        now = time.monotonic()
        tr, c = self.app.tracker, self.canvas
        w, h = max(c.winfo_width(), 50), max(c.winfo_height(), 50)
        pts = tr.points
        dims = getattr(self.app, "dims", None) or CarDims()
        goal, sim = getattr(self.app, "goal", None), getattr(self, "sim", None)
        reach = dims.length / 2                   # the whole car stays in view, not just its middle
        xs = [p[0] for p in pts] + [x for x, _ in self.waypoints] + [tr.x - reach, tr.x + reach] + [w_[0] for w_ in tr.obstacles]
        ys = [p[1] for p in pts] + [y for _, y in self.waypoints] + [tr.y - reach, tr.y + reach] + [w_[1] for w_ in tr.obstacles]
        if goal is not None:
            xs += [goal.x - goal.radius, goal.x + goal.radius]
            ys += [goal.y - goal.radius, goal.y + goal.radius]
        area = getattr(self.app, "work_area", None)
        corners = [] if area is None else area.corners()
        xs += [x for x, _ in corners]
        ys += [y for _, y in corners]
        memory = getattr(getattr(self.app, "collect_window", None), "memory", None)       # what the run has searched and seen
        if memory is not None:
            xs += [b.x for b in memory.balls]
            ys += [b.y for b in memory.balls]
        left_places = list(getattr(getattr(getattr(self.app, "collect_window", None), "world", None), "skipped", ()))
        xs += [p[0] for p in left_places]
        ys += [p[1] for p in left_places]
        if sim is not None:
            blocks = sim.obstacles + sim.temp_obstacles
            xs += [ball[0] for ball in sim.balls] + [x for block in blocks for x, _ in block]
            ys += [ball[1] for ball in sim.balls] + [y for block in blocks for _, y in block]
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        half = max((max(max(xs) - min(xs), max(ys) - min(ys))) / 2 * 1.2, 60.0)
        if self.view is not None:                        # zoomed or dragged: it stays where it was put
            cx, cy, half = self.view
        scale = min(w, h) / 2 / half
        self.tf = (cx, cy, scale, w, h)

        def px(x, y):
            return w / 2 + (x - cx) * scale, h / 2 - (y - cy) * scale

        c.delete("all")
        in_arena = getattr(self.app, "arena_on", False) and getattr(self.app, "arena_site", None) is not None \
            and self.app.arena_site.shown
        if getattr(self, "_controls_for", None) != bool(in_arena) and getattr(self, "goal_button", None) is not None:
            self._controls_for = bool(in_arena)
            self._fit_controls(bool(in_arena))
        if in_arena:
            self._draw_arena(c, px, w, h)
        # grid with cm labels
        step = self._grid_step(2 * half * w / min(w, h)) if not in_arena else 10000
        gx = math.floor((cx - w / 2 / scale) / step) * step
        while gx <= cx + w / 2 / scale:
            x0, _ = px(gx, 0)
            c.create_line(x0, 0, x0, h, fill="#1c2430" if gx else "#2f3b4d")
            c.create_text(x0 + 3, h - 3, text=f"{gx:g}", anchor="sw", fill="#4d5b6e", font=(FONT, 7))
            gx += step
        gy = math.floor((cy - h / 2 / scale) / step) * step
        while gy <= cy + h / 2 / scale:
            _, y0 = px(0, gy)
            c.create_line(0, y0, w, y0, fill="#1c2430" if gy else "#2f3b4d")
            c.create_text(3, y0 - 2, text=f"{gy:g} cm", anchor="sw", fill="#4d5b6e", font=(FONT, 7))
            gy += step
        if memory is not None and not (in_arena and self._arena_view() == "picture"):    # the floor looked at: green
            size = memory.cell_cm
            rows = {}
            for i, j in memory.cells:
                rows.setdefault(j, []).append(i)
            for j, columns in rows.items():
                columns.sort()
                first = last = columns[0]
                for i in columns[1:] + [None]:
                    if i is not None and i == last + 1:
                        last = i
                        continue
                    c.create_rectangle(*px(first * size, (j + 1) * size), *px((last + 1) * size, j * size), fill="#2ea043", outline="",
                                       stipple="gray50", tags=("searched",))
                    first = last = i
            c.create_text(w / 2, h - 16, anchor="s", fill=MUTED, font=(FONT, 8), tags=("legend",),
                          text="green: searched      blue area and circle: a ball seen (the circle's size shows how unsure the place is)")
        if in_arena:
            c.tag_lower("arena")                 # the picture is the floor: everything else lies on it
        # the car's own directions (heading + = left / counter-clockwise)
        hr = math.radians(tr.heading)
        ahead, side = (-math.sin(hr), math.cos(hr)), (math.cos(hr), math.sin(hr))       # forward and right, in map cm

        def on_car(forward_, right):
            return px(tr.x + ahead[0] * forward_ + side[0] * right, tr.y + ahead[1] * forward_ + side[1] * right)

        if sim is not None:                      # what the pretend camera can see
            half_view = math.radians(dims.fov / 2)
            arc = [on_car(dims.camera + dims.camera_range * math.cos(a), dims.camera_range * math.sin(a))
                   for a in (-half_view + 2 * half_view * i / 12 for i in range(13))]
            cone = [on_car(dims.camera, 0)] + arc
            c.create_polygon(*[v for point in cone for v in point], fill="", outline="#3d5a80", dash=(3, 4), tags=("view",))
        if area is not None:                     # the car never leaves it
            c.create_polygon(*[v for corner in corners for v in px(*corner)], fill="", outline="#a371f7", width=2, dash=(8, 4),
                             tags=("area",))
        if goal is not None:
            c.create_oval(*px(goal.x - goal.radius, goal.y + goal.radius), *px(goal.x + goal.radius, goal.y - goal.radius),
                          outline=GOOD, fill="#12301e", width=2, tags=("goal",))
            gx_, gy_ = px(goal.x, goal.y + goal.radius)
            c.create_text(gx_, gy_ - 9, text="goal area", fill=GOOD, font=(FONT, 8, "bold"), tags=("goal",))
        if sim is not None:                      # the obstacles on the pretend floor, and one being drawn
            for block in sim.obstacles:
                c.create_polygon(*[v for corner in block for v in px(*corner)], fill="" if in_arena else "#6b3726",
                                 outline=BAD if in_arena else "#d2825a", width=2, tags=("block",))       # (in an arena the
                                 #                                                          picture shows what stands there)
            for block in sim.temp_obstacles:
                c.create_polygon(*[v for corner in block for v in px(*corner)], fill=WARN, stipple="gray50",
                                 outline=TEMP_COLOUR, width=2, tags=("temp_block",))
            if getattr(self, "_drawing", None) is not None:
                (a, b) = self._drawing
                outline = TEMP_COLOUR if self.click_mode == "temp_obstacle" else "#d2825a"
                c.create_rectangle(*px(*a), *px(*b), outline=outline, dash=(4, 3), tags=("drawing",))
        # plan (dashed grey) from the car through the waypoints
        if self.waypoints:
            line = [px(tr.x, tr.y)] + [px(x, y) for x, y in self.waypoints]
            c.create_line(*[v for p in line for v in p], fill="#8b949e", dash=(5, 4))
            for i, (x, y) in enumerate(self.waypoints, 1):
                X, Y = px(x, y)
                c.create_oval(X - 6, Y - 6, X + 6, Y + 6, outline="#d29922", width=2)
                c.create_text(X, Y - 14, text=str(i), fill="#d29922", font=(FONT, 9, "bold"))
        # travelled path, coloured by phase
        stride = max(1, len(pts) // 3000)
        shown = pts[::stride] + ([pts[-1]] if stride > 1 else [])
        run, colour = [], None
        for x, y, phase in shown:
            col = ACCENT if phase == "out" else GOOD
            if colour is not None and col != colour:
                if len(run) >= 4:                    # a line needs two points: one alone is only the start of the next stretch
                    c.create_line(*run, fill=colour, width=3, capstyle="round", joinstyle="round")
                run = run[-2:]
            colour = col
            run += list(px(x, y))
        if len(run) >= 4:
            c.create_line(*run, fill=colour, width=3, capstyle="round", joinstyle="round")
        collect = getattr(self.app, "collect_window", None)
        run_cm = None if collect is None or not hasattr(collect, "moved_cm") else collect.moved_cm()
        if in_arena:
            for hit in getattr(collect, "temporary", ()):     # not listed: may go again
                x, y = px(*hit)
                c.create_oval(x - 11, y - 11, x + 11, y + 11, outline=WARN, width=3, dash=(4, 3), tags=("temporary",))
                c.create_text(x, y - 18, text="temporary", fill=WARN, font=(FONT, 8, "bold"), tags=("temporary",))
            self._draw_way(c, px)
            self._draw_markers(c, px)
            self._draw_drop_guide(c, px)
            self._draw_drop_distances(c, px)
            if memory is not None:
                c.create_text(w - 8, 48, anchor="ne", fill=GOOD, font=(FONT, 10, "bold"), tags=("covered",),
                              text=f"searched: {self._covered(memory):.0%} of the arena floor")
        moved = tr.total_cm if run_cm is None else run_cm
        moved_text = f"moved: {moved / 100:.2f} m ({moved:.0f} cm)"
        if run_cm is not None and abs(tr.total_cm - run_cm) >= 1.0:
            moved_text += f"  ·  total: {tr.total_cm / 100:.2f} m"
        c.create_text(w - 8, 68 if (in_arena and memory is not None) else 48, anchor="ne", fill=ACCENT,
                      font=(FONT, 10, "bold"), tags=("distance_moved",), text=moved_text)
        # obstacles that stopped a path: a red wall across the way, its near side where the sensor saw it
        for wx, wy, heading in tr.obstacles:
            h_ = math.radians(heading)
            along = (-math.sin(h_), math.cos(h_))
            across = (math.cos(h_), math.sin(h_))
            corners = [px(wx + across[0] * side * WALL_WIDE_CM / 2 + along[0] * deep,
                          wy + across[1] * side * WALL_WIDE_CM / 2 + along[1] * deep)
                       for side, deep in ((-1, 0.0), (1, 0.0), (1, WALL_THICK_CM), (-1, WALL_THICK_CM))]
            c.create_polygon(*[v for corner in corners for v in corner], fill=BAD, outline="#ffb4ae", width=1, tags=("obstacle",))
            tx, ty = px(wx + along[0] * (WALL_THICK_CM + 4), wy + along[1] * (WALL_THICK_CM + 4))
            c.create_text(tx, ty, text="obstacle", fill=BAD, font=(FONT, 8, "bold"), tags=("obstacle",))
        # start marker
        sx, sy = px(0, 0)
        c.create_oval(sx - 6, sy - 6, sx + 6, sy + 6, outline=TEXT, width=2)
        c.create_text(sx + 10, sy + 10, text="start", anchor="nw", fill=TEXT, font=(FONT, 8))
        # the balls on the pretend floor, and where the camera takes balls to be
        if sim is not None:
            size = max(self.BALL_DRAWN_CM * scale, 4)
            for ball in sim.balls:
                bx, by = px(*ball)
                c.create_oval(bx - size, by - size, bx + size, by + size, fill="#f2f2ee", outline="#8a8a86", tags=("ball",))
        if memory is not None:                   # the balls it has seen, as blue circles as big as the estimate is unsure
            target = getattr(self.app.collect_window, "_target", None)
            for ball in memory.balls:
                bx, by = px(ball.x, ball.y)
                size = max(ball.spread * scale, 5.0)
                area = min(max(ball.spread, self.BALL_AREA_CM), self.BALL_AREA_MOST_CM) * scale      # the floor it was seen on, in light blue
                c.create_oval(bx - area, by - area, bx + area, by + area, fill=ACCENT, outline="", stipple="gray12",
                              tags=("remembered", "area"))
                c.create_oval(bx - size, by - size, bx + size, by + size, outline=ACCENT, width=2 if ball is target else 1,
                              tags=("remembered", "ring"))
                c.create_oval(bx - 2, by - 2, bx + 2, by + 2, fill=ACCENT, outline="", tags=("remembered",))
            c.tag_lower("remembered&&area")      # under the car, the balls and the path: the colour never hides them
            c.tag_lower("searched")              # and the green under that
            c.tag_lower("arena")                 # ... with the arena's picture under all of it
        left = list(getattr(getattr(getattr(self.app, "collect_window", None), "world", None), "skipped", ()))
        for place in left:                       # balls Collect gave up on (out of reach, beside the goal): not to be driven to
            bx, by = px(*place)
            c.create_oval(bx - 8, by - 8, bx + 8, by + 8, outline=WARN, width=2, dash=(3, 2), tags=("left", "ring"))
            c.create_line(bx - 5, by - 5, bx + 5, by + 5, fill=WARN, width=2, tags=("left",))
            c.create_line(bx - 5, by + 5, bx + 5, by - 5, fill=WARN, width=2, tags=("left",))
        if left:
            c.create_text(w / 2, h - 30, anchor="s", fill=WARN, font=(FONT, 8), tags=("left", "legend_left"),
                          text="orange x: a ball Collect left where it lay (it could not be reached)")
        seen = getattr(self.app, "balls_seen", None)
        for place in (seen(now) if seen is not None else ()):
            bx, by = px(*place)
            c.create_line(bx - 7, by, bx + 7, by, fill=WARN, width=2, tags=("seen",))
            c.create_line(bx, by - 7, bx, by + 7, fill=WARN, width=2, tags=("seen",))
        # the car, to scale: its outline about the point it turns around, a nose at the front, the sensor as a dot
        half_long, half_wide = dims.length / 2, dims.width / 2
        colour = WARN if self.app.runner.active else "#f0f6fc"
        body = [on_car(f, r) for f, r in ((half_long, -half_wide), (half_long, half_wide), (-half_long, half_wide),
                                          (-half_long, -half_wide))]
        c.create_polygon(*[v for point in body for v in point], fill="", outline=colour, width=2, tags=("car",))
        nose = [on_car(half_long, 0), on_car(half_long - 9, -half_wide * 0.6), on_car(half_long - 9, half_wide * 0.6)]
        c.create_polygon(*[v for point in nose for v in point], fill=colour, outline="", tags=("car_nose",))
        c.create_line(*on_car(dims.ultrasonic, -half_wide), *on_car(dims.ultrasonic, half_wide), fill=BAD, width=2,
                      tags=("car_sensor",))                                              # the distance sensor
        down = self._arm_down()
        if down:                                 # reached down, the claw sticks out in front of the body
            c.create_line(*on_car(half_long, 0), *on_car(dims.claw - 3, 0), fill=colour, width=3, tags=("claw",))
            for turn_ in (-1, 1):
                jaw = [on_car(dims.claw - 3, 0), on_car(dims.claw - 1, turn_ * 4), on_car(dims.claw + 3, turn_ * 2)]
                c.create_line(*[v for point in jaw for v in point], fill=colour, width=2, tags=("claw",))
        if sim is not None and sim.holding:
            bx, by = on_car(dims.claw if down else half_long, 0)
            size = max(self.BALL_DRAWN_CM * scale, 4)
            c.create_oval(bx - size, by - size, bx + size, by + size, fill="#f2f2ee", outline=WARN, width=2, tags=("held",))
        X, Y = px(tr.x, tr.y)
        c.create_oval(X - 3, Y - 3, X + 3, Y + 3, fill=colour, outline="")               # the point the map follows

        run_note = f"      Run: {run_cm:.0f} cm ({run_cm / 100:.2f} m)" if run_cm is not None else ""
        self.pos_var.set(f"Position  x {tr.x:+.0f} cm   y {tr.y:+.0f} cm      Heading {wrap180(tr.heading):+.0f}°\n"
                         f"Driven {tr.total_cm:.0f} cm ({tr.total_cm / 100:.2f} m) in total{run_note}      "
                         f"Corners recorded: {len(straighten(tr.corners)) - 1}"
                         + (f"      Obstacles seen: {len(tr.obstacles)}" if tr.obstacles else ""))
        warnings = [] if sim is None else [text for text, on in (("TOUCHED an obstacle", sim.touched),
                                                                 ("LEFT the work area", sim.left_area)) if on]
        self.status_var.set("  \u00b7  ".join([self.app.runner.status, *warnings, *([self._plan_note] if self._plan_note else [])]))


# ---------------------------------------------------------------- encoder pulse chart (diagnostic)
try:
    import serial as pyserial          # only the pulse chart needs it (it reads the car's USB cable)
except ImportError:
    pyserial = None

PULSE_PORT = "COM14"
PULSE_MIN_RUN = 20                     # a run with fewer pulses than this on both wheels is thrown away (a wheel nudged by hand)
PULSE_RUN_GAP_S = 1.5                  # nothing from the car for this long ends a run; the next pulse starts a new one
PULSE_MISSED_RATIO = 1.6               # a gap this many times its neighbours' median counts as a missed pulse
LEFT_COLOUR, RIGHT_COLOUR, ALERT = "#58a6ff", "#f0883e", "#f85149"


def build_pulse_view(left_us, right_us, samples_us, stamp, rejected=(0, 0)):
    """The car's micros() times -> seconds from the first event: {'left': [s], 'right': [s], 'samples': [(s, left %, right %)]}."""
    first = (left_us[:1] or right_us[:1] or [s[0] for s in samples_us[:1]] or [None])[0]
    if first is None:
        return None

    def secs(t):                       # micros() wraps every 71 minutes: measure every time from the first one, signed
        return (((t - first + 2 ** 31) % 2 ** 32) - 2 ** 31) / 1e6

    left, right = [secs(t) for t in left_us], [secs(t) for t in right_us]
    samples = [(secs(s[0]),) + tuple(s[1:]) for s in samples_us]
    origin = min(left[:1] + right[:1] + [s[0] for s in samples[:1]])
    return {"left": [t - origin for t in left], "right": [t - origin for t in right],
            "samples": [(s[0] - origin,) + s[1:] for s in samples], "stamp": stamp, "rejected": rejected}


def pulse_gaps(times):
    return [(times[i], (times[i] - times[i - 1]) * 1000.0) for i in range(1, len(times))]


def missed_slots(times, window=4):
    """[(time, gap ms, estimated missed pulses)] for gaps much longer than the gaps around them."""
    gaps = pulse_gaps(times)
    found = []
    for i, (t, ms) in enumerate(gaps):
        near = [gaps[j][1] for j in range(max(0, i - window), min(len(gaps), i + window + 1)) if j != i]
        if len(near) < 3:
            continue
        med = statistics.median(near)
        if med >= 2.0 and ms >= PULSE_MISSED_RATIO * med:      # (neighbours of ~0 ms are chatter, not a rhythm)
            found.append((t, ms, max(1, round(ms / med) - 1)))
    return found


def pulse_summary(name, times):
    if len(times) < 3:
        return f"{name}: {len(times)} pulses"
    gaps = [ms for _, ms in pulse_gaps(times)]
    return (f"{name}: {len(times)} pulses in {times[-1] - times[0]:.2f} s  |  typical gap {statistics.median(gaps):.1f} ms  |  "
            f"shortest {min(gaps):.1f} ms  |  suspected missed pulses {sum(m[2] for m in missed_slots(times))}")


def _percentile(sorted_values, q):
    return sorted_values[int(q * (len(sorted_values) - 1))]


def pulse_report(run, title):
    """A detailed plain-text report of one run (what 'Copy summary' puts on the clipboard)."""
    L, R, S = run["left"], run["right"], run["samples"]
    out = [f"ENCODER PULSE REPORT - {title}", ""]
    buckets = ((0, 1, "under 1 ms (chatter)"), (1, 5, "1-5 ms"), (5, 10, "5-10 ms"), (10, 20, "10-20 ms"),
               (20, 40, "20-40 ms"), (40, 80, "40-80 ms"), (80, 1e9, "80 ms and over"))
    for name, times in (("LEFT", L), ("RIGHT", R)):
        out.append(f"{name}: {len(times)} pulses")
        if len(times) < 3:
            out.append("")
            continue
        span = times[-1] - times[0]
        gaps = sorted(ms for _, ms in pulse_gaps(times))
        out.append(f"  first pulse at {times[0]:.3f} s, last at {times[-1]:.3f} s (active {span:.2f} s), "
                   f"average {len(times) / span:.1f} pulses/s")
        out.append(f"  gap between pulses, ms: min {gaps[0]:.1f} | 5% {_percentile(gaps, 0.05):.1f} | median {statistics.median(gaps):.1f} | "
                   f"mean {statistics.mean(gaps):.1f} | 95% {_percentile(gaps, 0.95):.1f} | max {gaps[-1]:.1f}")
        out.append("  gaps by size: " + " | ".join(f"{label}: {sum(1 for g in gaps if lo <= g < hi)}" for lo, hi, label in buckets))
        found = missed_slots(times)
        out.append(f"  suspected missed pulses: {sum(m[2] for m in found)} in {len(found)} places "
                   f"(a gap {PULSE_MISSED_RATIO}x or more its neighbours' median)")
        for t, ms, n in found[:12]:
            out.append(f"    at {t:.2f} s: gap {ms:.1f} ms, about {n} missed")
        if len(found) > 12:
            out.append(f"    ... and {len(found) - 12} more")
        out.append("")
    if L and R:
        out.append(f"Right made {100.0 * len(R) / len(L):.1f}% of left's pulses (right {len(R)}, left {len(L)}).")
        out.append("")
    end = max(L[-1:] + R[-1:] + [0.0])
    width = 1.0 if end <= 40 else 2.0
    out.append(f"Pulses per {width:g} s (time from the first event):   from | left | right")
    t = 0.0
    while t < end + 1e-9:
        nl = sum(1 for x in L if t <= x < t + width)
        nr = sum(1 for x in R if t <= x < t + width)
        out.append(f"  {t:6.1f} s | {nl:4d} | {nr:4d}")
        t += width
    out.append("")
    if S:
        out.append(f"Motor power given by the straight assist ({len(S)} samples, 100% = full): "
                   f"left min {min(s[1] for s in S)} / average {statistics.mean(s[1] for s in S):.0f} / max {max(s[1] for s in S)}, "
                   f"right min {min(s[2] for s in S)} / average {statistics.mean(s[2] for s in S):.0f} / max {max(s[2] for s in S)}")
    else:
        out.append("Motors: off during this run (wheels turned by hand).")
    rl, rr = run.get("rejected", (0, 0))
    out.append(f"Pulses thrown away by the car's 300 us debounce since it started (noise): left {rl}, right {rr}")
    return "\n".join(out)


class PulseListener(threading.Thread):
    """Reads the car's USB serial port and hands every complete PULSELOG dump to the window through a queue."""

    def __init__(self, port, out):
        super().__init__(daemon=True)
        self.port, self.out = port, out
        self.stop_event = threading.Event()

    def run(self):
        while not self.stop_event.is_set():
            s = pyserial.Serial()
            s.port, s.baudrate, s.timeout = self.port, 115200, 0.5
            s.dtr = False                  # opening the port must not reset the car
            s.rts = False
            try:
                s.open()
            except Exception as e:
                self.out.put(("status", f"{self.port} not available ({type(e).__name__}): USB cable in the COM port? "
                                        f"(it is also busy while flashing). Trying again ..."))
                self.stop_event.wait(2.0)
                continue
            self.out.put(("status", f"Listening on {self.port}. The chart draws live while the wheels turn."))
            try:
                while not self.stop_event.is_set():
                    raw = s.readline()
                    if not raw:
                        continue
                    line = raw.decode("utf-8", "ignore").strip()
                    if line.startswith(("PBL,", "PBR,", "PM,", "PX,")):
                        self.out.put(("line", line))
            except Exception as e:
                self.out.put(("status", f"Lost {self.port} ({type(e).__name__}). Trying again ..."))
            finally:
                try:
                    s.close()
                except Exception:
                    pass


def _nice_step(span, target=8):
    raw = span / target
    for step in (0.1, 0.2, 0.25, 0.5, 1, 2, 5, 10, 20, 50):
        if step >= raw:
            return step
    return 100


DRIVE_START_S = 4.0     # a drive command the car has not begun after this long is given up
BADGE_MIN_PX = 60       # a connection message in the top bar is never shortened below this width


def elide(text, measure, max_px):
    """`text`, or as much of its start as fits into `max_px` with dots after it. measure(text) gives a width in pixels."""
    if measure(text) <= max_px:
        return text
    low, high = 0, len(text)
    while low < high:
        middle = (low + high + 1) // 2
        if measure(text[:middle].rstrip() + "\u2026") <= max_px:
            low = middle
        else:
            high = middle - 1
    return text[:low].rstrip() + "\u2026"


def share_width(total, first, second, minimum=BADGE_MIN_PX):
    """Widths for two texts needing `first` and `second` pixels in a space of `total`: a short one gets all it needs and leaves
    the rest to the long one; two long ones get half each."""
    if first + second <= total:
        return first, second
    half = total // 2
    if first <= half:
        return first, max(minimum, total - first)
    if second <= half:
        return max(minimum, total - second), second
    return max(minimum, half), max(minimum, half)


class HoverText:
    """The whole of a shortened message, shown under its badge while the mouse is on it."""

    def __init__(self, badge, widgets):
        self.badge, self.tip = badge, None
        for widget in widgets:
            widget.bind("<Enter>", self.show, add="+")
            widget.bind("<Leave>", self.hide, add="+")

    def show(self, _event=None):
        if self.tip is not None or self.badge.shown.get() == self.badge.full.get():
            return
        tip = self.tip = tk.Toplevel(self.badge)
        tip.wm_overrideredirect(True)
        tk.Label(tip, textvariable=self.badge.full, bg=CARD_HI, fg=TEXT, font=(FONT, 10), wraplength=420, justify="left",
                 padx=10, pady=6).pack()
        tip.update_idletasks()
        x = self.badge.winfo_rootx() + self.badge.winfo_width() - tip.winfo_reqwidth()
        tip.wm_geometry(f"+{max(0, x)}+{self.badge.winfo_rooty() + self.badge.winfo_height() + 4}")

    def hide(self, _event=None):
        if self.tip is not None:
            self.tip.destroy()
            self.tip = None


def gripper_text(app):
    """The sensor in the gripper, in words."""
    if app.tof_stamp is None:
        return "no readings"
    return "out of range" if app.tof_mm is None else f"{app.tof_mm} mm"


def watch_rails(previous, arm_v, grip_v, arm_sag, grip_sag, arm_state, grip_state):
    """The two servo supplies since the log last looked: the newest voltages, the deepest dips and the worst guard states."""
    watch = (arm_v, grip_v, max(arm_sag, 0.0), max(grip_sag, 0.0), arm_state, grip_state)
    if previous is not None:
        watch = watch[:2] + tuple(max(a, b) for a, b in zip(watch[2:], previous[2:]))
    return watch


def supply_text(watch):
    parts = []
    for name, volts, sag, state in (("arm", watch[0], watch[2], watch[4]), ("gripper", watch[1], watch[3], watch[5])):
        if volts < 0:
            parts.append(f"{name} no sensor")
            continue
        guard = {1: " slowed by the guard", 2: " STOPPED by the guard"}.get(state, "")
        parts.append(f"{name} {volts:.2f} V dip {sag:.0f} mV{guard}")
    return "supply " + ", ".join(parts)


def append_log(path, line):
    """Add a line with the time to a run log. A log that cannot be written never gets in the way of the car."""
    try:
        with open(path, "a", encoding="utf-8") as f:
            f.write(f"{time.strftime('%H:%M:%S')} {line}\n")
    except OSError:
        pass


class LevelPanel(tk.Frame):
    """The floor, on the right of the Motion card: a level whose dot shows which way the car leans (top = front), the floor's
    tilt in words, the accelerometer's total, and a button that says "this floor is flat"."""
    RADIUS, DOT = 22, 5

    def __init__(self, parent, app, floor, path):
        super().__init__(parent, bg=CARD)
        self.floor, self.path = floor, path
        size = 2 * self.RADIUS + 4
        self.centre = size / 2
        c = self.canvas = tk.Canvas(self, width=size, height=size, bg=CARD, highlightthickness=0)
        c.pack()
        c.create_oval(2, 2, size - 2, size - 2, outline=LINE, width=2)
        inner = self.RADIUS * 2 / 15                                  # the ring of a floor that still counts as flat (2 deg)
        c.create_oval(self.centre - inner - self.DOT, self.centre - inner - self.DOT, self.centre + inner + self.DOT,
                      self.centre + inner + self.DOT, outline=LINE)
        c.create_line(self.centre, 5, self.centre, size - 5, fill=LINE)
        c.create_line(5, self.centre, size - 5, self.centre, fill=LINE)
        self.dot = c.create_oval(0, 0, 0, 0, fill=MUTED, outline="")
        self.words = tk.StringVar(master=self, value="--")
        self.total = tk.StringVar(master=self, value="")
        # small labels with no padding of their own: the panel must not be taller than the text beside it
        tight = {"bg": CARD, "bd": 0, "pady": 0}
        tk.Label(self, textvariable=self.words, fg=TEXT, font=(FONT, 8, "bold"), width=12, height=2, **tight).pack()
        self.total_label = tk.Label(self, textvariable=self.total, fg=MUTED, font=(FONT, 8), **tight)
        self.total_label.pack()
        button = app._button(self, "Set as flat", self.set_flat)
        button.configure(font=(FONT, 8), pady=1)
        button.pack(pady=(2, 0))
        self._place(0.0, 0.0, MUTED)

    def _place(self, pitch, roll, colour):
        x, y = dot_offset(pitch, roll, self.RADIUS - self.DOT)
        x, y = self.centre + x, self.centre + y
        self.canvas.coords(self.dot, x - self.DOT, y - self.DOT, x + self.DOT, y + self.DOT)
        self.canvas.itemconfigure(self.dot, fill=colour)

    def show(self, state):
        """state: a floor.FloorState, or None when there are no readings."""
        if state is None:
            self.words.set("--")
            self.total.set("")
            self._place(0.0, 0.0, MUTED)
            return
        self.words.set(state.words.replace(" · ", "\n"))
        self._place(state.pitch, state.roll, MUTED if not state.still else GOOD if state.words == "flat" else ACCENT)
        self.total.set(f"{'floor' if state.still else 'moving'} · {state.total:.2f} g" + (" ?" if state.suspect else ""))
        self.total_label.configure(fg=WARN if state.suspect else MUTED)

    def set_flat(self):
        if not self.floor.set_flat():
            self.words.set("keep still")
            return
        try:
            save_zero(self.path, self.floor.zero)
        except OSError:
            self.words.set("not saved")
            return
        self.words.set("flat")
        self._place(0.0, 0.0, GOOD)


class SensorPanel(tk.Frame):
    """The simulation window's narrow column of live readings: distance, gripper, gyro and wheel encoders, as the dashboard has
    them from the car."""
    CARDS = (("distance", "DISTANCE (ULTRASONIC)"), ("gripper", "GRIPPER SENSOR"), ("gyro", "GYRO HEADING"),
             ("encoders", "WHEEL ENCODERS"), ("moved", "DISTANCE MOVED"), ("speed", "CAR SPEED"))

    def __init__(self, parent, width):
        super().__init__(parent, bg=BG, width=width)
        self.pack_propagate(False)                          # its width stays put whatever the readings say
        self.values, self.details, self.value_labels = {}, {}, {}
        for name, title in self.CARDS:
            card = tk.Frame(self, bg=CARD, highlightbackground=LINE, highlightthickness=1)
            card.pack(fill="x", pady=(12 if name == "distance" else 0, 8))
            tk.Label(card, text=title, bg=CARD, fg=MUTED, font=(FONT, 8, "bold")).pack(anchor="w", padx=8, pady=(6, 0))
            self.values[name] = tk.StringVar(master=self, value="--")
            self.details[name] = tk.StringVar(master=self, value="")
            label = self.value_labels[name] = tk.Label(card, textvariable=self.values[name], bg=CARD, fg=TEXT,
                                                       font=(FONT, 15, "bold"), justify="left", anchor="w")
            label.pack(anchor="w", padx=8)
            tk.Label(card, textvariable=self.details[name], bg=CARD, fg=MUTED, font=(FONT, 9), justify="left", anchor="w",
                     wraplength=width - 20).pack(anchor="w", padx=8, pady=(0, 6))

    def _put(self, name, value, detail, colour=TEXT):
        if self.values[name].get() != value:
            self.values[name].set(value)
        if self.details[name].get() != detail:
            self.details[name].set(detail)
        if str(self.value_labels[name].cget("fg")) != colour:
            self.value_labels[name].configure(fg=colour)

    def show(self, app, now):
        # distance: the ultrasonic's own reading, and below it what counts as the distance ahead
        cm, front = app.dist_cm, app.front(now)
        value = "--" if app.dist_stamp is None else "no echo" if cm is None else f"{cm:.1f} cm"
        if front.source == "gripper":
            detail = ("holding a ball" if front.holding else "ahead: the gripper sees nothing" if front.cm is None
                      else f"ahead {front.cm:.1f} cm (gripper)")
        else:
            detail = "" if front.cm is None else ("obstacle close" if front.cm < DIST_STOP_CM else
                                                  "careful" if front.cm < DIST_WARN_CM else "clear")
        ahead = front.cm
        colour = TEXT if ahead is None else BAD if ahead < DIST_STOP_CM else WARN if ahead < DIST_WARN_CM else GOOD
        self._put("distance", value, detail, colour)
        mm = app.tof_mm
        if app.tof_stamp is None:
            self._put("gripper", "--", "no readings")
        elif mm is None:
            self._put("gripper", "out of range", "empty")
        else:
            held = mm <= TOF_NEAR_MM
            self._put("gripper", f"{mm} mm", "ball in the jaws" if held else "something ahead", GOOD if held else TEXT)
        turning = app.gz
        self._put("gyro", f"{app.heading_deg if abs(app.heading_deg) >= 0.05 else 0.0:+.1f}\u00b0",
                  "not turning" if abs(turning) < 2 else f"turning {abs(turning):.0f}\u00b0/s {'left' if turning > 0 else 'right'}")
        total_cm = getattr(app.tracker, "total_cm", 0.0)
        collect = getattr(app, "collect_window", None)
        run_cm = None if collect is None or not hasattr(collect, "moved_cm") else collect.moved_cm()
        moved_detail = (f"{total_cm / 100:.2f} m total" if run_cm is None
                        else f"{total_cm / 100:.2f} m total\nrun {run_cm:.0f} cm ({run_cm / 100:.2f} m)")
        self._put("moved", f"{total_cm:.0f} cm", moved_detail)
        if app.wheel_cm is None:
            self._put("speed", "--", "no readings")
            return self._put("encoders", "--", "no readings")
        left, right = app.wheel_cm
        speed = app.wheel_speed
        self._put("encoders", f"L {left:.1f}\nR {right:.1f} cm",
                  "stopped" if abs(speed) < 0.5 else f"{abs(speed):.1f} cm/s {'forward' if speed > 0 else 'back'}")
        full = app.tracker.cm_per_s_100                      # the speed at 100%: the Test drive's, else the assumed one
        way = "" if abs(speed) < 0.5 else ", forward" if speed > 0 else ", back"
        self._put("speed", f"{abs(speed):.1f} cm/s",
                  f"{abs(speed) / full * 100:.0f}% of full speed{way}\n"
                  f"100% = {full:g} cm/s ({'calibrated' if full != CM_PER_S_AT_100 else 'assumed'})")


class RunnerCar:
    """What the path runner needs from the car: its own drive by encoder distance, and the wheel counts."""

    def __init__(self, app):
        self.app = app

    def drive(self, cm, pct, assist):
        return self.app.drive_encoder(cm, pct, assist, from_runner=True)

    def drive_busy(self):
        return self.app.drive_busy()

    def drive_ok(self):
        return not self.app.drive_failed

    def drive_why(self):
        return self.app.drive_fail_reason

    def wheels(self):
        return self.app.wheel_cm

    def cancel(self):
        self.app.drive_wait_seq = None       # the S that came with it ends the car's drive: nothing left to wait for


class DashboardCar:
    """The Moves player's view of the car (see moves.PlayerCar): its commands, mapped onto what the dashboard already does."""

    def __init__(self, app):
        self.app = app
        self._driving = False       # the last motion was a drive (counted by the car's encoders), not a turn (the path runner)

    def servo(self, index, angle, speed):
        self.app.send_servo_command(index, angle, speed)

    def servo_angles(self):
        return {i: int(self.app.servo_scales[i].get()) for i in range(len(SERVO_NAMES))}

    def _as_runner(self, start, value):
        """turn_by sends S itself; that must not count as 'you touched the controls' and abort the move."""
        self.app._runner_sending = True
        try:
            return start(value)
        finally:
            self.app._runner_sending = False

    def start_drive(self, cm, speed, assist):
        self._driving = True
        return self.app.drive_encoder(cm, speed, assist)

    def start_turn(self, deg):
        self._driving = False
        return self._as_runner(self.app.turn_by, deg)

    def position(self):
        """(x, y, heading) on the path map: where the car is, by the gyro and the wheel encoders."""
        t = self.app.tracker
        return t.x, t.y, t.heading

    def start_return(self, x, y, heading, stage=0.0):
        self._driving = False                     # the way back is the path runner's motion, like a turn
        return self.app.return_to(x, y, heading, stage)

    def motion_active(self):
        return self.app.drive_busy() if self._driving else self.app.runner.active

    def motion_ok(self):
        return not self.app.drive_failed if self._driving else self.app.runner_ok

    def stop(self):
        """Stop the car because the one driving it says so: this must not count as "you touched the controls"."""
        was = getattr(self.app, "_runner_sending", False)
        self.app._runner_sending = True
        try:
            self.app.path_abort()
        finally:
            self.app._runner_sending = was

    def connected(self):
        return self.app.connected.is_set()

    def readings(self):
        app = self.app
        front = None if app.dist_stamp is None else Reading(app.dist_cm, app.dist_stamp)
        sensors = f"{front_text(front)}, gripper {gripper_text(app)}"
        if app.rail_watch is not None:
            sensors += f", {supply_text(app.rail_watch)}"
            app.rail_watch = None                            # told: the next look starts afresh
        left, right = app.wheel_cm or (None, None)
        return Readings(sensors, app.tracker.heading, left, right)

    def failure(self):
        return self.app.drive_fail_reason if self._driving else self.app.runner.status


class DashboardGripper:
    """The gripper warm-up's view of the dashboard: the gripper's sliders, and moves sent the way the sliders send them."""

    def __init__(self, app):
        self.app = app
        self.sent_angle = None       # where the warm-up last sent the jaws: any other angle means someone else moved them

    def angle(self):
        return int(self.app.servo_scales[0].get())

    def speed(self):
        return int(self.app.speed_scales[0].get())

    def move(self, angle):
        scale = self.app.servo_scales[0]
        self.sent_angle = int(min(max(angle, float(scale.cget("from"))), float(scale.cget("to"))))     # within the range slider
        self.app.send_servo_command(0, self.sent_angle, self.speed())

    def connected(self):
        return self.app.connected.is_set()


class PulseWindow:
    """Both wheels' encoder pulses against time, drawn like the path map so a screenshot of it can be shared.
    Runs are kept in memory only (nothing is saved to disk); the arrows step through them."""

    def __init__(self, app, host=None):
        self.app = app
        self.runs, self.index = [], -1
        self.live = None                    # the run that is happening now (times in micros), None while the car is still
        self.live_dirty = False
        self.rejected_last = (0, 0)         # the car only reports its debounce counters when they change: keep the last ones
        self.out = queue.Queue()
        self.listener = None
        if host is not None:                 # a tab: the car's USB port is taken only between Start and Stop
            win = self.win = tk.Frame(host, bg=BG)
            win.pack(fill="both", expand=True)
        else:
            win = self.win = tk.Toplevel(app.root)
            win.title("Encoder pulses - left against right")
            win.configure(bg=BG)
            h = min(820, win.winfo_screenheight() - 110)
            win.geometry(f"980x{h}+120+20")
            win.minsize(760, 560)
            win.protocol("WM_DELETE_WINDOW", self.close)

        bar = tk.Frame(win, bg=BG)
        bar.pack(fill="x", padx=12, pady=(10, 4))
        app._button(bar, "<", lambda: self.step(-1)).pack(side="left")
        app._button(bar, ">", lambda: self.step(1)).pack(side="left", padx=(4, 10))
        self.run_var = tk.StringVar(value="No run yet")
        tk.Label(bar, textvariable=self.run_var, bg=BG, fg=TEXT, font=(FONT, 10, "bold")).pack(side="left")
        app._button(bar, "Clear all", self.clear).pack(side="right")
        app._button(bar, "Copy summary", self.copy_summary).pack(side="right", padx=6)

        self.canvas = tk.Canvas(win, bg="#0a0e14", highlightbackground=LINE, highlightthickness=1)
        self.canvas.pack(fill="both", expand=True, padx=12, pady=(0, 6))
        self.canvas.bind("<Configure>", lambda e: self.draw())

        info = tk.Frame(win, bg=BG)
        info.pack(fill="x", padx=12, pady=(0, 10))
        self.left_var, self.right_var, self.status_var = tk.StringVar(), tk.StringVar(), tk.StringVar()
        self.noise_var = tk.StringVar()
        for var, colour in ((self.left_var, LEFT_COLOUR), (self.right_var, RIGHT_COLOUR), (self.noise_var, MUTED),
                            (self.status_var, MUTED)):
            tk.Label(info, textvariable=var, bg=BG, fg=colour, font=(FONT, 9), anchor="w", justify="left",
                     wraplength=940 if host is None else 700).pack(anchor="w")

        if pyserial is None:
            self.status_var.set("pyserial is not installed, so the car's USB log cannot be read: "
                                "run  python -m pip install pyserial  in the dashboard's environment.")
        elif host is None:
            self.start()
        else:
            self.read_button = app._button(bar, "Start reading", self.toggle_reading)
            self.read_button.pack(side="right", padx=6)
            self.status_var.set(f"Not reading: {PULSE_PORT} is free. Press Start reading.")
        win.after(200, self._poll)

    def start(self):
        if self.listener is None:
            self.listener = PulseListener(PULSE_PORT, self.out)
            self.listener.start()

    def release(self):
        """Stop reading and let go of the port (flashing needs it free)."""
        if self.listener is not None:
            self.listener.stop_event.set()
            self.listener.join(timeout=1.5)
            self.listener = None

    def toggle_reading(self):
        if self.listener is None:
            self.start()
            self.read_button.configure(text="Stop reading")
        else:
            self.release()
            self.read_button.configure(text="Start reading")
            self.status_var.set(f"Not reading: {PULSE_PORT} is free.")

    def close(self):
        self.release()
        self.app.pulse_window = None
        win, self.win = self.win, None
        try:
            win.destroy()
        except tk.TclError:
            pass

    def _poll(self):
        if self.win is None:
            return
        try:
            while True:
                kind, value = self.out.get_nowait()
                if kind == "status":
                    self.status_var.set(value)
                elif kind == "line":
                    self._on_line(value)
        except queue.Empty:
            pass
        if self.live is not None and time.monotonic() - self.live["last_rx"] > PULSE_RUN_GAP_S:
            self._finish_live()                    # the car has been quiet: the run is over
        elif self.live_dirty:
            self.live_dirty = False
            self.draw()
        self.win.after(150, self._poll)

    def _on_line(self, line):
        p = line.split(",")
        try:
            nums = [int(x) for x in p[1:]]
        except ValueError:
            return                                  # a line damaged on the way
        if not nums:
            return
        now = time.monotonic()
        if self.live is None or now - self.live["last_rx"] > PULSE_RUN_GAP_S:
            self._finish_live()
            self.live = {"left": [], "right": [], "samples": [], "rejected": self.rejected_last, "stamp": time.strftime("%H:%M:%S"),
                         "last_rx": now}
        live = self.live
        live["last_rx"] = now
        if p[0] in ("PBL", "PBR"):
            t, times = nums[0], []
            times.append(t)
            for gap in nums[1:]:
                t += gap
                times.append(t)
            live["left" if p[0] == "PBL" else "right"].extend(times)
        elif p[0] == "PM" and len(nums) >= 3:
            live["samples"].append((nums[0], nums[1], nums[2]))
        elif p[0] == "PX" and len(nums) >= 2:
            live["rejected"] = self.rejected_last = (nums[0], nums[1])
        self.live_dirty = True

    def _live_view(self, live=None):
        live = live or self.live
        return build_pulse_view(live["left"], live["right"], live["samples"], live["stamp"], live["rejected"])

    def _finish_live(self):
        live, self.live = self.live, None
        if live is None:
            return
        view = self._live_view(live)
        left, right = len(live["left"]), len(live["right"])
        if view is None or max(left, right) < PULSE_MIN_RUN:
            self.status_var.set(f"Ignored a small run ({left} left / {right} right pulses): under {PULSE_MIN_RUN}, "
                                f"so not a drive. Listening for the next one.")
        else:
            self.runs.append(view)
            del self.runs[:-15]
            self.index = len(self.runs) - 1
            self.status_var.set(f"Run finished ({view['stamp']}). Listening for the next one.")
        self.draw()

    def step(self, delta):
        if self.runs:
            self.index = max(0, min(len(self.runs) - 1, self.index + delta))
            self.draw()

    def clear(self):
        self.runs, self.index = [], -1
        self.draw()

    def copy_summary(self):
        live = self._live_view() if self.live is not None else None
        run = live if live is not None else (self.runs[self.index] if self.runs else None)
        if run is None:
            return
        text = pulse_report(run, self.run_var.get())
        self.win.clipboard_clear()
        self.win.clipboard_append(text)
        self.status_var.set(f"Copied a detailed report ({text.count(chr(10)) + 1} lines) to the clipboard.")

    def draw(self):
        if self.win is None:
            return
        c = self.canvas
        c.delete("all")
        w, h = max(c.winfo_width(), 300), max(c.winfo_height(), 300)
        live = self._live_view() if self.live is not None else None
        if live is None and not self.runs:
            c.create_text(w / 2, h / 2, fill=MUTED, font=(FONT, 11), justify="center",
                          text="Waiting for the wheels to turn ...\nDrive the car from the dashboard, or turn a wheel by hand "
                               "(USB cable in the COM port).")
            self.run_var.set("No run yet")
            self.left_var.set("")
            self.right_var.set("")
            self.noise_var.set("")
            return
        run = live if live is not None else self.runs[self.index]
        L, R, S = run["left"], run["right"], run["samples"]
        end = max([0.5] + L[-1:] + R[-1:] + [s[0] for s in S][-1:]) * 1.02
        x0, x1 = 64, w - 14

        def X(t):
            return x0 + t / end * (x1 - x0)

        # four panels stacked on one time axis
        titles = ("Every counted pulse (one tick each; a missing tick = a missed slot)", "Pulses counted so far",
                  "Time between pulses, ms (red circle = gap 1.6x the normal or more: probably a missed slot)",
                  "Motor power of each side, % (the straight assist slows one side)")
        weights = (0.16, 0.24, 0.36, 0.24)
        title_h, top, bottom, pad = 18, 4, 22, 6
        avail = h - top - bottom - (title_h + pad) * 4
        panels, y = [], top
        for wt in weights:
            y += title_h
            panels.append((y, y + avail * wt))
            y += avail * wt + pad
        step = _nice_step(end)
        for (ya, yb), title in zip(panels, titles):
            c.create_rectangle(x0, ya, x1, yb, outline=LINE, fill="#0f141b")
            c.create_text(x0, ya - 9, text=title, anchor="w", fill=MUTED, font=(FONT, 8, "bold"))
            gx = 0.0
            while gx <= end:
                c.create_line(X(gx), ya, X(gx), yb, fill="#1c2430")
                gx += step
        gx = 0.0
        while gx <= end:
            c.create_text(X(gx), panels[-1][1] + 4, text=f"{gx:g} s", anchor="n", fill="#4d5b6e", font=(FONT, 7))
            gx += step

        # 1: every pulse
        ya, yb = panels[0]
        for lane, (times, colour, name) in enumerate(((L, LEFT_COLOUR, "left"), (R, RIGHT_COLOUR, "right"))):
            yc = ya + (yb - ya) * (0.3 + 0.4 * lane)
            half = (yb - ya) * 0.17
            c.create_text(x0 - 6, yc, text=name, anchor="e", fill=colour, font=(FONT, 8))
            for t in times:
                c.create_line(X(t), yc - half, X(t), yc + half, fill=colour)

        # 2: pulses so far
        ya, yb = panels[1]
        top_n = max(len(L), len(R), 1)

        def YN(n):
            return yb - n / top_n * (yb - ya) * 0.94 - 2

        for lane, (times, colour, name) in enumerate(((L, LEFT_COLOUR, "left"), (R, RIGHT_COLOUR, "right"))):
            pts = [X(0), YN(0)]
            for i, t in enumerate(times):
                pts += [X(t), YN(i), X(t), YN(i + 1)]
            if len(pts) >= 4:
                c.create_line(*pts, fill=colour, width=2)
            c.create_text(x0 + 8 + lane * 110, ya + 11, text=f"{name} {len(times)}", anchor="w", fill=colour,
                          font=(FONT, 9, "bold"))
        c.create_text(x0 - 6, YN(0), text="0", anchor="e", fill="#4d5b6e", font=(FONT, 7))
        c.create_text(x0 - 6, YN(top_n), text=str(top_n), anchor="e", fill="#4d5b6e", font=(FONT, 7))

        # 3: gaps between pulses
        ya, yb = panels[2]
        series = [(pulse_gaps(L), LEFT_COLOUR, "L", L), (pulse_gaps(R), RIGHT_COLOUR, "R", R)]
        vals = sorted(ms for g, *_ in series for _, ms in g)
        if vals:
            y_top = max(40.0, min(vals[-1], vals[int(0.95 * (len(vals) - 1))] * 2.2))

            def YG(ms):
                return yb - min(ms, y_top) / y_top * (yb - ya) * 0.94 - 2

            for frac in (0, 0.5, 1):
                c.create_text(x0 - 6, YG(y_top * frac), text=f"{y_top * frac:.0f}", anchor="e", fill="#4d5b6e", font=(FONT, 7))
            for gaps, colour, tag, times in series:
                if len(gaps) >= 2:
                    c.create_line(*[v for t, ms in gaps for v in (X(t), YG(ms))], fill=colour, width=1)
                for t, ms in gaps:
                    c.create_oval(X(t) - 2, YG(ms) - 2, X(t) + 2, YG(ms) + 2, fill=colour, outline="")
                    if ms > y_top:                                   # off the scale: a small triangle at the top edge
                        c.create_polygon(X(t) - 4, ya + 2, X(t) + 4, ya + 2, X(t), ya + 9, fill=colour, outline="")
                found = missed_slots(times)
                for t, ms, n in found:
                    c.create_oval(X(t) - 6, YG(ms) - 6, X(t) + 6, YG(ms) + 6, outline=ALERT, width=2)
                    if len(found) <= 30:                             # too many labels would only clutter
                        c.create_text(X(t) + 8, YG(ms) - 8, text=f"{tag}-{n}", anchor="w", fill=ALERT, font=(FONT, 7))

        # 4: motor power
        ya, yb = panels[3]

        def YP(v):
            return yb - max(0, min(v, 100)) / 100 * (yb - ya) * 0.94 - 2

        for frac in (0, 50, 100):
            c.create_text(x0 - 6, YP(frac), text=str(frac), anchor="e", fill="#4d5b6e", font=(FONT, 7))
        if S:
            for idx, colour, name in ((1, LEFT_COLOUR, "left"), (2, RIGHT_COLOUR, "right")):
                pts = []
                for i, s in enumerate(S):
                    if i:
                        pts += [X(s[0]), YP(S[i - 1][idx])]          # step: hold the previous value until this sample
                    pts += [X(s[0]), YP(s[idx])]
                if len(pts) >= 4:
                    c.create_line(*pts, fill=colour, width=2)
            c.create_text(x0 + 8, ya + 11, text="left", anchor="w", fill=LEFT_COLOUR, font=(FONT, 9, "bold"))
            c.create_text(x0 + 52, ya + 11, text="right", anchor="w", fill=RIGHT_COLOUR, font=(FONT, 9, "bold"))
        else:
            c.create_text((x0 + x1) / 2, (ya + yb) / 2, text="no motor samples (the motors were off: wheels turned by hand)",
                          fill=MUTED, font=(FONT, 9))

        share = f", right made {100.0 * len(R) / len(L):.0f}% of left's pulses" if L else ""
        where = "LIVE  -  run in progress" if live is not None else f"Run {self.index + 1} of {len(self.runs)}"
        self.run_var.set(f"{where}  -  {run['stamp']}{share}")
        self.left_var.set(pulse_summary("LEFT ", L))
        self.right_var.set(pulse_summary("RIGHT", R))
        rl, rr = run.get("rejected", (0, 0))
        self.noise_var.set(f"Pulses thrown away by the car's 300 us debounce since it started (= noise on that wire): "
                           f"left {rl}, right {rr}")


class MovesWindow:
    """Record, edit, save and replay arm and car steps (see moves.py). 'Add arm pose' captures the four servo sliders and
    their speeds; drive, turn and wait steps ask for a number. Steps run one after another, top to bottom."""

    def __init__(self, app, car=None, log_path=None, host=None):
        self.app = app
        self.car = car or DashboardCar(app)
        self.log_path = Path(log_path) if log_path else data_file("moves_log.txt")        # every test play is written here
        self._tail = LogTail()
        self.move = new_move("untitled")
        self.move["smooth"] = True          # new moves start smooth; a file without the setting (older ones) plays as before
        self.move["assist_gyro"] = True     # drives steer straight by the gyro heading and the wheel encoders (both on by default)
        self.move["assist_encoders"] = True
        self.player = RepeatPlayer(self.car, SERVO_NAMES)
        self._was_active = False
        if host is not None:                 # a tab of the dashboard's window
            win = self.win = tk.Frame(host, bg=BG)
            win.pack(fill="both", expand=True)
        else:
            win = self.win = tk.Toplevel(app.root)
            win.title("Moves - record and replay arm and car steps")
            win.configure(bg=BG)
            win.geometry("800x560+140+30")          # wide enough for a four-servo pose on one line
            win.minsize(640, 440)
            win.protocol("WM_DELETE_WINDOW", self.close)
        self.smooth_var = tk.BooleanVar(master=win, value=True)
        self.assist_gyro_var = tk.BooleanVar(master=win, value=True)
        self.assist_enc_var = tk.BooleanVar(master=win, value=True)
        self.times_var = tk.StringVar(master=win, value="1")        # how many times Test play runs the move
        self.wait_var = tk.StringVar(master=win, value=f"{REPEAT_PAUSE_S:g}")      # seconds between two of those runs

        tk.Label(win, text="Pose the arm with the sliders in the dashboard, then Add arm pose. Steps run one after another, "
                           "top to bottom. Drives run at 100% or 50% speed and are counted by the car's wheel encoders.",
                 bg=BG, fg=MUTED, font=(FONT, 9), wraplength=760 if host is None else 640,
                 justify="left").pack(anchor="w", padx=12, pady=(10, 4))
        self.listbox = tk.Listbox(win, bg=CARD, fg=TEXT, selectbackground=ACCENT, selectforeground="#ffffff", activestyle="none",
                                  highlightthickness=1, highlightbackground=LINE, relief="flat", font=(FONT, 10), height=5,
                                  exportselection=False)
        self.listbox.pack(fill="both", expand=True, padx=12, pady=4)

        def row(buttons, pady=(4, 0)):
            frame = tk.Frame(win, bg=BG)
            frame.pack(fill="x", padx=12, pady=pady)
            for text, command, kw in buttons:
                app._button(frame, text, command, **kw).pack(side="left", padx=(0, 6))
            return frame

        row([("Add arm pose", self._add_arm_dialog, {}), ("Add drive 100% (cm)", lambda: self._add_drive_dialog(100), {}),
             ("Add drive 50% (cm)", lambda: self._add_drive_dialog(50), {}),
             ("Add turn (°)", self._add_turn_dialog, {}), ("Add wait (s)", self._add_wait_dialog, {})])
        row([("Edit", self._edit_dialog, {}), ("Delete", self.delete_selected, {}), ("Up", lambda: self.move_selected(-1), {}),
             ("Down", lambda: self.move_selected(1), {}), ("Save...", self._save_dialog, {}), ("Open...", self._open_dialog, {})])
        play_row = self.play_row = row([("Test play", self._play_dialog, {}), ("STOP", self.stop, {"danger": True})], pady=(10, 0))
        times = tk.Frame(play_row, bg=BG)
        times.pack(side="left", padx=(0, 6), after=play_row.winfo_children()[0])

        def number(variable, low, high, step):
            start = variable.get()
            tk.Spinbox(times, from_=low, to=high, increment=step, textvariable=variable, width=4, bg=CARD, fg=TEXT,
                       insertbackground=TEXT, buttonbackground=CARD_HI, relief="flat", font=(FONT, 10)).pack(side="left")
            variable.set(start)                                     # the Spinbox puts its own lowest value in

        def word(text):
            tk.Label(times, text=text, bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=4)

        number(self.times_var, 1, MAX_REPEATS, 1)
        word("times, wait")
        number(self.wait_var, 0, MAX_WAIT_S, 0.5)
        word("s")
        tk.Checkbutton(
            play_row, text="Smooth arm moves (arrive together, no stops between arm steps)", variable=self.smooth_var,
            command=lambda: self.set_smooth(self.smooth_var.get()), bg=BG, fg=TEXT, selectcolor=CARD_HI, activebackground=BG,
            activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0, anchor="w", font=(FONT, 9), cursor="hand2",
        ).pack(side="left", padx=(8, 0))
        assist_row = tk.Frame(win, bg=BG)
        assist_row.pack(fill="x", padx=12, pady=(6, 0))
        tk.Label(assist_row, text="Drives steer straight with:", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left")
        for text, var in (("gyro heading", self.assist_gyro_var), ("wheel encoders", self.assist_enc_var)):
            tk.Checkbutton(
                assist_row, text=text, variable=var, bg=BG, fg=TEXT, selectcolor=CARD_HI, activebackground=BG,
                activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0, anchor="w", font=(FONT, 9), cursor="hand2",
                command=lambda: self.set_assist(self.assist_gyro_var.get(), self.assist_enc_var.get()),
            ).pack(side="left", padx=(10, 0))
        self.status_var = tk.StringVar(value="Add some steps, then Test play.")
        # always three lines tall: with a height that followed the text, the buttons above jumped up and down during a run
        status = self.status_label = tk.Label(win, textvariable=self.status_var, bg=BG, fg=TEXT, font=(FONT, 10), height=3,
                                              wraplength=600, justify="left", anchor="nw")
        status.pack(side="bottom", fill="x", padx=12, pady=(6, 8), before=self.listbox)
        status.bind("<Configure>", lambda e: status.configure(wraplength=max(200, e.width - 8)))
        win.after(50, self._loop)

    # ---- editing ------------------------------------------------------
    def _status(self, text):
        self.status_var.set(text)

    def _refresh(self, select=None):
        self.listbox.delete(0, "end")
        for step in self.move["steps"]:
            self.listbox.insert("end", describe_step(step, SERVO_NAMES))
        if select is not None and 0 <= select < len(self.move["steps"]):
            self.select(select)

    def select(self, index):
        self.listbox.selection_clear(0, "end")
        self.listbox.selection_set(index)
        self.listbox.activate(index)

    def _selected(self):
        chosen = self.listbox.curselection()
        return chosen[0] if chosen else None

    def _add(self, step):
        self.move["steps"].append(step)
        self._refresh(select=len(self.move["steps"]) - 1)

    def _pose_step(self, wait):
        return arm_step({i: (int(self.app.servo_scales[i].get()), int(self.app.speed_scales[i].get()))
                         for i in range(len(SERVO_NAMES))}, wait=wait)

    def add_arm_pose(self, wait):
        self._add(self._pose_step(wait))

    def add_drive(self, cm, speed=100):
        self._add(drive_step(cm, speed))

    def add_turn(self, deg):
        self._add(turn_step(deg))

    def add_wait(self, seconds):
        self._add(wait_step(seconds))

    def delete_selected(self):
        i = self._selected()
        if i is None:
            return
        del self.move["steps"][i]
        self._refresh(select=min(i, len(self.move["steps"]) - 1))

    def move_selected(self, delta):
        i = self._selected()
        steps = self.move["steps"]
        if i is None or not 0 <= i + delta < len(steps):
            return
        steps[i], steps[i + delta] = steps[i + delta], steps[i]
        self._refresh(select=i + delta)

    def edit_selected_value(self, value):
        """Change a drive's cm, a turn's degrees or a wait's seconds."""
        i = self._selected()
        if i is None:
            return
        field = {"drive": "cm", "turn": "deg", "wait": "seconds"}.get(self.move["steps"][i].get("type"))
        if field:
            self.move["steps"][i][field] = value
            self._refresh(select=i)

    def recapture_selected_pose(self):
        """Replace the selected arm step's angles and speeds with the sliders' current ones (its pause is kept)."""
        i = self._selected()
        if i is not None and self.move["steps"][i].get("type") == "arm":
            self.move["steps"][i] = self._pose_step(self.move["steps"][i].get("wait", 0.5))
            self._refresh(select=i)

    def set_assist(self, gyro, encoders):
        """Straight-drive assist for this move's drive steps: the gyro heading and/or the wheel encoders."""
        self.move["assist_gyro"], self.move["assist_encoders"] = bool(gyro), bool(encoders)
        self.assist_gyro_var.set(bool(gyro))
        self.assist_enc_var.set(bool(encoders))

    def set_smooth(self, on):
        """Smooth arm moves: the servos of a step arrive together and arm steps follow each other without a stop."""
        self.move["smooth"] = bool(on)
        self.smooth_var.set(bool(on))

    # ---- checking and files -------------------------------------------
    def errors(self):
        return validate_move(self.move, list(zip(SERVO_MIN_ANGLES, SERVO_MAX_ANGLES)))

    def save(self, path):
        path = Path(path)
        self.move["name"] = path.stem
        save_move(path, self.move)
        self._status(f"Saved {path.name}")

    def load(self, path):
        try:
            move = load_move(path)
        except MoveFileError as e:
            self._status(str(e))
            return False
        self.move = move
        self.smooth_var.set(move.get("smooth") is True)       # a file without the setting plays as before
        self.assist_gyro_var.set(bool(move.get("assist_gyro", True)))        # drive steps: both assists on unless the file says no
        self.assist_enc_var.set(bool(move.get("assist_encoders", True)))
        self._refresh()
        errors = self.errors()
        self._status(f"Opened {Path(path).name}" + (f" - {len(errors)} problem(s), it will not play: {errors[0]}" if errors else ""))
        return True

    # ---- playing -------------------------------------------------------
    def play(self):
        errors = self.errors()
        if errors:
            self._status(errors[0] + (f" (and {len(errors) - 1} more)" if len(errors) > 1 else ""))
            return False
        if self.player.active:
            return False
        times = self.times()
        if times is None:
            self._status(f"Times must be a whole number from 1 to {MAX_REPEATS}")
            return False
        wait = self.wait()
        if wait is None:
            self._status(f"The wait between runs must be a number from 0 to {MAX_WAIT_S} s")
            return False
        started = self.player.start(self.move, time.monotonic(), times, wait)
        self._status(self.player.status)
        self._write_log()
        return started

    def times(self):
        """The number in the times box; None if it is not a whole number from 1 to MAX_REPEATS."""
        text = self.times_var.get().strip()
        return int(text) if text.isdigit() and 1 <= int(text) <= MAX_REPEATS else None

    def wait(self):
        """The seconds in the wait box (0.5 or 0,5); None if it is not a number from 0 to MAX_WAIT_S."""
        try:
            seconds = float(self.wait_var.get().strip().replace(",", "."))
        except ValueError:
            return None
        return seconds if 0 <= seconds <= MAX_WAIT_S else None

    def _write_log(self):
        for line in self._tail.new(self.player.log):
            append_log(self.log_path, line)

    def stop(self):
        was_playing = self.player.active
        self.player.abort("stopped by you")
        if not was_playing:
            self.car.stop()
        self._status(self.player.status if was_playing else "Stopped")
        self._write_log()

    def tick(self):
        self.player.tick(time.monotonic())
        if self.player.active or self._was_active:
            self._status(self.player.status)
        self._was_active = self.player.active
        self._write_log()

    def _loop(self):
        if self.win is None:
            return
        self.tick()
        self.win.after(50, self._loop)

    def close(self):
        if self.win is None:
            return
        self.player.abort("window closed")
        self._write_log()
        self.app.moves_window = None
        win, self.win = self.win, None
        try:
            win.destroy()
        except tk.TclError:
            pass

    # ---- the buttons: ask, then call the methods above -----------------
    def _ask(self, title, prompt, **kw):
        return simpledialog.askfloat(title, prompt, parent=self.win, **kw)

    def _add_arm_dialog(self):
        wait = self._ask("Arm pose", "Pause after the arm arrives (seconds):", initialvalue=0.5, minvalue=0, maxvalue=MAX_WAIT_S)
        if wait is not None:
            self.add_arm_pose(wait)

    def _add_drive_dialog(self, speed):
        cm = self._ask(f"Drive at {speed}%", f"Distance in cm, counted by the wheel encoders (negative = backwards, up to {MAX_DRIVE_CM}):",
                       minvalue=-MAX_DRIVE_CM, maxvalue=MAX_DRIVE_CM)
        if cm:
            self.add_drive(cm, speed)

    def _add_turn_dialog(self):
        deg = self._ask("Turn", f"Degrees (positive = left, up to {MAX_TURN_DEG}):", minvalue=-MAX_TURN_DEG, maxvalue=MAX_TURN_DEG)
        if deg:
            self.add_turn(deg)

    def _add_wait_dialog(self):
        seconds = self._ask("Wait", "Seconds:", minvalue=0.1, maxvalue=MAX_WAIT_S)
        if seconds:
            self.add_wait(seconds)

    def _edit_dialog(self):
        i = self._selected()
        if i is None:
            return
        step = self.move["steps"][i]
        if step.get("type") == "arm":
            self.recapture_selected_pose()
            self._status("The pose was replaced by the sliders' current angles and speeds.")
            return
        field = {"drive": "cm", "turn": "deg", "wait": "seconds"}.get(step.get("type"))
        if field:
            value = self._ask("Edit step", f"New {field}:", initialvalue=step.get(field))
            if value:
                self.edit_selected_value(value)

    def _play_dialog(self):
        often = "" if self.times() in (None, 1) else f" The move runs {self.times()} times."
        if messagebox.askokcancel("Play moves", f"The arm and the car will move.{often} Is the area clear?", parent=self.win):
            self.play()

    def _save_dialog(self):
        MOVES_DIR.mkdir(exist_ok=True)
        path = filedialog.asksaveasfilename(parent=self.win, initialdir=MOVES_DIR, defaultextension=".json",
                                            initialfile=self.move.get("name", "untitled") + ".json", filetypes=[("Moves", "*.json")])
        if path:
            self.save(Path(path))

    def _open_dialog(self):
        path = filedialog.askopenfilename(parent=self.win, initialdir=MOVES_DIR, filetypes=[("Moves", "*.json")])
        if path:
            self.load(Path(path))


# ---------------------------------------------------------------- collect: drive to a paper ball and pick it up
class DashboardWorld:
    """What the Approach sees of the dashboard: the steady ball, the time of the newest camera result, and the newest distance
    reading. It sees nothing of balls that are to be left alone: delivered ones in the goal area, and ones outside the work area."""

    SKIP_CM = 15.0             # a ball judged this close to one that is being left alone is that one

    def __init__(self, app, tracker):
        self.app, self.tracker = app, tracker
        self._frame_stamp = None
        self.skipped = []      # map places of balls Collect leaves where they are
        self.released = []     # where the claw let go of the balls it delivered: a ball seen there is that one
        self._seen = None      # the newest camera result, with every ball in it

    def place_of(self, x_ratio, bottom_y, bottom_ratio):
        """Where on the path map a ball seen there in the picture is."""
        t, model = self.app.tracker, self.app.distance_model
        distance = None if model is None else model.distance_cm(bottom_y)
        return ball_position((t.x, t.y, t.heading), x_ratio, bottom_ratio, self.app.dims, distance)

    def picture(self):
        """(number, time) of the newest camera result; None when there is none."""
        result = self._seen
        return None if result is None else (result.frame_id, result.stamp)

    def places(self):
        """[(x, y, ahead cm, sure)] of every ball on the floor in the newest picture that is not to be left alone: its place on the
        path map, how far it is from the camera, and whether that comes from the calibrated camera."""
        result = self._seen
        if result is None:
            return []
        t, dims, model = self.app.tracker, self.app.dims, self.app.distance_model
        fx, fy = forward(t.heading)
        camera = (t.x + fx * dims.camera, t.y + fy * dims.camera)
        out = []
        for d in self._wanted(result).detections:
            if d.y2 < BallTracker.HELD_ABOVE_FRAC * result.height:          # the ball in the gripper
                continue
            place = self.place_of((d.x1 + d.x2) / 2.0 / result.width, d.y2, d.y2 / result.height)
            out.append((place[0], place[1], math.dist(camera, place), model is not None))
        return out

    def _wanted(self, result):
        """The camera result without the balls that are to be left alone."""
        fence = fence_of(self.app)
        if fence is None and not self.skipped and not self.released:
            return result
        keep = []
        for d in result.detections:
            place = self.place_of((d.x1 + d.x2) / 2.0 / result.width, d.y2, d.y2 / result.height)
            if fence is not None and fence.hides(place, (self.app.tracker.x, self.app.tracker.y, self.app.tracker.heading)):
                continue
            if getattr(self.app, "arena_on", False) and self.app.arena_site.ready and not self.app.arena_site.contains(place):
                continue                                                  # off the arena: not a ball to collect
            if all(math.dist(place, other) >= self.SKIP_CM for other in self.skipped + self.released):
                keep.append(d)
        return result._replace(detections=keep)

    def feed(self, result):
        if result is None:
            return
        self._seen = result
        self.tracker.update(self._wanted(result))
        if self._frame_stamp is None or result.stamp > self._frame_stamp:
            self._frame_stamp = result.stamp

    def ball(self):
        return self.tracker.ball()

    def frame_stamp(self):
        return self._frame_stamp

    def reading(self):
        stamp = self.app.dist_stamp
        if stamp is None:
            return None
        cm, goal = self.app.dist_cm, getattr(self.app, "goal", None)
        if goal is not None:                                        # an echo from a delivered ball says nothing
            t = self.app.tracker
            cm = reading_outside_goal((t.x, t.y, t.heading), cm, goal, self.app.dims)
        return Reading(cm, stamp)

    _marker_frame, _marker = None, None

    def marker(self):
        """The calibration marker in the newest camera picture, or None."""
        frame_id, rgb = self.app.camera.snapshot()
        if rgb is not None and frame_id != self._marker_frame:
            self._marker_frame, self._marker = frame_id, find_marker(rgb, time.monotonic())
        return self._marker

    def wheels(self):
        return self.app.wheel_raw

    def camera_cm(self, ball):
        model = self.app.distance_model
        return None if model is None else model.distance_cm(ball.bottom_y)

    def balls_seen_since(self, stamp):
        return self.tracker.seen_since(stamp)

    def ball_ahead(self):
        """Is a ball what the newest red line was drawn for: one in the picture, straight ahead, about where the line is?"""
        marks, result = getattr(self.app.tracker, "obstacles", None), self._seen
        if not marks or result is None:
            return False
        for d in result.detections:
            across = (d.x1 + d.x2) / 2.0 / result.width
            if abs(ball_angle_deg(across)) <= self.AHEAD_DEG and \
                    math.dist(self.place_of(across, d.y2, d.y2 / result.height), marks[-1][:2]) <= self.SAME_SPOT_CM:
                return True
        return False

    AHEAD_DEG, SAME_SPOT_CM = 12.0, 25.0

    def ball_spread(self, since):
        return self.tracker.spread_since(since)

    def telemetry(self):
        """The gyro's heading, the wheel encoders' distances and the gripper sensor, for the Collect log."""
        app = self.app
        left, right = app.wheel_cm or (None, None)
        return Telemetry(app.tracker.heading, left, right, gripper_text(app))

    def gripper_holds(self, since):
        """True when a reading of the gripper sensor taken since then shows a ball in the jaws, False when it shows none, None when
        there is no such reading (no sensor, or it has gone quiet)."""
        app = self.app
        if app.tof_stamp is None or app.tof_stamp < since:
            return None
        return app.tof_mm is not None and app.tof_mm <= TOF_NEAR_MM


class CollectWindow:
    """Teach the camera its distances and the grab spot, then Collect: the car turns to the paper ball, hops toward it, and plays a
    recorded pick-up move when the ultrasonic sensor says the ball is in the pick range (see ball_approach.py)."""

    READING_MAX_AGE_S = 2.0           # a grab spot is taught from a reading no older than this
    GOAL_BACK_OFF_CM = 6.0            # after releasing into the goal area: straight back this far before anything turns
    GOAL_STAGE_CM = 15.0              # the way to the goal area ends with a straight stretch of this length
    ROUND_CM = 35.0                   # a ball beside the goal area is tried again from this far on its other side
    MAX_ROUNDS = 4                    # drives round since the last delivery, after which a blocked ball is left at once ...
    MAX_BLOCKS = 12                   # ... and blocks after which Collect gives up
    MAX_MOVED_ON = 6                 # ... and leaves such a place for the next one this many times in a run
    MAX_BALLS = 999                   # the largest number of balls that can be asked for
    SPOT_SEEN_CM = 50.0               # a search spot this near the car has just been looked round from
    MAX_IN_THE_WAY = 8                # approaches ended by an obstacle, without a delivery, before Collect gives up
    OTHER_SIDES_DEG = (90.0, -90.0)   # where else round the goal area to release from when the way is shut
    DELIVERY_TIME_S = 600.0           # stepping round obstacles takes far longer than a straight drive back
    GOAL_WAIT_S = MOTION["goal_wait_s"]    # in an arena, every way to the goal area shut: wait this long and try again ...
    GOAL_WAITS = MOTION["goal_waits"]      # ... this many times, in case what is in the way is only passing
    _goal_wait, _goal_waits = None, 0
    _widen = None

    def __init__(self, app, car=None, moves_dir=MOVES_DIR, log_path=None, host=None, tabbed=False):
        """A window of its own; or, given `host` (the simulation's single window), only what a simulation uses, shown inside it:
        where to release, Collect, STOP, the status and the log."""
        self.app = app
        embedded = host is not None and not tabbed      # embedded: the simulation's panel; tabbed: a tab of the real car's window
        self.car = car or DashboardCar(app)
        self.moves_dir = Path(moves_dir)
        self.log_path = Path(log_path) if log_path else data_file("collect_log.txt")     # every run is written here
        self._logged, self._end_logged, self._move_tail = 0, True, LogTail()
        self.tracker = BallTracker()
        self.world = DashboardWorld(app, self.tracker)
        self.travel = self._new_travel()              # the car as it travels: it steps round obstacles
        self.approach = None
        self.delivery = None          # after a pick: bringing the ball back and releasing it
        self._home = self._release = None            # where Collect was pressed, and the release move, when it is to bring back
        self._bring = self._to_goal = self._keep = False    # this run: take the ball away, to the goal area, go on after it
        self._limit = 1                              # how many balls this run is to deliver; None = until no ball is found
        self._come_home = self._returning = False    # come back to the start when done; on the way there now
        self._start_place, self._result = None, ""   # where Collect was pressed, and how the run had ended before that way
        self._to_spot, self._visited, self._spots = False, set(), 0     # driving to a search spot; which have had their look
        self._spot_start = None       # how many spots had been looked round from when the first drive to one began
        self._in_the_way, self._other_sides, self._first_place = 0, [], None
        self._aim = None                             # aiming at the drop point for the ball held now, kept for a new way there
        self.delivered = 0
        self._final = ""                             # how this run ended, when that is more than the last part's own status
        self._detour = self._blocked = False         # driving round to a ball; the goal area just refused something
        self._moved_on = 0                           # times the run left a place that kept refusing, in this run
        self._blocked_ball, self._tried, self._blocks = None, [], 0
        self.samples = []             # (distance cm, bottom row) pairs for the camera calibration
        self.calibration = None       # the camera calibration by the car driving back, once pressed (see helpers/camera_calibration.py)
        self._calibration_over = True
        self.memory = None            # what a run has searched and seen, from Collect being pressed (see helpers/search_memory.py)
        self._target = None           # the remembered ball it is on its way to, or looking for
        self._still_since, self._still_pose, self._remembered_frame = 0.0, None, None
        self._start_total_cm, self._run_cm, self._distance_logged = 0.0, None, True
        self.move = None              # the selected pick-up move, validated
        if tabbed:
            win = self.win = tk.Frame(host, bg=BG)
            win.pack(fill="both", expand=True)
            hint = "Tick 'Detect paper balls' and put a ball in front of the camera."
        elif embedded:
            win = self.win = tk.Frame(host, bg=BG)
            win.pack(fill="both", expand=True)
            hint = "Place the goal area on the map, add balls, then press Collect."
        else:
            win = self.win = tk.Toplevel(app.root)
            win.title("Collect - drive to a paper ball and pick it up")
            win.configure(bg=BG)
            win.geometry("720x795+160+20")
            win.minsize(560, 520)
            win.protocol("WM_DELETE_WINDOW", self.close)
            hint = "Tick 'Detect paper balls' and put a ball in front of the camera."
        # teaching the camera and the grab spot, and choosing the moves: not shown in the simulation, which has its own
        top = tk.Frame(win, bg=BG) if embedded else win
        wide = 440 if embedded or tabbed else 600
        setup = tk.Frame(win, bg=BG) if tabbed else top      # the camera and grab spot lessons: folded away on the tab
        self.status_var = tk.StringVar(master=win, value=hint)
        self.distance_var = tk.StringVar(master=win, value="")
        self.spot_var = tk.StringVar(master=win, value=self._spot_text())
        self.move_var = tk.StringVar(master=win)
        self.release_var = tk.StringVar(master=win)

        def label(text, parent=None, **kw):
            return tk.Label(top if parent is None else parent, text=text, bg=BG, fg=kw.pop("fg", MUTED), font=(FONT, kw.pop("size", 9)), justify="left",
                            anchor="w", **kw)

        label("1. Camera distances (optional, makes it more accurate). Put one ball in front of the camera, type how far it is from "
              "the lens, and press Calibrate by driving back: the car reverses in steps and does the rest (it needs about 1.5 m of clear "
              "floor behind it).", parent=setup, wraplength=wide).pack(fill="x", padx=12, pady=(10, 2))
        auto = tk.Frame(setup, bg=BG)
        auto.pack(fill="x", padx=12, pady=2)
        tk.Label(auto, text="Ball is this far from the lens (cm)", bg=BG, fg=TEXT, font=(FONT, 9)).pack(side="left")
        self.first_var = tk.StringVar(master=win, value="20")
        tk.Entry(auto, textvariable=self.first_var, width=6, bg=CARD, fg=TEXT, insertbackground=TEXT, relief="flat").pack(side="left", padx=6)
        self.calibrate_button = app._button(auto, "Calibrate by driving back", self._calibrate_dialog)
        self.calibrate_button.pack(side="left")
        marker_row = tk.Frame(setup, bg=BG)
        marker_row.pack(fill="x", padx=12, pady=2)
        self.marker_button = app._button(marker_row, "Full calibration with marker", self._marker_dialog)
        self.marker_button.pack(side="left")
        tk.Label(marker_row, text="reverse to (cm from the marker)", bg=BG, fg=TEXT, font=(FONT, 9)).pack(side="left", padx=(8, 0))
        self.back_var = tk.StringVar(master=win, value=f"{MarkerCalibration.END_CM:g}")
        tk.Entry(marker_row, textvariable=self.back_var, width=6, bg=CARD, fg=TEXT, insertbackground=TEXT,
                 relief="flat").pack(side="left", padx=6)
        tk.Label(marker_row, text="marker flat on a wall; speeds need 150 or more", bg=BG, fg=MUTED,
                 font=(FONT, 9)).pack(side="left")
        label("Or by hand: put the ball at a measured distance from the lens, type it, Record. Do three or more different "
              "distances, then Fit and save.", parent=setup, wraplength=wide).pack(fill="x", padx=12, pady=(6, 2))
        cal = tk.Frame(setup, bg=BG)
        cal.pack(fill="x", padx=12, pady=2)
        tk.Label(cal, text="Distance (cm)", bg=BG, fg=TEXT, font=(FONT, 9)).pack(side="left")
        tk.Entry(cal, textvariable=self.distance_var, width=6, bg=CARD, fg=TEXT, insertbackground=TEXT, relief="flat").pack(side="left", padx=6)
        for text, command in (("Record", self._record_dialog), ("Clear", self.clear_samples), ("Fit and save", self.fit_and_save)):
            app._button(cal, text, command).pack(side="left", padx=(0, 6))
        self.samples_box = tk.Listbox(setup, bg=CARD, fg=TEXT, highlightthickness=1, highlightbackground=LINE, relief="flat",
                                      font=(FONT, 9), height=5, activestyle="none", exportselection=False)
        self.samples_box.pack(fill="x", padx=12, pady=4)
        label("2. Grab spot: put the ball where the pick-up move works (the car stopped, ball steady in the picture), then press Set grab spot.",
              parent=setup, wraplength=wide).pack(fill="x", padx=12, pady=(8, 2))
        spot = tk.Frame(setup, bg=BG)
        spot.pack(fill="x", padx=12, pady=2)
        app._button(spot, "Set grab spot", self.set_grab_spot).pack(side="left")
        tk.Label(spot, textvariable=self.spot_var, bg=BG, fg=ACCENT, font=(FONT, 9, "bold")).pack(side="left", padx=10)
        label("Choose the pick-up move and press Collect. The car moves by itself: STOP or the arrow keys stop it." if tabbed else
              "3. Choose the pick-up move and press Collect. The car moves by itself: STOP, the arrow keys or closing this window stop it.",
              wraplength=wide).pack(fill="x", padx=12, pady=(8, 2))
        run = tk.Frame(top, bg=BG)
        run.pack(fill="x", padx=12, pady=2)
        self.combo = ttk.Combobox(run, textvariable=self.move_var, values=self.move_names(), width=24, state="readonly",
                                  postcommand=lambda: self.combo.configure(values=self.move_names()))
        self.combo.pack(side="left")
        self.combo.bind("<<ComboboxSelected>>", lambda e: self.select_move(self.move_var.get()))
        self.collect_button = app._button(run, "Collect", self._collect_dialog)
        self.collect_button.pack(side="left", padx=8)
        self.stop_button = app._button(run, "STOP", self.stop, danger=True)
        self.stop_button.pack(side="left")
        back = tk.Frame(top, bg=BG)
        back.pack(fill="x", padx=12, pady=(4, 0))
        self.bring_var = tk.BooleanVar(master=win, value=True)
        tk.Checkbutton(
            back, text="Bring the ball back and release it with", variable=self.bring_var,
            bg=BG, fg=TEXT, selectcolor=CARD_HI, activebackground=BG, activeforeground=TEXT, highlightthickness=0, bd=0,
            takefocus=0, anchor="w", font=(FONT, 9), cursor="hand2",
        ).pack(side="left")
        self.release_combo = ttk.Combobox(back, textvariable=self.release_var, values=self.move_names(), width=18, state="readonly",
                                          postcommand=lambda: self.release_combo.configure(values=self.move_names()))
        self.release_combo.pack(side="left", padx=8)
        simulated = getattr(app, "sim", None) is not None
        where = tk.Frame(win, bg=BG)
        where.pack(fill="x", padx=12, pady=(4, 0))
        self.release_to_var = tk.StringVar(master=win, value="goal" if simulated else "start")
        self.mode_var = tk.StringVar(master=win, value="auto" if simulated else "count")     # auto / a number of balls
        self.count_var = tk.StringVar(master=win, value="1")
        self.home_var = tk.BooleanVar(master=win, value=True)
        look = dict(bg=BG, fg=TEXT, selectcolor=CARD_HI, activebackground=BG, activeforeground=TEXT, highlightthickness=0, bd=0,
                    takefocus=0, font=(FONT, 9), cursor="hand2")
        tk.Label(where, text="Release at:", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.release_row = where
        for text, value in (("start", "start"), ("goal area", "goal")):
            tk.Radiobutton(where, text=text, value=value, variable=self.release_to_var, **look).pack(side="left", padx=(6, 0))
        many = tk.Frame(win, bg=BG)
        many.pack(fill="x", padx=12, pady=(4, 0))
        tk.Label(many, text="Collect:", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left")
        choice = dict(look, variable=self.mode_var, disabledforeground=MUTED)
        self.auto_button = tk.Radiobutton(many, text="Auto (until no ball is found)", value="auto", **choice)
        self.auto_button.pack(side="left", padx=(6, 0))
        self.count_button = tk.Radiobutton(many, text="Number of balls:", value="count", **choice)
        self.count_button.pack(side="left", padx=(12, 0))
        self.count_box = tk.Entry(many, textvariable=self.count_var, width=4, justify="center", bg=CARD_HI, fg=TEXT,
                                  disabledbackground=BG, disabledforeground=MUTED, insertbackground=TEXT, relief="flat",
                                  highlightthickness=1, highlightbackground=LINE)
        self.count_box.pack(side="left", padx=(4, 0))
        self.count_box.bind("<FocusIn>", lambda e: self.mode_var.set("count"))     # typing a number chooses it
        done = tk.Frame(win, bg=BG)
        done.pack(fill="x", padx=12, pady=(4, 0))
        self.home_box = tk.Checkbutton(done, text="Come back to the start when done", variable=self.home_var,
                                       disabledforeground=MUTED, **look)
        self.home_box.pack(side="left")
        memory_row = tk.Frame(win, bg=BG)
        memory_row.pack(fill="x", padx=12, pady=(2, 0))
        self.memory_var = tk.BooleanVar(master=win, value=True)
        tk.Checkbutton(memory_row, text="Remember searched area and balls", variable=self.memory_var, **look).pack(side="left")
        self.forget_button = app._button(memory_row, "Forget search", self.forget_search)
        self.forget_button.pack(side="left", padx=8)
        self.search_button = app._button(memory_row, "Edit settings\u2026", self.edit_search)
        self.search_button.pack(side="left")
        self.search_dialog = None
        self.warn_var = tk.StringVar(master=win, value="")
        if embedded:
            go = tk.Frame(win, bg=BG)
            go.pack(fill="x", padx=12, pady=(8, 0))
            self.collect_button = app._button(go, "Collect", self._collect_dialog)
            self.collect_button.pack(side="left", fill="x", expand=True, padx=(0, 8))
            self.stop_button = app._button(go, "STOP", self.stop, danger=True)
            self.stop_button.pack(side="left", fill="x", expand=True)
        else:                                       # the pretend camera never needs the warning
            tk.Label(win, textvariable=self.warn_var, bg=BG, fg=WARN, font=(FONT, 9, "bold"), wraplength=wide, justify="left",
                     anchor="w").pack(fill="x", padx=12)
        status = tk.Label(win, textvariable=self.status_var, bg=BG, fg=TEXT, font=(FONT, 10, "bold"), wraplength=wide,
                          justify="left", anchor="w")
        status.pack(fill="x", padx=12, pady=(10, 4))
        self._log_shown = []
        self.log_box = tk.Listbox(win, bg=CARD, fg=TEXT, highlightthickness=1, highlightbackground=LINE, relief="flat",
                                  font=(FONT, 9), height=5 if embedded else 12, activestyle="none", exportselection=False)
        self.log_box.pack(fill="both", expand=True, padx=12, pady=(0, 12))
        self.setup_frame, self.setup_button = setup, None
        if tabbed:
            first = win.pack_slaves()[0]
            self.setup_button = app._button(win, "Camera setup\u2026", self.toggle_setup)
            self.setup_button.pack(anchor="w", padx=12, pady=(10, 0), before=first)
            setup.pack(fill="x", after=self.setup_button)
            self._setup_open_keeps = [self.setup_button, setup, status, self.log_box]
            show_only(win, [w for w in win.pack_slaves() if w is not setup])
        self._choose_the_usual_moves()
        if not embedded:               # in the simulation's window the dashboard ticks it, in step with the pretend car
            win.after(50, self._loop)

    def toggle_setup(self):
        """On the tab: the camera distance and grab spot lessons take the place of the run's controls, or give it back. The status
        and the log stay either way."""
        if self.setup_frame.winfo_manager():
            show_only(self.win, [w for w, _ in self.win.all_packed if w is not self.setup_frame])
            self.setup_button.configure(text="Camera setup" + chr(0x2026))
        else:
            show_only(self.win, self._setup_open_keeps)
            self.setup_button.configure(text="Back to collecting")

    def _choose_the_usual_moves(self):
        """The usual pick-up and release moves are chosen already, where their files exist."""
        names, hint = self.move_names(), self.status_var.get()
        if PICK_MOVE in names and self.select_move(PICK_MOVE):
            self._status(hint)                              # the first hint says what to do; "Move: ..." would hide it
        if RELEASE_MOVE in names:
            self.release_var.set(RELEASE_MOVE)

    # ---- helpers ------------------------------------------------------
    def _status(self, text):
        if self.status_var.get() != text:
            self.status_var.set(text)

    def _log(self, text):
        """Append a line to the run log (what it decided, which move step it was on, why it stopped). Never breaks Collect."""
        append_log(self.log_path, text)

    def _log_progress(self):
        """Write what is new since the last call: decision lines, the move step in progress, and how the run ended."""
        approach = self.approach
        if approach is None:
            return
        for line in approach.log[self._logged:]:
            self._log(line)
        self._logged = len(approach.log)
        for line in self._move_tail.new(approach.player.log):
            self._log(f"  move: {line}")
        if not approach.active and not self._end_logged:
            self._end_logged = True
            self._log(approach.status)
        delivery = self.delivery
        if delivery is None:
            return
        for line in delivery.log[self._back_logged:]:
            self._log(line)
        self._back_logged = len(delivery.log)
        for line in self._back_tail.new(delivery.player.log):
            self._log(f"  move: {line}")
        if not delivery.active and not self._back_end_logged:
            self._back_end_logged = True
            self._log(delivery.status)

    def _spot_text(self):
        spot = self.app.grab_spot
        if spot is None:
            return "no grab spot yet"
        return f"grab spot: {spot.x_ratio * 100:.0f}% across, sensor {spot.ultrasonic_cm:.1f} cm (pick range {spot.pick_min:.0f}-{spot.pick_max:.0f})"

    def _feed(self):
        self.world.feed(self.app.detector.latest_frame())

    def _refresh_samples(self, errors=None):
        self.samples_box.delete(0, "end")
        for n, (cm, row) in enumerate(self.samples):
            text = f"{cm:g} cm  -  picture row {row:.0f}"
            if errors and n < len(errors):
                text += f"   (the model says {errors[n][1]:.1f} cm, off by {errors[n][2]:+.1f})"
            self.samples_box.insert("end", text)

    # ---- camera distances ---------------------------------------------
    def record_sample(self, distance_cm):
        self._feed()
        ball = self.world.ball()
        if ball is None:
            self._status("No steady ball in the picture: tick 'Detect paper balls' and keep the ball still in view.")
            return False
        self.samples.append((float(distance_cm), ball.bottom_y))
        self._refresh_samples()
        self._status(f"Recorded {float(distance_cm):g} cm ({len(self.samples)} so far)")
        return True

    def _calibrate_dialog(self):
        """The button: the car is about to drive backwards with nothing to see behind it, so the person says the floor is clear."""
        if getattr(self.app, "sim", None) is None and not messagebox.askokcancel(
                "Calibrate the camera", "The car will drive backwards up to 150 cm, in small steps. Is the floor behind it clear?",
                parent=self.win):
            return False
        return self.calibrate_by_driving(self.first_var.get())

    def calibrate_by_driving(self, ball_cm, now=None, path=CALIB_FILE):
        """The car reverses from a ball `ball_cm` from the camera lens, records the ball's place in the picture at each stop, and
        keeps the fitted curve (see helpers/camera_calibration.py). Returns whether it started."""
        if self.active:
            self._status("Wait until the car has stopped first.")
            return False
        try:
            cm = float(str(ball_cm).replace(",", ".").strip())
        except ValueError:
            cm = None
        if cm is None or not 5.0 <= cm <= 100.0:
            self._status("Type how far the ball is from the camera lens: 5 to 100 cm.")
            return False
        if not self.car.connected():
            self._status("The car is not connected.")
            return False
        self.app.detect_var.set(True)                               # the ball has to be found in the picture
        toggled = getattr(self.app, "_detect_toggled", None)
        if toggled is not None:
            toggled()
        self.calibration = Calibration(self.world, self.car, cm, save=lambda model: save_model(path, model))
        if not self.calibration.start(time.monotonic() if now is None else now):
            self._status("The car is not connected.")
            return False
        self._calibration_over = False
        self._status(self.calibration.status)
        return True

    def _marker_dialog(self):
        if getattr(self.app, "sim", None) is None and not messagebox.askokcancel(
                "Full calibration", f"The car will drive backwards up to {self.back_var.get().strip()} cm from the marker, "
                "then drive toward it at 100% and 50%. Is the floor clear?",
                parent=self.win):
            return False
        return self.calibrate_with_marker(self.first_var.get(), end_cm=self.back_var.get())

    def calibrate_with_marker(self, first_cm, now=None, path=CALIB_FILE, end_cm=MarkerCalibration.END_CM):
        """The car reverses from a marker on a wall to end_cm (usually 250): camera distances and a correction for each wheel (see
        helpers/marker_calibration.py). Returns whether it started."""
        if self.active:
            self._status("Wait until the car has stopped first.")
            return False
        try:
            cm = float(str(first_cm).replace(",", ".").strip())
        except ValueError:
            cm = None
        if cm is None or not 15.0 <= cm <= 100.0:
            self._status("Type how far the marker is from the camera lens: 15 to 100 cm.")
            return False

        try:
            end = float(str(end_cm).replace(",", ".").strip())
        except ValueError:
            end = None
        if end is None or not max(80.0, cm + 30.0) <= end <= 300.0:
            self._status("Type how far back the car may go: 80 to 300 cm from the marker.")
            return False

        def save(model, factors, speeds):
            save_model(path, model)
            if speeds:
                full = speeds.get(100, self.app.tracker.cm_per_s_100)
                save_speed(self.app.speed_file, full, speeds.get(50))
                self.app.tracker.cm_per_s_100 = full
            scale = tuple(old if new is None else new for new, old in zip(factors, self.app.wheel_scale))
            if any(f is not None for f in factors):
                save_wheels(self.app.wheels_file, scale)
                self.app.wheel_scale = scale
        calibration = MarkerCalibration(self.world, self.car, cm, save=save, end_cm=end)
        if not self.car.connected() or not calibration.start(time.monotonic() if now is None else now):
            self._status("The car is not connected.")
            return False
        self.calibration, self._calibration_over = calibration, False
        self._status(calibration.status)
        return True

    def _tick_calibration(self, now):
        cal = self.calibration
        if cal.active:
            cal.tick(now)
            self._status(cal.status)
            if cal.active:
                return
        if self._calibration_over:
            return
        self._calibration_over = True
        for line in cal.log:
            self._log(f"calibration: {line}")
        if cal.ok:
            self.app.distance_model = cal.model
            self.samples = list(cal.samples)
            self._refresh_samples(cal.model.errors())
            lines = getattr(self.app, "lines_var", None)
            if lines is not None:
                lines.set(True)                                     # so that the result can be checked on the picture
            self._status(cal.status + ". The distance lines are on: a ball should have its bottom edge on its line.")

    def clear_samples(self):
        self.samples = []
        self._refresh_samples()
        self._status("Cleared the recorded distances")

    def fit_and_save(self, path=CALIB_FILE):
        try:
            model = DistanceModel.fit(self.samples)
            save_model(path, model)
        except (CalibrationError, OSError) as e:
            self._status(str(e))
            return False
        self.app.distance_model = model
        self._refresh_samples(model.errors())
        worst = max((abs(e[2]) for e in model.errors()), default=0.0)
        self._status(f"Saved the camera distances (the worst point is off by {worst:.1f} cm). Tick 'Distance lines' to check them.")
        return True

    # ---- grab spot ----------------------------------------------------
    def set_grab_spot(self, path=SPOT_FILE, now=None):
        now = time.monotonic() if now is None else now
        self._feed()
        ball = self.world.ball()
        reading = self.world.reading()
        if ball is None:
            self._status("No steady ball in the picture: the ball must be where the move works, and still.")
            return False
        if reading is None or reading.cm is None or now - reading.stamp > self.READING_MAX_AGE_S:
            self._status("No fresh distance reading: the sensor must see the ball (is the car connected?).")
            return False
        camera = self.world.camera_cm(ball)
        try:
            spot = GrabSpot(ball.x_ratio, reading.cm, camera)
            save_spot(path, spot)
        except (GrabSpotError, OSError) as e:
            self._status(str(e))
            return False
        self.app.grab_spot = spot
        self.spot_var.set(self._spot_text())
        self._status("Grab spot saved.")
        return True

    # ---- the move and collecting --------------------------------------
    def move_names(self):
        return sorted(p.stem for p in self.moves_dir.glob("*.json")) if self.moves_dir.exists() else []

    def _read_move(self, name):
        """The move in the file, ready to play; None (and why in the status) when it cannot be."""
        try:
            move = load_move(self.moves_dir / f"{name}.json")
        except MoveFileError as e:
            self._status(str(e))
            return None
        problems = validate_move(move, list(zip(SERVO_MIN_ANGLES, SERVO_MAX_ANGLES)))
        if problems:
            self._status(f"{name} will not play: {problems[0]}")
            return None
        return move

    def select_move(self, name):
        move = self._read_move(name)
        if move is None:
            self.move = None
            return False
        self.move = move
        self.move_var.set(name)
        self._status(f"Move: {name}")
        return True

    @property
    def active(self):
        """The car is being driven by Collect: on the way to a ball, picking it up, or bringing it back."""
        return (self._detour or self._returning or self._to_spot or self._goal_wait is not None
                or self._widen is not None or any(part is not None and part.active for part in (self.approach, self.delivery, self.calibration)))

    def collect(self, now=None):
        if self.active:
            self._status("Already collecting")
            return False
        if self.app.grab_spot is None:
            self._status("Set the grab spot first.")
            return False
        if self.move is None:
            self._status("Choose a pick-up move first.")
            return False
        if not self.car.connected():
            self._status("The car is not connected.")
            return False
        if not self.select_move(self.move_var.get()):    # read the file again: it may have been edited and saved since it was chosen
            return False
        release = home = None
        if self._arena() is not None:                    # in an arena the balls go to the goal, and the search is remembered
            self.bring_var.set(True)
            self.release_to_var.set("goal")
            self.memory_var.set(True)
        elif getattr(self.app, "arena_on", False):
            self._status("Set the arena's start and goal on the path map first.")
            return False
        bring = self.bring_var.get()
        to_goal = bring and self.release_to_var.get() == "goal"
        if to_goal and getattr(self.app, "goal", None) is None:
            self._status("Place the goal area on the path map first (or choose release at the start).")
            return False
        limit = self._balls_asked_for() if to_goal else 1
        if limit == 0:
            self._status(f"Type how many balls to collect (a whole number from 1 to {self.MAX_BALLS}), or choose Auto.")
            return False
        problem = self._area_problem(to_goal)
        if problem:
            self._status(problem)
            return False
        if bring:
            if not self.release_var.get():
                self._status("Choose a release move first (or untick bringing the ball back).")
                return False
            release = self._read_move(self.release_var.get())      # found out now, not with a ball in the jaws
            if release is None:
                return False
            home = self.car.position()
        self.app.detect_var.set(True)                    # the camera needs the model running
        self.app.detector.error = ""
        self.app.detector.enabled = True
        self._home, self._release = home, release
        # more than one only with the goal area: a ball released at the start lies in front of the car and would be picked up again
        self._bring, self._to_goal, self._limit = bring, to_goal, limit
        self._keep = limit != 1
        self._come_home, self._returning, self._result = to_goal and self.home_var.get(), False, ""
        self._start_place = self.car.position() if self._come_home else None
        self._to_spot, self._visited, self._in_the_way = False, set(), 0
        self._ball_first = False
        self.travel = self._new_travel()
        sim = getattr(self.app, "sim", None)
        if sim is not None:                               # a new run: what the last one ran into is forgotten
            sim.touched = sim.left_area = False
        self.delivered, self._final, self._detour, self._blocks, self._tried = 0, "", False, 0, []
        self.world.skipped, self.world.released = [], []
        self._moved_on = 0
        self._spot_start = None
        self.search = load_search(calibration_file("search.json"))
        self.memory = SearchMemory(look_range_cm=self.search["look_range_cm"]) if self.memory_var.get() else None
        if self.memory is not None and self._arena() is not None:       # finer squares, on the arena only, hidden behind
            self.memory = SearchMemory(cell_cm=self.ARENA_CELL_CM, look_range_cm=self.search["look_range_cm"])  # its known obstacles
            self.memory.solids = [list(polygon) for polygon in self._arena().obstacles_map()]
            self.memory.floor = self._arena().contains
        if self.memory is not None:
            self.memory.standing_only = self.search["standing_only"]
        self._target, self._still_pose, self._remembered_frame = None, None, None
        self._still_since = (time.monotonic() if now is None else now) - 1.0       # the car stands still as Collect is pressed
        self._last_heading, self._turned_at = None, -1e9
        self._arena_queue, self._arena_current, self._arena_done = [], None, []
        self.point_states = {}                               # search point -> a key of POINT_STATES
        self._arena_tries = 0
        self._probe, self._probe_looking = None, False       # something near being checked: a ball, or an obstacle
        self._probes = 0
        self.temporary, self._arena_later, self._came_back = [], [], False    # things not listed: where; places to try again
        self._start_total_cm = getattr(self.app.tracker, "total_cm", 0.0)
        self._run_cm = 0.0
        self._distance_logged = False
        self._goal_wait, self._goal_waits, self._goal_replans = None, 0, 0
        self._held_at, self._empty_since, self._lost_looks = None, None, 0
        self._widen = None
        self._glimpse, self._confirming, self._glimpsed = None, False, []
        self._side, self._sides = None, []
        self._neighbours = []
        arena = self._arena()
        if arena is not None:
            arena.clear_struck()
            self.travel = self._new_travel()
            places, turns, cm = arena.search_points()
            self._arena_queue = list(zip(places, turns))
            self._log(f"  arena  : {len(places)} search points, {cm / 100:.1f} m by {arena_route.METHODS[arena.method]}")
        if self._drive_back_inside():
            pass                                              # the approach starts when the car is back inside
        elif not self._new_approach(time.monotonic() if now is None else now,
                                    None if arena is None else 0):
            self._status("Could not start.")
            return False
        self._log(f"Collect started: move '{self.move_var.get()}' ({len(self.move['steps'])} steps, smooth={self.move.get('smooth')}), "
                  f"grab spot {self.app.grab_spot.x_ratio:.3f} across / sensor {self.app.grab_spot.ultrasonic_cm:.1f} cm")
        if self._camera_warning():
            self._log(self._camera_warning())
        self._status("Driving back inside the work area first" if self.approach is None else self.approach.status)
        return True

    def _drive_back_inside(self):
        """With the car by or past the work area's edge (driven there by hand), the first move is a drive back in, not a turn that
        could swing farther out. True when it is on its way."""
        area, pose = getattr(self.app, "work_area", None), self.car.position()
        if area is None or area.body_inside(pose, self.app.dims):
            return False
        fence = self._fence()
        place = area.clamp(pose[:2], self.app.dims) if fence is None else fence.clamp(pose[:2])
        if place is None or not self.travel.start_return(place[0], place[1], pose[2]):
            return False
        self.approach = self.delivery = None
        self._target, self._to_spot = None, True
        self._log("  search : the car stands by the edge of the work area: driving back inside first")
        return True

    def _balls_asked_for(self):
        """How many balls the run is to deliver: None = until no ball is found, 0 = what is typed makes no sense."""
        if self.mode_var.get() == "auto":
            return None
        typed = self.count_var.get().strip()
        return int(typed) if typed.isdecimal() and 1 <= int(typed) <= self.MAX_BALLS else 0

    def _abort(self, reason):
        """Stop whatever is driving; returns the status it leaves (None when nothing was)."""
        self._glimpse, self._side = None, None
        if self._confirming:
            self._confirming = False
            self._confirm_speed(None)
        if self._widen is not None:
            self._widen, self._final = None, f"Stopped: {reason}"
            self.travel.stop()
            self._log(self._final)
            return self._final
        if self._goal_wait is not None:
            self._goal_wait, self._final = None, f"Stopped: {reason}, the ball is still held"
            self._log(self._final)
            return self._final
        if self._detour or self._returning or self._to_spot:
            self._detour = self._returning = self._to_spot = False    # first: stopping the car calls back
            self._final = f"Stopped: {reason}"
            self.travel.stop()
            self._log(self._final)
            return self._final
        for part in (self.approach, self.delivery, self.calibration):
            if part is not None and part.active:
                part.abort(reason)
                return part.status
        return None

    def moved_cm(self):
        """How far the car has moved (cm) in the current or most recent Collect run, or None before any run."""
        if self.active and self._run_cm is not None:
            self._run_cm = max(0.0, getattr(self.app.tracker, "total_cm", 0.0) - self._start_total_cm)
        return self._run_cm

    def _log_distance(self):
        if not self._distance_logged and self._run_cm is not None:
            self._distance_logged = True
            moved = max(0.0, getattr(self.app.tracker, "total_cm", 0.0) - self._start_total_cm)
            self._run_cm = moved
            self._log(f"  distance: moved {moved:.0f} cm ({moved / 100:.2f} m)")

    def stop(self):
        status = self._abort("stopped by you")
        if status is not None:
            self._status(status)
            self._log_progress()
            self._log_distance()
        else:
            self.travel.stop()
            self._status("Stopped")

    # ---- the parts of a run ---------------------------------------------
    def _area(self):
        goal = getattr(self.app, "goal", None)
        return None if goal is None else (goal, self.app.dims)

    def _fence(self):
        return fence_of(self.app)

    def _marks(self):
        marks = getattr(self.app.tracker, "obstacles", None)
        return marks if isinstance(marks, list) else []

    def _new_travel(self):
        travel = RoundingCar(self.car, self.world, self._fence, self._marks())
        if self._arena() is not None:
            travel.max_around = 0                     # stepping sideways would leave the graph
        return travel

    def _obstacle_ahead(self, now):
        """An approach found something nearer than the ball: draw its red line (unless a ball explains it) and look again."""
        reading = self.world.reading()
        if reading is not None and reading.cm is not None and hasattr(self.app.tracker, "obstacles"):
            x, y, heading = self.car.position()
            fx, fy = forward(heading)
            reach = self.app.dims.ultrasonic + reading.cm
            self.app.tracker.obstacles.append([x + fx * reach, y + fy * reach, heading])
            if self.world.ball_ahead():
                self.app.tracker.obstacles.pop()
            else:
                self._log(f"  obstacle: something {reading.cm:.0f} cm ahead, marked on the map")
        self._in_the_way += 1
        if self._in_the_way > self.MAX_IN_THE_WAY:
            self._final = "Stopped: cannot get to the remaining balls"
            return self._log(self._final)
        self._new_approach(now)

    def _area_problem(self, to_goal):
        """Why the work area as it is cannot be collected in; empty when it can."""
        area = getattr(self.app, "work_area", None)
        if area is None:
            return ""
        if area.too_small(self.app.dims):
            return "The work area is too small for the car to turn in."
        site = self._arena()
        if to_goal and getattr(site, "drop", None) is None and not area.holds_goal(self.app.goal):
            return "The goal area must lie wholly inside the work area."
        if to_goal and fence_of(self.app).release_pose(self.car.position()) is None:
            return "The goal area is too close to the work area's edges: there is no room to release beside it."
        return ""

    def _note_block(self):
        """The goal area or the work area is in the way of the approach: remember which ball it was going for."""
        ball = self.world.ball()
        last = self.approach._last_ball
        if ball is None and last is not None and last.stamp >= self.approach._ready_since:      # (a picture from before the last move
            ball = last                                                                          # shows the ball from somewhere else)
        self._blocked = True
        self._blocked_ball = None if ball is None or ball.bottom_ratio is None else \
            self.world.place_of(ball.x_ratio, ball.bottom_y, ball.bottom_ratio)

    def _new_approach(self, now, turns=None):
        """A new look for a ball from here. turns: it turns this many times at most (a remembered ball is expected near)."""
        if turns is None:
            self._target = None
        self.tracker.reset()
        self.tracker.aim = self.app.grab_spot.x_ratio     # of balls equally near, the one in line for the grab
        car = GoalGuardCar(self.car, self._fence, self._note_block)
        player = GoalGuardPlayer(MovePlayer(self.car, SERVO_NAMES), self.car, self._fence, self._note_block)
        self.approach = Approach(self.world, car, player, self.move, self.app.grab_spot)
        self.approach.search_turns = Approach.SEARCH_TURNS if turns is None else turns
        if self._arena() is not None and turns == 0:
            self.approach.no_ball_s = MOTION["no_ball_s"]  # looking ahead only: no ball there is soon known
        if turns is None and self.memory is not None:
            self.approach.leave_search = self._noticed_ball
        self.delivery, self._blocked = None, False
        self._logged, self._end_logged, self._move_tail = 0, False, LogTail()
        x, y, heading = self.car.position()
        self._log(f"  look   : looking for a ball from x {x:.0f}, y {y:.0f} cm, heading {heading:+.0f} "
                  f"(turns at most {self.approach.search_turns})")
        return self.approach.start(now)

    def _noticed_ball(self):
        """Does the memory hold a ball seen more than once? Then turning all the way round first is wasted: it is gone to now."""
        if self.memory is None or not any(ball.seen >= 2 for ball in self.memory.balls):
            return False
        self._log("  memory : a ball has been noticed: going to it instead of turning on")
        return True

    def _after_approach(self, now):
        if self.approach.ok:
            self._forget_picked()
            if self._bring:
                self._log_progress()                      # the pick's last lines come before the way back's
                self._deliver(now)
            return
        if self._probe is not None and "no more balls" not in self.approach.status:      # backed off, still no ball to be had
            self._blocked = False
            if not self._not_a_ball():
                self._no_more_balls()
            return
        if self._arena() is not None and (self._blocked or "no more balls" not in self.approach.status):
            return self._leave_in_arena(now)
        if self._blocked:
            self.approach.status = "Stopped: the way to the ball leads into the goal area or out of the work area"
            self._log_progress()
            return self._go_round(now)
        if "closer than the ball" in self.approach.status:
            self._log_progress()
            return self._obstacle_ahead(now)
        if "no more balls" not in self.approach.status:
            if self.delivered:                                # the run ends here, with what it had delivered
                self._final = f"{self.approach.status}, {self._delivered_text()[6:].lower()}"
                self._log_progress()
                self._log(self._final)
            return
        if self._search_on(now):
            return
        self._no_more_balls()

    def _no_more_balls(self):
        """Nothing left to find: say how the run went, and come back if asked to."""
        beside, left = self._left_text(), len(self.world.skipped)
        if self.delivered and self._limit is not None:
            self._final = f"Done: {self.delivered} of {self._limit} balls delivered, no more balls{beside}"
        elif self.delivered:
            self._final = self._delivered_text() + beside
        elif left:
            self._final = self.approach.status + beside
        if self._final:
            self._log_progress()
            self._log(self._final)
        self._come_back(self._final or self.approach.status)

    def _left_text(self):
        """", 2 left beside the goal" / ", 1 could not be reached": what was left where it lay, said by why it was."""
        goal = getattr(self.app, "goal", None)
        near = sum(1 for ball in self.world.skipped
                   if goal is not None and math.dist(ball, (goal.x, goal.y)) <= goal.radius + 80.0)
        far = len(self.world.skipped) - near
        return (f", {near} left beside the goal" if near else "") + (f", {far} could not be reached" if far else "")

    def _deliver(self, now):
        self._held_at, self._empty_since = self.car.position(), None
        options, place = {}, self._home
        if self._to_goal:
            area = self._area()
            if area is None:
                self._final = "Stopped: the goal area was removed, the ball is still held"
                return self._log(self._final)
            pose = self.car.position()
            place = fence_of(self.app).release_pose(pose)
            if place is None:
                self._final = "Stopped: no room to release beside the goal area, the ball is still held"
                return self._log(self._final)
            options = dict(goal=True, near_cm=0.0, back_off_cm=self.GOAL_BACK_OFF_CM, stage_cm=self.GOAL_STAGE_CM,
                           back_first_cm=self._way_out_now() or 0.0, way_out=self._way_out_now)
        site, self._aim = self._arena(), None
        if self._to_goal and site is not None and getattr(site, "drop", None) is not None:
            aim = self._drop_aim(site)
            if aim is None:
                self._final = "Stopped: no marker placed behind the drop point, the ball is still held"
                return self._log(self._final)
            options, self._aim = self._aim_options(aim), aim
        # the drop point is reached from the goal node only: no other side of the goal area will do
        self._other_sides = list(self.OTHER_SIDES_DEG) if self._to_goal and self._aim is None else []
        self._first_place = place
        self._start_delivery(now, place, options)

    @staticmethod
    def _aim_options(aim):
        return dict(goal=True, near_cm=0.0, aim=aim)

    def _start_delivery(self, now, place, options):
        self.delivery = Delivery(self.world, self.travel, MovePlayer(self.car, SERVO_NAMES), self._release, place,
                                 max_time_s=self.DELIVERY_TIME_S, **options)
        self._back_logged, self._back_end_logged, self._back_tail = 0, False, LogTail()
        self.delivery.start(now)

    DROP_TURNS = (40.0, -40.0, 60.0, -60.0, 80.0, -80.0, 100.0, -100.0)   # at the drop point the car turns this far before it
    # lets go, one after the other, 20 deg apart: each ball lands in another place, beside the marker's line and off the balls before

    def _drop_aim(self, site):
        """For releasing at a drop point outside the arena: the marker nearest behind it, as seen from the goal node."""
        markers, _ = wall_markers.load_layout(data_file("arena") / "wall_markers.json", site.arena.width, site.arena.length)
        far = math.dist(site.goal, site.drop)
        behind = [(math.dist(place, site.drop), number) for number, place in markers.items()
                  if math.dist(place, site.goal) > far and math.dist(place, site.drop) <= 60.0]
        if not behind:
            return None
        gap, number = min(behind)

        def sight():
            _, rgb = self.app.camera.snapshot()
            if rgb is None or not self.app.camera.connected:
                return None
            return wall_markers.sight(wall_markers.see(rgb), number, rgb.shape[1], self.app.dims.fov)
        claw = self.app.dims.claw
        self._log(f"  release: drop point {far:.0f} cm from the goal node, aiming by marker {number} ({gap:.0f} cm behind it)")
        self._drops = getattr(self, "_drops", 0) + 1
        turn = self.DROP_TURNS[(self._drops - 1) % len(self.DROP_TURNS)]
        run = max(far - claw, 0.0)
        ux, uy = (site.drop[0] - site.goal[0]) / far, (site.drop[1] - site.goal[1]) / far
        reverse = 0.0                  # where the car lets go it turns; with no room there it backs up to where it can turn
        most = min(run, self.REVERSE_MOST_CM)        # backing further would release the ball short of the drop point
        # the drop point lies outside the work area on purpose: only the listed obstacles and the wall markers can be hit
        posts = [[(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)]
                 for x, y in (site.to_map(place) for place in markers.values()) for h in (self.MARKER_HALF_CM,)]
        while reverse <= most and not self._can_turn_at(site.to_map((site.goal[0] + ux * (run - reverse),
                                                                     site.goal[1] + uy * (run - reverse))),
                                                        in_area=False, more=posts):
            reverse += self.REVERSE_STEP_CM
        if reverse > most:
            self._log("  release: no room to turn at the drop point: releasing straight on, at the drop point")
            turn, reverse = 0.0, 0.0
        elif reverse:
            self._log(f"  release: no room to turn at the drop point: backing {reverse:.0f} cm to where it can, then turning")
        return dict(car=self.car, sight=sight, gap=gap + claw, run=run, turn=turn, reverse=reverse)

    REVERSE_STEP_CM = 5.0             # backing up to a place to turn is looked for in steps of this
    REVERSE_MOST_CM = 10.0            # and no further back than this: the ball must still land at the drop point

    MARKER_HALF_CM = 5.0              # a wall marker on its stand, as a square this far either side of its place

    def _can_turn_at(self, place, in_area=True, more=()):
        """Can the car turn round on the spot there: its body, at every heading (each 30 deg), clear of the listed obstacles and
        of `more` (polygons, map frame), and (in_area) inside the work area."""
        fence, dims = self._fence(), self.app.dims
        solids = [*(() if fence is None else fence.solids), *more]
        if in_area and fence is not None and fence.area is not None and not fence.area.contains(place, inset(dims)):
            return False
        return not any(overlap(body_at(place[0], place[1], turned, dims), solid)
                       for turned in range(0, 360, 30) for solid in solids)

    def _way_out_now(self):
        area = self._area()
        if area is None:
            return 0.0
        pose = self.car.position()
        cm = self._way_out(pose, *area)
        work = getattr(self.app, "work_area", None)
        if work is None or not cm:
            return cm
        return round(work.allowed_drive(pose, cm, self.app.dims), 1) or None      # None: the edge forbids backing out

    # ---- what the choices allow, and what to watch out for -------------------
    def _camera_warning(self):
        """With a goal area, balls are told apart by their estimated distance, which is rough from an uncalibrated camera."""
        if getattr(self.app, "sim", None) is not None or self.app.distance_model is not None:
            return ""
        if self.release_to_var.get() != "goal" and getattr(self.app, "goal", None) is None:
            return ""
        return "Camera distances are not calibrated: balls near the goal area may be missed or collected again (do step 1 first)."

    def _fit_arena(self):
        """In an arena balls go to the goal and the search is remembered: those two choices are put away."""
        in_arena = bool(getattr(self.app, "arena_on", False))
        if getattr(self, "_fitted_for", False) == in_arena:
            return
        self._fitted_for = in_arena
        if in_arena:                  # set now, not at Collect: until then the number of balls could not be chosen
            self.bring_var.set(True)
            self.release_to_var.set("goal")
            self.mode_var.set("auto")
        show_only(self.release_row, [] if in_arena else None)
        show_only(self.forget_button.master, [self.forget_button, self.search_button] if in_arena else None)

    def _show_choices(self):
        self._fit_arena()
        state = "normal" if self.bring_var.get() and self.release_to_var.get() == "goal" else "disabled"
        for choice in (self.auto_button, self.count_button, self.count_box, self.home_box):
            if str(choice.cget("state")) != state:
                choice.configure(state=state)
        warning = self._camera_warning()
        if self.warn_var.get() != warning:
            self.warn_var.set(warning)

    @staticmethod
    def _way_out(pose, goal, dims):
        """The straight drive (signed cm) that takes a car standing too close to the goal area back out of it; 0 when it is not
        (or hardly) too close; None when it is too close and faces so far sideways that driving straight would not help."""
        x, y, heading = pose
        away = math.hypot(x - goal.x, y - goal.y)
        short = keepout(goal, dims) - away
        if short <= 0.5 or away < 1e-6:
            return 0.0
        fx, fy = forward(heading)
        outward = ((x - goal.x) * fx + (y - goal.y) * fy) / away        # + = driving forward leads out
        if abs(outward) < 0.3:
            return None if short > 2.0 else 0.0        # sideways: a straight drive does not help, and turning here could swing into it
        return round(max(-40.0, min(40.0, short / outward)), 1)

    # ---- the memory: where to go next -------------------------------------
    STILL_S = 0.5                    # the car must have stood still this long, and the picture be taken after, to count as a look
    TURNED_S = 0.6                   # ... and for this long after it has turned, until a picture from the new heading comes
    BALL_ECHO_CM = 15.0              # a distance reading this close to a ball's distance is taken to be that ball
    TURNING_DEG_S = 6.0              # turning faster than this, a picture is too far from where the car is to note a ball from

    def _remember(self, now):
        """While the car stands still looking, every new picture marks the floor it shows and the balls in it."""
        memory, approach = self.memory, self.approach
        carrying = self.delivery is not None or self._to_spot       # driving with a ball to the goal, or to a spot
        if memory is None or (approach is None and not carrying):
            return
        pose = self.car.position()
        if self._last_heading is not None and abs(wrap180(pose[2] - self._last_heading)) > 0.5:
            self._turned_at = now                                  # the car is turning: the newest picture is from another heading
        self._last_heading = pose[2]
        still, moving = self._still_pose, False
        if still is None:
            self._still_pose = pose                           # as Collect is pressed the car stands still
        elif (self.car.motion_active() or math.hypot(pose[0] - still[0], pose[1] - still[1]) > 0.8
                or abs(wrap180(pose[2] - still[2])) > 0.8):
            self._still_pose, self._still_since = pose, now
            moving = True
        picture = self.world.picture()
        if picture is None or picture[0] == self._remembered_frame:
            return
        if moving:
            # Driving: the floor in the picture counts as searched and its balls are noted (the ball picked up is not in the picture,
            # and a ball seen on the way is one more to come back for), but no ball is counted missing: where the car was is less sure.
            if abs(self.app.gz) > self.TURNING_DEG_S or now - self._turned_at < self.TURNED_S:
                if abs(self.app.gz) > self.TURNING_DEG_S:
                    self._glimpse_while_turning(picture, pose)
                return
            self._remembered_frame = picture[0]
            self._note_balls(pose, moving=True)
            self._ball_on_the_way()
            return
        if (approach is None or not approach.looking() or now - self._still_since < self.STILL_S
                or picture[1] < self._still_since + 0.3):
            return
        self._remembered_frame = picture[0]
        self._note_balls(pose, moving=False)

    _ball_first, _ball_now = False, False

    def _ball_on_the_way(self):
        """In an arena, driving to a search point: a ball seen on the way is fetched first (the drive is stopped), then the
        route goes on from the point it was going to."""
        if (self._ball_first or self._arena() is None or not self._to_spot or self._arena_current is None
                or self._target is not None or self._confirming or self._probe is not None or self._side is not None
                or (self.delivery is not None and self.delivery.active) or self._returning or self._detour
                or self._glimpse is not None or not self.memory.balls):
            return
        self._ball_first = True
        self.travel.stop()
        self._log(f"  arena  : a ball seen on the way to the search point: stopping to fetch it first ({len(self.memory.balls)} noted)")

    def _leave_for_ball(self, now):
        """The drive was stopped for a ball seen on the way: the search point is kept for later and the nearest ball is gone to."""
        self._ball_first = False
        self._to_spot = False
        if self._arena_current is not None:
            if self._arena_done and self._arena_done[-1] == self._arena_current[0]:
                self._arena_done.pop()
            self._arena_queue.insert(0, self._arena_current)
            self._arena_current = None
        self._ball_now = True
        try:
            started = self._next_target()
        finally:
            self._ball_now = False
        if not started:
            self._no_more_balls()

    # ---- a ball seen while turning ----
    SAME_GLIMPSE_CM = 30.0           # a glimpse this near one already checked is not checked again
    _glimpse, _confirming, _glimpsed = None, False, ()

    def _glimpse_while_turning(self, picture, pose):
        """A picture from a turning car is blurred and late: a ball in it is not believed, only checked. Only a turn that is part
        of searching is broken off for it, never one that is lining up on a ball or taking one away."""
        approach = self.approach
        searching = (self._to_spot and self._probe is None) or (
            not self._to_spot and approach is not None and approach.active and approach._state == "moving" and approach._searched > 0)
        if self._confirming or self._glimpse is not None or self.delivery is not None or self._returning or self._detour \
                or not searching or picture[0] == self._remembered_frame:
            return
        self._remembered_frame = picture[0]
        for x, y, ahead, _ in self.world.places():
            if ahead >= MOVING_NEAR_CM and all(math.dist((x, y), old) > self.SAME_GLIMPSE_CM for old in self._glimpsed):
                self._glimpse = (x, y)
                return

    def _turn_back_to_glimpse(self):
        """Stop the turn and turn slowly back to where the ball was seen."""
        place, self._glimpse = self._glimpse, None
        if self._to_spot:
            self.travel.stop()
        elif self.approach.active:
            self.approach.abort("turning back to check something seen", show=False)
        else:
            return
        self._glimpsed = [*self._glimpsed, place]
        x, y = self.car.position()[:2]
        self._confirm_speed(MOTION["confirm_turn_speed_pct"])
        self._confirming, self._to_spot = True, True
        if not self.travel.start_return(x, y, heading_to((x, y), place)):
            return self._end_confirm_turn()
        self._log("  camera : something like a ball seen while turning: turning back slowly to check")

    def _confirm_speed(self, pct):
        """Set the car's turn speed; None: back to the slider's."""
        send = getattr(self.app, "_send", None)
        if send is None:
            return
        if pct is None:
            slider = getattr(self.app, "car_turn", None)
            pct = CAR_TURN_SPEED_DEFAULT if slider is None else slider.get()
        was = getattr(self.app, "_runner_sending", False)
        self.app._runner_sending = True                  # the program's own command, not you touching the controls
        try:
            send(f"Q{int(pct)}")
        finally:
            self.app._runner_sending = was

    def _end_confirm_turn(self):
        self._confirming, self._to_spot = False, False
        self._confirm_speed(None)

    def _note_balls(self, pose, moving):
        fence = self._fence()
        t = self.app.tracker
        hides = None if fence is None else (lambda place: fence.hides(place, (t.x, t.y, t.heading)))
        places = self.world.places()
        if moving:                       # a ball right by the claw seen from a driving car is the one being picked or let go: not a new one
            places = [p for p in places if p[2] >= MOVING_NEAR_CM]
        self.memory.look(pose, self.app.dims, places, hides, moving=moving, sight_cm=self._sight_cm(places))

    def _sight_cm(self, places):
        """How far from the camera the floor can be seen: to what the distance sensor reads ahead; None when it reads nothing, or
        what it reads is a ball in the picture (a ball hides next to nothing)."""
        reading = self.world.reading()
        if reading is None or reading.cm is None:
            return None
        sight = reading.cm + self.app.dims.ultrasonic - self.app.dims.camera
        return None if any(abs(p[2] - sight) <= self.BALL_ECHO_CM for p in places) else sight

    def _memory_text(self):
        area = getattr(self.app, "work_area", None)
        return f"{self.memory.coverage(area):.0%} searched, {len(self.memory.balls)} ball{'' if len(self.memory.balls) == 1 else 's'} remembered"

    _probe = None
    temporary = ()

    NEXT_TO_CM = 50.0                # a ball this near the one picked is gone to before any other
    _neighbours = ()

    def _neighbour_ball(self, here):
        """The nearest still remembered of the balls that lay beside the last one picked; None when there is none."""
        left = [ball for ball in self.memory.balls if any(ball is other for other in self._neighbours)]
        return min(left, key=lambda ball: math.dist(ball.place, here), default=None)

    def _forget_picked(self):
        """A ball was picked up: it is no longer where it was seen, and what was near it is to be searched again."""
        self._probe, self._probe_looking = None, False
        self._target = None
        if self.memory is None:
            return
        x, y, heading = self.car.position()
        fx, fy = forward(heading)
        claw = (x + fx * self.app.dims.claw, y + fy * self.app.dims.claw)
        # (the held ball is not among world.places(): what is there is still lying)
        gone = self.memory.picked(claw, still_there=[(bx, by) for bx, by, _, _ in self.world.places()])
        # the balls that lay beside it come first once this one is delivered
        self._neighbours = [ball for ball in self.memory.balls if math.dist(ball.place, claw) <= self.NEXT_TO_CM]
        self._log("  memory : the picked ball is forgotten" if gone is not None else "  memory : a ball was picked that was not remembered")

    # what "Edit settings" shows: (heading, column, [(where it is kept, name, label)])
    SETTING_GROUPS = (
        ("Moving", 0, (("motion", "drive_speed_pct", "Drive speed (%)"),
                       ("motion", "turn_speed_pct", "Turn speed (%)"),
                       ("motion", "confirm_turn_speed_pct", "Turning back to check a ball (%)"),
                       ("path", "fast_pct", "Speed on the way to a node (%)"),
                       ("path", "slow_pct", "Speed close to a node (%)"),
                       ("path", "slow_within_cm", "Slow down this near a node (cm)"),
                       ("path", "arrive_cm", "A node is reached within (cm)"),
                       ("path", "turn_within_deg", "No turn when within (degrees)"),
                       ("path", "turn_extra_deg", "Extra asked on a turn (degrees)"))),
        ("Waiting", 1, (("motion", "turn_quiet_s", "Turn is over after still for (s)"),
                        ("motion", "turn_settle_s", "Rest after a turn (s)"),
                        ("motion", "drive_settle_s", "Rest after a drive (s)"),
                        ("motion", "camera_settle_s", "Rest before looking (s)"),
                        ("motion", "no_ball_s", "No ball at a node after (s)"),
                        ("motion", "goal_wait_s", "Wait when the goal is shut (s)"),
                        ("motion", "goal_waits", "How many such waits"))),
        ("Searching", 1, (("search", "look_range_cm", "Floor counts as seen up to (cm)"),
                          ("search", "skip_seen_cm", "Skip a node: floor seen this near (cm)"),
                          ("search", "standing_only", "Count only looks while standing still"),
                          ("search", "never_skip", "Never skip a node"))),
    )

    def _settings_now(self):
        path = calibration_file("motion.json")
        return {"motion": load_motion(path) if path.exists() else dict(MOTION),
                "path": asdict(getattr(self.app, "path_settings", None) or PathSettings()),
                "search": load_search(calibration_file("search.json"))}

    @staticmethod
    def _allowed(where, name):
        """The choices of a setting, or its (lowest, highest, bounds_included)."""
        if where == "search":
            return None if name in SEARCH_SWITCHES else (*SEARCH_NUMBERS[name][1:], True)
        if where == "path":
            return CHOICES[name] if name in CHOICES else (*RANGES[name], True)
        low, high = MOTION_RANGES[name][1:]
        if name.endswith("_pct") or name == "goal_waits":
            return low + 1, high - 1, True
        return low, high, False

    @staticmethod
    def _shown(value):
        return value if isinstance(value, bool) else f"{value:g}"

    def edit_search(self):
        """The button: speeds, waits and how the floor is searched. The simulation keeps its own, apart from the real car's."""
        if self.search_dialog is not None and self.search_dialog.winfo_exists():
            return self.search_dialog.lift()
        win = self.search_dialog = tk.Toplevel(self.search_button)
        win.title("Settings (simulated car)" if getattr(self.app, "sim", None) is not None else "Settings (real car)")
        win.configure(bg=BG, padx=14, pady=12)
        win.resizable(False, False)
        values, self.search_vars = self._settings_now(), {}
        columns = [tk.Frame(win, bg=BG) for _ in range(2)]
        for i, column in enumerate(columns):
            column.grid(row=0, column=i, sticky="n", padx=(0 if i == 0 else 20, 0))
        for heading, column, settings in self.SETTING_GROUPS:
            group = tk.Frame(columns[column], bg=BG)
            group.pack(fill="x", pady=(0, 10))
            tk.Label(group, text=heading, bg=BG, fg=ACCENT, font=(FONT, 10, "bold")).grid(row=0, column=0, sticky="w")
            group.columnconfigure(0, weight=1)
            for row, (where, name, label) in enumerate(settings, 1):
                allowed = self._allowed(where, name)
                if allowed is None:
                    var = tk.BooleanVar(master=win, value=values[where][name])
                    tk.Checkbutton(group, text=label, variable=var, bg=BG, fg=TEXT, selectcolor=CARD, activebackground=BG,
                                   activeforeground=TEXT, font=(FONT, 9)).grid(row=row, column=0, columnspan=2, sticky="w")
                else:
                    hint = " or ".join(map(str, allowed)) if where == "path" and name in CHOICES \
                        else f"{allowed[0]:g}-{allowed[1]:g}"
                    var = tk.StringVar(master=win, value=self._shown(values[where][name]))
                    tk.Label(group, text=f"{label}, {hint}", bg=BG, fg=TEXT, font=(FONT, 9)).grid(row=row, column=0, sticky="w",
                                                                                                pady=1)
                    tk.Entry(group, textvariable=var, width=6, bg=CARD, fg=TEXT, insertbackground=TEXT, relief="flat").grid(
                        row=row, column=1, padx=(10, 0))
                self.search_vars[name] = var
        self.search_note = tk.StringVar(master=win, value="")
        tk.Label(win, textvariable=self.search_note, bg=BG, fg=WARN, font=(FONT, 9)).grid(row=1, column=0, columnspan=2, sticky="w")
        row = tk.Frame(win, bg=BG)
        row.grid(row=2, column=0, columnspan=2, sticky="e", pady=(6, 0))
        self.app._button(row, "Defaults", self.default_search).pack(side="left", padx=(0, 8))
        self.app._button(row, "Save", self.save_search_settings).pack(side="left")

    def default_search(self):
        """Put the usual values in the boxes (Save keeps them)."""
        defaults = {"motion": {name: default for name, (default, _, _) in MOTION_RANGES.items()},
                    "path": asdict(PathSettings()), "search": load_search("")}
        for _, _, settings in self.SETTING_GROUPS:
            for where, name, _ in settings:
                self.search_vars[name].set(self._shown(defaults[where][name]))

    def save_search_settings(self):
        """Check every box, then keep the values and use them from now on. Nothing is saved when one is wrong."""
        values = self._settings_now()
        for _, _, settings in self.SETTING_GROUPS:
            for where, name, label in settings:
                allowed = self._allowed(where, name)
                if allowed is None:
                    values[where][name] = bool(self.search_vars[name].get())
                    continue
                try:
                    value = float(self.search_vars[name].get().replace(",", "."))
                except ValueError:
                    value = math.nan
                if where == "path" and name in CHOICES:
                    if value not in allowed:
                        return self.search_note.set(f"{label}: give {' or '.join(map(str, allowed))}")
                    value = int(value)
                else:
                    low, high, included = allowed
                    if not (low <= value <= high if included else low < value < high):
                        words = "from {:g} to {:g}" if included else "between {:g} and {:g}"
                        return self.search_note.set(f"{label}: give a number " + words.format(low, high))
                    if where == "motion" and (name.endswith("_pct") or name == "goal_waits"):
                        value = int(value)
                values[where][name] = value
        try:
            save_motion(calibration_file("motion.json"), values["motion"])
            save_search(calibration_file("search.json"), values["search"])
        except OSError as error:
            return self.search_note.set(f"Could not save: {error}")
        self.app.apply_path_settings(**{name: values["path"][name] for _, _, settings in self.SETTING_GROUPS
                                        for where, name, _ in settings if where == "path"})
        self.apply_motion(values["motion"])
        self.search = values["search"]
        if self.memory is not None:                            # also for the run going on now
            self.memory.look_range_cm = self.search["look_range_cm"]
            self.memory.standing_only = self.search["standing_only"]
        self.search_dialog.destroy()
        self._status("Saved the settings.")

    def apply_motion(self, values):
        """Use these speeds and waits from now on, without starting the program again."""
        global CAR_SPEED_DEFAULT, CAR_TURN_SPEED_DEFAULT
        before = dict(MOTION)
        MOTION.update(values)
        CAR_SPEED_DEFAULT, CAR_TURN_SPEED_DEFAULT = MOTION["drive_speed_pct"], MOTION["turn_speed_pct"]
        PathRunner.TURN_QUIET_S, PathRunner.SETTLE_S = MOTION["turn_quiet_s"], MOTION["turn_settle_s"]
        PathRunner.DRIVE_SETTLE_S = MOTION["drive_settle_s"]
        Approach.SETTLE_S = MOTION["camera_settle_s"]
        CollectWindow.GOAL_WAIT_S, CollectWindow.GOAL_WAITS = MOTION["goal_wait_s"], MOTION["goal_waits"]
        for name, slider, changed, send in (("drive_speed_pct", "car_speed", "_speed_changed", "_send_speed"),
                                            ("turn_speed_pct", "car_turn", "_turn_speed_changed", "_send_turn_speed")):
            if MOTION[name] == before[name] or getattr(self.app, slider, None) is None:
                continue                                       # (a slider moved by hand is left as it is)
            getattr(self.app, slider).set(MOTION[name])
            getattr(self.app, changed)(MOTION[name])
            was = getattr(self.app, "_runner_sending", False)
            self.app._runner_sending = True                    # not you touching the controls
            try:
                getattr(self.app, send)()
            finally:
                self.app._runner_sending = was

    def forget_search(self):
        """The button: what was searched and seen is forgotten."""
        self.point_states = {}
        if self.memory is None:
            self._status("Nothing is remembered: it starts when Collect is pressed.")
            return
        self.memory.forget()
        self._target = None
        self._status("Forgot what was searched and where balls were seen.")
        self._log("  memory : forgotten by you")

    def _search_on(self, now):
        """The approach found no more balls here: drive on to where to look next. True when the car is on its way."""
        if self._probe is not None:
            return self._not_a_ball()
        if self._arena() is not None and self._target is None:
            self._mark_point("searched")
            self._arena_current = None                        # that search point has had its look
        if self.memory is None:
            return self._next_spot()
        if self._target is not None:
            if isinstance(self._target, tuple):                  # the place a dropped ball was last held: not in the memory
                self._log(f"  memory : no ball found near x {self._target[0]:.0f}, y {self._target[1]:.0f} cm where it dropped")
            else:
                self.memory.drop(self._target)
                self._log(f"  memory : no ball at the remembered place x {self._target.x:.0f}, y {self._target.y:.0f} cm: forgotten")
            self._target = None
        return self._next_target()

    def _next_target(self):
        """By the memory: to the nearest remembered ball, else to where most floor is not yet searched. True when the car is on its
        way; False when there is nowhere left (or no way to it)."""
        memory, fence = self.memory, self._fence()
        stand = (lambda place: tuple(place)) if fence is None else fence.clamp
        x, y = self.car.position()[:2]
        if self._arena() is not None:
            return self._next_arena_target(stand, (x, y))
        for _ in range(len(memory.balls) + 1):
            ball = self._neighbour_ball((x, y)) or memory.nearest_ball((x, y))
            if ball is None:
                break
            sx, sy, heading = memory.view_spot(ball, (x, y))
            place = stand((sx, sy))
            if place is not None and self.travel.start_return(place[0], place[1], heading):
                self._target, self._to_spot = ball, True
                self._log_progress()
                self._log(f"  memory : driving to a remembered ball at x {ball.x:.0f}, y {ball.y:.0f} cm ({self._memory_text()})")
                return True
            memory.drop(ball)
            self._log(f"  memory : no way to the remembered ball at x {ball.x:.0f}, y {ball.y:.0f} cm: forgotten")
        area = getattr(self.app, "work_area", None)
        for _ in range(8):
            spot = memory.next_spot(area, self.app.dims, (x, y), valid=stand)
            if spot is None:
                return False
            if self.travel.start_return(*spot):
                self._target, self._to_spot = None, True
                self._log_progress()
                self._log(f"  memory : driving to a place not searched yet at x {spot[0]:.0f}, y {spot[1]:.0f} cm ({self._memory_text()})")
                return True
            memory.mark_disc(spot[0], spot[1], 60.0)              # no way there: not tried again
            self._log(f"  memory : no way to the place at x {spot[0]:.0f}, y {spot[1]:.0f} cm")
        return False

    # ---- the work area is searched from spot to spot -----------------------
    def _next_spot(self):
        """With a work area: drive to the nearest search spot not looked round from yet. False when there is none to go to."""
        area = getattr(self.app, "work_area", None)
        if area is None:
            return False
        spots = area.search_spots(self.app.dims)
        self._spots = len(spots)
        x, y = self.car.position()[:2]
        self._visited |= {i for i, spot in enumerate(spots) if math.dist(spot, (x, y)) <= self.SPOT_SEEN_CM}
        if self._spot_start is None:
            self._spot_start = len(self._visited)             # the spots it has looked round from are not ones to drive to
        for i in sorted((i for i in range(len(spots)) if i not in self._visited), key=lambda i: math.dist(spots[i], (x, y))):
            self._visited.add(i)
            spot = spots[i]
            if self.travel.start_return(spot[0], spot[1], heading_to((x, y), spot)):
                self._log_progress()
                self._to_spot = True
                self._log(f"  search : driving to search spot {len(self._visited) - self._spot_start} of "
                          f"{self._spots - self._spot_start} "
                          f"(x {spot[0]:.0f}, y {spot[1]:.0f} cm)")
                return True
        return False

    # ---- in an arena: from search point to search point along its graph ----
    point_states = {}
    search = None                                              # load_search(): set as Collect starts

    @staticmethod
    def point_key(place):
        return round(place[0], 1), round(place[1], 1)

    def _mark_point(self, state):
        """What became of the search point being gone to. One already searched stays so."""
        if self._arena_current is None:
            return
        key = self.point_key(self._arena_current[0])
        if self.point_states.get(key) != "searched":
            self.point_states[key] = state

    ARENA_CELL_CM = 10.0             # the searched floor is counted in squares this wide in an arena

    def _arena(self):
        app = self.app
        return app.arena_site if getattr(app, "arena_on", False) and getattr(app, "arena_site", None) is not None \
            and app.arena_site.ready else None

    def _arena_looked(self, place):
        if self.search["never_skip"]:
            return False
        site, size, seen_cm = self._arena(), self.memory.cell_cm, self.search["skip_seen_cm"]
        reach = int(seen_cm // size) + 1
        ci, cj = self.memory.cell_of(*place)
        for i in range(ci - reach, ci + reach + 1):
            for j in range(cj - reach, cj + reach + 1):
                centre = self.memory.center((i, j))
                if (i, j) not in self.memory.cells and math.dist(centre, place) <= seen_cm and site.contains(centre):
                    return False
        return True

    def _arena_ball(self, here):
        """A remembered ball whose nearest search point has had its turn already (the others wait until the route gets there).
        A ball that lay beside the last one picked does not wait."""
        beside = self._neighbour_ball(here)
        if beside is not None:
            return beside
        later = [place for place, _ in self._arena_queue]
        done = self._arena_done + ([self._arena_current[0]] if self._arena_current else [])
        due = [ball for ball in self.memory.balls
               if self._ball_now or not later or min((math.dist(ball.place, p) for p in done), default=math.inf)
               <= min(math.dist(ball.place, p) for p in later)]
        return min(due, key=lambda ball: math.dist(ball.place, here), default=None)

    # ---- a ball beside an obstacle: from another side ----
    BESIDE_CM = 25.0                 # a ball this near a listed obstacle may be had from another side
    SIDE_STAGE_CM = 10.0             # the car starts this far short of the pick distance, so that it drives in
    SIDE_STEP_DEG = 15
    SIDE_APART_DEG = 45.0            # another side is at least this far round from the one that failed
    SIDE_TRIES = 2                   # sides tried for one ball
    _side, _sides = None, ()

    def _side_places(self, ball, heading):
        """[(x, y, heading)] to pick the ball from, nearest the failed side first: the car's body is clear where it stands, all
        the way round (it turns there), and through the drive in and the pick-up move; the graph has a way there."""
        fence, site, dims = self._fence(), self._arena(), self.app.dims
        here = self.car.position()[:2]
        reach = dims.ultrasonic + self.app.grab_spot.ultrasonic_cm
        player = GoalGuardPlayer(None, self.car, self._fence, None)

        def apart(h):
            return abs(wrap180(h - heading))

        out = []
        for h in sorted((wrap180(heading + d) for d in range(0, 360, self.SIDE_STEP_DEG)), key=apart):
            if apart(h) < self.SIDE_APART_DEG:
                continue
            fx, fy = forward(h)
            x, y = (ball[0] - fx * (reach + self.SIDE_STAGE_CM), ball[1] - fy * (reach + self.SIDE_STAGE_CM))
            if fence.area is not None and not fence.area.contains((x, y), inset(dims)):
                continue
            if any(overlap(body_at(x, y, turned, dims), solid) for turned in range(0, 360, 30) for solid in fence.solids):
                continue
            in_cm = self.SIDE_STAGE_CM + 1.5
            if abs(fence.allowed_drive((x, y, h), in_cm)) < in_cm - 1e-9:
                continue
            at_pick = (x + fx * self.SIDE_STAGE_CM, y + fy * self.SIDE_STAGE_CM, h)
            if player._reaches_over(fence, self.move, at_pick):
                continue
            way = site.way(here, (x, y))
            if way is None:
                continue
            corners = [here, *way]
            if any(abs(fence.allowed_drive((*a, heading_to(a, b)), math.dist(a, b))) < math.dist(a, b) - 1e-6
                   for a, b in zip(corners, corners[1:]) if math.dist(a, b) > 3.0):
                continue
            out.append((x, y, h))
        return out

    def _try_other_side(self, ball, refused=False):
        """The pick from here failed. When the ball lies beside an obstacle, or the drive to it was refused (a listed obstacle
        in the way), drive round over the graph and try it from another side. True when the car is on its way."""
        fence = self._fence()
        if ball is None or fence is None or not fence.solids:
            return False
        solid = [np.float32(polygon) for polygon in fence.solids]
        if not refused and all(-cv2.pointPolygonTest(p, (float(ball[0]), float(ball[1])), True) > self.BESIDE_CM for p in solid):
            return False
        tries = sum(1 for old in self._sides if math.dist(old, ball) <= self.SAME_GLIMPSE_CM)
        if tries >= self.SIDE_TRIES:
            return False
        places = self._side_places(ball, self.car.position()[2])
        for x, y, heading in places:
            if self.travel.start_return(x, y, heading):
                self._sides = [*self._sides, ball]
                self._side, self._to_spot, self._blocked = ball, True, False
                self._log_progress()
                self._log(f"  arena  : the ball at x {ball[0]:.0f}, y {ball[1]:.0f} cm cannot be had straight on: trying from another "
                          f"side (heading {heading:.0f})")
                return True
        self._log("  arena  : obstacle too close on every side of the ball")
        return False

    def _leave_in_arena(self, now):
        """A ball that cannot be had from here (an obstacle by it, missed too often): leave it where it lies and go on with the
        route. The run does not end over one ball."""
        if "no distance readings" in str(self.approach.status):     # the sensor is silent: every next try would stop the same way
            self._final = "Stopped: the distance sensor sends nothing. Restart the car, then press Collect again"
            return self._log(self._final)
        ball = (self._blocked_ball if self._blocked else None) or self.world.ball()
        if isinstance(ball, tuple) and len(ball) == 2:
            place = ball
        elif ball is not None:
            place = self.world.place_of(ball.x_ratio, ball.bottom_y, ball.bottom_ratio)
        else:                                             # no ball in view: nothing to write down as one left behind
            place = None
        status = str(self.approach.status)
        if self._try_other_side(place, refused="could not start the drive" in status or "room before" in status):
            return
        self._blocked = False
        self._log_progress()
        if place is None:
            self._log(f"  arena  : no ball in view, going on ({self.approach.status})")
        else:
            self.world.skipped.append(place)
            if self.memory is not None:
                self.memory.forget_near(place, 30.0)
            self._log(f"  arena  : the ball at x {place[0]:.0f}, y {place[1]:.0f} cm is left ({self.approach.status})")
        self._target, self._arena_current = None, None
        if not self._next_target():
            self._no_more_balls()

    AT_POINT_CM = 15.0               # this near a search point, it has been got to
    ARENA_TRIES = 3                  # ways planned afresh to one place before it is given up

    def _not_a_ball(self):
        """Backed off and no ball there: it is an obstacle that is not listed. Leave that stretch out and plan again."""
        hit, self._probe, self._probe_looking = self._probe, None, False
        self._arena().strike(hit)
        if all(math.dist(hit, other) > self.SAME_TEMPORARY_CM for other in self.temporary):
            self.temporary.append(hit)
            self._log(f"  arena  : something temporary at x {hit[0]:.0f}, y {hit[1]:.0f} cm: noted, to come back to at the end")
        self._probes += 1
        self._arena_tries += 1
        if self._arena_tries > self.ARENA_TRIES or self._probes > self.MAX_PROBES:     # this place cannot be got to: give it up
            self._arena_tries = 0
            if self._target is not None:
                self.memory.drop(self._target)
            self._try_later()
            self._mark_point("missed")
            self._target, self._arena_current = None, None
            self._log("  arena  : no ball there, and no way to that place for now")
        else:
            self._log("  arena  : no ball there: that stretch is left out, planning again")
            reading = self.world.reading()
            if reading is not None and reading.cm is not None:
                return self._look_sides(reading.cm, self._go_on_searching)
        return self._next_target()

    def _replan_arena(self):
        """Something stood on the way that the graph does not know of: leave that edge out and plan the way again."""
        reading = self.world.reading()
        self._arena_tries += 1
        if self._arena_tries > self.ARENA_TRIES or reading is None or reading.cm is None:
            self._arena_tries = 0
            if self._target is not None:
                self.memory.drop(self._target)
            self._try_later()
            self._mark_point("missed")
            self._target, self._arena_current = None, None
            return self._next_target()
        x, y, heading = self.car.position()
        fx, fy = forward(heading)
        reach = self.app.dims.ultrasonic + reading.cm
        self._arena().strike((x + fx * reach, y + fy * reach))
        self._log("  arena  : something unexpected on the way: that stretch is left out, planning again")
        return self._look_sides(reading.cm, self._go_on_searching)

    def _go_on_searching(self, now):
        if not self._next_target():
            self._no_more_balls()

    # ---- something unlisted: how wide is it? ----
    LOOK_SIDE_DEG = 30.0             # looked at this far to each side
    LOOK_BACK_CM = 25.0              # backed off this far before turning
    SAME_DEPTH_CM = 25.0             # a reading at most this much farther than the first is taken to be the same thing
    LOOK_SETTLE_S, LOOK_WAIT_S = 0.6, 3.0

    def _look_sides(self, cm, then):
        """The sensor saw one point of it, cm ahead. Back off, so that no corner swings into it, turn left, right and back, leaving out of the graph whatever shows there at
        a like depth, then go on with then(now). Always True: the car is busy."""
        turns = [self.LOOK_SIDE_DEG, -2.0 * self.LOOK_SIDE_DEG, self.LOOK_SIDE_DEG]
        fence = self._fence()
        back = self.LOOK_BACK_CM if fence is None else abs(fence.allowed_drive(self.car.position(), -self.LOOK_BACK_CM))
        moving = back >= 1.0 and self.car.connected() and self.travel.start_drive(-round(back, 1), 50, 3)
        self._widen = dict(turns=turns, cm=cm + (back if moving else 0.0), then=then, moving=moving, ready=None, look=False)
        return True

    def _tick_widening(self, now):
        look = self._widen
        if look["moving"]:
            if self.travel.motion_active():
                return
            look["moving"], look["ready"] = False, now
        look["ready"] = now if look["ready"] is None else look["ready"]
        if look["look"]:
            reading = self.world.reading()
            fresh = reading is not None and reading.stamp >= look["ready"] + 0.3
            if now < look["ready"] + self.LOOK_SETTLE_S or (not fresh and now < look["ready"] + self.LOOK_WAIT_S):
                return
            if fresh and reading.cm is not None and reading.cm <= look["cm"] + self.SAME_DEPTH_CM:
                self._strike_ahead(reading.cm)
            look["look"] = False
        if look["turns"]:
            turn = look["turns"].pop(0)
            if self.car.connected() and self.travel.start_turn(turn):
                look["moving"], look["look"] = True, bool(look["turns"])        # the last turn only faces ahead again
            return
        self._widen = None
        look["then"](now)

    def _strike_ahead(self, cm):
        """Leave out of the graph what stands cm ahead of the sensor, unless it is something listed."""
        x, y, heading = self.car.position()
        fx, fy = forward(heading)
        reach = self.app.dims.ultrasonic + cm
        hit = (x + fx * reach, y + fy * reach)
        fence = self._fence()
        body = body_at(hit[0], hit[1], 0.0, self.app.dims)
        site = self._arena()
        if site.contains(hit) and not (fence is not None and any(overlap(body, solid) for solid in fence.solids)):
            site.strike(hit)

    def _next_arena_target(self, stand, here):
        return self._to_arena_ball(stand, here) or self._to_arena_point(here) or self._to_arena_ball(stand, here)

    def _view_place(self, ball, here, stand):
        """Where to stand to look at a remembered ball in an arena: as view_spot says, unless the car would stand in a listed
        obstacle there or have one between it and the ball: then nearer, farther or round to the side. None when nowhere will do."""
        fence = self._fence()
        solids = () if fence is None else fence.solids
        back = heading_to(ball.place, here)
        for turn in (0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180):
            for away in (None, 50.0, 40.0, 90.0):
                if turn == 0 and away is None:
                    spot = self.memory.view_spot(ball, here)[:2]
                else:
                    fx, fy = forward(back + turn)
                    away_cm = VIEW_CM if away is None else away
                    spot = (ball.x + fx * away_cm, ball.y + fy * away_cm)
                place = stand(spot)
                if place is None:
                    continue
                body = body_at(place[0], place[1], heading_to(place, ball.place), self.app.dims)
                if any(overlap(body, solid) for solid in solids) or not self.memory.sees(place, ball.place):
                    continue
                if not self._approach_clear(place, ball.place, solids):
                    continue
                return place
        return None

    APPROACH_SPARE_CM = 6.0           # the car's side keeps this far from a listed obstacle on its straight drive to a ball

    def _approach_clear(self, place, ball, solids):
        """Is the straight drive from `place` to the ball clear of the listed obstacles by the car's half width and a spare? A
        line that only just misses a corner would have the car's side hit it."""
        if not solids:
            return True
        keep = self.app.dims.width / 2.0 + self.APPROACH_SPARE_CM
        length = math.dist(place, ball)
        steps = max(2, int(length / 3.0))
        polygons = [np.float32(solid) for solid in solids]
        for i in range(steps + 1):
            t = i / steps
            point = (float(place[0] + (ball[0] - place[0]) * t), float(place[1] + (ball[1] - place[1]) * t))
            if any(cv2.pointPolygonTest(polygon, point, True) > -keep for polygon in polygons):
                return False
        return True

    def _to_arena_ball(self, stand, here):
        memory = self.memory
        while True:
            ball = self._arena_ball(here)
            if ball is None:
                break
            place = self._view_place(ball, here, stand)
            if place is not None and self.travel.start_return(place[0], place[1], heading_to(place, ball.place)):
                self._target, self._to_spot = ball, True              # it arrives facing the ball
                self._log_progress()
                self._log(f"  memory : driving to a remembered ball at x {ball.x:.0f}, y {ball.y:.0f} cm")
                return True
            memory.drop(ball)
            self._log(f"  memory : no way to the remembered ball at x {ball.x:.0f}, y {ball.y:.0f} cm: forgotten")
        return False

    def _to_arena_point(self, here):
        while self._arena_current is not None or self._arena_queue:
            if self._arena_current is None:
                self._arena_current = self._arena_queue.pop(0)
                if self._arena_looked(self._arena_current[0]):
                    self._mark_point("seen")
                    self._log(f"  arena  : the search point at x {self._arena_current[0][0]:.0f}, y "
                              f"{self._arena_current[0][1]:.0f} cm is skipped: the floor round it has been seen")
                    self._arena_done.append(self._arena_current[0])
                    self._arena_current = None
                    continue
                self._arena_done.append(self._arena_current[0])
            place = self._arena_current[0]
            way = self._arena().way(here, place) if math.dist(here, place) > 3.0 else None
            if way:                                           # arrive facing the way it drove: no turn on the spot
                heading = heading_to(way[-2] if len(way) > 1 else here, way[-1])
            else:
                heading = self.car.position()[2]
            if self.travel.start_return(place[0], place[1], heading):
                self._target, self._to_spot = None, True
                self._log_progress()
                self._log(f"  arena  : driving to the search point at x {place[0]:.0f}, y {place[1]:.0f} cm "
                          f"({len(self._arena_queue)} after it)")
                return True
            self._log(f"  arena  : no way to the search point at x {place[0]:.0f}, y {place[1]:.0f} cm")
            self._try_later()
            self._mark_point("missed")
            self._arena_current = None
        if not self._came_back and (self.temporary or self._arena_later):
            return self._come_back_to_temporary(here)
        return False

    SAME_TEMPORARY_CM = 25.0         # readings this near each other are of one thing

    def _try_later(self):
        """The search point being driven to cannot be got to now: if something temporary may be why, keep it for later."""
        if self._arena_current is not None and self.temporary and not self._came_back \
                and self._arena_current not in self._arena_later:
            self._arena_later.append(self._arena_current)

    def _come_back_to_temporary(self, here):
        """The route is done. What stood in the way may have gone: the stretches left out are used again, and the places that
        could not be got to (or the one nearest each thing noted) are tried once more."""
        self._came_back = True
        site = self._arena()
        again = list(self._arena_later)
        if not again:
            points = [(p, True) for p in site.search_points()[0]]
            for hit in self.temporary:
                nearest = min(points, key=lambda entry: math.dist(entry[0], hit))
                if nearest not in again:
                    again.append(nearest)
        site.clear_struck()
        self.temporary, self._arena_later, self._probes = [], [], 0
        for place, _ in again:                                 # to be looked at again, whatever was seen from there before
            self.memory.unmark_disc(place[0], place[1], self.search["skip_seen_cm"])
        self._arena_queue = again
        self._log(f"  arena  : the route is done: coming back to {len(again)} place{'' if len(again) == 1 else 's'} where "
                  "something temporary stood")
        return self._to_arena_point(here)

    MAX_PROBES = 12                  # in one run, so that something in the way can never keep the car going to and fro
    PROBE_BACK_CM = 15.0             # backed off this far, a ball that was too close for the camera comes into view
    SAME_SOLID_CM = 8.0              # a reading this close to a listed obstacle (or the goal box) is that obstacle

    def _back_off_to_look(self):
        """A drive in an arena was stopped by something near. When it is nothing listed it may be a ball, too close under the
        camera to be seen: back off and look. True when backing."""
        reading = self.world.reading()
        if reading is None or reading.cm is None:
            return False
        x, y, heading = self.car.position()
        fx, fy = forward(heading)
        reach = self.app.dims.ultrasonic + reading.cm
        hit = (x + fx * reach, y + fy * reach)
        site, margin = self._arena(), self.SAME_SOLID_CM
        near = [(hit[0] + dx, hit[1] + dy) for dx, dy in ((0, 0), (margin, 0), (-margin, 0), (0, margin), (0, -margin))]
        solid = [np.float32(polygon) for polygon in site.obstacles_map()]
        if any(cv2.pointPolygonTest(polygon, (float(px_), float(py_)), False) >= 0 for polygon in solid for px_, py_ in near):
            return False
        fence = self._fence()
        back = -self.PROBE_BACK_CM if fence is None else fence.allowed_drive((x, y, heading), -self.PROBE_BACK_CM)
        if abs(back) < 5.0 or not self.travel.start_drive(back, 50, 3):
            return False
        marks = getattr(self.app.tracker, "obstacles", None)
        if marks:
            marks.pop()                                       # no red line yet: it is not known to be an obstacle
        self._probe, self._to_spot = hit, True
        self._log("  arena  : something near that is not listed: backing off to see whether it is a ball")
        return True

    def _tick_to_spot(self, now):
        if self.car.connected() and self.travel.motion_active():
            return
        if self._ball_first:
            return self._leave_for_ball(now)
        if self._side is not None:                            # round at the other side: face the ball and pick it
            ball, self._side, self._to_spot = self._side, None, False
            if self.car.connected() and not self.travel.motion_ok():
                self._log(f"  arena  : the other side was not reached ({self.travel.failure()})")
                self.world.skipped.append(ball)
                if not self._next_target():
                    self._no_more_balls()
            elif not self._new_approach(now, 2):
                self._final = "Stopped: could not go on, is the car connected?"
            return
        if self._confirming:                                  # turned back: look, and pick it if it is there
            self._end_confirm_turn()
            if not self._new_approach(now, 2):
                self._final = "Stopped: could not go on, is the car connected?"
            return
        if self._probe is not None and not self._probe_looking:      # backed off: look
            self._to_spot, self._probe_looking = False, True
            if not self._new_approach(now, 0):
                self._final = "Stopped: could not go on, is the car connected?"
            return
        self._to_spot = False
        current = self._arena_current if self._arena() is not None and self._target is None else None
        if current is not None and math.dist(self.car.position()[:2], current[0]) <= self.AT_POINT_CM:
            self._mark_point("searched")
        if self.car.connected() and not self.travel.motion_ok():        # look round from where it stopped
            self._log(f"  search : the spot was not reached ({self.travel.failure()})")
            if self._arena() is not None:
                if (self._probe is None and self._probes < self.MAX_PROBES and "obstacle" in self.travel.failure()
                        and self._back_off_to_look()):
                    return
                if self._replan_arena():
                    return
        turns = 3 if self._target is not None else None
        if self._arena() is not None:                          # in an arena it looks ahead only: no turning on the spot
            turns = 2 if self._target is not None else 0      # (a remembered ball not quite where noted: a small look round)
        if not self._new_approach(now, turns):
            self._final = "Stopped: could not go on, is the car connected?"

    GOAL_REPLANS = 6                 # ways planned afresh to the goal for one ball, before it waits
    _goal_replans = 0

    def _replan_to_goal(self, now):
        """Carrying a ball, something not listed stopped the car: leave that stretch of the graph out and take another way. True
        when a new way is being driven."""
        arena, reading = self._arena(), self.world.reading()
        if (arena is None or not self._to_goal or self._first_place is None or not self.travel.blocked
                or self._goal_replans >= self.GOAL_REPLANS or reading is None or reading.cm is None):
            return False
        x, y, heading = self.car.position()
        fx, fy = forward(heading)
        reach = self.app.dims.ultrasonic + reading.cm
        self._goal_replans += 1
        arena.strike((x + fx * reach, y + fy * reach))
        self.app.tracker.obstacles.clear()                       # the graph knows now: a red line would stop every new way
        return self._look_sides(reading.cm, self._detour_to_goal)

    def _detour_to_goal(self, now):
        """Looked at (from backed off): take another way to the goal, else try another side of it."""
        arena = self._arena()
        x, y = self.car.position()[:2]
        if arena.way((x, y), self._first_place[:2]) is None:
            return self._release_from_another_side(now)
        self._log_progress()
        self._log("  return : something unexpected on the way: planning another way to the goal")
        if self._aim is not None:                     # still to the drop point, not let go at the goal node
            options = self._aim_options(self._aim)
        else:
            options = dict(goal=True, near_cm=0.0, back_off_cm=self.GOAL_BACK_OFF_CM, stage_cm=self.GOAL_STAGE_CM,
                           way_out=self._way_out_now)
        self._start_delivery(now, self._first_place, options)
        if not self.delivery.active:
            self._log(self.delivery.status)
            self._release_from_another_side(now)

    def _release_from_another_side(self, now):
        """The way to the release place is shut: try the next place round the goal area, the ball still in the jaws."""
        area, fence = self._area(), self._fence()
        while self._other_sides and area is not None:
            goal = area[0]
            turn = math.radians(self._other_sides.pop(0))
            first = math.atan2(self._first_place[1] - goal.y, self._first_place[0] - goal.x)
            at = (goal.x + math.cos(first + turn), goal.y + math.sin(first + turn), 0.0)
            place = fence.release_pose(at)
            if place is None:
                continue
            self._log("  return : no way to that side of the goal area, trying another")
            self._log_progress()
            options = dict(goal=True, near_cm=0.0, back_off_cm=self.GOAL_BACK_OFF_CM, stage_cm=self.GOAL_STAGE_CM,
                           way_out=self._way_out_now)
            self._start_delivery(now, place, options)
            if self.delivery.active:
                return
            self._log(self.delivery.status)        # no way there at all: it never set off, so nothing else will follow this up
        if self._arena() is not None and self._goal_waits < self.GOAL_WAITS and self.car.connected():
            self._goal_waits += 1
            self._goal_wait = now + self.GOAL_WAIT_S
            self._log(f"  return : every way to the goal area is shut, trying again in {self.GOAL_WAIT_S:.0f} s "
                      f"({self._goal_waits} of {self.GOAL_WAITS})")
            return
        self._final = "Stopped: no way to the goal area, the ball is still held"
        self._log(self._final)

    def _tick_goal_wait(self, now):
        if now < self._goal_wait:
            return
        self._goal_wait, self._goal_replans = None, 0
        if self._arena() is not None:
            self.app.tracker.obstacles.clear()
            self._arena().clear_struck()                   # it may have gone: the sensor still stops the car if not
        self._deliver(now)

    LOST_AFTER_S = 1.5               # the gripper empty for this long on the way: the ball has dropped
    LOST_BACK_CM = 35.0              # it is looked for from this far short of where it was last held, so the camera sees it
    MAX_LOST_LOOKS = 2               # times in a run that a dropped ball is gone back for
    _held_at, _empty_since, _lost_looks = None, None, 0

    def _watch_gripper(self, now):
        """On the way to the release: note where the ball was last held, and stop when it has gone."""
        if self.delivery.releasing():
            return
        holds = self.world.gripper_holds(now - 0.5)
        if holds:
            self._held_at, self._empty_since = self.car.position(), None
        elif holds is False:
            if self._empty_since is None:
                self._empty_since = now
            elif now - self._empty_since >= self.LOST_AFTER_S:
                self.delivery.abort("the gripper is empty: the ball was lost on the way back")

    def _search_lost(self):
        """The ball dropped on the way: drive back to short of where it was last held and look there. True when on the way."""
        if self._held_at is None or self._lost_looks >= self.MAX_LOST_LOOKS or not self.car.connected():
            return False
        x, y, heading = self._held_at
        fx, fy = forward(heading)
        place, fence = (x - fx * self.LOST_BACK_CM, y - fy * self.LOST_BACK_CM), self._fence()
        if fence is not None:
            place = fence.clamp(place)
        self._log_progress()
        if place is None or not self.travel.start_return(place[0], place[1], heading):
            self._log("  return : the ball dropped, but there is no way back to where it was last held")
            return False
        self._lost_looks, self._held_at = self._lost_looks + 1, None
        self._target, self._to_spot, self._side = (x + fx * self.app.dims.claw, y + fy * self.app.dims.claw), True, None
        self._log(f"  return : the ball dropped: going back to look near x {x:.0f}, y {y:.0f} cm")
        return True

    def _after_delivery(self, now):
        if not self.delivery.ok:
            if "gripper is empty" in self.delivery.status:
                self._search_lost()
                return
            if self._replan_to_goal(now):
                return
            if self._to_goal and self.travel.blocked and self._first_place is not None:
                self._log_progress()
                self._release_from_another_side(now)
            return
        self.delivered += 1
        self._goal_waits = self._goal_replans = 0
        if self._to_goal:                                     # a ball let go outside the goal area's margin is not a new ball
            x, y, heading = self.delivery.home
            fx, fy = forward(heading)
            self.world.released.append((x + fx * self.app.dims.claw, y + fy * self.app.dims.claw))
        self._blocks, self._tried, self._visited, self._in_the_way = 0, [], set(), 0
        self._spot_start = None
        self._log_progress()
        if self._limit is None or self.delivered < self._limit:
            if self.memory is not None:
                if self._next_target():
                    return
                if getattr(self.app, "work_area", None) is not None:
                    return self._no_more_balls()                  # nothing remembered and all of the area searched
            if not self._new_approach(now):
                self._final = f"Stopped: could not go on after {self.delivered} delivered"
            return
        if self._keep:                                    # several were asked for: say how many, not only the last one's end
            self._final = self._delivered_text()
            self._log(self._final)
        self._come_back(self._final or self.delivery.status)

    def _delivered_text(self):
        return f"Done: {self.delivered} ball{'' if self.delivered == 1 else 's'} delivered"

    # ---- back to where Collect was pressed, when the run is done ---------
    def _come_back(self, result):
        """The run is over (as `result` says). If asked to, drive back to where it began, facing the same way."""
        if not self._come_home:
            return
        self._log_progress()
        self._result = result
        if self.travel.start_return(*self._start_place):
            self._returning = True
            self._log("  return : coming back to the start")
        else:
            self._final = f"{result}, but could not drive back to the start"
            self._log(self._final)

    def _tick_returning(self):
        if self.car.connected() and self.travel.motion_active():
            return
        self._returning = False
        if self.car.connected() and self.travel.motion_ok():
            self._final = f"{self._result}, back at the start"
        else:
            self._final = f"{self._result}, but could not get back to the start ({self.travel.failure()})"
        self._log(self._final)

    def _go_round(self, now):
        """The goal area is between the car and the ball: try once more from the ball's other side, else leave the ball."""
        ball, area = self._blocked_ball, self._area()
        self._blocked = False
        if ball is None and self._arena() is not None and self.memory is not None:
            self._blocks += 1                                 # in an arena there is a route to go on with: no turning to and fro
            if self._blocks <= 1:
                self._new_approach(now, 0)
            else:
                self._blocks, self._target, self._arena_current = 0, None, None
                if not self._next_target():
                    self._no_more_balls()
            return
        if ball is None:                                  # refused with no ball in sight (backing up near an edge): look on
            self._blocks += 1
            if getattr(self.app, "work_area", None) is None:
                return
            if self._blocks <= self.MAX_BLOCKS:
                self._new_approach(now)
            elif self.memory is not None and self._moved_on < self.MAX_MOVED_ON:
                self._blocks, self._moved_on = 0, self._moved_on + 1      # hemmed in here: the rest of the area is still to be searched
                self._log("  search : cannot move on from here by turning: going to the next place")
                if not self._search_on(now):
                    self._no_more_balls()
            return
        self._blocks += 1
        if self._blocks > self.MAX_BLOCKS:
            self._final = "Stopped: cannot get to the balls beside the goal area"
            return self._log(self._final)
        goal = None if area is None else area[0]
        away = 0.0 if goal is None else math.hypot(ball[0] - goal.x, ball[1] - goal.y)
        again = any(math.dist(ball, other) < self.world.SKIP_CM for other in self._tried)
        if goal is not None and not again and self._blocks <= self.MAX_ROUNDS and away > 1e-6:
            self._tried.append(ball)
            reach = 1.0 + self.ROUND_CM / away
            place = (goal.x + (ball[0] - goal.x) * reach, goal.y + (ball[1] - goal.y) * reach)
            if self.travel.start_return(place[0], place[1], heading_to(place, ball)):
                self._detour = True
                return self._log(f"  round  : driving to the other side of the ball at x {ball[0]:.0f}, y {ball[1]:.0f} cm")
        self.world.skipped.append(ball)
        if self.memory is not None:
            self.memory.forget_near(ball, 30.0)                   # not a ball to go back to
        self._log(f"  round  : the ball at x {ball[0]:.0f}, y {ball[1]:.0f} cm is left where it is: it cannot be reached")
        self._new_approach(now)

    def _tick_detour(self, now):
        if self.car.connected() and self.travel.motion_active():
            return
        self._detour = False
        if not self._new_approach(now):
            self._final = "Stopped: could not go on, is the car connected?"

    def _current_status(self):
        if self._goal_wait is not None:
            return "The way to the goal area is shut: waiting to try again"
        if self._confirming:
            return "Turning back to check something seen"
        if self._side is not None:
            return "Driving round to take the ball from another side"
        if self._returning:
            return "Coming back to the start"
        if self._to_spot:
            if self.approach is None:
                return "Driving back inside the work area first"
            if self.memory is not None:
                if self._target is not None:
                    return "Driving to a remembered ball"
                if self._arena() is not None and self._arena_current is not None:
                    return f"Driving to a search point ({len(self._arena_queue)} after it)"
                return "Driving to a place not searched yet"
            start = self._spot_start or 0
            return f"Driving to search spot {len(self._visited) - start} of {self._spots - start}"
        if self._final:
            return self._final
        if self._widen is not None:
            return "Looking how wide the thing in the way is"
        if self._detour:
            return "Driving round to the other side of the ball"
        return (self.approach if self.delivery is None else self.delivery).status

    def tick(self, now, show=True):
        """show=False: the caller writes the log box out itself (show_log), once for many ticks."""
        self._show_choices()
        self._feed()
        if self.calibration is not None:
            self._tick_calibration(now)
        self._remember(now)
        if self.approach is None and not self._to_spot:
            return
        was_active = self.active
        self.travel.tick(now)
        for line in self.travel.log:
            self._log(line)
        self.travel.log.clear()
        if self._glimpse is not None:
            self._turn_back_to_glimpse()
        elif self._widen is not None:
            self._tick_widening(now)
        elif self._goal_wait is not None:
            self._tick_goal_wait(now)
        elif self._detour:
            self._tick_detour(now)
        elif self._returning:
            self._tick_returning()
        elif self._to_spot:
            self._tick_to_spot(now)
        elif self.approach.active:
            self.approach.tick(now)
            if not self.approach.active:
                self._after_approach(now)
        elif self.delivery is not None and self.delivery.active:
            self._watch_gripper(now)
            if self.delivery.active:
                self.delivery.tick(now)
            if not self.delivery.active:
                self._after_delivery(now)
        if was_active or self.active:
            self._status(self._current_status())
        if was_active and not self.active:
            self._log_distance()
        self._log_progress()
        if show:
            self.show_log()

    def show_log(self):
        """The last lines of the run in the log box, when they are not the ones already there."""
        if self.approach is None:
            return
        lines = (self.approach.log + (self.delivery.log if self.delivery is not None else []))[-12:]
        if lines == self._log_shown:
            return
        self._log_shown = lines
        self.log_box.delete(0, "end")
        for line in lines:
            for part in textwrap.wrap(line, 100, subsequent_indent=" " * 13):    # the box does not wrap by itself
                self.log_box.insert("end", part)
        self.log_box.see("end")

    def _loop(self):
        if self.win is None:
            return
        try:
            self.tick(time.monotonic())
        except Exception:                     # a stopped loop leaves the car driving with nothing watching it: stop the run instead
            log_error("Collect")
            try:
                self._abort("an error in the program (see data/errors.log)")
            except Exception:
                log_error("stopping Collect after an error")
        if self.win is not None:
            self.win.after(50, self._loop)

    def close(self):
        if self.win is None:
            return
        if self._abort("window closed") is not None:
            self._log_progress()
        self.app.collect_window = None
        win, self.win = self.win, None
        try:
            win.destroy()
        except tk.TclError:
            pass

    # ---- the buttons: ask, then call the methods above -----------------
    def _record_dialog(self):
        try:
            cm = float(self.distance_var.get().replace(",", "."))
        except ValueError:
            self._status("Type the ball's distance in cm first.")
            return
        self.record_sample(cm)

    def _collect_dialog(self):
        if getattr(self.app, "sim", None) is not None:           # nothing real moves
            return self.collect()
        back = ""
        if self.bring_var.get():
            to_goal = self.release_to_var.get() == "goal"
            back = f" It then drives {'to the goal area' if to_goal else 'back here'} and releases the ball."
            if to_goal:
                many = self._balls_asked_for()
                if many is None:
                    back += " It goes on until it finds no more balls."
                elif many > 1:
                    back += f" It goes on until {many} balls are delivered or it finds no more."
                if self.home_var.get():
                    back += " Then it comes back here."
        if messagebox.askokcancel("Collect", f"The car will drive by itself and the arm will move.{back} Is the area clear?",
                                  parent=self.win):
            self.collect()


# ---------------------------------------------------------------- dashboard
class RangeSlider(tk.Canvas):
    """A slider with two handles: drag either end to set the lowest and highest value (whole numbers)."""

    def __init__(self, parent, lo_limit, hi_limit, lo, hi, command):
        super().__init__(parent, height=18, bg=CARD, highlightthickness=0, bd=0, takefocus=0, cursor="hand2")
        self.lo_limit, self.hi_limit, self.lo, self.hi, self.command = lo_limit, hi_limit, lo, hi, command
        self.grab = None
        self.bind("<Configure>", lambda e: self._draw())
        self.bind("<ButtonPress-1>", self._press)
        self.bind("<B1-Motion>", self._drag)
        self.bind("<ButtonRelease-1>", lambda e: setattr(self, "grab", None))

    def _x(self, value):
        w = max(self.winfo_width(), 40) - 16
        return 8 + w * (value - self.lo_limit) / (self.hi_limit - self.lo_limit)

    def _value(self, x):
        w = max(self.winfo_width(), 40) - 16
        return int(round(self.lo_limit + (x - 8) / w * (self.hi_limit - self.lo_limit)))

    def _draw(self):
        self.delete("all")
        mid = 9
        self.create_rectangle(8, mid - 3, self.winfo_width() - 8, mid + 3, fill=CARD_HI, outline="")
        self.create_rectangle(self._x(self.lo), mid - 3, self._x(self.hi), mid + 3, fill="#1f4f99", outline="")
        for v in (self.lo, self.hi):
            self.create_rectangle(self._x(v) - 5, 1, self._x(v) + 5, 17, fill=ACCENT, outline="")

    def _press(self, event):
        v = self._value(event.x)
        # grab the nearer handle (the one on the side of the click if both are equally near)
        self.grab = "lo" if abs(v - self.lo) < abs(v - self.hi) or (abs(v - self.lo) == abs(v - self.hi) and v < self.lo) else "hi"
        self._drag(event)

    def _drag(self, event):
        if self.grab is None:
            return
        v = min(max(self._value(event.x), self.lo_limit), self.hi_limit)
        old = (self.lo, self.hi)
        if self.grab == "lo":
            self.lo = min(v, self.hi - SERVO_RANGE_GAP)
        else:
            self.hi = max(v, self.lo + SERVO_RANGE_GAP)
        if (self.lo, self.hi) != old:
            self._draw()
            self.command(self.lo, self.hi)


class Dashboard:
    def __init__(self, root, clock=None):
        """clock: the simulation's SimClock, when its time is to run at a chosen speed."""
        self.root = root
        self.clock = clock
        # --sim: a pretend car and camera stand where Bluetooth and the Wi-Fi camera would (see helpers/sim_world.py)
        self.dims = load_dims(DIMS_FILE)
        self.sim = SimWorld(self.dims) if "--sim" in sys.argv else None
        self.sim_process = None        # the simulation started with "Run simulation", while it runs
        self.goal_file = calibration_file("goal_area.json")      # "Save as default" keeps the goal here; calibration/goal_area.json is the shipped one
        place = load_goal(self.goal_file, constants_file("goal_area.json"))
        self.goal = None if place is None else Goal(*place)      # goal_area.Goal: the circle to release balls into, placed on the path map
        self.arena_site = ArenaSite(data_file("arena"))          # a measured arena: its picture, graph, start and goal
        self.arena_site.use_dims(self.dims)
        self.arena_on = self.arena_site.shown                    # the arena is the way of working once one is loaded
        if self.sim is not None:
            self.sim.goal = self.goal
        # work_area.WorkArea: the rectangle the car never leaves, placed from where the car starts; None = no limit
        self.work_area_file = data_file("work_area.json")
        self.area_settings = (load_area_settings(self.work_area_file)                  # (on, length, width)
                              or (self.sim is not None, LENGTH_CM, WIDTH_CM))
        self.work_area = WorkArea(length=self.area_settings[1], width=self.area_settings[2]) if self.area_settings[0] else None
        if self.sim is not None:
            self.sim.area = self.work_area
        root.title("LitterVision Dashboard" + ("" if self.sim is None else " (simulation)"))
        if self.sim is not None and not Path(SPOT_FILE).exists():
            save_spot(SPOT_FILE, GrabSpot(0.5, 17.0))      # where the pretend claw reaches after the pick move's drive
        # Fit the screen (leave room for the title bar and taskbar).
        w = min(1320, root.winfo_screenwidth() - 40)
        h = min(900, root.winfo_screenheight() - 85)
        root.geometry(f"{w}x{h}+20+10" if self.sim is None else
                      self.sim_window(root.winfo_screenwidth(), root.winfo_screenheight()))
        root.minsize(min(1120, w), min(740, h))
        root.configure(bg=BG)

        # BLE state
        self.loop = None
        self.client = None
        self.characteristic = None
        self.write_response = False
        self.connected = threading.Event()
        self.stop_event = threading.Event()
        self.closing = False
        self.interrupted = False       # set by Ctrl+C in the terminal; _pump then closes the dashboard cleanly
        self.active_key = None
        self.heading_deg = 0.0

        # UI-thread plumbing: worker threads post callables here, _pump() runs them.
        self.ui_queue = queue.Queue()

        self.car_text = tk.StringVar(value="Searching...")
        self.cam_text = tk.StringVar(value="Starting...")
        self.dist_var = tk.StringVar(value="--")
        self.dist_note = tk.StringVar(value="waiting for sensor")
        self.dist_from = tk.StringVar(value="")       # which sensor the big number comes from
        self.us_var = tk.StringVar(value="")          # the ultrasonic's own reading, small in the Distance card's title row
        self.tof_var = tk.StringVar(value=TOF_WAITING)          # the whole text of the gripper line in the Distance card's title row
        self.tof_mm = None             # latest gripper sensor reading in mm, None = nothing in range or no sensor
        self.wheel_cm = None           # latest (left, right) distance counted by the wheel encoders, in cm
        self.rail_watch = None         # the servo supplies since the move log last looked (see watch_rails)
        self.drive_fail_reason = ""    # why the last drive by encoder distance did not finish
        self.tof_stamp = None          # time.monotonic() of the newest reading, None = none since connecting
        self.heading_var = tk.StringVar(value="--")
        self.spin_var = tk.StringVar(value="Turning speed: --")
        self.tilt_var = tk.StringVar(value="Tilt: --")
        self.accel_var = tk.StringVar(value="Accel: --")
        self.floor_file = calibration_file("floor_level.json")                # "Set as flat" is remembered here
        self.floor = Floor(load_zero(self.floor_file))
        self.wheel_speed = 0.0         # cm/s by the wheel encoders, for "is the car standing still?"
        self.mpu_watch = SensorWatch()                  # notices a motion sensor that stopped giving new readings
        self.mpu_state = None                           # None = live, "frozen" or "silent"
        self.sensor_log = data_file("sensor_log.txt")   # every time that happens is written here
        self.mpu_log = MpuLog(data_file("mpu_log.csv"))  # every reading of the motion sensor, and the commands sent
        self._enc_ignore_until = 0.0   # after "Reset to 0": drop encoder readings older than this
        self.rail_text = tk.StringVar(value="Servo supply: waiting for data")
        self.rail_alert = tk.StringVar(value="")
        self.guard_on_var = tk.BooleanVar(value=True)      # servo overload guard on by default
        self.sag_peak = [0.0, 0.0]                         # largest sag seen since "Reset max" (arm, gripper), mV
        self.gyro_assist_var = tk.BooleanVar(value=True)    # straight-drive assist: gyro heading on by default
        self.enc_assist_var = tk.BooleanVar(value=False)    # ... and encoder matching off (tick it to try it)
        self.enc_dist_var = tk.StringVar(value="--")
        self.enc_speed_var = tk.StringVar(value="waiting for encoders")
        self.enc_wheels_var = tk.StringVar(value="L -- · R --")
        self.idle_wheels = IdleWheels()                  # counts while nothing drives the car are noise ...
        self.count_idle_var = tk.BooleanVar(value=False)  # ... unless this bypass is ticked (never saved)
        self.rotate_var = tk.StringVar(value=CAMERA_ROTATE)
        self.record_rate_var = tk.StringVar(value=DEFAULT_RATE)
        self.run_status_var = tk.StringVar(value="")       # progress of turns / planned path / return
        self.photo = None
        self.last_frame_id = -1
        self.test_photo = None             # a picture the model was tested on (RGB, boxes drawn); shown instead of the live camera
        self.detect_var = tk.BooleanVar(value=False)      # "Detect paper balls": off until you tick it
        self.detect_status_var = tk.StringVar(value="")
        self.detect_conf_var = tk.StringVar(value="50%")
        self.lines_var = tk.BooleanVar(value=False)       # "Distance lines": the reversing-camera guide lines, off until ticked
        self.marker_var = tk.BooleanVar(value=True)       # "Detect ArUco": outline the marker in the picture
        self.distance_model = self.grab_spot = None       # the camera distance calibration and the taught grab spot (if saved)
        startup_problems = []
        for what, load, path, error in (("distance_model", load_model, CALIB_FILE, CalibrationError),
                                        ("grab_spot", load_spot, SPOT_FILE, GrabSpotError)):
            try:
                setattr(self, what, load(path))
            except error as e:
                startup_problems.append(str(e))
        self.detect_status_var.set("; ".join(startup_problems))
        self.collect_window = None                        # the Collect window, when open (its grab direction is drawn on the picture)
        self.saved = 0

        # Path map: dead reckoning from the gyro heading + wheel-encoder distance
        self.speed_file = calibration_file("car_speed.json")           # the car's speed at 100%, from the Test drive
        self.tracker = PathTracker(load_speed(self.speed_file, CM_PER_S_AT_100))
        self.path_settings_file = calibration_file("path_settings.json")
        self.path_settings = load_settings(self.path_settings_file)
        self.odometer = Odometer()     # the distance along the way from the two wheel counters
        self.wheels_file = calibration_file("wheels.json")       # real cm per counted cm, from the full calibration
        self.wheel_scale, self.wheel_raw = load_wheels(self.wheels_file), None
        self.hand_stop = ""            # why driving forward by hand was just slowed, stopped or refused
        self.hand_slowed = False       # hand driving is limited to HAND_SLOW_PCT because of an obstacle
        self.guard_bypassed = False    # the drive pad's button: hand driving ignores the front sensor (never saved)
        self.runner = PathRunner(self.tracker, self._runner_send, lambda: self._runner_distance(time.monotonic()), RunnerCar(self),
                                 self._drive_settings, self._runner_finished,
                                 self.pose)
        self.runner.close_quarters = self.arena_active       # in an arena no room is asked for stepping round: the graph is the way
        self.runner_ok = True          # how the last drive/turn run ended (the Moves player reads this)
        # the car's own encoder drive (command M<cm> <speed>): it reports a state number with every encoder reading
        self.encoder_seq = 0           # encoder readings received so far
        self.drive_state = 0           # 0 idle, 1 driving, 2 stopping, 3 failed (stalled or too slow)
        self.drive_failed = False
        self.drive_wait_seq = None     # encoder_seq when the drive command was sent; None = no drive is being waited for
        self.drive_seen = False        # the car has reported driving since that command
        self.drive_start_by = 0.0      # ... which it has to do before this time
        self.drive_deadline = 0.0
        self._applying_servo = False   # True while send_servo_command moves the sliders itself (their callbacks must not send)
        self.path_window = None
        self.pulse_window = None
        self.moves_window = None
        self.dist_cm = None            # latest distance reading, None = nothing in range
        self.dist_stamp = None         # time.monotonic() of the newest reading (a "no echo" counts), None = none since connecting
        self.gz = 0.0                  # latest turning speed (deg/s)
        self._yaw_resync = True        # the car's yaw was zeroed / it rebooted: don't treat the jump as a turn
        self._runner_sending = False
        self._last_tick = time.monotonic()
        self._pressed_button = False

        if self.sim is None:
            self._build_ui()
        else:      # the real dashboard's cards are built for the code that keeps them up to date, and never shown
            self._build_ui(tk.Frame(root, bg=BG))

        if self.sim is None:
            self.camera = CameraWorker(CAMERA_HOST, CAMERA_PORT)
            self.detector = DetectorWorker(self.camera)       # the trained paper-ball model; loaded only when first used
        else:
            self.camera = SimCamera(self.sim)
            self.detector = SimDetector(self.sim, self.camera)
        self.camera.start()
        self.detector.start()
        if self.sim is not None:
            self._start_simulation()
        elif "--no-ble" in sys.argv:  # test switch: camera only, to see if Bluetooth slows the WiFi
            self.car_text.set("BLE disabled (--no-ble)")
        else:
            self.ble_thread = threading.Thread(target=self._ble_thread, daemon=True)
            self.ble_thread.start()

        root.bind_all("<KeyPress>", self._on_key_press)
        root.bind_all("<KeyRelease>", self._on_key_release)
        root.protocol("WM_DELETE_WINDOW", self._close)
        self.apply_arena()
        self._pump()

    # ---- simulation ---------------------------------------------------
    SIM_SENSOR_S = 0.1          # the pretend car reports its sensors this often (the motion sensor on every tick)
    SIM_LATENCY_S = 0.1         # a drive command takes this long to reach the pretend car, as over Bluetooth

    def _start_simulation(self):
        for index, scale in enumerate(self.servo_scales):
            self.sim.command(f"H{index} {int(scale.get())}")        # the pretend arm stands where the sliders are
        self._sim_at, self._sim_sensors_at = time.monotonic(), 0.0
        self._sim_later = []                                  # [(when, command)] on their way to the pretend car
        self.connected.set()
        self.car_text.set("Simulated car")
        self.detect_var.set(True)
        self._detect_toggled()
        self._send_speed()
        self._send_turn_speed()
        self._build_sim_screen()

    SIM_VIEW_PX = 270            # the camera picture's height in the simulation's window
    SIM_SIDE_PX = 450            # the width of its camera-and-Collect column ...
    SIM_SENSORS_PX = 180         # ... and of the sensor column beside it; the map takes the rest

    @staticmethod
    def sim_window(screen_w, screen_h):
        """The simulation window's size and place: wide enough for the sensor column where the screen allows."""
        w, h = min(1510, screen_w - 16), min(900, screen_h - 85)
        return f"{w}x{h}+{max(0, min(20, (screen_w - w) // 2))}+10"

    def _build_sim_screen(self):
        """The simulation's one window: the map on the left; the camera, the balls and goal area, and Collect in the middle; the
        live sensor readings on the right."""
        root = self.root
        root.columnconfigure(0, weight=1)
        root.rowconfigure(0, weight=1)
        left, right = tk.Frame(root, bg=BG), tk.Frame(root, bg=BG, width=self.SIM_SIDE_PX)
        right.pack_propagate(False)                         # the map takes whatever width is left
        left.grid(row=0, column=0, sticky="nsew")
        right.grid(row=0, column=1, sticky="nsew")
        self.sensor_panel = SensorPanel(root, self.SIM_SENSORS_PX)
        self.sensor_panel.grid(row=0, column=2, sticky="nsew", padx=(0, 8))
        view = tk.Frame(right, bg="#000000", height=self.SIM_VIEW_PX)
        view.pack(fill="x", padx=12, pady=(12, 8))
        view.pack_propagate(False)                         # the picture takes this room, it does not ask for its own
        self.video = tk.Label(view, bg="#000000", fg=MUTED, font=(FONT, 12))
        self.video.pack(fill="both", expand=True)
        self.video.bind("<Configure>", lambda e: setattr(self, "last_frame_id", -1))
        self.last_frame_id = -1
        controls, below = tk.Frame(right, bg=BG), tk.Frame(right, bg=BG)
        controls.pack(fill="x")
        below.pack(fill="both", expand=True)
        self.path_window = PathWindow(self, host=left, controls=controls)
        speeds = tk.Frame(controls, bg=BG)
        speeds.pack(fill="x", padx=12, pady=(0, 5))
        tk.Label(speeds, text="Speed:", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(0, 5))
        self.sim_speed_var = tk.IntVar(master=root, value=1)
        self.speed_buttons = []
        for times in self.SIM_SPEEDS:
            button = tk.Radiobutton(speeds, text=f"{times}x", value=times, variable=self.sim_speed_var, command=self._choose_speed,
                                    indicatoron=False, bg=CARD_HI, fg=TEXT, selectcolor=ACCENT, activebackground=LINE,
                                    activeforeground=TEXT, relief="flat", offrelief="flat", overrelief="flat",
                                    highlightthickness=0, bd=0, padx=4, pady=1, takefocus=0, font=(FONT, 9), cursor="hand2")
            button.pack(side="left", padx=(0, 2))
            self.speed_buttons.append(button)
        self.path_window.build_perfect(speeds)
        self.collect_window = CollectWindow(self, host=below)

    SIM_SPEEDS = (1, 2, 4, 8, 16, 32, 64)    # times real time

    def _choose_speed(self):
        if self.clock is not None:
            self.clock.speed = self.sim_speed_var.get()

    def _sim_frame(self):
        """One turn of the screen's loop in the simulation: as many small time steps as the chosen speed asks for (the car, the
        sensors, the timers and Collect in each), then one redraw."""
        clock = getattr(self, "clock", None)
        for _ in (clock.steps() if clock is not None else (None,)):
            self._sim_tick(time.monotonic())
            Dashboard._run_posted(self)
            Dashboard._run_timers(self)
            if self.collect_window is not None:
                self.collect_window.tick(time.monotonic(), show=False)
        if self.collect_window is not None:
            self.collect_window.show_log()
        self._refresh_camera()
        self._refresh_badges()
        panel = getattr(self, "sensor_panel", None)
        if panel is not None:
            panel.show(self, time.monotonic())

    def _sim_tick(self, now):
        """Move the pretend car on, and take its readings the way the car's notifications are taken."""
        dt, self._sim_at = min(now - self._sim_at, 0.5), now
        while self._sim_later and self._sim_later[0][0] <= now:
            self.sim.command(self._sim_later.pop(0)[1])
        self.sim.step(max(dt, 0.0))
        self._on_mpu(None, self.sim.mpu_text().encode("ascii"))
        if now - self._sim_sensors_at < self.SIM_SENSOR_S - 1e-9:
            return
        self._sim_sensors_at = now
        self._on_encoder(None, self.sim.encoder_text().encode("ascii"))
        self._on_distance(None, self.sim.distance_text().encode("ascii"))
        self._on_tof(None, self.sim.tof_text().encode("ascii"))

    def run_simulation(self, this_arena=False):
        """Open a second dashboard in simulation mode, as its own program; only one at a time. this_arena: on a temporary copy of the
        arena shown here, instead of the simulation's own."""
        if self.sim_process is not None and self.sim_process.poll() is None:
            return self._say("The simulation is already open")
        try:
            env = dict(os.environ)
            env.pop("LITTERVISION_ARENA", None)
            if this_arena:
                env["LITTERVISION_ARENA"] = str(data_file("arena"))
            self.sim_process = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), "--sim"], env=env)
        except OSError as e:
            return self._say(f"Cannot start the simulation: {e}")
        self._say("Opening the simulation ...")

    def _say(self, text):
        """A message in the line under the camera picture."""
        self.hand_stop = text
        self.run_status_var.set(text)

    # ---- the goal area ------------------------------------------------
    def set_goal(self, goal):
        """Place the goal area on the path map (None takes it away)."""
        self.goal = goal
        if self.sim is not None:
            self.sim.goal = goal
        if self.path_window is not None:
            self.path_window.refresh(force=True)

    # ---- a measured arena ---------------------------------------------
    ARENA_STOP_CM = 6.0              # the graph runs close by the obstacles: only something nearer than this stops a drive
    ARENA_STOP_ARM_OUT_CM = 12.0     # ... but in any other arm pose (carrying) the claw reaches 7 cm past the sensor, and a ball more

    def _drive_settings(self):
        if not self.arena_active():
            return self.path_settings
        stop = self.ARENA_STOP_CM
        return self.path_settings.changed(stop_other_cm=self.ARENA_STOP_ARM_OUT_CM, stop_default_cm=stop, stop_closed_cm=stop)

    def arena_active(self):
        return self.arena_on and self.arena_site.ready

    def apply_arena(self):
        """The car stands at the arena's start: put the arena round it (work area, goal, and on the pretend floor the obstacles and
        the goal box). Also while the goal is still to be set, so that it can be clicked on the arena."""
        if not (self.arena_on and self.arena_site.shown):
            return
        site = self.arena_site
        site.use_dims(self.dims)
        self.tracker.recording = True
        self.tracker.reset()
        if self.collect_window is not None and not self.collect_window.active:
            self.collect_window._run_cm = None
            self.collect_window._start_total_cm = 0.0
            self.collect_window.temporary = []
            self.collect_window.point_states = {}
        if self.sim is not None:
            self.sim.x = self.sim.y = self.sim.h = self.sim._yaw_zero = 0.0
            self.sim.touched = self.sim.left_area = False
            self._yaw_resync = True
        self.work_area = site.work_area()
        if self.sim is not None:
            self.sim.area = self.work_area
        self.set_goal(None if site.goal is None else Goal(*site.circle_map(), site.circle_radius() if site.drop is not None else ARENA_GOAL_RADIUS))
        if self.sim is not None:
            self.sim.obstacles = [list(polygon) for polygon in site.obstacles_map()]
            self.sim.box = None
            if site.goal is not None and getattr(site, "drop", None) is None:     # (the box stands where balls go)
                self.sim.stand_box(*site.goal_map(), site.box_heading())
            layout = data_file("arena") / "wall_markers.json"
            self.sim.markers = {} if not layout.exists() else {
                number: site.to_map(place)
                for number, place in wall_markers.load_layout(layout, site.arena.width, site.arena.length)[0].items()}
        if self.path_window is not None:
            self.path_window.refresh(force=True)

    def set_arena_mode(self, on):
        """Arena or open floor. False when it cannot be changed now."""
        if self.collect_window is not None and self.collect_window.active:
            self.runner.status = "The map cannot be changed while Collect is running"
            return False
        was, self.arena_on = self.arena_on and self.arena_site.shown, bool(on)
        if self.arena_on and self.arena_site.shown:
            self.apply_arena()
        elif was:
            if self.sim is not None:
                self.sim.obstacles, self.sim.temp_obstacles, self.sim.box = [], [], None
                self.sim.balls.clear()
            if self.path_window is not None and self.path_window.click_mode == "temp_obstacle":
                self.path_window.click_mode = "ball"
                self.path_window._show_mode()
            self.work_area = None
            self.set_work_area(*self.area_settings)
            place = load_goal(self.goal_file, constants_file("goal_area.json"))
            self.set_goal(None if place is None else Goal(*place))
        return True

    def set_dims(self, dims):
        """Take new dimensions of the car (from the simulation's map) and keep them."""
        old, self.dims = self.dims, dims
        self.arena_site.use_dims(dims)
        try:
            save_dims(DIMS_FILE, dims)
        except OSError:
            pass
        if self.sim is None:
            return
        self.sim.dims = dims
        if (old.claw, old.ultrasonic) == (dims.claw, dims.ultrasonic):
            return
        # the pretend pick must still reach: the ball ends up under the claw after the pick move's own drive
        try:
            drive = forward_cm(load_move(MOVES_DIR / f"{PICK_MOVE}.json"))
        except MoveFileError:
            drive = 10.0
        x_ratio = 0.5 if self.grab_spot is None else self.grab_spot.x_ratio
        spot = GrabSpot(x_ratio, dims.claw + drive - dims.ultrasonic)
        try:
            save_spot(SPOT_FILE, spot)
        except (GrabSpotError, OSError) as e:
            if self.collect_window is not None:
                self.collect_window._status(f"No grab spot for these dimensions: {e}")
            return
        self.grab_spot = spot
        if self.collect_window is not None:
            self.collect_window.spot_var.set(self.collect_window._spot_text())

    def balls_seen(self, now):
        """Path-map places of the balls in the newest camera picture, as far as the picture tells."""
        detector = getattr(self, "detector", None)
        result = None if detector is None or not getattr(detector, "enabled", False) else detector.latest_frame()
        if result is None or now - result.stamp > 1.0:
            return []
        t, model, places = self.tracker, self.distance_model, []
        for d in result.detections:
            if d.y2 < BallTracker.HELD_ABOVE_FRAC * result.height:         # the ball in the gripper
                continue
            distance = None if model is None else model.distance_cm(d.y2)
            places.append(ball_position((t.x, t.y, t.heading), (d.x1 + d.x2) / 2.0 / result.width, d.y2 / result.height, self.dims,
                                        distance))
        return places

    def set_work_area(self, on, length, width):
        """Switch the work area on or off, or change its size, and keep the choice. Switched on, it is placed from where the car
        stands and the way it faces; a change of size leaves it where it is."""
        length, width = float(length), float(width)
        self.area_settings = (bool(on), length, width)
        old = getattr(self, "work_area", None)
        if not on:
            self.work_area = None
        elif old is not None:
            self.work_area = replace(old, length=length, width=width)
        else:
            t = self.tracker
            self.work_area = WorkArea(t.x, t.y, t.heading, length, width)
        if getattr(self, "sim", None) is not None:
            self.sim.area = self.work_area
        try:
            save_area_settings(self.work_area_file, *self.area_settings)
        except OSError:
            pass
        if getattr(self, "path_window", None) is not None:
            self.path_window.refresh(force=True)

    def fence(self):
        return fence_of(self)

    def _runner_distance(self, now):
        """The distance ahead as the path runner is told it: while a ball is brought back, an echo from the balls already in the
        goal area is no obstacle."""
        cm = self.front(now).cm
        goal = getattr(self, "goal", None)
        if goal is not None and self.runner.active and self.runner.label == "Bring back":
            t = self.tracker
            cm = reading_outside_goal((t.x, t.y, t.heading), cm, goal, self.dims)
        return cm

    def _around_goal(self, start, places):
        """These places to drive through one after another from `start`, each moved to where the car may stand, with the points
        added that lead round the goal area; None when there is no way round it inside the work area."""
        fence = fence_of(self)
        if getattr(self, "arena_on", False) and self.arena_site.ready:       # in an arena the way goes along its graph
            out, here = [], start
            for place in places:
                place = tuple(place) if fence is None else fence.clamp(tuple(place))
                by = None if place is None else self.arena_site.way(here, place)
                if by is None:
                    return None
                out += by
                here = place
            return out
        if fence is None:
            return [tuple(p) for p in places]
        out, here = [], start
        for place in places:
            place = fence.clamp(tuple(place))
            by = None if place is None else fence.way(here, place)
            if by is None:
                return None
            out += by + [place]
            here = place
        return out

    # ---- UI building -------------------------------------------------
    def _card(self, parent, title):
        outer = tk.Frame(parent, bg=CARD, highlightbackground=LINE, highlightthickness=1)
        tk.Label(outer, text=title.upper(), bg=CARD, fg=MUTED, font=(FONT, 9, "bold")).pack(anchor="w", padx=14, pady=(10, 0))
        body = tk.Frame(outer, bg=CARD)
        body.pack(fill="both", expand=True, padx=14, pady=(4, 12))
        return outer, body

    def _badge(self, parent, label, var):
        f = tk.Frame(parent, bg=CARD, highlightbackground=LINE, highlightthickness=1)
        dot = tk.Canvas(f, width=12, height=12, bg=CARD, highlightthickness=0)
        dot.pack(side="left", padx=(10, 4), pady=8)
        oval = dot.create_oval(2, 2, 10, 10, fill=MUTED, outline="")
        title = tk.Label(f, text=label, bg=CARD, fg=MUTED, font=(FONT, 9, "bold"))
        title.pack(side="left")
        shown = tk.StringVar(master=f, value=var.get())             # the message as it fits (see _fit_badges)
        text = tk.Label(f, textvariable=shown, bg=CARD, fg=TEXT, font=(FONT, 10))
        text.pack(side="left", padx=(6, 12))
        f.dot, f.oval, f.title, f.text, f.full, f.shown = dot, oval, title, text, var, shown
        f.hover = HoverText(f, (f, dot, title, text))
        return f

    def _build_ui(self, parent=None):
        root = self.root if parent is None else parent
        root.columnconfigure(0, weight=3, uniform="main")     # uniform: the split stays 3:2 whatever the texts inside ask for
        root.columnconfigure(1, weight=2, minsize=430, uniform="main")
        root.rowconfigure(1, weight=1)

        # header
        header = tk.Frame(root, bg=BG)
        header.grid(row=0, column=0, columnspan=2, sticky="ew", padx=16, pady=(8, 4))
        self._build_header(header)

        # camera column
        left = tk.Frame(root, bg=BG)
        left.grid(row=1, column=0, sticky="nsew", padx=(16, 8))
        left.rowconfigure(0, weight=1)
        left.columnconfigure(0, weight=1)
        self._build_camera_card(left)
        self._build_right_column(root)

    def _build_header(self, header):
        """The top bar: the title and the window buttons on the left, the two connection messages on the right. The messages change
        length all the time while something is not connected, so nothing that is clicked sits beside them."""
        tk.Label(header, text="LitterVision", bg=BG, fg=TEXT, font=(FONT, 20, "bold")).pack(side="left")
        tk.Label(header, text="  car dashboard", bg=BG, fg=MUTED, font=(FONT, 12)).pack(side="left", pady=(7, 0))
        if getattr(self, "sim", None) is None:
            buttons =(("Drive", self.show_drive), ("Collect", self.open_collect_window), ("Moves", self.open_moves_window),
                       ("Pulse chart", self.open_pulse_window), ("Path map", self.open_path_window),
                       ("Run simulation", self.run_simulation))
        else:       # no Moves window (it would change the real car's moves) and no pulse chart (it reads the car's USB cable)
            buttons = (("Collect", self.open_collect_window), ("Path map", self.open_path_window))
        self.tab_buttons = {}
        for i, (label, command) in enumerate(buttons):
            button = self.tab_buttons[label] = self._button(header, label, command)
            button.pack(side="left", padx=(16 if i == 0 else 8, 0))
        if getattr(self, "sim", None) is None:           # whichever tab is open
            self._button(header, "STOP", self.stop_everything, danger=True).pack(side="left", padx=(16, 0))
        self.car_badge = self._badge(header, "CAR (BLE)", self.car_text)
        self.car_badge.pack(side="right")
        self.cam_badge = self._badge(header, "CAMERA (WiFi)", self.cam_text)
        self.cam_badge.pack(side="right", padx=(0, 8))
        self.header, self._badge_fit = header, None
        self._badge_font = tkfont.Font(font=self.cam_badge.text.cget("font"))
        header.bind("<Configure>", lambda e: self._fit_badges())
        for badge in (self.cam_badge, self.car_badge):
            badge.full.trace_add("write", lambda *_: self._fit_badges())

    def _fit_badges(self):
        """Shorten the connection messages to the room the title and the buttons leave: a long one must never push them out."""
        width = self.header.winfo_width()
        badges = (self.cam_badge, self.car_badge)
        texts = tuple(badge.full.get() for badge in badges)
        if width <= 1 or self._badge_fit == (width, texts):         # not on screen yet, or nothing changed
            return
        self._badge_fit = (width, texts)
        others = [w for w in self.header.winfo_children() if w not in badges]
        gaps = 8 * (len(others) + 1) + 8                             # the space between the things in the bar, and a little air
        chrome = sum(b.dot.winfo_reqwidth() + 14 + b.title.winfo_reqwidth() + 18 + 2 + 6 for b in badges)
        room = width - sum(w.winfo_reqwidth() for w in others) - gaps - chrome
        widths = share_width(room, *(self._badge_font.measure(text) for text in texts))
        for badge, text, max_px in zip(badges, texts, widths):
            badge.shown.set(elide(text, self._badge_font.measure, max_px))

    def _fit_level(self, width):
        """Show the floor level only if the Motion card, `width` pixels inside, has room for it beside the dial and the text."""
        body, info, buttons, widest = self._motion_parts
        text = max(widest, buttons.winfo_reqwidth())
        room = width - self.dial.winfo_reqwidth() - 14 - text - 4
        if room >= self.level.winfo_reqwidth():
            if not self.level.winfo_manager():
                self.level.pack(side="right", anchor="n", before=info)
        elif self.level.winfo_manager():
            self.level.pack_forget()

    def _build_right_column(self, root):
        # right column
        right = tk.Frame(root, bg=BG)
        right.grid(row=1, column=1, sticky="nsew", padx=(8, 16))
        right.columnconfigure(0, weight=1)
        self.drive_tab, self.collect_tab = right, tk.Frame(root, bg=BG)
        self.path_tab, self.moves_tab, self.pulse_tab = (tk.Frame(root, bg=BG) for _ in range(3))

        # top row: distance and wheel encoders side by side (the right column has no height to spare)
        top = tk.Frame(right, bg=BG)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(0, weight=3, uniform="top")
        top.columnconfigure(1, weight=2, uniform="top")
        top.rowconfigure(0, weight=1)

        # distance
        dist_card, d = self._card(top, "Distance")
        dist_card.grid(row=0, column=0, sticky="nsew", padx=(0, 5))
        row = tk.Frame(d, bg=CARD)
        row.pack(fill="x")
        self.dist_label = tk.Label(row, textvariable=self.dist_var, bg=CARD, fg=TEXT, font=(FONT, 30, "bold"))
        self.dist_label.pack(side="left")
        tk.Label(row, text=" cm", bg=CARD, fg=MUTED, font=(FONT, 14)).pack(side="left", pady=(14, 0))
        side = tk.Frame(row, bg=CARD)                # beside the big number, so the card gets no taller
        side.pack(side="right")
        tk.Label(side, textvariable=self.dist_note, bg=CARD, fg=MUTED, font=(FONT, 9, "bold")).pack(anchor="e")
        self.dist_detail = tk.Label(side, textvariable=self.dist_from, bg=CARD, fg=MUTED, font=(FONT, 8), justify="right")
        self.dist_detail.pack(anchor="e")
        self.dist_bar = tk.Canvas(d, height=10, bg=CARD_HI, highlightthickness=0)
        self.dist_bar.pack(fill="x", pady=(6, 0))

        # gripper sensor (VL53L0X): one line of text on the right of the card's title row, so it costs no height (a block of its own
        # made the whole window 91 px taller and cut off the Drive card)
        # It shortens itself to the room left of the title (see _fit_tof): the full text covered the title in a narrow window.
        self.tof_shown = tk.StringVar(value=TOF_WAITING)
        self.tof_label = tk.Label(dist_card, textvariable=self.tof_shown, bg=CARD, fg=MUTED, font=(FONT, 9, "bold"))
        self.tof_label.place(relx=1.0, x=-14, y=11, anchor="ne")
        self.tof_title = dist_card.winfo_children()[0]
        self._tof_font = tkfont.Font(font=self.tof_label.cget("font"))
        # the ultrasonic's own reading, the same way, left of the gripper's (the big number may come from either sensor)
        self.us_shown = tk.StringVar(value="")
        self.us_label = tk.Label(dist_card, textvariable=self.us_shown, bg=CARD, fg=TEXT, font=(FONT, 9, "bold"))
        self.us_label.place(relx=1.0, x=-14, y=11, anchor="ne")        # _fit_tof moves it left of the gripper text
        self.us_var.trace_add("write", lambda *_: self._fit_tof())
        self.tof_var.trace_add("write", lambda *_: self._fit_tof())
        dist_card.bind("<Configure>", lambda e: self._fit_tof())
        self._fit_tof()

        # motion
        imu_card, m = self._card(right, "Motion (MPU-6050)")
        imu_card.grid(row=1, column=0, sticky="ew", pady=(10, 0))
        self.dial = tk.Canvas(m, width=104, height=104, bg=CARD, highlightthickness=0)
        self.dial.pack(side="left", padx=(0, 14))
        info = tk.Frame(m, bg=CARD)
        info.pack(side="left", fill="x", expand=True)
        self.heading_label = tk.Label(info, textvariable=self.heading_var, bg=CARD, fg=TEXT, font=(FONT, 15, "bold"))
        self.heading_label.pack(anchor="w")
        for var, size in ((self.spin_var, 10), (self.tilt_var, 10), (self.accel_var, 9)):
            line = tk.Label(info, textvariable=var, bg=CARD, fg=MUTED, font=(FONT, size))
            line.pack(anchor="w")
            if var is self.spin_var:
                self.spin_label = line                  # turns into the warning when the motion sensor is stuck
        btns = tk.Frame(info, bg=CARD)
        btns.pack(anchor="w", pady=(8, 0))
        self._button(btns, "Reset heading", lambda: self._send("Z")).pack(side="left")
        self._button(btns, "Calibrate (keep still)", lambda: self._send("C")).pack(side="left", padx=6)
        # the floor level sits on the right when the card is wide enough for it (it must not make the card taller or cut the text)
        self.level = LevelPanel(m, self, self.floor, self.floor_file)
        widest = tkfont.Font(font=(FONT, 10)).measure("Tilt: 12° front down · 12° right")
        self._motion_parts = (m, info, btns, widest)
        m.bind("<Configure>", lambda e: self._fit_level(e.width))
        self._draw_dial()

        # drive
        drive_card, dr = self._card(right, "Drive  (arrows / WASD)")
        drive_card.grid(row=2, column=0, sticky="ew", pady=(10, 0))
        for c in range(3):
            dr.columnconfigure(c, weight=1, uniform="pad")     # equal, so a button whose text changes moves nothing
        # corner buttons: turn in place by an exact angle with the gyro (to test how accurate it is)
        for label, delta, r, c in (("↶ 90°", 90, 0, 0), ("↷ -90°", -90, 0, 2), ("↶ 180°", 180, 2, 0)):
            self._button(dr, label, lambda dlt=delta: self.turn_by(dlt)).grid(row=r, column=c, padx=3, pady=3, sticky="nsew")
        pad = [("▲", "U", 0, 1), ("◀", "L", 1, 0), ("STOP", "S", 1, 1), ("▶", "R", 1, 2), ("▼", "D", 2, 1)]
        for label, cmd, r, c in pad:
            b = self._button(dr, label, None, big=True, danger=(cmd == "S"))
            b.grid(row=r, column=c, padx=3, pady=3, sticky="nsew")
            if cmd == "S":
                b.configure(command=lambda: self._send("S"))
            else:
                b.bind("<ButtonPress-1>", lambda e, k=cmd: self._drive_button(k))
                b.bind("<ButtonRelease-1>", lambda e: self._drive_button_release())
                b.bind("<Leave>", lambda e: self._drive_button_release())  # only stops if the button was held
        # the pad's free corner: switch off the obstacle guard of hand driving (it costs no height there)
        self.guard_button = self._button(dr, "", self._toggle_guard_bypass)
        self.guard_button.grid(row=2, column=2, padx=3, pady=3, sticky="nsew")
        self._show_guard_bypass()
        # one speed slider for all wheels (sent as P<percent>)
        self.speed_dragging, self.last_speed_send, self.pending_speed = False, 0.0, None
        # two speed sliders side by side: driving straight (P<percent>) and turning on the spot (Q<percent>)
        self.turn_dragging, self.last_turn_send, self.pending_turn = False, 0.0, None
        speed_row = tk.Frame(dr, bg=CARD)
        speed_row.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(10, 0))
        speed_row.columnconfigure(0, weight=1, uniform="speeds")
        speed_row.columnconfigure(1, weight=1, uniform="speeds")
        left = tk.Frame(speed_row, bg=CARD)
        left.grid(row=0, column=0, sticky="ew", padx=(0, 12))
        tk.Label(left, text="Straight speed", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.car_speed_var = tk.StringVar(value=f"{CAR_SPEED_DEFAULT}%")
        tk.Label(left, textvariable=self.car_speed_var, bg=CARD, fg=ACCENT, font=(FONT, 10, "bold"), width=5, anchor="e").pack(side="right")
        self.car_speed = self._scale(left, CAR_SPEED_MIN, 100, CAR_SPEED_DEFAULT, self._speed_changed)
        self.car_speed.pack(side="left", fill="x", expand=True, padx=8)
        self.car_speed.bind("<ButtonPress-1>", lambda e: setattr(self, "speed_dragging", True))
        self.car_speed.bind("<ButtonRelease-1>", lambda e: self._speed_released())
        right = tk.Frame(speed_row, bg=CARD)
        right.grid(row=0, column=1, sticky="ew")
        tk.Label(right, text="Turn speed", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.car_turn_var = tk.StringVar(value=f"{CAR_TURN_SPEED_DEFAULT}%")
        tk.Label(right, textvariable=self.car_turn_var, bg=CARD, fg=ACCENT, font=(FONT, 10, "bold"), width=5, anchor="e").pack(side="right")
        self.car_turn = self._scale(right, CAR_SPEED_MIN, 100, CAR_TURN_SPEED_DEFAULT, self._turn_speed_changed)
        self.car_turn.pack(side="left", fill="x", expand=True, padx=8)
        self.car_turn.bind("<ButtonPress-1>", lambda e: setattr(self, "turn_dragging", True))
        self.car_turn.bind("<ButtonRelease-1>", lambda e: self._turn_speed_released())
        # straight-drive assist: the car slows the faster side so it keeps going straight. Two independent options
        # (sent as G0..G3): gyro heading hold, and matching the left and right wheel travel from the encoders.
        assist_row = tk.Frame(dr, bg=CARD)
        assist_row.grid(row=4, column=0, columnspan=3, sticky="w", pady=(8, 0))
        for text, var in (("Straight assist: gyro heading", self.gyro_assist_var),
                          ("Straight assist: encoders", self.enc_assist_var)):
            tk.Checkbutton(
                assist_row, text=text, variable=var, command=self._send_straight, bg=CARD, fg=TEXT,
                selectcolor=CARD_HI, activebackground=CARD, activeforeground=TEXT, highlightthickness=0, bd=0,
                takefocus=0, anchor="w", font=(FONT, 9), cursor="hand2",
            ).pack(side="left", padx=(0, 18))

        # wheel encoders
        enc_card, e = self._card(top, "Wheels (encoders)")
        enc_card.grid(row=0, column=1, sticky="nsew", padx=(5, 0))
        erow = tk.Frame(e, bg=CARD)
        erow.pack(fill="x")
        tk.Label(erow, textvariable=self.enc_dist_var, bg=CARD, fg=TEXT, font=(FONT, 22, "bold")).pack(side="left")
        tk.Label(erow, text=" cm", bg=CARD, fg=MUTED, font=(FONT, 12)).pack(side="left", pady=(8, 0))
        tk.Label(erow, textvariable=self.enc_speed_var, bg=CARD, fg=MUTED, font=(FONT, 10)).pack(side="right")
        wrow = tk.Frame(e, bg=CARD)
        wrow.pack(fill="x")
        tk.Label(wrow, textvariable=self.enc_wheels_var, bg=CARD, fg=MUTED, font=(FONT, 10)).pack(side="left")
        self._button(wrow, "Reset to 0", self._reset_encoders).pack(side="right")
        tk.Checkbutton(wrow, text="Count when stopped", variable=self.count_idle_var, command=self._send_count_idle, bg=CARD, fg=MUTED, selectcolor=CARD_HI,
                       activebackground=CARD, activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0,
                       font=(FONT, 9), cursor="hand2").pack(side="right", padx=6)

        # servos (full width)
        servo_card, s = self._card(root, "Robotic arm servos")
        self.servo_card = servo_card
        servo_card.grid(row=2, column=0, columnspan=2, sticky="ew", padx=16, pady=(6, 8))
        self.servo_scales, self.speed_scales, self.servo_values = [], [], []
        self.dragging, self.last_servo_send, self.pending_servo_send = set(), {}, {}
        self.servo_commanded = set()      # servos that have been sent a command (an idle one must not be woken by a speed change)
        self.last_angles = self._load_servo_memory()
        self.memory_save_job = None
        for i, name in enumerate(SERVO_NAMES):
            s.columnconfigure(i, weight=1, uniform="servo")
            col = tk.Frame(s, bg=CARD)
            col.grid(row=0, column=i, sticky="ew", padx=(0 if i == 0 else 10, 0))
            top = tk.Frame(col, bg=CARD)
            top.pack(fill="x")
            tk.Label(top, text=f"{i} · {name}", bg=CARD, fg=TEXT, font=(FONT, 10, "bold")).pack(side="left")
            val = tk.StringVar(value=f"{SERVO_DEFAULT_ANGLES[i]}°")
            self.servo_values.append(val)
            tk.Label(top, textvariable=val, bg=CARD, fg=ACCENT, font=(FONT, 10, "bold")).pack(side="right")
            if i == 0:                                   # the gripper: shortcuts to the two ends of its slider
                for label, command in (("Open", lambda: self._gripper_to_end("from")), ("Close", lambda: self._gripper_to_end("to"))):
                    button = self._button(top, label, command)
                    button.configure(font=(FONT, 8), padx=6, pady=0)          # no taller than the title: the sliders stay in line
                    button.pack(side="left", padx=(8 if label == "Open" else 4, 0))
            scale = self._scale(col, SERVO_RANGE_DEFAULT[i][0], SERVO_RANGE_DEFAULT[i][1], SERVO_DEFAULT_ANGLES[i], lambda v, idx=i: self._slider_changed(idx, v))
            scale.pack(fill="x")
            scale.bind("<ButtonPress-1>", lambda e, idx=i: self.dragging.add(idx))
            scale.bind("<ButtonRelease-1>", lambda e, idx=i: self._servo_released(idx))
            self.servo_scales.append(scale)
            sp = tk.Frame(col, bg=CARD)
            sp.pack(fill="x")
            sp_var = tk.StringVar(value=f"{SERVO_SPEED}°/s")
            tk.Label(sp, text="speed", bg=CARD, fg=MUTED, font=(FONT, 8)).pack(side="left")
            tk.Label(sp, textvariable=sp_var, bg=CARD, fg=MUTED, font=(FONT, 8)).pack(side="right")
            speed = self._scale(sp, 1, 600, SERVO_SPEED, lambda v, idx=i, var=sp_var: self._servo_speed_changed(idx, v, var), thin=True)
            speed.pack(side="left", fill="x", expand=True, padx=6)
            self.speed_scales.append(speed)
            # adjustable range: drag either end; the angle slider above then only moves between the two ends
            rg = tk.Frame(col, bg=CARD)
            rg.pack(fill="x")
            rng_var = tk.StringVar(value="%d°–%d°" % SERVO_RANGE_DEFAULT[i])
            tk.Label(rg, text="range", bg=CARD, fg=MUTED, font=(FONT, 8)).pack(side="left")
            tk.Label(rg, textvariable=rng_var, bg=CARD, fg=MUTED, font=(FONT, 8)).pack(side="right")
            RangeSlider(rg, SERVO_MIN_ANGLES[i], SERVO_MAX_ANGLES[i], *SERVO_RANGE_DEFAULT[i],
                        lambda lo, hi, idx=i, var=rng_var: self._range_changed(idx, lo, hi, var)).pack(side="left", fill="x", expand=True, padx=6)
        self.limit_zones = self._make_elbow_zones(self.servo_scales[1])
        self.servo_scales[1].bind("<Configure>", lambda e: self._draw_elbow_zones(), add="+")
        presets = tk.Frame(s, bg=CARD)
        presets.grid(row=1, column=0, columnspan=len(SERVO_NAMES), sticky="w", pady=(6, 0))
        self._button(presets, "All default", self._set_default_servos).pack(side="left")
        self._button(presets, "All closed", self._set_closed_servos).pack(side="left", padx=(8, 0))
        self._button(presets, "All open", self._set_open_servos).pack(side="left", padx=(8, 0))
        self._build_warmup(presets)
        self.idle_note = tk.Label(presets, text="Servos stay idle after power-up until you first move a slider or press All default.",
                                  bg=CARD, fg=MUTED, font=(FONT, 9))
        self.idle_note.pack(side="left", padx=14)
        # a limit message from the car (empty = nothing to report): shown in red in place of the grey note while it lasts,
        # so it never makes the card (and the window) taller
        self.limit_alert = tk.StringVar(value="")
        self.limit_alert_label = tk.Label(presets, textvariable=self.limit_alert, bg=CARD, fg=BAD, font=(FONT, 10, "bold"))
        # servo supply voltages: a strained or stalled servo makes its supply sag; the car slows or stops the servos on it
        rail_row = tk.Frame(s, bg=CARD)
        rail_row.grid(row=2, column=0, columnspan=len(SERVO_NAMES), sticky="ew", pady=(4, 0))
        tk.Label(rail_row, textvariable=self.rail_text, bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.rail_alert_label = tk.Label(rail_row, textvariable=self.rail_alert, bg=CARD, fg=WARN, font=(FONT, 10, "bold"))
        self.rail_alert_label.pack(side="right")
        # overload guard controls: switch, and the sag (in mV) at which the car slows down / stops the servos
        guard_row = tk.Frame(s, bg=CARD)
        guard_row.grid(row=3, column=0, columnspan=len(SERVO_NAMES), sticky="ew", pady=(4, 0))
        tk.Checkbutton(
            guard_row, text="Overload guard", variable=self.guard_on_var, command=self._send_guard, bg=CARD, fg=TEXT,
            selectcolor=CARD_HI, activebackground=CARD, activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0,
            anchor="w", font=(FONT, 9), cursor="hand2",
        ).pack(side="left")
        self.sag_slow_var = tk.StringVar(value="250 mV")
        self.sag_stop_var = tk.StringVar(value="400 mV")
        self.guard_levels_var = tk.StringVar(value="")   # the voltage levels the two thresholds mean right now
        tk.Label(guard_row, text="slow down at", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(18, 4))
        self.sag_slow = self._scale(guard_row, 50, 800, 250, lambda v: self.sag_slow_var.set(f"{int(float(v))} mV"), thin=True)
        self.sag_slow.configure(length=140)
        self.sag_slow.pack(side="left")
        tk.Label(guard_row, textvariable=self.sag_slow_var, bg=CARD, fg=ACCENT, font=(FONT, 9, "bold"), width=7).pack(side="left")
        tk.Label(guard_row, text="stop at", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(12, 4))
        self.sag_stop = self._scale(guard_row, 100, 1500, 400, lambda v: self.sag_stop_var.set(f"{int(float(v))} mV"), thin=True)
        self.sag_stop.configure(length=140)
        self.sag_stop.pack(side="left")
        tk.Label(guard_row, textvariable=self.sag_stop_var, bg=CARD, fg=ACCENT, font=(FONT, 9, "bold"), width=7).pack(side="left")
        for sc in (self.sag_slow, self.sag_stop):
            sc.bind("<ButtonRelease-1>", lambda e: self._send_guard())
        self._button(guard_row, "Reset max", self._reset_sag_peak).pack(side="right")
        # the elbow-limit bypass sits here, not beside the supply alert above (their texts ran into each other)
        self.elbow_bypass_var = tk.BooleanVar(value=False)       # always starts off; the car's bypass is off after any restart
        tk.Checkbutton(
            guard_row, text="Bypass elbow limit (arm can break)", variable=self.elbow_bypass_var, command=self._elbow_bypass_toggled,
            bg=CARD, fg=BAD, selectcolor=CARD_HI, activebackground=CARD, activeforeground=BAD, highlightthickness=0, bd=0,
            takefocus=0, anchor="e", font=(FONT, 9), cursor="hand2",
        ).pack(side="right", padx=(0, 14))
        tk.Label(guard_row, textvariable=self.guard_levels_var, bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(16, 0))

        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TCombobox", fieldbackground=CARD_HI, background=CARD_HI, foreground=TEXT, arrowcolor=TEXT)
        # a read-only box keeps its own pale colours unless the style says otherwise: its text could not be read
        style.map("TCombobox", fieldbackground=[("readonly", CARD_HI)], foreground=[("readonly", TEXT)],
                  selectbackground=[("readonly", CARD_HI)], selectforeground=[("readonly", TEXT)])

    def _button(self, parent, text, command, big=False, danger=False):
        bg = BAD if danger else CARD_HI
        b = tk.Button(
            parent, text=text, command=command, bg=bg, fg=TEXT, activebackground=ACCENT, activeforeground="#ffffff",
            relief="flat", bd=0, highlightthickness=0, takefocus=0, cursor="hand2",
            font=(FONT, 13 if big else 9, "bold" if big else "normal"), padx=10, pady=5 if big else 4,
        )
        return b

    def _scale(self, parent, lo, hi, init, command, thin=False):
        sc = tk.Scale(
            parent, from_=lo, to=hi, orient="horizontal", resolution=1, showvalue=False, command=command,
            bg=ACCENT, fg=TEXT, troughcolor=CARD_HI, activebackground="#58a6ff", highlightthickness=0, bd=0,
            sliderrelief="flat", sliderlength=16, width=8 if thin else 14, takefocus=0,
        )
        sc.set(init)
        return sc

    # ---- thread-safe UI updates ---------------------------------------
    def _post(self, fn):
        self.ui_queue.put(fn)

    def _pump(self):
        if self.interrupted:                  # Ctrl+C in the terminal: close like the window's X button does
            self._close()
            return
        try:
            if getattr(self, "sim", None) is not None:
                self._sim_frame()
            else:
                Dashboard._run_posted(self)
                self._refresh_camera()
                self._refresh_badges()
                Dashboard._run_timers(self)
                Dashboard._wall_fix_tick(self, time.monotonic())
        except Exception:                     # one bad round must not stop every round after it: written down, and on we go
            log_error("the dashboard's loop")
        if not self.closing:
            clock = getattr(self, "clock", None)      # the simulation, behind its chosen speed, hardly waits between frames
            self.root.after(5 if clock is not None and clock.behind else 30, self._pump)

    def _run_posted(self):
        """Run what the worker threads (or the pretend car) posted for the screen's thread."""
        try:
            while True:
                self.ui_queue.get_nowait()()
        except queue.Empty:
            pass

    def _run_timers(self):
        self._path_tick()
        self._tof_tick(time.monotonic())
        self._warmup_tick(time.monotonic())
        self._mpu_tick(time.monotonic())
        self._record_tick()

    def _set_dot(self, badge, color):
        badge.dot.itemconfigure(badge.oval, fill=color)

    def _refresh_badges(self):
        cam = self.camera
        if getattr(self, "sim", None) is not None:
            self.cam_text.set(cam.message)
            self._set_dot(self.cam_badge, GOOD)
        elif cam.connected and cam.message == "Live":
            self.cam_text.set(f"Live · {cam.fps:.0f} FPS")
            self._set_dot(self.cam_badge, GOOD)
        else:
            self.cam_text.set(cam.message)
            self._set_dot(self.cam_badge, WARN if cam.connected else BAD)
        color = GOOD if self.connected.is_set() else (WARN if "Searching" in self.car_text.get() or "Connecting" in self.car_text.get() else BAD)
        self._set_dot(self.car_badge, color)

    def _build_camera_card(self, parent):
        """The camera picture and its controls. Returns the card's body frame.

        The control rows are packed first, at the bottom: a window that is too short then cuts the picture, never the controls.
        The rows are narrow, and the status text takes whatever room is left (width=1 and stretching), so a longer message can
        never widen the card and squeeze the cards on its right."""
        cam_card, cam_body = self._card(parent, "Camera")
        cam_card.grid(row=0, column=0, sticky="nsew")
        self.video = tk.Label(cam_body, bg="#000000", fg=MUTED, font=(FONT, 12), text="No camera signal")
        self.video.bind("<Configure>", lambda e: setattr(self, "last_frame_id", -1))
        det_row2 = tk.Frame(cam_body, bg=CARD)
        det_row2.pack(side="bottom", fill="x", pady=(2, 0))
        det_row1 = tk.Frame(cam_body, bg=CARD)
        det_row1.pack(side="bottom", fill="x", pady=(6, 0))
        bar = tk.Frame(cam_body, bg=CARD)
        bar.pack(side="bottom", fill="x", pady=(8, 0))
        self.video.pack(side="top", fill="both", expand=True)

        self._button(bar, "Save frame", self._save_frame).pack(side="left")
        tk.Label(bar, text="Rotate", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(16, 4))
        combo = ttk.Combobox(bar, textvariable=self.rotate_var, values=list(ROTATIONS), width=6, state="readonly")
        combo.pack(side="left")
        combo.bind("<<ComboboxSelected>>", lambda e: setattr(self.camera, "rotate", ROTATIONS[self.rotate_var.get()]))
        self.cam_info = tk.Label(bar, text="", bg=CARD, fg=MUTED, font=(FONT, 9))
        self.cam_info.pack(side="right")
        tk.Label(bar, textvariable=self.run_status_var, bg=CARD, fg=WARN, font=(FONT, 10, "bold")).pack(side="left", padx=(16, 0))

        # the trained paper-ball model: boxes on the live picture, and a test on a photo from disk
        tk.Checkbutton(
            det_row1, text="Detect paper balls", variable=self.detect_var, command=self._detect_toggled, bg=CARD, fg=TEXT,
            selectcolor=CARD_HI, activebackground=CARD, activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0,
            anchor="w", font=(FONT, 9), cursor="hand2",
        ).pack(side="left")
        tk.Checkbutton(
            det_row1, text="Distance lines", variable=self.lines_var, bg=CARD, fg=TEXT,
            selectcolor=CARD_HI, activebackground=CARD, activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0,
            anchor="w", font=(FONT, 9), cursor="hand2",
        ).pack(side="left", padx=(8, 0))
        tk.Checkbutton(
            det_row1, text="Detect ArUco", variable=self.marker_var, command=self._redraw_camera, bg=CARD, fg=TEXT,
            selectcolor=CARD_HI, activebackground=CARD, activeforeground=TEXT, highlightthickness=0, bd=0, takefocus=0,
            anchor="w", font=(FONT, 9), cursor="hand2",
        ).pack(side="left", padx=(8, 0))
        tk.Label(det_row1, text="confidence", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(8, 4))
        conf_scale = self._scale(det_row1, 25, 90, 50, self._detect_conf_changed, thin=True)
        conf_scale.configure(length=84)
        conf_scale.pack(side="left")
        tk.Label(det_row1, textvariable=self.detect_conf_var, bg=CARD, fg=ACCENT, font=(FONT, 9, "bold"), width=4).pack(side="left")
        self._button(det_row2, "Test on a photo...", self._test_photo_dialog).pack(side="left")
        self._button(det_row2, "Back to live", self.back_to_live).pack(side="left", padx=(6, 0))
        self.record_button = self._button(det_row2, RECORD_TEXT, self.toggle_recording)
        self.record_button.configure(width=13)
        self.record_button.pack(side="left", padx=(6, 0))
        rate = ttk.Combobox(det_row2, textvariable=self.record_rate_var, values=list(RATES), width=10, state="readonly")
        rate.pack(side="left", padx=(4, 0))
        tk.Label(det_row2, textvariable=self.detect_status_var, bg=CARD, fg=GOOD, font=(FONT, 9, "bold"), width=1,
                 anchor="w").pack(side="left", fill="x", expand=True, padx=(12, 0))
        return cam_body

    def _refresh_camera(self):
        showing_photo = self.test_photo is not None
        if showing_photo:
            fid, rgb = -2, self.test_photo     # a still picture: drawn once, and again only when the window is resized
        else:
            fid, rgb = self.camera.snapshot()
        if rgb is None:
            if not self.camera.connected:
                self.video.configure(image="", text="No camera signal")
                self.photo = None
            return
        if fid == self.last_frame_id:
            return
        self.last_frame_id = fid
        if not showing_photo and self.detect_var.get():
            self._show_detector_error()
            result = self.detector.latest()
            if result is not None:
                if result[0] >= fid - 5:       # the model's answer for a frame from the last moments: draw it on this one
                    rgb = draw_detections(rgb, result[1])
                self.detect_status_var.set(summarize(result[1], result[2]))
        if not showing_photo:
            # looked for before anything is drawn: a distance line across the marker hides it from the detector
            found = find_marker(rgb, 0.0) if self.marker_var.get() else None
            if self.lines_var.get() and self.distance_model is not None:
                rgb = draw_guides(rgb, self.distance_model)
            if self.collect_window is not None and self.grab_spot is not None:
                rgb = draw_spot_marker(rgb, self.grab_spot.x_ratio)
            if found is not None:
                rgb = draw_marker(rgb, found)
        w, h = self.video.winfo_width(), self.video.winfo_height()
        if w < 20 or h < 20:
            return
        ih, iw = rgb.shape[:2]
        scale = min(w / iw, h / ih)
        size = (max(1, int(iw * scale)), max(1, int(ih * scale)))
        img = Image.fromarray(rgb).resize(size, Image.BILINEAR)
        self.photo = ImageTk.PhotoImage(img)
        self.video.configure(image=self.photo, text="")
        if showing_photo:
            return
        with self.camera.lock:
            kb = len(self.camera.last_jpeg or b"") / 1000
        # Link speed = frame size x FPS: big (detailed / close-up) frames mean few FPS on the same link.
        self.cam_info.configure(text=f"{iw}×{ih}  ·  {kb:.0f} KB/frame  ·  link {self.camera.link_kbps:.0f} KB/s")

    # ---- position from the markers round the arena ----------------------
    _wall_fix = None            # (Fixer, {id: arena place}) while the box is ticked

    def _wall_fix_say(self, text):
        window = getattr(self, "path_window", None)
        if getattr(window, "wall_fix_text", None) is not None:
            window.wall_fix_text.set(text)

    def _wall_fix_toggled(self):
        """The 'Correct position from wall markers' checkbox."""
        self._wall_fix = None
        window = getattr(self, "path_window", None)
        if window is None or not window.wall_fix_var.get():
            return self._wall_fix_say("")
        site = self.arena_site
        if not (self.arena_on and site.shown):
            window.wall_fix_var.set(False)
            return self._wall_fix_say("load an arena first")
        markers, note = wall_markers.load_layout(data_file("arena") / "wall_markers.json", site.arena.width, site.arena.length)
        if not markers:
            window.wall_fix_var.set(False)
            return self._wall_fix_say(note)
        self._wall_fix = (wall_markers.Fixer(), markers)
        self.runner.look = self._wall_fix_look
        self._wall_fix_say(note or "on: corrects while the car stands still")

    def _wall_fix_paused(self):
        """The last stretch to a place where a ball is released: no correction, it only upsets the exact stop (a 25 cm jump was seen)."""
        runner = self.runner
        return runner.active and runner.label == "Bring back" and not runner.loose and len(runner.steps) - runner.idx <= 4

    def _wall_fix_look(self, now, key):
        """The path runner asks before it leaves for the next point."""
        if self._wall_fix is None or self._wall_fix_paused() or not (self.arena_on and self.arena_site.shown and self.camera.connected):
            return False
        return self._wall_fix[0].hold(now, key)

    def _wall_fix_tick(self, now):
        if getattr(self, "_wall_fix", None) is None or not (self.arena_on and self.arena_site.shown):
            return
        fixer, layout = self._wall_fix
        t = self.tracker
        frame_id, rgb = self.camera.snapshot()
        still = rgb is not None and self.camera.connected and t.cmd == "S" and abs(t.gz) < 3.0 and not self._wall_fix_paused()

        def measure():
            places = {number: self.arena_site.to_map(place) for number, place in layout.items()}
            return wall_markers.car_place(wall_markers.see(rgb), rgb.shape[1], t.heading_now(now), places, self.dims.fov,
                                          wall_markers.CAMERA_AHEAD_CM)
        place, message = fixer.update(now, still, (t.x, t.y), frame_id, measure)
        if message and self.runner.active:         # the log line's pos is where the car was thought to be before this
            moved = "" if place is None else f" -> ({place[0]:.1f},{place[1]:.1f})"
            self.runner._log(now, f"MARKERS {message}{moved}")
        if place is not None:
            t.x, t.y = place
        if message:
            self._wall_fix_say(message)

    def _redraw_camera(self):
        """The same frame is drawn again, so that a ticked box shows at once even if no new picture comes."""
        self.last_frame_id = None

    # ---- the trained paper-ball model ----------------------------------
    def _detect_toggled(self):
        """The 'Detect paper balls' checkbox."""
        self.detector.enabled = bool(self.detect_var.get())
        if self.detector.enabled:
            self.detector.error = ""
            self.detect_status_var.set("starting the model ...")
        else:
            self.detect_status_var.set("")

    def _detect_conf_changed(self, value):
        pct = int(float(value))
        self.detector.conf = pct / 100.0
        self.detect_conf_var.set(f"{pct}%")

    def _show_detector_error(self):
        """If the model could not be loaded the worker switches itself off: untick the box and say why, once."""
        if self.detector.error:
            self.detect_var.set(False)
            self.detect_status_var.set(self.detector.error)
            self.detector.error = ""

    def show_test_photo(self, path):
        """Run the model on a picture from disk and show it, with the boxes, in the camera area (the camera does not have to
        be working). Returns whether it worked."""
        try:
            data = np.fromfile(str(path), np.uint8)           # (reads any path, also one with special characters)
        except OSError:
            data = np.empty(0, np.uint8)
        bgr = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        if bgr is None:
            self.detect_status_var.set(f"Cannot read {Path(path).name} as a picture")
            return False
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        try:
            found, ms = self.detector.detect_now(rgb)
        except Exception as e:
            self.detect_status_var.set(f"Cannot run the model: {e}")
            return False
        self.test_photo = draw_detections(rgb, found)
        self.last_frame_id = -1                               # redraw the camera area now
        self.detect_status_var.set(f"photo: {summarize(found, ms)}")
        return True

    def back_to_live(self):
        self.test_photo = None
        self.last_frame_id = -1
        self.detect_status_var.set("")

    def _test_photo_dialog(self):
        path = filedialog.askopenfilename(
            parent=self.root, title="Test the paper-ball model on a photo",
            filetypes=[("Pictures", "*.jpg *.jpeg *.png *.bmp *.webp"), ("All files", "*.*")])
        if path:
            self.show_test_photo(path)

    # ---- recording frames for training pictures ---------------------------
    def toggle_recording(self):
        if self.camera.recorder is None:
            self.start_recording()
        else:
            self.stop_recording()

    def start_recording(self):
        recorder = FrameRecorder(RECORD_DIR, RATES.get(self.record_rate_var.get(), RATES[DEFAULT_RATE]), self.rotate_var.get())
        recorder.start()
        self.camera.recorder = recorder
        self.record_button.configure(text=f"{STOP_RECORD_TEXT} (0)")

    def stop_recording(self):
        recorder, self.camera.recorder = self.camera.recorder, None
        if recorder is not None:
            recorder.stop()
        self.record_button.configure(text=RECORD_TEXT)

    def _record_tick(self):
        """Keeps the button's frame count up to date, and stops (saying why) if the disk refused a frame."""
        recorder = self.camera.recorder
        if recorder is None:
            return
        if recorder.error:
            self.detect_status_var.set(recorder.error)
            self.stop_recording()
            return
        self.record_button.configure(text=f"{STOP_RECORD_TEXT} ({recorder.frames})")

    def _save_frame(self):
        with self.camera.lock:
            jpeg = self.camera.last_jpeg
        if jpeg is None:
            return
        CAPTURE_DIR.mkdir(exist_ok=True)
        path = CAPTURE_DIR / f"frame_{time.strftime('%Y%m%d_%H%M%S')}_{self.saved:03d}.jpg"
        path.write_bytes(jpeg)  # the camera's exact JPEG, unrotated: ideal for YOLO training images
        self.saved += 1
        self.cam_info.configure(text=f"saved {path.name}")

    # ---- sensors ------------------------------------------------------
    # The simulation builds the sensor cards but never shows them (its SensorPanel does that job), and writing to them took half
    # of every step: there the readings are only taken in, and each _show_... leaves before it touches its card.
    def _draw_dial(self):
        c = self.dial
        c.delete("all")
        cx, cy, r = 52, 52, 44
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline=LINE, width=2)
        c.create_text(cx, cy - r + 8, text="0°", fill=MUTED, font=(FONT, 8))
        h = math.radians(self.heading_deg)
        tip = (cx - (r - 10) * math.sin(h), cy - (r - 10) * math.cos(h))  # + heading = counter-clockwise (left)
        c.create_line(cx, cy, *tip, width=4, arrow="last", arrowshape=(11, 13, 5), fill=ACCENT)
        c.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill=ACCENT, outline="")

    def _on_distance(self, _sender, data):
        try:
            cm = float(bytes(data).decode("ascii"))
        except ValueError:
            return
        self._post(lambda: self._show_distance(cm))

    def _show_distance(self, cm):
        """A new reading of the ultrasonic sensor."""
        self.dist_cm = None if cm < 0 else cm
        self.dist_stamp = time.monotonic()
        Dashboard._show_front(self)

    def front(self, now):
        """How far away the thing in front is, and which sensor says so (see helpers/front_distance.py). The card shows it, and
        hand driving and path driving stop for it. Collect aims by the ultrasonic alone."""
        scales = getattr(self, "servo_scales", None)
        shoulder = int(scales[2].get()) if scales else 0
        stamp = getattr(self, "tof_stamp", None)
        fresh = stamp is not None and now - stamp <= TOF_STALE_S
        return front_distance(shoulder, self.dist_cm, getattr(self, "tof_mm", None), fresh, TOF_NEAR_MM)

    def _show_front(self):
        """The Distance card: the distance that counts as the big number, and both sensors' readings beside it."""
        if getattr(self, "sim", None) is not None:
            return
        if self.dist_stamp is None and getattr(self, "tof_stamp", None) is None:
            return                                          # no word from either sensor yet
        now = time.monotonic()
        front = Dashboard.front(self, now)
        bar = self.dist_bar
        bar.delete("all")
        w = max(bar.winfo_width(), 1)
        detail = getattr(self, "dist_from", None)
        if detail is not None:
            detail.set(Dashboard._front_words(self, front))
        small = getattr(self, "us_var", None)
        if small is not None and self.dist_stamp is not None:
            small.set("Ultrasonic --" if self.dist_cm is None else f"Ultrasonic {self.dist_cm:.0f} cm")
        cm = front.cm
        if cm is None:
            self.dist_var.set("--")
            self.dist_note.set("holding" if front.holding else "nothing ahead" if front.source == "gripper" else "nothing in range")
            self.dist_label.configure(fg=MUTED)
            return
        color = BAD if cm < DIST_STOP_CM else WARN if cm < DIST_WARN_CM else GOOD
        self.dist_var.set(f"{cm:.0f}")
        self.dist_note.set("OBSTACLE CLOSE" if cm < DIST_STOP_CM else "careful" if cm < DIST_WARN_CM else "clear")
        self.dist_label.configure(fg=color)
        fill = w * (1 - min(cm, 150) / 150)  # fuller bar = closer
        bar.create_rectangle(0, 0, max(fill, 3), 10, fill=color, outline="")

    def _front_words(self, front):
        """Where the big number comes from; both sensors' own readings are in the card's title row."""
        if front.source != "gripper":
            return "\u2713 ultrasonic"
        mm = self.tof_mm
        if front.holding:
            return f"in jaws {mm / 10:.1f} cm"
        if front.cm is None:
            return "gripper sees nothing"
        return f"\u2713 gripper {mm / 10:.1f}+{GRIPPER_AHEAD_CM:g}"

    def _on_tof(self, _sender, data):
        text = bytes(data).decode("ascii", errors="ignore").strip()
        if text == "NA":
            self._post(self._show_tof_missing)
            return
        try:
            mm = int(text)
        except ValueError:
            return
        self._post(lambda: self._show_tof(mm))

    def _fit_tof(self):
        """Show the ultrasonic and gripper readings in the room left of the card title: in full, else shorter, else the numbers."""
        full = self.tof_var.get()
        short = full.split(" · ")[0]
        tiny = short.replace("Gripper:", "").replace("Gripper", "").strip()
        title = self.tof_title
        room = title.master.winfo_width() - 14 - (title.winfo_x() + title.winfo_reqwidth()) - 10
        ultra = self.us_var.get()
        small = ultra.replace("Ultrasonic", "US")
        number = ultra.replace("Ultrasonic", "").strip()
        gap = 10 if ultra else 0
        measure = self._tof_font.measure
        pairs = ((ultra, full), (ultra, short), (small, short), (small, tiny), (number, tiny))
        left, text = next(((u, g) for u, g in pairs if measure(u) + gap + measure(g) + 8 <= room), pairs[-1])
        if self.tof_shown.get() != text:
            self.tof_shown.set(text)
        if self.us_shown.get() != left:
            self.us_shown.set(left)
        self.us_label.place_configure(x=-14 - (measure(text) + 4) - gap)          # (a label is its text and 4 px)

    def _show_tof(self, mm):
        self.tof_mm = None if mm < 0 else mm
        self.tof_stamp = time.monotonic()
        if getattr(self, "sim", None) is not None:
            return
        refresh = getattr(self, "_show_front", None)
        if refresh is not None:
            refresh()
        if mm < 0:
            self.tof_var.set("Gripper: out of range")
            self.tof_label.configure(fg=MUTED)
            return
        near = mm <= TOF_NEAR_MM
        self.tof_var.set(f"Gripper {mm} mm · in jaws" if near else f"Gripper {mm} mm")
        self.tof_label.configure(fg=GOOD if near else TEXT)

    def _tof_tick(self, now):
        """The car sends a reading about ten times a second; when they stop (the sensor froze, the car is restarting it) the last value
        must not stay on screen looking live."""
        if self.tof_stamp is None or now - self.tof_stamp <= TOF_STALE_S:
            return
        self.tof_stamp = None
        self.tof_mm = None
        self.tof_var.set("Gripper: no readings")
        self.tof_label.configure(fg=MUTED)

    def _show_tof_unavailable(self):
        """The car has no gripper channel for this connection: old firmware, or Windows still holds an old copy of the car's services."""
        self.tof_mm = self.tof_stamp = None
        self.tof_var.set("Gripper: car firmware?")
        self.tof_label.configure(fg=WARN)

    def _show_tof_missing(self):
        self.tof_mm = self.tof_stamp = None
        self.tof_var.set("Gripper: not found")
        self.tof_label.configure(fg=MUTED)

    def _on_mpu(self, _sender, data):
        text = bytes(data).decode("ascii", errors="ignore").strip()
        if text == "NA":
            self._post(lambda: self.heading_var.set("MPU-6050 not found"))
            return
        try:
            yaw, pitch, roll, gx, gy, gz, ax, ay, az = (float(v) for v in text.split(","))
        except ValueError:
            return
        stamp = time.monotonic()       # when the reading arrived (the UI thread handles it a moment later)
        self._post(lambda: self._show_mpu(yaw * YAW_SIGN, pitch * PITCH_SIGN, roll * ROLL_SIGN, gz * YAW_SIGN, stamp,
                                          accel=(ax, ay, az), rates=(gx, gy, gz)))
        self._post(lambda: self._note_mpu(text, stamp))

    def _note_mpu(self, text, stamp):
        self.mpu_watch.reading(text, stamp)
        self.mpu_log.write(stamp, text, self.wheel_cm, self.wheel_speed)

    def _log_command(self, message):
        """Write a command that can move the car or change the gyro into the motion log (arm commands are left out)."""
        log = getattr(self, "mpu_log", None)
        if log is not None and message[:1] in ("U", "D", "L", "R", "S", "Y", "M", "C", "Z", "G"):
            log.note(time.monotonic(), f"sent {message}")

    def _mpu_tick(self, now):
        """Say on the card (and in the sensor log) when the motion values are old: the car repeats the last reading when the
        sensor stops answering, and that would otherwise look live."""
        state, seconds = self.mpu_watch.check(now) if self.connected.is_set() else (None, 0.0)
        if state != self.mpu_state:
            if state is None:
                append_log(self.sensor_log, f"motion sensor back after {now - self._mpu_stuck_since:.1f} s")
                self.spin_label.configure(fg=MUTED)
            else:
                self._mpu_stuck_since = now - seconds
                append_log(self.sensor_log, f"motion sensor {state} ({seconds:.1f} s), last line: {self.mpu_watch.text}")
                self.spin_label.configure(fg=WARN)
            self.mpu_state = state
            log = getattr(self, "mpu_log", None)
            if log is not None:
                log.note(now, f"sensor {state or 'back'}")
        if state is not None:                              # again on every tick: repeated old readings overwrite the line
            self.spin_var.set("Motion sensor stuck: old values" if state == "frozen" else "Motion sensor: no readings")
            self.level.show(None)

    def _on_encoder(self, _sender, data):
        try:
            values = [float(v) for v in bytes(data).decode("ascii").split(",")]
            lt, rt, lcm, rcm, lv, rv = values[:6]
        except ValueError:
            return
        drive_state = int(values[6]) if len(values) > 6 else 0       # the car's encoder drive: 0 idle, 1 driving, 2 stopping, 3 failed
        stamp = time.monotonic()
        self._post(lambda: (self._note_drive_state(drive_state), self._show_encoder(lcm, rcm, lv, rv, stamp)))

    def _on_servo_status(self, _sender, data):
        # "numbers,...;limit message": the car sends the text of any limit that is acting (the elbow's limit depends on the shoulder)
        numbers, _, message = bytes(data).decode("ascii", "ignore").partition(";")
        self._post(lambda m=message.strip(): self._show_limit_message(m))
        try:
            vals = [float(v) for v in numbers.split(",")]
        except ValueError:
            return
        if len(vals) < 6:
            return
        arm_v, grip_v, arm_sag, grip_sag, arm_state, grip_state = vals[:6]
        arm_noise, grip_noise = (vals[6], vals[7]) if len(vals) >= 8 else (0.0, 0.0)
        arm_base, grip_base = (vals[8], vals[9]) if len(vals) >= 10 else (-1.0, -1.0)
        self._post(lambda: self._show_servo_status(arm_v, grip_v, arm_sag, grip_sag, int(arm_state), int(grip_state),
                                                   arm_noise, grip_noise, arm_base, grip_base))

    def _make_elbow_zones(self, scale):
        """The two red strips of the elbow slider: below the lowest and above the highest angle the car allows."""
        return tk.Frame(scale, bg=BAD), tk.Frame(scale, bg=BAD)

    def _draw_elbow_zones(self):
        """Mark on the elbow slider where the elbow may not go with the shoulder at its slider's angle. Always shown, also with
        the limit bypassed; they lie along the bottom of the track, so the handle stays in sight."""
        scale = self.servo_scales[1]
        if scale.winfo_width() <= 1:                                      # not on screen yet
            return
        low, high = elbow_window(int(self.servo_scales[2].get()))
        first, last = float(scale.cget("from")), float(scale.cget("to"))
        half = int(scale.cget("sliderlength")) // 2
        x = lambda angle: scale.coords(min(max(angle, first), last))[0]
        spans = ((x(first) - half, x(low) + (half if low > last else 0)) if low > first else None,
                 (x(high) - (half if high < first else 0), x(last) + half) if high < last else None)
        for zone, span in zip(self.limit_zones, spans):
            if span is None:
                zone.place_forget()
            else:
                zone.place(x=span[0], rely=1.0, anchor="sw", width=max(1, span[1] - span[0]), height=5)

    def _show_limit_message(self, message):
        if message:
            self.limit_alert.set("⚠ " + message)
            self.idle_note.pack_forget()
            self.limit_alert_label.pack(side="left", padx=14)
        else:
            self.limit_alert.set("")
            self.limit_alert_label.pack_forget()
            self.idle_note.pack(side="left", padx=14)

    def _show_servo_status(self, arm_v, grip_v, arm_sag, grip_sag, arm_state, grip_state, arm_noise=0.0, grip_noise=0.0,
                           arm_base=-1.0, grip_base=-1.0):
        # correct the S3's ADC reading (voltages, sags, noise and the normal level all scale together)
        ka, kg = RAIL_DISPLAY_SCALE
        if arm_v > 0:
            arm_v, arm_sag, arm_noise = arm_v * ka, arm_sag * ka, arm_noise * ka
            arm_base = arm_base * ka if arm_base > 0 else arm_base
        if grip_v > 0:
            grip_v, grip_sag, grip_noise = grip_v * kg, grip_sag * kg, grip_noise * kg
            grip_base = grip_base * kg if grip_base > 0 else grip_base
        # the two thresholds, written as voltages: normal level minus the sag
        slow, stop = int(self.sag_slow.get()), int(self.sag_stop.get())
        levels = []
        for name, base in (("arm", arm_base), ("gripper", grip_base)):
            if base > 0:
                k = ka if name == "arm" else kg
                levels.append(f"{name}: slows below {base - slow * k / 1000.0:.2f} V, stops below {base - stop * k / 1000.0:.2f} V")
        self.guard_levels_var.set("   ·   ".join(levels))
        self.rail_watch = watch_rails(self.rail_watch, arm_v, grip_v, arm_sag, grip_sag, arm_state, grip_state)
        self.sag_peak[0] = max(self.sag_peak[0], arm_sag)
        self.sag_peak[1] = max(self.sag_peak[1], grip_sag)

        def part(name, v, sag, peak, noise):
            if v < 0:
                return f"{name}: no sensor"
            return f"{name}: {v:.2f} V   sag {max(sag, 0):.0f} mV (max {peak:.0f})   noise {noise:.0f} mV"
        self.rail_text.set("Servo supply   " + part("arm", arm_v, arm_sag, self.sag_peak[0], arm_noise) + "   ·   "
                           + part("gripper", grip_v, grip_sag, self.sag_peak[1], grip_noise))
        alerts = []
        for name, state in (("ARM (elbow + shoulder)", arm_state), ("GRIPPER", grip_state)):
            if state == 2:
                alerts.append(f"{name} OVERLOAD - stopped")
            elif state == 1:
                alerts.append(f"{name} heavy load - slowed")
        self.rail_alert.set("   ".join(alerts))
        self.rail_alert_label.configure(fg=BAD if "stopped" in self.rail_alert.get() else WARN)

    def _reset_encoders(self):
        """Zero both wheel counters on the car ('E'). The car's counters jump to 0, so forget the old baseline and
        ignore readings already in flight (they still carry the old distance) for a moment."""
        if not self.connected.is_set():
            return
        self.tracker.enc_last = None
        self.odometer.forget_counters()
        self._enc_ignore_until = time.monotonic() + 0.7
        self.enc_dist_var.set("0.0")
        self.enc_speed_var.set("stopped")
        self.enc_wheels_var.set("L 0.0 · R 0.0")
        self.idle_wheels.reset()
        self._send("E")

    def _show_encoder(self, lcm, rcm, lv, rv, stamp):
        if stamp < self._enc_ignore_until:
            return
        idle, ignored = getattr(self, "idle_wheels", None), False
        if idle is not None:
            now = time.monotonic()
            rolls = (self.tracker.cmd in ("U", "D") or self.drive_state in (1, 2)
                     or getattr(self, "drive_wait_seq", None) is not None)
            if (rolls or self.tracker.cmd != "S" or getattr(getattr(self, "runner", None), "active", False)):
                idle.driving(now, rolls)
            lcm, rcm, ignored = idle.feed(lcm, rcm, now, self.count_idle_var.get())
            if ignored:
                lv = rv = 0.0
        self.wheel_raw = (lcm, rcm)
        scale = getattr(self, "wheel_scale", (1.0, 1.0))
        lcm, rcm = lcm * scale[0], rcm * scale[1]
        self.wheel_cm = (lcm, rcm)
        self.wheel_speed = (lv + rv) / 2
        avg, speed = (lcm + rcm) / 2, (lv + rv) / 2
        straight = self.drive_state in (1, 2) or self.tracker.cmd in ("U", "D")      # not while turning in place
        self.tracker.feed_encoder(self.odometer.feed(lcm, rcm, straight, self.path_settings), stamp)
        if getattr(self, "sim", None) is not None:
            return
        self.enc_dist_var.set(f"{avg:.1f}")
        self.enc_speed_var.set(f"{speed:.1f} cm/s" if abs(speed) >= 0.5 else "stopped (noise ignored)" if ignored else "stopped")
        self.enc_wheels_var.set(f"L {lcm:.1f} · R {rcm:.1f}")

    def _show_mpu(self, yaw, pitch, roll, gz, stamp=None, accel=None, rates=None):
        self.tracker.feed_yaw(yaw, resync=self._yaw_resync, gz=gz, now=stamp)
        self._yaw_resync = False
        self.gz = gz
        self.heading_deg = yaw
        if getattr(self, "sim", None) is not None:
            return
        if abs(yaw) < 1:
            self.heading_var.set("Straight (0°)")
        else:
            self.heading_var.set(f"Turned {abs(yaw):.0f}° {'left' if yaw > 0 else 'right'}")
        spin = "stopped" if abs(gz) < 2 else f"{abs(gz):.0f}°/s {'left' if gz > 0 else 'right'}"
        self.spin_var.set(f"Turning speed: {spin}")
        self.tilt_var.set(f"Tilt: {tilt_words(pitch, roll)}")
        if accel is not None:
            spin = max(abs(r) for r in rates) if rates else abs(gz)    # tipping the car is moving too, not only turning
            state = self.floor.update(pitch, roll, accel, spin, self.wheel_speed)
            self.accel_var.set("Accel  x {:+.2f}  y {:+.2f}  z {:+.2f} g".format(*state.accel))
            self.level.show(state)
        self._draw_dial()

    def _reset_readouts(self):
        self.dist_var.set("--")
        self.dist_note.set("waiting for sensor")
        self.dist_from.set("")
        self.us_var.set("")
        self.dist_label.configure(fg=MUTED)
        self.dist_bar.delete("all")
        self.tof_var.set(TOF_WAITING)
        self.tof_label.configure(fg=MUTED)
        self.tof_mm = self.tof_stamp = None
        self.wheel_cm = self.wheel_raw = None
        self.idle_wheels.reset()
        self.heading_var.set("--")
        self.spin_var.set("Turning speed: --")
        self.tilt_var.set("Tilt: --")
        self.accel_var.set("Accel: --")
        self.wheel_speed = 0.0
        self.floor.reset()
        self.level.show(None)
        self.mpu_watch.reset()
        self.hand_slowed = False
        self.heading_deg = 0.0
        self.dist_cm = None
        self.dist_stamp = None
        self.enc_dist_var.set("--")
        self.enc_speed_var.set("waiting for encoders")
        self.enc_wheels_var.set("L -- · R --")
        self.rail_text.set("Servo supply: waiting for data")
        self.rail_alert.set("")
        self._show_limit_message("")
        self.tracker.enc_last = None   # the car may have rebooted: its encoder counters start from 0 again
        self.odometer.forget_counters()
        self._yaw_resync = True        # the car may have rebooted: its yaw starts from 0 again
        self._draw_dial()

    # ---- BLE ----------------------------------------------------------
    def _ble_thread(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_until_complete(self._ble_main())
        except Exception as exc:
            self._post(lambda e=str(exc): self.car_text.set(f"BLE error: {e}"))
        finally:
            pending = asyncio.all_tasks(self.loop)
            for task in pending:
                task.cancel()
            if pending:
                self.loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
            self.loop.close()

    async def _ble_main(self):
        while not self.stop_event.is_set():
            started = time.monotonic()
            try:
                client = await self._open_client()
                if client is None:
                    await asyncio.sleep(1.0)           # never spin: a scan can return at once if Bluetooth is off
                    continue
                self._save_car_address(client.address)
                self.client = client
                self.characteristic = None
                for service in client.services:
                    for char in service.characteristics:
                        if char.uuid.lower() == CHAR_UUID.lower():
                            self.characteristic = char
                if self.characteristic is None:
                    self._post(lambda: self.car_text.set("Control characteristic missing"))
                    await client.disconnect()
                    await asyncio.sleep(2)
                    continue
                self.write_response = "write" in self.characteristic.properties
                failed = await subscribe_all(client, ((DISTANCE_CHAR_UUID, self._on_distance), (MPU_CHAR_UUID, self._on_mpu),
                                                      (ENCODER_CHAR_UUID, self._on_encoder),
                                                      (SERVO_STATUS_CHAR_UUID, self._on_servo_status), (TOF_CHAR_UUID, self._on_tof)))
                for uuid, why in failed.items():
                    print(f"BLE: could not subscribe to {uuid}: {why}", file=sys.stderr)
                if TOF_CHAR_UUID in failed:
                    self._post(self._show_tof_unavailable)
                self.connected.set()
                self._post(self.servo_commanded.clear)   # the car may have restarted: its servos are idle again
                self._post(self._send_speed)   # make the car match the sliders after (re)connecting
                self._post(self._send_turn_speed)
                self._post(self._send_straight)   # and the straight-drive checkbox
                self._post(self._send_guard)      # and the overload guard settings
                self._post(self._send_wheel_rule)  # and which wheel counter to trust
                self._post(self._send_count_idle)
                self._post(self._reset_elbow_bypass)   # and the elbow limit is on (a bypass never survives a reconnect)
                self._post(self._reset_guard_bypass)   # and so is the distance guard of hand driving
                self._post(lambda s=time.monotonic() - started: self.car_text.set(f"Connected to AI_Car ({s:.1f} s)"))
                while not self.stop_event.is_set() and client.is_connected:
                    await asyncio.sleep(0.1)
                if client.is_connected:
                    await client.write_gatt_char(self.characteristic, b"S", response=self.write_response)
                    await client.disconnect()
            except Exception as exc:
                self._post(lambda e=str(exc): self.car_text.set(f"BLE: {e[:40]}"))
            finally:
                self.connected.clear()
                self.client = None
                self._post(self._reset_readouts)
            if not self.stop_event.is_set():
                await asyncio.sleep(1.5)

    async def _open_client(self):
        """Connected BleakClient for the car, or None. The scan finds an advertising car in well under a second, and a connect
        takes about 2 s (both measured). If the scan does not see it (the car is not advertising because something still holds
        a link to it), the address saved from the last connection is tried directly."""
        self._post(lambda: self.car_text.set("Searching for AI_Car..."))
        device = await BleakScanner.find_device_by_name(CAR_NAME, timeout=4)
        if device is not None:
            self._post(lambda: self.car_text.set("Connecting..."))
            client = make_client(device, 12)
            await client.connect()
            return client
        saved = self._load_car_address()
        if not saved:
            self._post(lambda: self.car_text.set("AI_Car not found - retrying"))
            return None
        self._post(lambda: self.car_text.set("AI_Car not advertising - trying its saved connection..."))
        client = make_client(saved, 8)
        await client.connect()
        return client

    def _load_car_address(self):
        try:
            return CAR_ADDRESS_FILE.read_text().strip() or None
        except OSError:
            return None

    def _save_car_address(self, address):
        try:
            if address and address != self._load_car_address():
                CAR_ADDRESS_FILE.write_text(str(address))
        except OSError:
            pass

    async def _write(self, message):
        client, char = self.client, self.characteristic
        if client and client.is_connected and char:
            await client.write_gatt_char(char, message.encode("ascii"), response=self.write_response)

    def pose(self):
        """The arm's pose by the servo sliders: "closed", "default" or "other"."""
        return arm_pose([int(scale.get()) for scale in self.servo_scales])

    def car_speed_pct(self):
        return int(self.car_speed.get())

    def _distance_ahead(self, now):
        """The distance ahead if hand driving is guarded and the reading it comes from is fresh, else None."""
        s = getattr(self, "path_settings", None)
        if getattr(self, "guard_bypassed", False):
            return None
        if s is None or s.manual_guard != "on":
            return None
        front = Dashboard.front(self, now)
        stamp = self.tof_stamp if front.source == "gripper" else self.dist_stamp
        if front.cm is None or stamp is None or now - stamp > HAND_FRESH_S:
            return None
        return front.cm

    def _hand_slow(self, d, now):
        """Limit hand driving to HAND_SLOW_PCT because of an obstacle d cm ahead."""
        stop, s = self.path_settings.stop_cm(self.pose()), self.path_settings
        if self.hand_slowed or s.hand_slow_cm <= 0 or d >= stop + s.hand_slow_cm or self.car_speed_pct() <= HAND_SLOW_PCT:
            return
        self.hand_slowed = True
        self._send(f"P{HAND_SLOW_PCT}")
        self.runner._log(now, f"HAND slow: {HAND_SLOW_PCT}% with an obstacle {d:.0f} cm ahead")
        self.hand_stop = f"Slowed to {HAND_SLOW_PCT}%: obstacle {d:.0f} cm ahead"

    def _hand_full_speed(self):
        """Give the speed slider's speed back to the car."""
        if self.hand_slowed:
            self.hand_slowed = False
            self._send(f"P{self.car_speed_pct()}")

    def _toggle_guard_bypass(self):
        """The drive pad's 'Bypass distance guard' button: hand driving ignores the front sensor until it is pressed again.
        A slow-down or a creep the guard has under way ends at once. Paths still stop for obstacles."""
        self.guard_bypassed = not self.guard_bypassed
        if self.guard_bypassed:
            Dashboard._hand_full_speed(self)
            if self.runner.active and self.runner.label == "Approach":
                self.runner.abort("distance guard bypassed")
            self.hand_stop = ""
        self.runner._log(time.monotonic(), f"HAND guard {'bypassed' if self.guard_bypassed else 'back on'}")
        self._show_guard_bypass()

    def _reset_guard_bypass(self):
        """After every (re)connect the guard is on again, like the elbow limit."""
        if self.guard_bypassed:
            Dashboard._toggle_guard_bypass(self)

    def _show_guard_bypass(self):
        off = self.guard_bypassed
        self.guard_button.configure(text="Distance guard OFF" if off else "Bypass distance guard",
                                    bg=WARN if off else CARD_HI, fg=BG if off else TEXT)

    def _obstacle_guard(self, now):
        """While the car is driven forward by hand: slow it down as an obstacle comes near, then brake and let the car creep up
        to the stop distance with its own drives, which it ends by itself (a stop sent from here arrives 10 cm late). Letting
        go of the control ends that. (Paths look after themselves; Collect and Moves drive by distance and are not touched.)"""
        if not self.connected.is_set() or self.runner.active or self.tracker.cmd != "U":
            return Dashboard._hand_full_speed(self)
        d = Dashboard._distance_ahead(self, now)
        if d is None:
            return                                      # no echo says nothing: whatever speed it has, it keeps
        stop = self.path_settings.stop_cm(self.pose())
        if d > stop + self.path_settings.hand_slow_cm + HAND_CLEAR_CM:
            Dashboard._hand_full_speed(self)
        Dashboard._hand_slow(self, d, now)
        if d > stop + HAND_BRAKE_CM:
            return
        self._send("S")
        self.runner._log(now, f"HAND brake: obstacle {d:.0f} cm ahead (arm {self.pose()}, stop distance {stop:g} cm)")
        self.runner.approach(now, HAND_BRAKE_SETTLE_S)

    def _send(self, message):
        sim = getattr(self, "sim", None)
        if not self.connected.is_set() or (sim is None and (not self.loop or not self.loop.is_running())):
            return
        if message == "U" and not self._runner_sending:
            now = time.monotonic()
            d = Dashboard._distance_ahead(self, now)
            if d is not None and d <= self.path_settings.stop_cm(self.pose()) + HAND_BRAKE_CM:
                self._send("S")                              # takes over from whatever else was driving the car
                self.runner._log(now, f"HAND forward with an obstacle {d:.0f} cm ahead: creeping up to it")
                self.runner.approach(now, HAND_PRESS_SETTLE_S)
                return
            if d is not None:                                # from standstill: it never gets faster than the limit
                Dashboard._hand_slow(self, d, now)
        if message in ("U", "D", "L", "R", "S"):
            if self.runner.active and not self._runner_sending:
                self.runner.abort("manual control")       # you touched the controls: take over
            if self.moves_window is not None and self.moves_window.player.active and not self._runner_sending:
                self.moves_window.player.abort("manual control")
            collect = self.collect_window
            if collect is not None and collect.active and not self._runner_sending:
                collect.stop()                             # collecting drives the car by itself: any manual command ends it
            self.tracker.set_command(message)
        elif message in ("Z", "C"):
            self._yaw_resync = True                        # the car zeroes its heading on these
        Dashboard._log_command(self, message)
        if message[:1] in ("U", "D", "L", "R", "M", "Y") and getattr(self, "idle_wheels", None) is not None:
            self.idle_wheels.driving(time.monotonic())
        if sim is not None:
            if getattr(self, "_sim_later", None) or message[:1] == "M" and len(message) > 1:
                self._sim_later.append((time.monotonic() + self.SIM_LATENCY_S, message))      # behind what is on its way
            else:
                sim.command(message)         # the simulation: nothing ever goes to Bluetooth
        else:
            asyncio.run_coroutine_threadsafe(self._write(message), self.loop)

    def _runner_send(self, message):
        was = getattr(self, "_runner_sending", False)
        self._runner_sending = True
        try:
            self._send(message)
        finally:
            self._runner_sending = was

    def _drive_button(self, cmd):
        self._pressed_button = True
        self._send(cmd)

    def _drive_button_release(self):
        if self._pressed_button:
            self._pressed_button = False
            self._send("S")

    # ---- path map: dead reckoning, plan, return -----------------------
    def _open(self, attribute, tab, make):
        """Show that part: its tab (built the first time), or in the simulation its own window."""
        part = getattr(self, attribute)
        tabbed = self._tabbed()
        if part is None:
            part = make(getattr(self, tab) if tabbed else None)
            setattr(self, attribute, part)
        elif not tabbed:
            part.win.lift()
        if tabbed:
            self._show_tab(tab)

    def open_path_window(self):
        self._open("path_window", "path_tab", lambda host: PathWindow(self, host=host, tabbed=host is not None))

    def open_pulse_window(self):
        self._open("pulse_window", "pulse_tab", lambda host: PulseWindow(self, host=host))

    def open_moves_window(self):
        self._open("moves_window", "moves_tab", lambda host: MovesWindow(self, host=host))

    def open_collect_window(self):
        self._open("collect_window", "collect_tab", lambda host: CollectWindow(self, host=host, tabbed=host is not None))

    # tab -> (its button, wide: the camera gives it room, arm: the arm's sliders stay below)
    TABS = {"drive_tab": ("Drive", False, True), "collect_tab": ("Collect", False, True), "path_tab": ("Path map", True, False),
            "moves_tab": ("Moves", True, True), "pulse_tab": ("Pulse chart", True, False)}

    def show_drive(self):
        self._show_tab("drive_tab")

    def _show_tab(self, name):
        """Put one tab beside the camera. The others are only hidden: what runs in them goes on."""
        label, wide, arm = self.TABS[name]
        for other in self.TABS:
            if other != name:
                getattr(self, other).grid_remove()
        root = self.root
        root.columnconfigure(0, weight=2 if wide else 3)
        root.columnconfigure(1, weight=3 if wide else 2)
        servo = getattr(self, "servo_card", None)
        if servo is not None:
            servo.grid() if arm else servo.grid_remove()
        getattr(self, name).grid(row=1, column=1, rowspan=1 if arm else 2, sticky="nsew", padx=(8, 16))
        for text, button in getattr(self, "tab_buttons", {}).items():
            if text != "Run simulation":
                button.configure(bg=ACCENT if text == label else CARD_HI)

    def _tabbed(self):
        """The real car's window shows Collect, the map, Moves and the pulse chart as tabs; the simulation has its own layout."""
        return getattr(self, "sim", None) is None and getattr(self, "drive_tab", None) is not None

    def stop_everything(self):
        """STOP: the car, a path being driven, Collect and a move being played."""
        for part in (self.collect_window, self.moves_window):
            if part is not None:
                part.stop()
        self.path_abort()

    def _path_ready(self):
        if not self.connected.is_set():
            self.runner.status = "Car not connected"
            return False
        return True

    def _path_tick(self):
        now = time.monotonic()
        dt = min(now - self._last_tick, 0.2)
        self._last_tick = now
        if not self.connected.is_set():
            if self.runner.active:
                self.runner.abort("car disconnected")
            self.tracker.set_command("S")
            return
        self.tracker.update(dt, int(self.car_speed.get()), now)
        self._obstacle_guard(now)
        if (self.tracker.cmd != "S" and not self.hand_slowed) or self.runner.active:
            self.hand_stop = ""                         # the car moves (a stop above set it to S): the message is old
        line = self.hand_stop or ("" if self.runner.status == "Idle" else self.runner.status)
        if self.run_status_var.get() != line:
            self.run_status_var.set(line)
        if self.runner.active:
            self.runner.tick(now, self.gz)
        self.runner.settle_obstacle(now)
        if self.path_window is not None:
            self.path_window.refresh()

    def path_return(self):
        """Drive the recorded path backwards: undo every move and turn, newest first."""
        if not self._path_ready() or self.runner.active:
            return
        self._send("S")
        self.tracker.settle_corner()
        steps = return_steps(self.tracker.corners)
        if not steps:
            self.runner.status = "Nothing recorded to return along"
            return
        self.tracker.recording, self.tracker.phase = False, "back"
        places = [(step[1], step[2]) for step in steps if step[0] == "goto"]
        round_goal = Dashboard._around_goal(self, (self.tracker.x, self.tracker.y), places)
        if round_goal is None:
            self.tracker.recording, self.tracker.phase = True, "out"
            self.runner.status = "Return: no way inside the work area"
            return
        steps = [["goto", x, y] for x, y in round_goal] + steps[len(places):]
        self.runner.start(steps, "Return", time.monotonic(), path=True)
        fence = fence_of(self)
        corners = set(places) if fence is None else {fence.clamp(tuple(place)) for place in places}        # (a corner may be moved out)
        self.runner.via = set(round_goal) - set(places) - corners

    def return_to(self, x, y, heading, stage=0.0):
        """Drive to the place (x, y) on the path map, round the goal area if need be, then turn to `heading`: Collect bringing a
        ball back. `stage`: arrive from this far straight behind the place, so that the last drive is a short one."""
        if not self._path_ready() or self.runner.active:
            why = "a path is still running" if self.runner.active else "the car is not connected"
            getattr(self.runner, "_log", lambda *a: None)(time.monotonic(), f"RETURN to ({x:.0f},{y:.0f}) refused: {why}")
            return False
        was = getattr(self, "_runner_sending", False)
        self._runner_sending = True                     # this stop is ours: it must not count as "you touched the controls"
        try:
            self._send("S")
        finally:
            self._runner_sending = was
        self.tracker.settle_corner()
        self.tracker.recording, self.tracker.phase = False, "back"
        t, places = self.tracker, [(x, y)]
        around = Dashboard._around_goal(self, (t.x, t.y), places)
        site = getattr(self, "arena_site", None)
        if around is None and getattr(self, "arena_on", False) and site is not None and site.struck_at:
            # no way round what was once in the way: it may have gone, or have been the ball. All ways are tried again; the
            # sensor still stops the car if something does stand there
            getattr(self.runner, "_log", lambda *a: None)(time.monotonic(), f"no way to ({x:.0f},{y:.0f}): forgetting what "
                                                          "was in the way and looking again")
            site.clear_struck()
            t.obstacles.clear()
            around = Dashboard._around_goal(self, (t.x, t.y), places)
        far = math.hypot(x - t.x, y - t.y)
        lined_up = around is not None and len(around) == 1 and far > 0 and \
            abs(wrap180(math.degrees(math.atan2(t.x - x, y - t.y)) - heading)) <= LINED_UP_DEG
        if stage and far > stage + 1.0 and not lined_up and not getattr(self, "arena_on", False):      # (an arena lines up by its graph)
            fx, fy = forward(heading)
            before = (x - fx * stage, y - fy * stage)
            work = getattr(self, "work_area", None)
            if work is None or work.contains(before, inset(self.dims)):
                places.insert(0, before)
                around = Dashboard._around_goal(self, (t.x, t.y), places)
        if around is None:
            self.runner.status = "Bring back stopped: no way inside the work area"
            site = getattr(self, "arena_site", None)
            struck = [] if site is None else [tuple(round(v) for v in place) for place in site.struck_at]
            marks = [tuple(round(v) for v in mark[:2]) for mark in t.obstacles]
            getattr(self.runner, "_log", lambda *a: None)(time.monotonic(), f"RETURN to ({x:.0f},{y:.0f}) refused: no way found; struck (arena cm) {struck}; "
                                               f"obstacle marks {marks}")
            return False
        steps = [["goto", px, py] for px, py in around]
        # in an arena only a release place must be reached exactly: the rest are places to look from
        releases = site.release_places() if getattr(self, "arena_on", False) and site is not None else None
        self.runner.loose = releases is not None and not any(math.dist(place[:2], (x, y)) <= 5.0 for place in releases)
        self.runner.drop_trip = bool(site is not None and getattr(site, "drop", None) is not None and releases is not None
                                     and not self.runner.loose)
        return self.runner.start(steps + [["turn_to", heading]], "Bring back", time.monotonic(), path=True)

    def turn_by(self, delta):
        """Turn in place by `delta` degrees (+ = left) using the gyro, then report how close it got."""
        if not self._path_ready() or self.runner.active:
            return False
        self._send("S")
        return self.runner.start([["turn_to", self.tracker.heading + delta]], f"Turn {delta:+g}°", time.monotonic())

    def drive_encoder(self, cm, pct, assist=3, from_runner=False):
        """Drive `cm` straight (+ forward, - back) at `pct` percent speed. The car counts its own wheel encoders (no Bluetooth
        delay, so even a 5 cm drive is exact) and stops where the distance says. `assist` is the straight-drive assist for this
        drive only (1 = gyro heading, 2 = encoders; 3 = both, 0 = none); the car puts its own setting back afterwards.
        Returns whether the command was sent."""
        if not self.connected.is_set() or (self.runner.active and not from_runner):
            return False
        self.drive_failed = False
        self.drive_wait_seq = self.encoder_seq
        self.drive_seen = False
        self.drive_start_by = time.monotonic() + DRIVE_START_S
        self.drive_deadline = time.monotonic() + 5.0 + abs(cm) / 3.0    # slower than 3 cm/s overall: something is wrong
        left, right = getattr(self, "wheel_scale", (1.0, 1.0))
        if (left, right) != (1.0, 1.0):                                 # the car counts uncorrected: ask in its counts
            trust = self.path_settings.trust
            cm = round(cm / (right if trust == "right" else left if trust == "left" else (left + right) / 2), 1)
        self._send(f"M{cm:g} {pct} {assist}")
        return True

    def _note_drive_state(self, state):
        """Every encoder reading carries the car's drive state (0 idle, 1 driving, 2 stopping, 3 failed)."""
        self.drive_state = state
        self.encoder_seq += 1
        if state != 0 and self.drive_wait_seq is not None:
            self.drive_seen = True
        if state == 3:
            self.drive_failed = True
            self.drive_fail_reason = ("the car gave up (a wheel's counter did not advance for 1.5 s, or the drive was slower than "
                                      "4 cm/s)")

    def drive_busy(self):
        """True from the drive command until the car has reported driving and then idle again. Idle readings alone prove
        nothing: some were already on their way when the command went out. (Even the shortest drive reports itself for over half
        a second, so several readings show it.)"""
        if self.drive_wait_seq is None:
            return False
        if time.monotonic() > self.drive_deadline:
            self.drive_fail_reason = (f"the car did not report the drive finished in time (last state {self.drive_state}, "
                                      f"{self.encoder_seq - self.drive_wait_seq} readings since the command)")
            self.drive_failed, self.drive_wait_seq = True, None          # no word from the car: give up waiting
            return False
        if self.drive_seen and self.drive_state == 0:
            self.drive_wait_seq = None
            return False
        if not self.drive_seen and time.monotonic() > self.drive_start_by:
            self.drive_fail_reason = (f"the car never reported that it started the drive ({self.encoder_seq - self.drive_wait_seq} "
                                      f"readings since the command, all idle)")
            self.drive_failed, self.drive_wait_seq = True, None
            return False
        return True

    def path_run_plan(self, waypoints):
        """Drive from here through the waypoints clicked on the map (recorded, so it can be returned along)."""
        if not self._path_ready() or self.runner.active:
            return
        self._send("S")
        around = Dashboard._around_goal(self, (self.tracker.x, self.tracker.y), waypoints)
        if around is None:
            self.runner.status = "Run path: no way inside the work area"
            return
        steps = plan_steps(around)
        if not steps:
            self.runner.status = "Click waypoints on the map first"
            return
        self.tracker.recording, self.tracker.phase = True, "out"
        self.runner.start(steps, "Run path", time.monotonic(), path=True)

    def path_abort(self):
        self.runner.abort("aborted by you")
        self.drive_wait_seq = None          # the S below also ends a drive the car is running by itself
        self._send("S")

    def path_clear(self):
        if self.collect_window is not None and self.collect_window.active:
            self.collect_window.stop()                  # the place it would drive back to is about to be forgotten
        self.runner.abort("path cleared")
        goal, sim, here = getattr(self, "goal", None), getattr(self, "sim", None), None
        in_arena = bool(getattr(self, "arena_on", False) and getattr(getattr(self, "arena_site", None), "shown", False))
        if sim is not None:
            if in_arena:
                sim.x = sim.y = sim.h = sim._yaw_zero = 0.0
                sim.touched = sim.left_area = False
            else:
                here = (sim.x, sim.y, sim.h)                # the pretend floor, goal and all, keeps to the map
                sim.rebase()
            self._yaw_resync = True
        elif goal is not None:
            here = (self.tracker.x, self.tracker.y, self.tracker.heading)
        self.tracker.recording = True
        self.tracker.reset()
        if self.collect_window is not None:
            self.collect_window._run_cm = None
            self.collect_window._start_total_cm = 0.0
            self.collect_window.temporary = []
            self.collect_window.point_states = {}
        if getattr(self, "work_area", None) is not None:          # the car stands at the start of the area again
            self.work_area = None
            self.set_work_area(*self.area_settings)
        if goal is not None and here is not None:       # a place on the floor: it stays where it is
            self.set_goal(Goal(*in_frame((goal.x, goal.y), here), goal.radius))
        if getattr(self, "arena_on", False):                    # in an arena: the car stands at its start again
            self.apply_arena()
        if self.path_window is not None:
            self.path_window.refresh(force=True)

    def apply_path_settings(self, **values):
        """Take new path settings (from the Path map's boxes), keep them, and tell the car which wheel to trust."""
        self.path_settings = self.path_settings.changed(**values)
        try:
            save_settings(self.path_settings_file, self.path_settings)
        except OSError:
            pass
        self._send_wheel_rule()

    def _send_count_idle(self):
        """The car ignores pulses while its motors are off, unless told to count them (K1)."""
        self._send(f"K{int(self.count_idle_var.get())}")

    def _send_wheel_rule(self):
        self._send(self.path_settings.wheel_command())

    def _runner_finished(self, ok):
        if not ok:
            self.drive_wait_seq = None       # the stop that came with the abort ended any drive of the car's own
        self.runner_ok = ok
        self.tracker.recording, self.tracker.phase = True, "out"
        if ok and self.runner.label == "Return":
            self.tracker.corners = [(self.tracker.x, self.tracker.y)]   # back home: nothing left to undo

    def path_test_drive(self):
        """Drive straight for TEST_DRIVE_S, then ask how far the car really went to calibrate cm/s."""
        if not self._path_ready() or self.runner.active:
            return
        speed = int(self.car_speed.get())
        self.runner.status = f"Test drive: {TEST_DRIVE_S:.0f} s at {speed}% ... measure how far it goes"
        self._send("U")
        self.root.after(int(TEST_DRIVE_S * 1000), lambda: self._finish_test_drive(speed))

    def _finish_test_drive(self, speed):
        self._send("S")
        parent = self.path_window.win if self.path_window else self.root
        measured = simpledialog.askfloat("Calibrate", "How far did the car really move (cm)?", parent=parent,
                                         minvalue=1, maxvalue=2000)
        if measured:
            self.tracker.cm_per_s_100 = measured / TEST_DRIVE_S / (speed / 100.0)
            try:
                save_speed(self.speed_file, self.tracker.cm_per_s_100)           # kept: it is the same after a restart
            except OSError:
                pass
            if self.path_window:
                self.path_window.speed_var.set(f"{self.tracker.cm_per_s_100:.1f}")
            self.runner.status = f"Calibrated: {self.tracker.cm_per_s_100:.1f} cm/s at 100%"
        else:
            self.runner.status = "Calibration cancelled"
        self.path_clear()                  # the test drive isn't part of any real path

    # ---- wheel speed (one slider for all wheels) ----------------------
    def _speed_changed(self, value):
        self.car_speed_var.set(f"{int(float(value))}%")
        if self.speed_dragging:
            self._send_speed_throttled()

    def _send_speed(self):
        pct = int(self.car_speed.get())
        if self.hand_slowed:                                # near an obstacle the slider cannot go past the limit
            pct = min(pct, HAND_SLOW_PCT)
        self._send(f"P{pct}")

    def _turn_speed_changed(self, value):
        self.car_turn_var.set(f"{int(float(value))}%")
        if self.turn_dragging:
            self._send_turn_speed_throttled()

    def _send_turn_speed(self):
        self._send(f"Q{int(self.car_turn.get())}")

    def _send_turn_speed_throttled(self):
        if self.pending_turn is not None:
            return
        wait = SERVO_SEND_INTERVAL - (time.monotonic() - self.last_turn_send)
        if wait <= 0:
            self.last_turn_send = time.monotonic()
            self._send_turn_speed()
        else:
            self.pending_turn = self.root.after(int(wait * 1000) + 1, self._flush_turn_speed)

    def _flush_turn_speed(self):
        self.pending_turn = None
        self.last_turn_send = time.monotonic()
        self._send_turn_speed()

    def _turn_speed_released(self):
        self.turn_dragging = False
        if self.pending_turn is not None:
            self.root.after_cancel(self.pending_turn)
            self.pending_turn = None
        self._send_turn_speed()

    def _elbow_bypass_toggled(self):
        """The 'Bypass elbow limit' checkbox. Turning the limit off asks first; turning it back on needs no question."""
        if self.elbow_bypass_var.get():
            if not messagebox.askokcancel(
                    "Bypass the elbow limit",
                    "Turn the shoulder-dependent elbow limit OFF?\n\nOnly the servo's own range (80-180°) will stay. The elbow "
                    "can break if it goes outside the measured window for the shoulder's angle.\n\nThe limit switches itself "
                    "back on whenever the dashboard reconnects or the car restarts.", parent=self.root, icon="warning"):
                self.elbow_bypass_var.set(False)
                return
            self._send("B1")
        else:
            self._send("B0")

    def _reset_elbow_bypass(self):
        """After every (re)connect the limit is on again: the car forgets the bypass when it restarts, and the checkbox must agree."""
        self.elbow_bypass_var.set(False)
        self._send("B0")

    def _send_guard(self):
        """Send the overload guard switch and its two thresholds (the stop level is kept above the slow-down level)."""
        slow = int(self.sag_slow.get())
        stop = max(int(self.sag_stop.get()), slow + 50)
        self._send("O1" if self.guard_on_var.get() else "O0")
        self._send(f"T{slow} {stop}")

    def _reset_sag_peak(self):
        self.sag_peak = [0.0, 0.0]

    def _send_straight(self):
        mode = (1 if self.gyro_assist_var.get() else 0) | (2 if self.enc_assist_var.get() else 0)
        self._send(f"G{mode}")

    def _send_speed_throttled(self):
        if self.pending_speed is not None:
            return
        wait = SERVO_SEND_INTERVAL - (time.monotonic() - self.last_speed_send)
        if wait <= 0:
            self.last_speed_send = time.monotonic()
            self._send_speed()
        else:
            self.pending_speed = self.root.after(int(wait * 1000) + 1, self._flush_speed)

    def _flush_speed(self):
        self.pending_speed = None
        self.last_speed_send = time.monotonic()
        self._send_speed()

    def _speed_released(self):
        self.speed_dragging = False
        if self.pending_speed is not None:
            self.root.after_cancel(self.pending_speed)
            self.pending_speed = None
        self._send_speed()

    # ---- servos -------------------------------------------------------
    def _slider_changed(self, index, value):
        self.servo_values[index].set(f"{int(float(value))}°")
        if index == 2:
            self._draw_elbow_zones()                  # the elbow's limits depend on the shoulder
            if getattr(self, "dist_from", None) is not None:
                self._show_front()                    # ... and which sensor says the distance ahead
        if index in self.dragging:
            self._send_servo_throttled(index)

    def _range_changed(self, index, lo, hi, var):
        var.set(f"{lo}°–{hi}°")
        scale = self.servo_scales[index]
        scale.configure(from_=lo, to=hi)
        value = int(scale.get())
        if value < lo or value > hi:          # the servo was outside the new range: bring it to the nearest end
            scale.set(min(max(value, lo), hi))
            self._send_servo(index)
        if index in (1, 2):
            self.root.after_idle(self._draw_elbow_zones)  # once the slider has taken its new ends

    def _send_servo_throttled(self, index):
        if index in self.pending_servo_send:
            return
        wait = SERVO_SEND_INTERVAL - (time.monotonic() - self.last_servo_send.get(index, 0))
        if wait <= 0:
            self.last_servo_send[index] = time.monotonic()
            self._send_servo(index)
        else:
            self.pending_servo_send[index] = self.root.after(int(wait * 1000) + 1, lambda: self._flush_servo(index))

    def _flush_servo(self, index):
        self.pending_servo_send.pop(index, None)
        self.last_servo_send[index] = time.monotonic()
        self._send_servo(index)

    def _servo_released(self, index):
        self.dragging.discard(index)
        pending = self.pending_servo_send.pop(index, None)
        if pending is not None:
            self.root.after_cancel(pending)
        self._send_servo(index)

    def _servo_speed_changed(self, index, value, var):
        var.set(f"{int(float(value))}°/s")
        # the car only learns a servo's speed together with an angle command, so send the current target again with the new
        # speed: a servo that is on its way changes speed at once instead of keeping the old one until the next move
        if index in self.servo_commanded and not self._applying_servo:
            self._send_servo_throttled(index)

    def _send_servo(self, index):
        self.send_servo_command(index, int(self.servo_scales[index].get()), int(self.speed_scales[index].get()))

    def send_servo_command(self, index, angle, speed):
        """Move servo `index` to `angle` at `speed` deg/s the way the sliders do (the Moves player uses this too). The sliders
        follow, so what you see, and what 'Add arm pose' captures, is where the arm was sent."""
        warmup = getattr(self, "warmup", None)
        if index == 0 and warmup is not None and warmup.active and angle != warmup.gripper.sent_angle:
            warmup.stop("stopped: the gripper was moved")          # by the slider, a move or Collect
            Dashboard._show_warmup(self)
        self._applying_servo = True
        try:
            self.servo_scales[index].set(angle)
            self.speed_scales[index].set(speed)
        finally:
            self._applying_servo = False
        last = None
        if self.connected.is_set() and index not in self.servo_commanded:
            # first command to this servo since the car (re)started: it is idle, so tell it where the arm was left first,
            # and it glides from there at the set speed instead of snapping to the target
            self.servo_commanded.add(index)
            last = self.last_angles.get(str(index))
        for command in servo_commands(index, angle, speed, last):
            self._send(command)
        if self.connected.is_set():
            self.last_angles[str(index)] = angle
            self._schedule_servo_memory_save()

    def _load_servo_memory(self):
        try:
            data = json.loads(SERVO_MEMORY_FILE.read_text())
            return {str(k): int(v) for k, v in data.items() if str(k) in "0123"}
        except Exception:
            return {}

    def _schedule_servo_memory_save(self):
        if self.memory_save_job is None:
            self.memory_save_job = self.root.after(800, self._save_servo_memory)

    def _save_servo_memory(self):
        self.memory_save_job = None
        try:
            SERVO_MEMORY_FILE.write_text(json.dumps(self.last_angles))
        except Exception:
            pass

    # ---- gripper warm-up ---------------------------------------------
    def _build_warmup(self, parent):
        """The warm-up button, the pause between two of its moves in seconds, and how many rounds (0 = until pressed again),
        kept small: "Warm-up [1] s \u00d7 [0] 0=\u221e"."""
        self.warmup = GripperWarmup(DashboardGripper(self), SERVO_CLOSED_ANGLES[0], SERVO_OPEN_ANGLES[0])
        self.warmup_wait_var = tk.StringVar(value="1")
        self.warmup_times_var = tk.StringVar(value="0")
        self.warmup_button = self._button(parent, "Warm-up", self._toggle_warmup)
        self.warmup_button.pack(side="left", padx=(16, 0))
        for variable, high, step, after in ((self.warmup_wait_var, WARMUP_MAX_WAIT_S, 0.5, "s \u00d7"),
                                            (self.warmup_times_var, WARMUP_MAX_TIMES, 1, "0=\u221e")):
            start = variable.get()
            tk.Spinbox(parent, from_=0, to=high, increment=step, textvariable=variable, width=3, bg=CARD_HI, fg=TEXT,
                       insertbackground=TEXT, buttonbackground=CARD_HI, relief="flat", font=(FONT, 9)).pack(side="left", padx=(4, 0))
            variable.set(start)                                     # the Spinbox puts its own lowest value in
            tk.Label(parent, text=after, bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(2, 0))

    def _gripper_in_use(self):
        """Collect or a move is playing: the gripper is theirs."""
        collect, moves = self.collect_window, self.moves_window
        return bool((collect is not None and collect.active) or (moves is not None and moves.player.active))

    def _toggle_warmup(self):
        """The warm-up button: start it, or stop the one that is running."""
        if self.warmup.active:
            self.warmup.stop("stopped by you")
        else:
            try:
                wait = float(self.warmup_wait_var.get().strip().replace(",", "."))
            except ValueError:
                wait = -1.0
            times = self.warmup_times_var.get().strip()
            if not (0 <= wait <= WARMUP_MAX_WAIT_S and times.isdigit() and int(times) <= WARMUP_MAX_TIMES):
                self.warmup_wait_var.set("1")                       # back to something that works
                self.warmup_times_var.set("0")
            elif not Dashboard._gripper_in_use(self):
                self.warmup.start(time.monotonic(), wait, int(times))
        Dashboard._show_warmup(self)

    def _show_warmup(self):
        text = f"Stop \u00b7 {self.warmup.rounds}" if self.warmup.active else "Warm-up"
        if self.warmup_button.cget("text") != text:
            self.warmup_button.configure(text=text)

    def _warmup_tick(self, now):
        if not self.warmup.active:
            return
        if Dashboard._gripper_in_use(self):
            self.warmup.stop("stopped: Collect or a move took over")
        self.warmup.tick(now)
        Dashboard._show_warmup(self)

    def _gripper_to_end(self, end):
        """The gripper's Open / Close buttons: to the lowest ("from" = open) or highest ("to" = closed) value its slider
        allows, at the speed its speed slider shows."""
        warmup = getattr(self, "warmup", None)
        if warmup is not None and warmup.active:
            warmup.stop("stopped: a gripper button was pressed")
            Dashboard._show_warmup(self)
        scale = self.servo_scales[0]
        scale.set(int(float(scale.cget(end))))
        self._send_servo(0)

    def _set_default_servos(self):
        self._set_pose(SERVO_DEFAULT_ANGLES)

    def _set_closed_servos(self):
        self._set_pose(SERVO_CLOSED_ANGLES)

    def _set_open_servos(self):
        self._set_pose(SERVO_OPEN_ANGLES)

    def _set_pose(self, angles):
        """Move the sliders, and with them the servos, to these angles at the speeds the speed sliders show."""
        warmup = getattr(self, "warmup", None)
        if warmup is not None and warmup.active:
            warmup.stop("stopped: a pose button was pressed")
            Dashboard._show_warmup(self)
        for index, scale in enumerate(self.servo_scales):
            scale.set(angles[index])
            self._send_servo(index)

    # ---- keyboard / shutdown -----------------------------------------
    def _on_key_press(self, event):
        if event.keysym == "Escape":
            self._close()
            return
        key = event.keysym.lower()
        cmd = {"up": "U", "down": "D", "left": "L", "right": "R", "w": "U", "s": "D", "a": "L", "d": "R"}.get(key)
        if cmd and self.active_key != key:  # ignore auto-repeat while held
            self.active_key = key
            self._send(cmd)

    def _on_key_release(self, event):
        key = event.keysym.lower()
        if key == self.active_key:
            self.active_key = None
            self._send("S")

    def _close(self):
        if self.closing:
            return
        self.closing = True
        self._send("S")
        self._save_servo_memory()
        self.root.withdraw()            # the window disappears at once; the car link is closed properly in the background
        self.stop_recording()           # the recording's notes (frame count, rotation) are written
        self.mpu_log.close()
        self.stop_event.set()
        self.camera.stop_event.set()
        self.detector.stop_event.set()
        if self.collect_window is not None:
            self.collect_window.close()     # stops a collect run
        if self.moves_window is not None:
            self.moves_window.close()       # stops a move that is playing
        if self.pulse_window is not None:
            self.pulse_window.close()       # lets go of the car's COM port
        # The Bluetooth thread is a daemon thread: if the program exits now it is killed before it can disconnect, and the car
        # goes on believing it is connected (and does not advertise) until the link times out about 10 s later - which is why
        # the next start could not find it. So wait (up to 5 s) for the thread to say goodbye to the car.
        ble = getattr(self, "ble_thread", None)
        if ble is not None and ble.is_alive():
            ble.join(timeout=5)
        try:
            self.root.destroy()
        except tk.TclError:
            pass


def main():
    root = tk.Tk()
    clock = None
    if "--sim" in sys.argv:          # the simulation's time can run faster: whatever asks for the time gets its clock's
        clock = SimClock(time.monotonic)
        time.monotonic = clock.monotonic
    app = Dashboard(root, clock)
    # Ctrl+C would otherwise raise KeyboardInterrupt inside whatever Tk callback is running (a mess in the terminal, and the window
    # stays open). Just note it: _pump closes the dashboard properly within 30 ms.
    signal.signal(signal.SIGINT, lambda *args: setattr(app, "interrupted", True))
    root.mainloop()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
