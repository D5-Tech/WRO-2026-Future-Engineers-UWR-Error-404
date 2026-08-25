#!/usr/bin/env python3
# =============================================================================
#  D5 TECH  -  WRO 2026 FUTURE ENGINEERS  -  OBSTACLE CHALLENGE (ROUND 2)
#  wro2026_obstacle_pi.py        RASPBERRY PI 5 (8 GB)  -  MASTER BRAIN
# =============================================================================
#
#  ROLE SPLIT
#  ----------
#  Raspberry Pi 5  (this file)  = PERCEPTION + STRATEGY + MISSION STATE MACHINE
#      - camera: red / green pillars, magenta parking lot, orange / blue floor
#        lines, black wall free-space profile
#      - decides WHERE in the 1000 mm corridor the car must be (lateral target)
#      - decides WHEN a corner turn is allowed, counts laps, plans the park
#
#  Teensy 4.1      (separate file) = REAL-TIME CONTROL
#      - 3x HC-SR04 (L / F / R), MPU6050 yaw, N25 encoder, MG90S servo, MDD3A
#      - runs the fast wall-centring PD, the RPM closed loop and the IMU 90 deg
#        corner turn, and executes odometry maneuvers for parking
#
#  LINK = plain USB CDC (Teensy native USB, /dev/ttyACM0). NOT UART Rx/Tx.
#  Baud is ignored by native USB but pyserial still needs a number.
#
# =============================================================================
#  >>>>>>>>>>>>>>  SERIAL PROTOCOL  -  READ THIS FIRST  <<<<<<<<<<<<<<
# =============================================================================
#  Every line is ASCII, starts with '$', ends with '*HH\n' where HH is the
#  8-bit XOR of every character between '$' and '*', printed as 2 hex digits.
#  Both sides ignore any line with a bad checksum. Lines are <= 96 chars.
#
#  ---------------------------------------------------------------------------
#  A)  WHAT THE RASPBERRY PI SENDS  (Pi -> Teensy)
#  ---------------------------------------------------------------------------
#
#  1) RUN CONTROL
#       $R,1*HH      arm  -> Teensy leaves WAIT_ARM and starts driving
#       $R,0*HH      stop -> Teensy coasts, re-zeroes every per-run latch
#       $Z*HH        soft reset of run state (same as stop, stays disarmed)
#
#  2) DRIVE COMMAND  -  sent continuously at 30..50 Hz, this is the main one
#       $D,<mode>,<offset>,<steer>,<speed>,<flags>*HH
#
#       mode    0 = IDLE        hold still
#               1 = LANE        normal lane keeping, centre of corridor
#               2 = AVOID       a pillar is being obeyed, follow <offset> hard
#               3 = PARK        parking phase, low speed, tight control
#               4 = FINISH      mission complete, coast to a stop
#
#       offset  TARGET LATERAL POSITION inside the corridor, in mm,
#               measured from the corridor CENTRELINE, positive = RIGHT.
#               Range -400 .. +400. Corridor is 1000 mm wide, so +/-400 is
#               already hugging a wall. Teensy converts this to a wall error:
#                   want_right_mm = 500 - offset
#                   err = want_right_mm - RIGHT_ultrasonic_mm
#               and feeds its existing PD steering with that error.
#
#       steer   STEER FEED-FORWARD, -1000 .. +1000, positive = steer RIGHT.
#               Vision adds this on top of the wall PD for fast reactions
#               (a pillar closer than ~40 cm, or a corner cut). Teensy maps
#               it to servo counts: servo = centre + steer/1000 * halfrange.
#
#       speed   SPEED CAP in percent of the round's max speed, 0..100.
#               Teensy never exceeds it, but may go slower on its own
#               (corner approach, front obstacle, stall protection).
#
#       flags   bitfield, decimal integer
#               bit0  1   ALLOW_CORNER   Teensy may commit to a 90 deg turn
#               bit1  2   SLOW_ZONE      something ahead, be gentle
#               bit2  4   PILLAR_LEFT    obstacle close on the left, do not
#                                        drift left whatever the walls say
#               bit3  8   PILLAR_RIGHT   same on the right
#               bit4  16  LAST_LAP       3rd lap, plan for the finish
#               bit5  32  HOLD_HEADING   ignore walls, hold IMU heading only
#                                        (used when both walls are unreliable,
#                                         e.g. beside the parking lot)
#
#  3) MANEUVER  -  odometry move, used for parallel parking and recovery
#       $M,<id>,<dist_mm>,<steer>,<speed>*HH
#            id       1..255, echoed back when finished
#            dist_mm  signed, NEGATIVE = reverse
#            steer    -1000..+1000 held for the whole move
#            speed    0..100 percent
#
#  4) TURN BY ANGLE  -  IMU closed loop, used for the corner and for recovery
#       $A,<id>,<ddeg>,<steer>,<speed>*HH
#            ddeg     signed change in yaw, e.g. -90 = 90 deg to the left
#
#  5) ABORT / PING
#       $X*HH        abort any running maneuver, return to $D control
#       $P*HH        ping, Teensy answers $E,PONG
#
#  ---------------------------------------------------------------------------
#  B)  WHAT THE RASPBERRY PI RECEIVES  (Teensy -> Pi)
#  ---------------------------------------------------------------------------
#
#  1) TELEMETRY  -  50 Hz, fixed field order
#       $T,<st>,<corners>,<laps>,<yaw10>,<L>,<F>,<R>,<odo>,<rpm>,<srv>,
#          <mid>,<mst>*HH
#
#       st       0 WAIT_ARM  1 LANE  2 TURN  3 MANEUVER  4 FINISH  5 ERROR
#       corners  90 deg turns completed since arming (12 = three laps)
#       laps     corners / 4
#       yaw10    yaw in deci-degrees, -1800..1800
#       L,F,R    ultrasonic distances in mm (2500 = no echo / out of range)
#       odo      encoder distance in mm since arming
#       rpm      current motor RPM
#       srv      current servo microsecond-equivalent angle (25..125)
#       mid      id of the maneuver currently loaded, 0 = none
#       mst      0 idle  1 running  2 done  3 aborted
#
#  2) EVENTS  -  one shot, human readable
#       $E,READY*HH          boot finished, gyro calibrated, waiting for $R,1
#       $E,ARMED*HH          $R,1 accepted
#       $E,STOPPED*HH        $R,0 accepted
#       $E,TURN,<dir>*HH     corner turn started, dir -1 left / +1 right
#       $E,CORNER,<n>*HH     corner n finished
#       $E,MDONE,<id>*HH     maneuver id finished
#       $E,MFAIL,<id>*HH     maneuver id aborted
#       $E,ESTOP,<why>*HH    failsafe (IMU timeout, ultrasonic timeout, stall)
#       $E,PONG*HH
#
#  The Pi treats telemetry as the truth for L / F / R / yaw / odometry and
#  fuses it with vision. If telemetry stops for 300 ms the Pi sends $R,0.
#
# =============================================================================
#  RULES THIS CODE IMPLEMENTS  (WRO 2026 FE General Rules, Jan 15 2026)
# =============================================================================
#   - Obstacle round: 3 laps, corridor always 1000 mm (+/- 10 mm)
#   - RED pillar   -> the car must keep to the RIGHT side of the lane
#                     (the pillar ends up on the car's LEFT)
#   - GREEN pillar -> the car must keep to the LEFT side of the lane
#                     (the pillar ends up on the car's RIGHT)
#   - Pillars are 50 x 50 x 100 mm, red RGB(238,39,55), green RGB(68,214,44)
#   - Up to 7 red and 7 green per round
#   - Pillars must not be moved out of their 85 mm circle -> we never touch
#   - Signs only have to be obeyed on the 3 official laps. On the way to the
#     parking lot they may be passed on either side (still must not be moved)
#   - Parking lot is in the START section, 200 mm wide, length = 1.5 * car
#     length (255 mm car -> 382 mm slot), limited by two magenta
#     200 x 20 x 100 mm blocks. Touching them ends the round -> hard no-go
#   - Round time 3 minutes
#   - Direction (CW / CCW) is random, decided by the coin toss, so we detect
#     it at runtime from the first corner and cross-check with the orange /
#     blue floor lines
# =============================================================================
#
#  USAGE
#    Bench, laptop or Pi with a window:
#        python3 wro2026_obstacle_pi.py --gui
#    On the car (systemd, headless, button start):
#        python3 wro2026_obstacle_pi.py --port /dev/ttyACM0 --button 17
#    Vision only, no Teensy attached:
#        python3 wro2026_obstacle_pi.py --gui --no-serial
#
#  KEYS (with --gui)
#    q quit   space arm/disarm   r reset tracks   m masks   p panel
#    [ ] colour gate loose/tight     - = distance trim     w wall mask
# =============================================================================

import argparse
import math
import os
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

# =============================================================================
#  SECTION 1 - VEHICLE, FIELD AND CAMERA CONSTANTS
# =============================================================================

# ---- car (measured on the D5 TECH build) -----------------------------------
CAR_LEN_MM = 255.0
CAR_WID_MM = 126.0
WHEELBASE_MM = 170.0

# ---- field (from the rule book) --------------------------------------------
CORRIDOR_MM = 1000.0          # obstacle round is always the wide corridor
HALF_CORRIDOR = CORRIDOR_MM / 2.0
PILLAR_W_MM = 50.0
PILLAR_H_MM = 100.0
PILLAR_DIAG_MM = 70.7         # 50x50 seen corner on
PARK_SLOT_LEN_MM = 1.5 * CAR_LEN_MM      # 382 mm for our car
PARK_SLOT_WID_MM = 200.0
TOTAL_CORNERS = 12            # 3 laps x 4 corners
ROUND_TIME_S = 180.0

# ---- camera intrinsics, valid at 640 x 480, auto scaled below ---------------
FX, FY = 692.0, 646.0
CX, CY = 320.0, 240.0
BASE_W, BASE_H = 640.0, 480.0
CAM_HEIGHT_MM = 95.0          # lens height above the mat
CAM_PITCH_DEG = 12.0          # downward tilt, positive = looking down
DIST_SCALE = 1.00             # live trim with '-' and '='

# =============================================================================
#  SECTION 2 - COLOUR MODEL
#  HSV bands are deliberately wide. The narrow decision is made by a
#  lighting independent channel-difference vote (R-G / G-R / B-G etc), which
#  is what actually survives the hall lighting on competition day.
# =============================================================================
# Bench-calibrated on the actual competition camera (Logitech C920 @ 640x480)
# against real red/green pillars under hall lighting. Tighter S/V floors than
# before = fewer washed-out false positives; GREEN_HI's V cap (196, was 255)
# rejects the brightest specular highlights on the glossy pillar plastic.
# NOTE: GREEN_HI hue (136) overlaps the BLUE floor-line band (98-128) - this
# is caught downstream by the shape gates in detect_pillars() (a flat painted
# line fails the tall-narrow-rectangle / floor-anchor / solidity checks a
# standing pillar passes), not by colour alone. If a false green box ever
# appears directly on the blue line in testing, tighten this hue back down.
RED_1_LO = np.array([0,   100, 50], np.uint8)
RED_1_HI = np.array([10, 255, 255], np.uint8)
RED_2_LO = np.array([160, 100, 50], np.uint8)
RED_2_HI = np.array([180, 255, 255], np.uint8)
GREEN_LO = np.array([46,  61, 57], np.uint8)
GREEN_HI = np.array([136, 255, 196], np.uint8)
# magenta parking limiters RGB(255,0,255) -> hue ~150 in OpenCV 0..179
MAGENTA_LO = np.array([138, 70, 60], np.uint8)
MAGENTA_HI = np.array([172, 255, 255], np.uint8)
# floor lines: orange CMYK(0,60,100,0), blue CMYK(100,80,0,0)
ORANGE_LO = np.array([5, 110, 90], np.uint8)
ORANGE_HI = np.array([24, 255, 255], np.uint8)
BLUE_LO = np.array([98, 110, 55], np.uint8)
BLUE_HI = np.array([128, 255, 255], np.uint8)
# black walls: everything dark. V threshold, S kept loose for coloured bounce
WALL_V_MAX = 78

RG_MARGIN = 26                # channel-difference vote for red / green
# Specular/reflection kill: V>210 AND S<85 = bright near-white = floor reflection
# (was V>235,S<60 — too narrow, missed bright reflections on shiny white mat)
SPEC_V_MIN, SPEC_S_MAX = 210, 85
CORE_RATIO = 0.12             # fraction of a blob that must be "strong"

# ---- pillar shape gates, quoted at 640x480 and scaled by resolution ---------
MIN_AREA_640 = 800     # bench-calibrated minimum contour area, quoted at 640x480
MIN_W_640, MIN_H_640 = 10, 20
MIN_ASPECT, MAX_ASPECT = 0.16, 1.00
MIN_EXTENT   = 0.62           # tightened from 0.58: reflections have low fill
MIN_SOLIDITY = 0.82           # tightened from 0.80: reflections are blobby
MIN_CORNERS  = 4

# ---- reflection / floor-anchor gate (new) -----------------------------------
# The white WRO floor mat is searched in the lower FLOOR_SEARCH_FRAC of frame.
# A real pillar base sits AT or just above this floor line.
# A reflection lives BELOW it (mirror image extends downward).
FLOOR_SEARCH_FRAC  = 0.55    # search for white floor in bottom 45% of frame
FLOOR_MARGIN_PX    = 10      # real pillar base may be this many px above floor_y
REFLECT_MARGIN_PX  = 16      # reject blob whose base is > this many px below floor_y
# Vertical mass asymmetry: real pillar is roughly symmetric left/right.
# Reflections from angled specular surfaces are heavily one-sided.
MAX_PILLAR_ASYMMETRY = 0.65  # 0=perfect symmetry, 1=all on one side
# Top-strip saturation: top 20% of a real pillar is solid saturated colour.
# A reflection tapers to near-white (low S) at top.
MIN_TOP_SAT = 30              # mean S in top 20% rows of blob

EXPECT_RATIO = (PILLAR_DIAG_MM / PILLAR_H_MM) * (FX / FY)
FORCE_SPLIT_RATIO = EXPECT_RATIO * 1.25
STEP_T, VALLEY_T = 0.16, 0.38
SPLIT_MARGIN, SPLIT_ACCEPT, MAX_SPLIT_DEPTH = 0.22, 1.25, 2

# ---- tracking --------------------------------------------------------------
MATCH_DIST_640 = 80
MAX_MISSES, MIN_HITS = 8, 2
COAST_DRAW = 4
MATCH_IOU = 0.25
NMS_IOU = 0.50
ONE_EURO_MINCUT, ONE_EURO_BETA = 0.9, 0.35

COL = {"red": (40, 40, 235), "green": (60, 210, 60), "magenta": (200, 40, 200)}
KER3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
KER5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
FONT = cv2.FONT_HERSHEY_SIMPLEX

# =============================================================================
#  SECTION 3 - DRIVING STRATEGY TUNABLES
#  These are the numbers you will actually change at the competition table.
# =============================================================================

# --- how far away a pillar starts to matter ---------------------------------
PILLAR_ENGAGE_CM = 145.0      # start shaping the path
PILLAR_COMMIT_CM = 95.0       # path is now locked to this pillar
PILLAR_CLEAR_CM = 22.0        # pillar is beside us, stop obeying it
PILLAR_LATERAL_GATE_MM = 480.0  # ignore pillars further sideways than this

# --- how far to the side of a pillar we aim ---------------------------------
# geometry: half car (63) + half pillar (25) + safety (55) = 143 mm minimum
PASS_CLEAR_MM = 165.0         # nominal side clearance at the pillar
PASS_CLEAR_TIGHT_MM = 130.0   # used when the wall would otherwise be hit
WALL_KEEPOUT_MM = 150.0       # never target closer than this to a wall

# --- speed policy, percent of the round max ---------------------------------
SPEED_STRAIGHT = 100
SPEED_ENGAGED = 74            # a pillar is being shaped around
SPEED_COMMIT = 58             # locked on a close pillar
SPEED_CORNER = 46
SPEED_DOUBLE = 44             # two pillars needing opposite sides, back to back
SPEED_PARK_SEARCH = 34
SPEED_PARK = 22

# --- corner handling --------------------------------------------------------
CORNER_FRONT_CM = 78.0        # vision free-space that says "corner ahead"
CORNER_BLOCK_PILLAR_CM = 70.0  # a pillar this close blocks the turn commit
CORNER_MIN_GAP_MM = 450.0     # odometry gap before another corner is allowed

# --- steering feed forward --------------------------------------------------
K_STEER_FF = 1150.0           # per radian of required heading change
STEER_FF_LIMIT = 620          # clamp so the wall PD is never fully overridden
LOOKAHEAD_MIN_MM = 260.0

# --- lines / lap counting ---------------------------------------------------
LINE_ROI_TOP = 0.55           # only look at the bottom 45 % for floor lines
LINE_MIN_PIX = 260            # at proc resolution, scaled by area
LINE_REARM_MM = 400.0         # odometry gap before the same colour re-triggers

# --- parking ----------------------------------------------------------------
PARK_SEARCH_AFTER_CORNERS = 12
PARK_MARKER_MIN_PIX = 180
PARK_STANDOFF_MM = 235.0      # lateral gap from outer wall while sliding past
PARK_ENTRY_OVERSHOOT_MM = 205.0   # how far past the near marker to stop
PARK_REVERSE_1_MM = -190.0
PARK_REVERSE_2_MM = -160.0
PARK_NUDGE_MM = 55.0
PARK_STEER_1 = 1000
PARK_STEER_2 = -1000

# --- link -------------------------------------------------------------------
TELEM_TIMEOUT_S = 0.30
CMD_HZ = 40.0
NO_ECHO_MM = 2500


# =============================================================================
#  SECTION 4 - SMALL MATH HELPERS
# =============================================================================
def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap180(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def lerp(a, b, t):
    t = clamp(t, 0.0, 1.0)
    return a + (b - a) * t


class OneEuro:
    """Adaptive low pass. Kills jitter when still, stays fast when moving."""
    __slots__ = ("mincut", "beta", "dcut", "x", "dx", "t")

    def __init__(self, mincut=ONE_EURO_MINCUT, beta=ONE_EURO_BETA, dcut=1.0):
        self.mincut, self.beta, self.dcut = mincut, beta, dcut
        self.x, self.dx, self.t = None, 0.0, None

    @staticmethod
    def _a(cut, dt):
        tau = 1.0 / (2 * math.pi * cut)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.x is None:
            self.x, self.t = x, t
            return x
        dt = t - self.t if t > self.t else 1e-3
        self.t = t
        ad = self._a(self.dcut, dt)
        self.dx = ad * ((x - self.x) / dt) + (1 - ad) * self.dx
        a = self._a(self.mincut + self.beta * abs(self.dx), dt)
        self.x = a * x + (1 - a) * self.x
        return self.x


# =============================================================================
#  SECTION 5 - CAMERA
#  Picamera2 first (CSI cam on the Pi 5 is the fast path), V4L2 fallback for a
#  USB webcam or a laptop. Always returns the newest frame, never a queued one.
# =============================================================================
class Camera:
    def __init__(self, src, w, h, fps=60, mjpg=False, video=None, prefer_csi=True):
        self.kind = None
        self.frame = None
        self.seq = 0
        self.stop = False
        self.is_file = video is not None

        if self.is_file:
            self.cap = cv2.VideoCapture(video)
            self.kind = "file"
            ok, f = self.cap.read()
            self.frame = f
            return

        if prefer_csi:
            try:
                from picamera2 import Picamera2      # noqa
                self.pc = Picamera2()
                cfg = self.pc.create_video_configuration(
                    main={"size": (w, h), "format": "RGB888"},
                    controls={"FrameDurationLimits": (int(1e6 / fps),
                                                      int(1e6 / fps))},
                    buffer_count=4)
                self.pc.configure(cfg)
                self.pc.start()
                self.kind = "picamera2"
            except Exception:
                self.kind = None

        if self.kind is None:
            if sys.platform.startswith("win"):
                api = cv2.CAP_DSHOW
            else:
                api = cv2.CAP_V4L2 if hasattr(cv2, "CAP_V4L2") else cv2.CAP_ANY
            self.cap = cv2.VideoCapture(src, api)
            if not self.cap.isOpened():
                self.cap = cv2.VideoCapture(src)
            if mjpg:
                self.cap.set(cv2.CAP_PROP_FOURCC,
                             cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.kind = "v4l2"

        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()
        t0 = time.time()
        while self.frame is None and time.time() - t0 < 6.0:
            time.sleep(0.004)

    def _loop(self):
        if self.kind == "picamera2":
            while not self.stop:
                f = self.pc.capture_array()
                # Picamera2 "RGB888" hands back BGR ordered bytes for OpenCV
                self.frame = f
                self.seq += 1
        else:
            while not self.stop:
                if not self.cap.grab():
                    time.sleep(0.003)
                    continue
                ok, f = self.cap.retrieve()
                if ok:
                    self.frame = f
                    self.seq += 1

    def read(self):
        if self.is_file:
            ok, f = self.cap.read()
            if ok:
                self.seq += 1
            return ok, f
        return self.frame is not None, self.frame

    def release(self):
        self.stop = True
        time.sleep(0.06)
        if self.kind == "picamera2":
            try:
                self.pc.stop()
            except Exception:
                pass
        else:
            try:
                self.cap.release()
            except Exception:
                pass


# =============================================================================
#  SECTION 6 - SERIAL LINK TO THE TEENSY
# =============================================================================
def nmea(body):
    """Wrap a payload as $body*HH\\n with an XOR checksum."""
    chk = 0
    for ch in body:
        chk ^= ord(ch)
    return f"${body}*{chk:02X}\n"


def nmea_parse(line):
    """Return the payload of a valid $...*HH line, or None."""
    line = line.strip()
    if len(line) < 4 or line[0] != "$" or line[-3] != "*":
        return None
    body, hh = line[1:-3], line[-2:]
    chk = 0
    for ch in body:
        chk ^= ord(ch)
    try:
        if chk != int(hh, 16):
            return None
    except ValueError:
        return None
    return body


class Telemetry:
    """Latest known state of the Teensy."""
    __slots__ = ("state", "corners", "laps", "yaw", "left", "front", "right",
                 "odo", "rpm", "servo", "mid", "mstat", "t", "ok")

    def __init__(self):
        self.state = 0
        self.corners = 0
        self.laps = 0
        self.yaw = 0.0
        self.left = NO_ECHO_MM
        self.front = NO_ECHO_MM
        self.right = NO_ECHO_MM
        self.odo = 0.0
        self.rpm = 0.0
        self.servo = 75
        self.mid = 0
        self.mstat = 0
        self.t = 0.0
        self.ok = False


class Link:
    """Threaded reader + rate limited writer for the Teensy USB CDC link."""

    def __init__(self, port, baud=115200, enabled=True):
        self.enabled = enabled and port is not None
        self.ser = None
        self.tel = Telemetry()
        self.events = deque(maxlen=64)
        self.lock = threading.Lock()
        self.stop = False
        self._buf = b""
        self._done_ids = set()
        if not self.enabled:
            return
        import serial                       # imported only when really needed
        self.ser = serial.Serial(port, baud, timeout=0)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    # ---------------- receive ----------------
    def _loop(self):
        while not self.stop:
            try:
                n = self.ser.in_waiting
                data = self.ser.read(n if n else 1)
            except Exception:
                time.sleep(0.02)
                continue
            if not data:
                time.sleep(0.001)
                continue
            self._buf += data
            while b"\n" in self._buf:
                raw, self._buf = self._buf.split(b"\n", 1)
                try:
                    self._handle(raw.decode("ascii", "ignore"))
                except Exception:
                    pass
            if len(self._buf) > 512:
                self._buf = b""

    def _handle(self, line):
        body = nmea_parse(line)
        if body is None:
            return
        f = body.split(",")
        if f[0] == "T" and len(f) >= 13:
            t = self.tel
            with self.lock:
                t.state = int(f[1]); t.corners = int(f[2]); t.laps = int(f[3])
                t.yaw = int(f[4]) / 10.0
                t.left = float(f[5]); t.front = float(f[6]); t.right = float(f[7])
                t.odo = float(f[8]); t.rpm = float(f[9]); t.servo = int(f[10])
                t.mid = int(f[11]); t.mstat = int(f[12])
                t.t = time.time(); t.ok = True
        elif f[0] == "E":
            self.events.append(f[1:])
            if len(f) >= 3 and f[1] == "MDONE":
                with self.lock:
                    self._done_ids.add(int(f[2]))

    def maneuver_done(self, mid):
        with self.lock:
            return mid in self._done_ids

    def clear_maneuver(self, mid):
        with self.lock:
            self._done_ids.discard(mid)

    def alive(self):
        return (not self.enabled) or \
            (self.tel.ok and (time.time() - self.tel.t) < TELEM_TIMEOUT_S)

    # ---------------- transmit ----------------
    def _tx(self, body):
        if not self.enabled:
            return
        try:
            self.ser.write(nmea(body).encode("ascii"))
        except Exception:
            pass

    def run(self, on):
        self._tx(f"R,{1 if on else 0}")

    def reset(self):
        self._tx("Z")

    def abort(self):
        self._tx("X")

    def drive(self, mode, offset_mm, steer, speed, flags):
        self._tx("D,%d,%d,%d,%d,%d" % (
            int(mode), int(clamp(offset_mm, -400, 400)),
            int(clamp(steer, -1000, 1000)),
            int(clamp(speed, 0, 100)), int(flags)))

    def maneuver(self, mid, dist_mm, steer, speed):
        self._tx("M,%d,%d,%d,%d" % (int(mid), int(dist_mm),
                                    int(clamp(steer, -1000, 1000)),
                                    int(clamp(speed, 0, 100))))

    def turn(self, mid, ddeg, steer, speed):
        self._tx("A,%d,%d,%d,%d" % (int(mid), int(ddeg),
                                    int(clamp(steer, -1000, 1000)),
                                    int(clamp(speed, 0, 100))))

    def close(self):
        self.stop = True
        time.sleep(0.05)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass


# =============================================================================
#  SECTION 7 - PREPROCESSING
#  One 3-channel LUT grey-world white balance, refreshed every Nth frame.
#  No LAB conversion anywhere: the red / green decision uses raw channel
#  differences, which is ~4x cheaper and just as lighting independent.
# =============================================================================
class Preproc:
    def __init__(self, use_wb=True, refresh=8):
        self.use_wb = use_wb
        self.refresh = refresh
        self.n = 0
        self.gain = np.ones(3, np.float32)
        self.lut = np.tile(np.arange(256, dtype=np.uint8)[None, :, None],
                           (1, 1, 3))

    def _update_lut(self, bgr):
        m = cv2.mean(cv2.resize(bgr, (64, 48),
                                interpolation=cv2.INTER_NEAREST))[:3]
        k = (m[0] + m[1] + m[2]) / 3.0
        g = np.clip([k / (m[0] + 1e-6), k / (m[1] + 1e-6), k / (m[2] + 1e-6)],
                    0.6, 1.6).astype(np.float32)
        self.gain = 0.7 * self.gain + 0.3 * g
        ramp = np.arange(256, dtype=np.float32)
        lut = np.stack([np.clip(ramp * self.gain[i], 0, 255) for i in range(3)],
                       axis=-1).astype(np.uint8)
        self.lut = lut.reshape(1, 256, 3)

    def run(self, bgr):
        img = bgr
        if self.use_wb:
            if self.n % self.refresh == 0:
                self._update_lut(bgr)
            img = cv2.LUT(bgr, self.lut)
        self.n += 1
        img = cv2.GaussianBlur(img, (3, 3), 0)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        g, r = img[:, :, 1], img[:, :, 2]
        rg = cv2.subtract(r, g)             # red dominance
        gr = cv2.subtract(g, r)             # green dominance
        return img, hsv, rg, gr


def find_floor_row(hsv):
    """Locate the white WRO mat floor line in the image.

    Scans the bottom FLOOR_SEARCH_FRAC of the frame row by row.
    The floor = row with highest mean V (brightness) AND low mean S (saturation).
    Score = mean_V - mean_S  → white floor rows score very high.

    Returns the y-coordinate (in the proc-resolution frame) of the floor line.
    Falls back to 80% of frame height if no clear floor is found.
    Costs ~0.1 ms at 320x240.
    """
    H, W = hsv.shape[:2]
    top = int(H * FLOOR_SEARCH_FRAC)
    roi_v = hsv[top:, :, 2].astype(np.float32)   # brightness strip
    roi_s = hsv[top:, :, 1].astype(np.float32)   # saturation strip
    row_score = roi_v.mean(axis=1) - 0.6 * roi_s.mean(axis=1)
    best_local = int(np.argmax(row_score))
    floor_y = top + best_local
    # sanity: floor must be in the lower 40% of frame
    floor_y = max(floor_y, int(H * 0.55))
    return floor_y


def build_masks(hsv, rg, gr, gate):
    """Wide HSV bands + strong channel-difference evidence masks.

    Reflection suppression is three-layered:
      1. Specular kill: V>210 AND S<85 (near-white = floor reflection core)
      2. Halo kill:     dilate the spec mask by 2px before subtracting — kills
                        the coloured fringe that surrounds a reflection
      3. Pre-erosion:   erode each colour mask by 1px before morphology — strips
                        thin single-pixel reflection blobs but leaves solid pillars
    """
    s_off = 12 * gate
    r1 = RED_1_LO.copy(); r1[1] = max(20, int(RED_1_LO[1]) + s_off)
    r2 = RED_2_LO.copy(); r2[1] = max(20, int(RED_2_LO[1]) + s_off)
    gl = GREEN_LO.copy(); gl[1] = max(20, int(GREEN_LO[1]) + s_off)

    m_red = cv2.inRange(hsv, r1, RED_1_HI)
    cv2.bitwise_or(m_red, cv2.inRange(hsv, r2, RED_2_HI), dst=m_red)
    m_grn = cv2.inRange(hsv, gl, GREEN_HI)

    # build a dilated specular mask (catches reflection halos)
    spec_core = cv2.inRange(hsv, np.array([0, 0, SPEC_V_MIN], np.uint8),
                            np.array([180, SPEC_S_MAX, 255], np.uint8))
    spec = cv2.dilate(spec_core, KER3)          # 2px halo kill
    spec_inv = cv2.bitwise_not(spec)
    cv2.bitwise_and(m_red, spec_inv, dst=m_red)
    cv2.bitwise_and(m_grn, spec_inv, dst=m_grn)

    thr = max(8, RG_MARGIN + 5 * gate)
    s_red = cv2.bitwise_and(m_red, cv2.compare(rg, thr, cv2.CMP_GT))
    s_grn = cv2.bitwise_and(m_grn, cv2.compare(gr, thr, cv2.CMP_GT))

    for m in (m_red, m_grn):
        cv2.erode(m, KER3, dst=m)              # strip thin reflection blobs
        cv2.morphologyEx(m, cv2.MORPH_OPEN,  KER3, dst=m)
        cv2.morphologyEx(m, cv2.MORPH_CLOSE, KER5, dst=m)
    return m_red, m_grn, s_red, s_grn


# Wall kernel sizes (bigger than pillar kernels to merge fragmented wall chunks)
_KER_WALL_CLOSE = cv2.getStructuringElement(cv2.MORPH_RECT, (15, 7))
_KER_WALL_OPEN  = cv2.getStructuringElement(cv2.MORPH_RECT, (5,  3))


def build_wall_mask(hsv):
    """Build a clean black-wall binary mask.

    Four-stage design:
      1. Global adaptive V threshold — scales with FRAME brightness so it
         works under dim gym lights AND bright outdoor light. We compute the
         20th percentile of V across the frame and set
         threshold = clip(perc20 * 1.6, 40, 110). This auto-adjusts per frame.
      2. Local adaptive V threshold  — a large-window adaptive threshold that
         catches gradients WITHIN the same physical wall (one edge lit
         brighter, the other in shadow — "light black" vs "dark black" on
         the same panel). Step 1 alone is a single frame-wide number and
         misses this; step 2 re-thresholds every pixel against its own
         neighbourhood instead. The two are OR-ed together.
      3. Saturation gate — S < 70: coloured corner lines (orange S>100,
         blue S>90) and the red/green pillars are always more saturated
         than a true black/grey wall surface, so this keeps them OUT of the
         wall mask (this is the "line masking" — a line under the adaptive
         threshold never gets counted as wall).
      4. Shape filter — keep only contours where width > height (the WRO
         black wall is a wide horizontal strip, never a tall rectangle —
         the opposite orientation of a pillar). Minimum area gate too.

    Returns a uint8 binary mask (255=black wall, 0=everything else).
    Runs in well under 1 ms at 320x240 on a Pi 5 (adaptiveThreshold is one
    optimised OpenCV call).
    """
    H, W = hsv.shape[:2]
    v = hsv[:, :, 2]
    s = hsv[:, :, 1]

    # ---- step 1: global adaptive V threshold ----------------------------------
    perc20 = float(np.percentile(v, 20))           # 20th percentile = dark region
    v_thresh = int(np.clip(perc20 * 1.6, 40, 110)) # scale up, clamp to [40,110]
    wall_global = cv2.compare(v, v_thresh, cv2.CMP_LT)

    # ---- step 2: local adaptive V threshold (within-frame gradients) ---------
    blk = 41 if min(H, W) >= 160 else 21
    if blk % 2 == 0:
        blk += 1
    wall_local = cv2.adaptiveThreshold(v, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                       cv2.THRESH_BINARY_INV, blk, 8)
    wall_v = cv2.bitwise_or(wall_global, wall_local)

    # ---- step 3: colour gate --------------------------------------------------
    wall_s = cv2.compare(s, 70, cv2.CMP_LT)         # <70 = not a coloured line
    raw = cv2.bitwise_and(wall_v, wall_s)

    # ---- step 4: morphology — close first (merge fragments), then open (noise)
    cv2.morphologyEx(raw, cv2.MORPH_CLOSE, _KER_WALL_CLOSE, dst=raw)
    cv2.morphologyEx(raw, cv2.MORPH_OPEN,  _KER_WALL_OPEN,  dst=raw)

    # ---- step 5: shape filter — keep wide rectangles only ---------------------
    min_area = max(200, (W * H) // 200)            # ~0.5% of frame
    cnts, _ = cv2.findContours(raw, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    clean = np.zeros_like(raw)
    for c in cnts:
        if cv2.contourArea(c) < min_area:
            continue
        bx, by, bw, bh = cv2.boundingRect(c)
        if bw > bh:                                 # must be wider than tall
            cv2.rectangle(clean, (bx, by), (bx + bw, by + bh), 255, -1)
    return clean



#  SECTION 8 - SAME COLOUR SPLITTER
#  Two pillars of the same colour, one behind the other, merge into one blob.
#  Passing the merged blob on one side is a guaranteed rule violation, so the
#  splitter is not optional. Three independent cues: bottom-edge step (the
#  nearer pillar's base sits lower), top-edge step, column-projection valley.
# =============================================================================
def smooth1d(a, k):
    if k < 3:
        return a.astype(np.float32)
    return np.convolve(a.astype(np.float32), np.ones(k, np.float32) / k, "same")


def find_split_column(sub, min_w):
    h, w = sub.shape
    if w < 2 * min_w:
        return None, 0.0
    b = sub > 0
    cols = b.sum(axis=0).astype(np.float32)
    present = cols > 0
    if int(present.sum()) < 2 * min_w:
        return None, 0.0
    top = np.argmax(b, axis=0).astype(np.float32)
    bot = (h - 1 - np.argmax(b[::-1], axis=0)).astype(np.float32)
    top[~present], bot[~present] = top[present].mean(), bot[present].mean()

    k = max(3, w // 10)
    cs, ts, bs = smooth1d(cols, k), smooth1d(top, k), smooth1d(bot, k)
    step = np.maximum(np.abs(np.roll(bs, -k) - np.roll(bs, k)),
                      np.abs(np.roll(ts, -k) - np.roll(ts, k))) / float(h)
    valley = 1.0 - cs / (np.median(cs[present]) + 1e-6)
    score = np.clip(step / STEP_T, 0, 3) + np.clip(valley / VALLEY_T, 0, 3)

    m = int(max(min_w, SPLIT_MARGIN * w))
    if w - 2 * m < 1:
        return None, 0.0
    score[:max(m, k + 1)] = 0
    score[w - max(m, k + 1):] = 0
    x = int(np.argmax(score))
    return (x, float(score[x])) if score[x] > 0 else (None, 0.0)


def part_valid(mask, cfg):
    if np.count_nonzero(mask) < cfg["min_area"]:
        return False
    ys, xs = np.nonzero(mask)
    w = xs.max() - xs.min() + 1
    h = ys.max() - ys.min() + 1
    if w < cfg["min_w"] or h < cfg["min_h"]:
        return False
    return MIN_ASPECT <= w / float(h) <= MAX_ASPECT


def split_blob(sub, x0, y0, cfg, depth=0):
    ys, xs = np.nonzero(sub)
    if len(xs) == 0:
        return []
    bw = xs.max() - xs.min() + 1
    bh = ys.max() - ys.min() + 1
    too_wide = (bw / float(bh) if bh else 99.0) > FORCE_SPLIT_RATIO
    x, sc = find_split_column(sub, cfg["min_w"])
    if not (depth < MAX_SPLIT_DEPTH and x is not None and
            (sc > SPLIT_ACCEPT or (too_wide and sc > 0.55))):
        return [(sub, x0, y0, False, False)]
    left, right = sub[:, :x].copy(), sub[:, x:].copy()
    if not (part_valid(left, cfg) and part_valid(right, cfg)):
        return [(sub, x0, y0, False, False)]
    out = []
    for part, ox, cl, cr in ((left, x0, False, True),
                             (right, x0 + x, True, False)):
        for m, mx, my, tl, tr in split_blob(part, ox, y0, cfg, depth + 1):
            out.append((m, mx, my, tl or cl, tr or cr))
    return out


# =============================================================================
#  SECTION 9 - PILLAR MEASUREMENT
# =============================================================================
class Det:
    __slots__ = ("color", "x", "y", "w", "h", "cx", "cy", "dist", "lat",
                 "ang", "occ", "src")


def core_ok(strong_roi, part_roi, area):
    return cv2.countNonZero(cv2.bitwise_and(strong_roi, part_roi)) >= \
        CORE_RATIO * area


def robust_height(part):
    cols = (part > 0).sum(axis=0)
    cols = cols[cols > 0]
    return float(np.percentile(cols, 75)) if cols.size else 0.0


def detect_pillars(mask, strong, hsv, color, cfg, K, scale, use_ground, floor_y):
    """Return a list of Det objects for detected pillars.

    Three-gate validation:
      Gate 1 — Colour mask  (HSV + channel-difference, done in build_masks)
      Gate 2 — Shape gate   (aspect, extent, solidity, polygon corners)
      Gate 3 — Floor-anchor (reflection rejection via geometry, symmetry, saturation)

    floor_y : y-coordinate (proc-res) of the white WRO mat floor line,
              computed once per frame by find_floor_row().
    """
    fx, fy, cx, cy = K
    H, W = mask.shape
    out = []
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in cnts:
        if cv2.contourArea(c) < cfg["min_area"] * 0.6:
            continue
        bx, by, bw, bh = cv2.boundingRect(c)
        sub = np.zeros((bh, bw), np.uint8)
        cv2.drawContours(sub, [c], -1, 255, cv2.FILLED, offset=(-bx, -by))

        for part, ox, _oy, tl, tr in split_blob(sub, bx, by, cfg):
            pc, _ = cv2.findContours(part, cv2.RETR_EXTERNAL,
                                     cv2.CHAIN_APPROX_SIMPLE)
            if not pc:
                continue
            k = max(pc, key=cv2.contourArea)
            area = cv2.contourArea(k)
            if area < cfg["min_area"]:
                continue
            px, py, pw, ph = cv2.boundingRect(k)
            if pw < cfg["min_w"] or ph < cfg["min_h"]:
                continue

            # ---- GATE 2: shape checks ----------------------------------------
            if not (MIN_ASPECT <= pw / float(ph) <= MAX_ASPECT):
                continue
            if area / float(pw * ph) < MIN_EXTENT:
                continue
            hull = cv2.contourArea(cv2.convexHull(k))
            if hull <= 0 or area / hull < MIN_SOLIDITY:
                continue
            if len(cv2.approxPolyDP(k, 0.035 * cv2.arcLength(k, True),
                                    True)) < MIN_CORNERS:
                continue

            X, Y = ox + px, by + py
            proi = part[py:py + ph, px:px + pw]

            # ---- GATE 1 (core evidence): must have strong channel vote --------
            if not core_ok(strong[Y:Y + ph, X:X + pw], proi, area):
                continue

            # ---- GATE 3a: floor-anchor — reject reflections below floor ------
            blob_base = Y + ph          # bottom row of this blob (proc-res)
            if blob_base > floor_y + REFLECT_MARGIN_PX:
                # Blob extends well below the floor line → it is a reflection
                continue
            # real pillar base must be at or near floor level
            # (very distant pillars appear higher in frame → skip this check
            #  for blobs whose top is above 60% of frame height)
            if Y > int(H * 0.40) and blob_base < floor_y - FLOOR_MARGIN_PX * 4:
                # blob is floating in mid-air with no floor contact → skip
                pass   # distant pillars legitimately float; keep this lenient

            # ---- GATE 3b: vertical mass symmetry — reject angled specular ----
            half = pw // 2
            if half > 2:
                left_mass  = float(cv2.countNonZero(proi[:, :half]))
                right_mass = float(cv2.countNonZero(proi[:, half:]))
                total_mass = left_mass + right_mass
                if total_mass > 0:
                    asymmetry = abs(left_mass - right_mass) / total_mass
                    if asymmetry > MAX_PILLAR_ASYMMETRY:
                        continue

            # ---- GATE 3c: top-strip saturation — reflection tapers to white --
            top_h = max(2, ph // 5)             # top 20% of the bounding box
            hsv_roi_s = hsv[Y:Y + top_h, X:X + pw, 1]  # S channel
            mask_top  = proi[:top_h, :]
            if mask_top.any():
                mean_top_sat = float(hsv_roi_s[mask_top > 0].mean())
                if mean_top_sat < MIN_TOP_SAT:
                    continue    # top of blob is near-white → reflection

            # ---- measurement -------------------------------------------------
            occ = tl or tr
            hr = robust_height(proi)
            hh = hr if hr > 0.6 * ph else ph
            h_ok = Y > 1 and (Y + ph) < H - 2
            w_ok = (not occ) and X > 1 and (X + pw) < W - 2

            d_h = (fy * PILLAR_H_MM) / max(hh, 1.0)
            d_w = (fx * (PILLAR_W_MM + PILLAR_DIAG_MM) * 0.5) / max(pw, 1.0)
            if h_ok:
                d, src = d_h, "H"
            elif w_ok:
                d, src = d_w, "W"
            else:
                d, src = 0.65 * d_h + 0.35 * d_w, "?"

            if use_ground:
                dep = math.radians(CAM_PITCH_DEG) + math.atan2(Y + ph - cy, fy)
                if dep > 0.035:
                    dg = CAM_HEIGHT_MM / math.tan(dep)
                    if 0.3 * d < dg < 3.0 * d:
                        d = 0.45 * d + 0.55 * dg
                        src = "G"

            d_cm = d * scale / 10.0
            lat = (X + pw * 0.5 - cx) * (d_cm * 10.0) / fx
            o = Det()
            o.color, o.x, o.y, o.w, o.h = color, X, Y, pw, ph
            o.cx, o.cy = X + pw * .5, Y + ph * .5
            o.dist, o.lat = d_cm, lat
            o.ang = math.degrees(math.atan2(lat, max(d_cm * 10.0, 1.0)))
            o.occ, o.src = occ, src
            out.append(o)
    return out


def iou(a, b):
    ax2, ay2, bx2, by2 = a[0] + a[2], a[1] + a[3], b[0] + b[2], b[1] + b[3]
    ix = max(0, min(ax2, bx2) - max(a[0], b[0]))
    iy = max(0, min(ay2, by2) - max(a[1], b[1]))
    inter = ix * iy
    if inter <= 0:
        return 0.0, 0.0
    ua = a[2] * a[3] + b[2] * b[3] - inter
    return inter / ua, inter / min(a[2] * a[3], b[2] * b[3])


def nms(dets):
    out = []
    for d in sorted(dets, key=lambda z: -(z.w * z.h)):
        box = (d.x, d.y, d.w, d.h)
        dup = False
        for k in out:
            if k.color != d.color:
                continue
            i, cont = iou(box, (k.x, k.y, k.w, k.h))
            if i > NMS_IOU or cont > 0.80:
                dup = True
                break
        if not dup:
            out.append(d)
    return out


# =============================================================================
#  SECTION 10 - TRACKER
#  IoU first, centroid second, and it COASTS through short dropouts so a
#  pillar that blinks for two frames does not make the car change its mind.
# =============================================================================
class Track:
    _next = 1

    def __init__(self, d, t):
        self.id = Track._next
        Track._next += 1
        self.color, self.d = d.color, d
        self.f_d = OneEuro()
        self.f_l = OneEuro(1.2, .5)
        self.f_x, self.f_y = OneEuro(1.4, .5), OneEuro(1.4, .5)
        self.f_w, self.f_h = OneEuro(1.2, .4), OneEuro(1.2, .4)
        self.dist = self.f_d(d.dist, t)
        self.lat = self.f_l(d.lat, t)
        self.sx, self.sy = self.f_x(d.x, t), self.f_y(d.y, t)
        self.sw, self.sh = self.f_w(d.w, t), self.f_h(d.h, t)
        self.hits, self.misses = 1, 0
        self.first_seen = t
        self.passed = False          # already cleared, stop obeying it
        self.committed = False       # path is locked to this one

    def update(self, d, t):
        self.d = d
        self.dist = self.f_d(d.dist, t)
        self.lat = self.f_l(d.lat, t)
        self.sx, self.sy = self.f_x(d.x, t), self.f_y(d.y, t)
        self.sw, self.sh = self.f_w(d.w, t), self.f_h(d.h, t)
        self.hits += 1
        self.misses = 0

    def box(self):
        return (self.sx, self.sy, self.sw, self.sh)

    @property
    def ready(self):
        return self.hits >= MIN_HITS

    @property
    def coasting(self):
        return self.misses > 0


class Tracker:
    def __init__(self, gate):
        self.tracks = []
        self.gate = gate

    def reset(self):
        self.tracks = []
        Track._next = 1

    def update(self, dets, t):
        dets = nms(dets)
        used = set()
        for tr in sorted(self.tracks, key=lambda z: -z.hits):
            tb = tr.box()
            best, best_score = None, 0.0
            for i, d in enumerate(dets):
                if i in used or d.color != tr.color:
                    continue
                ov, _ = iou(tb, (d.x, d.y, d.w, d.h))
                dd = math.hypot(d.cx - tr.d.cx, d.cy - tr.d.cy)
                if ov >= MATCH_IOU:
                    score = 1.0 + ov
                elif dd < self.gate:
                    score = 1.0 - dd / self.gate
                else:
                    continue
                if score > best_score:
                    best, best_score = i, score
            if best is None:
                tr.misses += 1
            else:
                tr.update(dets[best], t)
                used.add(best)
        self.tracks = [z for z in self.tracks if z.misses <= MAX_MISSES]

        for i, d in enumerate(dets):
            if i in used:
                continue
            box = (d.x, d.y, d.w, d.h)
            if any(iou(box, z.box())[0] > 0.35 and z.color == d.color
                   for z in self.tracks):
                continue
            self.tracks.append(Track(d, t))

        return [z for z in self.tracks if z.ready and z.misses <= COAST_DRAW]


# =============================================================================
#  SECTION 11 - WALL FREE-SPACE FROM THE CAMERA
#  For every image column we find the LOWEST black pixel. That is where the
#  wall meets the mat, so an inverse perspective projection turns it into a
#  ground distance -> a cheap 1D depth scan, like a very coarse lidar.
#  Used for: corner detection, speed shaping, and "is the way ahead clear".
# =============================================================================
class FreeSpace:
    def __init__(self, K, w, h, step=4):
        self.K = K
        self.w, self.h = w, h
        self.step = step
        self.cols = np.arange(0, w, step)
        self.dist = np.full(self.cols.shape, 3000.0, np.float32)
        self.lat = np.zeros(self.cols.shape, np.float32)
        self.f_front = OneEuro(1.1, .4)

    def update(self, wall_mask, t):
        fx, fy, cx, cy = self.K
        sub = wall_mask[:, ::self.step] > 0
        found = sub.any(axis=0)
        # index of the lowest (largest row) wall pixel per sampled column
        idx = sub.shape[0] - 1 - np.argmax(sub[::-1, :], axis=0)
        y = idx.astype(np.float32)
        dep = math.radians(CAM_PITCH_DEG) + np.arctan((y - cy) / fy)
        d = np.where(dep > 0.03, CAM_HEIGHT_MM / np.tan(np.maximum(dep, 0.03)),
                     3000.0)
        d = np.where(found, d, 3000.0)
        self.dist = np.clip(d, 40.0, 3000.0).astype(np.float32)
        self.lat = ((self.cols - cx) * self.dist / fx).astype(np.float32)
        return self.dist

    def front_mm(self, t, half_deg=9.0):
        """Nearest wall inside a narrow forward cone."""
        fx, fy, cx, cy = self.K
        halfpx = math.tan(math.radians(half_deg)) * fx
        sel = np.abs(self.cols - cx) <= halfpx
        if not sel.any():
            return 3000.0
        return float(self.f_front(float(np.percentile(self.dist[sel], 20)), t))

    def open_side(self, side, min_mm=1400.0, deg_lo=18.0, deg_hi=55.0):
        """True if the corridor is open that way (inner wall has ended)."""
        fx, fy, cx, cy = self.K
        lo = math.tan(math.radians(deg_lo)) * fx
        hi = math.tan(math.radians(deg_hi)) * fx
        off = self.cols - cx
        sel = (off > lo) & (off < hi) if side > 0 else (-off > lo) & (-off < hi)
        if not sel.any():
            return False
        return float(np.median(self.dist[sel])) > min_mm


# =============================================================================
#  SECTION 12 - FLOOR LINE AND PARKING MARKER DETECTION
# =============================================================================
class LineWatch:
    """Counts orange / blue corner-line crossings and infers the direction.

    Rule book: the lines sit at every corner. Driving CLOCKWISE the first line
    of each pair to arrive is BLUE, driving COUNTER CLOCKWISE it is ORANGE.
    We use this only as a cross-check on the direction locked from the first
    corner, because a wrong direction guess is unrecoverable.
    """

    def __init__(self, min_pix):
        self.min_pix = min_pix
        self.orange = 0
        self.blue = 0
        self.last_odo = {"orange": -1e9, "blue": -1e9}
        self.last_color = None
        self.first_color = None
        self.active = {"orange": False, "blue": False}

    def update(self, hsv_roi, odo_mm):
        hits = []
        for name, lo, hi in (("orange", ORANGE_LO, ORANGE_HI),
                             ("blue", BLUE_LO, BLUE_HI)):
            m = cv2.inRange(hsv_roi, lo, hi)
            n = cv2.countNonZero(m)
            if n > self.min_pix:
                if not self.active[name] and \
                        odo_mm - self.last_odo[name] > LINE_REARM_MM:
                    self.active[name] = True
                    self.last_odo[name] = odo_mm
                    if name == "orange":
                        self.orange += 1
                    else:
                        self.blue += 1
                    if self.first_color is None:
                        self.first_color = name
                    self.last_color = name
                    hits.append(name)
            elif n < self.min_pix * 0.5:
                self.active[name] = False
        return hits

    def direction_hint(self):
        """+1 = clockwise, -1 = counter clockwise, 0 = unknown."""
        if self.first_color == "blue":
            return +1
        if self.first_color == "orange":
            return -1
        return 0


def find_parking(hsv, K, scale, min_pix):
    """Locate the two magenta parking limiters. Returns a list of
    (dist_cm, lat_mm, area) sorted by distance."""
    fx, fy, cx, cy = K
    m = cv2.inRange(hsv, MAGENTA_LO, MAGENTA_HI)
    cv2.morphologyEx(m, cv2.MORPH_OPEN, KER3, dst=m)
    cv2.morphologyEx(m, cv2.MORPH_CLOSE, KER5, dst=m)
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < min_pix:
            continue
        x, y, w, h = cv2.boundingRect(c)
        # limiter is 200 x 20 x 100 mm -> from the side it is long and low
        dep = math.radians(CAM_PITCH_DEG) + math.atan2(y + h - cy, fy)
        if dep <= 0.03:
            continue
        d_mm = CAM_HEIGHT_MM / math.tan(dep)
        d_cm = d_mm * scale / 10.0
        lat = (x + w * 0.5 - cx) * d_mm / fx
        out.append((d_cm, lat, a, (x, y, w, h)))
    out.sort(key=lambda z: z[0])
    return out, m


# =============================================================================
#  SECTION 13 - MISSION PLANNER
#  This is the actual brain. It turns tracks + telemetry into one drive
#  command per frame.
# =============================================================================
MODE_IDLE, MODE_LANE, MODE_AVOID, MODE_PARK, MODE_FINISH = 0, 1, 2, 3, 4
F_ALLOW_CORNER = 1
F_SLOW = 2
F_PILLAR_LEFT = 4
F_PILLAR_RIGHT = 8
F_LAST_LAP = 16
F_HOLD_HEADING = 32

# mission phases
PH_IDLE = "IDLE"
PH_LAP = "LAP"
PH_TO_PARK = "TO_PARK"
PH_PARK_SLIDE = "PARK_SLIDE"
PH_PARK_EXEC = "PARK_EXEC"
PH_DONE = "DONE"
PH_ABORT = "ABORT"


class Planner:
    def __init__(self, args):
        self.args = args
        self.phase = PH_IDLE
        self.t_start = 0.0
        self.direction = 0            # +1 CW, -1 CCW, 0 unknown
        self.corners = 0
        self.laps = 0
        self.target_id = None
        self.f_offset = OneEuro(1.6, .6)
        self.park_side = 0            # +1 lot on our right, -1 on our left
        self.park_step = 0
        self.park_mid = 40            # maneuver id counter for parking
        self.park_seen_t = 0.0
        self.park_entry_odo = 0.0
        self._sent_step = -1
        self._sent_t = 0.0
        self.last_corner_odo = -1e9
        self.msg = ""
        self.stopped_reason = ""

    # ---------------------------------------------------------------
    def arm(self, link):
        self.phase = PH_LAP
        self.t_start = time.time()
        self.corners = 0
        self.laps = 0
        self.target_id = None
        self.park_step = 0
        self.msg = "armed"
        link.reset()
        time.sleep(0.02)
        link.run(True)

    def disarm(self, link, reason=""):
        self.phase = PH_IDLE
        self.stopped_reason = reason
        link.run(False)

    # ---------------------------------------------------------------
    @staticmethod
    def _side_for(color):
        """Which side of the CAR the pillar must end up on.
        RED  -> car keeps RIGHT -> pillar passes on the car's LEFT  -> -1
        GREEN-> car keeps LEFT  -> pillar passes on the car's RIGHT -> +1"""
        return -1 if color == "red" else +1

    def _pick_target(self, tracks, obey):
        """Nearest un-passed pillar that still needs an action."""
        if not obey:
            return None
        best, best_d = None, 1e9
        for t in tracks:
            if t.passed:
                continue
            if t.dist > PILLAR_ENGAGE_CM:
                continue
            if t.dist < PILLAR_CLEAR_CM:
                t.passed = True
                continue
            if abs(t.lat) > PILLAR_LATERAL_GATE_MM and t.dist > 60.0:
                continue
            if t.dist < best_d:
                best, best_d = t, t.dist
        return best

    def _lateral_target(self, tr, tel):
        """Where the car centre should be, in mm from the corridor centreline
        (positive = right), so that this pillar is passed on the legal side."""
        side = self._side_for(tr.color)      # where the pillar must end up
        # Estimate the pillar's absolute position in the corridor.
        # car offset from centreline, from the ultrasonics:
        car_off = 0.0
        if tel.left < NO_ECHO_MM and tel.right < NO_ECHO_MM:
            car_off = (tel.right - tel.left) * -0.5
            car_off = clamp(car_off, -450.0, 450.0)
        pillar_abs = car_off + tr.lat        # mm from centreline

        clear = PASS_CLEAR_MM
        # target: car must be on the OPPOSITE side of the pillar from `side`
        want = pillar_abs - side * clear
        # never target into a wall
        limit = HALF_CORRIDOR - (CAR_WID_MM * 0.5) - WALL_KEEPOUT_MM
        if abs(want) > limit:
            # tight: squeeze the clearance instead of clipping into the wall
            want = pillar_abs - side * PASS_CLEAR_TIGHT_MM
            want = clamp(want, -limit, limit)
        return want, pillar_abs

    # ---------------------------------------------------------------
    def step(self, tracks, fs, lines, parking, tel, now, link):
        """Returns (mode, offset_mm, steer_ff, speed, flags) or None if a
        maneuver owns the car this frame."""
        # ---- global timeout -------------------------------------------
        if self.phase not in (PH_IDLE, PH_DONE):
            if now - self.t_start > ROUND_TIME_S - 1.0:
                self.phase = PH_DONE
                self.msg = "time up"

        if self.phase == PH_IDLE:
            return MODE_IDLE, 0, 0, 0, 0
        if self.phase in (PH_DONE, PH_ABORT):
            return MODE_FINISH, 0, 0, 0, 0

        # ---- mirror the Teensy's corner counter ------------------------
        if tel.corners != self.corners:
            self.corners = tel.corners
            self.laps = self.corners // 4
            self.last_corner_odo = tel.odo
            # lock the driving direction on the very first corner
            if self.direction == 0 and self.corners >= 1:
                hint = lines.direction_hint()
                self.direction = hint if hint != 0 else +1
            # after the last corner, go and find the parking lot
            if self.corners >= PARK_SEARCH_AFTER_CORNERS and \
                    self.phase == PH_LAP:
                self.phase = PH_TO_PARK
                self.msg = "3 laps done, hunting the parking lot"

        # ================================================================
        #  PARKING PHASES
        # ================================================================
        if self.phase in (PH_TO_PARK, PH_PARK_SLIDE, PH_PARK_EXEC):
            return self._park(parking, fs, tel, now, link)

        # ================================================================
        #  LAP PHASE - lane keeping + pillar obedience
        # ================================================================
        obey = self.corners < PARK_SEARCH_AFTER_CORNERS
        front = fs.front_mm(now)
        flags = 0
        if self.laps >= 2:
            flags |= F_LAST_LAP

        tr = self._pick_target(tracks, obey)
        if tr is not None and self.target_id != tr.id:
            self.target_id = tr.id

        offset = 0.0
        steer_ff = 0
        speed = SPEED_STRAIGHT
        mode = MODE_LANE

        if tr is not None:
            want, pabs = self._lateral_target(tr, tel)
            offset = want
            mode = MODE_AVOID
            # blend: far away we only lean, close in we commit fully
            k = clamp((PILLAR_ENGAGE_CM - tr.dist) /
                      (PILLAR_ENGAGE_CM - PILLAR_COMMIT_CM), 0.0, 1.0)
            offset = want * lerp(0.55, 1.0, k)
            speed = int(lerp(SPEED_ENGAGED, SPEED_COMMIT, k))
            tr.committed = k > 0.85

            # direct steering feed forward for the last half metre
            if tr.dist < PILLAR_COMMIT_CM:
                car_off = 0.0
                if tel.left < NO_ECHO_MM and tel.right < NO_ECHO_MM:
                    car_off = (tel.right - tel.left) * -0.5
                err_mm = offset - car_off
                look = max(LOOKAHEAD_MIN_MM, tr.dist * 10.0)
                steer_ff = int(clamp(K_STEER_FF * math.atan2(err_mm, look),
                                     -STEER_FF_LIMIT, STEER_FF_LIMIT))

            flags |= F_PILLAR_LEFT if tr.lat < 0 else F_PILLAR_RIGHT

            # a second pillar of the OTHER colour right behind this one is the
            # classic S-curve trap. Slow down early so the car can actually
            # make both gates.
            for o in tracks:
                if o is tr or o.passed:
                    continue
                if o.dist < tr.dist + 70.0 and o.color != tr.color:
                    speed = min(speed, SPEED_DOUBLE)
                    break
        else:
            self.target_id = None
            offset = 0.0

        # ---- corner permission -----------------------------------------
        # The orange/blue floor lines are painted only at the corners, so
        # seeing one under the car is direct evidence a corner is close.
        # It is used here to start shaping speed EARLY, before the front
        # ultrasonic/vision free-space alone would say so - keeps the
        # straights at max speed while still being smooth into the turn.
        # It does NOT by itself grant permission to turn: that stays gated
        # on the ultrasonic-based gap_ok/blocking checks below, because a
        # line can be missed in bad lighting and must never be a hard
        # requirement to detect a corner.
        line_now = lines.active.get("orange", False) or lines.active.get("blue", False)
        corner_ahead = front < CORNER_FRONT_CM * 10.0
        gap_ok = (tel.odo - self.last_corner_odo) > CORNER_MIN_GAP_MM
        blocking = any((not t.passed) and t.dist < CORNER_BLOCK_PILLAR_CM
                       for t in tracks)
        if gap_ok and not blocking:
            flags |= F_ALLOW_CORNER
        if corner_ahead or (line_now and gap_ok):
            speed = min(speed, SPEED_CORNER)
            flags |= F_SLOW

        # ---- front safety ----------------------------------------------
        if front < 320.0:
            speed = min(speed, SPEED_CORNER)
            flags |= F_SLOW
        if front < 190.0 and not (flags & F_ALLOW_CORNER):
            speed = min(speed, 25)

        offset = self.f_offset(offset, now)
        self.msg = ("lap %d/3  corner %d  tgt %s  front %.0fcm%s" %
                    (self.laps + 1, self.corners,
                     ("%s %.0fcm" % (tr.color, tr.dist)) if tr else "-",
                     front / 10.0, "  LINE" if line_now else ""))
        return mode, offset, steer_ff, speed, flags

    # ---------------------------------------------------------------
    #  PARKING
    #  Phase 1 (TO_PARK)     : keep driving the start section, look for the
    #                          two magenta limiters.
    #  Phase 2 (PARK_SLIDE)  : run alongside the slot at a fixed standoff
    #                          until the rear axle is past the near marker.
    #  Phase 3 (PARK_EXEC)   : scripted Ackermann parallel park, executed as
    #                          odometry maneuvers on the Teensy.
    # ---------------------------------------------------------------
    def _park(self, parking, fs, tel, now, link):
        markers, _ = parking

        if self.phase == PH_TO_PARK:
            # signs no longer have to be obeyed (rule A.5), just do not touch
            if len(markers) >= 1:
                self.park_seen_t = now
                self.park_side = +1 if markers[0][1] > 0 else -1
            if len(markers) >= 2 and abs(markers[0][0] - markers[1][0]) < 90.0:
                self.phase = PH_PARK_SLIDE
                self.park_entry_odo = tel.odo
                self.msg = "parking lot found, sliding in"
            # drive hugging the OUTER wall side, that is where the lot lives
            off = (HALF_CORRIDOR - PARK_STANDOFF_MM - CAR_WID_MM * 0.5)
            off = off * (self.park_side if self.park_side else 1)
            return MODE_PARK, off, 0, SPEED_PARK_SEARCH, F_SLOW

        if self.phase == PH_PARK_SLIDE:
            near = markers[0] if markers else None
            off = (HALF_CORRIDOR - PARK_STANDOFF_MM - CAR_WID_MM * 0.5) * \
                self.park_side
            # stop when the near marker has slid behind the rear axle
            if near is None or near[0] * 10.0 < PARK_ENTRY_OVERSHOOT_MM:
                self.phase = PH_PARK_EXEC
                self.park_step = 0
                self.msg = "parallel park sequence"
                return None
            return MODE_PARK, off, 0, SPEED_PARK, F_SLOW | F_HOLD_HEADING

        if self.phase == PH_PARK_EXEC:
            s = self.park_side if self.park_side else 1
            seq = [
                # (dist_mm, steer, speed)
                (PARK_REVERSE_1_MM, PARK_STEER_1 * s, SPEED_PARK),
                (PARK_REVERSE_2_MM, PARK_STEER_2 * s, SPEED_PARK),
                (PARK_NUDGE_MM, 0, SPEED_PARK),
            ]
            if self.park_step >= len(seq):
                self.phase = PH_DONE
                self.msg = "parked"
                return MODE_FINISH, 0, 0, 0, 0
            mid = self.park_mid + self.park_step
            if self._sent_step != mid:
                d, st, sp = seq[self.park_step]
                link.maneuver(mid, d, st, sp)
                self._sent_step = mid
                self._sent_t = now
            if link.maneuver_done(mid):
                link.clear_maneuver(mid)
                self.park_step += 1
            elif now - self._sent_t > 6.0:
                # the Teensy never answered, do not sit there forever
                self.park_step += 1
            return None

        return MODE_FINISH, 0, 0, 0, 0


# =============================================================================
#  SECTION 14 - HUD
# =============================================================================
def chip(img, text, x, y, col, sc=0.5, th=1, pad=4):
    (tw, thh), _ = cv2.getTextSize(text, FONT, sc, th)
    x = int(np.clip(x, 2, img.shape[1] - tw - 2 * pad - 2))
    y = int(np.clip(y, thh + 2 * pad + 2, img.shape[0] - 2))
    cv2.rectangle(img, (x, y - thh - 2 * pad), (x + tw + 2 * pad, y), col, -1)
    cv2.putText(img, text, (x + pad, y - pad), FONT, sc, (0, 0, 0), th,
                cv2.LINE_AA)
    return (x, y - thh - 2 * pad, x + tw + 2 * pad, y)


def _ov(a, b):
    return not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1])


def draw(frame, tracks, target, plan, tel, cmd, fps, ds, panel, front_mm):
    H, W = frame.shape[:2]
    placed = [(0, 0, W, 34)]
    if panel:
        placed.append((6, 38, 250, 168))

    for t in sorted(tracks, key=lambda z: -z.dist):
        c = COL[t.color]
        if t.coasting:
            c = tuple(int(v * 0.55) for v in c)
        if t.passed:
            c = (110, 110, 110)
        x, y = int(t.sx * ds), int(t.sy * ds)
        w, h = int(t.sw * ds), int(t.sh * ds)
        thick = 3 if (target is not None and t.id == target.id) else 2
        cv2.rectangle(frame, (x, y), (x + w, y + h), c, thick)
        side = "R" if t.color == "green" else "L"      # side the pillar goes
        ly = y - 6
        for _ in range(8):
            box = (x, ly - 20, x + 150, ly + 16)
            if not any(_ov(box, p) for p in placed):
                break
            ly += 22
        placed.append(chip(frame, "#%d %.0fcm pass:%s" % (t.id, t.dist, side),
                           x, ly, c))

    cv2.rectangle(frame, (0, 0), (W, 34), (18, 18, 18), -1)
    stat = "%4.1ffps front%4.0fcm" % (fps, front_mm / 10.0)
    (sw, _), _ = cv2.getTextSize(stat, FONT, 0.45, 1)
    cv2.putText(frame, stat, (W - sw - 8, 22), FONT, 0.45, (225, 225, 225), 1,
                cv2.LINE_AA)
    head = "%s  lap%d  cor%d" % (plan.phase, plan.laps + 1, plan.corners)
    cv2.putText(frame, head, (12, 23), FONT, 0.58, (90, 230, 255), 2,
                cv2.LINE_AA)

    if panel:
        roi = frame[38:168, 6:250]
        cv2.addWeighted(roi, 0.25, np.full_like(roi, 22), 0.75, 0, roi)
        rows = [
            "MODE  %d  off %+5d mm" % (cmd[0], cmd[1]),
            "STEER %+5d   SPD %3d%%" % (cmd[2], cmd[3]),
            "FLAGS %s" % format(cmd[4], "06b"),
            "US  L%4.0f F%4.0f R%4.0f" % (tel.left, tel.front, tel.right),
            "YAW %+6.1f  ODO %5.0f" % (tel.yaw, tel.odo),
            "RPM %5.0f  SRV %3d" % (tel.rpm, tel.servo),
            plan.msg[:30],
        ]
        for i, r in enumerate(rows):
            cv2.putText(frame, r, (12, 56 + 16 * i), FONT, 0.43,
                        (200, 200, 200), 1, cv2.LINE_AA)
    return frame


# =============================================================================
#  SECTION 15 - MAIN
# =============================================================================
_KEYMAP = {ord("q"): "quit", 27: "quit", ord("r"): "reset", ord("m"): "mask",
           ord("p"): "panel", ord("["): "gate-", ord("]"): "gate+",
           ord("-"): "scale-", ord("="): "scale+", ord("+"): "scale+",
           ord("w"): "wall", ord(" "): "arm", ord("s"): "save"}


def make_button(pin):
    """Physical start button on a GPIO pin (rule 9.11: exactly one button)."""
    if pin is None:
        return None
    try:
        from gpiozero import Button
        return Button(pin, pull_up=True, bounce_time=0.05)
    except Exception as e:
        print("button off:", e)
        return None


# =============================================================================
#  SECTION 15b - BUILT-IN MJPEG STREAM SERVER
#  Started as a background thread when --stream is passed.
#  Access from any browser on the same Wi-Fi:  http://<Pi-IP>:8080
# =============================================================================

# ---- shared frame buffers (written by main loop, read by HTTP threads) ------
_STREAM_LOCK_MAIN = threading.Lock()
_STREAM_LOCK_MASK = threading.Lock()
_STREAM_LOCK_WALL = threading.Lock()
_STREAM_JPEG_MAIN = [b""]
_STREAM_JPEG_MASK = [b""]
_STREAM_JPEG_WALL = [b""]
_STREAM_EV_MAIN   = threading.Event()
_STREAM_EV_MASK   = threading.Event()
_STREAM_EV_WALL   = threading.Event()

_STREAM_BOUNDARY  = b"mjpegboundary"

_STREAM_HTML = b"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>D5 TECH - WRO 2026 Live Stream</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#111;color:#eee;font-family:monospace}
h1{text-align:center;padding:10px;font-size:1.05em;
   background:#222;border-bottom:1px solid #444}
.tabs{display:flex;background:#1a1a1a;border-bottom:1px solid #333}
.tabs button{flex:1;padding:9px 0;background:#1a1a1a;color:#888;
  border:none;border-right:1px solid #333;cursor:pointer;
  font-size:.82em;letter-spacing:1px}
.tabs button.on{background:#2a2a2a;color:#0cf;border-bottom:3px solid #0cf}
.wrap{display:flex;justify-content:center;padding:10px}
.wrap img{max-width:100%;max-height:82vh;border:2px solid #333;border-radius:4px}
.info{text-align:center;padding:6px;font-size:.72em;color:#555}
</style>
</head>
<body>
<h1>&#127907; D5 TECH &mdash; WRO 2026 &mdash; Live Camera Stream</h1>
<div class="tabs">
  <button class="on" onclick="go('main',this)">MAIN (detections)</button>
  <button onclick="go('mask',this)">MASK</button>
  <button onclick="go('wall',this)">WALL</button>
</div>
<div class="wrap"><img id="img" src="/stream/main" alt="stream"/></div>
<div class="info">Tap a tab to switch feed &bull; Auto-reconnects on drop</div>
<script>
function go(n,b){
  document.querySelectorAll('.tabs button').forEach(x=>x.classList.remove('on'));
  b.classList.add('on');
  document.getElementById('img').src='/stream/'+n+'?t='+Date.now();
}
</script>
</body>
</html>"""


class _StreamHandler(BaseHTTPRequestHandler):
    """Minimal HTTP handler for MJPEG streams and the HTML viewer page."""

    def log_message(self, *_):
        pass    # silence per-request logs

    def _send_mjpeg(self, lock, ref, ev):
        self.send_response(200)
        self.send_header("Content-Type",
                         "multipart/x-mixed-replace; boundary=" +
                         _STREAM_BOUNDARY.decode())
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "close")
        self.end_headers()
        try:
            while True:
                ev.wait(timeout=2.0)
                with lock:
                    data = ref[0]
                if not data:
                    continue
                hdr = (b"--" + _STREAM_BOUNDARY + b"\r\n"
                       b"Content-Type: image/jpeg\r\n"
                       b"Content-Length: " +
                       str(len(data)).encode() + b"\r\n\r\n")
                self.wfile.write(hdr + data + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass    # client disconnected — normal

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(_STREAM_HTML)))
            self.end_headers()
            self.wfile.write(_STREAM_HTML)
        elif path == "/stream/main":
            self._send_mjpeg(
                _STREAM_LOCK_MAIN, _STREAM_JPEG_MAIN, _STREAM_EV_MAIN)
        elif path == "/stream/mask":
            self._send_mjpeg(
                _STREAM_LOCK_MASK, _STREAM_JPEG_MASK, _STREAM_EV_MASK)
        elif path == "/stream/wall":
            self._send_mjpeg(
                _STREAM_LOCK_WALL, _STREAM_JPEG_WALL, _STREAM_EV_WALL)
        else:
            self.send_error(404)


def _start_stream_server(port):
    """Launch the MJPEG HTTP server in a daemon thread."""
    srv = ThreadingHTTPServer(("0.0.0.0", port), _StreamHandler)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    print("[stream] server started  →  http://<Pi-IP>:%d" % port)
    print("[stream]   /stream/main  annotated detections")
    print("[stream]   /stream/mask  colour masks")
    print("[stream]   /stream/wall  wall mask")
    return srv


def _push_stream_frames(cam_clean, dets, wall,
                        tel, cmd, plan, fps, front_mm, quality=75):
    """
    Build and push the three MJPEG stream buffers.

    MAIN  = sidebar (telemetry) | camera (detection boxes only, no panel overlay)
    MASK  = clean bounding boxes of accepted detections ONLY — no noise pixels
    WALL  = adaptive black-wall mask (wide rectangles only, shape-filtered)
    """
    def _enc(img):
        ok, buf = cv2.imencode(
            ".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
        return buf.tobytes() if ok else b""

    # ── MAIN: build sidebar + camera composite ─────────────────────────────────
    cam_h, cam_w = cam_clean.shape[:2]
    SB = 230                              # sidebar width in pixels

    # sidebar background
    sidebar = np.zeros((cam_h, SB, 3), np.uint8)
    sidebar[:] = (22, 22, 22)

    # phase header
    phase_col = (90, 230, 255)
    cv2.putText(sidebar, plan.phase,
                (8, 24), FONT, 0.65, phase_col, 2, cv2.LINE_AA)
    cv2.putText(sidebar, "lap%d  cor%d" % (plan.laps + 1, plan.corners),
                (8, 44), FONT, 0.50, phase_col, 1, cv2.LINE_AA)

    # divider
    cv2.line(sidebar, (4, 52), (SB - 4, 52), (60, 60, 60), 1)

    # telemetry rows
    rows = [
        ("FPS",   "%4.1f  front %4.0fcm" % (fps, front_mm / 10.0)),
        ("MODE",  "%d  off %+5d mm"      % (cmd[0], cmd[1])),
        ("STEER", "%+5d   SPD %3d%%"     % (cmd[2], cmd[3])),
        ("FLAGS", format(cmd[4], "06b")),
        ("US L",  "%4.0f  F%4.0f  R%4.0f" % (tel.left, tel.front, tel.right)),
        ("YAW",   "%+6.1f  ODO %5.0f"   % (tel.yaw, tel.odo)),
        ("RPM",   "%5.0f  SRV %3d"      % (tel.rpm, tel.servo)),
        ("MSG",   (plan.msg or "")[:22]),
    ]
    for i, (lbl, val) in enumerate(rows):
        y = 72 + i * 20
        cv2.putText(sidebar, lbl, (8, y),  FONT, 0.37, (140, 200, 140), 1, cv2.LINE_AA)
        cv2.putText(sidebar, val, (66, y), FONT, 0.37, (220, 220, 220), 1, cv2.LINE_AA)

    # speed bar (visual RPM indicator)
    max_rpm = 3000.0
    bar_frac = min(1.0, abs(tel.rpm) / max(max_rpm, 1.0))
    bar_w    = int((SB - 16) * bar_frac)
    bar_col  = (0, 200, 80) if tel.rpm >= 0 else (60, 60, 255)
    bar_y    = cam_h - 36
    cv2.rectangle(sidebar, (8, bar_y), (SB - 8, bar_y + 14), (50, 50, 50), -1)
    if bar_w > 0:
        cv2.rectangle(sidebar, (8, bar_y), (8 + bar_w, bar_y + 14), bar_col, -1)
    cv2.putText(sidebar, "RPM", (8, bar_y - 4), FONT, 0.35, (160, 160, 160), 1)

    # steer bar (visual servo indicator, centre = 0)
    steer_norm = max(-1.0, min(1.0, cmd[2] / 1000.0))
    half = (SB - 16) // 2
    cx   = 8 + half
    steer_px = int(steer_norm * half)
    cv2.rectangle(sidebar, (8, cam_h - 16), (SB - 8, cam_h - 4), (50, 50, 50), -1)
    if steer_px != 0:
        x1 = min(cx, cx + steer_px)
        x2 = max(cx, cx + steer_px)
        cv2.rectangle(sidebar, (x1, cam_h - 16), (x2, cam_h - 4), (0, 160, 255), -1)
    cv2.line(sidebar, (cx, cam_h - 18), (cx, cam_h - 2), (120, 120, 120), 1)
    cv2.putText(sidebar, "STEER", (8, cam_h - 18), FONT, 0.33, (160, 160, 160), 1)

    # composite: [sidebar | camera]
    composite = np.concatenate([sidebar, cam_clean], axis=1)

    j_main = _enc(composite)
    with _STREAM_LOCK_MAIN:
        _STREAM_JPEG_MAIN[0] = j_main
    _STREAM_EV_MAIN.set()
    _STREAM_EV_MAIN.clear()

    # ── MASK: clean bounding boxes of ACCEPTED detections only ─────────────────
    # Draw filled rectangles on black — shows exactly what was detected & passed
    # the 3-gate filter. Zero noise, zero raw pixel blobs.
    # Scale factor: dets are in proc-resolution, display in cam_h x cam_w
    mask_disp = np.zeros((cam_h, cam_w, 3), np.uint8)
    # compute scale from proc-res to display-res
    # dets coordinates are at proc res; cam_clean is at full capture res
    # ds (proc->display scale) is not available here so we derive it from cam_h
    # by using the ratio wall.shape vs cam_h
    mh, mw = wall.shape[:2]
    sx = cam_w / float(mw)
    sy = cam_h / float(mh)
    for d in dets:
        x1 = int(d.x * sx);  y1 = int(d.y * sy)
        x2 = int((d.x + d.w) * sx);  y2 = int((d.y + d.h) * sy)
        col = (0, 0, 220) if d.color == "red" else (60, 200, 60)
        cv2.rectangle(mask_disp, (x1, y1), (x2, y2), col, -1)   # filled
        cv2.rectangle(mask_disp, (x1, y1), (x2, y2), (255,255,255), 1)  # outline
        cv2.putText(mask_disp, d.color[0].upper(), (x1+2, y2-4),
                    FONT, 0.4, (255,255,255), 1, cv2.LINE_AA)
    label = "MASK: %d det(s)" % len(dets)
    cv2.putText(mask_disp, label, (6, 20), FONT, 0.5, (200, 200, 200), 1, cv2.LINE_AA)

    j_mask = _enc(mask_disp)
    with _STREAM_LOCK_MASK:
        _STREAM_JPEG_MASK[0] = j_mask
    _STREAM_EV_MASK.set()
    _STREAM_EV_MASK.clear()

    # ── WALL: adaptive black-wall mask (shape-filtered, wide rects only) ───────
    wall_disp = cv2.resize(wall, (cam_w, cam_h), interpolation=cv2.INTER_NEAREST)
    wall_bgr  = cv2.cvtColor(wall_disp, cv2.COLOR_GRAY2BGR)
    cv2.putText(wall_bgr, "WALL: adaptive threshold, wide-rect filter",
                (6, 22), FONT, 0.45, (0, 255, 180), 1, cv2.LINE_AA)

    j_wall = _enc(wall_bgr)
    with _STREAM_LOCK_WALL:
        _STREAM_JPEG_WALL[0] = j_wall
    _STREAM_EV_WALL.set()
    _STREAM_EV_WALL.clear()









def main():
    ap = argparse.ArgumentParser(description="WRO 2026 FE obstacle - Pi 5")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--video", type=str, default=None)
    ap.add_argument("--port", type=str, default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-serial", action="store_true")
    ap.add_argument("--cap", type=str, default="640x480")
    ap.add_argument("--proc", type=float, default=0.5)
    ap.add_argument("--fps", type=int, default=60)
    ap.add_argument("--mjpg", action="store_true")
    ap.add_argument("--usb-cam", action="store_true",
                    help="skip picamera2, use V4L2")
    ap.add_argument("--threads", type=int, default=3)
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--gui-every", type=int, default=1)
    ap.add_argument("--button", type=int, default=None,
                    help="BCM pin of the start button")
    ap.add_argument("--autostart", action="store_true",
                    help="arm as soon as the Teensy says READY (testing only)")
    ap.add_argument("--no-wb", action="store_true")
    ap.add_argument("--ground", action="store_true", default=True)
    ap.add_argument("--scale", type=float, default=DIST_SCALE)
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--stream", action="store_true",
                    help="start MJPEG HTTP stream server (viewable in browser)")
    ap.add_argument("--stream-port", type=int, default=8080,
                    help="port for the MJPEG stream server (default 8080)")
    args = ap.parse_args()

    cw, ch = (int(v) for v in args.cap.lower().split("x"))
    cv2.setUseOptimized(True)
    try:
        cv2.setNumThreads(max(1, args.threads))
    except Exception:
        pass
    os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")

    cam = Camera(args.cam, cw, ch, fps=args.fps, mjpg=args.mjpg,
                 video=args.video, prefer_csi=not args.usb_cam)
    if cam.frame is None:
        sys.exit("camera not opened")
    ch_r, cw_r = cam.frame.shape[:2]

    try:
        link = Link(args.port, args.baud, enabled=not args.no_serial)
    except Exception as e:
        # the camera is already open at this point (picamera2/libcamera) - if
        # we let this exception propagate uncaught, the process exits without
        # ever calling cam.release(), which is what left libcamera in a bad
        # state and printed "terminate called ... Aborted" instead of a clean
        # error. Release it here and fail with an actionable message instead.
        print("\n[ERROR] could not open Teensy serial port '%s': %s" %
              (args.port, e), file=sys.stderr)
        print("  - Is the Teensy plugged into the Pi via a USB DATA cable "
              "(not a charge-only cable)?", file=sys.stderr)
        print("  - Check it shows up:       ls /dev/ttyACM*", file=sys.stderr)
        print("  - Check the kernel saw it: dmesg | tail -20", file=sys.stderr)
        print("  - Wrong name/number? pass --port /dev/ttyACMx with the "
              "right one", file=sys.stderr)
        print("  - To test the camera/vision with no Teensy attached, add "
              "--no-serial", file=sys.stderr)
        cam.release()
        sys.exit(1)
    button = make_button(args.button)

    # ---- processing resolution and auto scaled intrinsics ------------------
    pw = max(192, int(cw_r * args.proc) // 2 * 2)
    ph = max(144, int(ch_r * args.proc) // 2 * 2)
    kx, ky = pw / BASE_W, ph / BASE_H
    K = (FX * kx, FY * ky, CX * kx, CY * ky)
    area_k = kx * ky
    cfg = {"min_area": max(50, int(MIN_AREA_640 * area_k)),
           "min_w": max(4, int(MIN_W_640 * kx)),
           "min_h": max(8, int(MIN_H_640 * ky))}
    ds = cw_r / float(pw)

    pre = Preproc(use_wb=not args.no_wb)
    trk = Tracker(MATCH_DIST_640 * kx)
    fs = FreeSpace(K, pw, ph, step=max(2, int(4 * kx)))
    lines = LineWatch(int(LINE_MIN_PIX * area_k))
    plan = Planner(args)

    times = deque(maxlen=25)
    gate, scale = 0, args.scale
    panel, show_mask, show_wall, saves = True, False, False, 0
    gui = args.gui and not args.quiet
    last_seq, n = -1, 0
    last_cmd_t = 0.0
    cmd = (MODE_IDLE, 0, 0, 0, 0)
    armed_prev = False

    line_top = int(ph * LINE_ROI_TOP)

    if not args.quiet:
        print("[boot] cap %dx%d  proc %dx%d  serial %s  gui %s" %
              (cw_r, ch_r, pw, ph,
               "off" if args.no_serial else args.port, "on" if gui else "off"))
        print("[boot] waiting for start button" if button else
              "[boot] press SPACE to arm" if gui else
              "[boot] no button, use --autostart or --gui")

    if args.stream:
        _start_stream_server(args.stream_port)

    try:
        while True:
            # ---------- wait for a genuinely new camera frame ---------------
            if cam.seq == last_seq:
                if gui:
                    if _KEYMAP.get(cv2.waitKey(1) & 0xFF) == "quit":
                        break
                else:
                    time.sleep(0.0008)
                continue
            last_seq = cam.seq
            ok, frame = cam.read()
            if not ok or frame is None:
                break
            frame = frame.copy()
            t0 = time.time()

            # ---------- perception ------------------------------------------
            work = cv2.resize(frame, (pw, ph), interpolation=cv2.INTER_AREA)
            img, hsv, rg, gr = pre.run(work)
            m_red, m_grn, s_red, s_grn = build_masks(hsv, rg, gr, gate)

            # find white floor line once per frame (used by detect_pillars Gate 3)
            floor_y = find_floor_row(hsv)

            dets = detect_pillars(m_red, s_red, hsv, "red",   cfg, K, scale,
                                  args.ground, floor_y) + \
                   detect_pillars(m_grn, s_grn, hsv, "green", cfg, K, scale,
                                  args.ground, floor_y)
            tracks = trk.update(dets, t0)
            tracks.sort(key=lambda z: z.dist)

            # black wall mask -> free space profile
            # build_wall_mask() handles adaptive threshold + shape filter internally
            wall = build_wall_mask(hsv)
            fs.update(wall, t0)
            front_mm = fs.front_mm(t0)

            tel = link.tel
            lines.update(hsv[line_top:, :], tel.odo)
            parking = find_parking(hsv, K, scale,
                                   max(60, int(PARK_MARKER_MIN_PIX * area_k)))

            # ---------- start button / arming --------------------------------
            want_arm = False
            if button is not None:
                want_arm = button.is_pressed
            if args.autostart and plan.phase == PH_IDLE and link.alive():
                want_arm = True
            if want_arm and not armed_prev and plan.phase == PH_IDLE:
                plan.arm(link)
            armed_prev = want_arm

            # ---------- link watchdog ---------------------------------------
            if not link.alive() and plan.phase not in (PH_IDLE, PH_DONE):
                plan.disarm(link, "telemetry lost")

            # ---------- plan -------------------------------------------------
            out = plan.step(tracks, fs, lines, parking, tel, t0, link)
            if out is not None:
                cmd = out
                if t0 - last_cmd_t >= 1.0 / CMD_HZ:
                    link.drive(*cmd)
                    last_cmd_t = t0

            target = None
            if plan.target_id is not None:
                for t in tracks:
                    if t.id == plan.target_id:
                        target = t
                        break

            times.append(time.time() - t0)
            fps = 1.0 / (sum(times) / len(times) + 1e-6)
            n += 1

            # ---------- output ------------------------------------------------
            if not gui:
                if not args.quiet and n % 15 == 0:
                    print("%-10s lap%d cor%2d  mode%d off%+5d st%+5d sp%3d "
                          "fl%02d  front%5.0f  %4.1ffps" %
                          (plan.phase, plan.laps + 1, plan.corners, cmd[0],
                           cmd[1], cmd[2], cmd[3], cmd[4], front_mm, fps))
                # push stream even when no local GUI
                if args.stream and n % max(1, args.gui_every) == 0:
                    # draw WITHOUT panel — panel appears in the stream sidebar
                    cam_clean = draw(frame, tracks, target, plan, tel, cmd,
                                     fps, ds, False, front_mm)
                    _push_stream_frames(cam_clean, dets, wall,
                                        tel, cmd, plan, fps, front_mm)
                continue

            if n % max(1, args.gui_every) == 0:
                vis = draw(frame, tracks, target, plan, tel, cmd, fps, ds,
                           panel, front_mm)
                cv2.imshow("wro2026", vis)
                if show_mask:
                    cv2.imshow("mask", cv2.merge((m_grn, parking[1], m_red)))
                if show_wall:
                    cv2.imshow("wall", wall)
                if args.stream:
                    cam_clean = draw(frame, tracks, target, plan, tel, cmd,
                                     fps, ds, False, front_mm)
                    _push_stream_frames(cam_clean, dets, wall,
                                        tel, cmd, plan, fps, front_mm)

                act = _KEYMAP.get(cv2.waitKey(1) & 0xFF)
                if act == "quit":
                    break
                elif act == "arm":
                    if plan.phase == PH_IDLE:
                        plan.arm(link)
                    else:
                        plan.disarm(link, "manual")
                elif act == "reset":
                    trk.reset()
                elif act == "mask":
                    show_mask = not show_mask
                    if not show_mask:
                        cv2.destroyWindow("mask")
                elif act == "wall":
                    show_wall = not show_wall
                    if not show_wall:
                        cv2.destroyWindow("wall")
                elif act == "panel":
                    panel = not panel
                elif act == "gate-":
                    gate = max(gate - 1, -3)
                elif act == "gate+":
                    gate = min(gate + 1, 3)
                elif act == "scale-":
                    scale = round(scale - 0.01, 3)
                elif act == "scale+":
                    scale = round(scale + 0.01, 3)
                elif act == "save":
                    cv2.imwrite("grab_%03d.png" % saves, vis)
                    saves += 1

    except KeyboardInterrupt:
        pass
    finally:
        try:
            link.drive(MODE_IDLE, 0, 0, 0, 0)
            link.run(False)
        except Exception:
            pass
        link.close()
        cam.release()
        if gui:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
