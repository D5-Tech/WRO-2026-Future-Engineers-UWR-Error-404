#!/usr/bin/env python3
# =============================================================================
#  D5 TECH - WRO 2026 Future Engineers        pillar_vision.py   (v3 - Pi build)
#  RED / GREEN PILLAR VISION  -  50 x 50 x 100 mm pillars
#
#  v3 = SPEED / STARTUP build for Raspberry Pi 5. Same accuracy, same splitter.
#   startup :  explicit V4L2 backend (no backend probing = seconds saved),
#              no FOURCC renegotiation unless asked, non-blocking warm-up,
#              pyserial imported only if --port is given.
#   runtime :  LAB colour conversion DELETED  -> replaced by an R-G channel
#              difference (same red/green vote, ~4x cheaper).
#              per-frame connected-components hysteresis REPLACED by a
#              per-contour evidence check (same filtering, ~1.2 ms cheaper).
#              horizon is CROPPED, not blanked - fewer pixels touched everywhere.
#              one 3-channel LUT for white balance, gains refreshed every 8th
#              frame only. Morphology reduced to open3 + close5 x1.
#              detection runs at --proc scale, intrinsics auto-scaled with it.
#   gui     :  --gui-every N  (draw 1 frame in N; X11 on the Pi is the slowest
#              thing in the loop). --headless for the robot.
#
#  v4 fixes the double-drawn / flickering overlay:
#    * the loop now waits for a GENUINELY NEW camera frame (frame sequence
#      counter). Before, the loop ran ~400 fps against a 30 fps camera and
#      redrew the SAME buffer a dozen times -> stacked rectangles + smeared
#      text, which is exactly what you saw.
#    * overlay is drawn on a copy, never on the grabber's buffer.
#    * duplicate detections merged (IoU NMS) before tracking.
#    * tracker matches by IoU first, then centroid, and COASTS through short
#      dropouts instead of deleting the track -> IDs stay put, box stops
#      blinking.
#    * box width/height are One-Euro smoothed too, so the rectangle sits still.
#    * HUD: fps right-aligned properly, panel no longer collides with labels.
#
#  Tune on the laptop :  python3 pillar_vision.py
#  Run on the car     :  python3 pillar_vision.py --headless --port /dev/ttyACM0
#
#  Keys : q quit | r reset | m mask | p panel | s save
#         [ ]  colour gate loose/tight        - =  distance trim -/+
# =============================================================================

import argparse
import math
import os
import sys
import threading
import time
from collections import deque

_T0 = time.time()
import cv2                      # noqa: E402
import numpy as np              # noqa: E402
_T_IMPORT = time.time() - _T0

# =============================================================================
# 1. CALIBRATION  (values are for 640x480 - they are auto-scaled if you run
#                  at another resolution, do not edit them for that)
# =============================================================================
FX, FY = 692.0, 646.0
CX, CY = 320.0, 240.0
BASE_W, BASE_H = 640.0, 480.0

REAL_HEIGHT_MM = 100.0
REAL_WIDTH_MM = 50.0
DIAG_WIDTH_MM = 70.7            # 50x50 pillar seen corner-on

DIST_SCALE = 1.00               # trim: pillar at exactly 50.0 cm -> 50.0/reading
                                # (or press '=' / '-' live, k value in top right)

CAM_HEIGHT_MM = 95.0            # only used with --ground
CAM_PITCH_DEG = 12.0
GROUND_BLEND = 0.55

# =============================================================================
# 2. COLOUR MODEL - wide bands + lighting-independent R-G vote
# =============================================================================
RED_1_LOWER = np.array([0,   70,  45], np.uint8)
RED_1_UPPER = np.array([12, 255, 255], np.uint8)
RED_2_LOWER = np.array([163, 70,  45], np.uint8)
RED_2_UPPER = np.array([180, 255, 255], np.uint8)
GREEN_LOWER = np.array([33,  50,  35], np.uint8)
GREEN_UPPER = np.array([92, 255, 255], np.uint8)

RG_MARGIN = 26                  # R-G (or G-R) needed to call it a strong pixel
SPEC_V_MIN, SPEC_S_MAX = 235, 60
CORE_RATIO = 0.12

# =============================================================================
# 3. SHAPE / NOISE FILTERS   (given at 640x480, scaled by area internally)
# =============================================================================
MIN_AREA_640 = 700
MIN_W_640, MIN_H_640 = 10, 20
MIN_ASPECT, MAX_ASPECT = 0.16, 1.00
MIN_EXTENT = 0.58
MIN_SOLIDITY = 0.80
MIN_CORNERS = 4
HORIZON_Y_640 = 0               # set ~140 on the car -> everything above is cut

EXPECT_RATIO = (DIAG_WIDTH_MM / REAL_HEIGHT_MM) * (FX / FY)
FORCE_SPLIT_RATIO = EXPECT_RATIO * 1.25
STEP_T, VALLEY_T = 0.16, 0.38
SPLIT_MARGIN, SPLIT_ACCEPT, MAX_SPLIT_DEPTH = 0.22, 1.25, 2

MATCH_DIST_640 = 80
MAX_MISSES, MIN_HITS = 8, 2      # 8 frames of coasting ~ 0.25 s at 30 fps
COAST_DRAW = 4                   # keep drawing a track this many missed frames
MATCH_IOU = 0.25                 # IoU is tried before centroid distance
NMS_IOU = 0.50                   # merge duplicate detections of same colour
ONE_EURO_MINCUT, ONE_EURO_BETA = 0.9, 0.35

COL = {"red": (40, 40, 235), "green": (60, 210, 60)}
KER3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
KER5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
FONT = cv2.FONT_HERSHEY_SIMPLEX


# =============================================================================
#                          ONE-EURO FILTER
# =============================================================================
class OneEuro:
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
#                    CAMERA - fast open, always-latest frame
# =============================================================================
class Grabber:
    def __init__(self, src, w, h, mjpg=False, is_file=False, fps=60):
        if is_file:
            self.cap = cv2.VideoCapture(src)
        else:
            # explicit backend = no probing of gstreamer/ffmpeg (big startup win)
            api = cv2.CAP_V4L2 if hasattr(cv2, "CAP_V4L2") else cv2.CAP_ANY
            self.cap = cv2.VideoCapture(src, api)
            if not self.cap.isOpened():
                self.cap = cv2.VideoCapture(src)
            if mjpg:          # only if you really need 640x480@30+ on a USB cam
                self.cap.set(cv2.CAP_PROP_FOURCC,
                             cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.is_file = is_file
        self.frame = None
        self.ok = False
        self.stop = False
        self.seq = 0                # increments on every genuinely new frame
        if not is_file:
            self.th = threading.Thread(target=self._loop, daemon=True)
            self.th.start()
            t0 = time.time()                       # non-blocking warm-up
            while self.frame is None and time.time() - t0 < 5.0:
                time.sleep(0.005)
        else:
            self.ok, self.frame = self.cap.read()

    def _loop(self):
        while not self.stop:
            ok = self.cap.grab()
            if not ok:
                time.sleep(0.003)
                continue
            ok, f = self.cap.retrieve()
            if ok:
                self.frame, self.ok = f, True
                self.seq += 1

    def read(self):
        if self.is_file:
            ok, f = self.cap.read()
            if ok:
                self.seq += 1
            return ok, f
        return self.ok, self.frame          # newest frame, no queue lag

    def release(self):
        self.stop = True
        time.sleep(0.05)
        self.cap.release()


# =============================================================================
#                        PREPROCESS  (cheap version)
# =============================================================================
class Preproc:
    def __init__(self, use_wb=True, refresh=8):
        self.use_wb = use_wb
        self.refresh = refresh
        self.n = 0
        self.gain = np.ones(3, np.float32)
        self.lut = np.tile(np.arange(256, dtype=np.uint8)[None, :, None], (1, 1, 3))

    def _update_lut(self, bgr):
        m = cv2.mean(cv2.resize(bgr, (64, 48), interpolation=cv2.INTER_NEAREST))[:3]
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
            img = cv2.LUT(bgr, self.lut)           # one call for all 3 channels
        self.n += 1
        img = cv2.GaussianBlur(img, (3, 3), 0)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        # lighting-independent red/green vote, no LAB conversion needed
        rg = cv2.subtract(img[:, :, 2], img[:, :, 1])      # red dominance
        gr = cv2.subtract(img[:, :, 1], img[:, :, 2])      # green dominance
        return hsv, rg, gr


def core_ok(strong_roi, part_roi, area):
    """Strong-evidence check, done per candidate contour instead of per
    connected component of the whole frame - same result, ~1.2 ms cheaper."""
    return cv2.countNonZero(cv2.bitwise_and(strong_roi, part_roi)) >= \
        CORE_RATIO * area


def build_masks(hsv, rg, gr, gate):
    """Returns wide masks + strong (lighting-independent) evidence masks."""
    s_off = 12 * gate
    r1 = RED_1_LOWER.copy(); r1[1] = max(25, int(RED_1_LOWER[1]) + s_off)
    r2 = RED_2_LOWER.copy(); r2[1] = max(25, int(RED_2_LOWER[1]) + s_off)
    gl = GREEN_LOWER.copy(); gl[1] = max(25, int(GREEN_LOWER[1]) + s_off)

    m_red = cv2.inRange(hsv, r1, RED_1_UPPER)
    cv2.bitwise_or(m_red, cv2.inRange(hsv, r2, RED_2_UPPER), dst=m_red)
    m_grn = cv2.inRange(hsv, gl, GREEN_UPPER)

    spec = cv2.inRange(hsv, np.array([0, 0, SPEC_V_MIN], np.uint8),
                       np.array([180, SPEC_S_MAX, 255], np.uint8))
    cv2.bitwise_not(spec, dst=spec)
    cv2.bitwise_and(m_red, spec, dst=m_red)
    cv2.bitwise_and(m_grn, spec, dst=m_grn)

    thr = max(8, RG_MARGIN + 5 * gate)
    s_red = cv2.bitwise_and(m_red, cv2.compare(rg, thr, cv2.CMP_GT))
    s_grn = cv2.bitwise_and(m_grn, cv2.compare(gr, thr, cv2.CMP_GT))

    for m in (m_red, m_grn):
        cv2.morphologyEx(m, cv2.MORPH_OPEN, KER3, dst=m)
        cv2.morphologyEx(m, cv2.MORPH_CLOSE, KER5, dst=m)
    return m_red, m_grn, s_red, s_grn


# =============================================================================
#            SAME-COLOUR SPLITTER  ("two boxes, never one box")
# =============================================================================
def smooth1d(a, k):
    if k < 3:
        return a.astype(np.float32)
    return np.convolve(a.astype(np.float32), np.ones(k, np.float32) / k, "same")


def find_split_column(sub, min_w):
    """bottom-edge STEP (nearer pillar's base sits lower), top-edge STEP,
    projection VALLEY. Any strong one means this blob is two pillars."""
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
        return [(sub, x0, y0, False, False)]      # no phantom cuts
    out = []
    for part, ox, cl, cr in ((left, x0, False, True), (right, x0 + x, True, False)):
        for m, mx, my, tl, tr in split_blob(part, ox, y0, cfg, depth + 1):
            out.append((m, mx, my, tl or cl, tr or cr))
    return out


# =============================================================================
#                            MEASUREMENT
# =============================================================================
class Det:
    __slots__ = ("color", "x", "y", "w", "h", "cx", "cy", "dist", "lat",
                 "ang", "occ", "src")


def robust_height(part):
    cols = (part > 0).sum(axis=0)
    cols = cols[cols > 0]
    return float(np.percentile(cols, 75)) if cols.size else 0.0


def detect(mask, strong, color, cfg, K, y_off, scale, use_ground):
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
            if not core_ok(strong[Y:Y + ph, X:X + pw], proi, area):
                continue                      # wide band, but no real evidence
            occ = tl or tr
            hr = robust_height(proi)
            hh = hr if hr > 0.6 * ph else ph
            h_ok = Y > 1 and (Y + ph) < H - 2
            w_ok = (not occ) and X > 1 and (X + pw) < W - 2

            d_h = (fy * REAL_HEIGHT_MM) / max(hh, 1.0)
            d_w = (fx * (REAL_WIDTH_MM + DIAG_WIDTH_MM) * 0.5) / max(pw, 1.0)
            if h_ok:
                d, src = d_h, "H"
            elif w_ok:
                d, src = d_w, "W"
            else:
                d, src = 0.65 * d_h + 0.35 * d_w, "?"

            Yf = Y + y_off
            if use_ground:
                dep = math.radians(CAM_PITCH_DEG) + math.atan2(Yf + ph - cy, fy)
                if dep > 0.035:
                    dg = CAM_HEIGHT_MM / math.tan(dep)
                    if 0.3 * d < dg < 3.0 * d:
                        d = (1 - GROUND_BLEND) * d + GROUND_BLEND * dg
                        src = "G"

            d_cm = d * scale / 10.0
            lat = (X + pw * 0.5 - cx) * (d_cm * 10.0) / fx
            o = Det()
            o.color, o.x, o.y, o.w, o.h = color, X, Yf, pw, ph
            o.cx, o.cy = X + pw * .5, Yf + ph * .5
            o.dist, o.lat = d_cm, lat
            o.ang = math.degrees(math.atan2(lat, d_cm * 10.0))
            o.occ, o.src = occ, src
            out.append(o)
    return out


# =============================================================================
#                    DUPLICATE SUPPRESSION  (one box per pillar)
# =============================================================================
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
    """Two overlapping detections of the SAME colour on the same pillar are
    merged (keep the bigger one). Genuine front/back pillars barely overlap in
    IoU terms, so real pairs survive."""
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
#                               TRACKER
# =============================================================================
class Track:
    _next = 1

    def __init__(self, d, t):
        self.id = Track._next
        Track._next += 1
        self.color, self.d = d.color, d
        self.f_d = OneEuro()
        self.f_x, self.f_y = OneEuro(1.4, .5), OneEuro(1.4, .5)
        self.f_w, self.f_h = OneEuro(1.2, .4), OneEuro(1.2, .4)
        self.dist = self.f_d(d.dist, t)
        self.sx, self.sy = self.f_x(d.x, t), self.f_y(d.y, t)
        self.sw, self.sh = self.f_w(d.w, t), self.f_h(d.h, t)
        self.hits, self.misses = 1, 0

    def update(self, d, t):
        self.d = d
        self.dist = self.f_d(d.dist, t)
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
                    score = 1.0 + ov                       # IoU match preferred
                elif dd < self.gate:
                    score = 1.0 - dd / self.gate           # fall back to centroid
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
            # never spawn a second track on top of an existing one
            if any(iou(box, z.box())[0] > 0.35 and z.color == d.color
                   for z in self.tracks):
                continue
            self.tracks.append(Track(d, t))

        return [z for z in self.tracks if z.ready and z.misses <= COAST_DRAW]


# =============================================================================
#                                  HUD
# =============================================================================
def chip(img, text, x, y, col, sc=0.52, th=1, pad=4):
    (tw, thh), _ = cv2.getTextSize(text, FONT, sc, th)
    x = int(np.clip(x, 2, img.shape[1] - tw - 2 * pad - 2))
    y = int(np.clip(y, thh + 2 * pad + 2, img.shape[0] - 2))
    cv2.rectangle(img, (x, y - thh - 2 * pad), (x + tw + 2 * pad, y), col, -1)
    cv2.putText(img, text, (x + pad, y - pad), FONT, sc, (0, 0, 0), th, cv2.LINE_AA)
    return (x, y - thh - 2 * pad, x + tw + 2 * pad, y)


def _ov(a, b):
    return not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1])


def draw(frame, tracks, nearest, fps, gate, scale, panel, ds):
    H, W = frame.shape[:2]
    placed = []

    # reserve the HUD areas so no label chip is ever drawn under them
    placed.append((0, 0, W, 32))
    n_rows = min(len(tracks), 6)
    if panel and n_rows:
        placed.append((6, 36, 214, 56 + 18 * n_rows))

    for t in sorted(tracks, key=lambda z: -z.dist):
        c = COL[t.color]
        if t.coasting:                       # short dropout: dim, do not blink
            c = tuple(int(v * 0.55) for v in c)
        x, y = int(t.sx * ds), int(t.sy * ds)
        w, h = int(t.sw * ds), int(t.sh * ds)
        cv2.rectangle(frame, (x, y), (x + w, y + h), c,
                      3 if t is nearest else 2)
        cv2.drawMarker(frame, (x + w // 2, y + h // 2), c, cv2.MARKER_CROSS, 9, 1)

        ly = y - 6
        for _ in range(8):
            box = (x, ly - 20, x + 132, ly + 16)
            if not any(_ov(box, p) for p in placed):
                break
            ly += 22
        placed.append(chip(frame, f"#{t.id} {t.dist:.1f}cm", x, ly, c))
        cv2.putText(frame, f"{t.d.lat/10:+.1f}cm {t.d.ang:+.0f}d [{t.d.src}]"
                    + (" OCC" if t.d.occ else ""), (x + 2, min(ly + 15, H - 4)),
                    FONT, 0.40, c, 1, cv2.LINE_AA)

    # ---------------- top bar ----------------
    cv2.rectangle(frame, (0, 0), (W, 32), (18, 18, 18), -1)
    stat = f"{fps:4.1f}fps  n{len(tracks)}  g{gate:+d}  k{scale:.2f}"
    (sw, _), _ = cv2.getTextSize(stat, FONT, 0.44, 1)
    cv2.putText(frame, stat, (W - sw - 8, 21), FONT, 0.44, (225, 225, 225), 1,
                cv2.LINE_AA)
    if nearest:
        cv2.rectangle(frame, (0, 0), (6, 32), COL[nearest.color], -1)
        txt = (f"NEAREST {'RED' if nearest.color=='red' else 'GREEN'} "
               f"{nearest.dist:.1f}cm   off {nearest.d.lat/10:+.1f}cm   "
               f"{nearest.d.ang:+.0f}deg")
        fs = 0.56
        while cv2.getTextSize(txt, FONT, fs, 2)[0][0] > W - sw - 30 and fs > 0.34:
            fs -= 0.04
        cv2.putText(frame, txt, (12, 22), FONT, fs, COL[nearest.color], 2,
                    cv2.LINE_AA)
    else:
        cv2.putText(frame, "NEAREST  --  no pillar", (12, 22), FONT, 0.56,
                    (165, 165, 165), 2, cv2.LINE_AA)

    # ---------------- side panel ----------------
    if panel and n_rows:
        y1, y2 = 36, 56 + 18 * n_rows
        roi = frame[y1:y2, 6:214]
        cv2.addWeighted(roi, 0.25, np.full_like(roi, 22), 0.75, 0, roi)
        cv2.putText(frame, "ID   C   DIST     OFF", (12, 52), FONT, 0.42,
                    (195, 195, 195), 1, cv2.LINE_AA)
        for i, t in enumerate(tracks[:n_rows]):
            c = COL[t.color] if not t.coasting else (140, 140, 140)
            cv2.putText(frame, f"{t.id:<4d} {'R' if t.color=='red' else 'G'}  "
                        f"{t.dist:6.1f}cm {t.d.lat/10:+5.1f}",
                        (12, 70 + 18 * i), FONT, 0.44, c, 1, cv2.LINE_AA)
    return frame


def serial_line(tracks):
    """$P,<n>,<id>:R|G:<cm*10>:<lat_mm>:<ang*10>;...*<xor>"""
    body = f"P,{len(tracks)}," + ";".join(
        f"{t.id}:{'R' if t.color=='red' else 'G'}:{int(round(t.dist*10))}:"
        f"{int(round(t.d.lat))}:{int(round(t.d.ang*10))}" for t in tracks)
    chk = 0
    for ch in body:
        chk ^= ord(ch)
    return f"${body}*{chk:02X}\n"


# =============================================================================
#                                  MAIN
# =============================================================================
_KEYMAP = {ord("q"): "quit", 27: "quit", ord("r"): "reset", ord("m"): "mask",
           ord("p"): "panel", ord("["): "gate-", ord("]"): "gate+",
           ord("-"): "scale-", ord("="): "scale+", ord("+"): "scale+",
           ord("s"): "save"}


def _keys(k):
    return _KEYMAP.get(k)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--video", type=str, default=None)
    ap.add_argument("--port", type=str, default=None)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--cap", type=str, default="640x480", help="capture size")
    ap.add_argument("--proc", type=float, default=0.5, help="detect at this scale")
    ap.add_argument("--mjpg", action="store_true", help="force MJPG (slower open)")
    ap.add_argument("--threads", type=int, default=2)
    ap.add_argument("--headless", action="store_true", help="no window")
    ap.add_argument("--gui-every", type=int, default=1,
                    help="draw 1 frame in N (raise it on the Pi)")
    ap.add_argument("--ground", action="store_true")
    ap.add_argument("--no-wb", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--scale", type=float, default=DIST_SCALE)
    args = ap.parse_args()

    cw, ch = (int(v) for v in args.cap.lower().split("x"))
    cv2.setUseOptimized(True)
    try:
        cv2.setNumThreads(max(1, args.threads))     # 4 threads on tiny images
    except Exception:                               # costs more than it saves
        pass
    os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")

    t_open = time.time()
    cap = Grabber(args.video if args.video else args.cam, cw, ch,
                  mjpg=args.mjpg, is_file=bool(args.video))
    if cap.frame is None:
        sys.exit("camera/video not opened")
    t_open = time.time() - t_open
    ch_r, cw_r = cap.frame.shape[:2]

    ser = None
    if args.port:
        try:
            import serial                            # imported only if needed
            ser = serial.Serial(args.port, args.baud, timeout=0)
        except Exception as e:
            print("serial off:", e)

    # ---- processing resolution + auto-scaled intrinsics ----------------------
    pw = max(160, int(cw_r * args.proc) // 2 * 2)
    ph = max(120, int(ch_r * args.proc) // 2 * 2)
    kx, ky = pw / BASE_W, ph / BASE_H
    horizon = int(HORIZON_Y_640 * ky)
    K = (FX * kx, FY * ky, CX * kx, CY * ky)
    area_k = kx * ky
    cfg = {"min_area": max(60, int(MIN_AREA_640 * area_k)),
           "min_w": max(5, int(MIN_W_640 * kx)),
           "min_h": max(9, int(MIN_H_640 * ky))}
    ds = cw_r / float(pw)                            # proc -> display scale

    pre = Preproc(use_wb=not args.no_wb)
    trk = Tracker(MATCH_DIST_640 * kx)
    times = deque(maxlen=25)
    gate, scale, panel, show_mask, saves = 0, args.scale, True, False, 0
    gui = (not args.headless) and args.gui_every > 0
    n, last_seq = 0, -1

    if not args.quiet:
        print(f"[boot] import {_T_IMPORT*1000:5.0f} ms | camera {t_open*1000:5.0f} ms"
              f" | cap {cw_r}x{ch_r} | proc {pw}x{ph} | gui {'on' if gui else 'off'}")

    while True:
        # ---- wait for a GENUINELY NEW frame -------------------------------
        # (without this the loop reprocesses and REDRAWS the same buffer many
        #  times per camera frame -> stacked boxes, smeared text, wasted CPU)
        if cap.seq == last_seq:
            if gui:
                if _keys(cv2.waitKey(1) & 0xFF) == "quit":
                    break
            else:
                time.sleep(0.0008)
            continue
        last_seq = cap.seq
        ok, frame = cap.read()
        if not ok or frame is None:
            break
        frame = frame.copy()            # never draw on the grabber's buffer
        t0 = time.time()

        work = cv2.resize(frame, (pw, ph), interpolation=cv2.INTER_AREA)
        if horizon > 0:
            work = work[horizon:, :]                 # CROP, not blank
        hsv, rg, gr = pre.run(work)
        m_red, m_grn, s_red, s_grn = build_masks(hsv, rg, gr, gate)

        dets = detect(m_red, s_red, "red", cfg, K, horizon, scale, args.ground) \
            + detect(m_grn, s_grn, "green", cfg, K, horizon, scale, args.ground)

        tracks = trk.update(dets, t0)
        tracks.sort(key=lambda z: z.dist)
        nearest = tracks[0] if tracks else None

        if ser:
            try:
                ser.write(serial_line(tracks).encode())
            except Exception:
                pass

        times.append(time.time() - t0)
        fps = 1.0 / (sum(times) / len(times) + 1e-6)
        n += 1

        if not gui:
            if not args.quiet and n % 10 == 0:
                if nearest:
                    print(f"{nearest.color:5s} {nearest.dist:6.1f}cm "
                          f"lat{nearest.d.lat:+7.1f}mm n={len(tracks)} {fps:5.1f}fps")
                else:
                    print(f"--    n=0 {fps:5.1f}fps")
            continue

        if n % args.gui_every == 0:
            out = draw(frame, tracks, nearest, fps, gate, scale, panel, ds)
            cv2.imshow("pillars", out)
            if show_mask:
                cv2.imshow("mask", cv2.merge((m_grn, m_grn, m_red)))
            act = _keys(cv2.waitKey(1) & 0xFF)
            if act == "quit":
                break
            elif act == "reset":
                trk.reset()
            elif act == "mask":
                show_mask = not show_mask
                if not show_mask:
                    cv2.destroyWindow("mask")
            elif act == "panel":
                panel = not panel
            elif act == "gate-":
                gate = max(gate - 1, -3)
            elif act == "gate+":
                gate = min(gate + 1, 3)
            elif act == "scale-":
                scale = round(scale - 0.01, 3); print("DIST_SCALE =", scale)
            elif act == "scale+":
                scale = round(scale + 0.01, 3); print("DIST_SCALE =", scale)
            elif act == "save":
                cv2.imwrite(f"grab_{saves:03d}.png", out); saves += 1

    cap.release()
    if gui:
        cv2.destroyAllWindows()
    if ser:
        ser.close()


if __name__ == "__main__":
    main()
