#!/usr/bin/env python3
# =============================================================================
#  D5 TECH  -  WRO 2026  -  MJPEG LIVE STREAM SERVER
#  stream_server.py        Run in a SECOND terminal on the Raspberry Pi
# =============================================================================
#
#  WHAT IT DOES
#  ------------
#  Serves a live MJPEG video stream over Wi-Fi so you can watch the robot camera
#  feed, detections, masks and status from any browser on the same network,
#  without touching the main wro2026_obstacle_pi.py at all.
#
#  Three streams are available:
#      /stream/main   -- annotated frame  (detections, status bar, panel)
#      /stream/mask   -- colour masks     (green | magenta | red channels)
#      /stream/wall   -- black-wall mask
#
#  HOW TO RUN
#  ----------
#  Terminal 1  (robot):
#      python3 wro2026_obstacle_pi.py --port /dev/ttyACM0 --no-gui
#
#  Terminal 2  (stream server - start anytime):
#      python3 stream_server.py
#
#  Browser  (laptop / phone, same Wi-Fi):
#      http://<Pi_IP>:8080
#      e.g.  http://192.168.1.25:8080
#
#  HOW IT WORKS
#  ------------
#  This file IMPORTS the same perception functions from wro2026_obstacle_pi.py,
#  opens its OWN camera handle, runs perception in its own thread, and serves
#  MJPEG over HTTP.  The main robot program keeps running completely independently.
#
#  CAMERA NOTE
#  -----------
#  On Pi 5 with libcamera-based V4L2, /dev/video0 can normally be opened by
#  two processes at once.  If you get a "Device or resource busy" error, use
#  a dedicated USB webcam for the stream and pass --camera 1.
#
#  DEPENDENCIES  (already installed for the main program)
#  ------------
#      pip install opencv-python numpy
#
# =============================================================================

import argparse
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

# ---------------------------------------------------------------------------
#  Import the main robot module so we reuse all its perception code
# ---------------------------------------------------------------------------
import importlib.util
import pathlib

_HERE = pathlib.Path(__file__).resolve().parent
_MAIN = _HERE / "wro2026_obstacle_pi.py"

spec = importlib.util.spec_from_file_location("wro_main", str(_MAIN))
wro  = importlib.util.module_from_spec(spec)
spec.loader.exec_module(wro)          # runs module-level code

# ---- pull symbols into local scope -----------------------------------------
build_masks    = wro.build_masks
find_floor_row = wro.find_floor_row
detect_pillars = wro.detect_pillars
find_parking   = wro.find_parking
build_wall_mask = wro.build_wall_mask
Preproc        = wro.Preproc
Tracker        = wro.Tracker
FreeSpace      = wro.FreeSpace
LineWatch      = wro.LineWatch
draw_frame     = wro.draw       # renamed to avoid shadowing builtins
FONT           = wro.FONT
FX, FY, CX, CY         = wro.FX, wro.FY, wro.CX, wro.CY
BASE_W, BASE_H          = wro.BASE_W, wro.BASE_H
MATCH_DIST_640          = wro.MATCH_DIST_640
MIN_AREA_640            = wro.MIN_AREA_640
MIN_W_640, MIN_H_640    = wro.MIN_W_640, wro.MIN_H_640
LINE_MIN_PIX            = getattr(wro, "LINE_MIN_PIX",           300)
PARK_MARKER_MIN_PIX     = getattr(wro, "PARK_MARKER_MIN_PIX",    200)
LINE_ROI_TOP            = getattr(wro, "LINE_ROI_TOP",           0.60)

# =============================================================================
#  GLOBAL JPEG BUFFERS  (written by capture thread, read by HTTP threads)
# =============================================================================
_lock_main = threading.Lock()
_lock_mask = threading.Lock()
_lock_wall = threading.Lock()

_MAIN_REF  = [b""]
_MASK_REF  = [b""]
_WALL_REF  = [b""]

_ev_main   = threading.Event()
_ev_mask   = threading.Event()
_ev_wall   = threading.Event()

# =============================================================================
#  FAKE PLAN / TELEMETRY / COMMAND for draw() - no Teensy needed
# =============================================================================
class _FakePlan:
    phase     = "STREAM"
    laps      = 0
    corners   = 0
    target_id = None
    msg       = ""

class _FakeTel:
    left  = 0.0;  front = 0.0;  right = 0.0
    yaw   = 0.0;  odo   = 0.0;  rpm   = 0.0
    servo = 90

_fake_plan = _FakePlan()
_fake_tel  = _FakeTel()
_fake_cmd  = (0, 0, 0, 0, 0)

# =============================================================================
#  CAPTURE + PERCEPTION THREAD
# =============================================================================
def _encode(img, quality):
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return buf.tobytes() if ok else b""


def capture_loop(camera_src, proc_frac, scale, quality, use_ground):
    # open camera
    if isinstance(camera_src, int):
        cap = cv2.VideoCapture(camera_src, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap = cv2.VideoCapture(camera_src)
    else:
        cap = cv2.VideoCapture(camera_src)

    if not cap.isOpened():
        print("[stream] ERROR: cannot open camera", camera_src, file=sys.stderr)
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)

    cw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    ch = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    pw      = max(192, int(cw * proc_frac) // 2 * 2)
    ph      = max(144, int(ch * proc_frac) // 2 * 2)
    kx, ky  = pw / BASE_W, ph / BASE_H
    K       = (FX*kx, FY*ky, CX*kx, CY*ky)
    area_k  = kx * ky
    cfg     = {"min_area": max(50, int(MIN_AREA_640*area_k)),
               "min_w":    max(4,  int(MIN_W_640*kx)),
               "min_h":    max(8,  int(MIN_H_640*ky))}
    ds        = cw / float(pw)
    line_top  = int(ph * LINE_ROI_TOP)

    pre   = Preproc(use_wb=True)
    trk   = Tracker(MATCH_DIST_640 * kx)
    fs    = FreeSpace(K, pw, ph, step=max(2, int(4*kx)))
    lines = LineWatch(int(LINE_MIN_PIX * area_k))
    times = deque(maxlen=25)
    gate  = 0

    print("[stream] cap %dx%d  proc %dx%d  scale=%.2f" % (cw,ch,pw,ph,scale))

    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            time.sleep(0.01)
            continue
        t0 = time.time()

        work = cv2.resize(frame, (pw, ph), interpolation=cv2.INTER_AREA)
        img, hsv, rg, gr = pre.run(work)
        m_red, m_grn, s_red, s_grn = build_masks(hsv, rg, gr, gate)

        floor_y = find_floor_row(hsv)

        dets = (detect_pillars(m_red, s_red, hsv, "red",   cfg, K, scale, use_ground, floor_y) +
                detect_pillars(m_grn, s_grn, hsv, "green", cfg, K, scale, use_ground, floor_y))
        tracks = trk.update(dets, t0)
        tracks.sort(key=lambda z: z.dist)

        # use the SAME wall mask the robot actually drives on (adaptive
        # global+local V threshold, line-excluding saturation gate, wide-
        # rectangle shape filter) so this stream is not misleading
        wall = build_wall_mask(hsv)
        fs.update(wall, t0)
        front_mm = fs.front_mm(t0)

        lines.update(hsv[line_top:, :], 0)
        parking = find_parking(hsv, K, scale,
                               max(60, int(PARK_MARKER_MIN_PIX * area_k)))

        times.append(time.time() - t0)
        fps = 1.0 / (sum(times) / len(times) + 1e-6)

        # -- annotated main frame --
        vis = draw_frame(frame.copy(), tracks, None,
                         _fake_plan, _fake_tel, _fake_cmd, fps, ds, True, front_mm)
        with _lock_main:
            _MAIN_REF[0] = _encode(vis, quality)
        _ev_main.set(); _ev_main.clear()

        # -- colour mask (B=green, G=magenta, R=red) --
        mask_bgr  = cv2.merge((m_grn, parking[1], m_red))
        mask_disp = cv2.resize(mask_bgr, (cw, ch), interpolation=cv2.INTER_NEAREST)
        cv2.putText(mask_disp, "B=green  G=magenta  R=red",
                    (6, 22), FONT, 0.5, (255,255,255), 1, cv2.LINE_AA)
        with _lock_mask:
            _MASK_REF[0] = _encode(mask_disp, quality)
        _ev_mask.set(); _ev_mask.clear()

        # -- wall mask --
        wall_disp = cv2.resize(wall, (cw, ch), interpolation=cv2.INTER_NEAREST)
        wall_bgr  = cv2.cvtColor(wall_disp, cv2.COLOR_GRAY2BGR)
        cv2.putText(wall_bgr, "wall mask (white=dark objects)",
                    (6, 22), FONT, 0.5, (0,255,200), 1, cv2.LINE_AA)
        with _lock_wall:
            _WALL_REF[0] = _encode(wall_bgr, quality)
        _ev_wall.set(); _ev_wall.clear()


# =============================================================================
#  HTTP + MJPEG SERVER
# =============================================================================
_BOUNDARY = b"mjpegboundary"

_HTML = b"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>D5 TECH - WRO 2026 Live Stream</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#111;color:#eee;font-family:monospace}
h1{text-align:center;padding:10px;font-size:1.05em;background:#222;border-bottom:1px solid #444}
.tabs{display:flex;background:#1a1a1a;border-bottom:1px solid #333}
.tabs button{flex:1;padding:9px 0;background:#1a1a1a;color:#888;border:none;
  border-right:1px solid #333;cursor:pointer;font-size:.82em;letter-spacing:1px}
.tabs button.on{background:#2a2a2a;color:#0cf;border-bottom:3px solid #0cf}
.wrap{display:flex;justify-content:center;padding:10px}
.wrap img{max-width:100%;max-height:80vh;border:2px solid #333;border-radius:4px}
.info{text-align:center;padding:6px;font-size:.72em;color:#555}
</style>
</head>
<body>
<h1>&#127907; D5 TECH &mdash; WRO 2026 &mdash; Live Camera Stream</h1>
<div class="tabs">
  <button class="on"  onclick="go('main',this)">MAIN (detections)</button>
  <button onclick="go('mask',this)">MASK</button>
  <button onclick="go('wall',this)">WALL</button>
</div>
<div class="wrap"><img id="img" src="/stream/main" alt="stream"/></div>
<div class="info">Tap a tab to switch &bull; Auto-reconnects on drop</div>
<script>
function go(n,b){
  document.querySelectorAll('.tabs button').forEach(x=>x.classList.remove('on'));
  b.classList.add('on');
  document.getElementById('img').src='/stream/'+n+'?t='+Date.now();
}
</script>
</body>
</html>"""


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *_): pass     # silence request logs

    def _mjpeg(self, lock, ref, ev):
        self.send_response(200)
        self.send_header("Content-Type",
                         "multipart/x-mixed-replace; boundary=" + _BOUNDARY.decode())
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
                hdr = (b"--" + _BOUNDARY + b"\r\n"
                       b"Content-Type: image/jpeg\r\n"
                       b"Content-Length: " + str(len(data)).encode() + b"\r\n\r\n")
                self.wfile.write(hdr + data + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(_HTML)))
            self.end_headers()
            self.wfile.write(_HTML)
        elif path == "/stream/main":
            self._mjpeg(_lock_main, _MAIN_REF, _ev_main)
        elif path == "/stream/mask":
            self._mjpeg(_lock_mask, _MASK_REF, _ev_mask)
        elif path == "/stream/wall":
            self._mjpeg(_lock_wall, _WALL_REF, _ev_wall)
        else:
            self.send_error(404)


# =============================================================================
#  ENTRY POINT
# =============================================================================
def main():
    ap = argparse.ArgumentParser(
        description="WRO 2026 MJPEG stream server - run in a second terminal")
    ap.add_argument("--camera",  default=0,
                    help="Camera index (int) or path, e.g. 0 or /dev/video0")
    ap.add_argument("--port",    type=int, default=8080)
    ap.add_argument("--proc",    type=float, default=0.5,
                    help="Processing res fraction 0.25-1.0 (default 0.5)")
    ap.add_argument("--quality", type=int, default=75,
                    help="JPEG quality 1-100 (default 75)")
    ap.add_argument("--scale",   type=float, default=1.0,
                    help="Distance calibration scale")
    ap.add_argument("--ground",  action="store_true",
                    help="Use ground-projection model")
    args = ap.parse_args()

    try:
        cam_src = int(args.camera)
    except (ValueError, TypeError):
        cam_src = args.camera

    threading.Thread(
        target=capture_loop,
        args=(cam_src, args.proc, args.scale, args.quality, args.ground),
        daemon=True).start()

    print("[stream] waiting for first frame ...")
    _ev_main.wait(timeout=10.0)

    srv = ThreadingHTTPServer(("0.0.0.0", args.port), _Handler)
    print("[stream] =============================================")
    print("[stream]  Open in browser:  http://<Pi_IP>:%d" % args.port)
    print("[stream]    /stream/main  - annotated detections")
    print("[stream]    /stream/mask  - colour masks")
    print("[stream]    /stream/wall  - wall mask")
    print("[stream]  Ctrl-C to stop")
    print("[stream] =============================================")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n[stream] stopped.")


if __name__ == "__main__":
    main()
