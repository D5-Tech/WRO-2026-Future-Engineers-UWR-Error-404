# 💻 Source Code

## Overview

The robot uses a **dual-brain architecture** with two separate codebases:

| Brain | Hardware | Language | Folder |
|-------|----------|----------|--------|
| Low-Level Control | Teensy 4.1 | C++ / Arduino | `Teensy/` |
| High-Level Vision | Raspberry Pi 5 | Python 3 + OpenCV | `RaspberryPi/` |

---

## Teensy/ — Firmware (C++ / Arduino)

| File | Challenge | Description |
|------|-----------|-------------|
| `wro2026_open_challenge.ino` | Open Challenge | Full 3-lap state machine, BNO085 heading control, encoder odometry, Ackermann steering, predictive corner braking, footprint stopping |
| `wro2026_obstacle_challenge.ino` | Obstacle Challenge | All open challenge features + obstacle pillar reaction from Raspberry Pi color commands |

### Teensy Dependencies (Arduino IDE Libraries)
```
SparkFun BNO080 Cortex Based IMU  — BNO085 sensor fusion
Adafruit TCS34725                 — RGB color sensor
Servo (built-in Arduino)          — MG90S steering servo
```

**Board settings (Arduino IDE):**
- Board: Teensy 4.1
- CPU Speed: 600 MHz
- USB Type: Serial
- Optimize: Faster

---

## RaspberryPi/ — Vision Scripts (Python 3)

| File | Challenge | Description |
|------|-----------|-------------|
| `wro2026_obstacle_pi.py` | Obstacle Challenge | Main vision script — color segmentation, pillar detection, distance estimation, serial command to Teensy |
| `colour_detection.py` | Both | Standalone color detection module — HSV thresholding, contour filtering, distance calculation |
| `stream_server.py` | Debug | Flask-based debug server — streams annotated camera frames to browser for tuning |
| `open_challenge_pi_v1.py` | Open Challenge | Open challenge Pi-side script version 1 |
| `open_challenge_pi_v2.py` | Open Challenge | Open challenge Pi-side script version 2 (refined) |

### Python Dependencies
```bash
pip install opencv-python pyserial numpy flask
```

### Running on Raspberry Pi
```bash
# Enable UART in /boot/config.txt:
# enable_uart=1

# Run obstacle challenge
python3 src/RaspberryPi/wro2026_obstacle_pi.py

# Debug stream (open browser at http://<pi-ip>:5000)
python3 src/RaspberryPi/stream_server.py
```

---

## UART Communication Protocol

<p align="center">
  <img src="../other/photos/serial_control_terminal.jpg" alt="Terminal session running the Pi-side serial control script against the Teensy" width="55%"/>
</p>
<p align="center"><em>Bench test of the Pi→Teensy serial link: the script's own header documents the START / START L / START R / STOP / PING / CAL command set and the one-time UART setup on the Pi.</em></p>

**Raspberry Pi → Teensy (Commands):**
```
"GO"         ← Start autonomous run
"STOP"       ← Emergency stop
"LEFT:XX"    ← Steer left by XX degrees
"RIGHT:XX"   ← Steer right by XX degrees
"GREEN:XXX"  ← Green pillar detected at XXX mm
"RED:XXX"    ← Red pillar detected at XXX mm
```

**Teensy → Raspberry Pi (Telemetry):**
```
"H:XXX.X"    ← Current heading (degrees)
"V:X.XXX"    ← Current velocity (m/s)
"D:XXXXX"    ← Total distance (mm)
"L:XXX"      ← Left ultrasonic (mm)
"R:XXX"      ← Right ultrasonic (mm)
"F:XXX"      ← Front ultrasonic (mm)
"S:XX"       ← Current state ID
```

**UART settings:** 115200 baud, 8N1, no hardware flow control.

---

## mobile_app/ — Companion Android Utility

`led swtch.apk` is a small companion Android app used to check the battery/LED status utility built alongside the main firmware. It is a standalone convenience tool and is not part of the vehicle's autonomous control path.
