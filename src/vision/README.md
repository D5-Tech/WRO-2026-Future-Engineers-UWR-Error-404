# 👁️ Vision — Raspberry Pi 5 Computer Vision Pipeline

> **Language:** Python 3  
> **Hardware:** Raspberry Pi 5 (8GB RAM)  
> **Role:** High-level computer vision, AI decision-making, and trajectory planning

## Overview

This directory contains the computer vision and autonomous driving logic that runs on the Raspberry Pi 5 — the **"thinking brain"** of our vehicle. It processes real-time camera frames to detect track boundaries, identify colored obstacle pillars, and compute steering commands.

## Pipeline Architecture

```
USB Camera  →  Frame Capture  →  Color Segmentation  →  Contour Detection
                                        ↓
                              Obstacle Classification
                              (Red / Green pillars)
                                        ↓
                              Trajectory Computation
                                        ↓
                              Serial Command → Teensy 4.1
```

## Key Features

| Feature | Description |
|---------|-------------|
| **HSV Color Segmentation** | Isolates red and green obstacle pillars using calibrated HSV thresholds |
| **Surface Geometry Detection** | Uses Hough lines and perspective estimation to detect track boundaries at 10–100cm distances |
| **Contour Analysis** | Identifies obstacle bounding boxes, calculates centroid positions, and determines passing direction |
| **Distance Estimation** | Projects obstacle size/position to estimate distance zones (10cm, 20cm, 30cm, 50cm, 100cm) |
| **Flask Web Dashboard** | Live camera feed with debug overlays served via `rpi5.local:5000` for real-time monitoring |
| **Serial Commander** | Sends steering angle, speed, and state commands to Teensy 4.1 at 500K baud with CRC |

## Dependencies

```bash
pip install opencv-python numpy pyserial flask
```

## Running

```bash
# Start the vision pipeline with live web dashboard
python main.py

# Access the live debug view
# Open browser → http://rpi5.local:5000
```

## Operating System

The Raspberry Pi 5 boots from a **SanDisk USB 3.0 drive** (not a microSD card) running a standard Linux distribution, chosen for superior I/O speeds and reliability under constant read/write operations.

> ⚠️ **Source code will be uploaded soon.** The vision pipeline is currently in active development and testing.
