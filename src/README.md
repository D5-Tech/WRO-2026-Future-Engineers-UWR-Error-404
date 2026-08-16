# 💻 Source Code

This directory contains all software powering the UWR Error 404 autonomous vehicle. The codebase is organized by processing layer, reflecting our **dual-brain architecture**.

## Directory Structure

```
src/
├── control/        # Teensy 4.1 — Low-level real-time motor control (C++)
├── vision/         # Raspberry Pi 5 — High-level computer vision & AI (Python)
├── mobile_app/     # Android companion app for testing & diagnostics
└── test/           # Test scripts and calibration utilities
```

## Architecture Overview

| Layer | Hardware | Language | Responsibility |
|-------|----------|----------|----------------|
| **High-Level** | Raspberry Pi 5 (8GB) | Python 3 | OpenCV vision processing, color segmentation, trajectory planning, serial command dispatch |
| **Low-Level** | Teensy 4.1 | C++ (Arduino) | PID motor control, IMU heading correction, encoder tracking, servo steering, hardware interrupts |

## Communication Protocol

The Raspberry Pi 5 communicates with the Teensy 4.1 via **USB Serial (UART)** at **500,000 baud**, using a custom CRC-validated packet protocol to ensure data integrity at high speeds.

```
Pi 5  ──── USB Serial (500K baud) ────→  Teensy 4.1
      ←─── Status / Sensor feedback ────
```

## Dependencies

### Raspberry Pi 5 (Python)
```bash
pip install opencv-python pyserial numpy
```

### Teensy 4.1 (Arduino IDE)
- **Board:** Teensy 4.1 via [Teensyduino](https://www.pjrc.com/teensy/teensyduino.html)
- **Libraries:** Wire (I2C), Servo, Encoder, Adafruit BNO08x

## Quick Start

1. **Upload Teensy code:** Open `control/` in Arduino IDE → Compile → Upload to Teensy 4.1
2. **Set up Pi environment:** SSH into Pi 5 → Navigate to `vision/` → Install dependencies
3. **Run:** Execute the main Python vision script to begin autonomous operation
