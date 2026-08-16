# ⚡ Schemes — Wiring Diagrams & Electromechanical Schematics

This directory contains the complete wiring reference documentation for the UWR Error 404 autonomous vehicle.

## Contents

| File | Description |
|------|-------------|
| `1.jpeg` | **Teensy 4.1 Pin Mapping & Serial Communication** — Shows all Teensy I/O connections, Pi↔Teensy UART wiring, motor encoder pinout, and CRC protocol notes |
| `2.jpeg` | **Ultrasonic Sensors & Motor Wiring** — Detailed pin connections for HC-SR04 sensors, N25 motor driver wiring, and Pi 5 GPIO assignments |
| `3.jpeg` | **Power Distribution Schematic** — Complete power path from 2S LiPo batteries through BMS, buck converters (MINI560 + XL4015), to all subsystems |
| `4.jpeg` | **Full System Integration Diagram** — Master wiring diagram showing Teensy 4.1 and Pi 5 interconnections with all peripheral devices |
| `WRO_2026_Car.pdf` | **Assembly Reference PDF** — Overview document of the complete vehicle assembly |

## System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                    2S LiPo Battery Pack                         │
│                  (LG INR18650MJ1 × 2)                          │
│                      7.4V ~ 8.4V                               │
└──────────┬──────────────┬──────────────┬───────────────────────┘
           │              │              │
      ┌────▼────┐   ┌────▼────┐   ┌────▼────┐
      │ MINI560 │   │ XL4015  │   │ XL4015  │
      │  5V/5A  │   │  5V/5A  │   │  6V/5A  │
      │(Pi Only)│   │ (Teensy)│   │(Servo+  │
      └────┬────┘   └────┬────┘   │ Motor)  │
           │              │        └────┬────┘
      ┌────▼────┐   ┌────▼────┐   ┌────▼────┐
      │  Pi 5   │   │Teensy   │   │MG90 Servo│
      │  8GB    │◄──│  4.1    │──►│+ Motor   │
      │(Vision) │   │(Control)│   │ Driver   │
      └─────────┘   └─────────┘   └──────────┘
```

## Key Electrical Specifications

| Parameter | Value |
|-----------|-------|
| Battery Configuration | 2S (7.4V nominal, 8.4V max) |
| Battery Capacity | 3400 mAh per cell |
| Pi 5 Supply | 5V / 5A via MINI560 (zero-noise) |
| Teensy Supply | 5V via XL4015 |
| Motor/Servo Supply | 6V via XL4015 |
| Motor Driver Capacitor | 2200µF 75V electrolytic + ceramic |
| Serial Baud Rate | 500,000 bps |
| I2C Bus | BNO085 IMU → Teensy 4.1 (SDA=18, SCL=19) |
