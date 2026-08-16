# 🎮 Control — Teensy 4.1 Real-Time Motor Controller

> **Language:** C++ (Arduino Framework)  
> **Hardware:** Teensy 4.1 Microcontroller  
> **Role:** Low-level, real-time electromechanical control

## Overview

This directory contains the embedded firmware for the Teensy 4.1 microcontroller — the **"instant action" brain** of our vehicle. It handles all time-critical operations that cannot tolerate the latency of a high-level Python pipeline.

## Responsibilities

| Function | Description |
|----------|-------------|
| **PID Motor Control** | Closed-loop speed regulation using encoder feedback from the N25 550RPM TT motor |
| **IMU Heading Correction** | Reads the BNO085 9-axis IMU via I2C to maintain straight-line driving and calculate turn angles |
| **Steering Servo Control** | Translates trajectory commands into precise MG90 servo angles for Ackermann steering |
| **Encoder Tracking** | Counts motor encoder pulses for distance measurement and lap counting |
| **Hardware Interrupts** | Processes ultrasonic sensor triggers for emergency stopping within 10cm range |
| **Serial Communication** | Receives high-level commands from Pi 5 via USB Serial at 500K baud with CRC validation |

## Pin Mapping

| Pin | Connection | Protocol |
|-----|-----------|----------|
| 18 (SDA) | BNO085 IMU | I2C |
| 19 (SCL) | BNO085 IMU | I2C |
| 2, 3 | Ultrasonic Sensors (Trigger/Echo) | GPIO / Interrupt |
| 8, 9 | Motor Encoder (Channel A/B) | Quadrature |
| 10, 11 | Motor Driver (M1A, M1B) | PWM |
| 7 | Steering Servo (Signal) | PWM |
| 0 (RX), 1 (TX) | Raspberry Pi 5 Serial | UART |

## Build & Upload

1. Install [Arduino IDE](https://www.arduino.cc/en/software) with [Teensyduino](https://www.pjrc.com/teensy/teensyduino.html)
2. Select Board: **Teensy 4.1** at 600 MHz
3. Install required libraries: `Wire`, `Servo`, `Encoder`, `Adafruit BNO08x`
4. Connect Teensy 4.1 via USB → Compile → Upload

> ⚠️ **Source code will be uploaded soon.** The firmware is currently in active development and testing.
