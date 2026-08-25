# ⚡ Complete Wiring & Electrical Schematic

## System Power Architecture

```
╔══════════════════════════════════════════════════════════════════╗
║             2× LG 18650 MJ1 (3400 mAh, 3.7V)                   ║
║                    Connected in SERIES                           ║
║              Output: 8.4V full / 7.4V nominal                   ║
╚══════════════════════════════════════════════════════════════════╝
                              │
                              ▼
╔══════════════════════════════════════════════════════════════════╗
║     2S 7.4V/8.4V 20A BMS Board (with Balanced Charging)        ║
║  ✓ Overcharge protection   ✓ Overdischarge protection           ║
║  ✓ Short-circuit protection ✓ Cell balancing                    ║
╚══════════════════════════════════════════════════════════════════╝
                              │
                    ┌─────────┴──────────┐
                    │                    │
                    ▼                    ▼
       [Fast Charging Board]     [PBS-110 Power Switch]
       [USB-C 2-String           [Main ON/OFF]
        Buck-Boost Charger]              │
                                         ▼
                        ┌────────────────┼────────────────┐
                        │                │                │
                        ▼                ▼                ▼
              [MINI560 5V/5A]   [XL4015 5A/5V]   [Direct ~8V to
               Buck Converter    Buck Converter    MDD3A Motor
               → Raspberry Pi 5] → Servo + Logic]  Driver]
```

---

## Teensy 4.1 — Complete Pin Connections

| Teensy Pin | Signal | Connected To | Notes |
|------------|--------|-------------|-------|
| Pin 0 (RX1) | UART RX | Raspberry Pi GPIO 14 (TXD) | 3.3V logic compatible |
| Pin 1 (TX1) | UART TX | Raspberry Pi GPIO 15 (RXD) | 3.3V logic compatible |
| Pin 4 | HC-SR04 TRIG | Left Ultrasonic TRIG | 3.3V HIGH ok for trigger |
| Pin 5 | HC-SR04 ECHO | Left Ultrasonic ECHO | **Via 1kΩ/2kΩ voltage divider** |
| Pin 6 | TCS34725 LED | TCS34725 LED pin | Controls onboard LED |
| Pin 7 | TCS34725 INT | TCS34725 INT | Interrupt pin |
| Pin 8 | MDD3A PWM1A | Cytron MDD3A IN1 | Motor forward control |
| Pin 9 | MDD3A PWM1B | Cytron MDD3A IN2 | Motor backward/brake |
| Pin 10 | Encoder Ch.A | N25 Motor Blue wire | Hardware interrupt |
| Pin 11 | Encoder Ch.B | N25 Motor Purple wire | Hardware interrupt |
| Pin 16 | HC-SR04 TRIG | Right Ultrasonic TRIG | 3.3V output |
| Pin 17 | HC-SR04 ECHO | Right Ultrasonic ECHO | **Via 1kΩ/2kΩ voltage divider** |
| Pin 18 (SDA) | I2C Data | BNO085 SDA + TCS34725 SDA | Shared I2C bus |
| Pin 19 (SCL) | I2C Clock | BNO085 SCL + TCS34725 SCL | Shared I2C bus |
| Pin 20 | HC-SR04 TRIG | Front Ultrasonic TRIG | 3.3V output |
| Pin 21 | HC-SR04 ECHO | Front Ultrasonic ECHO | **Via 1kΩ/2kΩ voltage divider** |
| Pin 22 | Servo Signal | MG90S Signal wire | 50 Hz PWM, 1ms–2ms pulse |
| 3.3V | Power | BNO085 VIN, Encoder VCC | Regulated 3.3V |
| GND | Ground | All GND connections | Common ground |

---

## Voltage Divider — HC-SR04 Echo Protection

The HC-SR04 ultrasonic sensor outputs a **5V signal** on its ECHO pin. The Teensy 4.1 GPIO is **3.3V tolerant only** — connecting 5V directly would permanently damage the microcontroller.

### Divider Circuit (for each echo pin)

```
HC-SR04 ECHO (5V)
        │
       [1kΩ]
        │
        ├──────────────────────── Teensy Echo Pin (reads ~3.33V)
        │
       [2kΩ]
        │
       GND
```

**Math:**
```
V_out = V_in × R2 / (R1 + R2)
V_out = 5V × 2000 / (1000 + 2000) = 3.33V ✓
```

This is used for **all 3 HC-SR04 ECHO lines** (Pins 5, 17, 21).

---

## HC-SR04 Ultrasonic Sensor Connections

### Sensor 1 — LEFT SIDE
| HC-SR04 Pin | Connection |
|-------------|-----------|
| VCC | 5V supply |
| GND | Common GND |
| TRIG | Teensy Pin 4 |
| ECHO | → 1kΩ → Teensy Pin 5; 2kΩ to GND |

### Sensor 2 — RIGHT SIDE
| HC-SR04 Pin | Connection |
|-------------|-----------|
| VCC | 5V supply |
| GND | Common GND |
| TRIG | Teensy Pin 16 |
| ECHO | → 1kΩ → Teensy Pin 17; 2kΩ to GND |

### Sensor 3 — FRONT
| HC-SR04 Pin | Connection |
|-------------|-----------|
| VCC | 5V supply |
| GND | Common GND |
| TRIG | Teensy Pin 20 |
| ECHO | → 1kΩ → Teensy Pin 21; 2kΩ to GND |

---

## BNO085 IMU Connections

| BNO085 Pin | Connection |
|------------|-----------|
| SDA | Teensy Pin 18 |
| SCL | Teensy Pin 19 |
| VIN | Teensy 3.3V |
| GND | Common GND |
| INT | Not connected |

I2C Address: **0x4A**

---

## TCS34725 RGB Color Sensor Connections

| TCS34725 Pin | Connection |
|--------------|-----------|
| SDA | Teensy Pin 18 (shared I2C) |
| SCL | Teensy Pin 19 (shared I2C) |
| INT | Teensy Pin 7 |
| LED | Teensy Pin 6 |
| 3.3V | Teensy 3.3V |
| GND | Common GND |

I2C Address: **0x29** (no conflict with BNO085 at 0x4A)

---

## N25 Motor + Encoder Connections

### Motor Power (via MDD3A)
| Wire Color | Connection |
|------------|-----------|
| RED (Motor +) | MDD3A M1A |
| BLACK (Motor -) | MDD3A M1B |

### Encoder Feedback (to Teensy)
| Wire Color | Connection |
|------------|-----------|
| BROWN (VCC) | Teensy 3.3V |
| GREEN (GND) | Common GND |
| BLUE (Channel A) | Teensy Pin 10 |
| PURPLE (Channel B) | Teensy Pin 11 |

---

## Cytron MDD3A Motor Driver Connections

<p align="center">
  <img src="../other/photos/mdd3a_motor_driver.jpg" alt="Cytron MDD3A motor driver board, top view with labeled pins" width="45%"/>
</p>

### Control (from Teensy)
| MDD3A Pin | Connection |
|-----------|-----------|
| PWM1A | Teensy Pin 8 |
| PWM1B | Teensy Pin 9 |
| GND | Common GND |

### Motor Output
| MDD3A Pin | Connection |
|-----------|-----------|
| M1A | N25 Motor RED (Motor +) |
| M1B | N25 Motor BLACK (Motor -) |

### Power Input
| MDD3A Pin | Connection |
|-----------|-----------|
| VB+ | Battery + (~8.4V from BMS) |
| VB- | Battery - / GND |

### Motor Direction Logic
| State | Pin 8 (PWM1A) | Pin 9 (PWM1B) |
|-------|---------------|---------------|
| FORWARD | LOW (0) | PWM (0–255) |
| BACKWARD | PWM (0–255) | LOW (0) |
| BRAKE/STOP | LOW (0) | LOW (0) |

---

## MG90S Servo Connections

| MG90S Wire | Connection |
|------------|-----------|
| Signal (Orange) | Teensy Pin 22 |
| VCC (Red) | 5V supply (from XL4015) |
| GND (Brown) | Common GND |

PWM: 50 Hz, pulse 1 ms (0°) to 2 ms (180°). Center = 1.5 ms ≈ 90° ≈ Servo command 75.

---

## Raspberry Pi 5 Connections

| Pi GPIO | Connection | Physical Pin |
|---------|-----------|--------------|
| GPIO 14 (TXD) | → Teensy Pin 0 (RX1) | Pin 8 |
| GPIO 15 (RXD) | ← Teensy Pin 1 (TX1) | Pin 10 |
| GND | Common GND | Pin 6 |
| USB-A | Logitech C920 Camera | USB port |
| USB-A | SanDisk USB 3.0 (boot storage) | USB 3.0 port |
| 5V PWR | From MINI560 Buck Converter | Pin 2 or 4 |

---

## Capacitor Noise Decoupling

Across the MDD3A power input:
- **2200 µF 75V** electrolytic capacitor (bulk energy, handles motor back-EMF spikes)
- **100 nF** ceramic capacitor (high-frequency noise filtering)

These prevent motor switching noise from propagating back into the logic supply rails.

---

*Wiring designed and validated by Team UWR Error 404 — WRO 2026 Future Engineers*
