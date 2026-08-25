<p align="center">
  <img src="v-photos/perspective.jpg" alt="UWR Error 404 — Autonomous Vehicle" width="720"/>
</p>

<h1 align="center">🏎️ UWR Error 404</h1>
<h3 align="center">WRO 2026 · Future Engineers · Team #1021 · India 🇮🇳</h3>
<p align="center"><em>A fully autonomous self-driving robot engineered from scratch by three BTech Robotics & Automation students from Kerala, India.</em></p>

<p align="center">
  <img src="https://img.shields.io/badge/Competition-WRO_2026-FF6B00?style=for-the-badge&logo=probot&logoColor=white"/>
  <img src="https://img.shields.io/badge/Category-Future_Engineers-0078D7?style=for-the-badge"/>
  <img src="https://img.shields.io/badge/Country-India_🇮🇳-138808?style=for-the-badge"/>
  <img src="https://img.shields.io/badge/Team-UWR_Error_404-8B0000?style=for-the-badge"/>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Python-3.x-3776AB?style=flat-square&logo=python&logoColor=white"/>
  <img src="https://img.shields.io/badge/C++-Arduino-00599C?style=flat-square&logo=cplusplus&logoColor=white"/>
  <img src="https://img.shields.io/badge/OpenCV-4.x-5C3EE8?style=flat-square&logo=opencv&logoColor=white"/>
  <img src="https://img.shields.io/badge/Raspberry_Pi_5_(8GB)-A22846?style=flat-square&logo=raspberrypi&logoColor=white"/>
  <img src="https://img.shields.io/badge/Teensy_4.1_(600MHz)-000000?style=flat-square&logo=arduino&logoColor=white"/>
</p>

<p align="center">
  <a href="video/video.md"><strong>▶ Watch the driving demonstration videos</strong></a>
</p>

---

## 📑 Table of Contents

1. [Project Overview & Dual-Brain Architecture](#1-project-overview--dual-brain-architecture)
2. [Mobility & Mechanical Design](#2-mobility--mechanical-design)
3. [Power & Sensor Architecture](#3-power--sensor-architecture)
4. [Software Architecture](#4-software-architecture)
5. [Open Challenge Strategy](#5-open-challenge-strategy)
6. [Obstacle Challenge Strategy](#6-obstacle-challenge-strategy)
7. [Systems Thinking & Engineering Journey](#7-systems-thinking--engineering-journey)
8. [Reproducibility — How to Build & Run](#8-reproducibility--how-to-build--run)
9. [About the Team](#9-about-the-team)
10. [Repository Structure](#10-repository-structure)

---

## 1. Project Overview & Dual-Brain Architecture

**UWR Error 404** is a fully autonomous self-driving vehicle built for the **WRO 2026 Future Engineers** competition. The robot is engineered around a strict **dual-brain architecture** — separating visual intelligence (high-level) from real-time hardware control (low-level) for maximum reliability and response speed.

### System Architecture

```
┌─────────────────────────────────┐         UART @ 115200 baud        ┌─────────────────────────────────┐
│        Raspberry Pi 5 (8GB)     │ ───────────────────────────────►  │           Teensy 4.1             │
│         [ VISION BRAIN ]        │ ◄───── Status / Telemetry ──────  │         [ ACTION BRAIN ]         │
│                                 │                                   │                                   │
│  • Logitech C920 Camera         │                                   │  • N25 550RPM Encoder Motor       │
│  • OpenCV Color Segmentation    │                                   │  • Cytron MDD3A Motor Driver      │
│  • Green/Red Pillar Detection   │                                   │  • BNO085 9-DOF IMU (Fusion)      │
│  • Wall & Line Detection        │                                   │  • MG90S Metal Gear Servo         │
│  • Trajectory Decision Logic    │                                   │  • HC-SR04 Ultrasonics ×3         │
│  • Flask Debug Stream Server    │                                   │  • TCS34725 RGB Color Sensor      │
└─────────────────────────────────┘                                   └─────────────────────────────────┘
                 ▲                                                                    ▲
                 │                                                                    │
         USB 3.0 Storage                                                     Voltage Divider
        (SanDisk — Boot OS)                                            (5V→3.3V for HC-SR04 ECHO)
```

| Brain | Hardware | Language | Responsibility |
|-------|----------|----------|----------------|
| **High-Level** | Raspberry Pi 5 (8 GB) | Python 3 + OpenCV | Camera processing, color detection, pillar tracking, serial command dispatch |
| **Low-Level** | Teensy 4.1 (NXP i.MX RT1062, 600 MHz) | C++ / Arduino | PID motor control, IMU heading, encoder odometry, servo steering, ultrasonic safety |

> **Why this separation?** Computer vision algorithms on the Pi can take 20–100 ms per frame. The Teensy's PID loop runs at **200 Hz (every 5 ms)**. If both ran on the same processor, a slow vision frame would freeze the steering controller — a safety failure. The separation guarantees that the Pi's processing time never affects low-level hardware timing.

---

## 2. Mobility & Mechanical Design

### 2.1 Chassis

The chassis was engineered through multiple iterative design cycles:

| Iteration | Approach | Issue | Resolution |
|-----------|----------|-------|------------|
| v1 | Fully 3D-printed | Weak thin walls, too flexible | Abandoned |
| v2 | 1 mm aluminium laser-cut | Too thin, prone to bending | Increased thickness |
| **v3 (Final)** | **1.5 mm aluminium laser-cut** | Balanced rigidity vs weight | **Selected** |

**Final Chassis Dimensions:**

| Parameter | Value |
|-----------|-------|
| Length | 255 mm |
| Width | 126 mm |
| Height | 130 mm |
| Wheelbase | 170 mm |
| Front Track Width | 113 mm |
| Rear Track Width | 116 mm |
| Target Weight | 700–800 g (limit: 1500 g) |
| Ground Clearance | ~5 mm |

The two-plate aluminium structure uses M3 spacers (20 mm + 6 mm) to separate the steering deck from the electronics bay, creating a rigid, impact-resistant sandwich construction.

### 2.2 Drive System

<p align="center">
  <img src="v-photos/back.jpg" alt="Rear drive system" width="48%"/>
  &nbsp;
  <img src="v-photos/bottom.jpg" alt="Bottom chassis" width="48%"/>
</p>

| Parameter | Value |
|-----------|-------|
| Motor | N25 6V 550 RPM Metal Gear Motor with Quadrature Encoder |
| Drive Type | Single-shaft rear-wheel drive (1:1 gear ratio) |
| Drive Shaft | 4 mm stainless steel rod |
| Encoder CPR | 465.8 counts / output revolution |
| Distance per Count | 0.3059 mm/count |
| Wheel Diameter | 45 mm (effective rolling: 45.36 mm) |
| Wheel Width | 12 mm |
| Wheel Body | PETG 3D-printed (rigid) |
| Tyre | TPU 3D-printed (flexible, grippy) |
| Transmission Gears | Custom PETG 3D-printed at 100% infill |

**Why this motor?** The N25 550 RPM encoder motor provides:
- Sufficient torque to move a 1 kg+ vehicle
- Encoder feedback for closed-loop speed and position control
- Compact size (~25 mm body diameter)
- D-type shaft for positive mechanical coupling

**Motor speed mapping (unloaded):**

| PWM | RPM | Speed |
|-----|-----|-------|
| 50 | 104.5 | 0.248 m/s |
| 70 | 154.3 | 0.366 m/s |
| 90 | 204.6 | 0.486 m/s |
| 110 | 255.1 | 0.606 m/s |

### 2.3 Steering System

<p align="center">
  <img src="v-photos/front.jpg" alt="Front Ackermann steering" width="60%"/>
</p>

| Component | Specification |
|-----------|---------------|
| Actuator | MG90S Metal Gear Servo (180°) |
| Mechanism | Ackermann 4-bar linkage |
| Inner Wheel Angle | 30° |
| Outer Wheel Angle | 24° |
| Servo Center | PWM value 75 |
| Servo Left Limit | PWM value 25 |
| Servo Right Limit | PWM value 125 |
| Steering Arm Inward Angle | 18° (each side) |
| Maximum Steer Angle | ±45° |
| Steering Free Play | ~2–3° |

The Ackermann geometry ensures the inner front wheel turns through a larger angle than the outer wheel during a turn, so both wheels can roll without tyre scrub — critical for reliable line-following and corner navigation.

**Linkage materials:** MG90S servo horn → PETG steering link → PETG knuckles → M3 heat-set inserts → tie rod.

---

## 3. Power & Sensor Architecture

### 3.1 Power System

<p align="center">
  <img src="v-photos/right.jpg" alt="Power and electronics side" width="60%"/>
</p>

```
  [2× LG 18650 MJ1 3400 mAh 3.7V Li-Ion Cells]
              ↓ (Series Connection)
       [8.4V / ~3400 mAh / ~28.56 Wh Pack]
              ↓
  [2S 20A BMS — Overcharge / Overdischarge / Short-Circuit Protection]
              ↓
  [2-String Buck-Boost Fast Charging Board (USB-C input)]
              ↓
  [DPDT Power Switch + PBS-110 Push Button]
              ↓
        ┌─────┴──────┬────────────────┐
        ↓            ↓                ↓
[MINI560 5V/5A  [XL4015 5A Buck  [Direct to MDD3A
 Buck Converter  Converter — 5V   Motor Driver
 (Raspberry Pi)] (Servo + Logic)] (Motor Power ~8V)]
```

| Component | Specification | Purpose |
|-----------|---------------|---------|
| Battery Cells | LG 18650 MJ1, 3400 mAh, 3.7V, 3C | Main energy storage |
| Configuration | 2S Series | 8.4V full / 7.4V nominal |
| BMS | 2S 7.4V/8.4V 20A with Balance | Protection + balanced charging |
| Fast Charger | 2-String Buck-Boost, USB-C | Quick recharge between runs |
| Battery Indicator | 2S 18650 Capacity Display Module | Visual SoC feedback |
| Pi Buck Converter | MINI560 5V 5A | Low-noise supply for Raspberry Pi 5 |
| Logic Buck Converter | XL4015 5A Step-Down | Servo and logic rail (5V) |
| Capacitors | 2200 µF 75V electrolytic + ceramic | Motor driver noise decoupling |

**Why LG MJ1 cells?** High energy density (~3400 mAh), rated 3C continuous discharge (~10A), and approximately 100g per cell. Both cells together are ~200g — a critical mass savings.

**Why MINI560 for the Pi?** The standard MINI560 uses advanced filtering to minimise switching noise. The Raspberry Pi 5 is sensitive to power rail noise; a low-quality buck converter causes brown-outs under camera/CV load.

### 3.2 Sensor Architecture

<p align="center">
  <img src="v-photos/left.jpg" alt="Left sensor array" width="48%"/>
  &nbsp;
  <img src="v-photos/top.jpg" alt="Top view — sensor positions" width="48%"/>
</p>

#### HC-SR04 Ultrasonic Array (×3)

| Sensor | Position | Teensy Trigger Pin | Teensy Echo Pin | Echo Protection |
|--------|----------|--------------------|-----------------|-----------------|
| US-1 | Left Side | Pin 4 | Pin 5 | Voltage divider (5V→3.3V) |
| US-2 | Right Side | Pin 16 | Pin 17 | Voltage divider (5V→3.3V) |
| US-3 | Front | Pin 20 | Pin 21 | Voltage divider (5V→3.3V) |

**Firing sequence (non-interfering):**

```
t = 0 ms   → Trigger LEFT
t = 15 ms  → Trigger RIGHT
t = 30 ms  → Trigger FRONT
t = 45 ms  → Cycle repeats (22 Hz effective refresh per sensor)
```

Sequential firing prevents ultrasonic crosstalk. Each sensor fires 15 ms apart, which is well beyond the maximum echo return time for any valid distance (max 4 m → 23 ms round-trip).

**Echo signal protection:** HC-SR04 outputs 5V ECHO. Teensy 4.1 is a **3.3V logic device** — directly connecting the 5V echo would damage the GPIO. A resistor voltage divider (1kΩ + 2kΩ) reduces 5V → 3.3V.

**Signal processing pipeline:**

```
Raw ultrasonic reading
        ↓
Range Validator  (reject <2 cm or >400 cm as invalid)
        ↓
Median-of-3 Filter  (reject single erroneous spikes)
        ↓
Exponential Moving Average (EMA)  (smooth noisy readings)
        ↓
Clean distance value → Control System
```

#### BNO085 IMU (9-DOF Sensor Fusion)

| Parameter | Value |
|-----------|-------|
| Interface | I2C at address 0x4A |
| Teensy Pins | SDA → Pin 18, SCL → Pin 19 |
| Mode | ARVR Stabilised Game Rotation Vector |
| Update Rate | 200 Hz (matched to control loop) |
| Axes | +X = Forward, +Y = Left, −Y = Right, +Z = Up |

The BNO085 uses an **internal sensor fusion algorithm** combining a 3-axis accelerometer, 3-axis gyroscope, and 3-axis magnetometer with a dedicated SHTP (Sensor Hub Transport Protocol) processor. This provides stable, drift-compensated heading without requiring the Teensy to implement Kalman filtering — offloading the DSP work to the IMU itself.

#### TCS34725 RGB Colour Sensor

| Parameter | Value |
|-----------|-------|
| Interface | I2C (shared bus with BNO085) |
| I2C Address | 0x29 |
| Teensy Pins | SDA → Pin 18, SCL → Pin 19, INT → Pin 7, LED → Pin 6 |
| Purpose | Ground-level orange/blue line detection for direction |

#### Logitech C920 USB Camera

| Parameter | Value |
|-----------|-------|
| Connection | USB 2.0 to Raspberry Pi 5 |
| Resolution | 640×480 (processing resolution) |
| Focal Length fx | 692.00 px |
| Focal Length fy | 646.00 px |
| Primary use | Obstacle pillar color detection |

#### Complete Teensy 4.1 Pin Map

```
Pin 0   → RX1       (UART from Raspberry Pi GPIO 14)
Pin 1   → TX1       (UART to Raspberry Pi GPIO 15)
Pin 4   → TRIG LEFT  HC-SR04
Pin 5   → ECHO LEFT  HC-SR04  [via voltage divider]
Pin 6   → LED Control TCS34725
Pin 7   → INT        TCS34725
Pin 8   → PWM1A      Cytron MDD3A  [Motor forward/brake]
Pin 9   → PWM1B      Cytron MDD3A  [Motor backward/brake]
Pin 10  → Encoder Channel A  (Blue wire, N25 motor)
Pin 11  → Encoder Channel B  (Purple wire, N25 motor)
Pin 16  → TRIG RIGHT HC-SR04
Pin 17  → ECHO RIGHT HC-SR04  [via voltage divider]
Pin 18  → I2C SDA    (BNO085 + TCS34725 shared bus)
Pin 19  → I2C SCL    (BNO085 + TCS34725 shared bus)
Pin 20  → TRIG FRONT HC-SR04
Pin 21  → ECHO FRONT HC-SR04  [via voltage divider]
Pin 22  → Signal     MG90S Servo
```

---

## 4. Software Architecture

### 4.1 Teensy Firmware (C++ / Arduino)

The Teensy firmware implements a **real-time state machine** with three scheduling tiers:

```
┌─────────────────────────────────────────────────────────┐
│  FAST CONTROL LOOP  — 200 Hz (every 5 ms)               │
│  • Read BNO085 yaw heading                               │
│  • Read encoder ticks → update odometry + velocity       │
│  • Execute steering PID                                  │
│  • Execute motor speed PI                                │
└───────────────────────────┬─────────────────────────────┘
                             │
┌───────────────────────────▼─────────────────────────────┐
│  MEDIUM SENSOR LOOP  — ~22 Hz (15 ms spacing)           │
│  • Fire HC-SR04 sensors sequentially (15 ms apart)      │
│  • Apply range validation → median-of-3 → EMA           │
└───────────────────────────┬─────────────────────────────┘
                             │
┌───────────────────────────▼─────────────────────────────┐
│  SLOW TELEMETRY LOOP  — 20 Hz (every 50 ms)             │
│  • Send telemetry to Serial Monitor (debug/tuning)       │
│  • Forward summary to Raspberry Pi via UART              │
└─────────────────────────────────────────────────────────┘
```

<p align="center">
  <img src="other/photos/telemetry_hud_live.png" alt="Live telemetry HUD showing mode, steering, ultrasonic ranges, yaw, odometry, RPM and servo value" width="55%"/>
</p>
<p align="center"><em>Live telemetry overlay pulled straight from this loop: mode/steer/speed, safety flags, all three ultrasonic ranges (<code>US L2500 F2500 R2500</code>), BNO085 yaw, encoder odometer, motor RPM, and current servo command — the exact fields described above, on an actual bench run.</em></p>

### 4.2 State Machine (Open Challenge)

```
                         [BOOT_WAIT]
                              │ Serial '1' received
                              ▼
                    [NORMAL_STRAIGHT]  ◄─────────────────────┐
                              │                              │
               Front dist drop + wall open detected          │
                              ▼                              │
                   [APPROACH_CORNER]                         │
                              │                              │
                              ▼                              │
                   [TURN_EXECUTION]                          │
                    (Ackermann heading                        │
                     target ± 90°)                           │
                              │                              │
                  BNO085 heading near target                  │
                              ▼                              │
                   [EXIT_COOLDOWN]  ─── section_index++ ─────┘
                              │
                 lap_count == 3 AND section_index == 0
                              ▼
                   [FINAL_APPROACH]
                     (footprint stopping)
                              │
                              ▼
                       [FINISHED]
```

### 4.3 Control Mathematics

**Wall-Centering (Straights only):**
```
Corrected_L = L_dist × cos(drift_angle)
Corrected_R = R_dist × cos(drift_angle)
Center_Error = Corrected_L − Corrected_R
Target_Heading = Section_Base_Heading + (Kp_center × Center_Error)
```

**Motor PI Controller:**
```
Speed_Error = Target_Velocity − Encoder_Velocity
PWM = (Kp_speed × Speed_Error) + (Ki_speed × Integral_Error)
```

**Predictive Corner Braking:**
```
a_decel = interpolate(Current_Velocity, [measured deceleration table])
a_safe  = a_decel × 0.85   (conservative 15% safety margin)
Brake_Distance = Current_Velocity² / (2 × a_safe)
```

**Footprint Stopping (Final Lap):**
```
Margin = Position_Error_mm + Heading_Projected_Error_mm + Braking_Uncertainty_mm
Target = Straight_Lengths[0] − 255 mm (robot length) − Margin
```

### 4.4 Raspberry Pi Vision Pipeline (Python + OpenCV)

```python
# Simplified pipeline overview
frame = camera.read()
frame_hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

# Green pillar detection
green_mask = cv2.inRange(frame_hsv, GREEN_LOWER=[46,61,57], GREEN_UPPER=[136,255,196])

# Red pillar detection (dual range — red wraps at HSV 0/180)
red_mask1 = cv2.inRange(frame_hsv, [0,100,50],   [10,255,255])
red_mask2 = cv2.inRange(frame_hsv, [160,100,50],  [180,255,255])
red_mask = red_mask1 | red_mask2

# For each contour found:
#   - Reject if area < 800 px²
#   - Reject if polygon corners < 4
#   - Reject if width > height (not upright)
#   - Compute distance: d_mm = (fx × REAL_WIDTH_50mm) / pixel_width
#   - Send color + distance to Teensy via serial
```

**Camera calibration:**
- `fx = 692.00 px` (primary for distance from width)
- `fy = 646.00 px`
- Real pillar width: 50 mm, height: 100 mm

**Live debug output** (Flask stream server, `rpi5.local:5000`) — used during development to tune HSV thresholds and validate detection zones in real time:

<p align="center">
  <img src="v-photos/cv_color_segmentation.jpeg" alt="Live color + obstacle detection debug view" width="48%"/>
  &nbsp;
  <img src="v-photos/cv_surface_geometry.jpeg" alt="Surface geometry / horizon detection debug view" width="48%"/>
</p>
<p align="center"><em>Left: green/red pillar segmentation with distance-zone overlay (10–100 cm). Right: surface/horizon line detection used during the camera-depth experiments described in Section 7.</em></p>

---

## 5. Open Challenge Strategy

The Open Challenge requires the robot to complete **3 laps** of a closed track (random clockwise or counter-clockwise direction) without hitting any walls.

### Strategy

1. **Lap 1 — Learning:** Robot drives conservatively, records `BNO085 heading`, `encoder distance`, and `corner geometry` for all 4 sections into arrays.
2. **Laps 2 & 3 — Predictive:** Uses stored `Straight_Lengths[]` to calculate when to begin braking before corners. Speed increases to exploit the predicted map.
3. **Final Stop:** Robot detects it has re-entered the start section after lap 3. Uses the `footprint stopping` algorithm to stop with the full 255 mm body within the start zone.

### Direction Detection

```
If (Left_Distance_at_first_corner) > (Right_Distance_at_first_corner):
    Direction = COUNTER_CLOCKWISE
Else:
    Direction = CLOCKWISE
```

Corner detection triggers when:
- Front ultrasonic drops below a threshold AND
- One side wall distance suddenly increases (wall opens into corner)

---

## 6. Obstacle Challenge Strategy

The Obstacle Challenge adds **colored pillars** (green = keep left, red = keep right) to the track. The robot must detect and correctly pass each pillar.

### Detection Pipeline

```
Camera Frame (640×480)
        ↓
HSV Color Segmentation (green / red)
        ↓
Contour Filtering (area > 800 px², upright, ≥4 corners)
        ↓
Distance Estimation: d = (fx × 50mm) / pixel_width
        ↓
Decision:
  GREEN pillar → steer LEFT to pass on the left side
  RED pillar   → steer RIGHT to pass on the right side
        ↓
Serial command to Teensy → servo angle adjustment
```

<p align="center">
  <img src="other/photos/multi_pillar_distance_detection.png" alt="Live detection of three pillars with per-pillar distance readout" width="48%"/>
  &nbsp;
  <img src="other/photos/state_machine_pass_decisions.png" alt="Live HUD showing lap/corner state, FPS, and per-pillar pass-side decisions" width="48%"/>
</p>
<p align="center"><em>Left: three pillars detected in one frame with individual distance readouts (cm). Right: the live run HUD — lap/corner state, FPS, and the actual pass-left/pass-right decision printed per pillar (<code>#1 84cm pass:L</code>).</em></p>

### Parallel Parking (if applicable)

Parking detection uses a combination of:
- Ultrasonic distance change on the target side
- TCS34725 color sensor detecting orange/blue lines on the floor
- BNO085 heading for alignment

---

## 7. Systems Thinking & Engineering Journey

> *"From zero components to a competition-ready autonomous vehicle — engineered entirely from scratch by three college students with limited budget, limited time, and unlimited determination."*

### Key Engineering Decisions

| Decision Point | Options Considered | Final Choice | Reason |
|---------------|-------------------|--------------|--------|
| Vision Processor | ESP32-CAM, ESP32-S3 Shark, Mobile Phone, Jetson Nano, Laptop | **Raspberry Pi 5 (8 GB)** | Best combination of Linux ecosystem, Python/OpenCV support, USB camera, GPIO, and processing power for CV tasks |
| OS Storage | microSD card | **SanDisk USB 3.0** | Higher R/W speed, better reliability under continuous CV workload |
| Main MCU | ESP32, Arduino Mega, STM32 | **Teensy 4.1** | 600 MHz ARM Cortex-M7, 3.3V logic, multiple hardware UARTs, hardware PWM, hardware interrupt pins — essential for 200 Hz control loop |
| IMU | MPU-6050 (6-DOF), MPU-9250 | **BNO085** | Built-in sensor fusion processor outputs stable quaternion/yaw without user-side Kalman filtering; ARVR-stabilised mode is ideal for ground vehicles |
| Motor | N20 (insufficient torque), 190 RPM motor | **N25 550 RPM with encoder** | Higher speed range, sufficient torque for 1 kg+ vehicle, encoder for closed-loop control |
| Chassis | Fully 3D-printed, 1 mm aluminium | **1.5 mm aluminium laser-cut** | Best strength-to-weight ratio, compact, accurate manufacturing |
| Wheels | Aftermarket RC wheels | **Custom PETG/TPU 3D-printed** | Weight control, exact diameter for encoder calibration, TPU tyre for traction |
| Steering | Separate servo per wheel, 2-bar linkage | **Single MG90S + Ackermann 4-bar** | Mechanically synchronized, no controller conflict, correct tire geometry |
| Battery | Single large Li-Po | **2× LG 18650 MJ1 in series** | Low weight (~200 g total), high quality cells, BMS protection, USB-C fast charging |
| Vision approach | Floor detection / depth estimation via camera | **Ultrasonic sensors for distance + Camera for color** | Camera-only depth is unreliable; dedicated ultrasonic gives deterministic distance measurement |

### Engineering Journey Summary

The team went through **6+ major architecture revisions** over approximately 2 months:

1. **ESP32-CAM attempt** — Overheating, low FPS, unreliable
2. **ESP32-S3 Shark camera** — Stable but insufficient processing power for CV
3. **Android phone** — USB restrictions, overheating, no reliable GPIO integration
4. **Jetson Nano (lab)** — Available only in shared college lab; risk of damage, limited access time
5. **Raspberry Pi 3B (borrowed)** — Insufficient RAM for Pi + OpenCV + Python concurrently
6. **Raspberry Pi 5 (8 GB) — Final** — All requirements met

All development happened **after college hours**, with the team building a test track on a rooftop, working around exam schedules, internships, and other academic commitments. Every component was hand-selected by comparing datasheets, weight, cost, and availability across Indian suppliers.

---

## 8. Reproducibility — How to Build & Run

### Bill of Materials (Full BOM)

| # | Component | Specification | Supplier Link |
|---|-----------|---------------|--------------|
| 1 | Teensy 4.1 | NXP i.MX RT1062, 600 MHz, 3.3V | [robu.in](https://robu.in/product/buy-teensy-4-1-development-board) |
| 2 | Raspberry Pi 5 | 8 GB RAM | [robu.in](https://robu.in/product/raspberry-pi-5-model-8gb) |
| 3 | N25 Motor + Encoder | 6V, 550 RPM, D-type shaft | [robu.in](https://robu.in/product/n25-6v-550rpm-metal-gear-motor-with-encoder-d-type-shaft/) |
| 4 | Cytron MDD3A Motor Driver | 3A, 4–16V, 2-channel | [evelta.com](https://evelta.com/mdd3a-3amp-4v-16v-dc-motor-driver-2-channels/) |
| 5 | BNO085 IMU | 9-DOF, Adafruit breakout | [robu.in](https://robu.in/product/adafruit-9-dof-orientation-fusion-bno080-stemma-qt) |
| 6 | HC-SR04 Ultrasonic (×3) | 2 cm – 4 m range | [quartzcomponents.com](https://quartzcomponents.com/products/hc-sr04-ultrasonic-sensor-module) |
| 7 | TCS34725 RGB Sensor | I2C color sensor | [tomsonelectronics.com](https://www.tomsonelectronics.com/products/colour-sensor-rgb-tcs34725) |
| 8 | MG90S Servo | Metal gear, 180° | [robu.in](https://robu.in/product/mg90s-9g-servo-metal-gear) |
| 9 | Logitech C920 Camera | 1080p, USB | Standard retail |
| 10 | LG 18650 MJ1 Battery (×2) | 3400 mAh, 3.7V, 3C | [robu.in](https://robu.in/product/lg-18650-mj1-3400mah-3c-li-ion-battery/) |
| 11 | 2S BMS Board (20A + Balance) | 7.4–8.4V, overcharge/discharge protection | [flyrobo.in](https://www.flyrobo.in/2s-7.4v-8.4v-20a-18650-lithium-battery-protection-board-with-balanced-version) |
| 12 | Fast Charging Board (USB-C) | 2-string buck-boost | [flyrobo.in](https://www.flyrobo.in/2string-buck-boost-fast-charging-module) |
| 13 | Battery Display Module | 2S 18650 capacity indicator | [flyrobo.in](https://www.flyrobo.in/2s-18650-lithium-battery-capacity-display-module) |
| 14 | MINI560 Buck Converter | 5V / 5A, low-noise | [robu.in](https://robu.in/product/mini560-dc-5v-5a-step-down-stabilized-module/) |
| 15 | XL4015 Buck Converter (×2) | 5A step-down, adjustable | [robu.in](https://robu.in/product/xl4015-5a-dc-dc-step-down-adjustable-power-supply-buck-module-led-with-heatsink/) |
| 16 | PBS-110 Push Button Switch | Green, momentary | [flyrobo.in](https://www.flyrobo.in/pbs-110-push-button-switch-press-through-green) |
| 17 | 1.5 mm Aluminium Sheet | Laser-cut chassis | Local fabrication shop |
| 18 | Raspberry Pi 5 Heatsink | Aluminium 5-in-1 kit | [robu.in](https://robu.in/product/5-in-1-aluminum-heat-sink-set-for-raspberry-pi-5/) |
| 19 | 18 AWG Teflon Wire (Red) | High-temp power wiring | [robu.in](https://robu.in/product/18awg-single-core-teflon-wire-red-high-temperature/) |
| 20 | 22 AWG PVC Wire (Green) | Signal wiring | [robu.in](https://robu.in/product/ul1007-22awg-pvc-electronic-wire-green/) |

### Software Dependencies

**Raspberry Pi (Python 3):**
```bash
pip install opencv-python pyserial numpy
```

**Teensy (Arduino IDE libraries):**
- `SparkFun BNO080 Cortex Based IMU` (BNO085)
- `Adafruit TCS34725`
- `Servo` (built-in Arduino)
- `TeensyEncoder` or interrupt-based encoder

### Running the Code

```bash
# 1. Flash Teensy
#    Open src/Teensy/wro2026_open_challenge.ino in Arduino IDE
#    Select Board: Teensy 4.1, CPU Speed: 600 MHz
#    Upload via USB

# 2. Set up Raspberry Pi
#    Boot Raspberry Pi 5 with Raspberry Pi OS (64-bit)
#    Enable UART: add "enable_uart=1" to /boot/config.txt
#    Connect UART: Pi GPIO14(TX)→Teensy Pin0(RX), Pi GPIO15(RX)→Teensy Pin1(TX)

# 3. Run vision script
python3 src/RaspberryPi/wro2026_obstacle_pi.py

# 4. Start run
#    Send '1' via Teensy serial monitor (or hardware button)
#    Send '2' to emergency stop
```

---

## 9. About the Team

<p align="center">
  <img src="t-photos/team.jpg" alt="Team UWR Error 404" width="500"/>
</p>

**Team Name:** UWR Error 404  
**Team Number:** 1021  
**Institution:** KMEA Engineering College, Kerala, India  
**Programme:** B.Tech Robotics & Automation (Semester 5)

---

### Devanarayanan A — Team Lead | Hardware & Software Architect

- Project management, planning, core hardware/software development
- YouTube creator at [D5 Tech](https://www.youtube.com/@D5Tech) — 1 lakh+ subscribers, 2 crore+ views, 300+ videos, 6+ years
- Featured by YouTube Originals for robotics & electronics content
- **India Book of Records holder**
- **NASA Space Apps 2025** — First Prize Winner & Global Nominee (100,000+ participants, 185+ countries)
- NASA Space Apps 2024 — Global Certificate recipient
- **SAUVC Finalist** — Represented India in international underwater robotics at Singapore (1st year)
- Finalist at multiple programs by IIT Madras & IIT Bombay
- **Best Paper Award, ICAME 2026, SRM University** — Top 60 of 750+ M.Tech, PhD & industry researcher submissions: *"Development of an Adaptive Hexapod Robot for Multi-Terrain Mobility"*
- 30+ freelance hardware & software projects
- 70+ certificates including global & international recognitions

[![LinkedIn](https://img.shields.io/badge/LinkedIn-Devanarayanan_A-blue?style=flat-square&logo=linkedin)](https://www.linkedin.com/in/devanarayanan-a-d5tech/)
[![YouTube](https://img.shields.io/badge/YouTube-D5_Tech-red?style=flat-square&logo=youtube)](https://www.youtube.com/@D5Tech)
[![Instagram](https://img.shields.io/badge/Instagram-d5tech-E1306C?style=flat-square&logo=instagram)](https://www.instagram.com/d5tech/)

---

### Arjun Binoj — Mechanical Design & Electronics Integration

- Chassis design, Ackermann steering, rear-wheel drive system, wheel & drivetrain selection
- Component placement, centre-of-gravity analysis
- CAD modelling, prototyping, testing, and iterative mechanical improvements
- Electronics integration across Raspberry Pi, motor controller, sensors

**Role:** Mechanical Design • Vehicle Architecture • Drive & Steering System • Electronics Integration • Prototyping & Testing

---

### Zanin P. Zacharia — Embedded Systems & Software

- Passionate about microcontrollers, sensors, ROS 2, computer vision, and AI
- Embedded systems development, sensor integration, robotics software
- Interested in mechatronics and autonomous robotics systems
- Long-term goal: Mechatronics Engineer

**Role:** Embedded Firmware • Sensor Drivers • Software Architecture • Algorithm Development

---

## 10. Repository Structure

```
WRO-2026-Future-Engineers-UWR-Error-404/
│
├── README.md                           ← This file — complete project documentation
│
├── t-photos/                           ← Team photographs
│   ├── team.jpg                        ← Official team photo
│   ├── working.jpg                     ← Team working photo
│   ├── devanarayanan.jpg               ← Individual photo — Devanarayanan A
│   └── zanin.jpeg                      ← Individual photo — Zanin P. Zacharia
│
├── v-photos/                           ← Vehicle photographs (6 standard views + CV evidence)
│   ├── front.jpg / back.jpg / left.jpg / right.jpg / top.jpg / bottom.jpg / perspective.jpg
│   ├── cv_color_segmentation.jpeg      ← Live pillar detection debug view
│   ├── cv_obstacle_detection.jpeg      ← Live obstacle-zone debug view
│   ├── cv_obstacle_avoidance.jpeg      ← Live obstacle-zone debug view
│   └── cv_surface_geometry.jpeg        ← Surface/horizon detection debug view
│
├── video/
│   ├── video.md                        ← Driving demonstration videos, embedded
│   ├── open_challenge_demo.mp4         ← Open Challenge run compilation
│   └── testing_session.mp4             ← Development testing session
│
├── src/
│   ├── README.md                       ← Code structure, dependencies, UART protocol
│   ├── Teensy/
│   │   ├── wro2026_open_challenge.ino      ← Open Challenge firmware (C++)
│   │   └── wro2026_obstacle_challenge.ino  ← Obstacle Challenge firmware (C++)
│   ├── RaspberryPi/
│   │   ├── wro2026_obstacle_pi.py      ← Main obstacle vision script (Python)
│   │   ├── colour_detection.py         ← Color detection module
│   │   ├── stream_server.py            ← Flask debug stream server
│   │   ├── open_challenge_pi_v1.py     ← Open challenge Pi script v1
│   │   └── open_challenge_pi_v2.py     ← Open challenge Pi script v2
│   └── mobile_app/
│       └── led swtch.apk               ← Companion Android utility (battery/LED status)
│
├── schemes/
│   ├── 1.jpeg – 4.jpeg                 ← Hand-drawn pin mapping & system schematics
│   ├── WRO_2026_Car.pdf                ← Assembly reference document
│   └── wiring_diagram.md               ← Complete electrical schematic description
│
├── models/
│   ├── README.md                       ← 3D model descriptions (chassis, wheels, mounts)
│   ├── 3D_Prints/
│   │   └── new chasis complete (Assembly).stl  ← Full printable chassis assembly
│   ├── CNC_Files/
│   │   ├── new chasis555.dxf           ← Main chassis plate (laser-cut)
│   │   ├── STEER TOP new 555.dxf       ← Steering deck plate (laser-cut)
│   │   └── otor mount 555.dxf          ← Motor mount bracket (laser-cut)
│   └── renders/                        ← CAD screenshots + printed-part photos of each component
│
└── other/
    ├── README.md
    ├── engineering_journal.md          ← Full engineering journey narrative
    ├── calibration_data.md             ← All sensor & motor calibration values
    └── photos/                         ← Evidence photos referenced from the journal
```

---

<p align="center">
  <em>Built with 💙 by Team UWR Error 404 — Kerala, India — WRO 2026</em><br/>
  <em>"Error 404: Sleep Not Found" — because autonomous vehicles don't build themselves at 3 AM.</em>
</p>
