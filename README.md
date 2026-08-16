<p align="center">
  <img src="v-photos/perspective.jpeg" alt="UWR Error 404 — Autonomous Vehicle" width="700"/>
</p>

<h1 align="center">🏎️ UWR Error 404</h1>
<h3 align="center">WRO 2026 · Future Engineers · India 🇮🇳</h3>
<p align="center"><em>Autonomous vehicle engineered for the World Robot Olympiad 2026 Future Engineers category</em></p>

<p align="center">
  <img src="https://img.shields.io/badge/Competition-WRO_2026-FF6B00?style=for-the-badge&logo=probot&logoColor=white" alt="WRO 2026"/>
  <img src="https://img.shields.io/badge/Category-Future_Engineers-0078D7?style=for-the-badge" alt="Future Engineers"/>
  <img src="https://img.shields.io/badge/Country-India_🇮🇳-138808?style=for-the-badge" alt="India"/>
</p>
<p align="center">
  <img src="https://img.shields.io/badge/Python-3.x-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python"/>
  <img src="https://img.shields.io/badge/C++-17-00599C?style=flat-square&logo=cplusplus&logoColor=white" alt="C++"/>
  <img src="https://img.shields.io/badge/OpenCV-4.x-5C3EE8?style=flat-square&logo=opencv&logoColor=white" alt="OpenCV"/>
  <img src="https://img.shields.io/badge/Raspberry_Pi_5-A22846?style=flat-square&logo=raspberrypi&logoColor=white" alt="Raspberry Pi 5"/>
  <img src="https://img.shields.io/badge/Teensy_4.1-000000?style=flat-square&logo=arduino&logoColor=white" alt="Teensy 4.1"/>
  <img src="https://img.shields.io/badge/License-MIT-yellow?style=flat-square" alt="MIT License"/>
</p>

---

## 📑 Table of Contents

- [1. Project Overview & Architecture](#1--project-overview--architecture)
- [2. Mobility & Mechanical Design](#2--mobility--mechanical-design)
- [3. Power & Sensor Architecture](#3--power--sensor-architecture)
- [4. Software Architecture](#4--software-architecture)
- [5. Open Challenge Strategy](#5--open-challenge-strategy)
- [6. Obstacle Challenge Strategy](#6--obstacle-challenge-strategy)
- [7. Systems Thinking & Engineering Journey](#7--systems-thinking--engineering-journey)
- [8. Reproducibility — How to Build](#8--reproducibility--how-to-build)
- [9. About the Team](#9--about-the-team)
- [10. Repository Structure](#10--repository-structure)

---

## 1. 🧠 Project Overview & Architecture

Welcome to the official repository for **UWR Error 404's** autonomous vehicle, engineered specifically for the **WRO 2026 Future Engineers** competition. Our robot represents a balanced fusion of advanced computer vision, robust electromechanical design, and ultra-low latency hardware processing.

### Dual-Brain Architecture

At the core of our system is a **dual-brain architecture** — a strict separation of concerns between visual intelligence and physical execution:

| Brain | Hardware | Language | Role |
|-------|----------|----------|------|
| **🧠 High-Level** | Raspberry Pi 5 (8GB) | Python 3 | OpenCV vision processing, color segmentation, trajectory planning, serial command dispatch |
| **⚡ Low-Level** | Teensy 4.1 | C++ | PID motor control, IMU heading correction, encoder tracking, servo steering, hardware interrupts |

The **Raspberry Pi 5** acts as the decision-making brain — running a dedicated Linux environment, it processes USB camera frames through OpenCV to perform color segmentation and environmental logic. The **Teensy 4.1** serves as the instant-action brain — directly interfacing with TT motor encoders, the BNO085 9-axis IMU, and the MG90 steering servo. It translates the Pi's high-level trajectory commands into precise, closed-loop electromechanical movements.

> **Why the separation?** Heavy computer vision algorithms on the Pi must never interrupt the microsecond-critical timing required for the Teensy's PID loops and safety stops. This architecture guarantees real-time responsiveness.

```
┌──────────────────┐         USB Serial          ┌──────────────────┐
│   Raspberry Pi 5 │ ──── 500K baud + CRC ─────► │   Teensy 4.1     │
│   (Vision Brain) │ ◄── Status / Feedback ────── │   (Action Brain) │
│                  │                              │                  │
│  • USB Camera    │                              │  • Motor + Encoder│
│  • OpenCV        │                              │  • BNO085 IMU    │
│  • Flask Debug   │                              │  • MG90 Servo    │
│  • Trajectory AI │                              │  • Ultrasonic ×2 │
└──────────────────┘                              └──────────────────┘
```

---

## 2. 🔧 Mobility & Mechanical Design

Our chassis was engineered through **multiple iterative design cycles** to achieve maximum rigidity and a compact footprint while keeping the total vehicle mass well below the 1.5 kg competition limit.

> **Final vehicle weight: 700–800g** — allowing for rapid acceleration and minimal inertial drift.

<p align="center">
  <img src="v-photos/left.jpeg" alt="Side view — battery and switch panel" width="45%"/>
  &nbsp;&nbsp;
  <img src="v-photos/right.jpeg" alt="Side view — ultrasonic sensor and steering" width="45%"/>
</p>

### Chassis Construction

We selected a **1.5 mm laser-cut aluminum (6061 T6) sheet** for the core chassis. This specific thickness offered a perfect structural compromise:

| Thickness | Assessment |
|-----------|------------|
| 1.0 mm | ❌ Too thin — prone to deformation during handling |
| **1.5 mm** | ✅ **Selected** — optimal rigidity-to-weight ratio |
| 2.0 mm | ❌ Unnecessary dead weight |

**Final chassis dimensions:**

| Parameter | Value |
|-----------|-------|
| Wheelbase | 170 mm |
| Track Width | 118 mm |
| Wheelbase : Track Ratio | 1 : 1.44 |
| Ground Clearance | 5 mm |

This ratio provides a highly maneuverable platform that remains incredibly stable during sharp cornering.

<p align="center">
  <img src="v-photos/bottom.jpeg" alt="Bottom view — aluminum chassis" width="60%"/>
</p>
<p align="center"><em>Bottom view showing the laser-cut 1.5mm aluminum chassis plate</em></p>

### Steering Mechanism

The front of the vehicle utilizes a **single-servo Ackermann steering system** positioned between two aluminum plates separated by ~26mm of spacers:

- **Servo:** MG90 metal-geared servo (superior robustness vs. plastic SG90)
- **Steering Link:** 3D-printed PETG, connecting servo to steering knuckles
- **Ackermann Angle:** ~18° inward steering-arm angle
- **Max Steering Angle:** 45° for tight track maneuvers

The Ackermann geometry ensures the inner front wheel turns at a sharper angle than the outer wheel, projecting toward a common instantaneous center of rotation. This **eliminates tire scrub** and enables aggressive cornering.

### Drive System

| Component | Specification |
|-----------|---------------|
| Configuration | Single-shaft rear-wheel drive |
| Axle | 4mm stainless-steel rod |
| Motor | 6V TT N25 planetary gear motor with integrated encoder |
| Speed | 550 RPM |
| Transmission | Custom 3D-printed PETG 1:1 gear (100% infill) |

> We initially tested a 190 RPM motor (1.6 kg·cm torque, ~28.59s theoretical lap time) but upgraded to 550 RPM for the dynamic acceleration and braking sequences required by the WRO track's random obstacle layout.

### Wheels & Tires

| Parameter | Value |
|-----------|-------|
| Diameter | 45 mm (downsized from 60 mm) |
| Width | 12 mm |
| Inner Core | Rigid 3D-printed PETG |
| Outer Tire | Flexible, high-traction TPU |

Downsizing the wheels reduced rotational inertia and improved precision encoder tracking. The low 5mm ground clearance centralizes the mass within the support polygon for enhanced stability.

---

## 3. ⚡ Power & Sensor Architecture

<p align="center">
  <img src="v-photos/top.jpeg" alt="Top view — internal wiring and electronics" width="60%"/>
</p>
<p align="center"><em>Top-down view showing internal electronics layout and wiring</em></p>

### Power Distribution

The vehicle is powered by a **2S configuration of LG INR18650MJ1 3400mAh lithium-ion batteries**, chosen for their lightweight profile (under 100g) and high discharge capacity.

```
┌─────────────────────────────────────────────────────────┐
│           2S LiPo Battery Pack (7.4V ~ 8.4V)           │
│              LG INR18650MJ1 × 2 Cells                  │
│              Protected by Balanced BMS                  │
└──────┬────────────────┬────────────────┬────────────────┘
       │                │                │
  ┌────▼─────┐    ┌────▼─────┐    ┌────▼─────┐
  │ MINI560  │    │ XL4015   │    │ XL4015   │
  │ 5V / 5A  │    │ 5V / 5A  │    │ 6V / 5A  │
  │(Zero     │    │          │    │          │
  │ Noise)   │    │          │    │          │
  └────┬─────┘    └────┬─────┘    └────┬─────┘
       │                │                │
  ┌────▼─────┐    ┌────▼─────┐    ┌────▼─────┐
  │ Pi 5     │    │Teensy 4.1│    │MG90 Servo│
  │ (8GB)    │    │          │    │+ Motor   │
  │          │    │          │    │ Driver   │
  └──────────┘    └──────────┘    └──────────┘
```

**Key design decisions:**
- **Dedicated MINI560** for the Pi 5 — provides a clean, zero-noise 5V line exclusively for the computing brain
- **Separate XL4015 converters** for motor/servo — isolates noisy motor spikes from sensitive logic
- **2200µF 75V electrolytic capacitor + ceramic caps** on motor driver lines — aggressively filters voltage spikes
- **Three buck converters arranged vertically** via mechanical spacers — compact, space-efficient layout

### Sensor Architecture

Sensor placement is carefully centralized to optimize the vehicle's center of gravity:

| Sensor | Model | Mounting | Connection | Purpose |
|--------|-------|----------|------------|---------|
| **IMU** | BNO085 9-axis | Central, 6mm spacers (vibration isolated) | I2C → Teensy 4.1 | Ultra-stable heading reference |
| **Camera** | USB Webcam | Adjustable 3D-printed top bracket | USB → Pi 5 | Track boundaries & color zone detection |
| **Distance (×2)** | HC-SR04 Ultrasonic | Side-mounted, adjustable PETG + aluminum brackets | GPIO (Interrupt) → Teensy 4.1 | Obstacle proximity, emergency stopping |

---

## 4. 💻 Software Architecture

Our software architecture is built around **asynchronous serial processing**, ensuring visual analysis never blocks physical electromechanical movement.

### High-Level Logic — Raspberry Pi 5

The Pi acts as the main computational brain, running a Python environment with OpenCV:

- Captures frames from the USB camera
- Performs **HSV color segmentation** (identifying red and green pillars)
- Runs **contour detection** and draws bounding boxes
- Estimates obstacle distance using **perspective geometry** and zone mapping
- Detects **track surface boundaries** using Hough line transforms
- Computes steering trajectory and transmits commands to Teensy via serial

<p align="center">
  <img src="v-photos/cv_obstacle_detection.jpeg" alt="OpenCV obstacle detection — live view" width="45%"/>
  &nbsp;&nbsp;
  <img src="v-photos/cv_surface_geometry.jpeg" alt="Surface geometry detection" width="45%"/>
</p>
<p align="center"><em>Left: Live obstacle detection with distance zones · Right: Surface geometry detection with horizon estimation</em></p>

### Low-Level Logic — Teensy 4.1

The Pi communicates trajectory vectors — steering angles, forward/backward states, speed parameters — directly to the Teensy 4.1 via **USB Serial at 500,000 baud** with CRC validation:

- Runs a **strict state machine** with hardware-timed PID loops
- Constantly reads motor encoders and BNO085 IMU data
- Maintains perfectly straight lines or executes calculated turns
- Responds to commands with sub-millisecond latency

### Hardware Interrupt Safety

The ultrasonic sensors feed **directly into the Teensy**. If an obstacle is detected within the critical **10 cm zone**, the Teensy logic **overrides** the Pi's serial commands and executes an **emergency stop** — completely bypassing the slower Python pipeline to ensure instantaneous safety.

```
Obstacle < 10cm  →  Ultrasonic Interrupt  →  EMERGENCY STOP
                         (Teensy)              (Bypasses Pi)
```

---

## 5. 🟢 Open Challenge Strategy

In the **Open Challenge**, the vehicle must autonomously complete **3 laps** around the WRO track without any obstacles.

**Our Approach:**

1. **IMU-Guided Heading** — The BNO085 IMU provides a stable heading reference. The Teensy's PID loop continuously corrects the steering to maintain a perfectly straight trajectory along each track segment.

2. **Encoder-Based Distance Tracking** — Motor encoder pulses are counted to measure distance traveled. This allows precise detection of when the vehicle has reached a corner.

3. **Wall Detection via Ultrasonic** — Side-mounted ultrasonic sensors detect track walls to maintain centering and trigger cornering sequences.

4. **90° Turn Execution** — Upon reaching a corner, the Teensy executes a pre-calibrated 90° turn using IMU heading data, then resumes straight-line PID control.

5. **Lap Counting** — The total encoder count tracks laps completed. After 12 turns (3 laps × 4 corners), the vehicle stops.

---

## 6. 🔴 Obstacle Challenge Strategy

In the **Obstacle Challenge**, colored traffic sign pillars (red and green) are placed randomly on the track. The vehicle must pass each pillar on the correct side.

**Our Approach:**

1. **Color Segmentation** — The Pi 5 uses calibrated HSV thresholds to isolate red and green pillars from the camera frame.

2. **Contour Analysis** — OpenCV identifies pillar bounding boxes, calculates centroid positions, and determines the pillar's lateral position relative to the vehicle.

3. **Decision Logic:**
   - 🟢 **Green pillar** → Pass on the **left** side
   - 🔴 **Red pillar** → Pass on the **right** side

4. **Steering Command** — The Pi computes the required steering angle and transmits it to the Teensy, which smoothly adjusts the Ackermann servo.

5. **Distance-Aware Reaction** — The perspective-based distance estimation (10cm–100cm zones) allows the vehicle to begin evasive steering early enough for smooth navigation.

<p align="center">
  <img src="v-photos/cv_color_segmentation.jpeg" alt="Color segmentation — red pillar detection" width="45%"/>
  &nbsp;&nbsp;
  <img src="v-photos/cv_obstacle_avoidance.jpeg" alt="Obstacle avoidance — green pillar" width="45%"/>
</p>
<p align="center"><em>Left: Red pillar detection with obstacle distance overlay · Right: Green pillar identification and path blocked warning</em></p>

---

## 7. 🔬 Systems Thinking & Engineering Journey

Engineering is the process of intelligent compromise. Our journey was defined by rapid pivoting to overcome physical constraints, thermal limitations, and strict budget caps.

### Why Raspberry Pi 5 — Not an Android Phone?

Our initial attempts to use an Android phone with custom Kotlin apps resulted in:
- ❌ Severe thermal throttling during continuous operation
- ❌ Background OS latency killing real-time performance
- ❌ Camera view obstruction during steering turns
- ❌ Heavy restrictions on low-level USB serial communication

**Verdict:** A phone is a consumer device, not a continuously running robotics computer. The Pi 5 gave us reliable USB access and a stable Linux environment.

### Why Raspberry Pi 5 — Not an NVIDIA Jetson Nano?

- ❌ Financially risky — too expensive to replace if damaged
- ❌ Shared college lab resources restricted our development time
- ✅ Pi 5 provided a highly capable and accessible alternative

### Why Dedicated Ultrasonic Sensors — Not Camera-Only Distance?

Our OpenCV surface-detection algorithms (Hough lines, perspective geometry, polygon mapping) suffered from:
- ❌ Severe perspective flickering
- ❌ Completely missed obstacles at 10cm range (white-on-white blending)
- ❌ Unacceptable safety risk for collision avoidance

**Verdict:** Raw acoustic reliability of ultrasonic sensors is non-negotiable for safety-critical distance measurement.

### Why USB 3.0 Drive — Not microSD Card?

Constant read/write cycles from Linux operations, logging, and CV processing:
- ❌ Create major I/O bottleneck on SD cards
- ❌ Quickly degrade SD card health and reliability
- ✅ USB 3.0 SanDisk drive significantly improved stability and speed

### Why 550 RPM Motor — Not 190 RPM?

| Motor | Torque | Theoretical Lap Time | Dynamic Range |
|-------|--------|---------------------|---------------|
| 190 RPM | 1.6 kg·cm | ~28.59 seconds | ❌ Limited |
| **550 RPM** | Lower | Faster | ✅ **Superior acceleration/braking** |

The WRO track demands constant stopping and starting — the 550 RPM motor's dynamic acceleration capabilities were essential.

### Why 1.5mm Aluminum — Not 3D-Printed Chassis?

- ❌ 3D-printing a frame thin enough for our electronics would be structurally weak
- ✅ 1.5mm aluminum provides immense rigidity and impact resistance
- ✅ Final weight safely below 800g

---

## 8. 🔨 Reproducibility — How to Build

We have designed this project so that any student or judge can replicate our work using accessible tools.

### Bill of Materials (BOM)

| # | Component | Qty | Unit Cost (₹) | Source |
|---|-----------|:---:|---------------:|--------|
| 1 | Raspberry Pi 5 (8GB) | 1 | ~7,500 | [Official Distributors](https://www.raspberrypi.com/) |
| 2 | Teensy 4.1 Microcontroller | 1 | ~3,500 | [PJRC](https://www.pjrc.com/store/teensy41.html) |
| 3 | TT Motor N25 6V 550RPM w/ Encoder | 1 | 583 | [Robu.in](https://robu.in/product/n25-6v-550rpm-metal-gear-motor-with-encoder-d-type-shaft/) |
| 4 | MG90 Metal Gear Servo | 1 | ~200 | Local electronics |
| 5 | BNO085 9-Axis IMU | 1 | ~800 | [Robu.in](https://robu.in/) |
| 6 | HC-SR04 Ultrasonic Sensor | 2 | ~50 each | Local electronics |
| 7 | USB Webcam | 1 | ~500 | Local electronics |
| 8 | LG INR18650MJ1 3400mAh Battery | 2 | 392 each | [Robu.in](https://robu.in/product/lg-18650-mj1-3400mah-3c-li-ion-battery/) |
| 9 | 2S 7.4V 20A BMS Board (Balanced) | 1 | 70 | [Flyrobo](https://www.flyrobo.in/2s-7.4v-8.4v-20a-18650-lithium-battery-protection-board-with-balanced-version) |
| 10 | MINI560 5V/5A Buck Converter | 1 | 91 | [Robu.in](https://robu.in/product/mini560-dc-5v-5a-step-down-stabilized-module/) |
| 11 | XL4015 5A DC-DC Buck Converter | 2 | 89 each | [Robu.in](https://robu.in/product/xl4015-5a-dc-dc-step-down-adjustable-power-supply-buck-module-led-with-heatsink/) |
| 12 | 2200µF 75V Electrolytic Capacitor | 1 | ~30 | Local electronics |
| 13 | 5-in-1 Aluminum Heat Sink (Pi 5) | 1 | 79 | [Robu.in](https://robu.in/product/5-in-1-aluminum-heat-sink-set-for-raspberry-pi-5/) |
| 14 | Aluminum Heatsink Kit (Pi) | 1 | 18 | [Flyrobo](https://www.flyrobo.in/aluminum-heatsink-kit-for-raspberry-pi) |
| 15 | Silicone Thermal Pad (100×22×1mm) | 1 | 68 | [Flyrobo](https://www.flyrobo.in/silicone-gasket-with-high-thermal-conductivity) |
| 16 | 2S Buck-Boost Charging Module | 1 | 160 | [Flyrobo](https://www.flyrobo.in/2string-buck-boost-fast-charging-module) |
| 17 | 2S Battery Capacity Display | 1 | 127 | [Flyrobo](https://www.flyrobo.in/2s-18650-lithium-battery-capacity-display-module) |
| 18 | PBS-110 Push Button Switch (Green) | 1 | 16 | [Flyrobo](https://www.flyrobo.in/pbs-110-push-button-switch-press-through-green) |
| 19 | 18AWG Teflon Wire (Red) | 1m | 48 | [Robu.in](https://robu.in/product/18awg-single-core-teflon-wire-red-high-temperature/) |
| 20 | 22AWG PVC Wire (Green) | 1m | 10 | [Robu.in](https://robu.in/product/ul1007-22awg-pvc-electronic-wire-green/) |
| 21 | 1.5mm Aluminum Sheet (Laser Cut) | 1 | ~300 | Local fabrication |
| 22 | PETG 3D Printing Filament | ~100g | ~200 | Local 3D printing |
| 23 | TPU 3D Printing Filament | ~20g | ~100 | Local 3D printing |
| 24 | SanDisk USB 3.0 Drive | 1 | ~400 | Local electronics |

### Build Instructions

**Step 1 — Mechanical Assembly**

1. Open the [`models/`](models/) folder
2. Send the `.dxf` files from [`CNC_Files/`](models/CNC_Files/) to a laser cutter using 1.5mm aluminum sheet
3. 3D print components from [`3D_Prints/`](models/3D_Prints/) using the material and infill settings documented in the [models README](models/README.md)
4. Print outer tires using flexible TPU
5. Assemble the Ackermann steering linkage with the MG90 servo

**Step 2 — Electronics Wiring**

1. Reference the wiring diagrams in the [`schemes/`](schemes/) folder
2. Build the 2S battery pack and wire it to the balanced BMS board
3. Wire the MINI560 buck converter → clean 5V to Pi 5
4. Wire the XL4015 buck converters → motor driver and servo power
5. Connect BNO085 IMU and ultrasonic sensors to Teensy 4.1 (I2C + GPIO pins)
6. See the [schemes README](schemes/README.md) for detailed pin mapping

**Step 3 — Software Compilation**

1. Navigate to the [`src/`](src/) directory
2. **Teensy:** Connect via USB → Open Arduino IDE → Compile and upload the C++ firmware from [`src/control/`](src/control/)
3. **Raspberry Pi 5:** Boot from USB 3.0 drive → Install dependencies → Run the Python vision pipeline from [`src/vision/`](src/vision/)

```bash
# On the Raspberry Pi 5
pip install opencv-python pyserial numpy flask
cd src/vision/
python main.py
```

---

## 9. 👥 About the Team

We are **UWR Error 404**, a passionate three-person robotics team from **KMEA Engineering College**, Kerala, India.

<p align="center">
  <img src="t-photos/team_official.jpeg" alt="Team UWR Error 404 — Official Photo" width="60%"/>
</p>
<p align="center"><em>Team UWR Error 404 at KMEA Engineering College</em></p>

| Member | Role | Highlights |
|--------|------|------------|
| **Devanarayanan A** (D5 Tech) | Team Lead & Hardware Architect | NASA Space Apps recognition · Tech education community with 100K+ YouTube subscribers · [YouTube Channel](https://www.youtube.com/@D5Tech) |
| **Arjun Binoj** | Lead Mechanical Engineer | Chassis development · Ackermann steering geometry · Drivetrain optimization · Vehicle stability engineering |
| **Zanin P. Zacharia** | Lead Software Engineer | Computer vision · AI logic · Embedded microcontrollers · ROS 2 framework enthusiast |

Together, we leverage our past experience as **SAUVC finalists** — representing India in international underwater robotics — to engineer highly robust, competition-ready autonomous systems.

<p align="center">
  <img src="t-photos/team_fun.jpeg" alt="Team UWR Error 404 — Fun Photo" width="45%"/>
</p>
<p align="center"><em>Team fun photo 😄</em></p>

---

## 10. 📁 Repository Structure

```
WRO-2026-Future-Engineers-UWR-Error-404/
│
├── 📄 README.md              ← You are here
├── 📄 LICENSE                 ← MIT License
├── 📄 .gitignore              ← Git ignore rules
│
├── 📁 src/                    ← Source code
│   ├── 📁 control/           ← Teensy 4.1 firmware (C++)
│   ├── 📁 vision/            ← Raspberry Pi 5 vision pipeline (Python)
│   ├── 📁 mobile_app/        ← Android companion app (APK)
│   └── 📁 test/              ← Test scripts & calibration
│
├── 📁 models/                 ← CAD files & 3D models
│   ├── 📁 3D_Prints/         ← STL files for 3D-printed components
│   └── 📁 CNC_Files/         ← DXF files for laser-cut chassis
│
├── 📁 schemes/                ← Wiring diagrams & schematics
│
├── 📁 v-photos/               ← Vehicle photos (6 standard views + extras)
├── 📁 t-photos/               ← Team photos (official + fun)
├── 📁 video/                  ← Driving demonstration video link
└── 📁 other/                  ← Supplementary documentation
```

---

<p align="center">
  <strong>Built with ❤️ by UWR Error 404</strong><br/>
  KMEA Engineering College · Kerala, India 🇮🇳<br/>
  WRO 2026 Future Engineers
</p>
