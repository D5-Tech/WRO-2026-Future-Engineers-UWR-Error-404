# 📓 Engineering Journal — UWR Error 404

## WRO 2026 Future Engineers — Full Engineering Journey

*Team: UWR Error 404 | Team Number: 1021 | Kerala, India*

---

## Overview

This journal documents the complete engineering journey of Team UWR Error 404 from initial concept through to the final competition-ready autonomous vehicle. Three B.Tech Robotics & Automation students at KMEA Engineering College built this robot from scratch while balancing semester exams, internships, and academic responsibilities — with limited funding, no lab sponsorship, and a strict 2-month timeline.

---

## Phase 1: Understanding the Competition

Before touching any hardware, we spent time deeply studying:
- The WRO 2026 Future Engineers rules and requirements
- What top-performing teams in previous years built
- What the judges evaluate (documentation quality, engineering decisions, reproducibility)
- The physical WRO track layout: 3m × 3m, 4 sections, wall height, obstacle pillars

Key decisions at this phase:
- **We would build everything from scratch** — no kit, no pre-built chassis
- **We would document every decision** including failed approaches
- **We needed a vision system** capable of distinguishing green from red pillars

---

## Phase 2: Vision System Exploration (6 Major Iterations)

The vision processor was the most challenging component to select. We went through 6 major architecture revisions:

### Iteration 1: ESP32-CAM
**Status:** ❌ Abandoned  
**Issues:** Camera module overheated during sustained operation. FPS dropped significantly under load. Image quality insufficient for reliable color detection. USB communication issues during Teensy programming from the same power rail.

### Iteration 2: ESP32-S3 with Shark Camera
**Status:** ❌ Abandoned  
**Issues:** More stable than ESP32-CAM, but the compute available was still insufficient for real-time OpenCV processing. Frame rates were acceptable in isolation but degraded with any background task running.

### Iteration 3: Android Smartphone (Multiple Attempts)
**Status:** ❌ Abandoned (significant effort invested)  
**Concept:** Modern smartphones have powerful processors, built-in cameras (wide + normal), storage, display, Wi-Fi/Bluetooth, and battery. In theory this could work.  
**Approach attempted:**
- Developed a custom Android app using Android Studio + Kotlin
- Tried Flutter (insufficient performance for low-latency CV)
- Tried TensorFlow Lite on-device ML
- Tried using the phone's dual cameras simultaneously (front + rear)
- Tried communicating with Teensy via USB OTG

**Issues discovered:**
- Android restricts background services, USB device access, and low-level GPIO
- Phone thermal throttling caused severe performance drops during sustained CV workload
- USB OTG communication with Teensy unreliable; newer Arduino CH340 drivers incompatible
- Cannot run truly concurrent camera streams on Android reliably
- High latency (200–500 ms) when running heavy CV workloads
- Not suitable for continuous autonomous operation

### Iteration 4: Laptop (as processing unit)
**Status:** ❌ Impractical  
**Concept:** Use the team's laptop as the processing brain, communicating via USB to Teensy  
**Issues:** Weight, size, power requirements. Could not physically mount on vehicle. Used for testing only.

### Iteration 5: NVIDIA Jetson Nano (College Lab)
**Status:** ❌ Unavailable  
**Concept:** Jetson Nano is ideal for CV workloads — GPU-accelerated inference, Linux, GPIO  
**Issues:** College lab Jetson Nanos were already in use by other senior projects. Risk of damage = cost to replace. Limited lab access hours (closed after 5:30 PM — when we had free time).

<p align="center">
  <img src="photos/board_comparison.jpg" alt="Teensy 4.1, ESP32-S3-WROOM-2, and Raspberry Pi 5 side by side" width="70%"/>
</p>
<p align="center"><em>Three of the boards actually on the bench during selection — Teensy 4.1 (left), ESP32-S3-WROOM-2 module (centre), Raspberry Pi 5 with active cooler (right).</em></p>

### Iteration 6: Raspberry Pi 5 (8 GB) — **SELECTED** ✅
**Status:** ✅ Final solution  
**Source:** Borrowed from a college friend + later acquired  
**Why it works:**
- Proper Linux environment (Raspberry Pi OS 64-bit)
- Python 3 + OpenCV work natively without workarounds
- USB camera connects directly
- Hardware UART for Teensy communication
- 8 GB RAM — sufficient for OpenCV + Python + OS concurrently
- Acceptable processing speed for 640×480 color segmentation

---

## Phase 3: Storage Selection

**Initial choice:** microSD card  
**Problem identified:** Raspberry Pi 5 running continuous CV workloads performs many small random reads/writes. microSD cards degrade quickly under sustained random I/O and can cause brown-outs or corrupted filesystems.

**Final choice:** SanDisk USB 3.0 storage device  
**Reason:** 3–5× faster random read/write than microSD. No risk of card corruption. USB 3.0 on Pi 5 delivers near-SSD performance for the OS.

---

## Phase 4: Microcontroller Selection

**Candidates evaluated:**
- ESP32 — insufficient PWM precision, single-core bottleneck with concurrent tasks
- Arduino Mega — 16 MHz AVR, too slow for 200 Hz PID loop
- STM32 — Viable but complex ecosystem for our timeline
- **Teensy 4.1** ✅ — 600 MHz ARM Cortex-M7, 3.3V logic, hardware PWM, multiple hardware serial, hardware interrupt pins

**Critical Teensy 4.1 advantages for our design:**
1. 600 MHz CPU → handles 200 Hz control loop + sensor polling + serial + encoder decoding simultaneously
2. 3.3V logic → native compatibility with BNO085
3. Hardware interrupt pins 10, 11 → zero-latency encoder pulse counting
4. Multiple UART hardware ports → dedicated port for Pi communication (Serial1 on pins 0/1) without blocking USB Serial

---

## Phase 5: IMU Selection

**Candidates:**
- MPU-6050 — 6-DOF only (no magnetometer); heading drift significant over 3 laps
- MPU-9250 — 9-DOF but requires user-side Kalman/Madgwick filter implementation
- **BNO085** ✅ — Internal SHTP DSP handles sensor fusion; outputs stable quaternion + Euler angles

<p align="center">
  <img src="photos/bno085_imu.jpg" alt="BNO085 9-DOF IMU breakout wired to the Teensy" width="45%"/>
</p>
<p align="center"><em>The BNO085 breakout with VIN/GND/SCL/SDA leads soldered directly to the board pads.</em></p>

**Why BNO085 specifically:**
- ARVR Stabilised Game Rotation Vector mode is optimal for ground vehicles (suppresses gravity noise)
- Outputs heading at up to 400 Hz; we poll at 200 Hz matching our control loop
- No user-side filter code needed → reduced Teensy CPU load
- I2C interface at 3.3V → direct connection to Teensy

---

## Phase 6: Motor System Evolution

### First candidate: N20 gearmotor
**Issue:** At the required wheel diameter (45 mm), the N20's torque at the speeds needed was insufficient for reliable vehicle movement at target weight (700–800 g).

### Second candidate: 190 RPM motor
**Calculation:** With 45 mm wheel → v = 190 × π × 0.045 / 60 ≈ 0.448 m/s  
Track perimeter = 4 × 3.2 m = 12.8 m → theoretical lap time ≈ 28.6 s  
**Issue:** Too slow for competitive laps; limited acceleration range for controller tuning.

### Final selection: N25 550 RPM with Encoder ✅
**Benefits:**
- Higher speed range (0–0.667 m/s at max PWM unloaded)
- Encoder (465.8 CPR) enables closed-loop speed and distance control
- Sufficient torque for vehicle weight
- Compact 25 mm body diameter
- D-type shaft for positive mechanical gear coupling

---

## Phase 7: Chassis Design Iterations

**v1 — Fully 3D printed PETG chassis:**  
Issue: Thin walls = weak. Increasing thickness → heavier and larger. Integration of electronics required too many cutouts that weakened structure.

**v2 — 1 mm aluminium laser-cut:**  
Issue: Too thin. Prone to bending during assembly. Insufficient rigidity for mounting heavy electronics.

**v3 — 1.5 mm aluminium laser-cut (FINAL):**  
Correct balance. Rigid enough for all components. Laser-cut accurately. Weight within budget.

**Chassis dimension evolution:**
- v1: 150 mm × 106 mm (too cramped for electronics)
- v2: 170 mm × 112 mm (slightly insufficient lateral space)
- **v3 FINAL: 170 mm × 118 mm** (all electronics fit; stability maintained)

---

## Phase 8: Wheel & Tyre Design

**Initial wheel diameter considered: 60 mm**  
Issue: Higher rotational inertia. Vehicle continues moving after stop command (overrun). Less precision per encoder count (more distance per revolution → coarser position control).

**Final wheel diameter: 45 mm**  
Lower rotational inertia → faster response, more precise stopping, finer encoder resolution per mm of travel.

**Dual-material wheel construction (our innovation):**
- Inner body: PETG (rigid, light, strong)
- Outer tyre: TPU (flexible, grippy, vibration-absorbing)
This allows optimizing structural strength and traction independently.

---

## Phase 9: Test Track Construction

The WRO track is 3m × 3m with colored walls — which is approximately 10 ft × 10 ft.

**Problem:** No suitable indoor space available.
- College classroom: unavailable during testing hours (locked after 5:30 PM)
- College lab: reserved for senior projects

**Solution:** A team member's home rooftop  
We printed a scaled WRO track layout on paper, set up colored wall sections, and conducted all development testing on the rooftop after college hours — including nighttime testing sessions with portable LED lighting.

<p align="center">
  <img src="photos/test_track_setup.jpg" alt="Printed WRO track layout with obstacle pillars on the rooftop" width="48%"/>
  &nbsp;
  <img src="photos/test_track_obstacles.jpg" alt="Test track with multiple green and red obstacle pillars placed" width="48%"/>
</p>
<p align="center"><em>The rooftop test track — printed section markings and hand-made obstacle pillars used for every development run.</em></p>

We could not afford commercial obstacle pillars during early development, so we hand-built our own from card stock, painted red and green to the WRO colour spec, for HSV threshold tuning before switching to the final pillar design:

<p align="center">
  <img src="photos/handmade_test_pillars.jpg" alt="Hand-made cardboard obstacle pillars painted red and green" width="55%"/>
</p>

---

## Phase 10: Vision Algorithm Development

### Attempt 1: Camera-based distance estimation (floor-path detection)
**Approach:** Detect floor/surface using Canny edge detection, Hough lines, create a perspective polygon representing the driving path, estimate distances from geometry.  
**Issue:** The system was unreliable. Floor and white obstacle could look similar. Hough lines from obstacles incorrectly detected as floor boundary. The polygon changed shape incorrectly between frames. A white obstacle at 10 cm could still be missed.  
**Decision:** Abandoned camera-based depth estimation for obstacle distance.

### Final approach: Task separation ✅
- **Camera (OpenCV):** Color detection only — reliably identifies green vs red vs white objects by HSV thresholding
- **Ultrasonic sensors:** All distance measurement — deterministic, reliable, direct physical measurement

This separation made each subsystem simpler and more reliable than a combined camera-depth approach.

---

## Phase 11: Electrical Engineering Details

### Battery system engineering
We evaluated multiple battery options:
- Li-Po pack: Heavier, bulkier, less available in India
- Single large 18650 cell: Lower voltage, limited capacity
- **2× LG MJ1 in series:** 8.4V, ~3400 mAh, ~200g total weight ✅

LG MJ1 selection criteria:
- 3400 mAh (highest capacity in standard 18650 format)
- 3C discharge rating (10A continuous — more than our peak draw)
- ~95g per cell → 190g total (vs 200–400g for Li-Po equivalents)
- Widely tested, high-quality chemistry

BMS selection criteria:
- Must have: overcurrent, overcharge (>4.2V/cell), overdischarge (<2.8V/cell) protection
- Must have: cell balancing (prevents one cell from diverging)
- Selected: 2S 20A with balanced version

### Motor driver noise decoupling
We added:
- 2200 µF / 75V electrolytic capacitor across MDD3A power rails (bulk energy, absorbs motor back-EMF)
- 100 nF ceramic capacitor in parallel (high-frequency switching noise)

This prevents motor current spikes from causing Raspberry Pi or Teensy brown-outs or resets.

---

## Phase 12: PCB Repair Under Budget Constraints

During testing, the main motor driver PCB had a soldering joint failure — the pad lifted on a critical connection point. With no budget to purchase a replacement and competition approaching:

1. Used a sharp blade to expose fresh copper on the PCB trace beneath the lifted pad
2. Soldered a bridge wire to the exposed trace
3. Insulated with heat-shrink

<p align="center">
  <img src="photos/pcb_trace_repair.jpg" alt="Bridge wire soldered to exposed copper trace after a lifted pad repair" width="55%"/>
</p>
<p align="center"><em>The exposed-copper bridge repair on the driver board — visible scraped trace with the new wire soldered directly to it.</em></p>

This repair restored full functionality. This reflects our engineering philosophy: solve the problem with available resources rather than waiting for ideal conditions.

---

## Timeline Summary

| Date | Milestone |
|------|-----------|
| Early July 2026 | Competition research & initial architecture design |
| July 2026 | ESP32-CAM and ESP32-S3 attempts |
| July–Aug 2026 | Android phone vision attempts |
| Aug 1–7, 2026 | Switch to Raspberry Pi; chassis design v1-v2 |
| Aug 7–12, 2026 | Chassis v3 laser cutting; motor + encoder integration |
| Aug 12–15, 2026 | Steering system integration; BNO085 firmware |
| Aug 15–20, 2026 | Ultrasonic array; voltage dividers; full electrical integration |
| Aug 20–22, 2026 | OpenCV color detection; Teensy-Pi UART communication |
| Aug 22–24, 2026 | Open challenge firmware; state machine; encoder calibration |
| Aug 24–26, 2026 | Obstacle challenge integration; repository preparation |

---

## Key Lessons Learned

1. **Start with reliability, not sophistication.** Camera-based depth estimation seemed clever but was unreliable. Simple ultrasonic + OpenCV color gave a more robust system.

2. **Separation of concerns matters.** The dual-brain architecture (Pi for vision, Teensy for control) was the single most important architectural decision.

3. **Budget constraints force creativity.** Custom PETG/TPU wheels, rooftop test track, PCB repair under constraints — each limitation pushed us to engineer better solutions.

4. **Document as you go.** Every failed iteration is engineering data. It tells judges you understand the problem space, not just the solution.

5. **Calibration data is gold.** Measured deceleration tables, encoder CPR, focal length calibration — quantitative data makes the system reproducible.

---

*Documented by Team UWR Error 404 — WRO 2026 Future Engineers*  
*KMEA Engineering College, Kerala, India*
