# 📐 Calibration Data — UWR Error 404

## All measured calibration values for reproducibility

*All values measured on the physical vehicle during development testing.*

---

## 1. Robot Physical Dimensions

| Parameter | Value |
|-----------|-------|
| Total Length | 255 mm |
| Total Width | 126 mm |
| Total Height | 130 mm |
| Wheelbase | 170 mm |
| Front Track Width | 113 mm |
| Rear Track Width | 116 mm |
| Ground Clearance | ~5 mm (front and rear) |
| Vehicle Weight (target) | 700–800 g |
| WRO Weight Limit | 1500 g |

---

## 2. Encoder & Wheel Calibration

| Parameter | Value | Method |
|-----------|-------|--------|
| Encoder CPR | 465.8 counts/output revolution | 10 revolutions = 4658 counts |
| Wheel diameter (nominal) | 45 mm | Design value |
| Effective rolling diameter | 45.36 mm | Measured from travel |
| Effective wheel circumference | 142.5 mm | 10 front-wheel revolutions = 1425 mm |
| Distance per encoder count | 0.3059 mm/count | Circumference / CPR |
| Encoder direction | Forward = count increases | Verified by test |

**Verification method:**
- Marked rear wheel, counted 10 full revolutions manually → 4658 counts
- Measured linear travel over 10 revolutions → 1425 mm → circumference = 142.5 mm
- Calculated effective diameter = 142.5 / π = 45.36 mm

---

## 3. Steering Calibration

| Parameter | Value |
|-----------|-------|
| Servo center command | 75 |
| Servo left limit | 25 (maximum left steering) |
| Servo right limit | 125 (maximum right steering) |
| Wheel straight-ahead at servo | 75 → 90° physical |
| Maximum steering angle | ±45° |
| Steering mechanical free play | ~2–3° |
| Ackermann inner wheel angle | 30° |
| Ackermann outer wheel angle | 24° |
| Steering arm inward angle | 18° (each side) |

---

## 4. BNO085 IMU Orientation

| Axis | Direction |
|------|-----------|
| +X | Forward |
| +Y | Left |
| −Y | Right |
| +Z | Up |

The BNO085 is mounted with its standard orientation aligned to the vehicle axes above.

---

## 5. Straight-Line Test Results

| Parameter | Value |
|-----------|-------|
| Servo command | 75 (center) |
| Travel distance | 1000.2 mm |
| Encoder count | 2940 |
| Yaw change | +2.86° |
| Physical drift | 50 mm to the RIGHT |

> **Note:** The 50 mm drift is **not hard-coded** as a correction. The heading controller (BNO085) and wall-centering algorithm compensate for this dynamically. The drift measurement is used only to verify the controller is effective.

---

## 6. Motor PWM → Speed Mapping (Free-Run, Unloaded)

| PWM Value | Motor RPM | Linear Speed |
|-----------|-----------|-------------|
| 50 | 104.51 RPM | 0.248 m/s |
| 60 | 129.50 RPM | 0.308 m/s |
| 70 | 154.32 RPM | 0.366 m/s |
| 80 | 179.05 RPM | 0.425 m/s |
| 90 | 204.55 RPM | 0.486 m/s |
| 100 | 228.60 RPM | 0.543 m/s |
| 110 | 255.05 RPM | 0.606 m/s |
| 120 | 280.64 RPM | 0.667 m/s |

> **Important:** These are **unloaded (free-run)** values. Actual loaded vehicle speeds will be lower due to friction, tyre deformation, and terrain resistance. Use these as initial feed-forward references for the PI speed controller, not as absolute values.

---

## 7. Loaded Braking Test Results

Measured stopping distance from various speeds with motor brake engaged (Pin 8 & 9 both LOW):

| Initial Speed | Stopping Distance | Measured Deceleration |
|--------------|------------------|----------------------|
| ~0.147 m/s (PWM 50) | 9.18 mm | ~1175 mm/s² |
| ~0.281 m/s (PWM 70) | 25.70 mm | ~1541 mm/s² |
| ~0.373 m/s (PWM 90) | 32.73 mm | ~2128 mm/s² |
| ~0.499 m/s (PWM 110) | 50.48 mm | ~2463 mm/s² |

**Braking model:**
```
d_stop = v² / (2 × a_decel)
a_safe = a_decel × 0.85    ← 15% conservative safety margin
Brake_Distance = v² / (2 × a_safe)
```

> **Note:** Testing was limited to a ~2.5 m development mat. The 4-point deceleration table is sparse; the 0.85 safety factor compensates for this uncertainty.

---

## 8. Camera Calibration (Logitech C920 @ 640×480)

| Parameter | Value |
|-----------|-------|
| Camera model | Logitech C920 |
| Processing resolution | 640 × 480 |
| Focal length fx | 692.00 px |
| Focal length fy | 646.00 px |

<p align="center">
  <img src="photos/camera_fx_fy_calibration.png" alt="Live overlay confirming fx and fy calibration values on a real pillar frame" width="45%"/>
</p>
<p align="center"><em>Live debug overlay on an actual captured frame confirming these are measured, in-use values (not just documented ones) — pixel bounding box size and the fx/fy constants are printed directly on the video feed.</em></p>

> `fx` is used as the primary constant for distance calculation from object width.

**Distance formula:**
```
Distance_mm = (fx × REAL_WIDTH_mm) / Pixel_Width_on_Screen
Distance_cm = Distance_mm / 10
```

**Example for pillar (50 mm wide):**
```
Distance_mm = (692 × 50) / pixel_width
```

---

## 9. Vision HSV Color Thresholds

All thresholds tuned for indoor WRO lighting conditions with fluorescent/LED lighting.

### Green Pillar
| Parameter | Value |
|-----------|-------|
| Lower bound | H=46, S=61, V=57 |
| Upper bound | H=136, S=255, V=196 |
| Notes | Tuned to ignore yellow floor reflections and green shadows |

### Red Pillar
Red wraps around the HSV hue wheel (0° and 180° are both red in OpenCV):

**Range 1:**
| Parameter | Value |
|-----------|-------|
| Lower bound | H=0, S=100, V=50 |
| Upper bound | H=10, S=255, V=255 |

**Range 2:**
| Parameter | Value |
|-----------|-------|
| Lower bound | H=160, S=100, V=50 |
| Upper bound | H=180, S=255, V=255 |

Detection = `red_mask1 | red_mask2` (bitwise OR of both ranges)

---

## 10. Object Detection Filters

| Filter | Value | Purpose |
|--------|-------|---------|
| Minimum contour area | 800 px² | Reject small noise/reflections |
| Minimum polygon corners | ≥ 4 | Reject non-rectangular contours |
| Orientation check | Height > Width | Reject horizontal flat objects |

---

## 11. Control System Timing

| Loop | Frequency | Period |
|------|-----------|--------|
| Fast control loop (PID + IMU + Encoder) | 200 Hz | 5 ms |
| Medium sensor loop (Ultrasonics) | ~22 Hz | 45 ms cycle |
| Individual ultrasonic spacing | — | 15 ms between each |
| Slow telemetry loop | 20 Hz | 50 ms |

---

## 12. I2C Device Addresses

| Device | I2C Address |
|--------|------------|
| BNO085 IMU | 0x4A |
| TCS34725 Color Sensor | 0x29 |

Both devices share the same I2C bus (Teensy Pins 18/19) without address conflict.

---

*All values measured and validated by Team UWR Error 404 during hardware development.*  
*KMEA Engineering College, Kerala, India — WRO 2026 Future Engineers*
