# 🔧 3D Models & CAD Design Files

## Overview

All structural and mechanical components of the UWR Error 404 autonomous vehicle were custom-designed and manufactured. The chassis was laser-cut from 1.5 mm aluminium sheet, while all other custom parts were 3D-printed using **PETG** (structural) and **TPU** (flexible/grip components).

---

## Files in This Folder

| File | Type | Description |
|------|------|-------------|
| `3D_Prints/new chasis complete (Assembly).stl` | STL (3D print / assembly) | Full assembly model of the chassis and printed components — open in any slicer (Cura, PrusaSlicer) or CAD viewer |
| `CNC_Files/new chasis555.dxf` | DXF (laser-cut) | Main 1.5 mm aluminium chassis plate cut file |
| `CNC_Files/STEER TOP new 555.dxf` | DXF (laser-cut) | Upper steering deck plate cut file |
| `CNC_Files/otor mount 555.dxf` | DXF (laser-cut) | Motor mount bracket cut file |

> DXF files are ready to send directly to a laser-cutting service at 1.5 mm aluminium sheet thickness. The STL is the full 3D-printable assembly reference; individual printed parts (wheels, knuckles, brackets — described below) were sliced from this assembly.

---

## Custom Designed Components

### 1. Main Chassis (Lower Plate)
- **Material:** 1.5 mm Aluminium (laser-cut)
- **Dimensions:** 255 mm × 126 mm
- **Features:** Motor mount cutouts, spacer holes, rear axle bearing slots, front steering clearance
- **Manufacturing:** Laser-cut by local fabrication shop (Thrissur, Kerala)

### 2. Upper Steering Deck (Upper Plate)
- **Material:** 1.5 mm Aluminium (laser-cut)
- **Features:** Servo mount holes, camera mount cutout, sensor bracket attachment points
- **Separation from lower plate:** 20mm + 6mm M3 female spacer assembly (~26 mm total)

### 3. Transmission Gears
- **Material:** PETG, 100% infill
- **Ratio:** 1:1 (direct transmission from motor to rear shaft)
- **Notes:** Commercial gears were not available in matching dimensions; custom-designed to fit N25 motor D-shaft and 4 mm stainless steel drive shaft

### 4. Rear Drive Shaft
- **Material:** 4 mm stainless steel rod
- **Length:** Custom cut to rear track width (116 mm + bearing clearances)
- **Coupling:** D-type interface to motor, bolt + heat-set insert to wheels

### 5. Custom Wheels (×4)
- **Inner Wheel Body:** PETG, rigid
  - Diameter: 45 mm (effective rolling diameter: 45.36 mm)
  - Width: 12 mm
  - Center hole: 4.2 mm (4 mm shaft + 0.2 mm clearance)
  - Heat-set M3 insert for shaft bolt
- **Outer Tyre:** TPU, flexible
  - Provides grip and vibration damping on WRO track surface
  - Separate design — pressed/glued onto PETG wheel body

### 6. Steering Knuckles (×2)
- **Material:** PETG
- **Features:** Steering axis bore, tie rod attachment holes (heat-set inserts), wheel mount interface
- **Steering arm inward angle:** 18° (Ackermann geometry)

### 7. Steering Link
- **Material:** PETG
- **Function:** Transfers servo horn rotational motion to one steering knuckle (push/pull)
- **Joints:** M3 bolts with clearance for angular movement

### 8. Ultrasonic Sensor Brackets (×3)
- **Material:** PETG (2-piece bracket + aluminium clamp)
- **Function:** Adjustable mounting for HC-SR04 sensors on vehicle sides and front
- **Adjustment:** Bolt + heat-set insert joint allows angle adjustment during calibration

### 9. Camera Mount
- **Material:** PETG
- **Position:** Above front steering assembly, attached to upper aluminium plate
- **Feature:** Adjustable viewing angle; lockable once optimum position is found

---

## 3D Design Images

Design renders and photos of the 3D-printed components are available in `Images_and_videos/`:

| File | Description |
|------|-------------|
| `3dDising2.png` | Full vehicle CAD render — front view |
| `3dDising4.png` | CAD exploded view |
| `3dDising5.png` | Wheel and tyre detail |
| `3dDising6.png` | Steering mechanism detail |
| `3dPrintedTPUcostumTyre wheel.jpg` | Physical TPU tyre on PETG wheel |
| `Tpuwheel2.jpg` | Wheel comparison |

---

## Print Settings (Recommended)

| Setting | PETG Parts | TPU Parts |
|---------|-----------|-----------|
| Layer Height | 0.2 mm | 0.2 mm |
| Infill | 100% (gears, knuckles) / 40% (brackets) | 25–40% |
| Wall Count | 4 | 3 |
| Print Temp | 235–245°C | 220–230°C |
| Bed Temp | 70–80°C | 40–50°C |
| Print Speed | 40–60 mm/s | 20–30 mm/s |

> **Note:** Transmission gears and steering knuckles must be printed at 100% infill for structural integrity under motor torque.

---

## Material Selection Rationale

| Material | Properties | Use |
|----------|-----------|-----|
| 1.5 mm Aluminium | High strength-to-weight, rigid, accurate laser-cut tolerances | Chassis plates |
| PETG | Good impact resistance, dimensional stability, stronger than PLA | Structural 3D parts |
| TPU | Flexible, grippy, excellent for rubber-like applications | Tyres |
| 4 mm SS rod | High tensile strength, smooth surface for bearings | Drive shaft |
| Stainless M3 spacers | Corrosion resistant, precise length | Electronics mounting |

---

*Team UWR Error 404 — WRO 2026 Future Engineers*
