# 🏗️ Models — CAD Files & 3D-Printable Components

This directory contains all mechanical design files used in the construction of our autonomous vehicle.

## Directory Structure

```
models/
├── 3D_Prints/      # STL files for 3D-printed components
└── CNC_Files/      # DXF files for laser-cut aluminum chassis parts
```

## 3D-Printed Components

| File | Component | Material | Infill | Notes |
|------|-----------|----------|--------|-------|
| `new chasis complete (Assembly).stl` | Full vehicle assembly reference | — | — | Reference model showing all parts assembled |

### Print Settings (Functional Parts)

| Component | Material | Infill | Layer Height |
|-----------|----------|--------|--------------|
| Transmission Gear (1:1) | PETG | **100%** | 0.15 mm |
| Steering Knuckles | PETG | 80% | 0.2 mm |
| Steering Link | PETG | 80% | 0.2 mm |
| Inner Wheel Core | PETG | 60% | 0.2 mm |
| Outer Tire | TPU (Flexible) | 40% | 0.2 mm |
| Camera Mount Bracket | PETG | 60% | 0.2 mm |
| Ultrasonic Sensor Brackets | PETG | 60% | 0.2 mm |
| Battery Enclosure | PETG | 80% | 0.2 mm |

> **Note:** The 1:1 transmission gear **must** be printed at 100% infill in PETG for structural integrity under continuous motor load.

## CNC / Laser-Cut Parts

| File | Component | Material | Thickness |
|------|-----------|----------|-----------|
| `new chasis555.dxf` | Main chassis plate | Aluminum 6061 | 1.5 mm |
| `STEER TOP new 555.dxf` | Upper steering plate | Aluminum 6061 | 1.5 mm |
| `otor mount 555.dxf` | Motor mounting bracket | Aluminum 6061 | 1.5 mm |

### Fabrication Notes

- **Process:** Laser cutting (recommended) or CNC routing
- **Material:** Aluminum 6061 T6 sheet, 1.5 mm thickness
- **Tolerance:** ±0.1 mm for proper bolt hole alignment
- **Post-processing:** Deburr all edges, countersink screw holes as marked
