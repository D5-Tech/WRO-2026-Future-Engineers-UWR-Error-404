# 🎬 Driving Demonstration Video

## Performance Video

> **Video link will be added once the driving demonstration is recorded.**

<!-- 
📌 INSTRUCTIONS: Replace the placeholder below with your YouTube video link.
    Format: https://youtu.be/YOUR_VIDEO_ID
    
    The video should demonstrate:
    1. Open Challenge — 3 laps of autonomous navigation
    2. Obstacle Challenge — autonomous obstacle avoidance with red/green pillars
-->

🔗 **Video URL:** `[To be updated]`

---

### What the Video Demonstrates

| Challenge | Description |
|-----------|-------------|
| **Open Challenge** | The vehicle autonomously completes 3 laps around the WRO track, navigating corners using IMU-guided heading correction and encoder-based distance tracking. |
| **Obstacle Challenge** | The vehicle detects red and green traffic sign pillars using OpenCV color segmentation, dynamically adjusting its path to pass on the correct side of each obstacle. |

### Technical Highlights Shown

- 🧠 Dual-brain architecture (Raspberry Pi 5 + Teensy 4.1) working in real-time
- 📷 Live OpenCV color segmentation and contour detection
- 🔄 PID-controlled straight-line driving and precise cornering
- ⚡ Hardware-interrupt emergency stopping via ultrasonic sensors
- 🏎️ Ackermann steering geometry enabling 45° turning angles
