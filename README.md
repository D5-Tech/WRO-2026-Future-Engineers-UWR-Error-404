

\# UWR Error 404 - WRO 2026 Future Engineers



\## 1. Project Overview \& Architecture



Welcome to the official repository for UWR Error 404’s autonomous vehicle, engineered specifically for the WRO 2026 Future Engineers competition. Our robot represents a balanced fusion of advanced computer vision, robust electromechanical design, and ultra-low latency hardware processing.



At the core of our architecture is a dual-brain system. The high-level decision-making and visual processing are handled by a Raspberry Pi 5 running a dedicated Linux environment, which processes OpenCV color segmentation and environmental logic. The low-level, real-time "instant action" brain is powered by a Teensy 4.1 microcontroller. The Teensy directly interfaces with our TT motor encoders, the BNO085 9-axis IMU, and the steering servo, instantly translating the Pi 5's high-level trajectory commands into precise, closed-loop electromechanical movements. This strict division of labor ensures that heavy computer vision algorithms on the Pi never interrupt the microsecond-critical timing required for the microcontroller's PID loops and safety stops.



\## 2. Mobility and Mechanical Design



Our chassis was engineered through multiple iterative cycles to achieve maximum rigidity and a compact footprint while keeping the total vehicle mass well below the maximum 1.5 kg competition limit. Ultimately, the complete vehicle weighs between 700g and 800g, allowing for rapid acceleration and minimal inertial drift.



\*\*Chassis Construction:\*\*

We selected a 1.5 mm laser-cut aluminum sheet for the core chassis. This specific thickness offered a perfect structural compromise: a 1 mm sheet was too thin and prone to deformation during handling, while a 2 mm sheet added unnecessary dead weight. To accommodate our internal electronics while maintaining a tight turning radius, our final chassis dimensions measure 170 mm in wheelbase and 118 mm in track width. This yields a wheelbase-to-track-width ratio of roughly 1:1.44, providing a highly maneuverable platform that remains incredibly stable during sharp cornering.



\*\*Steering Mechanism:\*\*

The front of the vehicle utilizes a single-servo Ackermann steering system positioned between two aluminum plates separated by \~26mm of spacers. We utilized an MG90 metal-geared servo, which provides superior mechanical robustness under load compared to standard plastic-geared SG90 servos. The servo drives a 3D-printed PETG steering link connected to the steering knuckles, incorporating an inward steering-arm angle of approximately 18 degrees. This Ackermann geometry ensures the inner front wheel turns at a sharper angle than the outer wheel, projecting toward a common instantaneous center of rotation. This eliminates tire scrub and allows aggressive steering angles up to 45 degrees for tight track maneuvers.



\*\*Drive System:\*\*

The vehicle features a single-shaft rear-wheel-drive system utilizing a 4 mm stainless-steel rod. Power is delivered by a 6V TT planetary gear motor with an integrated encoder. We initially tested a 190 RPM motor configuration, which yielded 1.6 kg·cm of torque and a theoretical WRO lap time of 28.59 seconds. However, we quickly realized we required a higher top-end speed range for rapid acceleration and braking sequences. We ultimately integrated a 550 RPM motor, transferring power to the rear shaft via a custom-designed, 100% infill PETG 1:1 transmission gear.



\*\*Wheels and Tires:\*\*

To reduce rotational inertia and maintain precise encoder tracking, we downsized our wheels from an initial 60 mm diameter to a 45 mm diameter with a 12 mm width. The wheels feature a rigid 3D-printed PETG inner core wrapped in a flexible, high-traction TPU 3D-printed outer tire. The vehicle maintains a low ground clearance of 5 mm, centralizing the mass within the support polygon of the wheels for enhanced static and dynamic stability.



\## 3. Power and Sensor Architecture



\*\*Power Distribution:\*\*

The vehicle is powered by a 2S configuration of LG INR18650MJ1 3400mAh lithium-ion batteries, chosen for their lightweight profile (under 100g) and high discharge capacity. These are protected by a dedicated balanced BMS board featuring overcharge and over-discharge capabilities to prevent catastrophic cell failure during continuous testing. To step down the voltage safely and cleanly, we implemented three separate buck converters arranged vertically via mechanical spacers. A high-quality MINI560 5A converter provides a clean, zero-noise 5V line exclusively for the Raspberry Pi 5. Two separate XL4015 buck converters handle the noisier motor driver and servo logic. We also integrated a 2200uF 75V electrolytic capacitor and ceramic capacitors on the motor driver lines to aggressively filter voltage spikes.



\*\*Sensor Architecture:\*\*

Sensor placement is carefully centralized to optimize the vehicle's center of gravity.



\* \*\*IMU:\*\* The BNO085 9-axis IMU is mounted centrally using 6 mm spacers to isolate it from chassis vibrations, providing an ultra-stable heading reference for the Teensy 4.1.





\* \*\*Vision:\*\* A USB camera is mounted on an adjustable 3D-printed top bracket above the front steering assembly, calibrated specifically to view the track boundaries and color zones.





\* \*\*Distance Sensors:\*\* Two ultrasonic sensors are mounted to the sides using adjustable PETG and aluminum brackets. These sensors trigger hardware-level interrupts for immediate obstacle avoidance.







\## 4. Software Architecture



Our software architecture is built around asynchronous serial processing, ensuring visual analysis never blocks physical electromechanical movement.



\* \*\*High-Level Logic (Raspberry Pi 5):\*\* The Pi acts as the main computational brain. Running standard Python environments, we utilize OpenCV to process frames from the USB camera to perform color segmentation (identifying red and green zones), identify contours, and draw bounding boxes.





\* \*\*Low-Level Logic (Teensy 4.1):\*\* The Pi communicates trajectory vectors—such as steering angles, forward/backward states, and speed parameters—directly to the Teensy 4.1 via a USB serial/UART connection. The Teensy runs a strict state machine with hardware-timed PID loops. It constantly reads the motor encoders and the BNO085 IMU data to maintain a perfectly straight line or execute a calculated turn.





\* \*\*Hardware Interrupts:\*\* The ultrasonic sensors feed directly into the Teensy. If an obstacle is detected within the critical 10 cm zone, the Teensy logic overrides the Pi's serial commands and executes an emergency stop, completely bypassing the slower Python computer vision pipeline to ensure instantaneous safety.







\## 5. Systems Thinking \& Engineering Journey



Engineering is the process of intelligent compromise. Our journey was defined by rapid pivoting to overcome physical constraints, thermal limitations, and strict budget caps.



\* \*\*We chose a Raspberry Pi 5 instead of an Android mobile phone because\*\* our attempts to run custom Kotlin/Android Studio apps resulted in severe thermal throttling, background OS latency, camera view obstruction during turning, and heavy restrictions on low-level USB serial communication to our microcontrollers. A phone is a consumer device, not a continuously running robotics computer; the Pi 5 gave us reliable USB access and a stable Linux environment for easier Python/OpenCV development.





\* \*\*We chose a Raspberry Pi 5 instead of an NVIDIA Jetson Nano because\*\* a Jetson Nano was too financially risky for our budget to replace in the event of hardware damage, and relying on shared college lab resources restricted our development time. The Pi 5 provided a highly capable and accessible alternative.





\* \*\*We chose dedicated ultrasonic sensors instead of relying purely on the webcam for distance mapping because\*\* our OpenCV surface-detection algorithms (using Hough lines, perspective geometry, and polygon mapping) suffered from severe perspective flickering. The camera algorithm completely missed critical obstacles at the 10 cm range due to white-on-white color blending, making it an unacceptable safety risk compared to the raw acoustic reliability of ultrasonic waves.





\* \*\*We chose a SanDisk USB 3.0 drive instead of a standard microSD card because\*\* the constant read/write cycles of Linux operations, logging, and computer vision processing create a major bottleneck and quickly degrade SD card health. The USB 3.0 drive connected directly to the Pi 5 significantly improved our system stability and processing speeds.





\* \*\*We chose a 550 RPM motor instead of an N20 or 190 RPM motor because\*\* although the 190 RPM motor gave us great torque and a theoretical 28-second lap time, we needed the dynamic acceleration capabilities of the 550 RPM gear range to handle the constant stopping and starting required by the WRO track's random obstacle layout.





\* \*\*We chose a 1.5 mm aluminum chassis instead of a fully 3D-printed chassis because\*\* 3D printing a frame thin enough to fit our electronics while leaving space for tolerances would make it structurally weak. A 1.5 mm aluminum sheet provided immense rigidity and impact resistance while keeping our final weight safely below 800 grams.







\## 6. Reproducibility (How to Build)



We have designed this project so that any student or judge can replicate our work using accessible tools. A complete Bill of Materials (BOM) detailing our exact suppliers and rates is provided below to guarantee budget transparency and exact reproducibility.



\### Bill of Materials (BOM) \& Sourcing



| Component | Quantity | Price (INR) | Supplier / Exact Purchase Link |

| --- | --- | --- | --- |

| \*\*XL4015 5A DC-DC Buck Step Down Power Supply\*\* | 2 | 89 | \[Robu.in Link](https://robu.in/product/xl4015-5a-dc-dc-step-down-adjustable-power-supply-buck-module-led-with-heatsink/) |

| \*\*LG INR18650MJ1 3400mAh (3c) Li-Ion Battery\*\* | 2 | 392 | \[Robu.in Link](https://robu.in/product/lg-18650-mj1-3400mah-3c-li-ion-battery/) |

| \*\*5 in 1 Aluminum Heat Sink Set for Pi 5\*\* | 1 | 79 | \[Robu.in Link](https://robu.in/product/5-in-1-aluminum-heat-sink-set-for-raspberry-pi-5/) |

| \*\*MINI560 DC 5V 5A Step-Down Stabilized Module\*\* | 1 | 91 | \[Robu.in Link](https://robu.in/product/mini560-dc-5v-5a-step-down-stabilized-module/) |

| \*\*TT Motor - N25 6V 550RPM With Encoder (D Shaft)\*\* | 1 | 583 | \[Robu.in Link](https://robu.in/product/n25-6v-550rpm-metal-gear-motor-with-encoder-d-type-shaft/) |

| \*\*18AWG Single Core Teflon Wire (Red)\*\* | 1 | 48 | \[Robu.in Link](https://robu.in/product/18awg-single-core-teflon-wire-red-high-temperature/) |

| \*\*UL1007 22AWG PVC Electronic Wire (Green)\*\* | 1 | 10 | \[Robu.in Link](https://robu.in/product/ul1007-22awg-pvc-electronic-wire-green/) |

| \*\*Aluminum Heatsink Kit for Raspberry Pi\*\* | 1 | 18 | \[FlyRobo Link](https://www.flyrobo.in/aluminum-heatsink-kit-for-raspberry-pi?search=Aluminum%20Heatsink%20Kit%20for%20Raspberry%20Pi\&description=true) |

| \*\*2S 7.4V/8.4V 20A 18650 Lithium BMS (Balanced)\*\* | 1 | 70 | \[FlyRobo Link](https://www.flyrobo.in/2s-7.4v-8.4v-20a-18650-lithium-battery-protection-board-with-balanced-version) |

| \*\*PBS-110 Push Button Switch (Green)\*\* | 1 | 16 | \[FlyRobo Link](https://www.flyrobo.in/pbs-110-push-button-switch-press-through-green?search=PBS-110%20Push%20Button%20Switch%20Press%20Through%20-%20Green\&description=true) |

| \*\*Silicone Gasket Thermal Conductivity (100x22x1mm)\*\* | 1 | 68 | \[FlyRobo Link](https://www.flyrobo.in/silicone-gasket-with-high-thermal-conductivity?search=Silicone%20Gasket%20with%20High%20Thermal%20Conductivity%20-%20100x22x1mm\&description=true) |

| \*\*2 String Buck-Boost Fast Charging Module\*\* | 1 | 160 | \[FlyRobo Link](https://www.flyrobo.in/2string-buck-boost-fast-charging-module?search=2%20String%20Buck-boost%20Fast%20Charging%20Module\&description=true) |

| \*\*2S 18650 Lithium Battery Capacity Display Module\*\* | 1 | 127 | \[FlyRobo Link](https://www.google.com/search?q=https://www.flyrobo.in/2s-18650-lithium-battery-capacity-display-module%3Fsearch%3D2S%252018650%2520Lithium%2520Battery%2520Capacity%2520Display%2520Module%26description%3Dtrue) |



\### Build Instructions



1\. \*\*Mechanical Assembly:\*\* Open the `models/` folder. Send the `.dxf` chassis files to a laser cutter using 1.5 mm aluminum sheet. 3D print the transmission gears, steering knuckles, and inner wheels using PETG (ensure 100% infill for the gears). Print the outer tires using flexible TPU. Assemble the Ackermann steering linkage with the MG90 servo exactly as detailed in our CAD diagrams.





2\. \*\*Electronics Wiring:\*\* Reference the wiring diagrams in the `scheme/` folder. Build the 2S battery pack and wire it directly to the balanced BMS board. Wire the MINI560 buck converter to output a clean 5V to the Pi 5. Connect the XL4015 buck converters to step down power for the TT motors and steering servo. Ensure the BNO085 IMU and ultrasonic sensors are connected to the Teensy 4.1 via the designated I2C and GPIO pins.





3\. \*\*Software Compilation:\*\*

\* Navigate to the `SRC/` directory.

\* Connect the Teensy 4.1 via USB. Open the Arduino IDE, compile the low-level motor controller C++ code, and upload it.

\* Boot the Raspberry Pi 5 from the USB 3.0 drive. Run the Python setup scripts in the `SRC/pi\\\_vision/` folder to install OpenCV and serial dependencies. Execute the main Python vision script to begin autonomous track operation.











\## 7. About the Team



We are \*\*UWR Error 404\*\*, a passionate three-person robotics team from KMEA Engineering College.



\* \*\*Devanarayanan A (D 5 Tech):\*\* Brings extensive hardware prototyping experience, NASA Space Apps recognition, and manages a tech education community of over 100K subscribers on YouTube (\[https://www.youtube.com/@D5Tech](https://www.youtube.com/@D5Tech)).

\* \*\*Arjun Binoj:\*\* Lead Mechanical Engineer, responsible for chassis development, Ackermann steering geometry, drivetrain optimization, and overall vehicle stability.

\* \*\*Zanin P. Zacharia:\*\* Lead Software Engineer, focusing on computer vision, artificial intelligence logic, embedded microcontrollers, and his personal interest in the ROS 2 framework.



Together, we leverage our past experience as SAUVC finalists—representing India in international underwater robotics—to engineer highly robust, competition-ready terrestrial systems.



