# Autonomous Disaster Rescue Robot Project Proposal


---

## MOTIVATION
### Why This Project?

**The Problem**
After a disaster, first responders often can't safely or quickly assess which routes are passable and which victim need help most urgently. Manual reconnaissance is slow and risky.

**Why It Matters**
An autonomous robot that explores an unknown maze-like disaster zone, avoids blockages, judges road damage, and identifies the most critical victim could meaningfully speed up triage decisions before responders enter a hazard zone.

**Why We Chose It**
It combines multiple coursework - graph/search algorithms, control systems, data structures, and applied ML - into one physical system.

---

## OBJECTIVES
### Core Objectives & Hardware

*   **Autonomous Maze Exploration:** Explore an unknown maze with DFS backtracking around blocked paths; build a persistent EEPROM digital map of nodes, edges, road width scoring and road quality.
*   **Road-Quality Speed Control:** Classify line width with TCRT-5000 to choose the wider line and line color (green/yellow/red) with TCS3200 to adjust driving speed; log segment quality and obstacle-blocked flags in EEPROM over I2C.
*   **On-Device AI Triage:** At the destination, ESP32-CAM runs TensorFlow Lite Micro to classify victim severity and assess regional safety; results logged over Bluetooth.

---

## EQUIPMENT
### Hardware & Software Components

**Key Hardware Component & Purpose:**
*   **ATmega32A:** Main controller - navigation, sensing, motor control, EEPROM/BT
*   **TCRT-5000 IR Array:** Line width and position sensing via ADC
*   **TCS3200 Color Sensor:** Road-quality color → speed tier
*   **HC-SR04 Ultrasonic:** Obstacle distance detection
*   **24C256 EEPROM (I2C):** Persistent digital map storage
*   **HC-05 Bluetooth:** Logging and wireless telemetry
*   **ESP32-CAM:** Camera-based patient/region triage AI

**Development Tools & Purpose:**
*   **avr-gcc, avrdude + USBasp:** Compile and flash ATmega32A firmware
*   **Atmel Studio 7/VS Code:** ATmega32A development environment
*   **Arduino IDE/ESP-IDF:** ESP32-CAM firmware development
*   **TFLite for Microcontrollers:** Train & deploy on-device triage vision model
*   **Makefile, Git:** Reproducible builds, version control (3 members)

---

## SYSTEM DESIGN
### Operational Flow & Pin Allocation

**Operational Flow:**
Calibrate → Sense & Classify → Advance → Recover → Triage & Log


---



## CONTROLLERS
### Role of the Two Controllers
The system uses the ATmega32A as the sole real-time brain for all sensing and actuation, with the ESP32-CAM handling only the camera-based triage task it uniquely enables.

*   **ATmega32A - Main Controller:** Runs DFS maze exploration, reads TCRT-5000 (ADC) for line width measurement, centering, classifies road color via TCS3200, polls HC-SR04 for obstacles, builds EEPROM digital map over I2C, streams telemetry to HC-05, and triggers the ESP32-CAM at destination. Features used: GPIO, ADC, Timers/PWM, external interrupts, I2C, UART.
*   **ESP32-CAM - Triage AI:** Required because the ATmega32A has no camera interface and only 2 KB RAM - far too little for image buffering or inference. At the destination it captures patient/scene images and runs TFLite Micro to classify severity (critical/moderate/stable) and regional hazard level. Communication: single UART trigger from ATmega32A; returns a short coded result. WiFi intentionally unused.
*   **UART Time-Multiplexing:** ATmega32A has only one hardware UART. HC-05 Bluetooth and ESP32-CAM share this line: HC-05 is active throughout the run for live telemetry; the ESP32-CAM link is activated only at the destination phase, then the UART returns to Bluetooth logging. A software UART on a spare pin is an alternative if contention proves problematic.

---

## IMPLEMENTATION
### Development Plan & Work Distribution
A structured 3 stage plan with clear milestones and per-member ownership ensures every module is ready for full-system integration before the final demo.

*   **Stage 1 - Hardware & Core Firmware:** Chassis assembly; line-following + color speed tiers; TCRT-5000 calibration; basic obstacle-stop logic → Project Update 1
*   **Stage 2 - Intelligence Layer:** Obstacle revert-and-reroute; EEPROM map recording; ESP32-CAM capture working; triage model training begins
*   **Stage 3 - Integration & Submission:** Full DFS traversal with map; triage model deployed via UART; Bluetooth logging; full system test & documentation

---

## DIAGRAMS

### Block Diagram
*   **ATmega32A (Main Controller)**
    *   Receives ADC from **TCRT-5000** (position + width)
    *   Receives ADC/GPIO from **TCS3200** (color)
    *   Receives GPIO from **HC-SR04** (obstacle)
    *   Communicates via UART to **ESP32-CAM** (Visual Triage AI - active only at destination)
    *   Communicates via I2C to **24C256 EEPROM** (digital map: width + color score)
    *   Communicates via UART to **HC-05 Bluetooth** (logging/telemetry)
    *   Sends PWM to **L298N Driver**, which controls **N20 Motors (L & R)**

### Flow Chart
1.  **Start**
2.  Calibrate sensors (line, color, ultrasonic)
3.  **MAZE TRAVERSAL LOOP:**
4.  Read line color → classify road quality → set speed
5.  Move forward
6.  *Obstacle detected?*
    *   **No:** Log segment quality to EEPROM → Loop back to step 4
    *   **Yes:** Wait 3 seconds
7.  *Still blocked?*
    *   **No:** Loop back to step 5 (Move forward)
    *   **Yes:** Reverse, mark segment "blocked" in EEPROM
8.  At junction: sample each branch's width + color
9.  Color-gate branches; pick highest score (DFS)
10. *Reached destination?*
    *   **No:** Loop back to step 4 (Maze Traversal Loop)
    *   **Yes:** Trigger ESP32-CAM; capture victim + scene
11. On-device inference: severity + safety score
12. Send triage result to ATmega32A
13. Log full map + result via Bluetooth
14. **End**

---



## VALIDATION
### Testing & Success Criteria
Each module is unit-tested individually before integration testing. End-to-end maze runs are repeated for consistency, and the triage model is validated on held-out images not used in training.

**Essential**
*   Robot completes a full maze traversal without getting permanently stuck
*   Obstacle detected → waits 3 s → reroutes if still blocked
*   Driving speed measurably changes with road-quality color
*   Digital map (segments, quality, blocked flags) correctly stored and read back from EEPROM
*   Bluetooth log of the full run available after completion
*   ESP32-CAM captures an image at destination and returns a triage classification of victims

**Optional**
*   Obstacle Detection Triage with Bypassing
*   Region safety scoring beyond simple pass/fail
*   Faster / more frequent Bluetooth telemetry updates

**Testing Methodology**
*   Unit-test: TCRT-5000, TCS3200, HC-SR04, motor sweep individually
*   Integration-test: sensor → decision → motor loop and obstacle-revert logic
*   Full end-to-end maze runs repeated for consistency
*   Triage model validated on held-out test images

---

## CHALLENGES & SCOPE
### Known Challenges
*   **Single UART Contention:** HC-05 and ESP32-CAM must be time-multiplexed or given a software UART on a spare pin.
*   **Color Calibration Under Variable Lighting:** TCS3200 road-quality classification requires careful per-environment calibration.
*   **DFS Visited-Node Tracking:** EEPROM map must reliably track visited nodes to prevent infinite loops in complex mazes.
*   **Limited Training Data & Power Budget:** Triage model trained on mock scenarios; ESP32-CAM draws significantly more current than the AVR alone.

### Future Scope
*   **WiFi Live Dashboard:** Intentionally dropped for this iteration; ESP32-CAM WiFi can enable a real-time telemetry dashboard in a future version.
*   **BFS Optimal Return Path:** Once the full map is stored in EEPROM, BFS can compute the shortest return route for faster recovery.
*   **Multi-Robot Coordination:** Scale to larger disaster zones with multiple coordinated robots sharing map data wirelessly.

---

## CLOSING
### Thank You

**What We're Building**
A robot that autonomously explores an unknown maze, reroutes around obstacles, adjusts speed to road-damage color coding, builds a persistent EEPROM map, logs the run over Bluetooth, and uses on-device AI to triage patients at the destination.

**Our Approach**
ATmega32A drives all real-time control via DFS navigation, sensor fusion, and EEPROM map management. ESP32-CAM handles camera inference at the destination only - the one task that genuinely exceeds the ATmega32A's capability.

