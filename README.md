# LFR-316 — maze-solving line follower with obstacle detection and victim triage

**CSE 316 project.** An ATmega32A robot that follows a black line on a white
floor, solves a maze by the left-hand rule, stops for obstacles it cannot drive
through, and carries an ESP32-CAM that streams video to a laptop running a
YOLOv8 victim-triage pipeline.


## Line following and maze solving
[(video)](https://youtube.com/shorts/GWnaSpHThm4)

[(video)](https://youtube.com/shorts/_biYqPTteBc)
## Triage pipeline
[(video)](https://youtu.be/4Wv2oOq12qc)


This file is the whole project in one place: what the hardware actually is (as
opposed to what the proposal said), how each part works, how to build and run
it, and — just as important — **what was tried and did not work**, so none of it
gets re-attempted.

> **Read §12 before proposing a fix.** Several parts in the proposal were never
> fitted, **three MCU pins are physically dead**, the gyro does not answer, and
> a long list of plausible-sounding fixes have already been tried and failed.

---

## 1. What it does

| Capability | Where it lives | Status |
|---|---|---|
| Line following (PID on a weighted centroid) | `src/sensors.c`, `src/main.c` | working |
| Maze solving, left-hand rule, dead-end collapsing | `src/maze.c`, `src/main.c` | working |
| Junction detection from side-looking IR | `src/side.c` | working |
| **Obstacle detection and avoidance (HC-SR04)** | `src/ultra.c` | working, see §6 |
| Finish-pad detection | `src/main.c` (`confirm_finish`) | working |
| Wireless link and telemetry (ESP32-CAM as the radio) | `triage/esp32cam_ap/` | working |
| **Victim triage, 5 severity levels (YOLOv8)** | `triage/triage_inference_server.py` | working, see §7 |
| Live dashboard (video + victims + robot control) | `triage/triage_dashboard.html` | working |
| Heading-based manoeuvres (MPU-6050) | `src/imu.c` | **non-functional**, see §2.3 |

The firmware in `src/` is the version confirmed to run the maze on the real
robot, plus the obstacle detection built on top of it. Provenance is in §13.

---

## 1a. Repository layout

```
src/        the maze firmware - this is what `make` builds and `make flash` loads
testing/    23 standalone bring-up and diagnostic programs, one per file.
            Each is a complete firmware; none links against src/.
            Build one with:  make test_flash TEST=pin_test
triage/     the ESP32-CAM sketch, the laptop YOLOv8 pipeline and the dashboard
makefile    builds src/ by default; TEST=<name> selects one testing/ program
TESTING.md  what each testing/ program answers, and how to read its output
ULTRASOUND.md   the obstacle-detection detail behind §6
Wiring Plan.md  the wiring, in full
```

---

## 2. The hardware, as actually built

### 2.1 Pin map

From `src/config.h`. DIP pin numbers are for the 40-pin ATmega32A.

| Function | Port pin | DIP pin | Notes |
|---|---|---|---|
| Sensor array A0…A7 | PA0–PA7 | 40–33 | **A0 is masked off** — §4.1 |
| L298N IN1 (left dir) | PB0 | 1 | |
| L298N IN2 (left dir) | PB1 | 2 | |
| L298N IN3 (right dir) | PB2 | 3 | |
| L298N ENA (left PWM) | PB3 | 4 | OC0, `OCR0` |
| Side IR, **left** | PB4 | 5 | input, active **high** over tape |
| L298N IN4 (right dir) | PD4 | 18 | |
| L298N ENB (right PWM) | PD5 | 19 | OC1A, `OCR1A` |
| Side IR, **right** | PD2 | 16 | input, active **high** over tape |
| **HC-SR04 TRIG** | **PC3** | **25** | output — §6 |
| **HC-SR04 ECHO** | **PD3** | **17** | input, 5 V, no divider needed |
| UART RXD | PD0 | 14 | from ESP32-CAM GPIO14, direct |
| UART TXD | PD1 | 15 | to ESP32-CAM GPIO15, **via divider** |
| MPU-6050 SCL | PC0 | 22 | software I²C |
| MPU-6050 SDA | PD6 | 20 | software I²C |
| Array-mirror jumper | PC6 | 28 | to GND at reset = swap array left/right |
| Status LED | PC7 | 29 | **not fitted** |

### 2.2 Three dead pins — check before you wire

**`PC1` (23), `PD7` (21) and `PC2` (24) do not reach their breadboard
columns.** Most likely pins folded under the package on insertion. Three duds
out of forty is a high enough rate that **`make test_flash TEST=pin_test` is worth
running before soldering to any new pin, not after**:

- `PC1` being dead is why the gyro is on a *software* I²C bus — the hardware TWI
  is fixed to PC0/PC1 and cannot be moved.
- `PC2` was found dead only after the HC-SR04's TRIG had been wired to it, which
  is why TRIG is on **PC3** instead.

`PC4` (26), `PC5` (27) and `PC7` (29) are the remaining free pins — PC7 because
the status LED was never fitted. **`PC2`–`PC5` only exist as GPIO because `hfuse
0xD9` disabled JTAG**; re-enable JTAG and TRIG stops working.

### 2.3 What is not fitted, and what is broken

- **No crystal.** Running on the internal RC oscillator — §3.
- **No status LED.** `SIGNAL_WITH_LED 0`, `SIGNAL_WITH_MOTORS 1`: the robot
  signals by **twitching the motors**. Put it on a box to read a signal.
- **No TCS3200 colour sensor. No external 24C256 EEPROM** — the map lives in
  RAM, and a reset loses it.
- **The MPU-6050 does not work.** It is a clone (`WHO_AM_I` reads `0x70`, not
  `0x68`) and does not answer reliably on the software bus. **`imu_ok()` returns
  0**, so every gyro-based manoeuvre silently falls back to a timed one and the
  gyro-based stall detector never runs at all.
- **The HC-05 is retired**, replaced by the ESP32-CAM as the radio — §7.

### 2.4 Power — read this if the robot keeps rebooting

- Two batteries, **about 8 V**, feeding the L298N motor rail.
- The L298N is an old bipolar part and drops roughly **2 V**, so the motors see
  about **6 V**. Duty values that work on a fresh pack are marginal on a sagging
  one.
- **Decoupling as fitted:** 100 nF across each motor; 470 µF + 100 nF on the
  8 V rail; 220 µF + 100 nF on the 5 V rail.
- **VCC and GND go to the 5 V rail directly.** Powering the chip only through
  AVCC/AGND left VCC sagging, the RC oscillator drifting with it, and the serial
  output coming out as blocks of garbage.
- **`lfuse 0x24` arms brown-out detection at 4.0 V.** A motor inrush that sags
  VCC past that **resets the chip**, and a reset loop looks exactly like a
  serial log that prints the startup banner over and over. Causes, in the order
  they bit us: boot-time motor twitching (`SIGNAL_WITH_MOTORS 0` removes it
  without changing any boot timing), a base speed far above the tested 115, and
  the logic sharing the motor pack. **The real fix was a separate supply for the
  logic**; everything else was mitigation.
- The L298N has been **replaced once**.

### 2.5 Geometry

- Sensor array sits **75 mm** ahead of the wheel contact points.
- Side IR modules sit **50 mm** ahead of the same line, 30 mm either side of
  centre on an 80 mm body.
- Used throughout the firmware: **the forward array sees a junction about 25 mm
  before the side sensors do.**

---

## 3. Clock and fuses

| Fuse | Value | Meaning |
|---|---|---|
| lfuse | **`0x24`** | internal RC at **8 MHz**, brown-out detection at 4.0 V |
| hfuse | **`0xD9`** | JTAG disabled (frees PC2–PC5), SPIEN untouched |

`F_CPU = 8000000UL` in the makefile, and **only** there. Every baud rate, ADC
prescaler, PWM prescaler and the HC-SR04's tick arithmetic derive from it.

**A mismatch between `F_CPU` and the fuses is the most common cause of garbage
serial in this project** — a 1 MHz build on an 8 MHz chip transmits at eight
times the baud rate, which no terminal setting rescues. `make readfuses` first.

```sh
make readfuses     # read lfuse and hfuse
make fuses_8mhz    # lfuse 0x24  - internal RC at 8 MHz  (safe)
make fuses_nojtag  # hfuse 0xD9  - free PC2-PC5          (safe, reversible)
make fuses_bod     # lfuse 0x21  - back to 1 MHz
make fuses_xtal    # DANGEROUS - see the warning in the makefile
```

> **A second ATmega32A was bricked** by setting the external-oscillator fuse with
> no crystal fitted. A clockless AVR cannot be programmed, so it cannot be
> undone over ISP. `clockgen.c` was the rescue attempt; it did not work.

---

## 4. Firmware

Timer0 and Timer1 drive the two motor PWM channels, so the millisecond time base
is **Timer2** — and Timer2's counter is also what times the HC-SR04 echo (§6).

| File | Contents |
|---|---|
| `src/config.h` | Pin map, every tuning constant, clock-derived prescalers. **Heavily commented; treat it as the documentation.** |
| `src/sensors.c` | 8-channel ADC sweep, fixed-threshold decode, weighted centroid |
| `src/side.c` | The two side IR modules, with debounce |
| `src/ultra.c` | HC-SR04: trigger, echo timing, mm conversion, confirmation |
| `src/motors.c` | L298N direction + PWM, start-up kick, reverse boost, active brake |
| `src/imu.c` | MPU-6050 heading over software I²C. Optional, currently non-functional |
| `src/maze.c` | Path recording and dead-end collapsing |
| `src/uart.c` | Serial, with all strings in flash |
| `src/util.c` | Millisecond clock (Timer2), variable-length delays |
| `src/main.c` | PID, manoeuvres, junction decisions, obstacles, explore/replay, keys |

### 4.1 Sensing the line

- **No calibration, by design.** A raw ADC reading past `LINE_THRESHOLD` (100)
  is the line. Nothing to sweep, nothing to press, nothing that can fail to
  converge. This replaced an earlier calibration routine on purpose.
- `BLACK_READS_HIGH 1` — on this array board, black reads *high*.
- **`DISABLED_CHANNELS` masks A0**, which reads high permanently, so **7
  channels are live, not 8**. Everything that counts channels uses
  `sensors_enabled_count()`, so the mask never has to be compensated for by
  hand.
- `position` is a **weighted centroid** in tenths of a millimetre from the
  chassis centre, weighted by how far each channel reads past the threshold.
- `all_dark` (every live channel dark) is **a lost floor, not a line** — lifted,
  tilted, or off the edge of the board. Without that test the centroid sits near
  centre and the robot drives on confidently while blind. The finish pad is the
  one legitimate all-dark case and is confirmed by creeping.

### 4.2 Junctions come from the side sensors

`SIDE_SENSORS_FITTED 1`, so the junction decision is made by the two
side-looking modules, **not** by the width of black under the forward array.

This is the single most important design decision in the firmware. The earlier
version asked whether several forward channels were dark at once and inferred a
branch. It could not tell a branch from a thick line, from crossing a junction
at an angle, or from meeting the line diagonally after a recovery — and **every**
junction bug traced back to that. A sensor aimed at where a branch would be
answers the question instead of estimating it.

`SIDE_CONFIRM_MS` is 12 ms. The robot crosses a 20 mm branch in roughly 60 ms at
base speed, so the debounce has to stay well under that.

### 4.3 Driving the motors

`motors_set(left, right)` takes signed duty, −255…255.

- **No minimum-PWM floor on the outputs.** Steering is differential, so the
  inner wheel *has to* be able to fall below its deadband and stop. `MIN_PWM`
  (72) sets `BASE_SPEED`/`CREEP_SPEED`/`TURN_SPEED` instead; clamping every
  output up to it would leave almost no steering resolution.
- **Start-up kick** (`KICK_PWM 255` for `KICK_MS 35`): a wheel starting from
  rest, or reversing, gets full duty briefly. Every junction stops the robot, so
  every junction is a restart.
- **`REV_BOOST` (30)** is added to any wheel driven *backwards* — a wheel needs
  more duty backwards than forwards.
- **`motors_brake(ms)`** is an active short-brake through the low-side switches.
  `motors_stop()` only *coasts*, which is not the same thing and caused several
  overshoot bugs.
- **`halt()` = brake 60 ms + sit still 250 ms, and every manoeuvre starts with
  it.** This mirrors the reference firmware's `SpeedLogic(0,0); delay(500);`
  before every decision, and is most of why that robot works and ours did not:
  ours coasted into each manoeuvre, so a dead-end 180 began while still rolling.

### 4.4 The control loop

PID on the centroid error, `LOOP_DELAY_MS 3` plus the ADC sweep ⇒ ~200–250 Hz.

- Integer gains with explicit denominators: `KP 150/1000`, `KD 600/1000`, a small
  `KI 1/400` with `INTEGRAL_MAX 3000`. `corr` is `int32_t` because AVR's 16-bit
  `int` overflows `kp * error` inside the normal range.
- `MAX_CORRECTION 70`: at base 115 the inner wheel drops to 45, the outer to 185.
- Past `SHARP_ERROR` (400, i.e. 40 mm off centre) the loop stops being a PID and
  **pivots on the spot** until the line comes back.
- `trim` is a constant bias on top of the correction. **Negative sends more to
  the left wheel** here — the opposite sense to `follow.c`, which is a known trap.

---

## 5. What the robot does, start to finish

### 5.1 Boot

1. `clock_init`, `uart_init`, `motors_init`, `sensors_init`, `side_init`,
   `ultra_init`.
2. Prints the banner and `F_CPU=`. **If that is not 8000000, stop and fix the
   makefile** — everything after it will be wrong.
3. Reports array orientation and how many channels are usable. Fewer than 3 and
   it refuses to drive.
4. Reports whether the HC-SR04 answers, and at what range.
5. `imu_init()` — on this robot it does not answer and says so.
6. `wait_for_line()`.

### 5.2 Autostart: the line is the start button

- Hands off for `START_HANDS_OFF_MS` (1500) — nothing moves.
- Already over black? Go immediately.
- Otherwise creep forward up to `START_HUNT_MS` (2000) and go the instant the
  array finds black — the creep simply becomes the follow.
- Found nothing? Brake and wait to be placed on a line. **It never drives off
  blind.** `START_HUNT_MS 0` disables the creep entirely.

### 5.3 Explore

`run(0)` drives the left-hand rule. Per loop iteration:

1. `poll_keys()`, bail into a stopped blink loop if stopped.
2. `sensors_read`, `side_poll`.
3. **All channels dark with no branch** → stop, print `ALL SENSORS DARK`, wait
   for the floor to come back.
4. **Wide black under the array** (`count >= APPROACH_COUNT`, 6) → drop to creep
   speed, so the side sensors arrive at the junction slowly.
5. **A side sensor saw a branch** → `handle_junction()`:
   - `approach_junction()` brakes and creeps `SIDE_CREEP_MS` (160) to put the
     *axis* on the junction, watching **both** side sensors the whole way — the
     two arms of a T do not reach their sensors in the same millisecond.
   - All dark and both sides saw a branch → `confirm_finish()`: creep across
     twice and require still-all-dark both times. A crossing bar is 20 mm; a
     finish pad is wider than the array. **Only travel separates the two.**
   - Otherwise **left-hand rule**: left if there is a left branch, else straight
     if there is line ahead, else right, else `turn_around()`.
   - The turn is `pivot_turn(dir)`: escape the current line for
     `TURN_ESCAPE_MS` (180), then look for the new one for `TURN_LEG_MS` (700),
     falling back to a **bounded** widening sweep rather than spinning forever.
6. **Obstacle within `stop_mm`** → §6.
7. **Line lost** longer than `LOST_HOLD_MS` (150) → creep, then `back_up()`.
8. Otherwise `follow_step()`.

`back_up()` reverses at `backup_speed` for up to `BACKUP_MAX_MS`, holding
heading with the gyro if there is one, and stops the moment **either**:

- a side sensor passes over a branch → returns `'L'`/`'R'`, and the caller
  **takes that turn** and logs `RECOVERED -> L`. An overshot corner, not a dead
  end.
- the array is back on the line → `'S'`, which falls through to `DEAD END`:
  `turn_around()` and `maze_record('B')`.

It stops on the *side* sensor rather than the array because, reversing, the side
sensors reach the branch first with the axis about 50 mm past the junction —
close enough for a pivot to reach. Waiting for the array would put the axis
75 mm past, where it cannot.

### 5.4 Replay

On `FINISH REACHED` it waits 5 s (or for `r`), then `run(1)` replays the
collapsed path, taking the recorded move at each junction instead of deciding.

### 5.5 The maze algorithm

Left-hand rule while exploring. Each junction appends one character: `L`, `S`,
`R`, or `B` for a dead-end 180.

**Dead-end collapsing** happens the moment a detour completes. When the
second-to-last move is `B`, the three moves around it are replaced by the single
turn with the same total rotation:

```
turn_angle: L = 270°, S = 0°, R = 90°, B = 180°
sum the three, mod 360, map back:  0→S, 90→R, 180→B, 270→L
```

So `LBR` → `B`, `LBS` → `R`, the standard reduction.

`PATH_MAX` is 128. A path that fills up is telling you junctions are being
*invented*, not that the maze is large — 64 `L`s in a row is a robot turning in
circles. It prints `PATH OVERFLOW` rather than corrupting memory.

---

## 6. Obstacle detection (HC-SR04)

The line says where the floor goes; it says nothing about whether the corridor
is walled off. Until this was added, the only forward-looking sensor was the
array — 75 mm ahead of the axis and aimed at the floor — so a blocked corridor
was discovered by the line running out, or not at all if the tape carried on
under the obstruction.

### 6.1 Wiring

```
HC-SR04 VCC  ───────────────► +5 V rail   (100 nF at the module's own pins)
HC-SR04 GND  ───────────────► GND
HC-SR04 TRIG ───────────────► ATmega PC3, DIP pin 25
HC-SR04 ECHO ───────────────► ATmega PD3, DIP pin 17
```

Both are 5 V parts, so `ECHO` needs no divider. **`PD3` was chosen because it is
not a JTAG pin**, so the timing-critical input does not depend on a fuse; TRIG
can afford PC3's dependency on JTAG staying off. See §2.2 for why not PC2.

**Mounting:** level, at the front, aimed straight ahead and clear of the wheels.
The cone is ~15° either side, so a module tilted *down* reads the floor as an
obstacle — tilt it very slightly up if anything.

### 6.2 Behaviour

Polled every `ULTRA_POLL_EVERY` (20) control cycles — about 90 ms, which also
respects the ~60 ms the module needs between bursts.

1. A ping at or inside `stop_mm` (60 mm) → **brake immediately**.
2. `ultra_blocked()` re-pings twice, 70 ms apart; all must agree. One stray echo
   is not an obstacle, and stopping a run for one is worse than missing it.
3. Confirmed → `halt()`, print `OBSTACLE at <n> mm - waiting 3000 ms`, and sit
   still for `obstacle_wait_ms`. **Keys keep working throughout**, polled every
   millisecond, and `s` stops the robot without being followed by a 180.
4. Re-check. Clear → `clear now - carrying on`.
5. Still blocked → `still there - DEAD END`, then `turn_around()` and
   `maze_record('B')`.

**The dead-end path is reused deliberately, not approximated.** A corridor that
stays blocked *is* a dead end, so it gets the dead end's own manoeuvre and its
own character, and `maze.c` collapses the detour like any other. In replay the
turn still happens but nothing is recorded.

**It degrades safely.** A module absent, unplugged or miswired never pulls
`ECHO` down, so the ping sees the pin already high and returns 0 — and 0 is not
"close". The robot behaves exactly as it did before the sensor was fitted, and
`ULTRA_FITTED 0` compiles the whole feature out. **A ranger that keeps stopping
the robot for nothing is dropped** after 4 unconfirmed stops in a row, rather
than braking every 90 ms for the rest of the run.

### 6.3 How the echo is timed, and the two traps in it

Timer0 and Timer1 are the motor PWM and Timer2 is the millisecond clock, so
there is no free timer — and the echo is 350 µs wide at 60 mm, far too short for
`millis()`. So it is timed off **Timer2's counter**, which `clock_init()` already
runs at a rate giving one tick per **8 µs**. Reading it costs one instruction.

`TCNT2` wraps every millisecond, which is shorter than the longest echo, so the
wrap is **counted rather than ignored**: each pass adds the difference since the
previous sample, and a sample lower than the one before it wrapped.

| | |
|---|---|
| resolution | 1.4 mm per tick |
| 60 mm threshold | 43 ticks, 344 µs of echo |
| range cap | 600 mm → 435 ticks, 3.5 ms |
| no-module timeout | 187 ticks, 1.5 ms |
| noise floor | readings under `ULTRA_MIN_MM` (20) are discarded |

**Trap 1 — `ECHO` must be idle low before triggering.** It is not when no module
is fitted (the pull-up holds it high) or when a previous burst found nothing (the
module holds a ~38 ms pulse). Measuring from there times whatever is *left* of
that pulse — a short echo, which reads as a *close* obstacle — and brakes the
robot for something that was never there.

**Trap 2 — the tick constant must not overflow.** Written the obvious way,
`(prescale * 1000000000UL) / F_CPU`, the intermediate `64 × 10⁹` overflows AVR's
32-bit `unsigned long` and the constant silently becomes **483 instead of
8000**: every range reads **16.56× too small**, a wall 400 mm away reports as
24 mm, and the robot concludes it is permanently walled in. The build is clean
and nothing warns. It is written `(prescale * 1000000UL) / (F_CPU / 1000UL)`
instead, and **two `typedef` assertions in `src/ultra.c` check the result** — one
on the tick range, one on a 200 mm round trip. Both fail the build if the
arithmetic is ever broken again.

`ULTRASOUND.md` has the full detail.

---

## 7. The wireless link and the triage pipeline

### 7.1 ESP32-CAM instead of an HC-05

The ATmega has one hardware UART and no idea what is on the far end. The
ESP32-CAM sits there instead of a Bluetooth module, and **no AVR firmware change
was needed** — it is still 9600 8N1 on PD0/PD1.

```
ESP32-CAM GPIO14 ─────────────────────► ATmega pin 14 (PD0/RXD)   direct
ATmega pin 15 (PD1/TXD) ──[ 1k ]──┬───► ESP32-CAM GPIO15 (RX)
                                  │
                               [ 2k ]     5 V × 2/3 = 3.33 V
                                  │
                                 GND
ESP32-CAM GPIO13 ─────────────────────► SERVO signal
ESP32-CAM GND ───────────────────────── ATmega GND
```

Three rules, each of which has already caused a fault:

1. **The divider is not optional.** The ESP32 is not 5 V tolerant. 3.3 V into
   the AVR needs nothing (it wants 0.6 × 5 V = 3.0 V for a high); 5 V into the
   ESP32 damages the pin.
2. **GPIO13 is the servo**, not the robot link. One wire cannot be a 50 Hz servo
   output and a 9600 baud input at once.
3. **Common ground is not optional.**

GPIO13/14/15 are the SD-card pins, free because the slot is unused. Avoid GPIO12
(strapping), GPIO0/2 (flash mode) and GPIO1/3 (the programming UART — put the
robot there and you cannot flash without unplugging wires). **The ESP32-CAM needs
its own 5 V feed** with 470 µF across it: it pulls 300 mA in bursts and a
brownout kills the camera init.

### 7.2 The sketch

Flash `triage/esp32cam_ap/esp32cam_ap.ino` **into the CameraWebServer example
folder** — it calls the example's own `startCameraServer()` and adds a second
server beside it. Board "AI Thinker ESP32-CAM", partition "Huge APP", PSRAM
enabled, ESP32Servo from the Library Manager. GPIO0 to GND to flash, then
release and reset.

Do **not** use `esp32cam_scan.ino` for this — it is self-contained and fights
the example's servers over ports 80 and 81.
`triage/esp32cam_known_good/` is a minimal sketch kept for bisecting.

| Port | What answers |
|---|---|
| 80 | the camera example's own server |
| 81 | `/stream` — the MJPEG feed |
| 82 | the control server below |

| Endpoint (port 82) | Effect |
|---|---|
| `/uart?text=B120` | send a line to the AVR, newline appended |
| `/uart?read=1` | drain what the AVR has said since the last read |
| `/scan?cmd=hold`/`resume` | stop / start the sweep — **what the laptop drives** |
| `/camera?on=0`/`1` | really deinit / re-init the sensor |
| `/triage?level=0..5` | record the level; see the landmine below |
| `/status` | JSON: angle, holding, survey state, camera, clients, rssi |

Incoming AVR bytes go into a 2 KB ring buffer *and* to the USB console, because
an HTTP request only exists while it is being served and the robot talks
continuously. UART1 carries the AVR so **UART0 stays free** — you can watch the
link live at 115200 while it runs, which is the fastest way to tell a wiring
fault from a WiFi one. `USE_AP_MODE 1` makes its own network (always
192.168.4.1); `0` joins yours. 2.4 GHz only.

> **One landmine, disarmed.** The sketch must **not** forward a triage level to
> the AVR as `V<n>`: `V` is the firmware's stall-quiet setting, so a level 3
> would quietly retune the robot. A letter the parser does *not* know is worse,
> not better — the letter is discarded and the digits are then read as single
> keypresses, where `3`/`4` change the creep speed. `/triage` records the level
> and reports it in `/status`, which is what the dashboard reads, and sends
> nothing down the wire. Turn forwarding on only together with a firmware
> handler, using a letter `is_cmd_letter()` accepts. `O`, `W`, `J`, `K` and the
> rest in §9.2 are taken; `Y` is free.

### 7.3 Division of labour

- **ESP32-CAM**: streams MJPEG, drives the pan servo, relays the UART. Runs
  **no** model.
- **Laptop** (`triage/triage_inference_server.py`): reads that stream, runs
  YOLOv8, tracks each victim across frames, re-serves annotated frames and a
  `/status` JSON on `--serve-port`.
- **`triage/triage_dashboard.html`**: the annotated feed, the victims and their
  severity, and controls for both the robot and the board.

**Severity levels 1–4 are postures, readable from a single frame. Level 5 is "no
movement over an extended observation window" — a property of time.** So the
detector never predicts level 5; it predicts level 4 ("lying still") and the
laptop promotes that to 5 once the bounding box has held still long enough.

This is why the laptop **holds the servo** the moment it confirms a victim and
releases it when the scene is clear. A continuously panning camera slides every
bounding box across the frame, which freezes the stillness timers and means **no
level 5 is ever confirmed**. The camera must be mechanically still to judge one.
It is not a nicety.

The servo is a **continuous-rotation** type: `write()` commands a *speed*, the
sweep is bounded by *time*, and the reported angle is dead reckoning that
drifts. If the camera creeps while "held", nudge the neutral pulse — a creeping
camera never confirms a level 5. It needs **its own 5 V supply** and a
470–1000 µF cap; an SG90 stalled draws ~700 mA. Do not disable the ESP32's
brownout detector to paper over that — you get silent camera corruption instead
of an honest reboot.

**The camera driver owns LEDC timer 0** for its XCLK, and ESP32Servo also uses
LEDC. Handing the servo timer 0 reprograms it out from under the camera, which
looks like a camera that initialises fine and then returns corrupt frames the
moment the servo first moves. The sketch allocates timers 1–3 to the servo.

### 7.4 Running it

```sh
cd triage
pip install -r requirements.txt

# train, or use a checkpoint
python train_yolo.py

# the pipeline: read the board's stream, serve annotated frames + /status
python triage_inference_server.py \
    --source http://192.168.4.1:81/stream \
    --model runs/triage/yolov8n_severity/weights/best.pt \
    --serve-port 8000

# then open triage_dashboard.html from disk
```

`--posture-from-boxes` gives full 5-level triage with no trained model, which is
the fastest way to see the pipeline work. Other tools:

| Script | What it is for |
|---|---|
| `camera_probe.py` | measure frame truncation against camera settings, no reflash |
| `test_esp32_link.py` | bench-test the servo and the ATmega UART with no robot |
| `robot_bridge.py` | link the robot and the camera through the laptop |
| `test_triage_logic.py` | the level-4 → level-5 promotion logic, offline |
| `auto_annotate.py` | bootstrap a dataset |
| `esp32_console.html` | a bare serial console for the board |

`triage/SETUP.md` and `triage/QUICKSTART_3DAY.md` have the full install path,
including how to undo a CUDA torch install.

---

## 8. Build and flash

```sh
make              # builds maze.hex from src/
make size         # flash and RAM usage
make ping         # read the device signature, writes nothing
make flash        # program the chip
make readfuses    # lfuse and hfuse
make clean
make test_flash TEST=pin_test     # build one testing/ program and flash it
```

Programmer is a **USBasp**. `BITCLOCK = 32` (≈31 kHz SCK) is far slower than an
8 MHz target needs; drop it for faster flashing, but put it back before setting a
fuse that returns the chip to 1 MHz, or the next `make fuses` cannot reach it.
Many USBasp clones cannot set SCK in software — if avrdude says "cannot set sck
period", fit the slow-SCK jumper (JP3) rather than changing the value.

The makefile lists itself and the headers as prerequisites on purpose: without
that, editing `F_CPU` and running `make flash` silently reflashes the previous
build.

Current size: **14288 bytes of flash (44 %), 298 bytes of RAM (15 %)** —
measured with `make size`, not estimated. Builds clean under `-Wall -Wextra`.

---

## 9. The serial protocol

9600 8N1. All strings live in flash: `uart_puts()` wraps the literal in `PSTR`,
`uart_puts_ram()` is for buffers. This matters — the diagnostic text once reached
1.5 KB of `.data` on a 2 KB chip, the stack ran into `.bss`, and nothing worked.

`uart_init()` enables the **pull-up on RXD** and discards bytes with a framing or
overrun error. An unplugged RX line floats, picks up motor noise, and the key
parser would obey it — a robot with no radio could stop itself mid-run.

> **There is no receive interrupt.** `uart_getc_nonblock()` reads `UDR` directly
> and the ATmega32's receive FIFO is **two bytes**, so at 9600 baud a byte lands
> every 1.04 ms. Any blocking delay is a window where arriving bytes are
> discarded. If a command gets no reply, check what the robot was doing when you
> sent it before suspecting the link.

### 9.1 Single keys

| Key | Effect |
|---|---|
| `+` `-` | base speed ±5 |
| `,` `.` | trim: `,` more to the **left** wheel, `.` more to the right |
| `9` `0` | KP −10 / +10 |
| `7` `8` | KD −50 / +50 |
| `5` `6` | turn speed ∓5 |
| `3` `4` | creep speed ∓5 |
| `1` `2` | u-turn ms ∓50 |
| `z` | zero the trim |
| `m` | mirror the array left/right |
| `g` / `h` | live gyro heading / zero it |
| `i` | side sensor readout, for aiming them |
| **`u`** | **one HC-SR04 ping, printed in mm** |
| `s` | stop / go |
| `?` | print settings and status |
| `r` | run the optimised path, after the finish |

**Digits are controls.** An unrecognised letter followed by digits therefore does
damage: `v200` ignores the `v`, then `2` raises the u-turn time and `00` raises
KP twice.

### 9.2 Settings: a letter and a number

`B`ase, `T`rim, K`P`, K`D`, tu`R`n, `C`reep, `U`turn ms, stall-quiet `V`,
bac`K`up speed, re`J`erse boost, **`O`bstacle mm**, **`W`ait ms**. Examples:
`B120`, `O80`, `T-6`. They chain: `B95P200` works as well as `B95;P200;`.

### 9.3 Telemetry

The `#S` status line is printed in reply to `?` and after every setting change.
**Ten fields, and the dashboard's parser depends on that:**

```
#S base trim kp kd running a0_on_left turn creep uturn imu
```

Other lines: `EXPLORE`/`REPLAY`, `JUNCTION -> L`, `PATH[3] = BLR`,
`BACKING UP` then one of `branch LEFT on the way back` / `back on the line, no
branch` / `found nothing`, then `RECOVERED -> L` or `DEAD END`. Also
`ALL SENSORS DARK`, `pivot failed`, `search gave up`, `PATH OVERFLOW`,
`FINISH REACHED`, and from the ranger `OBSTACLE at <n> mm`,
`clear now - carrying on`, `still there - DEAD END`, `RANGER: ...`.

---

## 10. Tuning values as shipped

Everything in the "live" column is settable over the radio without reflashing.

| Constant | Value | Live | What it does |
|---|---|---|---|
| `BASE_SPEED_INIT` | 115 | `B`, `+`/`-` | forward duty. **The value the maze was actually run at** |
| `MAX_CORRECTION` | 70 | — | steering authority; inner wheel to 45, outer to 185 |
| `TURN_SPEED_INIT` | 140 | `R`, `5`/`6` | pivot duty at a junction |
| `CREEP_SPEED` | 105 | `C`, `3`/`4` | nudging across a junction |
| `BACKUP_SPEED` | 120 | `K` | reversing after line loss (`REV_BOOST` on top) |
| `REV_BOOST` | 30 | `J` | extra duty for a wheel driven backwards |
| `MIN_PWM` | 72 | — | reference: what a loaded wheel needs to keep turning |
| `KICK_PWM` / `_MS` | 255 / 35 | — | breakaway pulse on start or reversal |
| `BRAKE_MS` / `SETTLE_MS` | 60 / 250 | — | `halt()`: active brake, then stand still |
| `APPROACH_COUNT` / `_MS` | 6 / 350 | — | wide black → slow down before the junction |
| `KP_INIT` / `KD_INIT` | 150 / 600 | `P`/`D` | over denominators of 1000 |
| `TRIM_INIT`/`_MAX`/`_STEP` | 0 / 40 / 2 | `T`, `,`/`.`, `z` | negative = more to the left wheel |
| `SHARP_ERROR` | 400 | — | 40 mm off centre → pivot instead of PID |
| `UTURN_MS_INIT` | 700 | `U`, `1`/`2` | blind half-turn, used when no gyro |
| `TURN_ESCAPE_MS` | 180 | — | clear the old line before looking for the new one |
| `TURN_LEG_MS` / `_MAX_LEGS` | 700 / 4 | — | bounded sweep, never an endless spin |
| `LOST_HOLD_MS` | 150 | — | line gone this long ⇒ actually lost |
| `SIDE_CREEP_MS` | 160 | — | creep to put the axis on the junction |
| `SIDE_CONFIRM_MS` | 12 | — | branch debounce; a 20 mm branch passes in ~60 ms |
| `BACKUP_MAX_MS` | 3000 | — | give up reversing after this |
| `LINE_THRESHOLD` | 100 | — | raw ADC past this is black |
| `PATH_MAX` | 128 | — | junctions recorded before `PATH OVERFLOW` |
| **`ULTRA_STOP_MM`** | **60** | **`O`** | **range at which the corridor counts blocked** |
| **`ULTRA_WAIT_MS`** | **3000** | **`W`** | **how long a blocked corridor gets to clear** |
| `ULTRA_POLL_EVERY` | 20 | — | cycles between pings (~90 ms) |
| `ULTRA_MIN_MM` | 20 | — | below this a reading is noise, not an obstacle |
| `SIGNAL_WITH_MOTORS` | 1 | — | twitch to talk. **Set 0 if boot resets** — §2.4 |

---

## 11. Diagnostics

One standalone program per file in **`testing/`**, each a complete firmware on
its own — they do not link against `src/`. Run them in roughly this order; each
assumes the one before it passed. `TESTING.md` documents every one in detail.

```sh
make test_flash TEST=pin_test     # build testing/pin_test.c and flash it
make test TEST=sensor_test        # build only
```

> **Not `make TARGET=pin_test flash`.** That is worse than an error because it
> looks like it works: `TARGET` only renames the output, so it links `src/*.o`
> and flashes **the maze firmware** under the name `pin_test`. Use `TEST=`,
> which compiles the single file. (`make legacy LEGACY=<name>` is kept as an
> alias for older notes.)

| Program | What it answers |
|---|---|
| `mcu_test` | is the ATmega32A itself healthy |
| `pin_test` | **does a given pin reach its breadboard column** — found all three dead pins |
| `sensor_test` | raw value of every array channel — how A0 was found stuck high |
| `deadband_test` | **the lowest duty that turns each wheel, each direction** |
| `driver_test` | is the L298N healthy or damaged — no PWM, so a meter reads DC |
| `motor_test`, `full_speed`, `straight_test` | motors and the straight-line trim |
| `rc_test` | drive from the keyboard |
| `turn_test` | an in-place turn that comes out as an arc — one direction at a time |
| `hc05_test` | get a radio talking when its baud rate is unknown |
| `osccal_test` | garbage serial that is *not* a baud or wiring fault |
| `imu_test` | is anything on the I²C bus answering |
| `follow` | the simple follower, no maze |
| `clockgen` | rescue a chip whose CKSEL points at a dead oscillator (did not work) |

Four more files in `testing/` are history rather than tools, kept because they
still compile and occasionally answer a question. They are **not** part of the
sequence above:

| File | What it is | Caveat |
|---|---|---|
| `line_follow.c` | the original 8-channel follower, before `src/` existed | written for 1 MHz |
| `main.c` | an LCD test for an HW-61 (PCF8574) I²C adapter | **no LCD is fitted** on this robot |
| `no_pwm.c` | drives a motor with no PWM at all, to prove the bridge switches | **hard-codes `F_CPU`** |
| `pwm_hc04_left_motor_power.c` | an early PWM and left-motor power experiment | **hard-codes `F_CPU`** |

> The last two `#define F_CPU` in the file, which is exactly what §14 says never
> to do — they predate that rule. Build them with the makefile's own `F_CPU` in
> mind: the value in the file wins, so at 8 MHz their delays and baud rate are
> eight times out.

---

## 12. What has already been tried

Read this before proposing a fix. Each of these cost real bench time.

| Tried | Outcome |
|---|---|
| Calibrating the array by sweeping it over the line | Removed. Fragile and could fail to converge. A fixed threshold of 100 with A0 masked works. |
| Inferring junctions from the width of black under the forward array | **Root cause of every junction bug.** Replaced by side-looking IR. |
| `motors_stop()` before a manoeuvre | Only coasts. Made the dead-end 180 turn *and* drive forward. Replaced by `halt()`. |
| A blind fixed-time reverse (`reverse_a_bit`, 200 ms) | Looked at no sensor, always followed by `DEAD END`. Replaced by `back_up()`. |
| Raising speeds for a faster run | Overshoot past turns. `base=230` also browns the chip out on start — §2.4. |
| `APPROACH_COUNT 4` | A *curve* trips it as easily as a junction: the array crosses the tape diagonally and 4 of 7 go black at ~45°. Raised to 6. |
| Capacitors on the rails for the stalling | Helped, did not fix. A separate logic supply did. |
| Raising `J` (reverse boost) to fix the turn arc | Cannot work: at turn speed 140 the reversing wheel saturates at 255 by `J115`, so every value above it is identical. |
| **Taking the boost that will not fit under 255 off the forward wheel** | Balances the pivot, but **changes its speed and geometry**, and `TURN_ESCAPE_MS`/`TURN_LEG_MS` were tuned for the old slow arc — junctions then came out wrong. Not in this firmware. |
| **A goal test of "all channels + both sides black", checked every pass** | **Fires on every junction.** The array is mounted *across* the robot and a crossing arm runs across it too, so passing over 20 mm of tape puts every channel black with both side sensors on that same arm. Only *travel* separates an arm from a pad — hence `confirm_finish()` creeps. |
| **A soft start ramping duty up from `MIN_PWM`** | **Stalled the robot.** `MIN_PWM` is what a loaded wheel needs to *keep turning*, not to *start*; base 115 is already at the edge at ~6 V, so the first ~150 ms sat below the point where the wheels move. |
| `V<n>` to unstick the robot | `V` is a *setting*, feeding a detector that never runs without a gyro. Did nothing except retune. |
| Moving the gyro to other pins / swapping SDA and SCL | The clone still does not answer. `imu_ok()` is 0. |
| Fusing an external crystal | **Bricked a second ATmega32A.** Do not set CKSEL for an oscillator that is not fitted. |
| An 8 MHz clock with the makefile still at 1 MHz | Garbage serial at 8× the baud rate. Check `F_CPU` first, always. |
| Powering the chip through AVCC/AGND only | VCC sagged, the RC oscillator drifted with it, serial came out as garbage. |
| Putting the AVR's UART RX on ESP32 GPIO13 | Collides with the servo. Lost both. RX is GPIO15. |
| Web Serial from the browser to the HC-05 | Worked, but needed `rfcomm` binding and a Chromium-family browser. The ESP32 replaced it. |

---

## 13. Provenance

This branch is assembled from the states that were confirmed working on the real
robot, not from the newest commit of each line:

| Part | Taken from | Why |
|---|---|---|
| `src/` and `makefile` | **`working-lfr`** | the firmware confirmed to run the maze. Byte-identical apart from the HC-SR04 hook sites in `config.h` and `main.c` |
| `src/ultra.{c,h}` | the obstacle-detection work, with both §6.3 bugs fixed | |
| `triage/` | **`working-triage`** — "the sketch as flashed when the UART link came good" | |
| `testing/`, `TESTING.md` | the diagnostics line | 23 standalone programs |

Deliberately **not** carried over: the turn-boost balance, the every-pass goal
test, and the soft start. All three are in §12 with what they broke.

`wireless-link` carries a later rework of the camera survey (pre-position left,
then sweep right, to stop the cable winding) which is **not** in this sketch. If
the survey matters more than the as-flashed link, take
`triage/esp32cam_ap/esp32cam_ap.ino` from that branch.

---

## 14. Conventions for whoever works on this next

- **`F_CPU` lives only in the makefile.** Never hard-code a clock-derived
  constant in a `.c` file — and never let one overflow a 32-bit intermediate
  (§6.3). Assert the result.
- **Strings go in flash.** `uart_puts("literal")`, `uart_puts_ram(buf)`. 2 KB of
  RAM is not much.
- **`config.h` is the documentation.** Every constant carries a comment saying
  what raising and lowering it does, and how to measure it. Keep that up.
- **Prefer a sensor that answers the question over arithmetic that estimates
  it.** Side IR modules instead of array-width guessing fixed more bugs than
  anything else in this project.
- **Every manoeuvre starts from a standstill** (`halt()`). If you add one, do the
  same.
- **Bound every search.** An open-ended "rotate until found" spins forever when
  the line is simply not there.
- **Measure the pin before you wire to it.** Three of forty are dead.
- **No calibration, by request.** Fixed thresholds and measured geometry instead.
- The reference implementation is
  [asmaaadel0/Maze-Solver-and-Line-Follower](https://github.com/asmaaadel0/Maze-Solver-and-Line-Follower).
  Its `SpeedLogic(0,0); delay(500);` before every decision is the single most
  important thing it does differently.
