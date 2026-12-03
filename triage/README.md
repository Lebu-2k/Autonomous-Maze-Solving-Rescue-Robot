# Disaster Victim Triage — laptop-side vision pipeline

Offloads the victim-triage AI from the ESP32-CAM to an Intel laptop. The camera
becomes a dumb WiFi eye; the laptop does the thinking; the ATmega32A gets one
byte back telling it who to rescue first.

```
ESP32-CAM ──MJPEG over WiFi──► Laptop (YOLOv8 + tracker + stillness timer)
                                  │
                                  └──USB-TTL, 9600 8N1──► ATmega32A ──► EEPROM log
                                       one ASCII byte: '0'–'5'
```

This replaces the on-device TFLite Micro plan in the project proposal. The
trade-off is deliberate: the ESP32-CAM can just about run a tiny classifier, but
it cannot run a detector, a multi-object tracker and a five-second temporal
window at the same time. Moving inference to the laptop buys all three, at the
cost of a WiFi dependency the proposal had originally avoided.

## The severity scale

Posture and mobility, following the START protocol EMS actually uses, rather
than trying to read wounds off a low-resolution camera.

| Level | Class ID | Posture | START |
|-------|----------|---------|-------|
| 1 | 0 | Standing / walking | Green — ambulatory |
| 2 | 1 | Sitting upright | Yellow — delayed |
| 3 | 2 | Lying down, moving | Yellow/Red |
| 4 | 3 | Lying still, minimal movement | Red — immediate |
| 5 | 4 | No movement over an extended window | Black — expectant |

**Class ID is always severity − 1.** All five classes are declared everywhere,
even when a class has no training images, so the IDs never shift under you.

## Install

```bash
pip install -r requirements.txt
```

**Short on time? Read [`QUICKSTART_3DAY.md`](QUICKSTART_3DAY.md)** — the
lowest-risk path to a working demo, with no dataset and no training step.

**New to this? Read [`SETUP.md`](SETUP.md) instead** — it walks the whole thing
from a blank laptop to a working robot, in the order you should do it, with the
hardware stages and the gotchas that cost a day each. This file is the reference
for how the pieces work; SETUP.md is the runbook.

## The three steps

### 1. `auto_annotate.py` — classification folders → detection dataset

Your `build_severity_dataset.py` produces `dataset/severity_1/ … severity_5/`.
YOLO detection needs bounding boxes, so a COCO-pretrained model is used as a
person detector: it supplies *where*, the folder supplies *how badly hurt*.

```bash
python auto_annotate.py --src dataset --out yolo_dataset
python auto_annotate.py --model yolov8m.pt --max-persons 1   # slower, finds more
```

Outputs `yolo_dataset/` with train/val splits, `data.yaml`,
`annotation_report.csv` (one row per source image, including everything it
skipped and why) and `review_multi_person.txt`.

Read that last file. An image with three people inherits **one** severity label
from its folder, which is wrong unless all three are in the same state.

### 2. `train_yolo.py` — fine-tune

```bash
python train_yolo.py --epochs 50 --imgsz 640 --batch 16
python train_yolo.py --imgsz 416 --export openvino     # faster on an Intel CPU
```

Runs a preflight check first (missing labels, out-of-range class IDs, class
imbalance, unpaired files) because those problems otherwise surface as a model
that trains for three hours and then predicts one class forever.

Rotation augmentation is **disabled on purpose**. This dataset classifies
posture, so orientation *is* the label — rotating a standing victim by 90° draws
a lying-down victim and keeps the wrong label on it.

### 3. `triage_inference_server.py` — live triage

```bash
python triage_inference_server.py \
    --model runs/triage/yolov8n_severity/weights/best.pt \
    --source http://192.168.4.1:81/stream \
    --serial-port /dev/ttyUSB0          # or COM3 on Windows

# no robot, just the webcam
python triage_inference_server.py --model best.pt --source 0 --no-serial

# replay a clip to test the escalation offline
python triage_inference_server.py --model best.pt --source clip.mp4 --no-serial
```

Keys: `q`/`Esc` quit · `s` snapshot · `r` reset all timers.

## How level 5 is actually produced

The detector never predicts level 5, and it never can. "No movement over an
extended observation window" is a property of *time*; a photo of a motionless
person is pixel-for-pixel identical to a photo of someone about to sit up.

So the model predicts level 4 ("lying still"), each victim is tracked across
frames, and once their box has stayed put for `--critical-seconds` (default 5)
they are promoted to level 5. The same limitation explains why the model will
confuse levels 3 and 4 — one frame cannot tell "lying and moving" from "lying
still" either. That confusion is expected, and the stillness timer is what
resolves it.

## The 360° rotation problem

While the robot rotates, *every* bounding box moves across the frame — including
those of victims lying perfectly still. Naive stillness detection concludes
nobody is ever still, and level 5 never fires.

Two layers handle it:

1. **Ego-motion compensation** — `cv2.phaseCorrelate` measures the whole-frame
   shift between consecutive frames, and centroids are compared with that shift
   subtracted out.
2. **Freeze during fast pans** — when the shift is large the estimate is
   unreliable and the boxes are motion-blurred anyway, so the timers are frozen
   (neither counting up nor resetting) and re-anchored. Timing resumes when the
   robot stops.

**The robot must pause for at least `--critical-seconds` when it finds a
victim.** A robot that never stops turning can never confirm a level 5 — which
is correct, not a bug. You cannot assess "hasn't moved in five seconds" in a
half-second glance.

Tune with `--ego-motion {full,freeze,off}` and `--pan-frac`.

## The camera side — `esp32cam_scan/esp32cam_scan.ino`

ESP32-CAM sketch: streams MJPEG and drives the pan servo. Flash with board
"AI Thinker ESP32-CAM", partition scheme "Huge APP", and the ESP32Servo library.

It defaults to **AP mode** — the robot makes its own network `RescueBot-CAM`,
so the demo does not depend on venue WiFi. Connect the laptop to it and the
stream is at `http://192.168.4.1:81/stream`, which is already this project's
default `--source`.

### The scan is step-and-dwell, and that is the point

The servo moves in 30° steps and **stops at each one for 6.5 s**. A camera that
pans continuously can never confirm a level 5: every box slides across the frame
while the servo turns, the laptop's stillness timers freeze, and nothing is ever
escalated. So the camera is mechanically still for the whole observation window.

**The one coupling you must not break:**

```
DWELL_MS (sketch) > --critical-seconds × 1000 (laptop)
6500 ms           > 5000 ms
```

Change one, change the other. A sweep of 10°–170° takes about 47 s and leaves
the camera steady ~89% of the time. That is slow on purpose — if you need it
faster, raise `SCAN_STEP_DEG` before you lower `DWELL_MS`, because the dwell is
what the triage depends on. Because the return leg lands between the outbound
angles (10, 40, 70… then 170, 140, 110…), a full there-and-back cycle samples
twice as many viewpoints as one leg does.

### "360°"

A standard SG90/MG996R is a **positional servo with ~180° of travel** — it
cannot do 360°. With a ~60° lens, a 180° sweep still observes roughly 240° of
scene. For the rest, pick one:

1. **Let the chassis do the other half** — sweep 180°, have the ATmega32A turn
   the robot 180°, sweep again. No new hardware. Recommended.
2. **Continuous-rotation servo** (`SERVO_CONTINUOUS 1`) — commands speed, not
   position, with no feedback, so angles become dead reckoning that drifts.
3. **A stepper** — proper repeatable 360°, at the cost of another driver.

### Power — the part that actually bites

Give the servo **its own 5 V supply**, tie grounds together, and put a
470–1000 µF capacitor across the servo supply at the servo. An SG90 pulls
~700 mA stalled and an MG996R over 2 A; run it off the ESP32-CAM and the
voltage dip browns out the chip. Symptoms are random reboots and a camera that
dies after the first servo move.

Disabling the brownout detector is common advice and is wrong — it hides the
fault and you get silent frame corruption instead of an honest reboot.

Servo signal goes to **GPIO 13** (GPIO 14 is the alternative). GPIO 12, 15, 0
and 2 are strapping pins — a servo lead on GPIO 12 can stop the board booting.

### HTTP API

| Port | Endpoint | Purpose |
|------|----------|---------|
| 81 | `/stream` | MJPEG — point `--source` here |
| 80 | `/capture` | single JPEG |
| 80 | `/status` | JSON: `angle`, `state`, `steady`, `sweeps` |
| 80 | `/scan?cmd=pause\|resume\|home` | control the sweep |
| 80 | `/scan?angle=90` | aim manually |

`/status` reports `steady` — true only while the servo is stopped and settled.
The laptop currently infers camera motion from the image itself, which works;
this endpoint is ground truth if you want to use it instead later.

Set `ENABLE_AVR_TRIGGER 1` to have the camera park until the ATmega32A sends
`'T'` on arrival, sweep once, and reply `'D'` — matching the trigger-at-the-
destination flow in the proposal. Note it shares UART0 with the USB port, so
turn `DEBUG_SERIAL` off when the AVR is wired in.

## Consoles

| Page | Link | Talks to |
|---|---|---|
| `triage_dashboard.html` | open the file from disk | the pipeline (`--serve-port`) + the HC-05 |
| `esp32_console.html` | open the file from disk | ESP32-CAM over HTTP |
| `tuner.html` (yours) | open the file from disk | ATmega32A over the HC-05 |

`esp32_console.html` gives you the live feed, servo aiming, camera settings and
`/status` telemetry. It probes `/status` on connect to decide which firmware is
on the board, so it works with the stock `CameraWebServer` (stream + camera
settings) as well as `esp32cam_scan.ino` (adds the servo panel).

**It must be opened from disk, not over https://.** Browsers block `http://`
requests from an `https://` page and they fail silently, so every control would
do nothing. Save the file and open it locally.

## Serial protocol

One ASCII byte, sent when it changes and repeated every `--heartbeat` seconds so
the AVR can distinguish "still level 4" from "the laptop died":

| Byte | Meaning |
|------|---------|
| `'0'` | no victim in frame |
| `'1'`–`'5'` | highest severity currently visible |

It reports the **highest** severity present, because that is the victim to
rescue first. Only tracks seen for `--min-frames` frames count, so one frame of
a false positive cannot log a critical victim who was never there. The bridge
refuses to put any other byte on the wire.

`--protocol line` sends `T4\n` instead, if you already have a line-based command
handler on the AVR.

### AVR side

The firmware in this repo runs the UART at 9600 baud, 8N1 — that is the default
here. Roughly:

```c
/* UART already initialised at 9600 8N1 (see uart_tx_test.c) */
if (UCSRA & (1 << RXC)) {
    uint8_t code = UDR;
    if (code >= '1' && code <= '5') {
        eeprom_log_triage(node_id, code - '0');   /* 1..5 */
    }
    /* '0' means nothing visible - keep looking */
}
```

**Wiring:** the ATmega32A has one hardware UART, shared with the HC-05 per the
project's own wiring plan. Either time-multiplex as the proposal describes
(HC-05 for telemetry during the run, the bridge only at the destination), or
move the HC-05 to a software UART on a spare pin. The USB-TTL adapter goes to
`PD0`/`RXD` through the level shifter. Unlike an Arduino it does not reset the
MCU when the port opens, so this script can be started and stopped mid-run.

## Testing without a robot

```bash
python test_triage_logic.py
```

Checks every rule that decides what byte the AVR receives — escalation,
moving victims never escalating, pan-freeze, ego-motion compensation, vote
smoothing, priority selection, track expiry — with synthetic detections. No
camera, model or robot needed.

## Troubleshooting

| Symptom | Cause |
|---------|-------|
| Stream never opens | Try `--reader mjpeg`. Check the URL in a browser first. A system HTTP proxy is bypassed by default (`--use-proxy` to honour it). |
| Video lags further behind over time | Shouldn't happen — only the newest frame is kept. If it does, lower `--imgsz`. |
| Level 5 never fires | The robot is probably still turning; watch the `camera:` line in the HUD. Also check `--critical-seconds`. |
| Everything flickers between 3 and 4 | Expected from a single frame. Raise `--vote-window`. |
| "detections ignored for being outside classes 0-4" | You loaded the COCO base model, not your trained one. |
| Serial opens but the AVR ignores it | Baud mismatch, or the HC-05 is holding the shared UART. |
| Slow on the laptop | `train_yolo.py --export openvino`, then point `--model` at the exported directory. |
| ESP32-CAM reboots when the servo moves | Servo is drawing from the ESP32's rail. Separate 5 V supply, common ground, bulk capacitor. |
| Board won't boot with the servo plugged in | Servo signal is on a strapping pin. Move it to GPIO 13. |
| Camera works until the first servo command, then returns corrupt frames | LEDC timer collision — the sketch allocates timers 1–3 to the servo to avoid this; check you didn't change it. |
