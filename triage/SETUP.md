# Setup & run guide

Everything from a blank laptop to a robot that triages victims, in the order you
should actually do it.

**The single most important rule: bring it up in layers.** Your own proposal
says to unit-test each module before integration, and that applies double here.
If you wire the camera, the servo, the AVR and the model together and then hit
"go", a failure could be any of five things. Each stage below ends with
something you can see working on its own.

## The three machines

| | Runs | Job |
|---|---|---|
| **Laptop** | Python: YOLO + tracker + stillness timer | All the thinking |
| **ESP32-CAM** | `esp32cam_scan.ino` | Streams video, turns the servo |
| **ATmega32A** | your existing C firmware | Drives the robot, logs triage to EEPROM |

Data flows one way and then back: camera → WiFi → laptop → USB-serial → AVR.

---

## ⚠️ Read this before you start

**The robot's WiFi has no internet.** In the default AP mode, your laptop joins
the ESP32's own network (`RescueBot-CAM`) and loses its internet connection.
Every download — Python packages, YOLO weights, the ESP32 core — must happen
**before** you switch networks. Nothing below re-downloads once you are set up,
but only if you complete Stage 1 and Stage 5 while still on normal WiFi.

---

## Stage 1 — Laptop software (30 min, needs internet)

Install Python 3.9+ first if you do not have it. Then:

**Ubuntu**
```bash
git clone https://github.com/fssudipta/line-follower-316.git
cd line-follower-316
git checkout Triage
cd triage

python3 -V                 # check this FIRST - see the note below
python3 -m venv .venv
source .venv/bin/activate

# Install CPU-only torch BEFORE anything else if you have no NVIDIA GPU.
# The default torch wheel drags in ~3.3 GB of CUDA libraries that an Intel
# machine can never execute. This line gets you the same functionality in a
# fraction of the download.
pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu

pip install -r requirements.txt
```

> **If `python3 -V` reports 3.14 or newer**, torch may not publish wheels for it
> yet and the install fails with `No matching distribution found for torch`.
> That is a packaging lag, not a problem with your machine. Use a slightly older
> Python for this venv — the easiest way that needs no PPA:
> ```bash
> pip install uv && uv venv --python 3.12 .venv && source .venv/bin/activate
> ```
> Python 3.11 or 3.12 is the safe range for this stack.

### Already ran `pip install -r requirements.txt` and got the CUDA build?

You can reclaim about **4.3 GB** (~3.2 GB of `nvidia-*` libraries plus ~900 MB of
`triton`, measured). Check what you have:

```bash
python3 -c "import sys, torch; print(sys.executable); print(torch.__version__)"
```

A version ending in `+cu…` (e.g. `2.14.0+cu130`) is the CUDA build. `+cpu` means
you are already fine.

**If you used a venv, the simplest fix is to throw it away** — no surgery, no
chance of a half-broken install:

```bash
deactivate
rm -rf .venv
python3 -m venv .venv && source .venv/bin/activate
pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
pip install -r requirements.txt
```

**To clean it in place instead, the order matters.** Do not start by uninstalling
the `nvidia-*` packages: the CUDA build of torch links against them at import
time, so removing them first leaves you with a torch that dies on
`import torch` with `libcublasLt.so.*[0-9] not found`. Replace torch first, then
sweep up what it no longer needs:

```bash
# 1. swap the CUDA build for the CPU build
pip uninstall -y torch torchvision
pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu

# 2. now the CUDA libraries are genuinely orphaned - remove them
pip uninstall -y triton $(pip list --format=freeze | grep -i '^nvidia' | cut -d= -f1)

# 3. confirm nothing broke
python3 -c "import torch; print(torch.__version__)"      # expect +cpu
python3 test_triage_logic.py                             # expect ALL TESTS PASSED
```

If step 3 fails, fall back to deleting the venv and starting over — that always
works.

> Installed system-wide rather than in a venv? The same commands apply, but you
> may need `sudo`, and on recent Ubuntu a system-wide `pip install` is blocked
> by default (`externally-managed-environment`) unless it was forced with
> `--break-system-packages`. If you did force it, this is a good moment to move
> to a venv instead.

**Windows (PowerShell)**
```powershell
git clone https://github.com/fssudipta/line-follower-316.git
cd line-follower-316
git checkout Triage
cd triage

python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

A virtual environment is not optional here — `ultralytics` pulls in a specific
torch build, and installing that system-wide is how you break other Python work
on the same machine. Every command from here on assumes the venv is active; you
re-activate it in each new terminal with the `source` / `Activate.ps1` line.

**Pre-download the YOLO weights while you still have internet:**
```bash
python -c "from ultralytics import YOLO; YOLO('yolov8n.pt'); print('weights cached')"
```

Ubuntu only, for serial access without `sudo`:
```bash
sudo usermod -aG dialout $USER     # then log out and back in - it needs a new session
```
Windows: install the CP2102 or CH340 driver for your USB-TTL adapter, then check
Device Manager for the COM number.

---

## Stage 2 — Prove the software works with no hardware at all (5 min)

Do this before you touch the robot. It needs no camera, no model and no AVR.

```bash
python test_triage_logic.py
```

You should see `ALL TESTS PASSED`. That exercises every rule that decides what
byte the AVR receives: the 5-second escalation, moving victims never escalating,
the pan-freeze, ego-motion compensation, vote smoothing, priority selection and
track expiry.

If your laptop has a webcam, you can also watch the pipeline run end to end
using the stock COCO model — it will only ever report level 1, because it does
not know your severity classes, but it proves the stream, tracker, display and
timers all work:

```bash
python triage_inference_server.py --model yolov8n.pt --source 0 --no-serial
```

Press `q` to quit. Expect a warning about the model having 80 classes — that is
correct and it is telling you it is ignoring everything that is not class 0–4.

---

## Stage 3 — Get the dataset (the long pole — days, not hours)

**This is the part with the most work and the least automation.** The code is
done; the data is not. Budget accordingly.

You need images in folders named exactly:

```
triage/dataset/severity_1/   standing / walking
triage/dataset/severity_2/   sitting upright
triage/dataset/severity_3/   lying down, moving
triage/dataset/severity_4/   lying still
triage/dataset/severity_5/   (leave EMPTY - see below)
```

Your `build_severity_dataset.py` produces exactly this layout from the raw
fall-detection datasets. **Copy that script into `triage/` and commit it** — it
is currently the one piece of the pipeline that only exists on your machine,
which means nobody else on the team can reproduce your dataset.

Sources, as discussed: the Kaggle synthetic fall/lying dataset, UP-Fall via the
official downloader, and a few minutes of your own clips through the actual
ESP32-CAM. Do not skip that last one — a handful of clips from your real camera,
in your real lighting, closes the domain gap better than a thousand more
stock-photo images.

**severity_5 stays empty, and that is correct.** "No movement over an extended
window" cannot be seen in a still image. The model never predicts level 5; the
laptop's stillness timer produces it at runtime. The class is still declared so
the IDs never shift.

Expect levels 3 and 4 to be your weak point — "lying and moving" versus "lying
still" is also invisible in one frame, and most public datasets do not separate
them. Get what you can and let the timer arbitrate.

**Rough target:** a few hundred images per class for levels 1–4. Below ~100 per
class the model memorises the training set and the accuracy number means
nothing.

---

## Stage 4 — Annotate (10–30 min of compute)

```bash
python auto_annotate.py --src dataset --out yolo_dataset
```

Then **actually read the output**, do not just watch it scroll:

- The per-class counts. If one class has 5× another, the model will be biased
  toward the big one and the script warns you about it.
- `yolo_dataset/review_multi_person.txt` — images with more than one person. The
  folder carries one label, so every box in them inherits the same severity,
  which is wrong unless all the people really are in the same state. Delete,
  crop or relabel them.
- `yolo_dataset/annotation_report.csv` — one row per source image, including
  everything skipped and why.

If lots of images are skipped with no person found, try a bigger detector. This
is a one-off cost, so it is usually worth it:

```bash
python auto_annotate.py --src dataset --out yolo_dataset --model yolov8m.pt --overwrite
```

---

## Stage 5 — Train (hours on CPU — start it before you go to bed)

```bash
python train_yolo.py --epochs 50 --imgsz 640 --batch 16
```

It runs a preflight check first and refuses to start if the dataset is broken.
Fix what it reports rather than pushing past with `--force`.

On a laptop CPU, 50 epochs at 640px takes **hours** — for ~1500 images, budget
roughly 2–4 hours at 640px or 1–2 at 416px on a modern many-core laptop chip.
Two things genuinely help:

```bash
# roughly halves the time, costs little at ESP32-CAM distances
python train_yolo.py --epochs 50 --imgsz 416 --batch 16

# after training: 2-3x faster inference on an Intel CPU
python train_yolo.py --epochs 50 --imgsz 416 --export openvino
```

**On a recent Intel chip with an Arc iGPU (Core Ultra and similar), OpenVINO can
also run on the integrated GPU rather than the CPU cores**, which leaves the CPU
free for everything else. After exporting, point `--model` at the
`*_openvino_model/` directory. The NPU on those chips is a third option, but
support for YOLO on it is still uneven — try the iGPU first, and only bother
with the NPU if you are curious.

If it runs out of memory, drop `--batch` to 8 or 4.

When it finishes, **look at the confusion matrix** in the run directory before
you trust anything:

- Levels 3 ↔ 4 confused → expected, that is what the stillness timer is for.
- Levels 1 ↔ 4 confused → a real problem. Standing and lying down should never
  be mixed up; check your folders are not mislabelled.

Note the printed path to `best.pt` — you need it in Stage 8.

---

## Stage 6 — ESP32-CAM: flash it (1 hour, needs internet)

In Arduino IDE → **File → Preferences → Additional Board Manager URLs**, add:

```
https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

Then:
1. **Tools → Board → Boards Manager** → install **esp32** by Espressif.
2. **Tools → Manage Libraries** → install **ESP32Servo**.
3. Open `triage/esp32cam_scan/esp32cam_scan.ino`.
4. Set **Board** = "AI Thinker ESP32-CAM", **Partition Scheme** = "Huge APP
   (3MB No OTA/1MB SPIFFS)", **PSRAM** = Enabled.
5. To flash: connect GPIO 0 to GND, press reset, then Upload. Remove the GPIO 0
   jumper and press reset again to run.

> **Heads-up:** I could not compile this sketch when I wrote it — the sandbox
> blocked Arduino's download servers — so the first upload is also its first
> real test. Structure and scan logic were verified offline, but treat a
> compile error here as expected teething rather than a mystery.

**Flash it with the servo unplugged.** Get the stream working on its own first.

Power the board, join the WiFi network `RescueBot-CAM` (password `rescue1234`),
and open `http://192.168.4.1:81/stream` in a browser. You should see video.
Also try `http://192.168.4.1/status`.

If the image is upside down, flip `s->set_vflip(s, 1)` in the sketch. This is a
correctness setting, not cosmetic — an inverted feed turns "standing" into
something the model has never seen.

---

## Stage 7 — Add the servo (1 hour)

**Wire it like this and no other way:**

```
Servo signal (orange/white) → ESP32-CAM GPIO 13
Servo V+     (red)          → SEPARATE 5 V supply  ← NOT the ESP32-CAM
Servo GND    (brown/black)  → supply GND AND ESP32-CAM GND   ← common ground
                              + 470-1000 µF capacitor at the servo
```

Running the servo off the ESP32-CAM's rail is the number one cause of "my
ESP32-CAM keeps rebooting". An SG90 pulls ~700 mA stalled; the board's regulator
cannot do it, and the voltage dip resets the chip.

Power up and watch. The camera should step through its sweep, **stopping for
about 6.5 seconds at each position**. That pause is the whole design — the
laptop needs a mechanically still camera to confirm a level 5. A full sweep
takes ~47 seconds.

Check `http://192.168.4.1/status` — `steady` should read `true` only while the
servo is stopped.

Not moving? Verify with a manual command first:
```
http://192.168.4.1/scan?angle=90
http://192.168.4.1/scan?cmd=resume
```

---

## Stage 8 — First real triage run (no AVR yet)

Laptop still joined to `RescueBot-CAM`. Put some printed victim images around the
camera, then:

```bash
python triage_inference_server.py \
    --model runs/triage/yolov8n_severity/weights/best.pt \
    --source http://192.168.4.1:81/stream \
    --no-serial
```

Use the path `train_yolo.py` printed at the end of Stage 5.

You should see boxes with severity labels, and on lying-down victims a stillness
bar filling toward 5 seconds. When one fills, the label flips to
`L5 critical no motion (was L4)`.

**If the window will not open on Wayland** (Ubuntu's default session), you may
see a Qt platform plugin error. `opencv-python` bundles Qt5 with no native
Wayland backend, so it runs through XWayland. Force it explicitly:
```bash
export QT_QPA_PLATFORM=xcb
```
Or skip the window entirely — `--no-display --record demo.mp4` needs no GUI.

**If level 5 never fires,** watch the `camera:` line in the HUD. If it says
`PANNING` most of the time, the servo is not dwelling long enough — `DWELL_MS`
in the sketch must stay above `--critical-seconds` on the laptop.

Record the run for your report:
```bash
python triage_inference_server.py --model best.pt --source http://192.168.4.1:81/stream \
    --no-serial --record demo.mp4 --log-events events.csv
```

`events.csv` gives you a timestamped triage log, which is exactly the evidence
your validation section needs.

---

## Stage 9 — Connect the ATmega32A

Wire the USB-TTL adapter from the laptop to the AVR's `PD0`/RXD **through the
level shifter** (the ESP32 and the adapter are 3.3 V; your AVR runs at 5 V).
Common ground.

⚠️ **The HC-05 shares that UART.** Per your own wiring plan the ATmega32A has
only one hardware UART. Either unplug the HC-05 while testing this, time-
multiplex as the proposal describes, or move the HC-05 to a software UART.
Two devices driving one RX line will just produce garbage.

On the AVR side, receive the byte:

```c
/* UART already at 9600 8N1 - see uart_tx_test.c */
if (UCSRA & (1 << RXC)) {
    uint8_t code = UDR;
    if (code >= '1' && code <= '5') {
        eeprom_log_triage(node_id, code - '0');   /* severity 1..5 */
    }
    /* '0' means nothing visible - keep looking */
}
```

Then run with the bridge enabled:

```bash
# Ubuntu
python triage_inference_server.py --model best.pt \
    --source http://192.168.4.1:81/stream --serial-port /dev/ttyUSB0

# Windows
python triage_inference_server.py --model best.pt ^
    --source http://192.168.4.1:81/stream --serial-port COM3
```

The terminal prints `[serial] -> b'4'` on every change. Confirm the AVR is
logging the same values.

**Test the link before trusting it:** with the adapter looped back to a serial
terminal at 9600 baud, you should see the codes as plain characters.

---

## Stage 10 — Full system

Only now put it all together: robot drives the maze → reaches the destination →
triages → logs to EEPROM → reports over Bluetooth. If something breaks here, you
already know each piece works alone, so the fault is in the integration.

---

## Who does what

Three people, three tracks that barely block each other:

| Member | Track |
|---|---|
| A | Stages 3–5: dataset and model. Longest path — start first. |
| B | Stages 6–7: ESP32-CAM, servo, power, mounting. |
| C | Stage 9 + existing firmware: AVR receive, EEPROM logging, UART sharing. |

A is on the critical path. B and C can work in parallel and test against the
stock COCO model (Stage 2) long before A's trained model exists.

---

## Command card

```bash
source .venv/bin/activate              # every new terminal (Ubuntu)
.\.venv\Scripts\Activate.ps1           # every new terminal (Windows)

python test_triage_logic.py                                    # no hardware needed
python auto_annotate.py --src dataset --out yolo_dataset
python train_yolo.py --epochs 50 --imgsz 416 --export openvino
python triage_inference_server.py --model best.pt --source 0 --no-serial
python triage_inference_server.py --model best.pt \
    --source http://192.168.4.1:81/stream --serial-port /dev/ttyUSB0

python <script>.py --help              # every option, on every script
```

Browser, while joined to `RescueBot-CAM`:

```
http://192.168.4.1:81/stream     video
http://192.168.4.1/status        servo angle, steady?, sweep count
http://192.168.4.1/scan?cmd=pause | resume | home
http://192.168.4.1/scan?angle=90
```

See `README.md` for the troubleshooting table and the full design rationale.
