# 3-day crunch plan

The lowest-risk path to a working demo. It drops the custom-trained model and
the on-device ML entirely, because neither fits in three days, and **it needs no
dataset and no training.**

```
ESP32-CAM ──MJPEG over WiFi──► Laptop ──USB-serial──► ATmega32A
(stock example, no            (person detection +     (logs the byte)
 custom code)                  posture from box shape
                               + stillness timer)
```

Severity comes from two things you already have working:

| Level | Where it comes from |
|---|---|
| 1 Minor | person box is **tall** (h/w ≥ 1.8) |
| 2 Moderate | box is **squarish** (1.0 ≤ h/w < 1.8) |
| 3 Serious | box is **wide** (h/w < 1.0) — lying down |
| 4 Severe | lying **and still for 3 s** |
| 5 Critical | lying **and still for 5 s** |

Levels 1–3 are geometry. Levels 4–5 are the stillness timer that is already
built and tested. Nothing here is trained on anything.

---

## The plan

| | Day 1 | Day 2 | Day 3 |
|---|---|---|---|
| **Goal** | Video from the ESP32 | Triage working on that video | Robot integration + report |
| **Fallback if it fails** | laptop webcam | fewer levels | demo without the AVR |

**Do Day 1 first even though the laptop part is more interesting.** The ESP32 is
your only real unknown. If the board is dead you need to know on Day 1, not on
the morning of the demo.

---

## Day 1 — get video out of the ESP32-CAM

You have the ESP32-CAM-MB baseboard, which means no jumper wires and no FTDI
adapter. Plug it in over USB and go.

**Use the stock example, not my sketch.** `CameraWebServer` ships with the ESP32
board package, is known-good, and already serves MJPEG at exactly the URL the
laptop wants. My `esp32cam_scan.ino` was never compile-tested (the sandbox
blocked Arduino's servers), so it is not what you want on a deadline. Come back
to it on Day 3 if you have time.

1. Arduino IDE → **File → Preferences → Additional Board Manager URLs**:
   ```
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
2. **Tools → Board → Boards Manager** → install **esp32**.
3. **File → Examples → ESP32 → Camera → CameraWebServer**.
4. At the top of the sketch, select the board model:
   ```c
   #define CAMERA_MODEL_AI_THINKER
   ```
   (comment out whichever model is enabled by default).
5. Put your phone hotspot or home WiFi in `ssid` / `password`.
6. **Tools →** Board: "AI Thinker ESP32-CAM" · Partition Scheme: "Huge APP" ·
   Port: `/dev/ttyUSB0`.
7. Upload.

**If upload fails with `Failed to connect ... No serial data received`:** the
board is not entering download mode. Try without any intervention first — some
MB boards auto-reset correctly — then:

1. **If your MB has a BOOT (IO0) button:** hold it down while the IDE prints
   `Connecting....`, and keep holding until `Writing at 0x...` appears.
2. **If it has no BOOT button** (many revisions do not): pull **IO0 to GND with
   a jumper wire**. On the AI-Thinker module `IO0` and a `GND` pin are directly
   adjacent on the same header, so one female-female jumper bridges them.

```
   ESP32-CAM header          jumper IO0 ── GND, then:
     3V3                       1. press RST (or replug USB)
     IO16                      2. click Upload
     IO0   ──┐                 3. when it finishes, REMOVE the jumper
     GND   ──┘                 4. press RST to run the sketch
     5V
```

The jumper is what the BOOT button does — the button is a convenience, not a
requirement. **Remember to remove it afterwards:** with IO0 still grounded the
board boots back into the bootloader and the sketch never runs, which looks
exactly like a failed upload.

Also worth ruling out, in this order: the module not pressed fully into the MB
socket; upload speed too high (drop to **115200**, then **57600**); and a thin
or long USB cable sagging the supply.

Open the **Serial Monitor at 115200** and you will see the IP address. In a
browser:

```
http://<that-ip>/           the control page
http://<that-ip>:81/stream  the MJPEG stream  ← this is what the laptop needs
```

Set the resolution to **VGA (640×480)** on the control page.

✅ **Day 1 is done when you can see video in a browser.** Write the IP down.

> Board keeps rebooting, or the camera fails to init? It is almost always power.
> Feed the MB board from a proper 5 V supply or a powered USB hub, not a laptop
> port that is also charging things.

---

## Day 2 — triage that video, with no trained model

```bash
cd line-follower-316/triage
source .venv/bin/activate

python triage_inference_server.py \
    --model yolov8n-pose.pt \
    --source http://<that-ip>:81/stream \
    --classifier pose \
    --conf 0.25 \
    --no-serial
```

The weights download themselves the first time. **There is no training step.**

`--classifier pose` runs a pretrained pose network: it finds seventeen body
joints and reads the angle of the torso between the shoulders and the hips. That
is a real learned model making the posture call, not a rule — and it describes
the *person* rather than the rectangle around them, so a victim lying diagonally
or with an arm flung out still reads correctly. Measured on the pretrained
weights with no fine-tuning: **upright torsos 0–18°, lying 29–85°**, separated at
45° with margin on both sides. It costs about 46 ms a frame.

If the skeleton is not confidently visible — face-down, half behind debris — it
falls back on its own to the box-shape rule below, so you never lose a victim to
a missing joint.

<details>
<summary>The cruder fallback: <code>--classifier boxes</code></summary>

Uses only the shape of the person box — tall is standing, wide is lying. Works
with any detector including plain `yolov8n.pt`, needs no pose model, and is
quicker. Less robust: a clipped or close-up box describes the crop rather than
the person, which is why boxes covering more than 60% of the frame are refused.

```bash
python triage_inference_server.py --model yolov8n.pt \
    --source http://<that-ip>:81/stream --classifier boxes --conf 0.25 --no-serial
```
</details>

You should see boxes with severity labels, an `h/w` number on each box, and a
stillness bar on anyone lying down. Lie down in front of the camera, hold still,
and watch it climb 3 → 4 → 5.

### Everything over WiFi — no HC-05, closed-loop servo

One radio instead of two. The ESP32 carries the video *and* becomes the
WiFi-to-UART bridge to the ATmega, so the HC-05 comes off entirely.

```
laptop ──WiFi──► ESP32 ──UART1 (GPIO14/15)──► ATmega32A
       triage level + servo hold          V4\n
```

```bash
python triage_inference_server.py --model yolov8s-pose.pt --classifier pose \
    --imgsz 416 --conf 0.15 --lying-deg 35 \
    --source http://192.168.4.1:81/stream \
    --serve-port 8080 \
    --esp32-host 192.168.4.1 --hold-servo
```

**The servo now stops when a victim is found.** The old design swept in blind
6.5 s steps and spent most of that time observing empty wall. Now the ESP32
sweeps smoothly and the laptop says "stop" the moment it confirms somebody, so
the dwell is spent where it matters — and levels 4 and 5, which need a
stationary camera, get the long look they require.

Three guards keep that from going wrong:

| Flag | Default | Why |
|---|---|---|
| `--hold-from-level` | 1 | Which severity is worth stopping for |
| `--hold-release-seconds` | 2 | Resume waits, so one dropped frame does not restart the sweep and throw away timer progress |
| `--max-hold-seconds` | 20 | Give up and sweep on — one victim must not park the camera forever |
| `--hold-cooldown` | 10 | After that cap, refuse to re-hold, or the still-present victim latches straight back on and the sweep never actually moves |

Wiring is §8.3 of the wiring plan: ESP32 `IO14` → ATmega pin 14 direct, ATmega
pin 15 → `IO15` **through the 1k/2k divider**, common ground. **Unplug the
HC-05's TXD** — it and the ESP32 would otherwise both drive PD0.

The AVR needs no change: it receives `V4\n` exactly as it did over Bluetooth.

### The demo dashboard

One screen: the annotated video large or fullscreen, a live victim list, and the
robot's HC-05 tuning controls beside it.

```bash
python triage_inference_server.py --model yolov8s-pose.pt --classifier pose \
    --imgsz 416 --conf 0.15 --lying-deg 35 \
    --source http://192.168.4.1:81/stream --serve-port 8080
```

Then open `triage_dashboard.html` **from disk** (save it, do not use an https://
copy) and press **Start feed**.

**Why the page does not fetch the camera directly:** the ESP32 serves one client
at a time. A page pulling `:81/stream` while this script also pulls it makes the
two fight and both stutter. `--serve-port` re-serves the frames this script has
already annotated, so the browser gets the boxes for free and the camera still
has exactly one client.

The HC-05 panel is the tuning console's transport, unchanged: pair the module,
press **Connect HC-05**, pick the virtual serial port (the **Outgoing** one on
Windows).

### Speed: `--imgsz` is the biggest lever

Measured on a slow 4-thread machine, so your laptop will be faster, but the
*ratios* hold:

| model | imgsz | ms/frame | fps |
|---|---|---|---|
| `yolov8n-pose` | 640 | 86 | 11.6 |
| `yolov8n-pose` | **416** | **33** | **30.3** |
| `yolov8n-pose` | 320 | 26 | 38.8 |
| `yolov8s-pose` | 416 | 69 | 14.5 |
| `yolov8s-pose` | 320 | 56 | 17.9 |

**`--imgsz 416` is a 2.6x speed-up over the 640 default** and costs very little
at the distances an ESP32-CAM works at.

Note the free win in that table: **`yolov8s-pose` at 416 is both more accurate
*and* faster than `yolov8n-pose` at 640** (69 ms vs 86 ms). If detection is
missing victims, reach for the bigger model at the smaller size rather than the
small model at the big size.

#### OpenVINO export — measured 1.38x, not the 2-3x often quoted

```bash
source .venv/bin/activate
pip install openvino

# imgsz here MUST match the --imgsz you run with: the export bakes in a
# fixed input size, and a mismatch is the usual reason it misbehaves.
yolo export model=yolov8s-pose.pt format=openvino imgsz=416

python triage_inference_server.py --classifier pose --imgsz 416 \
    --model yolov8s-pose_openvino_model --source 0 --no-serial
```

Verified rather than assumed: keypoints, keypoint confidences and the torso
angle all survive the export, so pose mode works unchanged. On the same machine
it went 86 ms -> 62 ms, a **1.38x** speed-up, not the 2-3x that gets quoted
around. Targeting an Arc iGPU may do better, but that is untested here.

Scores shift very slightly on borderline detections (a marginal person scored
0.37 under PyTorch and 0.27 under OpenVINO) - the same people are found, so at
`--conf 0.15` it makes no difference. Worth knowing if you run a high threshold.

**Do `--imgsz 416` first.** It is a 2.6x gain for free, against OpenVINO's 1.38x
for a ten-minute setup.

**If the ESP32 stream is the bottleneck, none of this helps** - the laptop cannot
run faster than frames arrive. Read the FPS in the HUD: if it matches the
ESP32's own reported rate, the camera is the limit, not the model.

### Running on your normal WiFi (STA mode)

In `esp32cam_ap/esp32cam_ap.ino` set:

```c
#define USE_AP_MODE 0
const char *sta_ssid     = "YOUR-WIFI-NAME";
const char *sta_password = "YOUR-WIFI-PASSWORD";
```

Flash, and the Serial Monitor prints the address the router gave it. Everything
else is unchanged — the laptop keeps its internet, and the dashboard still talks
to `localhost:8080`, because the pipeline runs on the laptop either way.

```bash
python triage_inference_server.py --model yolov8s-pose.pt --classifier pose \
    --imgsz 416 --conf 0.15 --lying-deg 35 \
    --source http://<the-printed-ip>:81/stream --serve-port 8080
```

**Stop re-reading the IP every boot.** The sketch registers mDNS, so this works
as soon as it is on the network:

```bash
--source http://esp32cam.local:81/stream
```

Linux and macOS resolve `.local` out of the box; Windows needs Bonjour. If it
will not resolve, set `USE_STATIC_IP 1` and pick an address on your router's
subnet but outside its DHCP pool.

#### Four things that stop this working, in the order they bite

1. **Client isolation.** University, office and guest networks routinely block
   devices from talking to each other. Your laptop will have internet, the
   camera will have an IP, and the laptop still cannot reach it — nothing looks
   broken. **You cannot fix this from your side.** If `ping <camera-ip>` fails
   while both are connected, this is what happened.
2. **5 GHz.** The ESP32 has no 5 GHz radio. A dual-band SSID is fine; a
   5 GHz-only one will never connect, however correct the password is.
3. **Different networks.** Laptop on 5 GHz and camera on 2.4 GHz is usually
   still the same subnet and fine — but a "guest" SSID is normally a separate
   subnet, and then they cannot see each other.
4. **Signal.** The router is now a third radio in the path. AP mode had one hop
   and no competition; on a busy network the stalls can come back. Check the
   `signal -NN dBm` the sketch prints: better than -60 is good, past -75 is
   where frames start dying.

#### For the demo itself: use a phone hotspot

It is "actual WiFi" without any of the above. No client isolation, both devices
on one small network, the laptop keeps internet through the phone's data, and
nothing depends on a venue router you do not control. If the demo matters more
than the network does, this is the one to use.

### Connecting the laptop straight to the camera (AP mode)

Cuts the router out entirely: one hop, no other clients competing, and no
dependence on venue WiFi. Usually the single best fix for a stuttering stream.

In `CameraWebServer.ino`'s `setup()`, replace the block that joins your network:

```cpp
  // --- REPLACE FROM HERE ---
  // WiFi.begin(ssid, password);
  // WiFi.setSleep(false);
  // while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  // Serial.println("");
  // Serial.println("WiFi connected");

  WiFi.mode(WIFI_AP);
  WiFi.softAP("RescueBot-CAM", "rescue1234", 6);  // channel 6; try 1 or 11 if busy
  WiFi.setSleep(false);
  Serial.print("AP up: join RescueBot-CAM, then http://");
  Serial.println(WiFi.softAPIP());                // 192.168.4.1
  // --- TO HERE ---
```

The password must be **at least 8 characters** or the AP silently fails to start.

Then on the laptop: join the WiFi network `RescueBot-CAM`, and the stream is at
`http://192.168.4.1:81/stream` — already this project's default `--source`.

```bash
python triage_inference_server.py --model yolov8s-pose.pt --classifier pose \
    --imgsz 416 --conf 0.15 --source http://192.168.4.1:81/stream --no-serial
```

> **Your laptop has no internet while joined to the robot's AP.** Download the
> model weights and install `openvino` *before* you switch over, or the first run
> will sit there trying to fetch weights it cannot reach.

### Improving detection

Victims on the floor missed? In order of payoff:

```bash
--model yolov8s-pose.pt --imgsz 416   # bigger model, still faster than n@640
--conf 0.15                           # lying people score lower than standing
--lying-deg 35                        # call "lying" sooner (default 45)
```

Every box prints its measured **`torso NNdeg`**, so set `--lying-deg` by lying
down, reading the number off the screen, and picking a threshold between what
you see standing and what you see lying. `no skeleton (using box)` means the
keypoints were not confident and it fell back to box shape - lower `--kp-conf`
or improve the lighting.

### Calibrating (10 minutes, do not skip)

Each box prints its measured `h/w`. Read the real numbers off your own camera
and victims, then set the thresholds:

```bash
# standing people read ~2.6-3.7 in testing; lying should read below 1.0
--stand-ratio 1.8 --sit-ratio 1.0
```

If standing people are being called "sitting", lower `--stand-ratio`. If lying
victims are being called "sitting", raise `--sit-ratio`.

### If lying victims are not detected at all

This is the known weak spot — detectors are trained mostly on upright people.

```bash
--conf 0.15          # lower the bar
--imgsz 960          # look harder, costs frame rate
--model yolov8s.pt   # bigger detector, still no training
```

### Make it escalate faster for a demo

Nobody wants to watch a 5-second timer on stage:

```bash
--severe-seconds 1.5 --critical-seconds 3.0
```

✅ **Day 2 is done when a victim on the floor reaches level 5 on screen.**

---

## Day 3 — robot, recording, report

**Serial to the ATmega** (~1 hour). **You do not need a USB-TTL adapter** — the
HC-05 you already have is a serial link from your laptop to the AVR, and the
triage byte travels the same path your tuning console already uses.

```bash
# Ubuntu: pair once, then bind a port
bluetoothctl                       # scan on / pair <MAC> / trust <MAC> / quit
sudo rfcomm bind 0 <HC-05-MAC> 1   # creates /dev/rfcomm0

python triage_inference_server.py --model yolov8n-pose.pt \
    --source http://<that-ip>:81/stream --classifier pose \
    --serial-port /dev/rfcomm0 --protocol line --line-prefix V --conf 0.25
```

Windows: pairing makes two COM ports — use the **Outgoing** one.

⚠️ **Use `--line-prefix V`.** Your firmware already parses `B`, `T`, `P`, `D`,
`R`, `C` and `U` from the tuning console, and the default prefix is `T` — a
level-4 victim would arrive as `T4` and be read as *set trim to 4*. `V` for
victim collides with nothing.

Going over the HC-05 also removes the UART contention entirely: it is no longer
competing with an adapter for PD0, it *is* the link.

On the AVR, parse a line rather than a bare digit:

```c
/* accumulate into a small buffer until '\n', then: */
if (buf[0] == 'V') {
    uint8_t level = buf[1] - '0';
    if (level >= 1 && level <= 5) eeprom_log_triage(node_id, level);
}
```

If you do have a USB-TTL adapter, §8.2b of the wiring plan covers it — but
unplug the HC-05's TXD first, since both would drive PD0.

**Capture your evidence** (do this even if the AVR link fails):

```bash
python triage_inference_server.py --model yolov8n.pt \
    --source http://<that-ip>:81/stream --posture-from-boxes \
    --no-serial --record demo.mp4 --log-events events.csv
```

`demo.mp4` and `events.csv` are your validation section. Get them recorded
**before** you start fiddling with the AVR, so a broken serial link on demo day
cannot cost you the evidence.

**Optional, only if Days 1–2 went smoothly:** flash `esp32cam_scan.ino` for the
servo sweep. Expect to fix a compile error or two. Wire the servo to GPIO 13
with **its own 5 V supply** and a common ground — never off the ESP32's rail.

---

## What to say in the report

Be straight about the architecture change. It is defensible and examiners
respect it more than an overclaim:

> Inference was moved from the ESP32-CAM to a laptop over WiFi. The ESP32's
> 520 KB of SRAM cannot host a detector, a tracker and a multi-second temporal
> window simultaneously. Severity levels 1–3 are derived from the geometry of
> the detected person's bounding box, and levels 4–5 from a stillness timer over
> tracked victims — a temporal property that no single frame can express.

State the limitations too — you will be asked:

- Box aspect ratio is a heuristic, not a trained classifier. It fails on
  partially-occluded victims, which is why boxes filling more than 60% of the
  frame are refused rather than guessed at.
- Detector recall on people lying down is lower than on people standing.
- Levels 4 and 5 require the camera to be stationary for the observation window.

---

## Fallback ladder

Work down this list; each rung is still a demo.

1. ESP32 stream + posture triage + serial to AVR ← target
2. ESP32 stream + posture triage, no AVR
3. **Laptop webcam** + posture triage — `--source 0`, works with no ESP32 at all
4. Pre-recorded clip + posture triage — `--source clip.mp4`, works with nothing

**Record rung 3 or 4 tonight as an insurance video.** If hardware dies on demo
day you still have something to show, and it costs you ten minutes now.
