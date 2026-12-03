# Autonomous Disaster Rescue Robot — Full Build & Wiring Plan
**Team:** Farhan Labib (2205071) · Md. Firoz Khan (2205081) · Md. Fardin Fuad (2205084)
**Scope:** Everything buildable now (ESP32-CAM + external EEPROM excluded, added later)

---

## 0. Master Pin Allocation Table (ATmega32A, DIP-40)

| Pin # | Name | Assigned To | Function |
|---|---|---|---|
| 40 | PA0 | TCRT5000 array A0 | ADC0 |
| 39 | PA1 | TCRT5000 array A1 | ADC1 |
| 38 | PA2 | TCRT5000 array A2 | ADC2 |
| 37 | PA3 | TCRT5000 array A3 | ADC3 |
| 36 | PA4 | TCRT5000 array A4 | ADC4 |
| 35 | PA5 | TCRT5000 array A5 | ADC5 |
| 34 | PA6 | TCRT5000 array A6 | ADC6 |
| 33 | PA7 | TCRT5000 array A7 | ADC7 |
| 1 | PB0 | L298N IN1 | Motor A direction |
| 2 | PB1 | L298N IN2 | Motor A direction |
| 3 | PB2 | L298N IN3 | Motor B direction |
| 4 | PB3 | L298N ENA | PWM (OC0) — Motor A speed |
| 5 | PB4 | TCS3200 OUT | Frequency input (poll/interrupt) |
| 6 | PB5 | ISP MOSI | Programming only |
| 7 | PB6 | ISP MISO | Programming only |
| 8 | PB7 | ISP SCK | Programming only |
| 9 | RESET | 10kΩ pull-up + ISP | — |
| 10 | VCC | 5V rail | +100nF decouple to GND |
| 11 | GND | Ground rail | — |
| 12 | XTAL2 | Crystal | 16MHz |
| 13 | XTAL1 | Crystal | 16MHz |
| 14 | PD0 | HC-05 TXD → here | UART RXD |
| 15 | PD1 | HC-05 RXD ← here (via divider) | UART TXD |
| 16 | PD2 | HC-SR04 TRIG | GPIO out |
| 17 | PD3 | HC-SR04 ECHO | INT1 in |
| 18 | PD4 | L298N IN4 | Motor B direction |
| 19 | PD5 | L298N ENB | PWM (OC1A) — Motor B speed |
| ~~20~~ | ~~PD6~~ | **DEAD — do not use** | see §0a |
| 21 | PD7 | TCS3200 S3 | GPIO out |
| 28 | PC6 | TCS3200 S2 | GPIO out — **moved here from dead pin 20** |
| 29 | PC7 | *(free)* | spare GPIO / status LED |
| 22 | PC0 | *(free)* | was reserved for I2C SCL — not needed |
| ~~23~~ | ~~PC1~~ | **DEAD — do not use** | was reserved for I2C SDA — not needed |
| 30 | AVCC | 5V rail | +100nF decouple |
| 31 | GND | Ground rail | — |
| 32 | AREF | 5V (tied to AVCC) | +100nF to GND |

**Notes:**
- Internal EEPROM (1KB, built into the chip) is used for the digital map — **no wiring needed**, it's accessed purely in firmware via `avr/eeprom.h`.
- TCS3200 `S0`/`S1` (frequency scaling) are hardwired, not MCU-controlled: `S0 → VCC`, `S1 → GND` (gives 20% scaling, plenty for color discrimination). `OE → GND` (always enabled).
- PC0/PC1 are no longer reserved: the digital map lives in the chip's own 1 KB EEPROM, so the external 24C256 and its I2C bus are not needed at all. See §0a.

---

## 0a. Dead pins: 20 (PD6) and 23 (PC1)

Two pins on this chip do not respond. Neither is fatal, and they matter very
differently.

### Pin 23 (PC1) — ignore it entirely

PC1 is the I2C `SDA` line, and it was only ever *reserved* for the external
24C256 EEPROM. **Nothing is wired to it, and nothing needs to be.** The digital
map fits in the ATmega32A's own 1 KB internal EEPROM, which needs no pins at
all — it is reached purely in firmware through `avr/eeprom.h`. Drop the 24C256
from the build and the dead pin stops being a problem. This also removes the
I2C bus, its two pull-up resistors and a whole subsystem to debug.

### Pin 20 (PD6) — this one you must reassign

PD6 was driving `S2` on the TCS3200 colour sensor, so a dead PD6 means the
colour sensor cannot select its photodiode filters and every colour reads the
same. **Move `S2` to PC6 (pin 28).** `S3` stays on PD7 (pin 21).

```
TCS3200 S2  →  ATmega pin 28 (PC6)     ← was pin 20
TCS3200 S3  →  ATmega pin 21 (PD7)     ← unchanged
```

In firmware, wherever `S2` is driven on `PORTD`/`DDRD` bit 6, change it to
`PORTC`/`DDRC` bit 6:

```c
/* was: DDRD |= (1 << PD6);   PORTD |= (1 << PD6); */
#define S2_DDR   DDRC
#define S2_PORT  PORTC
#define S2_BIT   PC6
```

### Before you rewire, spend two minutes proving the pin is really dead

A dead breadboard row looks exactly like a dead pin. With the chip powered and
nothing else connected to the pin under test:

```c
DDRD |=  (1 << PD6);    /* output */
PORTD |= (1 << PD6);    /* drive high */
```

Measure pin 20 against GND. 5 V means the pin is fine and the fault is in the
wiring; 0 V or something in between means the pin really is gone. Repeat with
`PORTD &= ~(1 << PD6)` — it should read 0 V. Move the chip to a different
breadboard row before concluding anything, since a tired row is far more common
than a damaged pin.

### If PC2–PC5 also look dead, they are not

**JTAG is enabled by default on the ATmega32A.** `PC2`–`PC5` are `TCK`, `TMS`,
`TDO` and `TDI`, and while the `JTAGEN` fuse is programmed they are owned by the
debug interface and simply will not work as GPIO — which looks identical to four
dead pins in a row. Free them in firmware by writing the `JTD` bit **twice
within four clock cycles**, which is a deliberate safety interlock:

```c
#include <avr/io.h>
MCUCSR |= (1 << JTD);
MCUCSR |= (1 << JTD);   /* yes, twice - the second write is not a typo */
```

Do this at the very top of `main()`, before touching `DDRC`. That buys back four
GPIO if you need them. (Clearing the `JTAGEN` fuse does the same thing
permanently, but a fuse mistake can brick the chip, and you do not have time for
that this week.)

---

## 1. Power Subsystem

**Parts:** 2× 18650 cells, 2-cell holder, LM2596 buck converter, breadboard

**Connections:**
1. Insert cells into holder, confirm holder's red/black leads with a multimeter (~7.4V nominal, in series).
2. Holder `+` → LM2596 `IN+`; holder `−` → LM2596 `IN−`.
3. **Before connecting anything else:** power the LM2596 alone, turn its trim pot until `OUT+`/`OUT−` reads **5.00V** on a multimeter.
4. `OUT+` → breadboard 5V rail (mark it "LOGIC 5V"). `OUT−` → breadboard GND rail.
5. Run a second pair of rails ("MOTOR PWR") straight from the battery holder (not the buck converter) — L298N handles its own regulation and motors don't need clean 5V.

**Test:** Multimeter on LOGIC 5V rail reads 5.00V ±0.1V with nothing else connected. Do not proceed until this is stable.

---

## 2. ATmega32A Minimum System

**Parts:** ATmega32A, 16MHz crystal, 2× 22pF ceramic caps, 4–5× 100nF ceramic caps, 10kΩ resistor, USBasp

**Connections:**
1. Seat the chip spanning the breadboard center gap, pin 1 marked by the notch.
2. `VCC` (pin 10) and `AVCC` (pin 30) → LOGIC 5V rail. Each gets its own 100nF cap straight to GND, leads as short as possible.
3. `GND` (pins 11, 31) → GND rail.
4. `AREF` (pin 32) → LOGIC 5V rail, plus its own 100nF cap to GND.
5. Crystal across `XTAL1`(13)/`XTAL2`(12); one 22pF cap from each XTAL pin to GND.
6. `RESET` (pin 9) → 10kΩ resistor → 5V (pull-up).
7. USBasp 6-pin ISP header → `MOSI`(PB5/6), `MISO`(PB6/7), `SCK`(PB7/8), `RESET`(9), `VCC`, `GND` — match your USBasp pinout diagram exactly, reversed wiring is the #1 cause of "device not responding."

**Test:** `avrdude -c usbasp -p m32 -v` reads the chip signature without error. Flash a blink sketch on any spare pin (e.g., PC6) with an LED + 220Ω resistor to confirm the clock and fuses are correct.

---

## 3. Chassis + Motor Driver (L298N)

**Parts:** Chassis, 2× N20 motors + wheels, caster wheel, L298N module, jumper wires

**Connections:**
1. Mount motors, wheels, caster wheel to chassis per your mockup (front sensors, rear/side drive wheels + front or rear caster for balance).
2. Motor A leads → L298N `OUT1`/`OUT2`. Motor B leads → `OUT3`/`OUT4`.
3. L298N `+12V` (motor power in) → MOTOR PWR rail. `GND` → common ground (tie MOTOR PWR ground and LOGIC 5V ground together — **shared ground is mandatory** or nothing will work).
4. L298N `5V` output pin: if the module has an onboard regulator jumper, you can leave it — but since you already have clean 5V from the LM2596, it's safer to remove that jumper and instead feed the L298N logic `5V` pin directly from your LOGIC 5V rail.
5. `IN1`→PB0, `IN2`→PB1, `IN3`→PB2, `IN4`→PD4, `ENA`→PB3, `ENB`→PD5.

**Test:** Flash firmware that sets IN1/IN2 for forward, ramps ENA duty 0→255. Motor A should spin up smoothly. Repeat for Motor B. Confirm both spin the correct physical direction (swap OUT1/OUT2 leads if reversed — easier than re-flashing).

---

## 4. TCRT5000 8-Channel Sensor Array Board

**Parts:** Pre-assembled TCRT5000 8-channel array board (labeled A0–A7, with onboard resistors already fitted — no extra components needed)

**Connections:**
1. Red lead → LOGIC 5V. Black lead → GND rail.
2. Header pins `A0`–`A7` → `PA0`–`PA7` in order (8 jumper wires from the header to the breadboard).

**Test:** Print raw ADC values (0–1023) for all 8 channels over serial while sliding the board over black tape on white background. You should see a clear, consistent swing on each channel as it crosses the line. Record min/max per channel for calibration — note the direction of the swing (some TCRT5000 boards read *higher* voltage over white/reflective and *lower* over black, others are wired the opposite way), so don't assume polarity, just log actual values and calibrate from what you see.

---

## 5. TCS3200 Color Sensor + HC-SR04 Ultrasonic

**TCS3200 connections:**
1. `VCC`→5V, `GND`→GND.
2. `S0`→5V, `S1`→GND (fixed 20% frequency scaling).
3. `S2`→PD6, `S3`→PD7, `OUT`→PB4, `OE`→GND.

**HC-SR04 connections:**
1. `VCC`→5V, `GND`→GND.
2. `TRIG`→PD2, `ECHO`→PD3.
3. **Caution:** HC-SR04 echo pulse can hit 5V, which is fine for the ATmega32A (5V logic) — no divider needed here, unlike with 3.3V boards.

**Test — TCS3200:** Log the pulse frequency on `OUT` while cycling `S2`/`S3` through the four filter states (red/green/blue/clear) over red, green, and yellow tape swatches. Record frequency ranges per color to set your classification thresholds.

**Test — HC-SR04:** Send a 10µs trigger pulse, measure echo high-time, convert to distance (`cm = pulse_us / 58`). Verify against a tape measure at 10cm, 30cm, 100cm.

---

## 6. HC-05 Bluetooth

**Connections:**
1. `VCC`→5V, `GND`→GND.
2. `TXD` (module) → `PD0`/RXD (chip) — direct connection is fine, 3.3V output is above the ATmega32A's logic-high threshold.
3. `RXD` (module) → `PD1`/TXD (chip) **through a voltage divider** (e.g., 1kΩ in series + 2kΩ to GND at the module's RXD pin) — the module's RX is 3.3V-only and 5V direct will damage it over time.

**Test:** Pair with a phone Bluetooth terminal app. Send `AT` in AT-mode (hold the module's button while powering it if your board supports it) and confirm `OK` response. Then flash firmware that streams a heartbeat string and confirm it appears on the phone.

---

## 7. Internal EEPROM + DFS Integration

No wiring — pure firmware:
1. Define a fixed-size struct per maze node (position, visited flag, road-quality byte, blocked-direction flags). Keep it small; 1KB total budget.
2. Write/read test: store 5 dummy nodes, power-cycle the board, read them back, confirm data survived.
3. Wire the DFS exploration algorithm to write a node record each time a new junction is discovered, and to consult stored records before re-exploring a visited node.
4. Merge everything: line-following (Section 4) → color-based speed tiers (Section 5) → obstacle-stop/reroute (Section 5) → DFS + EEPROM logging (this section) → HC-05 telemetry (Section 6) into one control loop.

**Test:** Full maze run, repeated 3–5 times for consistency. Confirm the EEPROM map read-back after a run matches the actual maze layout, and that a second run doesn't get stuck re-exploring dead ends.

---

## Build Order Summary

1. Power subsystem → verify 5.00V
2. ATmega32A minimum system → verify blink works
3. Chassis + L298N → verify both motors spin correctly
4. TCRT5000 array board → verify line detection + calibration
5. TCS3200 + HC-SR04 → verify color reads + distance reads
6. HC-05 → verify pairing + telemetry
7. Internal EEPROM + DFS → verify full maze run

Each numbered section should be tested **in isolation** before moving to the next — don't wire two untested subsystems together at once, since it makes debugging much harder to isolate.

---

## 8. ESP32-CAM — camera, power, and the link to the ATmega

The ESP32-CAM does **not** run the triage model. It streams MJPEG over WiFi to a
laptop, the laptop runs detection and the stillness timer, and a single ASCII
byte (`'0'`–`'5'`) comes back to the ATmega32A. See `triage/QUICKSTART_3DAY.md`.

That changes the wiring: **the byte arrives from the laptop, not from the
ESP32-CAM.** Wire **Option A (§8.2)** — it is three wires and it is what the
three-day plan uses. **Option B (§8.3)** is the full ESP32-to-AVR link, written
out step by step, for when the camera must talk to the AVR with no laptop in the
loop; it needs one resistor divider, because the ESP32 is not 5 V tolerant.

### 8.1 Power — read this first

The ESP32-CAM browns out at the slightest voltage dip, and a brownout during
camera init looks like a dead board.

```
LM2596 OUT+ (5.00 V) ──┬── ESP32-CAM-MB  5V pin
                       └── 470 µF electrolytic ── GND      ← at the board
LM2596 OUT− ───────────── ESP32-CAM-MB  GND ── common GND rail
```

- Feed the **MB baseboard's 5V pin**, not the ESP32-CAM's 3.3V pin. The MB has
  the regulator; bypassing it will destroy the module.
- Budget **500 mA peaks** while WiFi transmits. If the buck converter is already
  carrying the logic rail, measure it under load before trusting it.
- **Do not share the motor rail.** L298N switching spikes reach the ESP32 as
  brownouts, and the camera dies mid-run for no visible reason.
- The MB's USB socket can power the board on its own while you are on the bench.
  Powering from USB *and* the 5V pin at once is fine on most MB revisions, but
  there is no reason to risk it — pick one.

**No 470 µF capacitor? Use a USB power bank instead.** A phone power bank into
the MB's USB socket is a stiff 5 V supply that already contains its own bulk
capacitance and can deliver amps — it does the capacitor's job and the buck
converter's job at once, and it isolates the camera from the motor rail
completely. On a moving robot this is often the *better* answer, not the
compromise: strap a small power bank to the chassis and the ESP32-CAM stops
sharing a supply with anything that switches.

Other substitutes, best first:

| Instead of 470 µF | Works? |
|---|---|
| USB power bank on the MB's USB socket | **Best.** No capacitor needed at all |
| Laptop USB port / powered USB hub | Good on the bench, tethered |
| Several smaller electrolytics in parallel (4 × 100 µF = 400 µF) | Fine — capacitance in parallel adds |
| A single 100 µF or 220 µF | Helps. Much better than nothing |
| Nothing, on a good stiff 5 V supply with short wires | Often works. If you get random reboots, this is why |
| The 100 nF ceramics you already have | **No.** They handle nanosecond noise, not the millisecond current surge of a WiFi transmit |

Running without the bulk capacitor is not damaging — the failure mode is a
brownout reset, which is annoying rather than destructive. Try it; if the board
reboots when the camera starts streaming, you have found your answer.
- **Common ground is not optional.** ESP32 GND and ATmega GND must be the same
  rail or serial data is nonsense even with everything else correct.

> Random reboots, `Brownout detector was triggered`, or `camera init failed
> 0x20001` are all one fault: power. Never "fix" it by disabling the brownout
> detector — that replaces an honest reboot with silent frame corruption.

### 8.2 Option A — laptop → ATmega32A (what the 3-day plan uses)

The ESP32-CAM needs only power and WiFi. The triage byte reaches the AVR from
the laptop. There are three ways to carry it, and **the first needs no parts you
do not already have.**

#### 8.2a Over the HC-05 — no adapter required ← use this

You already have a serial link from your laptop to the ATmega: the HC-05. It is
wired to PD0/PD1, you have already used it to send `B90` and `P150` from the
tuning console, and the triage byte travels the same path.

```
Laptop ──Bluetooth──► HC-05 ──TXD──► ATmega pin 14 (PD0/RXD)
                      (already wired, §6)
```

Nothing to build. Pair the module, then point the script at the serial port
Bluetooth creates:

```bash
# Ubuntu: pair once, then bind a serial port to it
bluetoothctl                       # scan on / pair <MAC> / trust <MAC> / quit
sudo rfcomm bind 0 <HC-05-MAC> 1   # creates /dev/rfcomm0

python triage_inference_server.py --model yolov8n-pose.pt \
    --source http://<esp32-ip>:81/stream --classifier pose \
    --serial-port /dev/rfcomm0 --protocol line --line-prefix V
```

On Windows, pairing creates two COM ports — use the **Outgoing** one, exactly as
the tuning console's own note says.

**This also removes the UART contention.** The HC-05 is no longer competing with
a second adapter for PD0; it *is* the link. One device, one wire, no conflict.

> **Pick a command letter that is free.** Your firmware already parses `B`, `T`,
> `P`, `D`, `R`, `C` and `U` from the tuning console. The default
> `--protocol line` prefix is `T`, so a level-4 victim would arrive as `T4` and
> be read as *set trim to 4*. Use `--line-prefix V` (for victim), which nothing
> else claims. With `--protocol byte` the AVR receives a bare `'0'`–`'5'`, which
> is fine only if your parser ignores digits that arrive without a letter first.

#### 8.2b With a USB-TTL adapter, if you have one

```
USB-TTL TXD ──► ATmega pin 14 (PD0/RXD)
USB-TTL GND ──► common GND rail
```

Only TXD is needed — the AVR receives, it does not reply. A 3.3 V adapter
usually drives a 5 V AVR input directly; a 5 V adapter needs the 1 kΩ/2 kΩ
divider from §8.3.3. Do **not** feed the adapter's VCC into your 5 V rail.

Here the HC-05 and the adapter both drive PD0, so unplug the HC-05's TXD first.

#### 8.2c The ESP32-CAM-MB is a USB-TTL adapter

If you ever need one and have no adapter: **slide the ESP32-CAM module off the
MB baseboard.** What remains is a CH340 USB-serial chip with its TX and RX on
the header pins the module was sitting in — `U0T` is the MB's transmit. Wire
`U0T` → ATmega pin 14, share grounds, and it behaves as a 3.3 V USB-TTL adapter.

You then need to power the ESP32-CAM another way while its baseboard is busy —
5 V and GND straight to the module's own `5V`/`GND` pins (§8.1).

### 8.3 Option B — ESP32-CAM ↔ ATmega32A directly, in detail

Use this when the camera must talk to the AVR without a laptop in the loop —
the flow the proposal describes, where the ATmega says "I have arrived" and the
camera answers with a result.

**The ESP32 runs at 3.3 V and its GPIO pins are NOT 5 V tolerant.** Wiring the
ATmega's TX straight to an ESP32 input will damage the pin, sometimes
immediately and sometimes a week later. One resistor pair prevents this. Do not
skip it.

---

#### 8.3.1 Pick the right pins first — do not use U0R/U0T

Most guides tell you to use `U0R`/`U0T`. Don't. Those are UART0, the pins the
USB-serial on your MB baseboard uses to flash the board, and sharing them costs
you two things you will want every single time something goes wrong:

- You must **unplug both wires before every upload**, or the MB's USB-serial and
  the ATmega both drive the line and the upload fails with a confusing error.
- You lose the Serial Monitor, because your debug prints go down the same wire
  into the AVR, which sees them as garbage commands.

The ESP32 can put a second hardware UART on almost any pin. Use **UART1 on
GPIO 14 and GPIO 15**, and UART0 stays free for flashing and for watching the
link on the Serial Monitor while it runs.

| ESP32 pin | Role | Why this pin |
|---|---|---|
| `IO14` | UART1 **TX** → AVR RXD | SD-card pin, free while no SD card is used; not a strapping pin |
| `IO15` | UART1 **RX** ← AVR TXD | same; it is a strapping pin but only matters if held LOW at reset, and an idle UART line sits HIGH |
| `U0R` / `U0T` | **leave alone** | flashing + Serial Monitor |

> **Never use `IO12` for this.** It is the flash-voltage strapping pin and must
> be LOW at boot — a UART line idling HIGH on it stops the board booting at all.
>
> If you also wire the servo (§8.4) it takes `IO13`, which does not clash.

---

#### 8.3.2 Parts

| Qty | Part | Purpose |
|---|---|---|
| 1 | 1 kΩ resistor | series leg of the divider |
| 1 | 2 kΩ resistor (or 1.8 kΩ) | lower leg of the divider |
| 3 | jumper wires | TX, RX, GND |
| — | breadboard | you already have it |

No 2 kΩ? Two 1 kΩ in series is 2 kΩ. The table in §8.3.3 lists other pairs that
work.

---

#### 8.3.3 Only one of the two directions needs the divider

The two directions are not symmetrical, and understanding why saves you from
"protecting" the wrong one.

**Direction A — ATmega (5 V) → ESP32 (3.3 V): divider REQUIRED.**
A 5 V logic high into a 3.3 V input exceeds its absolute maximum rating.

```
   ATmega pin 15 (PD1/TXD) ──[ 1 kΩ ]──┬──► ESP32 IO15  (UART1 RX)
                                        │
                                     [ 2 kΩ ]
                                        │
                                       GND rail
```

5 V × 2 kΩ/(1 kΩ + 2 kΩ) = **3.33 V** at the ESP32 pin. Draws 1.67 mA from the
AVR pin, against a 20 mA limit — comfortable.

Other pairs, if that is not what is in your kit:

| Series (R1) | To GND (R2) | Voltage at ESP32 |
|---|---|---|
| 1 kΩ | 2 kΩ | **3.33 V** ← use this |
| 1 kΩ | 1.8 kΩ | 3.21 V |
| 1.5 kΩ | 3.3 kΩ | 3.44 V |
| 10 kΩ | 20 kΩ | 3.33 V (higher impedance, still fine at 9600) |
| 2.2 kΩ | 3.3 kΩ | 3.00 V — right at the edge, prefer another pair |

Ignore anyone who says a resistor divider is "too slow" for serial. The divider's
output impedance is 667 Ω, which with ~20 pF of pin capacitance gives a ~13 ns
edge. One bit at 9600 baud lasts 104 µs — the edge is roughly **780× shorter
than a bit**. It is irrelevant here.

**Direction B — ESP32 (3.3 V) → ATmega (5 V): connect directly.**

```
   ESP32 IO14 (UART1 TX) ──────────────► ATmega pin 14 (PD0/RXD)
```

The ATmega32A reads any input above 0.6 × VCC as a logic high, which at 5 V is
**3.00 V**. The ESP32 drives about 3.3 V, so there is roughly 0.3 V of margin
and it works.

Be aware this is **not guaranteed by the datasheets**: the ESP32's specified
worst-case output high is 0.8 × 3.3 V = 2.64 V, which is below the AVR's 3.00 V
threshold. In practice, lightly loaded, it sits near 3.3 V and is reliable — and
it is what almost every ESP32-to-AVR project does. If this one link proves
flaky while everything else checks out, that margin is the reason; a proper
bidirectional level-shifter module (you have one) removes the doubt on both
directions at once.

**Common ground is not optional.** Serial signalling is a voltage measured
against ground. Without a shared ground reference the two chips disagree about
what 0 V is and you receive convincing-looking garbage even when every other
part of this is perfect.

---

#### 8.3.4 Build it, one wire at a time

Power off both boards. Build in this order — ground first, then the safe
direction, then the one with the divider.

**Step 1 — common ground.** ESP32-CAM `GND` (any of them) → the breadboard GND
rail that the ATmega's pins 11 and 31 already sit on. Not a separate rail.
*Check: continuity beeps between an ESP32 GND pin and ATmega pin 11.*

**Step 2 — the direct direction.** ESP32 `IO14` → ATmega **pin 14** (PD0/RXD).
One wire, no components.

**Step 3 — build the divider on the breadboard, ESP32 end still unplugged.**

1. Pick an empty 5-hole row, call it **row A**. Put one leg of the **1 kΩ** in
   row A; run a jumper from ATmega **pin 15** (PD1/TXD) to row A.
2. The 1 kΩ's other leg goes into another empty row, **row B**.
3. The **2 kΩ** bridges row B to the **GND rail**.
4. Row B is now the 3.3 V tap. Leave it unconnected for the moment.

```
  ATmega pin 15 ──── row A ──[1 kΩ]── row B ──[2 kΩ]──── GND rail
                                        │
                                        └──► (to ESP32 IO15, step 5)
```

Both resistors must straddle the breadboard's centre channel or sit in separate
rows — two legs in the same 5-hole row are shorted together, and the divider
becomes a plain wire that puts the full 5 V on your ESP32.

**Step 4 — measure before you connect the ESP32. This is the whole point.**

Power the ATmega only, ESP32 still unplugged.

| Set PD1 | Measure row B to GND | Expect |
|---|---|---|
| high (`PORTD \|= (1<<PD1)`, TX disabled) | DC volts | **3.2–3.4 V** |
| low (`PORTD &= ~(1<<PD1)`) | DC volts | **< 0.2 V** |

Anything near 5 V means the divider is not doing its job — a resistor leg is in
the wrong row, or the two are in the same row. **Fix it before the ESP32 goes
anywhere near this.** Reading 0 V in both states usually means the 2 kΩ is
shorting row B straight to ground, i.e. both its legs share a row.

**Step 5 — connect the ESP32.** Row B → ESP32 `IO15`. Power up.

---

#### 8.3.5 Firmware, both ends

**ESP32 side** — UART1 on the chosen pins, UART0 left for the Serial Monitor:

```cpp
#include <HardwareSerial.h>

HardwareSerial AvrLink(1);          /* UART1 - separate from the USB port */

#define AVR_RX_PIN 15               /* ESP32 listens here  <- AVR pin 15 via divider */
#define AVR_TX_PIN 14               /* ESP32 speaks here   -> AVR pin 14 direct      */
#define AVR_BAUD   9600             /* must match the AVR firmware in this repo      */

void setup() {
  Serial.begin(115200);                                   /* USB, for you */
  AvrLink.begin(AVR_BAUD, SERIAL_8N1, AVR_RX_PIN, AVR_TX_PIN);
  Serial.println("UART1 to the ATmega is up");
}

void loop() {
  while (AvrLink.available()) {
    char c = AvrLink.read();
    Serial.printf("from AVR: '%c' (0x%02X)\n", c, c);     /* watch it on USB */
    if (c == 'T') {                                       /* arrival trigger */
      AvrLink.write('D');                                 /* ... reply       */
    }
  }
}
```

**ATmega side** — the UART is already initialised at 9600 8N1 in this repo (see
`uart_tx_test.c`). Receiving is non-blocking:

```c
/* poll this from the main loop - never block waiting for a byte */
if (UCSRA & (1 << RXC)) {
    uint8_t code = UDR;
    if (code >= '1' && code <= '5') {
        eeprom_log_triage(node_id, code - '0');   /* severity 1..5 */
    }
}

/* and to trigger the camera on arrival */
uart_putc('T');
```

Both ends must agree on **9600 8N1**. A baud mismatch does not fail cleanly —
it delivers plausible-looking wrong characters, which is the single most
common cause of "it's wired right but the data is nonsense".

---

#### 8.3.6 The HC-05 is on these same two pins

> **Superseded by §9.** The wireless build does not wire the ESP32 to the
> ATmega at all, so none of the contention below applies. Read §9 first and
> come back here only if you are deliberately building the wired version.

The ATmega32A has **one** hardware UART, and your HC-05 already occupies it —
PD0 and PD1 are now wanted by two devices at once. Two transmitters driving one
receive line produce garbage, and nothing about it looks like a wiring fault.

Pick one:

| Approach | What to do | Cost |
|---|---|---|
| **Unplug while testing** ← do this now | Pull the HC-05's TXD wire off PD0 while bringing up the camera link | No telemetry during the test. Fine — the ESP32's USB Serial Monitor shows you the link |
| **Time-multiplex** | HC-05 during the maze run; switch to the camera only at the destination, as the proposal describes | Firmware work, and only one can talk at a time |
| **Software UART** | Bit-bang a second serial port on two free pins for the HC-05 | Most robust; costs a library and some timing care |

Only the HC-05's **TXD** conflicts for receiving. Both devices can listen to
PD1 simultaneously without harm — it is the shared *receive* line PD0 that
cannot have two drivers.

---

#### 8.3.7 Prove the link before you trust it

The advantage of UART1 is that you can watch the link while it runs.

1. Flash the ESP32 sketch above. Open the Serial Monitor at **115200**.
2. Have the AVR send `'T'` once a second.
3. The monitor should print `from AVR: 'T' (0x54)` once a second. **Direction A
   works.**
4. The ESP32 replies `'D'`. On the AVR, toggle an LED on PC7 when a byte
   arrives — it should blink in step. **Direction B works.**

If step 3 prints nothing, the fault is in the divider or the ground. If it
prints the wrong characters at a steady rate, it is the baud rate.

---

#### 8.3.8 When it will not work

| Symptom | Likely cause |
|---|---|
| Nothing arrives at the ESP32 | Divider wired wrong, or no common ground. Redo §8.3.4 step 4 |
| Steady stream of wrong characters | Baud mismatch — confirm 9600 both ends |
| Characters only when you touch the wire | Floating line: a wire is not actually seated, or ground is missing |
| Worked, then the ESP32 pin died | 5 V reached `IO15` — the divider was bypassed or built in one row |
| ESP32 will not boot with the AVR connected | A UART line is on `IO12`. Move it to `IO14`/`IO15` |
| Upload fails while the AVR is wired | You used `U0R`/`U0T` after all — move to UART1 as above |
| Garbage on the HC-05 too | Both devices are driving PD0. §8.3.6 |

### 8.4 Servo (optional — do this last)

> **A 360° "SG90" is a different animal.** A continuous-rotation servo takes a
> **speed**, not a position — there is no angle to command and none to hold.
> Set `SERVO_CONTINUOUS 1` at the top of `esp32cam_ap.ino`; the sketch then
> drives it in microseconds and bounds the sweep by time instead of by angle.
>
> Getting it wrong is not cosmetic: the positional code would ramp the *speed*
> as its notional angle climbed, and "hold" would freeze it at whatever speed
> it had reached — the camera would spin forever and never once be still, which
> takes levels 4 and 5 with it.
>
> **Thirty-second test:** command `0`, then `90`, then `180`. A positional servo
> moves to three distinct places and stops at each. A continuous one spins one
> way, stops near 90, then spins the other.
>
> If the camera creeps while held, trim `SERVO_STOP_US` (nominal 1500) by a few
> microseconds until it sits dead still — few of them stop exactly at neutral,
> and a creeping camera never confirms a level 5.

```
Servo signal (orange) → ESP32-CAM GPIO 13
Servo V+     (red)    → SEPARATE 5 V supply      ← never the ESP32's rail
Servo GND    (brown)  → that supply's GND AND the common GND rail
                        + 470–1000 µF across the servo supply at the servo
```

**No capacitor and no second supply? Leave the servo off.** It is optional and
it is the last thing on the build order for a reason. A servo sharing a rail
with the ESP32, with no bulk capacitance to absorb its start-up surge, is the
single most reliable way to make a working camera stop working. A second USB
power bank for the servo is the cheapest fix if you want it; otherwise rotate
the whole robot instead and keep the camera fixed.

**GPIO 13 specifically.** The camera occupies most of the ESP32's pins; GPIO
12–15 are the SD-card pins and are free while no SD card is used. Of those, 13
and 14 are safe. **GPIO 12 is a strapping pin and a servo lead on it can stop
the board booting at all**; GPIO 0, 2 and 15 also affect boot mode.

### 8.5 Bring-up order

Each step ends in something you can see. Do not skip ahead.

| # | Do | Confirmed when |
|---|---|---|
| 1 | Power the MB from USB only, no other wiring | Serial Monitor at **115200** prints boot text |
| 2 | Flash `CameraWebServer` (see the quickstart) | It prints an IP address |
| 3 | Browse to `http://<ip>:81/stream` | Live video in the browser |
| 4 | Move to the 5 V rail, common ground, USB out | Stream survives 5 minutes |
| 5 | Add the USB-TTL adapter to PD0 (§8.2) | AVR logs bytes |
| 6 | Add the servo (§8.4) | Sweeps and pauses ~6.5 s per step |
| 7 | *(optional)* direct ESP32↔AVR link (§8.3) | Serial Monitor prints the AVR's bytes |

### 8.6 When it will not work

| Symptom | Cause |
|---|---|
| Reboot loop; `Brownout detector was triggered` | Power. §8.1. |
| `camera init failed 0x20001` | Ribbon cable not seated — unlatch, reseat, relatch |
| Upload fails `Failed to connect` | Board is not in download mode. Hold **BOOT/IO0** while it prints `Connecting....`, or — if there is no BOOT button — **jumper `IO0` to the adjacent `GND`**, press RST, upload, then remove the jumper. If you wired the AVR to `U0R`/`U0T` instead of UART1, unplug both — see §8.3.1 |
| Upload succeeds but the sketch never runs | The `IO0`–`GND` jumper is still fitted — remove it and press RST |
| No `/dev/ttyUSB*` at all | On Linux the CH340 driver (`ch341`) is in the kernel — nothing to install. A missing port means a charge-only USB cable (no data lines), or `brltty` claiming the device: `sudo systemctl mask brltty-udev.service` |
| Stream opens then freezes | WiFi power saving or weak signal — move the router closer |
| AVR receives garbage | Baud mismatch, no common ground, or the HC-05 is still driving PD0 |
| Board boots only with the servo unplugged | Servo signal is on a strapping pin — move it to GPIO 13 |

---

## 9. Wireless link — the ESP32-CAM never touches the ATmega

**This supersedes §8.3.6 and the UART wiring in §8.3.** If you are building the
wireless version, do not wire the ESP32 to the ATmega at all.

### 9.1 Why

Two problems that both vanish at once:

1. **The camera rotates.** The ESP32-CAM rides the pan servo's horn. Every wire
   to it crosses a rotating joint and winds up.
2. **The ATmega has one UART.** The HC-05 already uses it. Putting the ESP32 on
   the same two pins means giving up the tuning console, and was the source of
   §8.3.6's whole contention problem.

The laptop already talks to both boards, over two radios that do not interfere
— Bluetooth to the HC-05, WiFi to the ESP32. So let it carry the message:

```
ATmega ──HC-05 (Bluetooth)──► laptop ──WiFi──► ESP32-CAM (on the servo)
```

`triage/robot_bridge.py` listens for the firmware's own `FINISH REACHED`
(`working-lfr/src/main.c:807`) and calls `/scan?cmd=sweep` on the camera.
Nothing is added to the AVR side.

### 9.2 What stays exactly as it was

**The HC-05 does not change.** Keep §6 as built:

| HC-05 | ATmega32A | Note |
|---|---|---|
| `VCC` | 5 V | |
| `GND` | GND | |
| `TXD` | pin 14 (PD0/RXD) | direct; 3.3 V clears the threshold |
| `RXD` | pin 15 (PD1/TXD) | **via divider** — 1 kΩ series + 2 kΩ to GND |

### 9.3 What to REMOVE

If you wired §8.3, take these off. They are now wrong, not merely unnecessary —
leaving the ESP32 on PD0 puts two drivers on the ATmega's receive line.

| Remove | Was |
|---|---|
| ESP32 `GPIO14` → ATmega pin 14 | ESP32 → AVR serial |
| ATmega pin 15 → divider → ESP32 `GPIO15` | AVR → ESP32 serial |
| The 10 kΩ divider feeding GPIO15 | no longer in the circuit |

### 9.4 What the ESP32-CAM keeps

Only power and the servo:

```
USB power bank ──► ESP32-CAM-MB  USB socket        (see §8.1)
ESP32 GPIO13   ──► servo SIGNAL  (orange/white)
ESP32 5V / GND ──► servo V+ / GND                  (or its own supply, see below)
```

**With the power bank feeding the MB and nothing else connected, the ESP32
shares no ground with the robot at all.** That is the point: no ground loop, no
motor noise, and nothing to get wrong.

The servo is the one exception — it needs a common ground with whatever drives
its signal pin. Power it from the ESP32 side, not the robot's rail, and that
common ground is the ESP32's own.

> An SG90 pulls ~700 mA when stalled. If the camera browns out when the servo
> starts, give the servo its own supply and join **only the grounds** to the
> ESP32.

### 9.5 The wires still wind up

The servo body is bolted to the chassis and the camera turns on its horn, so
the servo lead crosses the rotating joint. A true 360° survey twists it one
full turn every time.

The sketch therefore defaults to **out and back**:

```c
#define SWEEP_RETURN  1     // travel out for half the survey, then return
```

Same arc covered, net rotation zero, wires never accumulate twist. Set it to
`0` for a real 360° **only** if nothing crosses the joint — camera and its
supply both riding the horn, or a slip ring.

### 9.6 Bring-up

```bash
bluetoothctl                     # scan on / pair / trust, PIN 1234
sudo rfcomm bind 0 <MAC> 1       # -> /dev/rfcomm0
```

Join `ESP32-CAM-ROBOT` over WiFi — Bluetooth keeps working while you are on it.

```bash
python triage/robot_bridge.py --port /dev/rfcomm0 --send-keys
```

You should see the ATmega's console echoed. Type `?` and its settings come
back: that is the HC-05 link proven. Then when the robot reaches the goal, the
bridge starts the camera's survey by itself.

| Symptom | Cause |
|---|---|
| `could not open /dev/rfcomm0` | not paired, or not in the `dialout` group |
| Console echoes but `?` gets nothing | HC-05 TXD is not on PD0, or baud is not 9600 |
| `the ESP32 did not answer` | the laptop dropped off `ESP32-CAM-ROBOT` |
| Survey never starts | the firmware never printed `FINISH REACHED` — check with `--send-keys` |

---

## Addendum: external 24C256 EEPROM (not used)

The external I2C EEPROM has been **dropped from the build**. The digital map
fits in the ATmega32A's internal 1 KB EEPROM, which needs no pins, no pull-ups
and no I2C driver. This also sidesteps the dead PC1 (pin 23), which was the
`SDA` line. If you ever do add one, it would need `SDA`→PC1 and `SCL`→PC0 with
4.7 kΩ pull-ups to 5 V — but PC1 is dead on this chip, so it would have to be
bit-banged on two other free pins instead.
