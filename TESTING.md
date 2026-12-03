# Bring-up and test tools

Standalone diagnostics, one `.c` file each, all in **`testing/`**. Each is a
complete firmware on its own — they do not link against `src/`, so there is no
shared code to break:

```
make test TEST=<name>          # build <name>.hex
make test_flash TEST=<name>    # program it
```

`F_CPU` comes only from the makefile, so every tool is correct at 1 MHz or
16 MHz. Override per build: `make F_CPU=16000000UL test_flash TEST=<name>`.

The same makefile also builds the maze firmware out of `src/` — that is what a
plain `make` does. `TEST=` is what selects a single file from `testing/`
instead; `TARGET=` does **not**, it only renames the output, so
`make TARGET=pin_test flash` silently flashes the maze firmware under that name.
(`make legacy LEGACY=<name>` is kept as an alias for older notes.)

| Tool | Drives motors? | Reads sensors? | Use it to |
|---|---|---|---|
| `sensor_test` | no | yes | set the TCRT5000 array height |
| `motor_pins_test` | DC only, no PWM | no | find a dead wire or a failed H-bridge |
| `motor_test` | yes | no | confirm each motor and direction works |
| `deadband_test` | yes | no | measure and match the two wheels |
| `power_test` | yes | no | supply sag under load — corrupted telemetry |
| `vcc_blink` | yes | no | same, reported on an LED when serial can't be trusted |
| `uart_tx_test` | no | no | a dead TX path: MCU, divider, or HC-05 |
| `straight_test` | yes | no | match the wheels so the car runs straight |
| `mcu_test` | no | no | is the ATmega32A itself healthy |
| `rc_test` | yes | no | drive from the keyboard; find the straight-line trim |
| `driver_test` | DC only | no | **is the L298N healthy or damaged** |
| `full_speed` | yes | no | both wheels forward, full duty, nothing else |
| `hc05_test` | twitches | no | get an HC-05 talking, baud unknown |
| `osccal_test` | no | no | garbage serial that is not a baud or wiring fault |
| `turn_test` | yes | no | **a turn on the spot that comes out as an arc** |
| `follow` | yes | yes | the follower itself — simple black-line following |

Run them in that order. Each assumes the one before it passed.

---

## `sensor_test` — array height

Streams raw ADC for all eight channels plus a running per-channel min/max.
Slide the array between white and black tape: **`SPAN` must exceed 150 on every
channel** and the line must read `OK 8/8`. `r` resets min/max after moving the
mount.

The TCRT5000 peaks near **2.5 mm** and is out of useful range past about
**15 mm**. Mount the array **3–8 mm** above the floor.

## `motor_pins_test` — wiring and H-bridge

**No PWM anywhere.** The enable pins are plain GPIO held high, so every node is
steady DC a multimeter can read. On a PWM output a meter shows the average,
which makes a healthy channel look weak and hides the real fault.

Probe each signal in three places and the answer falls out:

| Wrong at | Cause |
|---|---|
| the ATmega pin | firmware, or a damaged pin |
| the L298N terminal | that jumper wire |
| OUT1–OUT4 | the L298N itself |

Expected on a 7.4 V pack: logic 0 V or ~5 V; driven OUT ~5.5–6 V (the L298N
drops about 2 V); the other OUT ~0 V. Both inputs low is the brake state and
produces no output at all — a flat zero in one direction means that IN line
never went high.

Keys: `1`/`2` left fwd/rev, `3`/`4` right fwd/rev, `0` off, `a`/`e` enables
alone, `q`/`w`/`r`/`t` single pins, `g` resume.

## `motor_test` — drive train

Automatic sequence: each motor alone forward and reverse, a 0–150 duty ramp,
then both together. Narrates each step over UART so expected and actual can be
compared. Applies **no minimum-PWM floor**.

If a wheel never turns or both run flat out, check the L298N's **ENA/ENB
jumpers** — the module ships with them shorted to 5 V, which ties the enables
high and makes PB3/PD5 do nothing. They must be removed for PWM.

Keys: `1`–`4`, `f`/`b`, `s`, `g`, `+`/`-`.

## `deadband_test` — matching the wheels

Two nominally identical motors never start at the same duty. Below its
deadband a motor only buzzes, and if the wheels differ the car curves at low
speed and the PID fights a constant bias.

- `d` — ramps **one wheel at a time** from 0 in steps of 2. Press any key the
  instant that wheel moves. Covers all four cases, then prints a summary with
  suggested `MIN_PWM`, `DEADBAND_LEFT` and `DEADBAND_RIGHT`.
- `c` — drives both wheels through their measured deadbands, mapping 0–255 onto
  `deadband`–255 so they break away together. Run after `d` to check.
- `t` — live trim: `+`/`-` shift the right wheel, `<`/`>` change the base. Tune
  on the floor until it runs straight.
- `p` — reprint results. `s` — stop.

Wheels must spin free for `d`. Set `BASE_SPEED` well above the reported
`MIN_PWM`, or a wheel stalls mid-correction.

**Re-run this whenever the battery pack changes.** Duty is a fraction of pack
voltage, not an absolute, so every measured number scales with it. A deadband
of 48 on a 15.9 V pack is about 96 on a 7.95 V one — carry the old figures over
and the motors look dead.

---

## `follow` — the simple follower

```
make test TEST=follow
make test_flash TEST=follow
```

Two-phase calibration, which works out each channel's **polarity by itself**
and **advances on its own** — nothing waits on a prompt you may not be able to
read:

1. Three slow blinks, then it samples plain white. Hold the array clear of the
   tape, **all eight sensors**, until the **one long blink**.
2. Sweep slowly across the line. **One short blink** each time another channel
   reaches full contrast. **Two long blinks** when all eight are done — or press
   any key to accept early, or wait out the 60 s timeout.
3. **Three long blinks**, then it drives.

### Blink vocabulary

| pattern | meaning |
|---|---|
| 3 short | powered up |
| 1 long | white reference captured |
| 1 short (during sweep) | one more channel reached full contrast |
| 2 long | calibration finished |
| 3 long | driving now |
| fast continuous | too few usable channels — not driving |
| solid / dark (while driving) | on the line / line lost |
| slow blink | stopped |
| double blink | a key was accepted |

The same information goes out over UART, so it is all readable again once the
HC-05 is.

**Wiring the LED:** PC7 through a **220–330 Ω resistor** to the LED, cathode to
GND. Do not connect PC7 to an L298N's 5 V pin — that is a regulator output, not
an indicator, and driving a GPIO into it can back-feed. A salvaged LED *with its
series resistor* is fine.

The black level is whichever sweep extreme lies further from white, so it does
not matter whether the board reads high or low over black — a detail that
differs between TCRT5000 boards and otherwise makes a follower chase white.
Channels with less than 100 counts of contrast are dropped, so a dead sensor
degrades the array rather than breaking it. The summary table prints the
detected polarity and which channels are in use.

Polarity is decided **once for the whole board by majority vote**, not per
channel — every sensor on one board shares a circuit, so they cannot genuinely
differ, and voting means one mispositioned sensor during step 1 gets outvoted
instead of inverting. An inverted channel reports "on line" over *white*, which
is a phantom line that drags the centroid to that end of the array.

Sensor positions are real millimetres from the **chassis centre**, in
`SENSOR_MM10[]`. Measure yours and edit the table — the array is usually not
centred on the chassis, and its middle gap is wider than the rest. Assuming
even spacing aims the robot a millimetre or two off centre on every loop.

### Tuning it live

No reflashing. Over the HC-05:

| key | effect |
|---|---|
| `+` / `-` | speed up / down |
| `,` / `.` | **trim** — `,` more to the LEFT wheel, `.` more to the RIGHT |
| `9` / `0` | KP down / up — how hard it corrects for being off the line |
| `7` / `8` | KD down / up — damping, cures wobble on straights |
| `m` | mirror the array left/right |
| `z` | zero the trim |
| `s` | stop / go |
| `?` | blink the settings out on the LED (while stopped) |

**Trim** is a constant left/right bias sitting on top of whatever the PID is
doing. It cancels a steady pull — a stiff caster, a heavier side, one motor
turning faster. **If the car drifts left, press `,`** (more power to the left
wheel pushes the nose back right).

It is an offset, not a ratio, because a dragging caster applies a roughly
constant sideways force. A motor *gain* mismatch would want a ratio instead —
so if the car runs straight at one speed and curves at another, that is the
difference talking, and you should retune the trim at your working speed.

**LED on PC7** carries the feedback while the HC-05 can't display: solid on the
line, dark when the line is lost, slow blink when stopped, and a double blink
acknowledging any key it accepted.

**Check the orientation first, with `m`.** If the robot steers *away* from the
line and spins off, the array is mirrored — press `m` and try again. It swaps
the calibration with it, so there is no need to recalibrate.

In order: get it moving with `+`, then raise KP with `]` until it stops cutting
corners, then back it off if it wobbles on straights and add KD with `.`. Write
the final numbers into `BASE_SPEED_INIT`, `KP_INIT` and `KD_INIT`.

A wheel that buzzes without turning means the base speed is under its loaded
deadband — the free-spinning figure from `deadband_test` always understates it.
If the robot steers away from the line on every curve, flip `A0_ON_LEFT`.

---

## `power_test` — supply sag

```
make test_flash TEST=power_test
```

**Run it with the car on the floor**, not on a box: a free-spinning wheel draws
a fraction of what a loaded one does, and the sag only appears under real load.

No multimeter needed — the ATmega32 routes its internal 1.22 V bandgap into the
ADC and measures it against AVCC, so `VCC = 1.22 × 1024 / n`. It ramps both
motors and prints VCC and the sag from idle at each step.

| Reading | Meaning |
|---|---|
| steady within ~0.1 V | power is fine, look elsewhere |
| below ~4.5 V under load | this is what corrupts your telemetry |
| below ~4.0 V | the MCU is near brown-out and may reset mid-run |

Why it matters: 8N1 serial tolerates only about **±2%** total clock error. The
internal RC oscillator is ±3% at 5.0 V and drifts further as VCC falls, so a
sagging battery walks the baud rate out of spec — clean output before the
motors run, garbage after. Corrupted *constant strings* (`base=40` arriving as
`b^Ar^E<40`) are the signature: the MCU emits them correctly and the bits are
mangled in transit.

The permanent fix is a clock that does not care about VCC — the 16 MHz crystal
the wiring plan already specifies. Absolute accuracy here is only ±10% (the
bandgap is 1.15–1.35 V across parts); the *change* under load is the reliable
part.

---

## `vcc_blink` — supply voltage on an LED

```
make test_flash TEST=vcc_blink
```

Wire an LED to **PC7 (pin 29)** through 220 Ω to GND, or change `LED_PIN`.

Use this whenever the serial output itself is suspect. An out-of-spec or
sagging VCC pulls the internal RC oscillator off frequency and corrupts UART
framing — so an instrument that reports *through* the UART is measuring itself.
This one doesn't.

- **long** flashes = whole volts
- **short** flashes = tenths
- 4 long then 8 short = 4.8 V
- a **rapid stutter first** = VCC above 5.5 V, out of spec for the ATmega32A

It reports twice with the motors off, pauses, then runs them at duty 90 and
reports twice more. Put the car on the floor for that part.

---

## Reading `readfuses`

`make readfuses` is answered by avrdude on the PC, so it stays reliable even
when the MCU's own serial output is garbage. The **low nibble of lfuse** is
CKSEL and sets the clock:

| low nibble | clock source | `F_CPU` must be |
|---|---|---|
| `1` | internal RC 1 MHz (factory default, lfuse `0xE1`) | `1000000UL` |
| `2` | internal RC 2 MHz | `2000000UL` |
| `3` | internal RC 4 MHz | `4000000UL` |
| `4` | internal RC 8 MHz | `8000000UL` |
| `A`–`F` | external crystal | crystal frequency |

If `F_CPU` in the makefile disagrees with this, every baud rate is wrong by the
same ratio and **all** serial output is garbage from the first character — not
just under load. Rebuilding with the right `F_CPU` fixes it outright.

### Brown-out detection

`lfuse` bit 6 is `BODEN`, and **unprogrammed (1) means brown-out detection is
off** — which is the factory default `0xE1`. With it off, a supply dip does not
reset the chip; it carries on executing with corrupted state, so you get
garbage on the UART and motors driven from nonsense instead of a clean restart.

```
make fuses_bod      # lfuse 0xE1 -> 0x21: BOD on at 4.0 V
```

`CKSEL` and `SPIEN` are untouched, so this cannot lock you out. Afterwards the
board **resets** instead of misbehaving when VCC drops below 4.0 V — if it
starts resetting repeatedly, that is your diagnosis, not a new fault.

---

## `clockgen` — un-bricking a chip after a bad clock fuse

```
make test_flash TEST=clockgen      # onto a WORKING ATmega32, not the dead one
```

Setting CKSEL to an external crystal that then fails to start leaves the chip
with **no clock**. ISP programming is clocked by the target's own oscillator,
so it cannot run the programming state machine, so the fuse cannot be undone.
The chip is not damaged — it is waiting for a clock that never arrives.

Feeding it one from outside fixes it. A crystal-mode CKSEL leaves XTAL1 as the
oscillator amplifier's input, and a square wave on that pin drives it happily.

`clockgen` turns a working ATmega32 into that square wave: Timer0 in CTC mode
toggling OC0 (PB3, pin 4) at F_CPU/2 — 500 kHz at 1 MHz, against an ISP clock
of about 31 kHz, so there is a wide margin.

| rescuer | → | victim |
|---|---|---|
| PB3, pin 4 | → | XTAL1, **pin 13** |
| GND | → | GND — both grounds, always |

**Take the crystal and both 22 pF capacitors off the victim first.** They load
the injected clock and can stop it reaching the pin.

The victim still needs its own VCC (10), GND (11), AVCC (30) and the USBasp on
RESET/MOSI/MISO/SCK. Then:

```
make readfuses        # answers instead of timing out
make fuses_internal   # lfuse 0x21 - back to the 1 MHz internal RC
```

Remove the clock wire afterwards.

**Why the crystal probably never started.** `hfuse 0x99` has `CKOPT`
unprogrammed, which selects the low-power oscillator amplifier. The ATmega32
datasheet recommends programming `CKOPT` for crystals above 8 MHz, and a
breadboard adds stray capacitance that a low-drive amplifier struggles with.
A 16 MHz crystal on a breadboard with `CKOPT` unprogrammed is genuinely
marginal — and the same board has already produced two pins that do not reach
their columns, so a cold contact on XTAL1, XTAL2 or a capacitor's ground leg
is at least as likely.

---

## `pin_test` — does a pin reach its breadboard column?

```
make test_flash TEST=pin_test
```

Probing a seated DIP with a meter is unreliable. Only a sliver of each pin
shows above the board, so you are as likely to be touching the plastic body as
the metal — which produces exactly the pattern of one pin passing and its
neighbour failing for no physical reason.

This drives the pin instead, so you never touch the chip. Type a port letter
and a digit — `d7`, `c1`, `a0` — and that pin is driven HIGH for two seconds
and LOW for two seconds, forever, announcing each change.

Put the meter's **black probe on GND** and the **red one anywhere in that pin's
breadboard column**. The column has four spare holes and is the thing you
actually care about.

| What the meter does | Means |
|---|---|
| Swings 0 V ↔ 5 V with the announcements | The pin reaches the column. Good. |
| Sits still | The pin does not reach the column. That is the fault. |

`PD0` and `PD1` are refused — they are the serial link you are reading this
on. Motor pins will twitch the wheels, so lift the robot before selecting
`b0`–`b3`, `d4` or `d5`.

This is also the quick way to sweep a whole port after reseating the chip:
`a0` through `a7` takes a couple of minutes and rules out a bent sensor pin,
which is worth doing for **A0** in particular — the channel that reads
permanently high and is masked in software.

---

## `imu_test` — why the MPU-6050 is silent

```
make test_flash TEST=imu_test
```

Wiring: **SCL → PC0 (pin 22), SDA → PC1 (pin 23), AD0 → GND, VCC → 5 V.**

**It repeats forever.** The report is reprinted every few seconds and the pass
number counts up, so it does not matter that a Bluetooth link takes several
seconds to come up — connect whenever you like and the next pass will arrive.
Nothing here halts silently; if you see no output at all, the program is not
running, so check that `make test_flash TEST=imu_test` actually succeeded and that
the terminal is on the right port at 9600.

The test runs in stages and each one narrows the fault, so read it top to
bottom and stop at the first thing that is wrong.

**Stage 2b reports a rise time, not a yes/no.** After driving each line low it
releases it and counts polls until it comes back up. `0-2 polls` is a normal
4.7 kΩ pull-up. A large count means the line does rise but far too slowly to
clock data — which a multimeter cannot show you, because the steady-state
voltage still reads a healthy 3.3 V. `never came back up` means no pull-up at
all.

**Read stage 2b first.** Stages 1 and 2 cannot tell a pull-up from an open
circuit — a disconnected AVR input floats and usually reads HIGH too, so
"SCL reads HIGH / SDA reads HIGH" is not evidence that either wire reaches the
module. Stage 2b is the one that settles it, and if it reports a line with no
pull-up, everything after it is meaningless: one open line breaks the bus, and
the scan will fail for that reason whatever else is true.

**1. The lines at rest.** With the TWI switched off and no pull-ups, both SCL
and SDA must read **HIGH** — an idle I²C bus sits high, held there by the
module's own pull-ups. A line reading LOW is the fault: that wire is shorted
to ground, is in the wrong hole, or the module is not pulling it up.

**2. The AVR's own pull-ups.** If a line was low in step 1 and now rises, it is
not shorted — the module simply is not pulling it up, so check its VCC or add
4.7 kΩ from that line to +5 V. If it stays low against a 20–50 kΩ pull-up,
something really is holding it to ground.

**3. The address scan.** Every address from 0x08 to 0x77 is probed and each one
that acknowledges is printed. `0x68` is the MPU-6050 with AD0 low; `0x69` means
AD0 is floating or high — tie it to GND.

If *nothing* answers, the status code after a START says which half is broken:

| Status | Means |
|---|---|
| `0xFF` | The TWI never completed a START. The bus is held low. |
| `0x08` | START worked, so the bus is fine and no chip is acknowledging. |

That second case is the common one, and it has three usual causes: **SDA and
SCL swapped**, a **bad breadboard contact**, or the module **not powered**. On
a breadboard the contact is the one to suspect first — a module pushed in at a
slight angle makes power but not signal, which looks exactly like this because
the power LED still lights.

**4 and 5.** WHO_AM_I, then a live Z-gyro reading in degrees per second. Turn
the robot and the number must move. This is also where you confirm the sign:
turning **right** should give a **negative** raw value, which `IMU_YAW_SIGN`
then flips into a positive heading.

---

## `uart_tx_test` — a dead transmit path

Use it when the MCU still **receives** (keys work) but sends nothing back. That
asymmetry is useful: the fault is somewhere in PD1 → divider → HC-05 RXD, and
those three can be told apart with a multimeter.

```
make test_flash TEST=uart_tx_test
```

**Modes.** `0` drives PD1 low as a plain pin, `1` drives it high, `q` is a 1 Hz
square wave between them; `s` streams `0x55` over the USART and `i` leaves it
idle.

`0`, `1` and `q` are the cleanest test of the divider: steady DC, no framing,
exactly 0 V and exactly VCC, so the ratio is all you are measuring.

| mode | PD1 | HC-05 RXD |
|---|---|---|
| `0` low | 0.00 V | 0.00 V |
| `1` high | 5.00 V | 3.33 V |
| `s` stream | ~2.5 V | ~1.7 V |

Driving PD1 by hand means taking it back from the USART — while `TXEN` is set
the transmitter owns the pin whatever `DDRD` says — so `TXEN` is cleared in the
pin modes and restored in the USART ones. `RXEN` stays on, so keys keep working.

The USART modes **hold** one phase until you change it — During STREAM it sends `0x55` continuously: in 8N1 that frame is
`0 1 0 1 0 1 0 1 0 1`, exactly five low bits and five high, so the line holds a
steady 50% duty and a meter reads about half the idle voltage. An idle UART
line is held high.

Hold the phase rather than letting it alternate. A multimeter that averages
over a second or more never settles on either level during an alternating test
— it shows the duty-weighted mean, which looks exactly like a pin stuck at some
intermediate voltage.

**Probe PD1 (pin 15), not the HC-05's TXD.** The module's TXD is its *output*
to the MCU: it idles at ~3.3 V constantly, which is correct and has nothing to
do with the divider. The divider sits on the module's **RXD**.

Black probe on GND:

| point | idle | streaming |
|---|---|---|
| ATmega PD1 (pin 15) | ~5.0 V | ~2.5 V |
| HC-05 RXD pin | ~3.3 V | ~1.7 V |

| result | conclusion |
|---|---|
| PD1 doesn't move | MCU isn't transmitting — firmware, or a damaged PD1 |
| PD1 moves, HC-05 RXD doesn't | the divider is open or shorted |
| both move, nothing arrives | HC-05 RX input damaged, or module in AT mode |

The HC-05's own LED is worth a glance: a slow ~2 s blink means paired and
connected, a fast blink means it isn't.

**A note on the divider.** The wiring plan puts 1 kΩ in series and 2 kΩ to GND
on the HC-05's RXD, because that pin is 3.3 V only and 5 V will damage it over
time. Get the *ratio* right as well as the connection:

| R1 (series) | R2 (to GND) | idle at RXD | |
|---|---|---|---|
| 1 kΩ | 1 kΩ | 2.50 V | marginal — sits on the threshold |
| **1 kΩ** | **2 kΩ** | **3.33 V** | correct |
| 2.2 kΩ | 3.3 kΩ | 3.00 V | also fine |

The HC-05's input threshold is about **2.31 V** (0.7 × 3.3 V CMOS). An idle UART
line must sit solidly high; at 2.5 V it rides just above threshold, so noise
dips it below, the module sees a false start bit and frames a junk byte.
Mostly-zero characters like `@` (0x40) and `^` (0x5E) arriving when nothing is
being sent are the signature of exactly that.

---

## `straight_test` — making it run straight

```
make test_flash TEST=straight_test
```

**Works with no serial output.** Keys go in over the HC-05; everything comes
back through the LED on PC7 and the car's behaviour, so a module that receives
but cannot display is enough.

### Why a ratio and not an offset

Both wheels break away at the same duty (deadbands measured equal at 48), so
what differs is the **gain above** that point — one motor turns faster per unit
of duty. The fix is proportional, applied only to the part of the drive that
actually sets speed:

```
left  = B
right = DB_RIGHT + (B - DB_RIGHT) * (1 + trim/100)
```

A flat offset would over-correct at low speed and under-correct at high.

### Measuring it

**Slow-mo video, wheels free.** Tape a marker on each tyre, press `g`, film the
run window (LED lit marks it in the same frame), count revolutions.

```
trim% = (N_left / N_right - 1) * 100
```

A wheel at 100–300 rpm gives 12–36 frames per revolution even at 60 fps, so a
marker is easy to count. 240 fps is comfortable.

**Floor drift, no video.** Chalk a straight line, press `g`, measure the sideways
offset `y` at the end over distance travelled `D`:

```
trim% = 2 * w * y / D^2 * 100        w = track width (~120 mm)
```

Drifting **left** means the right wheel is faster → trim goes **negative**.

### Keys

| key | effect |
|---|---|
| `g` | run a 4 s burst (1.5 s pause first, to start filming) |
| `+` / `-` | trim ±2% |
| `[` / `]` | base duty ∓5 / ±5 |
| `z` | zero the trim |

After every change the LED blinks the trim back: **one long flash first means
negative**, then one short flash per 2%.

Measure on blocks first — it is precise and easy to count — then confirm on the
floor, where bearing friction and weight distribution add their own asymmetry.

---

## `mcu_test` — is the chip itself healthy

```
make test_flash TEST=mcu_test
```

Exercises only what is inside the ATmega, so nothing but power and the ISP
header need be connected. **Results come out on the LED** (PC7 + 220 Ω to GND),
because the UART is one of the things under suspicion.

| LED | meaning |
|---|---|
| 3 quick flashes | code is running |
| **one long flash** | every test passed |
| N short flashes | test N failed |
| 1 Hz heartbeat after | running normally |

| # | test |
|---|---|
| 1 | RAM — walking pattern through 256 bytes |
| 2 | EEPROM — write, read back, restore the original |
| 3 | ADC — the 1.22 V bandgap must land in a plausible range |
| 4 | Timer2 — its ms tick must agree with the delay loop |
| 5 | GPIO — DDR and PORT registers hold what is written |

**Time the heartbeat with a stopwatch: 10 flashes should take 10.0 s.** That is
the only check of the *absolute* clock. Tests 4 and 5 compare the chip against
itself, and both the timer and the delay loop derive from `F_CPU`, so neither
can detect a clock running at a different speed than the firmware was built
for. If 10 flashes take ~1.2 s you are running 8× fast and every baud rate in
every program is wrong by the same factor.

---

## `hc05_test` — getting the HC-05 talking

```
make test_flash TEST=hc05_test
```

### Check the pins first

```
  pin 14 = PD0 = RXD   the MCU's INPUT.   HC-05 TXD -> here, direct.
  pin 15 = PD1 = TXD   the MCU's OUTPUT.  The DIVIDER starts here.

    pin 15 --[ R1 ]--+--> HC-05 RXD     R1 = 10k  (or 10k||10k = 5k)
                     |                  R2 = 20k  (or 10k)
                   [ R2 ]               any pair with R2 = 2 x R1 gives
                     |                  3.33 V, clearing the module's
                    GND                 ~2.31 V threshold
```

Running the divider from **pin 14** drives nothing — it is an input. And if the
module's TXD also lands there, the HC-05's own transmit is fed back into its own
receive through the divider: a loopback, which produces the odd stray character
rather than real output.

### What it does

The module's baud rate is usually the unknown, so it **sweeps** — announcing
itself at 9600, 19200, 38400, 57600 and 115200 in turn, about two seconds each,
repeating. Leave your terminal on one setting and wait; whichever line arrives
readable is the module's actual baud:

```
=== HC-05 OK AT 9600 ===
```

Anything you send is echoed **and twitches the motors**, so a twitch proves the
receive path even with nothing readable on screen. Put the car on a box.

Three twitches on reset mean the code is running.

If the sweep finds nothing at any baud, the fault is the wiring or the module,
not the speed — go back to `uart_tx_test` and measure PD1 and the HC-05's RXD
in its `0` and `1` pin modes.

---

## `rc_test` — driving straight

```
make test_flash TEST=rc_test
```

Keys: `f b l r s` to drive, `+`/`-` speed, `,`/`.` trim, `z` zero, `?` show.

### Why a plain remote-control sketch curves

Holding ENA and ENB **high as ordinary outputs** gives both wheels 100% duty.
Two DC motors are never identical — gearbox friction, brush wear and winding
resistance all differ — so one turns faster and the robot arcs. **At 100% there
is no headroom left to slow the faster one**, so no amount of code can correct
it. The enables have to be PWM.

ENA is PB3 = OC0 and ENB is PD5 = OC1A, on different timers, so both are set up
here — one per wheel.

### Finding the trim

Drive forward and press `,` or `.` until it tracks straight. Whichever key
helps is slowing the faster wheel. The trim is symmetric — one wheel loses
exactly what the other gains — so the average speed doesn't drift as you tune.

Check it in **both directions**: a trim that straightens forward should also
straighten reverse. If forward needs one sign and reverse the other, the
difference is mechanical (a rubbing wheel, a bent axle) rather than electrical,
and trimming will not fix both at once.

Carry the number you land on into `TRIM_INIT` in `follow.c`, remembering that
`follow.c`'s trim is in the opposite sense: there, **negative sends more to the
left wheel**.

---

## `turn_test` — a turn on the spot comes out as an arc

```
make test_flash TEST=turn_test
```

A robot that arcs instead of rotating has one wheel doing less than the other,
and there are only three reasons for it:

1. that wheel cannot go backwards **at all** — a wiring or bridge fault,
2. it can, but needs far more duty than forwards — the reverse deadband,
3. both wheels are fine and the floor is the problem.

Tuning cannot tell those apart, and a `REV_BOOST` value that has already hit
255 looks identical to one that is too low. This drives **one direction at a
time** and names it before it moves.

**Put the car on a box**, wheels clear, and watch the wheels rather than the
car. Then run it again on the floor: a pair that passes in the air and fails
on the ground is traction, not electronics.

Six steps, each announced, 1.2 s of movement and a pause:

```
LEFT  forward      left wheel turns forward,  right still
LEFT  reverse      left wheel turns backward, right still
RIGHT forward      right wheel turns forward, left still
RIGHT reverse      right wheel turns backward, left still
SPIN RIGHT         left forward, right backward, on the spot
SPIN LEFT          left backward, right forward, on the spot
```

### Reading it

| What you see | What it means |
|---|---|
| a wheel dead in **one** direction | that half-bridge or its IN pin |
| a wheel dead in **both** directions | its enable, its PWM pin, or a wire |
| both turn, reverse much slower | the reverse deadband — raise `REV_BOOST` |
| fine in the air, arcs on the floor | weight over one wheel, or a stuck caster |

For a wheel dead in one direction, swap that motor's two wires at the L298N. If
the dead direction follows the motor, the motor is at fault; if it stays with
the terminal, the board is. Remember that OUT1/OUT2 is driven by IN1/IN2 and
gated by **ENA**, OUT3/OUT4 by IN3/IN4 and **ENB** — a motor moved to the other
output pair without its enable moving too behaves exactly like this.

### Keys

```
+ -    duty up / down by 10
B b    reverse boost up / down by 5
space  pause / resume
1-6    hold one step
0      back to the cycle
```

Raise the duty with `+` until reverse matches forward, and carry the difference
into `REV_BOOST` in `src/config.h`.

---

## `osccal_test` — garbage serial, right baud, right wiring

```
make test_flash TEST=osccal_test
```

Only reach for this once the two cheaper explanations are out.

**First: does `F_CPU` match the fuses?** Run `make readfuses`. `lfuse 0x21` is
a 1 MHz chip, `lfuse 0x24` an 8 MHz one, and the `F_CPU` line at the top of the
makefile has to say the same thing. Out by a factor of eight, every byte is
unreadable and no terminal setting rescues it. This is the usual answer, and it
costs one command to rule out.

**Second: is the far end at the same baud?** That is what `hc05_test` sweeps
for. A module left at 38400 against a firmware at 9600 looks identical to a
clock problem from the terminal's side.

### What is left

This board has no crystal. The clock is an on-chip RC oscillator, trimmed at
the factory at 5 V and 25 °C, and free to wander a few percent from there with
supply voltage and temperature. Asynchronous serial tolerates roughly 2 percent
end to end; past that the receiver samples each bit in the wrong place and
every byte comes out wrong.

It fails in a particular way worth recognising: **steadily** wrong, not
occasionally, and **no better at a lower baud rate**, because the error is a
percentage of whatever rate you pick. Noise and a sagging supply do the
opposite — they corrupt some bytes and leave others intact.

### Reading the sweep

`OSCCAL` trims that oscillator. The program walks it across the whole range and
sends one line at every step:

```
OSCCAL=132 the quick brown fox 0123456789
```

Most of a pass is rubbish. Somewhere in it a **run** of lines comes out clean —
those are the values where the clock is close enough. Take the **middle** of
that run. An edge value works on the bench and fails as the board warms up.

The LED on PC7 flashes twice at the start of each pass, so you can see where a
pass begins even while none of the text is readable. One pass is about fifteen
seconds and it repeats forever.

Carry the number into `OSCCAL_TRIM` in `src/config.h`, where it is
applied at every boot.

`OSCCAL` moves *every* timing derived from the clock — delays, PWM frequency,
the ADC clock. That is fine: trimming it to fix the serial pulls the whole chip
back toward nominal. What is not fine is picking a value from the edge of the
readable run.

---

## `driver_test` — is the L298N healthy

```
make test_flash TEST=driver_test
```

**No PWM anywhere** — both enables are plain outputs held high, so every node
is steady DC a multimeter reads directly. On a PWM output a meter shows the
average, which makes the drop impossible to measure.

Black probe on the L298N's GND terminal:

1. **Vs** — the `+12V` screw terminal. Must be the **battery pack**, not the
   5 V logic rail.
2. **OUT** — the two output terminals of whichever channel is driving. One sits
   near Vs, the other near 0.

```
BRIDGE DROP = Vs - (higher OUT reading - lower OUT reading)
```

| drop | verdict |
|---|---|
| under ~2.0 V | healthy |
| 2–3 V | tired, or drawing heavy current |
| **over 4 V** | **damaged** — burned as heat instead of reaching the motor |

Compare the two channels. A healthy pair drops within ~0.3 V of each other; a
bigger difference is the wheel mismatch, and **no software trim recovers the
wasted power**.

Measure with the wheels free *and* on the floor — the drop grows with current,
so a driver that looks fine unloaded can still be the problem under load.

Keys: `n` next, `h` hold, `a` auto, `s` stop.

## `full_speed` — both wheels, full duty

```
make test_flash TEST=full_speed
```

168 bytes, no UART, no options. Put the car on a box; it starts after three
seconds and does not stop.

| what you see | meaning |
|---|---|
| both wheels driving the same way | wiring consistent |
| one backwards | swap that motor's two leads at the OUT terminals |
| one clearly slower | the mismatch — `driver_test` says whether it is the driver or the motor |

"Same way" means both would carry the car in the same direction. Viewed from
the side, left and right wheels spin opposite ways *as you see them*, because
you are looking at opposite faces — judge by which way the car would travel.
