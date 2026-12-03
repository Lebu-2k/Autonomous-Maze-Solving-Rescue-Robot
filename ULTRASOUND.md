# HC-SR04 obstacle detection

An ultrasonic ranger looking forward along the corridor. When something is
within **6 cm** the robot stops, waits **3 s**, and looks again: gone, it
carries on; still there, it runs **the dead-end logic** — the same about-turn
and the same `B` in the path string that a walled-off corridor already got.

Added on top of the `working-lfr` firmware, which is otherwise untouched.

---

## 1. Why

The line says where the floor goes. It says nothing about whether the corridor
is walled off, and until now nothing on the robot did: the only forward-looking
sensor was the array, 75 mm ahead of the axis and aimed at the floor. A blocked
corridor was discovered by the line running out — and not at all if the tape
carried on under the obstruction, in which case the robot drove into it.

This follows the convention in §15 of the README: **prefer a sensor that answers
the question over arithmetic that estimates it.** "Is there something solid in
front of me" is now measured, not inferred.

---

## 2. Wiring

The HC-SR04 is a 5 V part and the ATmega32A runs at 5 V, so `ECHO` needs no
divider — unlike the ESP32 link, where the divider is not optional.

```
HC-SR04 VCC  ───────────────► +5 V rail   (100 nF at the module's own pins)
HC-SR04 GND  ───────────────► GND
HC-SR04 TRIG ───────────────► ATmega PC3, DIP pin 25
HC-SR04 ECHO ───────────────► ATmega PD3, DIP pin 17
```

**Why those two pins.**

| Pin | Role | Why |
|---|---|---|
| **PD3** (17) | `ECHO` | Free, and **not** a JTAG pin, so the timing-critical input does not depend on a fuse setting. §2.1 of the README lists PD2, PD3, PD6, PD7 as PORTD's free pins; PD2 is the right side sensor, PD6 is the software-I²C SDA, PD7 is dead. |
| **PC3** (25) | `TRIG` | Free only because `hfuse 0xD9` disabled JTAG. `TRIG` can afford that: lose it and the module simply never answers, which the firmware reports. |

**Three dead pins on this chip, not two.** `PC1 (23)` and `PD7 (21)` were
already known. **`PC2 (24)` is dead too** — measured on the bench, same fault:
it does not reach its breadboard column. `TRIG` was originally written for PC2
and had to move to PC3 because of it.

So check a pin with `make test_flash TEST=pin_test` on `main` **before** wiring to
it. `PC4 (26)`, `PC5 (27)` and `PC7 (29)` are the remaining candidates — PC7
being free because the status LED was never fitted. If JTAG is ever re-enabled,
PC3 dies along with PC2–PC5 and `TRIG` has to move to PC7.

**Mounting.** Level, at the front of the chassis, aimed straight ahead and
clear of the wheels. The cone is roughly 15° either side, so a module tilted
down picks the floor up as an obstacle — tilt it very slightly *up* if
anything.

**Power.** About 15 mA, plus a pulsed 40 kHz transmitter. The 5 V rail is fine,
but put 100 nF at the module's own pins: that burst on a rail shared with the
sensor array is exactly the kind of noise that pushes a channel over
`LINE_THRESHOLD` for a moment.

---

## 3. What it does

Polled once every `ULTRA_POLL_EVERY` (20) control cycles — about 90 ms, which
also respects the ~60 ms the module needs between bursts.

1. A ping comes back at or inside `stop_mm` (60) → **brake immediately**.
2. `ultra_blocked()` re-pings `ULTRA_CONFIRM_READS` (2) times,
   `ULTRA_GAP_MS` (70) apart. All of them must agree. One stray echo off a wall
   met at an angle is not an obstacle, and stopping a run for one is worse than
   missing it.
3. Confirmed → `halt()` (brake + settle, as every manoeuvre here starts), then
   print `OBSTACLE at <n> mm - waiting 3000 ms` and sit still for
   `obstacle_wait_ms`. Keys keep working throughout.
4. Re-check. Clear → `clear now - carrying on`, and the run resumes.
5. Still blocked → `still there - DEAD END`, then `turn_around()` and
   `maze_record('B')`.

**The dead-end path is reused deliberately, not approximated.** A corridor that
stays blocked *is* a dead end, so it gets the dead end's own manoeuvre and its
own character. `maze.c` then collapses the detour on the way back out like any
other (`LBR → B`, `LBS → R`, …), which it could not do if this invented a move
of its own. In replay the turn still happens but nothing is recorded, because
the path is already fixed.

**Placement in the loop: after the junction test, before the lost-line test.**
A wall straight ahead at a T is not an obstacle — it is the reason the T exists,
and the left-hand rule already knows what to do with it. Only a corridor that
goes nowhere reaches the obstacle check.

**It degrades safely.** A module that is absent, unplugged or miswired never
pulls `ECHO` down, so the ping sees the pin already high and returns 0 — and 0
is not "close". The robot then behaves exactly as it did before the sensor was
fitted. `ULTRA_FITTED 0` compiles the whole feature out (13002 bytes against
14064 with it in).

**And it gives up on itself.** A close reading that will not confirm is counted;
`ULTRA_MAX_FALSE_ALARMS` (4) of them in a row and the ranger is ignored for the
rest of the run, reported as four long twitches. Each close reading costs a
brake, so a module aimed at the floor — or one sharing no ground with the AVR —
would otherwise brake the robot every 90 ms and it would never get anywhere.
Finishing the maze without the sensor beats stuttering on the spot.

---

## 3a. With no UART attached

Nothing here needs the radio.

- `uart_putc()` waits on `UDRE`, which the AVR's **own** transmit register
  clears whether or not anything is listening. Printing into an unplugged pin
  never blocks.
- `uart_init()` pulls RXD up, so "nothing attached" reads as "nothing being
  sent" — a floating RX would otherwise let motor noise act as keypresses.

**The motor-twitch signalling is now OFF** — `SIGNAL_WITH_MOTORS 0` and
`ULTRA_SIGNAL 0`. It was only ever a workaround for having no radio, and it
turned out to be resetting the chip: see §3b. The twitch tables below apply only
if you turn both back on, which is worth doing only if the radio comes off
again.

| At boot | Meaning |
|---|---|
| **2 short** | ranger answering, the way ahead is clear |
| **3 short** | ranger answering, but something is **already** within `stop_mm` — at boot this is almost always the module aimed at the floor |
| **4 short** | ranger not answering at all. It drives on without it. |

| Mid-run | Meaning |
|---|---|
| **1 long** | the ranger stopped the robot; it is waiting the obstacle out, and will turn round if it is still there |
| **4 long** | the ranger kept stopping it for nothing and has been dropped for the rest of the run |

---

## 3b. The reset loop, and the 16.56x scale error

Both were real, and they had one symptom in common: a robot that dead-ended
immediately and a serial log full of nothing but the banner.

### The banner repeating was a brown-out reset

`lfuse 0x24` arms brown-out detection at **4.0 V**. Every motor twitch runs both
motors, the pack sags, and on a marginal pack that trips the BOD and **resets the
chip**. The boot sequence twitched **3 + 1 + 2 + 7** times before it ever reached
the line — and the HC-SR04 report I had added made it 2–4 worse — so it was
rebooting inside its own signalling, over and over, never getting as far as
driving. The log showed resets landing exactly between the banner and the `A0`
line, and again right after `threshold 100, active 7 of 8`: both are `sig()`
calls.

`SIGNAL_WITH_MOTORS 0` fixes it. `sig()` still costs the same time — `twitch()`
becomes a plain delay — so every boot pause and hands-off period is unchanged;
the robot simply stops shaking itself into a brown-out. Verified in the
disassembly: `<sig>` now contains two calls to `delay_ms_var` and nothing else.

### "no echo" means TRIG is not reaching the module

If the boot line says `no echo` but stray `#U` values still appear, the module is
connected and driving `ECHO` while `TRIG` is not connected. With `TRIG` open the
module never fires, `ECHO` sits idle low, the rise-wait times out, and every
honest ping returns 0 — while noise blips on `ECHO` occasionally get caught as a
very short pulse and read as a few millimetres. That is the signature: `no echo`
at boot plus the odd absurd `#U`.

Readings below `ULTRA_MIN_MM` (20) are now discarded, because the HC-SR04 cannot
measure closer than that — inside 20 mm the echo returns while the transmitter is
still ringing. A reported 2 mm is a glitch, not an obstacle, and it must not be
allowed to stop the robot.

### The range was 16.56x too small

`ULTRA_TICK_NS` was written as `(prescale * 1000000000UL) / F_CPU`. On this part
`unsigned long` is **32 bits**, `64 * 1000000000` is 6.4e10, and it wrapped to
3870457856 — which divided by 8000000 gives **483 instead of 8000**.

Nothing warned. The build was clean, and the consequences were silent:

| | was | should be | effect |
|---|---|---|---|
| `ULTRA_TICK_NS` | 483 | 8000 | every range 16.56× too small |
| `ULTRA_ECHO_MAX_TICKS` | 7204 | 435 | the "3.5 ms" echo bound was really 58 ms |
| `ULTRA_RISE_MAX_TICKS` | 3105 | 187 | the 1.5 ms rise bound was really 25 ms |

So a wall 400 mm away reported as **24 mm**, the robot concluded it was
permanently walled in, and dead-ended on the spot — `PATH[2] = BB`, then
`FINISH REACHED`. Written as `(prescale * 1000000UL) / (F_CPU / 1000UL)` the
largest intermediate is 64e6, which fits, and the result is exact for any F_CPU
that is a whole number of kHz.

Two `typedef`-based assertions in `ultra.c` now check the result instead of
trusting the comment — one on `ULTRA_TICK_NS`'s range, one on the round trip
(200 mm → ticks → mm must still be 200 ±3). Both were confirmed to *fail* the
build when the old expression is put back.

Measured with the fixed maths, via the compiler's own arithmetic:

| echo | reports | true |
|---|---|---|
| 44 ticks | 60 mm | 60 mm |
| 168 ticks | 231 mm | 230 mm |
| 292 ticks | 402 mm | 400 mm |

---

**If it will not drive forward**, the fastest way to rule this feature out
entirely is one line and a reflash:

```c
#define ULTRA_FITTED 0      /* src/config.h */
```

Still will not move, and the cause is not the ranger — it is the pre-existing
autostart, which needs the array over the tape (`START_HANDS_OFF_MS` 1500 of
hands-off first, then it creeps for up to `START_HUNT_MS` 2000 looking, then
waits to be put on a line and never drives blind).

---

## 4. How the echo is timed

Timer0 and Timer1 are the two motor PWM channels and Timer2 is the millisecond
clock, so there is no free timer — and the echo is 350 µs wide at 60 mm, far too
short for `millis()`.

So it is timed off **Timer2's counter**. `clock_init()` runs Timer2 in CTC at
F_CPU/64 with `OCR2` set for a 1 ms period, which makes `TCNT2` advance every
**8 µs** — and at 1 MHz, with the /8 prescaler that `clock_init()` picks there,
also 8 µs. Reading it costs one instruction and takes nothing from anything
else.

`TCNT2` wraps at `OCR2` every millisecond, which is shorter than the longest
echo, so the wrap is **counted rather than ignored**: each pass adds the
difference since the previous sample, and a sample lower than the one before it
wrapped. That holds as long as the poll loop runs faster than one Timer2 period,
which at ~20 cycles a pass it does by a factor of fifty. (Verified against a
brute-force reference: 900 steps across many wraps, exact.)

`ECHO` is required to be idle **low** before the trigger, and the ping is
abandoned if it is not. Two things hold it high: no module fitted, where the
pull-up does it; and a previous burst that found nothing, where the module holds
a ~38 ms pulse that outlasts the 3.5 ms this code waits. Measuring from there
times whatever is *left* of that pulse — a short echo, which reads as a close
obstacle — and braking the robot for something that was never there is the one
false positive that really costs something.

Sound covers 2 mm of round trip per 5.8 µs, so one millimetre of *range* is
5800 ns of echo, and the conversions in `config.h` are integer both ways:

| | |
|---|---|
| resolution | 1.4 mm per tick |
| idle check | `ECHO` must be **low** before triggering — see below |
| 60 mm threshold | 43 ticks, 344 µs of echo |
| range cap | `ULTRA_RANGE_MAX_MM` 600 → 435 ticks, 3.5 ms |
| no-module timeout | `ULTRA_RISE_MAX_TICKS` 187 → 1.5 ms (the module raises `ECHO` within ~460 µs) |

The 1 kHz millis interrupt lands inside the measurement and adds a couple of
microseconds. At 6 cm that is well under a millimetre, so it is left alone —
disabling interrupts for milliseconds at a time would cost every timed
manoeuvre in the firmware.

---

## 5. Tuning and telemetry

| Key / command | Effect |
|---|---|
| `u` | one ping, printed in mm (or `no echo` with the pins to check) |
| `O<n>` | stop distance in mm, 20–600 |
| `W<n>` | wait before giving up, 200–10000 ms |

All four are conveniences. The twitch table in §3a is what the robot tells you
without them.

### What it prints

| Line | When |
|---|---|
| `#U <mm>` | every poll while something is within `ULTRA_REPORT_MM` (250) — this is the approach, so you can see it closing in |
| `OBSTACLE at <n> mm - waiting <m> ms` | confirmed, robot stopped. Printed **before** the twitch, not after |
| `  clear now - carrying on` | the way opened during the wait |
| `  still there - DEAD END` | the wait expired and it is still blocked |
| `  stopped while waiting` | `s` pressed during the wait |
| `RANGER: <n> mm, gone on recheck (k/4)` | braked for a close reading that would not confirm |
| `RANGER: 4 stops in a row that would not confirm - ignoring it...` | the ranger has been dropped for this run |
| `HC-SR04: <n> mm ahead, stopping at <m> mm` / `no echo - check...` | once, at boot |

Three of those were missing until the UART came back and the gaps showed:

- **The confirmed-obstacle line came 580 ms late**, because `sig(1, 1)` ran
  first. A report that arrives after the robot has finished shaking reads like
  history rather than the reason. Forty characters at 9600 baud is 40 ms, so it
  goes first now.
- **A brake that failed to confirm was completely silent** — the worst of both
  ends: the robot visibly lurched and the log said nothing, so a braking robot
  looked like a stalling one. It now reports every time, with the count, so the
  run up to being dropped is visible.
- **There was no range telemetry at all.** The only range the radio ever saw was
  the one that had already stopped the robot, which cannot distinguish "the
  ranger never saw it" from "the ranger saw it at 80 mm and the threshold is
  60". `#U` closes that.

`#U` is quiet above `ULTRA_REPORT_MM` on purpose: one line per poll is 8 ms of
*blocking* transmit, twice `LOOP_DELAY_MS`, and an empty corridor has nothing to
say. `ULTRA_REPORT_MM 0` or `DEBUG_STREAM 0` silences it — which is the first
thing those two constants have ever actually done, having sat unused in
`config.h`.

The prefix is `#U` and **not** a field on `#S`, and `triage_dashboard.html`
dispatches on `line.indexOf("#S ")===0`, so `#U` lands in its log and never
reaches the slider parser.

### Why `O` and `W` are safe letters

Checked against the ESP32 side in `triage/`, not assumed:

| Sender | Letters it puts on the wire | Clash? |
|---|---|---|
| dashboard sliders (`LETTER` map) | `B T P D R C K J U` | no |
| dashboard single-key buttons (`data-key`) | `? g m r s z` | no — `u` is new |
| `esp32cam_ap.ino` `TRIAGE_PREFIX` | `Y`, and `AVR_TRIAGE_FORWARD` is `0` | no |

Both new letters were added to `is_cmd_letter()`, which is the part that
matters: README §8.3 and §9.1 warn that a letter the parser does **not** know is
worse than one it does, because the letter is discarded and the digits behind it
are then read as single keypresses (`3`/`4` creep speed, `1`/`2` u-turn time).
`O` and `W` now consume their own digits.

`Y` is still free, and still needs a firmware handler before
`AVR_TRIAGE_FORWARD` can be turned on — that landmine is exactly as it was.

### `#S` is deliberately still ten fields

`triage_dashboard.html`'s `syncFrom()` opens with `if(p.length<11) return;`, and
`#S` plus ten fields is eleven tokens. Leaving the line alone keeps the sliders
syncing. (Appending fields would also survive that test, which is why
`stall-fix`'s thirteen-field version still works — but there was no reason to
spend the compatibility.)

### The obstacle wait polls the UART every 1 ms

There is no receive interrupt here: `uart_getc_nonblock()` reads `UDR` directly
and the ATmega32's receive FIFO is two bytes deep, so at 9600 baud a byte lands
every 1.04 ms. The three-second wait therefore polls every millisecond — faster
than the follow loop itself, which manages ~4–7 ms. Polling on the blink cadence
instead would have dropped all but the last two bytes of anything sent during
the wait, and half of a `B120` is worse than none of it: the digits it loses are
themselves controls.

`s` pressed during the wait stops the robot and is **not** followed by a 180 —
the handler hands straight back to `run()`, which parks in its stopped loop.
| `?` | settings line, now carrying `stopmm=` and `wait=` |

Lowercase `u` only: `U` is the u-turn setting and the parser takes it first.
`O` and `W` are new letters that `is_cmd_letter()` accepts, which matters —
README §8.3 and §9.1: a letter the parser does *not* know is discarded and its
digits are then read as single keypresses, where `3`/`4` change the creep speed.

The `#S` status line is **unchanged at ten fields**, so the triage dashboard's
parser still syncs its sliders exactly as before.

### `ULTRA_STOP_MM` (60)

Measured from the bumper, not the axle. At base speed the robot covers roughly
25 mm between pings, so the real stopping distance is this minus that.

- nudges the obstacle before stopping → raise it
- stops for walls it is driving *past* → lower it, or aim the module better

### `ULTRA_WAIT_MS` (3000)

Long enough that anything transient has moved, short enough not to dominate a
run. The robot is braked for all of it and still answers keys.

### `ULTRA_POLL_EVERY` (20)

A ping that finds something close returns in under a millisecond; one that finds
*nothing* costs the full timeout. Pinging every pass would halve the control
rate for no benefit, and the module needs ~60 ms between bursts regardless.
Lowering this tightens the stopping distance and costs control rate.

---

## 6. Files

| File | Change |
|---|---|
| `src/ultra.h` | the module's interface, the wiring and the mounting notes |
| `src/ultra.c` | trigger, echo timing off `TCNT2`, mm conversion, confirmation |
| `src/config.h` | pins, `ULTRA_STOP_MM`, `ULTRA_WAIT_MS`, the clock-derived tick maths |
| `src/main.c` | `ultra_init()`, boot report, the poll in `run()`, `handle_obstacle()`, `u`/`O`/`W` |

`src/` builds via `SRCS = $(wildcard src/*.c)`, so nothing in the makefile
needed changing for the new module.

Flash: **14500 bytes (44 %)**, RAM **300 bytes (14 %)** — measured with
`make size`, against 12786 / 290 before.
