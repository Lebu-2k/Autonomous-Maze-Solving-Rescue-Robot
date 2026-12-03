#!/usr/bin/env python3
"""
Bench-test the ESP32's servo and its UART link to the ATmega - without the
camera, the model, or any of the triage pipeline.

Everything here goes through the control server on port 82, which is the same
interface triage_inference_server.py drives. If these checks pass, the robot
side of the loop works, and any remaining problem is in the vision half.

    python triage/test_esp32_link.py                      # run every check
    python triage/test_esp32_link.py --only servo         # just the servo
    python triage/test_esp32_link.py --only uart          # just the UART
    python triage/test_esp32_link.py --drill              # the victim sequence
    python triage/test_esp32_link.py --watch              # live status, Ctrl-C to stop
    python triage/test_esp32_link.py --send "V4"          # one raw UART string

THE UART LOOPBACK TEST
----------------------
Without the ATmega attached there is no way to prove bytes actually left the
ESP32 - a send that goes nowhere still reports "sent". To check the transmit
path on its own, jumper GPIO14 (TX) directly to GPIO15 (RX) on the ESP32 and
pass --loopback. Both pins are 3.3 V so this is safe, and an idle UART line
sits HIGH, so the jumper does not disturb GPIO15's strapping at boot.

    python triage/test_esp32_link.py --loopback

Remove the jumper before wiring the ATmega back up.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

# The ESP32 is on its own AP with no route to anywhere else. Going through a
# system proxy would send these requests into the void.
_DIRECT = urllib.request.build_opener(urllib.request.ProxyHandler({}))

PASS = "  \033[32mPASS\033[0m"
FAIL = "  \033[31mFAIL\033[0m"
INFO = "      "


class Esp32:
    """Thin client for the sketch's control server."""

    def __init__(self, host: str, port: int = 82, timeout: float = 4.0):
        self.base = f"http://{host}:{port}"
        self.timeout = timeout

    def get(self, path: str, **params) -> str:
        url = self.base + path
        if params:
            url += "?" + urllib.parse.urlencode(params)
        with _DIRECT.open(url, timeout=self.timeout) as response:
            return response.read().decode("utf-8", "replace")

    def status(self) -> dict:
        return json.loads(self.get("/status"))

    # -- the three things the pipeline actually sends --------------------
    def sweep(self):   return self.get("/scan", cmd="sweep")
    def stop(self):    return self.get("/scan", cmd="stop")
    def hold(self):    return self.get("/scan", cmd="hold")
    def resume(self):  return self.get("/scan", cmd="resume")
    def triage(self, level: int):  return self.get("/triage", level=str(level))
    def send_text(self, text: str): return self.get("/uart", text=text)
    def read_uart(self) -> str:     return self.get("/uart", read="1")


class Results:
    def __init__(self):
        self.passed = 0
        self.failed = 0

    def check(self, ok: bool, label: str, detail: str = "") -> bool:
        print(f"{PASS if ok else FAIL}  {label}")
        if detail:
            print(f"{INFO}{detail}")
        if ok:
            self.passed += 1
        else:
            self.failed += 1
        return ok


def sample_angles(esp: Esp32, seconds: float, interval: float = 0.25) -> list[int]:
    """Poll the reported pan angle for a while and return what we saw."""
    angles = []
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            angles.append(int(esp.status()["angle"]))
        except (urllib.error.URLError, OSError, ValueError, KeyError):
            pass
        time.sleep(interval)
    return angles


# ---------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------
def check_reachable(esp: Esp32, r: Results) -> dict | None:
    print("\n=== 1. control link ===")
    try:
        status = esp.status()
    except Exception as exc:
        r.check(False, f"reach {esp.base}/status", f"{exc}")
        print(f"{INFO}Are you joined to the ESP32-CAM-ROBOT network?")
        print(f"{INFO}Check with: iw dev wlo1 link")
        return None
    r.check(True, f"reach {esp.base}/status")
    print(f"{INFO}{json.dumps(status)}")
    if status.get("camera") is False:
        print(f"{INFO}note: camera reports false. Irrelevant to these checks, "
              f"but the stream will not work until it is fixed.")
    return status


def check_servo(esp: Esp32, r: Results) -> None:
    """Start a survey, pause it, resume it, stop it.

    The board boots with the servo IDLE on purpose - the survey happens at the
    goal, after the maze run - so nothing moves until /scan?cmd=sweep.
    """
    print("\n=== 2. servo ===")

    try:
        idle = sample_angles(esp, 1.5)
        was_idle = (max(idle) - min(idle)) <= 1 if idle else False
    except Exception:
        was_idle = False
    r.check(was_idle, "servo is idle until told to sweep")

    print(f"{INFO}Starting the survey - the servo should turn now.")
    esp.sweep()
    time.sleep(0.5)
    moving = sample_angles(esp, 3.0)
    spread = (max(moving) - min(moving)) if moving else 0
    r.check(spread > 1, "angle changes while sweeping",
            f"{len(moving)} samples, spread {spread} deg")
    if spread <= 1:
        print(f"{INFO}Not turning. Signal wire on GPIO13? Servo powered from a "
              f"supply that shares ground with the ESP32?")

    print(f"{INFO}Holding - the servo should stop.")
    esp.hold()
    time.sleep(0.6)
    held = sample_angles(esp, 2.5)
    held_spread = (max(held) - min(held)) if held else 0
    r.check(held_spread <= 1, "angle frozen while holding",
            f"{len(held)} samples, spread {held_spread} deg")

    try:
        r.check(bool(esp.status().get("holding")), "status reports holding=true")
    except Exception as exc:
        r.check(False, "status reports holding=true", str(exc))

    esp.resume()
    time.sleep(0.8)
    again = sample_angles(esp, 2.0)
    r.check((max(again) - min(again)) > 1 if again else False,
            "resume starts it turning again")

    esp.stop()
    time.sleep(0.6)
    stopped = sample_angles(esp, 2.0)
    r.check((max(stopped) - min(stopped)) <= 1 if stopped else False,
            "stop ends the survey")


def check_survey(esp: Esp32, r: Results) -> None:
    """One /scan?cmd=sweep must be ONE turn, and pausing must not shorten it.

    Time spent held on a victim is observation, not travel. If the firmware
    counted it as travel, a scene with several casualties would finish the
    survey having turned only part of the way round - and would silently miss
    whatever was behind it.
    """
    print("\n=== 5. one-turn survey ===")
    try:
        full_ms = int(esp.status().get("sweep_full_ms", 0))
    except Exception as exc:
        r.check(False, "read sweep_full_ms", str(exc))
        return
    if full_ms <= 0:
        r.check(False, "firmware reports sweep_full_ms")
        return
    print(f"{INFO}One turn is {full_ms} ms (SWEEP_FULL_MS).")

    esp.sweep()
    pause_at = full_ms * 0.3 / 1000.0
    pause_for = 3.0
    time.sleep(pause_at)
    esp.hold()
    print(f"{INFO}Paused {pause_for:.0f}s partway, as a victim would.")
    time.sleep(pause_for)
    banked = -1
    try:
        banked = int(esp.status().get("sweep_done_ms", -1))
    except Exception:
        pass
    time.sleep(1.0)
    try:
        still = int(esp.status().get("sweep_done_ms", -1))
    except Exception:
        still = -2
    r.check(banked >= 0 and still == banked,
            "travel does not advance while held",
            f"{banked} ms before the wait, {still} ms after")

    esp.resume()
    # Wait out the rest of the turn, plus a margin.
    time.sleep(full_ms / 1000.0 - pause_at + 2.0)
    try:
        st = esp.status()
        done = int(st.get("sweep_done_ms", 0))
        active = bool(st.get("sweep_active"))
    except Exception as exc:
        r.check(False, "read final sweep state", str(exc))
        return
    r.check(not active, "survey finished and the servo stopped",
            f"sweep_active={active}, travelled {done} ms")
    r.check(done >= full_ms * 0.95,
            "a full turn's worth of travel was completed",
            f"{done} ms of {full_ms} ms")


def check_uart(esp: Esp32, r: Results, loopback: bool) -> None:
    """Exercise the link to the ATmega, using only bytes that firmware accepts.

    working-lfr's parser is hostile to anything invented:
      - B T P D R C U V K J are SET commands taking a number. 'V' is
        stall_quiet, so the old "V<level>" scheme was silently rewriting the
        robot's stall window.
      - bare digits are live controls ('3'/'4' step creep_speed, '9'/'0' step
        kp, and so on), so a level digit changes a setting.
      - unknown LETTERS are ignored - handle_key ends in "default: return;".

    So the ESP32 sends exactly '?' and 's', and the marker used for the
    loopback test below is lowercase letters the firmware has no case for.
    """
    print("\n=== 3. link to the ATmega ===")
    print(f"{INFO}Safe vocabulary: '?' (ask for #S) and 's' (toggle running).")

    try:
        stale = esp.read_uart()
    except Exception as exc:
        r.check(False, "drain the receive buffer", f"{exc}")
        return
    r.check(True, "drain the receive buffer",
            f"discarded {len(stale)} stale byte(s)")

    if loopback:
        # q w x y are not command letters and have no case in handle_key, so
        # this is harmless even if the ATmega is attached and the jumper is not.
        marker = "qwxy"
        try:
            esp.send_text(marker)
            time.sleep(0.4)
            echoed = esp.read_uart()
        except Exception as exc:
            echoed = f"<{exc}>"
        r.check(marker in echoed, f"loopback echoed {marker!r}",
                f"read back {echoed!r}")

    # Ask the AVR whether it is running. -1 means it never answered, which is
    # the honest result when nothing is wired up.
    try:
        reply = esp.get("/avr", cmd="query")
        running = json.loads(reply).get("running", -1)
        answered = running in (0, 1)
    except Exception as exc:
        running, answered, reply = -1, False, str(exc)
    r.check(answered, "ATmega answered '?' with a #S status line",
            f"running={running}  ({reply})")
    if not answered:
        # The byte counters say WHICH of the three failures this is, instead of
        # leaving all of them on the table.
        try:
            st = esp.status()
            rx = int(st.get("rx_bytes", -1))
            junk = int(st.get("rx_junk", -1))
        except Exception:
            rx = junk = -1

        if rx < 0:
            print(f"{INFO}(old firmware - reflash to get the rx_bytes counter)")
        elif rx == 0:
            print(f"{INFO}NOTHING has ever arrived on GPIO15 (rx_bytes=0).")
            print(f"{INFO}This is electrical, not a protocol problem. Check:")
            print(f"{INFO}  1. the ESP32 and the ATmega share a GROUND")
            print(f"{INFO}  2. the ATmega is powered and running")
            print(f"{INFO}  3. ATmega pin 15 (PD1/TXD) reaches GPIO15")
            print(f"{INFO}Reset the ATmega: it prints a banner on boot, so")
            print(f"{INFO}rx_bytes should jump. If it stays 0, the wire is the fault.")
        elif rx < 20:
            # Not a sample. The ATmega's boot banner alone is ~150 bytes, so a
            # handful of bytes is a line transition when something powered up,
            # not a conversation. Calling this a baud mismatch sends you after
            # a clock that is probably fine.
            print(f"{INFO}Only {rx} byte(s) have EVER arrived ({junk} unprintable).")
            print(f"{INFO}That is too few to judge the baud rate - the ATmega's")
            print(f"{INFO}boot banner alone is about 150 bytes. It is a stray")
            print(f"{INFO}edge from power-up, not the ATmega talking.")
            print(f"{INFO}")
            print(f"{INFO}These counters start when the ESP32 boots, and the")
            print(f"{INFO}banner is sent only at ATmega reset - so if the ATmega")
            print(f"{INFO}came up FIRST, its banner was sent to nobody.")
            print(f"{INFO}Do this, in this order:")
            print(f"{INFO}  1. curl 'http://<esp32>:82/uart?zero=1'")
            print(f"{INFO}  2. press RESET on the ATmega")
            print(f"{INFO}  3. re-read /status")
            print(f"{INFO}rx_bytes should jump to ~150. If it stays near 0 the")
            print(f"{INFO}ATmega is not transmitting at all - check it is running")
            print(f"{INFO}working-lfr, is powered, and that PD1 (pin 15) is the")
            print(f"{INFO}wire you have.")
        elif junk * 4 >= rx:
            print(f"{INFO}Bytes ARE arriving ({rx}) but {junk} are unprintable.")
            print(f"{INFO}That is a BAUD MISMATCH, not a wiring fault - the wire")
            print(f"{INFO}is good. The ATmega's clock is not what its firmware")
            print(f"{INFO}was built for. Check the F_CPU= line it prints on boot")
            print(f"{INFO}against the makefile, and the CKDIV8 fuse.")
        else:
            print(f"{INFO}{rx} byte(s) arrived and looked clean, but no #S line.")
            print(f"{INFO}So the link works and the firmware is answering")
            print(f"{INFO}something else - is it working-lfr, which prints #S?")
        print(f"{INFO}ESP32 GPIO14 -> ATmega pin 14 (PD0/RXD)")
        print(f"{INFO}ATmega pin 15 (PD1/TXD) -> ESP32 GPIO15, VIA A DIVIDER")
        return

    # Stop and start are absolute, built on the firmware's toggle. Prove both
    # directions, and prove a repeat is idempotent rather than a toggle.
    for want, cmd in (("stopped", "stop"), ("running", "go")):
        try:
            esp.get("/avr", cmd=cmd)
            time.sleep(0.6)
            state = json.loads(esp.get("/avr", cmd="query")).get("running", -1)
        except Exception as exc:
            state = -1
            print(f"{INFO}{exc}")
        expect = 0 if cmd == "stop" else 1
        r.check(state == expect, f"/avr?cmd={cmd} leaves it {want}",
                f"running={state}")

        # Sending it twice must NOT put the robot back the other way.
        try:
            esp.get("/avr", cmd=cmd)
            time.sleep(0.6)
            again = json.loads(esp.get("/avr", cmd="query")).get("running", -1)
        except Exception:
            again = -1
        r.check(again == expect, f"repeating {cmd} does not toggle back",
                f"running={again}")


def victim_drill(esp: Esp32, r: Results, hold_seconds: float) -> None:
    """The real sequence: survey turning, victim seen, pause, carry on.

    Crucially this also asserts the ROBOT IS NOT TOUCHED. Victims are images
    at the goal, surveyed after the maze run is over, so a detection must
    never reach the ATmega's running flag.
    """
    print("\n=== 4. victim drill ===")

    before_running = None
    try:
        before_running = json.loads(esp.get("/avr", cmd="query")).get("running")
    except Exception:
        pass

    print(f"\n{INFO}[a] surveying - servo turning, nothing seen")
    esp.sweep()
    esp.triage(0)
    time.sleep(1.5)
    moving = sample_angles(esp, 2.0)
    r.check((max(moving) - min(moving)) > 1 if moving else False,
            "turning before the detection")

    print(f"\n{INFO}[b] VICTIM SEEN - pause so the camera gets a sharp frame")
    esp.triage(3)
    time.sleep(0.6)
    during = sample_angles(esp, hold_seconds)
    spread = (max(during) - min(during)) if during else 0
    r.check(spread <= 1, f"servo paused for {hold_seconds:.0f}s",
            f"spread {spread} deg")

    try:
        st = esp.status()
        r.check(st.get("holding") is True and str(st.get("level")) == "3",
                "status shows holding=true, level=3", json.dumps(st))
    except Exception as exc:
        r.check(False, "status during the pause", str(exc))

    # The regression that matters: /triage must not stop the robot.
    if before_running is not None:
        try:
            now_running = json.loads(esp.get("/avr", cmd="query")).get("running")
        except Exception:
            now_running = None
        r.check(now_running == before_running,
                "the ROBOT was not touched by the detection",
                f"running was {before_running}, now {now_running}")
    else:
        print(f"{INFO}(no ATmega attached, so the robot-untouched check is skipped)")

    print(f"\n{INFO}[c] victim logged - carry on turning")
    esp.triage(0)
    time.sleep(1.2)
    after = sample_angles(esp, 2.0)
    r.check((max(after) - min(after)) > 1 if after else False,
            "turning again after the pause")
    esp.stop()


def check_hc05(esp: Esp32, r: Results) -> None:
    """The ESP32 standing in for the HC-05: arbitrary text both ways.

    This is the tuning console's path - whatever the page would have sent over
    Bluetooth goes out of GPIO14 instead, and whatever the ATmega answers comes
    back through /uart?read.
    """
    print("\n=== 6. HC-05 replacement (tuning console) ===")

    try:
        esp.read_uart()                       # discard anything stale
    except Exception as exc:
        r.check(False, "drain the receive buffer", str(exc))
        return

    # '?' asks the firmware to print its settings and status. It is the one
    # command the tuning page sends on connect, so it is the right probe.
    try:
        esp.send_text("?")
    except Exception as exc:
        r.check(False, "send '?' to the ATmega", str(exc))
        return
    r.check(True, "send '?' to the ATmega")

    # The reply is slow: when the robot is stopped the firmware runs
    # blink_value() twice before printing anything.
    text = ""
    deadline = time.time() + 8.0
    while time.time() < deadline:
        try:
            text += esp.read_uart()
        except Exception:
            pass
        if "#S" in text:
            break
        time.sleep(0.4)

    r.check("#S" in text, "the ATmega's status line came back",
            f"read {len(text)} byte(s): {text[-120:]!r}" if text
            else "nothing came back")
    if "#S" not in text:
        print(f"{INFO}Nothing from the ATmega. Check the RECEIVE direction:")
        print(f"{INFO}  ATmega pin 15 (PD1/TXD) -> ESP32 GPIO15, VIA A DIVIDER")
        print(f"{INFO}  5 V straight onto GPIO15 will damage the ESP32.")
        return

    r.check("base=" in text or "KP=" in text,
            "settings text came back too (the console will render)",
            f"{text[:90]!r}")


def watch(esp: Esp32) -> None:
    """Live status, for when you want to poke things by hand."""
    print("Polling /status - Ctrl-C to stop.\n")
    try:
        while True:
            try:
                st = esp.status()
                print(f"\rangle {st.get('angle'):>4}  "
                      f"holding {str(st.get('holding')):>5}  "
                      f"level {st.get('level')}  "
                      f"sweep {str(st.get('sweep_enabled')):>5}  "
                      f"stations {st.get('clients')}   ", end="", flush=True)
            except Exception as exc:
                print(f"\r{exc}                    ", end="", flush=True)
            time.sleep(0.3)
    except KeyboardInterrupt:
        print()


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Test the ESP32's servo and ATmega UART without the camera.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    ap.add_argument("--host", default="192.168.4.1",
                    help="ESP32 address (default: the softAP's own address)")
    ap.add_argument("--port", type=int, default=82, help="Control server port.")
    ap.add_argument("--only", choices=["servo", "uart", "drill", "survey", "hc05"],
                    help="Run one group of checks instead of all of them.")
    ap.add_argument("--drill", action="store_true",
                    help="Run the victim drill as well as the basic checks.")
    ap.add_argument("--loopback", action="store_true",
                    help="GPIO14 is jumpered to GPIO15, so verify sent bytes "
                         "come back.")
    ap.add_argument("--survey", action="store_true",
                    help="Also run the one-turn survey check. Takes a full "
                         "rotation plus a pause, so it is not in the default run.")
    ap.add_argument("--hold-seconds", type=float, default=5.0,
                    help="How long the drill holds the servo (default 5).")
    ap.add_argument("--watch", action="store_true",
                    help="Just print live status until Ctrl-C.")
    ap.add_argument("--send", metavar="TEXT",
                    help="Send one raw string over the UART and exit.")
    args = ap.parse_args()

    esp = Esp32(args.host, args.port)

    if args.watch:
        watch(esp)
        return 0

    if args.send is not None:
        try:
            print(esp.send_text(args.send))
            time.sleep(0.4)
            back = esp.read_uart()
            if back:
                print(f"received back: {back!r}")
        except Exception as exc:
            print(f"failed: {exc}", file=sys.stderr)
            return 1
        return 0

    r = Results()
    if check_reachable(esp, r) is None:
        return 1

    try:
        if args.only in (None, "servo"):
            check_servo(esp, r)
        if args.only in (None, "uart"):
            check_uart(esp, r, args.loopback)
        if args.only == "drill" or args.drill:
            victim_drill(esp, r, args.hold_seconds)
        if args.only in (None, "hc05"):
            check_hc05(esp, r)
        # The survey takes a full turn plus the pause, so it is opt-in.
        if args.only == "survey" or args.survey:
            check_survey(esp, r)
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        # Never walk away with the servo stopped: a held servo looks identical
        # to a dead one next time someone powers the robot up.
        try:
            esp.triage(0)
            esp.stop()        # end the survey rather than leaving it turning
        except Exception:
            pass

    print("\n" + "=" * 52)
    print(f"  {r.passed} passed, {r.failed} failed")
    print("=" * 52)
    return 0 if r.failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
