#!/usr/bin/env python3
"""
Bridge the robot and the camera through the laptop, with NO wire between them.

    ATmega --HC-05 (Bluetooth)--> laptop --WiFi--> ESP32-CAM (on the servo)

Why this exists
---------------
The ESP32-CAM sits on the pan servo, so anything wired to it winds up as the
servo turns. And the ATmega has exactly ONE hardware UART, which the HC-05
already occupies - putting the ESP32 on it means giving up the tuning console.

Both problems disappear if the two boards never touch. The laptop already
talks to each of them, over two different radios that do not interfere:
Bluetooth for the HC-05, WiFi for the ESP32. So the laptop listens for the
robot announcing it has arrived, and tells the camera to start its survey.

    python triage/robot_bridge.py --port /dev/rfcomm0
    python triage/robot_bridge.py --port /dev/rfcomm0 --send-keys   # + tuner

Pairing the HC-05 on Linux
--------------------------
    bluetoothctl                       # scan on / pair / trust, PIN 1234
    sudo rfcomm bind 0 <MAC> 1         # -> /dev/rfcomm0
    sudo usermod -aG dialout $USER     # then log out and back in

Note that the laptop stays joined to ESP32-CAM-ROBOT over WiFi the whole time.
Bluetooth and WiFi are separate interfaces, so both links run together.

What crosses each link
----------------------
  HC-05  : the ATmega's own console, unchanged - the tuning commands it always
           accepted, and the telemetry it always printed. Nothing invented.
  WiFi   : /scan?cmd=sweep to start the survey, /scan?cmd=stop to end it.

The ATmega is never told about victims: they are images at the goal, surveyed
after the run, so its firmware has nothing to do with them.
"""

from __future__ import annotations

import argparse
import re
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

try:
    import serial                      # pyserial
except ImportError:
    serial = None

# The ESP32 runs its own network with no route anywhere else, so a system
# proxy would swallow these requests.
_DIRECT = urllib.request.build_opener(urllib.request.ProxyHandler({}))

# What the maze firmware prints when it arrives. From working-lfr/src/main.c:
#   line 807:  uart_puts("FINISH REACHED\r\n");
#   line 790:  uart_puts("REPLAY DONE\r\n");
DEFAULT_MARKERS = ["FINISH REACHED", "REPLAY DONE"]


class Esp32:
    def __init__(self, host: str, timeout: float = 4.0, dry_run: bool = False):
        if "://" in host:
            host = host.split("://", 1)[1]
        self.base = "http://" + host.rstrip("/")
        self.timeout = timeout
        self.dry_run = dry_run

    def get(self, path: str, **params) -> str:
        url = self.base + path
        if params:
            url += "?" + urllib.parse.urlencode(params)
        if self.dry_run:
            return f"(dry run) {url}"
        with _DIRECT.open(url, timeout=self.timeout) as response:
            return response.read().decode("utf-8", "replace").strip()

    def start_survey(self) -> str:  return self.get("/scan", cmd="sweep")
    def stop_survey(self) -> str:   return self.get("/scan", cmd="stop")
    def status(self) -> str:        return self.get("/status")


class Bridge:
    """Watch the robot's console for the goal, and start the camera's survey."""

    def __init__(self, esp32: Esp32, markers, cooldown: float = 20.0,
                 verbose: bool = True):
        self.esp32 = esp32
        # Match case-insensitively on the line as printed. The firmware sends
        # CR LF, and a line can arrive split across reads, so lines are
        # reassembled before matching.
        self.patterns = [re.compile(re.escape(m), re.I) for m in markers]
        self.markers = list(markers)
        self.cooldown = cooldown
        self.verbose = verbose
        self._last_fire = 0.0
        self.fired = 0
        self.lines_seen = 0

    def feed_line(self, line: str) -> bool:
        """Returns True if this line triggered the survey."""
        line = line.strip()
        if not line:
            return False
        self.lines_seen += 1
        if self.verbose:
            print(f"[avr] {line}")

        if not any(p.search(line) for p in self.patterns):
            return False

        now = time.monotonic()
        if self._last_fire and (now - self._last_fire) < self.cooldown:
            # The firmware can print the marker more than once, and a survey
            # restarted halfway through is worse than one that runs to the end.
            print(f"[bridge] '{line}' again within {self.cooldown:.0f}s - "
                  f"survey already running, ignoring")
            return False

        self._last_fire = now
        self.fired += 1
        print(f"[bridge] GOAL: {line!r} -> starting the camera survey")
        try:
            print(f"[bridge] esp32 says: {self.esp32.start_survey()}")
        except Exception as exc:
            print(f"[bridge] could not reach the ESP32: {exc}", file=sys.stderr)
            print(f"[bridge] is the laptop still joined to ESP32-CAM-ROBOT?",
                  file=sys.stderr)
            # A failed call must not count as a firing, or the cooldown would
            # block the retry that might have worked.
            self._last_fire = 0.0
            self.fired -= 1
            return False
        return True


def reader_loop(port, bridge: Bridge, stop: threading.Event) -> None:
    """Reassemble lines from the serial stream and feed them to the bridge."""
    buf = b""
    while not stop.is_set():
        try:
            chunk = port.read(256)
        except Exception as exc:
            if not stop.is_set():
                print(f"[hc05] read failed: {exc}", file=sys.stderr)
            return
        if not chunk:
            continue
        buf += chunk
        # Split on either terminator; the firmware sends CR LF but a lone CR
        # shows up in some of its output.
        buf = buf.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            bridge.feed_line(line.decode("utf-8", "replace"))
        # A line longer than this is not a line; drop it rather than grow
        # without bound on a garbled link.
        if len(buf) > 4096:
            buf = b""


def key_loop(port, stop: threading.Event) -> None:
    """Pass what you type through to the ATmega, as the tuning page would.

    The firmware's own commands only - this sends exactly what you type. Its
    parser treats bare digits as controls, so a stray number changes a
    setting; that is true of the Bluetooth console too, and is not something
    this script should second-guess.
    """
    print("[bridge] type commands for the ATmega ('?' for its settings), "
          "Ctrl-D to stop")
    try:
        for line in sys.stdin:
            if stop.is_set():
                break
            text = line.rstrip("\n")
            if not text:
                continue
            port.write((text + "\n").encode("ascii", "ignore"))
            print(f"[you] {text}")
    except Exception:
        pass


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Start the camera survey when the robot reaches the goal, "
                    "with no wire between them.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    ap.add_argument("--port", required=True,
                    help="HC-05 serial device, e.g. /dev/rfcomm0 (Linux) or "
                         "COM5 (Windows).")
    ap.add_argument("--baud", type=int, default=9600,
                    help="Must match the ATmega firmware (9600).")
    ap.add_argument("--esp32", default="192.168.4.1:82",
                    help="ESP32 control server, host:port.")
    ap.add_argument("--marker", action="append", default=None,
                    help="Line that means the robot has arrived. Repeatable. "
                         f"Default: {' / '.join(DEFAULT_MARKERS)}")
    ap.add_argument("--cooldown", type=float, default=20.0,
                    help="Ignore a repeated marker for this long (s), so a "
                         "survey is not restarted halfway through.")
    ap.add_argument("--send-keys", action="store_true",
                    help="Also pass what you type through to the ATmega.")
    ap.add_argument("--dry-run", action="store_true",
                    help="Print the ESP32 call instead of making it.")
    ap.add_argument("--quiet", action="store_true",
                    help="Do not echo the ATmega's console.")
    args = ap.parse_args()

    if serial is None:
        sys.exit("pyserial is not installed. Run: pip install pyserial")

    markers = args.marker if args.marker else DEFAULT_MARKERS
    esp32 = Esp32(args.esp32, dry_run=args.dry_run)

    # Check the camera side before settling in to wait, so a wrong address is
    # found now rather than at the one moment it matters.
    try:
        print(f"[esp32] {esp32.status()}")
    except Exception as exc:
        print(f"[esp32] WARNING: {args.esp32} did not answer ({exc})")
        print(f"[esp32] Join ESP32-CAM-ROBOT over WiFi. Bluetooth is separate, "
              f"so the HC-05 keeps working while you are on it.")

    try:
        port = serial.Serial(args.port, args.baud, timeout=0.2)
    except Exception as exc:
        sys.exit(f"could not open {args.port}: {exc}\n"
                 f"Paired? Try:  sudo rfcomm bind 0 <MAC> 1\n"
                 f"In the dialout group?  sudo usermod -aG dialout $USER")

    print(f"[hc05] {args.port} at {args.baud} baud")
    print(f"[bridge] waiting for: {' / '.join(markers)}")

    bridge = Bridge(esp32, markers, cooldown=args.cooldown,
                    verbose=not args.quiet)
    stop = threading.Event()
    reader = threading.Thread(target=reader_loop, args=(port, bridge, stop),
                              daemon=True)
    reader.start()

    try:
        if args.send_keys:
            key_loop(port, stop)
        else:
            while reader.is_alive():
                time.sleep(0.3)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        reader.join(timeout=1.0)
        try:
            port.close()
        except Exception:
            pass

    print(f"\n[bridge] {bridge.lines_seen} line(s) from the robot, "
          f"{bridge.fired} survey start(s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
