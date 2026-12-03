#!/usr/bin/env python3
"""
triage_inference_server.py - live victim triage from an ESP32-CAM stream.
=========================================================================

Runs on the Intel laptop. Pulls the ESP32-CAM's MJPEG stream over WiFi, runs the
trained YOLOv8 severity model on every frame, tracks each victim across frames,
applies the temporal stillness rule that turns "lying still" into "critical",
draws everything on screen, and sends a single priority byte back to the
ATmega32A over a USB-serial bridge so it can log the result to EEPROM.

    python triage_inference_server.py \
        --model runs/triage/yolov8n_severity/weights/best.pt \
        --source http://192.168.4.1:81/stream \
        --serial-port /dev/ttyUSB0

    # no robot attached - just watch the model work
    python triage_inference_server.py --model best.pt --source 0 --no-serial

    # replay a recorded clip to test the 5-second escalation offline
    python triage_inference_server.py --model best.pt --source clip.mp4 --no-serial


WHY THE TEMPORAL LAYER EXISTS
-----------------------------
Levels 1-4 are postures, and a posture is visible in one frame. Level 5 is not a
posture - "no movement at all over an extended observation window" is a property
of TIME, and no single frame can show it. A photo of a motionless person and a
photo of a person about to sit up are identical pixels.

So the detector never predicts level 5. It predicts level 4 ("lying still"), and
this script promotes that to level 5 once the victim's bounding box has not
moved for --critical-seconds. That is the whole reason the model and the tracker
have to work together rather than the model working alone.


THE 360-DEGREE ROTATION PROBLEM (read this before tuning anything)
------------------------------------------------------------------
The robot rotates to sweep the scene. While it rotates, EVERY bounding box moves
across the frame - including the boxes of victims who are lying perfectly still.
Naive "has the centroid moved?" stillness detection reports that nobody is ever
still while the robot is turning, and the escalation to level 5 never fires.

This script handles that in two layers:

  1. EGO-MOTION ESTIMATION. cv2.phaseCorrelate measures how far the whole frame
     shifted between consecutive frames. Victim centroids are compared in a
     frame of reference that has that camera shift subtracted out, so a
     stationary victim reads as stationary even while the camera pans.

  2. FREEZE DURING FAST PANS. When the measured shift is large, phase
     correlation becomes unreliable and the detector's boxes get motion-blurred
     anyway. Rather than trust bad numbers, the stillness timers are FROZEN -
     they neither count up nor reset - and each track is re-anchored to its
     current position. Timing resumes cleanly when the robot stops to look.

The practical consequence: the robot should pause for at least
--critical-seconds when it finds a victim. A robot that never stops turning can
legitimately never confirm a level 5, and that is correct behaviour rather than
a bug - you genuinely cannot assess "has not moved in five seconds" in a
half-second glance.


SERIAL WIRING NOTE
------------------
Per the project's own wiring plan the ATmega32A has ONE hardware UART, shared
between the HC-05 and the camera link. The laptop bridge (a USB-TTL adapter into
PD0/RXD, through the level shifter) therefore contends with the HC-05. Either
time-multiplex the way the proposal describes - HC-05 for telemetry during the
run, the bridge only during the triage phase at the destination - or move the
HC-05 to a software UART on a spare pin. The firmware in this repo runs the UART
at 9600 baud, 8N1, so that is the default here.

Unlike an Arduino, a bare USB-TTL adapter does not reset the ATmega when the
port opens, so you can start and stop this script freely mid-run.


PROTOCOL
--------
One ASCII byte, sent on change and then repeated as a heartbeat:

    '0'   no victim in frame
    '1'   level 1 - minor      - standing / walking
    '2'   level 2 - moderate   - sitting upright
    '3'   level 3 - serious    - lying down, moving
    '4'   level 4 - severe     - lying still
    '5'   level 5 - critical   - no movement, confirmed over time

The byte always reports the HIGHEST severity currently visible, because that is
the victim who should be rescued first. Use --protocol line to send "T4\\n"
instead, which is easier to parse on the AVR side if you already have a
line-based command handler.

Keys:  q or ESC quit   |   s save a snapshot   |   r reset all triage timers
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import signal
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
from collections import Counter, deque
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

# --------------------------------------------------------------------------
# Constants
# --------------------------------------------------------------------------
# Same colour convention the team's NeuralNetwork.py already uses, so the two
# demos look consistent: green -> yellow -> orange -> red as severity climbs.
LEVEL_COLORS_BGR = {
    1: (0, 200, 0),      # green   - ambulatory
    2: (0, 220, 220),    # yellow  - delayed
    3: (0, 165, 255),    # orange  - serious
    4: (0, 80, 255),     # red     - immediate
    5: (0, 0, 255),      # deep red- expectant / critical
}
FALLBACK_NAMES = {
    1: "L1_minor_ambulatory",
    2: "L2_moderate_seated",
    3: "L3_serious_lying_moving",
    4: "L4_severe_lying_still",
    5: "L5_critical_no_motion",
}
NUM_LEVELS = 5


# ==========================================================================
# Frame acquisition
# ==========================================================================
class _MjpegStream:
    """
    MJPEG-over-HTTP reader that respects the multipart framing.

    Written by hand rather than handed to cv2.VideoCapture because the
    ESP32-CAM's stream trips FFmpeg up on a lot of builds: OpenCV either
    refuses the URL outright or buffers seconds of latency into it.

    It reads each part's Content-Length and takes exactly that many bytes.
    The obvious shortcut - scan for JPEG start (FFD8) and end (FFD9) and take
    what lies between - works perfectly on a clean link and fails badly on a
    lossy one: when a frame is cut short, the SOI of frame N pairs with the
    EOI of frame N+1 and the two are handed to the decoder as one buffer. That
    is what "Corrupt JPEG data: N extraneous bytes before marker 0xd9" means,
    and the half-decoded grey smear it produces then gets fed to the model as
    though it were a real picture of the room.

    With the length known, a short part is DROPPED and the reader resynchronises
    on the next boundary instead of merging two frames into nonsense. The
    SOI/EOI scan stays as a fallback for firmware that advertises no boundary.
    """

    SOI = b"\xff\xd8"       # JPEG start of image
    EOI = b"\xff\xd9"       # JPEG end of image

    # Below this, a frame is not a whole picture. Set from measurements on
    # this actual board, not from a rule of thumb:
    #     1063 B  truncated - a strip of picture over a flat field
    #     3859 B  healthy at jpeg_quality 18
    #     6046 B  healthy at jpeg_quality 12
    # so the threshold has to sit above the truncated case and comfortably
    # below the most compressed healthy one. 2500 does that. Raising it to
    # 4000 would have called every quality-18 frame truncated.
    TINY_BYTES = 2500
    HEADER_END = b"\r\n\r\n"

    # The ESP32-CAM is a device on your LAN, so a system HTTP proxy (corporate
    # laptop, VPN, a stray http_proxy in the shell) must not be used to reach
    # it - urllib would honour it by default and the stream would never open.
    _DIRECT = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def __init__(self, url: str, timeout: float = 5.0, max_buffer: int = 4_000_000,
                 use_proxy: bool = False):
        opener = urllib.request.urlopen if use_proxy else self._DIRECT.open
        self._response = opener(url, timeout=timeout)
        self._buffer = bytearray()
        self._max_buffer = max_buffer
        self.dropped = 0          # parts thrown away as unusable
        # JPEG sizes, so a TRUNCATED frame can be told from a lost one. A
        # healthy QVGA frame at quality 12 is roughly 15-25 kB; a sensor that
        # stops clocking part way through still produces a valid little JPEG
        # of a few hundred bytes to a few kB, which decodes to a strip of
        # picture over a flat field. The decoder cannot object to that - it is
        # a perfectly good JPEG of a broken image - so size is the only signal.
        self.bytes_total = 0
        self.frames_ok = 0
        self.smallest = None
        self.tiny = 0             # frames far too small to be a whole picture

        content_type = ""
        try:
            content_type = self._response.headers.get("Content-Type", "") or ""
        except Exception:
            pass
        match = re.search(r"boundary=([^;\s]+)", content_type, re.I)
        self._boundary = (b"--" + match.group(1).strip('"').encode("ascii", "ignore")
                          if match else None)

    # -- framing ---------------------------------------------------------
    def _next_part(self):
        """
        Try to cut one complete part off the front of the buffer.

        Returns (jpeg_bytes_or_None, bytes_to_consume). (None, 0) means "need
        more data"; (None, n) means "drop these n bytes and resynchronise".
        """
        buf = self._buffer
        if self._boundary is None:
            return self._next_part_by_markers()

        start = buf.find(self._boundary)
        if start == -1:
            return None, 0
        header_end = buf.find(self.HEADER_END, start)
        if header_end == -1:
            return None, 0

        headers = bytes(buf[start:header_end])
        body_start = header_end + len(self.HEADER_END)

        match = re.search(rb"Content-Length:\s*(\d+)", headers, re.I)
        if match:
            length = int(match.group(1))
            if len(buf) < body_start + length:
                return None, 0                      # wait for the whole part
            return bytes(buf[body_start:body_start + length]), body_start + length

        # No length given: take everything up to the NEXT boundary, which is
        # still exact framing - just discovered the slow way. Trim back to the
        # last EOI, because the part body carries the CRLF the sender writes
        # after the image, and a JPEG that does not END at its end marker is
        # indistinguishable here from one the link cut short.
        nxt = buf.find(self._boundary, body_start)
        if nxt == -1:
            return None, 0
        body = buf[body_start:nxt]
        last = body.rfind(self.EOI)
        if last != -1:
            body = body[:last + 2]
        return bytes(body), nxt

    def _next_part_by_markers(self):
        """Fallback for a stream that advertises no boundary at all."""
        buf = self._buffer
        start = buf.find(self.SOI)
        if start == -1:
            return None, 0
        end = buf.find(self.EOI, start + 2)
        if end == -1:
            return None, 0
        return bytes(buf[start:end + 2]), end + 2

    def read_frame(self):
        """Block until one complete, decodable JPEG arrives; raise on disconnect."""
        while True:
            jpeg, consume = self._next_part()
            if consume:
                del self._buffer[:consume]
            if jpeg is not None:
                # A part that does not start and end like a JPEG was cut short
                # by the link. Drop it rather than hand the decoder something
                # it will turn into a grey smear.
                if jpeg.startswith(self.SOI) and jpeg.endswith(self.EOI):
                    frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8),
                                         cv2.IMREAD_COLOR)
                    if frame is not None:
                        self.frames_ok += 1
                        self.bytes_total += len(jpeg)
                        if self.smallest is None or len(jpeg) < self.smallest:
                            self.smallest = len(jpeg)
                        if len(jpeg) < self.TINY_BYTES:
                            self.tiny += 1
                        return frame
                self.dropped += 1
                continue
            if consume:
                continue

            # read1() returns as soon as any bytes are available; read() would
            # block until the full request size, adding latency to every frame.
            reader = getattr(self._response, "read1", self._response.read)
            chunk = reader(8192)
            if not chunk:
                raise ConnectionError("MJPEG stream closed by the camera")
            self._buffer.extend(chunk)

            # Guard against a stream that is not actually MJPEG, or a lost sync
            # that would otherwise grow this buffer without bound.
            if len(self._buffer) > self._max_buffer:
                anchor = (self._buffer.rfind(self._boundary) if self._boundary
                          else self._buffer.rfind(self.SOI))
                if anchor > 0:
                    del self._buffer[:anchor]
                else:
                    self._buffer.clear()
                self.dropped += 1

    def close(self):
        try:
            self._response.close()
        except Exception:
            pass


class FrameGrabber(threading.Thread):
    """
    Pulls frames in a background thread and keeps only the newest one.

    This matters more than it looks. If the main loop called read() directly,
    every frame the camera sent while YOLO was busy would sit in a buffer and be
    processed later - so the display drifts further and further behind reality,
    and a "5 second" stillness timer ends up measuring 5 seconds of stale video.
    Holding one slot and overwriting it means inference always runs on what the
    camera is looking at right now, and dropped frames simply never existed.

    For FILE sources that behaviour is wrong (you want every frame of a test
    clip), so file playback switches to lossless hand-off instead.
    """

    def __init__(self, source, reader: str = "auto", timeout: float = 5.0,
                 rotate: int = 0, use_proxy: bool = False):
        super().__init__(daemon=True)
        self.source = source
        self.reader = reader
        self.timeout = timeout
        self.rotate = rotate
        self.use_proxy = use_proxy

        self.is_url = isinstance(source, str) and source.lower().startswith(("http://", "https://"))
        self.is_file = (not self.is_url) and isinstance(source, str) and Path(source).exists()

        self._lock = threading.Lock()
        self._frame = None
        self._seq = 0
        # NOT self._stop: threading.Thread already has a private _stop() method,
        # and shadowing it with an Event breaks join() and is_alive().
        self._stop_event = threading.Event()
        self._consumed = threading.Event()
        self._consumed.set()
        self.status = "starting"
        self.reconnects = 0
        self._connection_frames = 0   # frames delivered by the CURRENT connection
        self._empty_connections = 0   # consecutive connections that gave no frames
        self._mjpeg_worked = False    # this endpoint has spoken MJPEG before
        self._empty_polls = 0         # snapshot polls that returned no JPEG
        self.frame_bytes_avg = 0.0    # mean JPEG size, for truncation
        self.frame_bytes_min = 0
        self.tiny_frames = 0

    # -- public API ------------------------------------------------------
    def read(self):
        """Return (seq, frame). seq is unchanged when no new frame arrived."""
        with self._lock:
            frame, seq = self._frame, self._seq
        self._consumed.set()
        return seq, frame

    def stop(self):
        self._stop_event.set()
        self._consumed.set()

    # -- internals -------------------------------------------------------
    def _publish(self, frame):
        self._connection_frames += 1
        if self._connection_frames == 1 and self.reconnects:
            print(f"[stream] recovered after {self.reconnects} reconnect attempt(s)")
        if self.rotate:
            rotations = {90: cv2.ROTATE_90_CLOCKWISE,
                         180: cv2.ROTATE_180,
                         270: cv2.ROTATE_90_COUNTERCLOCKWISE}
            frame = cv2.rotate(frame, rotations[self.rotate])
        with self._lock:
            self._frame = frame
            self._seq += 1
        if self.is_file:
            # Lossless hand-off: wait for the main loop to take this frame
            # before decoding the next one, so a slow CPU cannot silently skip
            # the part of the clip you were trying to test.
            self._consumed.clear()
            self._consumed.wait(timeout=5.0)

    def _run_mjpeg(self) -> None:
        stream = _MjpegStream(self.source, timeout=self.timeout,
                              use_proxy=self.use_proxy)
        warned = False
        try:
            while not self._stop_event.is_set():
                self._publish(stream.read_frame())
                self._mjpeg_worked = True
                self.status = "streaming (mjpeg)"

                if stream.frames_ok:
                    self.frame_bytes_avg = stream.bytes_total / stream.frames_ok
                    self.frame_bytes_min = stream.smallest or 0
                    self.tiny_frames = stream.tiny

                # Say it once, early, and say what it means. A truncated frame
                # decodes without complaint, so nothing else in the pipeline
                # will ever notice that the bottom of every picture is blank.
                if (not warned and stream.frames_ok >= 30
                        and stream.tiny * 2 >= stream.frames_ok):
                    warned = True
                    print(f"[stream] {stream.tiny} of {stream.frames_ok} frames are "
                          f"under {stream.TINY_BYTES} bytes "
                          f"(mean {self.frame_bytes_avg:.0f}, "
                          f"smallest {self.frame_bytes_min}).",
                          file=sys.stderr)
                    print(f"[stream] The sensor is stopping part way through each "
                          f"frame - that is the grey band under a strip of real "
                          f"picture. It is NOT the network.", file=sys.stderr)
                    print(f"[stream] Commonest cause is the supply sagging while "
                          f"the servo draws current. Test it: stop the servo with "
                          f"/scan?cmd=stop and see if the frames come good.",
                          file=sys.stderr)
        finally:
            stream.close()

    def _note_bad_poll(self, why: str) -> None:
        """Count a snapshot poll that produced no usable frame, and say so
        occasionally. Silence here would look like a slow camera rather than a
        failing one."""
        self._empty_polls += 1
        if self._empty_polls in (10, 100, 1000):
            print(f"[stream] {self._empty_polls} snapshot polls with no image "
                  f"({why}). The camera is failing to capture, not the network.",
                  file=sys.stderr)

    def _run_snapshot(self) -> None:
        """Poll a single-frame JPEG endpoint (/capture) over and over.

        The ESP32-CAM's :81/stream handler can accept a connection and then
        close it without writing a byte, while /capture on port 80 keeps
        serving perfectly good frames. Rather than depend on the stream task,
        ask for one frame at a time. It costs a TCP connection per frame and
        so runs slower than MJPEG, but it works when the stream server will
        not, and the triage model is the bottleneck anyway.
        """
        opener = (urllib.request.urlopen if self.use_proxy
                  else _MjpegStream._DIRECT.open)
        while not self._stop_event.is_set():
            try:
                response = opener(self.source, timeout=self.timeout)
                try:
                    payload = response.read()
                finally:
                    response.close()
            except urllib.error.HTTPError as exc:
                # The board answers 500 when a single capture fails. That is one
                # bad frame, not a dead endpoint: swallow it and poll again,
                # instead of tearing the reader down and waiting out a backoff.
                self._note_bad_poll(f"HTTP {exc.code}")
                time.sleep(0.2)
                continue
            # A failed capture comes back as a short HTML error body, not a
            # JPEG. Treat it as a dropped frame instead of feeding garbage to
            # the decoder - the next poll usually succeeds.
            if not (payload[:2] == b"\xff\xd8" and len(payload) > 512):
                self._note_bad_poll(f"{len(payload)} bytes, not a JPEG")
                time.sleep(0.2)
                continue
            frame = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8),
                                 cv2.IMREAD_COLOR)
            if frame is None:
                self._note_bad_poll("JPEG would not decode")
                continue
            self._empty_polls = 0
            self._publish(frame)
            self.status = "streaming (snapshot)"

    def _run_opencv(self) -> None:
        capture = cv2.VideoCapture(self.source)
        if not capture.isOpened():
            raise ConnectionError(f"OpenCV could not open source {self.source!r}")
        try:
            # Ask for the shallowest possible driver-side buffer. Not every
            # backend honours it, which is exactly why the thread above exists.
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass

        # Pace file playback at its native frame rate; a live camera paces itself.
        delay = 0.0
        if self.is_file:
            fps = capture.get(cv2.CAP_PROP_FPS) or 0.0
            delay = 1.0 / fps if 1.0 < fps < 240.0 else 1.0 / 25.0

        try:
            while not self._stop_event.is_set():
                ok, frame = capture.read()
                if not ok or frame is None:
                    if self.is_file:
                        self.status = "end of file"
                        self._stop_event.set()
                        return
                    raise ConnectionError("frame read failed")
                self._publish(frame)
                self.status = "streaming (opencv)"
                if delay:
                    time.sleep(delay)
        finally:
            capture.release()

    def run(self):
        backoff = 1.0
        while not self._stop_event.is_set():
            try:
                self.status = "connecting"
                self._connection_frames = 0
                if self.reader == "snapshot" or (
                        self.reader == "auto" and self.is_url
                        and self.source.rstrip("/").endswith("/capture")):
                    # A single-frame endpoint. Polling it is the fallback when
                    # the board's MJPEG stream server will not serve.
                    self._run_snapshot()
                elif self.reader == "mjpeg" or (self.reader == "auto" and self.is_url):
                    try:
                        self._run_mjpeg()
                    except (urllib.error.URLError, socket.timeout, ConnectionError,
                            OSError, ValueError) as exc:
                        if self.reader == "mjpeg" or self._mjpeg_worked:
                            # Once this endpoint has actually delivered frames we
                            # KNOW it speaks MJPEG. A later failure means it went
                            # away - a rebooting ESP32, usually a brownout - not
                            # that we guessed the protocol wrong. Falling back to
                            # OpenCV then just wastes a second per retry and
                            # fills the log with a second, unrelated error.
                            raise
                        # Might not be an MJPEG endpoint at all - let OpenCV try,
                        # it handles RTSP and plain HTTP video too.
                        print(f"[stream] MJPEG reader failed ({exc}); trying OpenCV",
                              file=sys.stderr)
                        self._run_opencv()
                else:
                    self._run_opencv()
            except Exception as exc:
                if self._stop_event.is_set():
                    break
                # A connection that actually delivered frames earns a fresh
                # backoff ladder. Without this, a stream that ran happily for an
                # hour and then blipped once would still be made to wait the
                # full 10 s, because the ladder only ever grew.
                if self._connection_frames:
                    backoff = 1.0
                    self._empty_connections = 0
                else:
                    self._empty_connections += 1
                self.reconnects += 1
                if self.reconnects in (5, 20, 50):
                    print(f"[stream] {self.reconnects} reconnects - {self._diagnose()}",
                          file=sys.stderr)
                self.status = f"reconnecting in {backoff:.0f}s"
                print(f"[stream] lost ({exc}); reconnecting in {backoff:.0f}s "
                      f"(attempt {self.reconnects})", file=sys.stderr)
                if self._stop_event.wait(backoff):
                    break
                backoff = min(backoff * 2.0, 10.0)
        self.status = "stopped"

    def _diagnose(self) -> str:
        """Guess why the stream keeps dying, from how the connections failed.

        The two failure shapes look alike in the log but have opposite fixes, so
        it is worth telling them apart rather than always blaming the supply.
        """
        if self._empty_connections >= self.reconnects:
            # Every attempt was accepted and then closed without a single frame.
            # The ESP32-CAM stream handler serves ONE client at a time, so a
            # browser tab left open on :81 produces exactly this, forever.
            return ("every connection was accepted and then closed with zero "
                    "frames. The ESP32-CAM serves ONE stream client at a time - "
                    "close any browser tab pointed at the camera and view the "
                    "annotated stream on --serve-port instead.")
        return ("if the ESP32 is resetting rather than the WiFi dropping, this "
                "is usually POWER: give the camera and the servo their own "
                "supplies, sharing only ground.")


# ==========================================================================
# Serial bridge to the ATmega32A
# ==========================================================================
class SerialBridge:
    """
    One ASCII byte out, with the failure modes a live demo actually hits.

    Everything here is best-effort by design: a triage system that stops
    analysing video because somebody unplugged a USB cable is worse than one
    that keeps analysing and reconnects quietly. Every failure is reported once
    and then retried on a timer.
    """

    def __init__(self, port: str | None, baud: int = 9600, protocol: str = "byte",
                 heartbeat: float = 2.0, min_interval: float = 0.15,
                 idle_code: str = "0", line_prefix: str = "T"):
        self.port = port
        self.baud = baud
        self.protocol = protocol
        self.line_prefix = line_prefix
        self.heartbeat = heartbeat
        self.min_interval = min_interval
        self.idle_code = idle_code

        self._serial = None
        self._last_code: str | None = None
        self._last_send = 0.0
        self._next_open_attempt = 0.0
        self._warned = False
        self._bad_code_warned = False
        # Every byte this bridge is ever allowed to put on the wire.
        self.valid_codes = {idle_code} | {str(n) for n in range(1, NUM_LEVELS + 1)}
        self.status = "disabled" if not port else "not opened"
        self.sent_count = 0

    def _ensure_open(self) -> bool:
        if self.port is None:
            return False
        if self._serial is not None:
            return True
        now = time.monotonic()
        if now < self._next_open_attempt:
            return False
        try:
            import serial  # pyserial
        except ImportError:
            if not self._warned:
                print("[serial] pyserial not installed - running without the UART "
                      "bridge. pip install pyserial", file=sys.stderr)
                self._warned = True
            self.status = "pyserial missing"
            self._next_open_attempt = now + 30.0
            return False
        try:
            self._serial = serial.Serial(self.port, self.baud, timeout=0,
                                         write_timeout=0.5)
            self.status = f"{self.port} @ {self.baud}"
            self._warned = False
            print(f"[serial] open on {self.port} at {self.baud} baud")
            return True
        except Exception as exc:
            if not self._warned:
                print(f"[serial] could not open {self.port}: {exc}\n"
                      f"[serial] continuing without the bridge; will keep retrying",
                      file=sys.stderr)
                self._warned = True
            self.status = "unavailable"
            self._next_open_attempt = now + 3.0
            return False

    def send(self, code: str) -> None:
        """
        Send a code, rate-limited.

        Two rules: never faster than min_interval (30 fps of bytes would swamp a
        9600-baud link shared with the HC-05), and repeat unchanged codes every
        heartbeat seconds so the AVR can tell "still level 4" from "the laptop
        died".
        """
        # Last line of defence. The AVR switch-cases on this byte, so an
        # unexpected value is worse than no value: refuse it and report idle.
        if code not in self.valid_codes:
            if not self._bad_code_warned:
                print(f"[serial] refusing to send invalid code {code!r}; "
                      f"sending {self.idle_code!r} instead", file=sys.stderr)
                self._bad_code_warned = True
            code = self.idle_code

        now = time.monotonic()
        changed = code != self._last_code
        due = (now - self._last_send) >= self.heartbeat
        if not changed and not due:
            return
        if changed and (now - self._last_send) < self.min_interval:
            return
        if not self._ensure_open():
            self._last_code = code           # remember intent even when offline
            self._last_send = now
            return

        payload = code.encode("ascii") if self.protocol == "byte" \
            else f"{self.line_prefix}{code}\n".encode("ascii")
        try:
            self._serial.write(payload)
            self._serial.flush()
            self._last_code = code
            self._last_send = now
            self.sent_count += 1
            if changed:
                print(f"[serial] -> {payload!r}")
        except Exception as exc:
            print(f"[serial] write failed ({exc}); will reopen", file=sys.stderr)
            self.close()
            self.status = "write failed"
            self._next_open_attempt = time.monotonic() + 3.0

    def close(self):
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None


# ==========================================================================
# Re-serving the annotated video to a dashboard
# ==========================================================================
class TriageWebServer:
    """
    Serves the ANNOTATED frames, plus a JSON status feed, over HTTP.

    The ESP32's own stream handler serves one client at a time, so a dashboard
    cannot watch the camera while this script is also consuming it - they fight
    over the socket and both stutter. Re-serving from here solves that and is
    better anyway: the page receives frames that already have the boxes, levels
    and stillness bars drawn on them, so the browser does no vision work and the
    overlay can never disagree with what the triage engine actually decided.

    Endpoints:
      /stream   annotated MJPEG
      /status   JSON: fps, priority, and a row per tracked victim
    """

    def __init__(self, port: int, quality: int = 70):
        self.port = port
        self.quality = quality
        self._lock = threading.Condition()
        self._jpeg: bytes | None = None
        self._status: dict = {}
        self._seq = 0
        self._server = None
        self._thread = None
        self.clients = 0

    # -- called from the main loop ---------------------------------------
    def publish(self, frame, status: dict) -> None:
        ok, buf = cv2.imencode(".jpg", frame,
                               [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
        if not ok:
            return
        with self._lock:
            self._jpeg = buf.tobytes()
            self._status = status
            self._seq += 1
            self._lock.notify_all()

    def _wait_for_frame(self, last_seq: int, timeout: float = 5.0):
        with self._lock:
            if self._seq == last_seq:
                self._lock.wait(timeout)
            return self._seq, self._jpeg

    def start(self) -> None:
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

        outer = self
        boundary = "triageframe"

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *args):
                pass          # the main loop's own output is the useful log

            def _cors(self):
                # The dashboard is opened from disk (origin "null"), so it needs
                # an explicit allow or every fetch fails silently.
                self.send_header("Access-Control-Allow-Origin", "*")

            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/status", "/status/"):
                    with outer._lock:
                        body = json.dumps(outer._status).encode("ascii")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self._cors()
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path not in ("/stream", "/stream/", "/"):
                    self.send_error(404)
                    return

                self.send_response(200)
                self.send_header("Content-Type",
                                 f"multipart/x-mixed-replace; boundary={boundary}")
                self.send_header("Cache-Control", "no-store")
                self._cors()
                self.end_headers()

                outer.clients += 1
                last = -1
                try:
                    while True:
                        last, jpeg = outer._wait_for_frame(last)
                        if jpeg is None:
                            continue
                        self.wfile.write(f"--{boundary}\r\n".encode())
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(
                            f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                        self.wfile.write(jpeg)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass      # the dashboard closed the tab; not an error
                finally:
                    outer.clients = max(0, outer.clients - 1)

        self._server = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
        self._server.daemon_threads = True
        self._thread = threading.Thread(target=self._server.serve_forever,
                                        daemon=True)
        self._thread.start()
        print(f"[web] dashboard feed on http://localhost:{self.port}/stream")
        print(f"[web] status JSON   on http://localhost:{self.port}/status")

    def stop(self) -> None:
        if self._server is not None:
            try:
                self._server.shutdown()
                self._server.server_close()
            except Exception:
                pass
        with self._lock:
            self._lock.notify_all()


# ==========================================================================
# Talking to the ESP32 over WiFi (replaces the serial bridge and the HC-05)
# ==========================================================================
class Esp32Bridge(threading.Thread):
    """
    Sends the triage level, and servo hold/resume, to the ESP32 over HTTP.

    Two jobs the HC-05 used to do, now over the one radio that is already
    there:

      * The triage level goes to the ESP32, which forwards it down its UART to
        the ATmega32A. The AVR sees the same byte it always did - it cannot tell
        that the last hop stopped being Bluetooth.
      * The servo is told to HOLD as soon as a victim is confirmed, and to
        resume once the frame is clear. That closes the loop: the camera sweeps
        quickly until it finds somebody, then stops and stares for as long as
        the stillness timer needs. Blind step-and-dwell spends most of its time
        observing empty space; this spends it on victims.

    Everything runs on this thread, never the inference loop. An HTTP round trip
    to a busy ESP32 can take hundreds of milliseconds, and blocking the main
    loop for that would cost frames and stall the stillness timers that the
    whole decision rests on. Requests coalesce: if the state changes faster than
    the ESP32 can answer, only the newest value is sent.
    """

    def __init__(self, host: str, port: int = 82, heartbeat: float = 2.0,
                 timeout: float = 1.5, idle_code: str = "0"):
        super().__init__(daemon=True)
        self.host = host
        self.port = port
        self.heartbeat = heartbeat
        self.timeout = timeout
        self.idle_code = idle_code

        self._want_code = idle_code
        self._want_hold = False
        self._sent_code: str | None = None
        self._sent_hold: bool | None = None
        self._last_code_send = 0.0
        self._stop_event = threading.Event()
        self._wake = threading.Event()

        self.status = f"{host}:{port}"
        self.sent_count = 0
        self.errors = 0
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    # -- called from the inference loop; must never block -----------------
    def set_level(self, code: str) -> None:
        if code != self._want_code:
            self._want_code = code
            self._wake.set()

    def set_hold(self, hold: bool) -> None:
        if hold != self._want_hold:
            self._want_hold = hold
            self._wake.set()

    def stop(self) -> None:
        self._stop_event.set()
        self._wake.set()

    # -- internals --------------------------------------------------------
    def _get(self, path: str) -> bool:
        try:
            with self._opener.open(f"http://{self.host}:{self.port}{path}",
                                   timeout=self.timeout):
                pass
            return True
        except Exception as exc:
            self.errors += 1
            if self.errors <= 3 or self.errors % 25 == 0:
                print(f"[esp32] {path} failed ({exc})", file=sys.stderr)
            self.status = "unreachable"
            return False

    def run(self) -> None:
        while not self._stop_event.is_set():
            now = time.monotonic()

            if self._want_hold != self._sent_hold:
                cmd = "hold" if self._want_hold else "resume"
                if self._get(f"/scan?cmd={cmd}"):
                    self._sent_hold = self._want_hold
                    self.status = f"{self.host}:{self.port}"
                    print(f"[esp32] servo {cmd}")

            due = (now - self._last_code_send) >= self.heartbeat
            if self._want_code != self._sent_code or due:
                code = self._want_code
                if self._get(f"/triage?level={code}"):
                    if code != self._sent_code:
                        print(f"[esp32] -> level {code}")
                    self._sent_code = code
                    self._last_code_send = now
                    self.sent_count += 1
                    self.status = f"{self.host}:{self.port}"

            self._wake.wait(0.2)
            self._wake.clear()


def should_hold_servo(states, hold_from_level: int) -> bool:
    """
    True while a victim worth stopping for is in frame.

    Only CONFIRMED tracks count, for the same reason the priority byte ignores
    unconfirmed ones: a single frame of a false positive should not stop the
    robot's sweep.
    """
    return any(s.confirmed and s.reported_level >= hold_from_level for s in states)


# ==========================================================================
# Ego-motion (camera pan) estimation
# ==========================================================================
class EgoMotionEstimator:
    """
    Estimates how far the whole frame moved between consecutive frames.

    cv2.phaseCorrelate finds the translation between two images in the frequency
    domain. It is cheap (one FFT pair on a downscaled grey image), it does not
    care about content, and for the pure horizontal pan a rotating robot
    produces it is close to exact. It also hands back a confidence number, which
    is what lets us refuse to trust it during a blurred fast turn.
    """

    def __init__(self, downscale_width: int = 160, response_floor: float = 0.05):
        self.downscale_width = downscale_width
        self.response_floor = response_floor
        self._previous = None
        self._window = None
        self._scale = 1.0

    def update(self, frame_bgr) -> tuple[float, float, bool]:
        """Return (dx, dy, reliable) in FULL-RESOLUTION pixels."""
        height, width = frame_bgr.shape[:2]
        if width == 0 or height == 0:
            return 0.0, 0.0, False

        scale = self.downscale_width / float(width)
        small = cv2.resize(frame_bgr, (self.downscale_width,
                                       max(1, int(round(height * scale)))))
        grey = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).astype(np.float32)

        if self._previous is None or self._previous.shape != grey.shape:
            # Resolution changed (or first frame): restart, and rebuild the
            # Hanning window that stops the image edges producing false shifts.
            self._previous = grey
            self._window = cv2.createHanningWindow((grey.shape[1], grey.shape[0]),
                                                   cv2.CV_32F)
            self._scale = 1.0 / scale
            return 0.0, 0.0, False

        try:
            (dx, dy), response = cv2.phaseCorrelate(self._previous, grey, self._window)
        except cv2.error:
            self._previous = grey
            return 0.0, 0.0, False

        self._previous = grey
        reliable = bool(response >= self.response_floor)
        return float(dx) * self._scale, float(dy) * self._scale, reliable

    def reset(self):
        self._previous = None


# ==========================================================================
# Triage state machine
# ==========================================================================
@dataclass
class VictimState:
    """One victim, as reported to the display and the serial bridge."""
    track_id: int
    xyxy: tuple[float, float, float, float]
    detected_level: int          # what the model said, after vote smoothing
    reported_level: int          # after temporal escalation
    confidence: float
    still_seconds: float
    frames_seen: int
    escalated: bool
    frozen: bool                 # timer paused because the camera is panning
    confirmed: bool              # seen long enough to be worth acting on


@dataclass
class _Track:
    track_id: int
    votes: deque = field(default_factory=lambda: deque(maxlen=9))
    anchor: tuple[float, float] | None = None
    still_seconds: float = 0.0
    frames_seen: int = 0
    first_seen: float = 0.0
    last_seen: float = 0.0
    last_xyxy: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    last_conf: float = 0.0
    frozen: bool = False
    last_reported: int = 0


class TriageEngine:
    """
    Turns per-frame detections into stable, time-aware severity decisions.

    Three jobs:
      1. SMOOTH the model's class over a short vote window, because a detector
         that flickers between level 3 and level 4 on alternate frames would
         otherwise restart the escalation timer forever.
      2. MEASURE STILLNESS in a camera-motion-compensated frame of reference.
      3. ESCALATE level 4 to level 5 once stillness passes the threshold.

    It deliberately knows nothing about YOLO, OpenCV windows or serial ports, so
    the timing rules can be unit-tested with synthetic detections.
    """

    def __init__(self, critical_seconds: float = 5.0, escalate_from: int = 4,
                 max_level: int = NUM_LEVELS,
                 still_px: float = 12.0, still_frac: float = 0.06,
                 vote_window: int = 9, min_frames: int = 3, track_ttl: float = 2.0,
                 pan_frac: float = 0.012, ego_mode: str = "full",
                 escalate_lying: bool = False, severe_seconds: float = 3.0,
                 demote_moving: bool = False):
        self.critical_seconds = critical_seconds
        self.escalate_from = escalate_from
        # Ceiling on severity. Set to 3 to run posture-only: the stillness
        # timer stops producing levels 4 and 5, so what the robot reports is
        # exactly what the model saw this frame, with no temporal state to
        # explain or to go wrong in a demo.
        self.max_level = max(1, min(NUM_LEVELS, max_level))
        self.still_px = still_px
        self.still_frac = still_frac
        self.vote_window = vote_window
        self.min_frames = min_frames
        self.track_ttl = track_ttl
        self.pan_frac = pan_frac
        self.ego_mode = ego_mode
        self.escalate_lying = escalate_lying
        self.severe_seconds = severe_seconds
        self.demote_moving = demote_moving

        self._tracks: dict[int, _Track] = {}
        self._cumulative_shift = np.zeros(2, dtype=np.float64)
        self.camera_moving = False
        self.events: list[dict] = []
        self.ignored_detections = 0

    def reset(self):
        self._tracks.clear()
        self._cumulative_shift[:] = 0.0
        self.camera_moving = False

    def update(self, detections, frame_shape, ego_shift, dt: float,
               now: float) -> list[VictimState]:
        """
        detections: iterable of (track_id, xyxy, class_id, confidence)
        ego_shift : (dx, dy, reliable) from EgoMotionEstimator
        dt        : wall-clock seconds since the previous update
        """
        height, width = frame_shape[:2]
        dx, dy, reliable = ego_shift

        # A pan is judged as a fraction of frame width so the threshold does not
        # need re-tuning when the ESP32-CAM resolution changes.
        pan_threshold = self.pan_frac * width
        self.camera_moving = (self.ego_mode != "off" and reliable
                              and math.hypot(dx, dy) > pan_threshold)

        if self.ego_mode == "full" and reliable and not self.camera_moving:
            # Track the camera's drift so a stationary victim keeps a constant
            # compensated position. During a fast pan the estimate is unreliable
            # and every track is re-anchored below anyway, so it is skipped.
            self._cumulative_shift += (dx, dy)

        states: list[VictimState] = []
        for track_id, xyxy, class_id, confidence in detections:
            # Ignore anything that is not one of the five severity classes.
            # Loading the wrong weights (say the 80-class COCO base model) would
            # otherwise turn "class 5 = bus" into "severity level 6" and put a
            # byte on the wire that the ATmega has no case for. A non-victim
            # class is dropped rather than clamped: clamping would invent a
            # victim that the model never saw.
            if not 0 <= int(class_id) < NUM_LEVELS:
                self.ignored_detections += 1
                continue

            track = self._tracks.get(track_id)
            if track is None:
                track = _Track(track_id=track_id,
                               votes=deque(maxlen=self.vote_window),
                               first_seen=now)
                self._tracks[track_id] = track

            track.votes.append(int(class_id))
            track.frames_seen += 1
            track.last_seen = now
            track.last_xyxy = tuple(float(v) for v in xyxy)
            track.last_conf = float(confidence)

            x1, y1, x2, y2 = track.last_xyxy
            centroid = np.array([(x1 + x2) / 2.0, (y1 + y2) / 2.0])
            compensated = centroid - self._cumulative_shift

            # Scale the "has it moved?" threshold with apparent size: a victim
            # 10 m away shifts a handful of pixels for the same real movement
            # that moves a close-up victim across half the frame.
            diagonal = math.hypot(x2 - x1, y2 - y1)
            threshold = max(self.still_px, self.still_frac * diagonal)

            if track.anchor is None:
                track.anchor = (float(compensated[0]), float(compensated[1]))

            if self.camera_moving:
                # Freeze: neither count up nor reset. Re-anchor so that whatever
                # drift the unreliable estimate introduced is discarded.
                track.frozen = True
                track.anchor = (float(compensated[0]), float(compensated[1]))
            else:
                track.frozen = False
                displacement = math.hypot(compensated[0] - track.anchor[0],
                                          compensated[1] - track.anchor[1])
                if displacement > threshold:
                    track.still_seconds = 0.0
                    track.anchor = (float(compensated[0]), float(compensated[1]))
                else:
                    track.still_seconds += dt

            detected_level = self._smoothed_level(track)
            reported_level = self._escalate(detected_level, track)

            if reported_level != track.last_reported and track.frames_seen >= self.min_frames:
                self.events.append({
                    "time": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "track_id": track_id,
                    "from_level": track.last_reported or "",
                    "to_level": reported_level,
                    "detected_level": detected_level,
                    "still_seconds": round(track.still_seconds, 2),
                    "confidence": round(track.last_conf, 3),
                })
                track.last_reported = reported_level

            states.append(VictimState(
                track_id=track_id,
                xyxy=track.last_xyxy,
                detected_level=detected_level,
                reported_level=reported_level,
                confidence=track.last_conf,
                still_seconds=track.still_seconds,
                frames_seen=track.frames_seen,
                escalated=reported_level > detected_level,
                frozen=track.frozen,
                confirmed=track.frames_seen >= self.min_frames,
            ))

        # Forget tracks that have not been seen for a while. The TTL is a grace
        # period, not an immediate drop: a victim briefly hidden behind rubble
        # should keep their stillness timer rather than start from zero.
        stale = [tid for tid, t in self._tracks.items()
                 if (now - t.last_seen) > self.track_ttl]
        for tid in stale:
            del self._tracks[tid]

        return states

    def _smoothed_level(self, track: _Track) -> int:
        """Majority vote over the recent class predictions -> severity level."""
        if not track.votes:
            return 1
        class_id, _count = Counter(track.votes).most_common(1)[0]
        return int(class_id) + 1          # class 0 == level 1, everywhere

    def _escalate(self, detected_level: int, track: _Track) -> int:
        level = detected_level

        # Posture-only mode: no stillness escalation at all. Return early
        # rather than escalating and clamping afterwards, so the timer cannot
        # leak into the result through one of the rules below.
        if self.max_level <= 3:
            return max(1, min(self.max_level, level))

        # Optional: a victim the model calls "lying and moving" who then stops
        # moving is, by the START definition, no longer level 3.
        if self.escalate_lying and level == 3 and track.still_seconds >= self.severe_seconds:
            level = 4

        # The core rule: lying still for long enough means unresponsive.
        if level >= self.escalate_from and track.still_seconds >= self.critical_seconds:
            level = self.max_level

        # Optional: visible movement contradicts "lying still", so step back
        # down. Off by default - a victim with a weak, intermittent movement is
        # safer triaged high than low.
        if self.demote_moving and detected_level >= 4 and not track.frozen \
                and track.still_seconds == 0.0:
            level = min(level, 3)

        # Whatever the rules above did, the result is a severity level and the
        # rest of the system - including one byte on a UART - depends on that.
        return max(1, min(NUM_LEVELS, level))

    @staticmethod
    def priority_level(states: list[VictimState]) -> int | None:
        """
        The highest severity currently visible - the victim to rescue first.

        Only CONFIRMED tracks count. One frame of a false positive should never
        make the robot log a critical victim that was never there.
        """
        confirmed = [s.reported_level for s in states if s.confirmed]
        if not confirmed:
            return None
        return max(1, min(NUM_LEVELS, max(confirmed)))


# ==========================================================================
# Posture from box geometry - the no-training path
# ==========================================================================
# Shown on screen next to the level number. Severity words, not posture words:
# the posture is only how the level was arrived at, and what a viewer of the demo
# needs to read off the frame is the triage decision.
POSTURE_NAMES = {
    1: "MINOR",
    2: "MODERATE",
    3: "SERIOUS",
    4: "SEVERE",
    5: "CRITICAL",
}


# COCO-17 keypoint indices used for the torso vector.
KP_L_SHOULDER, KP_R_SHOULDER, KP_L_HIP, KP_R_HIP = 5, 6, 11, 12


def torso_angle_from_keypoints(kp_xy, kp_conf, kp_conf_min: float):
    """
    Angle of the shoulders-to-hips vector away from vertical, in degrees.

    0 deg is a perfectly upright torso, 90 deg is flat on the ground. Returns
    None when the four keypoints it needs are not confidently visible, which is
    common when a victim is face-down or half behind rubble - the caller then
    falls back to box geometry rather than trusting a guessed skeleton.

    MEASURED on pretrained yolov8n-pose with no fine-tuning: upright people came
    out at 0-18 deg and people lying down at 29-85 deg, so a 45 deg threshold
    separates them with margin on both sides.
    """
    needed = (KP_L_SHOULDER, KP_R_SHOULDER, KP_L_HIP, KP_R_HIP)
    if kp_xy is None or len(kp_xy) <= max(needed):
        return None
    if kp_conf is not None and any(float(kp_conf[i]) < kp_conf_min for i in needed):
        return None

    shoulder_x = (float(kp_xy[KP_L_SHOULDER][0]) + float(kp_xy[KP_R_SHOULDER][0])) / 2.0
    shoulder_y = (float(kp_xy[KP_L_SHOULDER][1]) + float(kp_xy[KP_R_SHOULDER][1])) / 2.0
    hip_x = (float(kp_xy[KP_L_HIP][0]) + float(kp_xy[KP_R_HIP][0])) / 2.0
    hip_y = (float(kp_xy[KP_L_HIP][1]) + float(kp_xy[KP_R_HIP][1])) / 2.0

    dx, dy = hip_x - shoulder_x, hip_y - shoulder_y
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return None      # shoulders and hips landed on the same point
    return abs(math.degrees(math.atan2(abs(dx), abs(dy))))


def posture_class_from_pose(kp_xy, kp_conf, xyxy, frame_shape, lying_deg: float,
                            stand_ratio: float, sit_ratio: float,
                            max_box_frac: float, kp_conf_min: float):
    """
    Posture from a pretrained pose model, falling back to box shape.

    This is the version that uses a real learned model rather than a rule: the
    network locates seventeen body joints, and the angle of the torso between
    them is what decides whether somebody is upright or on the ground. It is far
    more robust than the aspect ratio, because it describes the PERSON rather
    than the rectangle drawn around them - a victim lying diagonally, or one
    whose box is stretched by an outflung arm, still reads correctly.

    The split of labour is deliberate. The torso angle decides upright vs lying,
    which is the distinction triage actually turns on. Standing vs sitting is
    then taken from the box aspect ratio, because both have an upright torso and
    telling them apart from joints alone needs the knees, which are the first
    thing to disappear behind debris.
    """
    angle = torso_angle_from_keypoints(kp_xy, kp_conf, kp_conf_min)
    if angle is None:
        # No trustworthy skeleton - geometry is better than a guess.
        return posture_class_from_box(xyxy, frame_shape, stand_ratio, sit_ratio,
                                      max_box_frac)

    x1, y1, x2, y2 = xyxy
    frame_h, frame_w = frame_shape[:2]
    if ((x2 - x1) * (y2 - y1)) / float(frame_h * frame_w) > max_box_frac:
        return None

    if angle >= lying_deg:
        return 2                                   # level 3 - lying down
    height = max(y2 - y1, 1e-6)
    width = max(x2 - x1, 1e-6)
    return 0 if (height / width) >= stand_ratio else 1   # standing vs sitting


def iou(a, b) -> float:
    """Intersection-over-union of two xyxy boxes."""
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    if inter <= 0:
        return 0.0
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def keypoints_for_box(xyxy, result, min_iou: float = 0.5):
    """
    Find the skeleton belonging to a tracked box.

    The tracker hands back smoothed boxes and does not carry keypoints through,
    so the skeleton has to be matched back to the raw detection it came from.
    Best-IoU is enough here: the tracker's box is a lightly filtered version of
    a box that was in this same frame's results.
    """
    keypoints = getattr(result, "keypoints", None)
    if keypoints is None or keypoints.xy is None or len(keypoints.xy) == 0:
        return None, None
    if result.boxes is None or len(result.boxes) == 0:
        return None, None

    raw_boxes = result.boxes.xyxy.cpu().numpy()
    best_index, best_score = -1, min_iou
    for index, raw in enumerate(raw_boxes):
        score = iou(xyxy, raw)
        if score >= best_score:
            best_index, best_score = index, score
    if best_index < 0:
        return None, None

    xy = keypoints.xy.cpu().numpy()
    conf = keypoints.conf.cpu().numpy() if keypoints.conf is not None else None
    if best_index >= len(xy):
        return None, None
    return xy[best_index], (conf[best_index] if conf is not None else None)


def posture_class_from_box(xyxy, frame_shape, stand_ratio: float, sit_ratio: float,
                           max_box_frac: float):
    """
    Guess posture from the shape of the person's bounding box. No model needed.

    A standing person is tall and narrow; a person lying down is wide and flat.
    That is the whole idea, and it is the same signal classic fall-detection
    papers use before anyone reaches for a neural network. It costs nothing, it
    needs no dataset, and it is available the moment a stock COCO detector gives
    you a person box.

    Returns a class ID (0 = level 1, 1 = level 2, 2 = level 3) or None when the
    box should not be judged at all.

    MEASURED BEHAVIOUR, so you know what you are trusting: full-body standing
    people come out around h/w = 2.6-3.7, which is a strong, clean signal. Two
    things break it, and both are handled here:

      * A box that is CLIPPED by the frame edge, or a close-up that fills the
        frame, has an aspect ratio that describes the crop rather than the
        person. A cropped standing torso measured h/w = 0.51 in testing - which
        reads as "lying down" and would escalate a healthy person to critical.
        Boxes larger than max_box_frac of the frame are refused outright.
      * Detector recall on people lying down is genuinely poor. That is a
        property of the detector, not of this function - lower --conf to help.

    Tune the two thresholds against YOUR camera and YOUR victims: run with
    --posture-from-boxes and read the r=… value printed on each box.
    """
    x1, y1, x2, y2 = xyxy
    width = max(x2 - x1, 1e-6)
    height = max(y2 - y1, 1e-6)

    frame_h, frame_w = frame_shape[:2]
    if (width * height) / float(frame_h * frame_w) > max_box_frac:
        return None          # too close to judge - this is a portrait, not a scene

    ratio = height / width
    if ratio >= stand_ratio:
        return 0             # level 1 - standing / walking
    if ratio >= sit_ratio:
        return 1             # level 2 - sitting upright
    return 2                 # level 3 - lying down


# ==========================================================================
# Tracking back-ends
# ==========================================================================
class _CentroidTracker:
    """
    Dependency-free fallback tracker: greedy nearest-neighbour on box centres.

    Good enough for a handful of victims who are not walking across each other,
    which is the situation this robot is actually in. ByteTrack handles
    occlusion and missed frames better, so it stays the default when available.
    """

    def __init__(self, max_distance_frac: float = 0.12, max_lost: float = 2.0):
        self.max_distance_frac = max_distance_frac
        self.max_lost = max_lost
        self._objects: dict[int, tuple[float, float, float]] = {}  # id -> (x, y, seen)
        self._next_id = 1

    def assign(self, boxes, frame_shape, now: float) -> list[int]:
        height, width = frame_shape[:2]
        max_distance = self.max_distance_frac * max(width, height)

        centroids = [((b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0) for b in boxes]
        assigned: list[int | None] = [None] * len(centroids)
        available = {tid: (x, y) for tid, (x, y, seen) in self._objects.items()
                     if (now - seen) <= self.max_lost}

        # Score every (detection, track) pair, then take them best-first, so one
        # close match cannot be stolen by a worse one that happened to be first.
        pairs = []
        for det_index, (cx, cy) in enumerate(centroids):
            for tid, (tx, ty) in available.items():
                distance = math.hypot(cx - tx, cy - ty)
                if distance <= max_distance:
                    pairs.append((distance, det_index, tid))
        pairs.sort()

        used: set[int] = set()
        for _distance, det_index, tid in pairs:
            if assigned[det_index] is None and tid not in used:
                assigned[det_index] = tid
                used.add(tid)

        out = []
        for det_index, (cx, cy) in enumerate(centroids):
            tid = assigned[det_index]
            if tid is None:
                tid = self._next_id
                self._next_id += 1
            self._objects[tid] = (cx, cy, now)
            out.append(tid)

        for tid in [t for t, (_x, _y, seen) in self._objects.items()
                    if (now - seen) > self.max_lost]:
            del self._objects[tid]
        return out


def _unpack_result(result):
    """(boxes, class_ids, confidences) from an ultralytics result, as plain lists."""
    if result.boxes is None or not len(result.boxes):
        return [], [], []
    boxes = [tuple(float(v) for v in b) for b in result.boxes.xyxy.cpu().numpy()]
    classes = [int(c) for c in result.boxes.cls.cpu().numpy()]
    confidences = [float(c) for c in result.boxes.conf.cpu().numpy()]
    return boxes, classes, confidences


class _CentroidBackend:
    """Uniform tracker interface over the built-in centroid tracker."""

    label = "centroid (built-in)"

    def __init__(self, max_lost: float):
        self._tracker = _CentroidTracker(max_lost=max_lost)

    def update(self, result, frame_shape, now: float) -> list[tuple]:
        boxes, classes, confidences = _unpack_result(result)
        ids = self._tracker.assign(boxes, frame_shape, now)
        return list(zip(ids, boxes, classes, confidences))


class _ByteTrackBackend:
    """
    Uniform tracker interface over ByteTrack, whichever one is installed.

    ByteTrack moved house: supervision deprecated sv.ByteTrack in 0.28 and drops
    it in 0.31, in favour of ByteTrackTracker in the separate `trackers`
    package - which also renamed update_with_detections() to update(). Rather
    than pin a version and break on everyone else's machine, this wraps whatever
    is present behind one method.
    """

    def __init__(self, tracker, update_method, label: str):
        self._tracker = tracker
        self._update = update_method
        self.label = label

    def update(self, result, frame_shape, now: float) -> list[tuple]:
        import supervision as sv

        detections = sv.Detections.from_ultralytics(result)
        tracked = self._update(detections)

        out = []
        for index in range(len(tracked)):
            track_id = tracked.tracker_id[index] if tracked.tracker_id is not None else None
            # A box ByteTrack has seen but not yet confirmed carries no real ID.
            # supervision leaves it None; the trackers package uses -1. Both must
            # be dropped: every unconfirmed box shares that same placeholder, so
            # keeping them would merge unrelated victims into one track and let
            # them overwrite each other's stillness timers.
            if track_id is None or int(track_id) < 0:
                continue
            out.append((
                int(track_id),
                tuple(float(v) for v in tracked.xyxy[index]),
                int(tracked.class_id[index]) if tracked.class_id is not None else 0,
                float(tracked.confidence[index]) if tracked.confidence is not None else 0.0,
            ))
        return out


def build_tracker(preference: str, activation: float, lost_buffer: int,
                  match_threshold: float, min_frames: int, track_ttl: float,
                  frame_rate: int = 30):
    """
    Return a tracker back-end, preferring ByteTrack and degrading gracefully.

    Order: the modern `trackers` package, then the deprecated sv.ByteTrack, then
    the built-in centroid tracker. Any of the three is enough to run the demo.
    """
    if preference == "centroid":
        return _CentroidBackend(max_lost=track_ttl)

    # 1. The current home of ByteTrack.
    try:
        from trackers import ByteTrackTracker

        tracker = ByteTrackTracker(
            lost_track_buffer=lost_buffer,
            frame_rate=frame_rate,
            track_activation_threshold=activation,
            minimum_consecutive_frames=max(1, min(min_frames, 2)),
            minimum_iou_threshold=1.0 - match_threshold,
        )
        return _ByteTrackBackend(tracker, tracker.update, "ByteTrack (trackers pkg)")
    except ImportError:
        pass
    except Exception as exc:
        print(f"[track] trackers.ByteTrackTracker failed ({exc})", file=sys.stderr)

    # 2. The deprecated supervision implementation, still what most installs have.
    try:
        import warnings

        import supervision as sv

        attempts = (
            dict(track_activation_threshold=activation, lost_track_buffer=lost_buffer,
                 minimum_matching_threshold=match_threshold, frame_rate=frame_rate),
            dict(track_thresh=activation, track_buffer=lost_buffer,
                 match_thresh=match_threshold, frame_rate=frame_rate),
            dict(),
        )
        for kwargs in attempts:
            try:
                with warnings.catch_warnings():
                    # It warns loudly about its own deprecation on every call;
                    # we already know, and we already prefer the new package.
                    warnings.simplefilter("ignore", FutureWarning)
                    tracker = sv.ByteTrack(**kwargs)
                return _ByteTrackBackend(tracker, tracker.update_with_detections,
                                         "ByteTrack (supervision, deprecated)")
            except TypeError:
                continue
    except ImportError:
        pass
    except Exception as exc:
        print(f"[track] sv.ByteTrack failed ({exc})", file=sys.stderr)

    print("[track] no ByteTrack available (pip install trackers supervision); "
          "using the built-in centroid tracker", file=sys.stderr)
    return _CentroidBackend(max_lost=track_ttl)


# ==========================================================================
# Drawing
# ==========================================================================
def _short_name(level: int, name: str) -> str:
    """
    Strip the redundant level prefix off a class name for display.

    The class names carry their own level ("L4_severe_lying_still") so that
    data.yaml is readable on its own, but the overlay already prints "L4", and
    "L4 L4_severe_lying_still" is just noise on a 640px frame.
    """
    prefix = f"L{level}_"
    if name.startswith(prefix):
        name = name[len(prefix):]
    return name.replace("_", " ")



def _fit_text(text: str, max_width: int, scale: float, thickness: int = 1) -> tuple[str, int]:
    """Truncate text until it fits max_width; returns (text, measured width)."""
    while text:
        (width, _h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
        if width <= max_width or len(text) <= 4:
            return text, width
        text = text[:-2]
    return text, 0


def draw_overlay(frame, states: list[VictimState], names: dict[int, str],
                 engine: TriageEngine, fps: float, grabber: FrameGrabber,
                 bridge: SerialBridge, priority: int | None,
                 show_ratio: bool = False, extra_by_track: dict | None = None):
    """Boxes, labels, stillness bars and a status HUD."""
    height, width = frame.shape[:2]

    # The HUD band is drawn last, on top of everything. Reserve its height now
    # so a victim standing at the very top of the frame does not get their label
    # painted over by it.
    hud_lines = 3
    hud_line_height = 20
    hud_height = hud_line_height * hud_lines + 8

    for state in states:
        # Clamp to the frame: a detector can put a box slightly outside it, and
        # drawing off-canvas silently loses the label rather than erroring.
        x1 = max(0, min(int(round(state.xyxy[0])), width - 1))
        y1 = max(0, min(int(round(state.xyxy[1])), height - 1))
        x2 = max(0, min(int(round(state.xyxy[2])), width - 1))
        y2 = max(0, min(int(round(state.xyxy[3])), height - 1))

        colour = LEVEL_COLORS_BGR.get(state.reported_level, (255, 255, 255))
        cv2.rectangle(frame, (x1, y1), (x2, y2), colour,
                      3 if state.reported_level >= 4 else 2)

        label = f"#{state.track_id} LEVEL {state.reported_level} " \
                f"{_short_name(state.reported_level, names.get(state.reported_level, ''))}"
        if state.escalated:
            label += f" (was L{state.detected_level})"
        if not state.confirmed:
            label += " ?"
        sub = f"conf {state.confidence:.2f}"
        if show_ratio:
            # The number the posture thresholds are compared against. Printing it
            # turns calibrating --stand-ratio / --sit-ratio from guesswork into
            # reading it off the screen.
            box_w = max(state.xyxy[2] - state.xyxy[0], 1e-6)
            box_h = max(state.xyxy[3] - state.xyxy[1], 1e-6)
            sub += f"   h/w {box_h / box_w:.2f}"
        if extra_by_track:
            extra = extra_by_track.get(state.track_id)
            if extra:
                sub += f"   {extra}"

        label, text_w = _fit_text(label, width - 8, 0.5)
        sub, sub_w = _fit_text(sub, width - 8, 0.4)
        (_tw, text_h), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)

        # Keep the whole label block on screen: slide it left when the box is
        # near the right edge, and drop it inside the box when it is near the top.
        block_w = max(text_w, sub_w) + 8
        block_h = text_h + 18
        block_x = max(0, min(x1, width - block_w))
        block_y = y1 - block_h if y1 - block_h >= 0 else y1
        if block_y < hud_height:
            block_y = min(hud_height, max(0, height - block_h))

        cv2.rectangle(frame, (block_x, block_y),
                      (block_x + block_w, block_y + block_h), colour, -1)
        cv2.putText(frame, label, (block_x + 4, block_y + text_h + 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
        cv2.putText(frame, sub, (block_x + 4, block_y + block_h - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1, cv2.LINE_AA)

        # Stillness timer. Only meaningful for victims who are lying down -
        # a standing victim's timer tells you nothing and clutters the frame.
        if state.detected_level >= 3 or state.reported_level >= 3:
            fraction = min(1.0, state.still_seconds / max(engine.critical_seconds, 1e-6))
            timer_text = f"STILL {state.still_seconds:4.1f}/{engine.critical_seconds:.0f}s"
            if state.frozen:
                timer_text += " [paused: camera moving]"
            elif state.reported_level == NUM_LEVELS:
                timer_text = f"NO MOTION {state.still_seconds:4.1f}s - CRITICAL"
            timer_text, timer_w = _fit_text(timer_text, width - 8, 0.45)

            bar_w = max(60, min(x2 - x1, width - block_x))
            # Below the box normally; tucked inside it when the box runs to the
            # bottom of the frame, so the text is never half off-screen.
            if y2 + 32 < height:
                bar_y = y2 + 6
            else:
                bar_y = max(0, height - 32)
            bar_x = max(0, min(x1, width - bar_w))

            cv2.rectangle(frame, (bar_x, bar_y), (bar_x + bar_w, bar_y + 8),
                          (60, 60, 60), -1)
            cv2.rectangle(frame, (bar_x, bar_y),
                          (bar_x + int(bar_w * fraction), bar_y + 8), colour, -1)
            cv2.putText(frame, timer_text,
                        (max(0, min(bar_x, width - timer_w - 4)), bar_y + 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1, cv2.LINE_AA)

    # ---- HUD ----
    priority_text = f"PRIORITY: L{priority}" if priority else "PRIORITY: none"
    lines = [
        f"{fps:4.1f} FPS   victims: {len(states)}   stream: {grabber.status}",
        f"{priority_text}   serial: {bridge.status} ({bridge.sent_count} sent)",
        f"camera: {'PANNING - timers paused' if engine.camera_moving else 'steady'}",
    ]
    line_height = hud_line_height
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, 0), (width, hud_height), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.5, frame, 0.5, 0, frame)
    for index, line in enumerate(lines):
        line, _w = _fit_text(line, width - 12, 0.5)
        colour = LEVEL_COLORS_BGR.get(priority, (255, 255, 255)) if index == 1 \
            else (255, 255, 255)
        cv2.putText(frame, line, (8, 16 + index * line_height),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
    return frame


# ==========================================================================
# CLI
# ==========================================================================
def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Live ESP32-CAM victim triage with temporal escalation.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    src = p.add_argument_group("source")
    src.add_argument("--source", default="http://192.168.4.1:81/stream",
                     help="ESP32-CAM MJPEG URL, a webcam index like 0, or a "
                          "video file for offline testing.")
    src.add_argument("--reader", choices=["auto", "mjpeg", "opencv", "snapshot"],
                     default="auto",
                     help="Stream reader. 'mjpeg' is the hand-rolled one that "
                          "works best with ESP32-CAM firmware. 'snapshot' polls a "
                          "single-frame endpoint such as http://IP/capture over and "
                          "over - slower, but it works when the board's :81/stream "
                          "server accepts a connection and then closes it. 'auto' "
                          "picks snapshot for any URL ending in /capture.")
    src.add_argument("--timeout", type=float, default=5.0, help="Stream read timeout (s).")
    src.add_argument("--rotate", type=int, choices=[0, 90, 180, 270], default=0,
                     help="Rotate incoming frames - for a sideways-mounted camera.")
    src.add_argument("--use-proxy", action="store_true",
                     help="Honour the system HTTP proxy when opening the stream. "
                          "Off by default: the camera is a LAN device and a "
                          "proxy would black-hole it.")

    mdl = p.add_argument_group("model")
    mdl.add_argument("--model", default="runs/triage/yolov8n_severity/weights/best.pt",
                     help="Trained severity weights (.pt, .onnx, or an "
                          "_openvino_model directory).")
    mdl.add_argument("--conf", type=float, default=0.35, help="Detection confidence threshold.")
    mdl.add_argument("--iou", type=float, default=0.5, help="NMS IoU threshold.")
    mdl.add_argument("--imgsz", type=int, default=640, help="Inference size.")
    mdl.add_argument("--max-det", type=int, default=10, help="Max victims per frame.")
    mdl.add_argument("--device", default=None, help="'cpu', '0', ... Default: auto.")

    trk = p.add_argument_group("tracking")
    trk.add_argument("--tracker", choices=["bytetrack", "centroid"], default="bytetrack",
                     help="bytetrack uses the trackers package (or supervision, "
                          "whichever is installed); centroid is built in and "
                          "needs nothing.")
    trk.add_argument("--track-activation", type=float, default=0.25,
                     help="ByteTrack activation threshold.")
    trk.add_argument("--lost-buffer", type=int, default=45,
                     help="ByteTrack frames to keep a lost track alive.")
    trk.add_argument("--match-threshold", type=float, default=0.8,
                     help="ByteTrack IoU matching threshold.")

    pos = p.add_argument_group("posture from box geometry (no training needed)")
    pos.add_argument("--classifier", choices=["model", "boxes", "pose"], default="model",
                     help="Where severity levels 1-3 come from. 'model' uses the "
                          "classes of a model you trained with train_yolo.py. "
                          "'pose' runs a pretrained pose network and reads the "
                          "torso angle off the skeleton - a real learned model, "
                          "no training, and the most robust of the three; use it "
                          "with --model yolov8n-pose.pt. 'boxes' uses only the "
                          "shape of the person box - the crudest, but it works "
                          "with any detector.")
    pos.add_argument("--lying-deg", type=float, default=45.0,
                     help="Torso angle from vertical, in degrees, at or above "
                          "which a victim counts as lying down. Measured: "
                          "upright 0-18 deg, lying 29-85 deg.")
    pos.add_argument("--kp-conf", type=float, default=0.5,
                     help="Per-keypoint confidence needed before the skeleton is "
                          "trusted. Below it, posture falls back to box shape.")
    pos.add_argument("--posture-from-boxes", action="store_true",
                     help="Ignore the model's classes and derive posture from the "
                          "shape of each person box: tall = standing, square = "
                          "sitting, wide = lying. Lets you run the whole triage "
                          "pipeline on a stock yolov8n.pt with NO dataset and NO "
                          "training. Implies --escalate-lying so that lying + "
                          "still still climbs to levels 4 and 5. Older "
                          "alias for --classifier boxes.")
    pos.add_argument("--stand-ratio", type=float, default=1.8,
                     help="height/width at or above which a person is standing.")
    pos.add_argument("--sit-ratio", type=float, default=1.0,
                     help="height/width at or above which a person is sitting; "
                          "below this they are lying down.")
    pos.add_argument("--max-box-frac", type=float, default=0.6,
                     help="Refuse to judge posture for a box covering more than "
                          "this fraction of the frame - a close-up's aspect ratio "
                          "describes the crop, not the person.")

    tri = p.add_argument_group("triage timing")
    tri.add_argument("--max-level", type=int, default=NUM_LEVELS, choices=[3, 4, 5],
                     help="Highest severity to report. 3 turns off the "
                          "stillness escalation entirely and triages on "
                          "posture alone (levels 1-3) - simpler to explain and "
                          "with no temporal state to go wrong.")
    tri.add_argument("--critical-seconds", type=float, default=5.0,
                     help="Stillness required to promote to level 5.")
    tri.add_argument("--escalate-from", type=int, default=4, choices=[3, 4],
                     help="Lowest level the stillness timer may promote from.")
    tri.add_argument("--still-px", type=float, default=12.0,
                     help="Absolute movement allowance, in pixels.")
    tri.add_argument("--still-frac", type=float, default=0.06,
                     help="Movement allowance as a fraction of the box diagonal. "
                          "The larger of this and --still-px wins.")
    tri.add_argument("--vote-window", type=int, default=9,
                     help="Frames of class history to majority-vote over.")
    tri.add_argument("--min-frames", type=int, default=3,
                     help="Frames before a track counts toward the priority byte.")
    tri.add_argument("--track-ttl", type=float, default=2.0,
                     help="Seconds a track survives unseen before its timer resets.")
    tri.add_argument("--escalate-lying", action="store_true",
                     help="Also promote level 3 to level 4 after --severe-seconds "
                          "of stillness. Off by default: the spec only asks for 4->5.")
    tri.add_argument("--severe-seconds", type=float, default=3.0,
                     help="Stillness for the optional 3 -> 4 promotion.")
    tri.add_argument("--demote-moving", action="store_true",
                     help="Drop a level-4 victim back to 3 when they visibly move. "
                          "Off by default - over-triage is the safer error.")

    ego = p.add_argument_group("camera motion")
    ego.add_argument("--ego-motion", choices=["full", "freeze", "off"], default="full",
                     help="full = compensate for pan AND pause timers during fast "
                          "turns; freeze = only pause; off = trust raw pixel "
                          "coordinates (wrong while the robot rotates).")
    ego.add_argument("--pan-frac", type=float, default=0.012,
                     help="Per-frame frame-shift, as a fraction of width, above "
                          "which the camera counts as panning.")

    ser = p.add_argument_group("serial bridge")
    ser.add_argument("--serial-port", default=None,
                     help="e.g. COM3 or /dev/ttyUSB0. Omitted = no serial.")
    ser.add_argument("--baud", type=int, default=9600,
                     help="Must match the ATmega firmware (9600 in this repo).")
    ser.add_argument("--protocol", choices=["byte", "line"], default="byte",
                     help="byte = '4'; line = a prefix letter, the level and a "
                          "newline, e.g. 'V4\\n'.")
    ser.add_argument("--line-prefix", default="T", metavar="LETTER",
                     help="Command letter for --protocol line. CHECK IT DOES NOT "
                          "COLLIDE with a letter your firmware already parses - "
                          "the tuning console in this project uses B, T, P, D, R, "
                          "C and U, so 'T4' would be read as 'set trim to 4' "
                          "rather than a triage result. 'V' for victim is free.")
    ser.add_argument("--heartbeat", type=float, default=2.0,
                     help="Resend the current code every N seconds.")
    ser.add_argument("--idle-code", default="0",
                     help="Byte sent when no victim is visible.")
    ser.add_argument("--no-serial", action="store_true", help="Disable the bridge.")

    esp = p.add_argument_group("ESP32 over WiFi (replaces the HC-05 link)")
    esp.add_argument("--esp32-host", default=None, metavar="IP",
                     help="Send the triage level to the ESP32 over WiFi instead "
                          "of down a serial port. The ESP32 forwards it to the "
                          "ATmega32A on its UART, so the AVR sees the same byte "
                          "it always did. Typically 192.168.4.1.")
    esp.add_argument("--esp32-port", type=int, default=82,
                     help="Port of the ESP32's control server (NOT the camera's "
                          "80/81, which the stock sketch owns).")
    esp.add_argument("--hold-servo", action="store_true",
                     help="Tell the ESP32 to stop sweeping while a victim is in "
                          "frame, and resume when it clears. Sweep fast, stop "
                          "and stare - the camera spends its dwell time on "
                          "victims instead of on empty space.")
    esp.add_argument("--hold-from-level", type=int, default=1, choices=[1, 2, 3, 4],
                     help="Lowest severity worth stopping the sweep for.")
    esp.add_argument("--hold-release-seconds", type=float, default=2.0,
                     help="Keep holding this long after the last victim leaves, "
                          "so a momentary miss does not restart the sweep.")
    esp.add_argument("--hold-cooldown", type=float, default=10.0,
                     help="After a hold hits --max-hold-seconds, refuse to hold "
                          "again for this long, so the servo genuinely moves on "
                          "instead of re-latching onto the same victim.")
    esp.add_argument("--max-hold-seconds", type=float, default=20.0,
                     help="Give up holding after this long and sweep on. Without "
                          "it one victim parks the camera forever and the rest "
                          "of the room is never searched. 0 disables the cap.")

    out = p.add_argument_group("output")
    out.add_argument("--serve-port", type=int, default=None, metavar="PORT",
                     help="Re-serve the ANNOTATED video and a JSON status feed "
                          "on this port, for the dashboard (try 8080). The "
                          "ESP32 only serves one client, so this is how a page "
                          "shows the stream while this script is consuming it.")
    out.add_argument("--jpeg-quality", type=int, default=70,
                     help="JPEG quality for the re-served stream (1-100).")
    out.add_argument("--no-display", action="store_true",
                     help="Headless: no OpenCV window.")
    out.add_argument("--record", type=Path, default=None,
                     help="Write the annotated video to this .mp4.")
    out.add_argument("--log-events", type=Path, default=None,
                     help="Append every severity change to this CSV.")
    out.add_argument("--snapshot-dir", type=Path, default=Path("snapshots"),
                     help="Where the 's' key saves frames.")
    return p.parse_args(argv)


# ==========================================================================
# Main
# ==========================================================================
_STOP = threading.Event()


def _handle_sigint(_signum, _frame):
    print("\n[main] shutting down")
    _STOP.set()


def resolve_source(raw: str):
    """'0' means webcam 0; anything else is a URL or a path."""
    return int(raw) if raw.isdigit() else raw


def load_model(path: str, device, posture_mode: bool = False):
    try:
        from ultralytics import YOLO
    except ImportError:
        sys.exit("ultralytics is not installed. Run: pip install -r requirements.txt")
    try:
        model = YOLO(path)
    except Exception as exc:
        sys.exit(f"Could not load model '{path}': {exc}\n\n"
                 f"That is the path for weights you trained yourself. If you have "
                 f"not trained any, you do not need to: the pose pipeline works "
                 f"off a stock model. Run it like this instead:\n\n"
                 f"  --model yolov8s-pose.pt --classifier pose\n\n"
                 f"Or train your own first with train_yolo.py.")

    names = getattr(model, "names", {}) or {}

    if posture_mode:
        # The model is deliberately a plain person detector here; its class list
        # is irrelevant because posture comes from box geometry instead. Warning
        # about the class count would just be noise.
        print(f"[main] posture mode: using '{path}' as a person detector only, "
              f"severity from box geometry")
        return model, dict(POSTURE_NAMES)

    if len(names) != NUM_LEVELS:
        print(f"[warn] this model has {len(names)} classes, not {NUM_LEVELS}. "
              f"Is it the COCO base model rather than your trained severity "
              f"model?\n[warn] Detections outside classes 0-{NUM_LEVELS - 1} "
              f"will be IGNORED, so most of what it finds will be discarded.",
              file=sys.stderr)
    # class_id -> level, i.e. names keyed 0..4 become levels 1..5
    level_names = {int(cid) + 1: str(label) for cid, label in names.items()}
    for level in range(1, NUM_LEVELS + 1):
        level_names.setdefault(level, FALLBACK_NAMES[level])
    return model, level_names


def main(argv=None) -> int:
    args = parse_args(argv)
    signal.signal(signal.SIGINT, _handle_sigint)

    # --posture-from-boxes is the older spelling of --classifier boxes.
    if args.posture_from_boxes and args.classifier == "model":
        args.classifier = "boxes"
    geometry_mode = args.classifier in ("boxes", "pose")

    # Neither geometry nor a torso angle can see the difference between "lying
    # and moving" and "lying still" - that is a property of time. Both only ever
    # produce levels 1-3, so the climb to 4 and 5 has to come from the stillness
    # timer. Turning it on automatically stops these modes silently topping out
    # at level 3.
    if geometry_mode and not args.escalate_lying:
        args.escalate_lying = True

    if args.classifier == "pose" and "pose" not in str(args.model).lower():
        print(f"[warn] --classifier pose needs a pose model, but --model is "
              f"'{args.model}'. Without keypoints every victim falls back to box "
              f"shape. Use --model yolov8n-pose.pt", file=sys.stderr)

    model, level_names = load_model(args.model, args.device,
                                    posture_mode=geometry_mode)

    grabber = FrameGrabber(resolve_source(args.source), reader=args.reader,
                           timeout=args.timeout, rotate=args.rotate,
                           use_proxy=args.use_proxy)
    grabber.start()

    bridge = SerialBridge(
        port=None if args.no_serial else args.serial_port,
        baud=args.baud, protocol=args.protocol, heartbeat=args.heartbeat,
        idle_code=args.idle_code, line_prefix=args.line_prefix,
    )
    esp32 = None
    if args.esp32_host:
        esp32 = Esp32Bridge(args.esp32_host, args.esp32_port,
                            heartbeat=args.heartbeat, idle_code=args.idle_code)
        esp32.start()
        print(f"[esp32] control link to {args.esp32_host}:{args.esp32_port}"
              + ("  (servo hold enabled)" if args.hold_servo else ""))

    engine = TriageEngine(
        critical_seconds=args.critical_seconds, escalate_from=args.escalate_from,
        max_level=args.max_level,
        still_px=args.still_px, still_frac=args.still_frac,
        vote_window=args.vote_window, min_frames=args.min_frames,
        track_ttl=args.track_ttl, pan_frac=args.pan_frac, ego_mode=args.ego_motion,
        escalate_lying=args.escalate_lying, severe_seconds=args.severe_seconds,
        demote_moving=args.demote_moving,
    )
    ego = EgoMotionEstimator()

    tracker = build_tracker(
        args.tracker, args.track_activation, args.lost_buffer,
        args.match_threshold, args.min_frames, args.track_ttl,
    )

    web = None
    if args.serve_port:
        web = TriageWebServer(args.serve_port, quality=args.jpeg_quality)
        try:
            web.start()
        except OSError as exc:
            print(f"[web] could not listen on port {args.serve_port}: {exc}",
                  file=sys.stderr)
            web = None

    writer = None
    display_ok = not args.no_display
    fps_history = deque(maxlen=30)
    last_seq = -1
    last_time = None
    last_victim_seen = None      # when a victim was last worth holding for
    hold_started = None          # when the current hold began
    hold_blocked_until = None    # sweeping on after a capped hold
    frames_processed = 0

    print(f"[main] source     : {args.source}")
    print(f"[main] model      : {args.model}")
    print(f"[main] tracker    : {tracker.label}")
    if args.max_level <= 3:
        print(f"[main] escalation : off - posture only, levels 1-{args.max_level}")
    else:
        print(f"[main] escalation : level >= {args.escalate_from} still for "
              f"{args.critical_seconds:.1f}s -> level {args.max_level}")
    print(f"[main] serial     : "
          f"{'disabled' if bridge.port is None else f'{bridge.port} @ {bridge.baud}'}")
    print("[main] keys: q/ESC quit, s snapshot, r reset timers\n")

    try:
        while not _STOP.is_set():
            seq, frame = grabber.read()
            if frame is None or seq == last_seq:
                if not grabber.is_alive():
                    print("[main] stream thread stopped")
                    break
                time.sleep(0.001)
                continue
            last_seq = seq

            now = time.monotonic()
            # Wall-clock dt, not a frame count. The stillness rule is defined in
            # SECONDS, so it must stay correct whether inference runs at 25 FPS
            # on a good laptop or 4 FPS on a loaded one.
            dt = 0.0 if last_time is None else min(now - last_time, 1.0)
            last_time = now

            ego_shift = ego.update(frame)

            # ---- detect ----
            try:
                results = model.predict(
                    source=frame, conf=args.conf, iou=args.iou, imgsz=args.imgsz,
                    device=args.device, max_det=args.max_det, verbose=False,
                    # In posture mode the model is only being used as a person
                    # finder, so discard the other 79 COCO classes up front -
                    # otherwise a detected chair becomes "severity level 62".
                    classes=[0] if geometry_mode else None,
                )
                result = results[0]
            except Exception as exc:
                print(f"[infer] failed on this frame ({exc}); skipping", file=sys.stderr)
                continue

            # ---- track ----
            try:
                detections = tracker.update(result, frame.shape, now)
            except Exception as exc:
                print(f"[track] update failed ({exc}); skipping frame", file=sys.stderr)
                continue

            # ---- posture, when we are not using a model trained on severity ----
            if geometry_mode:
                remapped = []
                debug_by_track = {}
                for track_id, xyxy, _class_id, confidence in detections:
                    if args.classifier == "pose":
                        kp_xy, kp_conf = keypoints_for_box(xyxy, result)
                        # Surface the measured torso angle so --lying-deg can be
                        # set by reading the screen rather than by guessing.
                        angle = torso_angle_from_keypoints(kp_xy, kp_conf, args.kp_conf)
                        debug_by_track[track_id] = (
                            f"torso {angle:.0f}deg" if angle is not None
                            else "no skeleton (using box)")
                        posture = posture_class_from_pose(
                            kp_xy, kp_conf, xyxy, frame.shape, args.lying_deg,
                            args.stand_ratio, args.sit_ratio, args.max_box_frac,
                            args.kp_conf)
                    else:
                        posture = posture_class_from_box(
                            xyxy, frame.shape, args.stand_ratio, args.sit_ratio,
                            args.max_box_frac)
                    if posture is None:
                        continue          # unjudgeable box - drop it this frame
                    remapped.append((track_id, xyxy, posture, confidence))
                detections = remapped
            else:
                debug_by_track = {}

            # ---- triage ----
            states = engine.update(detections, frame.shape, ego_shift, dt, now)
            priority = TriageEngine.priority_level(states)

            # ---- report to the AVR ----
            code = str(priority) if priority else args.idle_code
            bridge.send(code)

            if esp32 is not None:
                esp32.set_level(code)
                if args.hold_servo:
                    # Hysteresis on the release only. Stopping should be
                    # immediate - a victim seen is a victim to look at - but
                    # resuming waits, so one dropped frame does not restart the
                    # sweep and throw away the stillness timer's progress.
                    if hold_blocked_until is not None and now >= hold_blocked_until:
                        hold_blocked_until = None

                    if hold_blocked_until is not None:
                        # Cooling down after a capped hold. Without this the cap
                        # releases for a single frame and the still-present
                        # victim immediately re-triggers it, so the servo never
                        # actually moves on and the rest of the room is never
                        # searched - the exact failure the cap exists to prevent.
                        holding = False
                        hold_started = None
                        last_victim_seen = None
                    else:
                        if should_hold_servo(states, args.hold_from_level):
                            last_victim_seen = now
                            if hold_started is None:
                                hold_started = now
                        capped = (args.max_hold_seconds > 0
                                  and hold_started is not None
                                  and (now - hold_started) >= args.max_hold_seconds)
                        if capped:
                            hold_blocked_until = now + args.hold_cooldown
                            holding = False
                            hold_started = None
                            last_victim_seen = None
                            print(f"[esp32] held {args.max_hold_seconds:.0f}s - "
                                  f"sweeping on for {args.hold_cooldown:.0f}s")
                        else:
                            holding = (last_victim_seen is not None
                                       and (now - last_victim_seen)
                                       < args.hold_release_seconds)
                    esp32.set_hold(holding)

            # ---- display / record ----
            frames_processed += 1
            if dt > 0:
                fps_history.append(1.0 / dt)
            fps = sum(fps_history) / len(fps_history) if fps_history else 0.0

            if display_ok or writer is not None or args.record or web is not None:
                annotated = draw_overlay(frame.copy(), states, level_names, engine,
                                         fps, grabber, bridge, priority,
                                         show_ratio=geometry_mode,
                                         extra_by_track=debug_by_track)
                if args.record:
                    if writer is None:
                        height, width = annotated.shape[:2]
                        writer = cv2.VideoWriter(
                            str(args.record), cv2.VideoWriter_fourcc(*"mp4v"),
                            20.0, (width, height))
                        if not writer.isOpened():
                            print(f"[record] could not open {args.record}",
                                  file=sys.stderr)
                            writer = None
                            args.record = None
                    if writer is not None:
                        writer.write(annotated)

                if web is not None:
                    web.publish(annotated, {
                        "fps": round(fps, 1),
                        "priority": priority,
                        "camera_moving": engine.camera_moving,
                        "stream": grabber.status,
                        "reconnects": grabber.reconnects,
                        "serial": (f"wifi {esp32.status}" if esp32 is not None
                                   else bridge.status),
                        "holding": bool(esp32 is not None and args.hold_servo
                                        and hold_started is not None),
                        "sent": (esp32.sent_count if esp32 is not None
                                 else bridge.sent_count),
                        "critical_seconds": engine.critical_seconds,
                        "victims": [
                            {
                                "id": v.track_id,
                                "level": v.reported_level,
                                "name": level_names.get(v.reported_level, ""),
                                "detected": v.detected_level,
                                "conf": round(v.confidence, 2),
                                "still": round(v.still_seconds, 1),
                                "escalated": v.escalated,
                                "frozen": v.frozen,
                                "confirmed": v.confirmed,
                            }
                            for v in sorted(states,
                                            key=lambda x: -x.reported_level)
                        ],
                    })

                if display_ok:
                    try:
                        cv2.imshow("Disaster Victim Triage", annotated)
                        key = cv2.waitKey(1) & 0xFF
                        if key in (ord("q"), 27):
                            break
                        if key == ord("s"):
                            args.snapshot_dir.mkdir(parents=True, exist_ok=True)
                            path = args.snapshot_dir / f"triage_{int(time.time())}.jpg"
                            cv2.imwrite(str(path), annotated)
                            print(f"[main] snapshot -> {path}")
                        if key == ord("r"):
                            engine.reset()
                            ego.reset()
                            print("[main] triage timers reset")
                    except cv2.error as exc:
                        # No GUI backend (headless box, no X11 forwarding).
                        # Keep processing rather than dying.
                        print(f"[display] disabled: {exc}", file=sys.stderr)
                        display_ok = False
    finally:
        _STOP.set()
        grabber.stop()
        grabber.join(timeout=2.0)
        bridge.close()
        if esp32 is not None:
            esp32.stop()
            esp32.join(timeout=2.0)
        if web is not None:
            web.stop()
        if writer is not None:
            writer.release()
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass

        if args.log_events and engine.events:
            args.log_events.parent.mkdir(parents=True, exist_ok=True)
            write_header = not args.log_events.exists()
            with args.log_events.open("a", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=list(engine.events[0].keys()))
                if write_header:
                    w.writeheader()
                w.writerows(engine.events)
            print(f"[main] {len(engine.events)} triage event(s) -> {args.log_events}")

        print(f"[main] {frames_processed} frames processed, "
              f"{grabber.reconnects} stream reconnect(s), "
              f"{bridge.sent_count} byte(s) sent")
        if engine.ignored_detections:
            print(f"[main] {engine.ignored_detections} detection(s) ignored for "
                  f"being outside classes 0-{NUM_LEVELS - 1} - check you loaded "
                  f"the trained severity model")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
