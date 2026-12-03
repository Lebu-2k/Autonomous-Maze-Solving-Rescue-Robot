#!/usr/bin/env python3
"""
Find a camera setting that stops the frames being truncated - by measuring,
not by guessing.

A frame the sensor cuts short is still a VALID JPEG: a strip of real picture
over a flat field. Nothing complains, so the only way to see it is the size.
On this board a healthy QVGA frame is 4-25 kB and a truncated one is about
1 kB, which is a big enough gap to measure reliably.

The stock CameraWebServer on port 80 exposes the settings at runtime, so this
sweeps them and reports which ones hold up UNDER STREAMING LOAD - which is
where the problem appears. Grabbing single frames will not reproduce it: the
sensor is fine when it has time between captures.

    python triage/camera_probe.py                       # sweep quality
    python triage/camera_probe.py --sweep xclk          # sweep the sensor clock
    python triage/camera_probe.py --seconds 12          # longer per setting
    python triage/camera_probe.py --only                # just measure as-is

Nothing here is permanent - the board reverts on reset. When you find a
setting that works, put it in the sketch.
"""

from __future__ import annotations

import argparse
import statistics
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

_DIRECT = urllib.request.build_opener(urllib.request.ProxyHandler({}))

# Measured on this board: 1063 B truncated, 3859 B smallest healthy.
TRUNCATED_UNDER = 2500

# Below this many frames a sample says nothing. The relative rule in
# particular degenerates: with n small the 90th percentile IS the largest
# frame, so every ordinary frame sits below 40% of it and the whole sample
# reads as truncated. That is how a run of 8 frames reported "87.5%
# truncated" when its smallest frame was 3520 B - healthy by any measure.
MIN_SAMPLE = 40


def truncated_count(sizes):
    """How many of these frames are not whole pictures.

    A fixed byte threshold alone is not enough, because raising jpeg_quality
    shrinks the healthy frames too and they walk toward it. Truncation is
    bimodal - a cut-short frame is a small fraction of a whole one - so also
    flag anything far below the bulk of the sample. Either rule is enough:

      absolute  catches the case where EVERY frame is truncated, when the
                relative rule has no healthy population to compare against
      relative  catches truncation at a compression setting where whole
                frames are themselves small
    """
    if not sizes:
        return 0
    absolute = sum(1 for s in sizes if s < TRUNCATED_UNDER)
    if len(sizes) < MIN_SAMPLE:
        # Too few to reason about a distribution. The absolute rule still
        # works - it needs no population - so use it alone.
        return absolute
    ordered = sorted(sizes)
    p90 = ordered[int(0.9 * (len(ordered) - 1))]
    relative = 0.4 * p90
    return sum(1 for s in sizes if s < TRUNCATED_UNDER or s < relative)


def http_get(url: str, timeout: float = 5.0) -> bytes:
    with _DIRECT.open(url, timeout=timeout) as r:
        return r.read()


class StreamSampler:
    """Read the MJPEG stream for a while and collect JPEG sizes."""

    SOI, EOI = b"\xff\xd8", b"\xff\xd9"

    def __init__(self, url: str, timeout: float = 5.0):
        self.url = url
        self.timeout = timeout

    def sample(self, seconds: float):
        """Returns (sizes, errors). Reads real multipart framing."""
        sizes, errors = [], []
        deadline = time.time() + seconds
        try:
            response = _DIRECT.open(self.url, timeout=self.timeout)
        except Exception as exc:
            return sizes, [f"connect: {exc}"]

        ctype = response.headers.get("Content-Type", "") or ""
        import re
        m = re.search(r"boundary=([^;\s]+)", ctype, re.I)
        boundary = b"--" + m.group(1).strip('"').encode() if m else None

        buf = bytearray()
        try:
            while time.time() < deadline:
                chunk = response.read(4096)
                if not chunk:
                    errors.append("stream ended")
                    break
                buf += chunk
                while True:
                    if boundary:
                        i = buf.find(boundary)
                        if i < 0:
                            break
                        j = buf.find(b"\r\n\r\n", i)
                        if j < 0:
                            break
                        head = bytes(buf[i:j])
                        lm = re.search(rb"Content-Length:\s*(\d+)", head, re.I)
                        if not lm:
                            del buf[:j + 4]
                            continue
                        length = int(lm.group(1))
                        start = j + 4
                        if len(buf) < start + length:
                            break
                        body = bytes(buf[start:start + length])
                        del buf[:start + length]
                        if body.startswith(self.SOI) and body.rstrip().endswith(self.EOI):
                            sizes.append(len(body))
                        else:
                            errors.append("malformed part")
                    else:
                        break
                if len(buf) > 2_000_000:
                    del buf[:1_000_000]
                    errors.append("buffer overrun")
        except Exception as exc:
            errors.append(str(exc))
        finally:
            try:
                response.close()
            except Exception:
                pass
        return sizes, errors


def report(label: str, sizes, errors, seconds: float) -> dict:
    """Print one setting's result, and say when it cannot be trusted."""
    if not sizes:
        print(f"  {label:<22s}  NO FRAMES   {'; '.join(errors[:2])}")
        return {"label": label, "n": 0, "truncated_pct": None, "median": 0,
                "usable": False, "fps": 0.0}

    tiny = truncated_count(sizes)
    pct = 100.0 * tiny / len(sizes)
    med = statistics.median(sizes)
    fps = len(sizes) / seconds if seconds else 0.0
    usable = len(sizes) >= MIN_SAMPLE

    if not usable:
        # Say the number, but refuse to draw a conclusion from it. Reporting
        # a confident percentage from a dozen frames is how this tool told
        # the user to change a setting on the strength of noise.
        print(f"  {label:<22s}  {len(sizes):4d} frames  "
              f"median {med:6.0f} B  min {min(sizes):6d}  "
              f"({fps:4.1f} fps)  TOO FEW TO JUDGE")
    else:
        bar = "#" * int(pct / 5)
        flag = "  <-- clean" if pct < 5 else ("  BAD" if pct > 50 else "")
        print(f"  {label:<22s}  {len(sizes):4d} frames  "
              f"median {med:6.0f} B  min {min(sizes):6d}  "
              f"({fps:4.1f} fps)  truncated {pct:5.1f}% {bar}{flag}")
    if errors:
        print(f"  {'':<22s}  {len(errors)} stream error(s): {errors[0]}")
    return {"label": label, "n": len(sizes), "truncated_pct": pct,
            "median": med, "usable": usable, "fps": fps}


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Measure frame truncation against camera settings.",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--host", default="192.168.4.1")
    ap.add_argument("--stream-port", type=int, default=81)
    ap.add_argument("--control-port", type=int, default=80,
                    help="The stock CameraWebServer, which serves /control and /xclk.")
    ap.add_argument("--seconds", type=float, default=8.0,
                    help="Sample this long per setting.")
    ap.add_argument("--sweep", choices=["quality", "xclk", "framesize", "none"],
                    default="quality")
    ap.add_argument("--only", action="store_true",
                    help="Measure the current setting and stop - change nothing.")
    args = ap.parse_args()

    stream_url = f"http://{args.host}:{args.stream_port}/stream"
    control = f"http://{args.host}:{args.control_port}"
    sampler = StreamSampler(stream_url)

    print(f"stream : {stream_url}")
    print(f"a frame under {TRUNCATED_UNDER} bytes is counted as truncated")
    print(f"sampling {args.seconds:.0f}s per setting - close any browser tab on "
          f"the camera first, it serves ONE client\n")

    if args.only or args.sweep == "none":
        sizes, errors = sampler.sample(args.seconds)
        report("as configured", sizes, errors, args.seconds)
        return 0

    results = []
    if args.sweep == "quality":
        # Higher number = more compression = fewer bytes to move per frame.
        values = [10, 12, 16, 20, 24, 30]
        print("Sweeping jpeg_quality (higher = smaller frames):")
        for v in values:
            try:
                http_get(f"{control}/control?var=quality&val={v}")
            except Exception as exc:
                print(f"  quality {v}: could not set ({exc})")
                continue
            time.sleep(1.0)
            results.append(report(f"quality {v}", *sampler.sample(args.seconds), args.seconds))

    elif args.sweep == "xclk":
        # The sensor's master clock, in MHz.
        values = [20, 16, 12, 10, 8]
        print("Sweeping XCLK (lower = sensor clocked more gently):")
        for v in values:
            try:
                http_get(f"{control}/xclk?xclk={v}")
            except Exception as exc:
                print(f"  xclk {v} MHz: could not set ({exc})")
                continue
            time.sleep(1.5)
            results.append(report(f"xclk {v} MHz", *sampler.sample(args.seconds), args.seconds))

    elif args.sweep == "framesize":
        # 4=QQVGA 5=QCIF 6=HQVGA 8=QVGA 9=CIF 10=VGA
        values = [(4, "QQVGA 160x120"), (6, "HQVGA 240x176"),
                  (8, "QVGA 320x240"), (9, "CIF 400x296")]
        print("Sweeping framesize:")
        for v, name in values:
            try:
                http_get(f"{control}/control?var=framesize&val={v}")
            except Exception as exc:
                print(f"  {name}: could not set ({exc})")
                continue
            time.sleep(1.5)
            results.append(report(name, *sampler.sample(args.seconds), args.seconds))

    print()
    got_any = [r for r in results if r["n"] > 0]
    usable = [r for r in results if r["usable"]]
    expected = args.seconds * 8          # a healthy link manages 8+ fps

    if not got_any:
        print("No frames at any setting. The stream server is not serving at "
              "all - make sure nothing else is connected to it.")
        return 1

    # A sweep is only meaningful if the stream held up long enough to measure.
    # Deciding a setting from a dozen frames is how this tool previously
    # recommended a change on the strength of noise.
    if not usable:
        print(f"NO VERDICT. Every setting returned fewer than {MIN_SAMPLE} "
              f"frames, against roughly {expected:.0f} expected in "
              f"{args.seconds:.0f}s.")
        print()
        print("That is not a truncation problem - it is the stream dying. The "
              "frames that DID arrive were normal size:")
        allsizes = []
        for r in got_any:
            allsizes.append(r["median"])
        print(f"  medians {', '.join(f'{m:.0f}' for m in allsizes)} B, all well "
              f"above the {TRUNCATED_UNDER} B truncation mark.")
        print()
        print("So the camera is producing whole frames and the CONNECTION is "
              "failing. Changing camera settings will not help. Look at the "
              "link instead: how long a single stream survives, and whether "
              "the board is resetting (watch its USB console).")
        return 1

    best = min(usable, key=lambda r: (r["truncated_pct"], -r["median"]))
    ignored = len(got_any) - len(usable)
    if ignored:
        print(f"({ignored} setting(s) ignored - too few frames to judge.)")
    if best["truncated_pct"] < 5:
        print(f"BEST: {best['label']} - {best['truncated_pct']:.1f}% truncated "
              f"over {best['n']} frames, median {best['median']:.0f} B")
        print(f"Put that in esp32cam_ap.ino and reflash. These changes are "
              f"runtime only and revert on reset.")
    else:
        print(f"Nothing came out clean. The least bad was {best['label']} at "
              f"{best['truncated_pct']:.1f}% truncated.")
        print(f"If EVERY setting truncates, the setting is not the variable - "
              f"suspect the ribbon cable.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
