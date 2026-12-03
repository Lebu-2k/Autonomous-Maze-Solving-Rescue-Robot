"""Offline tests for the temporal triage state machine - no camera, no model, no robot.

Run:  python test_triage_logic.py

Every rule that decides what byte the ATmega receives is checked here with
synthetic detections, so the timing logic can be changed with some confidence
without having to re-stage a victim in front of the robot.
"""
import sys, math
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from triage_inference_server import TriageEngine, VictimState

SHAPE = (480, 640, 3)
DT = 1/30.0
STEADY = (0.0, 0.0, True)
fails = []

def check(name, cond, extra=""):
    print(f"  {'PASS' if cond else 'FAIL'}  {name}{('  -> '+extra) if extra and not cond else ''}")
    if not cond: fails.append(name)

def run(engine, frames, box_fn, class_fn, ego_fn=lambda i: STEADY, t0=1000.0):
    last = None
    for i in range(frames):
        now = t0 + i*DT
        dets = [(7, box_fn(i), class_fn(i), 0.9)]
        last = engine.update(dets, SHAPE, ego_fn(i), DT, now)
    return last

STATIC = lambda i: (100.0, 100.0, 180.0, 300.0)

print("\n[1] level 4 held still for >5s escalates to level 5")
e = TriageEngine(critical_seconds=5.0)
s = run(e, 30, STATIC, lambda i: 3)          # 1.0s
check("still 1.0s -> stays level 4", s[0].reported_level == 4, f"got {s[0].reported_level}")
s = run(e, 150, STATIC, lambda i: 3, t0=1001.0)   # +5.0s
check("still >5s -> level 5", s[0].reported_level == 5, f"got {s[0].reported_level}")
check("escalated flag set", s[0].escalated)
check("detected level still 4", s[0].detected_level == 4)

print("\n[2] level 4 that keeps moving never escalates")
e = TriageEngine(critical_seconds=5.0)
moving = lambda i: (100.0+i*4, 100.0, 180.0+i*4, 300.0)
s = run(e, 300, moving, lambda i: 3)
check("moving 10s -> stays level 4", s[0].reported_level == 4, f"got {s[0].reported_level}")
check("still timer ~0", s[0].still_seconds < 1.0, f"got {s[0].still_seconds:.2f}")

print("\n[3] a standing (level 1) victim is never escalated by stillness")
e = TriageEngine(critical_seconds=5.0)
s = run(e, 400, STATIC, lambda i: 0)
check("level 1 still 13s -> stays level 1", s[0].reported_level == 1, f"got {s[0].reported_level}")

print("\n[4] escalate-from=3 promotes a still level-3 victim")
e = TriageEngine(critical_seconds=5.0, escalate_from=3)
s = run(e, 300, STATIC, lambda i: 2)
check("level 3 still 10s -> level 5 with --escalate-from 3", s[0].reported_level == 5, f"got {s[0].reported_level}")

print("\n[5] camera panning FREEZES the timer (does not escalate, does not reset)")
e = TriageEngine(critical_seconds=5.0)
# 3s still, then 3s of panning, then 3s still -> total real stillness 6s
s = run(e, 90, STATIC, lambda i: 3)
mid = s[0].still_seconds
check("3s of stillness accumulated", 2.5 < mid < 3.2, f"got {mid:.2f}")
pan = (20.0, 0.0, True)          # 20px/frame = 3.1% of width > pan_frac 1.2%
s = run(e, 90, STATIC, lambda i: 3, ego_fn=lambda i: pan, t0=1003.0)
check("timer frozen during pan", abs(s[0].still_seconds - mid) < 0.05, f"{mid:.2f} -> {s[0].still_seconds:.2f}")
check("frozen flag set", s[0].frozen)
check("no escalation while panning", s[0].reported_level == 4, f"got {s[0].reported_level}")
s = run(e, 90, STATIC, lambda i: 3, t0=1006.0)
check("timer resumes after pan -> level 5", s[0].reported_level == 5, f"got {s[0].reported_level}")

print("\n[6] ego-motion compensation: victim static in WORLD, sliding in frame")
e = TriageEngine(critical_seconds=5.0, pan_frac=0.05)   # 32px: 8px/frame is NOT a pan
drift = lambda i: (100.0+i*8.0, 100.0, 180.0+i*8.0, 300.0)   # moves with the camera
s = run(e, 200, drift, lambda i: 3, ego_fn=lambda i: (8.0, 0.0, True))
check("compensated victim reads as still -> level 5", s[0].reported_level == 5, f"got {s[0].reported_level}")
e_off = TriageEngine(critical_seconds=5.0, pan_frac=0.05, ego_mode="off")
s = run(e_off, 200, drift, lambda i: 3, ego_fn=lambda i: (8.0, 0.0, True))
check("with --ego-motion off the same victim never escalates", s[0].reported_level == 4, f"got {s[0].reported_level}")

print("\n[7] class flicker is smoothed by the vote window")
e = TriageEngine(critical_seconds=5.0, vote_window=9)
s = run(e, 300, STATIC, lambda i: 3 if i % 3 else 2)   # 2/3 level-4, 1/3 level-3
check("majority vote -> level 4 then escalates", s[0].reported_level == 5, f"got {s[0].reported_level}")

print("\n[8] priority byte = highest CONFIRMED level")
e = TriageEngine(min_frames=3)
for i in range(5):
    st = e.update([(1, (10,10,50,90), 0, 0.9), (2, (200,10,240,90), 3, 0.9)], SHAPE, STEADY, DT, 2000+i*DT)
check("priority is the worst victim (L4)", TriageEngine.priority_level(st) == 4, f"got {TriageEngine.priority_level(st)}")
st2 = e.update([(9, (300,10,340,90), 4, 0.9)], SHAPE, STEADY, DT, 2001.0)  # brand new L5 track
check("1-frame-old track excluded from priority", TriageEngine.priority_level(st2) is None, f"got {TriageEngine.priority_level(st2)}")
check("no detections -> priority None", TriageEngine.priority_level([]) is None)

print("\n[9] track TTL clears state for a long-gone victim")
e = TriageEngine(critical_seconds=5.0, track_ttl=2.0)
run(e, 200, STATIC, lambda i: 3)
e.update([], SHAPE, STEADY, DT, 1100.0)     # 90s later, nothing in frame
s = e.update([(7, STATIC(0), 3, 0.9)], SHAPE, STEADY, DT, 1100.1)
check("returning victim starts a fresh timer", s[0].still_seconds < 0.2, f"got {s[0].still_seconds:.2f}")
check("and is back to level 4", s[0].reported_level == 4, f"got {s[0].reported_level}")

print("\n[10] escalation events are logged")
e = TriageEngine(critical_seconds=5.0)
run(e, 300, STATIC, lambda i: 3)
levels = [ev["to_level"] for ev in e.events]
check("events recorded 4 then 5", levels == [4, 5], f"got {levels}")

print("\n" + ("="*60))
print(f"{'ALL TESTS PASSED' if not fails else 'FAILURES: ' + ', '.join(fails)}")
print("="*60)
sys.exit(1 if fails else 0)
