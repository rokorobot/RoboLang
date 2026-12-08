# ruff: noqa
"""Measure how NVIDIA's WBC answers RoboLang's walking commands (spec/isaac-backend-v0.1.md, phase 2). Reads the oracle:
an experiment, not the backend. The G1 backend's own numbers (ops.WALK_GAIN..., response.RESPONSE) were measured the
same way on its stand-in's policy (docs/evidence/g1-phase3/exp_move_response.py); the WBC walks differently
(docs/evidence/isaac-backend-phase2.md).

    EXP=backends/isaac_os/scripts/exp_wbc_response.py bash backends/isaac_os/scripts/run_scene.sh e_park_amr OUT

run_scene.sh starts the stand-in and the controller, then runs this with OUT as its argument. It writes OUT/exp/
response.json (every trial) and OUT/exp/wbc_motion.json (the model robolang_isaac.ops loads):

* walk gains: travel per unit commanded (coast included), forward, back and sideways, as ops.WALK_GAIN... define them;
* the servo's burst table: for every correction in robolang_g1.response.RESPONSE, the pose change SETTLE_LOOK_S after it
  ended, in the robot's frame at its start, with the stance's heading creep taken out.
"""
import json, math, sys, time
from pathlib import Path

import numpy as np

from robolang_g1 import site as S
from robolang_g1.harness import OracleTail, yaw_of
from robolang_g1.response import RESPONSE, SETTLE_LOOK_S
from robolang_isaac.ops import IsaacOperations

out_run = Path(sys.argv[1])
out = out_run / "exp"
out.mkdir(parents=True, exist_ok=True)
site = S.load_site(out_run / "site.json")
REPEATS = int(sys.argv[2]) if len(sys.argv) > 2 else int(__import__("os").environ.get("EXP_REPEATS", "1"))
# Bursts this backend adds to the G1 table: longer pushes forward. With the arms forward the WBC barely steps for the
# G1's short forward burst (0.4 m/s for 0.4 s: 1.1 cm), and the servo had nothing to close the last 5 cm with
# (phase 4, second development run: l_vial_to_fridge S504).
EXTRA = [((0.4, 0.0, 0.0, 0.6),), ((0.4, 0.0, 0.0, 0.8),), ((0.3, 0.0, 0.0, 1.0),), ((0.5, 0.0, 0.0, 0.6),)]
GAIN_LEGS = [(0.5, 0.0, 0.0, 2.0), (0.5, 0.0, 0.0, 3.0), (-0.4, 0.0, 0.0, 1.5), (0.1, 0.3, 0.0, 2.0),
             (0.1, -0.3, 0.0, 2.0)]
AFTER = (0.0, 1.0, SETTLE_LOOK_S, 5.0)

tail = OracleTail(out_run / "oracle.jsonl")
tail.start()
ops = IsaacOperations(site)
ops.guard(site["name"])
trials, t_start = [], time.monotonic()


def pose(t_s=None):
    samples = tail.samples
    smp = samples[-1]
    if t_s is not None:
        smp = min(samples[-400:], key=lambda s: abs(s["sim_time"] - t_s))
    return [float(smp["pelvis"]["pos"][0]), float(smp["pelvis"]["pos"][1]), float(yaw_of(smp["pelvis"]["quat"]))]


def rel(p0, p1):
    c, s = math.cos(p0[2]), math.sin(p0[2])
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    return [dx * c + dy * s, -dx * s + dy * c, S.wrap(p1[2] - p0[2])]


def go_home(home, tol=0.15):
    """Back toward `home` with the oracle's help (the experiment's own tidying, never the backend's)."""
    for _ in range(25):
        e = rel(pose(), home)
        if math.hypot(e[0], e[1]) < tol and abs(e[2]) < tol:
            return
        if abs(e[2]) > tol:
            ops.robot.set_velocity(0.0, 0.0, float(np.clip(e[2], -0.4, 0.4)), 1.0)
        else:
            ops.robot.set_velocity(float(np.clip(1.5 * e[0], -0.4, 0.5)), float(np.clip(1.5 * e[1], -0.3, 0.3)), 0.0,
                                   1.0)
        ops.sleep(1.0)
        ops.sleep(1.0)


def run(cmd):
    p0, t0 = pose(), ops.now_ms()
    for burst in cmd:
        code = ops.robot.set_velocity(*burst[:3], burst[3])
        assert code == 0, code
        ops.sleep(burst[3])
    t_end = ops.now_ms()
    row = {"cmd": [list(b) for b in cmd], "t0_ms": t0, "start": [round(v, 4) for v in p0], "after": {}}
    for a in AFTER:
        while ops.now_ms() < t_end + a * 1000:
            ops.check()
            time.sleep(0.02)
        row["after"][str(a)] = [round(v, 4) for v in rel(p0, pose((t_end + a * 1000) / 1000))]
    trials.append(row)
    return row


home = pose()
print("home", [round(v, 3) for v in home], flush=True)
# The heading creep of the stance: two rests of 10 s.
creep = []
for _ in range(2):
    ops.settle(8.0)
    p0, t0 = pose(), ops.now_ms()
    ops.sleep(10.0)
    creep.append(rel(p0, pose())[2] / ((ops.now_ms() - t0) / 1000))
creep_rad_s = float(np.mean(creep))
print("creep rad/s", round(creep_rad_s, 4), flush=True)

gains = {"walk": [], "back": [], "side": []}
for leg in GAIN_LEGS * REPEATS:
    go_home(home)
    ops.settle(6.0)
    r = run((leg,))["after"][str(SETTLE_LOOK_S)]
    vx, vy, _, s = leg
    if vy == 0.0:
        gains["walk" if vx > 0 else "back"].append(r[0] / (vx * s))
    else:
        gains["side"].append(r[1] / (vy * s))
    print("leg", leg, "moved", [round(v, 3) for v in r], flush=True)
walk_gains = [round(float(np.mean(gains[k])), 3) for k in ("walk", "back", "side")]
print("walk gains", walk_gains, flush=True)

rows = {}
for k in range(REPEATS):
    for cmd in [c for c in RESPONSE if c] + EXTRA:
        go_home(home)
        ops.settle(6.0)
        r = run(cmd)["after"][str(SETTLE_LOOK_S)]
        seconds = sum(b[3] for b in cmd) + SETTLE_LOOK_S
        r = [r[0], r[1], r[2] - creep_rad_s * seconds]
        rows.setdefault(cmd, []).append(r)
        print(cmd, "->", [round(v, 3) for v in r], flush=True)
        (out / "response.json").write_text(json.dumps({"creep_rad_s": creep_rad_s, "gains": gains, "trials": trials}))

model = {"measured": time.strftime("%Y-%m-%d"), "method": "backends/isaac_os/scripts/exp_wbc_response.py",
         "repeats": REPEATS, "creep_rad_s": round(creep_rad_s, 5), "walk_gains": walk_gains,
         "response": [[[list(b) for b in cmd], [round(float(v), 3) for v in np.mean(rs, axis=0)]]
                      for cmd, rs in rows.items()]}
(out / "response.json").write_text(json.dumps({"creep_rad_s": creep_rad_s, "gains": gains, "trials": trials}))
(out / "wbc_motion.json").write_text(json.dumps(model, indent=1))
print("wall minutes", round((time.monotonic() - t_start) / 60, 1), flush=True)
tail.stop()
