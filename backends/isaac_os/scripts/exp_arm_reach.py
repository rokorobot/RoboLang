# ruff: noqa
"""K5 (decision 0051 section 5, spec/isaac-backend-v0.1.md): one arm reaches a pose while the robot stands, its targets
sent from outside the graph. Reads the oracle: an experiment, not the backend.

    EXP=backends/isaac_os/scripts/exp_arm_reach.py bash backends/isaac_os/scripts/run_scene.sh e_park_amr OUT

run_scene.sh starts the stand-in and the controller and frees the robot, then runs this with OUT. The right arm goes
through the G1 grasp's own poses (robolang_g1.ops: the clear pose, the ready pose) and one reach further forward, each
by a min-jerk move of 2 s with the weight ramped in on the first, the way `G1Operations._arm_move` does. Then:

* hold: the arm targets stop for 5 s (as if RoboLang had died); the graph keeps the last ones, so the arm must stay;
* walk: 3 s at 0.3 m/s with the arm at the ready pose (measured only: balance while carrying comes later);
* release: back to the clear pose, then the weight to 0: the arm returns to the WBC's own pose.

Passes when every move tracks within the G1 tolerance (0.12 rad on joints 15-28, 1.5 s after the move), the robot
never falls, the pelvis stays within 0.10 m while standing, the arm holds within 0.12 rad through the silence, and
after the release it is within 0.15 rad of where the WBC held it at the start. Writes OUT/exp/k5.json.
"""
import json, math, sys, time
from pathlib import Path

import numpy as np

from robolang_g1 import site as S
from robolang_g1.harness import OracleTail
from robolang_g1.ops import ARM_TRACK_TOL_RAD, _minjerk
from robolang_isaac.ops import IsaacOperations

out_run = Path(sys.argv[1])
out = out_run / "exp"
out.mkdir(parents=True, exist_ok=True)
site = S.load_site(out_run / "site.json")
ARMS = list(range(15, 29))
SIDE = "right"

tail = OracleTail(out_run / "oracle.jsonl")
tail.start()
ops = IsaacOperations(site)
ops.guard(site["name"])
robot = ops.robot
result = {"moves": [], "tolerance_rad": ARM_TRACK_TOL_RAD}


def oracle():
    s = tail.samples[-1]
    return [float(v) for v in s["pelvis"]["pos"]], bool(s.get("fallen"))


def arm_err(q_to):
    return float(np.max(np.abs(robot.low_q[ARMS] - np.asarray(q_to)[ARMS])))


def move(label, q_to, weight_to=1.0, seconds=2.0):
    q0, w0 = robot.arm_target[0].copy(), robot.arm_weight
    q_to = np.asarray(q_to, float)
    steps = int(seconds / 0.02)
    for i in range(1, steps + 1):
        ops.check()
        a = _minjerk(i / steps)
        robot.set_arm(q0 + a * (q_to - q0), ops.arm_kp, ops.arm_kd, w0 + (weight_to - w0) * a)
        time.sleep(0.02)
    ops.sleep(1.5)
    pos, fallen = oracle()
    row = {"label": label, "err_rad": round(arm_err(q_to), 4), "pelvis": [round(v, 3) for v in pos], "fallen": fallen,
           "waist_rad": [round(float(v), 3) for v in robot.low_q[12:15]]}
    row["pass"] = row["err_rad"] <= ARM_TRACK_TOL_RAD and not fallen
    result["moves"].append(row)
    print(json.dumps(row), flush=True)
    return row


start_pos, _ = oracle()
q_wbc = robot.low_q.copy()  # the arms as the WBC holds them
clear, ready = ops._clear_pose(SIDE), ops._ready_pose(SIDE)
reach = ready.copy()
reach[22], reach[25] = -1.0, 0.4  # shoulder pitch further forward, elbow more open: the hand about 0.15 m further out
robot.set_arm(q_wbc, ops.arm_kp, ops.arm_kd, 0.0)
robot.start_arm_sdk()
time.sleep(0.5)
move("clear", clear)
move("ready", ready)
move("reach", reach)
ops.sleep(5.0)
pos, fallen = oracle()
result["stand_drift_m"] = round(math.dist(start_pos[:2], pos[:2]), 3)

# hold: no arm targets for 5 s
robot.stop_arm_sdk()
errs = []
for _ in range(25):
    ops.sleep(0.2)
    errs.append(arm_err(reach))
robot.start_arm_sdk()
result["hold_silent"] = {"max_err_rad": round(max(errs), 4), "pass": max(errs) <= ARM_TRACK_TOL_RAD}
print("hold", result["hold_silent"], flush=True)

move("ready again", ready)
pos0, _ = oracle()
pos_before_walk = pos0
robot.set_velocity(0.3, 0.0, 0.0, 3.0)
ops.sleep(3.0)
ops.settle(3.0)
pos, fallen = oracle()
result["walk"] = {"moved_m": round(math.dist(pos_before_walk[:2], pos[:2]), 3), "arm_err_rad": round(arm_err(ready), 4),
                  "fallen": fallen}
print("walk", result["walk"], flush=True)

move("clear again", clear)
move("release", q_wbc, weight_to=0.0)
ops.sleep(2.0)
pos, fallen = oracle()
result["release"] = {"err_to_wbc_pose_rad": round(arm_err(q_wbc), 4), "fallen": fallen}
result["release"]["pass"] = result["release"]["err_to_wbc_pose_rad"] <= 0.15 and not fallen
result["fallen_end"] = fallen
reach_moves = [m for m in result["moves"] if m["label"] in ("clear", "ready", "reach")]
result["pass"] = bool(all(m["pass"] for m in reach_moves) and result["stand_drift_m"] <= 0.10
                      and result["hold_silent"]["pass"] and result["release"]["pass"] and not result["walk"]["fallen"])
(out / "k5.json").write_text(json.dumps(result, indent=1))
print("K5", "pass" if result["pass"] else "FAIL", json.dumps(result), flush=True)
robot.stop_arm_sdk()
tail.stop()
sys.exit(0 if result["pass"] else 1)
