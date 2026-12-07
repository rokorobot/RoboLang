# Isaac OS backend, phase 3: acceptance (2026-12-07)

Spec: [isaac-backend-v0.1.md](../../spec/isaac-backend-v0.1.md), phase 3. One RTX 4090 (8 CPUs, 32 GB), 48 minutes,
2,182 Cloud Credits. `scripts/phase3.sh` ran set-up (ROS 2 and the graph, 20 minutes) and then
`python -m robolang_isaac.phase3`: the G1 phase 4 acceptance driver with this backend's stand-in, controller and CLI.
Every run starts a fresh stand-in and controller. Results: [`isaac-backend-phase3/phase3.json`](isaac-backend-phase3/phase3.json);
logs (records, controller and launcher logs, no camera frames):
[`isaac-backend-phase3/phase3-logs.tgz`](isaac-backend-phase3/phase3-logs.tgz).

**Result: the bar passes.** 10 of 10 walking runs SUCCEEDED, all real-time valid; agreement with ground truth 1.0; no
false success; both failure cases ended with their codes; the refusal, the V8 stop and the H30 kill checks pass.

## Walking tasks

| Run | State | Move steps (sim s) | Real time | Wall s |
|---|---|---|---|---|
| `e_park_amr` 1–5 | SUCCEEDED ×5 | 67.6, 63.1, 52.3, 51.1, 52.0 | 0.998 each, 0 stalls | 97–118 |
| `e_pause_home` 1–5 | SUCCEEDED ×5 | (36.7, 40.3), (38.6, 48.1), (26.1, 54.9), (25.0, 33.3), (37.6, 48.9) | 0.998–1.000, 0 stalls | 105–133 |

Every goal verdict (`robot_at(home)`) was `true` and the oracle agreed.

## Failure cases, refusal and checks

| Check | Result |
|---|---|
| `fail_camera_covered` (on `e_park_amr`) | **Pass**: S517, "station marker 20 was not seen within 90 s" |
| `fail_push_fall` (on `e_park_amr`, pushed once it walks) | **Pass**: S516 |
| `e_pick_place` refused | **Pass**: S508; the pelvis moved 0.012 m from the task's start to its end (under 0.02 m) |
| V8 stop (deadline mid-walk) | **Pass**: S512, a controlled stand confirmed (max gyro 0.024 rad/s, tilt 1.4°), 0.005 m moved in the last 2 s, not fallen |
| H30: RoboLang killed mid-walk | **Pass**: the watchdog sent zero; 0.001 m moved in the last 2 s, not fallen |
| H30: the controller killed mid-walk | **Measured**: the robot fell 0.35 s after the kill (pelvis at 0.06 m). Expected: with no torque the stand-in's joints go limp; this is what a dead balance process means |

**The refusal check was fixed during the run.** Its first version measured the pelvis from the session's first
sample, before the controller's start-up, so it counted the settling at the release from `supported` (0.163 m) as task
motion and failed. It now measures from the start of the task; rerun on the same box, the other results were reused.
The first measurement is kept in the logs (`refuse_pick_place_session_measure/`, `phase3_first.json`).

## Open items from phase 2b, closed

- **Real time:** every session with a record was valid (15 of 15, ratio ≥ 0.995, no stalls; the controller-kill
  session records none). Phase 2b's slow runs did not recur; `phase3.sh` kills leftover processes before it starts and
  every session kills its controller.
- **The watchdog inside a task:** it fired once in each run, after the task, when the CLI stopped publishing (the log
  shows "/cmd_vel is back" once at the start and "the watchdog sends zero" once at the end). Never mid-walk.
- **The joint-state subscriber's skipped ticks:** about 120 per run, against 9,259 in the one phase 2 run (which was
  real-time valid). Down to a harmless level; why phase 2 had so many is not established.

## Still open (follow-ups, not blocking)

- Joint states over ROS 2 (`to_ros2` in `joint_state_subscriber`).
- K5: arm targets, then `grasp` and `place`.
- The `unitree_sim` start-up configuration error, upstream (owner).
