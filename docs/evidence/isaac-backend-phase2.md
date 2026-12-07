# Isaac OS backend, phase 2: first run under NVIDIA's whole-body controller (2026-12-07)

Spec: [isaac-backend-v0.1.md](../../spec/isaac-backend-v0.1.md), phase 2. One rented RTX 4090 (the Holoscan
`v5.0.0-cuda13` image, 16 GB of memory), 33 minutes, 1,139 Cloud Credits (plus 8 for a box stopped at once). Logs:
[`isaac-backend-phase2/park1-logs.tgz`](isaac-backend-phase2/park1-logs.tgz).

**Result: the controller half passes, `e_park_amr` does not.** The robot stood free and walked under the WBC on
RoboLang's commands; the task ended S517 because the backend's position belief, calibrated on the G1 stand-in's own
walking policy, does not match how the WBC walks.

## What was done

1. `scripts/box_setup.sh`: ROS 2 Jazzy from source, the G1 assets and the RoboLang packages, then
   `scripts/build_graph.sh`. The first ROS 2 build ran out of memory (64 workers on 16 GB; the box reports 128 CPUs);
   with 2 workers and `make -j4` it finished, and `wbc_g1_ros2` built from the repository's sources (136 of 136
   steps). The script now uses those settings.
2. `scripts/run_scene.sh e_park_amr`: the stand-in (`robolang_isaac.sim`) started `supported`; the launcher started
   the controller: "the graph compiled (plan.ok, 0 diagnostics)", the TensorRT engine built, the start-up routine
   ran its three waypoints and held, and **the robot was enabled after 78 s**. The launcher set the stand-in `free`.

## Results

| Check | Result |
|---|---|
| The graph builds from `backends/isaac_os/` | **Pass** |
| The launcher's readiness record (compiled, diagnostics, enabled) | **Pass**: `controller.json` |
| The robot stands free under the WBC | **Pass**: free from about 80 s to the end at 199 s, never fallen, pelvis 0.728 m at the end |
| Real time | **Pass**: ratio 1.0, no stalls, no slow second |
| `move` walks on RoboLang's Twist | **Pass**: from (0, 0) to (0.18, 2.18), with four marker fixes on the way |
| `e_park_amr` SUCCEEDED | **Fail: S517**, "station marker 20 was not seen within 90 s" |

## Why S517

`move` keeps a belief of the robot's pose between marker fixes from what it commands, and its last centimetres choose
velocity bursts from tables of what each burst does (`robolang_g1/response.py`). Both were measured on the G1
stand-in's walking policy. The WBC walks differently: each of the four fixes moved the belief by 0.2–0.8 m (for
example from (0.87, 0.83) to (0.67, 1.60)), always toward where the robot really was. At the end the belief was
(0.59, 0.54) and the robot was at (0.18, 2.18), 0.49 m from the pad's marker with the marker below its view.

**Next:** measure the WBC's response to the same bursts (the G1's `exp_move_response.py` method, with the oracle,
offline) and give `robolang-isaac` its own tables, and check the long legs' dead reckoning against the WBC's speed.
The run script now records the pelvis track (`trajectory.jsonl`); this run has only the final state.

## Findings for the safety case (H30)

- **The WBC keeps the last velocity, however old.** In `agile_wbc_op.cu` (a4ab23f, lines 80–83) the velocity input
  is `LatestWithin{.max_age = nanoseconds::max()}`: the latest message is used at any age. So if RoboLang's process
  dies mid-walk, the robot keeps walking with the last command until something else stops it. RoboLang publishes zero
  at 50 Hz whenever it does not command motion, and after a fall, but nothing in the graph stops the robot when
  RoboLang stops publishing. The age limit is set inside Isaac OS's operator, so a control belongs in our application instead: a small
  operator between the bridge and the WBC that sends zero when `/cmd_vel` has been quiet too long. Needed before any
  real use.
- **The controller skips about as many ticks as it runs.** `controller.log` has 9,259 "No Unitree G1 LowState
  sample arrived within the control period" against 9,265 commands written: the joint-state subscriber waits up to
  one period for a new sample and otherwise skips the tick. The robot still balanced; the cause (the stand-in's
  250 Hz `rt/lowstate` against the subscriber's wait) is not yet known.

# Phase 2b: the WBC's own motion model, the watchdog, and e_park_amr again (2026-12-07)

One RTX 4090 with 8 CPUs and 32 GB (the owner approved a larger box after the first one's out-of-memory build), 54
minutes, 2,462 Cloud Credits (plus 2 for a box stopped at once). Logs:
[`isaac-backend-phase2/phase2b-logs.tgz`](isaac-backend-phase2/phase2b-logs.tgz). `scripts/phase2b.sh` ran set-up
(ROS 2 and the graph in 17 minutes), the measurement, the watchdog check and the task.

| Check | Result | Real time |
|---|---|---|
| The graph with the `/cmd_vel` watchdog compiles | **Pass**, first time | |
| The WBC's motion model (`exp_wbc_response.py`, one repeat) | **Measured** in 6.4 minutes: walk gains forward 0.87, back 0.72, sideways 0.68 (the G1 policy's: 0.95, 0.90, 0.64) and 33 servo bursts; now `robolang_isaac/wbc_motion.json` | valid (0.9998) |
| The watchdog: vx 0.3 for 3 s, then `/cmd_vel` silent | **Pass**: the log says "no /cmd_vel for 240 ms; the watchdog sends zero velocity", and the robot moved 0.007 m in the last 2 s | valid (0.998) |
| `e_park_amr` with the measured model | **S517**, as in phase 2. The track shows why: the robot swung its heading between 0.8 and 2.4 rad while it scanned for the marker | 0.98, one slow patch |
| `e_park_amr` with turns on the yaw rate alone | **S503**, a false one (below) | invalid (0.25) |
| `e_park_amr` with turns on the yaw rate and controller liveness on the robot's clock | **SUCCEEDED**: `robot_at(home)` true, 1.6 cm and 0.02 rad from the standing place. Ground truth agrees: the pelvis at (1.008, 1.182), the standing place (1.0, 1.2) | **invalid (0.28)** |

**The SUCCEEDED run does not count yet:** the stand-in ran at 0.28 of real time (579 stalls), and a run that is not
real-time valid is not accepted (as for the G1). The two runs before it on the same box were valid and the last two
were not, from their start; something left running between runs is the likely cause, not established. Phase 3 needs
the run again on a fresh box.

## What changed in the backend

1. **The WBC's motion model** (`wbc_motion.json`, loaded by `IsaacOperations`): the walk gains and the burst table
   replace the G1 policy's. The G1 operations take them as class attributes (`walk_gains`, `response_tables`); the G1
   backend's own values are unchanged.
2. **Turning in place on the yaw rate alone** (`IsaacOperations.turn_to`). The G1 policy cannot turn in place, so the
   G1 backend turns by a sideways shuffle with a yaw rate. Under the WBC one shuffle burst moves 0.2–0.34 m sideways
   and turns 0.2–0.31 rad, twice what the G1 tables expect, so the robot overshot back and forth and its belief
   drifted with every burst.
3. **Controller liveness on the robot's clock.** The first check (no `rt/lowcmd` for 0.1 s, wall time) stopped the
   measurement with a false S503. 0.5 s of wall time still gave one. Now the robot is "alive" while `rt/lowcmd` came
   within 0.5 s of simulation time of the latest `rt/lowstate`: both arrive on the same process's DDS threads, so a
   pause of RoboLang's own process no longer reads as a stopped controller.
4. **The `/cmd_vel` watchdog** in `wbc_g1_ros2` (`CmdVelWatchdogOp`): between the bridge and the WBC, it passes the
   latest command on at 50 Hz and sends zero after 240 ms without one.
5. **`run_scene.sh` stops the launcher** after the stand-in. The launcher ends only on a signal, so the first phase 2
   run and the first measurement hung at the end.

## Open

- Real time on the box (above), then phase 3.
- **The watchdog also fired once inside the successful task**, when the slow run delayed RoboLang's 50 Hz publisher by
  more than 240 ms. Harmless here; on a valid run it should not happen, and if it does, the walk is cut short and the
  belief is off. Phase 3 counts it from the controller log.
- The joint-state subscriber's skipped ticks (phase 2 finding) are still unexplained.
