# RoboLang Isaac OS backend 0.1: the G1 under NVIDIA's whole-body controller, walking only (simulation)

**Decided by the owner, 2026-12-06:** "start the walking-only backend". This puts decision
[0051](decisions/0051-isaac-os-execution-backend.md) into practice after its spike passed (K1–K3; K4 accepted as half
passed: walking from ROS 2 passes, joint states over ROS 2 do not; K5 not run). Everything in 0051 V1–V10 holds. This
page says how, and where it departs from 0051.

## Scope

- **Robot and simulator:** the Unitree G1 of the G1 backend ([g1-backend-v0.1.md](g1-backend-v0.1.md)), in its MuJoCo
  stand-in, on DDS domain 1 and `lo`. Simulation only; physical execution stays unauthorized (0038).
- **Steps:** `move` and `wait_for`. **`grasp` and `place` are refused with S508 before any motion** (0051 section 5:
  "K5 failing alone means walking only"). Goals and preconditions as in the G1 backend (`robot_at`, `object_at`,
  `holding`, `robot_ready`), decided from the head camera and `rt/lowstate` only.
- **Not in 0.1:** arm and hand targets, learned policies (V6), Isaac Sim, the real robot.

## Architecture

```
robolang_isaac.cli ── G1 executor and operations (robolang-g1, reused)
       │  move: Twist on /cmd_vel (ROS 2, rclpy, Fast DDS)          reads: rt/lowstate, rt/lowcmd (DDS), head camera
       ▼
wbc_g1_ros2 (C++, Isaac OS graph): ros2_bridge /cmd_vel ─▶ Agile WBC ─▶ rt/lowcmd
       │                                                                        ▲
       ▼                                                                        │ rt/lowstate
robolang_isaac.sim (the G1 stand-in with the controller outside it: PD of rt/lowcmd at every physics step)
```

1. **Package `robolang-isaac`** in `backends/isaac_os/`, Python module `robolang_isaac`. It **depends on
   `robolang-g1`** and reuses its executor, operations, perception, site files, scenes and stand-in; it adds only what
   differs. The core `robolang` wheel never depends on it (V1).
2. **The stand-in, external controller** (`robolang_isaac.sim`): a subclass of the G1 stand-in's `Simulator` with no
   walking policy and no `sport` service. At every 2 ms physics step it applies the PD law of the last `rt/lowcmd`
   (`unitree_hg LowCmd_`, 29 body motors: torque = kp (q* − q) + kd (dq* − dq) + tau), as a motor driver does. With no
   `rt/lowcmd` yet, or none for 0.1 s, the joints get zero torque. It starts in the `supported` stance (pelvis welded),
   because Isaac OS's start-up routine needs the robot held while it moves to its pose and holds it for 60 s; the
   session releases it to `free` once the controller is enabled (below). Camera, `rt/lowstate`, IMU model, hands,
   `robolang_sim` (identity reports `"controller": "external"`) and the oracle are unchanged.
3. **The robot** (`robolang_isaac.robot`): a subclass of the G1 `Robot`. No `LocoClient`.
   - `set_velocity(vx, vy, wz, duration)` sets the command that a 50 Hz thread publishes as `geometry_msgs/Twist` on
     `/cmd_vel`. When `duration` has passed (simulation time, from `LowState_.tick`) the command returns to zero.
     The thread publishes zero whenever nothing else is commanded, so a stop is zero velocity (V8).
   - `fsm_id()` stands in for Unitree's walking-service state: `(0, 500)` when `rt/lowcmd` arrived within the last
     0.1 s (the controller is alive), `(1, None)` otherwise. `robot_ready` and the readiness check therefore fail
     when the balance process is gone (H30).
   - Arm and hand calls raise S508 (never reached: the refusal comes first).
   - The ROS 2 publisher is injected, so tests run without `rclpy`.
4. **The graph** (`backends/isaac_os/graph/wbc_g1_ros2/`): the C++ application of the K4 spike: `wbc_g1/real` with
   the teleop input replaced by `ros2_bridge` `from_ros2<Twist>` on `/cmd_vel`, capture clock counting time since the
   epoch, no joint-state export. **Departure from V3:** it is built inside a checkout of the fork
   `rokorobot/isaac-os` at `a4ab23f` (a script copies it into `applications/` and registers it), which is how K4
   built it; `FetchContent` from outside the tree is not proven and is left for the `holoscan-robotics` package. The
   fork stays unpatched.
5. **Launch** (`robolang_isaac.controller`): starts `wbc_g1_ros2` with the right environment (ROS on
   `rmw_fastrtps_cpp`; Unitree's CycloneDDS library first on `LD_LIBRARY_PATH`: two CycloneDDS libraries in one
   process crash it), records its log, waits for "the robot is enabled", then asks the stand-in for `free`. The
   compile result (`plan.ok()` and diagnostics) and the enable time go into the run record as **readiness, not
   evidence** (V7). RoboLang never stops the controller while the robot stands (V8); the session stops it only after
   the stand-in.

## Guard (S501)

The G1 guard (domain 1, `lo`, the stand-in's identity, an advancing simulation clock), plus, before any ROS 2 node
exists: `ROS_DOMAIN_ID` set and not 0, and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. The stand-in's identity must
say `"controller": "external"`; the G1 stand-in (its own policy) is refused, and the G1 backend refuses this one.

## Failure codes

As the G1 backend, which includes S523 (RoboLang 2.13: a version of a skill or an `approved` condition; refused first of all, before S522), S522 (RoboLang 2.12: a charge forecast; refused first of all, before S521), S521 (RoboLang 2.11: an interrupt; refused first of all, before S520), S520 (RoboLang 2.10: a force limit; refused first of all) and S519 (RoboLang 2.9: a person reading or a `min_person_distance` request; refused first of all, before S518 and the bindings). S508 also for `grasp` and `place`. S516 (fall) and S504/S517 (move timeouts, marker not found)
unchanged; a controller that stops (no `rt/lowcmd` for 0.1 s) during a task is S516 if the robot falls and S503
otherwise ("the controller stopped").

## Phases

| Phase | What | Where | Passes when |
|---|---|---|---|
| 1 | The package, the external-controller stand-in, the robot, the guard, the refusals, the graph source and its build script, the launcher | Cloud sandbox and CI (no GPU): unit tests with a fake publisher and a scripted `rt/lowcmd` holder in place of the WBC | `pytest backends/isaac_os/tests` passes in CI; the G1 backend's tests still pass |
| 2 | Build and first runs: the stand-in held by the WBC for 60 s, then `e_park_amr` once | Rented GPU box (owner approves the spend) | The robot stands free; `e_park_amr` SUCCEEDED |
| 3 | Acceptance: `e_park_amr` and `e_pause_home` 5 times each, `fail_camera_covered` (S517), `fail_push_fall` (S516), `e_pick_place` refused (S508, no motion), the V8 stop, and the H30 kill measured | Rented GPU box | Every walking run SUCCEEDED or failed with its code; no run passes on a wrong verdict |
| 4 | `grasp` and `place` (section "Phase 4") | Rented GPU box | The G1 bar over the G1 family, and the phase 4 checks |

GPU spend per phase, estimated: phase 2 one hour, phase 3 two hours (about 2,000 Cloud Credits an hour on an RTX 4090).

## K5: arm targets from outside the graph (prepared 2026-12-07)

**Asked by the owner, 2026-12-07:** "go" (after phase 3, on the follow-ups). This is the test 0051 left open; `grasp` and
`place` stay refused (S508) until it passes and their own phase is decided.

**How.** The G1 backend moves the arms through Unitree's `rt/arm_sdk`: 50 Hz targets for joints 12-28 and a weight that
blends them over the walking controller's command. Under Isaac OS the same happens inside our graph:

- `ArmBlendOp` (in `wbc_g1_ros2/main.cc`) sits between the WBC and the start-up routine. On every WBC command it blends
  the 14 arm joints (SDK 15-28) toward RoboLang's targets by the weight: position (1 - w) q_wbc + w q*, gains toward the
  G1 backend's arm gains (200/5, wrists 60/2), velocity and torque scaled by (1 - w). **The waist and the legs stay the
  WBC's** (the waist is part of its balance; NVIDIA's GR00T application splits the joints the same way).
- Targets come from ROS 2 as `sensor_msgs/JointState` on `/arm_targets` (a built-in bridge converter): the 14 arm
  joints by name and one entry `arm_weight`, stamped with ROS time. A message missing a joint, or with a weight outside
  [0, 1], is logged and ignored. The last targets are kept at any age: when RoboLang stops, the arms hold (V8).
- `IsaacRobot` keeps the G1 robot's arm thread, `set_arm`, `ramp_arm` and `hold_arm`; only the 50 Hz message changes.
  The hands stay Dex3 commands on `rt/dex3/*/cmd`, which the stand-in applies as before.

**Departure from 0051 V5** ("through the joint-command combiner"): NVIDIA's `JointCommandCombinerOp` replaces the
overlay joints outright, keeps the overlay forever with no way back to the WBC's arms, and takes a `JointCommand`, so a
converter operator would be needed in front of it anyway. One blending operator does both and keeps `rt/arm_sdk`'s
meaning, so the G1 backend's arm code runs unchanged.

**The test** (`scripts/k5.sh`, `scripts/exp_arm_reach.py`, twice on fresh sessions): the robot standing free under the
WBC, the right arm moves through the G1 grasp's clear pose, its ready pose and a reach further forward (2 s min-jerk
moves, the weight ramped in on the first); the targets then stop for 5 s; a 3 s walk with the arm raised (measured
only); then back to the WBC's arms. **Passes** when every move tracks within 0.12 rad (the G1 backend's tolerance, joints
15-28), the robot never falls, the pelvis stays within 0.10 m while standing, the arm holds through the silence, and it
returns to within 0.15 rad of the WBC's pose. One RTX 4090, about an hour with set-up (about 2,100 Cloud Credits).

**Result, 2026-12-07: K5 passes** ([evidence](../docs/evidence/isaac-backend-k5.md)): both runs within every bar
(tracking 0.04 rad at worst, 0.8 cm of drift, the arm held through the silence and returned to the WBC's pose), but
neither run was real-time valid (a few slow seconds).

**After K5.** Now that it passes, `grasp` and `place` need their own phase: arm work in the free stance (the G1 stand-in welds
the pelvis for it; here the WBC must balance), the waist lean the G1 grasp may use, and `e_pick_place` acceptance runs.

## Phase 4: `grasp` and `place` (prepared 2026-12-07)

**Asked by the owner, 2026-12-07:** "Yes" (to preparing the phase after K5). `grasp` and `place` are no longer refused;
the G1 executor and operations run them, with three changes for this backend:

1. **Arm work in the free stance.** The G1 stand-in welds the pelvis for arm work (0046 U4: its walking policy let the
   robot move about 12 cm when the arm reached). Here the WBC balances while the arms work: `IsaacOperations` asks for
   `free` whatever the site names. K5 measured 0.8 cm of drift through a reach.
2. **No waist lean.** The G1 reach may lean the waist pitch up to 0.3 rad (in the G1 planner traces, `docs/evidence/g1-phase4/f3/`,
   30 of 96 attempts did). The waist is the WBC's here (K5), so `waist_lean` is `(0.0,)`: a target that needs the lean is
   S502, out of reach. The development run shows which tasks that costs; blending the waist pitch too is the
   fallback, and a decision of its own (it moves the balance's centre of mass under the policy).
3. **What counts as an arm command.** The G1 failure cases check that no arm was commanded, from the stand-in's
   `rt/arm_sdk` count. Here the arms are in `rt/lowcmd`: the stand-in counts an `rt/lowcmd` in the free stance whose
   arm gains are not the WBC's own as an `arm_sdk` command.

**Decided by the owner, 2026-12-08:** "b, as recommended": `w_pick_from_table` leaves this backend's family (its place
needs the waist lean; blending the waist pitch is not done now). The acceptance run has 13 tasks × 3, and records the
task left out and why (`robolang_isaac.phase4.LEFT_OUT`). The development runs also changed two things:

- **The WBC holds its arms in the G1 policy's pose** (`default_joint_positions` in the graph configuration). With the
  arms at 0 they hung straight, the hands under a table's edge, and no arm path cleared the table.
- **The motion model is measured with those arms**, three repeats, with four longer forward bursts added to the servo's
  table (the WBC barely steps for the G1's short forward burst with the arms forward). `scripts/phase4c.sh` measures
  it, runs `l_vial_to_fridge` once, and starts the acceptance run only if that SUCCEEDED.

Carrying uses the WBC's walking model measured without a load (`wbc_motion.json`), as the G1 backend uses one table
for both.

**The run** (`scripts/phase4.sh`, `robolang_isaac.phase4`): the G1 acceptance run with this backend under it.

- The G1 family, 14 tasks, 3 counted runs each. Each run is a fresh stand-in and controller.
- The G1 failure cases on `e_pick_place`: object absent and object moved (S506), place out of reach (S502), camera
  covered (S517). Phase 3's push-fall case (S516).
- Checks: the V8 stop mid-walk, RoboLang killed mid-walk (phase 3), and **RoboLang killed while it carries the box**:
  the watchdog stops the walk, the graph holds the arm, and the box stays in the hand.

**Passes** with the G1 bar (90% of the counted runs SUCCEEDED, 98% of the atoms agree with the oracle, no false
success, every case FAILED with its code), every check passing, and only real-time-valid runs counted.

**Two GPU runs:**

| Run | What | Time | Cost |
|---|---|---|---|
| Development | `--repeats 1`: every task once, the cases and the checks | about 1.5 hours | about 3,100 Cloud Credits |
| Acceptance | The full run | about 3.5 hours | about 7,300 Cloud Credits |

The G1 acceptance run took 2.5 hours on a sandbox, and every run here adds about 45 s of controller start-up.
Phase 3 (`robolang_isaac.phase3`) is the record of its own run: its refusal check no longer applies.

## Follow-ups (not blocking)

- Joint states over ROS 2 (`to_ros2` stops the graph with `kInvalidArgument` in `joint_state_subscriber`). Not needed:
  RoboLang reads `rt/lowstate` directly (K4 accepted as is). The cause is not visible in the source without a run; it
  goes into the upstream report as a question.
- The `unitree_sim` start-up configuration error, upstream (owner).
