# RoboLang ROS 2 / Gazebo backend 0.1

**Status:** phase 2 executor verified in the [integration run](../docs/evidence/h3-phase2-executor.md); phase 3 added goal and precondition verdicts from sensor observations; phase 4 adds several cameras, a grasp check, approach moves and the benchmark acceptance run. Decision [0029](decisions/0029-physics-simulation-backend.md) approved by the owner.

## Scope and safety boundary

The optional `robolang-ros2` ament Python package executes a validated, single-robot task against the declared Gazebo model. The core `robolang` wheel does not import ROS 2. There is no physical-mode option. Before creating MoveIt or gripper clients, the backend requires an advancing `/clock`, `use_sim_time=true`, the declared model in `gz model --list`, active controller hardware components matching `gz_ros2_control/GazeboSimSystem` declarations in the published robot description, and the declared Gazebo detachable-joint topics. It requests initial detachment before motion. Failure is `S501`, with no motion command sent. The backend does not treat language safety limits as hardware safety functions.

The site file maps IDs in `.rob` bindings to a Gazebo model and `base_link` poses. It has exactly `gazebo_model`, `robot`, `objects` (object ID to Gazebo model name), `poses` (location ID to `{frame, position, orientation}`), `grasps` (object ID to approach pose), `markers` (object ID to a distinct ArUco 4x4_50 ID), `regions` (location ID to a `base_link` box `{frame, min, max}` that the object's marker must be inside), `cameras` (a nonempty list, each with a unique `name`, an image `topic`, the camera link's `base_link` pose, `horizontal_fov`, image `width` and `height`, and printed `marker_length` in metres), `obstacles` (`base_link` boxes added to MoveIt's planning scene) and `approach_height` (metres, from 0 to 0.5). Camera poses are calibrations, not observations. Quaternions must be normalized and all coordinates finite. One key is optional: `start_tolerance`, MoveIt's allowed deviation of the arm's start state in radians, above 0 and at most 0.05, default 0.01 (MoveIt's own); the Gazebo scenes set 0.05 because the simulated arm settles slowly (safety case H07, #99). No extra keys, including a physical-mode key, are accepted.

## Execution

`move r to L` gives MoveIt 2 a pose goal from the site file and executes the resulting trajectory through `joint_trajectory_controller`. A motion step passes only when MoveIt reports completed execution, not goal acceptance. `grasp r O` moves through MoveIt to `approach_height` above the site grasp pose, then down to it. It then takes an observation snapshot: the object's marker must be seen under the gripper (as for `holding`, below) or the step fails with S506 before the gripper closes. It closes the gripper action, waits for its final reached-goal result, attaches the declared object with Gazebo's detachable joint, and moves back up. `place r O at L` moves to the site pose and `approach_height` down from it, opens the gripper, detaches, then moves back up. With `approach_height` 0 there are no extra moves. `wait for` advances on `/clock`. The backend stops at the first failure. Other steps, declared speed limits and declared region limits (RoboLang 1.7 `no_go_region`, `in_region`) and declared actions (RoboLang 1.8 `do`, `in_state`: the backend can neither run nor observe them) are rejected with S508 before executing the plan: the backend cannot pass them to the planner yet (decision 0039 P8, gap G2).

The detachable joint is a simulation expedient: one per object, with topics `/model/<robot model>/detachable_joint/<object model>/{attach,detach,state}`. The installed Jetty build starts each attached despite an `initial_attach=false` request, so the harness detaches every object before anything moves and the executor repeats the release during its guard. In the acceptance scenes the 0.1 m boxes are wider than the gripper's 85 mm opening, so the grasp pose keeps the fingertips above the box and the joint carries it; the fingers never touch it. A record says `grasp_model: detachable_joint_after_gripper_close`; it does not claim friction or contact physics has been validated.

## Stop and safe state

Decision [0038](decisions/0038-physical-mode-authorization-stop-approval.md) P7 and P8. A run stops early when it is
cancelled (`--stop-file PATH` holds `cancel`: `S511`), its deadline passes (`--deadline-s S`, simulation seconds from
the end of the guard: `S512`) or its authorization is revoked (the stop file holds `revoke`: `S513`). The stop is
checked before and after every command that can move something, and a watchdog thread with its own node checks it
while a motion runs. On a stop the backend sends no further motion and holds the arm where it is: an empty
`joint_trajectory_controller` trajectory (a controlled stop, power kept), repeated every 0.5 s while stopped, so a
plan sent after the first hold is overridden. A plan computed when the stop came is never executed, and a stopped
motion is never planned again. **The gripper is never commanded after a stop**, so a held object is not dropped; a
gripper motion already under way finishes. A failed step ends in the same safe state.

The record's `stop` is `null`, or `{reason, code, kind: "controlled_hold", safe_state: {position: "hold", gripper:
"unchanged"}, hold}`, where `reason` is `cancelled`, `expired`, `revoked` or `step_failed` and `hold` is `sent` or
`failed: …`. After a hold that was sent, `confirmation` records whether the arm was confirmed stopped (safety case
H18): `confirmed` is true only when fresh `/joint_states` messages (distinct stamps) show no arm joint moving more than
0.001 rad over 500 ms of simulation time, within 3 s of the hold; it also gives `after_ms` (from the first sample to the
start of that window), `max_motion_rad`, the number of samples, the window and the tolerance. Stale joint states never
confirm a stop. An unconfirmed stop is recorded and warned about on stderr; the run's code and exit status do not
change. Confirmation only reads: it commands nothing. A failure before any step (guard, site, preconditions) or of the goal has no stop: nothing is moving.
This stop is RoboLang's own. It is not a safety function: e-stop and protective stops belong to the cell (0038 P6).

## Observations and verdicts

Preconditions are evaluated from one observation snapshot before the first step; the goal from one snapshot after the last step succeeds. Conditions are `object_at`, `robot_at`, `holding` and `robot_ready` ([0031](decisions/0031-observing-region-clear-and-robot-ready.md) R1), combined with `and`, `or` and `not` in three-valued logic as in the symbolic simulator. Any other condition, or an atom naming an object without a marker or an `object_at` location without a region, fails with S508 or S507 before the first motion. Gazebo ground truth is never read.

| Reading | Source | Confidence |
|---|---|---|
| Marker position | for each site camera, ten frames stamped at least 500 ms of simulation time after the request; each detected marker's pose from `solvePnP` (subpixel corners) with ideal pinhole intrinsics from the site camera | per camera, the median position with confidence = the fraction of the ten frames whose detection lies within 1 cm of the median; the reading kept is the most confident camera's, the earlier camera in the site on a tie |
| Tool pose | latest `base_link` to `tool0` transform | 1 |
| Gripper | latest `robotiq_85_left_knuckle_joint` position | 1 |
| Robot readiness | `ros2 control list_hardware_components` and `list_controllers`, queried only when a condition uses `robot_ready`; stamped with the latest joint states | 1 |

A reading is usable only when its confidence is at least `min_confidence` and its age (snapshot time minus reading stamp, in simulation time) is at most `max_age`, from `@verify` or the RoboLang 1.3 defaults 0.9 and 10 s. An atom with an unusable reading is `unknown`.

| Atom | `true` | `false` |
|---|---|---|
| `object_at o l` | the marker of `o` is inside the region of `l` | the marker is seen anywhere else |
| `robot_at r l` | `tool0` is within 2 cm and 0.05 rad of the site pose of `l` | it is not |
| `holding r o` | the gripper is closed (within 0.05 rad of 0.8) and the marker of `o` is under `tool0`: within 10 cm horizontally and 5 to 35 cm below it | the gripper is open, or the marker is seen elsewhere |
| `robot_ready r` | every hardware component the robot description declares, and `joint_state_broadcaster`, `joint_trajectory_controller` and `gripper_trajectory_controller`, are listed `active` | one of them is listed but not active, or not listed at all |

A closed gripper whose object marker no camera sees gives `unknown`; so does `robot_ready` when the controller manager does not answer or the joint states are older than `max_age`. `robot_ready` has no Core form, so a goal using it has `core_outcome: null`. Results follow the symbolic simulator: a false precondition is S101, an unknown one S102; a false goal condition is S301, an unknown one S302, each with `step: null`.

## Failure codes

| Code | Meaning |
|---|---|
| S501 | Simulation-only graph guard failed |
| S502 | MoveIt initialization or planning failed |
| S503 | MoveIt/controller execution failed or aborted |
| S504 | Motion, gripper or simulated wait timed out |
| S505 | Gripper controller rejected, failed or could not reach its goal |
| S506 | Gazebo attachment/detachment failed, or place has no matching grasp |
| S507 | Site or binding is invalid or incomplete |
| S508 | Task feature has no observation or is unsupported by this backend: a condition, a step kind, a failure handler, a speed limit, a region limit, a declared action or a state, or (RoboLang 2.3) a `choose` |
| S509 | The task has a `measure` (RoboLang 1.6): this backend has no value sensors; refused before any motion. RoboLang 2.4: the task reads the robot's own charge (`measure r charge`, or `robot_charge r` in a condition): no battery topic is defined in this backend's profile yet (decision 0048 S8) |
| S510 | The task reads the clock (`measure r time` or `measure r elapsed`, RoboLang 1.9): this backend has no wall clock and no value bindings; refused before any motion |
| S511 | The run was cancelled (stop file) |
| S512 | The run's deadline passed |
| S513 | The run's authorization was revoked (stop file) |
| S514 | The name given as the task is a mission (RoboLang 2.0, decision 0041 M8): a mission runs on the planner's side and this backend is sent tasks only; refused before any motion |
| S515 | The task has a `message_received` (RoboLang 2.1, decision 0043 S8): this backend has no message service, and no channel or sender is declared for it; refused before any motion |
| S518 | The task has a `together` (RoboLang 2.8, decision 0054 P9): two robots acting at the same time are simulation only until Core has a start barrier; refused before any motion |
| S519 | The task reads a person or asks for a separation (RoboLang 2.9, decision 0055 X7): no backend reports people yet, and a separation is the robot controller's; refused before any motion, before the other refusals that read the bindings (the guard of the graph is first) |
| S520 | The task has a force limit (RoboLang 2.10, decision 0056 F8): `@safety max_contact_force` or `with at most F` on a `grasp` or a `do`; no backend keeps a force, and a force limit is the robot controller's; refused before any motion, before the other refusals that read the bindings (the guard of the graph is first) |
| S523 | The task names a version of a skill or asks if one is approved (RoboLang 2.13, decision 0059 T9): no backend keeps versions, and approval is a person's decision; refused before any motion, before every other refusal (a forecast, an interrupt, a force limit, a person reading, the bindings) |
| S522 | The task reads a charge forecast (RoboLang 2.12, decision 0058 P9): no backend reports a battery estimate that can be checked; refused before any motion, before every other refusal (an interrupt, a force limit, a person reading, the bindings) |
| S521 | The task has an interrupt (RoboLang 2.11, decision 0057 I10): a stop that cuts a running step is the robot controller's and no backend keeps one; refused before any motion, before every other refusal (a force limit, a person reading, the bindings) |
| S516 | Reserved: the robot fell or lost balance ([G1 backend](g1-backend-v0.1.md), decision 0046); not used by this backend |
| S517 | Reserved: localization lost ([G1 backend](g1-backend-v0.1.md), decision 0046); not used by this backend |

S101, S102, S301 and S302 have their [simulation](simulation-v1.0.md) meanings, decided from observations.

## Record

Each attempt writes a JSON record, schema `robolang.ros2.run` 0.3 (0.3 adds `stop`), with `mode: simulation`, `backend.kind: ros2-gazebo`, resolved package versions, Task IR, bindings, the `verify` thresholds used, each precondition, ordered step results, each goal condition (`true`, `false`, `unknown` or `not_evaluated`), every observation snapshot with its readings, and `core_outcome`. `state` is `SUCCEEDED` only when every goal condition is `true`; otherwise `FAILED` with a code. The CLI exits 0 for `SUCCEEDED`, 3 for S302 and 1 otherwise.

`core_outcome` is the Core 0.1 `outcome` payload, or `null` when the goal has no Core form. The verifier and reporter are `rl:sim:gazebo`. Each evidence observation states what the readings support (for example `located_in` the location whose region holds the marker), with the reading's stamp, `valid_for` equal to `max_age`, its confidence rounded down to two places, and the sensor and method. Observations are signed with a fixed, published, simulation-only key, like the symbolic simulator's. A criterion is met only when its verdict is `true`. The symbolic simulator's records remain byte-identical.

The Lyrical MoveItPy 2.15.2 binding can crash during Python interpreter teardown after successful execution. The dedicated CLI process writes and closes its record, flushes output, then exits directly with the documented status; it does not destroy MoveItPy in the same process.

## Verification

Unit tests use fake operations and snapshots to check guard ordering, failure propagation, thresholds, the grasp check and verdicts, and validate every generated scene's site. The on-demand/nightly ROS 2 workflow is the acceptance run of 0029 sections 3 and 7: `scripts/scenes.py` generates a Gazebo world and site per benchmark task with the same entity IDs, each task runs three times in a fresh container (`scripts/run_task.sh`), the four failure cases and the two stop cases once each (a stop case also needs the oracle to confirm the safe state: the hold was sent, the arm moves less than 1 cm in 3 s, and a box held at the stop is still closed in the gripper and under it), and a test-only oracle (`scripts/oracle.py`) compares every evaluated goal condition with Gazebo's box and wrist poses and the simulated gripper joint. `scripts/acceptance.py` applies the pass bar.

## OpenManipulator-X bench profile (decision 0047 step 3, simulation only)

To run the same `.rob` tasks in Gazebo and later on the low-energy desktop bench (decision [0047](decisions/0047-low-energy-bench-pilot.md) B7, B10), the site file accepts two optional keys:

- `robot_profile`: `"ur5e"` (default, unchanged) or `"open_manipulator_x"` (4-axis arm joints `joint1`–`joint4`, tool link `end_effector_link`, prismatic gripper `gripper_left_joint`, MoveIt group `arm`, controllers `arm_controller` and `gripper_controller`).
- `bench_limits` (bench-eligible profiles only): `{max_speed_mps, workspace}` checked strictly at site load (`S507`) against E3 (`≤ 0.25 m/s`), E5 (`≤ 0.50 m` corner reach), and every site pose, grasp approach, and region.

When `bench_limits` is set, the executor applies B10 pre-motion convenience checks: linear `@safety max_speed` within `max_speed_mps` scales MoveIt's `max_velocity_scaling_factor`, while speeds above `max_speed_mps`, angular speeds, region limits, or out-of-workspace poses/regions are refused before motion (`S508`). During a run, Dynamixel hardware error status flags (`overload`, `overheating`, `input_voltage`, `motor_encoder`, `electrical_shock`) fail the step with `S503` and trigger the `0038 P7` controlled hold and stop confirmation without commanding the gripper.

The simulation-only guard (`S501`) and `A731` stay active for every site until 0047 step 4 commissioning and owner sign-off. Section 7 tasks, site configuration, symbolic parity world, and the G5 offline commissioning checker live in `backends/ros2/bench_pilot/`.
