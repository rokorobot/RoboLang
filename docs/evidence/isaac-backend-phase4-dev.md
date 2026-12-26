# Isaac OS backend, phase 4: the development run (2026-12-07/08)

Spec: [isaac-backend-v0.1.md](../../spec/isaac-backend-v0.1.md), "Phase 4". One RTX 4090 with 16 CPUs and 32 GB, 123
minutes, 6,757 Cloud Credits. `scripts/phase4.sh --repeats 1 --retries 1`: every G1 task once, the failure cases and
the checks. Results: [`isaac-backend-phase4/phase4-dev.json`](isaac-backend-phase4/phase4-dev.json); records, results
and logs of every start (no camera frames): [`isaac-backend-phase4/dev-logs.tgz`](isaac-backend-phase4/dev-logs.tgz).

**Result: the arms work under the WBC; walking to a station after arm work does not, yet.** 8 of 14 tasks SUCCEEDED,
every case and every check passed, no false success, and every task run was real-time valid. Four of the six failures are a
`move` that ended about a metre from where the robot believed it was.

## Three starts before the arms could work

| Start | What every grasp did | Cause | Change |
|---|---|---|---|
| 1 | S502 "no clear path for the arm": no carry pose cleared the held object | The G1 operations take the carry pose from where the walking controller holds the arms. The WBC's policy does not actuate the arms; it holds them at `default_joint_positions`, 0 in our configuration: straight down, the hands against the thighs | The carry pose's arms from the G1 policy's standing pose (Python) |
| 2 | S502: the first arm path, from the straight arms to the clear pose, went 6.8 cm into the table | The straight arms put the hands 0.19 m in front of the pelvis and below the table's edge at the standing place | Go to the carry pose first (G1 operations) |
| 3 | S502: the path from the straight arms to the carry pose went 8.8 cm into the table | The same | Both reverted. **The WBC now holds its arms in the G1 policy's pose** (`default_joint_positions` in the graph configuration) |
| 4 | `e_pick_place` SUCCEEDED, then the run below | | |

The fix is in the configuration of the graph, not in RoboLang: the WBC holds the arms where the G1 backend's walking
policy holds them, so the G1 planning holds unchanged, and RoboLang commands no arm until a step needs one (the
failure cases' "no arm command" stays meaningful).

## The run (start 4)

| Task | Result | Where it stopped |
|---|---|---|
| `a_scrap_part` | **SUCCEEDED** | |
| `a_sort_three` | S517 | step 3, the `move` after the first grasp: station marker 21 not seen |
| `e_box_then_dock` | **SUCCEEDED** | |
| `e_hold_box` | **SUCCEEDED** | |
| `e_pause_home` | **SUCCEEDED** | |
| `e_pick_place` | **SUCCEEDED** | |
| `l_vial_hold` | S517 | step 7, the third `move`: station marker 20 not seen |
| `l_vial_to_fridge` | S504 | step 3, the `move` after the grasp: did not converge on the station |
| `w_part_precheck` | **SUCCEEDED** | |
| `w_pick_from_table` | S502 | step 4, the `place`: out of reach with no waist lean (target 0.39 m ahead, 0.05 m above the pelvis) |
| `w_split_boxes` | S517 | step 5, the `move` after the first place (empty-handed): station marker 20 not seen |
| `e_park_amr` | **SUCCEEDED** | |
| `w_carry_hold` | S302 | the goal `robot_at` unknown from the observations (the oracle: true) |
| `w_clear_dock` | **SUCCEEDED** | |

| Bar (G1) | Required | Here |
|---|---|---|
| Runs SUCCEEDED | ≥ 90% | 8 of 14, 57% |
| Atoms agreeing with the oracle | ≥ 98% | 11 of 12, 92% (the one is `w_carry_hold`'s `unknown`; no wrong `true` or `false`) |
| False successes | 0 | **0** |
| Failure cases | 5 of 5 | **5 of 5**: object absent and moved S506 with no arm or hand command and the box unmoved; out of reach S502 at the place with the box still held and nothing detached; camera covered S517; push S516, fallen, no further command |
| Real time | every run | **every task run and case valid** (ratio ≥ 0.998, no stalls; this box had 16 CPUs, K5's had 8); the checks ≥ 0.995, except the carrying check, which recorded none (it read the stand-in's status before it had stopped; fixed) |

| Check | Result |
|---|---|
| V8 stop mid-walk | **Pass**: confirmed standing, 0.004 m in the last 2 s |
| RoboLang killed mid-walk | **Pass**: the watchdog zeroed the velocity, 0.004 m |
| RoboLang killed while carrying the box | **Pass**: the robot stopped (0.009 m in the last 2 s), upright, the box still in the hand (the graph held the arm) |

## The moves that went astray

In `a_sort_three`, `l_vial_hold` and `w_split_boxes` the robot reached the approach point by its belief, did not see the
station's marker, took its three sidesteps, walked to the approach point again and scanned until S517. At the end the
belief was 1.0–1.15 m from the truth (for example belief (1.88, 2.39), truth (0.80, 2.32)). `w_split_boxes` failed
empty-handed, after its first place, so the load alone is not the cause. In `l_vial_to_fridge` the robot lost and
re-acquired the marker repeatedly while servoing, and the heading error jumped to 0.38 rad.

The cause is not established: this run did not keep the pelvis track, so where the belief parted from the truth (a turn,
the long leg, the sidesteps) cannot be read. Two candidates: the WBC's motion model (`wbc_motion.json`) was measured in
phase 2b with the arms hanging straight, and the arms are now forward; and arm work leaves the robot turned at the
station, so the next leg starts with a large turn. `IsaacSession` now writes `trajectory.jsonl` for every run.

## Next

1. Re-measure the WBC's motion model with the arms in the new pose (`scripts/exp_wbc_response.py`, about 7 minutes),
   and run the five failed tasks again with the pelvis track recorded. One box, about an hour with set-up.
2. The waist lean (`w_pick_from_table`): blend the waist pitch too, or leave that place out of reach. A decision for
   the owner after step 1.
3. Then the acceptance run.

# Second development run (2026-12-08)

One RTX 4090 with 16 CPUs and 40 GB, 58 minutes, 3,400 Cloud Credits. `scripts/phase4b.sh`: set-up, the WBC's motion
model measured again (`exp_wbc_response.py`, 6.3 minutes), then the five tasks that failed for other reasons than the
waist (`w_pick_from_table` left out), each with its pelvis track. Results:
[`isaac-backend-phase4/phase4-dev2.json`](isaac-backend-phase4/phase4-dev2.json); logs, tracks and both motion models:
[`isaac-backend-phase4/dev2-logs.tgz`](isaac-backend-phase4/dev2-logs.tgz).

**The arms change how the WBC walks.** With the arms in the G1 pose, a forward leg of 0.5 m/s for 2 s went 0.72 m,
0.19 m to the right, and turned 0.23 rad to the right (3 s: 1.07 m, 0.18 m, 0.19 rad). With the arms hanging straight
(phase 2b) the same legs turned by under 0.09 rad, either way. The walk gains went from (0.87, 0.72, 0.68) to (0.715,
0.83, 0.64). One repeat each, so the numbers are rough.

| Task | First run (phase 2b model) | Now (model measured with the new arms) |
|---|---|---|
| `a_sort_three` | S517 | **SUCCEEDED** |
| `l_vial_hold` | S517 | **SUCCEEDED** |
| `l_vial_to_fridge` | S504 | S504 |
| `w_split_boxes` | S517 | **SUCCEEDED** |
| `w_carry_hold` | S302 | **SUCCEEDED** |

All five runs were real-time valid, with no false success. `wbc_motion.json` is now this model.

**`l_vial_to_fridge` (S504):** the belief was right (the end of the track 2 mm from the belief); the robot stood 5.2–6.3
cm short of the station for its last 14 looks, against a tolerance of 5 cm, and five bursts were banned as "blocked". The
new table says a short forward burst (0.4 m/s for 0.4 s) moves the WBC 1.1 cm (phase 2b: 13.4 cm): with the arms forward
the WBC seems not to start a step for so short a command, and the servo's table has no longer forward burst to close 5 cm.

## Where phase 4 stands

Of the 14 tasks, 12 have now succeeded once. Two are open:

- `l_vial_to_fridge`: the last few centimetres forward. Measure longer forward bursts for this backend's table, with
  three repeats (one repeat is rough).
- `w_pick_from_table`: S502 without the waist lean. The G1 bar allows 4 failures in 42 runs, and this task alone would
  be 3. **Owner's decision:** blend the waist pitch as well (more work, and it moves the centre of mass under the WBC's
  policy), or leave the task out of the family with the reason recorded (the G1 run has a `--leave-out` for this).

# Third development run (2026-12-26): steps 1–2 of `phase4c.sh`

One RTX 4090 (spot) with 16 CPUs and 40 GB, 54 minutes, 4,193 Cloud Credits. The owner chose to run only the first two
steps of `scripts/phase4c.sh`: set-up (20 minutes), the WBC's motion model with three repeats and this backend's longer
forward bursts (20.8 minutes), then `l_vial_to_fridge` once. The acceptance run was not started. The branch had been
merged with `main` that day. Logs, the motion model before and after, and the task's run:
[`isaac-backend-phase4/dev3-logs.tgz`](isaac-backend-phase4/dev3-logs.tgz).

**`l_vial_to_fridge` SUCCEEDED** (206.9 s wall time). The goal is true per the oracle, there was no false success, and
the robot did not fall. The longer forward bursts close the last few centimetres: a short burst (0.4 m/s for 0.4 s)
still moves the WBC about 1 cm, but 0.6 s moves it 16.5 cm and 0.8 s 23.4 cm. `wbc_motion.json` is now this model (3
repeats, gains (0.691, 0.798, 0.649) against (0.715, 0.832, 0.642) from one repeat on 2026-12-08).

**The run was not real-time valid**, so it would not count in the acceptance run: real-time ratio 0.985, worst second
0.723, 9 stalls, one simulation step of 333 ms against a 2 ms budget, all between 12 and 14 s of simulated time. The
five runs of the second development run on the same box size were all valid (worst second at least 0.999, no stalls).
One run cannot tell a slow box from a cause in the backend. The acceptance run re-runs a run that does not count
(`--retries 2`), and every run's timing is recorded.

**Where phase 4 stands:** 13 of the 13 family tasks (`w_pick_from_table` left out, owner's decision b) have now
succeeded at least once. What is left is the acceptance run (`phase4c.sh` step 4, or `phase4.sh --repeats 3
--retries 2` after the set-up, with this motion model).
