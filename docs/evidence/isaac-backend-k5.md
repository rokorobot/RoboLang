# Isaac OS backend, K5: arm targets from outside the graph (2026-12-07)

Spec: [isaac-backend-v0.1.md](../../spec/isaac-backend-v0.1.md), section K5; decision
[0051](../../spec/decisions/0051-isaac-os-execution-backend.md) section 5. One RTX 4090 (8 CPUs, 32 GB), 31 minutes,
1,398 Cloud Credits. `scripts/k5.sh`: set-up (ROS 2 and the graph, 21 minutes), then `scripts/exp_arm_reach.py` twice,
each on a fresh stand-in and controller. Logs (controller, launcher, stand-in, oracle, results):
[`isaac-backend-k5/k5-logs.tgz`](isaac-backend-k5/k5-logs.tgz).

**Result: K5 passes.** `ArmBlendOp` compiled on its first build (the graph: "plan.ok, 0 diagnostics"). In both runs the
right arm took RoboLang's targets from ROS 2 while the robot stood free under the WBC.

| | Run 1 | Run 2 | Bar |
|---|---|---|---|
| Tracking after each move, clear / ready / reach (max over joints 15-28) | 0.024 / 0.030 / 0.038 rad | 0.024 / 0.030 / 0.038 rad | ≤ 0.12 rad |
| Pelvis drift while standing through the three moves | 0.008 m | 0.007 m | ≤ 0.10 m |
| Arm targets silent for 5 s: the arm holds | 0.038 rad from the target | 0.040 rad | ≤ 0.12 rad |
| Walk 3 s at 0.3 m/s with the arm at the ready pose (measured only) | 0.88 m, arm 0.030 rad, upright | 0.72 m, arm 0.030 rad, upright | |
| Release (weight to 0): back to the WBC's own arm pose | 0.009 rad | 0.006 rad | ≤ 0.15 rad |
| Fallen at any point | no | no | |
| The waist (the WBC's) during the moves | within 0.006 rad of 0 | within 0.006 rad of 0 | |

The reach pose is about 1 rad from the WBC's arm pose at the shoulder, so the tracking is RoboLang's targets, not the
WBC's own pose.

**Real time: not valid by the acceptance rule.** The stand-in ran at 0.992 and 0.982 of real time overall, but with 2
and 5 stalls and a worst second at 0.75 (the G1 rule for acceptance runs: no stall, every second ≥ 0.95). Phase 3, on
the same kind of box, was clean; the cause here is not established. K5 is a capability check, not an acceptance run.
The `grasp` and `place` acceptance runs must be real-time valid.

## Small findings

- The "blended in" log line reports the weight as 0.00: the first non-zero weight of a min-jerk ramp is about 1e-5.
  Cosmetic.
- The joint-state subscriber skipped 155–172 ticks per run, as in phase 3 (about 120).

## Next

`grasp` and `place` (spec, "After K5"): arm work in the free stance (the WBC balances; the G1 stand-in welds the pelvis
for it), the waist lean the G1 grasp may use (the waist is the WBC's here), and `e_pick_place` acceptance runs.
