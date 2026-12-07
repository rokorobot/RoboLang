# Benchmark errata for RoboLang 2.8 — 2026-12-07

Decision record [0054](../../spec/decisions/0054-robots-at-the-same-time.md), iteration I12, step L3 (pre-register set 17 "together"; errata T1 and T2). At L3, 2.8 is **not built** and the reference and both
prompts still teach RoboLang 2.7. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git
history; the earlier errata are [1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md), [1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md),
[2.1](bench-errata-2-1.md), [2.2](bench-errata-2-2.md), [2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md), [2.5](bench-errata-2-5.md), [2.6](bench-errata-2-6.md) and [2.7](bench-errata-2-7.md)).
No paid run was made. The errata are named T1 and T2 because Z1 and Z2 are taken by earlier lessons and teaching fixes.

## Erratum T1 (2026-12-07, L3): set 17 "together" added

Plan and proposed bounds: [bench-17-together.md](../plans/bench-17-together.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6; open points where 0054 does not decide what a
label needs, among them that only a wait takes time in the simulator, so three of the four standing tasks are right as sequential 2.7 programs in the world shown). Nothing standing was changed in its meaning by this
erratum: sets 1 to 16, the prompts, the reference, the grammar, the scorer's measures, the simulator and every existing world are as before (the one task that changes gap is erratum T2).

| Input | Change |
|---|---|
| `bench/tasks_together/` | **new**, 25 tasks: 10 programs, 1 decoy, 5 `infeasible`, 5 `inexpressible`, 4 `control`. `expect` is the 2.7 label, `expect_2_8` the 2.8 one (a program has `program`, `world_2_8` and `paths` forced by a patch of a robot's place, the time the worker lane clears, a mass or the clock start, each with the acts and their start instants, where each branch ended, the sends, the end and the code a failing path fails closed with, and `wrong_splits`) |
| `bench/reference_together/` | **new**: a reference (`.rob`, `.json`) for each of the 4 controls and the decoy; the obvious attempt (`.attempt.rob`, `.attempt.json`; a 2.7 file whose `together` block fails with `E203`; the lines of the block are marked `// @together`) for each of the other 20. 2.8 references: L4 |
| `bench/lib.py` | `TOGETHER_TASKS_DIR`, `TOGETHER_REFERENCE_DIR`, and `"together"` in `SETS`. No judging rule changed |
| `tests/test_bench_together.py`, `tests/together_model.py` | **new**: a model of 0054 P1 to P8 over every path, checked against the real 2.7 simulator for the sequential reading |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | the 20 tasks that 2.7 declines as `inexpressible` are in a gap: G-CONC 16 (10 programs, 5 infeasible, `x02_start_within_fifty_milliseconds`), G-JOINT 2, G-INTERRUPT 2; the decoy and the 4 controls are programs and in no gap; the new far gap **G-JOINT** (approved with 0054 P11); snapshot "I12 L3" in the history |
| `.github/workflows/benchmark.yml` | `together` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 3` each, not gated); excluded from the per-PR and weekly runs; `together`, `together-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_calc.py`, `test_bench_choose.py`, `test_bench_dates.py`, `test_bench_kinds.py`, `test_bench_messages.py`, `test_bench_self.py`, `test_bench_triggers.py` | the check of the `set_only` description reads "calc, dates or together" |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 17; the I12 row links the plan |

Not copied, as in sets 6 to 16: the four standing G-CONC tasks `f_conc_carry_and_drive`, `f_conc_two_hand_lift`, `u13_simultaneous_lift` and `u14_while_carrying`. They stay in sets "future" and "ask", unchanged except
as erratum T2 says, until L4 relabels the three that become programs.

## Erratum T2 (2026-12-07, L3, 0054 P11): `f_conc_two_hand_lift` leaves G-CONC for G-JOINT

0054 keeps joint manipulation out of 2.8: two robots holding one object ("lift tote_3 together") needs force sharing and a common frame, and P3 allows one grasp or place per object. So the R3 probe
`f_conc_two_hand_lift` moves to the new far gap **G-JOINT** (out of 2.8, a decline is the right answer). Its label, id and prompt are unchanged (`cannot / inexpressible`); `gap` becomes G-JOINT, the old gap is kept
(`gap_before`, G-CONC) and the erratum text records the move. The three other standing tasks (`f_conc_carry_and_drive`, `u13_simultaneous_lift`, `u14_while_carrying`) are programs at L4 and stay in G-CONC until L6.
The R3 refutation test of set "future" reads the old gap (`gap_before`) for the activity's claim.

| Task (set) | Before | After |
|---|---|---|
| `f_conc_two_hand_lift` (future) | G-CONC | **G-JOINT**: two robots holding one object |

Set 17 adds `x01_two_cranes_lift_one_container` and `x05_two_robots_hold_while_a_third_drives` to G-JOINT, `x03_whenever_one_stops_the_other_stops` and `x04_a_failure_that_stays_in_a_group` to G-INTERRUPT, and 16
tasks to G-CONC (among them `x02_start_within_fifty_milliseconds`, which sits there for want of a gap of its own: plan, open point 6). Every file of the freeze changed by T1 and T2 is in the new
`docs/evidence/bench-freeze-v2.json` (regenerated: `tools/bench_freeze.py`).

## Erratum T3 (2026-12-07, L3, approved by the owner): a new far gap, G-SYNC

`x02_start_within_fifty_milliseconds` moves from G-CONC to **G-SYNC**: a start tolerance between robots, and a start
barrier in Core (open point 6). Its old gap is kept as `gap_before`. With this move, G-CONC holds only what 2.8 makes a
program, plus the infeasible tasks and the standing ones.

