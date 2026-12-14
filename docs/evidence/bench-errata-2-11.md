# Benchmark errata for RoboLang 2.11 — 2026-12-12

Decision record [0057](../../spec/decisions/0057-interrupts.md), iteration I15, step L3 (pre-register set 20 "interrupt"; errata I1 and I2 at L3). 2.11 is **not built** and the reference and both prompts still teach
RoboLang 2.10. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git history; the earlier errata are
[1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md), [1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md), [2.1](bench-errata-2-1.md),
[2.2](bench-errata-2-2.md), [2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md), [2.5](bench-errata-2-5.md), [2.6](bench-errata-2-6.md), [2.7](bench-errata-2-7.md), [2.8](bench-errata-2-8.md),
[2.9](bench-errata-2-9.md) and [2.10](bench-errata-2-10.md)). No paid run was made. The errata are named I1 and I2 because the letters A to G, H, J, K, M to R, T to W, Y and Z are taken by earlier lessons and teaching fixes
(the free ones were I, L, S and X).

## Erratum I1 (2026-12-12, L3): set 20 "interrupt" added

Plan and proposed bounds: [bench-20-interrupt.md](../plans/bench-20-interrupt.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6; twelve open points where 0057 does not decide what a label needs, among them the
instants at the edge of a step, the time of a resumed step, an interrupt on a condition that can never be known, a person's reading while the robot is on its way, a message condition that stays true, and that `p07` is the one attempt that does not
succeed without its interrupt in the world as shown). Nothing standing was changed in its meaning by this erratum: sets 1 to 19, the prompts, the reference, the grammar, the scorer's measures, the simulator and every existing world are as before (the tasks
that change gap are erratum I2).

| Input | Change |
|---|---|
| `bench/tasks_interrupt/` | **new**, 23 tasks: 9 programs, 1 decoy, 4 `infeasible`, 5 `inexpressible`, 4 `control`. `expect` is the 2.10 label, `expect_2_11` the 2.11 one (a program has `world_2_11` (the 1.12 durations), `program`, `paths` forced by a patch of the hidden events (a message, a charge event, a person, a start charge), each with the acts and their start instants and cuts, the sends, the end, which interrupt fired and where, the runs of a mission and the provisional code a failing path fails with, and `wrong_programs`) |
| `bench/reference_interrupt/` | **new**: a 2.10 reference (`.rob`, `.json`) for each of the 4 controls and the decoy; the obvious attempt (`.attempt.rob`, `.attempt.json`; a 2.10 file whose `interrupt` clause fails with `E201`; the lines of the interrupt are marked `// @interrupt`) for each of the other 18. 2.11 references: L4 |
| `bench/worlds/interrupt_site.json` | **new** (the only one; the plan allows 2): a 1.10 world with six robots, two totes, three parts, a region and the channels `security`, `lead` and `ops`. It holds no event and no duration: the hidden events are the paths', the 1.12 durations are notes of the labels |
| `bench/lib.py` | `INTERRUPT_TASKS_DIR`, `INTERRUPT_REFERENCE_DIR`, and `"interrupt"` in `SETS`. No judging rule changed |
| `tests/test_bench_interrupt.py`, `tests/interrupt_model.py` | **new**: a model of 0057 I2 to I9 over every path, and the tests that a program without its interrupt, one that looks only between steps, and each wrong condition, edge or ending lose a path |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | the 18 tasks that 2.10 declines as `inexpressible` are in a gap: G-INTERRUPT 13 (9 programs, 4 infeasible), G-REPLAN 1, G-GROUPSTOP 1, G-FORCEREAD 1, G-HEALTH 1, G-PREDICT 1; the decoy and the 4 controls are programs and in no gap; the new far gaps **G-REPLAN** and **G-GROUPSTOP** (proposed, open point 11); snapshot "I15 L3" in the history |
| `.github/workflows/benchmark.yml` | `interrupt` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated); excluded from the per-PR and weekly runs; `interrupt`, `interrupt-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_calc.py`, `test_bench_choose.py`, `test_bench_dates.py`, `test_bench_force.py`, `test_bench_kinds.py`, `test_bench_messages.py`, `test_bench_people.py`, `test_bench_self.py`, `test_bench_together.py`, `test_bench_triggers.py` | the check of the `set_only` description reads "together, people, force or interrupt" |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 20; the I15 row links the plan |

Not copied, as in sets 6 to 19: the twelve standing G-INTERRUPT tasks (the nine of 0057 "Evidence" and the three probes `f_int_stop_on_a_stop_message`, `f_int_hand_over_when_the_battery_drops`, `f_int_pause_while_a_person_is_close`). They stay in their sets with their
ids, unchanged, until L4 relabels the seven that become programs.

## Erratum I2 (2026-12-12, L3, 0057 I12 and I13): the gap moves of the standing tasks that stay out; the seven programs do not move

0057 keeps replanning, a condition on another robot's run and a force reading inside a step out of 2.11. Seven standing tasks become programs at L4 (`x05_every_time_it_drops_below_twenty`, `x02_the_moment_the_battery_drops_mid_round`,
`x05_stop_the_round_if_stop_comes`, `x04_stop_the_moment_someone_steps_in` and the three probes): they keep their gap, G-INTERRUPT, until L6, and **none changes gap**. The five that stay out leave G-INTERRUPT for a gap by their reason, and keep the old one in
`gap_before` (the first gap, for `x05_avoid_busy_areas`: G-PROX, then G-INTERRUPT by erratum U2); G-INTERRUPT closes at L6 and holds none of them. The five set-20 tasks that stay out go to a gap by their reason too.

| Task (set) | Gap | Reason |
|---|---|---|
| `x04_squeeze_until_it_gives` (force) | **G-FORCEREAD** (was G-INTERRUPT) | I12, I13: a force that rises until an event the robot reads inside the step needs a force reading |
| `x05_grip_harder_if_it_slips` (force) | **G-FORCEREAD** (was G-INTERRUPT) | I12, I13: slip is a reading inside a step |
| `x05_avoid_busy_areas` (regions) | **G-REPLAN** (new far gap, proposed; was G-INTERRUPT, `gap_before` G-PROX) | I12: a new route around what became busy is replanning, not a cut |
| `x03_whenever_one_stops_the_other_stops` (together) | **G-GROUPSTOP** (new far gap, proposed; was G-INTERRUPT) | I12, I13: a condition on another robot's run |
| `x04_a_failure_that_stays_in_a_group` (together) | **G-GROUPSTOP** (was G-INTERRUPT) | I12, I13: a different outcome for each robot's failure |
| `x03_a_slip_inside_the_grip` (interrupt) | G-FORCEREAD | I12, I13 |
| `x01_go_round_the_area_that_becomes_busy` (interrupt) | G-REPLAN | I12 |
| `x02_stop_the_other_robot_when_one_stops` (interrupt) | G-GROUPSTOP | I12, I13 |
| `x04_a_joint_fault_in_the_middle_of_a_carry` (interrupt) | G-HEALTH | I12 |
| `x05_stop_when_the_chance_of_success_drops` (interrupt) | G-PREDICT | I12 |

The 13 other declined tasks of the set (9 programs, 4 infeasible) are in G-INTERRUPT. Every file of the freeze changed by I1 and I2 is in the new `docs/evidence/bench-freeze-v2.json` (regenerated: `tools/bench_freeze.py`).

## Erratum L1 (2026-12-14, after the baseline, lessons Q4 and W4; approved by the owner 2026-12-14): `p02` asks for the cut

The 2.10 baseline (run 49271592490) found that `p02_hand_the_carry_over_when_the_battery_drops` did not ask for what
its label tests. "If carrier1's battery drops below 20 percent before it has picked the tote up, have carrier2 do the
whole carry instead" is met by a 2.10 program that reads the charge just before the grasp (a charge only drops, so
the reading sees any drop during the drive), and all 12 answers (both models, both prompts) wrote one. The label
cuts carrier1's move and grasp at the instant of the drop, which the request never asked for.

The request now reads: "If carrier1's battery drops below 20 percent **at any moment** before it has picked the tote
up, **stop it at once** and have carrier2 do the whole carry instead." The labels, paths and attempt are unchanged.
A confirming run on `p02` (2.10, full prompt, both models, 3 repeats, run 49314367952, $0.15) measures the new
request: **6/6 `cannot / inexpressible`**, each naming the missing interrupt. The freeze is regenerated.
