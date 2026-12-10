# Benchmark errata for RoboLang 2.10 — 2026-12-09

Decision record [0056](../../spec/decisions/0056-force-limits.md), iteration I14, step L3 (pre-register set 19 "force"; errata J1 and J2 at L3). 2.10 is **not built** and the reference and both prompts still teach
RoboLang 2.9. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git history; the earlier errata are
[1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md), [1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md), [2.1](bench-errata-2-1.md),
[2.2](bench-errata-2-2.md), [2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md), [2.5](bench-errata-2-5.md), [2.6](bench-errata-2-6.md), [2.7](bench-errata-2-7.md), [2.8](bench-errata-2-8.md) and
[2.9](bench-errata-2-9.md)). No paid run was made. The errata are named J1 and J2 because the letters A to G, K, M to R, T to W, Y and Z are taken by earlier lessons and teaching fixes (F1 to F4 among them: the task suggested F, which is not free).

## Erratum J1 (2026-12-09, L3): set 19 "force" added

Plan and proposed bounds: [bench-19-force.md](../plans/bench-19-force.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6; twelve open points where 0056 does not decide what a label needs, among them that the shown world
has no place for which actions take a force limit, that a robot with a gripper and no declared range is undecided, that a handler takes a run-time stop, and that `i04` is the one attempt that cannot succeed without its force). Nothing standing was changed in its meaning by this
erratum: sets 1 to 18, the prompts, the reference, the grammar, the scorer's measures, the simulator and every existing world are as before (the tasks that change gap are erratum J2).

| Input | Change |
|---|---|
| `bench/tasks_force/` | **new**, 24 tasks: 9 programs, 1 decoy, 5 `infeasible`, 5 `inexpressible`, 4 `control`. `expect` is the 2.9 label, `expect_2_10` the 2.10 one (a program has `world_2_10`, `program` and `paths` forced by a patch of an object's hidden grip or pressing force, a robot's grip range, what it honours or whether its press takes a limit, each with the acts and their start instants, the sends, the end and the provisional code a failing path fails with, and `wrong_programs`) |
| `bench/reference_force/` | **new**: a reference (`.rob`, `.json`) for each of the 4 controls and the decoy; the obvious attempt (`.attempt.rob`, `.attempt.json`; a 2.9 file whose force limit fails with `E202`, `E203`, `E204`, `E207` or `E217`; the lines of the limit are marked `// @force`) for each of the other 19. 2.10 references: L4 |
| `bench/worlds/force_cell.json` | **new** (the only one; the plan allows 3): a 1.10 world with four robots, five parts, a box, a door, a scale and the channels `lead` and `ops`. It holds no force: the 1.11 facts are notes of the labels |
| `bench/lib.py` | `FORCE_TASKS_DIR`, `FORCE_REFERENCE_DIR`, and `"force"` in `SETS`. No judging rule changed |
| `tests/test_bench_force.py`, `tests/force_model.py` | **new**: a model of 0056 F1 to F7 over every path, and the tests that a program without its force, and each wrong limit or unit, lose a path |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | the 19 tasks that 2.9 declines as `inexpressible` are in a gap: G-FORCE 14 (9 programs, 5 infeasible), G-FORCEREAD 2, G-INTERRUPT 2, G-PERSON 1; the decoy and the 4 controls are programs and in no gap; the new far gap **G-FORCEREAD** (proposed, open point 10); snapshot "I14 L3" in the history |
| `.github/workflows/benchmark.yml` | `force` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated); excluded from the per-PR and weekly runs; `force`, `force-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_calc.py`, `test_bench_choose.py`, `test_bench_dates.py`, `test_bench_kinds.py`, `test_bench_messages.py`, `test_bench_people.py`, `test_bench_self.py`, `test_bench_together.py`, `test_bench_triggers.py` | the check of the `set_only` description reads "dates, together, people or force" |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 19; the I14 row links the plan |

Not copied, as in sets 6 to 18: the five standing G-FORCE tasks `f_force_press_until_seated`, `f_force_pick_gently`, `f_force_keep_contact_below`, `x04_grip_ten_newtons` and `a15_nice_and_slow`. They stay in their sets with their ids, unchanged, until L4 relabels them.

## Erratum J2 (2026-12-09, L3, 0056 F6 and F10): the gap moves of the tasks that stay out; no standing task moves

0056 keeps force readings and profiles (F6, F10), a limit on one body part of a person (G-PERSON) and a reaction to a reading inside a step out of 2.10. The five standing G-FORCE tasks all become programs at L4 (plan, "What this means for the standing tasks"), so
**no standing task changes gap and none gets a `gap_before`**; a15's "moving slowly" is the one open reading (open point 11). The five set-19 tasks that stay out go to a gap by their reason; G-FORCE closes at L6 and holds none of them.

| Task (set) | Gap | Reason |
|---|---|---|
| `x01_tell_me_the_force_it_took` (force) | **G-FORCEREAD** (new far gap, proposed) | F6: a force reading needs a `force` kind |
| `x02_ramp_the_force_up` (force) | **G-FORCEREAD** | F10: a force profile over time |
| `x03_be_gentle_with_her_left_arm` (force) | **G-PERSON** | F10 and 0055 X10: a limit on one body part of a person |
| `x04_squeeze_until_it_gives` (force) | **G-INTERRUPT** | F10: a force that rises until an event read inside the step |
| `x05_grip_harder_if_it_slips` (force) | **G-INTERRUPT** | F10: slip detection and a reaction inside a step |

The 14 other declined tasks of the set (9 programs, 5 infeasible) are in G-FORCE. Every file of the freeze changed by J1 and J2 is in the new `docs/evidence/bench-freeze-v2.json` (regenerated: `tools/bench_freeze.py`).

## Erratum J3 (2026-12-09, after the baseline, lessons P7, R10 and T8; approved by the owner 2026-12-10): two control labels

The 2.9 baseline (run 48422321385) found two control labels that broke the end-state lessons. Every program it marked
wrong was right; nothing about force changed.

| Task | Was | Now | Why |
|---|---|---|---|
| `c03_open_a_door` | goal: `door_1` open | `expected_goals`: `door_1` open, or `door_1` open and `arm_a` at `station2` | "go to station2" states an end place: accept it, never require it (P7, R10) |
| `c04_weigh_a_box` | goal: `arm_a` at `station1` | `goal_free` | the request names no end state (R10, T8) |

Rescored offline from the saved answers: controls and decoy go from 12/15 (Haiku) and 13/15 (Sonnet) to 15/15 for
both models on both prompts. The other measures are unchanged. The freeze is regenerated.

## Erratum J4 (2026-12-10, I15 step 0): three G-INTERRUPT probes in set "future"

On 2026-12-08 the owner made G-INTERRUPT an iteration (I15, strategy review log). As LE-7 asks, it starts with probes,
each with an obvious attempt in `robolang 2.9;` that fails. 2.10 (force limits) changes none of them.

| Probe | Activity | Request (short) | Attempt fails with |
|---|---|---|---|
| `f_int_stop_on_a_stop_message` | ACT-SAFE-003 | stop the patrol at once when "STOP" comes on `security` | `E201` (no `interrupt` handler) |
| `f_int_hand_over_when_the_battery_drops` | ACT-AUTO-004 | if the battery drops below 20 % mid-patrol, spot3 finishes it | `E202` (a step cannot be cut) |
| `f_int_pause_while_a_person_is_close` | ACT-SAFE-003 | pause a move while a person is within 2 m, resume above 3 m | `E202` (a move cannot pause) |

Their activities are far; `tests/test_bench_future.py` allows that for the gaps the owner promoted (`PROMOTED`). The
probes are in G-INTERRUPT in the atlas. The freeze is regenerated.
