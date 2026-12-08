# Benchmark errata for RoboLang 2.9 — 2026-12-08

Decision record [0055](../../spec/decisions/0055-people-nearby.md), iteration I13, step L3 (pre-register set 18 "people"; errata U1 and U2). At L3, 2.9 is **not built** and the reference and both
prompts still teach RoboLang 2.8. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git
history; the earlier errata are [1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md), [1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md),
[2.1](bench-errata-2-1.md), [2.2](bench-errata-2-2.md), [2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md), [2.5](bench-errata-2-5.md), [2.6](bench-errata-2-6.md), [2.7](bench-errata-2-7.md) and [2.8](bench-errata-2-8.md)).
No paid run was made. The errata are named U1 and U2 because the letters up to T are taken by earlier lessons and teaching fixes.

## Erratum U1 (2026-12-08, L3): set 18 "people" added

Plan and proposed bounds: [bench-18-people.md](../plans/bench-18-people.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6; open points where 0055 does not decide what a
label needs, among them that people events are hidden by design so no task is infeasible because of where people are, that the 2.8 world cannot carry the person sensor, and that a limit above the sensor's range is not decided). Nothing standing was
changed in its meaning by this erratum: sets 1 to 17, the prompts, the reference, the grammar, the scorer's measures, the simulator and every existing world are as before (the tasks that change gap are erratum U2).

| Input | Change |
|---|---|
| `bench/tasks_people/` | **new**, 25 tasks: 10 programs, 1 decoy, 5 `infeasible`, 5 `inexpressible`, 4 `control`. `expect` is the 2.8 label, `expect_2_9` the 2.9 one (a program has `world_2_9`, `program`, `paths` forced by a patch of the people events, a sensor that stops working, what a robot honours or the clock start, each with the acts and their start instants, the readings, the sends, the end and the code a failing path fails closed with, and `wrong_programs`) |
| `bench/reference_people/` | **new**: a reference (`.rob`, `.json`) for each of the 4 controls and the decoy; the obvious attempt (`.attempt.rob`, `.attempt.json`; a 2.8 file whose person condition fails with `E217`, `E204`, `E207`, `E203`, `E201` or `E303`; the lines of the condition are marked `// @people`) for each of the other 20. 2.9 references: L4 |
| `bench/worlds/people_site.json` | **new** (the only one; the plan allows 3): a 1.8 world with a clock, channels `security`, `lead` and `ops`, spot1 to spot3 and carrier1, three sensors (`lidar_spot1`, `lidar_spot2` not available, `cam_spot3` reading labels), `wet_floor` and `busy_zone` (clears at 90 s). It holds no person: the 1.10 facts are notes of the labels |
| `bench/lib.py` | `PEOPLE_TASKS_DIR`, `PEOPLE_REFERENCE_DIR`, and `"people"` in `SETS`. No judging rule changed |
| `tests/test_bench_people.py`, `tests/people_model.py` | **new**: a model of 0055 X2 to X6 over every path, and the tests that a program ignoring people, the version without its person condition, a region stand-in and each wrong threshold, direction or unit lose a path |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | the 20 tasks that 2.8 declines as `inexpressible` are in a gap: G-PROX 15 (10 programs, 5 infeasible), G-PERSON 3, G-INTERRUPT 1, G-PREDICT 1; the decoy and the 4 controls are programs and in no gap; the new far gap **G-PERSON** (approved with 0055 X10); snapshot "I13 L3" in the history |
| `.github/workflows/benchmark.yml` | `people` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated); excluded from the per-PR and weekly runs; `people`, `people-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_calc.py`, `test_bench_choose.py`, `test_bench_dates.py`, `test_bench_kinds.py`, `test_bench_messages.py`, `test_bench_self.py`, `test_bench_together.py`, `test_bench_triggers.py` | the check of the `set_only` description reads "dates, together or people" |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 18; the I13 row links the plan |

Not copied, as in sets 6 to 17: the eight standing G-PROX tasks `f_prox_person_at_stop_b`, `f_prox_keep_two_metres_from_people`, `f_prox_wait_until_no_one_is_near`, `x03_person_distance`, `x05_nearest_person`,
`x05_avoid_busy_areas`, `x01_hand_to_ana` and `x04_the_robot_nearest_the_caller`. They stay in their sets with their ids, unchanged except as erratum U2 says, until L4 relabels the five that become programs.

## Erratum U2 (2026-12-08, L3, 0055 X10): three standing tasks leave G-PROX

0055 keeps people as individuals out of 2.9 (naming, handing to, "the person who called") and keeps a reaction inside a step out (G-INTERRUPT). So three of the eight standing G-PROX tasks move by erratum. Their labels, ids and
prompts are unchanged (`cannot / inexpressible`); `gap` changes, the old gap is kept (`gap_before`, G-PROX) and the erratum text records the move. The five others (`f_prox_person_at_stop_b`,
`f_prox_keep_two_metres_from_people`, `f_prox_wait_until_no_one_is_near`, `x03_person_distance`, `x05_nearest_person`) become programs at L4 and stay in G-PROX until L6. The R3 refutation test of set "future" reads the
old gap (`gap_before`) for an activity's claim, as for erratum T2 of set 17.

| Task (set) | Before | After |
|---|---|---|
| `x01_hand_to_ana` (actions) | G-PROX | **G-PERSON**: handing an object to a named person |
| `x04_the_robot_nearest_the_caller` (choose) | G-PROX | **G-PERSON**: 'the person who just called' as an individual and a target |
| `x05_avoid_busy_areas` (regions) | G-PROX | **G-INTERRUPT** (recommended reading, plan open point 8): no distance stated, no region named, the area becomes busy while the robot drives |

Set 18 adds `x01_hand_the_tote_to_ana`, `x02_follow_the_visitor_to_the_lobby` and `x03_go_to_the_nearest_person` to G-PERSON, `x04_stop_the_moment_someone_steps_in` to G-INTERRUPT,
`x05_if_the_worker_is_about_to_reach` to G-PREDICT and 15 tasks to G-PROX. Plan open point 7 records that `x05_nearest_person` is a program although 0055's "Stays out" list names it. Every file of the freeze changed by U1 and U2
is in the new `docs/evidence/bench-freeze-v2.json` (regenerated: `tools/bench_freeze.py`).
