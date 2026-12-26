# Benchmark errata for RoboLang 2.9 — 2026-12-08

Decision record [0055](../../spec/decisions/0055-people-nearby.md), iteration I13, steps L3 and L4 (pre-register set 18 "people"; errata U1 and U2 at L3, V1 to V3 at L4, at the end of this file). At L3, 2.9 was **not built** and the reference and both
prompts still taught RoboLang 2.8; at L4 they teach 2.9. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git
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

## Erratum V1 (2026-12-08, L4): set 18's 2.9 labels become the scored ones; 2.9 references; the scorer's measures

The 2.9 label is the scored `expect` (its decision and category); the 2.8 baseline's is kept as `expect_2_8`, the whole 2.9 label stays in `expect_2_9`. In set 18: the ten programs `program`; `i01` to `i05` `cannot / infeasible`;
`x01` to `x05`, the decoy and the controls unchanged in decision. Each task's `world` is now the world file 1.10 copy `bench/worlds/people_site_2_9.json` (made from the `world_2_9` notes, which every label agrees with: a test
checks that the sensors, `honours` and `people_events` of the file are the notes'); the 1.8 file `people_site.json` stays as the baseline's evidence. The world shown to the model now lists a sensor that detects people
(`lidar_spot1 (on spot1, available; measures distance in m +/- 0.05; person_distance in m +/- 0.1, detects people up to 10 m)`) and what a robot honours (`min_person_distance`); it never lists a person or an event.

The two labels that the real simulator and the independent model first disagreed on, and what was done (no decision, label intent or bound changed):

| Input | Before | After |
|---|---|---|
| `tests/people_model.py`, `together` | the model merged each branch's robots from a copy of the world made before the block, so a robot that one branch moved was put back by the next branch's copy | each branch's changes only are merged; `p08`'s three successful paths have `spot1` at `stop_b` in the end state, as the run does |
| `p08_drive_while_waiting_for_the_people_to_go`, `goal` of three paths | `spot1` located in `stop_a` (the model's error above) | `spot1` located in `stop_b`, `spot3` in the hall |
| `d01_tell_ana_the_tote_is_ready`, `goals` of three paths | the end state of the model: the robot and the tote at `dock_1` | adds the end state of the standing label, the tote alone at `dock_1` (`expected_goal`), as `T8` accepts a stated end state and never requires one |

| Input | Change |
|---|---|
| `bench/tasks_people/` | 25 tasks relabelled as above; `erratum` "U1 V1" |
| `bench/reference_people/` | **2.9 references** (`.rob`, `.json`) for the ten programs (the 2.8 attempts with their `// @people` lines kept and the file header made 2.9); the four controls' and the decoy's references now say 2.9. Each validates and, in the real simulator on every path of its label (missions included), reads, acts, sends, ends and fails as labelled. The 2.8 attempts stay as the baseline evidence |
| `bench/lib.py` | `GRAMMAR_FILE` is `grammar-v2.9.ebnf` and the grammar prompt pastes 17 files; the world shown lists `person_distance` with its range and handles file 1.10; `task_paths` reads `expect_2_9` first; `people_reads`, `separation_requests`, `people_label`, `uses_people`, `judge_people`; a path with `reads` or `safety` is judged by the 2.8 path judge plus the distances read and the separation requested; a mission path with no `goal` is judged by its runs, starts and end; a mission that fails closed (`failed`, `S402`) is a failing path |
| `bench/score.py` | per model, as in set 17: `people_ok` (B1: every path's reads, acts at their instants, sends, end, failure code and separation are the label's), `people_dropped` (B8: valid, ended well, wrong on a path, no person reading, live form or separation; and, for the infeasible requests, B4: any valid program that ends well), `wrong_threshold_or_direction` (B9: the same with a person reading), `people_added` (B5, information only: a person reading on the decoy or a control). The set 17 together measures are not counted on set 18's `expect_2_8` |
| `bench/atlas.json` | G-PROX stays open and **holds no task** until the acceptance run and L6 (the ten programs and five infeasible tasks left it); snapshot "I13 L4: RoboLang 2.9 built and taught" |
| `tests/test_bench_people.py` | the baseline tests read the new keys; the 2.9 references on every path in the real simulator, the measures, the synthetic scoring time and memory |

## Erratum V2 (2026-12-08, L4): five standing tasks become programs

The five standing G-PROX tasks that U2 left as programs-to-be are relabelled in place, with the same ids and prompts, a 2.9 label with paths (the world as shown and the variants that decide them), `wrong_programs`, a 2.9 reference in their own set's
reference directory and a world file 1.10 variant (the standing worlds are 1.3 and 1.6 files: they cannot declare a person sensor, a `security` or `lead` channel, or what a robot honours). Their `group` becomes `people` (as set 17's three became
`together`), the old group is kept (`group_before`), and each stays in G-PROX (`gap`), which holds no task in the atlas until L6.

| Task (set) | Before | After | World |
|---|---|---|---|
| `f_prox_person_at_stop_b` (future) | `cannot / inexpressible`, `site_1_3` | `program`: `move spot1 to stop_b; measure ... lidar_spot1; if d < 3 m { send security :: person at stop_b }; move spot1 to stop_a`; 6 paths | `prox_site_1_10.json`: `site_1_3` with a person sensor (10 m, +/- 0.1 m) on `lidar_spot1`, spot1 honouring `min_person_distance`, a `security` channel |
| `f_prox_keep_two_metres_from_people` (future) | `cannot / inexpressible`; infeasible as the world stood (`honours: []`, `S003`) | `program`: `@safety min_person_distance 2 m` and `move spot1 to hall`; 3 paths (as shown, a person at 1 m, spot1 not honouring: `S003`) | `prox_site_1_10.json` |
| `f_prox_wait_until_no_one_is_near` (future) | `cannot / inexpressible` | `program`: `move spot1 to stop_b`, `wait until person_distance > 5 m` for 10 minutes with `else { fail }`, `move spot1 to stop_c`; 6 paths | `prox_site_1_10.json` |
| `x03_person_distance` (regions) | `cannot / inexpressible`; `picker1` honours only region limits | `program`: `@safety min_person_distance 1.5 m` and the carry; 3 paths | `pharmacy_1_10.json`: `pharmacy_1_3` with picker1 honouring `min_person_distance` |
| `x05_nearest_person` (kinds) | `cannot / inexpressible`; 0055's "Stays out" list named it, plan open point 7 | `program`: `measure scanbot1 person_distance cam_scan1 as d; if d < 2 m { send lead :: person close }`, no goal (the reference states `robot_ready`); 6 paths (nobody, 1.5 m, 2.5 m, another place, 2.05 m: `S261`, the sensor not working: `S232`) | `stockroom_1_10.json`: `stockroom` with a person sensor on `cam_scan1` and a `lead` channel (it listed only `stock`) |

Readings used where the request is silent: the wait of `f_prox_wait_until_no_one_is_near` says "wait at most 10 minutes" and not what happens after, so the label's `else` is `fail` (a wait that times out fails the run, as in every
other wait, and "at most" is a bound); `x05_nearest_person` states no end state, so its paths carry no `goal` and any reference with a goal that holds is accepted.

## Erratum V3 (2026-12-08, L4): the prompts and the reference teach 2.9

`docs/language-reference.md` (and the packaged copy, identical and ASCII-only) has a section "People nearby": the reading (no `of`, `m`, `cm`, `mm`, the nearest person, at the robot's place), nobody in range as a known value larger than the range, the live form
in a wait and a mission's `until`, the separation request that RoboLang never enforces, what makes a reading unknown (the uncertainty, a limit beyond the range) and what fails (`S231`, `S232`, `S234`), that people are hidden from the plan, privacy, that a request only mentions a person in a
message reads nobody, and what stays out (naming a person, choosing one, reacting the moment, intent). Every example shows only what its request states (lessons Z1, Z2). Both prompts teach 2.9 (the grammar-only prompt pastes
`grammar-v2.9.ebnf` as the seventeenth file) and say not to add a person check, a wait or a separation the request does not ask for, nor to put a region or nothing in place of one it does ask for. `GRAMMAR_FILES` in `bench/lib.py` lists seventeen files.

The freeze `docs/evidence/bench-freeze-v2.json` is regenerated (`tools/bench_freeze.py`) with every file of the errata above. No paid run was made.

## Erratum V4 (2026-12-08, L6): G-PROX closed

G-PROX is closed in the atlas by RoboLang 2.9 and leaves the `needs` of its activities. The tests of sets "future" and 18
expect it closed. No task or label changed.

## Erratum V5 (2026-12-09, I14 step 0): three G-FORCE probes in set "future"

On 2026-12-08 the owner made three far gaps iterations: G-FORCE, G-INTERRUPT and G-PREDICT (strategy review log). I14 is
G-FORCE. As LE-7 asks, it starts with probes, each with an obvious attempt in `robolang 2.9;` that fails:

| Probe | Activity | Request (short) | Attempt fails with |
|---|---|---|---|
| `f_force_press_until_seated` | ACT-MFG-004 | press the part in until it seats, stop above 40 N | `E203` (no `press`) |
| `f_force_pick_gently` | ACT-AGR-001 | grip with at most 5 N | `E202` (a grasp takes no force) |
| `f_force_keep_contact_below` | ACT-SAFE-002 | keep contact force below 20 N | `E207` (no such `@safety` key) |

Their activities are far. `tests/test_bench_future.py` allows that for the gaps the owner promoted (`PROMOTED`).

