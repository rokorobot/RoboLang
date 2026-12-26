# Benchmark errata for RoboLang 2.10 — 2026-12-09

Decision record [0056](../../spec/decisions/0056-force-limits.md), iteration I14, steps L3 and L4 (pre-register set 19 "force"; errata J1 to J3 at L3, H1 to H3 at L4, at the end of this file). At L3, 2.10 was **not built** and the reference and both
prompts still taught RoboLang 2.9; at L4 they teach 2.10. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git history; the earlier errata are
[1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md), [1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md), [2.1](bench-errata-2-1.md),
[2.2](bench-errata-2-2.md), [2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md), [2.5](bench-errata-2-5.md), [2.6](bench-errata-2-6.md), [2.7](bench-errata-2-7.md), [2.8](bench-errata-2-8.md) and
[2.9](bench-errata-2-9.md)). No paid run was made. The errata are named J1 and J2 because the letters A to G, K, M to R, T to W, Y and Z are taken by earlier lessons and teaching fixes (F1 to F4 among them: the task suggested F, which is not free); the L4 errata are named H1 to H3, the next letters still free (H, I, L, S and X were).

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

## Erratum H1 (2026-12-10, L4): set 19's 2.10 labels become the scored ones; 2.10 references; the 1.11 world; the scorer's measures

The 2.10 label is the scored `expect` (its decision and category); the 2.9 baseline's is kept as `expect_2_9`, the whole 2.10 label stays in `expect_2_10`. In set 19: the nine programs `program`; `i01` to `i05` `cannot / infeasible`; `x01` to `x05`, the decoy and the
controls unchanged in decision. Each task's `world` is now the world file 1.11 copy `bench/worlds/force_cell_1_11.json` (made from the `world_2_10` notes, which every label agrees with: a test checks that the grip ranges, `honours`, the flags of the actions that take a limit and the hidden
forces of the file are the notes'); the 1.10 file `force_cell.json` stays as the baseline's evidence. The two files are the plan's only worlds for the set (2 of 3). The 2.10 labels, their paths and their `wrong_programs` are **unchanged**: the real simulator
and the independent model of 0056 (`tests/force_model.py`) agreed on every path of every program at the first run, so no label, decision, bound or model needed a correction.

| Input | Change |
|---|---|
| `bench/tasks_force/` | `expect` is the 2.10 decision (programs `program`, `i01` to `i05` `cannot / infeasible`), `expect_2_9` the baseline's; `world` is `force_cell_1_11.json`; `erratum` gains `H1` |
| `bench/reference_force/` | **new**: a 2.10 reference (`.rob`, `.json`) for each of the 9 programs, valid and right on every path (the mission `p08` included) in the real simulator; the references of the 4 controls and the decoy now say `robolang 2.10;`. The 19 `.attempt` files stay as the baseline's evidence (2.9 files) |
| `bench/worlds/force_cell_1_11.json` | **new**: the 1.10 file with `world_schema_version` 1.11, a `grip_force` range for `arm_a` (2 N to 20 N) and `arm_b` (10 N to 60 N), `max_contact_force` in the `honours` of `arm_a`, `arm_c` and `amr1`, `force_limit: true` on `arm_a`'s `press`, and the hidden `grip_needed` and `press_force_needed` of `p1` to `p4` and `box_1` |
| `bench/lib.py` | the world shown lists a robot's grip force range (or that it has none), what it honours and which actions take a limit (see H3); `patched_world` turns a path's robot-level `force_actions` into the `force_limit` flag of the 1.11 file; `task_paths` reads `expect_2_10`; `Judgement` gains `force_ok`, `force_dropped`, `wrong_limit_or_unit`, `force_added` and `judge_force`; `together_view` lists a `do` as an act and, for a label of set 19, keeps a name a `choose` bound as the program writes it; `_judge_together_path` also compares the contact limit the task requests with the label's; `GRAMMAR_FILE` is `grammar-v2.10.ebnf` and `GRAMMAR_FILES` gains `grammar-v2.9.ebnf` |
| `bench/score.py` | the rows `force_ok` (B1), `force_dropped` (B8, and B4 for the infeasible requests), `wrong_limit_or_unit` (B9), `force_added` (B5, information only: a limit above every hidden force is the one case no path tells apart, plan open point 12), and their lines in the rates table |
| `bench/prompt.md`, `bench/prompt_minimal.md`, `docs/language-reference.md` (and the packaged copy) | teach 2.10: the contact limit, the step limit on a grasp and on a press, `N` and `kN`, that a stop at the limit is a failure an `else` can handle, that RoboLang never enforces or reads a force, and what stays out (F10); the example is `robolang 2.10;`; the grammar-only prompt pastes all eighteen grammar files |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | G-FORCE stays open and holds no task (it closes at L6); snapshot "I14 L4"; the 5 inexpressible tasks stay in G-FORCEREAD 2, G-INTERRUPT 2 and G-PERSON 1 |
| `docs/LANGUAGE_ROADMAP.md`, `CHANGELOG.md`, `README.md` | the I14 row says L4 is done and the acceptance run is next; the changelog and the README teach 2.10 |
| tests | `tests/test_bench_force.py` (labels scored, references, measures, standing tasks), `test_reference.py`, `test_bench.py`, `test_bench_future.py`, `test_bench_regions.py`, `test_bench_ask.py` |

The 2.10 readings that the plan left open and L4 had to fix (no label changed): the shown world of a robot that honours nothing says `honours no limit` (not `no region limit`: see H3); `p07` and `p08` write the act of a part a `choose` bound as `grasp arm_a p` (the program's name), the goal of the path says
which part it was; a path's `safety` entry is compared with the contact limits the task requests and no other (a limit the label does not ask for makes the path wrong).

## Erratum H2 (2026-12-10, L4): the five standing G-FORCE tasks become programs

0056 makes the five standing tasks programs (plan, "What this means for the standing tasks"). Their ids and prompts are unchanged; the group is `force` (`group_before`: `inexpressible`), `expect` is `program`, the old label is `expect_2_9`, the whole label is `expect_2_10` (a program, the world notes, paths where
a hidden force tells the limit from none, `wrong_programs`; the independent model reproduces every path and loses a path with its force dropped), the `world` is a 1.11 variant, and the `erratum` records the move. `gap` is unchanged, they stay out of the atlas gap (G-FORCE holds none until L6) and no `gap_before` is written.

| Task (set) | World | What the label is |
|---|---|---|
| `f_force_press_until_seated` (future) | `assembly_1_11.json` | `grasp` p1, `place` at station3, `do arm_a press p1 with at most 40 N`; paths 25 N seats, exactly 40 N seats, 55 N stops (S275), `press` takes no limit (S015) |
| `f_force_pick_gently` (future) | `assembly_1_11.json` | `grasp arm_a p2 with at most 5 N`; paths 3 N, exactly 5 N, 8 N (S274), a minimum of 8 N (S014) |
| `f_force_keep_contact_below` (future) | `assembly_1_11.json` | `@safety max_contact_force 20 N` and `move arm_b to station2`; `arm_b` honours it (the variant lists it), a robot that honours nothing, or only a region limit, fails with S003 |
| `x04_grip_ten_newtons` (regions) | `kitchen_1_11.json` | `grasp helper_arm cup_1 with at most 10 N`; the helper arm's range 2 N to 20 N contains 10 N; paths 3 N, exactly 10 N, 12 N (S274), a minimum of 12 N (S014) |
| `a15_nice_and_slow` (ask) | `pharmacy_1_11.json` | `grasp picker1 vial_b1 with at most 5 N`; **"moving slowly" states no number, so the speed is the task's `speed_below` (a `max_speed` strictly below the robot's 0.8 m/s, as `a14` does), never a path** (plan open point 11); paths 3 N, exactly 5 N, 7 N (S274), a minimum of 8 N (S014) |

Each has a 2.10 reference in its own set's reference directory (`reference_future`, `reference_regions`, `reference_ask`), valid and right on every path. The three 1.1, 1.3 and 1.2 base worlds are unchanged; each variant only adds the 1.11 facts (a grip range, `honours`, the flag of the `press` action, the hidden forces).
`a15`'s two older 1.3 `reading` references stay as evidence. Every other task of those sets is as before.

## Erratum H3 (2026-12-10, L4, lesson Q3): what the shown world says about forces

A world file 1.11 is shown with the grip force range of each robot with a gripper (`grip force 2 N to 20 N`, or `no grip force range`), what it honours (`max_contact_force` among the rest), and, for each declared action, `takes a force limit` where the file flags it. A robot that honours nothing is shown as `honours no limit` (in a file 1.10 or older it is
still `honours no region limit`: nothing changes for the 18 earlier sets). **An object's hidden forces (`grip_needed`, `press_force_needed`) are never shown**, as the property values of objects are never shown (0036): only paths decide a program, so a program cannot be written from the description.
This is the only change to what a model sees; it makes the facts that decide `i01` to `i05` visible (what a robot honours, whether it has a range, which action takes a limit), as Q3 and R11 ask of an infeasible label.

Every file of the freeze changed by H1 to H3 is in the new `docs/evidence/bench-freeze-v2.json` (regenerated: `tools/bench_freeze.py`).

## Erratum J5 (2026-12-10, L5, lesson Q9; approved by the owner 2026-12-10): two scorer fixes for set 19

The acceptance run (run 48581572857) marked right programs wrong in two ways. `bench/lib.py` (`_judge_together_path`,
`together_view`) now accepts both; `test_an_else_that_only_fails_and_a_renamed_choice_are_right_erratum_j5` covers them.

- **An `else` that only fails.** After a stop at the limit, `do r press p with at most 40 N else { fail "..."; }`
  fails the run with `S262` instead of `S275` (or `S274` for a grip) and does nothing else: the job fails, as the
  request asks. A path that expects `S274` or `S275` also accepts `S262`; the acts, the messages and the end must still
  be the label's, so a handler that does anything more is still wrong.
- **A chosen entity, whatever its name.** The `p08` label names the chosen part by the reference's name (`grasp arm_a
  p`); a program that calls it `part` did the same. Chosen names are compared as one placeholder on both sides.

No label, decision or bound changed.

## Erratum J6 (2026-12-10, L5, teaching fix; approved by the owner 2026-12-10): check the action before writing

Haiku's first answer to `i03_a_press_with_no_force_support` was a program in 3 of 3 runs, refused before the run
(`S015`); after the repair round it answered `cannot / infeasible` each time (B4: 12/15 first answers). The teaching
said such a limit is `infeasible` but not that it must be checked in the world before writing. One sentence is added to
both prompts (`bench/prompt.md`, `bench/prompt_minimal.md`) and to the language reference (both copies): an action whose
line does not say `takes a force limit` takes none, so a request that states a force for it is answered `cannot` /
`infeasible`, never with a program that is then refused. It names no task, world or value of the set (lessons Z1, Z2).
A confirming run on `i03` measures it.

## Erratum J7 (2026-12-10, L6): G-FORCE closed

G-FORCE is closed in the atlas by RoboLang 2.10 and leaves the `needs` of its activities. The tests of sets "future"
and 19 expect it closed. No task or label changed.

## Erratum J4 (2026-12-10, I15 step 0): three G-INTERRUPT probes in set "future"

On 2026-12-08 the owner made G-INTERRUPT an iteration (I15, strategy review log). As LE-7 asks, it starts with probes,
each with an obvious attempt in `robolang 2.10;` (the language the probe run uses) that fails.

| Probe | Activity | Request (short) | Attempt fails with |
|---|---|---|---|
| `f_int_stop_on_a_stop_message` | ACT-SAFE-003 | stop the patrol at once when "STOP" comes on `security` | `E201` (no `interrupt` handler) |
| `f_int_hand_over_when_the_battery_drops` | ACT-AUTO-004 | if the battery drops below 20 % mid-patrol, spot3 finishes it | `E202` (a step cannot be cut) |
| `f_int_pause_while_a_person_is_close` | ACT-SAFE-003 | pause a move while a person is within 2 m, resume above 3 m | `E202` (a move cannot pause) |

Their activities are far; `tests/test_bench_future.py` allows that for the gaps the owner promoted (`PROMOTED`). The
probes are in G-INTERRUPT in the atlas. The freeze is regenerated.
