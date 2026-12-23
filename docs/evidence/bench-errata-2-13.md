# Benchmark errata for RoboLang 2.13 — 2026-12-23

Decision record [0059](../../spec/decisions/0059-taught-skills.md), iteration I17, step L3 (pre-register set 22 "teach"; errata O1 to O4). At L3 2.13 is not built and the reference and both prompts teach RoboLang 2.12. This file lists every
benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git history; the earlier errata are listed in [bench-errata-2-12.md](bench-errata-2-12.md) and the files before it). No paid run was made.
The errata are named O1 to O4 (the letter O was free).

## Erratum O1 (2026-12-23, L3): set 22 "teach" added

Plan and proposed bounds: [bench-22-teach.md](../plans/bench-22-teach.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6). Nothing standing was changed in its meaning by this erratum: sets 1 to 21, the prompts, the
reference, the grammar, the scorer's measures, the simulator and every existing world are as before (the tasks that change gap are erratum O2).

| Input | Change |
|---|---|
| `bench/tasks_teach/` | **new**, 24 tasks: 12 programs (group `teach`), 1 decoy, 3 `infeasible`, 4 `inexpressible`, 4 `control`. `expect` is the 2.12 label, `expect_2_13` the 2.13 one (a program has `world_2_13` (the versions and learned sensors the 1.14 list will show, the hidden labels), `program`, `paths` forced by a patch of a hidden label, a scheduled `approval` event or a sensor's `available`, each with the acts (with the version each `do` ran), the sends, the outcome, the code a failing path fails with, the runs of a mission and the goal, and `wrong_programs`) |
| `bench/reference_teach/` | **new**: a 2.12 reference (`.rob`, `.json`) for each of the 4 controls and the decoy; the obvious attempt (`.attempt.rob`, `.attempt.json`; a 2.12 file that fails with `E202` (a `do` with `version`), `E203` (an unknown statement), `E204` (the condition `approved`), `E217` or `S234` (a sensor that does not measure `label`); the taught text is marked `// @teach` (line) or `// @version` (` version N`)) for each of the other 19. Without the marked text each attempt is a valid 2.12 program that succeeds (exceptions: O4) |
| `bench/worlds/teach_site.json`, `bench/worlds/teach_site_c04_message.json` | **new**: a 1.13 world with six robots (arm1, arm2, arm3 with `press`; scanbot1, scanbot2, scanbot3), parts, shelves and a pallet, count and label sensors, three channels and a clock (2026-12-23 08:30). It shows no version and no learned sensor (the 1.14 list will: each `world_2_13` says what). The second adds the message `APPROVED` at 90 s for the control `c04` |
| `bench/lib.py` | `TEACH_TASKS_DIR`, `TEACH_REFERENCE_DIR`, and `"teach"` in `SETS`. No judging rule changed |
| `tests/test_bench_teach.py` | **new**: counts, labels, the form of every path, that every version, number and text of a label is in its request and listed, that every wrong program differs from the label, that every attempt fails with its recorded code under 2.12 and succeeds without its taught text, the controls, the atlas and the workflow |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | the 19 tasks that 2.12 declines are in a gap: G-TEACH 15 (12 programs, 3 infeasible), G-LEARN 4 (erratum O2); the decoy and the 4 controls are programs and in no gap; snapshot "I17 L3" in the history |
| `.github/workflows/benchmark.yml` | `teach` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated); excluded from the per-PR and weekly runs; `teach`, `teach-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 22; the I17 row links the plan |

## Erratum O2 (2026-12-23, L3, 0059 T13 and open point 4, approved by the owner): G-TEACH is narrowed, G-LEARN is added, two standing tasks move

0059 narrows G-TEACH to **using what a robot was taught** (taught skills by name and version, their approval, learned checks), so that it can close at L6, and gives teaching, correcting and copying a skill during operation a new far gap (scope `open`, direction `learning`, note
"Far (decision 0059 T13, I17 L3, 2026-12-23, approved by the owner)"): **G-LEARN** ("Teaching, correcting and copying a skill during operation: a demonstration, a video, the day's takeovers, a skill copied to another robot").

| Activity | Needs before | Needs after | Reason |
|---|---|---|---|
| `ACT-LRN-001` | G-TEACH | G-LEARN | learning a task from a video is teaching, not using a taught skill |
| `ACT-LRN-002` | G-TEACH | G-LEARN | copying a skill to another robot (and the question "which robots can do X" is not a task, T11) |
| `ACT-LRN-003` | G-TEACH | G-TEACH and G-LEARN | its approval request ("do not use the new version until I have approved it") is 2.13 (the current version runs, 0059 open point 3); learning from takeovers and sharing what was learned are not |
| `ACT-INSP-002` | G-TEACH | G-TEACH (unchanged) | "alert me when the count differs from normal" reads a learned check; "add this valve to your route" is an edit of a stored mission |

Each `basis` carries a short note. Two standing tasks change gap, keep the old one in `gap_before` and carry the erratum in their `erratum` field; their label (`cannot / inexpressible`) and prompt do not change.

| Task (set) | Gap | Reason |
|---|---|---|
| `f_teach_learn_from_my_demonstration` (future) | **G-LEARN** (was G-TEACH) | 0059 T7, T11: learning from a demonstration now |
| `x03_teach_restock` (actions) | **G-LEARN** (was G-TEACH) | 0059 T11: a macro, a list of steps kept under a name (0040 A10) |

Set 22's 4 inexpressible tasks are in G-LEARN too (6 in all); its 12 programs and 3 infeasible tasks are in G-TEACH, with the 2 standing probes that stay (O3).

Tests that pinned G-TEACH membership were updated with a comment naming this erratum: `tests/test_bench_actions.py` (`x03_teach_restock` is G-LEARN) and `tests/test_bench_future.py` (the probes per gap, and `PROMOTED`, which now includes the new far gap G-LEARN, whose probe moved with it). The check of the `set_only` description in `tests/test_bench_calc.py`, `test_bench_choose.py`, `test_bench_dates.py`, `test_bench_force.py`, `test_bench_forecast.py`, `test_bench_interrupt.py`, `test_bench_kinds.py`, `test_bench_messages.py`, `test_bench_people.py`, `test_bench_self.py`, `test_bench_together.py` and `test_bench_triggers.py` reads "interrupt, forecast or teach" (erratum O1).

## Erratum O3 (2026-12-23, L3): the two standing tasks that become programs keep their label until L4

`f_teach_press_with_the_new_version` and `f_teach_tell_when_the_count_is_not_the_usual` (future) are programs in 2.13 (the shapes of `p01` and `p05`). As sets 20 and 21 did with their standing tasks, they keep `cannot / inexpressible`, their worlds and their gap
(G-TEACH) until L4 relabels them in place (1.14 variants of their worlds, with paths, a reference and an erratum); the second names a count read, which the program may leave out (plan open point 10). No file changed for this erratum;
`tests/test_bench_teach.py` pins the decision (`STANDING`).

## Erratum O4 (2026-12-23, L3): judgement calls and the two exceptions to the attempt rule

The attempt rule of set 21 (2.12 rejects the attempt with a recorded first code, and without the taught text it is a valid program that succeeds) holds for 17 of the 19 declined tasks. The two exceptions, recorded here, in the plan (open points 5 and 9) and in the tests:

| Task | Exception | Why |
|---|---|---|
| `p06_three_rounds_with_the_learned_check` | the attempt **passes the validator** and fails at its first run with `S234` (the sensor does not measure `label`) | a mission's tasks are not checked against the sensors statically; the code is the same as the other learned-check attempts, only the phase differs. Without the taught lines it is a valid mission that succeeds |
| `p07_do_not_use_the_new_version_until_approved` | the stripped attempt (`do r press p;`) **is the label's own program** | 0059 open point 3 reads the request as "run the current version now": the plain `do`. What 2.12 lacks is the guarantee that the plain press is not the new version (the world lists one `press`), so the baseline declines. A program that writes the current number (`version 1`) is B8 (plan open point 5) |

Other judgement calls (each is an open point of the plan, with the alternative): the learned-check attempts bind the sensor parameter to the robot's count sensor because the shown world has no label sensor on it (open point 9); `x03_alert_when_the_count_is_not_the_usual_with_no_learned_check` is
`inexpressible` in G-LEARN, not `infeasible` (open point 4); a learned check is named by description in every prompt (open point 2); approval is withdrawn by a scheduled event in five failing paths and its code is written `T4_UNAPPROVED` until L4 numbers it (open point 3).
Shown worlds are valid 1.13 files; the clock in `teach_site` makes "last night" and a date readable (open point 7).

`docs/evidence/bench-freeze-v2.json` is regenerated for O1 and O2 (`rm docs/evidence/bench-freeze-v2.json && python tools/bench_freeze.py`).

## Erratum O5 (2026-12-23, L3, plan open point 5; decided by the owner 2026-12-23): `p07` also accepts the current version's number

`p07_do_not_use_the_new_version_until_approved` drafted `do arm2 press part_1 version 1` as a wrong program (B8). The
owner decided that it is also right: the request describes the old version ("not the new one"), and the same press
runs. It moves from `wrong_programs` to `also_right`. At L4 the scorer compares a `do` by robot, action, target and the
version that ran, never by the text of the step, so this program passes every path. The decoy `d01` stays strict. The
freeze is regenerated.

## Erratum O6 (2026-12-23, L3, after the baseline; approved by the owner 2026-12-23): `x03` accepts a question

In the baseline (run 51414975195) both models asked for the usual count on
`x03_alert_when_the_count_is_not_the_usual_with_no_learned_check`, 3 of 3 in each prompt. The request states no number
and the robot has no learned check, so a person can give the number: asking is right, and the model invents none.
`expect` and `expect_2_13` get `clarify_ok` (as set 2's ambiguous tasks); a program is still wrong (B3). The freeze is
regenerated.

