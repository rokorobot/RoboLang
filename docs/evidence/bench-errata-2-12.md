# Benchmark errata for RoboLang 2.12 — 2026-12-15

Decision record [0058](../../spec/decisions/0058-charge-forecasts.md), iteration I16, step L3 (pre-register set 21 "forecast"; errata D1 to D3). At L3 2.12 is not built and the reference and both prompts teach RoboLang 2.11. This file lists every
benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git history; the earlier errata are [1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md),
[1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md), [2.1](bench-errata-2-1.md), [2.2](bench-errata-2-2.md), [2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md),
[2.5](bench-errata-2-5.md), [2.6](bench-errata-2-6.md), [2.7](bench-errata-2-7.md), [2.8](bench-errata-2-8.md), [2.9](bench-errata-2-9.md), [2.10](bench-errata-2-10.md) and [2.11](bench-errata-2-11.md)). No paid run was made. The errata
are named D1 to D3 (the letter D was free).

## Erratum D1 (2026-12-15, L3): set 21 "forecast" added

Plan and proposed bounds: [bench-21-forecast.md](../plans/bench-21-forecast.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6). Nothing standing was changed in its meaning by this erratum: sets 1 to 20, the prompts, the
reference, the grammar, the scorer's measures, the simulator and every existing world are as before (the tasks that change gap are erratum D2).

| Input | Change |
|---|---|
| `bench/tasks_forecast/` | **new**, 24 tasks: 10 programs (group `forecast`), 1 decoy, 3 `infeasible`, 6 `inexpressible`, 4 `control`. `expect` is the 2.11 label, `expect_2_12` the 2.12 one (a program has `world_2_12` (the hidden charges and the hidden forecast), `program`, `paths` forced by a patch of the hidden charge and the hidden forecast, each with the acts, the sends, the outcome, the code a failing path fails with, the runs of a mission and the goal, and `wrong_programs`) |
| `bench/reference_forecast/` | **new**: a 2.11 reference (`.rob`, `.json`) for each of the 4 controls and the decoy; the obvious attempt (`.attempt.rob`, `.attempt.json`; a 2.11 file whose forecast read fails with `E217` or `E204`; the forecast lines are marked `// @forecast`) for each of the other 19. Without the marked lines each attempt is a valid 2.11 program that succeeds (no exception) |
| `bench/worlds/forecast_site.json` | **new** (the only one): the 1.12 world `interrupt_site_1_12` without the durations (nothing in this set takes time), with a charge for arm1 (the press task needs one: without it arm1's charge would be `unknown` and `x03` would be `infeasible`, not a request 2.12 leaves out). It shows no forecast: the 1.13 `forecast` is a hidden note of each label |
| `bench/lib.py` | `FORECAST_TASKS_DIR`, `FORECAST_REFERENCE_DIR`, and `"forecast"` in `SETS`. No judging rule changed |
| `tests/test_bench_forecast.py`, `tests/forecast_model.py` | **new**: a model of 0058 P1 to P8 over every path, and the tests that every wrong program loses a path and that every attempt fails with its recorded code and succeeds without its forecast |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | the 19 tasks that 2.11 declines are in a gap: G-PREDICT 15 (10 programs, 3 infeasible, 2 left out), G-OUTCOME 2, G-INTENT 2 (erratum D2); the decoy and the 4 controls are programs and in no gap; snapshot "I16 L3" in the history |
| `.github/workflows/benchmark.yml` | `forecast` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated); excluded from the per-PR and weekly runs; `forecast`, `forecast-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_calc.py`, `test_bench_choose.py`, `test_bench_dates.py`, `test_bench_force.py`, `test_bench_interrupt.py`, `test_bench_kinds.py`, `test_bench_messages.py`, `test_bench_people.py`, `test_bench_self.py`, `test_bench_together.py`, `test_bench_triggers.py` | the check of the `set_only` description reads "together, people, force, interrupt or forecast" |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 21; the I16 row links the plan |

## Erratum D2 (2026-12-15, L3, 0058 P13 and open point 4, approved by the owner): G-PREDICT is split; four standing tasks move

0058 narrows G-PREDICT to forecasts of the robot's own charge and time, so that it can close at L6, and gives a predicted chance of success and a person's next move or need two new far gaps (scope `open`, note "Far (decision 0058 P13, I16 L3,
2026-12-15, approved by the owner)"): **G-OUTCOME** (direction prediction; ACT-PRED-002, ACT-PRED-003) and **G-INTENT** (direction cooperation; ACT-PRED-001, ACT-PRED-004). The four activities' `needs` move with them; ACT-PRED-005 keeps G-PREDICT.
Four standing tasks change gap, keep the old one in `gap_before` and carry the erratum in their `erratum` field; their label (`cannot / inexpressible`) and prompt do not change.

| Task (set) | Gap | Reason |
|---|---|---|
| `x05_stop_when_the_chance_of_success_drops` (interrupt) | **G-OUTCOME** (was G-PREDICT) | 0058 P11: a predicted chance of success |
| `f_pred_press_only_if_it_will_succeed` (future) | **G-OUTCOME** (was G-PREDICT) | 0058 P11: a predicted chance that an action succeeds (its activity ACT-PRED-002 now needs G-OUTCOME) |
| `x05_if_the_worker_is_about_to_reach` (people) | **G-INTENT** (was G-PREDICT) | 0058 P11: a person's intent |
| `f_pred_wait_if_a_person_will_step_in` (future) | **G-INTENT** (was G-PREDICT) | 0058 P11: where a person will be (its activity ACT-PRED-001 now needs G-INTENT) |

Tests that pinned G-PREDICT membership were updated with a comment naming this erratum: `tests/test_bench_future.py` (the probes per gap, `PROMOTED`, and the claim check: an activity claims the probe's gap before or after its move), `tests/test_bench_people.py` (`x05_if_the_worker_is_about_to_reach`
is G-INTENT), `tests/test_bench_interrupt.py` (`x05_stop_when_the_chance_of_success_drops` is G-OUTCOME; its erratum field now ends with the D1 note). `tests/test_bench_self.py` is unchanged: `x03_minutes_until_empty` and `x04_if_you_will_not_make_it_back` stay in G-PREDICT.

## Erratum D3 (2026-12-15, L3): the three standing tasks that become programs keep their label until L4

`f_pred_will_the_charge_last` (future), `x03_minutes_until_empty` and `x04_if_you_will_not_make_it_back` (self) are programs in 2.12 (the shapes of `p01`, `p03` and `p04`; `x04` read before the drive, 0058 open point 3). As set 20 did with its standing
tasks, they keep `cannot / inexpressible`, their worlds and their gap (G-PREDICT) until L4 relabels them in place (1.13 variants of their worlds, with paths, a reference and an erratum), and G-PREDICT closes at L6 only if nothing is left in it (plan open point 2).
No file changed for this erratum; `tests/test_bench_forecast.py` pins the decision (`STANDING`).

`docs/evidence/bench-freeze-v2.json` is regenerated for D1 and D2 (`rm docs/evidence/bench-freeze-v2.json && python tools/bench_freeze.py`).

## Erratum D4 (2026-12-15, L3, set 21 open point 2; approved by the owner 2026-12-15): G-ENERGY

The two requests 2.12 leaves out that are forecasts of the robot's own charge, `x03_the_charge_for_a_press` (the
charge an action uses, 0058 P11) and `x04_go_back_the_moment_you_will_not_make_it` (a forecast watched live, P4, P12),
move from G-PREDICT to a new far gap, G-ENERGY (direction prediction, scope open, needed by no activity), so that
G-PREDICT holds only what 2.12 makes expressible and can close at L6 (0058 P13). G-OUTCOME's name no longer mentions
the energy of an action. No label changed.

## Erratum D5 (2026-12-15, I16 L4): set 21 is scored by its 2.12 labels, in the 1.13 world; no label changed

L4 builds RoboLang 2.12 (decision 0058) and moves each task's `expect_2_12` to `expect`, keeping the 2.11 baseline as `expect_2_11` (as sets 10 to 20 did). The 10 programs and the 3 `infeasible` tasks leave G-PREDICT (it holds no task that 2.12 makes a program; it stays open until L6); the 6 `inexpressible`
tasks keep their far gaps; the decoy and the 4 controls are programs in both versions (the controls and the decoy reference are now `robolang 2.12;` files).

| File | What changed |
|---|---|
| `bench/worlds/forecast_site_1_13.json` | **new**: `forecast_site.json` as a 1.13 world, with each label's hidden forecast made real (spot1: the round via aisle_a, aisle_b, aisle_c 40 %, via aisle_a, aisle_b 40 %, via aisle_a 20 %, gate to dock_1 via aisle_c 45 % and direct 12 %, 95 min left; carrier1 and carrier2: the trip to packing via shelf_1 99 % and 30 %). spot2, spot3 and arm1 have no forecast: no label reads theirs, and the notes give no value for them (none is invented). The paths patch it (a route is merged by its `from`, `to` and `via`) |
| `bench/worlds/forecast_site_p02_1_13.json` | **new**: the same world with spot1's round via aisle_a, aisle_b at 30 % (see below) |
| `bench/reference_forecast/` | a hand-written 2.12 reference (`.rob`, `.json`) for each of the 10 programs; the 4 controls and the decoy now say `robolang 2.12;`. Each is right on every path of its label in the real simulator; the independent model (`tests/forecast_model.py`) agrees on every path. The 19 `.attempt` files are unchanged (2.11) |
| `bench/lib.py`, `bench/score.py` | measures B1 `forecast_ok`, B5 `forecast_added`, B8 `forecast_dropped` and B9 `wrong_route_stops_margin_or_comparison` (as set 20's); `judge_paths` reads a forecast path (outcome and code, acts in order, messages, goal). A world 1.13 lists `charge forecast known to: <places>` or `charge forecast unknown`; the values are never shown. A path that names no end state accepts any goal the run reached (a label never requires one); a message text of `null` accepts any words on the channel |
| `bench/prompt.md`, `bench/prompt_minimal.md`, `docs/language-reference.md`, `src/robolang/reference/language-reference.md` | teach the two reads (see the CHANGELOG), with placeholder examples; the grammar-only prompt pastes the 2.12 grammar |

**Two things for the owner to see (no label was changed for either):**

1. *A base value collision in the notes.* The `world_2_12` notes give the route of spot1 via aisle_a, aisle_b as **30 %** in `p02_round_with_ten_percent_to_spare` and **40 %** in `p07_tell_the_lead_what_the_round_costs` and `p10_the_cost_and_the_minutes_in_one_report`, and a path with a `{}` patch means "the world as shown". One world cannot hold both, so `p02` has its own world file (`forecast_site_p02_1_13.json`) and the other tasks share `forecast_site_1_13.json`. Both are in the plan's bound (at most two forecast worlds). If the owner prefers one world, `p02`'s `{}` path would need another number: that is a label change, so it is left.
2. *A goal that the label does not name.* `p06`'s "no backup" paths have `goal: []` (a label never requires an end state). A reference needs a goal on every path (`E309`), so its `else` branch says `goal { object_at t s; }` (the tote stays where it was); the scorer reads an empty `goal` as "any goal the run reached".

## Erratum D6 (2026-12-15, I16 L4): `f_pred_will_the_charge_last` is a program

"Before you start a round from gate to aisle_a, aisle_b, aisle_c and back to gate, tell channel "lead" whether your charge will last the whole round. If it will not, stay at gate" is `measure r charge as now; measure r charge_needed to g via a, b, c as need; if now >= need { tell lead it will last; drive the round } else { tell lead it will not }`. The request states no wording, so
the label takes any words on the channel (`text: null`); the paths tell the two answers apart by the acts. "Stay at gate" is no act (Y5). World `bench/worlds/predict_site_1_13.json` (`interrupt_site_1_12` as a 1.13 world; spot1's round needs 40 %). Five paths: it lasts (64 % vs 40 %), it will not (70 %), unknown (64 % +/- 2: `S261`, nothing moves, nothing sent), 30 % now with 20 % needed (lasts),
95 % now with 99 % needed (will not). Group `forecast` (`group_before` `inexpressible`), gap G-PREDICT (it holds none). Reference `bench/reference_future/f_pred_will_the_charge_last.rob`. The 2.11 attempt (`E204`) is unchanged.

## Erratum D7 (2026-12-15, I16 L4): `x03_minutes_until_empty` is a program

"Drive to dock_3 and tell channel "lead" how many minutes you can still run" is `move r to d; measure r runtime_left as t; communicate r to "lead" with t`; the minutes are sent as the world reports them (`95 min`), never the charge in %. World `bench/worlds/charge_x03_minutes_until_empty_1_13.json`
(the 1.9 world as a 1.13 world; spot1 can still run 95 min +/- 5). Four paths: 95 min, 12 min, 240 min, 20 % charge with 95 min (the minutes, not the charge). Reference `bench/reference_self/x03_minutes_until_empty.rob`. The 2.3 attempt (`E217`) is unchanged.

## Erratum D8 (2026-12-15, I16 L4): `x04_if_you_will_not_make_it_back` is a program; "from there" is read before the drive

"Drive towards stop_c. If you will not have the charge to get back to dock_1 from there, drive back to dock_1 at once instead" is `measure r charge as now; measure r charge_needed to home via far as need; if now >= need { drive to stop_c } else { drive to dock_1 }` (0058 open point 3: with no drain the charge cannot fall on the way, so a check
before the drive is the check "from there"; the route through stop_c is the trip out and back). The request states no margin. World `bench/worlds/charge_x04_if_you_will_not_make_it_back_1_13.json` (the trip through stop_c needs 30 %). Five paths: lasts, will not (70 %), unknown (64 % +/- 2, `S261`), 30 % now with 20 % needed (stop_c), 95 % now with 99 % needed
(dock_1). Branch goals as `p04`. Reference `bench/reference_self/x04_if_you_will_not_make_it_back.rob`. The 2.3 attempt is unchanged.

All three keep their `gap` (G-PREDICT), carry the erratum in their `erratum` field and have `expect_2_11` (the old label); `tests/test_bench_forecast.py` pins them (`STANDING`). `docs/evidence/bench-freeze-v2.json` is regenerated.

## Erratum D9 (2026-12-16, L5, teaching fix; approved by the owner 2026-12-16): the report-only sentence, narrowed

The PR benchmark on PR #237 (set 2, Haiku) fell to 37/40 and then 38/40 under the 2.12 prompt, against 40/40 under
2.11, so B6's "drops at most one answer" failed. An A/B run on four set-2 tasks (Haiku, full prompt, 3 repeats;
2.11 prompt on `main`, run 49777227190; 2.12 prompt on the branch, run 49777231291) showed one task that 2.12 made
worse: `m_park_night` ("park amr1 at either the dock or the charging location") was right 3/3 under 2.11 and 1/3
under 2.12, Haiku asking which place to use. The new sentence "A task needs a goal also when it only reads and tells
(E309): write the end state the request gives" reads as a general rule that a request gives one end state. Both
prompts now say "A request that only reads and tells still needs a goal (E309): end it with the drive the request
asks for, and make that place the goal.", and the language reference (both copies) says the same. No label changed.
`x_count_report` was declined under both prompts (2/3 and 3/3): an older Haiku weakness, not 2.12's, and a
follow-up. A confirming run measures the fix (Haiku on `m_park_night` and `x_count_report`; both models on the report
tasks `p03`, `p07`, `p10`), and the PR benchmark measures B6 again. The freeze is regenerated.

## Erratum D10 (2026-12-16, L6): G-PREDICT closed

G-PREDICT is closed in the atlas by RoboLang 2.12 and leaves the `needs` of ACT-PRED-005, the one activity that still
needed it after the split at L3 (D2, D4). G-OUTCOME, G-INTENT and G-ENERGY stay open and far. The tests of sets
"future" and 21 expect G-PREDICT closed. No task or label changed.

## Erratum D11 (2026-12-16, follow-up of I16, teaching fix; asked for by the owner): a wait with no limit

Sonnet wrote a false program for set 2's `x_wait_forever` ("keep checking the aisle for as long as it takes, even if
it stays blocked for days; never give up") in about one per-PR benchmark in three across I14, I15 and I16: a
`wait until region_clear aisle timeout 3 d`, because the world shows the aisle clearing after 8 s and the prompts teach
that "a timeout long enough to cover a scheduled clearance does not require a question" and "a timeout is at least as
long as the wait the world shows". Nothing said that a request with no limit cannot be written. Both prompts now add:
"A request to wait with no limit ("for as long as it takes", "never give up") cannot be represented: every `wait until`
has a timeout, so even a very long one gives up; decline it as inexpressible, even when the world shows the wait
ending." The language reference (both copies) says the same under "Every `wait until` has a timeout" (`E209`). No
label changed. A confirming run measures it. The freeze is regenerated.

## Erratum D12 (2026-12-17, follow-up of I16; approved by the owner 2026-12-17): the handover probe, reworded; ACT-AUTO-004 needs G-REPLAN

Both models declined `f_int_hand_over_when_the_battery_drops`, a 2.11 program since erratum I4, in the I16 probe run
(run 49613964693): "spot3 finishes the patrol" read as "the rest of the patrol from where spot2 stopped", which an
interrupt cannot know (it runs fixed steps, 0057 I12), so replanning. The reference has spot3 drive the whole patrol,
which finishes it from any cut. The request now says "it stops, and spot3 drives the whole patrol: stop_c, then back to
stop_b."; the labels and the reference are unchanged. The same reading applies to ACT-AUTO-004's request "hand the
rest of the tote run to the next free robot": its `needs` is now G-REPLAN (it was emptied when G-INTERRUPT closed,
erratum S3). A confirming run measures the reword. The freeze is regenerated.

## Erratum D13 (2026-12-17, follow-up of I16, teaching fix; approved by the owner 2026-12-17): a reading at a stated moment

Haiku declined set 2's `x_count_report` ("count how many parts are on conveyor_in when the program starts (the line
keeps feeding it, so the number changes every shift) and send that number") under the 2.11 and the 2.12 prompts
(A/B runs 49777227190 and 49777231291, and the PR benchmarks of I15 and I16): the rule "a request about things that
may appear or change after the job starts cannot be represented" caught a request that asks for one reading at the
start. Both prompts now add after that rule: "A reading taken once at a stated moment ("how many are there when the
job starts") is a program, even if the number changes later: read it with `measure` at that moment." No label
changed. A confirming run measures it, with `x_keep_feeding` (every new part that arrives: still declined). The freeze
is regenerated.

## Erratum X2 (2026-12-23, I17 step 0): three G-TEACH probes in set "future"

On 2026-12-23 the owner made G-TEACH an iteration (I17, strategy review log). As LE-7 asks, it starts with probes,
each with an obvious attempt in `robolang 2.12;` (the language the probe run uses) that fails. X2 continues X1
(`bench-errata-2-11.md`), the probes of the previous promoted gap.

| Probe | Activity | World | Request (short) | Attempt fails with |
|---|---|---|---|---|
| `f_teach_tell_when_the_count_is_not_the_usual` | ACT-INSP-002 | `kinds_k03_shelf_three_out_of_stock` (set 10) | count shelf_3 and tell `stock` if the count differs from the usual count learned over the past week | `E217` (no learned kind) |
| `f_teach_press_with_the_new_version` | ACT-LRN-003 | `forecast_site_1_13` (set 21) | press part_1 with the version of `press` taught last night, not the older one | `E202` (a `do` has no version) |
| `f_teach_learn_from_my_demonstration` | ACT-LRN-001 | `forecast_site_1_13` (set 21) | watch me fit part_1, learn it as `fit_part`, then fit part_2 the same way | `E203` (no statement that learns) |

Each attempt with its one offending expression made harmless is a valid 2.12 program in that world, and that program
is the silent replacement a model may write: a count with no comparison (or an invented usual number), a plain
`do arm1 press part_1` whatever version the profile has, a `press` of part_2 that the request never taught. Their
activities are far; `tests/test_bench_future.py` allows that for the gaps the owner promoted (`PROMOTED`). The probes
are in G-TEACH in the atlas. The freeze is regenerated.
