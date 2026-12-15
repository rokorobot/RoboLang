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
