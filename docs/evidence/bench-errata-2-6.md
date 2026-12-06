# Benchmark errata for RoboLang 2.6 — 2026-12-06

Decision record [0051](../../spec/decisions/0051-calculation-and-text.md), iteration I10, step L3 (pre-register set 15 "calc"; errata W1 and W2). At L3, 2.6 was **not built**
and the reference and both prompts still teach RoboLang 2.5. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be
regenerated with a recorded reason (the previous manifest is in git history; the earlier errata are [1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md),
[1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md), [2.1](bench-errata-2-1.md), [2.2](bench-errata-2-2.md),
[2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md) and [2.5](bench-errata-2-5.md)). No paid run was made.

## Erratum W1 (2026-12-06, L3): set 15 "calc" added

Plan and proposed bounds: [bench-15-calc.md](../plans/bench-15-calc.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6; 13 open points where 0051
does not decide what a label needs, among them that a template is already valid 2.5 text, that three standing tasks cannot be programs in the world they use, and that C5 renders a value
with its unit). Nothing standing was changed in its meaning by this erratum: sets 1 to 14, the prompts, the reference, the grammar, the scorer's measures, the simulator and every existing
world are as before (the task that changes gap is erratum W2).

| Input | Change |
|---|---|
| `bench/tasks_calc/` | **new**, 24 tasks: 10 calculation programs, 5 `infeasible`, 5 `inexpressible`, 4 `control`. `expect` is the 2.5 label, `expect_2_6` the 2.6 one (a program has `calc`, `world_2_6`, `send_rule` and `paths` forced by the readings, the clock, the lane, the charge or the messages, each with what is sent or the code it fails closed with) |
| `bench/reference_calc/` | **new**: a reference (`.rob`, `.json`) for each of the 4 controls; the obvious attempt (`.attempt.rob`, `.attempt.json`; fails with `E101` at a `let` or `E209` at `as`; the lines that carry the computation are marked `// @calc`, a replaced line `// @calc => TEXT`, an impossible step `// @impossible => TEXT`) for each of the other 20; `p04`'s attempt is valid in 2.5 and sends the braces text |
| `bench/worlds/calc_site.json` | **new** world file (1.5: `site_1_5_1540` with `region_clear` of `wet_floor` after 90 s). The plan allows at most 3 |
| `bench/lib.py` | `CALC_TASKS_DIR`, `CALC_REFERENCE_DIR`, and `"calc"` in `SETS`. No judging rule changed |
| `tests/test_bench_calc.py` | **new**: a model of 0051 C2 to C6 over every path |
| `bench/atlas.json` | the 20 tasks that 2.5 declines are in a gap: G-CALC 16 (the 10 programs, the 5 infeasible and the quotient `x03`), G-PATTERN 1, G-EACH 2, G-DATE 1; the new far gap **G-PATTERN** (approved with 0051 C7); snapshot "I10 L3" in the history |
| `docs/plans/humanoid-activities.md` | regenerated from the atlas |
| `.github/workflows/benchmark.yml` | `calc` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 3` each, not gated); excluded from the per-PR and weekly runs; `calc`, `calc-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_choose.py`, `tests/test_bench_kinds.py`, `tests/test_bench_messages.py`, `tests/test_bench_self.py`, `tests/test_bench_triggers.py` | the check of the `set_only` description reads "triggers or calc"; `test_bench_choose.py` also counts 7 tasks in G-EACH (5 + 2 of set 15) and `test_bench_messages.py` reads the new gap of `x04_any_message_containing_ready` |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 15; the I10 row links the plan |

Not copied, as in sets 6 to 14: the probes `f_calc_total_weight`, `f_calc_over_limit` and `f_calc_text_line` and the standing tasks `x01_average`, `x02_formatted`, `x05_cooling_time`,
`x03_time_between_scans`, `x04_pickup_two_hours_later`, `x03_forward_the_order_number` and `x04_average_fill`. They stay in sets "future", "values", "clock", "messages" and "kinds"
and in G-CALC, unchanged, until L4 relabels them (plan, "What this means for the standing tasks").

## Erratum W2 (2026-12-06, L3): one standing task leaves G-CALC

0051 C7 keeps "any message that **contains** READY" out of 2.6: a match is exact (0043 S3), and `with containing "READY"` was rejected for the accidental matches S3 avoids. The owner
approved the new far gap **G-PATTERN** (communication, open, far: no sub-activity claims it yet), so that G-CALC can close at L6. The task gets `gap`, `gap_before` G-CALC and `erratum` W2,
and its label, id and prompt are unchanged (`cannot / inexpressible`).

| Task (set) | Before | After |
|---|---|---|
| `x04_any_message_containing_ready` (messages) | G-CALC | **G-PATTERN**: a pattern in message text |

Set 15 adds `x01_any_message_containing_ready` to G-PATTERN, and sends `x02_the_heaviest_tote_on_the_conveyor` and `x05_a_running_total_over_the_runs` to G-EACH (0051 C12: a sum or a
maximum over a run-time set) and `x04_the_date_in_three_days` to G-DATE. Ten standing tasks stay in G-CALC: nine are programs at L4 (two after their world is repointed, plan open
point 12) and `x02_formatted` stays out for a reason the plan records (open points 3 and 13). `tests/test_bench_messages.py` now reads the new gap of
`x04_any_message_containing_ready`.

## Erratum W3 (2026-12-06, L3, approved by the owner): a new far gap, G-RATE

`x03_the_speed_in_millimetres_per_second` moves from G-CALC to **G-RATE**, which covers rates and other products or
quotients of two readings (0051 C12, open point 11). Its old gap is kept as `gap_before`. With this move, G-CALC holds
only what 2.6 makes a program, plus the standing tasks that L4 relabels.

## Erratum W4 (2026-12-06, L3, approved by the owner): `x02` lists no tote at the conveyor

In the baseline ([bench-set15-baseline.md](bench-set15-baseline.md)), Haiku answered `x02_the_heaviest_tote_on_the_conveyor`
with a ladder over the three totes the world listed at the conveyor, 5 times out of 6. In that closed world the ladder is
right, the same case as set 12's `x02` (errata Q4 and Q11 of 2.3).

The task now uses `bench/worlds/calc_x02_no_tote_listed.json`: `fulfilment` with the three totes at `staging`, so no tote
is listed at the conveyor when the job starts. The old world is kept as `world_before`. The set is truly unknown, and no
2.5 or 2.6 program can name it. The label stays `cannot / inexpressible` (G-EACH); a decline as `infeasible` is also a
right decision. The obvious attempt with its computation removed now fails with `S235`, and the probe test records this
exception.

