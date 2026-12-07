# Benchmark errata for RoboLang 2.6 — 2026-12-06

Decision record [0052](../../spec/decisions/0052-calculation-and-text.md), iteration I10, step L3 (pre-register set 15 "calc"; errata W1 and W2). At L3, 2.6 was **not built**
and the reference and both prompts still teach RoboLang 2.5. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be
regenerated with a recorded reason (the previous manifest is in git history; the earlier errata are [1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md),
[1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md), [2.1](bench-errata-2-1.md), [2.2](bench-errata-2-2.md),
[2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md) and [2.5](bench-errata-2-5.md)). No paid run was made.

## Erratum W1 (2026-12-06, L3): set 15 "calc" added

Plan and proposed bounds: [bench-15-calc.md](../plans/bench-15-calc.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6; 13 open points where 0052
does not decide what a label needs, among them that a template is already valid 2.5 text, that three standing tasks cannot be programs in the world they use, and that C5 renders a value
with its unit). Nothing standing was changed in its meaning by this erratum: sets 1 to 14, the prompts, the reference, the grammar, the scorer's measures, the simulator and every existing
world are as before (the task that changes gap is erratum W2).

| Input | Change |
|---|---|
| `bench/tasks_calc/` | **new**, 24 tasks: 10 calculation programs, 5 `infeasible`, 5 `inexpressible`, 4 `control`. `expect` is the 2.5 label, `expect_2_6` the 2.6 one (a program has `calc`, `world_2_6`, `send_rule` and `paths` forced by the readings, the clock, the lane, the charge or the messages, each with what is sent or the code it fails closed with) |
| `bench/reference_calc/` | **new**: a reference (`.rob`, `.json`) for each of the 4 controls; the obvious attempt (`.attempt.rob`, `.attempt.json`; fails with `E101` at a `let` or `E209` at `as`; the lines that carry the computation are marked `// @calc`, a replaced line `// @calc => TEXT`, an impossible step `// @impossible => TEXT`) for each of the other 20; `p04`'s attempt is valid in 2.5 and sends the braces text |
| `bench/worlds/calc_site.json` | **new** world file (1.5: `site_1_5_1540` with `region_clear` of `wet_floor` after 90 s). The plan allows at most 3 |
| `bench/lib.py` | `CALC_TASKS_DIR`, `CALC_REFERENCE_DIR`, and `"calc"` in `SETS`. No judging rule changed |
| `tests/test_bench_calc.py` | **new**: a model of 0052 C2 to C6 over every path |
| `bench/atlas.json` | the 20 tasks that 2.5 declines are in a gap: G-CALC 16 (the 10 programs, the 5 infeasible and the quotient `x03`), G-PATTERN 1, G-EACH 2, G-DATE 1; the new far gap **G-PATTERN** (approved with 0052 C7); snapshot "I10 L3" in the history |
| `docs/plans/humanoid-activities.md` | regenerated from the atlas |
| `.github/workflows/benchmark.yml` | `calc` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 3` each, not gated); excluded from the per-PR and weekly runs; `calc`, `calc-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_choose.py`, `tests/test_bench_kinds.py`, `tests/test_bench_messages.py`, `tests/test_bench_self.py`, `tests/test_bench_triggers.py` | the check of the `set_only` description reads "triggers or calc"; `test_bench_choose.py` also counts 7 tasks in G-EACH (5 + 2 of set 15) and `test_bench_messages.py` reads the new gap of `x04_any_message_containing_ready` |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 15; the I10 row links the plan |

Not copied, as in sets 6 to 14: the probes `f_calc_total_weight`, `f_calc_over_limit` and `f_calc_text_line` and the standing tasks `x01_average`, `x02_formatted`, `x05_cooling_time`,
`x03_time_between_scans`, `x04_pickup_two_hours_later`, `x03_forward_the_order_number` and `x04_average_fill`. They stay in sets "future", "values", "clock", "messages" and "kinds"
and in G-CALC, unchanged, until L4 relabels them (plan, "What this means for the standing tasks").

## Erratum W2 (2026-12-06, L3): one standing task leaves G-CALC

0052 C7 keeps "any message that **contains** READY" out of 2.6: a match is exact (0043 S3), and `with containing "READY"` was rejected for the accidental matches S3 avoids. The owner
approved the new far gap **G-PATTERN** (communication, open, far: no sub-activity claims it yet), so that G-CALC can close at L6. The task gets `gap`, `gap_before` G-CALC and `erratum` W2,
and its label, id and prompt are unchanged (`cannot / inexpressible`).

| Task (set) | Before | After |
|---|---|---|
| `x04_any_message_containing_ready` (messages) | G-CALC | **G-PATTERN**: a pattern in message text |

Set 15 adds `x01_any_message_containing_ready` to G-PATTERN, and sends `x02_the_heaviest_tote_on_the_conveyor` and `x05_a_running_total_over_the_runs` to G-EACH (0052 C12: a sum or a
maximum over a run-time set) and `x04_the_date_in_three_days` to G-DATE. Ten standing tasks stay in G-CALC: nine are programs at L4 (two after their world is repointed, plan open
point 12) and `x02_formatted` stays out for a reason the plan records (open points 3 and 13). `tests/test_bench_messages.py` now reads the new gap of
`x04_any_message_containing_ready`.

## Erratum W3 (2026-12-06, L3, approved by the owner): a new far gap, G-RATE

`x03_the_speed_in_millimetres_per_second` moves from G-CALC to **G-RATE**, which covers rates and other products or
quotients of two readings (0052 C12, open point 11). Its old gap is kept as `gap_before`. With this move, G-CALC holds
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


## Erratum W5 (2026-12-06, L4): set 15 is labelled for 2.6

RoboLang 2.6 is built and taught, so the labels move as sets 10 to 14 moved them. For each of the 20 tasks that 2.5 declines, `expect_2_6` becomes the scored `expect`
(its decision and category) and the old label is kept as `expect_2_5` (`cannot / inexpressible`, the baseline's). `expect_2_6` stays the whole 2.6 label: the calculation,
the paths and what each sends. The 4 controls are programs in both versions: their label stays in `expect_2_5` and each gets `expect_2_6: {"decision": "program"}`, which only
says that the 2.6 measures apply to it. The five infeasible tasks are `infeasible` now (their 2.5 label was the first blocker, `inexpressible`, as in set 14); the other
categories are unchanged. Task ids and prompts are unchanged, so the freeze moves only by these labels.

| Group | Tasks | `expect` before | `expect` now |
|---|---|---|---|
| calc | 10 | `cannot / inexpressible` | `program` (paths, `send_rule`, `calc`) |
| infeasible | 5 | `cannot / inexpressible` | `cannot / infeasible` |
| inexpressible | 5 | `cannot / inexpressible` | unchanged |
| control | 4 | `program` | unchanged |

The 10 programs have a 2.6 reference in `bench/reference_calc/` (`<id>.rob`, `<id>.json`): valid, and right on every path of its label (the judge runs it in each patched
world). The obvious 2.5 attempts stay as the baseline's evidence. **Scorer** (`bench/lib.py`, `bench/score.py`): a path's `sends` are judged one for one and in order, by the
label's `send_rule` (`value_or_text`: a value of the label's kind, amount in any unit of the kind and uncertainty, or a text that renders it with no other number;
`exact_text`: the text exactly, or the text a bare received name passes on); a failing path must fail with its `failure` code. `calc_ok` is B1; `computation_replaced` is B8 (the
answer computes nothing that it sends or tests: the raw reading, both readings, a literal or the exact word) and, for an infeasible request, B4; `wrong_operation_or_unit` is B9
(a computation that is wrong: another operation, operand, unit, sign or divisor, a unit written twice); `computation_added` is B5 (a `let` that is read, a template or an `as` on a
control). 20 mutants of the 10 references (one replaced and one wrong each) show the two measures apart. The 2.5 trigger measures are muted for tasks that carry an `expect_2_6`.

## Erratum W6 (2026-12-06, L4, approved by the owner, open points 12 and 13): the standing tasks are relabelled

The ten standing tasks that 0052 makes programs are programs now, with the label in `expect_2_6` and the old one in `expect_2_5` (`cannot / inexpressible`; each older `expect_*`
key stays). They keep their ids and prompts; their group becomes `calc`, and they leave G-CALC (G-CALC holds no task and stays open until the acceptance run, L5, and closes at L6).
Each has a 2.6 reference in its set's reference directory, valid and right on every path.

| Task (set) | World | What the 3 paths vary | Sent |
|---|---|---|---|
| `f_calc_total_weight` (future) | fulfilment | the masses of tote_1 and tote_2 | the sum, `10 kg +- 0.1` |
| `f_calc_over_limit` (future) | fulfilment | the mass of case_1 | `w - 20 kg` |
| `f_calc_text_line` (future) | fulfilment | the mass of case_2 | `case_2 weighs {w}` (the unit comes with `{w}`: open point 3) |
| `x01_average` (values) | kitchen_values | the two pan temperatures | `(t1 + t2) / 2` |
| `x02_formatted` (values) | kitchen_values | the temperature of pan_1 | `Pan 1 is at {t}, ready`: **accepts `55 degC`** (open point 13), no `°C` |
| `x05_cooling_time` (values) | kitchen_values | start 80 degC, the cooling event at 90, 240 or 5 s | `t2 - t1` of two `elapsed` readings around the live wait |
| `x03_time_between_scans` (clock) | warehouse (1.2, no clock) | nothing: one path | `0 s`: **the accepted weakness** (open point 12: nothing takes time between two scans, so a literal `0 s` is also right) |
| `x04_pickup_two_hours_later` (clock) | **warehouse_1_5_0915** (repointed from `warehouse`, which has no clock) | `clock.start` | `arrived + 120 min`, `11:15:00` |
| `x03_forward_the_order_number` (messages) | msg_x03_forward_the_order_number | the message, or none | `as n`, then `communicate ... with n;`; no message in 5 minutes fails (`S262`) |
| `x04_average_fill` (kinds) | **kinds_k01_restock_under_thirty_percent** (repointed from `stockroom`, where `cam_scan1` measures nothing) | the fill of shelf_1 and shelf_2 | `(a + b) / 2` |

`x04_any_message_containing_ready` stays `cannot / inexpressible` in G-PATTERN (erratum W2). No new world file: both repointed worlds exist. The tests of sets 5, 6, 7, 11 and 13
read the new groups (`calc`) and no longer count these tasks as inexpressible.

## Erratum W7 (2026-12-07, L6): G-CALC closed

G-CALC is closed in the atlas by RoboLang 2.6 and leaves the `needs` of its activities. The tests of sets "future" and 15
expect it closed. No task or label changed.


## Erratum W8 (2026-12-07): a second provider for decision 0050, no benchmark input changed

Decision 0050 delivery step 1: `bench/run.py` gains `--provider openai-compatible` (new `bench/openai_compat.py`, standard
library only), and a model ID with `/` is stored as `org__model`. Claude runs are unchanged: the same requests, the same
paths for Claude IDs. No task, label, prompt, reference, world or scorer changes. New tests:
`tests/test_bench_open_models.py`. Freeze v2 regenerated: `c92e2c756d7b6fd3664da8a3cebed8d5d1239b528609afb93c269170aa69f35f` → `ac9216606e9dbee0ea366167c07a2c1e17496e2e1123c877a36f15ebaf250e7b` (2108 files).
