# Benchmark errata for RoboLang 2.7 — 2026-12-07

Decision record [0053](../../spec/decisions/0053-dates-and-days.md), iteration I11, step L3 (pre-register set 16 "dates"; errata Y1 and Y2). At L3, 2.7 was **not built**
and the reference and both prompts still teach RoboLang 2.6. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be
regenerated with a recorded reason (the previous manifest is in git history; the earlier errata are [1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md),
[1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md), [2.1](bench-errata-2-1.md), [2.2](bench-errata-2-2.md),
[2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md), [2.5](bench-errata-2-5.md) and [2.6](bench-errata-2-6.md)). No paid run was made.

## Erratum Y1 (2026-12-07, L3): set 16 "dates" added

Plan and proposed bounds: [bench-16-dates.md](../plans/bench-16-dates.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6; open points where
0053 does not decide what a label needs, among them that the world list shows the date but not the weekday or a daylight-saving change, that a daily trigger in minutes is already
a 2.6 program, and that five standing tasks run in worlds with no clock). Nothing standing was changed in its meaning by this erratum: sets 1 to 15, the prompts, the reference, the
grammar, the scorer's measures, the simulator and every existing world are as before (the three tasks that change gap are erratum Y2).

| Input | Change |
|---|---|
| `bench/tasks_dates/` | **new**, 25 tasks: 10 programs, 5 `infeasible`, 1 `clarify`, 5 `inexpressible`, 4 `control`. `expect` is the 2.6 label, `expect_2_7` the 2.7 one (a program has `program`, `world_2_7` and `paths` forced by the clock start or the charge, each with the local time and UTC instant of every act, the run starts of a mission, what it sends, or the code it fails closed with) |
| `bench/reference_dates/` | **new**: a reference (`.rob`, `.json`) for each of the 4 controls; the obvious attempt (`.attempt.rob`, `.attempt.json`; fails with `E201`, `E206`, `E209` or `E217` at the day, `S238` at run for `p04`; the lines that carry the day are marked `// @date`, a replaced line `// @date => TEXT`) for each of the other 21 |
| `bench/worlds/dates_hall_0327.json`, `bench/worlds/dates_hall_0308.json` | **new** world files (`trigger_hall` with the clock at Saturday 2027-03-27 21:45 and Monday 2027-03-08 09:50, Europe/Prague). The plan allows at most 3 |
| `bench/lib.py` | `DATES_TASKS_DIR`, `DATES_REFERENCE_DIR`, and `"dates"` in `SETS`. No judging rule changed |
| `tests/test_bench_dates.py` | **new**: a model of 0053 D1 to D7 over every path |
| `bench/atlas.json` | the 20 tasks that 2.6 declines as `inexpressible` are in a gap: G-DATE 15 (9 programs, 5 infeasible, 1 `clarify`), G-CALENDAR 4, G-UNBOUNDED 1; `p04_three_hours_after_arrival` is `infeasible` in 2.6 and in no gap; the new far gap **G-CALENDAR** (approved with 0053 D11); snapshot "I11 L3" in the history |
| `docs/plans/humanoid-activities.md` | regenerated from the atlas |
| `.github/workflows/benchmark.yml` | `dates` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 3` each, not gated); excluded from the per-PR and weekly runs; `dates`, `dates-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_calc.py`, `test_bench_choose.py`, `test_bench_kinds.py`, `test_bench_messages.py`, `test_bench_self.py`, `test_bench_triggers.py` | the check of the `set_only` description reads "calc or dates" |
| `tests/test_bench_clock.py`, `tests/test_bench_triggers.py` | read the new gap of the three moved tasks (erratum Y2): G-UNBOUNDED, and a `V3 \| Y2` erratum text for `x01_every_morning_at_six` |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 16; the I11 row links the plan |

Not copied, as in sets 6 to 15: the probes `f_date_corridor_after_midnight` and `f_date_scan_tomorrow_at_0600` and the standing tasks `x02_tomorrow_at_0100`, `x05_on_monday`
and `x04_the_date_in_three_days`. They stay in sets "future", "clock" and "calc" and in G-DATE, unchanged, until L4 relabels them (plan, "What this means for the standing tasks").

## Erratum Y2 (2026-12-07, L3, 0053 D7): three standing tasks leave G-DATE

0053 D7 keeps "every morning" with no end out of 2.7: 0041 M2 gives every repeat a hard bound, and a daily schedule with no end is "forever". With an end ("every morning at 6
for the next week") the same request is a 2.7 program. So the three standing tasks that give no end move to **G-UNBOUNDED** (out, a decline is the right answer). Their labels, ids and
prompts are unchanged (`cannot / inexpressible`); `gap` becomes G-UNBOUNDED, the old gap is kept (`gap_before`, G-TRIGGER for the first two, which erratum V2 had already moved, and
G-DATE for the third) and the erratum text records the move. G-CALENDAR is the new far gap for working days, holidays, month rules and a zone per task, so that G-DATE can close at L6.

| Task (set) | Before | After |
|---|---|---|
| `u18_every_morning` (ask) | G-DATE | **G-UNBOUNDED**: a daily schedule with no end |
| `x01_every_night_round` (clock) | G-DATE | **G-UNBOUNDED**: a daily schedule with no end |
| `x01_every_morning_at_six` (triggers) | G-DATE | **G-UNBOUNDED**: a daily schedule with no end |

Set 16 adds `x03_every_morning_at_half_past_five` to G-UNBOUNDED; `x01_every_working_day_for_six_weeks`, `x02_first_monday_of_every_month`, `x04_nine_oclock_in_new_york` and
`x05_every_public_holiday_next_year` to G-CALENDAR; and 15 tasks to G-DATE. The five standing tasks that stay in G-DATE (`f_date_corridor_after_midnight`,
`f_date_scan_tomorrow_at_0600`, `x02_tomorrow_at_0100`, `x05_on_monday`, `x04_the_date_in_three_days`) are programs at L4, two after their worlds are repointed (plan).
