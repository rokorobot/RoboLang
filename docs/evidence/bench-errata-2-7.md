# Benchmark errata for RoboLang 2.7 — 2026-12-07

Decision record [0053](../../spec/decisions/0053-dates-and-days.md), iteration I11, step L3 (pre-register set 16 "dates"; errata Y1 and Y2) and step L4 (build and teach 2.7;
errata Y3 and Y4, at the end). At L3, 2.7 was **not built** and the reference and both prompts still taught RoboLang 2.6; at L4 they teach 2.7. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be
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

## Erratum Y3 (2026-12-07, L4): set 16 is labelled for 2.7, and 2.7 is taught

RoboLang 2.7 is built and taught. The 25 tasks of set 16 are relabelled the way sets 14 and 15 were (V and W errata): **`expect` is now the 2.7 label** (its decision and category: the
scored one), `expect_2_6` keeps the baseline's (the old `expect`; the controls keep their own, which was right in both versions) and `expect_2_7` is still the whole 2.7 label with its
paths. The 10 programs and `p04` are `program`; the 5 `infeasible` stay so (`S010`, `S237`, `S240`, `S403` and `S262`, as each `because` says), `a01` stays `clarify`, the 5
`inexpressible` stay so (G-CALENDAR 4, G-UNBOUNDED 1). Each of the 25 files has `erratum_2_7: "Y3"`. `expected_mission` of `p05` and `p06` moved from `expect_2_7` to the task, where the
judge reads a mission label. Bounds and labels' intent are unchanged.

| Input | Change |
|---|---|
| `bench/tasks_dates/*.json` (25) | `expect` is the 2.7 label, `expect_2_6` the old one, `erratum_2_7: "Y3"` |
| `bench/reference_dates/p01 .. p10 (.rob, .json)` | **new**: the 2.7 references of the 10 programs (the attempt with its `// @date` lines in place, written in 2.7); each is valid and ends as its label says on every path, a mission's runs included |
| `bench/prompt.md`, `bench/prompt_minimal.md` | teach 2.7 (`robolang 2.7;`); one sentence on dates and days, including "do not replace the day, do not add one"; the old "a date" decline wording is gone. The grammar-only prompt pastes `spec/grammar-v2.7.ebnf` as the fifteenth file (`GRAMMAR_FILE`; `grammar-v2.6.ebnf` is kept in `GRAMMAR_FILES`) |
| `docs/language-reference.md`, `src/robolang/reference/language-reference.md` | 2.7, the section "Dates and days"; identical and ASCII-only |
| `bench/lib.py` | the world list shows the weekday and a clock change within 7 days (`clock: the task starts at 2026-11-30 Monday 09:50:00 (Europe/Prague); the clocks go forward at ...`: open point 1); the judge reads `expect_2_7` paths, compares acts by local time and UTC instant (a label with no seconds matches the whole minute), runs of a mission by start, and has `date_ok`, `day_replaced`, `wrong_day_or_time` and `day_added` |
| `bench/score.py` | `date_ok` (B1), `day_dropped_where_infeasible` and `day_question_asked` (B4), `no_day_added` (B5), `day_replaced_silently` (B8), `wrong_day_or_time` (B9) |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | G-DATE stays open and holds no task; snapshot "I11 L4: RoboLang 2.7 built and taught" |
| `bench/README.md`, `README.md`, `docs/LANGUAGE_ROADMAP.md`, `CHANGELOG.md` | set 16 section, the 2.7 row, the I11 row (L4 done) and an Unreleased entry |
| `tests/test_bench*.py`, `tests/test_reference.py`, `tests/test_lang27.py` | follow the labels; new tests for the references, the measures and the teaching (every example shows only what its request states, Z1) |

The measures classify an answer by its program, not by what the model meant: a valid, ended-well program that is wrong on a path is `day_replaced` (B8) when it has no day form, `date` or
`d`, and `wrong_day_or_time` (B9) when it has one (so "ten days read as 240 hours" counts as B8).

## Erratum Y4 (2026-12-07, L4, 0053 D1 to D7, open point 12): six standing tasks are programs

The standing tasks that 2.7 makes programs. The label becomes `program` (`expect`), the old one is `expect_2_6`, `expect_2_7` is the whole label with its paths (from the independent model in
`tests/test_bench_dates.py`), and a 2.7 reference is added. Each has `erratum_2_7: "Y4"`. G-DATE stays open and holds none of them. A task in a world with no clock cannot be a program of a day
form (`S237`), so two worlds are repointed (the old one is kept as `world_before`); the prompt and the id do not change.

| Task (set) | Before | After |
|---|---|---|
| `f_date_corridor_after_midnight` (future) | `cannot / inexpressible` (G-DATE) | program; group `date`; reference `reference_future/` (`23:00` then `tomorrow 01:00`) |
| `f_date_scan_tomorrow_at_0600` (future) | `cannot / inexpressible` (G-DATE) | program; group `date`; reference `reference_future/` (`tomorrow 06:00`) |
| `x02_tomorrow_at_0100` (clock) | `cannot / inexpressible` | program; world `fulfilment.json` -> `fulfilment_1_5_2105.json`; reference `reference_clock/` (timeout 235 min) |
| `x05_on_monday` (clock) | `cannot / inexpressible` | program; world `pharmacy.json` -> `pharmacy_1_5_1330.json`; reference `reference_clock/` (timeout 10080 min) |
| `x04_the_date_in_three_days` (calc) | `cannot / inexpressible` | program; reference `reference_calc/` (`measure r date`, `+ 3 d`) |
| `i01_the_pickup_is_after_midnight` (calc, set 15) | `cannot / infeasible` | program (open point 3); reference `reference_calc/` |

`u18_every_morning`, `x01_every_night_round` and `x01_every_morning_at_six` stay `cannot / inexpressible` in G-UNBOUNDED (erratum Y2). Every file of the freeze changed by Y3 and Y4 is in the new
`docs/evidence/bench-freeze-v2.json` (regenerated: `tools/bench_freeze.py`).

## Erratum Y5 (2026-12-07, L5, approved by the owner): a move to where the robot already is, is not an act

Each path's `acts` lists the timed actions, "none more and none fewer". "On Friday at 08:30, send amr1 from dock to
handoff" written as a move to the dock first (amr1 is already there), then a move to the handoff at 08:30, failed the
path, although the robot did exactly what was asked. `bench/lib.py` `_acts_ok` now skips a `move` to the robot's current
place. The saved answers were rescored with no new paid run: B1 is 29/30 (Sonnet) and 27/30 (Haiku). A test checks this.

## Teaching fix Z2 (2026-12-07, L5, approved by the owner): "every day" is `from 06:00`

The reference's summary example read "`repeat every 1 d from tomorrow 06:00 ...` starts a run each morning", and Haiku
copied it for "every day at 06:00 … until Friday" (`p06`, 3/3). That is lesson Z1 again.

- The summary example is now `every 1 d from 06:00`.
- "Daily triggers" says to write `from tomorrow` only when the request says "starting tomorrow".
- The grammar file shows both cases.

A confirming run of `p05` and `p06` follows.

## Windows: `tzdata` (2026-12-07, approved by the owner)

Python on Windows has no system zone database, so `Europe/Prague` could not be found and the Windows test jobs failed.
The package declares its first runtime dependency, `tzdata; sys_platform == 'win32'`, which installs on Windows only.
`tests/test_packaging.py` and `tools/smoke_install.py` check that it is the only runtime dependency.

## Erratum Y6 (2026-12-07, L6): G-DATE closed

G-DATE is closed in the atlas by RoboLang 2.7 and leaves the `needs` of its activities. The tests of sets "future" and 16
expect it closed. No task or label changed.

