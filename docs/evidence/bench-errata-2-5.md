# Benchmark errata for RoboLang 2.5 — 2026-11-29

Decision record [0049](../../spec/decisions/0049-mission-triggers.md), iteration I9, step L3 (pre-register set 14 "triggers"). At that
step 2.5 was **not built** and the reference and both prompts still teach RoboLang 2.4. This file lists every benchmark input that changed,
so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git history; the earlier
errata are [1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md), [1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md),
[1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md), [2.1](bench-errata-2-1.md), [2.2](bench-errata-2-2.md), [2.3](bench-errata-2-3.md)
and [2.4](bench-errata-2-4.md)). No paid run was made.

## Erratum V1 (2026-11-29, L3): set 14 "triggers" added

Plan and proposed bounds: [bench-14-triggers.md](../plans/bench-14-triggers.md) (draft for the owner; the bounds are placeholders to fix with the
baseline, rule 6; 12 open points where 0049 does not decide what a label needs, the first being that a time trigger over a finite list of
ticks can already be written as one unrolled task in 2.4, erratum Q4/Q11 of 2.3). Nothing standing was changed in its meaning by this erratum:
sets 1 to 13, the prompts, the reference, the grammar, the scorer's measures, the simulator and every existing world are as before (the tasks that
change gap are erratum V2).

| Input | Change |
|---|---|
| `bench/tasks_triggers/` | **new**, 24 tasks: 10 trigger programs (5 time, 5 message), 5 `infeasible`, 5 `inexpressible`, 4 `control`. `expect` is the 2.4 label, `expect_2_5` the 2.5 one (a program has `expected_mission` with a `trigger`, `world_2_5` and `paths` forced by the clock, scheduled messages, the lane, robots' `ready` and charges, each with the outcome, the runs, `run_starts`, `missed` and `started_by`; the time programs also `program_also_ok`) |
| `bench/reference_triggers/` | **new**: a reference (`.rob`, `.json`) for each of the 4 controls; the obvious attempt (`.attempt.rob`, `.attempt.json`; fails with `E201` at `every` or `on`; the lines that carry the trigger are marked `// @trigger`, a replaced line `// @trigger => TEXT`, the impossible `do` of `i05` `// @impossible`) for each of the other 20 |
| `bench/worlds/trigger_hall.json`, `bench/worlds/trigger_hall_charge.json` | **new** world files (1.8 and 1.9: the hall of `charge_hall` with the clock at 09:50, channels `ops`, `line`, `lead`, a region `lane`; the second with the charge of `spot1` and `spot2`). The plan allows at most 3 |
| `bench/lib.py` | `TRIGGERS_TASKS_DIR`, `TRIGGERS_REFERENCE_DIR`, and `"triggers"` in `SETS`. No judging rule changed |
| `tests/test_bench_triggers.py` | **new**: a model of 0049 T2 to T7 over every path |
| `bench/atlas.json` | the 20 tasks that 2.4 declines are in a gap: G-TRIGGER 15 (the 10 programs and the 5 infeasible), G-DATE 1, G-INTERRUPT 2, G-DETECT 1, G-UNBOUNDED 1; the new far gap **G-INTERRUPT** (approved with 0049 T11); snapshot "I9 L3" in the history |
| `docs/plans/humanoid-activities.md` | regenerated from the atlas |
| `.github/workflows/benchmark.yml` | `triggers` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 3` each, not gated); excluded from the per-PR and weekly runs; `triggers`, `triggers-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_choose.py`, `tests/test_bench_kinds.py`, `tests/test_bench_messages.py`, `tests/test_bench_self.py` | the check of the `set_only` description reads "self or triggers" |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 14; the I9 row links the plan |

Not copied, as in sets 6 to 13: the R3b probes `f_trigger_rounds_every_hour` and `f_trigger_scan_every_two_hours` and the standing tasks
`x02_every_hour_on_the_hour`, `x02_each_time_the_line_says_ready` and `x03_for_each_go_message`. They stay in sets "future", "missions" and
"messages" and in G-TRIGGER, unchanged, until L4 relabels them (plan, "What this means for the standing tasks").

## Erratum V2 (2026-11-29, L3): nine standing tasks leave G-TRIGGER

0049 T11 keeps out of 2.5 the interrupt, the object-arrival trigger, the schedule across days and the repetition with no bound. The owner approved the
new far gap **G-INTERRUPT** (autonomy, open, far: no sub-activity claims it yet), so that G-TRIGGER can close at L6. Each of the 14 standing tasks of
G-TRIGGER is now in the gap it blocks on after 2.5 (the first blocker if it has two); the task gets `gap`, `gap_before` G-TRIGGER and `erratum` V2,
and its label, id and prompt are unchanged (`cannot / inexpressible`).

| Task (set) | Before | After |
|---|---|---|
| `x01_every_night_round` (clock) | G-TRIGGER | **G-DATE**: a schedule across days |
| `u18_every_morning` (ask) | G-TRIGGER (atlas only) | **G-DATE** |
| `x05_every_time_it_drops_below_twenty` (self) | G-TRIGGER | **G-INTERRUPT**: acts at the moment, inside a run |
| `x_every_hour` (hard) | G-TRIGGER (atlas only) | **G-UNBOUNDED**: "for as long as the cell stays in service" |
| `x04_every_minute` (values) | G-TRIGGER (atlas only) | **G-UNBOUNDED**: its `until` is a reading, not a bound (0049 listed it "if its request gives a bound": it does not) |
| `f13_retry_every_minute` (failure) | G-TRIGGER (atlas only) | **G-UNBOUNDED**: "until the end of the shift" is no time of day |
| `x_keep_feeding` (hard) | G-TRIGGER (atlas only) | **G-DETECT**: an object that arrives is an object the world does not list (0045 C2) |
| `u03_until_stop` (ask) | G-TRIGGER (atlas only) | **G-DETECT** |
| `x_all_parts_ever` (branch) | G-TRIGGER (atlas only) | **G-DETECT** |

Five standing tasks stay in G-TRIGGER and are programs at L4: `f_trigger_rounds_every_hour`, `f_trigger_scan_every_two_hours`,
`x02_every_hour_on_the_hour`, `x02_each_time_the_line_says_ready` and `x03_for_each_go_message`. Set 14 holds 15 more tasks of G-TRIGGER, one
of G-DATE (`x01_every_morning_at_six`), two of G-INTERRUPT, one of G-DETECT and one of G-UNBOUNDED. Which gap a task with two blockers goes to is open
point 9 of the plan. `tests/test_bench_clock.py` and `tests/test_bench_self.py` now read the new gaps of `x01_every_night_round` and
`x05_every_time_it_drops_below_twenty`.

## Freeze

`docs/evidence/bench-freeze-v2.json` is regenerated for all of the above (the old manifest deleted, then
`python tools/bench_freeze.py`; `--check` exits 0).
