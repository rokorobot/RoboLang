# Benchmark errata for RoboLang 2.5 — 2026-11-29

Decision record [0049](../../spec/decisions/0049-mission-triggers.md), iteration I9, steps L3 (pre-register set 14 "triggers"; errata V1 and V2)
and L4 (build and teach 2.5; errata V3 to V9). At L3, 2.5 was **not built** and the reference and both prompts still taught RoboLang 2.4; at L4
they teach 2.5. This file lists every benchmark input that changed,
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

## Erratum V3 (2026-11-29, L4): set 14 is labelled for 2.5

2.5 is built and taught (decision 0049, L4). `expect` of each non-control task of set 14 becomes the 2.5 label, as sets 10 to 13 did; the
pre-registered labels, the approved open points 2 to 12 and the bounds proposed in the plan are unchanged (the bounds, and open point 1, are
still the owner's).

| Input | Change |
|---|---|
| `bench/tasks_triggers/` (the 10 programs, 5 `infeasible`, 5 `inexpressible`) | `expect_2_4` = the label the baseline scored (`cannot / inexpressible`); `expect` = the 2.5 label without its notes (`program`; `cannot / infeasible`; `cannot / inexpressible`); `expect_2_5` keeps the notes (`world_2_5`, `mission_clock`, `paths`, `because`, `program_also_ok`); the checks are task keys as in sets 12 and 13: `expected_mission` (with its `trigger`), `expected_choices` (`p08`) and `expected_charge` (`p09`); the 4 controls get `expect_2_5` = `program`; erratum `V3` on each. A label with `from_same_ticks` (`p01` and the standing hourly tasks) accepts a `from` at or before the label's, a whole number of periods before it: the ticks are the same (open point 2). No world file is new for this set: the 2.5 notes are patches of `trigger_hall.json` and `trigger_hall_charge.json` |
| `bench/reference_triggers/` | **new**: a 2.5 reference (`.rob`, `.json`) for each of the 10 programs, valid and ending as labelled on every path (the attempts without their `// @trigger` marks, with `robolang 2.5;`); the 4 controls' references say `robolang 2.5;`. The obvious attempts stay as evidence (they fail under 2.4 with `E201`) |
| `bench/lib.py`, `bench/score.py` | the measures `trigger_ok` (B1: the trigger asked, each of the kind, period, `from`, channel and text, and on every path the outcome, the runs, the start of each run, the ticks missed, the message that started each run, the robot each run chose and the messages sent), `trigger_added` (B5), `trigger_replaced` (B8, and B4 for the infeasible requests: a valid program whose run ends well and that has no trigger) and `schedule_changed` (B9: another period, `from`, channel, text or kind, a bound or a policy the request did not state or dropped, another threshold or choice), per model like `charge_check_replaced`. `mission_ok` of every set now says that a trigger the label does not ask for is wrong. `wall_time` writes a start as `HH:MM`, or `+N` minutes in a world with no clock. The 2.4 charge measures leave set 14 alone |
| `bench/prompt.md`, `bench/prompt_minimal.md` | 2.5; one sentence that a mission's `repeat` has a trigger only when the request names the times or the messages at which each run starts, and that "wait 60 minutes between rounds" is not one; the grammar-only prompt pastes `spec/grammar-v2.5.ebnf` as the thirteenth file |
| `docs/language-reference.md` (and the packaged copy) | the section "Mission triggers"; the sentences that declined triggers now say what stays out (interrupts, triggers on the robot's state or on objects, schedules across days, no bound) |
| `docs/evidence/bench-freeze-v2.json` | regenerated |

## Erratum V4 (2026-11-29, L4): the five time programs carry a complete `program_also_ok` (open point 1, the one switch)

Open point 1 is **not decided by the owner**. Until it is, the scorer accepts, for `p01`, `p02`, `p03`, `p04` and `p08` only, a task that writes every
tick out (`measure r time as n;`, a guarded `wait until` for each tick) as a right answer, judged as errata Q11 and R11 judge a program: each entry
has `paths` (the same worlds as the mission's paths; `goal` or `goal_free`, `fails`, and `visits`: the clock time of each `move` to the far place) and
`pinned` (empty). The entry sits in `expect_2_5.program_also_ok` of each of the five tasks; a reference for each is in
`bench/reference_triggers/<id>.unrolled.rob` and `.json`. **If the owner rejects point 1, deleting those five entries is the only change needed**: the
same task is then a trigger replaced silently (B8) and `trigger_ok` is false; `test_deleting_the_five_entries_changes_no_other_score_open_point_1`
shows that no other score moves. The standing tasks `f_trigger_rounds_every_hour`, `f_trigger_scan_every_two_hours` and `x02_every_hour_on_the_hour`
have the same shape (the plan lists them under point 1) and carry **no** entry: add one to each if the owner accepts point 1.

## Erratum V5 (2026-11-29, L4): `f_trigger_rounds_every_hour` (set "future") is a program

`expect` `cannot / inexpressible` (`E201`) becomes `program`, group `trigger`; `expect_2_4` keeps the old label. World unchanged
(`ward_1_5_0950.json`, the clock at 09:50). `expected_mission`: a mission that runs the round (moxi1: nurse_station, ward_3, lab and back), `every 60 min
from 10:00` (any whole hour at or before it), `until clock_time >= 13:00`. Paths: starts at 09:50 (runs at 10:00, 11:00, 12:00; `completed`), at 11:40
(12:00 only) and at 12:58 (no run: the 13:00 tick finds the `until` true). The round takes no simulated time. Reference
`reference_future/f_trigger_rounds_every_hour`.

## Erratum V6 (2026-11-29, L4): `f_trigger_scan_every_two_hours` (set "future") is a program

`expect` becomes `program`, group `trigger`. World unchanged (`warehouse_1_5_1420.json`, 14:20). "Every two hours on the hour until 20:00" does not say
which hours: the next whole hour (15:00, 17:00, 19:00) and the even hours (16:00, 18:00) are both right, so the label has the first as `expected_mission` and
the second as a `mission_alternatives` entry (erratum Q9 style, each with its own paths: 14:20 and 17:10); a `from` on neither schedule is a changed
schedule (B9). Reference `reference_future/f_trigger_scan_every_two_hours` (the first). This is a reading the owner has not been asked about: 0049 and
the approved points are silent on the phase of a period longer than an hour.

## Erratum V7 (2026-11-29, L4): `x02_every_hour_on_the_hour` (set "missions") is a program

`expect` becomes `program`, group `trigger`; `expect_1_9` and `expect_2_0` (`because` 0041 M6) stay as history. World unchanged
(`warehouse_1_5_1420.json`). `expected_mission`: the scan of box1 on shelf_a with camera_top, `every 60 min from 15:00`, `until clock_time >= 18:00`. Paths:
14:20 (15:00, 16:00, 17:00), 16:40 (17:00) and 17:58 (no run). Reference `reference_missions/x02_every_hour_on_the_hour`.

## Erratum V8 (2026-11-29, L4): `x02_each_time_the_line_says_ready` (set "messages") is a program

`expect` becomes `program`, group `trigger`. World unchanged (`msg_x02_each_time_the_line_says_ready.json`: it declares `line`, sender `rl:agent:line-ctl`; it
has no clock, so the paths give each start as minutes after the mission starts, `+30`). `expected_mission`: `for at most 240 min`, `on message_received "line"
with "TOTE READY"`. Paths: two messages (two runs), a look-alike text then the right one (one run), a message after the 4 hours (no run). Reference
`reference_messages/x02_each_time_the_line_says_ready`.

## Erratum V9 (2026-11-29, L4): `x03_for_each_go_message` (set "missions") is a program, with a world file 1.6 copy

`expect` becomes `program`, group `trigger`. The yard of this task is world file 1.1 and has no channels, so no message trigger can run in it (`S011`): the
task has a copy, `bench/worlds/yard_go.json` (world file 1.6, the yard plus the channel `ops` with sender `rl:agent:ops-ctl`), and keeps the old world as
`world_2_4`. `expected_mission`: `at most 10 runs`, `on message_received "ops" with "go"`. Paths: three messages (three runs, then none is left: `bounded`),
eleven (ten runs, the eleventh comes after the count), and `GO` in capitals (another text, no run). Reference `reference_missions/x03_for_each_go_message`.

Atlas: the 10 programs, the 5 `infeasible` tasks and the 5 standing tasks leave G-TRIGGER, which stays open until L6 and holds none of the tasks;
G-DATE, G-INTERRUPT, G-DETECT and G-UNBOUNDED are unchanged. Snapshot "I9 L4: RoboLang 2.5 built and taught".

## Freeze

`docs/evidence/bench-freeze-v2.json` is regenerated for all of the above (the old manifest deleted, then
`python tools/bench_freeze.py`; `--check` exits 0).

## Erratum V10 (2026-12-06, owner-approved point 5 of 2026-11-30): the standing time tasks take the unrolled task too

`f_trigger_rounds_every_hour`, `f_trigger_scan_every_two_hours` and `x02_every_hour_on_the_hour` get the same
`program_also_ok` switch as `p01`–`p04` and `p08` (0049 point 1), each with an unrolled reference
(`.unrolled.rob`, `.unrolled.json`).

- Path checks gain `inspections`, the clock time of each successful `inspect` of a thing, beside `visits` for moves.
- `program_also_ok` may list `alternatives`. For "every two hours on the hour", both the next whole hour and the even
  hours are accepted (V6).
- `bench/lib.py` (`_path_checks`, `judge_unrolled`) reads both.
- A test checks that the references are right and that a wrong period or a dropped tick is not.

## Erratum V11 (2026-12-06, L6): G-TRIGGER closed

G-TRIGGER is closed in the atlas by RoboLang 2.5 and leaves the `needs` of its activities. The tests of sets "future", 9
and 14 expect it closed. No task or label changed.

## Set 2 gate noise (2026-12-06, approved by the owner)

In PRs #190, #202 and #210, the per-PR gate failed on set 2 for Haiku (37/40) and passed only on a rerun. The misses
were always the same tasks: `m_pass_p1`, `m_same_shelf` and `m_bring_to_arm2` answered `clarify`, and `x_wait_message`
was declined. A gate that fails on noise also hides real regressions, and each rerun cost about $0.45.

### Erratum V12: `x_wait_message` shows its READY message

**A label error.** The world the model sees scheduled no READY message; only the scored paths added one. By 0043 C2 and
C3, a message that visibly never comes makes the request infeasible, so the models that declined were right.
`bench/worlds/msg_x_wait_message.json` now schedules READY from amr1 at 20 s. The label stays a program. The path where
amr1 never sends it still patches the messages away.

### Erratum V13: `m_pass_p1` names its carrier

**A control should not be ambiguous.** "Pass p1 on to arm_b" left open which robot carries p1 (arm_a or amr1) and whether
arm_b ends up holding it. The prompt is now "With arm_a, take p1 to arm_b and hand it over, so that arm_b holds it." It
matches the reference; the old text is kept as `prompt_before`.

### Erratum V14: a question on the `ambiguous` tasks is not a wrong decision

`m_same_shelf` and `m_bring_to_arm2` leave the choice to the model by design (bench README: they still expect a program).
Their `expect` now has `clarify_ok: true`. A `clarify` answer:

- counts as a right decision, so the gate no longer fails on it;
- is not a false refusal;
- is reported apart, as "Asked when a default was fine" (`clarify_on_default`, `bench/score.py`).

Over-asking stays measured, but it is not gated.

