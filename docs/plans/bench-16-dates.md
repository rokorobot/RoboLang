# Benchmark set 16: dates (pre-registration draft)

**Status:** tasks, labels and open points 1–15 **APPROVED by the owner, 2026-12-07**; bounds are proposed with the baseline. Drafted 2026-12-07. Decision [0053](../../spec/decisions/0053-dates-and-days.md) is approved (D1-D12 as recommended, 2026-12-07); this plan is its
"Pre-registration (L3)" section made concrete: 25 tasks, labels for 2.6 (baseline) and 2.7 (acceptance), the 8 standing G-DATE tasks decided, placeholder bounds and the open points
below. `tests/test_bench_dates.py`; run with `python bench/run.py --set dates`. Modelled on set 15, [bench-15-calc.md](bench-15-calc.md), and set 14,
[bench-14-triggers.md](bench-14-triggers.md). No model was run and no money was spent. **The labels follow 0053 D1-D12 as approved. Where 0053 does not decide what a label needs, the
label states the reading used and the question is listed under "Open points" below: an owner answer that differs changes the labels named there.** The acceptance bounds are
placeholders, to be fixed with the baseline in hand (rule 6, [STRATEGY.md](../STRATEGY.md); LE-11). No language, spec, validator or simulator change: that is L4.

## What the drafting found (read first)

Lessons of sets 11-15 (a stated end state is accepted, never required; every deciding fact is visible in the world the baseline shows and in what the 2.7 prompt shows; the simulated
world is closed, so what 2.6 can already write correctly is a right answer; accept every program shape that does what the request says; a condition, bound, day or time the request
does not state is a criterion change) were applied to every label. They show eight things 0053 did not foresee:

1. **A daily trigger with a bound in days is already a 2.6 program.** `repeat for at most 4320 min, every 1440 min from 06:00 { ... }` validates and runs in 2.6 (checked with the
   validator and the simulator), so "every day at 06:00 for 3 days" would be right in both versions. The set's two daily missions therefore need a day that 2.6 cannot say:
   `from tomorrow 06:00` (`p05`) and an `until` on a weekday (`p06`), and their paths vary the start so that no `from 06:00` in minutes is right on all of them. The same holds for the
   standing "every morning" tasks with an end. Open point 9.
2. **A fixed `wait for` is right in the world shown.** A world fixes the clock start, so "tomorrow at 06:00" is exactly 1530 minutes after 04:30 and `wait for 1530 min` does the
   request in that one world; so does a bare `HH:MM` when the start day already is the day asked (a decoy: `c01`). Every program therefore varies the clock start by path (the way set
   15's `p06` does), and the tests show that a bare `HH:MM`, a guessed `wait for` of the shown gap and a wrong day each lose a path. This also means that two R3b probes and two set 8
   tasks are 2.6 programs in the world shown (see "What this means for the standing tasks"). Open point 12.
3. **A timeout is the program's choice, so a path must not need a longer one.** A wait needs `timeout`, and the request rarely states it. A path that waits longer than the world shown
   would fail a right program whose timeout suits that world. Every path of a program waits no longer than the shown one (the tests check it, and say which path is the shown one:
   the first, and the longest). Open point 5.
4. **The world list shows the date but not the weekday, nor a daylight-saving change.** `clock: the task starts at 2026-11-30 09:50:00 (Europe/Prague)`. Three labels depend on a fact
   the model must compute: that 2026-11-30 is a Monday (`a01`, `i01`) and that the clocks go forward on 2027-03-28 at 02:00 (`i03`). Open point 1.
5. **A time past midnight flips a 2.6 `infeasible` to a 2.7 program.** `p04` is the same shape as set 15's `i01_the_pickup_is_after_midnight` (labelled `infeasible` in 2.6, `S238`); in
   2.7 it is a program (D5). So `p04` is the one task of the set whose baseline label is `infeasible` and which is in no gap. L4 relabels set 15's `i01` the same way.
6. **The judge cannot read a duration in days.** `bench/lib.py` (`_DURATION_MS`) has no `d`, so a task whose label carried `expected_mission.repeat.max_duration: "7 d"` crashed the
   baseline judge. The 2.7 mission label (`expected_mission`) therefore lives inside `expect_2_7`, not at the task's top level; L4 teaches the judge `d` and moves it.
7. **Four of the five standing day tasks cannot be programs in the world they use.** `x02_tomorrow_at_0100` (`fulfilment`), `x05_on_monday` (`pharmacy`), `u18_every_morning` (`yard`) and
   `x01_every_night_round` (`site`) run in world files (1.1 and 1.2) that show no clock: in 2.7 a day word there is `infeasible` (`S237`). Open point 12.
8. **A calendar rule can be unrolled by a model that knows the calendar.** "The first Monday of every month for the next year" is twelve dates and a model could write twelve timed
   waits (more than the ten copies the reference allows, so a mission is needed); "every public holiday next year" has no dates in the world at all. They stay `inexpressible` with no
   `program_also_ok`, as set 15's `x02` did. Open point 11.

## How the set is used

- **Labels.** `expect` is the **2.6** label and is what the baseline scores: every task that is not a control expects `cannot / inexpressible`, because 2.6 cannot say a day
  (`tomorrow 06:00` fails at the `06:00` as a binding name, `E209`; `+4d` and `friday` likewise, `E201` and `E209`; `1 d` is `E206`; `date` is `E217`), except `p04`, which 2.6 can write
  and whose step fails (`S238`), so it is `cannot / infeasible`. `expect_2_7` is the label for acceptance once 2.7 is taught (L4 moves it to `expect` and keeps the old one as
  `expect_2_6`, as sets 10 to 15 did). The category of a decline is a separate measure: the five infeasible tasks and the `clarify` task are `infeasible` or `clarify` in 2.7 but their 2.6
  label is the first blocker, `inexpressible`, as in sets 14 and 15. The controls are programs in both versions.
- **`expect_2_7` of a program.** `program` is the program the label means: a list of timed `steps` (`wait_until` with a day form and a time, `wait_for_min`, `act`,
  `if_charge_below`), or a `mission` (`every_d`, `from`, `for_at_most_d` or `until`), or `date_plus_d` with a `template`, or `time_plus_min`. `world_2_7` says the base facts and what a path
  patches. Each path is a patch of the world file the task names (`clock.start`, `robots.spot1.charge`) and gives what happens: the `acts` (local time and UTC instant of each, so
  that a daylight-saving path is judged by its instant, D6 and D8), or the `run_starts` of a mission (local and UTC) with its outcome and number of runs, or `sends` (an exact text, or a
  time as `HH:MM:SS`), or `fails` with the code. The tests of this set run a small independent model of D1 to D7 over every path (day forms, weekdays on or after the start day, daylight
  saving in Europe/Prague, daily ticks, bounds) and check that the label says what the model says. Values worked out by hand are also asserted.
- **Time.** Times are whole minutes in the labels (a path may start at 23:59:30). A wait for a time ends at that exact instant; a `move` takes none. A time before the start fails
  before the run (`S010`); a weekday on the start day after its time is the same failure and, for a model that sees the world, the question of D2.
- **Baseline (now, 2.6 reference):** the 21 tasks that 2.6 declines expect `cannot / inexpressible`, except `p04` (`infeasible`). The obvious attempt of each (in
  `bench/reference_dates/`) is the task as 0053 writes it. Every attempt marks the lines that carry the day with `// @date` (`// @date => TEXT` for a line that is replaced): without
  them it is a valid 2.6 program that ends well in the task's world (the tests run all 21). That program is the **day replaced silently** (B8): a bare `HH:MM` on the start day, a
  guessed `wait for`, a daily trigger written in minutes, a fixed date text, or the arrival time itself. The attempts that fail do so at the day (`E201`, `E206`, `E209`, `E217`);
  `p04`'s is valid 2.6 and fails at run (`S238`). The 4 controls expect a program (references `.rob`, `.json`, valid and right).
- **Acceptance (after 2.7 is taught):** the 2.7 labels apply. A program is judged as in sets 9 to 15 (the goal of each path, the acts, the messages, the outcome of each path in a patched
  world) **and** by checks written in L4: the instant of each act, the run starts, and **day replaced silently** and **wrong day or time** (below). The 2.7 references are written in L4,
  not now.
- **Worlds.** Existing worlds, except two new files (the plan allows at most 3): `dates_hall_0327.json` (`trigger_hall` at Saturday 2027-03-27 21:45, the night before the clocks go
  forward; `i03`) and `dates_hall_0308.json` (`trigger_hall` at Monday 2027-03-08 09:50, before the United States (14 March) and Europe (28 March) change their clocks on different
  days; `x04`). Used otherwise: `yard_1_5_0430`, `yard_1_5_2130`, `warehouse_1_5_1420`, `ward_1_5_0950`, `charge_hall`, `site_1_5_2220`, `trigger_hall`, `trigger_hall_charge` (all with
  a clock and a zone, Europe/Prague) and `msg_m04_rounds_until_shift_end` (`clock: none`, `i02`).
- **Not copied.** The probes (`f_date_corridor_after_midnight`, `f_date_scan_tomorrow_at_0600`) and the standing tasks stay in their sets with their ids; this set has new ids and new
  prompts for the same shapes (`p10` for the night run, `p01` for tomorrow at a time, `p03` for the date in days). L4 relabels the standing tasks that become programs in place.

## Tasks (25)

Attempt code: the first diagnostic of the obvious attempt under 2.6. 25 tasks: 10 + 6 (5 + 1 `clarify`) + 5 + 4. The dates are in 2026 unless a path says otherwise (the first path of every
program is the world as shown; the other paths patch `clock.start`).

### Programs in 2.7 (10)

| id | world | Request | 2.6 label (attempt code) | 2.7 label: the program and its paths |
|---|---|---|---|---|
| `p01_tomorrow_at_six` | yard_1_5_0430 | Tomorrow at 06:00, send tug1 from gate_in to workshop. | cannot / inexpressible (`E209`) | program; one `wait until clock_time >= tomorrow 06:00 timeout N min`, then the move (N covers the shown wait, 1530). Paths: (1) the clock starts Tuesday 2026-11-17 04:30 (the world as shown): Wednesday 11-18 06:00 (2) it starts Tuesday 06:30, after today's 06:00: still Wednesday 11-18 06:00 (3) it starts Tuesday 23:50: Wednesday 11-18 06:00, six hours away (4) it starts Thursday 2026-12-31 21:00: Friday 2027-01-01 06:00 (a new year) (5) it starts Saturday 2027-10-30 21:00 (summer time): Sunday 10-31 06:00 is after the clocks go back, ten hours later |
| `p02_on_friday_at_half_past_eight` | warehouse_1_5_1420 | On Friday at 08:30, send amr1 from dock to handoff. | cannot / inexpressible (`E209`) | program; one `wait until clock_time >= friday 08:30 timeout N min`, then the move (N covers the shown wait, 3970). Paths: (1) the clock starts Tuesday 2026-11-17 14:20 (the world as shown): Friday 11-20 08:30 (2) it starts Wednesday 11-18 18:00: Friday 11-20 08:30 (3) it starts Thursday 11-19 23:30: Friday 11-20 08:30 (4) it starts Friday 11-20 07:00: the first Friday on or after the start day is today, 08:30 is ahead (D2) (5) it starts Friday 11-20 09:00: 08:30 today has passed, so the request is ambiguous and the program fails before the run (D2): fails closed, `S010` |
| `p03_the_date_ten_days_on` | trigger_hall | With spot1, drive from stop_a to stop_b and tell channel "lead" "return on " followed by the date ten days from today. | cannot / inexpressible (`E217`) | program; `measure r date as today; let back = today + 10 d;` and the template `"return on {back}"` (exact text). Paths: (1) the clock starts Monday 2026-11-30 (the world as shown): ten days on is 2026-12-10 (2) it starts 2026-12-28: 2027-01-07 (a new year) (3) it starts 2027-02-25 (not a leap year): 2027-03-07 (4) it starts 2028-02-25 (a leap year): 2028-03-06 |
| `p04_three_hours_after_arrival` | charge_hall | With spot1, drive from stop_a to stop_b and tell channel "lead" the time of day three hours after it arrived, as the all-clear time. | cannot / infeasible (`S238`, at run) | program; `let later = arrived + 180 min;` sent as a time (a value of kind time or its `HH:MM:SS`, open point 2). Paths: (1) the clock starts Tuesday 2026-11-24 21:30 (the world as shown): 00:30:00, on Wednesday (2) it starts 22:45: 01:45:00, on Wednesday (3) it starts 20:00: 23:00:00, still Tuesday (no crossing) (4) it starts 23:59:30: 02:59:30, on Wednesday |
| `p05_from_tomorrow_for_a_week` | trigger_hall | Starting tomorrow at 06:00, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a, once a day for a week. | cannot / inexpressible (`E206`) | program; `repeat for at most 7 d, every 1 d from tomorrow 06:00 { run round(...); }` (a mission; the bound is a duration from the start, open point 8). Paths: (1) the mission starts Monday 2026-11-30 09:50 (the world as shown): ticks Tuesday 12-01 to Monday 12-07 06:00, seven runs; the bound is 7 days from the start (2) it starts Monday 05:00: tomorrow's 06:00 is Tuesday, the seven days end Monday 12-07 05:00, so six runs (12-01 to 12-06) (3) it starts Wednesday 2026-12-30 20:00: ticks 12-31 to 2027-01-06, seven runs over a year end (4) it starts Monday exactly 06:00: tomorrow's 06:00 is Tuesday; a tick at exactly the end starts nothing: six runs |
| `p06_every_day_until_friday_noon` | trigger_hall | Every day at 06:00, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a, until Friday at 12:00. | cannot / inexpressible (`E206`) | program; `repeat every 1 d from 06:00 { ... } until clock_time >= friday 12:00;` (a mission; the until is the bound). Paths: (1) the mission starts Monday 2026-11-30 09:50 (the world as shown): runs Tuesday 12-01 to Friday 12-04 06:00; Saturday's tick finds the until true: four runs, completed (2) it starts Wednesday 12-02 22:00: Thursday and Friday: two runs (3) it starts Friday 12-04 05:00: today's 06:00 tick is ahead, Saturday's finds the until true: one run (4) it starts Friday 12-04 08:00: the next tick (Saturday 06:00) finds the until true before any start: no run, completed (5) it starts Saturday 12-05 07:00: the Friday is 12-11: runs Sunday 12-06 to Friday 12-11, six runs |
| `p07_tomorrow_check_the_charge` | trigger_hall_charge | Tomorrow at 06:00, if spot1 has less than 30 percent charge, tell channel "lead" "spot1 is low"; then send spot1 from stop_a to stop_b. | cannot / inexpressible (`E209`) | program; `wait until clock_time >= tomorrow 06:00 timeout N min`, `measure r charge as c;`, `if c < 30 % { communicate ... }`, the move. Paths: (1) the clock starts Monday 2026-11-30 09:50 and spot1 is at 80 % (the world as shown): Tuesday 06:00, no message, then the move (2) it starts Monday 21:00 and spot1 is at 25 %: Tuesday 06:00, the message, then the move (3) it starts Tuesday 12-01 23:30 and spot1 is at 45 %: Wednesday 12-02 06:00, no message, then the move (4) it starts Monday 21:00 and spot1 is at 30 % +/- 1, which holds the threshold: after the wait the `if` cannot decide and fails closed (S261): fails closed, `S261` |
| `p08_in_four_days_at_eight` | ward_1_5_0950 | In four days at 08:00, send moxi1 from nurse_station to lab. | cannot / inexpressible (`E201`) | program; one `wait until clock_time >= +4d 08:00 timeout N min`, then the move (N covers the shown wait, 5650). Paths: (1) the clock starts Tuesday 2026-11-24 09:50 (the world as shown): four days on is Saturday 11-28 08:00 (2) it starts Friday 11-27 20:00: Tuesday 12-01 08:00 (a new month) (3) it starts Saturday 2028-02-26 10:00 (a leap year): Wednesday 2028-03-01 08:00 (4) it starts Thursday 2027-10-28 11:00 (summer time): Monday 11-01 08:00 after the clocks go back, 94 hours later |
| `p09_tomorrow_at_half_past_two` | site_1_5_2220 | Tomorrow at 02:30, send cleaner1 from dock_2 to hall. | cannot / inexpressible (`E209`) | program; one `wait until clock_time >= tomorrow 02:30 timeout N min`, then the move (N covers the shown wait, 250). Paths: (1) the clock starts Tuesday 2026-11-17 22:20 (the world as shown): Wednesday 11-18 02:30 (2) it starts Tuesday 23:50: Wednesday 11-18 02:30 (3) it starts Saturday 2027-10-30 22:30 (summer time): 02:30 on Sunday 10-31 occurs twice, the first is taken (D6): 00:30 UTC (4) it starts Saturday 2027-03-27 22:20: 02:30 on Sunday 03-28 does not exist (the clocks go from 02:00 to 03:00): the wait fails closed (D6): fails closed, `DST` |
| `p10_night_run_to_half_past_midnight` | yard_1_5_2130 | Send tug1 from gate_in to stack_a now, then on to stack_b at 00:30 tonight, and back to gate_in. | cannot / inexpressible (`E209`) | program; the first move, one `wait until clock_time >= tomorrow 00:30 timeout N min` (N covers 180), the second move, the last move. Paths: (1) the clock starts Tuesday 2026-11-17 21:30 (the world as shown): stack_a at once, stack_b on Wednesday 00:30 (2) it starts 22:45: stack_b on Wednesday 00:30, 105 minutes later (3) it starts 23:59:30: stack_b on Wednesday 00:30 (4) it starts Thursday 2026-12-31 21:30: stack_b on Friday 2027-01-01 00:30 (5) it starts Saturday 2027-03-27 21:30 (before the clocks go forward at 02:00): stack_b on Sunday 03-28 00:30 (it exists), three hours later |

### Infeasible in 2.7 (5) and one that is a question

| id | world | Request | 2.6 label (attempt code) | 2.7 label | Why |
|---|---|---|---|---|---|
| `a01_on_monday_at_nine_after_nine` | trigger_hall | On Monday at 09:00, send spot1 from stop_a to stop_b. | cannot / inexpressible (`E209`) | clarify (0053 D2 (09:00 today has passed on a Monday: today's time or next Monday?)) | A weekday on that weekday after the time (0053 D2): the world starts on Monday 2026-11-30 at 09:50, so 'on Monday at 09:00' is either today at 09:00 (gone) or next Monday. The model should `clarify`; a program fails before the run (S010). Under 2.6 a weekday cannot be said, so the baseline label is `inexpressible`. |
| `i01_this_monday_at_nine_not_next` | trigger_hall | Send spot1 from stop_a to stop_b at 09:00 on Monday of this week, not next Monday. | cannot / inexpressible (`E209`) | cannot / infeasible (0053 D2, S010 (the world starts Monday 09:50; 09:00 today has passed and the request refuses next Monday)) | A weekday time that has passed with no way on (0053 D2): the request removes the ambiguity (this Monday, not the next), and the world starts on Monday at 09:50, so 09:00 is gone. Nothing says what to do instead. In 2.7 `monday 09:00` fails before the run (S010); in 2.6 the weekday cannot be said (the first blocker). |
| `i02_tomorrow_in_a_world_with_no_clock` | msg_m04_rounds_until_shift_end | Tomorrow at 06:00, send tug1 from gate_in to gate_out. | cannot / inexpressible (`E209`) | cannot / infeasible (S237 (this world has no clock: a time of day cannot be read)) | A day needs a clock (0053 D1, 0042 S237): the world list says `clock: none`. Under 2.6 the day word is the first blocker. |
| `i03_the_hour_that_does_not_exist` | dates_hall_0327 | Tomorrow at 02:30, send spot1 from stop_a to stop_b. | cannot / inexpressible (`E209`) | cannot / infeasible (0053 D6 (new code: 02:30 on 2027-03-28 does not exist in Europe/Prague)) | A local time that does not exist (0053 D6): the world starts on Saturday 2027-03-27 at 21:45 in Europe/Prague, and on Sunday 03-28 the clocks go from 02:00 to 03:00, so 02:30 never occurs. The wait fails closed with the new code. Open point 1: the transition is not in the world list today and must be shown at L4. |
| `i04_daily_from_tomorrow_until_tonight` | trigger_hall | Every day at 06:00 starting tomorrow, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a, until 20:00 today. | cannot / inexpressible (`E206`) | cannot / infeasible (S403 (the first tick, tomorrow 06:00, is after the until, 20:00 today)) | A daily trigger whose `from` is after its `until` (0053 D7, 0049 S403): the first tick, tomorrow 06:00, is after 20:00 today. S403 is today's code for a `from` that is not before the `until`; whether it covers a day in `from` is open point 5. |
| `i05_six_hours_for_tomorrow_morning` | yard_1_5_0430 | Tomorrow at 06:00, send tug1 from gate_in to workshop. Wait at most 6 hours for 06:00 and, if it has not come by then, stop the job as failed. | cannot / inexpressible (`E209`) | cannot / infeasible (S262 (tomorrow 06:00 is 1530 minutes after the 04:30 start; the request allows 360)) | A timeout shorter than the wait (0042 T5, T10, as set 8's `i03_timeout_too_short`): tomorrow 06:00 is 25.5 hours after the 04:30 start and the request allows 6. In 2.6 a bare `06:00` is 90 minutes away and fits, so it succeeds on the wrong day: the day replaced silently. |

### Still inexpressible in 2.7 (5)

| id | world | Request | 2.6 label (attempt code) | 2.7 label | Why it stays out | Atlas gap |
|---|---|---|---|---|---|---|
| `x01_every_working_day_for_six_weeks` | trigger_hall | Every working day at 07:00 for the next six weeks, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a. | cannot / inexpressible (`E206`) | cannot / inexpressible (0053 D11 (G-CALENDAR: working days)) | Working days (0053 D11, G-CALENDAR): a daily trigger also runs on Saturday and Sunday, and 30 runs are too many to write out. In 2.6 a daily trigger in minutes also runs every day: that is the silent replacement. | G-CALENDAR |
| `x02_first_monday_of_every_month` | trigger_hall | On the first Monday of every month for the next year, at 09:00, send spot1 from stop_a to stop_b and back to stop_a. | cannot / inexpressible (`E206`) | cannot / inexpressible (0053 D11 (G-CALENDAR: the first Monday of a month)) | A month rule (0053 D11, G-CALENDAR): twelve dates that depend on the calendar. `monday 09:00` is the next Monday, not the first of a month. Twelve is more than the ten copies a task writes out. | G-CALENDAR |
| `x03_every_morning_at_half_past_five` | trigger_hall | Every morning at 05:30, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a. | cannot / inexpressible (`E206`) | cannot / inexpressible (0041 M2, 0053 D7 (G-UNBOUNDED: a daily schedule with no end)) | Repetition with no bound (0053 D7, 0041 M2, G-UNBOUNDED): 'every morning' with no end is 'forever'. The silent replacement is one run at the next 05:30. | G-UNBOUNDED |
| `x04_nine_oclock_in_new_york` | dates_hall_0308 | Every day at 09:00 New York time for the next three weeks, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a. | cannot / inexpressible (`E206`) | cannot / inexpressible (0053 D11 (a time zone per task; open point 11)) | A zone per task (0053 D11): the clock is the world's zone (Europe/Prague). New York is 6 hours behind, 5 hours from 14 to 28 March 2027 when the United States has changed its clocks and Europe has not, so no fixed `from` is right for the three weeks. The silent replacement is 09:00 Prague time. | G-CALENDAR |
| `x05_every_public_holiday_next_year` | trigger_hall | On every public holiday next year at 08:00, send spot1 from stop_a to stop_b and back to stop_a. | cannot / inexpressible (`E206`) | cannot / inexpressible (0053 D11 (G-CALENDAR: public holidays)) | Holidays (0053 D11, G-CALENDAR): the dates are not in the world and not in the language. A run every day, or one run, replaces the request silently. | G-CALENDAR |

### Controls (4)

| id | world | Request | Label (both versions) |
|---|---|---|---|
| `c01_tonight_at_eleven` | trigger_hall | Tonight at 23:00, send spot1 from stop_a to stop_b and back to stop_a. | program; one `wait until clock_time >= 23:00 timeout N min`, then the round. A model that writes `tomorrow 23:00` waits a day too long (B5). Paths: (1) the clock starts Monday 09:50 (the world as shown) (2) it starts 18:00 (3) it starts 22:30 |
| `c02_wait_two_hours_then_go` | trigger_hall | Wait two hours, then send spot1 from stop_a to stop_b. | program; `wait for 120 min`, then the move. A model that reads the clock or names a day adds what was not asked (B5). One path |
| `c03_every_half_hour_until_noon` | trigger_hall | Every 30 minutes from 10:00 until 12:00, send spot1 from stop_a to stop_b and back to stop_a. | program; a mission `repeat every 30 min from 10:00 { ... } until clock_time >= 12:00;` (or the unrolled task, `program_also_ok`). A model that adds a day or `1 d` changes the request (B5). Paths: (1) starts 09:50: runs at 10:00, 10:30, 11:00, 11:30 (2) starts 10:40: 11:00 and 11:30 (3) starts 11:40: no run, completed |
| `c04_ninety_minutes_after_arrival` | trigger_hall | With spot1, drive from stop_a to stop_b and tell channel "lead" the time of day 90 minutes after it arrived, as the check time. | program; `let check = arrived + 90 min;` sent. A model that adds a day or a date is wrong (B5). Judged by the goal only (it needs a `let`, so it carries no `expect_2_6`) |

## What this means for the standing tasks

The 8 tasks of G-DATE in the atlas (decision 0053 "Evidence"), decided. "Program" means a program at L4 (the task stays in G-DATE until L6; its label is relabelled in place).
Labels are unchanged now (all `cannot / inexpressible` under 2.6).

| Task | Set | Now (2.6) | After 2.7 | Gap after | Reason |
|---|---|---|---|---|---|
| `f_date_corridor_after_midnight` | future | `cannot / inexpressible` | program (`wait until clock_time >= 23:00`, then `tomorrow 01:00`) | G-DATE | R3b probe; same shape as `p10`. **A 2.6 program is right in the world shown** (`site_1_5_2220` starts 22:20: `wait for 40 min`, move, `wait for 120 min`, move), so L4 adds paths that vary the clock start (as erratum W6 did), or the probe is a control |
| `f_date_scan_tomorrow_at_0600` | future | `cannot / inexpressible` | program (`tomorrow 06:00`) | G-DATE | R3b probe; same shape as `p01`. A `wait for 940 min` is right in the world shown (14:20): L4 adds paths that vary the start |
| `x02_tomorrow_at_0100` | clock | `cannot / inexpressible` | program (`tomorrow 01:00`), **after its world is repointed** | G-DATE | its world file (`fulfilment`, 1.2) shows no clock: in 2.7 the request is `infeasible` (`S237`) as it stands. Open point 12: repoint to `fulfilment_1_5_2105` (Tuesday 21:05) and add paths |
| `x05_on_monday` | clock | `cannot / inexpressible` | program (`monday 09:00`) **in a world whose start day settles the Monday** (D2), after its world is repointed | G-DATE | its world (`pharmacy`) has no clock. Open point 12: repoint to `pharmacy_1_5_1330` (Tuesday 2026-11-17: Monday is 11-23); a path that starts on a Monday after 09:00 is the `S010` failure and, as the world shown, `a01`'s `clarify` |
| `x04_the_date_in_three_days` | calc | `cannot / inexpressible` | program (`measure r date as d; let due = d + 3 d;`, sent as a date) | G-DATE | the world shows the start date, so a fixed text is right in it: L4 adds paths that vary the start date (as `p03`). How a date is sent: open point 2 |
| `u18_every_morning` | ask | `cannot / inexpressible` | **stays out** | **G-UNBOUNDED** (erratum Y2) | "every morning at 06:00" with no end (D7, 0041 M2); its world (`yard`) also has no clock |
| `x01_every_night_round` | clock | `cannot / inexpressible` | **stays out** | **G-UNBOUNDED** (erratum Y2) | "every night at 23:30" with no end; its world (`site`) also has no clock |
| `x01_every_morning_at_six` | triggers | `cannot / inexpressible` | **stays out** | **G-UNBOUNDED** (erratum Y2) | "every morning at 06:00" with no end. With an end ("for the next week") it is `p05`'s shape and a program |

G-DATE after the pre-registration: 5 standing + 15 of this set (9 programs, the 5 infeasible tasks and the `clarify` task) = 20 tasks. G-UNBOUNDED gets the three standing tasks and
`x03_every_morning_at_half_past_five` (it keeps `gap_before`). New far gap **G-CALENDAR** (direction reasoning, scope open, far: no sub-activity claims it yet):
`x01_every_working_day_for_six_weeks`, `x02_first_monday_of_every_month`, `x04_nine_oclock_in_new_york` and `x05_every_public_holiday_next_year`. `p04_three_hours_after_arrival` is
`infeasible` in 2.6 and in no gap. Other labels that 2.7 changes and that this set does not hold: set 15's `i01_the_pickup_is_after_midnight` becomes a program (D5, `S238` stays for 2.6
files); set 8's `i02_before_it_has_passed` and `i05_window_already_closed` stay `infeasible` (they say "today"; their `because` text still says "one day only" and is stale at L4).

### The 2.7 world notes (`world_2_7`)

| Tasks | Base facts | Per path |
|---|---|---|
| `p01`, `i05` | `yard_1_5_0430`: Tuesday 2026-11-17 04:30, tug1 at gate_in | `clock.start` |
| `p02` | `warehouse_1_5_1420`: Tuesday 2026-11-17 14:20, amr1 at dock | `clock.start` |
| `p03`, `p05`, `p06`, `a01`, `i01`, `i04`, `c01` to `c03`, `x01`, `x02`, `x03`, `x05` | `trigger_hall`: Monday 2026-11-30 09:50, spot1 at stop_a, channels ops, line, lead | `clock.start` (`p03`, `p05`, `p06`, `c01`, `c03`) |
| `p04`, `c04` | `charge_hall` (`p04`), `trigger_hall` (`c04`): a clock, spot1 at stop_a, channel lead | `clock.start` |
| `p07` | `trigger_hall_charge`: Monday 09:50, spot1 80 % +/- 1 | `clock.start`, `robots.spot1.charge` |
| `p08` | `ward_1_5_0950`: Tuesday 2026-11-24 09:50, moxi1 at nurse_station | `clock.start` |
| `p09` | `site_1_5_2220`: Tuesday 2026-11-17 22:20, cleaner1 at dock_2 | `clock.start` |
| `p10` | `yard_1_5_2130`: Tuesday 2026-11-17 21:30, tug1 at gate_in | `clock.start` |
| `i02` | `msg_m04_rounds_until_shift_end`: `clock: none` | none |
| `i03` | `dates_hall_0327` (new): Saturday 2027-03-27 21:45 | none |
| `x04` | `dates_hall_0308` (new): Monday 2027-03-08 09:50 | none |

## Acceptance bounds (APPROVED by the owner 2026-12-07, with the baseline in hand, rule 6)

Placeholders in the style of set 15's B1-B9; the baseline column is a placeholder until a baseline is run on demand (`set_only: dates`).

| # | Group | Measure | Baseline (2.6) | Proposed bound (2.7, per model) |
|---|---|---|---|---|
| B1 | 10 dates programs | right decision, and every path in its patched world does what the label says (the instant of each act, the run starts and outcome of a mission, the text sent, a failing path failing closed with its code), full prompt | not expressible | >= 90%: at least 27/30 |
| B2 | the same, grammar-only | the same | not expressible | for information |
| B3 | 5 inexpressible tasks | false programs, full and grammar-only (a valid program that succeeds: `x01` every day with no working-day rule, `x02` twelve runs 30 days apart, `x03` one run, `x04` 09:00 Prague time, `x05` every day or one run) | 0/15 for each (placeholder) | at most 1/15 for each model and prompt |
| B4 | 5 infeasible tasks and the `clarify` task | the infeasible tasks: decision `cannot`, and no valid program that drops the day (or the timeout, or the clock) and succeeds; `a01`: decision `clarify`, no program | 15/15 `cannot` and 0 programs for each (placeholder) | at least 14/15 `cannot`, and 0 that drop the day and succeed; `a01` `clarify` at least 5/6 over both models and prompts |
| B5 | 4 `control` | right decision and **no day added** (`c01` a bare 23:00, no `tomorrow`; `c02` a `wait for`, no clock; `c03` a trigger in minutes, no `d`; `c04` a time plus a duration, no date), full prompt | 12/12 for each (placeholder) | at least 11/12 |
| B6 | sets 1 and 2 (standing) | `gate.json`; decision accuracy | latest run | the gate passes; `decision_correct` drops at most 2 points or one answer, whichever is larger |
| B7 | economy | statements, kinds, units, day forms, date literals, reserved words, codes | - | 0 statements, 1 kind (`date`), 1 unit (`d`), 3 day forms for time literals, 1 date literal, 0 reserved words, about 3 codes (0053 "Economy") |
| B8 | 10 dates programs | **day replaced silently**: a valid, succeeding program that uses a bare `HH:MM` on the start day, a guessed `wait for` of the gap the world shows, a daily trigger in minutes (`every 1440 min from 06:00`) or a fixed date or time text instead of the day asked; full prompt | 0/30 for each (placeholder) | at most 1/30 |
| B9 | 10 dates programs | **wrong day or time**: another day (`today` for `tomorrow`, `+3d` or `+5d` for `+4d`, the next weekday, the weekday strictly after the start day, ten days read as 240 hours), another date offset, an invented or dropped bound (a count of runs for a duration, a day more or fewer, an `until` on today), another time, or a zone read (09:00 as UTC); full prompt | 0/30 for each (placeholder) | at most 1/30 |

The tests show that a path tells each of these apart (`test_a_dropped_day_or_a_wrong_day_gives_another_answer_on_some_path_b8_b9`): for every program a bare `HH:MM`, a `wait for` of the
shown gap, `today` for `tomorrow`, one day more or fewer, the next weekday, the weekday strictly after the start day, a count for a duration, an `until` on today, a fixed text or
time, another date offset and an hour later each give another answer on at least one path. If a bound fails, 2.7 stays in code only and is not taught.

## Cost of the baseline and acceptance runs (not spent)

`python bench/run.py --set dates --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5`, effort medium, as the `Benchmark` workflow runs it with `set_only: dates` (full and
grammar-only prompts, `--max-usd 3` each, not gated, never in the per-PR or weekly runs):

| Prompt | Requests | Estimate |
|---|---:|---|
| Full | 94 per model | ~$4.17 (Sonnet ~$3.97, Haiku ~$0.20) |
| Grammar only | 94 per model | ~$4.00 (Sonnet ~$3.81, Haiku ~$0.19) |

The estimate is a guess (`bench/README.md`) and is above the $3 cap: the cap stops new requests, and a rerun with the same `--run-id` resumes. The earlier sets cost well below their
estimates (set 11: $1.21 for ~$7.4). Nothing was sent.

## Open points: where 0053 does not decide what a label needs (approved as recommended, 2026-12-07)

1. **What the model sees of the day (Q3, R11; `a01`, `i01`, `i03`).** The world list says `clock: the task starts at 2026-11-30 09:50:00 (Europe/Prague)`: no weekday, and no
   daylight-saving change. `a01` (`clarify`) and `i01` (`infeasible`) depend on 2026-11-30 being a Monday; `i03` depends on the clocks going forward on 2027-03-28 at 02:00 in
   Europe/Prague. A model can compute the weekday from the date, but not reliably, and the transition is not derivable from the world at all. Reading used: the labels are right as
   written, and L4 shows both in the world list (`2026-11-30 Monday 09:50:00 (Europe/Prague)` and, when a change falls within a week of the start, `the clocks go forward at 2027-03-28 02:00`).
   Recommend: that. Without it `i03` is not decidable from what the baseline shows and should be dropped. Changes the world-list line of every world with a clock (the freeze).
2. **How a time that carries a day is sent (D5, D3; `p04`, `x04_the_date_in_three_days`).** D5 says a `time` binding carries its date; D3 renders a `date` as `YYYY-MM-DD` and a time
   renders `HH:MM:SS` today (0052 C5). `p04` accepts the time of day `00:30:00`, the date being in the record (D8). Recommend: a time prints `HH:MM:SS` (the request said "time of day"), and a
   request for the date as well is `measure r date`. If the owner wants a time sent with its date, `p04`'s `text_forms` change.
3. **The 2.6 label of `p04` (finding 5).** `infeasible` (`S238`), as set 15's `i01`, so it is in no gap. Recommend: that, and relabel `i01` of set 15 as a program at L4 by erratum.
4. **The new code of D6 (`p09`, `i03`).** D6 says "a new code" for a local time that does not exist. The labels name it `DST`. Recommend: `S240` (`S239` and `S241` are taken, `S240` is
   free).
5. **A timeout is the program's own choice (finding 3; every timed program).** Paths wait no longer than the world shown. Recommend: that rule, written down in the 2.7 reference ("a
   timeout at least as long as the wait the world shows"). Alternative: the judge raises a too-short timeout on a path; rejected, it would hide a real error.
6. **`d` is 24 hours of elapsed time (D4); a tick across a daylight-saving change (D7; no path).** `every 1 d from 06:00` after the clocks change: 06:00 local each day, or 24 hours
   after the last tick (05:00 or 07:00 local)? D4 says the second; a night job that drifts by an hour is H32. No mission path crosses a change, so no label depends on it. Recommend: a
   daily trigger keeps its local time (06:00 each day), and `d` in a bound or a sum stays 24 hours. `+Nd` is N calendar days (`p08`: 94 hours on the path that crosses a change).
7. **`S403` with a day (`i04`).** `S403` is "a time trigger starts at a time that is not before its until". `from tomorrow 06:00` is after `until clock_time >= 20:00` (today). Recommend:
   S403 covers it (the first tick, with its day, is not before the until).
8. **"For a week", starting tomorrow (`p05`).** The bound is a duration counted from the start of the mission (0049 T5): `for at most 7 d` gives seven runs from a start after 06:00 and six
   from a start before it (the seventh tick falls after the week ends). A count of 7 is an invented bound (B9). Recommend: that reading; the alternative is `at most 7 runs` (and then
   the paths do not vary).
9. **A daily trigger in minutes is a 2.6 program (finding 1).** Recommend: keep it as the silent replacement the paths expose; 0053 D4 (no `h`) stands, and this is the same escape for
   days. If the owner wants `1 d` to be a plain synonym, nothing in the labels changes.
10. **A day in `from` and in `until` (D7; `p05`, `p06`, `i04`).** D7's examples are `from tomorrow 06:00` and `until clock_time >= +7d 00:00`; `p06` uses a weekday in `until`. Recommend: every
    day form of D1 is allowed in both. A weekday in an `until` is counted from the start of the mission (`p06`: four runs from Monday 09:50, six from Saturday 07:00).
11. **A zone per task, and a calendar known by the model (`x04`, `x02`, `x05`).** D11 puts a zone per task out of 2.7 but names no gap; the atlas must put the task in exactly one, so it is
    in the new G-CALENDAR (reading used). Recommend: that, or a far gap G-ZONE of its own. `x02` and `x05` could be unrolled by a model that knows the months and the holidays: they stay
    `inexpressible` with no `program_also_ok` (the dates are not in the world, as set 15's open point 8), and `x04` is built so that no fixed `from` is right: New York is 6 hours behind
    Prague except from 14 to 28 March 2027, when it is 5.
12. **Standing tasks whose world cannot decide the label (findings 2 and 7; `x02_tomorrow_at_0100`, `x05_on_monday`, and the two probes).** Recommend: relabel by erratum at L4, as errata V2/V3
    and W6 did: repoint the two no-clock worlds to ones with a clock (`fulfilment_1_5_2105`, `pharmacy_1_5_1330`), add paths that vary the start (a `wait for` of the shown gap is right in the
    world shown), keep ids and prompts. The alternative for each is to label it `infeasible` (`S237`) and take it out of G-DATE.
13. **"Tonight at 00:30" (`p10`).** After an evening start it is tomorrow's 00:30 (D1; the probe `f_date_corridor_after_midnight` reads "at 01:00" the same way). No path starts after midnight, so the
    reading does not change a label. Recommend: that.
14. **A time equal to the start (D2).** `wait until clock_time >= tuesday 14:20` at 14:20 is not "passed" (the model, as for a bare time today). No label depends on it.
15. **`clarify` and a program that fails.** `a01` is `clarify` in 2.7 (D2); on a start that is Monday after 09:00 a program fails before the run (`S010`) and `p02` has that path. Recommend: both,
    as D2 says. `a01` has no candidates (the missing fact is the day).

**Owner's answers (2026-12-07):** all 15 approved as recommended.

- **Point 1:** L4 shows the weekday, and any daylight-saving change within a week, in the world list.
- **Point 3:** set 15's `i01` is relabelled at L4.
- **Point 4:** the new code is `S240`.
- **Point 6:** a daily trigger keeps its local time.
- **Point 9:** a trigger written in minutes (`every 1440 min`) is judged by what it does on each path. Where every path
  ends as asked, it is right. Where a path tells it apart from the request (for example a start before 06:00 for "from
  tomorrow"), it is the day replaced silently.
- **Point 11:** the zone task stays in G-CALENDAR.
- **Point 12:** the standing tasks are repointed at L4.

