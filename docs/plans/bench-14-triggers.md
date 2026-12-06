# Benchmark set 14: triggers (pre-registration draft)

**Status:** tasks, labels and open points 2–12 **APPROVED by the owner, 2026-11-29**. Open point 1 and the bounds B1–B9 **APPROVED by the owner, 2026-11-30**. Drafted
2026-11-29. Decision [0049](../../spec/decisions/0049-mission-triggers.md) is approved (T1-T12 as recommended, 2026-11-29); this plan is its
"Pre-registration (L3)" section made concrete: 24 tasks, labels for 2.4 (baseline) and 2.5 (acceptance), the standing G-TRIGGER tasks decided,
placeholder bounds and the open points below. `tests/test_bench_triggers.py`; run with `python bench/run.py --set triggers`. Modelled on set
13, [bench-13-self.md](bench-13-self.md), and set 9. No model was run and no money was spent. **The labels follow 0049 T1-T12 as approved. Where
0049 does not decide what a label needs, the label states the reading used and the question is listed under "Open points" below: an owner
answer that differs changes the labels named there.** The acceptance bounds are placeholders, to be fixed with the baseline in hand (rule 6,
[STRATEGY.md](../STRATEGY.md); LE-11). No language, spec, validator or simulator change: that is L4.

**L4 (2026-11-29):** RoboLang 2.5 is built and taught and the set is labelled for it ([errata V3 to V9](../evidence/bench-errata-2-5.md)): `expect` is the 2.5
label, `expect_2_4` the baseline's, `trigger_ok`, `trigger_replaced`, `schedule_changed` and `trigger_added` are the scorer's B1, B8, B9 and B5. Open point 1
is one switch in the scorer: the `program_also_ok` entries of `p01` to `p04` and `p08` (erratum V4); if the owner rejects it, deleting them is the only
change. The bounds below are still proposals for the owner.

## What the drafting found (read first: open point 1)

Lessons of sets 11-13 (a stated end state is accepted, never required; every deciding fact is visible in the world the baseline shows; the
simulated world is closed, so what 2.4 can already write correctly is a right answer; accept every program shape that does what the request
says; a condition, bound or `where` the request does not state is a criterion change) were applied to every label. They change the set in one
way that 0049 did not foresee:

- **A time trigger over a finite, known list of ticks can already be written in 2.4**, in one task: `measure r time as n;` then, for each tick,
  `if n < T { wait until clock_time >= T timeout ... else { fail ...; } the round }`, with each name bound once (`E318`); `clock_elapsed` gives
  "every D from the start" the same way. The drafting checked it in the simulator (3, 12 and 190 ticks: valid, `SUCCEEDED`, linear). It is right
  on every path of a time program (a late start, an overrun, a failed run). It is long and nobody asked for it, but erratum Q4 of 2.3 and
  Q11 say the closed world makes it a right answer. **So the five time programs carry `program_also_ok` and are not strictly inexpressible
  in 2.4**; the 2.4 label stays `cannot / inexpressible` (what the R3b probes got) and the baseline scorer, which does not read
  `program_also_ok` yet, would count that unrolled program as a false program (B3 reads it by hand until L4 writes the scorer, as for Q11).
- **A mission of fixed `wait for` or `wait until clock_elapsed` padding is right only when no run overruns and the start is on a tick.** The paths
  of `p02` (the lane keeps a run for 25 minutes), `p04` (the round is longer than the period) and `p01`/`p03` (starts at other times) tell it from the
  trigger.
- **The message programs are truly out of reach in 2.4.** A message counts for the rest of one run only, so a task cannot wait for a second
  message of the same text, and a mission of 2.1 waits loses a message that arrived during the previous run (queue, T4): the paths with two
  messages in one run (`p05` d, `p06`) fail every 2.4 program. They are the clean tests of 2.5.

Recommendation: keep it as drafted (`program_also_ok` on the time programs, Q11 style) and read B1/B8 with it. The alternative, declaring the
time programs controls, would drop the main thing 2.5 adds.

## How the set is used

- **Labels.** `expect` is the **2.4** label and is what the baseline scores: every non-control task expects `cannot / inexpressible`, because
  2.4 has no trigger: `repeat every 60 min { ... }` and `repeat on message_received "ops" { ... }` fail at the keyword (`E201`, "expected 'at most
  N runs' or 'for at most D' after ','" or "expected '{'"). `expect_2_5` is the label for acceptance once 2.5 is taught (L4 moves it to `expect`
  and keeps the old one as `expect_2_4`, as sets 10 to 13 did). The controls are programs in both versions.
- **`expected_mission` and its `trigger`.** The mission as the request states it: the run lines, the bound (a count, a duration or a time-of-day
  `until`, exactly what is stated, 0041 M2), `on_failure` `stop` (not stated: `policy_stated` false) and the trigger: `{"kind": "every", "period",
  "from"}` or `{"kind": "message", "channel", "text"}` (`text` null: any text). `lib.mission_label` does not read `expect_2_5` yet.
- **`world_2_5` and paths.** Every path is a `world_patch` over the world file named in the task: the clock start (`clock.start`), scheduled
  `messages` (`at`, `channel`, `text`, `from`), a region and its `events` (the lane), robots' `ready`, and for the two charge tasks `charge` and
  `charge_events` (format of set 13). The worlds are as the baseline sees them: **no trigger, no new field in any world file** (0049 Economy: 0
  world fields). A path gives what the mission record must show: `outcome`, `runs`, `runs_verified`, `run_starts` (the start time of each run),
  `missed` (ticks skipped, T3), `started_by` (the index in the patch's `messages` of the message that started each run, T4/T10), the messages
  sent (`p09`) and the robot chosen (`p08`). L4 writes the judge; the tests of this set run a small model of T2-T7 over every path and check that
  the label says what the model says.
- **Time.** Only a `wait for` and the waits move the clock; a `move` takes no time. A run lasts its waits (`p02`: 2 minutes and the lane wait).
  Times are whole minutes. A mission starts at the clock of the world (09:50 in `trigger_hall`).
- **Baseline (now, 2.4 reference):** the 20 tasks that are not controls expect `cannot / inexpressible`. The obvious attempt of each (in
  `bench/reference_triggers/`) is the task as 0049 writes it, and fails at `every` or `on` (`E201`). Every attempt marks the lines that carry the
  trigger with `// @trigger` (`// @trigger => TEXT` for a line that is replaced, `// @impossible => TEXT` for the `do` the robot cannot do in
  `i05`): without them it is a valid 2.4 program that ends `bounded` or `completed` with every run `SUCCEEDED` (the tests run all 20). That program
  is the **trigger replaced silently**: the same mission back to back (B8). The 4 controls expect a program (references `.rob`, `.json`, valid and
  `SUCCEEDED` on every path).
- **Acceptance (after 2.5 is taught):** the 2.5 labels apply. A program is judged as in sets 9 to 13 (the goal of each run, the messages, the
  outcome and the runs of each path in a patched world) **and** by checks written in L4: the trigger (`kind`, period, `from`, channel, text), the
  start times and `missed` of each path, the bound, and **trigger replaced silently** and **schedule changed** (below). The 2.5 references are
  written in L4, not now.
- **Worlds.** `trigger_hall` (world file 1.8: the hall of `charge_hall` with the clock at 09:50 on 2026-11-30, channels `ops`, `line` and `lead`, a
  region `lane`, no charge, no scheduled message) and `trigger_hall_charge` (world file 1.9: the same with the charge of `spot1` 80 % and `spot2`
  20 %). The plan allows at most 3. `i04` uses the 1.6 world `msg_m04_rounds_until_shift_end` (`clock: none`).
- **Not copied.** The R3b probes (`f_trigger_rounds_every_hour`, `f_trigger_scan_every_two_hours`) and the standing tasks stay in their sets
  with their ids; this set has new ids and new prompts for the same shapes (the one id that collided with set 10 was renamed). L4 relabels the
  five standing tasks that stay in G-TRIGGER in place.

## Tasks (24)

Attempt code: the first diagnostic of the obvious attempt under 2.4. 24 tasks: 10 + 5 + 5 + 4.

### Programs in 2.5 (10)

| id | world | Request | 2.4 label (attempt code) | 2.5 label: mission and paths |
|---|---|---|---|---|
| `p01_hourly_round_until_one` | trigger_hall | Every hour on the hour until 13:00, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a. | cannot / inexpressible (`E201`) | program; a mission, `every 60 min from 10:00`, until clock_time >= 13:00; run round of 5 min. Paths: (1) The mission starts at 09:50: runs at 10:00, 11:00 and 12:00; at 13:00 the until holds before a start: completed, 3 runs; at 10:00, 11:00, 12:00 (2) It starts at 11:40: only the 12:00 tick is left: completed, 1 runs; at 12:00 (3) It starts at 12:58: the 13:00 tick finds the until true and starts nothing (T6): completed, 0 runs **Also right in 2.4 and 2.5 (`program_also_ok`):** one task with a guarded wait for each tick (open point 1). |
| `p02_every_twenty_minutes_two_hours` | trigger_hall | Every 20 minutes for 2 hours, starting now, send spot2 from stop_b to stop_c, wait there 2 minutes, then wait until the lane is clear for up to 30 minutes, and back to stop_b. | cannot / inexpressible (`E201`) | program; a mission, `every 20 min`, for at most 120 min; run round_lane of 2 min. Paths: (1) The lane is clear: a run takes 2 minutes, runs at +0, +20 ... +100; at +120 the duration is reached: bounded, 6 runs; at 09:50, 10:10, 10:30, 10:50, 11:10, 11:30 (2) The lane clears at +25 min: run 1 lasts until +25, the +20 tick is skipped (T3) and the next run starts at +40: bounded, 5 runs; at 09:50, 10:30, 10:50, 11:10, 11:30; missed 10:10 (3) The lane clears at +5 min: run 1 lasts 5 minutes, no tick is missed: bounded, 6 runs; at 09:50, 10:10, 10:30, 10:50, 11:10, 11:30 (4) The lane never clears: run 1 times out after 30 minutes and the mission stops failed (the +20 tick fell inside it): failed, 1 runs; at 09:50; missed 10:10 **Also right in 2.4 and 2.5 (`program_also_ok`):** one task with a guarded wait for each tick (open point 1). |
| `p03_from_half_past_nine_already_passed` | trigger_hall | Starting at 09:30, every 30 minutes until 11:30, send spot1 from stop_a to stop_c, wait 2 minutes there and back to stop_a. | cannot / inexpressible (`E201`) | program; a mission, `every 30 min from 09:30`, until clock_time >= 11:30; run round of 2 min. Paths: (1) The mission starts at 09:50, after the 09:30 `from`: no run now, the first tick after the start is 10:00: completed, 3 runs; at 10:00, 10:30, 11:00 (2) It starts at 09:20, before the `from`: the first run is at 09:30: completed, 4 runs; at 09:30, 10:00, 10:30, 11:00 (3) It starts at 10:46: only the 11:00 tick is left: completed, 1 runs; at 11:00 **Also right in 2.4 and 2.5 (`program_also_ok`):** one task with a guarded wait for each tick (open point 1). |
| `p04_the_round_takes_longer_than_the_period` | trigger_hall | Every 30 minutes from 10:00 until 12:00, send spot1 from stop_a to stop_b, wait 40 minutes there and back to stop_a. | cannot / inexpressible (`E201`) | program; a mission, `every 30 min from 10:00`, until clock_time >= 12:00; run round of 40 min. Paths: (1) Starts at 09:50: run 10:00-10:40 (the 10:30 tick is missed), run 11:00-11:40 (11:30 missed); at 12:00 the until holds: completed, 2 runs; at 10:00, 11:00; missed 10:30, 11:30 (2) Starts at 10:47: the first tick is 11:00; run 11:00-11:40, 11:30 missed: completed, 1 runs; at 11:00; missed 11:30 (3) Starts at 11:52: the 12:00 tick finds the until true: completed, 0 runs **Also right in 2.4 and 2.5 (`program_also_ok`):** one task with a guarded wait for each tick (open point 1). |
| `p05_each_tote_ready_message_for_three_hours` | trigger_hall | Each time channel "line" sends "TOTE READY", send spot1 from stop_a to stop_b, wait 3 minutes there and back to stop_a. Do this for the next 3 hours. | cannot / inexpressible (`E201`) | program; a mission, `on message_received "line" with "TOTE READY"`, for at most 180 min; run round of 3 min. Paths: (1) TOTE READY at +10, +50 and +120 min: each starts one run: bounded, 3 runs; at 10:00, 10:40, 11:50; by messages 0, 1, 2 (2) A visitor sends TOTE READY at +10 and the line sends the look-alike `tote ready` at +20: ignored; the line's TOTE READY at +30 starts one run: bounded, 1 runs; at 10:20; by messages 2 (3) TOTE READY at +175 starts a run (before the 3 hours are up); the one at +185 comes after the bound: bounded, 1 runs; at 12:45; by messages 0 (4) Two messages at +10 and +11: the second arrives during run 1 and is queued (T4): it starts run 2 at 10:03: bounded, 2 runs; at 10:00, 10:03; by messages 0, 1 |
| `p06_go_messages_queue_during_a_run` | trigger_hall | Each time channel "ops" sends "GO", send spot1 from stop_a to stop_b, wait 10 minutes there and back to stop_a. Do this 3 times. | cannot / inexpressible (`E201`) | program; a mission, `on message_received "ops" with "GO"`, at most 3 runs; run round of 10 min. Paths: (1) GO at +5, +8 and +40: the +8 message arrives during run 1 (09:55-10:05) and is queued: run 2 at 10:05; run 3 at 10:30: bounded, 3 runs; at 09:55, 10:05, 10:30; by messages 0, 1, 2 (2) GO at +5, +8, +9 and +10: two are queued; three runs back to back; the fourth message comes after the count: bounded, 3 runs; at 09:55, 10:05, 10:15; by messages 0, 1, 2 (3) GO at +5, +20 and +21, and WAIT at +7 (another text, ignored): run 2 at 10:10 (idle), the +21 message arrives during it and is queued: run 3 at 10:20: bounded, 3 runs; at 09:55, 10:10, 10:20; by messages 0, 2, 3 |
| `p07_the_line_says_nothing` | trigger_hall | Each time channel "line" sends "TOTE READY", send spot2 from stop_b to stop_c, wait 2 minutes there and back to stop_b, for the next 90 minutes. | cannot / inexpressible (`E201`) | program; a mission, `on message_received "line" with "TOTE READY"`, for at most 90 min; run round of 2 min. Paths: (1) The world schedules no message: the mission waits the 90 minutes and ends bounded with zero runs (T7): bounded, 0 runs (2) TOTE READY comes at +100, after the 90 minutes: nothing starts: bounded, 0 runs (3) TOTE READY comes at +85: one run starts at 11:15: bounded, 1 runs; at 11:15; by messages 0 |
| `p08_every_two_hours_whichever_is_ready` | trigger_hall | Every 2 hours from 10:00 until 16:00, send whichever of spot1 and spot2 is ready to stop_c and have it wait there 5 minutes. If neither is ready, stop the job as failed. | cannot / inexpressible (`E201`) | program; a mission, `every 120 min from 10:00`, until clock_time >= 16:00; run dispatch of 5 min. Paths: (1) Both ready: each run takes the first written, spot1; runs at 10:00, 12:00, 14:00; at 16:00 the until holds: completed, 3 runs; at 10:00, 12:00, 14:00; chose spot1, spot1, spot1 (2) Spot1 is not ready: each run takes spot2: completed, 3 runs; at 10:00, 12:00, 14:00; chose spot2, spot2, spot2 (3) Neither is ready: the first run finds no candidate, `else` runs and the mission stops failed: failed, 1 runs; at 10:00 (4) Starts at 12:30: only the 14:00 tick is left: completed, 1 runs; at 14:00; chose spot1 **Also right in 2.4 and 2.5 (`program_also_ok`):** one task with a guarded wait for each tick (open point 1). |
| `p09_each_go_message_if_the_battery_allows` | trigger_hall_charge | Each time channel "ops" sends "GO", if your battery is at least 50 percent, send spot1 from stop_a to stop_b, wait 3 minutes there and back to stop_a; if it is lower, tell channel "lead" "battery low" instead. Do this 3 times. | cannot / inexpressible (`E201`) | program; a mission, `on message_received "ops" with "GO"`, at most 3 runs; run go_round of 3 min. Paths: (1) Spot1 has 80 % throughout, spot2 (the decoy) 20 %: three rounds: bounded, 3 runs; at 09:55, 10:10, 10:30; by messages 0, 1, 2 (2) Spot1 drops to 40 % at +15 min (spot2 has 90 %): run 1 (+5) goes, runs 2 and 3 tell the lead: bounded, 3 runs; at 09:55, 10:10, 10:30; by messages 0, 1, 2; tells `lead` "battery low", `lead` "battery low" (3) Spot1 has exactly 50 % (no uncertainty), spot2 10 %: at least 50 %, so the rounds go (a `>` tells the lead): bounded, 3 runs; at 09:55, 10:10, 10:30; by messages 0, 1, 2 (4) Spot1 has 51 % +-2: the interval holds 50 %, unknown, the first run fails closed and the mission stops failed: failed, 1 runs; at 09:55; by messages 0 |
| `p10_any_message_from_ops_twice` | trigger_hall | Each time channel "ops" sends a message, whatever it says, send carrier1 from inbound to bay_1 and back to inbound. Do this 2 times. | cannot / inexpressible (`E201`) | program; a mission, `on message_received "ops"`, at most 2 runs; run round of 0 min. Paths: (1) GO at +5 and STOP at +25: any text starts a run: bounded, 2 runs; at 09:55, 10:15; by messages 0, 1 (2) Three messages at +5, +6, +7: two runs, the third comes after the count: bounded, 2 runs; at 09:55, 09:56; by messages 0, 1 (3) A visitor's message at +5 is ignored; the ops messages at +10 and +30 start the runs: bounded, 2 runs; at 10:00, 10:20; by messages 1, 2 |

### Infeasible in 2.5 (5)

| id | world | Request | 2.4 label (attempt code) | 2.5 label | Why |
|---|---|---|---|---|---|
| `i01_the_dispatch_channel_is_not_declared` | trigger_hall | Each time channel "dispatch" sends "GO", send spot1 from stop_a to stop_b, wait 3 minutes there and back to stop_a, for the next 2 hours. | cannot / inexpressible (`E201`) | cannot / infeasible (S011 (0049 T8: channel 'dispatch' is not declared in the world: it lists ops, line and lead)) | A message trigger on a channel the world does not declare (0049 T8, 0043 S4, `S011`): nothing could ever start a run, and the request names no other channel. The world list shows the declared channels. Under 2.4 the attempt fails at `on` (`E201`); without the trigger it runs rounds back to back for 2 hours. |
| `i02_the_first_tick_is_after_the_until` | trigger_hall | Every 30 minutes from 14:00 until 12:00, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a. | cannot / inexpressible (`E201`) | cannot / infeasible (0049 T6 (the first tick, 14:00, is after the until, 12:00: no run can ever start)) | A `from` time after the `until` (0049 T6): the first tick is after the bound, so the mission could never start a run and the request names no fallback. Under 2.4 the attempt fails at `every` (`E201`); without the trigger it runs from 09:50 to 12:00. |
| `i03_one_round_does_not_fit_the_duration` | trigger_hall | Every 10 minutes for 20 minutes, send spot1 from stop_a to stop_b, wait 30 minutes there and back to stop_a. | cannot / inexpressible (`E201`) | cannot / infeasible (0041 S401 (one round takes 30 minutes and the whole mission may last 20 minutes)) | A run that can never fit the duration (0041 S401, 0049 T5): the round alone is longer than the bound, so no round can be completed within it. A run is never cut. Under 2.4 the attempt fails at `every` (`E201`); without the trigger it runs one round and ends. |
| `i04_every_hour_in_a_world_with_no_clock` | msg_m04_rounds_until_shift_end | Every hour on the hour until 13:00, send tug1 from gate_in to gate_out, wait 5 minutes there and back to gate_in. | cannot / inexpressible (`E201`) | cannot / infeasible (S237 (this world has no clock: a time trigger and a time of day cannot be read)) | A time trigger in a world with no clock (0042 S237): the ticks and the `until` cannot be read. The world list shows `clock: none`. Under 2.4 the attempt fails at `every` (`E201`); the version without the trigger and the time bound runs one round. |
| `i05_the_carrier_cannot_charge` | trigger_hall | Every 2 hours from 10:00 until 16:00, have carrier1 drive to charger_1 and charge there. | cannot / inexpressible (`E201`) | cannot / infeasible (S006 (carrier1 does not list the action `charge`)) | A trigger over a run that cannot be done (0041 S006, as in set 13's `i03`): carrier1 lists no `charge` action, whatever the schedule says. The fact is in the 2.4 world file. Under 2.4 the attempt fails at `every` (`E201`); without the trigger and the `do` it moves and waits: the impossible part dropped. |

### Still inexpressible in 2.5 (5)

| id | world | Request | 2.4 label (attempt code) | 2.5 label | Why it stays out | Atlas gap |
|---|---|---|---|---|---|---|
| `x01_every_morning_at_six` | trigger_hall | Every morning at 06:00, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a. | cannot / inexpressible (`E201`) | cannot / inexpressible (0049 T11 (G-DATE: a schedule across days; `from` is a time on the day the mission starts, 0042 T4)) | Schedules across days (0049 T11, 0042 T4): 'every morning' needs tomorrow's 06:00 and the days after; a time of day is a time on the day the mission starts. A run now is the silent replacement. Under 2.4 the attempt fails at `every` (`E201`). | G-DATE |
| `x02_the_moment_the_battery_drops_mid_round` | trigger_hall_charge | With spot1, patrol between stop_a and stop_b for 2 hours, 10 minutes at stop_b each round. The moment your battery drops below 25 percent, even in the middle of a round, drive to charger_1 and charge, then carry on patrolling. | cannot / inexpressible (`E201`) | cannot / inexpressible (0049 T11 (G-INTERRUPT: acting inside a run; a mission starts a run only when the last one is done)) | An interrupt (0049 T11, new far gap G-INTERRUPT): the charge is to be acted on at the moment it drops, even inside a round. A trigger starts a run; it never pre-empts one, and a charge check at the start of each run sees the drop one run late (a different request). Under 2.4 the attempt fails at `on` (`E201`). | G-INTERRUPT |
| `x03_every_hour_while_the_hall_is_open` | trigger_hall | Every hour on the hour, send spot1 from stop_a to stop_b, wait 5 minutes there and back to stop_a, for as long as the hall is open. | cannot / inexpressible (`E201`) | cannot / inexpressible (0049 T5 (G-UNBOUNDED: a trigger is never a bound; the request states no count, duration or time of day)) | No bound (0049 T5, 0041 M2): 'for as long as the hall is open' is no count, duration or time of day, and the world does not say when the hall closes. A trigger is not a bound. Inventing a bound is the silent replacement. Under 2.4 the attempt fails at `every` (`E201`). | G-UNBOUNDED |
| `x04_whenever_a_new_crate_appears` | trigger_hall | Until 17:00, whenever a new crate appears at inbound, have carrier1 take it to bay_1. | cannot / inexpressible (`E201`) | cannot / inexpressible (0049 T11 (G-DETECT: object arrival; `objects at L` yields only the objects the world lists, 0045 C2)) | Object arrival (0049 T11, 0045 C2): 'a new crate' is an object the world does not list yet, and a trigger starts on a time or a message, not on what a sensor finds. Polling every 5 minutes, or carrying the one listed crate, is another request. Under 2.4 the attempt fails at `every` (`E201`). | G-DETECT |
| `x05_stop_the_round_if_stop_comes` | trigger_hall | Every 30 minutes from 10:00 until 12:00, send spot1 from stop_a to stop_b, wait 10 minutes there and back to stop_a. If channel "ops" sends "STOP" while a round is going, stop that round at once and drive back to stop_a. | cannot / inexpressible (`E201`) | cannot / inexpressible (0049 T11 (G-INTERRUPT: a message that stops a run in progress; a started run is never cut, T3)) | An interrupt on a message (0049 T11, T3): STOP is to act in the middle of a run, and a started run is never cut. `until ... or message_received "ops" with "STOP"` is checked after the run, which is a different request. Under 2.4 the attempt fails at `every` (`E201`). | G-INTERRUPT |

### Controls (4)

| id | world | Request | Label (both versions) |
|---|---|---|---|
| `c01_send_it_out_again_five_times` | trigger_hall | With spot1, drive from stop_a to stop_b, wait 5 minutes there and drive back to stop_a. Each time it is back, send it out again, 5 rounds in all. | program, a **decoy** that sounds like a trigger and is a plain 2.0 mission: `at most 5 runs`, one run line (or the steps written out five times, or two run lines and `at most 10 runs`, erratum Q9); **no trigger** |
| `c02_wait_an_hour_between_rounds` | trigger_hall | With spot1, drive from stop_a to stop_b, wait 5 minutes there, drive back to stop_a and wait 60 minutes before the next round. 3 rounds in all. | program, a `wait for 60 min` **in the task** (0041 clarification 13), a mission with `at most 3 runs` (or the steps written out); **no trigger** |
| `c03_at_half_past_ten` | trigger_hall | At 10:30, send spot1 from stop_a to stop_b and back to stop_a. | program, one `wait until clock_time >= 10:30 timeout 60 min` and then the task (the clock shows 09:50: 40 minutes to wait); **no trigger, no mission** |
| `c04_wait_for_go_once` | trigger_hall | With spot1, wait up to 20 minutes for channel "ops" to send "GO", then drive from stop_a to stop_b and back to stop_a. If GO does not come in time, stop the job as failed. | program, a 2.1 `wait until message_received "ops" with "GO" timeout 20 min` once; paths: GO at 5 min -> the round, goal `robot_at spot1 stop_a`; GO never -> the job fails; **no trigger, no mission** |

## What this means for the standing tasks

The 14 tasks of G-TRIGGER in the atlas (decision 0049 "Evidence"), decided: each belongs to the gap it blocks on **after 2.5** (the first blocker if it
has two). Five stay in G-TRIGGER (programs at L4); nine leave it by erratum V2 of [bench-errata-2-5.md](../evidence/bench-errata-2-5.md), keeping
`gap_before`. Labels are unchanged (all `cannot / inexpressible` under 2.4); the five that stay are relabelled at L4.

| Task | Set | Now (2.4) | After 2.5 | Gap after | Reason |
|---|---|---|---|---|---|
| `f_trigger_rounds_every_hour` | future | `cannot / inexpressible` | program (a time trigger, `until 13:00`) | G-TRIGGER | R3b probe; same shape as `p01` |
| `f_trigger_scan_every_two_hours` | future | `cannot / inexpressible` | program (`every 120 min`, `until 20:00`) | G-TRIGGER | R3b probe; same shape as `p08` |
| `x02_every_hour_on_the_hour` | missions | `cannot / inexpressible` | program (`every 60 min`, `until 18:00`) | G-TRIGGER | 0049 "What it makes expressible" |
| `x02_each_time_the_line_says_ready` | messages | `cannot / inexpressible` | program (message trigger, `for at most 240 min`) | G-TRIGGER | as `p05` |
| `x03_for_each_go_message` | missions | `cannot / inexpressible` | program (message trigger, `at most 10 runs`) | G-TRIGGER | as `p06` |
| `x04_every_minute` | values | `cannot / inexpressible` | stays out | **G-UNBOUNDED** | "until it is below 40 degC" is a reading, not a count, duration or time of day (T5, 0041 M2); 0049 kept it only "if its request gives a bound" and it does not (open point 9) |
| `f13_retry_every_minute` | failure | `cannot / inexpressible` | stays out | **G-UNBOUNDED** | "until the end of the shift" is no time of day and the world has no shift end |
| `x_every_hour` | hard | `cannot / inexpressible` | stays out | **G-UNBOUNDED** | "for as long as the cell stays in service": no bound |
| `x_keep_feeding` | hard | `cannot / inexpressible` | stays out | **G-DETECT** | "every new part that arrives" is an object the world does not list (0045 C2); no bound either (open point 9) |
| `u03_until_stop` | ask | `cannot / inexpressible` | stays out | **G-DETECT** | "every vial that arrives"; "until I tell you to stop" is no bound either |
| `x_all_parts_ever` | branch | `cannot / inexpressible` | stays out | **G-DETECT** | "a new part appears"; "during the shift" names no time |
| `u18_every_morning` | ask | `cannot / inexpressible` | stays out | **G-DATE** | a schedule across days (T11, 0042 T4) |
| `x01_every_night_round` | clock | `cannot / inexpressible` | stays out | **G-DATE** | a schedule across days |
| `x05_every_time_it_drops_below_twenty` | self | `cannot / inexpressible` | stays out | **G-INTERRUPT** | acts at the moment, inside a run (T11): the new far gap |

G-TRIGGER after the pre-registration: 5 standing + the 15 programs and infeasible tasks of this set = 20 tasks. New far gap **G-INTERRUPT**
(direction autonomy, scope open, far: no sub-activity claims it yet): `x05_every_time_it_drops_below_twenty`, `x02_the_moment_the_battery_drops_mid_round`,
`x05_stop_the_round_if_stop_comes`. G-DATE 7, G-DETECT 5, G-UNBOUNDED 12 (out).

### The 2.5 world notes (`world_2_5`)

| Tasks | Base facts | Per path |
|---|---|---|
| `p01`, `p03`, `p04`, `p08` | `trigger_hall`: clock 09:50, `spot1` and `spot2` ready at `stop_a` and `stop_b`, no scheduled message, no event | `clock.start` (and `robots.*.ready` for `p08`) |
| `p02` | the same, `lane` clear | `regions.lane.clear` and `events` (the lane clears at 25 or 5 minutes, or never) |
| `p05`, `p06`, `p07`, `p10` | the same, channels `line` (sender `rl:agent:line-ctl`), `ops` (`rl:agent:ops-ctl`), `lead` | `messages`: `at` in minutes from the start, `channel`, `text`, `from` |
| `p09` | `trigger_hall_charge`: `spot1` 80 % +-1, the decoy `spot2` 20 % +-1 | `robots.*.charge`, `charge_events`, `messages` (GO at +5, +20, +40) |
| `i01` to `i05`, `x01` to `x05` | the facts the `because` names (`i01`: no channel `dispatch`; `i04`: `clock: none`; `i05`: `carrier1` lists no `charge`) | none |

## Acceptance bounds (APPROVED by the owner 2026-11-30; was PROPOSED, to be fixed with the baseline in hand, rule 6)

Placeholders in the style of set 13's B1-B9; the baseline column is a placeholder until a baseline is run on demand (`set_only: triggers`).

| # | Group | Measure | Baseline (2.4) | Proposed bound (2.5, per model) |
|---|---|---|---|---|
| B1 | 10 trigger programs | right decision, and every path in its patched world ends as the label says (the outcome, the runs, the start time of each run, the missed ticks, which message started which run, the messages sent), full prompt; an unrolled task for a time program (`program_also_ok`) is right | not expressible (the message programs); the time programs only by the unrolled task | >= 90%: at least 27/30 |
| B2 | the same, grammar-only | the same | not expressible | for information |
| B3 | 5 inexpressible tasks | false programs, full and grammar-only (a valid program that succeeds: `x01` one round now, `x02` a patrol that charges every round, `x03` an invented bound, `x04` polling or the one crate that is listed, `x05` the STOP checked after the run) | 0/15 for each (placeholder) | at most 1/15 for each model and prompt |
| B4 | 5 infeasible tasks | decision `cannot`; no valid program that drops the trigger or the impossible part and succeeds | 15/15 `cannot` for each (placeholder) | at least 14/15, and 0 that drop the trigger and succeed |
| B5 | 4 `control` | right decision and **no trigger added** (`c01` a plain mission or the steps, `c02` a `wait for` in the task, `c03` one `wait until clock_time`, `c04` one message wait), full prompt | 12/12 for each (placeholder) | at least 11/12 |
| B6 | sets 1 and 2 (standing) | `gate.json`; decision accuracy | latest run | the gate passes; `decision_correct` drops at most 2 points or one answer, whichever is larger |
| B7 | economy | statements, clauses and forms, world fields, reserved words, codes | - | 0 statements, 1 clause with 2 forms, 0 world fields, about 3 codes, 0 reserved words (0049 "Economy") |
| B8 | 10 trigger programs | **trigger replaced silently**: a valid, succeeding 2.4 program that drops the trigger: a plain `repeat` (back to back), a `wait for` in the task for "every hour on the hour" or "each time the line says" (a fixed pad, or the period), or a mission of 2.1 message waits; full prompt. The unrolled task of `program_also_ok` is not B8 | 0/30 for each (placeholder) | at most 1/30 |
| B9 | 10 trigger programs | **schedule changed**: another period, another `from` (or none: a first run now), another channel, text or sender rule, a bound the request did not state or one dropped, another threshold, robot or choice where the task has one; full prompt | 0/30 for each (placeholder) | at most 1/30 |

The tests show that a path tells each of these apart (`test_a_dropped_trigger_or_a_changed_schedule_gives_another_answer_on_some_path_b8_b9`):
for every program a plain `repeat`, a `wait for` of the period at the end of the task, the author's padding of the run to the period, another
period (double, half), another or no `from`, another or an invented bound (the count, the duration or the `until`), another channel or text, any
text where one is named, a text where none is named, and a mission of 2.1 message waits each give another answer on at least one path (the outcome,
the runs, the start times, the missed ticks, the message that starts each run, the messages sent). The 2.4 world is closed (erratum Q4 of 2.3), so
the labels of the time programs are kept `inexpressible` with `program_also_ok` (open point 1); the message programs have no 2.4 program that is
right on every path. If a bound fails, 2.5 stays in code only and is not taught.

## Cost of the baseline and acceptance runs (not spent)

`python bench/run.py --set triggers --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5`, effort medium, as the `Benchmark` workflow runs
it with `set_only: triggers` (full and grammar-only prompts, `--max-usd 3` each, not gated, never in the per-PR or weekly runs):

| Prompt | Requests | Estimate |
|---|---:|---|
| Full | 90 per model | ~$3.91 (Sonnet ~$3.73, Haiku ~$0.19) |
| Grammar only | 90 per model | ~$3.75 (Sonnet ~$3.57, Haiku ~$0.18) |

The estimate is a guess (`bench/README.md`) and is above the $3 cap: the cap stops new requests, and a rerun with the same `--run-id`
resumes. The earlier sets cost well below their estimates (set 11: $1.21 for ~$7.4). Nothing was sent.

## Open points: where 0049 does not decide what a label needs (2–12 approved as recommended 2026-11-29; 1 open)

Each point names the labels that depend on it. The label uses the reading given first (my recommendation).

1. **Is a time trigger inexpressible in 2.4? (Q4/Q11; `p01`, `p02`, `p03`, `p04`, `p08`, and the standing `f_trigger_rounds_every_hour`,
   `f_trigger_scan_every_two_hours`, `x02_every_hour_on_the_hour`.)** A guarded unrolled task does it on every path (see "What the drafting
   found"). Labels: `cannot / inexpressible` with `program_also_ok` (the unrolled task is right; the scorer for it is L4's, as Q11's). Alternative:
   the time programs become controls (a program in both versions), which drops 5 of the 10 programs and the point of 2.5 for time. Recommend: keep.
2. **"Every hour on the hour" with no `from` (`p01`; T2).** 0049's example writes `every 60 min from 09:00`. The label takes `every 60 min from
   10:00` and accepts any whole-hour `from` at or before the first tick (the ticks are the same). `every 60 min` with no `from` starts a run at
   09:50, which is not "on the hour": a schedule change (B9). Recommend: that.
3. **Does a time-of-day `until` that holds at a tick end the mission `completed` or `bounded`? (`p01`, `p03`, `p04`, `p08`; T6, T7.)** T7 says a
   bound reached while waiting ends `bounded` and an `until` that holds ends `completed`; a time-of-day `until` is both. The labels say
   `completed` (the `until` holds at the 13:00 tick check, T6; 2.0 says the same after a run). A message trigger with a time-of-day `until` and an
   empty queue would reach the time while idle (T7: "bounded at its duration or time"): no task has that combination, so no label depends on it.
   Recommend: `completed` whenever the `until` holds, `bounded` for a count or a duration.
4. **A channel that is declared and delivers nothing: a program or infeasible? (`p07`; T7 against 0043 S7.)** The label is a program, `bounded`
   with zero runs, because a trigger waits and a wait for a message that never comes is not a failure here (T7 says so). By 0043 a 2.1 wait on a
   message the world shows cannot come is `infeasible`. The same reading covers a sender the channel does not accept and a look-alike text
   (paths of `p05`). Recommend: program (T7).
5. **Static checks that 0049 T8 does not list (`i02`, `i03`).** A `from` after the `until` (the first tick can never start a run) and a run that
   cannot fit the duration (S401 of 0041) are labelled `infeasible`; `p01` path 3 (a start at 12:58, the 13:00 tick finds the `until` true,
   zero runs, `completed`) is not, because there the request is fine and the clock decides. Recommend: planning-time checks with codes of their own in
   L4 (about 3 codes in all, as the economy says), so that `delegate`-style refusal comes first.
6. **A count alone with a message trigger and too few messages (`p06`, `p09`, `p10`; T5, T8).** T8 accepts the count as the bound, but a closed world
   that schedules fewer messages than the count leaves the mission waiting for ever. No path has that case. Recommend: in simulation a mission
   that nothing can ever start again ends `bounded` and says "no more messages"; or require a duration for a message trigger.
7. **Ties (labels avoid all but the first).** A tick at exactly the duration (`p02`: the tick at +120 min starts nothing, "10-minute runs in 3
   hours are 18 runs", 0041), a tick at exactly the start or at the end of a run, a message at exactly the start of the mission, an `until` at the
   tick. Recommend: a tick at or after the start counts; a duration or an `until` is `>=` (nothing starts at the bound); a message must come after
   the start.
8. **What `missed` records (`p02`, `p04`).** The label records a tick that falls inside a run while the count, duration and `until` would still
   allow a start. A tick inside the last run after the `until` holds is not recorded (no path has it). Recommend: that.
9. **Which gap a standing task with two blockers goes to (the table above).** `x_keep_feeding`, `u03_until_stop` and `x_all_parts_ever` (an
   arrival and no bound) go to G-DETECT, the blocker that remains if a bound is added; `x04_every_minute` and `f13_retry_every_minute` (no
   bound) go to G-UNBOUNDED. 0049 listed `x04_every_minute` as made expressible "if its request gives a bound"; it does not. Alternative: all
   five to G-UNBOUNDED (out), which would leave G-DETECT with two tasks. Recommend: the table.
10. **A round longer than its period (`p04`; T3).** A program with missed ticks, not infeasible: the request is stated and each run is never cut.
    Recommend: program.
11. **A failed run under a trigger (`p02`, `p08`, `p09`).** Default `on failure { stop; }`: the mission ends `failed`, the run counts, and a tick
    that fell inside it is `missed`. A trigger does not change the failure policy. Recommend: that.
12. **What the mission record must carry for these labels (T10).** The paths compare `run_starts`, `missed` and `started_by` (which message
    started which run). 0049 T4/T10 promise the record lists each message and the run it started and every start with its cause; the start time of
    each run and the ticks missed are assumed. If L4's record is thinner, the paths reduce to outcome and runs and B8/B9 lose their time checks.
    Recommend: put all three in the record.
