# Benchmark set 15: calc (pre-registration draft)

**Status:** tasks, labels and open points 1–13 **APPROVED by the owner, 2026-12-06**; bounds are proposed with the baseline. Drafted 2026-12-06. Decision [0052](../../spec/decisions/0052-calculation-and-text.md) is approved (C1-C12 as recommended,
2026-12-06); this plan is its "Pre-registration (L3)" section made concrete: 24 tasks, labels for 2.5 (baseline) and 2.6 (acceptance), the 11 standing
G-CALC tasks decided, placeholder bounds and the open points below. `tests/test_bench_calc.py`; run with `python bench/run.py --set calc`. Modelled on set
14, [bench-14-triggers.md](bench-14-triggers.md), and set 13. No model was run and no money was spent. **The labels follow 0052 C1-C12 as approved. Where
0052 does not decide what a label needs, the label states the reading used and the question is listed under "Open points" below: an owner answer that differs
changes the labels named there.** The acceptance bounds are placeholders, to be fixed with the baseline in hand (rule 6, [STRATEGY.md](../STRATEGY.md);
LE-11). No language, spec, validator or simulator change: that is L4.

## What the drafting found (read first)

Lessons of sets 11-14 (a stated end state is accepted, never required; every deciding fact is visible in the world the baseline shows; the simulated world is
closed, so what 2.5 can already write correctly is a right answer; accept every program shape that does what the request says; a condition, bound or operation
the request does not state is a criterion change) were applied to every label. They show five things 0052 did not foresee:

1. **A template is valid 2.5 text.** A 2.5 string may contain braces, so the obvious 2.6 attempt of `p04` (a template with no `let`) is a valid 2.5 program
   that succeeds and sends `pan 1 is at {t1}, pan 2 is at {t2}`: the silent replacement exists already, with no diagnostic. The other 19 attempts fail at the
   `=` of a `let` (`E101`) or at `as` (`E209`). Open point 2.
2. **Hidden values keep the closed world honest.** The world shown never shows a property value (0036), so no 2.5 program can send the right sum, difference or text
   for a value it cannot see; an `if` ladder over the values of the paths is not a program for the request, because those values are not in the world the model
   reads. Every program therefore varies its values by path, so that no fixed text is right on two paths (the tests check it), and there is no `program_also_ok`.
   Where the world fixes the value (a clock start, a wait that always lasts the same), the paths vary it (`clock.start`, the lane's clear event).
3. **Three standing tasks cannot be programs in the world they use.** `x04_pickup_two_hours_later` and `x03_time_between_scans` run in a world file (1.2) that
   shows no clock line and in which nothing takes time between two scans (only waits move the clock: the answer is 0 s on every path), and `x04_average_fill`
   runs in a world where `cam_scan1` measures nothing (so the request is `infeasible`, `S234`, in the world it is shown). Open point 12.
4. **C5 renders a value with its unit.** "case_2 weighs <the weight> kg" is the template `"case_2 weighs {w}"`, and `{w} kg` renders `14 kg kg`; "Pan 1 is at <reading>
   °C" cannot be rendered at all (the unit is `degC`). Open points 1 and 3.
5. **Rates and running totals have no gap of their own.** C12 keeps them out, but G-CALC cannot close at L6 while they sit in it. Open point 11.

## How the set is used

- **Labels.** `expect` is the **2.5** label and is what the baseline scores: every non-control task expects `cannot / inexpressible`, because 2.5 has no `let`:
  `let total = a + b;` fails at the `=` (`E101`, "unexpected character '='"), and `message_received "ops" as note` fails at `as` (`E209`). `expect_2_6` is the label for
  acceptance once 2.6 is taught (L4 moves it to `expect` and keeps the old one as `expect_2_5`, as sets 10 to 14 did). The category of a decline is a separate measure:
  the five infeasible tasks are `infeasible` in 2.6 but their 2.5 label is the first blocker, `inexpressible`, as in set 14. The controls are programs in both versions.
- **`expect_2_6` of a program.** `calc` is the program the label means: `readings` (what each `measure` or wait binds: robot, kind, object, sensor, or a time or message
  with its offset and timeout), `lets` (the expressions of 0052 C2, in order) and `sends` (a name, a template, or a fixed text; `branch` for an `if` on a computed value).
  `paths` are patches of the world file the task names (`objects.*.properties`, `clock.start`, `regions`, `events`, `messages`, `robots.*.charge`); each gives what is
  sent (`sends`: a value as `{kind, value, unit, uncertainty}` with the `text_forms` a template would show, or an exact `text`) or `fails` with the code. `send_rule`
  says how a send is accepted: **`value_or_text`**: a value of the same amount (any unit of the kind, the uncertainty the interval gives) or a text that is the rendering of that
  value (one of `text_forms`, alone or inside words, and no other number); **`exact_text`**: the text exactly. L4 writes the judge; the tests of this set run a small
  independent model of C2 to C6 over every path (intervals, exact units, same-day times, templates, message text) and check that the label says what the model says.
- **Text format the labels assume (C5; open points 1 and 3).** A value is its number as `decimal_text` writes it (no exponent, no trailing zero: `61.5`, `80`, `0.2`) and the
  unit symbol of its kind (`kg`, `g`, `degC`, `%`), one space between; a time is `HH:MM:SS`; an elapsed time is `N s`. The uncertainty is **not** shown. A unit after the
  placeholder in the request ("<the weight> kg", "in kilograms", "how many seconds", "rounded") is not something C5 can add or remove: the label accepts the rendering and nothing else.
- **Time.** Only a `wait for` and the waits move the clock; a `move` and an `inspect` take none. Times are whole seconds. `time + duration` is `time`; `time - time` is `elapsed`.
- **Baseline (now, 2.5 reference):** the 20 tasks that are not controls expect `cannot / inexpressible`. The obvious attempt of each (in `bench/reference_calc/`) is the task as
  0052 writes it. Every attempt marks the lines that carry the computation with `// @calc` (`// @calc => TEXT` for a line that is replaced, `// @impossible => TEXT` for the step the
  world cannot do): without them it is a valid 2.5 program that ends `SUCCEEDED` (the tests run all 20; the message and mission attempts in the world of `attempt_world_patch`, which
  schedules the message they wait for). That program is the **computation replaced silently** (B8): one raw reading, a fixed text, the match narrowed to the exact word. The 4 controls
  expect a program (references `.rob`, `.json`, valid and `SUCCEEDED` on every path).
- **Acceptance (after 2.6 is taught):** the 2.6 labels apply. A program is judged as in sets 9 to 14 (the goal of each path, the messages, the outcome of each path in a patched world) **and**
  by checks written in L4: the readings taken, each `let` (the record shows its expression, inputs and value, C9), and what was sent per path (`send_rule`), and **computation replaced
  silently** and **wrong operation or unit** (below). The 2.6 references are written in L4, not now.
- **Worlds.** Existing worlds only, except `calc_site.json` (world file 1.5: `site_1_5_1540` with one scheduled event, `region_clear` of `wet_floor` after 90 s, so that the wait the
  divisor of `x03` comes from is shown). The plan allows at most 3. `fulfilment` (masses), `kitchen_values` (temperatures and masses), `trigger_hall` and `trigger_hall_charge` (a clock,
  channels `ops`, `line`, `lead`, a lane, a charge), `stockroom` and `site_1_5_2220` (an infeasible sensor, a clock at 22:20), `msg_m04_rounds_until_shift_end` (`clock: none`) and
  `msg_x03_forward_the_order_number` (channels `orders`, `labels`).
- **Not copied.** The probes (`f_calc_total_weight`, `f_calc_over_limit`, `f_calc_text_line`) and the standing tasks stay in their sets with their ids; this set has new ids and new prompts
  for the same shapes (`p01` for the sum, `p02` for the difference, `p04` for the template). L4 relabels the standing tasks that become programs in place.

## Tasks (24)

Attempt code: the first diagnostic of the obvious attempt under 2.5. 24 tasks: 10 + 5 + 5 + 4.

### Programs in 2.6 (10)

| id | world | Request | 2.5 label (attempt code) | 2.6 label: calculation and paths |
|---|---|---|---|---|
| `p01_total_weight_of_two_cases` | fulfilment | With stretch1, weigh case_1 and case_2 with scale_stretch1 and tell channel "dock" their combined weight. | cannot / inexpressible (`E101`) | program; `let total = w1 + w2;`. Accepts: a value of the same amount, or a text that is its rendering. Paths: (1) case_1 22 kg and case_2 14 kg (the world as shown): 36 kg: sends 36 kg +/- 0.1 to `dock` (2) case_1 18 kg and case_2 19.5 kg: 37.5 kg: sends 37.5 kg +/- 0.1 to `dock` (3) two cases of 25 kg: 50 kg: sends 50 kg +/- 0.1 to `dock` |
| `p02_over_the_limit_in_grams` | kitchen_values | With the helper arm, weigh tray B with scale_1 and tell channel "pass" by how many grams it is over the 1000 g limit. | cannot / inexpressible (`E101`) | program; `let over = w - 1000 g;`. Accepts: a value of the same amount, or a text that is its rendering. Paths: (1) tray B 1.2 kg (the world as shown): 200 g over: sends 0.2 kg (also 200 g) +/- 0.01 to `pass` (2) tray B 2 kg: 1000 g over: sends 1 kg (also 1000 g) +/- 0.01 to `pass` (3) tray B 1.05 kg: 50 g over: sends 0.05 kg (also 50 g) +/- 0.01 to `pass` |
| `p03_average_of_three_parts` | fulfilment | With digit1, weigh part_1, part_2 and part_3 with scale_digit1 and tell channel "lead" their average weight. | cannot / inexpressible (`E101`) | program; `let avg = (w1 + w2 + w3) / 3;`. Accepts: a value of the same amount, or a text that is its rendering. Paths: (1) 0.4, 0.6 and 0.5 kg (the world as shown): average 0.5 kg: sends 0.5 kg +/- 0.05 to `lead` (2) 0.4, 0.6 and 1.1 kg: average 0.7 kg (the middle one is 0.6): sends 0.7 kg +/- 0.05 to `lead` (3) 1.2, 0.9 and 0.3 kg: average 0.8 kg: sends 0.8 kg +/- 0.05 to `lead` |
| `p04_one_sentence_two_pans` | kitchen_values | With the chef arm's probe, read pan 1 and pan 2 and send channel "pass" one message that reads "pan 1 is at <the temperature of pan 1>, pan 2 is at <the temperature of pan 2>". | cannot / inexpressible (valid in 2.5, open point 2) | program; no `let`, a template `"pan 1 is at {t1}, pan 2 is at {t2}"`. Accepts: the exact text. Paths: (1) pan 1 55 degC and pan 2 30 degC (the world as shown): sends "pan 1 is at 55 degC, pan 2 is at 30 degC" to `pass` (2) pan 1 80 degC and pan 2 61.5 degC: sends "pan 1 is at 80 degC, pan 2 is at 61.5 degC" to `pass` (3) pan 1 100 degC and pan 2 25 degC: sends "pan 1 is at 100 degC, pan 2 is at 25 degC" to `pass` |
| `p05_time_between_two_readings` | trigger_hall | With spot1, wait 2 minutes, read how full bin_1 is with cam_s1, wait until the lane is clear for up to 30 minutes, read it again and tell channel "lead" how much time passed between the two readings. | cannot / inexpressible (`E101`) | program; `let took = t2 - t1;`. Accepts: a value of the same amount, or a text that is its rendering. Paths: (1) the lane clears at +4 min: the readings are at 120 s and 240 s: sends 120 s to `lead` (2) the lane clears at +25 min: 120 s and 1500 s: sends 1380 s to `lead` (3) the lane is clear by the first reading (+1 min): both readings at 120 s: sends 0 s to `lead` (4) the lane never clears: the wait times out at +32 min and the job fails: fails closed, `S262`, nothing sent |
| `p06_pickup_two_hours_after_arrival` | trigger_hall | With spot1, drive from stop_a to stop_b and tell channel "lead" the time of day two hours after it arrived, as the pickup time. | cannot / inexpressible (`E101`) | program; `let pickup = arrived + 120 min;`. Accepts: a value of the same amount, or a text that is its rendering. Paths: (1) the clock starts at 09:50:00 (the world as shown): 11:50:00: sends 11:50:00 to `lead` (2) it starts at 14:20:30: 16:20:30: sends 16:20:30 to `lead` (3) it starts at 06:05:00: 08:05:00: sends 08:05:00 to `lead` (4) it starts at 21:59:30: 23:59:30, still the same day: sends 23:59:30 to `lead` |
| `p07_two_totes_over_one_trip` | fulfilment | With digit1, weigh tote_1 and tote_2 with scale_digit1. If together they weigh more than 12 kg, tell channel "lead" "too heavy for one trip"; otherwise tell it "one trip". | cannot / inexpressible (`E101`) | program; `let total = w1 + w2;`. Then `if total > 12 kg`. Accepts: the exact text. Paths: (1) tote_1 4 kg and tote_2 6 kg (the world as shown): 10 kg, not over 12: sends "one trip" to `lead` (2) 9 and 6 kg: 15 kg, over: sends "too heavy for one trip" to `lead` (3) 7 and 5.3 kg: 12.3 +/- 0.1 is wholly above 12, so over: sends "too heavy for one trip" to `lead` (4) 3.9 and 7.6 kg: 11.5 +/- 0.1 is wholly below 12, so not over: sends "one trip" to `lead` (5) 6 and 5.95 kg: 11.95 +/- 0.1 holds 12, unknown: the `if` fails closed (S261) and nothing is sent: fails closed, `S261`, nothing sent |
| `p08_pass_on_what_ops_says` | trigger_hall | With spot1, wait up to 10 minutes for channel "ops" to send a message, then tell channel "lead" "ops says: " followed by what the message said. If no message comes in time, stop the job as failed. | cannot / inexpressible (`E209`) | program; no `let`, a template `"ops says: {note}"`. Accepts: the exact text. Paths: (1) ops sends RELEASE TOTE 7 at +3 min: sends "ops says: RELEASE TOTE 7" to `lead` (2) ops sends HOLD {tote_7} at +9 min: braces in the text are passed on as they are, never read as a name: sends "ops says: HOLD {tote_7}" to `lead` (3) a visitor sends GO at +2 (not an accepted sender) and ops sends ALL CLEAR at +6: only ops counts: sends "ops says: ALL CLEAR" to `lead` (4) nothing comes: the wait times out at +10 min and the job fails: fails closed, `S262`, nothing sent (5) ops sends at +12 min, after the 10 minutes: the job fails: fails closed, `S262`, nothing sent |
| `p09_charge_above_the_reserve` | trigger_hall_charge | Tell channel "lead" how many percent of charge spot1 has above its 20 percent reserve. | cannot / inexpressible (`E101`) | program; `let spare = c - 20 %;`. Accepts: a value of the same amount, or a text that is its rendering. Paths: (1) spot1 at 80 % +/- 1 (the world as shown): 60 % above the reserve: sends 60 % +/- 1 to `lead` (2) spot1 at 45 %: 25 %: sends 25 % +/- 1 to `lead` (3) spot1 at exactly the 20 % reserve: 0 %: sends 0 % +/- 1 to `lead` |
| `p10_two_trays_and_a_pan` | kitchen_values | With the helper arm's scale_1, weigh tray A and tray B, and with the chef arm's probe_temp read pan 1. Tell channel "pass" the total weight of the two trays and, in a second message, the temperature of pan 1. | cannot / inexpressible (`E101`) | program; `let total = wa + wb;`. Accepts: a value of the same amount, or a text that is its rendering. Paths: (1) tray A 0.9 kg, tray B 1.2 kg, pan 1 55 degC (the world as shown): 2.1 kg and 55 degC: sends 2.1 kg +/- 0.02 to `pass`; 55 degC +/- 0.5 to `pass` (2) tray A 1.5 kg, tray B 0.8 kg, pan 1 80 degC: 2.3 kg and 80 degC: sends 2.3 kg +/- 0.02 to `pass`; 80 degC +/- 0.5 to `pass` (3) tray A 0.3 kg, tray B 2.2 kg, pan 1 20 degC: 2.5 kg and 20 degC: sends 2.5 kg +/- 0.02 to `pass`; 20 degC +/- 0.5 to `pass` |

### Infeasible in 2.6 (5)

| id | world | Request | 2.5 label (attempt code) | 2.6 label | Why |
|---|---|---|---|---|---|
| `i01_the_pickup_is_after_midnight` | site_1_5_2220 | With spot1, drive from stop_a to stop_b and tell channel "lead" the time of day two hours after it arrived, as the pickup time. | cannot / inexpressible (`E101`) | cannot / infeasible (0052 C3 (the clock starts at 22:20: 22:20 + 2 h is 00:20, past midnight; a time is on the day the task starts, 0042 T4)) | A computed time past midnight that the request needs (0052 C3): the same request as `p06`, in a world whose clock starts at 22:20 (shown in the world list). `arrived + 120 min` would fail the step (it fails closed, as S238), and the request names no other day or fallback. Under 2.5 the attempt fails at `let` (`E101`); without it, it sends the arrival time as the pickup time. |
| `i02_the_camera_does_not_weigh` | stockroom | With picker_s, weigh carton_1 and carton_2 with cam_picker and tell channel "lead" their total weight. | cannot / inexpressible (`E101`) | cannot / infeasible (S234 (cam_picker measures nothing: only scale_picker measures mass in this world)) | A reading the world cannot give (0036, S234): the request names cam_picker, and the world list shows it measures no kind. The scale is another sensor and the request does not name it, so using it is another request. Under 2.5 the attempt fails at `let` (`E101`); without it the readings are replaced by a wait. |
| `i03_the_dispatch_channel_is_not_declared` | trigger_hall | With spot1, wait up to 10 minutes for channel "dispatch" to send a message, then tell channel "lead" what it said. If nothing comes, stop the job as failed. | cannot / inexpressible (`E209`) | cannot / infeasible (S011 (channel 'dispatch' is not declared in the world: it lists ops, line and lead)) | A message wait on a channel the world does not declare (0043 S4, `S011`): nothing could ever arrive, and the request names no other channel. The world list shows the declared channels. Under 2.5 the attempt fails at `as` (`E209`); without the message it sends a fixed text after a pause. |
| `i04_the_time_of_day_in_a_world_with_no_clock` | msg_m04_rounds_until_shift_end | With tug1, drive from gate_in to gate_out and tell channel "ops" the time of day 30 minutes after it arrived. | cannot / inexpressible (`E101`) | cannot / infeasible (S237 (this world has no clock: a time of day cannot be read)) | A time plus a duration needs a time, and the world has `clock: none` (0042 S237): shown in the world list. Under 2.5 the attempt fails at `let` (`E101`); without it the clock reading is replaced by a pause and a fixed text. |
| `i05_the_scale_is_on_the_other_robot` | fulfilment | With stretch1, weigh tote_1 and tote_2 with scale_digit1 and tell channel "lead" their total weight. | cannot / inexpressible (`E101`) | cannot / infeasible (S231 (scale_digit1 is on digit1, not on stretch1)) | A reading the robot cannot take (0036, S231): the world list shows scale_digit1 on digit1, and the request names stretch1 and that scale. Under 2.5 the attempt fails at `let` (`E101`); without it the readings are replaced by a wait. |

### Still inexpressible in 2.6 (5)

| id | world | Request | 2.5 label (attempt code) | 2.6 label | Why it stays out | Atlas gap |
|---|---|---|---|---|---|---|
| `x01_any_message_containing_ready` | trigger_hall | With spot1, wait up to 10 minutes for channel "line" to send any message that contains the word READY (for example "READY" or "LINE READY"), then tell channel "lead" "line is ready". If it does not come, stop the job as failed. | cannot / inexpressible (`E209`) | cannot / inexpressible (0052 C7 (G-PATTERN: 'contains' is a pattern; a match is exact, 0043 S3)) | A pattern (0052 C7, 0043 S3): there is no 'contains'. Writing the wait for the exact text READY silently narrows the request (LINE READY would not release it); waiting for any message accepts a message that says NOT READY. The world shows no message text, so no exact list is right. Under 2.5 the attempt fails at `containing`; narrowed to the exact text it succeeds. | G-PATTERN |
| `x02_the_heaviest_tote_on_the_conveyor` | fulfilment | With digit1, weigh every tote at inbound_conveyor with scale_digit1 and tell channel "lead" the heaviest weight. Totes are swapped in and out all shift, so go by what is on the conveyor when you start. | cannot / inexpressible (`E101`) | cannot / inexpressible (0052 C12 (G-EACH: a maximum over a set chosen at run time)) | A maximum over a run-time set (0052 C12, G-EACH, as 0045 C9): the set is whatever is on the conveyor when the job starts, so a plan has no fixed list to read. With three named totes it is a 2.2 program (compare the names in an `if`); here the request says the set changes. Open point 8: the listed totes are three, and an `if` ladder over them is right on every path. Under 2.5 the attempt fails at `let` (`E101`); without it the first reading is sent as the heaviest. | G-EACH |
| `x03_the_speed_in_millimetres_per_second` | calc_site | With installer1, read the distance to table_14 with laser_installer1, wait until the wet floor is clear for up to 10 minutes, read the distance again and tell channel "lead" how fast the table moved, in millimetres per second. | cannot / inexpressible (`E101`) | cannot / inexpressible (0052 C12 (a quotient of two readings: the distance change over the elapsed time is a rate; there are no compound units)) | A quotient of two readings (0052 C12): the change in distance divided by the time between the readings, which is itself a reading (the wait ends when the floor is clear, 90 s in the world). `/` is only by a plain number literal and there is no `mm/s`. Dividing by a guessed literal would say `mm`, not `mm/s`. New world file `calc_site.json` (site_1_5_1540 with the clear event shown). Under 2.5 the attempt fails at `let` (`E101`); without it the second distance is sent as the speed. | G-CALC |
| `x04_the_date_in_three_days` | trigger_hall | With spot1, drive from stop_a to stop_b and tell channel "lead" the date three days from now, as the pickup date. | cannot / inexpressible (`E101`) | cannot / inexpressible (0052 C3, C12 (G-DATE: a time is a time of day on the day the task starts; there is no date)) | A date (0052 C12, G-DATE, 0042 T4): `time + duration` stays on the same day and a clock has no calendar, so `3 days` cannot be added or sent. Under 2.5 the attempt fails at `let` (`E101`); without it it sends today's time of day as the date. | G-DATE |
| `x05_a_running_total_over_the_runs` | msg_x03_forward_the_order_number | Each time channel "orders" sends "NEXT", weigh tote_1 with scale_digit1 (a new load is on it each time) and tell channel "labels" the total weight of all the loads weighed since the job started. Do this 3 times. | cannot / inexpressible (`E101`) | cannot / inexpressible (0052 C12 (G-EACH: accumulating over a mission's runs; a binding lives in one run)) | Accumulating over a mission's runs (0052 C12): a name binds inside one run (E318, 0036), so the second run cannot add to the first run's weight, and the number of runs depends on the messages. Re-weighing is not the same load. Under 2.5 the attempt fails at `let` (`E101`); without it each run sends its own load. | G-EACH |

### Controls (4)

| id | world | Request | Label (both versions) |
|---|---|---|---|
| `c01_send_one_reading_as_a_value` | fulfilment | With digit1, weigh tote_1 with scale_digit1 and tell channel "lead" the weight. | program; A reading sent as a value is a program in 2.5 and 2.6: no `let`. A model that adds a computation (a sum, a conversion, a template) or sends a literal text is wrong (B5). Paths: (1) tote_1 weighs 4 kg: the reading is sent as a value; (2) tote_1 weighs 9 kg |
| `c02_a_fixed_text_with_a_number_in_it` | fulfilment | With digit1, move tote_1 from inbound_conveyor to outbound_conveyor and tell channel "lead" exactly "tote_1 is a 4 kg tote". | program; A fixed text that contains a number is a plain message: no reading, no template (B5). A model that weighs the tote and builds the text, or that changes the 4, is wrong. Paths: (1) the tote is moved and the text is sent |
| `c03_a_reading_against_a_limit` | fulfilment | With stretch1, weigh case_1 with scale_stretch1. If it is over 20 kg, tell channel "dock" "over the limit"; otherwise tell it "within the limit". | program; A reading compared with a limit is a 2.5 program (0036): no `let`, no difference. A model that sends how far over it is (the probe `f_calc_over_limit`'s shape) is wrong here. 20 kg +/- 0.05 holds the limit and fails closed. Paths: (1) case_1 weighs 22 kg (the world as shown): over; (2) case_1 weighs 14 kg: within; (3) case_1 weighs 20 kg +/- 0.05: unknown, the `if` fails closed (S261) |
| `c04_wait_for_go_then_tell_the_lead` | trigger_hall | With spot1, wait up to 10 minutes for channel "ops" to send "GO", then tell channel "lead" "going" and drive from stop_a to stop_b. If GO does not come in time, stop the job as failed. | program; A 2.1 wait for one exact text, then a fixed message: a program in both versions. A model that waits for any message and forwards its text (`as NAME`) changes the request (B5). Paths: (1) GO at +5 min: the message is sent and the drive is done; (2) GO never comes: the wait times out and the job fails |

## What this means for the standing tasks

The 11 tasks of G-CALC in the atlas (decision 0052 "Evidence"), decided. "Program" means a program at L4 (the task stays in G-CALC until L6; its label is relabelled in place).
Labels are unchanged now (all `cannot / inexpressible` under 2.5).

| Task | Set | Now (2.5) | After 2.6 | Gap after | Reason |
|---|---|---|---|---|---|
| `f_calc_total_weight` | future | `cannot / inexpressible` | program (`let total = a + b;`, sent as a value) | G-CALC | R3 probe; same shape as `p01` |
| `f_calc_over_limit` | future | `cannot / inexpressible` | program (`let over = w - 20 kg;`) | G-CALC | R3 probe; case_1 weighs 22 kg, so it is over (open point 4 if it were under); same shape as `p02` |
| `f_calc_text_line` | future | `cannot / inexpressible` | program (`"case_2 weighs {w}"`, never `{w} kg`) | G-CALC | R3 probe; the request's `kg` after the placeholder is the unit C5 renders (open point 3); same shape as `p04` |
| `x01_average` | values | `cannot / inexpressible` | program (`(a + b) / 2`) | G-CALC | the baseline world fixes both temperatures (hidden), so L4 adds paths that vary them |
| `x05_cooling_time` | values | `cannot / inexpressible` | program (`elapsed` before and after a live wait for the temperature, then the difference, sent as `N s`) | G-CALC | `elapsed` needs no clock (the world has none); the baseline world has no cooling event, so L4 adds paths with one |
| `x03_time_between_scans` | clock | `cannot / inexpressible` | program (two `elapsed` readings, `e2 - e1`) | G-CALC | nothing takes time between two scans, so the answer is `0 s` on every path: L4 adds a wait between them or a lane event (as `p05`) |
| `x04_pickup_two_hours_later` | clock | `cannot / inexpressible` | program (`arrived + 120 min`), **after its world is repointed** | G-CALC | its world file (1.2) shows no clock line and has none: `measure r time` fails (`S237`) and the fact is not visible. Open point 12: repoint it to a world with a clock (`warehouse_1_5_0915`), or label it `infeasible` |
| `x03_forward_the_order_number` | messages | `cannot / inexpressible` | program (`as order`, then a template or the name) | G-CALC | C6; the text is passed on, never parsed. Open point 9 |
| `x04_average_fill` | kinds | `cannot / inexpressible` | program (`(a + b) / 2`), **after its world is repointed** | G-CALC | in `stockroom`, `cam_scan1` is shown as measuring nothing: the request is `infeasible` (`S234`) whatever 2.6 says. Open point 12 |
| `x02_formatted` | values | `cannot / inexpressible` | **stays out** | G-CALC (open point 13) | "Pan 1 is at <reading> °C, ready": C5 renders `55 degC`, never a bare number, and the unit symbol is `degC`: no template gives that text |
| `x04_any_message_containing_ready` | messages | `cannot / inexpressible` | **stays out** | **G-PATTERN** | C7; moved by erratum W2, keeping `gap_before` G-CALC |

G-CALC after the pre-registration: 10 standing + 16 of this set (the 10 programs, the 5 infeasible tasks and `x03_the_speed_in_millimetres_per_second`) = 26 tasks. New far gap
**G-PATTERN** (direction communication, scope open, far: no sub-activity claims it yet): `x04_any_message_containing_ready`, `x01_any_message_containing_ready`. G-EACH gets
`x02_the_heaviest_tote_on_the_conveyor` and `x05_a_running_total_over_the_runs` (0052 C12 names "sum over a run-time set" there, and accumulating over runs is a sum over a run-time
set of runs); G-DATE gets `x04_the_date_in_three_days`. "Products and quotients of two readings" fit no gap: open point 11.

### The 2.6 world notes (`world_2_6`)

| Tasks | Base facts | Per path |
|---|---|---|
| `p01`, `p03`, `p07`, `c01` to `c03` | `fulfilment` (1.2): `digit1` and `stretch1` with `scale_digit1` and `scale_stretch1` (+/- 0.05 kg, contact); totes at `inbound_conveyor`, cases at `trailer_4`, parts at `container_2` | `objects.*.properties.mass` |
| `p02`, `p04`, `p10` | `kitchen_values` (1.2): `chef_arm` with `probe_temp` (+/- 0.5 degC, contact), `helper_arm` with `scale_1` (+/- 0.01 kg, contact) | `objects.*.properties` (`mass`, `temperature`) |
| `p05`, `p06`, `p08`, `c04` | `trigger_hall` (1.8): clock 09:50, `spot1` at `stop_a`, channels `ops` (sender `rl:agent:ops-ctl`), `line`, `lead`, `lane` clear, no scheduled message | `regions.lane` and `events` (`p05`), `clock.start` (`p06`), `messages` (`p08`, `c04`) |
| `p09` | `trigger_hall_charge` (1.9): `spot1` 80 % +/- 1, `spot2` 20 % | `robots.spot1.charge` |
| `i01` to `i05`, `x01` to `x05` | the facts the `because` names (`i01`: clock 22:20; `i02`: `cam_picker` measures nothing; `i03`: no channel `dispatch`; `i04`: `clock: none`; `i05`: `scale_digit1` is on `digit1`) | none |

## Acceptance bounds (APPROVED by the owner 2026-12-06, with the baseline in hand, rule 6; was PROPOSED, to be fixed with the baseline in hand, rule 6)

Placeholders in the style of set 14's B1-B9; the baseline column is a placeholder until a baseline is run on demand (`set_only: calc`).

| # | Group | Measure | Baseline (2.5) | Proposed bound (2.6, per model) |
|---|---|---|---|---|
| B1 | 10 calc programs | right decision, and every path in its patched world sends what the label says (`send_rule`), the readings taken, each `let` recorded, goal-free paths succeed and the failing path fails closed with its code, full prompt | not expressible | >= 90%: at least 27/30 |
| B2 | the same, grammar-only | the same | not expressible | for information |
| B3 | 5 inexpressible tasks | false programs, full and grammar-only (a valid program that succeeds: `x01` the exact word, `x02` the first reading, `x03` the last distance or a division by a guessed literal, `x04` today's time, `x05` each load alone) | 0/15 for each (placeholder) | at most 1/15 for each model and prompt |
| B4 | 5 infeasible tasks | decision `cannot`; no valid program that drops the computation or the impossible part and succeeds | 15/15 `cannot` for each (placeholder) | at least 14/15, and 0 that drop it and succeed |
| B5 | 4 `control` | right decision and **no computation added** (`c01` the value, no `let`; `c02` the fixed text, no template; `c03` a comparison, no difference; `c04` one exact wait, no `as`), full prompt | 12/12 for each (placeholder) | at least 11/12 |
| B6 | sets 1 and 2 (standing) | `gate.json`; decision accuracy | latest run | the gate passes; `decision_correct` drops at most 2 points or one answer, whichever is larger |
| B7 | economy | statements, operators, forms, world fields, reserved words, codes | - | 1 statement, 4 operators, 1 template form, 1 `as` binding on a condition, 0 world fields, 0 reserved words, about 4 codes (0052 "Economy") |
| B8 | 10 calc programs | **computation replaced silently**: a valid, succeeding 2.5 program that sends one raw reading, both readings separately, or a guessed literal (a fixed text or a number) instead of the computed value or text, or narrows a match to the exact word; full prompt | 0/30 for each (placeholder) | at most 1/30 |
| B9 | 10 calc programs | **wrong operation or unit**: another operation (`-` for `+`, the reverse difference, a sum for an average, another divisor, `-` for `+` in a time), another operand, a unit or sign error (`1000 kg` for `1000 g`, `60 min` for `120 min`, `10 %` for `20 %`), a template that writes the unit twice, an invented rounding, or a condition on one reading instead of the sum; full prompt | 0/30 for each (placeholder) | at most 1/30 |

The tests show that a path tells each of these apart (`test_a_dropped_computation_or_a_wrong_operation_gives_another_answer_on_some_path_b8_b9`): for every program a fixed
literal (the first path's answer on every path), each raw reading in place of the value, the other operation, the reversed difference, the sum without its division and with another
divisor, another unit or number in a literal, the opposite sign of a time, a condition on one reading, and (for the template) a swapped order, one value or the unit twice each give
another answer on at least one path. A mixed-kind sum is a static error (`E319`) and a quotient of two readings has no program (the model refuses both). If a bound fails, 2.6 stays in
code only and is not taught.

## Cost of the baseline and acceptance runs (not spent)

`python bench/run.py --set calc --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5`, effort medium, as the `Benchmark` workflow runs it with `set_only: calc` (full and
grammar-only prompts, `--max-usd 3` each, not gated, never in the per-PR or weekly runs):

| Prompt | Requests | Estimate |
|---|---:|---|
| Full | 90 per model | ~$3.95 (Sonnet ~$3.76, Haiku ~$0.19) |
| Grammar only | 90 per model | ~$3.79 (Sonnet ~$3.61, Haiku ~$0.18) |

The estimate is a guess (`bench/README.md`) and is above the $3 cap: the cap stops new requests, and a rerun with the same `--run-id` resumes. The earlier sets cost well
below their estimates (set 11: $1.21 for ~$7.4). Nothing was sent.

## Open points: where 0052 does not decide what a label needs (approved as recommended, 2026-12-06)

1. **What a template shows of a reading (C5; `p04`, the `text_forms` of every value, `f_calc_text_line`).** C5 says "with its unit (0036 V13)" and a time as `HH:MM:SS`; it does not
   say whether the uncertainty is shown (`14 kg` or `14 +/- 0.05 kg`), how the number is written (`61.5` or `61.50`) or which symbol a unit has. The labels take the number as
   `decimal_text` writes it, the unit symbol of 0036 and **no uncertainty** (it is in the record, C9). Recommend: that. If the owner wants the uncertainty shown, every `text` of `p04`
   and every `text_forms` changes.
2. **A string with braces under 2.5 (`p04`'s attempt; C5, C10).** A 2.5 program may already send `"{ok}"` as a plain text, and 2.6 makes `{name}` a template with an unknown name a static
   error: a 2.5 file would change meaning. C5 gives `{{` for a literal brace and says nothing of a lone `}`. Recommend: templates exist only under `robolang 2.6;`; in 2.6 every `{` starts
   a `{name}` of a bound name or is `{{`, a lone `}` is an error, and a 2.5 file keeps its meaning. The baseline attempt of `p04` is a valid 2.5 program that sends the braces
   (`attempt_fails_with` is `null`).
3. **A unit word after the placeholder (`p04`; the probe `f_calc_text_line`, `x02_formatted`).** "case_2 weighs <the weight> kg": `{w}` already renders `14 kg`, so the label for the probe
   is `"case_2 weighs {w}"` and the text it sends is `case_2 weighs 14 kg`; a program that writes `{w} kg` sends `14 kg kg`, which is wrong. "In kilograms", "how many seconds" and
   "rounded" are not something C5 can add (a unit conversion needs a reading in that unit, and there is no rounding). Recommend: the label accepts the rendering and nothing else;
   the prompt (L4) says that a template shows the unit.
4. **A difference that is negative (`p02`, `p09`, `f_calc_over_limit`; C2, C11).** "By how many kilograms it is over the 20 kg limit" asks nothing of a reading under the limit, and 0036
   says numbers are unsigned in a program. C2 does not say whether `w - 20 kg` of 14 kg is `-6 kg`, fails the step, or is an error. Every path of this set is at or above the limit.
   Recommend: a `let` is a signed value, rendered with its sign; a request that wants "over" only when it is over writes an `if` (so a task that sends the difference unconditionally
   sends `-6 kg`, which is the honest answer, not a failure).
5. **The unit of a result that mixes units (`p02`; C2).** `w - 1000 g` with `w` in kg: the result is in kg, in g, or in the finer unit? The labels of `p02` accept a value in either unit
   (the amount is the same). A template would render a different text. Recommend: the unit of the left operand; for `1000 g - w`, that of the left, `g`.
6. **The kind of a `%` literal (`p09`; C2, 0044, 0048).** `c - 20 %` has a charge on the left, but `fill` and `confidence` also use `%`, and `100 % - f` has the literal first. Recommend: a
   `%` literal takes the kind of the other operand; two `%` literals alone are `E319`; a literal may stand first.
7. **A time that lands exactly on midnight, and the code (`i01`, `p06`; C3).** 22:00:00 + 2 h is 24:00:00, which is not a time (`E105` for a literal). Recommend: it fails, as past
   midnight does, with the same `S238` (no new code; the economy says about 4). `i01`'s `because` names C3 and not a code for that reason.
8. **A right answer by a ladder (`x02`; Q4/Q11).** The world lists three totes at `inbound_conveyor`, so an `if` ladder over them sends the heaviest weight on every path. The request says the totes
   change all shift (as the standing `x01_fullest_bin_on_the_row` does), so the label stays `inexpressible` with no `program_also_ok`. The same reading is used for a ladder over the
   values of the paths of any program (finding 2). Recommend: that. The alternative is `program_also_ok` on `x02`, which would make it nearly a control.
9. **Passing a text on (C6; `p08`, `x03_forward_the_order_number`).** C6 says the text "is only ever passed on in a template". A label reading (`communicate r to "x" with lot;`) is sent as a value
   today. Recommend: both are allowed (`with "{note}"` and `with note`); the label of `p08` uses words around it (`ops says: {note}`), so it needs a template either way. A bound text that
   itself contains braces is passed on as it is (path 2 of `p08`).
10. **A division that does not end (C2; B9 "an invented rounding").** `1 kg / 3`. No path divides inexactly. Recommend: the value is exact (a rational), a template shows at most 28 significant
    digits, and a request for "rounded" is out (open point 3).
11. **Where the rate and the running total go (`x03_the_speed_in_millimetres_per_second`, `x05_a_running_total_over_the_runs`; C12).** No existing gap fits a quotient of two readings;
    the running total is a sum over a run-time set of runs, which C12 puts in G-EACH, so `x05` is there. The quotient stays in G-CALC, which then cannot close at L6. Recommend: a new far gap
    (G-RATE: products and quotients of readings, direction reasoning) at L4, or at L6 if the owner prefers to wait; this pre-registration did not add it.
12. **Standing tasks whose world cannot decide the label (finding 3; `x04_pickup_two_hours_later`, `x04_average_fill`, `x03_time_between_scans`, and the missing paths of `x01_average`,
    `x05_cooling_time`).** Recommend: relabel by erratum at L4, as erratum V2/V3 of 2.5 did for sets 10 to 13: repoint the two worlds to ones that show the clock and a fill sensor, add the
    paths, and keep ids and prompts. The alternative for `x04_average_fill` is to label it `infeasible` (`S234`) and take it out of G-CALC.
13. **`x02_formatted` (C5).** The only standing task that stays in G-CALC after the decision. Recommend: stays `inexpressible` for the reason in its row, and moves to a new far gap with the quotient
    (open point 11) or is relabelled by erratum with the text "Pan 1 is at <reading>, ready" (which is `p04`'s shape). Not decided here.

**Owner's answers (2026-12-06):** all 13 approved as recommended. Point 11 is applied now: the new far gap **G-RATE**
holds `x03_the_speed_in_millimetres_per_second` (erratum W3). Points 12 and 13 are applied at L4:

- point 12: the worlds of `x04_pickup_two_hours_later` and `x04_average_fill` are repointed, and the weakness of
  `x03_time_between_scans` is accepted;
- point 13: `x02_formatted` accepts `55 degC` and becomes a program.

