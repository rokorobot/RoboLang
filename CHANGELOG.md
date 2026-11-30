# Changelog

The distribution version (this file) is independent of the language versions (1.1 to 2.6), the Task IR schema
versions (1.0 to 1.13) and the Mission IR schema (1.0 to 1.6). Decision records are in [`spec/decisions/`](https://github.com/rokorobot/RoboLang/tree/main/spec/decisions).

This file covers the whole repository. Each release lists the `robolang` package first; work outside the package (the
ROS 2 and Unitree G1 backends in `backends/`, the benchmark in `bench/`, the safety case and the bench pilot in `docs/`)
is listed under **Outside the package** in the release whose dates it falls between. A one-page timeline is in
[`docs/development-steps.md`](docs/development-steps.md). Everything is simulation only: physical execution is not
authorized (`A731`).

## 0.13.0 (2026-12-07)

RoboLang 2.6, calculation and text built from values: iteration I10 of the [roadmap](docs/LANGUAGE_ROADMAP.md) (decision 0052).
Accepted on benchmark set 15 with every bound met ([acceptance](docs/evidence/bench-2-6-acceptance.md)).

- **RoboLang 2.6: calculation and text** (decision 0052 C1 to C12 and the 13 clarifications, approved 2026-12-06). A `.rob` file `robolang 2.6;` has the statement
  `let NAME = EXPRESSION;` (recognised by position, no new reserved word), the operators `+ - * /` and parentheses inside it, message templates (`"case_2 weighs {w}"`:
  the number and unit of a value, never its uncertainty; a time as `HH:MM:SS`, an elapsed time in `s`; `{{` and `}}` are braces) and `message_received "CH" [with "TEXT"] as NAME`
  in a `wait until` or an `if` (the text of the message that made it true, passed on and never compared or parsed). `+` and `-` take values of one kind with exact conversion,
  the result is in the left operand's unit and signed; `*` and `/` take a plain number, exactly (at most 28 digits shown); a bare `%` literal takes the other operand's kind; two
  times subtract to an `elapsed`, a time plus a duration is a time, and a result past or at midnight fails with `S238`; the uncertainty is carried as an interval and a comparison it
  cannot decide fails closed (`S261`); a `count` is exact. New codes `E333` (an expression too deep or long, a product or quotient of two readings, a scale that is not a plain number),
  `E334` (a template with a lone `}`, an empty or unknown name), `E335` (`as NAME` not the whole condition) and `S238`; `E319`, `E305`, `E317`, `E318` and `E328` cover the kinds, a
  zero divisor and the names. Task IR 1.13 (a `let` step, a message `template`, a `binding` on `message_received`) and Mission IR 1.6, re-validated by the IR reader (`I233` to
  `I235`); run record 1.13 and mission record 1.6 (each `let` with its expression, inputs, value, unit, uncertainty and `known`; each template's rendered text). `delegate`
  and the ROS 2 and Unitree G1 backends refuse a computed reading as they refuse `measure`. Safety case hazard H31. Files of 1.1 to 2.5 are unchanged. `robolang --version` shows
  language 2.6, IR 1.13, mission IR 1.6.
- **Taught.** The language reference (and the packaged copy, identical and ASCII-only) has a section "Calculation and text" (`let`, kinds and operators, times, uncertainty,
  templates and rendering, `as NAME`, what to leave out, and what stays out: rates, totals over a set known at run time, patterns, dates, numbers read from text); both
  benchmark prompts teach 2.6 (the grammar-only prompt pastes `grammar-v2.6.ebnf` as the fourteenth file). Every example shows only what its request states (lesson Z1).
- **Benchmark.** Set 15 "calc" is labelled for 2.6 (`expect_2_5` keeps the baseline's, erratum W5), with a 2.6 reference for each of its 10 programs; the ten standing tasks
  `f_calc_total_weight`, `f_calc_over_limit`, `f_calc_text_line`, `x01_average`, `x02_formatted` (accepts `55 degC`), `x05_cooling_time`, `x03_time_between_scans`,
  `x04_pickup_two_hours_later`, `x03_forward_the_order_number` and `x04_average_fill` are programs (erratum W6; two worlds repointed). The scorer measures `calc_ok` (B1),
  `computation_replaced` (B8, and B4), `wrong_operation_or_unit` (B9) and `computation_added` (B5). G-CALC holds no task and stays open until L6. No paid run.

**Outside the package**
- **Unitree G1 backend, the two phase 4 follow-ups** (decision 0046): a place at an inner slot shifts away from the body's
  centre line, and `l_vial_hold`'s bench slot is 10 cm out. A functional check had 8 of 8 runs `SUCCEEDED`; the sandbox
  stalled, so it is not counted as an acceptance run.
- **Isaac OS spike** (decision 0051): K1 to K3 pass; K4 half passed and accepted by the owner (the G1 walks 2.02 m from a
  ROS 2 `Twist`, joint states over ROS 2 still fail); K5 not testable on the rented machine; K6 measured (the robot falls
  3 s after its controller is killed). The spike is a go; building waits for its own decision.
- Benchmark set 2 gate noise: errata V12 to V14 (a clarifying answer to an ambiguous task is not counted wrong).

## 0.12.0 (2026-12-06)

RoboLang 2.5, mission triggers: iteration I9 of the [roadmap](docs/LANGUAGE_ROADMAP.md) (decision 0049). Accepted on
benchmark set 14 with every bound met ([acceptance](docs/evidence/bench-2-5-acceptance.md)).

- **RoboLang 2.5: mission triggers** (decision 0049, step L4 of iteration I9). A `.rob` file `robolang 2.5;` may give a mission's `repeat`
  one optional trigger, after its bounds and before its block: `every D [from T]` (a time trigger: a run starts at `T`, or when the
  mission starts, then every `D`; `D` in `s` or `min`, at least 1 s) or `on message_received "CH" [with "TEXT"]` (each accepted message
  after the start starts one run; messages that arrive during a run are queued in order). A trigger says when each run starts and is
  never a bound (`E325` still asks for a count, a duration or a time-of-day `until`). A run still going at the next tick is not cut:
  that tick is skipped and recorded as `missed`, with no catch-up. The `until` is checked after each run and before each triggered
  start, so "until 13:00" never starts a run at 13:00; between runs the mission waits idle and the operator stop still ends it. A
  declared channel that never delivers ends the mission `bounded` with no run. `every`, `on` and `from` are recognised by position and
  are not reserved; in a file below 2.5 a trigger keeps its error (`E201`). New codes `E332` (a repeat has more than one trigger, or
  one before a bound) and `S403` (a time trigger's `from` is not before the `until`: no run can start), and the existing `S011`, `S237`
  and `S401` now also found before the first run of a mission with a trigger. Mission IR 1.5 (a `trigger` in a `repeat`; its tasks are
  Task IR 1.12) and mission record 1.5 (each run's `started_by`, each message's `started_run`, the `missed` ticks), re-validated by the
  IR reader. Core, Task IR and tasks are unchanged: `delegate` and `export-goal` still refuse a mission (`X607`) and the ROS 2 backend
  `S514`. Safety case hazard H29 (a trigger starts a robot when nobody nearby expects it). `robolang --version` shows language 2.5,
  IR 1.12, mission IR 1.5. Files of 1.1 to 2.4 are unchanged. Taught: the language reference (and the packaged copy) has a section "Mission triggers"
  (both forms, that a trigger is never a bound, skipped ticks, queued messages, "on the hour", what the world makes infeasible, that "wait 60 minutes
  between rounds" is a `wait for` in the task and no trigger, and what stays out: interrupts, triggers on the robot's state or on objects, schedules across
  days, no bound), both benchmark prompts teach 2.5 (the grammar-only prompt pastes `grammar-v2.5.ebnf` as the thirteenth file). Benchmark set 14
  "triggers" is labelled for 2.5 (`expect_2_4` keeps the baseline's), with a 2.5 reference for each of its 10 programs; the two R3b trigger probes and the
  standing tasks `x02_every_hour_on_the_hour`, `x02_each_time_the_line_says_ready` and `x03_for_each_go_message` are programs now. The scorer measures
  `trigger_ok` (B1), `trigger_added` (B5), `trigger_replaced` (B8, B4) and `schedule_changed` (B9); a task that writes every tick out is accepted for the five
  time programs through one switch (their `program_also_ok`; the owner has not decided open point 1). Errata V3 to V9. No paid run.
- **Authorization 0.2** (decision 0047, step 2 of the bench pilot): a cell configuration 0.2 has `energy_class` `bench-low`
  and the hash of the bench's measurement sheet (`spec/authorization-v0.2.md`). Every chain still ends in `A731`.

**Outside the package**
- **Low-energy bench pilot approved** (decision 0047, owner 2026-11-29): the first physical runs are to be on one
  OpenManipulator-X behind a bench safety case. Steps 1 and 2: an unsigned bench safety case and a measurement sheet
  template (`docs/bench-pilot/`). Physical mode stays disabled until the owner signs both. Erratum R13; freeze regenerated.
- **Unitree G1 backend, phase 4 accepted** (decision 0046, owner 2026-11-29). Acceptance run 4 was stopped (planned poses
  into the torso, `S503`); the path checks now refuse more than 2 cm of overlap with the robot's own trunk. Run 5 met the
  bar with every run (42 of 42 `SUCCEEDED`, 66 of 66 atoms agree, 5 of 5 failure cases, no false success); run 6, with F2's
  re-localisation (after sidesteps that fixed nothing, turn to the last plate and fix the pose before walking back), met
  it with 40 of 42 and 60 of 60. Two follow-ups recorded: refusals (`S502`) at slots near the body's centre line, and
  that the stand-in, weld grasps and coarse trunk shapes say nothing about the real G1.
- ROS 2 backend: the start tolerance is a site setting (`start_tolerance`, default 0.01 rad, at most 0.05; safety case
  H07). The last Node 20 actions in `benchmark.yml` are updated.
- Decision record 0050 proposed: evaluating open-weight models on the authoring benchmark (nothing built or run).
- README: a sharper intro (the problem, what exists, what comes next); development steps updated to step 39.

## 0.11.0 (2026-11-29)

RoboLang 2.4, the robot's own state: iteration I8 of the [roadmap](docs/LANGUAGE_ROADMAP.md) (decision 0048). Accepted on
benchmark set 13 with errata R10 and R11, every bound met ([acceptance](docs/evidence/bench-2-4-acceptance.md)).

- **RoboLang 2.4: the robot's own state** (decision 0048, step L4 of iteration I8). A `.rob` file `robolang 2.4;` may read the robot's
  charge: `measure r charge as c;` binds it in `%` (no `of ... using ...`; any robot of the task), compared with `<`, `<=`, `>` or `>=`
  against a literal in `%` or another charge binding (no `==`; another kind is `E319`). An unknown charge, or an uncertainty interval
  that holds the threshold, makes a comparison unknown and fails closed. The live form `robot_charge r` is read in a `wait until` and
  in a mission's `until` only (`E322` elsewhere); a mission's `until` is checked after each run line, an unknown one ends the mission
  `failed`, and it is not a bound by itself. `choose ... where robot_charge t >= 50 %` is allowed (it narrows `E330` for this one form):
  a candidate with an unknown charge is excluded. A charge is sent as `64 %`. `charge` and `robot_charge` are recognised by position
  and are not reserved; in a file below 2.4 `charge` is still `E217` and `robot_charge` `E204`. World file 1.9 gives a robot a
  `charge` (`value`, `unit`, optional `uncertainty`) and a top-level `charge_events` list; a charge changes only by those scheduled
  events (no drain, no charging model; `do r charge charger` changes no reading). Task IR 1.12 (`read_charge`, the `charge` operand)
  and Mission IR 1.4, run record 1.12 and mission record 1.4. New codes `S239` (a charge reading of a robot with no charge), `S012`
  (a charge that is never known, no fallback) and `S013` (a wait no charge can meet, no fallback), both found before the run and in
  `validate --world`. `delegate` refuses a task that reads the charge, the ROS 2 backend refuses it (`S509`) and the G1 backend with its general `S508`;
  `export-goal` is unaffected. Safety case hazard H28 (a wrong or stale charge reading lets a robot go on with a low battery): the
  robot's own low-battery protection always takes precedence. `robolang --version` shows language 2.4, IR 1.12, mission IR 1.4.
  Files of 1.1 to 2.3 are unchanged. Taught: the language reference (and the packaged copy) has a section "The robot's own charge", both
  benchmark prompts teach 2.4 (the grammar-only prompt pastes `grammar-v2.4.ebnf` as the twelfth file), and a world file 1.9 is shown to
  the model with each robot's charge as `known` or `unknown`, never the value, and its scheduled charge events; erratum R3 (a world's
  declared channels limit what the robot receives, never what `communicate` may send) is in the reference. Benchmark set 13 "self" is
  labelled for 2.4 (`expect_2_3` keeps the baseline label; 20 world file 1.9 copies, a 2.4 reference for each of its 10 programs), the
  three R3 probes `f_self_*` and `x02_own_battery_first` are programs now, and the scorer judges `charge_ok`,
  `charge_check_replaced_silently`, `threshold_or_robot_changed` and `no_charge_reading_added` (errata R4 to R9). `robolang reference`
  prints the 2.4 reference.

**Outside the package**
- **Unitree G1 backend, phase 4 started** (decision 0046): scenes for the 14 tasks and 5 failure cases, an acceptance
  runner and its judge, and an on-demand CI job. Run 1 missed the bar (37 of 42 `SUCCEEDED`, bar 38); run 2 missed it
  on atoms (61 of 63); run 3 met it with no margin (38 of 42, 57 of 57 atoms, no false success). Fixes from those runs:
  an arrival counts only with a pose fixed from the station's marker (F1); wide tables' plates moved and raised, and the
  visibility rule checks each plate from where `move` looks (F2); `l_vial_hold` gets a station per bench (F3); the arm
  planner records why it refused each reach and retries over the table's edge; a stop is confirmed only when the legs
  and waist have also not moved; a hand for each side of a table.
- Set 13 open points 1 to 12, bounds B1 to B9 and errata R3, R10 and R11 approved by the owner.
- Decision record 0051 approved (2026-11-25): NVIDIA Isaac OS as a possible third backend, design only (first numbered
  0048, then 0049).

## 0.10.0 (2026-11-24)

RoboLang 2.3, choosing at run time: iteration I7 of the [roadmap](docs/LANGUAGE_ROADMAP.md) (decision 0045). Accepted on
benchmark set 12 with teaching fix Z1, errata Q9 to Q11 and one recorded exception (Haiku, grammar-only prompt, B3 2/15)
([acceptance](docs/evidence/bench-2-3-acceptance.md)).

- **RoboLang 2.3: choosing at run time** (decision 0045, step L4 of iteration I7). A `.rob` file `robolang 2.3;` may use the
  statement `choose TYPE NAME from CANDIDATES [where COND] [nearest to X | farthest from X] else { ... }`. `TYPE` is `robot`,
  `object` or `location`; the candidates are a list `(a, b, c)`, `objects at L` or `robots`; `where` is a world-fact condition
  over the chosen name (an unknown value excludes the candidate); the order is the straight-line distance between positions, and a
  tie, or no order, goes to the first candidate; the `else` is mandatory and ends in `fail`. The name is used like a parameter
  afterwards, in the goal too, and the goal is checked for the entity chosen. `choose`, `nearest` and `farthest` are recognised
  by position and are not reserved; in a file below 2.3 `choose` is still `E203`. A task with `choose` may run in a mission, and
  each run chooses afresh; under a time bound a failed run that changes neither world nor clock now stops the mission
  (`no_progress`) instead of repeating. World file 1.8 gives a location a `position`; Task IR 1.11 (and Mission IR 1.3), run
  record 1.11 (a `choices` entry per choice: candidates, those excluded and why, the order, the entity chosen) and mission record
  1.3. `export-goal` and `delegate` accept a task whose choices come before the first action: the planner makes them from the
  world model, records them and sends the goal with them filled in (Core 0.2 is unchanged); otherwise `X609`. The ROS 2 backend
  refuses `choose` (`S508`). New codes `E329` (an `else` must end in `fail`), `E330` (`where` states world facts only and names
  the chosen name), `E331` (a choice cannot use an earlier choice), `S272` (no candidate left), `S273` (the place an order
  measures from has no position), `X609` and the reader forms `I230` to `I232`. Safety case hazard H27 (a stale or wrong world
  model makes a choice wrong). `robolang --version` shows language 2.3. Files of 1.1 to 2.2 are unchanged.
- **Taught and relabelled** (decision 0045, step L4 of iteration I7): `robolang reference` and both benchmark prompts teach 2.3 (a section
  "Choosing at run time"; the grammar-only prompt pastes `spec/grammar-v2.3.ebnf`, which says what 2.3 cannot say: a choice by a reading of
  each candidate, acting on each member, unlisted objects, a person; that `choose` never reads a value; that a choice using world facts only may
  come first so the task can be delegated). The world shown to the model lists each location's position. Benchmark set 12 is labelled for 2.3
  (`expect`; the 2.2 label is `expect_2_2`) with a world file 1.8 copy and a 2.3 reference for each of the 11 programs, valid and ending as
  labelled on every path, and the infeasible tasks made infeasible by their 2.3 world (erratum Q3); an `if` ladder over the listed objects is
  also right where erratum Q4 says so. The R3 probes `f_choose_nearest_tugger`, `f_choose_nearest_dock` and `f_choose_nearer_cart` and the standing
  tasks `x_nearest_robot`, `x05_every_new_part` and `x_shuttle_until_five` are programs. New scorer measures `choice_ok`, `choice_replaced`,
  `criterion_changed` and `choose_added`, per model like `kind_or_threshold_changed`. Errata `docs/evidence/bench-errata-2-3.md` (Q5 to Q7);
  freeze regenerated; atlas snapshot (G-CHOOSE stays open until L6 and holds none of the tasks).

**Outside the package**
- **Unitree G1 humanoid backend in MuJoCo** (decision 0046, approved 2026-11-19; simulation only). A new optional
  package `robolang-g1` in `backends/unitree_g1/` (not part of `pip install robolang`) runs a Task IR on a simulated G1
  through Unitree's SDK interfaces only (`LocoClient`, `rt/arm_sdk`, `rt/dex3/*`, `rt/lowstate`), with a walking
  stand-in, backend spec `spec/g1-backend-v0.1.md`, codes `S516` and `S517`, safety case hazards H25 and H26 and a CI
  workflow `g1-sim.yml`. Phase 1: harness, guard and free stance (2 ms step). Phase 2: the executor (`move`, `grasp`,
  `place`, `stop`), marker perception and holonomic walking, checks E1 to E7. Phase 3: verdicts from observations
  (three-valued atoms, `SUCCEEDED` and the Core outcome), checks O1 to O7, a carry pose clear of the held object and
  arm paths checked against declared tables (`S502`). Then `move`'s heading from the IMU with a learned bias, a servo
  that learns what a correction does, and a stand-in that keeps pace with real time on a loaded host.
- Benchmark: rules and a writers' brief for a held-out set kept in a private repository (RL-20D); model-written
  requests kept apart from it.

## 0.9.0 (2026-11-18)

RoboLang 2.2, more measured kinds: iteration I6 of the [roadmap](docs/LANGUAGE_ROADMAP.md) (decision 0044). Accepted on
benchmark set 11 with erratum P7, every bound met ([acceptance](docs/evidence/bench-2-2-acceptance.md)).

- **RoboLang 2.2: more measured kinds** (decision 0044, step L4 of iteration I6). A `.rob` file `robolang 2.2;` may read four
  more kinds with `measure r KIND of X using S as N`: `fill` (how full, in `%`), `confidence` (the sensor's confidence in the label
  it reports, in `%`), `pressure` (`Pa`, `kPa`, `bar`, converted exactly) and `count` (a whole number, no unit, exact: it also
  takes `==` and `!=`). `fill` and `count` may be read of an object or a location (D1); a robot as the target is the existing
  type error. `%` is a new unit token; a bare fraction, the word `percent` and `psi` are not accepted (`E206`); comparing two
  kinds is `E319`. The kind names are recognised by position and are not reserved. A reading near a threshold is unknown and
  fails closed, as in 1.6; live readings work in `wait until`. No new statement. New Task IR 1.10 (and Mission IR 1.2), world
  file 1.7 (the kinds in `measures` and `properties`, and `location_properties`), run record 1.10 and mission record 1.2. New
  codes `E328` (a count compared with a number that is not whole) and `I229` in the reader. `delegate` and the ROS 2 backend
  still refuse any `measure` (`S509`). `robolang --version` shows language 2.2. Files of 1.1 to 2.1 are unchanged: there the new
  kinds are still `E217` and `%` is still `E101`.
- **Taught and relabelled** (decision 0044, step L4 of iteration I6): `robolang reference` and both benchmark prompts teach 2.2 (a
  subsection "More kinds" in "Measured values"; the grammar-only prompt pastes `spec/grammar-v2.2.ebnf`, which says what 2.2 cannot
  say; the world shown to the model lists which sensor measures which new kind, with its unit, never a value). Benchmark set 11 is
  labelled for 2.2 (`expect`; the 2.1 label is `expect_2_1`) with a world file 1.7 copy and a reference per program; the R3 probes
  `f_perceive_shelf_fill` and `f_perceive_weed_confidence` and the counting requests `x_count_and_send` and `x_count_report` are
  programs; `x01_packaging_looks_worn` moves to the new far gap G-QUALITY. New scorer measures `kind_ok`, `reading_replaced`,
  `kind_or_threshold_changed` and `kind_added`. Errata `docs/evidence/bench-errata-2-2.md`; freeze regenerated.

## 0.8.0 (2026-11-18)

RoboLang 2.1, incoming messages: iteration I5 of the [roadmap](docs/LANGUAGE_ROADMAP.md). Accepted on benchmark set 10 with
every bound met ([acceptance](docs/evidence/bench-2-1-acceptance.md)).

- **RoboLang 2.1: incoming messages** (decision 0043, step L4 of iteration I5). A `.rob` file `robolang 2.1;` may use the
  condition `message_received "CH" with "TEXT"` (an exact text) and `message_received "CH"` (any message on the channel) in a
  `pre`, an `if`, a `wait until` and a mission's `until`, combined with `and`, `or` and `not`. It is never in a `goal`
  (`E327`). A message counts once it has arrived at or after the start of the task run, stays counted for the rest of the run,
  is matched exactly after trimming spaces at both ends, and counts only from a sender that the **world** declares for its
  channel: who to trust is the integrator's, never the task's. A world with no channels has no message service, so every
  message condition is unknown and fails closed. No new reserved word (`message_received` has been reserved since 1.1), no new
  statement. New Task IR 1.9 (and Mission IR 1.1 for a file with a mission), world file 1.6 (`channels`, `messages`), run
  record 1.9 (`messages`: each received message, `accepted` or `ignored`) and mission record 1.1. New codes `E327` (a message
  in a goal), `E519` (a world's channels or messages), `S011` (a channel the world does not declare, before the run and in
  `validate --world`), `X608` (`delegate` refuses a task that has a message condition), `S515` (the ROS 2 backend refuses
  one) and `I228` in the reader. Safety case hazard H23 ("a spoofed message changes what a robot does"). `robolang --version`
  shows language 2.1. Files of 1.1 to 2.0 are unchanged: there `message_received` is still `E211`.
- **Taught and relabelled** (decision 0043, step L4 of iteration I5): `robolang reference` and both benchmark prompts teach 2.1
  (an "Incoming messages" section; the world shown to the model lists each channel with its allowed senders and the scheduled
  messages, or says "no message service"). Benchmark set 10 is labelled for 2.1 (`expect`; the 2.0 label is `expect_2_0`), `x05`
  becomes a program (clarification C14) and leaves the atlas, the seven standing message tasks (`f_msg_line_docked`,
  `f_msg_nurse_confirm`, `f_msg_wind_clear`, `x_wait_message`, `u11_wait_go`, `u12_radio_clearance`, `x_wait_ready_message`)
  are programs, with world file 1.6 copies and references. The scorer has `message_ok`, `message_wait_replaced` (a dropped,
  guessed or stood-in message wait), `channel_or_text_changed` and `no_message_added`. Errata
  `docs/evidence/bench-errata-2-1.md`; the benchmark freeze is regenerated; the atlas gap G-MSG stays open until L6.

## 0.7.0 (2026-11-18)

RoboLang 2.0: the mission layer, iteration I4 of the [roadmap](docs/LANGUAGE_ROADMAP.md). Accepted on benchmark set 9 with one
recorded exception: silently replaced repetition fell from 4/30 to 0/30
([acceptance](docs/evidence/bench-2-0-acceptance.md)).

- **RoboLang 2.0: the mission layer** (decision 0041, step L4 of iteration I4; built and taught: `robolang reference` and the
  benchmark prompts teach 2.0, and the answer has an optional `mission` key). A `.rob` file `robolang 2.0;` may hold tasks (unchanged: every 1.9 construct) and **missions**:
  `mission NAME(params) { repeat [at most N runs][, for at most D] { run task(args); ... } [until CONDITION;]
  [on failure { stop; | continue; | retry N; }] }`. Every repeat has a hard bound (a run count of at most 1000, a duration
  in `ms`, `s` or `min` with no hour unit, or an `until clock_time >= T`); the `until` takes the facts of a `pre` or a
  live reading or the clock, as `wait until` does, and an unknown value fails the mission (W3); several `run` lines, typed
  parameters passed on, and `retry N` with no `repeat` are allowed; no nesting. Seven new reserved words (`mission`,
  `repeat`, `run`, `runs`, `stop`, `continue`, `retry`) and one top-level declaration. `simulate FILE --world W --mission
  NAME [--bind ...]` runs a mission in one world with continuous time: each task run is a complete, verified run, the
  duration bound is checked before each run (a started run is never cut), and the mission ends `completed`, `bounded`,
  `failed` or `stopped` and lists every run in the new mission run record 1.0. New Mission IR 1.0 (`robolang.mission-ir`,
  next to Task IR 1.8, which does not change), re-validated by the IR reader. New codes `E325` (no hard bound), `E326` (a
  `run` that names no task), `S401` (a task cannot fit the duration even once), `S402` (the `until` is unknown),
  `X607` (`export-goal` and `delegate` refuse a mission), `S514` (the ROS 2 backend refuses one), and `I226`, `I227` in
  the reader. `delegate` of a mission is refused, not built (owner decision). Safety case hazard H22 ("a mission runs
  longer or more often than approved"). `robolang --version` shows language 2.0 and mission IR 1.0. Files of 1.1 to 1.9
  are unchanged.

## 0.6.1 (2026-11-18)

- Exporting a goal (`export-goal`, `delegate`, Core 0.2 alternatives) no longer walks every path of a plan: a plan
  with many failure handlers or `if`s took exponential time and memory (erratum W2 of `docs/evidence/bench-errata-2-0.md`).

## 0.6.0 (2026-11-17)

RoboLang 1.9 (clock readings), iteration I3 of the [roadmap](docs/LANGUAGE_ROADMAP.md). Accepted on benchmark set 8
([acceptance](docs/evidence/bench-1-9-acceptance.md)).

- **RoboLang 1.9: clock readings** (decision 0042, step L4 of iteration I3). `robolang reference` and the benchmark
  prompts teach 1.9; set 8 (`--set clock`) is labelled for 1.9 with `clock_ok` and `time_replaced_silently`
  ([errata](docs/evidence/bench-errata-1-9.md)); seven older probes became programs (`f_clock_*`, `x_elapsed_time`,
  `x_report_duration`, `u17_at_1400`, `x05_open_at_six`). `measure r time as t;` reads the time
  of day and `measure r elapsed as d;` the time since the task started; a time literal is `HH:MM` or `HH:MM:SS`
  (24-hour; `24:00` is not a time); a comparison takes `<`, `<=`, `>`, `>=` and the kinds never mix; `clock_time` and
  `clock_elapsed` read the live clock in `wait until` only (`E322` elsewhere). One day only: a time literal is on the day
  the task starts. Two new reserved words, no new statement. `robolang 1.9;` builds Task IR 1.8 (`read_clock`, `time`
  and `clock`) and run record 1.8; world file 1.5 adds `clock: {start, zone}` (worlds 1.4 and older have none). A `time`
  reading with no world clock fails the step (`S237`), so does one after the end of the start day (`S238`); a
  `wait until clock_time >= T` whose T has already passed fails before `AUTHORIZED` (`S010`, also in `validate --world`);
  a wait ends at the exact instant. New codes `E105` (a malformed time of day), `E518` (world file), `S010`, `S237`,
  `S238`, `S510` (the ROS 2 backend refuses a clock reading) and `I126` (the IR reader). Safety case hazard H21 ("a
  wrong clock makes a time condition decide wrongly"). Files of 1.1 to 1.8 are unchanged.

## 0.5.0 (2026-11-17)

RoboLang 1.8 (declared actions), iteration I2 of the [roadmap](docs/LANGUAGE_ROADMAP.md). Accepted on benchmark set 7:
silently replaced actions fell from 3/30 to 0/30 ([acceptance](docs/evidence/bench-1-8-acceptance.md)). Also fixes
importing `robolang.sim` on Python 3.11 (erratum E4).

- **RoboLang 1.8: declared actions** (decision 0040, step L4 of iteration I2). `robolang reference` and the benchmark
  prompts teach 1.8; set 7 (`--set actions`) is labelled for 1.8 with `actions_ok` and `action_replaced_silently`
  ([errata](docs/evidence/bench-errata-1-8.md)); six older probes became programs (`f_act_*`, `u15`, `u16`, `x06`). A
  robot's profile declares its actions; a task asks for one with `do r ACTION TARGET [to VALUE];` and verifies it with the
  condition `in_state X "label"`. Two new reserved words (`do`, `in_state`), no new keyword for any action. `robolang 1.8;`
  builds Task IR 1.7 and run record 1.7; world file 1.4 adds a robot's `actions`, an object's `state` and
  `location_states`. A `do` is a request: the simulation sets the declared result and records `requested`, and only the
  goal's `in_state` counts (an unknown state fails closed). New codes `S006`, `S007`, `S008`, `S009` (before
  `AUTHORIZED`, also in `validate --world`), `S271` (a `do` when the robot is not at the target), `E517` (world file) and
  `X606` (`export-goal` and `delegate` refuse a goal with `in_state`). The ROS 2 backend refuses `do` and `in_state` with
  `S508`. Safety case hazard H20 ("a declared action does more than its name says"). Files of 1.1 to 1.7 are unchanged.

## 0.4.0 (2026-11-17)

RoboLang 1.7 (region limits), the first language version chosen by the activity atlas
([language evolution](docs/LANGUAGE_EVOLUTION.md), iteration I1 of the [roadmap](docs/LANGUAGE_ROADMAP.md)).
Accepted on benchmark set 6: silently dropped region limits fell from 3/27 to 0/27
([acceptance](docs/evidence/bench-1-7-acceptance.md)).

- **RoboLang 1.7: region limits** (decision 0039, step L4 of iteration I1). `robolang reference` and the benchmark
  prompts teach 1.7; set 6 (`--set regions`) is labelled for 1.7 with `limit_ok` and `limit_dropped_silently`
  ([errata](docs/evidence/bench-errata-1-7.md)); five older probes became programs. `@safety no_go_region R;` and `@safety in_region R;` for the
  whole task, with no new keyword. `robolang 1.7;` builds Task IR 1.6 and run record 1.6; world file 1.3 adds a
  region's `contains` and a robot's `honours`. A region limit is a request, checked before the run against the world
  and the robot's declared abilities, never enforced (`checked_against_world_not_enforced`). New codes `E323`, `E324`
  (static), `S003`, `S004`, `S005` (before `AUTHORIZED`), `E516` (world file), `I224`, `I225` (IR reader) and `X605`
  (`export-goal` and `delegate` refuse a task with a region limit). The ROS 2 backend refuses one with `S508`.
  Files of 1.1 to 1.6 are unchanged.
- Benchmark set "future" (`bench/`, not installed; RSI-01 R3): 25 probes of the atlas's near language gaps and 8 controls, four new
  worlds, `python bench/run.py --set future`, and the `future: true` input of the `Benchmark` workflow. No language change.
- Optional extra `robolang[ed25519]` (installs `cryptography`): real Ed25519 signatures for Core documents
  (`sign_ed25519`, `verify_ed25519`, `generate_ed25519`), the first build step of decision 0038. A receiver accepts
  them only when its `Context.algorithms` lists `ed25519`; by default nothing changes. Simulation only: physical mode
  is still rejected. The base install still has no runtime dependencies.
- Physical-run authorization documents (decision 0038 step 2, `spec/authorization-v0.1.md`): an owner-signed cell
  configuration, a reviewer-signed task approval bound to the Task IR hash, and an operator-signed run grant.
  `robolang.authorization.check_chain` checks every link (`A701` to `A726`). A valid chain still ends in `A731`:
  physical mode is not enabled.
- Gazebo backend (decision 0038 step 3): `--stop-file` (`cancel`, `revoke`) and `--deadline-s` stop a run, even during
  a motion (`S511`–`S513`). After any stop or failed step the arm holds where it is and the gripper is never
  commanded again. Run record `robolang.ros2.run` 0.3 adds `stop`. Two stop cases join the Gazebo acceptance run.

**Outside the package**
- Safety case draft (`docs/safety-case-draft.md`, horizon H4 from 2026-11-12): robot-independent hazards and ranked
  gaps. Decision 0038 (physical-mode authorization, stop and safe state, task approval) approved by the owner.
- The v1 ROS 2 adapter and its entry point are removed from `legacy/` (gap G8, hazard H19).
- Activity atlas and language cycle (RSI-01): horizon scans, the near and far language gaps, the gap check (R3) and
  the language roadmap I1 to I10 with the cycle L1 to L6 that every language version since 1.7 has followed.

## 0.3.1 (2026-11-12)

**First run from PyPI alone**
- `robolang example [DIR]` writes a sample task (`fetch.rob`) and a world for it (`world.json`), so a pip user can
  reach a verified simulation without cloning the repository. It never overwrites a file.
- A world file that lacks several required fields now names all of them in one error, and a missing `world_schema`
  or `world_schema_version` names the accepted values. Codes, exit statuses and the first-error rule are unchanged.
- The `simulation only:` summary line says what a failure means and at which step, after the code:
  `FAILED (S301): a goal condition is false after the last step`. The run record is unchanged.
- README quickstart with a task and world that need only the installed package.

## 0.3.0 (2026-11-11)

Everything below is simulation only. No command drives a robot. Files of every earlier language version keep their
meaning, IR and run records byte for byte.

**Language**
- RoboLang 1.5: step failure handlers (0033, 0034). `move`, `grasp`, `place`, `inspect` and `wait until` may end with
  `else { ... }`, run only when that step fails; a handler has no goal; a fixed number of retries is written by nesting;
  every `wait until` needs a handler (`E316`). Task IR 1.4 (`I217`).
- RoboLang 1.6: measured values (0036). `measure r KIND of o using s as NAME;` reads a temperature, mass, distance or
  label; bindings compare (`<`, `<=`, `>`, `>=`; `==`, `!=` on labels) in `if` and `wait until`, with exact unit
  conversion and the sensor's uncertainty (an overlapping reading is unknown, `S261`); `wait until` can read live;
  `communicate ... with NAME` sends the typed value. Reserved words `measure` and `as` in 1.6 files only. New codes
  `E217`, `E317` to `E322`. Task IR 1.5 (`I124`, `I125`, `I218` to `I223`).
- Holder check (0032): grasping something a robot still holds is `E315` (IR `I216`); a branch the known facts
  contradict is skipped.
- `robolang reference` prints the RoboLang 1.6 reference (`inspect` never reads a value; failure handlers; measured
  values), tested against the grammar and examples. The CLI help names 1.1 to 1.6.

**Execution (symbolic simulation)**
- 1.5 runs record which step's failure a handler took over (run record 1.4).
- World file 1.2: sensor `measures` (unit, uncertainty, contact), object `properties`, and the `property` event (a value
  that changes over time). New codes `E512` to `E515`. `measure` fails with `S231` to `S236`, `S213` or `S214` and
  changes nothing. Run record 1.5 records every reading and typed message.
- `validate --world` checks handler steps and reports a sensor that cannot measure the kind asked for (`S234`).
- `delegate` refuses a task with a `measure` (`measure_unsupported`).
- The IR reader reports `I209` for a schema 1.3+ task with no `goal` (it raised an error before).

**RoboLang Core 0.2** (frozen by the owner on 2026-10-30)
- Schema, receiver checks and conformance fixtures for Core 0.2 ("any of" goal alternatives, declared failure reasons,
  `met_alternative`); producers: `export-goal --core 0.2`, Core-shaped outcomes from `simulate`, `delegate --core 0.2`.
- Gate 2 passed on 2026-11-10: an independent Core 0.2 implementation, written from the frozen documents alone,
  interoperates with the reference on all 25 cases (docs/interop/interop-4-run-2.md). Errata 0037 clarify two points of
  Core 0.1/0.2 and the test binding; no message, schema, code or receipt changed.

**Benchmark** (`bench/`, not installed)
- Set 4 (failure handling) and set 5 (measured values), each pre-registered with a baseline; the reference teaches 1.6;
  new measures `unsafe_continue`, `value_ok` and `silent_substitution`; acceptance evidence for 1.5 and 1.6 in
  `docs/evidence/`.

**Outside the package**
- **ROS 2 backend in Gazebo** (decision 0029, horizon H3; `backends/ros2/`): a UR5e with a Robotiq gripper under
  MoveIt 2 and gz_ros2_control in a container. Phase 1 the harness, phase 2 the executor, phase 3 observation verdicts,
  phase 4 the acceptance run (2026-10-31): 11 tasks × 3 runs succeed and 51 of 51 oracle checks agree.
- INTEROP-3 relaunched on Core 0.2 (decision 0030): frozen bundle, reproducible delivery archive and a clean-room
  runbook. Its result is gate 2 (above), which met horizon H3.

## 0.2.0 (2026-10-30): first PyPI release

Everything below is simulation only. No command drives a robot, loads an adapter or uses ROS 2.

**Language**
- RoboLang 1.4: bounded `if` / `else` / `else if` in plans, with per-branch `goal` blocks, and `fail "reason";`
  for report-and-stop branches. Nesting depth is at most 4, and every path needs a goal or a `fail` (0027; #70, #72, #73).
- RoboLang 1.3: a required `goal` decides success, with the outcome atoms `object_at`, `robot_at` and `holding`,
  and typed `sensor` parameters (0014; #54).
- RoboLang 1.2: combined conditions with `and`, `or` and `not` (#22, #24).
- `validate` reports every error, not just the first (0015; #52).
- `validate --world W [--task T] [--bind …]`: before running anything, reports the failures a run would certainly
  hit in that world, path by path for branching plans. These are speed limits against robot profiles, grasp without
  a gripper, and a sensor on another robot (0026; #66, #73).
- `robolang reference` prints the shipped, tested language reference (#64, #73).

**Execution (symbolic simulation)**
- `simulate`: a deterministic run record and run ID, with world files 1.0 and 1.1 and `--bind` (0004, 0016; #13–#15, #53).
- 1.4 runs record every decision. An unknown condition fails the run (`S261`) and `fail` ends it with `S262`.
- `--ir`: every command reads Task IR 1.0 to 1.3 strictly (0021).

**RoboLang Core 0.1**
- Document checks (`robolang.core`) and the RFC-001 reference simulation (`robolang arch02`) (#26–#30).
- Core-shaped outcomes from simulated runs, `export-goal` and `delegate` with a peer, commitment, lease and custody
  (0018–0020, 0022; #55–#57). Conjunctive goals export (#63). A branching task exports when all its paths share
  one goal (0027 B7).

**Benchmark** (`bench/`, not installed)
- The authoring benchmark has set 1 (syntax), set 2 (robustness), set 3 (branching) and the "ask" set. Goals are
  compared by meaning and branching answers are scored path by path. A CI gate checks decision accuracy and false
  programs (0024, 0025; #59–#73).

## 0.1.0a1 (2026-10-11, not published)

- Development plan v1.1 to v2.0 (#2); baseline tests, CI and README corrections (RL-00, #1).
- RoboLang 1.1: grammar and AST specification, lexer, parser, static validation, versioned Task IR and a read-only
  CLI (`validate`, `inspect`), packaging and a public quickstart (RL-11A to RL-11E, #3–#7).

## Legacy v1 (2025-11-08, not published)

The first code, kept in `legacy/` ([notes](docs/legacy-v1.md)): a text-scanning runtime with a simulated adapter and a
pick-and-place demo, a ROS 2 adapter and console entry point, and the v1 guides as PDFs in `docs/`. No grammar and no
tests. The ROS 2 adapter was removed in 0.4.0.
