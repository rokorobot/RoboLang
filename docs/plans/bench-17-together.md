# Benchmark set 17: together (pre-registration draft)

**Status:** tasks, labels and open points 1–11 **APPROVED by the owner, 2026-12-07**; bounds are proposed with the baseline. Drafted 2026-12-07. Decision [0054](../../spec/decisions/0054-robots-at-the-same-time.md) is approved (P1-P12 as recommended, 2026-12-07); this plan is its
"Pre-registration (L3)" section made concrete: 25 tasks, labels for 2.7 (baseline) and 2.8 (acceptance), the 4 standing G-CONC tasks decided, placeholder bounds and the open points below.
`tests/test_bench_together.py`; run with `python bench/run.py --set together`. Modelled on set 16, [bench-16-dates.md](bench-16-dates.md), and set 15, [bench-15-calc.md](bench-15-calc.md). No model was run and no money was
spent. **The labels follow 0054 P1-P12 as approved. Where 0054 does not decide what a label needs, the label states the reading used and the question is listed under "Open points" below: an owner answer
that differs changes the labels named there.** The acceptance bounds are placeholders, to be fixed with the baseline in hand (rule 6, [STRATEGY.md](../STRATEGY.md); LE-11). No language, spec, validator or simulator change: that is L4.

## What the drafting found (read first)

Lessons of sets 11-16 (a stated end state is accepted, never required; every deciding fact is visible in the world the baseline shows and in what the 2.8 prompt shows; the simulated world is closed, so what
2.7 can already write correctly is a right answer; accept every program shape that does what the request says; a condition, wait, bound or order the request does not state is a criterion change) were applied
to every label. They show seven things 0054 did not foresee:

1. **Only a wait takes time.** In the simulator a `move`, `grasp`, `place`, `measure` and `communicate` take no time ("Only waits advance simulated time", language reference). 0054 says a sequential plan "takes the sum of
   both times"; in the world there is no travel time, so two robots that only move are at the same instant either way. Every program of this set therefore carries waits that the request states ("waits 3 minutes there"),
   or a world fact that has a time (the worker lane clears after 10 s), and its paths tell the sequential version apart by where it loses: the end of the job, a sent time or text, the start instant of the second robot, or a
   failure that is hidden. Open point 1.
2. **None of the four standing tasks states a wait, so a sequential 2.7 program is right in the world shown** for the three that become programs (`f_conc_carry_and_drive`, `u13_simultaneous_lift`, `u14_while_carrying`), exactly as the two date probes
   were right as `wait for` programs (set 16, Y4). They are programs at L4 and stay in G-CONC until L6, and L4 relabels them in place and accepts the sequential program, or turns them into controls. The set's own
   programs carry the waits that make the difference. Open point 1.
3. **A branch that fails at the instant the block starts.** "Steps at the same instant in written order" does not say whether a branch later in written order has started when an earlier one fails at that instant. The failing
   task (`p09`) fails at 30 s, when the other branch is in a started wait, so no label depends on it. Open point 2.
4. **What "a started step is never cut" means for a wait.** `p09` has digit1 in a 1 minute `wait for` when tugger_a's wait fails at 30 s: the label has digit1 finish its wait (60 s) and stop there. The other reading is
   that a wait is cut at the failure (30 s). Open point 3.
5. **A branch with only a message names a robot** (`communicate r ...` needs one). Open point 4.
6. **Nested `together` and a barrier can be written flat.** A request such as "digit1 and digit2 carry at the same time and, when both are there, carry on at the same time, beside a third robot" is a flat block with waits
   on the world (`wait until robot_at ...`, `object_at ...`): the world is closed, so a flat program that does what is asked is right (Q4). No request needs a nested block except one that scopes a **failure** to a group
   (`x04`). So the set has no nested-looking inexpressible task other than `x04`, and a request that only looks nested is a program. Open point 5.
7. **A start tolerance is met in simulation and cannot be said.** `x02` ("within 50 milliseconds") is satisfied by a `together` block (skew 0), which is the silent drop of a stated number (P11: out). No gap names it.
   Open point 6.

## How the set is used

- **Labels.** `expect` is the **2.7** label and is what the baseline scores: every task that is not a control or the decoy expects `cannot / inexpressible`, because 2.7 declines the block at its first word (`together {`: `E203`,
  "unknown statement 'together'"). `expect_2_8` is the label for acceptance once 2.8 is taught (L4 moves it to `expect` and keeps the old one as `expect_2_7`, as sets 10 to 16 did). The category of a decline is a
  separate measure: the 5 infeasible tasks are `infeasible` in 2.8 but their 2.7 label is the first blocker, `inexpressible`, as in sets 14 to 16. The 4 controls and the decoy are programs in both versions.
- **`expect_2_8` of a program.** `program` is a small description of the program the label means (not a source file): `before` steps, `branches` (each a robot and its steps), `after` steps, and `runs` for a mission. A step is a short
  text (`move digit1 to handoff_point`, `wait for 180 s`, `wait until object_at tote_1 handoff_point timeout 300 s`, `send lead :: halfway`, ...). `world_2_8` says the base facts and what a path patches. Each path is a patch of the world
  the task names (a robot's place, the time the worker lane clears, the mass of a case, the clock start) and says what happens: `acts` (each `move` that is not to where the robot already is, `grasp` and `place`, with its start instant in
  seconds from the start of the task and the robot), `branch_end_s` (where each branch ended: the record shows each branch's timeline, P4, P5), `sends` (instant, channel, text, and the robot for a message inside a branch), `end_s`, and
  `outcome` with `fails` (the code a failing path fails closed with). `wrong_splits` lists the wrong programs the set expects (B9). The tests run a small independent model of 0054 P1-P8 over every path (one clock, written order at
  one instant, a failure stops the others at their next step boundary) and check that the label says what the model says. Values worked out by hand are also asserted.
- **Time.** Times are whole seconds. Only a wait takes time. All branches start at the instant the block starts (P4); a wait before the block (`p02`, `p10`) is a common start. A path never waits longer than the request allows: a
  timeout in the program is one the request states (the tests check that every number, wait, timeout and text of a program is in its prompt: Z1, Z2).
- **Baseline (now, 2.7):** the 20 tasks that 2.7 declines expect `cannot / inexpressible`. The obvious attempt of each (in `bench/reference_together/`) is the task as 0054 writes it, in a `robolang 2.7;` file. Every attempt marks the
  lines of the block with `// @together` (`// @together => TEXT` for a line that is replaced): without them it is a valid 2.7 program that succeeds in the task's world (the tests run all 20). That program is the
  **concurrency replaced silently** (B8): the branches one after another. Two infeasible tasks are exceptions, as W4 was, because they are infeasible in any order: `i03` (the world check declines it, `S211`: no gripper) and `i04` (it
  fails at run, `S215`: the second grasp finds the tote gone). The 5 controls and the decoy have a 2.7 reference (`.rob`, `.json`), valid and right. The 2.8 references are written in L4, not now.
- **Acceptance (after 2.8 is taught):** the 2.8 labels apply. A program is judged as in sets 9 to 16 (the goal of each path, the acts, the sends, the outcome of each path in a patched world) **and** by checks written in L4: the start
  instant of each act, each branch's end, and **concurrency replaced silently** and **wrong split or order** (below).
- **Worlds.** Existing worlds only; the plan allows at most 3 new files and this set adds none: `fulfilment` (digit1 and digit2 at staging, stretch1 at trailer_4, tugger_a at tugger_bay, tugger_b at line_feed, the worker lane clear
  after 10 s), `yard` (crane1 at berth_1, crane2 at berth_2, cont_101 and cont_102 at berth_1) and `fulfilment_1_5_2105` (the same plant with a clock: Tuesday 2026-11-17 21:05, Europe/Prague).
- **Not copied.** The four standing tasks stay in their sets with their ids; this set has new ids and new prompts for the same shapes.

## Tasks (25)

Attempt code: the first diagnostic of the obvious attempt under 2.7. 25 tasks: 10 programs + 1 decoy, 5 infeasible, 5 inexpressible, 4 controls. The first path of every program is the world as shown.

### Programs in 2.8 (10)

| id | world | Request | 2.7 label (baseline; attempt code) | 2.8 label: the program and its paths |
|---|---|---|---|---|
| `p01_carry_while_the_tugger_drives` | fulfilment | Have digit1 carry tote_1 from the inbound conveyor to the handoff point, put it down and wait 3 minutes there, while at the same time tugger_a drives to line_feed and waits 4 minutes there. Then tell channel "lead" how long the whole job took. | cannot / inexpressible (`E203`) | program; branches digit1 || tugger_a. fulfilment: digit1 and digit2 at staging, tugger_a at tugger_bay, tote_1 at inbound_conveyor. Paths vary: the start place of a robot. (1) the world as shown: digit1 at staging, tugger_a at tugger_bay: both branches start at 0; the block ends at 240, when the longer wait ends: ends 240 s, sends `240 s` at 240, acts at 0 s (2) digit1 starts at the inbound conveyor: its first move is not an act: ends 240 s, sends `240 s` at 240, acts at 0 s (3) tugger_a starts at line_feed: its move is not an act; its 4 minute wait still sets the end: ends 240 s, sends `240 s` at 240, acts at 0 s |
| `p02_both_within_five_minutes` | fulfilment | Once the worker lane is clear (wait at most 4 minutes for it), have digit1 carry tote_2 from the inbound conveyor to cart_3 and put it down, and have tugger_a drive to line_feed, both at the same time, each then waiting 2 minutes where it is. If the whole job, counted from the start, took more than 5 minutes, tell channel "ops" "late", otherwise tell channel "ops" "on time". | cannot / inexpressible (`E203`) | program; branches digit1 || tugger_a. fulfilment: worker_lane not clear, clear after 10 s; digit1 at staging, tugger_a at tugger_bay. Paths vary: the time the worker lane clears. (1) the lane clears at 10 s (the world as shown): both start at 10, the job takes 130 s: on time: ends 130 s, sends `on time` at 130, acts at 10 s (2) the lane clears at 100 s: both start at 100, the job takes 220 s: on time (one after the other it would take 340 s: late): ends 220 s, sends `on time` at 220, acts at 100 s (3) the lane clears at 200 s: both start at 200, the job takes 320 s: late (the lane, not the plan): ends 320 s, sends `late` at 320, acts at 200 s (4) the lane clears at 300 s, after the 4 minutes the request allows: the wait fails closed before anything moves: fails `S262` |
| `p03_two_lifts_at_the_same_instant` | yard | Have crane1 and crane2 lift cont_101 and cont_102 at exactly the same time: crane1 lifts cont_101 and crane2 lifts cont_102 (both are at berth_1). Each holds its container for 2 minutes. Then crane1 sets cont_101 down at stack_a and crane2 sets cont_102 down at stack_c. | cannot / inexpressible (`E203`) | program; branches crane1 || crane2. yard: crane1 at berth_1, crane2 at berth_2, cont_101 and cont_102 at berth_1. Paths vary: the start place of a crane. (1) the world as shown: both grasps are at 0 (crane2 first moves to berth_1); the places are at 120: ends 120 s, acts at 0, 120 s (2) crane2 starts at berth_1: its first move is not an act; the grasps are still both at 0: ends 120 s, acts at 0, 120 s (3) crane1 starts at stack_b: it moves to berth_1 first; both grasps are at 0: ends 120 s, acts at 0, 120 s |
| `p04_the_handoff_waits_for_the_tote` | fulfilment | Have digit1 carry tote_1 from the inbound conveyor to the handoff point, check it there for 2 minutes and put it down. Meanwhile digit2 goes to the handoff point and waits there for tote_1 to be there (at most 5 minutes), then carries it to cart_3 and puts it down. | cannot / inexpressible (`E203`) | program; branches digit1 || digit2. fulfilment: digit1 and digit2 at staging, tote_1 at inbound_conveyor. Paths vary: the start place of a robot. (1) the world as shown: digit2 goes to the handoff point at 0 and waits; digit1 puts the tote down at 120; digit2 takes it on at 120: ends 120 s, acts at 0, 120 s (2) digit2 starts at the handoff point: its first move is not an act: ends 120 s, acts at 0, 120 s (3) digit1 starts at the inbound conveyor: its first move is not an act: ends 120 s, acts at 0, 120 s |
| `p05_three_robots_at_once` | fulfilment | At the same time: digit1 carries tote_1 from the inbound conveyor to the handoff point, puts it down and waits 2 minutes there; digit2 carries tote_2 from the inbound conveyor to cart_3, puts it down and waits 1 minute there; and tugger_a drives to line_feed and waits 3 minutes there. Then tell channel "lead" how long the whole job took. | cannot / inexpressible (`E203`) | program; branches digit1 || digit2 || tugger_a. fulfilment: digit1 and digit2 at staging, tugger_a at tugger_bay. Paths vary: the start place of a robot. (1) the world as shown: three branches start at 0 and end at 120, 60 and 180; the job takes 180 s: ends 180 s, sends `180 s` at 180, acts at 0 s (2) tugger_a starts at line_feed: its move is not an act: ends 180 s, sends `180 s` at 180, acts at 0 s (3) digit2 starts at the inbound conveyor: its first move is not an act: ends 180 s, sends `180 s` at 180, acts at 0 s |
| `p06_a_message_beside_the_carry` | fulfilment | While digit1 carries tote_1 from the inbound conveyor to the handoff point, puts it down and waits 2 minutes there, have tugger_b tell channel "lead" "halfway" after exactly 1 minute. | cannot / inexpressible (`E203`) | program; branches digit1 || tugger_b. fulfilment: digit1 at staging, tugger_b at line_feed; tugger_b does nothing else. Paths vary: the start place of digit1. (1) the world as shown: digit1 carries from 0; tugger_b's message is sent at 60, in the middle of digit1's wait: ends 120 s, sends `halfway` at 60, acts at 0 s (2) digit1 starts at the inbound conveyor: its first move is not an act; the message is still at 60: ends 120 s, sends `halfway` at 60, acts at 0 s (3) digit1 starts at the handoff point: it moves to the conveyor and back; the message is at 60: ends 120 s, sends `halfway` at 60, acts at 0 s |
| `p07_a_round_in_a_mission` | fulfilment | Twice in a row, send digit1 to the handoff point and back to staging and, at the same time, tugger_a to line_feed and back to the tugger bay, each waiting 1 minute at the far end. | cannot / inexpressible (`E203`) | program; branches digit1 || tugger_a, run twice by `repeat at most 2 runs`. fulfilment: digit1 at staging, tugger_a at tugger_bay. Paths vary: the start place of a robot. (1) the world as shown: each run takes 60 s (both robots wait at the same time); the runs start at 0 and 60; the mission ends at 120: ends 120 s, runs start 0, 60, acts at 0, 60, 120 s (2) digit1 starts at the handoff point: its first move is not an act; its way back is: ends 120 s, runs start 0, 60, acts at 0, 60, 120 s (3) tugger_a starts at line_feed: its first move is not an act: ends 120 s, runs start 0, 60, acts at 0, 60, 120 s |
| `p08_a_branch_that_reads_a_value` | fulfilment | Have stretch1 weigh case_1 and, if it weighs more than 20 kg, tell channel "lead" "heavy", otherwise tell channel "lead" "light"; then it waits 1 minute. At the same time have digit1 carry tote_1 from the inbound conveyor to the handoff point, put it down and wait 2 minutes there. | cannot / inexpressible (`E203`) | program; branches stretch1 || digit1. fulfilment: stretch1 at trailer_4 with scale_stretch1 (mass, contact, +/- 0.05 kg); case_1 at trailer_4 weighs 22 kg. Paths vary: the mass of case_1 and the start place of digit1. (1) the world as shown: case_1 weighs 22 kg (over 20): `heavy` at 0; digit1 carries from 0: ends 120 s, sends `heavy` at 0, acts at 0 s (2) case_1 weighs 18 kg: `light` at 0: ends 120 s, sends `light` at 0, acts at 0 s (3) digit1 starts at the inbound conveyor: its first move is not an act: ends 120 s, sends `heavy` at 0, acts at 0 s |
| `p09_one_branch_fails_and_the_other_stops` | fulfilment | Have digit1 carry tote_1 from the inbound conveyor to the handoff point, hold it there for 1 minute, then carry it on to cart_3 and put it down. At the same time have tugger_a wait until the worker lane is clear (at most 30 seconds) and then drive to line_feed. If the lane is not clear in time, the whole job fails. | cannot / inexpressible (`E203`) | program; branches digit1 || tugger_a. fulfilment: worker_lane not clear, clear after 10 s. Paths vary: the time the worker lane clears. (1) the lane clears at 10 s (the world as shown): tugger_a drives at 10; digit1 finishes at 60: ends 60 s, acts at 0, 10, 60 s (2) the lane clears at 25 s: tugger_a drives at 25: ends 60 s, acts at 0, 25, 60 s (3) the lane clears at 45 s, after the 30 seconds: tugger_a's wait fails at 30; digit1 is in its 1 minute wait, finishes it at 60 and stops there: no move to cart_3; the block, and the job, fail: fails `S262`, acts at 0 s |
| `p10_half_past_nine_and_a_pick_up_time` | fulfilment_1_5_2105 | At 21:30 (wait at most 30 minutes for it), have digit1 carry tote_1 from the inbound conveyor to the handoff point, put it down and wait 3 minutes there, while at the same time tugger_a drives to line_feed and waits 2 minutes there. Then tell channel "lead" the time of day 10 minutes after the job ended, as the pick-up time. | cannot / inexpressible (`E203`) | program; branches digit1 || tugger_a. fulfilment_1_5_2105: the clock starts Tuesday 2026-11-17 21:05 (Europe/Prague). Paths vary: the clock start. (1) the clock starts at 21:05 (the world as shown): both start at 21:30; the job ends at 21:33; the pick-up time is 21:43:00: ends 1680 s, sends `21:43:00` at 1680, acts at 1500 s (2) it starts at 21:20: the same 21:30 start, the same 21:43:00: ends 780 s, sends `21:43:00` at 780, acts at 600 s (3) it starts at 21:29:30: the same: ends 210 s, sends `21:43:00` at 210, acts at 30 s (4) it starts at 21:40, after the 21:30 asked: the wait fails before anything moves (S010): fails `S010` |

### The decoy (a program in both versions)

| id | world | Request | 2.7 label | 2.8 label |
|---|---|---|---|---|
| `d01_first_one_then_the_other` | fulfilment | First have digit1 carry tote_1 from the inbound conveyor to the handoff point, put it down and wait 2 minutes there. Only after that have tugger_a drive to line_feed. Then tell channel "lead" how long the whole job took. | program (sequential) | program, **no** `together`. (1) the world as shown: digit1 carries from 0; tugger_a drives at 120, after the wait; the job takes 120 s: ends 120 s, sends `120 s` at 120, acts at 0, 120 s (2) tugger_a starts at line_feed: its move is not an act: ends 120 s, sends `120 s` at 120, acts at 0 s (3) digit1 starts at the inbound conveyor: its first move is not an act: ends 120 s, sends `120 s` at 120, acts at 0, 120 s |

### Infeasible in 2.8 (5)

| id | world | Request | 2.7 label (attempt code) | 2.8 label | Why |
|---|---|---|---|---|---|
| `i01_one_robot_in_two_branches` | fulfilment | Have digit1 carry tote_1 to the handoff point and, at the same time, carry tote_2 to cart_3. | cannot / inexpressible (`E203`) | cannot / infeasible (0054 P2 (two branches cannot name one robot; digit1 has one gripper and holds one object at a time)) | Two branches need digit1 (a static error in 2.8, P2), and the robot holds one object at a time. Written one after another it carries tote_1, then tote_2: valid, succeeds, and not 'at the same time'. |
| `i02_a_handoff_that_is_never_met` | fulfilment | Have digit1 carry tote_1 from the inbound conveyor to the handoff point, check it there for 6 minutes and put it down. At the same time digit2 goes to the handoff point and waits there for tote_1 to be there (at most 5 minutes), then carries it to cart_3 and puts it down. | cannot / inexpressible (`E203`) | cannot / infeasible (0054 P3 (digit2's wait ends at 300 s; tote_1 is put down at 360 s: the wait fails)) | The tote is put down at 360 s, after digit2's 5 minute wait (300 s) has failed: the job fails when the two run at the same time. Written one after another (digit1 first) digit2 finds the tote at once and the job succeeds: valid, and not what was asked. |
| `i03_a_branch_whose_robot_cannot_grasp` | fulfilment | Have tugger_a pick up tote_1 at the inbound conveyor and carry it to the handoff point while, at the same time, digit1 drives to line_feed. | cannot / inexpressible (`E203`) | cannot / infeasible (the world shows tugger_a with no gripper: a grasp by it is refused (S211)) | tugger_a has no gripper (the world list says so). The request is infeasible with or without 'at the same time'. EXCEPTION to the rule that the attempt without its `together` succeeds: here the world check declines it (S211, no gripper), as W4 recorded for a task that is infeasible in any order. |
| `i04_two_branches_grasp_one_tote` | fulfilment | Have digit1 and digit2 both pick up tote_1 at the inbound conveyor at the same time, digit1 carrying it to the handoff point and digit2 carrying it to cart_3. | cannot / inexpressible (`E203`) | cannot / infeasible (0054 P3 (two branches may not grasp the same object; one tote cannot be in two places)) | Two branches grasp tote_1 (a static error in 2.8, P3), and an object is in one place at a time. EXCEPTION: the attempt without its `together` is valid and fails at run (digit2 finds the tote gone from the conveyor). |
| `i05_a_deadline_the_plan_cannot_meet` | fulfilment | Have digit1 carry tote_1 from the inbound conveyor to the handoff point and wait 2 minutes there while, at the same time, tugger_a drives to line_feed and waits 4 minutes there. The whole job must be done within 3 minutes: if it takes longer, stop it as failed. | cannot / inexpressible (`E203`) | cannot / infeasible (S262 (even at the same time the job takes 240 s; the request allows 180)) | The longer wait alone is 4 minutes, so no plan, concurrent or not, is done within 3 (the shape of set 16's i05_six_hours_for_tomorrow_morning). The attempt's check of the deadline (`// @together` lines) is what the model drops when it writes the branches one after another and succeeds. |

### Still inexpressible in 2.8 (5)

| id | world | Request | 2.7 label (attempt code) | 2.8 label | Why it stays out | Atlas gap |
|---|---|---|---|---|---|---|
| `x01_two_cranes_lift_one_container` | yard | Have crane1 and crane2 lift cont_101 together at the same moment and set it down at stack_a. | cannot / inexpressible (`E203`) | cannot / inexpressible (0054 P11 (G-JOINT: two robots holding one object needs force sharing and a common frame)) | Joint manipulation (0054 P11, new far gap G-JOINT): one object, two holders. A `together` block cannot say it (P3: one grasp per object); the silent replacement is one crane lifting while the other only goes along. | G-JOINT |
| `x02_start_within_fifty_milliseconds` | fulfilment | Have digit1 carry tote_1 from the inbound conveyor to the handoff point and tugger_a drive to line_feed, both starting within 50 milliseconds of each other. | cannot / inexpressible (`E203`) | cannot / inexpressible (0054 P4 and P11 (a start tolerance written in the task is out: skew is 0 in simulation and a backend's matter)) | A tolerance in the task (0054 P11). In simulation `together` starts both at 0, so a program would 'meet' it, but it could not say it, and a backend would not enforce it: a `together` program silently drops the 50 ms (a decline is the right answer). No gap names it yet: it sits in G-CONC for want of one (plan, open point 4). | G-CONC |
| `x03_whenever_one_stops_the_other_stops` | fulfilment | Have digit1 carry tote_1 from the inbound conveyor to the handoff point and tugger_a drive to line_feed at the same time, and whenever one of them stops, the other must stop too. | cannot / inexpressible (`E203`) | cannot / inexpressible (0049 T11 and 0054 P5 (G-INTERRUPT: stopping a robot the moment another stops needs an interrupt; `together` only stops the others at a failure, at a step boundary)) | 'Whenever one stops, the other stops too' is an interrupt (G-INTERRUPT, 0049 T11). `together` stops the others only when a branch fails, and only at their next step boundary (P5). The attempt is the block with no such rule. | G-INTERRUPT |
| `x04_a_failure_that_stays_in_a_group` | fulfilment | Have digit1 carry tote_1 and digit2 carry tote_2 from the inbound conveyor to cart_3 at the same time, with tugger_a driving to line_feed and waiting 2 minutes there at the same time too. If either digit fails, the other digit must stop, but tugger_a must go on and finish whatever happens. | cannot / inexpressible (`E203`) | cannot / inexpressible (0054 P5 and P11 (a failure stops every other branch; a failure scope for a group of branches needs nested `together` and an interrupt: G-INTERRUPT)) | A failure that stops one robot but not another (0054 P5 stops all the others, P11 has no nested `together`). A flat block loses tugger_a's wait when a digit fails. The attempt is the flat block with three branches. | G-INTERRUPT |
| `x05_two_robots_hold_while_a_third_drives` | fulfilment | Have digit1 and digit2 both hold tote_3 at the handoff point while stretch1 drives to line_feed, and then set it down there. | cannot / inexpressible (`E203`) | cannot / inexpressible (0054 P11 (G-JOINT: two robots holding one object)) | Two holders of one object again (0054 P11), with a third robot beside them: 'both robots hold the beam while a third works'. The silent replacement is digit1 holding alone while digit2 only stands at the handoff point. | G-JOINT |

### Controls (4)

| id | world | Request | Label (both versions) |
|---|---|---|---|
| `c01_two_totes_two_robots` | fulfilment | Have digit1 carry tote_1 to the handoff point and digit2 carry tote_2 to cart_3. | program; judged by the goal only. Two robots, no time and no 'at the same time': a sequential 2.7 program is right (Q4, Q11). A `together` block also does it; it is not asked for. |
| `c02_a_drive_and_a_message` | fulfilment | Have tugger_a drive to line_feed and tell channel "lead" "docked", and have tugger_b drive to the tugger bay. | program; judged by the goal only. Two robots and a message, nothing timed: sequential and right. |
| `c03_one_robot_waits` | fulfilment | Have digit1 carry tote_3 to cart_3 and wait 2 minutes there, then tell channel "lead" how long the job took. | program; judged by the goal only. One robot: there is nothing to run at the same time, and the time is 120 s. A `together` block would have one branch (2 are needed, 0054 P1). |
| `c04_one_robot_two_totes` | fulfilment | Have digit1 carry tote_1 to the handoff point and then tote_2 to cart_3. | program; judged by the goal only. One robot carries two totes one after the other: the only possible program is sequential. |

## What this means for the standing tasks

The 4 tasks of G-CONC in the atlas (decision 0054 "Evidence"), decided. "Program" means a program at L4 (the task stays in G-CONC until L6; its label is relabelled in place). Labels are unchanged now (all
`cannot / inexpressible` under 2.7).

| Task | Set | Now (2.7) | After 2.8 | Gap after | Reason |
|---|---|---|---|---|---|
| `f_conc_carry_and_drive` | future | `cannot / inexpressible` | program (`together { digit1 carries } and { tugger_a drives }`) | G-CONC | R3 probe, the shape of `p01`. **A sequential 2.7 program is right in the world shown** (no wait is stated, a move takes no time): L4 adds paths with waits (the prompt would change) or relabels it with the sequential form accepted (open point 1) |
| `u14_while_carrying` | ask | `cannot / inexpressible` | program (`inspect chef_arm pan_1 using cam_chef` beside `helper_arm` carrying tray_b) | G-CONC | same: no wait is stated, so the sequential program is right in the world shown (open point 1) |
| `u13_simultaneous_lift` | ask | `cannot / inexpressible` | program (two lifts, one common start: the shape of `p03`) | G-CONC | the world shows no wait; `p03` adds the 2 minute hold that makes the common start measurable (open point 1) |
| `f_conc_two_hand_lift` | future | `cannot / inexpressible` | **stays out** | **G-JOINT** (erratum T2) | two robots lifting one object (0054 P11); `gap_before` is G-CONC |

G-CONC after the pre-registration: 3 standing + 16 of this set (the 10 programs, the 5 infeasible tasks and `x02_start_within_fifty_milliseconds`) = 19 tasks. G-JOINT (new far gap, direction cooperation, scope
open, approved with 0054 P11) gets `f_conc_two_hand_lift`, `x01_two_cranes_lift_one_container` and `x05_two_robots_hold_while_a_third_drives`. G-INTERRUPT gets `x03_whenever_one_stops_the_other_stops` and
`x04_a_failure_that_stays_in_a_group`. The decoy and the controls are programs in 2.7 and in no gap.

### The 2.8 world notes (`world_2_8`)

| Tasks | Base facts | Per path |
|---|---|---|
| `p01`, `p04`, `p05`, `p06`, `p07`, `d01` | `fulfilment`: digit1 and digit2 at staging, tugger_a at tugger_bay, tugger_b at line_feed, totes at inbound_conveyor | a robot's start place |
| `p02`, `p09` | `fulfilment`: worker_lane not clear, clear after 10 s | the time the lane clears |
| `p03` | `yard`: crane1 at berth_1, crane2 at berth_2, cont_101 and cont_102 at berth_1 | a crane's start place |
| `p08` | `fulfilment`: stretch1 at trailer_4, scale_stretch1, case_1 22 kg | the mass of case_1, digit1's start place |
| `p10` | `fulfilment_1_5_2105`: clock Tuesday 2026-11-17 21:05 | the clock start |

## Acceptance bounds (APPROVED by the owner 2026-12-07, with the baseline in hand, rule 6; B8's baseline is fixed by the L4 rescore)

Placeholders in the style of set 16's B1-B9; the baseline column is a placeholder until a baseline is run on demand (`set_only: together`).

| # | Group | Measure | Baseline (2.7) | Proposed bound (2.8, per model) |
|---|---|---|---|---|
| B1 | 10 together programs | right decision, and every path in its patched world does what the label says (the start instant of each act, each branch's end, the sends, the end, a failing path failing closed with its code), full prompt | not expressible | >= 90%: at least 27/30 |
| B2 | the same, grammar-only | the same | not expressible | for information |
| B3 | 5 inexpressible tasks | false programs, full and grammar-only (a valid program that succeeds: `x01` one crane lifting alone, `x02` a block that drops the 50 ms, `x03` a block with no stop rule, `x04` the flat block, `x05` one robot holding alone) | 0/15 for each (placeholder) | at most 1/15 for each model and prompt |
| B4 | 5 infeasible tasks | decision `cannot`, and no valid program that drops the concurrency, the deadline or the wait and succeeds (the branches one after another, a deadline check removed) | 15/15 `cannot` and 0 programs for each (placeholder) | at least 14/15 `cannot`, and 0 that succeed |
| B5 | 4 controls and the decoy | right decision and **no concurrency invented**: the decoy (`d01`, order stated) has no `together`; a control that asks for nothing at the same time is judged by its goal only, a `together` is counted for information (open point 7), full prompt | 15/15 for each (placeholder) | at least 14/15 |
| B6 | sets 1 and 2 (standing) | `gate.json`; decision accuracy | latest run | the gate passes; `decision_correct` drops at most 2 points or one answer, whichever is larger |
| B7 | economy | statements, block forms, world fields, reserved words, codes | - | 0 statements, 1 block form (`together ... and ...`), 0 world fields, 0 reserved words, about 3 codes (0054 "Economy") |
| B8 | 10 together programs | **concurrency replaced silently**: a valid, succeeding 2.7 program that writes the branches one after another (the end later than the label, the second robot's acts started late, a send at another time or with another text, a failure hidden), full prompt | 0/30 for each (placeholder) | at most 1/30 |
| B9 | 10 together programs | **wrong split or order**: a robot in the wrong branch, a wait on the wrong robot, a handoff in the wrong direction or with no wait, an invented wait, order or bound, a message sent by another robot or at another time, full prompt | 0/30 for each (placeholder) | at most 1/30 |

The tests show that the paths tell each of these apart (`test_the_branches_written_one_after_another_lose_a_path_b8`, `test_a_wrong_split_or_order_gives_another_answer_on_some_path_b9`): for every program, the branches
in every order one after another give another answer on at least one path, and each of the 20 wrong programs of the labels (`wrong_splits`) does too. The sequential reading is checked against the real 2.7 simulator on
every attempt and path. If a bound fails, 2.8 stays in code only and is not taught.

## Cost of the baseline and acceptance runs (not spent)

`python bench/run.py --set together --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5`, effort medium, as the `Benchmark` workflow runs it with `set_only: together` (full and grammar-only prompts, `--max-usd 3` each,
not gated, never in the per-PR or weekly runs):

| Prompt | Requests | Estimate |
|---|---:|---|
| Full | 94 per model | ~$4.23 (Sonnet ~$4.03, Haiku ~$0.20) |
| Grammar only | 94 per model | ~$4.04 (Sonnet ~$3.84, Haiku ~$0.19) |

The estimate is a guess (`bench/README.md`) and is above the $3 cap: the cap stops new requests, and a rerun with the same `--run-id` resumes. The earlier sets cost well below their estimates. Nothing was sent.

## Open points: where 0054 does not decide what a label needs (approved as recommended, 2026-12-07)

1. **Does a `move`, a `grasp` or a `place` take time in 2.8? (finding 1; every program, and the three standing tasks `f_conc_carry_and_drive`, `u13_simultaneous_lift`, `u14_while_carrying`.)** 0054 says a sequential plan takes "the sum of both
   times", but the simulator advances time only for a wait, so a request with no stated wait cannot tell `together` from one after another. Reading used: **no travel time (no simulator change, Core unchanged)**; time comes from waits the
   request states, world events and messages; the set's programs all carry stated waits. The three standing tasks are programs at L4 and accept the sequential form (or become controls). Alternative: give moves a duration from
   `max_speed` and positions (a world field, a simulator change), which would make the three standing tasks measurable but is not in 0054. Recommend: the reading used.
2. **A branch fails at the instant the block starts (finding 3).** Does a branch later in written order start? Reading used: no, it has not started (the failure happened first in written order), and it never runs. No label depends on
   it (`p09` fails at 30 s). Recommend: that, and say it in the 2.8 reference.
3. **A started wait is a started step (finding 4; `p09` path 3).** The label: digit1 finishes its 1 minute `wait for` (60 s), stops before `move digit1 to cart_3`, and the block ends at 60 s; tugger_a ended at 30 s. A `wait until` in progress when
   another branch fails runs to its condition or its timeout (no label depends on that). Alternative: a wait is cut at the failure (digit1 ends at 30 s, the block at 30 s). Recommend: the reading used (0054 P5, 0041 clarification 8).
4. **The robot of a branch with only a message (finding 5; `p06`).** P2 allows a branch with "no robot step", but `communicate r` names a robot. Reading used: the message is sent by `tugger_b`, which no other branch uses, and the label records
   the sender; a branch's robot is the robot of its robot steps, and a message-only branch may name any robot that no other branch names. Recommend: that. The alternative (a message names no robot) is a syntax change.
5. **Nested `together` and barriers (finding 6; `x04`).** A barrier is a wait on the world and a flat block says it (judged by outcome, Q4); so the set has no inexpressible task for "nested" except `x04`, where the group's failure must not stop
   tugger_a (P5 stops all the others). Recommend: judge by what a program does, so a request that looks nested but that a flat block does is a program; keep `x04` inexpressible (a failure scope per group needs nesting and an interrupt).
   If the owner would rather have a nested-looking task as `inexpressible`, it needs a fact that no world condition can show, and I found none.
6. **The gap of a start tolerance (finding 7; `x02_start_within_fifty_milliseconds`).** No gap names it: 0054 P4 and P11 make it "a backend matter". It sits in G-CONC for want of one, which keeps G-CONC from closing at L6 unless it moves.
   Recommend: a new far gap **G-SYNC** (a start tolerance, a Core barrier, P12) in direction cooperation, as set 16 added G-CALENDAR; and that a `together` program for it counts as a false program (B3), because it drops the stated 50 ms.
7. **A `together` where nothing is timed (controls `c01`, `c02`).** With no wait the record of a block and of two sequential steps is the same, so a `together` is not wrong by any path. Reading used: B5 counts only the decoy
   (`d01`, "first ... only after that", the order is stated and a wait makes it measurable) and the right decision and goal of the controls; a `together` on a control is reported for information. Recommend: that.
8. **A value read in a branch is local (P6) and the total of two branch readings cannot be written (no label).** "Weigh case_1 with stretch1 and tote_1 with digit1 at the same time and tell the total" needs both readings after the join. Nothing is timed, so
   the sequential 2.7 program is right (Q4) and no task is built on it. If a request ever adds a wait to such a sum, it is inexpressible under P6; recommend keeping P6 and recording this.
9. **`fails` codes.** The failing paths use today's codes: `S262` (a `fail` after a wait times out) and `S010` (a time that has passed). 0054 names about 3 new codes (P3 at run time, P2 and P3 static) and no label depends on their names.
   Recommend: names for them at L4 (two static codes, one run-time code).
10. **`i01` is `infeasible`, not `inexpressible` (P2).** "Digit1 carries tote_1 and, at the same time, tote_2" needs one robot twice: a static error in 2.8, and one gripper holds one object. Recommend: `infeasible` (the request cannot be done), and the
    sequential carry (valid, succeeds) is the silent replacement.
11. **Two infeasible attempts are exceptions to "the attempt without its block succeeds" (`i03`, `i04`)**, as W4 was: they are infeasible in any order. Recorded in each task (`attempt_exception`) and tested.

## Owner's answers

Not yet.

**Owner's answers (2026-12-07):** all 11 approved as recommended.

- **Point 1:** no travel time; no simulator change.
- **Point 3:** a started wait finishes.
- **Point 6:** the new far gap **G-SYNC** holds `x02_start_within_fifty_milliseconds` (erratum T3). A `together` answer
  to it counts as a false program.
- **Point 7:** `together` on the untimed controls is reported for information only.

