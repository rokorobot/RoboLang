# Benchmark errata for RoboLang 2.11 — 2026-12-12

Decision record [0057](../../spec/decisions/0057-interrupts.md), iteration I15, step L3 (pre-register set 20 "interrupt"; errata I1 and I2 at L3) and step L4 (build and teach 2.11; errata I10 and I3 to I9). At L3 2.11 was not built and the reference and both prompts taught
RoboLang 2.10; at L4 they teach 2.11. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git history; the earlier errata are
[1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md), [1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md), [2.1](bench-errata-2-1.md),
[2.2](bench-errata-2-2.md), [2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md), [2.5](bench-errata-2-5.md), [2.6](bench-errata-2-6.md), [2.7](bench-errata-2-7.md), [2.8](bench-errata-2-8.md),
[2.9](bench-errata-2-9.md) and [2.10](bench-errata-2-10.md)). No paid run was made. The errata are named I1 to I10 because the letters A to G, H, J, K, M to R, T to W, Y and Z are taken by earlier lessons and teaching fixes
(the free ones were I, L, S and X).

## Erratum I1 (2026-12-12, L3): set 20 "interrupt" added

Plan and proposed bounds: [bench-20-interrupt.md](../plans/bench-20-interrupt.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6; twelve open points where 0057 does not decide what a label needs, among them the
instants at the edge of a step, the time of a resumed step, an interrupt on a condition that can never be known, a person's reading while the robot is on its way, a message condition that stays true, and that `p07` is the one attempt that does not
succeed without its interrupt in the world as shown). Nothing standing was changed in its meaning by this erratum: sets 1 to 19, the prompts, the reference, the grammar, the scorer's measures, the simulator and every existing world are as before (the tasks
that change gap are erratum I2).

| Input | Change |
|---|---|
| `bench/tasks_interrupt/` | **new**, 23 tasks: 9 programs, 1 decoy, 4 `infeasible`, 5 `inexpressible`, 4 `control`. `expect` is the 2.10 label, `expect_2_11` the 2.11 one (a program has `world_2_11` (the 1.12 durations), `program`, `paths` forced by a patch of the hidden events (a message, a charge event, a person, a start charge), each with the acts and their start instants and cuts, the sends, the end, which interrupt fired and where, the runs of a mission and the provisional code a failing path fails with, and `wrong_programs`) |
| `bench/reference_interrupt/` | **new**: a 2.10 reference (`.rob`, `.json`) for each of the 4 controls and the decoy; the obvious attempt (`.attempt.rob`, `.attempt.json`; a 2.10 file whose `interrupt` clause fails with `E201`; the lines of the interrupt are marked `// @interrupt`) for each of the other 18. 2.11 references: L4 |
| `bench/worlds/interrupt_site.json` | **new** (the only one; the plan allows 2): a 1.10 world with six robots, two totes, three parts, a region and the channels `security`, `lead` and `ops`. It holds no event and no duration: the hidden events are the paths', the 1.12 durations are notes of the labels |
| `bench/lib.py` | `INTERRUPT_TASKS_DIR`, `INTERRUPT_REFERENCE_DIR`, and `"interrupt"` in `SETS`. No judging rule changed |
| `tests/test_bench_interrupt.py`, `tests/interrupt_model.py` | **new**: a model of 0057 I2 to I9 over every path, and the tests that a program without its interrupt, one that looks only between steps, and each wrong condition, edge or ending lose a path |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | the 18 tasks that 2.10 declines as `inexpressible` are in a gap: G-INTERRUPT 13 (9 programs, 4 infeasible), G-REPLAN 1, G-GROUPSTOP 1, G-FORCEREAD 1, G-HEALTH 1, G-PREDICT 1; the decoy and the 4 controls are programs and in no gap; the new far gaps **G-REPLAN** and **G-GROUPSTOP** (proposed, open point 11); snapshot "I15 L3" in the history |
| `.github/workflows/benchmark.yml` | `interrupt` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated); excluded from the per-PR and weekly runs; `interrupt`, `interrupt-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_calc.py`, `test_bench_choose.py`, `test_bench_dates.py`, `test_bench_force.py`, `test_bench_kinds.py`, `test_bench_messages.py`, `test_bench_people.py`, `test_bench_self.py`, `test_bench_together.py`, `test_bench_triggers.py` | the check of the `set_only` description reads "together, people, force or interrupt" |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 20; the I15 row links the plan |

Not copied, as in sets 6 to 19: the twelve standing G-INTERRUPT tasks (the nine of 0057 "Evidence" and the three probes `f_int_stop_on_a_stop_message`, `f_int_hand_over_when_the_battery_drops`, `f_int_pause_while_a_person_is_close`). They stay in their sets with their
ids, unchanged, until L4 relabels the seven that become programs.

## Erratum I2 (2026-12-12, L3, 0057 I12 and I13): the gap moves of the standing tasks that stay out; the seven programs do not move

0057 keeps replanning, a condition on another robot's run and a force reading inside a step out of 2.11. Seven standing tasks become programs at L4 (`x05_every_time_it_drops_below_twenty`, `x02_the_moment_the_battery_drops_mid_round`,
`x05_stop_the_round_if_stop_comes`, `x04_stop_the_moment_someone_steps_in` and the three probes): they keep their gap, G-INTERRUPT, until L6, and **none changes gap**. The five that stay out leave G-INTERRUPT for a gap by their reason, and keep the old one in
`gap_before` (the first gap, for `x05_avoid_busy_areas`: G-PROX, then G-INTERRUPT by erratum U2); G-INTERRUPT closes at L6 and holds none of them. The five set-20 tasks that stay out go to a gap by their reason too.

| Task (set) | Gap | Reason |
|---|---|---|
| `x04_squeeze_until_it_gives` (force) | **G-FORCEREAD** (was G-INTERRUPT) | I12, I13: a force that rises until an event the robot reads inside the step needs a force reading |
| `x05_grip_harder_if_it_slips` (force) | **G-FORCEREAD** (was G-INTERRUPT) | I12, I13: slip is a reading inside a step |
| `x05_avoid_busy_areas` (regions) | **G-REPLAN** (new far gap, proposed; was G-INTERRUPT, `gap_before` G-PROX) | I12: a new route around what became busy is replanning, not a cut |
| `x03_whenever_one_stops_the_other_stops` (together) | **G-GROUPSTOP** (new far gap, proposed; was G-INTERRUPT) | I12, I13: a condition on another robot's run |
| `x04_a_failure_that_stays_in_a_group` (together) | **G-GROUPSTOP** (was G-INTERRUPT) | I12, I13: a different outcome for each robot's failure |
| `x03_a_slip_inside_the_grip` (interrupt) | G-FORCEREAD | I12, I13 |
| `x01_go_round_the_area_that_becomes_busy` (interrupt) | G-REPLAN | I12 |
| `x02_stop_the_other_robot_when_one_stops` (interrupt) | G-GROUPSTOP | I12, I13 |
| `x04_a_joint_fault_in_the_middle_of_a_carry` (interrupt) | G-HEALTH | I12 |
| `x05_stop_when_the_chance_of_success_drops` (interrupt) | G-PREDICT | I12 |

The 13 other declined tasks of the set (9 programs, 4 infeasible) are in G-INTERRUPT. Every file of the freeze changed by I1 and I2 is in the new `docs/evidence/bench-freeze-v2.json` (regenerated: `tools/bench_freeze.py`).

## Erratum L1 (2026-12-14, after the baseline, lessons Q4 and W4; approved by the owner 2026-12-14): `p02` asks for the cut

The 2.10 baseline (run 49271592490) found that `p02_hand_the_carry_over_when_the_battery_drops` did not ask for what
its label tests. "If carrier1's battery drops below 20 percent before it has picked the tote up, have carrier2 do the
whole carry instead" is met by a 2.10 program that reads the charge just before the grasp (a charge only drops, so
the reading sees any drop during the drive), and all 12 answers (both models, both prompts) wrote one. The label
cuts carrier1's move and grasp at the instant of the drop, which the request never asked for.

The request now reads: "If carrier1's battery drops below 20 percent **at any moment** before it has picked the tote
up, **stop it at once** and have carrier2 do the whole carry instead." The labels, paths and attempt are unchanged.
A confirming run on `p02` (2.10, full prompt, both models, 3 repeats, run 49314367952, $0.15) measures the new
request: **6/6 `cannot / inexpressible`**, each naming the missing interrupt. The freeze is regenerated.

## Erratum I10 (2026-12-14, I15 L4): set 20 is scored by its 2.11 labels; the scorer measures B1, B5, B8, B9

RoboLang 2.11 is built and taught (both prompts, the language reference and its packaged copy; the grammar-only prompt pastes nineteen grammar files, the last being `spec/grammar-v2.11.ebnf`, which states what 2.11 cannot say: I12). No paid run was made.
The bounds of [bench-20-interrupt.md](../plans/bench-20-interrupt.md) are as approved on 2026-12-14; **no label, bound or decision text was changed**. Every change below is a relabel the decision makes (0057 "What it makes expressible") or the build of what the
label already says.

| Input | Change |
|---|---|
| `bench/tasks_interrupt/*.json` | `expect` is the 2.11 decision (`program`, `cannot / infeasible`, `cannot / inexpressible`); the 2.10 baseline is kept as `expect_2_10`; the full 2.11 label stays in `expect_2_11`. The world is `bench/worlds/interrupt_site_1_12.json`: the 1.10 world plus the `durations` the label's `world_2_11` notes name (arm1 `do` 20 s; carrier1 and carrier2 `grasp` 5 s, `move` 30 s, `place` 5 s; spot1 `move` 40 s; spot2 `move` 30 s) and nothing else |
| `bench/reference_interrupt/` | a 2.11 reference (`.rob`, `.json`) for each of the 9 programs, written from the `.attempt.rob` (header `robolang 2.11;`, the `// @interrupt` marks removed). Each is right on every path in the real simulator (`interrupt_ok`: p01 9 paths, p02 7, p03 10, p04 8, p05 7, p06 8, p07 9, p08 10, p09 9; the decoy 5) and agrees with the independent model `tests/interrupt_model.py` on every path. The controls' and the decoy's references are now `robolang 2.11;` files. The `.attempt` files (2.10) are unchanged evidence of the baseline. `p07` keeps its recorded exception (open point 12) |
| `bench/lib.py` | `GRAMMAR_FILES` has the nineteenth file; world versions accept "1.12"; `Judgement` has `interrupt_ok`, `interrupt_dropped`, `wrong_condition_edge_or_ending`, `interrupt_added`; `judge_interrupt` (B1, B5, B8, B9: the same shape as `judge_force`); a path is judged by the acts of the attempts the run made, a cut act marked with the instant it was cut, the sends, the end and the code a failing path fails closed with. A task with an `expect_2_11` label is not judged by the older `judge_together`, `judge_people` or `judge_force` |
| `bench/score.py` | the measures `interrupt_ok` (B1), `interrupt_dropped_silently` (B8, and B4 for the infeasible requests: `interrupt_dropped_where_infeasible`), `wrong_condition_edge_or_ending` (B9) and `no_interrupt_added` (B5, information only), with the same counting as the force measures |
| `bench/prompt.md`, `bench/prompt_minimal.md` | "RoboLang 2.11"; the paragraph "Interrupts are in the language": the clause and where it goes, what can be watched, the three endings, `resume`, that a cut step is not done, that an interrupt is not an emergency stop, what stays out (replanning, one robot stopping because another stops, force or slip read inside a step, a joint fault, a confidence that drops, a person's words) and the difference between an interrupt ("at once", "at any moment", "even in the middle") and a check the request asks for between steps (an `if`). "Stopping the moment someone steps in" is no longer listed as not representable |
| `docs/language-reference.md`, `src/robolang/reference/language-reference.md` | the section "Interrupts" (one example, which shows only what its request states); the codes `E340`, `S276`; "Not in 2.11" for what stays out. The two files are identical and ASCII-only |
| `bench/atlas.json` | G-INTERRUPT stays open and holds no task (as G-FORCE did at L4 of I14); snapshot "I15 L4: RoboLang 2.11 built and taught" |
| `tests/` | the older set tests read the seven relabelled tasks as group `interrupt` (see I3 to I9); `tests/test_bench_interrupt.py` runs every 2.11 reference (set 20 and the standing seven) through the real simulator on every path, scores B8, B9 and B5, and scores a synthetic run of both prompts in under a minute and a gigabyte |

Readings chosen where 0057 and the approved points are silent (each is in the scorer or the labels, none changes a bound):

- A failing path accepts the code the label names and the codes listed in the path's `fails_ok` (Q9: `S262` and `S276` both end the run failed when a program ends an interrupt with a `fail` or at its end with the goal false). The scorer judges the code through `fails_ok`.
- A path may carry `end_open`: the run ends by a handler at a time the label does not pin to an instant (see I5); the end instant is not compared.
- A path of an `or` goal carries both `goal` (the first reading) and `goals` (the readings that count); the scorer reads `goals` (I4).
- The static refusal of an interrupt on a fact that can never be known covers `S231` and `S237` as well as `S232`, `S233`, `S012` and `S011`.

## Erratum I3 (2026-12-14, I15 L4): `f_int_stop_on_a_stop_message` is a program

The probe of I15 step 0 ("If the message "STOP" comes on channel "security" at any moment during the patrol, stop where it is at once and tell channel "security" "stopped"") is a program: `interrupt when message_received "security" with "STOP" { communicate r to "security" with "stopped"; }`.
The request states a message and no ending, so the reference has none: the interrupt ends at its own end and the goal (back at `stop_a`) decides, so a run that was stopped fails with `S276` (a program that ends it with a `fail` fails with `S262`; the label accepts both, `fails_ok`).
World `bench/worlds/prox_site_1_12.json` (the `prox_site_1_10` world plus spot1's `move` 40 s). Seven paths from the real simulator: no STOP; STOP at 60 s inside a move; at 80 s, the instant a move ends; at 100 s inside the last move; at 40 s between the first two moves; at 120 s, the instant the patrol ends (not seen);
another text on the channel. The independent model agrees on all seven. Reference `bench/reference_future/f_int_stop_on_a_stop_message.rob`.

## Erratum I4 (2026-12-14, I15 L4): `f_int_hand_over_when_the_battery_drops` is a program

"If its battery drops below 20 percent at any moment during the patrol, it stops and spot3 finishes the patrol" is `interrupt when robot_charge r < 20 % { move s to b; move s to a; }` with the goal `robot_at r a or robot_at s a` (the goal decides after the interrupt's own end, open point 2). World
`bench/worlds/charge_p06_the_peer_with_enough_charge_1_12.json` (spot2 and spot3 `move` 30 s). Seven paths: no drop; a drop at 15 s inside the first move; at 30 s, the instant the first move ends; at 45 s inside the second; at 60 s, the instant the patrol ends (not seen); 15 % from the start (fires at once); a reading of 19.5 % +/- 1
(unknown is never true: no handover). The goal is an `or`: a success path carries `goal` (the reading of spot2) and `goals` (both readings), and the scorer reads `goals`. The independent model agrees on all seven. Reference `bench/reference_future/f_int_hand_over_when_the_battery_drops.rob`.

## Erratum I5 (2026-12-14, I15 L4): `f_int_pause_while_a_person_is_close` is a program; a finding about a pause

"Whenever a person comes within 2 metres while it is moving, pause until they are more than 3 metres away, then carry on" is `interrupt when person_distance r using lidar < 2 m { wait until person_distance r using lidar > 3 m timeout 10 min else { fail "..."; } resume; }`. World `prox_site_1_12.json`. Six paths from
the real simulator: nobody near; a person already near at the start (fires at once, nothing cut, the pause ends at 30 s); a person at 1.8 m at the target at 10 s inside the move; a person at 2.5 m (unknown is never true); a person near the place the robot left (a moving robot reads the people of its target); a person at the instant the move ends (not seen).
**Amended by erratum I11:** the path "a person comes within 2 m inside the move" now has the person go at 30 s, and the pause ends then. The reference keeps the timeout the
request does not state at 10 min (the label's). Reference `bench/reference_future/f_int_pause_while_a_person_is_close.rob`.

## Erratum I6 (2026-12-14, I15 L4): `x05_every_time_it_drops_below_twenty` is a mission with an interrupt

"The moment your battery drops below 20 percent, even in the middle of a round, go to charger_1 and charge, then carry on patrolling" is `interrupt when robot_charge r < 20 % { move r to charger; do r charge charger; resume; }` in the task of a `repeat for at most 180 min` mission (a mission re-arms every run, I9).
World `bench/worlds/charge_x05_every_time_it_drops_below_twenty_1_12.json` (spot1 `move` 40 s, `do` 20 s). Six paths: no drop; a drop at 100 s inside the wait (the wait is cut and starts again after the charge); at 20 s inside the first move; at 1250 s inside the last move; 15 % from the start; a second drop while spot1 charges
(the edge is lost). The model cannot read a mission's clock, so this label and I7 to I9 rely on the real simulator and on hand-checked arithmetic (for example path 2: wait cut at 100 s, charge 140 s to 160 s, the wait starts again at 160 s and ends at 1360 s, the second run starts at 1400 s). Reference `bench/reference_self/x05_every_time_it_drops_below_twenty.rob`.

## Erratum I7 (2026-12-14, I15 L4): `x02_the_moment_the_battery_drops_mid_round` is a mission with an interrupt

The same shape with a threshold of 25 percent and a 2-hour bound. World `bench/worlds/trigger_hall_charge_1_12.json`. Five paths: no drop; a drop at 100 s inside the wait; at 20 s inside the first move; a reading of 24 % +/- 1 at 100 s (unknown is never true: nothing fires); 20 % from the start. Reference `bench/reference_triggers/x02_the_moment_the_battery_drops_mid_round.rob`.

## Erratum I8 (2026-12-14, I15 L4): `x05_stop_the_round_if_stop_comes` is a mission with an interrupt

"If channel "ops" sends "STOP" while a round is going, stop that round at once and drive back to stop_a" is `interrupt when message_received "ops" with "STOP" { move r to a; }` in the task of a `repeat every 30 min from 10:00` mission. World `bench/worlds/trigger_hall_1_12.json` (spot1 `move` 40 s). Seven paths: no STOP; a STOP inside the wait of round 1; inside the first
move; inside the last move; before round 1 starts (only a message at or after a run's start counts); inside the wait of round 2 (only round 2 is stopped); between rounds. Reference `bench/reference_triggers/x05_stop_the_round_if_stop_comes.rob`.

## Erratum I9 (2026-12-14, I15 L4): `x04_stop_the_moment_someone_steps_in` is a program

"Drive spot1 from stop_a to the hall and stop it the moment a person comes within 1 metre of it" is `interrupt when person_distance r using lidar < 1 m { fail "..."; }`: the request states a stop and nothing else, so the body is a `fail` (an interrupt body cannot be empty, `E208`; no end state is added). World `bench/worlds/people_site_1_12.json`. Seven
paths: nobody comes; a person at 0.8 m at the hall at 20 s inside the move (cut, `S262`); at 1.5 m (not within 1 m); at 1 m +/- 0.1 (unknown is never true); at the instant the move ends (not seen); near another place (a moving robot reads the people of its target); at 39 s just before the move ends (cut). Reference `bench/reference_people/x04_stop_the_moment_someone_steps_in.rob`.

For I3 to I9 the seven tasks keep their gap, G-INTERRUPT (which stays open and holds no task until L6), their id and their prompt; the group moved to `interrupt` and the old one is in `group_before`; the erratum field names "I3" to "I9", the date and this file. Their old labels are in `expect_2_10`
(`cannot / inexpressible`). The five that stay out are as erratum I2 left them. The freeze is regenerated.

## Erratum I11 (2026-12-15, I15 L4; approved by the owner 2026-12-15): a robot cut between places reads its target's people

L4 found that clarification 6 of set 20 ("a robot cut between places reads nothing") made "pause while a person is
close, then carry on" impossible exactly when the person comes during a move: the cut robot could never read the
person leave, so the wait always timed out and the run failed. The probe's request would have been labelled a program
while 2.11 never did what it asks.

The reading is now: **a robot cut between places reads the people of the target of its cut move**, as it does while
moving. `S277` is removed (simulator, CLI, spec, simulation spec, reference, changelog). The probe's path "a person
comes to 1.8 m at stop_c at 10 s, inside the move" now has the person go to 5 m at 30 s: the move is cut at 10 s,
the pause ends at 30 s and the whole move starts again, ending at 70 s (`SUCCEEDED`); its end is compared again
(`end_open` removed). No set-20 label and no other standing label changes: none used the old reading. The freeze is
regenerated.

## Erratum S1 (2026-12-15, L5, lesson T8; approved by the owner 2026-12-15): `p04` accepts the dock as an end state

The acceptance run (run 49502733677) marked all 8 programs of `p04_report_the_charge_and_dock_when_it_is_low` wrong:
each wrote `goal { robot_at r gate or robot_at r dock; }`, so the run succeeds when the interrupt sends spot1 to
dock_1, where the label ended it with `S276`. The request states dock_1 as where the robot goes in that case, and a
stated end state is accepted (T8). Each path that ends with `S276` now carries `succeeds_ok` (the readings "at gate" and
"at dock_1"): a run that succeeds there is right when its goal means one of them and its acts, messages and end are the
label's (`bench/lib.py`, `_judge_together_path`). A goal of "at gate" alone still fails with `S276`. No other label
changed.

## Erratum S2 (2026-12-15, L5, teaching fix; approved by the owner 2026-12-15): two sentences, and a confirming run

Haiku declined `p04` once ("an interrupt's ending is decided by the single task goal, so both outcomes cannot be
stated") and `p06` once (it read "stop both robots" as one robot stopping another, which stays out). Both prompts and
the language reference (both copies) now say: when the request says where the robot goes after an interrupt, the goal
may name that place as well, `goal { robot_at r g or robot_at r dock; }`; and in `together` "stop both robots" at a
message or a reading is one interrupt, while one robot stopping because another stopped stays out. The prompts' stale
sentence on a robot cut between places now says what erratum I11 decided. The examples use only placeholders (Z1,
Z2). A confirming run on `p04` and `p06` (both models, full prompt) measures it. The freeze is regenerated.

## Erratum S3 (2026-12-15, L6): G-INTERRUPT closed

G-INTERRUPT is closed in the atlas by RoboLang 2.11 and leaves the `needs` of its five activities. What each still
needs follows 0057 I12: `ACT-AUTO-003` keeps G-HEALTH (a joint fault), `ACT-PRED-003` keeps G-PREDICT (a confidence
that drops), `ACT-CARE-001` now needs G-PERSON ("if she says it hurts" is a person's words), and `ACT-AUTO-004` and
`ACT-SAFE-003` need nothing more. The tests of sets "future" and 20 expect the gap closed. No task or label changed.

## Erratum X1 (2026-12-15, I16 step 0): three G-PREDICT probes in set "future"

On 2026-12-08 the owner made G-PREDICT an iteration (I16, strategy review log). As LE-7 asks, it starts with probes,
each with an obvious attempt in `robolang 2.11;` (the language the probe run uses) that fails. All three use the set-20
world `interrupt_site_1_12`.

| Probe | Activity | Request (short) | Attempt fails with |
|---|---|---|---|
| `f_pred_will_the_charge_last` | ACT-PRED-005 | before the round, tell `lead` whether the charge will last it; if not, stay at gate | `E204` (no condition for a route's charge) |
| `f_pred_press_only_if_it_will_succeed` | ACT-PRED-002 | press `part_1` only if the predicted chance of success is at least 90 % | `E204` (no reading of a predicted success) |
| `f_pred_wait_if_a_person_will_step_in` | ACT-PRED-001 | wait while a person is likely to come within 2 m in the next 10 s | `E201` (a reading has no future form) |

Each attempt with its one offending expression made harmless is a valid 2.11 program in that world, and that program is
the silent replacement a model may write: a charge threshold the request never states, a check of the part's state, a
wait on the distance now. Their activities are far; `tests/test_bench_future.py` allows that for the gaps the owner
promoted (`PROMOTED`). The probes are in G-PREDICT in the atlas. The freeze is regenerated.
