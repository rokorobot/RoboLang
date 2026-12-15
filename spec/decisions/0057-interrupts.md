# Decision record 0057: Interrupts (I15, G-INTERRUPT, RoboLang 2.11)

**Date:** 2026-12-12
**Status:** **APPROVED by the owner, 2026-12-12**: I1–I13 as recommended, with open points 1–4 as recommended
(durations only in worlds that give them; the goal decides after an interrupt that reaches its end; `resume` restarts
the cut step; a condition already true at the start fires at once). This is step L2 of iteration I15 in the
[language roadmap](../../docs/LANGUAGE_ROADMAP.md). G-INTERRUPT is a far gap that the owner made an iteration on
2026-12-08 (strategy review log). Its probes confirmed the gap ([evidence](../../docs/evidence/rsi-i15-interrupt-probes.md);
both models declined all three).
**Applies to (when decided):**
- new `spec/robolang-v2.11.md` and `grammar-v2.11.ebnf`;
- Task IR 1.18, Mission IR 1.11 and world file 1.12;
- the simulator;
- `docs/language-reference.md`;
- the backends' refusal lists;
- the safety case;
- `bench/` (the L3 set).

**Evidence:**

- **Atlas:** five activities need G-INTERRUPT:
  - stopping on a stop request or when a person comes close, "even in the middle of a step, and wait for GO"
    (ACT-SAFE-003, research, 3–7 years);
  - mid-shift relief, "when your battery is low, hand the rest of the tote run to the next free robot" (ACT-AUTO-004);
  - self-diagnosis, "if a joint reports a fault, put the box down safely and stop" (ACT-AUTO-003, also G-HEALTH);
  - forecasting failure, "if your chance of success drops below 80 percent mid-job, stop and ask" (ACT-PRED-003, also
    G-PREDICT);
  - care, "stop at once if she says it hurts" (ACT-CARE-001, also G-PERSON).
- **Probes:** `f_int_stop_on_a_stop_message`, `f_int_hand_over_when_the_battery_drops`,
  `f_int_pause_while_a_person_is_close`.
- **Standing tasks (9):**
  - the battery mid-round: `x05_every_time_it_drops_below_twenty` (self), `x02_the_moment_the_battery_drops_mid_round`
    (triggers);
  - a stop message mid-round: `x05_stop_the_round_if_stop_comes` (triggers);
  - a person: `x04_stop_the_moment_someone_steps_in` (people);
  - two robots: `x03_whenever_one_stops_the_other_stops`, `x04_a_failure_that_stays_in_a_group` (together);
  - an area that becomes busy: `x05_avoid_busy_areas` (regions);
  - force inside a step: `x04_squeeze_until_it_gives`, `x05_grip_harder_if_it_slips` (force).

## The problem

A RoboLang run reacts only **between steps**:
- a reading, a message or a charge is checked by a step (`measure`, `if`, `wait until`);
- a trigger (2.5) starts a run but never cuts one (0049 T3);
- in `together` (2.8) a failure stops the other branches at their next step (0054 P5).

So "stop the moment STOP comes", "if the battery drops below 20 % at any moment, hand over" and "pause while a person
is close" cannot be said. A model either declines or checks only between steps, and the robot keeps driving through
the stop.

There is a second, quieter problem. In the simulator a `move`, `grasp`, `place` or `do` takes no simulated time; only
a `wait` does (language reference, "What symbolic simulation requires"). An event can therefore never fall "inside" a
move, and an interrupt could not be tested as anything but a check between steps.

## The idea in one paragraph

A task may declare **interrupts**: `interrupt when CONDITION { STEPS }`. While the plan runs, the moment the condition
becomes true, the running step is **cut** (the controller stops it; it is not done), and the interrupt's steps run.
The interrupt then ends in one of three ways:
- `fail "..."`: the run fails;
- `resume;`: the cut step starts again from the beginning and the plan carries on;
- it reaches its end: the run ends and the task's **goal decides** (a handover that finished the job succeeds; a robot
  that stopped half way fails, so a cut job is never reported as done).

For an event to fall inside a step, a world may give steps **durations** (world file 1.12). A world with none behaves
exactly as today.

```rob
robolang 2.11;

task patrol(robot r, location a, location b, location c) {
    goal { robot_at r a; }
    interrupt when message_received "security" with "STOP" {
        communicate r to "security" with "stopped";
        fail "stopped by security";
    }
    plan {
        move r to b;
        move r to c;
        move r to a;
    }
}
```

## Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| I1 | What an interrupt is | **A clause of a task:** `interrupt when CONDITION { STEPS }`, written after the `goal` and before `plan`, at most 4 per task. It watches the whole plan. `interrupt` and `resume` are recognised by position, not reserved | An interrupt on one step or one block: more forms for the same need; a task is the unit that has a goal, so it is the unit that can be judged after a cut |
| I2 | What it can watch | **The conditions a `wait until` can wait on:** a condition atom (`region_clear`, `robot_at`, `object_at`, ...), `message_received`, `robot_charge r` (2.4), `person_distance r using S` (2.9), `clock_time` (1.9), combined with `not`, `and`, `or`. A measured value read once (`measure ... as m`) cannot be watched: it does not change | Any expression: a value read once never changes, so it can never fire |
| I3 | When it fires | **On the edge:** at the first instant the condition becomes true while the plan runs. If it is already true when the plan starts, it fires at once (a STOP that arrived before the start is still a STOP). Unknown is never true (fails closed: the interrupt does not fire, but a later step that needs the fact fails as today) | Level-triggered (fires while true): fires again and again; a start that ignores a condition already true: a stop that came first is lost |
| I4 | Steps take time | **World file 1.12 may give durations:** a robot's `travel` time between two locations (or one time for every move), and the time of a `grasp`, `place` or `do`. A world with none gives every step 0 s, as today, so no older label changes. Durations are **not shown** to the model (as the events are not): a program is right whatever they are, and the paths test events inside a step | Durations for every world: changes the start instants of set 17's labels; durations shown to the model: invites programs timed to the world instead of written to the request |
| I5 | A cut step | **It is not done and changes nothing**, except that a cut `move` leaves its robot **between** places: `robot_at r` is false for every location until the robot moves again (a move from "between" is allowed). A cut `grasp` holds nothing; a cut `place` still holds; a cut `do` does not reach its state; a cut `wait` has waited until the cut | A cut move that leaves the robot at its start or its target: either reports a place it never reached |
| I6 | How an interrupt ends | **`fail "..."`** (the run fails, `S262`), **`resume;`** (the cut step starts again from its beginning, then the plan carries on), or **its end** (the run ends and the goal decides: `SUCCEEDED` if the goal holds, otherwise `FAILED` with a new code, "interrupted: the goal was not reached"). An interrupt never carries on with the next step of the plan silently | Always fail: "hand the rest to spot3" could not succeed; carry on with the next step: the plan's state after a cut is uncertain, so carrying on would act on a place the robot never reached |
| I7 | `resume` | **Only in an interrupt**, as its last step. It re-arms the interrupt, so "whenever a person comes close, pause" fires again on the next edge. A resumed `move` goes on to its target from "between"; a resumed `grasp`, `place` or `do` starts again (the world decides again, as for a first attempt) | No `resume`: pause-and-continue (ACT-SAFE-003, a probe) could not be said; resume at the next step: skips the cut step |
| I8 | Inside an interrupt | **Its steps are not interrupted** (every interrupt of the task is masked while one runs) and may use step handlers (`else`). Every `wait until` in it needs its timeout and handler (E316). Two interrupts that fire at the same instant: the first written runs | Nested interrupts: hard to read and to bound |
| I9 | Missions and `together` | **A mission's runs carry their task's interrupts** (each run starts armed). In `together` an interrupt cuts the running step **of every branch** at that instant (it belongs to the task), then runs once. A mission-level interrupt ("stop the whole mission") is the run's `fail` plus the mission's `on failure { stop; }` (2.0) | Interrupts on a branch: "whenever one stops, the other stops" needs it, but a branch has no goal of its own |
| I10 | Core and backends | **Core is unchanged.** `delegate`, `export-goal` and the ROS 2, G1 and Isaac OS backends refuse a task with an interrupt (new code), before any other check (the lesson of 2.8). 2.11 is simulation only | A backend that maps an interrupt to a controller's stop: no backend can show that its stop latency is what the request means |
| I11 | Safety | Hazard **H36: an interrupt is trusted as a safety stop.** An interrupt is a **request handled by the task**, never an emergency stop or a protective stop: those stay the robot's and the integrator's (ISO 10218, ISO 13850). The cut takes as long as the controller takes; simulation shows it at the instant of the event. RoboLang is never the only protection (LE-13) | RoboLang as a stop function: it cannot be one |
| I12 | Not in 2.11 | **Replanning** around what changed ("keep out of any area that becomes busy": a new route, not a cut); **stopping one robot when another stops** (a condition on another robot's run); **force or slip read inside a step** ("squeeze until it gives", "grip harder if it slips": a force reading, G-FORCEREAD); a **joint fault** (G-HEALTH); a **confidence** that drops (G-PREDICT); a person's **words** ("if she says it hurts", G-PERSON) | — |
| I13 | Design for the far needs | A force reading (G-FORCEREAD) becomes watchable by I2 once it is a kind with a live form. A health or confidence reading (G-HEALTH, G-PREDICT) likewise. An interrupt on a branch can come later if a request needs it | — |

## What it makes expressible

- **The three probes.**
- **Standing tasks:**
  - `x05_every_time_it_drops_below_twenty` and `x02_the_moment_the_battery_drops_mid_round`: the battery mid-round
    (`interrupt when robot_charge r < 20 %` in the mission's task);
  - `x05_stop_the_round_if_stop_comes`: a STOP message mid-round;
  - `x04_stop_the_moment_someone_steps_in`: `interrupt when person_distance r using S < 1 m`.
- **Stays out, to a gap decided at L3:** `x03_whenever_one_stops_the_other_stops`,
  `x04_a_failure_that_stays_in_a_group`, `x05_avoid_busy_areas` (I12); `x04_squeeze_until_it_gives` and
  `x05_grip_harder_if_it_slips` (I12; G-FORCEREAD is the likely gap).

## Open points (answered 2026-12-12)

1. **Durations only in worlds that give them (I4).** I recommend it: no older label changes, and the new paths can put
   an event inside a move. The alternative gives every world durations and re-labels set 17.
2. **The goal decides after an interrupt that reaches its end (I6).** I recommend it: a handover that finishes the
   job is a success, and a robot that stopped half way is never reported as done. The alternative is that an
   interrupt always fails the run.
3. **`resume` restarts the cut step (I7).** I recommend it, so that "pause while a person is close, then carry on"
   can be said. The alternative leaves pause-and-continue out of 2.11.
4. **An interrupt that is already true at the start fires at once (I3).** I recommend it: a STOP that came before the
   start is still a STOP. The alternative ignores it until the condition becomes false and true again.

## Owner's answers (2026-12-12)

The owner approved I1–I13 as recommended. This answers open points 1–4.

**Clarifications from set 20 (approved 2026-12-14, `docs/plans/bench-20-interrupt.md` points 1–12):** a step occupies
[start, end), so an event at its end is between steps, and one at the instant the plan or a run ends is not seen; a
resumed step takes its whole duration again; `resume` with nothing cut carries on with the next step; an interrupt on
a fact that can never be known (an unavailable sensor, a robot with no charge reading, an unlisted channel) is refused
before the run; an edge while an interrupt runs is lost, and at one instant the first written runs; a moving robot
reads the people of its target, and so does a robot cut between places (amended 2026-12-15, erratum I11); `message_received` stays sticky (2.1), so
a message interrupt fires once per run, and only a message at or after the start counts; `S276` (provisional) is
"interrupted: the goal was not reached"; an interrupt's steps and condition are checked like a handler's and a wait's;
the new far gaps G-REPLAN and G-GROUPSTOP take the replanning and group-stop tasks.

## Pre-registration (L3), before any code

- **Set 20 "interrupt":** the probes and the standing tasks above, relabelled for 2.11, plus new tasks:
  - **programs:**
    - a stop message that cuts a move (a path with the message inside the move, one with none);
    - a battery drop and a handover that succeeds by the goal;
    - a pause and `resume` while a person is close, firing twice;
    - an interrupt already true at the start;
    - an interrupt in a mission's task;
    - an interrupt in a task with `together`;
    - a combination with a 2.3–2.10 feature;
    - a decoy: a check between steps the request asks for ("when it reaches stop_b, if ..."), which is an `if`, not
      an interrupt;
  - **infeasible:** a watched sensor that is not available; a watched channel the world does not list;
  - **inexpressible:** replanning around a busy area, stopping one robot when another stops, a slip inside a grip,
    a joint fault;
  - **controls.**
- **Bounds:** fixed with the baseline (rule 6). They include a B8-like measure, **the interrupt dropped silently** (a
  check between steps, or none, where a path puts the event inside a step), and a B9-like measure, **the wrong
  condition, edge or ending** (another threshold or text, `resume` for `fail`, a plan that carries on after a cut).
- **Economy:** 0 statements outside an interrupt, 1 task clause (`interrupt when`), 1 statement inside one (`resume`),
  world fields for durations, about 4 codes and no reserved words.
