# Decision record 0049: Mission triggers (I9, G-TRIGGER, RoboLang 2.5)

**Date:** 2026-11-29
**Status:** **APPROVED by the owner, 2026-11-29**: T1–T12 as recommended. A missed tick is skipped (T3), messages
during a run are queued (T4), self-state triggers stay out (T11), and G-INTERRUPT is split off. This is step L2 of iteration I9 in the
[language roadmap](../../docs/LANGUAGE_ROADMAP.md). L1 is done: G-TRIGGER is first in the generated
[suggested order](../../docs/plans/humanoid-activities.md#suggested-order-of-language-work) (priority 3.11, it unlocks the
most).
**Applies to (when decided):**
- the mission layer in a new `spec/robolang-v2.5.md` and `grammar-v2.5.ebnf`;
- the Mission IR and the mission record;
- `simulate --mission`;
- `docs/language-reference.md`;
- `bench/` (the L3 set).

Tasks, Task IR and Core 0.2 are unchanged.

**Evidence:**

- **Atlas:** six sub-activities need G-TRIGGER. Four of them are deployed now:
  - shelf scanning (ACT-RET-001);
  - hospital supply runs (ACT-HLTH-001);
  - inspection rounds (ACT-INSP-001);
  - scheduled cleaning (ACT-CLN-001).

  The other two are a security patrol (ACT-SEC-001) and greenhouse harvesting (ACT-AGR-001).
- **R3b probes:** `f_trigger_rounds_every_hour` ("every hour on the hour until 13:00, send moxi1 on its round") and
  `f_trigger_scan_every_two_hours`. Both models declined both.
- **Standing tasks in the gap:** 12, among them `x02_every_hour_on_the_hour` (set 9), `x02_each_time_the_line_says_ready`
  (set 10), `x03_for_each_go_message` (set 9), `x01_every_night_round` (set 8) and `x05_every_time_it_drops_below_twenty`
  (set 13).
- **0041 M6 and clarification 14** reserved exactly this: 2.0 starts a mission's next run when the previous one is done,
  never at a time or on an event.

## The problem

A mission repeats a task one run after another. Many real schedules start a run **at a time** or **on an event** instead:

- "every hour on the hour";
- "every two hours until 20:00";
- "each time the line says TOTE READY".

Today these are declined. The alternative, `wait for 60 min` at the end of the task, is a different request: it drifts by
the length of each run, so "on the hour" is not met (0041 clarification 13).

## The idea in one paragraph

A mission's `repeat` gets one optional **trigger** that says when each run starts:

- `every D [from T]`: a run starts at `T` (or when the mission starts), then every `D` after that;
- `on message_received "CH" [with "TEXT"]`: each accepted message starts one run.

Everything else in 2.0 to 2.4 is unchanged:
- every repeat still has a hard bound (M2);
- each run is a complete, verified task run;
- `until` and the failure policy work as before;
- a started run is never cut.

```rob
robolang 2.5;

task round(robot r, location base, location ward, location lab) {
    goal { robot_at r base; }
    plan { move r to ward; move r to lab; move r to base; }
}

mission hourly_rounds(robot r, location base, location ward, location lab) {
    repeat every 60 min from 09:00 {
        run round(r, base, ward, lab);
    } until clock_time >= 13:00;
}
```

## Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| T1 | Construct | One optional trigger per `repeat`, after its bounds and before its block: `repeat [bounds ,] every D [from T] { … } [until …];` or `repeat [bounds ,] on message_received "CH" [with "TEXT"] { … };`. Without a trigger, a mission behaves exactly as in 2.0. A trigger never appears in a task | A separate `when` block outside `repeat`: two places that both say when runs happen. Triggers inside tasks: a task would loop, which N4 rules out |
| T2 | Time trigger | `every D` with `D` in `s` or `min` (at least `1 s`; still no `h`, 0042), and an optional `from T`, a time of day (1.9 literal, the day the mission starts, 0042 T4). "Every hour on the hour" is `every 60 min from 09:00`. A `from` time that has already passed when the mission starts takes the next tick after the start, never a run "now" in place of the missed one | `at 09:00, 11:00, 13:00` lists: longer, and "every 2 hours" becomes a list the author must compute (G-CALC) |
| T3 | A run still going at the next tick | The run is **not cut** (0041 clarification 8). The tick is **skipped and recorded** (`missed`), and the next run starts at the next tick after the run ends. There is no catch-up | Start late, as soon as the run ends: "on the hour" would silently become "whenever" |
| T4 | Message trigger | Each accepted message on the channel (and with the text, if given) **after the mission starts** starts one run. Senders are checked as in 2.1 (0043 S4). Messages that arrive while a run is going are **queued**, in order, and each starts one run when the previous one ends. The record lists each message and the run it started | Coalesce messages that arrive during a run into one: "each time it says READY" would lose requests. Messages before the mission started: they belong to an earlier job |
| T5 | Bounds | **M2 is unchanged:** a count, a duration or a time-of-day `until` is still required. The duration counts the waiting time between runs. A trigger is never a bound: "every hour" alone is "forever" and stays inexpressible (G-UNBOUNDED, out) | A trigger as an implicit bound ("every hour today"): it hides the end |
| T6 | Waiting between runs | The mission waits idle, and the robot holds its state as in a `wait` (0042 T10). An operator stop or a lease end still ends the mission at once (`stopped`). The `until` is checked after each run **and** before each triggered start, so "until 13:00" never starts a run at 13:00 | Check `until` only after runs: a 13:00 tick would start one more round |
| T7 | Outcome | As 0041 M5. A mission whose bound is reached while it waits for a tick or a message ends `bounded`; a mission whose `until` holds ends `completed`. A message trigger whose channel never delivers ends `bounded` at its duration or time, with zero runs, and says so | — |
| T8 | Static checks | Only on a mission's `repeat`, and only one per `repeat` (`E3xx`). `every` is positive. `from` is a valid 1.9 time. A message trigger's channel is declared in the world (0043 S4, `S011`). A mission with a trigger and only a run count is accepted, because the count bounds it | — |
| T9 | Core, backends and approvals | **Core unchanged**: a robot still receives only tasks (0041 M8). `delegate` still refuses missions (`X607`), and `simulate --mission` runs them. An approval (0038, M9) names the trigger together with the bound | — |
| T10 | Safety | Hazard **H29: a trigger starts a robot when nobody nearby expects it** (an hourly round at night, a spoofed READY message). Controls: the trigger is part of the signed approval (T9); every start is recorded with its cause; message senders are declared (H23); the operator stop ends the mission; and each run keeps its own `pre` checks and region limits | — |
| T11 | Not in 2.5 | **Interrupts:** acting "the moment" something happens **inside** a run ("the moment your battery drops, even mid-round"). That means pre-empting a running task, a new far gap **G-INTERRUPT**. **Self-state and world-state triggers** ("when the battery drops below 20 %", "whenever a part appears"): a check at the start of each run already covers the between-runs case (2.3, 2.4), and object-arrival events are G-DETECT. **Schedules across days** ("every morning at 6", "every night"): G-DATE. **Without a bound**: G-UNBOUNDED (out) | — |
| T12 | Design for the far needs | G-DATE extends `from T` with dates and days (`every 1 day from 06:00`) without changing T2. G-INTERRUPT can reuse the trigger forms as `interrupt on …` handlers inside a mission. A self-state trigger, if a request needs one, would be `on robot_charge r < 20 %` (edge-triggered) | — |

## What it makes expressible

- **R3b probes:** `f_trigger_rounds_every_hour` and `f_trigger_scan_every_two_hours`.
- **Standing tasks (to be labelled at L3):** `x02_every_hour_on_the_hour`, `x02_each_time_the_line_says_ready`,
  `x03_for_each_go_message`, and `x04_every_minute` if its request gives a bound.

**Stays out:**
- `x01_every_night_round` and `u18_every_morning` (G-DATE);
- `x05_every_time_it_drops_below_twenty` (G-INTERRUPT);
- `x_every_hour`, `x_keep_feeding`, `u03_until_stop` and `x_all_parts_ever`: no bound, or an object-arrival event.

## Open points (answered 2026-11-29)

1. **A missed tick (T3):** skip it and record it, or start late? I recommend skipping it, so that "on the hour" stays true.
2. **Messages during a run (T4):** queue them, or merge them into one run? I recommend queueing, so that no request is lost.
3. **Self-state triggers (T11):** leave them out of 2.5? I recommend leaving them out: between runs, a check at the start of
   the task already does it, and the hard case is the interrupt.
4. **New far gap G-INTERRUPT (T11):** split it off now, so that G-TRIGGER can close at L6? I recommend yes.

## Owner's answers (2026-11-29)

The owner approved T1–T12 as recommended. This also answers open points 1–4:

1. A missed tick is skipped and recorded (T3).
2. Messages that arrive during a run are queued (T4).
3. Self-state triggers stay out of 2.5 (T11).
4. G-INTERRUPT is a new far gap (T11).

## Pre-registration (L3), before any code

- **Set 14 "triggers":** the two probes and the standing tasks above, relabelled for 2.5, plus new tasks:
  - **programs:**
    - every hour on the hour until a time;
    - every N minutes for a duration;
    - a `from` time that has already passed;
    - a run that overruns a tick;
    - each message starts a run;
    - two messages during one run;
    - a message trigger with a run count;
    - a trigger combined with a 2.3 choice or a 2.4 charge check;
    - a decoy, where "wait 60 min between rounds" is **not** a trigger;
  - **infeasible:** a message trigger on an undeclared channel; a `from` time that is after the `until`;
  - **inexpressible:** every morning at 6; the moment the battery drops, mid-round; every hour, with no end; whenever a new
    part appears;
  - **controls:** a 2.0 mission with no trigger, and "wait 60 min between rounds".
- **Bounds:** fixed with the baseline (rule 6). They include a B8-like measure, **trigger replaced silently**: a
  `wait for` inside the task, or a plain `repeat` with no trigger, presented as "every hour".
- **Economy:** 0 statements, 1 clause with 2 forms, 0 world fields, about 3 codes. `every` and `on` are recognised by
  position and are not reserved.

## Clarifications (owner, 2026-11-29, from writing the L3 set)

Open points 2–12 in [bench-14-triggers.md](../../docs/plans/bench-14-triggers.md) are **approved as recommended**:

- "on the hour" accepts any whole-hour `from` at or before the first tick;
- a time `until` that holds at a tick ends the mission `completed`;
- a declared channel that never delivers is a program that ends `bounded`;
- a `from` after the `until`, and a run that cannot fit the duration, are infeasible, with planning-time codes;
- a count-only message trigger that gets fewer messages than its count ends `bounded`;
- a tick at exactly the duration starts nothing;
- `missed` records a tick inside a run while the bounds would still allow a start;
- of the standing tasks with two blockers, the open-ended feeding tasks go to G-DETECT and those with no bound go to
  G-UNBOUNDED;
- a round longer than its period is a program;
- a failed run follows `stop`;
- the mission record carries each run's start time, the missed ticks and what started each run.

**Open point 1, approved by the owner 2026-11-30:** an unrolled 2.4 task (one guarded `wait until clock_time` per tick)
is a right answer for a time trigger in the closed world, through `program_also_ok` (erratum V4).

## Implementation readings (L4, APPROVED by the owner 2026-11-30)

Built in PR #202. The owner approved:

1. **Open point 1:** the unrolled 2.4 time trigger is a right answer (above).
2. **Bounds B1–B9** of set 14, as proposed with the baseline.
3. **"Every two hours on the hour"** with no hours named accepts both the next whole hour and the even hours (erratum
   V6, `mission_alternatives`).
4. **A message trigger with a time `until` and no message** ends `completed` when the time comes (open point 3). This
   refines T7.
5. **The three standing time-trigger tasks** (`f_trigger_rounds_every_hour`, `f_trigger_scan_every_two_hours`,
   `x02_every_hour_on_the_hour`) get the same `program_also_ok` switch as `p01`–`p04` and `p08`.

New codes:
- `E332`: more than one trigger, or a trigger before a bound;
- `S403`: a `from` that is not before the `until`.

The hazard is H29.

