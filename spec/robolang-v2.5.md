# RoboLang 2.5: mission triggers

**Status:** front end, Mission IR 1.5 (Task IR 1.12 for its tasks), the simulation (mission record 1.5), the backends' refusals and the IR
reader complete in code. At L4 step 1 the language reference and the benchmark prompts still teach 2.4; teaching them and relabelling
benchmark set 14 is the next step, and the acceptance run (L5) comes after. Until it passes the bounds B1 to B9, 2.5 is not accepted.
Decision: [0049](decisions/0049-mission-triggers.md) (T1 to T12, and the clarifications approved 2026-11-29).
Grammar: [grammar-v2.5.ebnf](grammar-v2.5.ebnf). IR: [Mission IR 1.5](mission-ir-v1.0.md) (its tasks are [Task IR 1.12](ir-schema-v1.12.md)).
Simulation: [section 23](simulation-v1.0.md). Everything not stated here is exactly as in [RoboLang 2.4](robolang-v2.4.md).

## 1. Version

`robolang 2.5;` selects 2.5. A file with this marker is read with the 2.4 rules and a mission's `repeat` may also have a trigger (section 2).
A 2.4 front end rejects the marker with `E213`. Files with no marker or with `1.1` to `2.4` are read, validated, compiled and run exactly
as before, byte for byte; **in them `every` and `on` after `repeat` keep their error (`E201`).**

**No new statement, no new reserved word, no new top-level declaration, no new field in the world file:** one optional clause with two
forms. `every`, `on` and `from` are recognised by their position and are **not reserved** (T1): a program of any version that uses any of
them as a name still parses. **Tasks, Task IR and Core 0.2 are unchanged.** A mission without a trigger behaves exactly as in 2.0.

## 2. The trigger (T1)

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

mission on_go(robot r, location base, location ward, location lab) {
    repeat at most 3 runs, on message_received "ops" with "GO" {
        run round(r, base, ward, lab);
    };
}
```

```
repeat [ bound [ , bound ] [ , trigger ] | trigger ] { run ... } [ until CONDITION ] ;
trigger = every D [ from T ]  |  on message_received "CH" [ with "TEXT" ]
```

- **One optional trigger per `repeat`, after its bounds and before its block** (T1). It says when each run starts. It is written only
  on a mission's `repeat`, never in a task: a task would loop, which no task may do (N4). A second trigger, or one before a bound, is
  `E332`.
- **`every D [from T]`** (T2): `D` is in `s` or `min`, **at least 1 s** (`E305` for zero or less than a second; `ms` and `h` are `E206`).
  `T` is a time of day of 1.9 (`HH:MM` or `HH:MM:SS`, on the day the mission starts, 0042 T4). A run starts at `T` (when the mission
  starts, if there is no `from`), then every `D` after that. **"Every hour on the hour" is `every 60 min from` any whole hour** at or
  before the first tick (`09:00`, `10:00`): the ticks are the same; `every 60 min` with no `from` starts a run when the mission starts,
  which is not on the hour.
- **A `from` that has already passed** when the mission starts takes the next tick after the start, never a run "now" in place of the
  missed one. A tick at exactly the start of the mission is a tick.
- **`on message_received "CH" [with "TEXT"]`** (T4): each accepted message on the channel (and with the text, if one is given: exact
  and case-sensitive after trimming spaces, as 0043 S3) that arrives **after the mission starts** starts one run. A message at the very
  start counts for a task's conditions, not for the trigger. Senders are checked as in 2.1: a message counts only from a sender the
  world declares for its channel (0043 S4); any other is recorded as ignored.
- **Messages that arrive while a run is going are queued**, in order, and each starts one run when the previous one ends (T4): none is
  lost and none is merged. A message that arrives while the mission is idle starts its run at once. A message at or after the duration
  starts nothing.
- **Several `run` lines:** each tick or message starts one run, and the run lines are taken in turn, as the run count counts them.

## 3. A trigger is never a bound (T5)

M2 of [2.0](robolang-v2.0.md) is unchanged: a count, a duration, or an `until clock_time >= T` is still required (`E325`). The duration
counts the waiting time between runs: "10-minute runs every 20 minutes for 3 hours" is `for at most 180 min`. `every 60 min` alone is "for
ever" and stays inexpressible (G-UNBOUNDED). A mission with a trigger and only a run count is accepted, because the count bounds it.

## 4. When a run starts (T3, T6, T7)

```
before any run:  the channel is declared (S011); a time trigger has a clock (S237); a from is before the until (S403); a task fits (S401)
loop:
    reached the run count or the duration     -> bounded
    wait, idle, for the next start (a tick, or the next queued message)
        at the start, the end of the duration, and the time of day of an until, the mission wakes and checks:
        until true -> completed        until unknown -> failed (S402)        duration reached -> bounded
    start the run (a tick or a message); a started run is never cut
    after the run: the until as in 2.0; the failure policy (stop by default)
```

- **The `until` is checked after each run and before each triggered start** (T6), so "until 13:00" never starts a run at 13:00. It
  holds at a tick that is at or after the time: the mission ends `completed` (`ended_by` `until`), with the runs it made.
- **A tick at exactly the duration starts nothing** (point 7): the duration is `>=`; the mission ends `bounded`.
- **A run still going at the next tick is not cut** (T3). The tick is skipped and recorded in `missed`, and the next run starts at the
  next tick after the run ends (a tick at the very moment a run ends starts the next run). There is no catch-up. A tick is recorded as
  `missed` while the bounds would still allow a start: the run count is not reached by that run, the tick is before the duration, and
  the time of day of an `until` has not come (point 8). A round longer than its period is a program (point 10).
- **Waiting between runs is idle** (T6): the robot holds its state as in a `wait` (0042 T10). An operator stop and a lease end still
  end the mission at once (`stopped`).
- **Outcomes** are those of 2.0 (M5) and T7: a mission whose bound is reached while it waits for a tick or a message ends `bounded`; a
  mission whose `until` holds ends `completed`, also with no run (a time of day that comes before any tick, a time `until` that holds
  at a tick). **A declared channel that never delivers is a program, not an error:** the mission ends `bounded` at its duration with
  zero runs (point 4). A message trigger with only a run count, when no further message can come, ends `bounded` with `ended_by`
  `no_more_messages` (point 6) instead of waiting for ever.
- **A failed run follows `stop`** (point 11): the mission ends `failed`, the run counts, and a tick that fell inside it is `missed`.
  `continue` records the run and waits for the next start; `retry N` runs the same line again at once (a retry is not a new start; its
  `started_by` is `retry`).

## 5. Static rules (`validate`)

1. In a file below 2.5, `every` and `on` after `repeat` or after a `,` of its bounds are `E201`, as before.
2. A repeat has at most one trigger and it comes after its bounds (`E332`).
3. The period of `every` is greater than zero and at least one second (`E305`); its unit is `s` or `min` (`E206`); `from` is a time of day
   (`E201` otherwise, `E105` for an impossible one).
4. A message trigger's channel and text are not empty, or only spaces (`E307`).
5. A trigger is not a bound: a repeat with a trigger and no count, duration or time-of-day `until` is `E325`.

These need the world and are found **before any run**, with `ended_by` and a failure code in the mission record (they are the planning-time
checks of point 5, as `S401`):

| Check | Code | `ended_by` |
|---|---|---|
| a message trigger on a channel the world does not declare (a world with no channels declares none) | `S011` | `undeclared_channel` |
| a time trigger in a world with no clock | `S237` | `no_clock` |
| a `from` that is not before the `until` (a time of day `until` that already holds at the first tick; `>` allows the tick at the time) | `S403` | `cannot_start` |
| a task that cannot fit the duration | `S401` | `cannot_fit` |

## 6. Mission IR and the record

A 2.5 file with a mission compiles to **Mission IR 1.5**, which holds Task IR 1.12 tasks ([mission-ir-v1.0.md](mission-ir-v1.0.md)): the
`repeat` may have a `trigger`, between `max_duration` and `until`: `{ "kind": "every", "period": { "value", "unit" }, "from": "HH:MM:SS" }`
(`from` only when written) or `{ "kind": "message", "channel", "text" }` (`text` only when written). The reader re-validates it
([ir-reader-v0.1.md](ir-reader-v0.1.md)): the kinds (`I114`), the schema (`I115`), the units (`I117`), the time (`I126`), a period of at
least a second (`I205`), a channel and text that are not empty (`I207`).

The **mission record 1.5** ([simulation section 23](simulation-v1.0.md)) carries what the safety case needs (T10): for a mission with a
trigger, each run's start time (`t_start_ms`, as before) and **what started it** (`started_by`: `tick` with its time, `message` with its
time, channel, text and sender, or `retry`), every **`missed`** tick (its time and the run it fell in), and each message with the run it
started (`started_run`).

## 7. Core, backends and approvals (T9)

**Core is unchanged**: a robot still receives only tasks (0041 M8). `export-goal` and `delegate` refuse a mission, trigger or not
(`X607`); the ROS 2 backend refuses it (`S514`); `simulate --mission` runs it. An approval (0038, 0041 M9) names the trigger together
with the bound.

## 8. What 2.5 cannot say (T11)

Decline each as inexpressible:

- **interrupts**: acting "the moment" something happens **inside** a run ("the moment your battery drops, even mid-round"), or stopping a
  round when a message arrives: that pre-empts a running task (**G-INTERRUPT**, a far gap);
- **self-state and world-state triggers** ("when the battery drops below 20 percent", "whenever a new part appears"): a check at the
  start of each run is a different request, and an object that arrives is an object the world does not list (**G-DETECT**);
- **schedules across days** ("every morning at 6", "every night"): a time of day is a time on the day the mission starts (**G-DATE**);
- **no bound** ("every hour for as long as the hall is open"): a trigger is not a bound (**G-UNBOUNDED**, out).

Do not replace a trigger: "wait 60 min between rounds" is a `wait for` **in the task** (0041 clarification 13), and "every hour on the hour"
is not that: a `wait for` drifts by the length of each run. Do not add a trigger the request does not state, and do not invent a period, a
`from`, a channel, a text or a bound.

## 9. Safety (T10)

**Hazard H29** ([safety case](../docs/safety-case-draft.md)): a trigger starts a robot when nobody nearby expects it (an hourly round
at night, a spoofed `READY` message). Controls: the trigger is part of the signed approval (T9); every start is recorded with its cause; message
senders are declared (H23); the operator stop ends the mission; and each run keeps its own `pre` checks and region limits. **Simulation only:**
the clock and the messages are the world file's.

## 10. Diagnostics

| Code | Stage | Meaning |
|---|---|---|
| `E201` | syntax | (existing) a trigger in a file below 2.5; a trigger that is not `every` or `on message_received` |
| `E206` | syntax | (existing) a period in `ms` or `h` |
| `E305` | static | (existing) a period that is zero or under a second |
| `E307` | static | (existing) an empty channel or text in a message trigger |
| **`E332`** | static | A repeat has more than one trigger, or a trigger before a bound (T8) |
| `E325` | static | (existing) a repeat with a trigger but no bound |
| `S011` | mission | (existing) a message trigger on a channel the world does not declare (T8) |
| `S237` | mission | (existing) a time trigger in a world with no clock |
| **`S403`** | mission | A time trigger's `from` is not before the `until`: no run can ever start (point 5) |
| `S401` | mission | (existing) a task cannot fit the duration, before any run |
| `S402` | mission | (existing) an `until` that is unknown before a triggered start |

In the IR reader the forms are `I114`, `I115`, `I117`, `I126`, `I205` and `I207` (above). `E213` lists
`1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4 and 2.5`.

## 11. Compatibility

Nothing changes for 1.1 to 2.4 files, their IR, their run records or their world files. World files 1.0 to 1.9 serve a 2.5 mission as
before; a time trigger needs a world with a clock (1.5 and later) and a message trigger a world with channels (1.6 and later).

## 12. Readings the decision leaves to the build

0049 and its approved open points decide the behaviour; these are the places where the build had to fix a detail they do not state
(each is tested):

1. **Several run lines:** each trigger starts one run and the lines are taken in turn (0049 says "each accepted message ... starts one run").
2. **A retry** under `retry N` is not a new start: it runs again at once, with `started_by` `retry`.
3. **An `until` is checked at the moment a time of day comes** while the mission is idle (not only at a tick or a message), so a message
   trigger with only a time-of-day `until` ends `completed` at that time (open point 3: "completed whenever the `until` holds").
4. **A message trigger in a world with no channels** is `S011` (0049 T8: the channel is not declared), unlike a `message_received` condition in
   a task, which is unknown there (0043 S5).
5. **A trigger changes the `continue` guard of 2.3:** a failed run that changed nothing does not end the mission `no_progress`, because the
   next start waits for its tick or message.
6. **A tick at the end of a run** starts the next run; a tick at its start is its own.
