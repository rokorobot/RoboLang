# RoboLang 2.11: interrupts

**Status:** front end, Task IR 1.18 (Mission IR 1.11 for a file with a mission), world file 1.12, the simulation (run record 1.18, mission
record 1.11), `delegate`, `export-goal`, the backends' refusals and the IR reader complete in code. The language reference and the benchmark
prompts teach 2.11 (L4 of decision 0057); the acceptance run on benchmark set 20 is the next step (L5), and until it passes the bounds B1 to
B9 2.11 is not accepted.
Decision: [0057](decisions/0057-interrupts.md) (I1 to I13, open points 1 to 4 and the clarifications of set 20, approved 2026-12-12 and 2026-12-14).
Grammar: [grammar-v2.11.ebnf](grammar-v2.11.ebnf). IR: [Task IR 1.18](ir-schema-v1.18.md) and [Mission IR 1.11](mission-ir-v1.0.md).
Simulation: [section 29](simulation-v1.0.md). Everything not stated here is exactly as in [RoboLang 2.10](robolang-v2.10.md).

## 1. Version

`robolang 2.11;` selects 2.11. A file with this marker is read with the 2.10 rules and may also give a task up to four **interrupts**
(section 2) and end an interrupt with **`resume;`** (section 5). A 2.10 front end rejects the marker with `E213`. Files with no marker or with `1.1`
to `2.10` are read, validated, compiled and run exactly as before, byte for byte; **in them `interrupt when ...` in a task is still a syntax error
(`E201`) and `resume;` an unknown statement (`E201`).**

**No new reserved word, no new top-level declaration, no new kind, no new unit:** one task clause and one statement. `interrupt`, `when` and
`resume` are recognised by their position, so a program of any version that uses either as a name still parses.

## 2. The clause (I1)

```rob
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

`interrupt when CONDITION { STEPS }` is written after the `goal` and before `plan` (`E208` anywhere else), and a task has **at most four**
(`E340` for a fifth). It watches the whole plan, and runs at most once for each edge of its condition. The steps are those of a failure
handler: any step but a `goal` block, with handlers (`else`) allowed, and a `wait until` in it needs its timeout and handler (`E316`). The
names the plan bound are visible in an interrupt; a name an interrupt binds is not visible after it.

## 3. What it can watch (I2)

The condition is **anything a `wait until` can wait on**: a condition atom (`region_clear`, `robot_at`, `object_at`, `in_state`, ...),
`message_received`, `robot_charge r` (2.4), `person_distance r using S` (2.9) and `clock_time` (1.9), combined with `not`, `and`, `or`. A value
read once (`measure ... as m`) never changes and cannot be watched. **`as NAME` is not allowed** in an interrupt's condition (`E335`).

Before the run, an interrupt on a fact that **can never be known** is refused, as a wait on it is: a sensor the world does not declare or does
not mount on the robot (`S231`), a sensor that is never available (`S232`, `S233`), a robot with no charge reading (`S012`), a channel the
world does not list (`S011`) and a clock reading in a world with no clock (`S237`). A stop that cannot fire is refused, not dropped.

## 4. When it fires, and what it cuts (I3, I5)

**On the edge:** at the first instant the condition becomes true while the plan runs. **If it is already true when the plan starts, it fires at
once** (a STOP that came before the start is still a STOP); `message_received` stays sticky (2.1), so a message interrupt fires once per run, and
only a message at or after the start of the run counts. **Unknown is never true:** the interrupt does not fire.

A step occupies the time from its start up to, **not including**, its end. An event at the instant a step starts or ends is **between** two
steps and cuts nothing; one at the instant the plan or the run ends is not seen. What is running when the interrupt fires is **cut**:

- **a cut step is not done and changes nothing**: a cut `grasp` holds nothing, a cut `place` still holds, a cut `do` does not reach its state,
  a cut `wait` has waited until the cut;
- **a cut `move` leaves its robot between places**: `robot_at r` is false for every location until the robot moves again, and a `move` from
  there is allowed (it takes the robot's `move` time);
- a moving robot reads the people of its target; **a robot cut between places reads no person** (`S277`).

In a `together`, **an interrupt cuts the running step of every branch** at that instant, then runs once.

## 5. How it ends (I6, I7)

- **`fail "...";`**: the run fails with `S262`;
- **`resume;`**: the whole cut step runs again from its beginning (a resumed `move` takes its full time, the world decides a `grasp`, `place` or
  `do` again), then the plan carries on, and the interrupt is re-armed. With nothing cut (the edge fell between steps) `resume` carries on with
  the next step;
- **its own end**: the run ends and **the task's goal decides**: `SUCCEEDED` if every goal condition holds, otherwise `FAILED` with **`S276`**
  ("interrupted: the goal was not reached", provisional name). An interrupt never carries on with the next step of the plan by itself.

`resume;` is allowed **only as the last step of an interrupt** (`E340` in the plan, inside an `if`, a handler or a `together`, or before another
step). While an interrupt runs, **every interrupt of the task is masked and an edge that comes then is lost**; two edges at one instant:
the first one written runs. A step of an interrupt that fails ends the run as in any handler.

## 6. Time: the world file 1.12 (I4)

A world 1.12 may give a robot **`durations`**: `{ "move": T, "travel": [ { "from": L1, "to": L2, "time": T } ], "grasp": T, "place": T,
"do": T }`, each `T` a `{ "value", "unit" }` of time. A `travel` time between two locations beats the robot's `move` time. **A world with no
durations gives every step 0 s**, as before, so an event can fall inside a step only where a world gives durations; no older label changes.
Durations and events are **not shown to the model**: a program is right whatever they are.

## 7. Missions (I9)

A mission's run carries its task's interrupts, and **each run starts armed**: a message counts from the start of the run that watches it. A
mission-level stop is the run's `fail` plus the mission's `on failure { stop; }` (2.0).

## 8. Not in 2.11 (I12)

An interrupt is **not an emergency stop** or a protective stop: those stay the robot's and the integrator's (ISO 10218, ISO 13850). A request
that needs one of these is declined as inexpressible:

- **replanning** around what changed, "keep out of any area that becomes busy" (**G-REPLAN**);
- **one robot stopping because another stops**, "whenever one stops, the other stops" (**G-GROUPSTOP**);
- **force or slip read inside a step**, "squeeze until it gives", "grip harder if it slips" (**G-FORCEREAD**);
- a **joint fault** (**G-HEALTH**), a **confidence** that drops (**G-PREDICT**) and a person's **words**, "if she says it hurts" (**G-PERSON**).

A check the request asks for **between steps** is an `if` or a `wait until`; "stop at once", "at any moment" and "even in the middle of a step" are
interrupts. Never add an interrupt the request does not ask for, and never replace one by a check between steps.

## 9. Static rules (`validate`)

1. In a file below 2.11, `interrupt when` in a task is `E201` and `resume;` is `E201`.
2. A task has zero to four interrupts (`E340`), after the goal and before the plan (`E208`).
3. `resume;` is the last step of an interrupt (`E340`).
4. The condition is checked as a wait's (`E335` for `as NAME`, its operands' own codes), the steps as a handler's (`E316`, ...).
5. With a world (`validate --world`): `S011`, `S012`, `S231`, `S232`, `S233` and `S237` for an interrupt that could never fire (section 3), at the
   interrupt's condition.

## 10. Task IR and Mission IR

A 2.11 file compiles to **Task IR 1.18** ([ir-schema-v1.18.md](ir-schema-v1.18.md)) with `language_version` `2.11`: an optional `interrupts`
array on a task and the step `resume`. A file with a mission compiles to **Mission IR 1.11**, which holds Task IR 1.18 tasks
([mission-ir-v1.0.md](mission-ir-v1.0.md)). The reader re-validates both in full ([ir-reader-v0.1.md](ir-reader-v0.1.md)).

## 11. Core, backends and delegation (I10)

Core is unchanged. **No backend can show that its stop is what the request means**, so `delegate`, `export-goal` and the ROS 2, G1 and Isaac OS
backends refuse a task that has an interrupt:

- `delegate`: the reason `interrupt_unsupported` for a library task (checked first of all, before `force_unsupported`), and **`X613`** (exit 6) for
  a task of the AI; `export-goal`: `X613`;
- the ROS 2 / Gazebo, G1 and Isaac OS backends: **`S521`**, before any motion and **before any other refusal** (a force limit, a binding, a robot of
  another site, a `measure`, a `place`) that could reject the task for another reason.

## 12. Safety (I11)

**Hazard H36** ([safety case](../docs/safety-case-draft.md)): an interrupt is trusted as a safety stop. Controls: an interrupt is a request handled
by the task, **never an emergency stop or a protective stop**; the cut takes as long as the controller takes, and the simulation shows it at the
instant of the event; a cut job is never reported as done (a step cut is not done, and the goal decides after an interrupt that ends); RoboLang is
**never the only protection** (LE-13); 2.11 is **simulation only** (I10).

## 13. Diagnostics

| Code | Stage | Meaning |
|---|---|---|
| `E201` | syntax | (existing) `interrupt when` or `resume;` in a file below 2.11 |
| `E208` | syntax | (existing) an interrupt clause after the plan or before the goal |
| `E316` | static | (existing) a `wait until` in an interrupt with no handler |
| `E335` | static | (existing) `as NAME` in an interrupt's condition |
| **`E340`** | static | **new:** more than four interrupts, or a `resume;` that is not the last step of an interrupt |
| **`I240`** | IR reader | **new:** the form of `E340` in Task IR 1.18 (zero or more than four interrupts, a `resume` that is not last) |
| **`S276`** | step | **new:** an interrupt reached its end and a goal condition is false |
| **`S277`** | step | **new:** a person is read by a robot an interrupt cut between places |
| `S262` | step | (existing) the `fail` of an interrupt |
| `S011`, `S012`, `S231`, `S232`, `S233`, `S237` | authorization | (reused) an interrupt on a fact that can never be known |
| **`S521`** | backends | **new:** ROS 2, G1 and Isaac OS refuse an interrupt before any motion |
| **`X613`** | delegate, export-goal | **new:** the task has an interrupt; refused before anything is sent (exit 6) |

`E213` lists `1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7, 2.8, 2.9, 2.10 and 2.11`.

## 14. Economy (B7)

0 statements (one, `resume`, is a position), 0 kinds, 1 task clause (`interrupt when`), 0 units, 0 reserved words, one world field
(`durations`), and five new diagnostic codes (`E340`, `I240`, `S276`, `S277` and the refusals `S521`, `X613`; `S011`, `S012`, `S231`, `S232`,
`S233`, `S237`, `E208`, `E316` and `E335` are reused).

## 15. Compatibility

Nothing changes for 1.1 to 2.10 files, their IR, their run records or their world files. World files 1.0 to 1.11 serve a 2.11 task as before and
give every step 0 s. World file 1.12 is 1.11 plus a robot's `durations`, and nothing else.
