# RoboLang simulation — semantics, world files 1.0 to 1.7 and run records 1.0 to 1.10

**Status:** RL-BASIC-01a specification, **approved by the owner on 2026-10-26**. Every choice
in it is recorded in [decision record 0004](decisions/0004-rl-basic-01a-simulation-semantics.md)
(B1–B16).
**Milestone:** RL-BASIC-01, as approved in
[decision record 0003](decisions/0003-language-foundation.md) (F4) and defined in
[RL-FOUNDATION-01 section 6](architecture/rl-foundation-01-language-foundation.md#6-rl-basic-01--functional-simulation-executor).
**Implementation:** none. RL-BASIC-01b implements this specification only after the owner
separately authorizes implementation.
**Language:** RoboLang 1.1 ([`robolang-v1.1.md`](robolang-v1.1.md)), unchanged.
**IR:** Task IR 1.0 ([`ir-schema-v1.0.md`](ir-schema-v1.0.md)), unchanged.
**Later languages:** RoboLang 1.2 sources are covered by [`robolang-v1.2.md`](robolang-v1.2.md) section 8;
RoboLang 1.3 sources (goals, typed sensors, run record 1.2) by section 10 of this document. RoboLang 1.4 (branching), 1.5 (failure handlers), 1.6 (measured
values, world file 1.2, run record 1.5), 1.7 (region limits, world file 1.3, run record 1.6) and 1.8 (declared actions,
world file 1.4, run record 1.7) and 1.9 (clock readings, world file 1.5, run record 1.8) by sections 12, 13, 14, 15, 16
and 17.
**Fixtures:** [`tests/fixtures/simulation/`](../tests/fixtures/simulation/README.md)

> **Simulation only.** This document defines what a RoboLang 1.1 task does in a symbolic,
> deterministic simulation. A run that ends `SUCCEEDED` says that the task's steps were
> consistent with a declared simulated world. It says nothing about how a real robot would
> move, whether a task is safe to run on hardware, or whether any safety limit was enforced.
> No part of this specification connects to ROS 2, an adapter or hardware.

---

## 1. Scope

Defined here:

- the `robolang simulate` command: its inputs, processing order, exit status and output
  (section 2);
- the world file, schema 1.0 (section 3);
- what each RoboLang 1.1 construct does in simulation (section 4);
- the run record, schema 1.0 (section 5), and how its run ID is derived (section 6);
- the stable codes for world-file errors and run failures (section 7);
- how the acceptance tests T1–T19 map onto fixtures (section 8).

Not defined here: execution of externally supplied IR documents, ROS 2 or any adapter,
physical execution, RoboLang Core schemas, A2R and R2R, concurrency, new `.rob` syntax, motion
planning, kinematics, collisions and speed (section 4.8).

## 2. Running a simulation

### 2.1 Command

```text
robolang simulate FILE.rob --world WORLD.json [--task NAME] [--seed SEED] [--bind NAME=ID ...]
```

- `--task NAME` selects the task. A file with exactly one task may omit it. A file with
  several tasks and no `--task` is a usage error. Running all tasks is never a default
  (`robolang-v1.1.md` section 9).
- `--seed SEED` is a string of 1 to 64 characters from `A–Z a–z 0–9 . _ -`. The default is
  `0`. The seed only distinguishes runs of identical inputs (section 6); the simulation has
  no random behavior.

- `--bind NAME=ID` binds a task parameter on the command line (section 2.5).

`simulate` is a separate command. `validate` and `inspect` are unchanged and still never
execute anything.

### 2.2 Processing order

1. Check the arguments, including the seed.
2. Read `FILE.rob` and run the complete existing front end on it (`compile_source`): lexing,
   parsing and static validation of the whole file. Warnings are printed and do not stop.
3. Select the task.
4. Read `WORLD.json` and validate it against section 3, including the bindings for the
   selected task (the `--bind` bindings if there are any, section 2.5).
5. Create the run, execute it (section 4) and write the run record (section 5).

Each step runs only if the previous ones succeeded. In particular, nothing is executed for a
source file with any error, anywhere in the file (`robolang-v1.1.md` section 1).

### 2.3 Exit status

| Status | Meaning | Run record |
|---|---|---|
| 0 | The run ended `SUCCEEDED` | Written |
| 1 | The source file is not valid RoboLang 1.1 | None |
| 2 | Usage error: bad arguments or seed, unreadable file, unknown task name, several tasks and no `--task`, a malformed or repeated `--bind`, a `--bind` name that is not a parameter (section 2.5) | None |
| 3 | The world file is not valid (section 3.9), or a `--bind` binding is incomplete or names a missing entity or one of the wrong kind (section 2.5) | None |
| 4 | The run ended `FAILED` | Written |
| 5 | The run ended `CANCELLED` | Written |

Statuses 0, 1 and 2 keep the meaning they have for `validate` and `inspect`.

### 2.4 Output

- **stdout:** the run record (section 5), only for statuses 0, 4 and 5.
- **stderr:** front-end warnings and diagnostics, world-file diagnostics, and for a run one
  summary line that begins with `simulation only:` and names the run ID, the final state and
  the failure code if there is one, followed by the step and a short meaning of the code
  (section 7.2), for example `FAILED (S301): a goal condition is false after the last step`.

World-file diagnostics have the form

```text
<file>: error[E503] at /robots/arm1/colour: unknown field 'colour'
```

where the location is a JSON Pointer (RFC 6901) into the world document. A validator may stop
at the first error; when one object lacks several required fields, the error names all of them.
Each invalid world fixture contains exactly one error.

### 2.5 Bindings on the command line

`--bind NAME=ID` binds the task parameter `NAME` to the entity `ID` of the world. It may be
repeated, and one flag may carry several pairs: `--bind r=arm1 box=box1` is the same as
`--bind r=arm1 --bind box=box1`. Give `FILE` before `--bind`, because the flag takes every
following word that is not another flag.

- If any `--bind` is given, these bindings are the bindings of the run. The `bindings` of the
  world file's entry for the task are ignored entirely: there is no merging, so a parameter
  that `--bind` leaves out is unbound (`E506`), even if the world file binds it. The entry's
  `faults` and `cancel` still apply. The entry may be missing, or may leave out `bindings`
  (section 3.5). Entries for other tasks are checked for form as always.
- If no `--bind` is given, nothing changes: the world file's bindings are used (section 3.5).
- The bindings follow the rules of section 3.5: every parameter is bound exactly once, to an
  entity of its type, and no other names appear.

Errors:

| Error | Exit | Diagnostic |
|---|---|---|
| An item that is not `NAME=ID` (no `=`, empty side, `NAME` not an identifier, `ID` not an entity ID) | 2 | `invalid --bind '<item>': use NAME=ID` |
| The same `NAME` twice, whatever the IDs | 2 | `invalid --bind: parameter '<name>' is bound more than once` |
| A `NAME` that is not a parameter of the selected task | 2 | `--bind: '<name>' is not a parameter of task '<task>'` |
| A parameter left unbound (`E506`), an undeclared `ID` (`E505`), an `ID` of the wrong kind (`E507`) | 3 | World-file diagnostic (section 2.4), with `--bind` in place of the file name and the pointer `/bindings` or `/bindings/<name>` |

No new codes are defined; `E508` cannot occur for `--bind`, because an unknown name is a usage
error. The checks of exit 2 happen before the world file is read. The choices are recorded in
[decision record 0016](decisions/0016-cli-bindings.md).

## 3. World file, schemas 1.0 and 1.1

World file schema **1.1** is schema 1.0 plus two optional object fields (3.3), so that an object
can become a Core `thing` (`export-goal`, [`export-goal-v0.1.md`](export-goal-v0.1.md)). Everything
else, including how a run reads the file, is the same: `simulate` ignores `class` and `mass`. A file
declares one version, and a 1.0 file behaves exactly as before, including rejecting `class` and
`mass` as unknown fields (`E503`). The run record's `inputs.world_schema_version` is the file's
version.

### 3.1 Document

A world file is a UTF-8 JSON document (RFC 8259) with one object at the top level:

```json
{
  "world_schema": "robolang.sim.world",
  "world_schema_version": "1.0",
  "locations": ["home", "shelf", "table"],
  "regions": { "cell": { "clear": true } },
  "robots": {
    "arm1": {
      "ready": true,
      "location": "home",
      "gripper": true,
      "max_speed": [{ "value": "1", "unit": "m/s" }]
    }
  },
  "objects": { "box1": { "present": true, "location": "shelf" } },
  "sensors": { "camera_top": { "robot": "arm1", "available": true } },
  "events": [],
  "tasks": {
    "demo_pick_and_place": {
      "bindings": { "r": "arm1", "box": "box1", "src": "shelf", "dst": "table", "cell": "cell" }
    }
  }
}
```

| Field | Required | Content |
|---|---|---|
| `world_schema` | yes | Exactly `"robolang.sim.world"` |
| `world_schema_version` | yes | `"1.0"`, `"1.1"`, `"1.2"` (section 14.1), `"1.3"` (section 15.1), `"1.4"` (section 16.1) or `"1.5"` (section 17.1) |
| `locations` | yes | Array of location IDs |
| `regions` | no | Object: region ID → region (3.3) |
| `robots` | no | Object: robot ID → robot (3.3) |
| `objects` | no | Object: object ID → object (3.3) |
| `sensors` | no | Object: sensor name → sensor (3.3) |
| `events` | no | Array of scripted events (3.6) |
| `tasks` | yes | Object: task name → task entry (3.5) |

General rules:

- Unknown fields are errors at every level. Duplicate keys in any object are errors.
- A missing optional collection is the same as an empty one.
- JSON numbers appear only as step indices (3.5), which are positive integers written without
  a fraction or exponent. Measured values are quantities (3.7).
- The world file is input, not trusted state: it is validated completely before a run is
  created, and the world it describes exists only in the simulation.

### 3.2 Entities and names

Locations, regions, robots and objects are **entities**. An entity ID has the form of a
RoboLang identifier: an ASCII letter, then ASCII letters, digits or `_`. IDs are unique across
all four kinds, so a binding names exactly one entity. Reserved words are allowed as IDs; IDs
never appear in `.rob` source.

Sensors are not entities. A sensor is named by the non-empty string a task uses in
`inspect … using "…"` and `sensor_ok "…"`. Channels are not declared.

### 3.3 Entity state

State that a world file does not assert is **unknown**. An unknown fact is never treated as
true (section 4.4).

**Region:** `{ "clear": true | false }`. `clear` may be omitted: unknown.

**Robot:**

| Field | Required | Content |
|---|---|---|
| `location` | yes | ID of a declared location |
| `gripper` | yes | `true` if the robot has a gripper |
| `ready` | no | `true` or `false`; omitted means unknown. Readiness for physical actions (4.5) |
| `max_speed` | no | Array of quantities with unit `m/s` or `rad/s`, at most one per unit. The robot's declared maxima (section 4.3) |

**Object:**

| Field | Required | Content |
|---|---|---|
| `present` | no | `true` or `false`; omitted means unknown |
| `location` | no | ID of a declared location |
| `held_by` | no | ID of a declared robot |
| `class` | no | **1.1 only.** A lowercase word: `a`–`z` and `_`, starting with a letter, at most 64 characters (a Core thing class, `core-v0.1.md` 5.5). Not 1.0 (`E503`); malformed `E504` |
| `mass` | no | **1.1 only.** `{ "value": "<decimal>", "unit": "kg", "uncertainty": "<decimal>" }`. `value` is greater than zero, `uncertainty` is zero or more, both exact decimal strings as in 3.7; the unit is `kg`. Another field is `E503`, a malformed one `E504` |

An object that is `present: true` has exactly one of `location` and `held_by`. An object that
is not present, or whose presence is unknown, has neither. A robot named in `held_by` has a
gripper, and a robot holds at most one object.

**Sensor:**

| Field | Required | Content |
|---|---|---|
| `robot` | no | ID of the declared robot the sensor is mounted on. Omitted: not mounted on a robot |
| `available` | no | `true` or `false`; omitted means unknown |

### 3.4 Robot profile

In RoboLang 1.1 a robot's capability profile is minimal: `gripper`, its mounted sensors, and
its `max_speed` maxima. There is no reach, workspace, payload or travel model: every robot can
`move` to every declared location.

### 3.5 Task entries

`tasks` maps a task name to an entry for that task. Only the entry for the selected task is
used; it must exist, unless `--bind` is given (section 2.5), in which case it may be missing and
its `bindings` may be left out and are ignored. Entries for other names are validated for form only, so one world file
can serve several tasks.

| Field | Required | Content |
|---|---|---|
| `bindings` | yes | Object: parameter name → entity ID. Every parameter of the task is bound, to an entity of its type (`robot`, `object`, `location`, `region`). No other names appear. Two parameters may be bound to the same entity |
| `faults` | no | Array of `{ "step": N }`: the plan's step N fails when it is reached (4.6). N is a 1-based index into the task's `plan`; each N at most once |
| `cancel` | no | `{ "before_step": N }`: the run is cancelled when step N is reached, before it executes (4.6) |

### 3.6 Events

An event changes one fact at a simulated time:

```json
{ "at": { "value": "5", "unit": "s" }, "fact": "region_clear", "target": "cell", "value": true }
```

| `fact` | `target` |
|---|---|
| `robot_ready` | A robot ID |
| `region_clear` | A region ID |
| `sensor_available` | A declared sensor name |

`at` is a duration (3.7) measured from the start of the run and greater than zero. `value` is
`true` or `false`. Events are applied in order of `at`, and in file order for equal times,
when the simulated clock reaches their time (4.2).

### 3.7 Quantities

A quantity has the IR form (`ir-schema-v1.0.md` section 3.5): `{ "value": "<decimal>",
"unit": "<unit>" }`, with the value an exact decimal string (digits, optional fractional part,
no sign, no exponent). Durations use `ms`, `s` or `min`; speeds use `m/s` or `rad/s`. Event
times and speeds are greater than zero.

### 3.8 Validation

A world file is valid when it satisfies sections 3.1 to 3.7 and the bindings of the selected
task are complete and correctly typed. Validation runs after the task is selected, because the
bindings, fault indices and cancellation index depend on it.

### 3.9 World-file errors

| Code | Meaning |
|---|---|
| `E501` | Not readable as a UTF-8 JSON document, or an object has a duplicate key |
| `E502` | `world_schema` or `world_schema_version` is missing or not supported |
| `E503` | Unknown field |
| `E504` | A required field is missing, or a value has the wrong form (type, ID syntax, quantity, unit, integer) |
| `E505` | Reference to an undeclared location, robot, region, object or sensor |
| `E506` | No entry for the selected task, or a parameter of the selected task is not bound |
| `E507` | A parameter is bound to an entity of the wrong type |
| `E508` | A binding names something that is not a parameter of the selected task |
| `E509` | Duplicate entity ID, within a kind or across kinds |
| `E510` | Inconsistent state (section 3.3): an object's presence and position disagree, an object is held by a robot without a gripper, or a robot holds more than one object |
| `E511` | Invalid script: a fault or cancellation step outside the selected task's plan (1.4: a fault on an `if`), a repeated fault step, two `max_speed` maxima with the same unit, or an event whose target is of the wrong kind for its fact |
| `E512` | World file 1.2 (section 14.1): an unknown kind in `measures`, `properties` or a `property` event |
| `E513` | World file 1.2: a unit that is not a unit of the kind |
| `E514` | World file 1.2: a label with a unit or an uncertainty |
| `E515` | World file 1.2: a `property` event whose target is not a declared entity |
| `E516` | World file 1.3 (section 15.1): an unknown ability in a robot's `honours` |
| `E517` | World file 1.4 (section 16.1): an unknown `target` or `value` kind in a robot's declared action |
| `E518` | World file 1.5 (section 17.1): a `clock` whose `start` is not a local date and time or whose `zone` is not a zone name |
| `E520` | World file 1.14 (section 31.1): the `versions` of an action make no sense (a number twice, no `current`, a `current` that is not listed or not approved), or an `approval` event names a version the robot's action does not list, or withdraws the current one |
| `E521` | World file 1.14 (section 31.1): a `learned` sensor that does not measure `label`, or a thing it learned on that the world gives a label it does not report |
| `E519` | World file 1.6 (section 19.1): a `channels` or `messages` entry that makes no sense: no channel declared, a channel with no allowed sender, an empty message text, a message on a channel the world does not declare, a sender that is a robot the world does not declare |

## 4. Execution semantics

Names in a task are parameters; during a run each one stands for the entity it is bound to.
"Robot `r`" below means the robot bound to parameter `r`.

### 4.1 States

```text
CREATED → VALIDATED → AUTHORIZED → RUNNING → SUCCEEDED | FAILED | CANCELLED
```

| State | Entered when |
|---|---|
| `CREATED` | The source and world file are valid and the run ID is assigned |
| `VALIDATED` | The bindings have been resolved for the selected task |
| `AUTHORIZED` | The safety-limit check of 4.3 passed. The authorization is for simulation only; there is no other mode |
| `RUNNING` | Execution starts at simulated time 0 |
| `SUCCEEDED` | Every precondition was true and every step succeeded |
| `FAILED` | The authorization check, a precondition or a step failed |
| `CANCELLED` | A scripted cancellation was reached |

A run that fails the authorization check goes from `VALIDATED` to `FAILED`. Input errors
(exit statuses 1 to 3) create no run, so every run record starts with `CREATED, VALIDATED`.

### 4.2 Simulated clock

- Time starts at 0 and is held as an **exact decimal number of milliseconds**. Durations
  convert exactly: `ms` × 1, `s` × 1000, `min` × 60000. No floating-point arithmetic is used.
- Only `wait for` and `wait until` advance the clock. Every other step takes zero simulated
  time.
- Whenever the clock advances to time *t*, every event with `at` ≤ *t* that has not been
  applied yet is applied, in event order (3.6). Events later than the end of the run are never
  applied.
- Nothing waits in real time.

### 4.3 Authorization and safety limits

The `simulate` command authorizes this one run in simulation mode. Before the run reaches
`AUTHORIZED`, each `@safety max_speed` limit of the task is examined in source order:

- A limit **without a unit** (`W401`) is not compared with anything. Its status is
  `unit_unspecified_not_enforced`.
- A limit **with a unit** is compared with every robot bound to a robot parameter of the
  task, in parameter order. If a robot declares no maximum for that unit, the run fails with
  `S002`. If the limit is greater than the robot's maximum, it fails with `S001`. Otherwise
  the limit's status is `checked_against_profile_not_enforced`.

This is a configuration check. No speed is simulated, so **no limit is ever enforced**, and
no run record reports a limit as enforced.

A RoboLang 1.7 task may also carry **region limits** (`@safety no_go_region R;`, `@safety in_region R;`). They sit in
the same list, in source order, and are examined by the same loop with the rules of section 15.3: a limit that passes
has the status `checked_against_world_not_enforced`; one that fails has `failed_check` and the run fails with
`S003`, `S004` or `S005` before `AUTHORIZED`. Limits after the failed one are `not_checked`.

A RoboLang 1.8 task is also checked for its declared actions after the limits, by section 16.3: a failed check fails the
run with `S006`, `S007`, `S008` or `S009` before `AUTHORIZED`. A RoboLang 1.9 task is checked after that for a wait for
a time that has already passed, by section 17.3: `S010`.

### 4.4 Conditions

A condition evaluates to `true`, `false` or `unknown`:

| Condition | Value |
|---|---|
| `robot_ready r` | The robot's `ready` fact |
| `region_clear c` | The region's `clear` fact |
| `object_exists o` | The object's `present` fact |
| `sensor_ok "s"` | The sensor's `available` fact; `unknown` if no sensor `s` is declared |

A fact that is not asserted is `unknown`. Only `true` lets a run continue.

**`pre` block.** At time 0, after `RUNNING` is entered, every condition of the `pre` block is
evaluated, in order, and every result is recorded. If any result is not `true`, the run
fails before the first step: with `S101` if the first such result is `false`, with `S102` if
it is `unknown`.

### 4.5 Statements

Each step first checks for a scripted fault (4.6), then its requirements in the order listed,
and fails with the first unmet requirement. A step whose requirements are met has its effect
and succeeds.

**Readiness.** A robot's `ready` fact, and the `robot_ready` condition, mean that the robot
is ready for **physical actions**: `move`, `grasp` and `place`. It is not a statement about
every subsystem of the robot. `inspect` depends on its sensor's own `available` fact instead,
and `communicate` only records a simulated message. That a simulated `inspect` or
`communicate` succeeds for a robot that is not ready does not imply that real sensing or
communication hardware would work on such a robot.

| Statement | Requirements, in order | Effect |
|---|---|---|
| `move r to dst` | `r` is ready (`S201` false, `S202` unknown) | `r` is at `dst`. An object `r` holds moves with it |
| `grasp r o` | `r` is ready (`S201`, `S202`); `r` has a gripper (`S211`); `r` holds nothing (`S212`); `o` is present (`S213` false, `S214` unknown); `o` is at the location of `r` (`S215`) | `r` holds `o`; `o` has no location |
| `place r o at dst` | `r` is ready (`S201`, `S202`); `r` holds `o` (`S221`); `r` is at `dst` (`S222`) | `o` is at `dst`; `r` holds nothing |
| `inspect r o using "s"` | Sensor `s` is declared and mounted on `r` (`S231`); `s` is available (`S232` false, `S233` unknown) | An observation of `o` is recorded: its `present`, `location` and `held_by` as they are at that moment. The object's state does not make `inspect` fail |
| `wait for d` | — | The clock advances by `d` |
| `wait until c timeout d` | See below | See below |
| `communicate r to "ch" with "m"` | — | The message is recorded with status `recorded`. Delivery and acknowledgement are not modelled or claimed |

**`wait until c timeout d`.** Let *t₀* be the time the step starts. If `c` is `true` at *t₀*,
the step succeeds at once. Otherwise the clock advances through the event times in
(*t₀*, *t₀* + `d`], applying events and evaluating `c` at each distinct time; the step
succeeds at the first time `c` is `true`. If there is none, the clock is set to *t₀* + `d` and
the step fails with `S241`. The bound is inclusive: an event exactly at *t₀* + `d` that makes
`c` true lets the step succeed. The last value of `c` is recorded.

### 4.6 Failure, faults and cancellation

- A failing step ends the run `FAILED` at that step. Later steps do not run and are recorded
  as `not_run`. No step is ever skipped.
- A scripted **fault** for step N makes step N fail with `S251` when it is reached, before its
  requirements are checked and without its effect. A fault for a step that is never reached
  has no effect.
- A scripted **cancellation** before step N ends the run `CANCELLED` when step N is reached,
  before it executes. Step N and later steps are `not_run`. A cancellation that is never
  reached has no effect.

### 4.7 Determinism

A run is a function of the source file, the world file, the selected task and the seed. It
uses no wall-clock time, no random numbers and no state outside its inputs.

### 4.8 What the simulation does not model

Positions are symbolic locations. There is no motion planning, path, kinematics, reach,
payload, collision, speed or acceleration, and no physical time for actions. Motion planning
and speed enforcement remain RL-12B and RL-12C work.

## 5. Run record, schema 1.0

### 5.1 Document

```json
{
  "run_record_schema": "robolang.sim.run",
  "run_record_schema_version": "1.0",
  "mode": "simulation",
  "run_id": "sim-…",
  "inputs": { … },
  "task": { … },
  "bindings": { … },
  "states": ["CREATED", "VALIDATED", "AUTHORIZED", "RUNNING", "SUCCEEDED"],
  "state": "SUCCEEDED",
  "failure": null,
  "cancelled_before_step": null,
  "safety_limits": [ … ],
  "preconditions": [ … ],
  "steps": [ … ],
  "events_applied": [ … ],
  "end_t_ms": "0",
  "final_world": { … }
}
```

| Field | Content |
|---|---|
| `run_record_schema`, `run_record_schema_version` | `"robolang.sim.run"`, `"1.0"` |
| `mode` | Always `"simulation"` |
| `run_id` | Section 6 |
| `inputs` | `source_sha256`, `world_sha256`, `task`, `seed`, `language_version`, `ir_schema_version`, `world_schema_version`, and `bindings_source` when the bindings came from `--bind`, and `source_kind` (`"ir"`) when the input was a Task IR file |
| `task` | The selected task in its IR form (`ir-schema-v1.0.md` section 3.1) |
| `bindings` | Parameter name → entity ID, in parameter order: the bindings actually used |
| `states` | Every state the run entered, in order |
| `state` | The final state |
| `failure` | `null`, or the object of 5.2 |
| `cancelled_before_step` | `null`, or the step index at which the run was cancelled |
| `safety_limits` | One entry per limit in source order: `limit` (the IR safety limit) and `status`: `unit_unspecified_not_enforced`, `checked_against_profile_not_enforced`, `failed_check` for the limit that failed the run (`S001`, `S002`), or `not_checked` for limits after it. A region limit (RoboLang 1.7, section 15) is `{ "kind", "region" }` and has the status `checked_against_world_not_enforced` or `failed_check` (`S003`, `S004`, `S005`) |
| `preconditions` | One entry per condition of `pre`: `index` (from 1), `condition` (IR form) and `result`: `true`, `false`, `unknown`, or `not_evaluated` when the run failed authorization |
| `steps` | One entry per plan step: section 5.3 |
| `events_applied` | Every event applied, in the order applied: `t_ms` (the event's `at` in milliseconds), `fact`, `target`, `value` |
| `end_t_ms` | Simulated time at the end of the run |
| `final_world` | Section 5.4 |

### 5.2 Failure

`{ "code", "phase", "step", "precondition", "safety_limit", "robot" }`, all present:

- `code`: a run failure code (section 7.2);
- `phase`: `authorization`, `precondition` or `step`;
- `step`: the failing step's index, or `null`;
- `precondition`: the index of the first condition that was not `true`, or `null`;
- `safety_limit`: the index of the failing limit (from 1), or `null`;
- `robot`: the robot entity concerned in an authorization failure, or `null`.

### 5.3 Steps

`{ "index", "step", "status", "t_start_ms", "t_end_ms", "observation", "message", "condition_result" }`,
all present:

- `index` from 1; `step` in IR form (`ir-schema-v1.0.md` section 3.4);
- `status`: `succeeded`, `failed` or `not_run`;
- `t_start_ms`, `t_end_ms`: simulated times, `null` for `not_run`;
- `observation`: for a completed `inspect`, `{ "object", "present", "location", "held_by" }`
  with entity IDs and `null` for unknown or absent; otherwise `null`;
- `message`: for a completed `communicate`, `{ "robot", "channel", "message", "status": "recorded" }`;
  otherwise `null`;
- `condition_result`: for a `wait until` that ran, the last value of its condition; otherwise
  `null`.

### 5.4 Final world

The world state at the end of the run, with entities sorted by ID (Unicode code point order):

```json
{
  "robots":  { "<id>": { "ready": true, "location": "<id>", "holding": null } },
  "objects": { "<id>": { "present": true, "location": "<id>", "held_by": null } },
  "regions": { "<id>": { "clear": true } },
  "sensors": { "<name>": { "robot": "<id>", "available": true } }
}
```

Unknown facts and absent positions are `null`.

### 5.5 Times and formatting

- Times (`t_ms`, `t_start_ms`, `t_end_ms`, `end_t_ms`) are exact decimal strings of
  milliseconds in the canonical form of `ir-schema-v1.0.md` section 3.5 (`"2500"`, `"0.5"`,
  `"0"`).
- Key order is fixed as shown in this section. Lists keep the order stated.
- The JSON text follows the IR determinism rules (`ir-schema-v1.0.md` section 4): two-space
  indentation, ASCII only, LF line endings and one trailing newline, on every platform.
- The record holds codes and structured values only, no free-text messages, so it does not
  change when diagnostic wording changes.

`inputs.source_kind` (after `source_sha256`) is the string `"ir"` and is present only when the input was a
Task IR JSON file read by `read_ir` ([`ir-reader-v0.1.md`](ir-reader-v0.1.md)); `source_sha256` is then the hash
of the IR file's bytes. A record without it has `.rob` source input. It is an additive optional key, so the run
record schema versions do not change.

`inputs.bindings_source` is the string `"cli"` and is present only when the bindings came from
`--bind`. A record without it has world-file bindings. It is written only for `--bind` so that
records of runs without `--bind` stay byte-identical to those of earlier implementations.

The same inputs therefore always produce a byte-identical run record.

## 6. Run ID

```text
normalize(bytes)  = bytes without a leading UTF-8 byte order mark (EF BB BF),
                    with every CR LF pair replaced by LF
source_sha256     = lowercase hex SHA-256 of normalize(source file bytes)
world_sha256      = lowercase hex SHA-256 of normalize(world file bytes)
preimage          = "robolang-sim-run/1.0\n" + source_sha256 + "\n" + world_sha256 + "\n"
                    + task name + "\n" + seed + "\n"          (ASCII)
run_id            = "sim-" + lowercase hex SHA-256 of preimage
```

- For Task IR input, the preimage has one more line, `source_kind ir\n`, directly after the first
  line, so that a source file and an IR file never share an ID. For `.rob` input the preimage is as above.
- With `--bind`, the preimage ends with one more line for each binding, sorted by parameter
  name: `bind ` + name + `=` + ID + `\n`. The order of the flags does not matter. Without
  `--bind` the preimage is exactly as above, so IDs of such runs do not change. The world
  file's own bindings, which are ignored under `--bind`, still count through `world_sha256`.
- The normalization makes the ID the same on every platform, whatever line endings a
  checkout uses. It does not change any other byte: a change to a comment or to the world
  file's formatting gives a different ID.
- The same source, world, task, seed and `--bind` bindings always give the same ID; a different
  seed or a different binding gives a different ID.
- The ID identifies an **input-equivalent simulation run**, not an occurrence. Running the
  same inputs twice with the same seed intentionally produces the same ID and the same
  record. It is not an invocation identifier; a future operational executor may need a
  separate one for each invocation.
- The ID identifies a simulated run. It is not a signature and proves nothing about who
  produced a record (`ir-schema-v1.0.md` section 2).

`tests/fixtures/simulation/cases.json` contains test vectors for this derivation.

## 7. Codes

### 7.1 World-file errors

Section 3.9 (`E501`–`E521`). They stop processing with exit status 3; no run is created.

### 7.2 Run failures

| Code | Phase | Meaning |
|---|---|---|
| `S001` | authorization | A `max_speed` limit is greater than a bound robot's declared maximum for that unit |
| `S002` | authorization | A bound robot declares no maximum for the unit of a `max_speed` limit |
| `S003` | authorization | RoboLang 1.7: a robot that moves on some path does not declare that it honours a region limit (section 15.3); RoboLang 2.9: a separation request; RoboLang 2.10: a robot that acts does not declare `max_contact_force` (section 28.2) |
| `S004` | authorization | RoboLang 1.7: a target of the task is inside a `no_go_region`, or outside an `in_region` that lists its locations (section 15.3) |
| `S005` | authorization | RoboLang 1.7: a robot that moves starts inside a `no_go_region`, or outside an `in_region` that lists its locations (section 15.3) |
| `S006` | authorization | RoboLang 1.8: a `do` names an action the bound robot does not declare (section 16.3) |
| `S007` | authorization | RoboLang 1.8: the target of a `do` is not of the kind the action acts on (section 16.3) |
| `S008` | authorization | RoboLang 1.8: the value of a `do` is missing, unexpected or not of the declared kind (section 16.3) |
| `S009` | authorization | RoboLang 1.8: a goal `in_state` that no declared action of the task's robots produces and the world does not hold (section 16.3) |
| `S010` | authorization | RoboLang 1.9: a `wait until clock_time >= T` (or `> T`) whose T is before the clock's start: the time has already passed (section 17.3) |
| `S011` | authorization | RoboLang 2.1: a `message_received` names a channel that the world does not declare, in a world that declares channels (section 19.3) |
| `S012` | authorization | RoboLang 2.4: a `measure r charge`, or a `wait until robot_charge r ...`, of a robot that has no charge in the world and is given none by an event, with no fallback (section 22.4) |
| `S013` | authorization | RoboLang 2.4: a `wait until robot_charge r OP T` that no charge the world gives the robot by the end of the wait can meet, with no fallback (section 22.4) |
| `S014` | authorization | RoboLang 2.10: a `grasp` limit below the smallest grip force the bound robot declares, or a bound robot with a gripper that declares no grip force range (section 28.2) |
| `S016` | authorization | RoboLang 2.13: a `do` names a version (`version N`) that the world does not list for the bound robot's action (section 31.2) |
| `S015` | authorization | RoboLang 2.10: a force limit on a `do` whose action the bound robot does not declare as taking one (section 28.2) |
| `S101` | precondition | A `pre` condition is false |
| `S102` | precondition | A `pre` condition is unknown |
| `S201` | step | The robot is not ready |
| `S202` | step | The robot's readiness is unknown |
| `S211` | step | `grasp`: the robot has no gripper |
| `S212` | step | `grasp`: the robot already holds an object |
| `S213` | step | `grasp` or `measure`: the object is not present |
| `S214` | step | `grasp` or `measure`: the object's presence is unknown |
| `S215` | step | `grasp`: the object is not at the robot's location |
| `S221` | step | `place`: the robot does not hold the object |
| `S222` | step | `place`: the robot is not at the target location |
| `S231` | step | `inspect`: the sensor is not declared or not mounted on the robot |
| `S232` | step | `inspect`: the sensor is not available |
| `S233` | step | `inspect`: the sensor's availability is unknown |
| `S234` | step | RoboLang 1.6 `measure`: the sensor does not measure the kind (section 14.2) |
| `S235` | step | RoboLang 1.6 `measure`: a contact reading, and the robot is not at the object |
| `S236` | step | RoboLang 1.6 `measure`: the object has no value for the kind |
| `S237` | step | RoboLang 1.9: a `time` reading (`measure r time`, or `clock_time` in a `wait until`) and the world file has no `clock` (section 17.2) |
| `S238` | step | RoboLang 1.9: a `time` reading when the clock has reached the end of the day the run started on (section 17.2) |
| `S239` | step | RoboLang 2.4: a charge reading of a robot that has no charge in the world file: an unknown charge, which fails closed (section 22.2) |
| `S240` | step | RoboLang 2.7: a local time that does not exist that day (the clocks go forward) or whose zone cannot be read: it fails closed (section 25.3) |
| `S263` | step | RoboLang 2.8: in a `together`, a `grasp` of an object that another branch is holding, or two branches that act with one robot (two parameters bound to one robot); the step fails and stops the other branches (section 26.5) |
| `S271` | step | RoboLang 1.8 `do`: the robot is not at the target location, or at the location of the target object (section 16.4) |
| `S274` | step | RoboLang 2.10 `grasp ... with at most F`: the object's `grip_needed` is above the limit (or above the robot's largest grip force); the grasp fails and nothing is held (section 28.3) |
| `S275` | step | RoboLang 2.10 `do ... with at most F`: the object's `press_force_needed` is above the limit; the action stopped at its limit, its state is not reached and the step did not succeed (section 28.3) |
| `S278` | step | RoboLang 2.13: a `do` of a version that is not approved (named by `version N`, or the current one when none is named): it fails when it is reached and nothing happens (section 31.3) |
| `S276` | step | RoboLang 2.11: an interrupt reached its end (no `fail`, no `resume`) and a goal condition is false: "interrupted: the goal was not reached" (provisional name); it replaces `S301` and `S302` after an interrupt |
| `S241` | step | `wait until`: the timeout expired before the condition was true |
| `S251` | step | A scripted fault |
| `S261` | step | RoboLang 1.4: the condition of an `if` is unknown; no branch is taken (section 12) |
| `S262` | step | RoboLang 1.4: a `fail "reason";` statement was reached (section 12) |
| `S301` | goal | RoboLang 1.3: a `goal` condition is false after the last step (section 10) |
| `S302` | goal | RoboLang 1.3: no `goal` condition is false, but at least one is unknown (section 10) |
| `S401` | mission | RoboLang 2.0: a task of the mission cannot fit the duration bound even once, from its `wait for` steps alone; the mission fails before any run (section 18.3) |
| `S402` | mission | RoboLang 2.0: the `until` condition is unknown after a run (a fact the world lacks, a reading that cannot be taken, the clock at the end of the day); the mission stops, fail closed (section 18.3) |
| `S403` | mission | RoboLang 2.5: a time trigger's `from` is not before the mission's `until` (a time of day that holds at the first tick): no run can ever start; the mission fails before any run (section 23.3) |

## 8. Acceptance tests and fixtures

The acceptance tests are those of RL-FOUNDATION-01 section 6.4, made concrete by the cases in
[`tests/fixtures/simulation/cases.json`](../tests/fixtures/simulation/cases.json). Its README
describes the format.

| Test | Fixture cases |
|---|---|
| T1 Happy path | `t01_pick_and_place` |
| T2 Invalid sources | `t02_invalid_sources` (every file in `tests/fixtures/invalid/`) |
| T3 Precondition false | `t03_region_not_clear` |
| T4 Unknown condition | `t04_region_unknown`, `t04_robot_ready_unknown` |
| T5 Missing capability | `t05_no_gripper`, `t05_robot_not_ready` |
| T6 Object elsewhere | `t06_object_elsewhere` |
| T7 Place without holding | `t07_place_not_held`, `t07_place_wrong_location` |
| T8 Sensor | `t08_sensor_undeclared`, `t08_sensor_on_other_robot`, `t08_sensor_unavailable`, `t08_sensor_unknown`, `t08_inspect_ok` |
| T9 `wait until` | `t09_event_before_timeout`, `t09_timeout`, `t09_event_at_deadline`, `t09_already_true`, `t09_event_in_ms` |
| T10 `communicate` | `t01_pick_and_place` (message assertions) |
| T11 Determinism | `t11_seed_0`, `t11_seed_1` (each run twice; byte-identical records) |
| T12 Task selection | `t12_no_task_selected`, `t12_task_selected` |
| T13 Bindings | `t13_parameter_unbound`, `t13_wrong_type`, `t13_undeclared_entity`, `t13_extra_binding` |
| T14 World-file form | `t14_unknown_field`, `t14_unsupported_version` |
| T15 Injected fault | `t15_fault_step_3` |
| T16 Cancellation | `t16_cancel_before_step_2` |
| T17 Safety-limit check | `t17_limit_above_profile`, `t17_unit_not_in_profile`, `t17_limit_within_profile` |
| T18 Isolation | No fixture: RL-BASIC-01b adds a test that the executor imports no ROS 2 or adapter module, and checks `mode` and every safety-limit status in all records produced by the cases above |
| T19 Regression | No fixture: the 76 RoboLang 1.1 fixtures and the existing test suite pass unchanged |

Until RL-BASIC-01b exists, `tests/test_simulation_fixtures.py` checks only that the fixtures
are consistent with this specification and with the existing front end; it executes nothing.

## 9. Decisions

Every choice above was approved on 2026-10-26 and is recorded in
[decision record 0004](decisions/0004-rl-basic-01a-simulation-semantics.md). The five choices
deferred by decision record 0003 section 3 are rows B1–B5 there.

## 10. RoboLang 1.3: goals and typed sensors

This section adds to sections 3 to 5 for sources written in RoboLang 1.3
([`robolang-v1.3.md`](robolang-v1.3.md)). Sources in 1.1 and 1.2 are unchanged by it: same
IR, same run records, same run IDs. A 1.3 source may use world file schema 1.0 or 1.1 (section 3).

### 10.1 Sensor parameters and the world file

A `sensor` parameter is bound to a sensor, named by its key in the world file's `sensors` object.
In section 3.5, "to an entity of its type" reads: for a `sensor` parameter, to a **declared
sensor ID**. `World.kind_of` recognises a sensor ID as `sensor` after all entity kinds, so an ID
shared with an entity reads as the entity.

| Binding | Result |
|---|---|
| `sensor` parameter → a declared sensor | accepted |
| `sensor` parameter → an entity, or an undeclared name | `E507` for an entity, `E505` for an undeclared name |
| a `robot`, `object`, `location` or `region` parameter → a sensor, in a 1.3 task | `E507` |

(Before 1.3 a sensor name could not be bound, and binding one stays `E505`, as today.)

During a run, `sensor_ok S` and `inspect R O using S` use the sensor bound to parameter `S`. The
conditions and failures of 4.4 and 4.5 are unchanged (`S231`–`S233`, `S241`).

### 10.2 New conditions

Added to 4.4. `r`, `o` and `l` stand for the robot, object and location bound to the parameters.

| Condition | Value |
|---|---|
| `object_at o l` | `unknown` if the object's presence is unknown; `false` if it is not present, if a robot holds it, or if it is at another location; otherwise `true` |
| `robot_at r l` | `true` if the robot's current location is `l`, otherwise `false`. Never `unknown` |
| `holding r o` | `unknown` if the object's presence is unknown; `false` if it is not present or the robot does not hold it; otherwise `true` |

They are combined with `and`, `or` and `not` as in `robolang-v1.2.md` section 8.1, and are used in
`pre`, `goal` and `wait until` with the same algorithms as any other condition (4.4, 4.5).

### 10.3 Goal evaluation (4.9)

A 1.3 task has a goal. After the **last step succeeds**, with the clock where the last step left
it and every event up to that time applied, each goal condition is evaluated, in order, against the
final state, and every result is recorded. Evaluating a goal has no effect on the world or the clock.

| Goal results | Run ends |
|---|---|
| all `true` | `SUCCEEDED` |
| any `false` | `FAILED`, `S301`, phase `goal` |
| none `false`, any `unknown` | `FAILED`, `S302`, phase `goal` |

`SUCCEEDED` therefore means that every precondition was true, every step succeeded **and the
declared outcome was verified**. If the run ended before that (`S001`, `S002`, `S101`, `S102`, a
step failure, or a cancellation), no goal condition is evaluated and each is recorded as
`not_evaluated`. A `goal` failure has `step`, `precondition`, `safety_limit` and `robot` set to
`null`; the failing condition is found in the `goal` array.

### 10.4 Run record 1.2

A run of a 1.3 source writes **run record schema 1.2**: schema 1.1 (section 5, with Task IR 1.2
embedded and `inputs.ir_schema_version` `"1.2"`, `inputs.language_version` `"1.3"`) plus:

- `goal`: an array placed immediately after `preconditions`, one entry per goal condition, in the
  shape of `preconditions`: `index` (from 1), `condition` (IR form) and `result`: `true`, `false`,
  `unknown` or `not_evaluated`;
- the failure `phase` may be `goal` (5.2);
- `core_outcome`: the **last** top-level key, after `final_world` (section 10.5).

Runs of 1.1 and 1.2 sources write record 1.0 and 1.1 with no `goal` key, byte-identical to today.
The run-ID derivation (section 6) is unchanged.

### 10.5 Core-shaped outcome (`core_outcome`)

For a 1.3 source the record ends with `core_outcome`: `{ "outcome": …, "evidence": […] }`, the same
shape as the payload of a RoboLang Core 0.1 `outcome` message ([`core-v0.1.md`](core-v0.1.md) 5.9 and
5.6). Explicit `and` operands are flattened in source order. It is `null` when a goal condition has
no Core form (`or`, `not`, `robot_ready`, …; `bridge.goal_triples` raises `NotExportable`). Flattened
outcome atom *i* (from 0) is Core success criterion *i*.
Mapping and identifiers: `src/robolang/bridge.py`. Decision record
[0018](decisions/0018-core-shaped-outcomes.md). Records of 1.1 and 1.2 sources have no such key.

`SIM` is `rl:sim:world`: the simulator is both the verifier and the reporter, and its evidence is
simulator ground truth, never a robot's own observation.

| `outcome` field | Value |
|---|---|
| `kind` | `"outcome"` |
| `goal` | `"rl:goal:" + <task name>` |
| `status` | `SUCCEEDED` → `succeeded`; `FAILED` with `S302` → `unknown`; any other `FAILED` → `failed`; `CANCELLED` → `cancelled` |
| `verification` | `null` if the goal was not evaluated (the run ended before the goal, section 10.3). Otherwise `verified_by` `SIM`, `method` `criteria_evaluated`, `evaluated_at` the Core time of `end_t_ms`, and one `criteria_results` entry per flattened outcome atom: `criterion` *i*, `met` (the atom is true in the final world) and `evidence` (observation IDs) |
| `reasons` | `[{"code": "evidence_missing"}]` for `S302`, else `[]` |
| `reported_by`, `reported_at` | `SIM`; the Core time of `end_t_ms` |

**Evidence.** If the goal was evaluated, for each criterion whose subject has a known state in the
final world the simulator emits one `observation` of what is **actually** true of that subject: a
thing that is present and held → `carried_by` its holder; present and not held → `located_in` its
place; a robot → `located_in` its location. So `met` is true exactly when the observed triple equals
the criterion triple. A subject whose state is unknown or absent gets no observation and its
criterion has `evidence: []`. A run whose goal was not evaluated has `evidence: []`.

Observation fields: `id` `rl:obs:` + characters 4 to 19 of the run ID (the first 16 hex digits)
+ `-` + *i*; `observed_at` the end time; `valid_for` 10 s; `confidence` `"1"`; `source`
`{participant: SIM, sensor: "world", method: "simulation_ground_truth"}`; `signature`
`sim-hmac-sha256` by key `rl:sim:world#sim-1`. The secret is the fixed, published,
simulation-only ASCII string in `src/robolang/sim/outcome.py` (`SIM_KEY`): anyone can compute it, so
a signature shows only that the documented procedure produced the record.

**C402.** `succeeded` is written only when every criterion is met (`SUCCEEDED` needs every goal
condition `true`). The run ID (section 6) does not depend on the outcome and is unchanged.

## 11. Checking a task against a world while authoring (`validate --world`)

`robolang validate FILE --world WORLD [--task NAME] [--bind NAME=ID …]` (or `--ir IR` for `FILE`)
validates the file as without `--world`. It then reads the world for one task, exactly as `simulate`
does (sections 2.2 and 2.5: task selection, `--bind`, `E5xx` with exit 3). Finally it reports every
failure a run of that task **would certainly hit**, without running it. Decision record
[0026](decisions/0026-validate-world.md); the implementation is `src/robolang/sim/check.py`.

A failure is certain when it depends only on the task, the robot profiles, the sensors and the
bindings, and never on state that events or steps change. A 1.3 plan has no branches, so every
step runs unless an earlier one fails. A plan with any of these failures cannot end `SUCCEEDED`.
A branching plan (RoboLang 1.4, section 12) is checked **path by path**: each path, one choice of `then` or `else`
at each `if` it reaches, is a straight line of the steps on it, and `S211` and `S231` apply to those steps as above
(decision [0027](decisions/0027-bounded-branching.md) B6). The limits (`S001`, `S002`) are checked once for the task.
A finding in a branch is an error even though other paths may succeed: a branch that can never succeed is an
authoring error.

| Code | Check (same rule as the run) |
|---|---|
| `S001`, `S002` | Section 4.3, for **every** `max_speed` limit with a unit and every bound robot. The run stops at the first one; this check lists all of them |
| `S003`, `S004`, `S005` | RoboLang 1.7, section 15.3, for **every** region limit; every problem of a limit is listed, not only the first |
| `S006`, `S007`, `S008`, `S009` | RoboLang 1.8, section 16.3, for **every** `do` on every path and every required goal `in_state` |
| `S010` | RoboLang 1.9, section 17.3, for **every** `wait until clock_time >= T` (or `> T`) in the plan's own sequence whose T has passed at the start |
| `S011` | RoboLang 2.1, section 19.3, for **every** `message_received` of a `pre`, an `if` or a `wait until`, on every path, that names a channel the world does not declare (only in a world that declares channels) |
| `S211` | A `grasp` whose robot has no gripper (4.5) |
| `S231` | An `inspect` or `measure` whose sensor is not declared, or not mounted on its robot (4.5, 14.2) |
| `S234` | A `measure` of a kind its sensor does not measure (14.2): a sensor with no `measures` in the world file measures nothing |

Each finding is one diagnostic in source order: limits first, then steps (for a branching task, step by step in the
order of section 12.1, branches included). A step in a branch is reported **once**, at its own source position (or,
for `--ir`, the JSON Pointer into the branch, for example `/tasks/0/steps/2/else/0/then/1`), and its message ends with
the path label of the innermost branch it is in: `... (on path 3.else.1.then)`, where the label is that of section 12.1
for the branch (every path through that branch has the finding). A step that is on no branch is reported as in 1.3,
without a path label. Its position is
`FILE:LINE:COLUMN` of the annotation or statement, or for `--ir` the JSON Pointer
`/tasks/<i>/safety/<j>` or `/tasks/<i>/steps/<j>`. More than one finding adds the summary line
`FILE: task 'NAME' cannot succeed in WORLD (N errors)`. Any finding gives exit 1. Without a
finding, stdout adds one line saying the task was checked and naming the bindings' source (for a branching task it
also says that every path of its branches was checked).
`--task` and `--bind` without `--world` are a usage error (exit 2).

Not checked: whatever depends on state during the run, such as readiness (`S201`), presence
(`S213`), positions, preconditions and the goal. `simulate` still decides those. A clean
`validate --world` is not evidence that a task is safe on a robot.

## 12. RoboLang 1.4: branching

Decision record [0027](decisions/0027-bounded-branching.md) (B2, B3, B4, B7, B8); language in
[robolang-v1.4.md](robolang-v1.4.md). A 1.4 task without `if` and `fail` runs exactly as in section 4 and 10.

### 12.1 Step numbers and path labels

The steps of a plan, with the steps inside branches, are numbered in **source order, depth first**: an `if` is one
step, followed by the steps of its `then`, then those of its `else`, each with its own nested steps. This number is
the step `index` in the record, in `failure.step`, in `faults` and in `cancel.before_step` of the world file
(B8). A fault cannot be put on an `if` (`E511`); a cancellation before an `if` is allowed. A fault or a
cancellation on a step the run never reaches (a branch not taken) has no effect.

The **path label** is the same step as a name: its place in its list, with `.then.` or `.else.` for each `if`
above it: `3`, `3.then.1`, `3.else.2.then.1`. The label of the `if` itself is the prefix of its branches.

### 12.2 Execution

- An `if` is evaluated **once**, when it is reached, against the state at that moment (events up to the clock
  are applied, section 4.2). It takes no time.
- `true` runs `then`; `false` runs `else`, which is no steps when the source has no `else`.
- `unknown` fails the run with **`S261`**, phase `step`, at the `if`, before either branch (B3).
- `fail "reason";` fails the run with **`S262`**, phase `step`, at the `fail` step, with the reason in
  `failure.reason` (B4). The phase is `step` because a `fail` is a step the run reached; the phase set stays the
  four of section 5.2. Messages sent before it stand: they are recorded and not undone.
- Faults and cancellation behave as in 4.6. A scripted fault on a `fail` step gives `S251`.
- The **effective goal** of a run is the task `goal` followed by the `goal` blocks of the branches taken, in
  that order (B2). It is evaluated after the last step exactly as in 10.3 (`S301`, `S302`). A run that ends in
  `fail`, in another failure or in a cancellation has no goal evaluation: its goal entries are `not_evaluated`.

### 12.3 Run record 1.3

A 1.4 source writes `run_record_schema_version` `1.3` and embeds Task IR 1.3. 1.1 to 1.3 sources write their
records unchanged, byte for byte. The key order is that of record 1.2 with:

| Where | Added |
|---|---|
| `failure` | `reason`: the reason of `S262`, else `null` |
| `goal[]` | `from`: `"task"`, or the path label of the branch with `.then` or `.else`, for example `"3.then"` |
| top level | `decisions`, after `goal` and before `steps` |
| `steps[]` | `path`: the label (12.1), after `index`. Every step of the plan is listed, in step order; a step of a branch not taken is `not_run`. An `if` is written as `{"kind": "if", "condition": ...}` without its branches, with its `condition_result` |

`decisions` has one entry per `if` reached, in the order reached: `{ "step": <path label>, "condition_result":
"true" | "false" | "unknown", "branch": "then" | "else" | "none", "t_ms": <time> }`. `branch` is `else` for a
false condition even when there is no `else`; it is `none` only for `unknown`. The run ID is unchanged in form (section 6).

### 12.4 Core

`core_outcome` (10.5) reports the effective goal of the path **taken** (B7): its criteria are the flattened outcome
atoms of the goal entries of the record, in order. The decisions are in the record, not in Core. For `S262` the
`status` is `failed` and `reasons` is `[]`: Core 0.1 has a closed list of reason codes with none for a declared
failure, so the reason is only in `failure.reason` in Core 0.1. A run that ends in `fail` has `verification`
`null`.

With `simulate --core 0.2` (and in `delegate --core 0.2`) `core_outcome` is the Core 0.2 payload
([draft](core-v0.2.md) 3, 4): every result has an `alternative`, `verification.met_alternative` is the
alternative **pursued** (for a branching task, the one of the path taken, its criteria all listed whether met or not;
for a goal that is a top-level `or`, the first alternative whose criteria all hold in the final world, or `null` with
every alternative listed), and a run that ends in `S262` has `status` `failed`, `verification` `null` and the reason
`{ "code": "declared", "text": <the `fail` reason> }`. Evidence IDs are `rl:obs:<run>-<alternative>-<criterion>`.
Without the flag nothing changes (the record's own schema version is unchanged; a 0.2 payload is recognised by
`met_alternative`).

With Core 0.1 (the default), `export-goal` and `delegate` export a branching task only if **every path has the same effective goal** (the same
flattened atoms in the same order, for instance a robot choice with one goal on both paths). Otherwise, and when
a path ends in `fail`, the goal is not exportable: exit 6, code `X603`, naming decision 0027 B7 and saying to use `--core 0.2`, which exports one alternative per
distinct path goal ([export-goal 6](export-goal-v0.1.md)).
`delegate` does not take a branching plan that binds two or more robots (`robots_unsupported`).

## 13. RoboLang 1.5: failure handlers

Decision record [0033](decisions/0033-step-failure-handlers.md); language in [robolang-v1.5.md](robolang-v1.5.md).
A 1.5 task without handlers runs exactly as a 1.4 task.

### 13.1 Step numbers and path labels

As in 12.1, with a handled step followed by the steps of its handler: in **source order, depth first**, the handled
step, then its handler's steps, each with its own nested steps. A handler's steps are labelled under `.else.`:
`3.else.1`, `3.else.2.else.1`. A fault or a cancellation may be put on any of these steps.

### 13.2 Execution

- A handled step that succeeds runs as in section 4. Its handler's steps are `not_run`, and the run goes on with the
  step after the handler.
- A handled step that fails, for any step failure of section 4.5 or 4.6 (a scripted fault `S251` included), changes
  nothing: its requirements and faults are checked before its effect. Time a `wait until` waited has passed. The step
  is recorded `failed` with the code in `handled`, and the run does **not** fail: the handler runs. It adds nothing to
  the effective goal (decision 0034). When it ends without failing, the run goes on with the step after the handled
  step.
- A failure inside a handler is handled by that step's own handler if it has one; otherwise it fails the run, as in
  4.6. A `fail` in a handler fails the run with `S262`.
- A cancellation before a step of a handler cancels the run as in 4.6.

### 13.3 Run record 1.4

A 1.5 source writes `run_record_schema_version` `1.4` and embeds Task IR 1.4. Earlier sources write their records
unchanged, byte for byte. The key order is that of record 1.3 with one key added to every `steps[]` entry, after
`status`: **`handled`**, the code of the failure the step's handler took over (for example `"S241"`), else `null`.
A handled step is written without its `else`: the handler's steps are entries of their own. A run that succeeds on a
path through a handler shows it in the step's `handled` code; it is judged on the same goal as any other run.

### 13.4 Core

As in 12.4, with the `ok` and `failed` sides of a handled step as the two sides of an `if`. A handler adds no goal,
so its side has the goal of the `ok` side unless it ends in `fail`. Core 0.1 exports a task whose handlers all end
without `fail`; a handler that ends in `fail` makes the paths differ (`X603`), as a branch that ends in `fail` does.
Core 0.2 exports one alternative per distinct path goal, at most 16 (decision 0028 Q2).

## 14. RoboLang 1.6: measured values

Decision record [0036](decisions/0036-lang-4-measured-values.md); language in [robolang-v1.6.md](robolang-v1.6.md). A
task of language 1.1 to 1.5 runs exactly as before, whatever the world file's version.

### 14.1 World file 1.2

`"world_schema_version": "1.2"` is 1.1 plus measured values. Files 1.0 and 1.1 are still accepted and unchanged;
`measures`, `properties` and the fact `property` are unknown fields or values there (`E503`, `E504`).

**Sensor**, optional `measures`: an object from kind to what the sensor reads of it.

```json
"probe1": { "robot": "arm1", "available": true, "measures": {
  "temperature": { "unit": "degC", "uncertainty": "0.5", "contact": true },
  "label":       { "contact": false } } }
```

| Field | Content |
|---|---|
| kind (the key) | `temperature`, `mass`, `distance` or `label`; any other word is `E512` |
| `unit` | Required except for `label`: a unit of the kind (`E513` otherwise), the unit the sensor reports in. A label with `unit` is `E514` |
| `uncertainty` | Required except for `label`: an exact decimal string, zero or more, in the sensor's unit; the reading is `v ± u`. A label with `uncertainty` is `E514` |
| `contact` | Required: `true` if the robot must be at the object to read it (a probe, a scale), `false` otherwise (a scanner, a camera) |

**Object**, optional `properties`: an object from kind to what a sensor would read.

```json
"pan1": { "present": true, "location": "bench", "properties": {
  "temperature": { "value": "72", "unit": "degC" }, "label": { "value": "LOT-7731" } } }
```

`value` is a decimal string (a leading `-` is allowed: a freezer is `-18 degC`) with a `unit` of the kind (`E513`
otherwise); a label's `value` is a non-empty string and has no `unit` (`E514`). The property is in any unit of the
kind: the reading converts it to the sensor's.

**Event**, the new fact `property` (3.6): `{ "at": ..., "fact": "property", "target": "pan1", "property":
"temperature", "value": { "value": "55", "unit": "degC" } }` sets that property of that object at that time. `target`
is a declared object: an undeclared target is `E515`, another kind of entity `E511`. `property` is only for this fact
(`E503` otherwise). The kind may be one the object had no value for: the event gives it one.

### 14.2 `measure`

`measure r KIND of o using s as NAME` (a step; a scripted fault gives `S251`, as for any step). Its requirements are
checked, in this order, **before any effect**, so a failed `measure` changes nothing and binds nothing:

| Requirement | Failure |
|---|---|
| sensor `s` is declared and mounted on `r` | `S231` |
| `s` is available | `S232` false, `S233` unknown |
| `s` declares `KIND` in `measures` | `S234` |
| `o` is present | `S213` false, `S214` unknown |
| if that `measures` entry has `contact: true`, `r` is at the location of `o`; an object `r` holds counts as at `r` | `S235` |
| `o` has a value for `KIND` | `S236` |

**Effect:** `NAME` is bound to the reading, and the step records it. The reading is the object's property **now**
(events up to the clock are applied, 4.2), converted exactly to the sensor's unit, with the sensor's uncertainty; a
label is the text. Readings take no time. `measure` does not need `robot_ready`, as `inspect` does not. It does not
move the robot or change the object.

### 14.3 Conditions and live readings

`t OP c`, `a OP b` and `l == "text"` (RoboLang 1.6 section 5) are evaluated against the bindings at that moment,
with the three-valued rules of 14.4. A **live reading** in a `wait until` is evaluated at every evaluation of the
wait (when it starts, and after each event up to its timeout, as 4.5 says for `wait until`): the sensor's property is
read as in 14.2 but with no robot, and for `contact: true` the robot is the one the sensor is mounted on. If the
reading cannot be taken (any failure of the table in 14.2, or no mounted robot for a contact sensor) the comparison is
unknown and the wait goes on. A wait whose live comparison is true at 240000 ms (a `property` event at 4 min) succeeds
at 240000 ms; one that never is fails with `S241` after its timeout, and its handler runs (13.2).

### 14.4 Uncertainty

A reading `v ± u` in unit `U` stands for every value from `v − u` to `v + u`. A comparison `x OP y` of two such
intervals (a literal is the point `c`, converted exactly) is **true if every pair of values satisfies it, false if
none does, unknown otherwise**. With `u = 0` this is the ordinary comparison, and never unknown. The table of
[robolang-v1.6.md](robolang-v1.6.md) section 7 gives the four operators. An unknown condition is as in 4.4: an `if` fails
the run with `S261`; a `wait until` keeps waiting. A label is compared exactly. Example: `59.8 ± 0.5 degC` against
`< 60 degC` is unknown (`S261` in an `if`); `1500 g` read as `1.5 kg ± 0.01` is `> 1.2 kg` (true) and `< 2 kg` (true).

### 14.5 Messages and run record 1.5

`communicate r to "ch" with NAME` records a message whose value is the binding. A 1.6 source writes
`run_record_schema_version` `1.5` and embeds Task IR 1.5. Earlier sources write their records unchanged, byte for byte. The key
order is that of record 1.4 with:

| Where | Added |
|---|---|
| `steps[]` | `reading`, after `observation`: for a `measure`, the reading below; otherwise `null` |
| `steps[].message` | `value`, after `status`: for a message that sends a binding, the reading below (and `message` is `null`); otherwise `null` |
| `events_applied[]` | a `property` event is `{ "t_ms", "fact": "property", "target", "property", "value": { "value", "unit" } }` (a label: no `unit`); recorded whatever the task's language |

The reading: `{ "subject": <object ID>, "kind", "value": <exact decimal string, or the text of a label>, "unit",
"uncertainty": <exact decimal string>, "sensor": <sensor name>, "t_ms": <time of the reading> }`; a label has no `unit`
and no `uncertainty` key. No string formatting is ever applied to a value. Live readings are not recorded; the
`condition_result` of the wait is.

### 14.6 Core

`core_outcome` is unchanged: goals have no values (V1). `export-goal` is unchanged. `delegate` and the ROS 2
backend refuse a task with a `measure` ([robolang-v1.6.md](robolang-v1.6.md) section 10).

## 15. RoboLang 1.7: region limits

Decision record [0039](decisions/0039-region-limits.md); language in [robolang-v1.7.md](robolang-v1.7.md). A task of
language 1.1 to 1.6 runs exactly as before, whatever the world file's version.

A region limit is a **request**, as `max_speed` is (rule LE-13): the simulation checks it against the world and the
robots' declared abilities before the run and **never enforces it**. No route is modelled (section 3.4), so a robot
that moves between two allowed locations is not seen to cross a region; keeping it out is the planner's job.

### 15.1 World file 1.3

`"world_schema_version": "1.3"` is 1.2 plus two optional fields. Files 1.0 to 1.2 are still accepted and unchanged;
`contains` and `honours` are unknown fields there (`E503`).

| Where | Field | Content |
|---|---|---|
| region | `contains` | Array of location IDs: the locations inside the region (a location may be in several regions; an undeclared one is `E505`, a repeated one `E504`). A region **without** `contains` is *unknown*: nothing is concluded from it |
| robot | `honours` | Array of the region limits the robot can honour: `"no_go_region"`, `"in_region"` (any other word is `E516`, a repeated one `E504`) |

```json
"regions": { "wet_floor": { "clear": true, "contains": ["hall"] } },
"robots": { "cleaner1": { "location": "dock_2", "gripper": false, "honours": ["no_go_region", "in_region"] } }
```

A robot with no `honours` honours nothing, and a world file 1.0 to 1.2 has none: **every robot of a world file 1.2
honours nothing** (C1), so a task with a region limit bound to those robots fails before the run (`S003`).

### 15.2 What a region limit covers

The limit holds for the **whole task** (P2): every robot that moves on any path, handlers included (C6). "Moves" is a
`move` step; a robot that only grasps or places is not asked to honour anything, but the *targets* of `move` and
`place` and the `robot_at` goals are checked for every region limit.

### 15.3 Authorization with region limits

Before the run reaches `AUTHORIZED`, each region limit of the task is examined in source order, together with the
speed limits of section 4.3 (one list). `region` is the entity bound to the limit's parameter. The first problem found,
in this order, fails the run and gives the limit the status `failed_check`:

1. **`S003`**, robot cannot honour (P6, C6): a robot bound to a robot parameter that has a `move` step on some path
   (handlers included) does not list the limit's kind in `honours`. Robots are examined in parameter order.
2. **`S004`**, target (P5): the location a `move` or `place` step names, or a location a top-level goal condition
   `robot_at r L` (the task's goal or the goal of an `if` branch) names, is *forbidden*. The conditions of `pre`, and
   `object_at`, `holding` and compound conditions, conclude nothing. A branch counts whether or not the run takes it.
3. **`S005`**, start location (C7): a robot that moves starts at a forbidden location.

A location is **forbidden** by a `no_go_region` when the region's `contains` lists it, and by an `in_region` when the
region has a `contains` that does **not** list it. A region with no `contains` forbids nothing. If no problem is found
the status is `checked_against_world_not_enforced`. The `failure` of the record names the limit's index
(`safety_limit`) and the robot at fault.

### 15.4 `validate --world`

The same three checks run without a run, for **every** region limit, each problem its own diagnostic positioned at the
limit's annotation (`/tasks/<i>/safety/<j>` for `--ir`). The summary and exit status are as in section 11.

### 15.5 Run record 1.6

A 1.7 source writes `run_record_schema_version` `1.6` and embeds Task IR 1.6. The shape is that of record 1.5; the
entries of `safety_limits` for a region limit are `{ "limit": { "kind", "region" }, "status" }`. No record ever says a
region limit was *enforced*. Earlier sources write their records unchanged, byte for byte.

### 15.6 Core, ROS 2, delegation

`core_outcome` is unchanged. `export-goal` and `delegate` refuse a task with a region limit with `X605`; the ROS 2
backend refuses it with `S508` ([robolang-v1.7.md](robolang-v1.7.md) section 6).

## 16. RoboLang 1.8: declared actions

Decision record [0040](decisions/0040-declared-actions.md); language in [robolang-v1.8.md](robolang-v1.8.md). A task of
language 1.1 to 1.7 runs exactly as before, whatever the world file's version.

A declared action is a **request to the robot's own controller** (A9). The simulation does not model what "open" does:
`do` sets the target's state to the result the profile declares, records that it was *requested*, and the run succeeds
only if the goal, observed through `in_state`, holds.

### 16.1 World file 1.4

`"world_schema_version": "1.4"` is 1.3 plus three optional fields. Files 1.0 to 1.3 are still accepted and unchanged;
the new fields are unknown fields there (`E503`), and **a robot of a world file 1.3 or older declares no actions**.

| Where | Field | Content |
|---|---|---|
| robot | `actions` | Object: action name (lowercase letters, digits and `_`, starting with a letter) → `{ "target": "object" \| "location", "result": "<label>", "value": "<kind>" }`. `value` is optional: `temperature`, `mass`, `distance` or `label`. Any other `target` or `value` is `E517`; a missing `target` or `result` is `E504` |
| object | `state` | Its state label: a non-empty string |
| top level | `location_states` | Object: a declared location (`E505` otherwise) → its state label. The list `locations` stays a list of IDs (C5) |

```json
"robots": { "moxi1": { "location": "ward", "gripper": true,
                       "actions": { "open": { "target": "object", "result": "open" },
                                    "set": { "target": "location", "result": "heating", "value": "temperature" } } } },
"objects": { "closet_door": { "present": true, "location": "supply_closet", "state": "closed" } },
"location_states": { "fryer": "off" }
```

An entity with no state label has **no known state**: `in_state` on it is *unknown*.

### 16.2 What a `do` and an `in_state` mean

- `in_state X "label"` is **true** when the state of `X` (an object's `state`, or the location's entry in
  `location_states`, as changed by the run so far) is the label, **false** when it is another label, and **unknown**
  when `X` has none. It follows the three-valued rules of section 4.4: an unknown `pre` is `S102`, an unknown `if` is
  `S261`, a `wait until` keeps waiting, an unknown goal condition is `S302`.
- `do r ACTION TARGET [to VALUE]` (a step) succeeds by setting the state of the target to the `result` of the action
  the robot declares. Nothing else changes: not the position of anything, and not any reading. It takes no time. It
  needs `robot_ready` as `move` does (`S201`, `S202`) and the robot at the target (section 16.4).
- The value is recorded, never applied: a setpoint is not a reading (C4). `do r set fryer to 175 degC` leaves the fryer
  in the declared `result` state, such as `heating`; whether the oil reaches 175 degC is a `wait until` on a reading.
- A scripted fault for the step fails it with `S251` as for every step (C6), and a 1.5 failure handler catches it; the
  failed `do` changed nothing.

### 16.3 Checks before the run

Before the run reaches `AUTHORIZED`, after the limits of section 4.3, and in `validate --world` (section 11) for every
problem, not only the first: for each `do` on any path (branches and handlers included), in step order, and then for
the goal.

1. **`S006`**: the bound robot does not declare the action. (A world file 1.3 robot declares none.)
2. **`S007`**: the target's kind (an object or a location) is not the `target` the action declares.
3. **`S008`**: the action declares a `value` kind and the step gives none; or the action declares none and the step
   gives one; or the value is not of the kind: a quantity must have a unit of that kind (`degC` or `K` for a
   temperature, `g` or `kg` for a mass, `mm`, `cm` or `m` for a distance) and a `label` takes a string.
4. **`S009`** (C7): a goal condition of the task that requires `in_state X "label"` on every path (directly in the goal,
   or in an `and`) when **no** declared action of the robots of the task has that `result` for that kind of target, and
   the world does not already hold that state of `X`. A goal such as "leave the door locked" with only `open` and
   `close` declared can never hold, so it fails before anything moves. A goal in an `if` branch, in an `or` or under a
   `not` concludes nothing here.

A failure names the robot and (for `S006` to `S008`) the step. A 1.7 region limit comes first: limits are examined in
source order, then actions. The `RegionProblem` rule of section 15.3 also counts a `do` whose target is a **location**
as a target for `S004` (C13).

### 16.4 `S271`: the robot at the target

As for `grasp`, a `do` needs the robot where the action happens (C2): for a location target, the robot is at that
location; for an object target, the robot holds the object or is at the object's location. Otherwise the step fails
with `S271`, before any change. There are no remote actions in 1.8: a task that asks for one moves first.

### 16.5 Run record 1.7

A 1.8 source writes `run_record_schema_version` `1.7` and embeds Task IR 1.7. The key order is that of record 1.6 with:

| Where | Added |
|---|---|
| `steps[]` | `action`, after `message`: for a `do`, `{ "robot", "action", "target", "value", "result", "status": "requested" }` (`value` is the quantity or text as in the IR, or `null`); otherwise `null` |
| `final_world.objects.<id>` | `state`, after `held_by`: its state label, or `null` |
| `final_world` | `location_states`, after `sensors`: location → state label for every location that has one |

No record says an action *took effect*: the status is always `requested`, and the effect counts through the goal.
Earlier sources write their records unchanged, byte for byte.

### 16.6 Core, ROS 2, delegation

`core_outcome` is `null` for a goal with `in_state` (it has no Core form), as for any goal that has none.
`export-goal` and `delegate` refuse a goal with `in_state` with `X606`, never dropping it; the ROS 2 backend refuses a
`do` or an `in_state` with `S508` ([robolang-v1.8.md](robolang-v1.8.md) section 7).

## 17. RoboLang 1.9: clock readings

Decision record [0042](decisions/0042-clock-readings.md); language in [robolang-v1.9.md](robolang-v1.9.md). A task of
language 1.1 to 1.8 runs exactly as before, whatever the world file's version.

### 17.1 World file 1.5

`"world_schema_version": "1.5"` is 1.4 plus one optional top-level field, `clock`. Files 1.0 to 1.4 are still accepted
and unchanged; `clock` is an unknown field there (`E503`), and **a world of 1.4 or older has no clock**.

```json
"clock": { "start": "2026-11-17T21:30:00", "zone": "Europe/Prague" }
```

- `start` is a local date and time, `YYYY-MM-DDTHH:MM:SS`, with no offset: the wall-clock time in `zone` at the moment
  the run reaches `RUNNING`, which is simulated time 0. A date that does not exist, or an hour, minute or second out of
  range, is `E518`.
- `zone` is an IANA zone name by form (`Europe/Prague`, `America/Argentina/Buenos_Aires`) or `UTC`; anything else is
  `E518`. **No zone database is read**, so the same world file means the same on every platform. The zone is recorded
  in the run, and it names the clock a person reads; the simulation does not model a change of the zone's offset (a
  daylight-saving change) during a run. A world whose run could cross one must not start within a day of it.
- A world with no `clock` has none: it is not "the host's time". `elapsed` still works there.

### 17.2 Readings

The clock is the world's, and in the simulation every robot has it (K1): `measure r time` and `clock_time` agree. The
robot in `measure r time as t;` is recorded, not consulted.

- **`time`** is `clock.start` plus the simulated time, as a time of day on the calendar day of `clock.start` (T4). With
  no `clock` in the world a `time` reading fails the step with **`S237`** (T7, fail closed). Once the simulated time
  has carried the clock to the end of that day (24:00 and later), a `time` reading fails the step with **`S238`**: the
  next day is not in 1.9, and a wrapped value such as 00:10 would be silently wrong (`< 22:00` would be true).
- **`elapsed`** is the simulated time since the run reached `RUNNING` (K6), before `pre` is checked: the time the
  steps, waits and events have taken so far. It needs no `clock`.
- Both are **exact**: the uncertainty is 0 (T7), and a comparison is decided on the exact values (section 14.2 intervals
  of width 0). A `time` is compared in milliseconds since midnight, an `elapsed` in milliseconds.
- **A `wait until` that reads the clock live** (`clock_time`, `clock_elapsed`) is evaluated at the start of the wait, at
  every event, and at **the exact instant the clock changes what the condition decides** (K5): the compared time, the
  millisecond after it (so that `>` is true at once after it), and the end of the day. A wait for `clock_time >= 23:00`
  therefore ends at 23:00:00 exactly, and a following `measure r elapsed` reads that instant. `S241` is raised at the
  timeout as for any wait, and `S237`/`S238` as for a reading, with the failure handler of the step taking over.
- A reading costs no simulated time. A `time` reading is the same on every path of a plan that reaches it at the same
  simulated time.
- **Messages (T8, K8):** a `time` binding is sent as `HH:MM:SS` (a fraction of a second is cut off) and an `elapsed`
  binding in seconds with the unit (`37 s`, `37.5 s`). The run record carries the exact reading and this text.

### 17.3 `S010`: a time that has already passed

A `wait until clock_time >= T` or `clock_time > T`, directly or as a member of an `and`, where T is a time literal
before the clock's `start` time of day, is checked **before the run reaches `AUTHORIZED`** and in `validate --world`
(for every such wait in the plan's own sequence, in step order, after the actions of section 16.3). It fails the run with `S010`:
"at 09:00" must never silently mean "now" (K3). A time equal to the start is not before it. A wait inside an `if` branch or a failure handler is not checked, because the branch may not run (a time test around
it is how "if it is already after 9, go now" is written). The wait is not checked
under `or` or `not`, with a binding on the right (its value is not known before the run), or with no `clock` (the
reading then fails the step, `S237`). A request "if it is already after 9, go now" is written with `measure` and `if`,
which evaluate at run time and are not checked here.

A wait for a time that is later on the same day is not checked: `wait until clock_time >= 23:00 timeout 12 h` run at
21:30 waits 90 minutes. Whether the timeout reaches it is the task's business: a timeout shorter than the wait fails at
run time with `S241` (and a handler decides what follows).

### 17.4 Run record 1.8

A 1.9 source writes `run_record_schema_version` `1.8` and embeds Task IR 1.8. The key order is that of record 1.7 with:

| Where | Added |
|---|---|
| `inputs` | `world_clock`, after `world_schema_version`: `{ "start", "zone" }`, or `null` for a world with no clock |
| `steps[].reading` | for a `measure r time` or `measure r elapsed`: `{ "subject": <robot>, "kind": "time" \| "elapsed", "value": <seconds, exact>, "unit": "s", "uncertainty": "0", "sensor": "clock", "t_ms", "text" }`. `value` of a `time` is the second of the day; `text` is `HH:MM:SS` or `37 s` |
| `steps[].message.value` | the same reading, for a message that sends the binding |

Earlier sources write their records unchanged, byte for byte. `core_outcome` is unchanged: goals never hold a clock
reading (0036). `export-goal` and `delegate` are unaffected, and `delegate` does not delegate a plan that contains a
`measure` of any kind (`measure_unsupported`).

### 17.5 ROS 2

The ROS 2 backend refuses `measure r time` and `measure r elapsed` with `S510` before any motion
([ros2-backend-v0.1.md](ros2-backend-v0.1.md)); `wait until` and every step kind but `move`, `grasp`, `place` and
`wait for` are refused already with `S508`.

## 18. RoboLang 2.0: missions

Decision record [0041](decisions/0041-mission-layer.md); language in [robolang-v2.0.md](robolang-v2.0.md). A task of
language 1.1 to 1.9 runs exactly as before. `robolang simulate FILE --world WORLD --mission NAME [--bind ...]` runs a
mission; `--task` runs a task, as before, in a file that also has missions.

### 18.1 What a mission run is

A mission is run on the planner's side (M8). It starts task runs one after another in **one world with continuous
time** (clarification 9), and **each task run is a complete, verified run** exactly as section 4 describes it (M9): its
own `pre`, its limits and authorization (`S001` to `S010`), its steps, and its goal. The mission decides only whether
to start the next run, and it never claims more than its runs verified (M5).

- **One world.** The mission starts one private state from the world, as a task run does. Objects, robots, readiness
  and region facts stay as a run left them; `elapsed` of a task is the time since *that* run reached `RUNNING`; the
  readings (`measure` bindings) of a run are gone when the next starts. The world's events are on mission time: an event at
  25 minutes is applied when the simulated time first reaches or passes it, which is at the end of the run (or the wait
  in it) that does. The mission's duration is the simulated time: moves take no time, waits do (a run that never waits
  does not advance it).
- **Bindings.** The mission's parameters are bound as a task's are (section 3.8): `tasks.<mission>.bindings` of the world
  file, or `--bind NAME=ID` (which replaces them). The world file has **no new field** for a mission. A world file's
  `faults` and `cancel` are steps of a task and do not apply to a mission. Each `run` binds the task's parameters to the
  entities the mission's arguments are bound to.
- **A run that fails** is a `FAILED` run record with its own code (`S101`, `S213`, `S251`, ...); what follows is the
  mission's failure policy.
- **Test form.** The Python function `run_mission(document, mission, world, fail_runs=...)` takes the numbers of the task
  runs that fail (a scripted fault on the first step of the task, `S251`, which changes nothing in the world), or `"all"`.
  This is for tests and the benchmark: it is not a world field.

### 18.2 The loop

```
check, once, before any run: every task the mission runs fits the duration bound (S401)
repeat, for each run line in order:
    attempt = 1
    loop:
        if the bound is reached:              (checked before each run)
            a retry pending            -> failed  (ended_by bound_with_retry)
            every run so far failed    -> failed  (all_failed)
            else                       -> bounded (run_bound | duration_bound)
        run the task                           (a started run is never cut)
        if it verified:
            if the mission has an until: evaluate it
                true -> completed (until)       unknown -> stopped (S402, until_unknown)
            next run line
        else by policy:
            stop     -> failed (run_failed)
            retry N  -> if attempt <= N: attempt += 1, run the same line again, else failed (retries_used)
            continue -> next run line (the run is recorded, not counted as done)
a mission with no repeat is one pass: completed when its run (or a retry) verified, failed when none did
```

The bound is reached when the number of task runs started (**retries included**, clarification 7) is the run count, or
the simulated time is at or after the duration. Whatever the bounds say, a mission makes at most 1000 task runs in the
simulation (a mission whose tasks never wait, with only a duration, never reaches it): the 1000th ends it `bounded`.

### 18.3 `S401` and `S402`

- **`S401`** (clarification 8): the shortest time a run of a task can take **and succeed**, from its `wait for` steps alone
  (a `wait until` may end at once; a path that ends in `fail` does not succeed), is longer than the duration bound. The
  mission ends `failed` with `ended_by` `cannot_fit`, before any run, and the record has no runs. It is the infeasible
  request "twelve 5-minute rounds in half an hour": it names no run.
- **`S402`** (M3): the `until` is evaluated after each run that verified, with the live readings and the clock of that
  moment. `unknown` (a fact whose value the world lacks, a reading that cannot be taken, a `time` reading with no
  clock (`S237`) or after the day's end (`S238`)) stops the mission: `stopped`, `ended_by` `until_unknown`. An unknown
  condition is never read as false.

### 18.4 The mission run record 1.0

`mission_record_schema` `robolang.sim.mission-run`, `mission_record_schema_version` `1.0` (`1.1` for a 2.1 source, which adds `messages` after
`events_applied`, section 19.4); the key order is:

| Key | Content |
|---|---|
| `run_record_schema_version` | the schema of the run records inside (`1.8` for 2.0, `1.9` for 2.1) |
| `mode` | `simulation` |
| `run_id` | `sim-` and the SHA-256 of `robolang-sim-mission/1.0`, the source, the world, the mission, the seed and the bindings of `--bind` (as section 6) |
| `inputs` | `source_sha256`, `source_kind` (IR input only), `world_sha256`, `mission`, `seed`, `language_version` (`2.0`), `ir_schema_version` (`1.0`: Mission IR), `task_ir_schema_version` (`1.8`), `world_schema_version`, `world_clock`, `bindings_source` (`cli` only) |
| `mission` | the mission as Mission IR |
| `tasks` | the tasks that were run, as Task IR 1.8, in order of first run |
| `bindings` | the mission's parameters, in order |
| `outcome` | `completed`, `bounded`, `failed` or `stopped` |
| `ended_by` | `until`, `run_verified`, `run_bound`, `duration_bound`, `run_failed`, `retries_used`, `bound_with_retry`, `all_failed`, `cannot_fit`, `until_unknown`, `undeclared_channel` (2.1, `S011`) |
| `failure` | `null`, or `{ "code", "run", "message" }`: for `failed` the code of the last failed run (`run` its number); `S401` (no run); `S402` for `stopped` |
| `runs_started`, `runs_verified`, `runs_failed` | counts of task runs |
| `runs` | every task run in order (below) |
| `events_applied` | the world's events, on mission time |
| `end_t_ms` | the simulated time at the end |
| `final_world` | as section 5.4, with the states of 1.8 |

A **run** entry has, in order: `index` (1-based, over all runs), `line` (its `run` line), `attempt` (1, or 2 and more for a
retry), `task_name`, `run_id`, `t_start_ms`, `t_end_ms`, `until` (`true`, `false` or `unknown` after a run that verified,
else `null`), and then the run record of section 5 of that run less its `run_record_schema`, `run_record_schema_version`,
`mode`, `run_id`, `inputs`, `task` and `final_world`, which the mission holds once: `bindings`, `states`, `state`,
`failure`, `cancelled_before_step`, `safety_limits`, `preconditions`, `goal`, `decisions`, `steps`, `events_applied` (the
events applied during this run), `end_t_ms` (mission time), `core_outcome`. The `core_outcome` is the outcome of that
run: the verified outcome of **that task run**, never of the mission.

### 18.5 Exit status of `simulate --mission`

`0` completed or bounded; `4` failed; `5` stopped; `1` the file is not valid; `2` bad arguments (`--task` and `--mission`
together, an unknown mission, a `--bind` of a name that is not a parameter of the mission); `3` the world is not valid or
a binding is missing or of the wrong kind. The run record is on stdout in every case that ran.

### 18.6 Core, ROS 2, delegation

`export-goal` and `delegate` refuse a mission with `X607`, and the ROS 2 backend with `S514`: a robot is sent tasks, never a
mission (M8). `delegate` of a mission is refused, not built (see [robolang-v2.0.md](robolang-v2.0.md) section 7).

## 19. RoboLang 2.1: incoming messages

Decision record [0043](decisions/0043-incoming-messages.md) (S1 to S11, clarifications C1 to C14); language in
[robolang-v2.1.md](robolang-v2.1.md). A task of language 1.1 to 2.0 runs exactly as before, whatever the world file's version.

### 19.1 World file 1.6

`"world_schema_version": "1.6"` is 1.5 plus two optional top-level fields, `channels` and `messages`. Files 1.0 to 1.5
are still accepted and unchanged; both fields are unknown (`E503`) there, and **a world of 1.5 or older has no message
service**.

```json
"channels": { "line": { "from": ["rl:agent:line-ctl", "rl:robot:tugger_a"] } },
"messages": [
  { "at": { "value": "90", "unit": "s" }, "channel": "line", "text": "TUGGER DOCKED", "from": "rl:agent:line-ctl" }
]
```

- **`channels`** declares each channel and the senders it accepts (S4): who may be trusted is the integrator's
  configuration, never the task's. A sender is `rl:agent:NAME` or `rl:robot:ID`, the second a robot of this world (C6; an
  undeclared robot is `E519`). A channel has at least one sender, listed once (`E519`). The object has at least one
  channel: **a world that declares none leaves the field out, and has no message service** (C1). A channel name is any
  text with no space at either end.
- **`messages`** is the incoming messages, events like the others (S6): `at` (a duration in `ms`, `s` or `min`; **zero is
  allowed**, C4), `channel` (declared, `E519` otherwise), `text` (not empty, `E519`) and `from` (a sender by form, `E504`).
  Any sender may appear in a message: one that the channel does not accept is recorded and ignored (19.2). A world with
  messages and no `channels` is `E519`. Messages are applied in time order with the other events; ties keep file order.
- A message is **never** a task's own `communicate`: no step of a task puts a message in this list (C6, S10).

### 19.2 What counts

A `message_received "CH"` (any message) or `message_received "CH" with "TEXT"` is evaluated like any condition, at the
start of a wait, at every event, and at the arrival of each message (S1):

- **A message counts** once it has arrived **at or after the start of the run** (S2, C4: a message at `at: 0` counts), and
  at or before now; and it stays counted for the rest of the run (latched, C7): a second wait for the same message passes
  at once.
- **Text** is compared exactly and case-sensitively after trimming the space character (U+0020) at both ends of both texts
  (S3, C11). There are no patterns, and `with ""` is an error (`E307`).
- **Sender.** A message counts only if its sender is accepted on its channel (S4). Any other message is **ignored**: it
  does not count, and the run record lists it as `ignored`.
- **Value.** A declared channel with no matching message yet is **false**, not unknown (S5). A world with **no channels**
  has no message service: every `message_received` is **unknown**, and fails closed (`S102` in a `pre`, `S261` in an `if`,
  `S241` at the timeout of a wait); `not` of an unknown is unknown (C10).
- **A wait** ends at the arrival of the message that makes its condition true, **inclusive at the timeout** (C5): a message
  at exactly the timeout counts. If the message has arrived already, the wait ends at once. A message from an ignored sender
  wakes the wait, which then goes on waiting.
- **A mission** (C8): each task run starts fresh, so a message that arrived before a run started, in an earlier run, does
  not count in it (one that arrives at exactly the start does); the mission's `until` sees every message **since the mission
  started**, and is evaluated after each run that verified (S402 as for any condition). A message wait inside a mission's
  task is a wait like any other (C12).

### 19.3 `S011`: a channel the world does not declare

In a world that declares channels, a task that names a channel the world does not declare fails **before the run reaches
`AUTHORIZED`** with **`S011`**, and `validate --world` reports it (S4, C1). Every `message_received` of the task is checked: of
a `pre`, an `if` and a `wait until`, on every path (a channel is a fact of the task and the world, not of the path). A
mission whose `until` names one ends `failed` with `ended_by` `undeclared_channel` and `S011`, before any run. A world with no
`channels` is not checked: its conditions are unknown (19.2).

### 19.4 Run record 1.9

A 2.1 source writes `run_record_schema_version` `1.9` and embeds Task IR 1.9. The key order is that of record 1.8 with
`messages`, an array after `events_applied`: every message that arrived from the start of the run to its end, in order, as
`{ "t_ms", "channel", "text", "from", "status" }` with `status` `accepted` or `ignored`. The messages are not in
`events_applied`. A mission record `1.1` has the same `messages` for the whole mission, and each run entry has its own.
Earlier sources write their records unchanged, byte for byte.

### 19.5 Core, ROS 2, delegation

`core_outcome` is unchanged: a goal never holds a message (S1). `export-goal` is unaffected. `delegate` refuses a task that
has a `message_received` with **`X608`** (exit 6) and does not use such a library task (`message_unsupported`): the robot
would need the channel's trust configuration (S8). The ROS 2 backend refuses `message_received` with **`S515`** before any
motion ([ros2-backend-v0.1.md](ros2-backend-v0.1.md)).

## 20. RoboLang 2.2: more measured kinds

Decision record [0044](decisions/0044-more-measured-kinds.md) (K1 to K9, clarifications D1 to D14); language in
[robolang-v2.2.md](robolang-v2.2.md). A task of language 1.1 to 2.1 runs exactly as before, whatever the world file's version.

### 20.1 World file 1.7

`"world_schema_version": "1.7"` is 1.6 plus four kinds in `measures` and `properties`, and one optional top-level field,
`location_properties`. Files 1.0 to 1.6 are still accepted and unchanged; in them the new kinds are `E512`, and
`location_properties` is an unknown field (`E503`).

```json
"sensors": {
  "cam_scan1": { "robot": "scanbot1", "available": true, "measures": {
    "fill": { "unit": "%", "uncertainty": "2", "contact": false } } },
  "tag_scan1": { "robot": "scanbot1", "available": true, "measures": { "count": { "contact": false } } },
  "cam_crawler1": { "robot": "crawler1", "available": true, "measures": {
    "pressure": { "unit": "bar", "uncertainty": "0.1", "contact": false } } }
},
"objects": { "gauge_p3": { "present": true, "location": "pump_3", "properties": {
  "pressure": { "value": "7.2", "unit": "bar" } } } },
"location_properties": { "shelf_a": { "fill": { "value": "12", "unit": "%" }, "count": { "value": "3" } } }
```

| Where | Content |
|---|---|
| kind (the key of `measures` or `properties`) | the four of 1.6 and `fill`, `confidence`, `pressure`, `count`; any other word is `E512` |
| `unit` of `fill` and `confidence` | `%` (`E513` for any other unit); the value of a property is 0 to 100 (`E504` otherwise) |
| `unit` of `pressure` | `Pa`, `kPa` or `bar`; a property is in any of them and the reading converts it exactly to the sensor's |
| a **`count`** | **no `unit` and no `uncertainty`**: a `measures` entry is `{ "contact": false }`, and giving it a `unit` or an `uncertainty` is `E514` (a count is exact, D2). A property is `{ "value": "14" }`, a whole number not below 0 (`E504` otherwise; a `unit` is `E514`) |
| `location_properties` | an object from a declared location to its properties; only `fill` and `count` (`E512` for another kind), each as above (D1). An undeclared location is `E505`. A property **event** may name a location for these two kinds |

The world a model is shown lists which sensor measures which kind (with the unit), **never a property value** (K5).

### 20.2 A reading

`measure r KIND of o using s as NAME` is 14.2 with two additions. `o` may be a **location** for `fill` and `count` (D1): a
location is always there, so there is no `S213` or `S214` for it, and a `contact: true` sensor needs the robot **at** it. The
reading of a `count` is exact: no unit and **uncertainty 0**; the others carry the sensor's. Everything else is 14.2: the
checks, in order (`S231` to `S236`), the exact conversion to the sensor's unit, and no effect on a failure.

### 20.3 Comparisons

As 14.3 and 14.4. A comparison of two intervals is true if every pair of values satisfies it, false if none does, unknown
otherwise. For a `count` (both sides points) `==` and `!=` are therefore never unknown; for the other kinds only `<`, `<=`, `>` and
`>=` exist. An unknown comparison fails closed: an `if` fails the run with `S261`, a `wait until` keeps waiting. Unit conversion
is exact (1 bar = 100000 Pa, 1 kPa = 1000 Pa; `%` has no conversion). The uncertainty may carry an interval across 0 or 100 (99 +/- 2
`%`); no clamping is applied, and the comparison is made on the interval.

### 20.4 Run record 1.10

A 2.2 source writes `run_record_schema_version` `1.10` and embeds Task IR 1.10; a mission record is `1.2`. The key order is that of
record 1.9. The reading of a `count` has `"uncertainty": "0"` and **no `unit` key**; the other kinds are as in 14.5. A `property`
event of a count is `{ "value": "14" }` (no `unit`). Earlier sources write their records unchanged, byte for byte.

### 20.5 Core, ROS 2, delegation

`core_outcome` and `export-goal` are unchanged: goals have no values. `delegate` and the ROS 2 backend refuse a task with a
`measure` whatever its kind (`S509`).

## 21. RoboLang 2.3: choosing at run time

Decision record [0045](decisions/0045-choosing-at-run-time.md) (C1 to C12); language in [robolang-v2.3.md](robolang-v2.3.md). A task
of language 1.1 to 2.2 runs exactly as before, whatever the world file's version.

### 21.1 World file 1.8

`"world_schema_version": "1.8"` is 1.7 plus one thing: an entry of `locations` may be an object, `{ "id": ID, "position": [x, y] }`,
instead of the ID. A coordinate is a JSON whole number or an exact decimal in a string (`"12.5"`, `"-3"`, at most 32
characters), in metres; a float is `E504`, as everywhere in a world file. A location with no `position` has none. Files 1.0 to
1.7 are still accepted and unchanged; in them an object in `locations` is `E504`. A robot or an object is at the position of its
location; an object that a robot holds is where the robot is; an object that is absent or unknown has no position.

### 21.2 A choice

`choose` (robolang-v2.3.md section 2) is made when the run reaches it, from the state at that moment:

1. the **candidates**: a list (each parameter's entity, once, in the order written), `objects at L` (the objects that are present,
   not held and at `L`, in the order the world lists them) or `robots` (in the order the world lists them);
2. `where` is evaluated for each, with the name bound to it; a candidate for which it is not true is **excluded** (`where_false`, or
   `where_unknown` for an unknown value: it fails closed);
3. with an order, the position of the reference point and of each candidate is looked up; one with no position is excluded
   (`no_position`), the rest are ordered by the **exact squared** straight-line distance (nearest: smallest first; farthest:
   largest first). A stable sort keeps the order written, so **a tie goes to the first candidate**;
4. the first candidate left is bound to the name for the rest of the run; with none left the step fails with **`S272`** and its `else`
   runs. A mission's later run chooses afresh.

A step that uses a chosen robot or place is checked when it runs: `grasp` (`S211`), a sensor not mounted on the robot (`S231`), a
declared action (`S006` to `S008`), a region limit (`S003`, `S004`: the robot honours it, the place is not where it forbids). The
checks of 1.7 and 1.8 that use only parameters are made before the run as before.

### 21.3 `S273`: no position for the reference point

A choice with an order whose reference point is a **location** with no position in the world fails before the run (phase
`authorization`, and in `validate --world`): positions are fixed, so every candidate would be left out. The run is `FAILED`
with `S273` before any step. A robot or an object as the reference is checked when the choice is made: with no position the
candidates are all excluded (`no_position`) and the `else` runs.

### 21.4 Run record 1.11

A 2.3 source writes `run_record_schema_version` `1.11` and embeds Task IR 1.11; a mission record is `1.3`. The key order is that of
record 1.10 with **`choices`** after `decisions`: one entry per choice reached, in order:

```json
{ "step": "1", "type": "robot", "name": "t", "candidates": ["tugger_a", "tugger_b"],
  "excluded": [ { "entity": "tugger_a", "reason": "where_false" } ],
  "order": { "mode": "nearest", "reference": "trailer_4",
             "distances_squared": [ { "entity": "tugger_b", "m2": "787.25" } ] },
  "kept": ["tugger_b"], "chosen": "tugger_b", "t_ms": "0" }
```

`order` is null for a choice with none; `chosen` is null when no candidate was left. The goal is verified for the entity chosen: the
goal conditions that name the chosen name are checked with it bound; a run that ends before the choice has not evaluated them.
`core_outcome` is built with the entities chosen. Earlier sources write their records unchanged, byte for byte.

### 21.5 Missions

A mission runs a task with `choose` like any task, in its one world and clock; each run chooses from the state at its start
(C10). In 2.3 a mission with a time bound stops with `ended_by` **`no_progress`** (outcome `failed`) after a failed run that left
the world and the clock exactly as it found them and the policy is `continue` (robolang-v2.3.md section 4).

### 21.6 `export-goal`, `delegate` and the ROS 2 backend (C8)

`export-goal` and `delegate` make the choices first, from the world as it starts (`ground`): every `choose` must be at the top
level of the plan with only other `choose` statements before it, and the choices must leave a candidate each; otherwise the task
is refused with **`X609`**. The task they send has each chosen name as a parameter bound to the entity chosen and no `choose`; the
delegate record has a `choices` array (as 21.4) after `robot`. A library task with a `choose` is `choose_unsupported`. The ROS 2
backend refuses a `choose` with `S508` before any motion.

## 22. RoboLang 2.4: the robot's own charge

Decision record [0048](decisions/0048-the-robots-own-state.md) (S1 to S11 and the clarifications of 2026-11-25); language in
[robolang-v2.4.md](robolang-v2.4.md). A task of language 1.1 to 2.3 runs exactly as before, whatever the world file's version.

### 22.1 World file 1.9

`"world_schema_version": "1.9"` is 1.8 plus two things:

- a robot may have a **`charge`**: `{ "value": "64", "unit": "%", "uncertainty": "1" }`. `value` and `uncertainty` are decimal
  strings (no float), `value` is from 0 to 100 and `unit` is `%`. `uncertainty` is optional and **absent means exact** (0). A
  robot without a `charge` has an **unknown charge** (open point 1);
- a top-level list **`charge_events`**: `{ "at": { "value": "20", "unit": "min" }, "robot": "spot2", "charge": { ... } }`. At the
  time `at` (after the start: zero is `E504`) the charge of `robot` becomes `charge`. A robot that is not declared is `E505`. The
  events are events like those of `events` and `messages`: sorted by time, equal times keep the file's order (S4, point 1).

Files 1.0 to 1.8 are accepted and unchanged; in them `charge` and `charge_events` are `E503`. A charge changes **only** by a
scheduled event: there is no drain and no charging model. `do r charge charger` is a request to the robot's controller and changes
no reading (point 7). A task that needs "charged by now" waits for the event.

### 22.2 A reading

`measure r charge as c;` (robolang-v2.4.md section 2) reads the charge of any robot parameter of the task now: its `value` in `%`
with the world's `uncertainty` (0 when the world gives none), recorded with `sensor` `robot` and no `object`. A robot with no
charge fails the step with **`S239`** (fails closed); a failure handler takes over as for any step. A comparison is the three-valued
comparison of 1.6 V7: true if every value of the two intervals satisfies it, false if none does, **unknown otherwise**, so a reading
whose uncertainty holds the threshold fails closed (`S261` in an `if`). The intervals are closed, as for an object's reading: `26 +- 1`
is not below `25` (false), `24 +- 1` may be `25` (unknown) (point 9). An unknown live reading makes the comparison unknown.

Only `wait for` advances time in a world with no positions: a `move`, a `do` and a `grasp` take none (point 2). An event is applied
when the clock reaches its `at`; a `wait until` ends at the exact instant of the first event that makes its condition true, as it
does for any event, and at its timeout (`S241`) otherwise.

### 22.3 Live reading and missions

`robot_charge r` in a `wait until` is read at every evaluation, with the clock's and the events' instants as the places where it can
change. In a mission's `until` it is read after **each `run` line** (a mission with two lines is checked twice per pass), at the
mission's time; an unknown value (no charge, an interval that holds the threshold) ends the mission `failed` with `S402`, and the runs
before it stay verified (point 6, S6).

### 22.4 `S012` and `S013`: before the run (point 3)

Two certain failures are found before the run reaches `AUTHORIZED`, and in `validate --world`, so that `delegate` and a reviewer see
them first. They are checked for a step in the plan's own sequence (not in an `if` branch or a handler), as `S010` is, and for the
first run of a mission only, and only when the step has **no fallback**: no failure handler, or one that always ends in `fail`.

- **`S012`**: a `measure r charge` or a `wait until robot_charge r ...` of a robot that has no charge in the world and no event gives
  it one: every reading is unknown.
- **`S013`**: a `wait until robot_charge r OP T` (alone, or as a member of an `and`) that none of the charges the world gives the
  robot, the one it starts with and the events up to the latest end of the wait, can meet (`>=` against a charge of `80 %` when the
  highest is 70 %). The latest end of the wait is the sum of the earlier `wait for` durations and `wait until` timeouts, and its own.

A wait that an event meets too late is not `S013`: it times out at run time (`S241`).

### 22.5 Run record 1.12

A 2.4 source writes `run_record_schema_version` `1.12` and embeds Task IR 1.12; a mission record is `1.4`. A reading of the charge is
a `reading` as any (`subject` the robot, `kind` `charge`, `value`, `unit` `%`, `uncertainty`, `sensor` `robot`, `t_ms`); a charge event
applied is an entry of `events_applied` with `fact` `charge`, `target` the robot and `value` `{ "value", "unit", "uncertainty" }`.
A charge sent in a message is the reading: it is shown as `64 %` (S5, point 12). `inputs.world_schema_version` is `1.9`.
Earlier sources write their records unchanged, byte for byte.

### 22.6 `choose`, `delegate`, the backends (S7, S8)

`choose ... where robot_charge t >= 50 %` is allowed: a candidate whose charge is unknown, or whose interval holds the threshold, is
excluded (`where_unknown`); the charge is the fleet manager's world fact, not a reading of an object (point 5). `export-goal` is
unaffected: a goal holds no binding. `delegate` refuses a task that reads the charge, as it refuses any `measure`
(`measure_unsupported`), and the ROS 2 / Gazebo backend refuses it with `S509` before any motion (the G1 backend, which has no value sensors, refuses it with `S508`). The robot's own low-battery
protection always takes precedence: RoboLang asks, it never overrides the controller (S9).

## 23. RoboLang 2.5: mission triggers

Decision record [0049](decisions/0049-mission-triggers.md); language in [robolang-v2.5.md](robolang-v2.5.md). A mission with no trigger is run
exactly as in section 18, and a 2.5 task as in section 22. The world file has **no new field**: the clock (1.5) and the scheduled messages
(1.6) of the world are what a trigger reads.

### 23.1 The loop with a trigger

The loop of section 18.2 is the same, with one more step before each run (not before a retry): the mission **waits, idle, for the next
start**. `run_mission` places the clock at the next start, applies the world's events up to it, and starts the run there.

- **A tick** is `from` (the clock's start for no `from`) plus a whole number of periods, and a tick at or after the mission's start: the
  first one with `from` already passed is the first tick after the start (T2). `clock_time` at a tick is the clock's start plus the mission
  time, on the day of the start only (0042 T4).
- **A message** starts a run when it is accepted: on the channel, from a sender the world declares for it, with the text if the trigger
  has one (exact after trimming spaces, 0043 S3), and `at` after the start of the mission (a message at time zero is not one). The
  accepted messages are used in time order, one per run; a message that arrived during a run is queued and starts its run at the end of
  the previous one (T4).
- **Wake-ups.** While waiting, the clock goes to the earliest of: the next start, the end of the duration, and the mission time at which the
  time of day of the `until` holds (`clock_time >= T`, a millisecond later for `>`; alone or in an `or`). At each wake-up the `until` is
  evaluated first (true: `completed`, `ended_by` `until`; unknown: `failed`, `S402`), then the duration (`clock >= duration`: `bounded`,
  `ended_by` `duration_bound`), and the run starts only if the wake-up is a start (T6, point 7). A mission that is all-failed ends
  `failed` (`all_failed`) rather than `completed` or `bounded`, as in 18.2.
- **No further message.** A message trigger whose accepted messages are used up, with no duration and no time of day left to wait for, ends
  `bounded` with `ended_by` `no_more_messages` (point 6).
- **Missed ticks** (T3, point 8). After a run that started at `s` and ended at `e`, every tick `t` with `s < t < e` is recorded as missed,
  unless the run count is reached by that run, `t` is at or after the duration, or the time of day of the `until` has come by `t`. The tick
  at `e` starts the next run.
- A trigger removes the 2.3 guard against a `continue` that changes nothing (`no_progress`): the next start is later.

### 23.2 What a run records

A run of a mission with a trigger has `started_by`: `{ "kind": "tick", "t_ms" }`, `{ "kind": "message", "t_ms", "channel", "text", "from" }` or
`{ "kind": "retry", "t_ms" }`, with `t_ms` the mission time of the tick, of the message's arrival, or of the retry.

### 23.3 `S403` and the checks before any run

Four conditions fail the mission before any run (`failed`, no run in the record), checked in this order after the `until`'s own channels
(`S011`, `undeclared_channel`): a message trigger on a channel the world does not declare (`S011`, `undeclared_channel`; a world with no
channels declares none); a time trigger in a world with no clock (`S237`, `no_clock`); a time trigger with a `from` that is not before a
time of day `until` (**`S403`**, `cannot_start`: the first tick, `from`, is at or after the time the `until` holds, so the `until` is true
at every tick; `from 12:00 until clock_time > 12:00` is allowed, a `>` holds a millisecond later); and a task that cannot fit the duration
(`S401`, `cannot_fit`). A `from` that is before the `until` but that the clock has already passed is not an error: the first tick after the
start decides, and may find the `until` true (completed with no run).

### 23.4 The mission record 1.5

A 2.5 source writes `mission_record_schema_version` `1.5` (`run_record_schema_version` `1.12`), embedding Mission IR 1.5. Additions, for a
mission with a trigger only (a 2.5 mission without one writes what 2.4 does, apart from the version):

| Where | Key | Content |
|---|---|---|
| each entry of `runs`, after `until` | `started_by` | what started the run (section 23.2) |
| each entry of `messages` | `started_run` | the number of the run this message started, when it started one |
| after `messages` (a time trigger) | `missed` | the ticks a run swallowed: `{ "t_ms", "during_run" }` in time order, `[]` for none |

`ended_by` also has `no_more_messages`, `cannot_start` and `no_clock` (section 23.3). `inputs.language_version` is `2.5`,
`inputs.ir_schema_version` `1.5` and `inputs.task_ir_schema_version` `1.12`. Earlier sources write their records unchanged, byte for byte.

## 24. RoboLang 2.6: calculation and text built from values

Decision [0052](decisions/0052-calculation-and-text.md); language [robolang-v2.6.md](robolang-v2.6.md). No new world field: a `let` and a
template read only the bindings the run already holds.

### 24.1 The step `let`

A `let` takes no time and reads nothing from the world. It evaluates its expression over the values of its bindings, **exactly**
(rationals, never floats): `+` and `-` of one kind in the left operand's unit with the right converted exactly; the uncertainties add; `*`
and `/` by a plain number scale the value and the uncertainty (the absolute value of the number); `time - time` is an `elapsed`, `time ±
elapsed` a `time`. A `time` outside `[00:00:00, 24:00:00)` fails the step with `S238` (nothing is bound); the step has no handler. The
value is bound as a reading of the result's kind with `sensor` `let`. What is **shown** (the record, a template) is the value and the
uncertainty cut to at most 28 significant digits; the exact value is kept, and every comparison and every later `let` uses it.

### 24.2 Comparisons

A comparison of a computed value is the three-valued comparison of 1.6 V7 over the exact interval `value ± uncertainty`: a count has
uncertainty 0; an interval that holds the limit is unknown, and an `if` on it fails with `S261`.

### 24.3 Templates and `as`

A `communicate` with a `template` is sent as one message whose text is the pieces with each `{name}` replaced by the rendering of the
binding: the number as `decimal_text` writes it and the unit symbol, one space between (a `count` has no unit); a `time` as `HH:MM:SS`
(a fraction of a second is cut off); an `elapsed` as seconds, `N s`, converted from any unit; a `label` or a message text as it is. The
record's `message.message` is that rendered text. `message_received ... as NAME`, true in a `wait until` or an `if`, binds a reading of
kind `text`: the text of the first message from an allowed sender, with the text asked for if any, that arrived at or after the start
of the run, as it arrived, with `sensor` `message` and the time of its arrival.

### 24.4 The run record 1.13

A 2.6 source writes `run_record_schema_version` `1.13` (embedding Task IR 1.13) and a mission `1.6`. Every step has `computed` after
`reading`: for a `let` `{ "expression", "inputs": [ { "name", ...reading } ], "value", "unit", "uncertainty", "known" }`, null otherwise;
`known` is false, and `value`, `unit` and `uncertainty` null, for a `let` that failed or did not run. Earlier sources write their
records unchanged, byte for byte.

## 25. RoboLang 2.7: dates and days

Decision [0053](decisions/0053-dates-and-days.md). A 2.7 task runs with `dated` set; the older rules (including `S238`) stay for 1.9 to 2.6.

### 25.1 Instants and days

A `time` reading is an instant of the world clock: the seconds counted from `start_s` before the clock start. The **start day** is the local
calendar date of the clock's start in `clock.zone` (a task inside a mission counts from the start of its own run). A day form resolves
with `zoneinfo` of the stdlib: `tomorrow HH:MM` is the start day plus 1, `+Nd HH:MM` the start day plus N calendar days (0 to 366),
`monday` to `sunday` the first such weekday on or after the start day. A bare `HH:MM` is the start day (D1). A `time` carries its date: time
arithmetic may cross midnight, and `date` is the local calendar date of an instant.

### 25.2 Waits

`wait until clock_time >= T` with a day form waits until that instant. A weekday that is the start day, whose time has passed (a time equal
to the start has not passed), fails **before the run** with `S010` (D2): whether "monday" means today or the next one is the requester's to say. A bare
`HH:MM` already past keeps its older meaning. Unit `d` is 24 hours elapsed for a duration, a timeout and an `after` bound.

### 25.3 Daylight saving time

The local time of a day form is taken from `clock.zone`. A local time that does not exist that day (the clocks go forward) fails closed
with **`S240`**; a repeated local time (the clocks go back) is the **first** occurrence (fold 0). A zone the host cannot read is `S240`
too. The record shows every timed wait, start and reading with its local date and time and its UTC instant (`at`, `start_at`, `end_at`).

### 25.4 `date` and `d`

`measure r date as d;` reads the local date of the world clock. Dates compare (`<`, `<=`, `>`, `>=`, `==`, `!=`) with a literal `YYYY-MM-DD` or
another date, and `date + N d` is a date N whole days later (N a whole-number literal). A template shows a date as `YYYY-MM-DD` and a time as
`HH:MM:SS`. `ROS 2` and the G1 backend refuse a `time` and a `date` reading (`S510`).

### 25.5 Missions

A trigger's `every` period may be in `d` and its `from` and `until` may be day forms (a weekday in `until` counts from the mission start). A
period in days keeps its local time across a clock change (calendar stepping); a period in `s` or `min` is elapsed time. `S403` is
reported for a first tick, with its day, that is not before the `until`. A missed run, a start and a stop carry their instants in the
mission record.

### 25.6 The run record 1.14

A 2.7 source writes `run_record_schema_version` `1.14` (embedding Task IR 1.14) and a mission record `1.7`; a step with a clock gains
`start_at`/`end_at`, a `time` or `date` reading its date text and `at`, and `inputs.world_clock` the `start_utc`. Earlier sources write
their records unchanged, byte for byte.

## 26. RoboLang 2.8: robots acting at the same time

Decision [0054](decisions/0054-robots-at-the-same-time.md) (P1 to P12, the clarification of P3 and the 11 clarifications of the
set-17 plan). A `together { } and { }` block runs its branches on **one clock**. Core is unchanged.

### 26.1 The scheduler

All branches start at the instant the block starts (P4: the skew is 0). **Only waits take time** (a `move`, `grasp`, `place`,
`measure`, `communicate` and `let` take none, as in sections 4 and 25), so branches differ in time only where they wait.

At one instant the branches take their steps **in written order**, each until it reaches a wait or ends; the scheduler then goes round
again while any branch can go on, so a branch that waits for another's result (`wait until object_at ...`) goes on at the instant the
other made it true, in the same instant. When no branch can go on, the clock moves to the earliest instant at which one can: the end of
a `wait for`, an event of the world, a time a `wait until` compares with, or the timeout of a `wait until`. A `wait until` whose
condition is true when it is reached does not wait. The block ends (the **join**) when every branch has ended, at the latest end; the
plan then goes on. The goal is checked after the block, as always (P7).

### 26.2 Failure (P5)

A branch whose step fails with no handler ends the branch; its failure is the block's (the first one, in the order it happened). The
other branches **stop at their next step boundary**: a step that has started is never cut, so a `wait for` in progress finishes and a
`wait until` in progress runs to its condition or its timeout, and the branch then stops before its next step. A branch later in
written order never starts if another failed at the block's first instant. The block then fails, with the failure code of the step that
failed, and its `else { ... }` handler, if it has one, runs after the join, as the handler of any step does (a handled failure records
`handled` on the block's step). A step with a handler of its own inside a branch is handled as always and does not fail the block.

### 26.3 A cancel

A world's `cancel_before_step` that falls on a step of a branch cancels the run: the other branches stop at their next step boundary
and the run ends `CANCELLED`.

### 26.4 Objects and robots (P2, P3)

The static rules (`E337`, `E338`) are in [the specification](robolang-v2.8.md). At run time a `grasp` of an object that **another
branch holds** fails with **`S263`** and stops the block. Two branches whose robots are one robot (two parameters bound to one robot
by the world) fail the block with `S263` before any branch starts: both branches stop before their first step.

### 26.5 Bindings

A value bound in a branch (`measure`, `choose`, `let`) is local to it (P6): the static rules reject a use outside the branch.

### 26.6 The run record 1.15

A 2.8 source writes `run_record_schema_version` `1.15` (embedding Task IR 1.15) and a mission record `1.8`. The steps of a `together`
are in `steps` as the `if` is: the block (`"step": {"kind": "together", "branches": N}`, `t_start_ms` the start, `t_end_ms` the join),
then each branch's steps, with the path `3.branch1.2`, in written order. A new key `together`, after `choices`, has one entry per block
that was reached: `step`, `path`, `status`, `t_start_ms`, `t_end_ms`, `failed_branch` (the number of the branch whose failure is the
block's, or null) and `branches`, each with `branch`, `robot`, `first_step`, `t_start_ms`, `t_end_ms`, `outcome` (`completed`,
`failed` or `stopped`), `failed_at` (the index of the step that failed), `stopped_before` (the index of the step it did not run: its
next step boundary) and `timeline`: every step the branch started, with `index`, `path`, `kind`, `robot`, `t_start_ms` and `status`.
Earlier sources write their records unchanged, byte for byte.

## 27. RoboLang 2.9: people nearby

Decision [0055](decisions/0055-people-nearby.md) (X1 to X11 and the clarifications approved 2026-12-08); language in
[robolang-v2.9.md](robolang-v2.9.md). A task of language 1.1 to 2.8 runs exactly as before, whatever the world file's version. Core is
unchanged.

### 27.1 World file 1.10

`"world_schema_version": "1.10"` is 1.9 plus three things:

- a sensor's **`measures`** may list **`person_distance`**: `{ "range": { "value": "10", "unit": "m" }, "uncertainty": { "value": "0.1",
  "unit": "m" } }`. Both are distances (`m`, `cm` or `mm`); the range is greater than zero, the uncertainty may be zero. The sensor
  detects the nearest person within its range. Other keys are `E503`; in files 1.2 to 1.9 `person_distance` is `E512`;
- a robot's **`honours`** may list **`min_person_distance`** (`E516` in files 1.3 to 1.9);
- a top-level list **`people_events`**: `{ "at": { "value": "40", "unit": "s" }, "near": "stop_b", "distance": { "value": "2", "unit": "m"
  } }`. From `at` on (`at` may be 0), the nearest person to a robot at location `near` is `distance` away. A `near` that is not a
  declared location is `E505`. The events are sorted by time, equal times keep the file's order. **People are scheduled events, not
  entities** (X6): there is no person, no motion and no track in the world.

Files 1.0 to 1.9 are accepted and unchanged; in them `people_events` is `E503`.

### 27.2 A reading

`measure r person_distance using S as d;` reads, now, the distance from robot `r` to the nearest person sensor `S` detects. It fails
with `S231` (the sensor is not declared or not on `r`), `S232` (unavailable) or `S233` (availability unknown) and `S234` (the sensor
does not declare `person_distance`), in that order, and a failure handler takes over as for any step. The place of the reading is
the robot's place now. **The latest `people_events` entry at that place that has begun** (`at` up to the instant of the reading, an event
at 0 included) gives the distance; no entry is nobody. A person within the sensor's range is read as that distance `+-` the sensor's
uncertainty; with **nobody within the range**, the reading is a **known value larger than the range** and nothing more
(`beyond_range`; X3). A person leaves by a later event at the same place with a distance beyond the range. A comparison is the
three-valued comparison of 1.6 V7: true if every value of the interval satisfies it, false if none does, **unknown otherwise**. A reading
that is larger than the range is true for `>` and `>=` and false for `<` and `<=` against a limit up to the range, and **unknown against a
limit above the range** (`S261` in an `if`). Two readings that are both larger than their ranges are unknown against each other.

A reading is taken between steps, at the instant of the step; only waits take time. A reading of a person at another place is not read.
The live form `person_distance r using S` in a `wait until` takes the same reading at every evaluation, with the events' instants and
the clock's as the places where it can change; a reading that cannot be taken (the sensor is not working or not on the robot) is
unknown, so the wait goes on until its timeout (`S241` or the `else`). In a mission's `until` it is read after **each `run` line**, at
the place where the robot is after the run; an unknown value ends the mission `failed` with `S402`.

### 27.3 The separation request

`@safety min_person_distance D;` is checked **before the run reaches `AUTHORIZED`** and in `validate --world`, as a region limit is
(section 15): every robot that moves in the task (a `move` on any path, handlers included) must declare `min_person_distance` in its
`honours`, otherwise **`S003`**; a robot a `choose` binds is checked when its `move` or `place` runs. No place and no person is checked. A
request that passes is recorded as `checked_against_world_not_enforced`. **Nothing is enforced**: the simulation has no person to keep
away from and no route (X5, LE-13), and a person at 0.5 m changes nothing.

### 27.4 Run record 1.16 (X9)

A 2.9 source writes `run_record_schema_version` `1.16` (embedding Task IR 1.16) and a mission record `1.9`. A reading of a person is a
`reading` as any (`subject` the robot, `kind` `person_distance`, `value`, `unit` `m`, `uncertainty`, `sensor`, `t_ms`); with nobody in range
`value` is the sensor's range, `uncertainty` is `0` and `beyond_range` is `true`: the distance is larger than `value`. **The record holds only
the distances read.** The `people_events` of the world are never written to it (no identity, image, track or position of a person is
represented or recorded), and `events_applied` has no entry for them. `inputs.world_schema_version` is `1.10`. Earlier sources write their
records unchanged, byte for byte.

### 27.5 `delegate`, `export-goal`, the backends (X7)

`delegate` refuses a library task that reads or asks about people (`people_unsupported`, right after `no_goal`) and a task of the AI with
`X611`; `export-goal` refuses it with `X611`; the ROS 2 / Gazebo, G1 and Isaac OS backends refuse it with `S519`, before any motion and
before any other refusal. No backend reports people yet.

## 28. RoboLang 2.10: force limits

Decision [0056](decisions/0056-force-limits.md) (F1 to F11, open points 1 to 4 and the clarifications of set 19, approved 2026-12-09); language
in [robolang-v2.10.md](robolang-v2.10.md). A task of language 1.1 to 2.9 runs exactly as before, whatever the world file's version. Core is
unchanged.

### 28.1 World file 1.11

`"world_schema_version": "1.11"` is 1.10 plus:

- a robot's **`grip_force`**: `{ "min": { "value", "unit" }, "max": { "value", "unit" } }`, in `N` or `kN`, `min` not above `max` (`E504`);
  the robot declares no range when it is left out;
- **`max_contact_force`** as an entry of a robot's `honours` (otherwise `E516`);
- **`"force_limit": true`** on a declared action (`false` is the default): the action takes `with at most F`;
- an object's hidden forces, **`grip_needed`** and **`press_force_needed`**, each `{ "value", "unit" }` in `N` or `kN`, kept in newtons,
  exactly. An object that gives none is never stopped.

Nothing here is measured. The forces are the conditions of the simulated world: the world shown to the model lists a robot's range, what it
honours and which actions take a force limit, never an object's forces.

### 28.2 Before the run

Checked before the run reaches `AUTHORIZED` and in `validate --world`, in this order, every problem of an earlier step first:

1. **`S003`** (section 15.3): `@safety max_contact_force` and a robot that moves, grasps, places or does something on some path and does not
   declare `max_contact_force`. Recorded otherwise as `checked_against_world_not_enforced`.
2. **`S014`** (in step order): a `grasp` limit below the bound robot's `grip_force.min`, or a robot with a gripper that declares no
   `grip_force`. A limit above `max` is not refused. A robot with no gripper is not an `S014`: it is `S211` when the grasp runs.
3. **`S015`** (in step order): a `do` limit on an action the bound robot declares but does not mark `force_limit`. An action the robot does
   not declare is `S006`, as without a limit.
4. The checks of 1.8 and the later features (`S006` to `S013`, `S011`, ...).

A robot a `choose` binds is checked when its step runs, with the same codes. **No `else` handles one of these**: the run fails before any step.

### 28.3 In the run

A `grasp` with a limit, at the point where it would take the object (after `S211` to `S215`): it **fails with `S274` when the object's
`grip_needed` is above the limit**, or above the robot's `grip_force.max` when the robot declares one (the effective limit is the smaller of the
two), and **nothing is held**. A `do` with a limit, at the point where it would leave its target in the action's state (after `S271`): it
**fails with `S275` when the target object's `press_force_needed` is above the limit**, and the target keeps its state. **A force exactly at
the limit holds. An object with no hidden force is never stopped.** A failed step is not recorded as an act, and no step reports success
when it stopped at its limit. An `else` handles `S274` and `S275` like any step failure. A `grasp` or a `do` with no limit is as before.

### 28.4 Run record 1.17

A 2.10 source writes `run_record_schema_version` `1.17` (embedding Task IR 1.17) and a mission record `1.10`. A `max_contact_force` request is a
`safety_limits` entry as any other, with the status `checked_against_world_not_enforced` or `failed_check`. A step's `limit` is part of the
embedded IR. `inputs.world_schema_version` is `1.11`. Earlier sources write their records unchanged, byte for byte.

### 28.5 `delegate`, `export-goal`, the backends (F8)

`delegate` refuses a library task with a force limit (`force_unsupported`, first of all) and a task of the AI with `X612`; `export-goal`
refuses it with `X612`; the ROS 2 / Gazebo, G1 and Isaac OS backends refuse it with `S520`, before any motion and before any other refusal.
No backend keeps a force.

## 29. RoboLang 2.11: interrupts

Decision [0057](decisions/0057-interrupts.md) (I1 to I13, open points 1 to 4 and the clarifications of set 20, approved 2026-12-12 and
2026-12-14); language in [robolang-v2.11.md](robolang-v2.11.md). A task of language 1.1 to 2.10 runs exactly as before, whatever the world
file's version. Core is unchanged.

### 29.1 World file 1.12

`"world_schema_version": "1.12"` is 1.11 plus a robot's optional **`durations`**: `{ "move": T, "travel": [ { "from", "to", "time": T } ],
"grasp": T, "place": T, "do": T }` where each `T` is `{ "value", "unit" }` in `ms`, `s` or `min`. A `travel` names two locations of the world
(`E505`) and appears once for a pair (`E504`); it beats `move` for a move from the first to the second. A step with no time given takes 0 s,
and **a robot with no `durations` takes no time at all**, as in every earlier world. The world shown to the model never lists durations, and
neither the events.

### 29.2 Time and the cut

The run's clock `t` advances by the time of each step: a step occupies **[start, end)**. An event (a message, a charge or a person reading
changing, the clock) takes effect at its instant, and a step that starts at the instant of an event sees it. Before the plan starts, and
after each step ends, and at each instant an event falls inside a step, the run **evaluates every armed interrupt** in the order written; the first
whose condition has become true (**the edge**: false or unknown at the last look, true now; true at the start counts as an edge at `t = 0`)
fires. `message_received` is sticky: a message at or after the start of the run is seen at its instant and then stays true, so it fires once. An
event at the instant the plan or the run ends is not seen.

When an interrupt fires **inside** a step, the running step is **cut** at `t` (status `cut`, `t_end` is the instant, nothing it would have done is
applied; a cut `move` leaves its robot with no location: a record shows `null`, `robot_at r L` is false for every `L`). In a `together`, every
branch's running step is cut, and a branch whose step ended exactly at `t` is complete. The interrupt's steps then run with every interrupt
**masked**: an edge that falls while it runs is lost, and the `last` look of each interrupt is taken again when it ends, so a condition that
stays true does not fire again by itself, and a condition that became false and true again while masked is not an edge. At one instant
the first interrupt written runs; the others see the edge lost.

### 29.3 How it ends

- a `fail` ends the run `FAILED` with `S262`, as anywhere;
- **`resume`**: the cut step runs again from its start (a resumed `move` takes the full travel time from where the robot is, between places or
  not), and the interrupt is **re-armed** with its last look taken now; with nothing cut, the run carries on with the next step;
- **its own end** with a goal that holds: `SUCCEEDED`; **with a goal that does not hold: `FAILED` with `S276`** ("interrupted: the goal was not
  reached"), in place of `S301` and `S302`. The plan's remaining steps never run.

### 29.4 Before the run, and a person read from between places

Checked before the run reaches `AUTHORIZED` and in `validate --world`, with the checks of 28.2, in the order the interrupts are written (the
label of the condition is `i1`, `i2`, ...): a sensor the condition reads that is not declared or not on the robot, `S231`; not available and
no event makes it available, `S232`; with an unknown availability and none, `S233`; a robot whose charge it reads that has none and no
scheduled event gives one, `S012`; a channel the world does not list (`S011`, as for a wait); a clock reading in a world with no clock, `S237`. **No
`else` handles one of these.** A robot a `choose` binds is not checked before the run.

A moving robot reads the people of the location it is **moving to**; a robot that an interrupt cut between places reads
the people of the target of its cut move (erratum I11).

### 29.5 Run record 1.18

A 2.11 source writes `run_record_schema_version` `1.18` (embedding Task IR 1.18) and a mission record `1.11`; each run of a mission has its
own `interruptions`. Besides `steps` (the last result of each step), a record has **`interruptions`**: one entry per interrupt that fired,
`{ "interrupt", "t_ms", "where" ("start", "between" or "inside"), "cut" (step numbers), "ending" ("fail", "resume" or "end") }`, and **`attempts`**:
every time a step ran or was cut, in order, `{ "index", "path", "status", "t_start_ms", "t_end_ms" }`, so a resumed step appears twice. The steps
of an interrupt are numbered after the plan's (the schema's section 4). `inputs.world_schema_version` is `1.12` when the world is. Earlier sources
write their records unchanged, byte for byte.

### 29.6 `delegate`, `export-goal`, the backends (I10)

`delegate` refuses a library task with an interrupt (`interrupt_unsupported`, first of all) and a task of the AI with `X613`; `export-goal`
refuses it with `X613`; the ROS 2 / Gazebo, G1 and Isaac OS backends refuse it with `S521`, before any motion and before any other refusal.
No backend keeps a stop.

## 30. RoboLang 2.12: charge forecasts

Decision [0058](decisions/0058-charge-forecasts.md) (P1 to P13, open points 1 to 4 and the clarifications of set 21, approved 2026-12-15);
language in [robolang-v2.12.md](robolang-v2.12.md). A task of language 1.1 to 2.11 runs exactly as before, whatever the world file's version.
Core is unchanged.

### 30.1 World file 1.13

`"world_schema_version": "1.13"` is 1.12 plus a robot's optional **`forecast`**: `{ "charge_needed": [ { "from", "to", "via": [ ... ], "value",
"unit": "%", "uncertainty" } ], "runtime_left": { "value", "unit", "uncertainty" } }`. `from`, `to` and every `via` name a location of the world
(`E505`); an entry is a route (`from`, `to`, `via` in order) and appears once (`E504`); `unit` is `%` for `charge_needed` and a time unit for
`runtime_left`. The world shown to the model never lists a value: a robot's line says `charge forecast known to: <places>` (every place its table
names) or `charge forecast unknown`. **There is no drain model**: the charge changes only by scheduled events, and no step takes charge (0048 S4).

### 30.2 A forecast read

`measure r charge_needed to L [via A, ...] as need` looks up the route `(where r is now, L, [A, ...])` in the table of `r` and reads its value as
a charge with the entry's uncertainty; `measure r runtime_left as t` reads `runtime_left` as an elapsed time. The robot's location is where it is
when the step runs (a robot cut between places by an interrupt matches no entry). No route matches, no `forecast`, or no `runtime_left`: there is no
reading and the step fails with **`S239`** ("no forecast"), as an unknown charge does, and an `else` handler may recover. A comparison the
intervals cannot decide is unknown and the `if` fails closed with `S261`, as for any charge.

### 30.3 Before the run

Checked before the run reaches `AUTHORIZED` and in `validate --world`: a forecast in the plan's own sequence (not in a branch or a handler) that
has no handler and for which **no place the robot may be at** (its start, then each place it has moved to, a branch adding its moves) has a
covering entry, gives **`S012`** ("a forecast that can never be given"), as a charge no event can give does. A read with a handler, or one in a
branch, is not refused: it fails `S239` at the step when it runs.

### 30.4 Run record 1.19

A 2.12 source writes `run_record_schema_version` `1.19` (embedding Task IR 1.19) and a mission record `1.12`. A `read_forecast` step has the result
of any reading (`value`, `unit`, `uncertainty`). `inputs.world_schema_version` is `1.13` when the world is. Earlier sources write their records
unchanged, byte for byte.

### 30.5 `delegate`, `export-goal`, the backends (P9)

`delegate` refuses a library task with a forecast (`forecast_unsupported`, first of all) and a task of the AI with `X614`; `export-goal` refuses it
with `X614`; the ROS 2 / Gazebo, G1 and Isaac OS backends refuse it with `S522`, before any motion and before any other refusal. No backend reports
a battery estimate.

## 31. RoboLang 2.13: taught skills and learned checks

Decision [0059](decisions/0059-taught-skills.md) (T1 to T13 and open points 1 to 4, approved 2026-12-23); language in
[robolang-v2.13.md](robolang-v2.13.md). A task of language 1.1 to 2.12 runs exactly as before, whatever the world file's version. Core is
unchanged.

### 31.1 World file 1.14

`"world_schema_version": "1.14"` is 1.13 plus:

- **on a declared action** (an entry of a robot's `actions`): `"taught_by"` (`demonstration`, `teleoperation` or `program`), `"versions": [ {
  "number": N, "taught": "2026-12-22 21:40", "approved": true } ]` and `"current": N`. `number` is a whole number from 1 to 999, listed once
  (`E520`); `taught` is a local date or date and time as written; `versions` and `current` go together (`E504`); **`current` is a listed number
  and is approved** (`E520`). An action with none of the three is built in: no version can be named, and a `do` runs as before.
- **on a sensor**: `"learned": { "on": [ids], "from": DATE, "to": DATE, "labels": [ ... ] }`. `on` names objects or locations of the world
  (`E505`); `to` may be left out; the sensor must measure `label` and the label the world gives each thing it learned on (its own and those of
  `property` events) is one of `labels` (`E521`). The sensor's `available` is as for any sensor.
- **an event** `{ "at": T, "approval": { "robot", "action", "version", "approved" } }` in `events`: from `at` on, the version is approved or its
  approval is withdrawn. `T` may be 0 (before the first step). It names a robot of the world and a version its action lists, and never
  withdraws the current version (`E520`). The latest event for a version counts; ties keep file order.

**The world list shows the versions and the learned sensors** (decision 0059 T6; `bench/lib.py` `describe_world`): `taught by demonstration;
versions: 1 taught 2026-11-30, approved; 2 taught 2026-12-22 21:40, approved; current 1` after a taught action, and `learned on: shelf_3,
shelf_4 (2026-12-16 to 2026-12-22); reports label: usual, unusual` after a learned sensor, with its availability. What a version does, the label
a learned sensor reports now and every scheduled change of approval are never shown.

### 31.2 `S016`: a version the world does not list

Checked before the run reaches `AUTHORIZED` and in `validate --world`, with `S006` to `S008`: a `do` with `version N` whose robot's action lists
no version `N` (or lists none) gives **`S016`**. A robot a `choose` bound is checked when its step runs, with the same code.

### 31.3 `S278`: a version that is not approved

A `do` reads the approval of the version it runs when it is reached (after `S271`): the version it names, or the **current** one when it names
none. A version that is not approved fails the step with **`S278`**, nothing happens, no state changes, and an `else` handler may recover. The
condition **`approved r ACTION version N`** is true or false by the same fact, as of the time it is evaluated, so a `wait until` sees an approval
that arrives while it waits, and a version the world does not list is unknown.

### 31.4 A learned check

A `measure r label of x using s` of a learned sensor `s` reads the label the world gives `x`, after the checks of any reading, **only when `x` is
a thing `s` learned on**; any other `x` gives no reading and the step fails with **`S239`**. A learned read of such an `x` in the plan's own
sequence with no handler and no fallback is refused before anything moves with **`S012`**, as a charge no event can give is.

### 31.5 Run record 1.20

A 2.13 source writes `run_record_schema_version` `1.20` (embedding Task IR 1.20) and a mission record `1.13`. The `action` of a `do` step has a
`version` after `value`: **the version that ran**, which is the current one for a `do` with no `version`, and null for an action that lists
none. An `approval` event in `events_applied` has `"value": { "action", "version", "approved" }`. Earlier sources write their records
unchanged, byte for byte.

### 31.6 `delegate`, `export-goal`, the backends (T9)

`delegate` refuses a library task with a version or an `approved` condition (`taught_unsupported`, first of all) and a task of the AI with
`X615`; `export-goal` refuses it with `X615`; the ROS 2 / Gazebo, G1 and Isaac OS backends refuse it with `S523`, before any motion and before
any other refusal. No backend keeps a version of a skill.
