# RoboLang Mission IR — schema 1.0

**Schema identifier:** `robolang.mission-ir`
**Schema version:** `1.0`, `1.1` for RoboLang 2.1, `1.2` for RoboLang 2.2, `1.3` for RoboLang 2.3, `1.4` for RoboLang 2.4, `1.5` for RoboLang 2.5, `1.6` for RoboLang 2.6, `1.7` for RoboLang 2.7, `1.8` for RoboLang 2.8, `1.9` for RoboLang 2.9, `1.10` for RoboLang 2.10, `1.11` for RoboLang 2.11, `1.12` for RoboLang 2.12 and `1.13` for RoboLang 2.13 (below)
**Produced from:** RoboLang language version `2.0` ([specification](robolang-v2.0.md)), for a file that has a mission; version
`1.1` from `2.1` ([specification](robolang-v2.1.md)); `1.2` from `2.2` ([specification](robolang-v2.2.md)); `1.3` from `2.3` ([specification](robolang-v2.3.md)); `1.4` from `2.4` ([specification](robolang-v2.4.md)); `1.5` from `2.5` ([specification](robolang-v2.5.md)); `1.6` from `2.6` ([specification](robolang-v2.6.md)); `1.7` from `2.7` ([specification](robolang-v2.7.md)); `1.8` from `2.8` ([specification](robolang-v2.8.md)); `1.9` from `2.9` ([specification](robolang-v2.9.md)); `1.10` from `2.10` ([specification](robolang-v2.10.md)); `1.11` from `2.11` ([specification](robolang-v2.11.md)); `1.12` from `2.12` ([specification](robolang-v2.12.md))
**Builds on:** [Task IR schema 1.8](ir-schema-v1.8.md), unchanged: the tasks of a Mission IR document are Task IR 1.8 tasks.
**Mission IR 1.1** is exactly this document with `"ir_schema_version": "1.1"`, `"task_ir_schema_version": "1.9"` and
`"language_version": "2.1"`: its tasks are [Task IR 1.9](ir-schema-v1.9.md) tasks, and its `until` may hold a
`message_received` (decision [0043](decisions/0043-incoming-messages.md) S1). A mission has no other change. A 2.0 file keeps
Mission IR 1.0, byte for byte; the reader reads all.
**Mission IR 1.2** is the same again with `"ir_schema_version": "1.2"`, `"task_ir_schema_version": "1.10"` and
`"language_version": "2.2"`: its tasks are [Task IR 1.10](ir-schema-v1.10.md) tasks (decision [0044](decisions/0044-more-measured-kinds.md)); a
mission has no other change.
**Mission IR 1.3** is the same again with `"ir_schema_version": "1.3"`, `"task_ir_schema_version": "1.11"` and
`"language_version": "2.3"`: its tasks are [Task IR 1.11](ir-schema-v1.11.md) tasks, which may hold the step `choose` (decision
[0045](decisions/0045-choosing-at-run-time.md) C10: each run of a mission chooses afresh); a mission has no other change.
**Mission IR 1.4** is the same again with `"ir_schema_version": "1.4"`, `"task_ir_schema_version": "1.12"` and
`"language_version": "2.4"`: its tasks are [Task IR 1.12](ir-schema-v1.12.md) tasks, which may read the charge, and its `until` may
hold the live `charge` operand (`robot_charge r < 30 %`, decision [0048](decisions/0048-the-robots-own-state.md) S6): it is read after each
`run` line, an unknown value ends the mission `failed`, and it is not a bound by itself (`I226`); a mission has no other change.
**Mission IR 1.5** is the same again with `"ir_schema_version": "1.5"`, `"task_ir_schema_version": "1.12"` and `"language_version": "2.5"`: its tasks are Task IR 1.12 tasks (unchanged), and a `repeat` may hold one `trigger` (section 3.1; decision [0049](decisions/0049-mission-triggers.md) T1). A mission without a trigger has no other change.

**Mission IR 1.6** is the same again with `"ir_schema_version": "1.6"`, `"task_ir_schema_version": "1.13"` and `"language_version": "2.6"`: its tasks are [Task IR 1.13](ir-schema-v1.13.md) tasks (a `let`, a template, `as`); a mission has no other change (decision [0052](decisions/0052-calculation-and-text.md)).

**Mission IR 1.7** is the same again with `"ir_schema_version": "1.7"`, `"task_ir_schema_version": "1.14"` and `"language_version": "2.7"`: its tasks are [Task IR 1.14](ir-schema-v1.14.md) tasks, and an `every` trigger may have the period unit `d` and a `from_day` (the day of its `from`); an `until` condition's time may carry a `day` (decision [0053](decisions/0053-dates-and-days.md) D7).

**Mission IR 1.8** is the same again with `"ir_schema_version": "1.8"`, `"task_ir_schema_version": "1.15"` and `"language_version": "2.8"`: its tasks are [Task IR 1.15](ir-schema-v1.15.md) tasks, and a task may have the step `together` (decision [0054](decisions/0054-robots-at-the-same-time.md)). A mission's own structure is unchanged.

**Mission IR 1.9** is the same again with `"ir_schema_version": "1.9"`, `"task_ir_schema_version": "1.16"` and `"language_version": "2.9"`: its tasks are [Task IR 1.16](ir-schema-v1.16.md) tasks, and a task may have the step `read_person` and the safety kind `min_person_distance`; a mission's `until` may be `person_distance r using S OP T` (decision [0055](decisions/0055-people-nearby.md)). A mission's own structure is unchanged.

**Mission IR 1.10** is the same again with `"ir_schema_version": "1.10"`, `"task_ir_schema_version": "1.17"` and `"language_version": "2.10"`: its tasks are [Task IR 1.17](ir-schema-v1.17.md) tasks, and a task may have a `limit` on a `grasp` or a `do` and the safety kind `max_contact_force` (decision [0056](decisions/0056-force-limits.md)). A mission's own structure is unchanged.

**Mission IR 1.11** is the same again with `"ir_schema_version": "1.11"`, `"task_ir_schema_version": "1.18"` and `"language_version": "2.11"`: its tasks are [Task IR 1.18](ir-schema-v1.18.md) tasks, and a task may have `interrupts` and the step `resume` (decision [0057](decisions/0057-interrupts.md)); each run starts armed. A mission's own structure is unchanged.

**Mission IR 1.12** is the same again with `"ir_schema_version": "1.12"`, `"task_ir_schema_version": "1.19"` and `"language_version": "2.12"`: its tasks are [Task IR 1.19](ir-schema-v1.19.md) tasks, and a task may have the step `read_forecast` (decision [0058](decisions/0058-charge-forecasts.md)); each run reads again. A mission's own structure is unchanged.

**Mission IR 1.13** is the same again with `"ir_schema_version": "1.13"`, `"task_ir_schema_version": "1.20"` and `"language_version": "2.13"`: its tasks are [Task IR 1.20](ir-schema-v1.20.md) tasks, and a task may name a version on a `do` and read an `approved` condition (decision [0059](decisions/0059-taught-skills.md)); each run reads again. A mission's own structure is unchanged. An `approved` condition is not allowed in a mission's `until` (`E342`).
Implemented in `src/robolang/ir.py` and read back by `src/robolang/ir_reader.py`.

Task IR describes a task. A **mission** is a layer above tasks (decision [0041](decisions/0041-mission-layer.md) M1), so
it has its own document, which holds the tasks it runs and the missions. Task IR 1.8 itself does not change (M8): a robot
is never sent a mission, only a task, and a consumer of Task IR never needs to know this document.

## 1. Version

- A 2.0 source **with a mission** produces a Mission IR 1.0 document, with `"language_version": "2.0"`.
- A 2.1 source **with a mission** produces a Mission IR 1.1 document, with `"language_version": "2.1"`; a 2.2 source, Mission IR 1.2; a 2.3 source, Mission IR 1.3; a 2.4 source, Mission IR 1.4; a 2.5 source, Mission IR 1.5; a 2.6 source, Mission IR 1.6; a 2.7 source, Mission IR 1.7; a 2.8 source, Mission IR 1.8; a 2.9 source, Mission IR 1.9; a 2.10 source, Mission IR 1.10; a 2.11 source, Mission IR 1.11; a 2.12 source, Mission IR 1.12; a 2.13 source, Mission IR 1.13.
- A 2.0 source **with tasks only** produces a Task IR 1.8 document with `"language_version": "2.0"`: Task IR 1.8 is what
  both 1.9 and 2.0 compile a task to, so a 1.8 reader accepts `"1.9"` and `"2.0"` for it.
- A 1.1 to 1.9 source produces schemas 1.0 to 1.8, byte-identical to before.

## 2. The document

```json
{
  "ir_schema": "robolang.mission-ir",
  "ir_schema_version": "1.0",
  "task_ir_schema_version": "1.8",
  "language_version": "2.0",
  "tasks": [ ... Task IR 1.8 tasks ... ],
  "missions": [ ... ]
}
```

The keys are in this order. `tasks` is a non-empty array of Task IR 1.8 tasks, with the rules of that schema; `missions`
is a non-empty array. A task and a mission cannot share a name.

## 3. A mission

```json
{
  "name": "patrol",
  "parameters": [ { "name": "r", "type": "robot" }, { "name": "quay", "type": "region" } ],
  "repeat": {
    "max_runs": 12,
    "max_duration": { "value": "480", "unit": "min" },
    "until": { "kind": "region_clear", "region": "quay" }
  },
  "runs": [ { "task": "round", "arguments": ["r", "home", "far"] } ],
  "on_failure": { "policy": "retry", "retries": 2 }
}
```

- Keys, in this order: `name`, `parameters` (as in a task: `name`, `type`), `repeat` (only when the source has a
  `repeat`), `runs`, `on_failure`.
- **`repeat`** has, in this order and each only when written: `max_runs` (an integer from 1 to 1000), `max_duration` (a
  quantity in `ms`, `s` or `min`, greater than zero, as `timeout` is), `until` (a condition as in a task: the fact
  atoms, `and`, `or`, `not`, and a `compare` of a `live` or `clock` operand with a `quantity`, `text` or `time`
  operand; never a `binding`). At least one of `max_runs`, `max_duration` and an `until` of the form
  `clock_time >= T` (or `>`), alone or in an `or`, is there (decision 0041 M2, clarification 2). Without `repeat` the
  mission is one run.
- **`runs`** is a non-empty array of `{ "task", "arguments" }`: the name of a task of the document and the names of
  parameters of the mission, in the order of the task's parameters. A mission without `repeat` has exactly one.
- **`on_failure`** is always written: `{ "policy": "stop" }` (the default of the source), `{ "policy": "continue" }` or
  `{ "policy": "retry", "retries": N }` (N an integer from 1 to 100; `retries` only with `retry`).
- Counts are JSON integers, the only numbers the reader accepts. A duration is an exact decimal string, as everywhere.

### 3.1 The trigger (Mission IR 1.5)

```json
"repeat": {
  "max_duration": { "value": "180", "unit": "min" },
  "trigger": { "kind": "message", "channel": "line", "text": "TOTE READY" }
}
```

- `trigger` is written only when the source has one, **after `max_duration` and before `until`**. It says when each run starts and is
  **never a bound** (`I226`: a `repeat` still needs `max_runs`, `max_duration` or a time-of-day `until`).
- `{ "kind": "every", "period": { "value", "unit" }, "from": "HH:MM:SS" }`: `period` is a quantity in `s` or `min` (`I117` otherwise)
  of at least one second (`I205`); `from` is a time of day (`I126`) and is written only when the source has a `from`.
- `{ "kind": "message", "channel", "text" }`: `channel` is not empty (`I207`); `text` is written only when the source has a `with`, and is
  not empty or only spaces (`I207`).
- Any other kind is `I114`; a `trigger` in a document of an older schema is `I115`.

## 4. Consumer duties

The duties of Task IR apply to the tasks. The `ir_reader` also re-checks, for a mission, the rules of
[RoboLang 2.0](robolang-v2.0.md) section 3: names and parameters are unique (`I201`, `I202`); each `run` names a task of
the document, not a mission, with the right number of arguments (`I227`, the form of `E326`), each a parameter of the
mission (`I203`) of the type of the task's parameter (`I204`); a repeat has a hard bound and the counts are at most 1000
and 100 (`I226`, the form of `E325`) and positive (`I205`); the `until` obeys the kind rules (`I218` to `I223`,
`I220`, `I221`). Form errors: `I113` for the header (the schema `1.0`, `task_ir_schema_version` `1.8`, language `2.0`; or `1.1`, `1.9`, `2.1`; or `1.2`, `1.10`, `2.2`; or `1.3`, `1.11`, `2.3`; or `1.4`, `1.12`, `2.4`; or `1.5`, `1.12`, `2.5`; or `1.6`, `1.13`, `2.6`; or `1.7`, `1.14`, `2.7`; or `1.8`, `1.15`, `2.8`); `I110`
for a count that is not an integer; `I111`, `I112` for a missing or unknown key; `I114` for an unknown policy; `I117` for
a duration unit not allowed (there is no hour unit); `I120` for an empty `missions` or `runs`.

## 5. Consumers

A consumer that does not know this schema must refuse the document, not read its tasks alone and ignore the missions:
a mission is the bound and the stop that the approval names (decision 0041 M9). The ROS 2 backend, `export-goal` and
`delegate` refuse a mission (`S514`, `X607`).
