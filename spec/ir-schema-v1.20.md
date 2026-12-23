# RoboLang Task IR — schema 1.20

**Schema identifier:** `robolang.task-ir`
**Schema version:** `1.20`
**Produced from:** RoboLang language version `2.13` ([specification](robolang-v2.13.md))
**Builds on:** [Task IR schema 1.19](ir-schema-v1.19.md) and the schemas below it, unchanged.
Implemented in `src/robolang/ir.py` and read back by `src/robolang/ir_reader.py`.

Schema 1.20 is schema 1.19 plus an optional `version` on the step `do` and one condition kind, `approved` (decision
[0059](decisions/0059-taught-skills.md)). It adds no step and no operand. A learned check is a sensor read with `measure`, which is unchanged.
Everything not stated here is as in schemas 1.0 to 1.19. Schema versions are ordered as written, not as numbers: `1.20` comes after `1.19`.
Core 0.2 is unchanged.

## 1. Version

- A 2.13 source **with tasks only** produces `"ir_schema_version": "1.20"` and `"language_version": "2.13"`.
- A 2.13 source **with a mission** produces a [Mission IR 1.13](mission-ir-v1.0.md) document, which holds Task IR 1.20 tasks.
- A 1.1 to 2.12 source still produces schemas 1.0 to 1.19 and Mission IR 1.0 to 1.12, byte-identical to before.

## 2. The `version` of a `do`

```json
{ "kind": "do", "robot": "r", "action": "press", "target": "p", "version": 2 }
```

`version` is a whole number from 1 to 999 (`I110` if it is not a whole number, `I241` outside the range). It is in the key order after `value` and
`limit`, before `else`. A `do` with no `version` runs the **current** version of the action, and has no key. The field is in no older schema
(`I115`). The IR never holds what a version does or whether it is approved: those are the world's ([simulation section 31](simulation-v1.0.md)).

## 3. The condition `approved`

```json
{ "kind": "approved", "robot": "r", "action": "press", "version": 2 }
```

True when the world says that version `version` of the action `action` of `robot` (a `robot` parameter) is approved. It is allowed wherever a
condition is, except in a `goal`, an interrupt's `condition` and a mission's `until` (`I242`). The condition kind is in no older schema (`I115`);
`action` is a name (`I118`), `version` as above.

## 4. Consumer duties

The duties of the earlier schemas apply. The `ir_reader` also checks, for schema 1.20, the rules of [RoboLang 2.13](robolang-v2.13.md) section 9
on the IR: the robot is a robot parameter and the version is in range.

## 5. Consumers

A consumer that does not know `version` or `approved` must refuse the task, not ignore it. `export-goal` refuses it (`X615`); `delegate`
refuses it (`taught_unsupported`, `X615`); the ROS 2, G1 and Isaac OS backends refuse it (`S523`). Holding the IR authorizes nothing (rule
LE-13).
