# RoboLang Task IR — schema 1.17

**Schema identifier:** `robolang.task-ir`
**Schema version:** `1.17`
**Produced from:** RoboLang language version `2.10` ([specification](robolang-v2.10.md))
**Builds on:** [Task IR schema 1.16](ir-schema-v1.16.md) and the schemas below it, unchanged.
Implemented in `src/robolang/ir.py` and read back by `src/robolang/ir_reader.py`.

Schema 1.17 is schema 1.16 plus an optional `limit` on the steps `grasp` and `do`, and one safety kind, `max_contact_force`
(decision [0056](decisions/0056-force-limits.md)). It adds no step kind, no condition and no operand. Everything not stated here is as in
schemas 1.0 to 1.16. Schema versions are ordered as written, not as numbers: `1.17` comes after `1.16`. Core 0.2 is unchanged.

## 1. Version

- A 2.10 source **with tasks only** produces `"ir_schema_version": "1.17"` and `"language_version": "2.10"`.
- A 2.10 source **with a mission** produces a [Mission IR 1.10](mission-ir-v1.0.md) document, which holds Task IR 1.17 tasks.
- A 1.1 to 2.9 source still produces schemas 1.0 to 1.16 and Mission IR 1.0 to 1.9, byte-identical to before.

## 2. The `limit` of a step

```json
{ "kind": "grasp", "robot": "r", "object": "fruit", "limit": { "value": "5", "unit": "N" } }
{ "kind": "do", "robot": "r", "action": "press", "target": "part", "limit": { "value": "0.05", "unit": "kN" } }
```

| Key | Meaning |
|---|---|
| `limit` | optional: the most force the step may use, `{ "value": DECIMAL, "unit": "N" or "kN" }`, as written (`I117` for another unit), above zero (`I205`) |

The key is absent when the source gives no `with at most`. Its place is after `object` (`grasp`) and after `target` and `value` (`do`), before
`else`. A `limit` in an older schema is `I115`. A force is converted exactly to newtons when it is used (1 kN = 1000 N).

## 3. The safety kind `max_contact_force`

```json
{ "kind": "max_contact_force", "limit": { "value": "20", "unit": "N" } }
```

An entry of `safety` with a `limit` in `N` or `kN` (`I117`; no unit is not allowed), above zero (`I205`), at most one (`I206`). A request the robot
must declare it honours (`S003`); nothing enforces it.

## 4. Consumer duties

The duties of the earlier schemas apply. The `ir_reader` also checks, for schema 1.17, the rules of [RoboLang 2.10](robolang-v2.10.md)
section 9 on the IR, and refuses a `limit` and the safety kind in an older schema (`I115`, `I114`). A force operand is allowed in a
comparison only to be refused as another dimension (the rule of `E319`).

## 5. Consumers

A consumer that does not know the `limit` of a step or `max_contact_force` must refuse the task, not ignore it. `export-goal` refuses it
(`X612`); `delegate` refuses it (`force_unsupported`, `X612`); the ROS 2, G1 and Isaac OS backends refuse it (`S520`). Holding the IR
authorizes nothing (rule LE-13).
