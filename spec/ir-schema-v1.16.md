# RoboLang Task IR — schema 1.16

**Schema identifier:** `robolang.task-ir`
**Schema version:** `1.16`
**Produced from:** RoboLang language version `2.9` ([specification](robolang-v2.9.md))
**Builds on:** [Task IR schema 1.15](ir-schema-v1.15.md) and the schemas below it, unchanged.
Implemented in `src/robolang/ir.py` and read back by `src/robolang/ir_reader.py`.

Schema 1.16 is schema 1.15 plus one step, `read_person`, one comparison operand, `person`, and one safety kind, `min_person_distance`
(decision [0055](decisions/0055-people-nearby.md)). It adds no condition. Everything not stated here is as in schemas 1.0 to 1.15.
Schema versions are ordered as written, not as numbers: `1.16` comes after `1.15`. Core 0.2 is unchanged.

## 1. Version

- A 2.9 source **with tasks only** produces `"ir_schema_version": "1.16"` and `"language_version": "2.9"`.
- A 2.9 source **with a mission** produces a [Mission IR 1.9](mission-ir-v1.0.md) document, which holds Task IR 1.16 tasks.
- A 1.1 to 2.8 source still produces schemas 1.0 to 1.15 and Mission IR 1.0 to 1.8, byte-identical to before.

## 2. The step `read_person`

```json
{ "kind": "read_person", "robot": "r", "sensor": "lidar", "binding": "d" }
```

| Key | Meaning |
|---|---|
| `robot` | a robot parameter (`I203`, `I204`): the robot whose surroundings are read |
| `sensor` | a sensor parameter (`I210`, `I204`) of that robot's person sensor |
| `binding` | the name the distance in `m` is bound to, a new name (`I219`); its kind in the rules of 1.5 is `person_distance` |
| `else` | optional failure handler, as in schema 1.4 |

It reads no object: a person is never named. With nobody in the sensor's range the reading is a known value larger than the range; a
sensor that is not working fails the step (`S232`, `S233`).

## 3. The operand `person`

```json
{ "kind": "compare", "left": { "kind": "person", "robot": "r", "sensor": "lidar" }, "op": ">", "right": { "kind": "quantity", "value": "5", "unit": "m" } }
```

`{ "kind": "person", "robot": NAME, "sensor": NAME }` is allowed as the **left** side of a `compare`, only in the condition of a
`wait_until` and in a mission's `until` (`I223` elsewhere, the live rule of 1.5). The right side is a quantity in `m`, `cm` or `mm`
(`I220`) or a binding of kind `person_distance`; the operator is `<`, `<=`, `>` or `>=` (`I221`).

## 4. The safety kind `min_person_distance`

```json
{ "kind": "min_person_distance", "limit": { "value": "2", "unit": "m" } }
```

An entry of `safety` with a `limit` in `m`, `cm` or `mm` (`I117`; no unit is not allowed), **at least 0.5 m** (`I239`, the rule of `E339`),
at most one (`I206`). A request the robot must declare it honours (`S003`); nothing enforces it.

## 5. Consumer duties

The duties of the earlier schemas apply. The `ir_reader` also checks, for schema 1.16, the rules of [RoboLang 2.9](robolang-v2.9.md)
section 7 on the IR, and refuses `read_person`, the `person` operand and the safety kind in an older schema (`I115`, `I114`).

## 6. Consumers

A consumer that does not know `read_person`, `person` or `min_person_distance` must refuse the task, not ignore it. `export-goal` refuses
it (`X611`); `delegate` refuses it (`people_unsupported`, `X611`); the ROS 2, G1 and Isaac OS backends refuse it (`S519`). Holding the IR
authorizes nothing (rule LE-13).
