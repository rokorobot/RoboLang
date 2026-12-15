# RoboLang Task IR — schema 1.19

**Schema identifier:** `robolang.task-ir`
**Schema version:** `1.19`
**Produced from:** RoboLang language version `2.12` ([specification](robolang-v2.12.md))
**Builds on:** [Task IR schema 1.18](ir-schema-v1.18.md) and the schemas below it, unchanged.
Implemented in `src/robolang/ir.py` and read back by `src/robolang/ir_reader.py`.

Schema 1.19 is schema 1.18 plus one step kind, `read_forecast` (decision [0058](decisions/0058-charge-forecasts.md)). It adds no condition and no
operand: a forecast is read into a binding and used as any binding of kind `charge` or `elapsed`. Everything not stated here is as in schemas
1.0 to 1.18. Schema versions are ordered as written, not as numbers: `1.19` comes after `1.18`. Core 0.2 is unchanged.

## 1. Version

- A 2.12 source **with tasks only** produces `"ir_schema_version": "1.19"` and `"language_version": "2.12"`.
- A 2.12 source **with a mission** produces a [Mission IR 1.12](mission-ir-v1.0.md) document, which holds Task IR 1.19 tasks.
- A 1.1 to 2.11 source still produces schemas 1.0 to 1.18 and Mission IR 1.0 to 1.11, byte-identical to before.

## 2. The step `read_forecast`

```json
{ "kind": "read_forecast", "robot": "r", "reading": "charge_needed", "to": "g", "via": ["a", "b"], "binding": "need" }
{ "kind": "read_forecast", "robot": "r", "reading": "runtime_left", "binding": "left" }
```

| Key | Meaning |
|---|---|
| `robot` | the robot whose controller reports the forecast: a `robot` parameter |
| `reading` | `charge_needed` or `runtime_left` (`I125` for any other word) |
| `to` | **only** for `charge_needed` (`I111` when missing, `I112` for `runtime_left`): the location the drive ends at, a `location` parameter |
| `via` | **only** for `charge_needed`: the stops in order, an array of `location` parameters, possibly empty (the direct route) |
| `binding` | a new name: kind `charge` (`%`) for `charge_needed`, kind `elapsed` for `runtime_left`, with an uncertainty |
| `else` | optional: the failure handler, as any reading |

The key order is `kind`, `robot`, `reading`, `to`, `via`, `binding`, `else`. The step is in no older schema (`I115`). A `read_forecast` is an
acting step like `read_charge`: it takes a place in the numbering of steps and may be handled.

## 3. Meaning

The reading is the charge a drive from where the robot is when the step runs, through `via` in order, to `to` will use, or the time the robot can
still run, **as the robot's controller reports it**. A robot with no forecast, or a route the forecast does not cover, gives no reading: `S239` in the
run, or `S012` before it when no handler can recover. The values are the world's ([simulation section 30](simulation-v1.0.md)); the IR never holds one.

## 4. Consumer duties

The duties of the earlier schemas apply. The `ir_reader` also checks, for schema 1.19, the rules of [RoboLang 2.12](robolang-v2.12.md) section 9 on
the IR: the robot, `to` and each `via` stop are parameters of their types, the binding is new and has the kind named in section 2.

## 5. Consumers

A consumer that does not know `read_forecast` must refuse the task, not ignore it. `export-goal` refuses it (`X614`); `delegate` refuses it
(`forecast_unsupported`, `X614`); the ROS 2, G1 and Isaac OS backends refuse it (`S522`). Holding the IR authorizes nothing (rule LE-13).
