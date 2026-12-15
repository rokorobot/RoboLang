# RoboLang Task IR — schema 1.18

**Schema identifier:** `robolang.task-ir`
**Schema version:** `1.18`
**Produced from:** RoboLang language version `2.11` ([specification](robolang-v2.11.md))
**Builds on:** [Task IR schema 1.17](ir-schema-v1.17.md) and the schemas below it, unchanged.
Implemented in `src/robolang/ir.py` and read back by `src/robolang/ir_reader.py`.

Schema 1.18 is schema 1.17 plus an optional `interrupts` array on a task and one step kind, `resume` (decision
[0057](decisions/0057-interrupts.md)). It adds no condition and no operand. Everything not stated here is as in schemas 1.0 to 1.17. Schema
versions are ordered as written, not as numbers: `1.18` comes after `1.17`. Core 0.2 is unchanged.

## 1. Version

- A 2.11 source **with tasks only** produces `"ir_schema_version": "1.18"` and `"language_version": "2.11"`.
- A 2.11 source **with a mission** produces a [Mission IR 1.11](mission-ir-v1.0.md) document, which holds Task IR 1.18 tasks.
- A 1.1 to 2.10 source still produces schemas 1.0 to 1.17 and Mission IR 1.0 to 1.10, byte-identical to before.

## 2. The `interrupts` of a task

```json
"interrupts": [
  { "condition": { "kind": "message_received", "channel": "security", "text": "STOP" },
    "steps": [ { "kind": "fail", "reason": "stopped" } ] }
]
```

| Key | Meaning |
|---|---|
| `interrupts` | optional: one to four interrupts, in the order written; absent when the source has none. Its place is after `verify` and before `steps` |
| `condition` | a condition as in a `wait_until`: any atom, `message_received`, `compare` on a live reading, combined with `not`, `and`, `or`. No `binding` (`I234`) |
| `steps` | the steps of the interrupt, as a handler's `else`; the last may be `resume` |

An empty `interrupts` array, or one with more than four entries, is `I240`. An `interrupts` key in a schema older than 1.18 is `I112`.

## 3. The step `resume`

```json
{ "kind": "resume" }
```

It has no other key. It is allowed only as the **last** step of an interrupt, never in `steps` of the task, in a branch of an `if` or a
handler, or in a `together`, and never before another step (`I240`, the rule of `E340`). A `resume` in an older schema is `I115`.

## 4. Numbering of steps

The steps of a run are numbered in this order: the task's `steps` first (depth first, as before), then the steps of the first interrupt, then
the second, and so on. A path label is `3.then.1` in the plan and `i1.2` for the second step of the first interrupt. A world check names an
interrupt's condition with the label `i1`.

## 5. Consumer duties

The duties of the earlier schemas apply. The `ir_reader` also checks, for schema 1.18, the rules of [RoboLang 2.11](robolang-v2.11.md)
section 9 on the IR: the condition and the steps of each interrupt as a wait's and a handler's, a `resume` only as an interrupt's last step,
and one to four interrupts. It reads the steps of an interrupt in their own scope: a binding made in the plan is not visible there, and one made
in an interrupt is not visible after it.

## 6. Consumers

A consumer that does not know `interrupts` or `resume` must refuse the task, not ignore it. `export-goal` refuses it (`X613`); `delegate`
refuses it (`interrupt_unsupported`, `X613`); the ROS 2, G1 and Isaac OS backends refuse it (`S521`). Holding the IR authorizes nothing
(rule LE-13).
