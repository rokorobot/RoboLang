# RoboLang Task IR — schema 1.14

**Schema identifier:** `robolang.task-ir`
**Schema version:** `1.14`
**Produced from:** RoboLang language version `2.7` ([specification](robolang-v2.7.md))
**Builds on:** [Task IR schema 1.13](ir-schema-v1.13.md) and the schemas below it, unchanged.
Implemented in `src/robolang/ir.py` and read back by `src/robolang/ir_reader.py`.

Schema 1.14 is schema 1.13 plus one key on a time literal, `day`, one operand, `date`, one reading, `date`, and one unit, `d`
(decision [0053](decisions/0053-dates-and-days.md)). Schema versions are ordered as written: `1.14` comes after `1.13`.

## 1. Version

- A 2.7 source **with tasks only** produces `"ir_schema_version": "1.14"` and `"language_version": "2.7"`.
- A 2.7 source **with a mission** produces a [Mission IR 1.7](mission-ir-v1.0.md) document, which holds Task IR 1.14 tasks.
- A 1.1 to 2.6 source still produces schemas 1.0 to 1.13 and Mission IR 1.0 to 1.6, byte-identical to before.

## 2. A day on a time

```json
{ "kind": "time", "value": "06:00:00", "day": 1 }
{ "kind": "time", "value": "09:00:00", "day": "monday" }
```

`day` is optional; no `day` is the start day (a bare `HH:MM`). It is a whole number from 0 to 366 (`tomorrow` is `1`, `+2d` is `2`) or a
weekday name `monday` to `sunday` (the first such day on or after the start day). `I236` for any other value; `I112` for a `day` in a
schema older than 1.14. A `time` operand is allowed wherever one was.

## 3. The operand `date` and the reading `date`

`{ "kind": "date", "value": "2026-12-08" }` is a calendar date (`I236` for a day that does not exist). It is allowed as the right side
of a comparison and as an operand of an expression: `date + N d` is a `binary` `+` or `-` whose right operand is a `quantity` with
unit `d`. The step `measure` with `"quantity": "date"` reads the local date (no `of`, no `using`, as `time`).

## 4. The unit `d`

A `quantity` or a duration may carry the unit `d` (one day, 24 h of elapsed time) from 1.14 on (`I117` below 1.14; `I125` for the reading `date`). A trigger `every` has
`"unit": "d"` and an optional `from_day` (the day of its `from`, as `day` above) in a mission.

## 5. Reading and the record

The reader restates the static rules of 2.7 (`E336`) as `I236`. A task read from schema 1.14 runs with the dated rules of
[simulation section 25](simulation-v1.0.md) (no `S238`; a time carries its date). Run record 1.14 adds `start_at`, `end_at` and `at`
([robolang-v2.7.md](robolang-v2.7.md) section 9).
