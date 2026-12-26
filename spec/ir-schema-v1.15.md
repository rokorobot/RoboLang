# RoboLang Task IR — schema 1.15

**Schema identifier:** `robolang.task-ir`
**Schema version:** `1.15`
**Produced from:** RoboLang language version `2.8` ([specification](robolang-v2.8.md))
**Builds on:** [Task IR schema 1.14](ir-schema-v1.14.md) and the schemas below it, unchanged.
Implemented in `src/robolang/ir.py` and read back by `src/robolang/ir_reader.py`.

Schema 1.15 is schema 1.14 plus one step kind, `together` (decision [0054](decisions/0054-robots-at-the-same-time.md)). Schema versions
are ordered as written: `1.15` comes after `1.14`. Core 0.2 is unchanged.

## 1. Version

- A 2.8 source **with tasks only** produces `"ir_schema_version": "1.15"` and `"language_version": "2.8"`.
- A 2.8 source **with a mission** produces a [Mission IR 1.8](mission-ir-v1.0.md) document, which holds Task IR 1.15 tasks.
- A 1.1 to 2.7 source still produces schemas 1.0 to 1.14 and Mission IR 1.0 to 1.7, byte-identical to before.

## 2. The step `together`

```json
{
  "kind": "together",
  "branches": [
    [ { "kind": "move", "robot": "d", "target": "src" }, { "kind": "wait_for", "duration": { "value": "120", "unit": "s" } } ],
    [ { "kind": "move", "robot": "t", "target": "line" } ]
  ],
  "else": [ { "kind": "fail", "reason": "the block failed" } ]
}
```

`branches` is an array of **2 to 8** arrays of steps (`I238` otherwise), each non-empty (`I120`); a branch is read as a plan is, with the
steps of schema 1.15, and may hold an `if` (without a branch goal), a handler, a `choose` and the other steps. `else` is optional: the
failure handler of the block, run after the join when a branch failed (P5), read as any handler (`I123` for too much nesting; a
`together` counts as one level, as an `if` does). A `together` has no other key.

## 3. Meaning (the reader re-checks it)

The static rules of 2.8 are re-checked: every step of a branch names the same robot and no two branches name one robot (`I237`, from
`E337`); a `together` is not inside a branch, a branch has no goal, and two branches share an object only as a handoff (`I238`, from
`E338`); a value bound in a branch is not visible in another branch or after the block (`I218`, from `E317`); a `fail` may end a branch
(`I214`). A document that is not valid is refused, whatever versions it claims.

## 4. Order of the steps

The steps of the plan are numbered in the order of `ir.walk`: a `together` first, then each branch's steps in written order, then the
handler's. A step's path is `3.branch2.1` for the first step of the second branch of the third step. A run record lists the steps in this
order ([simulation section 26](simulation-v1.0.md)).

## 5. Reading and the record

A task read from schema 1.15 runs as a 2.8 task does. Run record 1.15 adds the key `together` ([robolang-v2.8.md](robolang-v2.8.md)
section 8).
