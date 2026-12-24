# RoboLang 2.13: taught skills and learned checks

**Status:** front end, Task IR 1.20 (Mission IR 1.13 for a file with a mission), world file 1.14, the simulation (run record 1.20, mission
record 1.13), `delegate`, `export-goal`, the backends' refusals and the IR reader complete in code (step L4 of iteration I17, build). The
language reference and the benchmark prompts teach 2.13 in the next commit of L4; the acceptance run on benchmark set 22 is the next step (L5),
and until it passes the bounds B1 to B9 2.13 is not accepted.
Decision: [0059](decisions/0059-taught-skills.md) (T1 to T13 and open points 1 to 4, approved 2026-12-23).
Grammar: [grammar-v2.13.ebnf](grammar-v2.13.ebnf). IR: [Task IR 1.20](ir-schema-v1.20.md) and [Mission IR 1.13](mission-ir-v1.0.md).
Simulation: [section 31](simulation-v1.0.md). Everything not stated here is exactly as in [RoboLang 2.12](robolang-v2.12.md).

## 1. Version

`robolang 2.13;` selects 2.13. A file with this marker is read with the 2.12 rules and may also name **a version of a skill** on a `do` and
ask **whether a version is approved** (sections 2 and 3). A 2.12 front end rejects the marker with `E213`. Files with no marker or with `1.1`
to `2.12` are read, validated, compiled and run exactly as before, byte for byte.

**Two reserved words, no new statement, no new kind, no new unit: `version` and `approved` are reserved from 2.13 on.** A 2.12 file may still
use either as a name, and in a 2.12 file the clause and the condition are errors (`E202` for `do ... version N`, `E204` for `approved`).

What a robot was taught stays **outside the program**, in the robot's own skill store and perception software. RoboLang reads it and checks
it. It never teaches, approves or changes it (section 8).

## 2. Naming a version: `do r ACTION TARGET version N;` (T1, T3)

```rob
robolang 2.13;

task press_last_nights(robot r, object p) {
    goal { in_state p "seated"; }
    plan { do r press p version 2; }
}
```

A taught skill is **a declared action** (0040 A11): it keeps the rules of 1.8 (one target, the result checked in `goal` with `in_state`, a
request and never a claim) and the world lists its **versions** (section 5). `do r press p version 2;` runs version 2. `do r press p;` runs the
**current** version, as before. The clause follows the value and precedes `with at most F` and the failure handler:
`do r set fryer to 175 degC version 2 with at most 20 N else { ... }`.

- **Write `version` only when the request names or describes one** ("the version taught last night", "the new one", "version 2"): pick the number
  from the world list, as a place is picked by name. A request that names none (a plain "press part_1", "the version you use now") has no
  `version`, even when the world lists several.
- A version the world does not list for that robot's action is **`S016`**, reported by `validate --world` and by the simulator before anything
  moves. A robot's action with no versions listed has none that can be named.
- The number is a whole number from 1 to 999 (`E341`).

## 3. Asking whether a version is approved: `approved r ACTION version N` (T4)

```rob
robolang 2.13;

task press_new(robot r, object p) {
    goal { in_state p "seated"; }
    plan {
        if approved r press version 2 { do r press p version 2; } else { fail "version 2 of press is not approved"; }
    }
}
```

**Only an approved version runs.** `approved r ACTION version N` is a condition, read from the world as `robot_ready` is: it can stand in an
`if`, a `wait until`, a `pre` and a choice's `where` (`choose robot t from (a, b) where approved t press version 2 ...`), alone or combined with
`and`, `or` and `not`. It is not allowed in a `goal`, an `interrupt when` or a mission's `until` (`E342`). A version the world does not list is
not known to be approved or not: the condition is unknown and fails closed (`S261` in an `if`, a timeout in a `wait until`).

- **A `do` of a version that is not approved fails when it is reached** with **`S278`**, and nothing happens, as for any failed `do`. This holds
  for a `do` with a `version` and for a `do` with none, whose version is the current one.
- **Approval is a fact in the world**, and scheduled events change it in both directions (section 5): a person approves a version in the skill
  store, or withdraws it. **The program never approves.** "Wait until lead has approved it" is `wait until approved ... timeout ...`, the
  request's timeout and failure; "do not use the new version until I have approved it" (0059 open point 3) is a plain `do`, which runs the
  current version now, with no wait.

## 4. Learned checks (T5)

A learned check is **a sensor the robot was taught**: no syntax. The world lists what it learned on and the labels it reports, and it is read
with `measure r label of x using s as l;` and compared with `==` and `!=` (2.2):

```rob
robolang 2.13;

task shelf_3_is_usual(robot r, location aisle, object shelf, sensor check) {
    goal { robot_at r aisle; }
    plan {
        move r to aisle;
        measure r label of shelf using check as l;
        if l == "unusual" { communicate r to "stock" with "shelf_3 is not as usual"; }
    }
}
```

- A learned sensor reports a label **only for the things it learned on**. Any other object gives no reading and the step fails with **`S239`**
  (the code of an unknown charge and of a forecast that cannot be given); a task whose plan reads it with no handler and no fallback is refused
  **before anything moves** with `S012`. A sensor that is not available fails as any sensor does (`S232`).
- **A learned check is read as a label, never replaced by a count or by a number the request does not state.** "Tell me if the count differs
  from the usual" with a learned check is the label (`usual`, `unusual`); with no learned check in the world and no number in the request it is
  a usual number the language does not have (section 8).

## 5. The world: file 1.14 (T2, T4, T5, T6)

`"world_schema_version": "1.14"` is 1.13 plus:

- **On a declared action** (a robot's `actions`): `"taught_by"` (`demonstration`, `teleoperation` or `program`), `"versions": [ { "number",
  "taught", "approved" } ]` and `"current"`. `taught` is a local date or date and time (`2026-11-30`, `2026-12-22 21:40`). `versions` and
  `current` go together; **`current` is one of the numbers listed and is always approved** (`E520`). An action with none of them is built in,
  and runs as before.
- **On a sensor**: `"learned": { "on": [ids], "from": DATE, "to": DATE, "labels": [ ... ] }` (`to` may be left out): the objects or locations it
  learned on (`E505`), when, and the labels it reports. It must measure `label` and every label the world gives a thing it learned on is one of
  the labels it reports (`E521`).
- **A scheduled event** `{ "at": T, "approval": { "robot", "action", "version", "approved": true|false } }` in `events`: from `at` on, the version
  is approved or its approval is withdrawn. It names a listed version of the robot's action and never withdraws the current one (`E520`).

**The world list shows what is taught (T6)**: a taught action shows `taught by demonstration; versions: 1 taught 2026-11-30, approved; 2 taught
2026-12-22 21:40, approved; current 1`, and a learned sensor `learned on: shelf_3, shelf_4 (2026-12-16 to 2026-12-22); reports label: usual,
unusual`. **Never shown:** what a version does, the label a learned sensor reports now, and every scheduled change of approval.
A 1.13 world behaves exactly as before.

## 6. Missions and `together` (T8)

Nothing new: a version or an `approved` condition is a step or a condition in a task, in every run of a mission and in any branch of a
`together`.

## 7. Core, backends and delegation (T9)

Core is unchanged. `delegate`, `export-goal` and the ROS 2, G1 and Isaac OS backends refuse a task with a `version` or an `approved` condition,
**before any other check** (the lesson of 2.8):

- `delegate`: the reason `taught_unsupported` for a library task (first of all), and **`X615`** (exit 6) for a task of the AI; `export-goal`: `X615`;
- the ROS 2 / Gazebo, G1 and Isaac OS backends: **`S523`**, before any motion and before any other refusal.

A learned sensor is a sensor: the backends that read labels read it. 2.13 is **simulation only** for versions.

## 8. Not in 2.13 (T7, T11)

- **Teaching or correcting a skill during a run** (a demonstration, a video, the day's takeovers): `inexpressible` (G-LEARN);
- **copying a skill to another robot** ("let the other two use it too"): `inexpressible` (G-LEARN);
- **a macro**, a list of steps kept under a name for later (`x03_teach_restock`, 0040 A10): `inexpressible` (G-LEARN);
- **a learned value** that the program compares ("the usual count"): the label of a learned check is the comparison;
- **asking which robots can do a skill** as a question to answer.

A version the world does not list, a learned check on an object it did not learn, or one that is not available, with no fallback the request
names, is `infeasible`. Learning a number now is G-LEARN (T12 designs it: a request to the robot's software whose new version is unapproved).

## 9. Static rules (`validate`)

`E341` for a version that is not a whole number from 1 to 999; `E342` for `approved` in a goal, an interrupt or a mission's `until`; `E304`
when the robot of `do` or `approved` is not a robot; `E201`/`E202`/`E204` in a file below 2.13. With a world (`validate --world`): `S016` for a
version the world does not list, and `S012` for a read of a learned sensor that did not learn the object, with no fallback.

## 10. Task IR and Mission IR

A 2.13 file compiles to **Task IR 1.20** ([ir-schema-v1.20.md](ir-schema-v1.20.md)) with `language_version` `2.13`: an optional `version` on the
step `do` and the condition `approved`. A file with a mission compiles to **Mission IR 1.13**, which holds Task IR 1.20 tasks. The reader
re-validates both in full ([ir-reader-v0.1.md](ir-reader-v0.1.md)). The acts of a run record the **version each `do` ran** (run record 1.20).

## 11. Safety (T10)

**Hazard H38** ([safety case](../docs/safety-case-draft.md)): a taught skill or a learned check is trusted as verified. A taught skill is
checked like any `do`: its result in `goal`, never assumed. Approval is a person's decision, which RoboLang reads and never makes. A learned
check is an estimate, like any sensor: a missed `unusual` is not RoboLang's to catch. RoboLang is **never the only protection** (LE-13);
2.13 is **simulation only** for versions.

## 12. Diagnostics

| Code | Stage | Meaning |
|---|---|---|
| `E202`, `E204` | syntax | (existing) `version` or `approved` in a file below 2.13 |
| **`E341`** | static | **new:** a version is not a whole number from 1 to 999 |
| **`E342`** | static | **new:** `approved` in a goal, an `interrupt when` or a mission's `until` |
| **`I241`**, **`I242`** | IR reader | **new:** the reader's `E341` and `E342` |
| **`E520`** | world file | **new:** the versions of an action (twice, no current, current not listed or not approved) or an approval event for an unlisted version, or one that withdraws the current |
| **`E521`** | world file | **new:** a learned sensor that does not measure `label`, or a label it does not report |
| **`S016`** | authorization | **new:** a `do` names a version the world does not list for that robot's action |
| **`S278`** | step | **new:** a `do` of a version that is not approved |
| `S239` | step | (reused) a learned sensor has no reading for an object it did not learn |
| `S012` | authorization | (reused) a read of such an object with no fallback |
| `S261` | step | (reused) the condition is unknown (a version the world does not list) |
| **`S523`** | backends | **new:** ROS 2, G1 and Isaac OS refuse a version or `approved` before any motion |
| **`X615`** | delegate, export-goal | **new:** the task has a version or an `approved` condition; refused before anything is sent (exit 6) |

`E213` lists `1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7, 2.8, 2.9, 2.10, 2.11, 2.12 and 2.13`.

## 13. Economy (B7)

0 statements, 1 clause (`version N` on `do`), 1 condition (`approved`), 0 kinds, 0 units, 2 reserved words (`version`, `approved`), 2 world
fields (`versions` with `current` and `taught_by` on an action, `learned` on a sensor) and one event shape (`approval`), and 7 new diagnostic
codes: the static `S016`, the run-time `S278`, the refusals `S523` and `X615`, `E341` and `E342` (and `I241`, `I242` for the reader), and the
world file's `E520` and `E521` (`S012`, `S239`, `S261`, `E505` are reused).

## 14. Compatibility

Nothing changes for 1.1 to 2.12 files, their IR, their run records or their world files. World files 1.0 to 1.13 serve a 2.13 task as before: an
action with no versions lists none that can be named (`S016`), and a sensor is not learned. World file 1.14 is 1.13 plus the fields of section 5,
and nothing else.
