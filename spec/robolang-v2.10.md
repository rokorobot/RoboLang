# RoboLang 2.10: force limits

**Status:** front end, Task IR 1.17 (Mission IR 1.10 for a file with a mission), world file 1.11, the simulation (run record 1.17,
mission record 1.10), `delegate`, `export-goal`, the backends' refusals and the IR reader complete in code. The language reference and the
benchmark prompts teach 2.10 (L4 of decision 0056); the acceptance run on benchmark set 19 is the next step (L5), and until it passes the
bounds B1 to B9 2.10 is not accepted.
Decision: [0056](decisions/0056-force-limits.md) (F1 to F11, open points 1 to 4 and the clarifications of set 19, approved 2026-12-09).
Grammar: [grammar-v2.10.ebnf](grammar-v2.10.ebnf). IR: [Task IR 1.17](ir-schema-v1.17.md) and [Mission IR 1.10](mission-ir-v1.0.md).
Simulation: [section 28](simulation-v1.0.md). Everything not stated here is exactly as in [RoboLang 2.9](robolang-v2.9.md).

## 1. Version

`robolang 2.10;` selects 2.10. A file with this marker is read with the 2.9 rules and may also state a force limit for the whole task
(section 3) and a force limit on one `grasp` or one declared `do` (sections 4 and 5). A 2.9 front end rejects the marker with `E213`. Files
with no marker or with `1.1` to `2.9` are read, validated, compiled and run exactly as before, byte for byte; **in them `grasp r o with at
most 5 N;` is still a syntax error (`E202`), `5 N` an unknown unit (`E206`) and `@safety max_contact_force` an unknown safety key
(`E207`).**

**No new statement, no new reserved word, no new top-level declaration:** one unit dimension, force (`N`, `kN`); one safety key,
`max_contact_force`; one step clause, `with at most F`. `most` is recognised by its position, as in a mission's `repeat at most`, and
`max_contact_force` is a key, so a program of any version that uses either as a name still parses.

## 2. Force (F1, F2)

**Force enters RoboLang as a limit that the controller keeps, never as a value RoboLang controls or reads.** A program states the limit,
the robot declares what it can honour, and a step that stopped at the limit is a failure. RoboLang has no real-time loop and no force
sensor: it never measures a force, never enforces one and never ramps one.

- The unit is the newton. **`N`** and **`kN`** are units of the dimension *force*; `kN` is converted exactly (`0.05 kN` is `50 N`).
- A force is a limit: there is **no `force` kind** (`measure r force of o ...` is still `E217`) and no force binding.
- **A force is never compared with another dimension** (`E319`): `if m > 5 N` with `m` a mass is an error, as a distance against `kg` is.
- A force limit is above zero (`E305`).

## 3. The task limit `@safety max_contact_force` (F3)

```rob
task go(robot r, location a) {
    @safety max_contact_force 20 N;
    goal { robot_at r a; }
    plan { move r to a; }
}
```

`@safety max_contact_force F;` asks that the contact force of every robot of the task stays at or below `F`. `F` is in `N` or `kN` and is
above zero (`E305`); a unit is required (`E206`); a task has at most one (`E306`). "Below 20 newtons" is the limit `20 N`.

**It is a request, never enforced** (F3, LE-13). It is checked as a region limit is (0039): **every robot that acts in the task** (a `move`,
`grasp`, `place` or `do` on any path, handlers included) **must declare `"honours": ["max_contact_force"]`** in the world, otherwise the run
fails before it starts with **`S003`**, and the check says nothing about whether the robot keeps the limit. The controller keeps it. A run that
passes the check is recorded as `checked_against_world_not_enforced`. The request does not make a program safe near a person or a part, and it
is never the only protection (the force limits of ISO 10218 and ISO/TS 15066 stay the integrator's job).

## 4. The grip limit `grasp r o with at most F` (F4)

```rob
grasp r fruit with at most 5 N;
grasp r fruit with at most 5 N else { fail "cannot hold it gently"; }
```

`grasp r o with at most F;` asks that the grip force is at most `F`. The clause **comes before an `else` handler**. Two things can follow:

- **Before the run (a refusal):** the robot's profile gives its grip force range, `grip_force` `min` to `max`. A limit **below `min`**, or a
  robot with a gripper that **declares no range**, fails before anything moves with **`S014`**. A limit **above `max`** is not refused: every
  grip the robot can make is within it. A robot with no gripper is `S211` at the grasp, as without a limit.
- **In the run (a failure):** the object may have a hidden `grip_needed`. A grasp **fails with `S274`** when `grip_needed` is above the limit
  (or above the robot's `max`, when a limit is given), and **nothing is carried**: a slipped object is never carried as if held. Exactly at
  the limit holds. An object with no `grip_needed` is grasped.

## 5. The press limit `do r ACTION o with at most F` (F5)

```rob
do r press part with at most 40 N;
```

A declared action (1.8) may take a force limit: `do r ACTION o with at most F;` (after its value, if it has one, and before an `else`
handler). **The robot's profile declares which of its actions take
one** (`"force_limit": true` on the action in the world file, shown as `press (on an object, leaves it seated, takes a force limit)`). A limit
on an action that does not take one fails before anything moves with **`S015`**.

In the run the object may have a hidden `press_force_needed`. **At or below the limit the action reaches its state** (`seated`); **above it the
action stops at its limit and fails with `S275`**, the state is not reached and the step is not a success. A part that did not seat is never
reported as done. An object with no `press_force_needed` reaches its state.

## 6. Checks before the run, and what an `else` handles

The checks before anything moves are made in this order: **`S003`** (a contact limit the robot does not honour, section 3), then **`S014`**
(grip limits, in step order), then **`S015`** (limits on actions), then the checks of the declared actions (`S006` to `S009`) and of the
other features. **A refusal is never handled by an `else`**: `S003`, `S014` and `S015` fail the run before any step. **`S274` and `S275` are
run-time failures and an `else` handles them**: `grasp r p with at most 6 N else { send ...; fail }` runs its handler when the grip cannot hold
`p`. A robot that a `choose` binds is checked when its step runs, with the same codes.

## 7. The world: world file 1.11 (F7)

A robot may give **`grip_force`**: `{ "min": { "value": "2", "unit": "N" }, "max": { "value": "20", "unit": "N" } }` (`N` or `kN`, `min` not
above `max`). A robot's `honours` may list **`max_contact_force`**. A declared action may say **`"force_limit": true`**. An object may give
the hidden forces **`grip_needed`** and **`press_force_needed`** (`{ "value": "4", "unit": "N" }`). **The world shown to the model lists the robot's
grip range, what it honours and which of its actions take a force limit, and never an object's hidden forces**, as the property values of objects
are never shown (0036). Only paths decide a program (set 19). Nothing is measured: the forces are conditions of the simulated world.

## 8. What 2.10 cannot say (F6, F10)

Decline each as inexpressible:

- **a force reading**, "tell me the force it took", "if the force was above 30 N" (**G-FORCEREAD**: a `force` kind needs a force/torque sensor);
- **a force profile over time**, "ramp up to 40 N over 10 seconds", **compliance and impedance** (G-FORCEREAD): a ramp is not a limit;
- **a slip reaction**, "grip harder if it slips", and **"squeeze until it gives"** (**G-INTERRUPT**): a reading and a reaction inside a step;
- **a limit on one body part of a person**, "be gentle with her left arm" (**G-PERSON**): a person is not an entity and a body part is not an object.

Do not drop the limit: a request that states a force is never a plain `grasp`, a plain `do` or a plain `move`, a unit the request does not
state is never invented, and a `with at most` or `max_contact_force` is never added when the request states no force (a weight in
kilograms is a mass, not a force).

## 9. Static rules (`validate`)

1. In a file below 2.10, `with at most` after a `grasp` or a `do` is `E202`, `N` and `kN` are `E206` and `@safety max_contact_force` is `E207`.
2. `with at most F` is allowed after `grasp r o` and after `do r ACTION o [to V]` and nowhere else; it needs `at` and `most` after `with`
   (`E201`) and a force in `N` or `kN` (`E206`), above zero (`E305`).
3. `@safety max_contact_force F;` has a force in `N` or `kN` (`E206`), above zero (`E305`), at most once (`E306`).
4. A force is compared only with a force (`E319`), and no force kind exists (`E217`).

## 10. Task IR and Mission IR

A 2.10 file compiles to **Task IR 1.17** ([ir-schema-v1.17.md](ir-schema-v1.17.md)) with `language_version` `2.10`: an optional `limit` on the
steps `grasp` and `do`, and one safety kind, `max_contact_force`. A file with a mission compiles to **Mission IR 1.10**, which holds Task IR
1.17 tasks ([mission-ir-v1.0.md](mission-ir-v1.0.md)). The reader re-validates both in full ([ir-reader-v0.1.md](ir-reader-v0.1.md)).

## 11. Core, backends and delegation (F8)

Core is unchanged. **No backend keeps a force**, so `delegate`, `export-goal` and the ROS 2, G1 and Isaac OS backends refuse a task that has a
force limit:

- `delegate`: the reason `force_unsupported` for a library task (checked first of all, before `no_goal`), and **`X612`** (exit 6) for a task of
  the AI; `export-goal`: `X612`;
- the ROS 2 / Gazebo, G1 and Isaac OS backends: **`S520`**, before any motion and **before any other refusal** (a binding, a robot of another
  site, a `measure`, a `place`) that could reject the task for another reason.

## 12. Safety (F9)

**Hazard H35** ([safety case](../docs/safety-case-draft.md)): a force limit is trusted but the controller does not keep it (a sensor drifts, or
a limit is too high for a person). Controls: a limit is a request checked against what the robot declares it honours (`S003`, `S014`, `S015`); a
step that stopped at its limit fails (`S274`, `S275`) and never reports success; RoboLang is **never the only protection** (LE-13); the safety
case keeps the force limits of ISO 10218 and ISO/TS 15066 as the integrator's job; 2.10 is **simulation only** (F8).

## 13. Diagnostics

| Code | Stage | Meaning |
|---|---|---|
| `E201` | syntax | (existing) `with` not followed by `at most` |
| `E202` | syntax | (existing) `with at most` in a file below 2.10 |
| `E206` | syntax | (existing) a force with no unit or in another unit; `N` and `kN` in a file below 2.10 |
| `E207` | syntax | (existing) `@safety max_contact_force` in a file below 2.10 |
| `E217` | syntax | (existing) a `force` kind: there is none |
| `E305` | static | (existing) a force limit of zero |
| `E306` | static | (existing) a second `max_contact_force` |
| `E319` | static | (existing) a force compared with another dimension |
| **`S003`** | authorization | (reused) a robot that acts does not declare that it honours `max_contact_force` |
| **`S014`** | authorization | **new:** a grip limit below the robot's smallest grip force, or a gripper with no declared range |
| **`S015`** | authorization | **new:** a force limit on a `do` whose action does not take one |
| **`S274`** | step | **new:** the grip cannot hold the object within the limit (`grip_needed` above it): nothing is held |
| **`S275`** | step | **new:** the action stopped at its limit (`press_force_needed` above it): the state is not reached |
| `S262` | step | (existing) the `fail` of a handler that took a stop |
| **`S520`** | backends | **new:** ROS 2, G1 and Isaac OS refuse a force limit before any motion |
| **`X612`** | delegate, export-goal | **new:** the task has a force limit; refused before anything is sent (exit 6) |
| `I205`, `I206`, `I117`, `I112`, `I114`, `I115` | IR reader | (existing) the forms of `E305`, `E306`, `E206` and a `limit` or safety kind in an older schema |

`E213` lists `1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7, 2.8, 2.9 and 2.10`.

## 14. Economy (B7)

0 statements, 0 kinds, 1 safety key (`max_contact_force`), 1 step clause (`with at most F`), 1 unit dimension (`N`, `kN`), 0 reserved words,
world fields `grip_force`, `grip_needed` and `press_force_needed`, one `honours` entry and one action flag (`force_limit`), and four new
diagnostic codes (`S014`, `S015`, `S274`, `S275`; `E305`, `E306`, `E319` and `S003` are reused). The refusal codes `S520` and `X612` belong
to the backends and to `delegate`.

## 15. Compatibility

Nothing changes for 1.1 to 2.9 files, their IR, their run records or their world files. World files 1.0 to 1.10 serve a 2.10 task as before;
a robot in them honours no contact limit (`S003`) and declares no grip range (`S014`), and an action in them takes no force limit (`S015`).
World file 1.11 is 1.10 plus `grip_force`, `max_contact_force` in `honours`, `force_limit` on an action and the two hidden forces of an
object, and nothing else.
