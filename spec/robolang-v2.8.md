# RoboLang 2.8: robots acting at the same time

**Status:** front end, Task IR 1.15 (Mission IR 1.8 for a file with a mission), the simulation (run record 1.15, mission record 1.8), the
refusals of `delegate`, `export-goal` and the backends, and the IR reader complete in code. Taught in the language reference and the
benchmark prompts at the second L4 commit; the acceptance run on benchmark set 17 is the next step (L5), and until it meets the bounds
2.8 is not accepted.
Decision: [0054](decisions/0054-robots-at-the-same-time.md) (P1 to P12, the clarification of P3 and the 11 clarifications, approved
2026-12-07). Grammar: [grammar-v2.8.ebnf](grammar-v2.8.ebnf). IR: [Task IR 1.15](ir-schema-v1.15.md) and [Mission IR 1.8](mission-ir-v1.0.md).
Simulation: [section 26](simulation-v1.0.md). Everything not stated here is exactly as in [RoboLang 2.7](robolang-v2.7.md).

## 1. Version

`robolang 2.8;` selects 2.8. A file with this marker is read with the 2.7 rules plus the block `together`. A 2.7 front end rejects the
marker with `E213`. Files with no marker or with `1.1` to `2.7` are read, validated, compiled and run exactly as before, byte for byte;
**in them `together` is what it was**: an unknown statement (`E203`), and still a legal name.

**One new block form, no new statement word, no reserved word, no new field in the world file, three new codes** (`E337`, `E338`, `S263`),
plus one refusal code each for `export-goal` (`X610`) and the backends (`S518`) and one `delegate` reason (`together_unsupported`).
Core and goals are unchanged.

## 2. The block (P1, P5)

```rob
robolang 2.8;

task feed_line(robot d, robot t, object tote, location src, location handoff, location bay, location line) {
    goal { object_at tote handoff; robot_at t line; }
    plan {
        together {
            move d to src; grasp d tote; move d to handoff; place d tote at handoff;
        } and {
            move t to bay; move t to line;
        }
    }
}
```

`together { STEPS } and { STEPS } [and { STEPS }]` runs **2 to 8 branches at the same time**. It stands wherever a step stands, in the plan,
in a branch of an `if`, in a handler and in a mission's task. An optional `else { ... }` after the last branch is the failure handler of
the block, as for any step. `together` is recognised by its **position** (a statement that begins with it) and is **not reserved**. The
block ends when every branch has ended (the **join**), and the plan goes on. A branch has at least one statement and no `goal` block.

## 3. One robot per branch (P2)

Every step of a branch that names a robot names **the same robot**, and no two branches name the same robot (`E337`). A step names a
robot if it is a `move`, `grasp`, `place`, `inspect`, `measure`, `do` or `communicate`. A branch with no robot step, only a wait or a
`let`, is allowed. A `communicate r ...` names its robot `r`, and that robot is no other branch's: "have tugger_b tell channel lead
'halfway' after exactly one minute" is a branch of `tugger_b`, with a `wait for` and the message.

## 4. Shared objects and the handoff (P3)

Two or more branches may `grasp` or `place` the same object **only as a handoff**: in every branch except the first, in written order,
that touches the object, the first touch must come after a `wait until object_at OBJECT PLACE ...` of that branch, a statement of the
branch's own list. Any other sharing is `E338`. At run time a `grasp` of an object that another branch is holding fails with `S263` and
stops the block. Locations may be shared freely. Conditions read the one shared world, live, so a branch can wait for what another did:

```rob
together {
    move a to inbound; grasp a tote; move a to handoff; wait for 120 s; place a tote at handoff;
} and {
    move b to handoff;
    wait until object_at tote handoff timeout 300 s else { fail "the tote did not come"; }
    grasp b tote; move b to cart; place b tote at cart;
}
```

## 5. Time (P4)

All branches start at the instant the block starts: in simulation the skew is 0, and the record shows each branch's start. **Only
waits take time** (clarification 1; a `move`, `grasp` and `place` take none), so robots differ in time only where they wait or are
waited for. At one instant the branches take their steps in written order. The end of the block is the latest end of a branch.

## 6. Failure (P5)

A branch whose step fails with no handler of its own fails the block. The other branches **stop at their next step boundary**: a step that
has started is never cut, so a `wait for` in progress finishes, and a `wait until` in progress runs to its condition or its timeout. A
branch later in written order never starts if another failed at the block's first instant. The block fails with the code of the step
that failed first and its handler, if it has one, runs after the join. The record shows which branch failed, at which step, and where
each other branch stopped.

## 7. Values, goals, missions (P6 to P8)

A value bound in a branch (`measure`, `choose`, `let`) is **local to it**: another branch and the steps after the block cannot use it
(`E317`). A name is still bound once in a task. The task's goal is checked after the block, as always; a `goal` block inside a branch is
`E338` (P7). A task with `together` may run in a mission; branches may wait for a time or a message, read a value, choose or compute (P8).

## 8. The record

Run record 1.15 and mission record 1.8. The steps of a block are in `steps` after the block itself, each with its path (`1.branch2.3`).
The new key `together` has one entry per block reached, with its start, its join, the branch that failed and, for each branch, its robot,
start, end, outcome (`completed`, `failed`, `stopped`), `failed_at`, `stopped_before` and its `timeline`: each step it started with its
start time ([simulation section 26.6](simulation-v1.0.md)). Records of older sources are byte-identical to before.

## 9. Static rules (`validate`)

1. A branch names one robot; no two branches name one robot (`E337`).
2. 2 to 8 branches (`E201` for one, `E338` for more than 8); no `together` inside a branch; no `goal` inside a branch (`E338`).
3. Two branches share an object only as a handoff (`E338`).
4. A value bound in a branch is local to it (`E317`).
5. In a file below 2.8 `together` is an unknown statement (`E203`).

## 10. Core, `delegate`, `export-goal` and the backends (P9)

**Core 0.2 is unchanged.** `delegate` and `export-goal` **refuse** a task with `together`: sending two robots two goals that must start
together needs a start barrier, which Core does not have. `export-goal` and a `delegate` of a task of the AI's file stop with **`X610`**
(exit 6); a library task with a `together` is `together_unsupported`. The ROS 2 / Gazebo, Unitree G1 and Isaac OS backends refuse a task
with `together` with **`S518`**, before any motion. 2.8 is simulation only.

## 11. What 2.8 cannot say (P11)

Declined as `inexpressible`: two robots holding one object (**G-JOINT**); a start tolerance (**G-SYNC**); "whenever one stops, the other
stops too" and a failure that stops some branches and not others (**G-INTERRUPT**); a nested `together`; and everything 2.7 declined. A
request that no world can meet is `infeasible` (one robot in two branches, a handoff that is never met, a robot that cannot do its
step, a deadline the plan cannot meet).

## 12. Safety (P10)

**H33: two robots moving at the same time in a shared space collide, or hand over at the wrong moment.** Controls: region limits (1.7)
stay per robot; the controller's envelope, not RoboLang, keeps robots apart (LE-13); a branch names one robot and branches share an object
only as a handoff (`E337`, `E338`, `S263`); a failure stops the other branches (P5); `together` is simulation only (P9). See
[safety-case-draft.md](../docs/safety-case-draft.md).

## 13. Readings the build fixes

0054 and its approved points decide the behaviour; these are the places where the build had to fix a detail they do not state (each is
tested in `tests/test_lang28.py`):

1. **At one instant, passes.** "Steps at one instant in written order" is read as: each branch takes its steps in written order until it
   waits or ends, and the branches go round again while any can go on, so a branch that waits for another's result goes on at the
   instant the other made it true (the model of `tests/together_model.py` does the same).
2. **A wait that ends after the block is stopping.** A `wait until` that times out after another branch failed stops its branch (its handler
   does not run); the step is recorded `failed` and the branch `stopped`.
3. **One robot, two parameters.** Two parameters bound to one robot by the world put one robot in two branches: the block fails with `S263`
   before any branch starts (the static rule `E337` cannot see it).
4. **A handoff wait is a top-level statement of the branch.** The `wait until object_at OBJECT PLACE` that licenses a later touch is a
   statement of the branch's own list (not inside an `if`), alone or inside an `and`, written before the statement that first touches the
   object (clarification of P3, "comes after").
5. **A cancel in a branch** stops the other branches at their next step boundary and the run ends `CANCELLED`.
6. **`S263` is the one run-time code**: a grasp of an object another branch holds, and one robot in two branches.
7. **Bindings.** A name is bound once in a task, so a name bound in a branch cannot be bound again in another.

## 14. Diagnostics

| Code | Kind | Meaning |
|---|---|---|
| `E203` | syntax | (existing) `together` in a file below 2.8 |
| `E201` | syntax | (existing) a `together` with one branch |
| `E208`, `E216`, `E313`, `E316` | static | (existing) an empty branch, nesting too deep, a misplaced `fail`, a `wait until` with no handler |
| **`E337`** | static | A branch names more than one robot, or two branches name one robot (P2) |
| **`E338`** | static | A `together` with more than 8 branches, inside another one, with a goal in a branch, or two branches sharing an object that is not a handoff (P1, P3, P7, P11) |
| **`S263`** | step | A `grasp` of an object another branch holds, or one robot in two branches (P3) |
| **`X610`** | export | `export-goal` and `delegate` refuse a task with `together` (P9) |
| **`S518`** | backend | A backend refuses a task with `together` (P9) |
| `I237`, `I238` | IR reader | `E337`, `E338` in a Task IR 1.15 document |

`E213` lists `1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7 and 2.8`.

## 15. Compatibility

Nothing changes for 1.1 to 2.7 files, their IR, their run records or their world files. A 2.8 task is Task IR 1.15; a file with a
mission is Mission IR 1.8. World files 1.0 to 1.9 serve a 2.8 task as before.
