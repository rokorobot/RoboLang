# Decision record 0054: Robots acting at the same time (I12, G-CONC, RoboLang 2.8)

**Date:** 2026-12-07
**Status:** **APPROVED by the owner, 2026-12-07**: P1–P12 as recommended. The block is `together { … } and { … }`
(P1). When one branch fails, the others stop at their next step boundary (P5). `delegate` refuses `together` in 2.8
(P9). G-JOINT is split off (P11). This is step L2 of iteration I12 in the
[language roadmap](../../docs/LANGUAGE_ROADMAP.md). L1 is done: G-CONC is the only near gap left in the generated
[suggested order](../../docs/plans/humanoid-activities.md#suggested-order-of-language-work).
**Applies to (when decided):**
- new `spec/robolang-v2.8.md` and `grammar-v2.8.ebnf`;
- Task IR 1.15;
- the simulator's scheduler (`src/robolang/sim/`) and the run record;
- `docs/language-reference.md`;
- `delegate` and the backends' refusal lists;
- the safety case;
- `bench/` (the L3 set).

Core 0.2 is unchanged.

**Evidence:**

- **Atlas:** four sub-activities need G-CONC:
  - humanoid-to-tugger handoff in a car plant (ACT-MFG-002, 1–3 years);
  - multi-vendor fleet interoperability (ACT-MRC-002, 1–3 years);
  - mixed robot teams (ACT-MRC-001);
  - robot-team assembly (ACT-ASM-001).

  Closing G-CONC makes both near ones fully expressible.
- **R3 probes:**
  - `f_conc_carry_and_drive`: "digit1 carries tote_1 … while, at the same time, tugger_a drives to line_feed";
  - `f_conc_two_hand_lift`: "digit1 and digit2 lift tote_3 together".

  Both models declined both.
- **Standing tasks:** `u13_simultaneous_lift` ("crane 1 and crane 2 lift two containers at exactly the same time") and
  `u14_while_carrying`.
- **Today:** "A task can bind more than one robot. Their steps still run sequentially in written order" (language
  reference). The roadmap marked this as the largest semantic change, the reason it comes last.

## The problem

A task with two robots runs their steps one after another. A request such as "while the tugger drives over, the humanoid
carries the tote" therefore takes the sum of both times, not the longer one. A model has three choices, all bad: decline
it, write it sequentially and silently change what was asked, or invent an order between the robots.

## The idea in one paragraph

A new block runs **branches at the same time**: `together { … } and { … }`.

- Each branch is a sequence of steps for **one robot**. The branches start at the same instant.
- The block ends when every branch has ended (a join), and the task goes on after it.
- Branches do not share a robot or an object they grasp or place.
- A branch may wait on the world that another branch changes (`wait until robot_at tugger line_feed …`), which is how a
  handoff is written.
- If one branch fails, the others stop at their next step boundary (a started step is never cut), and the block fails.
- The simulator runs the branches on one clock. Steps at the same instant are taken in written order, so a run can be
  reproduced. The record shows each branch's timeline.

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

## Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| P1 | Construct | A block `together { STEPS } and { STEPS } [and { STEPS }]`, with 2 to 8 branches, standing wherever a step stands. `together` is recognised by its position and is not reserved | Statement-level annotations (`move t to line, at the same time as …`): the join would be implicit. A `spawn`/`join` pair: unstructured, and it could leak a running branch past the end of a task |
| P2 | One robot per branch | Every step in a branch names the **same** robot, and no two branches name the same robot (a static error). A branch with no robot step (only a message, or only a wait) is allowed | Several robots per branch: nested concurrency inside a branch, which no request needs |
| P3 | Shared things | Two branches may not `grasp` or `place` the same object (static, where it can be decided; otherwise the step fails at run time with a new code). Locations may be shared. Conditions read the **shared** world live, so a branch can wait for another branch's result | No reads across branches: a handoff ("when the tugger arrives, put the tote on it") could not be written |
| P4 | Timing | All branches start at the instant the block starts. "At exactly the same time" is this common start: the record shows each branch's start, and in simulation the skew is 0. A backend later reports its real skew, and a tolerance is a backend matter | A synchronisation tolerance written in the task: there is no physical backend for it yet |
| P5 | Failure | When a branch fails, the others **stop at their next step boundary**: a started step is never cut (0041 clarification 8). The block then fails, and the task's failure handling applies (a handler on the block, `else { … }`, as on other steps). The record shows which branch failed and where each one stopped | Let the other branches finish: a second robot would go on working while the job has already failed |
| P6 | Bindings | A name bound in a branch (`measure`, `choose`, `let`) is local to it, as in an `if` branch | Visible after the join: two branches could bind the same name |
| P7 | Goals | The task's goal is checked after the block, as today. A goal inside a branch is not allowed | Per-branch goals: two verdicts for one task |
| P8 | Missions, triggers and the other features | A task with `together` may run in a mission (2.0–2.5). Branches may wait for a time or a message, read a value, choose, or compute (2.1–2.7) | — |
| P9 | Core, `delegate` and backends | **Core 0.2 is unchanged.** `delegate` and `export-goal` **refuse** a task with `together` in 2.8 (new code): sending two robots two tasks that must start together needs a start barrier in Core. The ROS 2 / Gazebo backend and the G1 and Isaac OS backends refuse `together`. 2.8 is simulation only | Split the branches into one task per robot through `delegate`: without a barrier, "at the same time" would not hold on real robots |
| P10 | Safety | Hazard **H33: two robots moving at the same time in a shared space collide, or hand over at the wrong moment.** Controls: region limits (1.7) stay per robot; the controller's envelope, not RoboLang, keeps robots apart (LE-13); branches never share a grasped object (P3); a failure stops the other branches (P5); `together` is simulation only (P9) | — |
| P11 | Not in 2.8 | **Joint manipulation:** two robots holding one object ("lift tote_3 together"). It needs force sharing and a common frame, which is a new far gap **G-JOINT**, next to G-FORCE. Also out: synchronisation points inside branches beyond waiting on the world; a start tolerance written in the task; nested `together` | — |
| P12 | Design for the far needs | G-JOINT can add `jointly r1 r2 lift o` as one step that both robots execute, inside or outside `together`. A Core barrier message (Core 0.3) would let `delegate` accept `together` | — |

## What it makes expressible

- **R3 probe:** `f_conc_carry_and_drive`.
- **Standing tasks:**
  - `u14_while_carrying`;
  - `u13_simultaneous_lift`: two cranes, two containers, one common start.

**Stays out:** `f_conc_two_hand_lift`, which moves to G-JOINT (P11).

## Open points (answered 2026-12-07)

1. **Syntax (P1):** `together { … } and { … }`? I recommend it, because it reads like the requests ("while", "at the same
   time").
2. **One branch fails (P5):** stop the others at their next step boundary? I recommend this: a second robot should not
   go on working after the job has failed.
3. **`delegate` (P9):** refuse `together` in 2.8 and keep it simulation only, until Core has a start barrier? I recommend
   refusing. Two separate delegations would not really start together.
4. **New far gap G-JOINT (P11):** split two robots holding one object off now, so that G-CONC can close at L6? I recommend
   yes.

## Owner's answers (2026-12-07)

The owner approved P1–P12 as recommended. This answers open points 1–4.

## Pre-registration (L3), before any code

- **Set 17 "together":** the probe and the two standing tasks above, relabelled for 2.8, plus new tasks:
  - **programs:**
    - carry while another robot drives;
    - two lifts with a common start;
    - a handoff where one branch waits for the other's result;
    - three branches;
    - a branch with only a message;
    - a block inside a mission;
    - a branch that reads a value or chooses;
    - a failure in one branch that stops the other;
    - a decoy ("first A, then B": sequential, no `together`);
  - **infeasible:**
    - two branches that need the same robot;
    - a handoff whose wait can never be met;
    - a branch whose robot cannot do its step;
  - **inexpressible:**
    - two robots lifting one object (G-JOINT);
    - "start within 50 ms of each other" (a tolerance);
    - "whenever robot A stops, B stops too" (an interrupt, G-INTERRUPT);
  - **controls:** sequential multi-robot tasks, as written today.
- **Bounds:** fixed with the baseline (rule 6). They include a B8-like measure, **concurrency replaced silently** (the
  branches written one after another), and a B9-like measure, **wrong split or order** (a robot in the wrong branch, a
  handoff in the wrong direction, an invented wait).
- **Economy:** 1 block form (`together … and …`), 0 world fields, about 3 codes and no reserved words.

## Clarifications (APPROVED by the owner 2026-12-07, from writing the L3 set)

The 11 open points in [bench-17-together.md](../../docs/plans/bench-17-together.md) are approved as recommended:

- `move`, `grasp` and `place` take no simulated time. Concurrency is observable through waits, events and messages.
- A branch later in written order never starts if another fails at the block's first instant.
- A started wait finishes before its branch stops.
- A message-only branch names a robot that no other branch uses.
- Requests that only look nested are judged by what the program does.
- A start tolerance goes to a new far gap, **G-SYNC**.
- `together` on untimed controls is information only.
- Values read in branches stay local.
- The codes are named at L4.
- One robot in two branches is infeasible.
- `i03` and `i04` are exceptions to "the attempt without its block succeeds".

## Clarification of P3 (APPROVED by the owner 2026-12-07, raised at L4)

P3 as written ("two branches may not `grasp` or `place` the same object") forbade a handoff: one robot puts an object
down and another picks it up. Set 17's `p04` needs exactly that, and the humanoid-to-tugger handoff (ACT-MFG-002) is what
G-CONC is for. The rule is narrowed to its safety intent, **no two robots ever hold one object at the same time**:

- **Static (the validator):** two or more branches may `grasp` or `place` the same object **only as a handoff**. In every
  branch except the first in written order that touches the object, the first touch must come after a
  `wait until object_at OBJECT PLACE …` in that branch. Any other sharing is a static error (as `i04`, "two branches
  grasp one tote").
- **At run time:** a `grasp` of an object that another branch is holding fails the step with its own code, which stops
  the block (P5).

So `p04` stays a program, `i02` stays infeasible (its wait is never met), and `i04` stays infeasible (it has no wait).

## Implementation readings (L4, APPROVED by the owner 2026-12-07)

Built in PR #222. The owner accepted the build's readings in `spec/robolang-v2.8.md` §12, among them:

- a handoff's wait is a top-level statement of the branch, before the object is first touched;
- a wait that times out in a branch that is already stopping is a stop, and its handler does not run;
- two branches cannot bind the same name;
- the interleaving search is complete, but it does not cover a 2.7 program with `if` on the event order.

New codes: `E337`, `E338`, `S263`, `X610`, `S518`, the reader forms `I237` and `I238`, and the `delegate` reason
`together_unsupported`. The hazard is H33.

**A known limit, accepted by the owner:** only waits take simulated time (clarification 1). In 7 of set 17's 10 programs,
a correct interleaving of the branches written in 2.7 is therefore also right (`program_also_ok`, errata T4–T6). Only
`p02`, `p04` and `p09` strictly need `together`. A travel-time model in the simulator would change this; it is out of
2.8.

