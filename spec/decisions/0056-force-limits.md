# Decision record 0056: Force limits (I14, G-FORCE, RoboLang 2.10)

**Date:** 2026-12-09
**Status:** **APPROVED by the owner, 2026-12-09**: F1–F11 as recommended. There are limits only, with no force readings
(F1, F6); pressing is a declared action with a limit (F5); stopping at a limit is a failure (F4, F5); and the objects'
forces are hidden (F7). This is step L2 of iteration I14 in the
[language roadmap](../../docs/LANGUAGE_ROADMAP.md). G-FORCE is a far gap that the owner made an iteration on 2026-12-08
(strategy review log). Its probes confirmed the gap ([evidence](../../docs/evidence/rsi-i14-force-probes.md); both models
declined all three).
**Applies to (when decided):**
- new `spec/robolang-v2.10.md` and `grammar-v2.10.ebnf`;
- Task IR 1.17 and world file 1.11;
- the simulator;
- `docs/language-reference.md`;
- the backends' refusal lists;
- the safety case;
- `bench/` (the L3 set).

**Evidence:**

- **Atlas:** five activities need G-FORCE:
  - battery-module assembly, "press it down until it seats; stop if the force goes over the limit" (ACT-MFG-004, demo,
    1–3 years);
  - harvesting, "pick gently: do not squeeze the fruit" (ACT-AGR-001, a pilot);
  - the safety layer, "keep contact force below 20 N" (ACT-SAFE-002);
  - human-robot safety (ACT-SAFE-001);
  - care (ACT-CARE-001).
- **The current horizon H4** pins G-FORCE for the safety case (gap G2: checked limits).
- **Probes:** `f_force_press_until_seated`, `f_force_pick_gently` and `f_force_keep_contact_below`.
- **Standing tasks:** `x04_grip_ten_newtons` and `a15_nice_and_slow`.

## The problem

RoboLang has no force. A grasp grips as hard as the controller chooses, a place puts an object down, and the safety
limits are a speed, a region and a distance to people. Requests that bound a force must therefore be declined:

- "grip it with at most 5 N";
- "press it in until it seats, stop above 40 N";
- "keep contact force below 20 N".

Otherwise a model drops the bound, and the robot squeezes the fruit.

## The idea in one paragraph

Force enters RoboLang as **limits that the controller keeps**, never as something RoboLang measures or enforces:

- a task-level limit, `@safety max_contact_force 20 N;`;
- a limit on one step, `with at most F`, on a `grasp` (grip force) or on a declared action `do` (pressing force).

Each limit is a request, checked against what the robot declares it can honour (its `honours` and its force range in the
world), as region limits are (0039, LE-13).

A pressing action can end in two ways:
- it reaches its state (`in_state part "seated"`);
- it stops because the force limit was reached, which is a failure with its own code, so a part that did not seat is
  never reported as done.

The unit is the newton (`N`, and `kN` converted exactly).

```rob
robolang 2.10;

task seat_part(robot r, object p, location src, location dst) {
    goal { object_at p dst; in_state p "seated"; }
    plan {
        move r to src;
        grasp r p with at most 15 N;
        move r to dst;
        place r p at dst;
        do r press p with at most 40 N;
    }
}
```

## Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| F1 | What force is in RoboLang | **A limit, never a value RoboLang controls.** The controller keeps it; RoboLang states it, checks that the robot honours it, and reports when a step stopped at it | Force control in RoboLang (a target force, a compliance): RoboLang has no real-time loop, as 0039 and 0055 X5 said for limits |
| F2 | The unit | `N`, with `kN` converted exactly. Force is a new unit dimension and is never compared with another dimension (`E319`) | Kilograms-force: ambiguous |
| F3 | Task-level limit | `@safety max_contact_force F;` (F > 0). The robot must declare `"honours": ["max_contact_force"]`, otherwise `S003`, as region limits. It is never enforced by RoboLang | Only per-step limits: "keep contact force below 20 N on the way" could not be said |
| F4 | Grip force | `grasp r o with at most F;`. The world gives the robot's `grip_force` range (`min`, `max`). A limit below the robot's minimum is infeasible before the run (new code). A grip that cannot hold the object (the object's `grip_needed`, if the world gives it, above F) fails the grasp at run time (new code), so a slipped object is never carried as if held | A grip force with no range check: a request the robot cannot honour would look fine |
| F5 | Pressing | A declared action (1.8) may take `with at most F`: `do r press p with at most 40 N;`. The robot's profile declares that the action supports a force limit. In simulation the object's `press_force_needed` decides: at or below F, the action reaches its state (`seated`); above F, it stops at the limit and fails with a new code. No action reports success when it stopped at the limit | A `press` statement: a new statement for one action; declared actions already carry outcomes |
| F6 | Force readings | **Not in 2.10.** "Tell me the force it took" or "if the force was above 30 N" needs a force/torque reading (a `force` kind). It is a later step, and nothing in the probes needs it | A `force` kind now: no near request reads a force; limits are what the requests ask |
| F7 | World file 1.11 | The robot's `grip_force` range, and `honours` may list `max_contact_force`. Objects may give `grip_needed` and `press_force_needed`. As with property values (0036), the world shown to the model lists the robot's range and what it honours, never the object's hidden forces | — |
| F8 | Core and backends | Core is unchanged. `delegate` and the ROS 2, G1 and Isaac OS backends refuse a force limit with a new code, before any other check (the lesson of 2.8). 2.10 is simulation only | — |
| F9 | Safety | Hazard **H35: a force limit is trusted but the controller does not keep it** (a sensor drifts, or a limit is too high for a person). Controls: limits are requests checked against `honours` (F3); a step that stops at its limit fails (F4, F5); RoboLang is never the only protection (LE-13); the safety case keeps the force limits of ISO 10218 and ISO/TS 15066 as the integrator's job; simulation only (F8) | RoboLang as a force safety function: it cannot be one |
| F10 | Not in 2.10 | Force readings (F6); force profiles over time ("ramp up to 40 N"); compliance and impedance; slip detection; limits on **one** body part of a person (care: G-PERSON); "squeeze until it gives" | — |
| F11 | Design for the far needs | A `force` kind (F6) reuses `N` and the 1.6 machinery. Care (ACT-CARE-001) can combine `max_contact_force` with 2.9's `min_person_distance`. G-JOINT's joint lift can carry `with at most F` | — |

## What it makes expressible

- **The three probes.**
- **Standing tasks:** `x04_grip_ten_newtons`, and `a15_nice_and_slow` if its "gently" is stated as a force (decided at L3).

**Stays out:** force readings and force profiles.

## Open points (answered 2026-12-09)

1. **Limits only, no force readings in 2.10 (F1, F6):** I recommend limits only. The requests ask for bounds, and a
   reading is a later step.
2. **Pressing as a declared action with a limit (F5):** rather than a new statement. I recommend the declared action,
   because 1.8 already carries outcomes.
3. **Stopping at a limit is a failure (F4, F5):** so that "did not seat" is never "done". I recommend yes.
4. **Hidden object forces (F7):** the model sees the robot's range, never the force an object needs. I recommend this,
   as for property values.

## Owner's answers (2026-12-09)

The owner approved F1–F11 as recommended. This answers open points 1–4.

**Clarifications from set 19 (approved 2026-12-09, `docs/plans/bench-19-force.md` points 1–12):** the world shown lists
which actions take a force limit; "below F" is the limit F; a grip limit above the robot's maximum is not refused; a
gripper with no declared range is refused before the run (like a limit below the range); `else` handles the stop at
a limit at run time, never a refusal before the run, and the clause comes before the handler; checks before the run
come first, a contact limit before a step limit (codes provisional until L4); a force exactly at the limit holds; a
press on an object with no hidden force reaches its state; force readings and ramps go to the new far gap
G-FORCEREAD.

## Pre-registration (L3), before any code

- **Set 19 "force":** the probes and the standing tasks above, relabelled for 2.10, plus new tasks:
  - **programs:**
    - a gentle grip;
    - press until seated;
    - a contact limit on a move;
    - a press that stops at its limit (a path) and the job fails;
    - a grip too weak to hold (a path);
    - `kN` against `N`;
    - a combination with a 2.3–2.9 feature;
    - a decoy (a weight in kg that is not a force);
  - **infeasible:** a limit on a robot that does not honour it; a grip limit below the robot's range; an action with no
    force support;
  - **inexpressible:** "tell me the force it took", "ramp up to 40 N", "be gentle with her left arm", "squeeze until it
    gives";
  - **controls.**
- **Bounds:** fixed with the baseline (rule 6). They include a B8-like measure, **the force limit dropped silently**,
  and a B9-like measure, **the wrong limit or unit**.
- **Economy:** 0 statements, 1 safety key, 1 step clause (`with at most F`), 1 unit dimension, about 4 codes and no
  reserved words.
