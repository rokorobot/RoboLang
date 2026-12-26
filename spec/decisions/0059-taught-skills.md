# Decision record 0059: Taught skills and learned checks (I17, G-TEACH, RoboLang 2.13)

**Date:** 2026-12-23
**Status:** **APPROVED by the owner, 2026-12-23**: T1–T13 as recommended, with open points 1–4 as recommended (a
learned check is a sensor with labels; an `approved` condition; "do not use the new version until I have approved it"
runs the current version now; G-TEACH split, G-LEARN added at L3). This is step L2 of iteration I17 in the
[language roadmap](../../docs/LANGUAGE_ROADMAP.md). G-TEACH is a far gap that the owner made an iteration on
2026-12-23 (strategy review log). Its probes confirmed the gap ([evidence](../../docs/evidence/rsi-i17-teach-probes.md);
both models declined all three). The owner asked for this outline on 2026-12-23:
- a taught skill is a declared action whose world entry says how it was taught;
- a version can be chosen and checked;
- a learned check is read like any reading;
- teaching during a run stays out.

**Applies to (when decided):**
- new `spec/robolang-v2.13.md` and `grammar-v2.13.ebnf`;
- Task IR 1.20, Mission IR 1.13 and world file 1.14;
- the simulator;
- `docs/language-reference.md`;
- the backends' refusal lists;
- the safety case;
- `bench/` (the L3 set).

**Evidence:**

- **Atlas:** four activities need G-TEACH.
  - **Inspection that learns the facility** (ACT-INSP-002, `demo`, 1–3 years, the nearest): "learn what a normal pallet
    count looks like in bay 3 and alert me when it differs", "add this valve to your inspection route". Its basis is a
    product: AIVI-Learning on Spot, which learns the facility and reports findings.
  - **A fleet that improves overnight from the day's takeovers** (ACT-LRN-003, research, 3–7 years): "do not use the
    new version of restock_shelf until I have approved it".
  - **Learning a task from a worker's video** (ACT-LRN-001) and **one taught skill on any robot** (ACT-LRN-002): the
    teaching and the copying themselves. This record leaves them out (T11).
- **Probes:**
  - in scope: `f_teach_tell_when_the_count_is_not_the_usual` and `f_teach_press_with_the_new_version`;
  - out of scope: `f_teach_learn_from_my_demonstration`.
- **Standing task:** `x03_teach_restock` (set 7: "teach moxi1 a skill called restock: open the closet, then take the
  kit to ward 3; do not run it now"). It stays out: it asks for a macro, a list of steps kept under a name for later
  (0040 A10).
- **What is already there:**
  - 1.8 runs the actions a robot's profile declares (`do r ACTION TARGET;`) and checks the result in `goal` with
    `in_state` (0040);
  - 0040 A11 chose that **a taught skill is a new profile action, with no syntax change**;
  - 2.2 reads labels and counts from a sensor (`measure r label of x using s as l;`).

## The problem

Two kinds of request fail today.

- **"Press part_1 with the version you were taught last night, not the older one."** The world lists one `press`. A
  model has two options: decline (right under 2.12), or write `do arm1 press part_1;`. That runs whatever press the
  profile has, maybe the older one, and every check accepts it.
- **"Tell me if the count on shelf 3 differs from the usual count you have learned."** The language holds nothing
  learned. A model declines, sends the count with no comparison, or **invents a usual number** ("if n != 12").

## The idea in one paragraph

What a robot was taught stays **outside the program**, in its own skill store and perception software. RoboLang
reads it and checks it; it never teaches, approves or changes it.
- **A taught skill is a declared action** (0040 A11), and the world lists how it was taught: its versions, when each
  was taught, which ones are approved, and which one is current. `do r press p version 2;` runs a named version.
  `do r press p;` runs the current one, as today.
- **An unapproved version never runs.** "Only once lead has approved it" is the condition
  `approved r press version 2`, read from the world like `robot_ready`.
- **A learned check is a sensor**, a detector the robot was taught. It reports a label (`usual`, `unusual`) for the
  objects it learned. The world list says what it learned and which labels it reports. "Alert me when the count
  differs from the usual" reads that label, so the model never invents a number.

```rob
robolang 2.13;

task press_new(robot r, object p) {
    goal { in_state p "seated"; }
    plan {
        if approved r press version 2 {
            do r press p version 2;
        } else {
            fail "version 2 of press is not approved";
        }
    }
}
```

The world list for that task would say:

```text
arm1 (at bench_1, ..., can do: press (on an object, leaves it seated; taught by demonstration;
      versions: 1 taught 2026-11-30, approved; 2 taught 2026-12-22 21:40, approved; current 1))
```

## Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| T1 | What a taught skill is | **A declared action** (0040 A11). It keeps the 1.8 rules: one target, the result checked in `goal` with `in_state`, refused by Core and every backend that refuses `do`. The world entry gains how it was taught (`demonstration`, `teleoperation`, `program`) and its versions | A new statement (`run skill`): a second way to say `do`, and taught skills would follow different rules from built-in ones |
| T2 | Versions | **World file 1.14** may give an action a list of `versions`: a number, when it was taught, approved or not. One is `current`, and the current one is always approved. The world list shows all of them, never what a version does | Versions as separate action names (`press_v2`): the rules of T3 and T4 cannot see that they are one skill |
| T3 | Naming a version | **`do r ACTION TARGET version N;`** runs version `N`. `do r ACTION TARGET;` runs the current one. Write `version` **only when the request names or describes one** ("the version taught last night", "the new one"): pick the number from the world list, as a place is picked by name. A version the world does not list is a new static code, next to `S006` | Selecting by date (`taught after 2026-12-22`): a second way to name the same thing, and a date the model must compute |
| T4 | Approval | **Only an approved version runs.** A `do` of a version that is not approved fails when it is reached (a new code), and nothing happens, as for a failed `do`. Approval is a fact in the world. Scheduled events may change it, because a person approves in the skill store, never in RoboLang. **`approved r ACTION version N`** is a condition: it can stand in `if`, `wait until`, `pre` and `where`, as `robot_ready` does | A program that approves (`approve r press version 2`): approval is a person's decision and must stay outside the program (H38); no condition, so the model decides from the world list: then a program cannot wait for an approval ("once lead has approved it") |
| T5 | A learned check | **A sensor the robot was taught**, with no syntax change. World file 1.14 may mark a sensor `learned`, with what it learned on (`shelf_3`), when, and the **labels** it reports (`usual`, `unusual`). It is read with `measure r label of x using s as l;` and compared with `==` and `!=` (2.2). It reports only for the objects it learned; any other object gives no reading (`S239`) | A learned value (`measure r usual count of x as u;`) compared by the program: counts are exact (`!=` against a learned 12 alerts on 11, which may be normal), and a quantity's band would need a range type; the robot's software decides what "usual" means, and the program should not redo it |
| T6 | The world list | A taught action shows `taught by ...` and its versions; a learned sensor shows `learned on: shelf_3 (2026-12-16 to 2026-12-22); reports label: usual, unusual`. The labels are listed only for learned sensors | Hidden versions, read at run time: the model could not name one, and the program would have to choose a version by reading |
| T7 | Teaching itself | **Not in the language.** Teaching happens in the robot's own software, before the run. A request to learn now ("watch me, then do it the same way", "learn from today's takeovers") is `inexpressible`. "Learn the usual count, then alert me" is a program only when the world already lists a sensor that has learned it | A `learn` statement that waits for a demonstration: the simulator cannot learn a skill, so nothing it does could be tested; designed for in T12 |
| T8 | Missions and `together` | **Nothing new:** a version or an `approved` condition is a step or a condition in a task, in any run of a mission and in any branch | — |
| T9 | Core and backends | **Core is unchanged.** `delegate` and `export-goal` refuse `version` and `approved` (new codes). The ROS 2, G1 and Isaac OS backends refuse them before any other check, as they already refuse `do` (the lesson of 2.8). A learned sensor is a sensor: the backends that read labels read it. 2.13 is simulation only for versions | A backend that asks the robot's skill store for a version: no backend has one today |
| T10 | Safety | Hazard **H38: a taught skill or a learned check is trusted as verified.** A taught skill is checked like any `do`: its result in `goal`, never assumed. Approval is a person's decision, which RoboLang reads and never makes. A learned check is an estimate, like any sensor: a missed `unusual` is not RoboLang's to catch. RoboLang is never the only protection (LE-13) | RoboLang that "verifies" a taught skill: it can only check the result it is told to check |
| T11 | Not in 2.13 | **Teaching or correcting a skill during a run** (a demonstration, a video, the day's takeovers); **copying a skill to another robot** ("the new AMR should do the routine the humanoid learned", "let the other two use it too"); **a macro**, a list of steps kept under a name (`x03_teach_restock`); **a learned value** compared by the program (T5); **asking which robots can do a skill** as a question to answer | — |
| T12 | Design for the far needs | A `learn` step would be a request to the robot's software, like `do`: it records `requested`, the new version appears in the world as unapproved, and T4 keeps it from running until a person approves. Copying a skill would be the same request aimed at another robot. Both wait for a simulator that can show a taught skill working | — |
| T13 | The gap | **G-TEACH narrows to using what was taught** (taught skills, their versions and approval, learned checks) and can close at L6. A new far gap takes the rest at L3: **G-LEARN** (teaching, correcting and copying a skill during operation; ACT-LRN-001, ACT-LRN-002, ACT-LRN-003's other requests, `f_teach_learn_from_my_demonstration`, `x03_teach_restock`) | Keep G-TEACH open for all of it: it would never close, and the atlas could not show what 2.13 did |

**Economy:**
- 0 new statements;
- 1 clause (`version N` on `do`) and 1 condition (`approved`);
- 2 world fields (`versions` on an action, `learned` on a sensor);
- about 4 codes (an unknown version, an unapproved version, the refusals of T9), with `S006`, `S239` and `E320`
  reused;
- 2 reserved words (`version`, `approved`).

## What it makes expressible

- **The probes:**
  - `f_teach_press_with_the_new_version`: `do arm1 press part_1 version 2;`, in a world that lists version 2 as taught
    last night;
  - `f_teach_tell_when_the_count_is_not_the_usual`: the label of a learned sensor, sent when it is `unusual`, in a world
    whose scanbot has one.
- **ACT-INSP-002's first request** ("alert me when the pallet count in bay 3 differs from normal"). Its second ("add
  this valve to your inspection route") edits a stored mission: the person edits the `.rob` file, and the valve is a
  taught object the world lists.
- **ACT-LRN-003's approval request** ("do not use the new version until I have approved it").
- **Stays out** (T11, to G-LEARN at L3): the demonstration probe, `x03_teach_restock` and the teaching and copying
  requests of ACT-LRN-001, ACT-LRN-002 and ACT-LRN-003.

## Open points (answered 2026-12-23)

1. **A learned check is a sensor with labels (T5).** I recommend it:
   - no syntax;
   - the robot's software decides what "usual" means, as AIVI-Learning does;
   - the model cannot invent a number.

   The alternative reads a learned value (`measure r usual count of shelf_3 as u;`) and lets the program compare. An
   exact count then alerts on any change, and a quantity would need a band the language has no type for.
2. **An `approved` condition (T4).** I recommend it, so that "once lead has approved it" can wait and a program can
   choose between versions. The alternative leaves approval to the world list: the model writes the approved version
   by number, and a program cannot wait for an approval.
3. **What "do not use the new version until I have approved it" means.** I recommend reading it as "run the current
   version now", with no wait. The alternative waits for the approval (`wait until approved ... timeout ...`), then
   runs the new version. L3 can pin it with one task of each kind if you prefer.
4. **Split G-TEACH (T13).** I recommend a new far gap G-LEARN for teaching and copying, so that G-TEACH can close at L6.
   ACT-INSP-002 would then need nothing, and ACT-LRN-001 and ACT-LRN-002 would need G-LEARN. The alternative keeps one
   open gap for all of it.

## Owner's answers (2026-12-23)

The owner approved T1–T13 as recommended. This answers open points 1–4.

## Pre-registration (L3), before any code

- **Set 22 "teach":** the probes above, relabelled for 2.13, plus new tasks:
  - **programs:**
    - a named version ("the one taught last night"), with a path where it is not approved;
    - the current version when the request names none (no `version` added);
    - a wait for an approval, then the new version;
    - a choice between versions by approval;
    - a learned check sent when `unusual`, with both paths;
    - a learned check in a mission's task;
  - **infeasible:**
    - a version the world does not list;
    - a learned check on an object the sensor did not learn;
  - **inexpressible:**
    - learn from my demonstration now;
    - copy a skill to another robot;
    - a usual number the request does not state and no learned sensor gives;
  - **a decoy:** "press part_1" with two versions listed and none named. Adding `version` is wrong;
  - **controls.**
- **Bounds** as for sets 20 and 21 (B1–B9). B8 is "version dropped or added": `do` with no version where the request
  names one, or a version the request does not ask for. B9 is "wrong version, label or comparison".
