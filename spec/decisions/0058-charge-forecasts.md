# Decision record 0058: Charge forecasts (I16, G-PREDICT, RoboLang 2.12)

**Date:** 2026-12-15
**Status:** **APPROVED by the owner, 2026-12-15**: P1–P13 as recommended, with open points 1–4 as recommended (no
drain model; one reading for a route with `via`; `x04_if_you_will_not_make_it_back` read before the drive; G-PREDICT
split into G-OUTCOME and G-INTENT at L3). This is step L2 of iteration I16 in the
[language roadmap](../../docs/LANGUAGE_ROADMAP.md). G-PREDICT is a far gap that the owner made an iteration on
2026-12-08 (strategy review log). Its probes confirmed the gap ([evidence](../../docs/evidence/rsi-i16-predict-probes.md);
both models declined all three). The owner asked for a narrow first step (2026-12-15): the robot's own charge
forecast for a route, with a predicted chance of success and a person's next move left out.
**Applies to (when decided):**
- new `spec/robolang-v2.12.md` and `grammar-v2.12.ebnf`;
- Task IR 1.19, Mission IR 1.12 and world file 1.13;
- the simulator;
- `docs/language-reference.md`;
- the backends' refusal lists;
- the safety case;
- `bench/` (the L3 set).

**Evidence:**

- **Atlas:** five activities need G-PREDICT. This record serves one of them:
  - **declining or re-planning a job it cannot finish on its charge** (ACT-PRED-005, concept, 3–7 years): "before you
    start the round, tell me whether your charge will last it", "if you will not have the charge to get back to dock 1
    from stop C, drive back now", "tell the lead how many minutes you can still work".
- **It leaves out the other four** (I11):
  - a coworker's next move (ACT-PRED-001);
  - a plan checked with a world model (ACT-PRED-002);
  - its own chance of failure (ACT-PRED-003);
  - a predicted need (ACT-PRED-004).
- **Probes:** `f_pred_will_the_charge_last` is in scope. `f_pred_press_only_if_it_will_succeed` and
  `f_pred_wait_if_a_person_will_step_in` stay out.
- **Standing tasks (4):**
  - in scope: `x03_minutes_until_empty` and `x04_if_you_will_not_make_it_back` (set 13 "self");
  - out of scope: `x05_stop_when_the_chance_of_success_drops` (set 20) and `x05_if_the_worker_is_about_to_reach`
    (set 18).
- **What is already there:**
  - 2.4 reads the charge now (`measure r charge as c;`, `robot_charge r`), with an uncertainty, and fails closed
    near a limit (`S261`);
  - 2.6 adds and subtracts charges (`let spare = c - need;`);
  - 0048 S4 chose no drain model, because "enough for the route" would need a prediction. That prediction is what
    this record adds.

## The problem

"Will my charge last the round?" and "how many minutes can I still run?" are questions about the future, and 2.11 can
only read the charge as it is now. A model has two options today:
- it declines (the right answer under 2.11);
- or it **invents a threshold** ("if the charge is at least 50 %, do the round"), a number the request never gave. The
  run then succeeds whatever the round really costs.

The simulator cannot answer the question honestly either. It has no drain model, and adding one would make RoboLang
claim a precision about batteries it does not have (0048 S4).

## The idea in one paragraph

A forecast is a **reading the robot's controller reports**, never something RoboLang computes. Two new reads are
added:
- `measure r charge_needed to L [via A, B, ...] as need;` is the controller's estimate of the charge that driving
  from where `r` is now, through the stops, to `L` uses. It is in `%`, with an uncertainty, and is compared with the
  charge now exactly as two charges are compared today.
- `measure r runtime_left as t;` is the controller's estimate of how long `r` can still run, as an elapsed time.

Nothing else changes. The program reads, compares and decides between steps, as every 2.4 program does. The world
gives the estimates, hidden from the model as charge values are. Paths patch them so that each branch of a program is
tested.

```rob
robolang 2.12;

task round_if_it_lasts(robot r, location g, location a, location b, location c) {
    plan {
        measure r charge as now;
        measure r charge_needed to g via a, b, c as need;
        if now >= need {
            goal { robot_at r g; }
            communicate r to "lead" with "the charge will last the round";
            move r to a;
            move r to b;
            move r to c;
            move r to g;
        } else {
            goal { robot_at r g; }
            communicate r to "lead" with "the charge will not last the round";
        }
    }
}
```

## Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| P1 | What a forecast is | **A reading the controller reports**, with its uncertainty, read by `measure` between steps. RoboLang never computes, corrects or trusts it beyond its interval; it compares it | RoboLang computes the cost from a drain model: it would own a battery model it cannot validate, and every world would need one |
| P2 | Energy for a route | **`measure r charge_needed to L [via A, B, ...] as NAME;`**: the charge a drive from where `r` is now, through the stops in order, to `L` uses. It is kind `charge` (`%`), so it compares with `measure r charge` and adds and subtracts with it (2.6). One reading covers the whole route | Legs only (`from A to B`), summed with `let`: more arithmetic per request and an uncertainty that grows per leg; a new kind `energy`: a second unit for the same quantity |
| P3 | Time left | **`measure r runtime_left as NAME;`**: an `elapsed` time (`min`, `s`) with an uncertainty, sent and compared as a 2.6 elapsed time. "How many minutes you can still run" is this reading, sent as it is | A computed time from a drain rate: G-RATE (a quotient of two readings), and the same validation problem as P1 |
| P4 | Live forms | **None in 2.12.** A forecast is read with `measure`, never watched in a `wait until`, an `interrupt` or a mission's `until`: there is no live form, so one is an unknown condition (`E204`) | `charge_needed r to L` as a live form, so that "the moment you will not make it back, go back" is an interrupt: the forecast would change with every move and every cut (from "between" places), which needs its own rules; designed for in P12 |
| P5 | Simulation | **World file 1.13** may give a robot a `forecast`: a table of `charge_needed` estimates (from, to, through which stops, value, uncertainty) and a `runtime_left` estimate. **The charge itself still changes only by scheduled events** (0048 S4 stands: no drain). The estimates are **not shown** to the model; the world list says `charge forecast known` or `unknown`. A world with none behaves exactly as today | A drain model that lowers the charge on every move: changes older labels and makes `robot_charge` interrupts fire from a model the simulator invents; estimates shown to the model: invites programs that decide from the list instead of reading |
| P6 | A forecast that cannot be given | **It fails as an unknown charge does:** a robot with no forecast, or a route the table does not cover, gives no reading. The step fails (`S239`), and a task that must read it with no fallback is refused before anything moves (`S012`). When the request names no fallback, the request is `infeasible` | A new code for each case: the 2.4 codes already say it |
| P7 | Comparing | **As two charges:** `now >= need`, `now - need >= 10 %` (via `let`), never `==` (`E320`). An interval the comparison cannot decide is unknown and fails closed (`S261`). A margin is written only when the request states one ("with 10 percent to spare"); otherwise none | A built-in margin: a number the request does not state |
| P8 | Missions and `together` | **Nothing new:** a forecast is a reading in a task, in any run of a mission and in any branch | — |
| P9 | Core and backends | **Core is unchanged.** `delegate`, `export-goal` and the ROS 2, G1 and Isaac OS backends refuse a task with a forecast (new codes), before any other check (the lesson of 2.8). 2.12 is simulation only | A backend that maps a forecast to a robot's battery estimate: no backend reports one today |
| P10 | Safety | Hazard **H37: a forecast is trusted as a guarantee.** A forecast is the controller's estimate, never a promise that the robot gets back. A real robot may still run out, and its own low-battery behaviour (return to dock, protective stop) stays the robot's and the integrator's. RoboLang is never the only protection (LE-13) | RoboLang that "ensures" a return: it cannot |
| P11 | Not in 2.12 | **A predicted chance that an action or a plan succeeds** ("only if you are at least 95 percent sure of the grasp", "if your chance of success drops below 80 percent"); **a person's next move or intent** ("once the worker is about to reach", "likely to step into your path": the prediction of motion stays with the planner and the safety controller, LE-13); **acting on a predicted need** ("when she puts the cup in the sink, wipe the table"); **energy for an action** (a press, a grasp: only drives are forecast); **a drain model**; **a live forecast** (P4) | — |
| P12 | Design for the far needs | A success estimate would be a reading of the same shape (`measure r success of ACTION as p`, in `%`) once a controller reports one that can be checked. A live forecast would follow 2.11's I2 once P5 has rules for "between". A person's next move stays with the planner | — |
| P13 | The gap | **G-PREDICT narrows to forecasts of the robot's own charge and time** and can close at L6. Two new far gaps take the rest at L3, as G-REPLAN and G-GROUPSTOP did for 2.11: **G-OUTCOME** (a predicted chance of success; ACT-PRED-002, ACT-PRED-003, `x05_stop_when_the_chance_of_success_drops`, `f_pred_press_only_if_it_will_succeed`) and **G-INTENT** (a person's next move or need; ACT-PRED-001, ACT-PRED-004, `x05_if_the_worker_is_about_to_reach`, `f_pred_wait_if_a_person_will_step_in`) | Keep G-PREDICT open for all of it: it would never close, and the atlas could not show what 2.12 did |

**Economy:**
- 0 new statements, 2 new reads (`charge_needed`, `runtime_left`);
- 1 world field (`forecast`);
- about 2 codes (the two refusals of P9), with `S239`, `S012`, `S261`, `E320` and `E204` reused;
- 0 reserved words.

## What it makes expressible

- **The probe** `f_pred_will_the_charge_last`.
- **Standing tasks:**
  - `x03_minutes_until_empty`: `measure r runtime_left as t;` sent to the lead;
  - `x04_if_you_will_not_make_it_back`: the charge now against `charge_needed to dock_1 via stop_c`, read before the
    drive. Open point 3 asks whether a reading before the drive does what "drive towards stop_c; if you will not have
    the charge to get back from there, drive back at once" asks.
- **ACT-PRED-005's three requests.**
- **Stays out** (P11, to G-OUTCOME and G-INTENT at L3): the other two probes and the two other standing tasks.

## Open points (answered 2026-12-15)

1. **No drain model (P5).** I recommend it. The charge still changes only by scheduled events, and the paths test the
   program's decision by patching the hidden forecast. The simulator never claims to know what a round costs. The
   alternative lowers the charge on each move by the forecast, so the run shows the robot running out. That changes
   0048 S4 and older labels, and it makes the simulator's numbers look like evidence about a real battery.
2. **One reading for a route (P2, `via`).** I recommend it: one reading per request, one uncertainty, and no sum for
   the model to get wrong. The alternative is legs only, `from A to B`, summed with `let`.
3. **`x04_if_you_will_not_make_it_back` (P4).** With no live forecast, I recommend reading the forecast before the
   drive. With no drain the charge cannot fall on the way, so a check before the drive is the check "from there", and
   the task becomes a program. The alternative keeps x04 out until a live forecast exists ("at once, mid-drive").
4. **Split G-PREDICT (P13).** I recommend G-OUTCOME and G-INTENT as new far gaps, so that G-PREDICT can close at L6.
   The alternative keeps one open gap for every kind of prediction.

## Owner's answers (2026-12-15)

The owner approved P1–P13 as recommended. This answers open points 1–4.

**Clarifications from set 21 (approved 2026-12-15, `docs/plans/bench-21-forecast.md` open points 1–10):** the 1.13 world
list says which places a robot's forecast reaches (`charge forecast known to: gate, aisle_a, ...`), never a value, so a
route it does not cover is a visible fact (P5, P6); a comparison the intervals cannot decide fails closed (`S261`, P7);
a report-only request ends with a drive, because a task needs a goal (`E309`); a value is sent as the world reports it;
the energy of an action and a live forecast go to a new far gap **G-ENERGY**, so that G-PREDICT can close at L6 (P13).

## Pre-registration (L3), before any code

- **Set 21 "forecast":** the probes and standing tasks above, relabelled for 2.12, plus new tasks:
  - **programs:**
    - a round only if the charge lasts, with both paths (it lasts, it does not);
    - a margin the request states ("with 10 percent to spare");
    - the minutes left, sent as a value;
    - a return "from stop C" read before the drive;
    - a forecast in a mission's task;
    - a forecast read for a robot other than the one that moves;
  - **infeasible:**
    - a robot with no forecast and no fallback;
    - a route the forecast table does not cover;
  - **inexpressible:**
    - a predicted chance of success;
    - a person's likely movement;
    - the energy for a press;
    - "the moment you will not make it back, go back" mid-drive (a live forecast);
  - **a decoy:** a threshold on the charge now ("if the battery is below 30 percent, go back"). A forecast added to it
    is wrong;
  - **controls.**
- **Bounds** as for sets 19 and 20 (B1–B9). B8 is "forecast dropped": a threshold on the charge now where the request
  asks for a forecast. B9 is "wrong route, stops, margin or comparison".
