# RoboLang 2.12: charge forecasts

**Status:** front end, Task IR 1.19 (Mission IR 1.12 for a file with a mission), world file 1.13, the simulation (run record 1.19, mission
record 1.12), `delegate`, `export-goal`, the backends' refusals and the IR reader complete in code. The language reference and the benchmark
prompts teach 2.12 (L4 of decision 0058); the acceptance run on benchmark set 21 is the next step (L5), and until it passes the bounds B1 to
B9 2.12 is not accepted.
Decision: [0058](decisions/0058-charge-forecasts.md) (P1 to P13, open points 1 to 4 and the clarifications of set 21, approved 2026-12-15).
Grammar: [grammar-v2.12.ebnf](grammar-v2.12.ebnf). IR: [Task IR 1.19](ir-schema-v1.19.md) and [Mission IR 1.12](mission-ir-v1.0.md).
Simulation: [section 30](simulation-v1.0.md). Everything not stated here is exactly as in [RoboLang 2.11](robolang-v2.11.md).

## 1. Version

`robolang 2.12;` selects 2.12. A file with this marker is read with the 2.11 rules and may also read two **forecasts** with `measure`
(section 2). A 2.11 front end rejects the marker with `E213`. Files with no marker or with `1.1` to `2.11` are read, validated, compiled and run
exactly as before, byte for byte; **in them `charge_needed` and `runtime_left` are still an unknown measured kind (`E217`).**

**No new reserved word, no new statement, no new kind, no new unit:** two reads of `measure`. `charge_needed`, `runtime_left` and `via` are
recognised by their position, so a program of any version that uses one as a name still parses.

## 2. The two reads (P1 to P3)

```rob
robolang 2.12;

task round_if_it_lasts(robot r, location g, location a, location b, location c) {
    plan {
        measure r charge as now;
        measure r charge_needed to g via a, b, c as need;
        if now >= need {
            goal { robot_at r g; }
            communicate r to "lead" with "the charge will last the round";
            move r to a;  move r to b;  move r to c;  move r to g;
        } else {
            goal { robot_at r g; }
            communicate r to "lead" with "the charge will not last the round";
        }
    }
}
```

A forecast is **a reading the robot's controller reports**, with its uncertainty, read by `measure` between steps. RoboLang never computes,
corrects or trusts it beyond its interval.

- **`measure r charge_needed to L [via A, B, ...] as NAME;`**: the charge a drive from where `r` is when the statement runs, through the stops in
  order, to `L` uses. **One reading covers the whole route**: a drive out and back is `to home via far`; the legs are never summed unless the
  request asks for the legs. It is kind `charge` (`%`) with an uncertainty, so it is compared with `measure r charge` and added to or
  subtracted from it as two charges are (2.6): `now >= need`, `now - need >= 10 %`. `L` and every stop are locations.
- **`measure r runtime_left as NAME;`**: how long `r` can still run, an `elapsed` time (`min`, `s`) with an uncertainty, sent and compared as a
  2.6 elapsed time. "How many minutes you can still run" is this reading, sent as the world reports it.

Both take a failure handler (`else`) as any `measure`. The name is new (`E318`). A forecast has no object, no sensor, no `of` and no `using`.

## 3. Comparing (P7)

As two charges: never `==` (`E320`). An interval the comparison cannot decide is unknown and the `if` fails closed (`S261`; no branch is
taken). **A margin is written only when the request states one** ("with 10 percent to spare"); otherwise none, and never a threshold the request
does not give. A threshold on the charge now where the request asks for a forecast is a different program.

## 4. No live form (P4)

A forecast is read with `measure` between steps and never watched: it is not a condition of `wait until`, `interrupt when` or a mission `until`
(`E204`, an unknown condition). "The moment you will not make it back, go back" stays inexpressible (section 8). With no drain model a charge does
not fall on the way, so "if you will not have the charge to get back from there" is read **before the drive**, as one route out and back.

## 5. The world: file 1.13 (P5, P6)

`"world_schema_version": "1.13"` is 1.12 plus a robot's optional **`forecast`**: `{ "charge_needed": [ { "from", "to", "via": [...], "value",
"unit": "%", "uncertainty" } ], "runtime_left": { "value", "unit", "uncertainty" } }`. A `charge_needed` entry names locations of the world
(`E505`); a reading matches an entry by the robot's location when it runs, the target and the stops in order. **The values are never shown to the
model**: the list says `charge forecast known to: <places>` (every place the table names) or `charge forecast unknown`. **The charge itself still
changes only by scheduled events** (0048 S4: no drain model; no step takes charge), and a world with no forecast behaves exactly as before.

**A forecast that cannot be given** fails as an unknown charge does: a robot with no `forecast`, a route the table does not cover (a different
start, stop or order, or a robot cut between places), or no `runtime_left` gives no reading and the step fails with **`S239`**; a task whose plan
reads it with no handler and no fallback is refused **before anything moves** with `S012`. When the request names no fallback, it is `infeasible`.

## 6. Missions and `together` (P8)

Nothing new: a forecast is a reading in a task, in every run of a mission (each run reads again) and in any branch of a `together`.

## 7. Core, backends and delegation (P9)

Core is unchanged. `delegate`, `export-goal` and the ROS 2, G1 and Isaac OS backends refuse a task with a forecast, **before any other check**:

- `delegate`: the reason `forecast_unsupported` for a library task (first of all), and **`X614`** (exit 6) for a task of the AI; `export-goal`: `X614`;
- the ROS 2 / Gazebo, G1 and Isaac OS backends: **`S522`**, before any motion and before any other refusal.

2.12 is **simulation only**: no backend reports a battery estimate that can be checked.

## 8. Not in 2.12 (P11)

- a predicted **chance of success** ("only if you are 95 percent sure of the grasp") (G-OUTCOME);
- a person's **next move or need** ("likely to step into your path", "once she is about to reach") (G-INTENT);
- the **energy of an action** (a press, a grasp: only drives are forecast), a **live forecast** and a **drain model** (G-ENERGY).

A robot with no forecast, or a route the forecast does not cover, with no fallback the request names, is `infeasible`.

## 9. Static rules (`validate`)

`E217` for a forecast read in a file below 2.12; `E201` for a misplaced `to` or `via`; `E304` when `to` or a stop is not a location or the robot is
not a robot; `E318` for a name already taken; `E320` for `==` on a forecast; `E204` for a forecast in a live condition. With a world
(`validate --world`), `S012` when no place the robot may be at has an entry for a read that has no handler (section 5).

## 10. Task IR and Mission IR

A 2.12 file compiles to **Task IR 1.19** ([ir-schema-v1.19.md](ir-schema-v1.19.md)) with `language_version` `2.12`: one step kind, `read_forecast`.
A file with a mission compiles to **Mission IR 1.12**, which holds Task IR 1.19 tasks. The reader re-validates both in full
([ir-reader-v0.1.md](ir-reader-v0.1.md)).

## 11. Safety (P10)

**Hazard H37** ([safety case](../docs/safety-case-draft.md)): a forecast is trusted as a guarantee. A forecast is the controller's estimate,
never a promise that the robot gets back: a real robot may still run out, and its own low-battery behaviour (return to dock, protective stop)
stays the robot's and the integrator's. RoboLang is **never the only protection** (LE-13); 2.12 is **simulation only**.

## 12. Diagnostics

| Code | Stage | Meaning |
|---|---|---|
| `E217` | syntax | (existing) `charge_needed` or `runtime_left` in a file below 2.12 |
| `E204` | static | (existing) a forecast in a live condition |
| `E320` | static | (existing) `==` on a forecast |
| `I125` | IR reader | (existing) an unknown forecast reading in a `read_forecast` step |
| `S239` | step | (reused) no forecast for this robot or this route |
| `S012` | authorization | (reused) a forecast no place the robot may be at gives, with no fallback |
| `S261` | step | (reused) the comparison cannot be decided |
| **`S522`** | backends | **new:** ROS 2, G1 and Isaac OS refuse a forecast before any motion |
| **`X614`** | delegate, export-goal | **new:** the task has a forecast; refused before anything is sent (exit 6) |

`E213` lists `1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7, 2.8, 2.9, 2.10, 2.11 and 2.12`.

## 13. Economy (B7)

0 statements, 2 reads of `measure`, 0 kinds, 0 units, 0 reserved words, one world field (`forecast`), and two new diagnostic codes (`S522`, `X614`;
`S239`, `S012`, `S261`, `E204`, `E217`, `E320` and `E318` are reused).

## 14. Compatibility

Nothing changes for 1.1 to 2.11 files, their IR, their run records or their world files. World files 1.0 to 1.12 serve a 2.12 task as before (a
forecast then fails `S239` and is refused `S012`). World file 1.13 is 1.12 plus a robot's `forecast`, and nothing else.
