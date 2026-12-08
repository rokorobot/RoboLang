# RoboLang 2.9: people nearby

**Status:** front end, Task IR 1.16 (Mission IR 1.9 for a file with a mission), world file 1.10, the simulation (run record 1.16,
mission record 1.9), `delegate`, `export-goal`, the backends' refusals and the IR reader complete in code. The language reference and the
benchmark prompts teach 2.9 (L4 of decision 0055); the acceptance run on benchmark set 18 is the next step (L5), and until it passes the
bounds B1 to B9 2.9 is not accepted.
Decision: [0055](decisions/0055-people-nearby.md) (X1 to X11, open points 1 to 4 and the clarifications approved 2026-12-08).
Grammar: [grammar-v2.9.ebnf](grammar-v2.9.ebnf). IR: [Task IR 1.16](ir-schema-v1.16.md) and [Mission IR 1.9](mission-ir-v1.0.md).
Simulation: [section 27](simulation-v1.0.md). Everything not stated here is exactly as in [RoboLang 2.8](robolang-v2.8.md).

## 1. Version

`robolang 2.9;` selects 2.9. A file with this marker is read with the 2.8 rules and may also read the distance to the nearest person
(section 2), wait on it (section 3) and ask for a separation (section 4). A 2.8 front end rejects the marker with `E213`. Files with no
marker or with `1.1` to `2.8` are read, validated, compiled and run exactly as before, byte for byte; **in them `measure r person_distance`
is still an unknown measured kind (`E217`), `person_distance r using S` an unknown condition (`E204`) and `@safety min_person_distance` an
unknown safety key (`E207`).**

**No new statement, no new reserved word, no new top-level declaration:** one kind, `person_distance`; one live form,
`person_distance r using S`; one safety key, `min_person_distance`; one world event list, `people_events`. The words are recognised by
their position and are **not reserved** (X1 to X5): a program of any version that uses either as a name still parses.

## 2. The kind `person_distance` (X1, X2, X3, X9)

```rob
robolang 2.9;

task patrol(robot r, location a, location b, sensor lidar) {
    goal { robot_at r a; }
    plan {
        move r to b;
        measure r person_distance using lidar as d;
        if d < 3 m { communicate r to "security" with "person at stop_b"; }
        move r to a;
    }
}
```

- **People are never entities** (X1). They are not named, bound or chosen: they exist only as what a sensor reports. A task cannot refer
  to a person; it can read how far the **nearest person the sensor detects** is.
- **`measure r person_distance using S as d;`** binds that distance, in metres, to `d`. It has **no `of ...`**: the reading is of the
  robot's own surroundings, as `measure r time as t;` is (0042 T1). `S` is a sensor parameter, and the sensor must be mounted on `r`
  (`S231` otherwise), must declare `person_distance` in the world (`S234` otherwise: a camera that reads labels does not detect people)
  and must be working (`S232`, or `S233` if its availability is unknown: **a sensor that is not working fails the step, and the run
  fails closed**). The statement may have a failure handler like any `measure`.
- **Comparisons** are `<`, `<=`, `>` and `>=` against a literal in `m`, `cm` or `mm` (`3 m`, `250 cm`; converted exactly) or against
  another binding of kind `person_distance`. **There is no `==`** (`E320`); a distance literal in another unit (`E319`), a number with
  no unit (`E206`) and a comparison with another kind (`E319`, for example a `distance` of an object) are errors, as for any kind.
- **Uncertainty is the sensor's** (0036 V7): a reading is `v +- u`, and a comparison is decided only if the whole interval is on one
  side of the threshold; a reading whose interval holds the threshold is unknown, and an unknown `if` fails closed (`S261`).
- **Nobody in range is a known value** (X3). The world gives each such sensor a `range`. With nobody detected within it, the reading is
  **a known distance larger than the range**, and nothing more. So "if nobody is within 3 m" is decided (`d < 3 m` is false,
  `d > 3 m` is true), and no patrol fails because the hall is empty. A person farther than the range is not detected: the same reading.
- **A limit beyond the range is unknown and fails closed.** "Larger than 10 m" does not say whether it is larger than 50 m: against a
  limit above the range, a reading with nobody in range is unknown (`S261`). A request "if nobody is within 50 metres" of a sensor that
  sees 10 m cannot be met: it is infeasible (the world shows the range).
- **Privacy** (X9). No identity, image, track or name of a person is represented. The run record holds only the **distances read**
  (and, when nobody was in range, the flag `beyond_range`); the people of the world file are never written to it.
- **A person is where the robot is.** A reading is of the robot's place at the instant of the step: a person near another place is
  not read (section 5).

## 3. The live form `person_distance r using S` (X4)

```rob
wait until person_distance r using lidar > 5 m timeout 600 s else { fail "someone stayed within 5 m"; }
```

`person_distance r using S` is read each time the `wait until` that holds it is evaluated. It is allowed **in the condition of a
`wait until` and in a mission's `until`, and nowhere else** (`E322`, as a live reading in 1.6 and 1.9 and the charge in 2.4): in an `if`,
read the distance with `measure` and compare the binding, so that the record says which instant decided. It compares with a literal in
`m`, `cm` or `mm` or a binding of kind `person_distance`, with the operators of section 2, and may be an operand of an `and` or an `or`
(`person_distance r using S > 5 m and clock_time < 23:00`). `r` is a robot parameter and `S` a sensor parameter (`E303`, `E304`). The word
is recognised by its position (a name, a name, `using`): `person_distance < 3 m` with `person_distance` a binding is still a comparison
of a binding.

**An unknown reading does not end a wait: it keeps waiting** (a sensor that is not working, a reading whose interval holds the
threshold), as every live reading (0036); at the timeout the `else` runs. In a mission's `until` an unknown value ends the mission
`failed` (`S402`), as for the charge: the mission `until` reads the robot's place after each run (`S402` and the runs before it stay
verified); it is not a bound by itself (`E325`).

## 4. The separation request `@safety min_person_distance` (X5)

```rob
task go(robot r, location hall) {
    @safety min_person_distance 2 m;
    goal { robot_at r hall; }
    plan { move r to hall; }
}
```

`@safety min_person_distance D;` asks that the robot keeps at least `D` away from any person. `D` is in `m`, `cm` or `mm` and **at least
0.5 m** (`E339`: a smaller separation is not a request RoboLang can make); a unit is required (`E206`); a task has at most one (`E306`).

**It is a request, never enforced** (X5, LE-13). It is checked as a region limit is (0039): **every robot that moves in the task must
declare `"honours": ["min_person_distance"]`** in the world, otherwise the run fails before it starts with **`S003`**, and the check
shows nothing about whether the robot keeps the distance. RoboLang has no real-time loop and no model of a person or a route: the robot's
controller keeps the separation. A run that passes the check is recorded as `checked_against_world_not_enforced`. The request does not
make a program safe near people, and it is never the only protection of a person.

## 5. The world: world file 1.10 and the simulation (X6)

A sensor's `measures` may list **`person_distance`** with a `range` and an `uncertainty`, each a distance (`{ "value": "10", "unit": "m" }`;
`m`, `cm` or `mm`; the uncertainty may be 0). A robot's `honours` may list **`min_person_distance`**. A top-level list **`people_events`**
holds `{ "at": { "value": "40", "unit": "s" }, "near": "stop_b", "distance": { "value": "2", "unit": "m" } }`: from `at` on (`at` may be
0), the nearest person to a robot at location `near` is `distance` away. **People are scheduled events, not entities** and there is no
motion model:

- a reading takes the **latest event at the robot's place that has begun** (`at` up to the instant of the reading; an event at 0 is there at
  the first reading); a place with no event has nobody;
- a person **leaves** by a later event at the same place with a distance beyond the sensor's range;
- a distance above the sensor's range is nobody detected, as above;
- a person at another place is not read by a robot elsewhere; events at one place do not change another.

The world shown to the model lists the sensors that detect people, with their range, **and never the events**: they are the hidden
situation, as the property values of objects are (0036). Only paths decide a program (set 18). **Only waits take time**, so the same
rules of time as before apply (a `move` takes none): a reading is taken between steps, at the instant of the step.

## 6. What 2.9 cannot say (X10)

Decline each as inexpressible:

- **naming or identifying a person**, "hand it to Ana", "the person who called", "the visitor" (**G-PERSON**: people as individuals);
- **following** a person; **handing an object to a person**; **going to the nearest person** (a distance is not a place) (G-PERSON);
- **a separation from one person among several**, and a separation under 0.5 m (G-PERSON; `E339`);
- **a person's pose or intent**, "about to reach", "walking towards the robot" (**G-PREDICT**: a prediction no distance reading gives);
- **stopping "the moment" someone steps in during a move**, and "avoid busy areas" while it drives (**G-INTERRUPT**): a reading is taken
  **between steps**, never inside one; a check before or after a move is another request.

Do not drop the people: a request that says "if a person is near" is never a plain move, a fixed `wait for`, or a region of the world; a
threshold, a unit and a direction the request does not state are never invented, and a `person_distance` is never added when the request
names no person.

## 7. Static rules (`validate`)

1. In a file below 2.9, `measure r person_distance` is `E217`, `person_distance r using S` is `E204` and `@safety min_person_distance` is
   `E207`.
2. `measure r person_distance using S as d;` needs `using` and `as` in that order (`E201`; an `of` is `E201`: a person is never named);
   the robot is a robot parameter and the sensor a sensor parameter (`E303`, `E304`; a quoted sensor `E310`); the binding is new (`E318`).
3. A person distance is compared with `<`, `<=`, `>`, `>=` (`E320` otherwise), against a literal in `m`, `cm` or `mm` (`E319` for another
   unit, `E206` for a number with no unit) or a binding of kind `person_distance` (`E319` for another kind).
4. `person_distance r using S` is live: only in a `wait until` and a mission's `until` (`E322`).
5. `@safety min_person_distance D;` has a distance in `m`, `cm` or `mm` (`E206`), at least 0.5 m (`E339`), at most once (`E306`).
6. A mission with only an `until` on a person distance has no bound (`E325`).

## 8. Task IR and Mission IR

A 2.9 file compiles to **Task IR 1.16** ([ir-schema-v1.16.md](ir-schema-v1.16.md)) with `language_version` `2.9`: one step kind,
`read_person`, one comparison operand, `person`, and one safety kind, `min_person_distance`. A file with a mission compiles to
**Mission IR 1.9**, which holds Task IR 1.16 tasks ([mission-ir-v1.0.md](mission-ir-v1.0.md)). The reader re-validates both in full
([ir-reader-v0.1.md](ir-reader-v0.1.md)).

## 9. Core, backends and delegation (X7)

Core is unchanged. **No backend reports people yet**, so `delegate`, `export-goal` and the ROS 2, G1 and Isaac OS backends refuse a task
that reads a person or asks for a separation:

- `delegate`: the reason `people_unsupported` for a library task (checked right after `no_goal`, before `together_unsupported`), and
  **`X611`** (exit 6) for a task of the AI; `export-goal`: `X611`;
- the ROS 2 / Gazebo, G1 and Isaac OS backends: **`S519`**, before any motion and **before any other refusal** (a binding, a robot of
  another site, a `measure`) that could reject the task for another reason.

## 10. Safety (X8)

**Hazard H34** ([safety case](../docs/safety-case-draft.md)): a missed detection lets a robot act next to a person it did not see.
Controls: an unknown reading fails closed (`S232`, `S233`, `S261`, `S402`); the uncertainty makes a comparison near the threshold
unknown; the sensor's range is explicit, and a limit beyond it is unknown rather than assumed; the separation request is the
controller's job and never enforced by RoboLang (X5, LE-13); RoboLang is **never the only protection of people**; 2.9 is **simulation
only** (X7). A person may not be detected at all: a distance read with "nobody in range" says only that the sensor saw nobody.

## 11. Diagnostics

| Code | Stage | Meaning |
|---|---|---|
| `E201` | syntax | (existing) `measure r person_distance` is not followed by `using ... as`, or has an `of` |
| `E204` | syntax | (existing) `person_distance r using S` in a file below 2.9 |
| `E206` | syntax | (existing) a person distance compared with a number that has no unit; `min_person_distance` with no unit |
| `E207` | syntax | (existing) `@safety min_person_distance` in a file below 2.9 |
| `E217` | syntax | (existing) `person_distance` in a file below 2.9 |
| `E303`, `E304`, `E310` | static | (existing) the robot or the sensor of a reading is not declared, or not of the right type |
| `E306` | static | (existing) a second `min_person_distance` |
| `E317`, `E318` | static | (existing) a binding that is not visible, or that has a taken name |
| `E319` | static | (existing) a person distance compared with another unit or another kind |
| `E320` | static | (existing) `==` or `!=` on a person distance |
| `E322` | static | (existing) `person_distance r using S` outside a `wait until` and a mission's `until` |
| `E325` | static | (existing) a mission with no bound but a person `until` |
| **`E339`** | static | **new:** `@safety min_person_distance` below 0.5 m |
| `S003` | authorization | (existing) a robot that moves does not declare that it honours `min_person_distance` |
| `S231` | run | (existing) the sensor of a reading is not on the robot |
| `S232`, `S233` | run | (existing) the sensor is not working (unavailable, or availability unknown): fails closed |
| `S234` | run | (existing) the sensor does not declare `person_distance` |
| `S261` | run | (existing) an `if` on an unknown comparison, including a limit above the sensor's range |
| `S402` | mission | (existing) an `until` on a person distance is unknown |
| **`S519`** | backends | **new:** ROS 2, G1 and Isaac OS refuse a person reading or a separation request before any motion |
| **`X611`** | delegate, export-goal | **new:** the task reads or asks about people; refused before anything is sent (exit 6) |
| **`I239`** | IR reader | **new:** a `min_person_distance` below 0.5 m in Task IR 1.16 (the rule of `E339`) |

In the IR reader the other forms are `I114` and `I115` (a `person` operand, a `read_person` step or the safety kind in an older schema),
`I117`, `I203`, `I204`, `I206`, `I210`, `I220`, `I221` and `I223`. `E213` lists `1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1,
2.2, 2.3, 2.4, 2.5, 2.6, 2.7, 2.8 and 2.9`.

## 12. Compatibility

Nothing changes for 1.1 to 2.8 files, their IR, their run records or their world files. World files 1.0 to 1.9 serve a 2.9 task as
before; a sensor in them does not detect people (`S234`), and a robot in them honours no separation (`S003`). World file 1.10 is 1.9 plus
the `person_distance` measure, the `min_person_distance` ability and `people_events`, and nothing else.
