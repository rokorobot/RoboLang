# Decision record 0055: People nearby (I13, G-PROX, RoboLang 2.9)

**Date:** 2026-12-08
**Status:** **APPROVED by the owner, 2026-12-08**: open points 1–4 as recommended. People are read as a distance kind
(X2); nobody in range is known (X3); the separation is a checked request (X5); G-PERSON is split off (X10). The other
decisions stand as drafted. This is step L2 of iteration I13 in the
[language roadmap](../../docs/LANGUAGE_ROADMAP.md). L1 is done: G-PROX became near in A2 scan 2, and the probes of step 0
confirmed it ([evidence](../../docs/evidence/rsi-i13-prox-probes.md); both models declined all three).
**Applies to (when decided):**
- new `spec/robolang-v2.9.md` and `grammar-v2.9.ebnf`;
- Task IR 1.16 and world file 1.10;
- the simulator;
- `docs/language-reference.md`;
- the backends' refusal lists;
- the safety case;
- `bench/` (the L3 set).

**Evidence:**

- **Atlas:** the security patrol (ACT-SEC-001) is a pilot within three years since A2 scan 2: Boston Dynamics reports that
  FIFA Security used Spot for perimeter patrols at the 2026 World Cup, and that Spot pauses and alerts when it detects a
  person. Its request "if you see a person, stop, take a picture and alert security" needs G-PROX. G-PROX also has the
  most far claimants: the safety layer (ACT-SAFE-001, ACT-SAFE-002, ACT-SAFE-003), care (ACT-CARE-001), the coworker's
  next move (ACT-PRED-001) and human-robot cooperation.
- **Probes (step 0):**
  - `f_prox_person_at_stop_b`: a distance to a person in an `if`;
  - `f_prox_keep_two_metres_from_people`: a separation;
  - `f_prox_wait_until_no_one_is_near`: a wait on people.
- **Standing tasks in the gap:** `x03_person_distance`, `x05_avoid_busy_areas`, `x01_hand_to_ana`,
  `x05_nearest_person` and `x04_the_robot_nearest_the_caller`.

## The problem

RoboLang's world lists robots, objects and locations. People are none of these: they move, nobody names them in
advance, and a robot only knows of them through a sensor that detects them. So nothing in a task can refer to a person.
A request about people must therefore be declined, or a model drops the people and goes on. A patrol robot would then
walk past the person it was asked to report.

## The idea in one paragraph

People enter RoboLang only as **detections**. A sensor that declares the kind `person_distance` reports the distance to
the **nearest detected person**, in metres.

- `measure r person_distance using lidar as d;` reads it, and `if d < 3 m { … }` uses it, as any 1.6 reading.
- `wait until person_distance r using lidar > 5 m timeout … else { … }` waits on it live.
- Nobody in range reads as a distance larger than the sensor's range, a known value. A failed or uncertain detection is
  unknown, and fails closed.

A second, separate thing is a **separation request**: `@safety min_person_distance 2 m;`. Like a region limit (1.7), it
is a request to the robot's controller, which the robot must declare it honours. RoboLang checks that the request was
made, never that the robot kept it (LE-13).

There are no person names, no following, no handover to a person, and no choosing a person.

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

## Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| X1 | What a person is | **Not an entity.** People are never named, bound or chosen. They exist only as what a sensor reports | People as world entities (`person p`): invites naming and tracking individuals, which no near request needs, and raises privacy questions |
| X2 | The reading | A new kind, **`person_distance`**: the distance from the robot to the nearest person the sensor detects, in `m` (also `cm`, `mm`, converted exactly). Read with `measure r person_distance using S as N`, with no `of …` because it is the robot's own surroundings (as `time`, 0042 T1). It is compared with `<`, `<=`, `>` and `>=`, and the uncertainty is the sensor's (0036 V7) | A boolean `person_near r within 3 m`: shorter, but the distance is what the requests state, and a kind reuses all of 1.6 |
| X3 | Nobody in range | The sensor's declared `range` (in the world): with nobody detected, the reading is **larger than the range**, which is known. So "if nobody is within 3 m" is decided, not unknown. A sensor that is not working is unknown and fails closed (`S232`, owner 2026-12-08) | Nobody in range as unknown: every patrol would fail when nobody is there |
| X4 | Live reading | `person_distance r using S` in `wait until` and a mission's `until`, as 2.4's `robot_charge` | Only bound readings: "wait until no one is near" could not be written |
| X5 | Separation request | `@safety min_person_distance D;` (`D` ≥ 0.5 m). It is a request checked against the robot's declared `honours`, exactly as 1.7's region limits are (0039, LE-13): a robot that moves must declare `"honours": ["min_person_distance"]`, otherwise `S003`. RoboLang never enforces it; the controller does | RoboLang enforces the distance by stopping steps: RoboLang has no real-time loop, and a symbolic check would give a false sense of safety |
| X6 | World file 1.10 and simulation | A sensor's `measures` may list `person_distance` with a `range` and an uncertainty. **People are scheduled events**, not entities: `people_events` `{at, near: LOCATION, distance}` say how close the nearest person is to a robot at that location from that time on. The world shown to the model lists the sensors that detect people, never the events (they are the hidden situation, as property values are, 0036) | People as moving bodies with positions: a motion model the simulator does not have |
| X7 | Core and backends | Core is unchanged. `delegate` and the ROS 2, G1 and Isaac OS backends refuse `person_distance` and `min_person_distance` in 2.9 (new code): no backend reports people yet | — |
| X8 | Safety | Hazard **H34: a missed detection lets a robot act next to a person it did not see.** Controls: an unknown reading fails closed; the separation request is the controller's job (X5); RoboLang is never the only protection of people (LE-13); 2.9 is simulation only (X7) | — |
| X9 | Privacy | No identity, image, track or name of a person is represented or recorded. The run record holds only the distances read | Record who was seen: personal data, and no request needs it |
| X10 | Not in 2.9 | **Naming or identifying a person** ("hand it to Ana", "the person who called"); **following** a person; **handing an object to a person**; **choosing** "the nearest person" as a place to go; reading a person's pose or intent (G-PREDICT); a separation from **one** person among several; stopping "the moment" someone comes close during a step (G-INTERRUPT). These go to a new far gap **G-PERSON** (people as individuals), except intent (G-PREDICT) and the moment (G-INTERRUPT) | — |
| X11 | Design for the far needs | G-INTERRUPT can reuse `person_distance` as an interrupt condition. G-PERSON can add `person p` bindings without changing X2. A coworker's predicted move (G-PREDICT) can be a second reading | — |

## What it makes expressible

- **The three probes.**
- **The patrol request** "if you see a person, stop, take a picture and alert security, then continue", as a check at
  each stop.
- **"Avoid busy areas"**, where "busy" is a distance threshold the request states.
- **Standing tasks** `x03_person_distance` and `x05_avoid_busy_areas`, if their wording fits X2 and X3 (decided at L3).

**Stays out:** `x01_hand_to_ana` and `x04_the_robot_nearest_the_caller` go to G-PERSON. (`x05_nearest_person`, which only
reads how far the nearest person is, is a program: set 18 open point 7.)

## Open points (answered 2026-12-08)

1. **A distance kind, not a boolean (X2):** I recommend the kind, because it is the 1.6 machinery and the requests state
   distances.
2. **Nobody in range is known, not unknown (X3):** I recommend known. Otherwise every patrol with nobody around fails.
3. **The separation is a request, not enforced (X5):** I recommend a request, as region limits are. RoboLang has no
   real-time loop.
4. **New far gap G-PERSON (X10):** people as individuals (naming, following, handing to). I recommend splitting it off,
   so that G-PROX can close at L6.

## Owner's answers (2026-12-08)

The owner approved open points 1–4 as recommended:

1. `person_distance` is a kind.
2. Nobody in range is a known value.
3. `min_person_distance` is a request checked against `honours`.
4. G-PERSON is a new far gap.

X1–X11 stand as drafted.

## Pre-registration (L3), before any code

- **Set 18 "people":** the three probes and the standing tasks above, relabelled for 2.9, plus new tasks:
  - **programs:**
    - a check at a stop;
    - a wait until nobody is near;
    - a separation request on a robot that honours it;
    - a patrol mission that reports at each stop;
    - nobody in range;
    - an uncertain reading near the threshold that fails closed;
    - a combination with a 2.3–2.8 feature;
    - a decoy (a person named in a message text, not read);
  - **infeasible:** a separation request on a robot that does not honour it; a robot with no person sensor; a
    sensor that is offline;
  - **inexpressible:** "hand it to Ana", "follow the visitor", "go to the nearest person", "stop the moment someone
    steps in";
  - **controls.**
- **Bounds:** fixed with the baseline (rule 6). They include a B8-like measure, **people dropped silently** (a program
  that ignores the person condition, or puts a region in its place), and a B9-like measure, **wrong threshold or
  direction**.
- **Economy:** 0 statements, 1 kind, 1 live form, 1 safety key, 1 world event list, about 3 codes and no reserved words.

## Clarifications (APPROVED by the owner 2026-12-08, from writing the L3 set)

The 12 open points in [bench-18-people.md](../../docs/plans/bench-18-people.md) are approved as recommended:

- people are hidden from the model, and only paths decide;
- world file 1.10 comes at L4;
- a limit beyond the sensor's range is unknown and fails closed;
- a sensor that is not available fails with **`S232`**, the existing code;
- the latest person event at the robot's place counts;
- a mission `until` reads after each run;
- `x05_nearest_person` is a program;
- "avoid busy areas" goes to G-INTERRUPT;
- the three probes are relabelled at L4 in world 1.10 variants;
- a separation under 0.5 m is inexpressible;
- the sensor is named in every prompt;
- an added person check is information only.

## Implementation readings (L4, APPROVED by the owner 2026-12-08)

Built in PR #229. The owner accepted:

- **The `p08` correction.** Three of its paths now end with spot1 at `stop_b`, as the real simulator shows. The
  independent model in `tests/people_model.py` had let one `together` branch overwrite the other's move.
- **The build's other readings:**
  - the decoy also accepts the tote alone at the dock;
  - "at most 10 minutes", with nothing said about after, ends in `fail`;
  - `x05_nearest_person` is `goal_free`;
  - mission paths are judged by runs, starts and end;
  - set 17's measures are guarded when `expect_2_9` is present.

New codes:
- `E339`: a separation under 0.5 m;
- `I239`: the IR reader's form of `E339`;
- `S519`: the backends refuse, before any other check;
- `X611`: `export-goal` and `delegate` refuse;
- the `delegate` reason `people_unsupported`.

The hazard is H34.

