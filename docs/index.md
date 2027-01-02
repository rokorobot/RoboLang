# RoboLang

RoboLang is a task language for robots, written mainly by AI systems and reviewed by people.
A task declares what must be true before it starts, the **goal** it must achieve, the steps to
take, and safety limits. RoboLang checks the task statically and runs it in a deterministic,
symbolic simulation. A run **succeeds only when the goal is verified** in the final world, not
merely because the steps ran.

- **Available today** (package `robolang` 0.21.0): RoboLang 1.1 to 2.13 with a validator,
  Task IR 1.0 to 1.20, Mission IR 1.0 to 1.13, a symbolic simulator with reproducible run records,
  and frozen RoboLang Core 0.1, 0.2, and 0.3 messages: `export-goal` sends a task's goal (with
  `in_state` and task-level region/person/force constraints in Core 0.3), and `delegate` hands it
  to a robot, enforces normative constraint honouring, and accepts success only after checking the
  signed evidence. All of it runs in simulation.
- **Not available:** physical robot execution and network transport. Unreleased work on `main`
  adds optional Ed25519 signatures (`robolang[ed25519]`) and a signed authorization chain for
  physical runs, which still always refuses (`A731`).

> ⚠️ **Simulation only.** Physical robot execution is not implemented or authorized. RoboLang
> does not replace ROS 2, MoveIt 2, Nav2 or hardware safety controllers. Do not run it against
> real hardware.

The [README](https://github.com/rokorobot/RoboLang#readme) has the full overview, command table
and roadmap. A [map of the documentation](overview.md) lists every specification and plan.

## Quickstart

You need Python 3.11 or newer. No ROS 2, no robot, no other packages.

```bash
python -m pip install robolang
robolang reference          # the language reference: everything a task author needs
robolang example            # writes fetch.rob and world.json
robolang validate fetch.rob --world world.json
robolang simulate fetch.rob --world world.json
```

`simulate` prints `simulation only: run sim-…: SUCCEEDED`, then the run record as JSON. If the
goal is false after the last step, the run fails (`S301`) even though every step ran.

## Example task

```rob
robolang 1.6;

task fetch(robot r, object box, location src, location dst) {
    pre { robot_ready r; }
    goal { object_at box dst; }
    plan {
        move r to src;
        grasp r box;
        move r to dst;
        place r box at dst;
    }
}
```

A world file lists the locations, robots and objects and binds each task parameter to one of
them ([format](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)).
The language also has typed sensors (1.3), bounded `if`/`else` (1.4), step failure handlers
(1.5) and measured values with units and uncertainty (1.6).

The simulator tracks symbolic facts only: no motion planning, kinematics, collisions or physics.
`@safety` limits are checked against the robot profile and recorded, never enforced. A
simulation result is not evidence that a task is safe on hardware.

## Status

| Area | State |
|---|---|
| Language 1.1 to 2.13, validator, Task IR 1.0 to 1.20, Mission IR 1.0 to 1.13 | Delivered (release 0.21.0); 1.4 to 2.13 accepted on pre-registered benchmark sets 3 to 22 (all 12 original near gaps plus I13–I17 closed) |
| Symbolic simulation (`simulate`, `validate --world`) | Delivered |
| Core 0.1 reference simulation | Implemented, gate 1 signed off 2026-10-27 |
| Core 0.2 | Frozen 2026-10-30, opt-in with `--core 0.2` |
| Core 0.3 (`in_state`, safety constraints + normative honouring, `approval_sha256`; `0063`) | Frozen 2027-01-01, opt-in with `--core 0.3`; empirically verified vs Gemini ER 2 (`0064`) |
| Gate 2 independent interoperability | Passed 2026-11-10: an independent Core 0.2 implementation passes 25/25 cases |
| `.rob` → Core bridge (`export-goal`, `delegate`) | Delivered in simulation (Core 0.1, 0.2, and 0.3) |
| Physics simulation backends (ROS 2 Gazebo UR5e, Unitree G1 MuJoCo, NVIDIA Isaac OS WBC, dimOS G1) | Optional, repository only, simulation only; Gazebo, G1, Isaac OS phase 3 + K5, and dimOS G1 accepted |
| Open-weight model benchmark (`0050`) | OpenAI-compatible provider merged; M1–M9 pre-registration approved 2026-12-07 |
| Physical execution & bench pilot (`0038`, `0047`) | Not authorized (`A731`). Safety case draft (33 hazards) and authorization 0.2 built; OpenManipulator-X bench pilot approved (steps 1–2 done) |

## Where to go next

- [Language reference (2.13)](language-reference.md): what `robolang reference` prints
- [RoboLang 2.13 language specification](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.13.md)
- [Simulation semantics, world file and run record](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)
- [Core 0.3](https://github.com/rokorobot/RoboLang/blob/main/spec/core-v0.3.md) and
  [`delegate --core 0.3`](https://github.com/rokorobot/RoboLang/blob/main/spec/delegate-core-0.3.md)
- [Strategy](STRATEGY.md), [development plan](DEVELOPMENT_PLAN.md) and [development steps](development-steps.md)
- [Language evolution strategy](LANGUAGE_EVOLUTION.md), its [rules](LANGUAGE_EVOLUTION_RULES.md) and the
  [humanoid activity plan](plans/humanoid-activities.md) by direction, which ranks what the language needs next, and the
  [language roadmap](LANGUAGE_ROADMAP.md)
- [Safety case draft](safety-case-draft.md) and
  [physical-run authorization 0.2](https://github.com/rokorobot/RoboLang/blob/main/spec/authorization-v0.2.md)
- [Legacy RoboLang v1](legacy-v1.md): the original interpreter, the experimental ROS 2 adapter
  and the v1 PDF guides, kept as history
