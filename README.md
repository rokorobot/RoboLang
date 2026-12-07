<p align="center">
  <img src="https://img.shields.io/badge/version-v0.14.0-blue?style=for-the-badge" alt="version"/>
  <img src="https://img.shields.io/badge/python-3.11%2B-brightgreen?style=for-the-badge" alt="python"/>
  <img src="https://img.shields.io/github/license/rokorobot/RoboLang?style=for-the-badge" alt="license"/>
  <img src="https://img.shields.io/github/stars/rokorobot/RoboLang?style=for-the-badge" alt="stars"/>
  <img src="https://img.shields.io/github/forks/rokorobot/RoboLang?style=for-the-badge" alt="forks"/>
</p>

<p align="center">
  <b>RoboLang</b> — An AI-native language and interoperability foundation for robots.<br/>
  Built by <a href="https://github.com/rokorobot">@rokorobot</a>
</p>
<p align="center">
  <img src="https://raw.githubusercontent.com/rokorobot/RoboLang/main/docs/robolang_banner.png" width="600" alt="RoboLang Logo"/>
</p>

---

# RoboLang

**An open, checked language between AI and robots.**

When an AI system turns a request such as *"bring the tray to the pass once it has cooled below
60 °C"* into robot actions, RoboLang is the layer in between. The model writes a short task;
RoboLang checks it before anything moves, runs it, and reports success **only when the goal is
verified from observations**, never because the steps merely ran. When a request cannot be
expressed or done safely, the right answer is to decline, and RoboLang measures whether models do.

A task declares what must be true before it starts, the **goal** it must achieve, the steps to
take and its safety limits. Anything uncertain, stale or unknown fails closed.

### Why it exists

Models can already write robot code. The dangerous failure is a program that looks right, passes
every check and quietly does less than was asked. RoboLang is built to make that failure rare and
**measurable**: a closed, versioned vocabulary; static checks before a run; goals verified after
it; and a public benchmark that counts silent failures (half-programs, unsafe continuation after a
timeout, an `inspect` used where a reading was asked for) for every language change.

### What exists today (open source, Apache 2.0)

- **The language**, versions 1.1 to 2.7, on PyPI (`pip install robolang`, release 0.14.0): formal
  grammars, versioned Task IR (1.0–1.14) and Mission IR (1.0–1.7), a validator, a deterministic
  simulator, 53 decision records and about 5,600 tests.
- **An AI authoring benchmark** (`bench/`): 18 task sets (sets 1–16 plus `ask` and `future`), each
  pre-registered with its expected answers and a baseline before the language changes, then an
  acceptance run after it.
- **The same `.rob` file in four simulation stacks**: symbolic; Gazebo with a UR5e arm through
  ROS 2 and MoveIt 2; MuJoCo with a Unitree G1 humanoid; and NVIDIA Isaac OS whole-body control
  over MuJoCo (phase 3 walking acceptance passed). Verdicts come from camera and sensor
  observations, never from simulator ground truth.
- **RoboLang Core 0.2**, an open specification for AI-to-robot and robot-to-robot messages. An
  independent implementation, written from the frozen documents alone, passed all 25
  interoperability cases (gate 2).

### Where it goes next

- **Concurrency (I12 `G-CONC`).** Multi-robot concurrency is the final near-term gap on the
  [language roadmap](https://github.com/rokorobot/RoboLang/blob/main/docs/LANGUAGE_ROADMAP.md).
- **Open models.** The OpenAI-compatible provider is built and nine open-weight models (M1–M9,
  4B to 2.8T) are pre-registered and approved ([0050](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0050-open-model-evaluation.md));
  a small-model pilot and full 3-repeat sweep follow once compute funding is approved.
- **Physics at scale.** More scenes, repeated runs and manipulation across Gazebo, MuJoCo and
  NVIDIA Isaac OS ([0051](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0051-isaac-os-execution-backend.md)).
- **First hardware.** A low-energy bench pilot (an OpenManipulator-X arm,
  [0047](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0047-low-energy-bench-pilot.md))
  is approved (steps 1–2 done). It runs only behind a signed safety case, after owner standards
  checks, commissioning and with a person granting every run.

> ⚠️ **Simulation only.** Physical robot execution is not implemented or authorized. RoboLang
> does not replace ROS 2, MoveIt 2, Nav2 or hardware safety controllers. Do not run it against
> real hardware.

Created and maintained by **Robert Konecny (@rokorobot)**. Licensed under Apache 2.0.

## Quickstart

You need Python 3.11 or newer. No ROS 2, no robot, no other packages.

```bash
python -m pip install robolang
robolang reference          # the language reference: everything a task author needs
robolang validate FILE.rob
robolang example            # writes fetch.rob and world.json, the two files below
```

### A verified run in two files

Nothing but the installed package is needed. `robolang example` writes both files into the current
directory (or `robolang example DIR`); or save this task as `fetch.rob`:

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

and this world as `world.json`. A world file lists the locations, robots and objects, and binds each
task parameter to one of them
([format](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md#3-world-file-schemas-10-and-11)):

```json
{
  "world_schema": "robolang.sim.world",
  "world_schema_version": "1.2",
  "locations": ["home", "shelf", "table"],
  "robots": { "arm1": { "ready": true, "location": "home", "gripper": true } },
  "objects": { "box1": { "present": true, "location": "shelf" } },
  "tasks": { "fetch": { "bindings": { "r": "arm1", "box": "box1", "src": "shelf", "dst": "table" } } }
}
```

```bash
robolang validate fetch.rob --world world.json
robolang simulate fetch.rob --world world.json    # stderr: simulation only: run sim-…: SUCCEEDED
```

Delete the `place` line and run `simulate` again: every step still succeeds, but the run ends
`FAILED (S301): a goal condition is false after the last step`.

**Tried it?** If the quickstart took you more than ten minutes, or you got stuck anywhere,
[open an issue](https://github.com/rokorobot/RoboLang/issues/new) and say where. First-run friction is a bug here.

### More examples

The examples and test worlds live in the repository:

```bash
git clone https://github.com/rokorobot/RoboLang.git
cd RoboLang
python -m pip install .     # or use the robolang installed from PyPI

robolang validate examples/handover.rob
robolang inspect  examples/handover.rob --json
robolang simulate examples/handover.rob --world examples/world.json
```

`simulate` prints `simulation only: run sim-…: SUCCEEDED`, then the run record as JSON. The
same commands work from a clone without installing: `python src/robolang validate FILE.rob`.
Add `--world WORLD` to `validate` to also catch, before any simulation, failures a run would certainly hit
in that world: a speed limit above the robot's profile, a grasp without a gripper, a sensor on another robot.

Bind task parameters on the command line instead of in the world file (`FILE` comes first):

```bash
robolang simulate examples/handover.rob --world examples/world.json \
    --bind arm=arm1 mobile=amr1 box=box1 src=shelf handoff=handoff dst=table zone=handoff_zone
```

| Command | What it does | Exit status |
|---|---|---|
| `reference` | Prints the tested RoboLang 2.8 language reference shipped in the package | 0 |
| `example [DIR]` | Writes the sample task `fetch.rob` and world `world.json`; never overwrites a file | 0 written, 2 a file exists |
| `validate FILE` | Checks the file and prints **every** diagnostic (up to 50) as `file:line:column: error[CODE]: …` | 0 valid, 1 invalid, 2 usage error |
| `inspect FILE [--json] [--task NAME]` | Validates, then shows the tasks as text or as Task IR JSON | as `validate` |
| `simulate FILE --world W [--task NAME] [--bind P=ID …]` | Runs one task against a world file in a symbolic simulation; the same inputs give a byte-identical run record | 0 succeeded, 1 invalid source, 2 usage, 3 invalid world, 4 failed, 5 cancelled |
| `export-goal FILE --world W --from AGENT [--to ROBOT] [--bind P=ID …] [--core 0.2]` | Turns a 1.3 task's goal into a signed Core 0.1 `propose_goal` message (simulation-only signature) | 0 printed, 1 invalid source, 2 usage, 3 invalid world, 6 goal has no Core form |
| `delegate FILE --world W --from AGENT --to ROBOT [--plans PATH …] [--lease D]` | End to end: the planner sends the task's goal; the robot matches it (in any order) to a plan in its own `.rob` library, runs it, and returns a Core outcome; the planner checks the evidence itself. A plan with a second robot brings it in as a peer: commitment with a lease, then custody transfer before the peer's steps ([spec](https://github.com/rokorobot/RoboLang/blob/main/spec/delegate-v0.2.md)) | 0 verified success, 4 failed or unknown, 7 rejected; others as `export-goal` |
| `arch02 --scenario S --cases C --case NAME` | Runs one case of the Core 0.1 reference scenario (AI planner, arm and mobile robot exchanging signed messages) | 0 ran, 2 usage, 3 invalid input |

Every command that reads a `.rob` file also reads Task IR JSON instead: `--ir FILE.json`. The IR is
re-validated from scratch; its version claims are never trusted ([spec](https://github.com/rokorobot/RoboLang/blob/main/spec/ir-reader-v0.1.md)).

Validation and simulation say nothing about whether a task is safe on a real robot.

## The language

```rob
robolang 1.3;

task handover(robot arm, robot mobile, object box, location src, location handoff, location dst, region zone) {
    @safety max_speed 0.5 m/s;

    pre {
        robot_ready arm;
        robot_ready mobile;
        object_exists box;
    }

    goal {
        object_at box dst;
    }

    plan {
        move arm to src;
        grasp arm box;
        move arm to handoff;
        place arm box at handoff;
        communicate arm to "fleet" with "BOX_AT_HANDOFF";
        wait until region_clear zone timeout 30s;
        move mobile to handoff;
        grasp mobile box;
        move mobile to dst;
        place mobile box at dst;
    }
}
```

- **Parameters are typed** (`robot`, `object`, `location`, `region`, `sensor`) and bound to
  world IDs at run time, so one task runs in many worlds.
- **Goals decide success.** After the plan, every `goal` condition is checked against the final
  world: all true → `SUCCEEDED`; any false → `FAILED` (`S301`); otherwise unknown → `FAILED`
  (`S302`). Goal conditions: `object_at`, `robot_at`, `holding`, plus every precondition form.
- **Preconditions fail closed.** Logic is three-valued: a `false` or `unknown` condition stops
  the run.
- **Steps:** `move`, `grasp`, `place`, `inspect … using`, `wait for`, `wait until … timeout`,
  `communicate`. Plans are sequential.
- **Versions:** unmarked files are 1.1. `robolang 1.2;` adds `and`, `or`, `not`.
  `robolang 1.3;` adds the required `goal` block, the outcome conditions and `sensor`
  parameters. `robolang 1.4;` adds bounded `if`/`else` and `fail`; `robolang 1.5;` adds step failure
  handlers (`<step> else { ... }`); `robolang 1.6;` adds measured values (`measure`, comparisons).
  `robolang reference` teaches 2.8; `robolang 1.7;` adds region limits (`@safety no_go_region R;`, `@safety in_region R;`); `robolang 1.8;` adds declared actions (`do r open door;`, `in_state door "open"`); `robolang 1.9;` adds clock readings (`measure r time as t;`, `22:00`, `clock_time`); `robolang 2.0;` adds missions (`mission`, `repeat`, `run`, `until`, `on failure`); `robolang 2.1;` adds incoming messages (`message_received "line" with "DOCKED"`, declared channels and senders in the world).
- **`@safety max_speed`** is checked against the robot's profile and recorded, never enforced.

Specifications: [1.1](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v1.1.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar.ebnf)),
[1.2](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v1.2.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v1.2.ebnf)),
[1.3](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v1.3.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v1.3.ebnf)),
[1.4](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v1.4.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v1.4.ebnf)),
[1.5](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v1.5.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v1.5.ebnf)),
[1.6](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v1.6.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v1.6.ebnf)),
[1.7](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v1.7.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v1.7.ebnf)),
[1.8](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v1.8.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v1.8.ebnf)),
[1.9](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v1.9.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v1.9.ebnf)),
[2.0](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.0.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.0.ebnf)),
[2.1](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.1.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.1.ebnf)),
[2.2](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.2.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.2.ebnf)),
[2.3](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.3.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.3.ebnf)),
[2.4](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.4.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.4.ebnf)),
[2.5](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.5.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.5.ebnf)),
[2.6](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.6.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.6.ebnf)),
[2.7](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.7.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.7.ebnf)),
[Task IR](https://github.com/rokorobot/RoboLang/blob/main/spec/ir-schema-v1.14.md), [Mission IR](https://github.com/rokorobot/RoboLang/blob/main/spec/mission-ir-v1.0.md), [simulation, world file and run record](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md).

## How it fits together

```text
.rob source ─ lexer + parser ─ validator ─ Task IR (JSON) ─┬─ symbolic executor ─ run record (JSON)
                                                          world file
```

| Component | Where |
|---|---|
| Lexer, parser, validator | `src/robolang/lexer.py`, `parser.py`, `validator.py` |
| Task IR | `src/robolang/ir.py` |
| Symbolic executor and run records | `src/robolang/sim/` |
| Core 0.1 message checks (schemas, canonical JSON, simulation-only signatures) | `src/robolang/core/` |
| Core 0.1 reference simulation | `src/robolang/arch02/` |
| Task IR reader and re-validator (CORE-1) | `src/robolang/ir_reader.py` |
| `.rob` → Core bridge, `export-goal`, `delegate` | `src/robolang/bridge.py`, `export_goal.py`, `delegate.py`, `delegate_peer.py` |
| Interoperability test harness (gate 2) | `src/robolang/interop/` (repository only: not part of the installed package) |
| CLI | `src/robolang/cli.py` |

**RoboLang Core 0.1** is a separate, draft layer: a JSON message envelope and capability
descriptor for AI-to-robot and robot-to-robot exchanges, with authority, custody and
evidence-backed outcomes. It runs only inside the `arch02` reference simulation.

The bridge from `.rob` to Core ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/goals-and-core-bridge.md)) is built, in simulation.
Goal conditions `object_at`, `robot_at` and `holding` map to Core `located_in` and `carried_by`
facts (`src/robolang/bridge.py`). `export-goal` sends a task's goal as a Core `propose_goal`,
and every 1.3 run record ends with `core_outcome`: a Core outcome with signed observations as
evidence. `delegate` closes the loop: the goal crosses as a Core message, the robot runs its
own `.rob` plan (plans never travel, Core decision R3), and the planner accepts `succeeded`
only after re-checking the signed evidence ([spec](https://github.com/rokorobot/RoboLang/blob/main/spec/delegate-v0.1.md)):

```bash
robolang delegate examples/handover.rob --world examples/world.json \
    --from rl:agent:planner-1 --to rl:robot:arm1 --plans examples/plans
# simulation only: delegate rl:goal:handover → rl:robot:arm1: succeeded (verified)
```

See
[Core 0.1](https://github.com/rokorobot/RoboLang/blob/main/spec/core-v0.1.md), the
[reference simulation](https://github.com/rokorobot/RoboLang/blob/main/spec/reference-simulation-v0.1.md) and
[RFC-001](https://github.com/rokorobot/RoboLang/blob/main/spec/architecture/rfc-001-ai-native-architecture.md).

## Limitations

- **Symbolic world only:** facts such as location, holding, readiness and region status. No
  motion planning, kinematics, collisions or physics. Only `wait` steps advance time.
- **Speed limits are recorded, not enforced.**
- **No hardware, no ROS 2 runtime, no network transport.** Core signatures are
  simulation-only.
- **No loops:** branching is bounded (`if`, 1.4) and a retry is written by nesting (1.5); unbounded loops and schedules stay with the orchestrator.
- The original v1 interpreter lives in [`legacy/`](https://github.com/rokorobot/RoboLang/blob/main/legacy/) as a compatibility fixture.
  It bypasses the validator, is never installed and only prints; its ROS 2 adapter was removed in 2026-11
  ([details](https://github.com/rokorobot/RoboLang/blob/main/docs/legacy-v1.md)).

## Status and roadmap

| Area | State |
|---|---|
| Language 1.1, 1.2 and 1.3 (goals, typed sensors), validator, Task IR | Delivered |
| Language 1.4 (bounded `if`/`else`, `fail`; [0027](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0027-bounded-branching.md)): `validate`, `inspect`, Task IR 1.3 | Complete in code: front end, `simulate`, `export-goal` and `delegate` run branching tasks (record 1.3, [simulation 12](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)), `validate --world` checks every path, language reference and benchmark scoring per path. Accepted 2026-10-30 on set 3 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-set3-acceptance.md)) |
| Language 1.5 (failure handlers `<step> else { ... }`; [0033](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0033-step-failure-handlers.md)): `validate`, `inspect`, Task IR 1.4 | Front end and simulation complete in code (record 1.4, [simulation 13](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)). Taught by the language reference and benchmark prompts; accepted 2026-11-09 on set 4 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-1-5-acceptance.md)) |
| Language 1.6 (measured values: `measure`, comparisons, live readings in `wait until`, typed `communicate`; [0036](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0036-lang-4-measured-values.md)): `validate`, `inspect`, Task IR 1.5, world file 1.2 | Front end, IR reader, `simulate` (record 1.5, [simulation 14](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) and `validate --world` complete in code. `delegate` and the ROS 2 backend refuse a `measure`. The language reference and benchmark prompts teach 1.6 since 0036 PR 2; accepted 2026-11-10 on set 5 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-1-6-acceptance.md)) |
| Language 1.7 (region limits: `@safety no_go_region R;`, `@safety in_region R;`; [0039](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0039-region-limits.md)): `validate`, `inspect`, Task IR 1.6, world file 1.3 | Front end, IR reader, `simulate` (record 1.6, [simulation 15](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) and `validate --world` complete in code. A region limit is a request, checked against the world and never enforced. `delegate`, `export-goal` and the ROS 2 backend refuse a task with one. The language reference and benchmark prompts teach 1.7 since 0039 L4; acceptance on set 6 is the next step ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/bench-6-regions.md)) |
| Language 1.8 (declared actions: `do r ACTION TARGET [to VALUE];`, `in_state X "label"`; [0040](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0040-declared-actions.md)): `validate`, `inspect`, Task IR 1.7, world file 1.4 | Front end, IR reader, `simulate` (record 1.7, [simulation 16](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) and `validate --world` complete in code. A `do` is a request to the robot's own controller, declared in its profile; only the goal's `in_state` counts. `delegate`, `export-goal` (a goal with `in_state`) and the ROS 2 backend refuse. The language reference and benchmark prompts teach 1.8 since 0040 L4; acceptance on set 7 is the next step ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/bench-7-actions.md)) |
| Language 1.9 (clock readings: `measure r time as t;`, `measure r elapsed as d;`, time literals `22:00`, live `clock_time` in `wait until`; [0042](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0042-clock-readings.md)): `validate`, `inspect`, Task IR 1.8, world file 1.5 | Front end, IR reader, `simulate` (record 1.8, [simulation 17](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) and `validate --world` complete in code. One day only; a `time` reading with no world clock fails closed (`S237`); a wait for a time that has already passed fails before the run (`S010`). The ROS 2 backend refuses a clock reading (`S510`). The language reference and benchmark prompts teach 1.9 since 0042 L4; acceptance on set 8 is the next step ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/bench-8-clock.md)) |
| Language 2.0 (missions: `mission NAME(params) { repeat ... { run task(args); } until ...; on failure { ... } }`; [0041](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0041-mission-layer.md)): `validate`, `inspect`, Mission IR 1.0, mission run record 1.0 | Front end, IR reader and `simulate --mission` ([simulation 18](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) complete in code. A mission runs tasks one after another in one world; every repeat has a hard bound; each task run is a complete verified run; the mission ends `completed`, `bounded`, `failed` or `stopped`. A robot never receives a mission: `export-goal`, `delegate` (`X607`) and the ROS 2 backend (`S514`) refuse it. The language reference and benchmark prompts teach 2.0 since 0041 L4; acceptance on set 9 is the next step ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/bench-9-missions.md)) |
| Language 2.1 (incoming messages: the condition `message_received "CH" with "TEXT"` in `pre`, `if`, `wait until` and a mission's `until`; [0043](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0043-incoming-messages.md)): `validate`, `inspect`, Task IR 1.9, Mission IR 1.1, world file 1.6 | Front end, IR reader, `simulate` (record 1.9, [simulation 19](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) and `validate --world` complete in code. A message counts from the start of the run and only from a sender the world declares for its channel; a world with no channels has no message service and fails closed; never in a goal. Delivery, "for each message", the content of a message and patterns are not in 2.1. `delegate` (`X608`) and the ROS 2 backend (`S515`) refuse a message wait. Taught since 0043 L4: the language reference and the benchmark prompts teach 2.1; acceptance on set 10 is the next step ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/bench-10-messages.md)) |
| Language 2.2 (more measured kinds: `fill`, `confidence`, `pressure` and `count` in `measure r KIND of X using S as N`, and the unit `%`; [0044](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0044-more-measured-kinds.md)): `validate`, `inspect`, Task IR 1.10, Mission IR 1.2, world file 1.7 | Front end, IR reader and `simulate` (record 1.10, [simulation 20](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) complete in code. `fill` and `count` may be read of an object or a location; a count is exact (`==`, `!=`, no unit); a pressure converts exactly between `Pa`, `kPa` and `bar`; `confidence` is the sensor's confidence in the label it reports. No new statement or reserved word. A kind no sensor declares, a reading of a person or of the robot itself, counting and acting on each object, and arithmetic on readings are not in 2.2. `delegate` and the ROS 2 backend refuse any `measure`. Taught since 0044 L4: the language reference and the benchmark prompts teach 2.2; acceptance on set 11 is the next step ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/bench-11-kinds.md)) |
| Language 2.3 (choosing at run time: `choose TYPE NAME from CANDIDATES [where C] [nearest to X \| farthest from X] else { ... }`; [0045](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0045-choosing-at-run-time.md)): `validate`, `inspect`, Task IR 1.11, Mission IR 1.3, world file 1.8 | Front end, IR reader, `simulate` (record 1.11, [simulation 21](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)), `export-goal` and `delegate` complete in code. A name is bound to one robot, object or location from a list, `objects at L` or `robots`, filtered by a world fact (`where`), ordered by straight-line distance between positions (world file 1.8 `position`) and with an `else` that ends in `fail`; a goal names the entity chosen; each run of a mission chooses afresh. `choose` never reads a value; choosing by a reading, acting on each member, detecting unlisted objects and choosing a person are not in 2.3. `export-goal` and `delegate` make a choice that comes before the first action and send the goal with it filled in (`X609` otherwise); the ROS 2 backend refuses `choose`. No reserved word. Taught since 0045 L4: the language reference and the benchmark prompts teach 2.3; acceptance on set 12 follows ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/bench-12-choose.md)) |
| Language 2.4 (the robot's own charge: `measure r charge as c;` and the live `robot_charge r` in `wait until` and a mission's `until`; [0048](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0048-the-robots-own-state.md)): `validate`, `inspect`, Task IR 1.12, Mission IR 1.4, world file 1.9 | Front end, IR reader, `simulate` (record 1.12, [simulation 22](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) and `validate --world` complete in code and taught (reference and prompts). A charge is in `%`, compared with `<`, `<=`, `>`, `>=` (no `==`); an unknown charge fails closed; it changes only by scheduled events (no drain model); `choose ... where robot_charge t >= 50 %` is allowed. Self-tests and faults (G-HEALTH), time until empty and energy for a route (G-PREDICT) and self-state triggers (G-TRIGGER) are not in 2.4. `delegate` and the ROS 2 and G1 backends refuse a task that reads the charge. The robot's own low-battery protection always takes precedence (H28). | Built and taught (L4), not yet accepted |
| Language 2.5 (mission triggers: `repeat every D [from T] { ... }` and `repeat on message_received "CH" [with "TEXT"] { ... }`; [0049](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0049-mission-triggers.md)): `validate`, `inspect`, Mission IR 1.5 (Task IR 1.12), world file 1.9 unchanged | Front end, IR reader, `simulate --mission` (mission record 1.5, [simulation 23](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) complete in code; not taught yet (the reference and prompts teach 2.4). A trigger says when each run starts and is never a bound; a run still going at the next tick is not cut (the tick is `missed`, no catch-up); messages that arrive during a run are queued in order; every run is recorded with what started it. Interrupts (G-INTERRUPT), self-state and object-arrival triggers, schedules across days (G-DATE) and no bound (G-UNBOUNDED) are not in 2.5. `delegate` and `export-goal` still refuse a mission (`X607`). Safety case hazard H29. | Built and taught (L4), not yet accepted |
| Language 2.6 (calculation and text built from values: `let NAME = EXPRESSION;`, `+ - * /` and parentheses, `{name}` templates, `message_received "CH" as NAME`; [0052](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0052-calculation-and-text.md)): `validate`, `inspect`, Task IR 1.13, Mission IR 1.6, run record 1.13, world file 1.9 unchanged | Front end, IR reader, `simulate` (a `let` step with its expression, inputs, value, unit, uncertainty and known; each template's rendered text; [simulation 24](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) complete in code and taught (the reference and both prompts teach 2.6). Exact arithmetic, one kind at a time, a computed comparison the uncertainty cannot decide fails closed (S261), a time past midnight fails (S238). Rates (G-RATE), sets known at run time (G-EACH), patterns (G-PATTERN), dates (G-DATE) and numbers read from a text are not in 2.6. `delegate` and the ROS 2 and Unitree G1 backends refuse a computed reading as they refuse `measure`. Safety case hazard H31. | Built and taught (L4), not yet accepted |
| Language 2.7 (dates and days: `tomorrow 06:00`, `+2d 01:00`, `monday 09:00`, `measure r date as d;`, `YYYY-MM-DD`, the unit `d`, daily triggers with a bound; [0053](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0053-dates-and-days.md)): `validate`, `inspect`, Task IR 1.14, Mission IR 1.7, run record 1.14, world file 1.9 unchanged | Front end, IR reader and `simulate` (a time carries its date; a time that does not exist on a daylight-saving day fails closed, S240; the record shows each instant with its date and UTC; [simulation 25](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) complete in code. Working days and holidays (G-CALENDAR), a zone per task and repetition with no bound (G-UNBOUNDED) are not in 2.7. The ROS 2 and Unitree G1 backends refuse a `time` or `date` reading (S510). Safety case hazard H32. | Built and taught (L4), not yet accepted |
| Language 2.8 (`together { ... } and { ... }`: robots acting at the same time, one robot per branch, a handoff by waiting on the world; [0054](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0054-robots-at-the-same-time.md)): `validate`, `inspect`, Task IR 1.15, Mission IR 1.8, run record 1.15, world file 1.9 unchanged | Front end, IR reader and `simulate` (one clock, branches start together, a failure stops the others at their next step; the record shows each branch's timeline; [simulation 26](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md)) complete in code. Joint manipulation (G-JOINT), a start tolerance (G-SYNC) and interrupts (G-INTERRUPT) are not in 2.8. `delegate`, `export-goal` and every backend refuse `together` (X610, S518). Safety case hazard H33. | Built and taught (L4), not yet accepted |
| Simulation-only execution (`simulate`) | Delivered, signed off 2026-10-27 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/rl-basic-01-exit-gate.md)) |
| Core 0.1 reference simulation (`arch02`) | Implemented, gate 1 signed off 2026-10-27 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/rl-arch-02-exit-gate.md)) |
| Core 0.2 (alternatives, `met_alternative`, `declared`; [0028](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0028-core-0-2-scope.md), [spec](https://github.com/rokorobot/RoboLang/blob/main/spec/core-v0.2.md)) | **Frozen 2026-10-30**: schema, `robolang.core` checks, fixtures, and opt-in `--core 0.2` on `simulate`, `export-goal` and `delegate`. Core 0.1 output is unchanged and the default |
| Gate 2 independent interoperability | **Passed 2026-11-10**, signed off by the owner: an independent Core 0.2 amr-07, written by a clean-room AI session from the frozen bundle, passes 25/25 cases after erratum [0037](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0037-gate-2-errata-f1-f2.md) ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/interop/interop-4-run-2.md)). Caveat: network and search were not technically blocked; no human or outside implementer yet |
| `.rob` → Core bridge | Delivered in simulation: Core-shaped outcomes, `export-goal`, `delegate` with a peer robot, commitment, lease and custody ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/goals-and-core-bridge.md)) |
| CORE-1, Task IR reader | Delivered: `--ir` on every command ([0021](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0021-core-1-ir-reader.md)) |

Every implementation item needs owner approval. The full plan and history are in the
[development plan](https://github.com/rokorobot/RoboLang/blob/main/docs/DEVELOPMENT_PLAN.md); decisions are in [`spec/decisions/`](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/).
How the language evolves with robot activities: the [language evolution strategy](https://github.com/rokorobot/RoboLang/blob/main/docs/LANGUAGE_EVOLUTION.md)
and its [humanoid activity plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/humanoid-activities.md).

`robolang --version` prints three independent versions: the Python package (`0.14.0`, alpha),
the language (`1.1` to `2.8`), the Task IR schema (`1.0` to `1.15`) and the Mission IR schema (`1.0` to `1.8`).

## Contributing

Pull requests are welcome. Keep each change small, with CI passing. New syntax, IR kinds and
Core schemas need a versioned specification and an owner decision first.

```bash
python -m pip install -r requirements-dev.txt
python -m pytest -q
python -m ruff check .
python tools/smoke_install.py   # builds and installs the wheel and sdist into fresh venvs; needs network
```

Tests marked `xfail` describe planned behaviour. Report problems in
[Issues](https://github.com/rokorobot/RoboLang/issues). Documentation site:
[rokorobot.github.io/RoboLang](https://rokorobot.github.io/RoboLang/).

## License

Licensed under the **Apache License 2.0**: free to use, modify and distribute in open or
commercial robotics projects.
