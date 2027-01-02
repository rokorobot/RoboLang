<p align="center">
  <img src="https://img.shields.io/badge/version-v0.21.0-blue?style=for-the-badge" alt="version"/>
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

- **The language**, versions 1.1 to 2.13, on PyPI (`pip install robolang`, release 0.21.0): formal
  grammars, versioned Task IR (1.0–1.20) and Mission IR (1.0–1.13), a validator, a deterministic
  simulator, 64 decision records and over 7,160 tests.
- **Frozen RoboLang Core 0.3** ([spec](https://github.com/rokorobot/RoboLang/blob/main/spec/core-v0.3.md),
  [0063](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0063-core-0-3-scope.md)):
  an open, versioned AI-to-robot and robot-to-robot message contract supporting `"in_state"`
  observations, task-level `no_go_region`, `in_region`, `min_person_distance` (`m`), and
  `max_contact_force` (`N`) constraints with **normative pre-motion constraint honouring** in
  `delegate --core 0.3`, plus `approval_sha256` on `authorization_decision`. Core 0.1 and Core 0.2
  remain frozen and unchanged (an independent Core 0.2 implementation passed all 25 Gate 2
  interoperability cases).
- **An AI authoring benchmark** (`bench/`): 22 pre-registered task sets (plus `ask` and `future`),
  each scored before and after language changes on decision accuracy and silent failures.
- **The same `.rob` file across five simulation stacks**: symbolic; Gazebo with a UR5e arm through
  ROS 2 and MoveIt 2; MuJoCo with a Unitree G1 humanoid; NVIDIA Isaac OS whole-body control over
  MuJoCo; and dimOS Unitree G1 ([0061](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0061-dimos-execution-backend.md)).
  Verdicts come from camera and sensor observations, never from simulator ground truth.

### Empirically measured: where VLM video judging breaks vs RoboLang Core 0.3

On simple end-state tabletop checks (`cube_in_bowl`), frontier VLM video judges already match
deterministic verifiers ([0062](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0062-mujoco-playground-er2-verification.md):
0/15 false approvals, ~4.6 s/clip). Where RoboLang's moat separates sharply is **pre-motion
refusal, invisible physical/spatial constraints, and method contracts**
([0064](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0064-method-aware-verification-proof.md),
6 scenarios × 3 seeds = 18 episodes on MuJoCo YAM at exact 1.0× FPS, every episode ending with the
green cube cleanly inside the bowl):

- **End-state VLM judge (`gemini-robotics-er-2-preview`):** **12/15 false approvals** (mean 3.78 s).
- **Full Core 0.3 contract-prompted VLM judge (`gemini-robotics-er-2-preview`, given exact keep-out
  coords, 60 N force cap, lift-not-drag rule, timestamps, and robot `honours`):** **9/15 false
  approvals** (mean 5.04 s) — falsely approved 3/3 `no_go_region` transits, 3/3 contact-force spikes
  (74–103.5 N > 60 N), and 3/3 low-drag method violations, and could only flag unhonoured
  capabilities *after* the robot had already moved.
- **RoboLang Core 0.3 + non-privileged FK / force / camera telemetry:** **0/15 false approvals**,
  **18/18 exact matches**, **3/3 pre-motion refusals** (`capability_unsupported`, 0.0 mm moved),
  mean **15.7 ms**, **$0**, offline and deterministic.

<p align="center">
  <img src="https://raw.githubusercontent.com/rokorobot/RoboLang/main/docs/evidence/method-aware-proof/stage2_arms_comparison.png" width="820" alt="Decision 0064: RoboLang Core 0.3 vs Gemini ER 2"/>
</p>

### Empirically measured: Direct Python SDK harness vs RoboLang

What about skipping RoboLang and having an LLM write Python directly against a robot SDK?
Decision [0065](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0065-python-harness-vs-robolang.md)
tested the exact same model (`gemini-3.8-flash`) across **64 pre-registered benchmark tasks**
(Set 2 `hard` 40 + Set 19 `force` 24) on a realistic typed Python SDK (`ast.parse` + live `exec`)
vs RoboLang (`validate --world` + simulator):

- **Upfront static refusals (22 `cannot` tasks):** tied at **22/22** on both arms (frontier models
  refuse obvious upfront impossibilities in Python too, at ~15× lower prompt-token cost).
- **Hardware-limit drift (`S014`/`S015`, 8 paths):** Python physically executed **1–4 actuator
  steps** (`move`/`pick`/`place`) before crashing mid-plan on **8/8** paths; RoboLang refused
  **8/8 at 0 actuator steps** before anything moved.
- **Full pass & silent failures (42 feasible tasks + probes/paths):** RoboLang achieved **40/42
  (95%)** full pass with **1/42 (2%)** silent failure vs Python's **29/42 (69%)** full pass with
  **10/42 (24%)** silent failures (8 post-motion limit crashes + 2 silent exit-0 false successes
  where skipped work returned `SUCCEEDED`) and **3/42** false refusals.

<p align="center">
  <img src="https://raw.githubusercontent.com/rokorobot/RoboLang/main/docs/evidence/python-harness-bench/python_vs_robolang.png" width="820" alt="Decision 0065: Direct Python Robot SDK vs RoboLang"/>
</p>

### Where it goes next

- **Open-weight authoring (D6 Phase 2 — 7 models measured).** Decision
  [0050](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0050-open-model-evaluation.md)
  OpenRouter evaluation ([`pilot_report.md`](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/open-models/pilot/pilot_report.md),
  622 answers across **M3–M9, 21B to 2.8T**, `$2.43` actual spend, `0/622` unreadable, **`0/84`
  false programs succeeded**) proved local-sized open weights already write safe RoboLang: **M4
  (`Qwen/Qwen4-35B-A3B`, 3B active, Apache 2.0)** ranked #1 with **40/40 on Set 1**, **40/40
  decision / 28/28 satisfied / 0 silent failures on Set 2**, and **71/71 decision / 0/26 false
  programs / 0 dropped limits** across the Core 0.3 `regions`, `force`, and `people` safety sets —
  ahead of **M9 (`Kimi-K3.1-Pro`, 2.8T: 40/40, 26/28)**, **M7 (`DeepSeek-V4.1-Flash`: 40/40, 26/28)**,
  and **M8 (`Mistral-Large-4`: 40/40, 25/28)**. Full 15-set × 3-repeat sweep follows on funded compute.
- **First hardware (D6 Phase 3 / H4).** A low-energy bench pilot (OpenManipulator-X arm,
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

### 60-second Core 0.3 contract walkthrough (refusal before motion)

From a clone of this repository, export and delegate a RoboLang 2.10 task carrying `@safety
no_go_region`, `@safety max_contact_force 20 N`, and an `in_state` goal via frozen Core 0.3:

```bash
# 1. Export the task as a signed Core 0.3 propose_goal message (with in_state + SI constraints)
robolang export-goal examples/core_v03/compliant_place.rob --world examples/core_v03/world.json \
    --from rl:agent:planner-1 --core 0.3

# 2. Delegate to a robot that honours no_go_region + max_contact_force -> exit 0, verified
robolang delegate examples/core_v03/compliant_place.rob --world examples/core_v03/world.json \
    --from rl:agent:planner-1 --to rl:robot:yam --core 0.3
# stderr: simulation only: delegate rl:goal:compliant_place → rl:robot:yam: succeeded (verified)

# 3. Delegate to a robot whose profile omits max_contact_force -> refused BEFORE motion (exit 7)
robolang delegate examples/core_v03/compliant_place.rob --world examples/core_v03/world.json \
    --robot-world examples/core_v03/world_no_force.json \
    --from rl:agent:planner-1 --to rl:robot:yam --core 0.3
# stderr: simulation only: delegate rl:goal:compliant_place → rl:robot:yam: rejected (capability_unsupported)
```

In command 3, `robot_run` is `null` — the robot rejects the contract before moving a single millimetre.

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
| `reference` | Prints the tested RoboLang 2.13 language reference shipped in the package | 0 |
| `example [DIR]` | Writes the sample task `fetch.rob` and world `world.json`; never overwrites a file | 0 written, 2 a file exists |
| `validate FILE` | Checks the file and prints **every** diagnostic (up to 50) as `file:line:column: error[CODE]: …` | 0 valid, 1 invalid, 2 usage error |
| `inspect FILE [--json] [--task NAME]` | Validates, then shows the tasks as text or as Task IR JSON | as `validate` |
| `simulate FILE --world W [--task NAME] [--bind P=ID …] [--core 0.1\|0.2\|0.3]` | Runs one task against a world file in a symbolic simulation; the same inputs give a byte-identical run record | 0 succeeded, 1 invalid source, 2 usage, 3 invalid world, 4 failed, 5 cancelled |
| `export-goal FILE --world W --from AGENT [--to ROBOT] [--bind P=ID …] [--core 0.1\|0.2\|0.3]` | Turns a task's goal (and, in 0.3, `in_state` and task-level region/person/force constraints) into a signed Core `propose_goal` message (simulation-only signature) | 0 printed, 1 invalid source, 2 usage, 3 invalid world, 6 goal has no Core form |
| `delegate FILE --world W --from AGENT --to ROBOT [--plans PATH …] [--lease D] [--core 0.1\|0.2\|0.3]` | End to end: the planner sends the task's goal; the robot matches it to a plan in its own `.rob` library, enforces Core 0.3 constraint honouring (`--core 0.3`), runs it, and returns a Core outcome; the planner re-verifies the signed evidence itself ([0.2 peer spec](https://github.com/rokorobot/RoboLang/blob/main/spec/delegate-v0.2.md), [Core 0.3 delegate spec](https://github.com/rokorobot/RoboLang/blob/main/spec/delegate-core-0.3.md)) | 0 verified success, 4 failed or unknown, 7 rejected; others as `export-goal` |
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
  `robolang reference` teaches 2.13; `robolang 1.7;` adds region limits (`@safety no_go_region R;`, `@safety in_region R;`); `robolang 1.8;` adds declared actions (`do r open door;`, `in_state door "open"`); `robolang 1.9;` adds clock readings (`measure r time as t;`, `22:00`, `clock_time`); `robolang 2.0;` adds missions (`mission`, `repeat`, `run`, `until`, `on failure`); `robolang 2.1;` adds incoming messages (`message_received "line" with "DOCKED"`, declared channels and senders in the world); `robolang 2.2;` adds more measured kinds (`fill`, `confidence`, `pressure`, `count`, `%`); `robolang 2.3;` adds runtime selection (`choose ... from ... where ... nearest to ... else { ... }`); `robolang 2.4;` adds the robot's own charge (`measure r charge as c;`, `robot_charge r`); `robolang 2.5;` adds mission triggers (`every D [from T]`, `on message_received`); `robolang 2.6;` adds calculation and text templates (`let`, `+ - * /`, `{name}`); `robolang 2.7;` adds dates and days (`tomorrow 06:00`, `+2d`, weekdays, `measure r date as d;`, `YYYY-MM-DD`, unit `d`); `robolang 2.8;` adds concurrent robots (`together { ... } and { ... }`, one robot per branch, handoffs by waiting on the world); `robolang 2.9;` adds people nearby (`measure r person_distance using S as d;`, `person_distance r using S` in a wait, `@safety min_person_distance 2 m;`); `robolang 2.10;` adds force limits (`grasp r o with at most 5 N;`, `do r press o with at most 40 N;`, `@safety max_contact_force 20 N;`, units `N` and `kN`); `robolang 2.11;` adds interrupts (`interrupt when C { STEPS }` after the goal, `resume;`); `robolang 2.12;` adds charge forecasts (`measure r charge_needed to L via A, B as need;`, `measure r runtime_left as t;`); `robolang 2.13;` adds taught skills and learned checks (`do r press p version 2;`, `approved r press version 2`).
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
[2.8](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.8.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.8.ebnf)),
[2.9](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.9.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.9.ebnf)),
[2.10](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.10.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.10.ebnf)),
[2.11](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.11.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.11.ebnf)),
[2.12](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.12.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.12.ebnf)),
[2.13](https://github.com/rokorobot/RoboLang/blob/main/spec/robolang-v2.13.md) ([grammar](https://github.com/rokorobot/RoboLang/blob/main/spec/grammar-v2.13.ebnf)),
[Task IR](https://github.com/rokorobot/RoboLang/blob/main/spec/ir-schema-v1.20.md), [Mission IR](https://github.com/rokorobot/RoboLang/blob/main/spec/mission-ir-v1.0.md), [simulation, world file and run record](https://github.com/rokorobot/RoboLang/blob/main/spec/simulation-v1.0.md).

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
| Language 1.7 (region limits: `@safety no_go_region R;`, `@safety in_region R;`; [0039](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0039-region-limits.md)): `validate`, `inspect`, Task IR 1.6, world file 1.3 | Delivered (release 0.4.0); accepted 2026-11-17 on set 6 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-1-7-acceptance.md)). A region limit is checked against the world and never enforced; `delegate`, `export-goal` and the ROS 2 backend refuse a task with one |
| Language 1.8 (declared actions: `do r ACTION TARGET [to VALUE];`, `in_state X "label"`; [0040](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0040-declared-actions.md)): `validate`, `inspect`, Task IR 1.7, world file 1.4 | Delivered (release 0.5.0); accepted 2026-11-17 on set 7 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-1-8-acceptance.md)). A `do` is a declared controller request verified by `in_state` in the goal |
| Language 1.9 (clock readings: `measure r time as t;`, `measure r elapsed as d;`, time literals `22:00`, live `clock_time` in `wait until`; [0042](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0042-clock-readings.md)): `validate`, `inspect`, Task IR 1.8, world file 1.5 | Delivered (release 0.6.0); accepted 2026-11-17 on set 8 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-1-9-acceptance.md)). Missing world clock fails closed (`S237`); ROS 2 backend refuses (`S510`) |
| Language 2.0 (missions: `mission NAME(params) { repeat ... { run task(args); } until ...; on failure { ... } }`; [0041](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0041-mission-layer.md)): `validate`, `inspect`, Mission IR 1.0, mission run record 1.0 | Delivered (release 0.7.0); accepted 2026-11-18 on set 9 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-0-acceptance.md)). Every repeat requires a hard bound; `export-goal`, `delegate` (`X607`) and ROS 2 (`S514`) refuse missions |
| Language 2.1 (incoming messages: `message_received "CH" with "TEXT"` in `pre`, `if`, `wait until` and a mission's `until`; [0043](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0043-incoming-messages.md)): `validate`, `inspect`, Task IR 1.9, Mission IR 1.1, world file 1.6 | Delivered (release 0.8.0); accepted 2026-11-18 on set 10 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-1-acceptance.md)). Declared channels and senders only; fails closed without a message service |
| Language 2.2 (more measured kinds: `fill`, `confidence`, `pressure` and `count`, unit `%`; [0044](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0044-more-measured-kinds.md)): `validate`, `inspect`, Task IR 1.10, Mission IR 1.2, world file 1.7 | Delivered (release 0.9.0); accepted 2026-11-18 on set 11 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-2-acceptance.md)) |
| Language 2.3 (choosing at run time: `choose TYPE NAME from CANDIDATES [where C] [nearest to X \| farthest from X] else { ... }`; [0045](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0045-choosing-at-run-time.md)): `validate`, `inspect`, Task IR 1.11, Mission IR 1.3, world file 1.8 | Delivered (release 0.10.0); accepted 2026-11-24 on set 12 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-3-acceptance.md)) |
| Language 2.4 (the robot's own charge: `measure r charge as c;` and live `robot_charge r`; [0048](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0048-the-robots-own-state.md)): `validate`, `inspect`, Task IR 1.12, Mission IR 1.4, world file 1.9 | Delivered (release 0.11.0); accepted 2026-11-29 on set 13 with every bound met ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-4-acceptance.md)). Safety case hazard H28 |
| Language 2.5 (mission triggers: `repeat every D [from T]` and `repeat on message_received "CH" [with "TEXT"]`; [0049](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0049-mission-triggers.md)): `validate`, `inspect`, Mission IR 1.5 (Task IR 1.12) | Delivered (release 0.12.0); accepted 2026-12-06 on set 14 with every bound met ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-5-acceptance.md)). Safety case hazard H29 |
| Language 2.6 (calculation and text built from values: `let NAME = EXPRESSION;`, `+ - * /`, `{name}` templates, `message_received "CH" as NAME`; [0052](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0052-calculation-and-text.md)): `validate`, `inspect`, Task IR 1.13, Mission IR 1.6 | Delivered (release 0.13.0); accepted 2026-12-07 on set 15 with every bound met ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-6-acceptance.md)). Safety case hazard H31 |
| Language 2.7 (dates and days: `tomorrow 06:00`, `+2d 01:00`, `monday 09:00`, `measure r date as d;`, `YYYY-MM-DD`, unit `d`, daily triggers with a bound; [0053](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0053-dates-and-days.md)): `validate`, `inspect`, Task IR 1.14, Mission IR 1.7 | Delivered (release 0.14.0); accepted 2026-12-07 on set 16 with every bound met ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-7-acceptance.md)). Safety case hazard H32 |
| Language 2.8 (`together { ... } and { ... }`: robots acting at the same time, one robot per branch, handoffs by waiting on the world; [0054](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0054-robots-at-the-same-time.md)): `validate`, `inspect`, Task IR 1.15, Mission IR 1.8 | Delivered (release 0.15.0); accepted 2026-12-07 on set 17 with every bound met ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-8-acceptance.md)). Safety case hazard H33. Closes all 12 original near gaps; next: I13 `G-PROX` (promoted to near by [A2 scan 2](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/rsi-a2-horizon-scan-2.md), [LE-7 probes](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/rsi-i13-prox-probes.md) passed) |
| Language 2.9 (people nearby: `measure r person_distance using S as d;`, `person_distance r using S`, `@safety min_person_distance D;`; [0055](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0055-people-nearby.md)): `validate`, `inspect`, Task IR 1.16, Mission IR 1.9, world file 1.10 | Delivered (release 0.16.0); accepted 2026-12-08 on set 18 with every bound met ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-9-acceptance.md)). Safety case hazard H34. Simulation only: `delegate`, `export-goal` and the backends refuse it (`X611`, `S519`) |
| Language 2.10 (force limits: `@safety max_contact_force F;`, `grasp r o with at most F;`, `do r ACTION o with at most F;`, `N` and `kN`; [0056](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0056-force-limits.md)): `validate`, `inspect`, Task IR 1.17, Mission IR 1.10, world file 1.11 | Delivered (release 0.17.0); accepted 2026-12-10 on set 19 with every bound met after errata J5 and J6 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-10-acceptance.md)). Safety case hazard H35. Simulation only: `delegate`, `export-goal` and the backends refuse it (`X612`, `S520`) |
| Language 2.11 (interrupts: `interrupt when CONDITION { STEPS }` in a task, `resume;`; [0057](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0057-interrupts.md)): `validate`, `inspect`, Task IR 1.18, Mission IR 1.11, world file 1.12 (step durations) | Delivered (release 0.18.0); accepted 2026-12-15 on set 20 with every bound met after errata S1 and S2 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-11-acceptance.md)). Safety case hazard H36: an interrupt is a request handled by the task, never an emergency stop. Simulation only: `delegate`, `export-goal` and every backend refuse it |
| Language 2.13 (taught skills and learned checks: `do r press p version 2;`, `approved r press version 2`, a learned sensor read as a label; [0059](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0059-taught-skills.md)): `validate`, `inspect`, Task IR 1.20, Mission IR 1.13, world file 1.14 (`versions`, `learned`, `approval` events) | Delivered (release 0.20.0); accepted 2026-12-24 on set 22 with every bound met after erratum O11 ([acceptance](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-13-acceptance.md)). Safety case hazard H38: a taught skill or a learned check is never trusted as verified, and approval is a person's decision that RoboLang reads and never makes. Simulation only: `delegate`, `export-goal` (`X615`) and the ROS 2, G1 and Isaac OS backends (`S523`) refuse a version and an `approved` condition |
| Language 2.12 (charge forecasts: `measure r charge_needed to L [via A, B] as need;`, `measure r runtime_left as t;`; [0058](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0058-charge-forecasts.md)): `validate`, `inspect`, Task IR 1.19, Mission IR 1.12, world file 1.13 (a hidden `forecast`) | Delivered (release 0.19.0); accepted 2026-12-16 on set 21 with every bound met after erratum D9 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/bench-2-12-acceptance.md)). Safety case hazard H37: a forecast is the controller's estimate, never a guarantee. Simulation only: `delegate`, `export-goal` (`X614`) and the ROS 2, G1 and Isaac OS backends (`S522`) refuse it |
| Physics simulation backends (ROS 2 Gazebo UR5e [0029](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0029-physics-simulation-backend.md), Unitree G1 MuJoCo [0046](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0046-humanoid-backend-unitree-g1.md), NVIDIA Isaac OS WBC [0051](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0051-isaac-os-execution-backend.md)) | Simulation only, repository only. Gazebo UR5e accepted (51/51 oracle checks); G1 MuJoCo phase 4 accepted 2026-11-29; Isaac OS phase 3 acceptance (10/10 RT-valid walking runs, [phase 3](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/isaac-backend-phase3.md)) and K5 arm-target check (`ArmBlendOp`, ≤ 0.04 rad tracking, [K5](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/isaac-backend-k5.md)) passed 2026-12-07 (phase 4 `grasp`/`place` prepared) |
| Open-weight model benchmark ([0050](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0050-open-model-evaluation.md)) | Step 1 (stdlib OpenAI-compatible provider) merged; Step 2 (M1–M9 pre-registration, 4B to 2.8T, [models.md](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/open-models/models.md)) approved 2026-12-07; pilot and full sweep await O9 compute funding |
| Physical execution & bench pilot ([0038](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0038-physical-mode-authorization-stop-approval.md), [0047](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0047-low-energy-bench-pilot.md)) | Not authorized (`A731`). Safety case draft (33 hazards) and authorization 0.2 built. OpenManipulator-X bench pilot approved 2026-11-29 (steps 1–2 done; owner standards check & hardware purchase next) |
| Simulation-only execution (`simulate`) | Delivered, signed off 2026-10-27 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/rl-basic-01-exit-gate.md)) |
| Core 0.1 reference simulation (`arch02`) | Implemented, gate 1 signed off 2026-10-27 ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/evidence/rl-arch-02-exit-gate.md)) |
| Core 0.2 (alternatives, `met_alternative`, `declared`; [0028](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0028-core-0-2-scope.md), [spec](https://github.com/rokorobot/RoboLang/blob/main/spec/core-v0.2.md)) | **Frozen 2026-10-30**: schema, `robolang.core` checks, fixtures, and opt-in `--core 0.2` on `simulate`, `export-goal` and `delegate`. Core 0.1 output is unchanged and the default |
| Core 0.3 (`in_state`, task-level region/person/force constraints with normative honouring, `approval_sha256`; [0063](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0063-core-0-3-scope.md), [spec](https://github.com/rokorobot/RoboLang/blob/main/spec/core-v0.3.md), [delegate 0.3](https://github.com/rokorobot/RoboLang/blob/main/spec/delegate-core-0.3.md)) | **Frozen 2027-01-01** (release 0.21.0): schema, `robolang.core` checks, conformance fixtures, opt-in `--core 0.3` on `simulate`, `export-goal` and `delegate`, benchmark-family tests (sets 6, 7, 18, 19), and empirical VLM comparison ([0064](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0064-method-aware-verification-proof.md)). Core 0.1 and 0.2 remain frozen and untouched |
| Gate 2 independent interoperability | **Passed 2026-11-10**, signed off by the owner: an independent Core 0.2 amr-07, written by a clean-room AI session from the frozen bundle, passes 25/25 cases after erratum [0037](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0037-gate-2-errata-f1-f2.md) ([evidence](https://github.com/rokorobot/RoboLang/blob/main/docs/interop/interop-4-run-2.md)). Caveat: network and search were not technically blocked; no human or outside implementer yet |
| `.rob` → Core bridge | Delivered in simulation: Core-shaped outcomes, `export-goal`, `delegate` with a peer robot, commitment, lease and custody ([plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/goals-and-core-bridge.md)) |
| CORE-1, Task IR reader | Delivered: `--ir` on every command ([0021](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/0021-core-1-ir-reader.md)) |

Every implementation item needs owner approval. The full plan and history are in the
[development plan](https://github.com/rokorobot/RoboLang/blob/main/docs/DEVELOPMENT_PLAN.md); decisions are in [`spec/decisions/`](https://github.com/rokorobot/RoboLang/blob/main/spec/decisions/).
How the language evolves with robot activities: the [language evolution strategy](https://github.com/rokorobot/RoboLang/blob/main/docs/LANGUAGE_EVOLUTION.md)
and its [humanoid activity plan](https://github.com/rokorobot/RoboLang/blob/main/docs/plans/humanoid-activities.md).

`robolang --version` prints three independent versions: the Python package (`0.21.0`, alpha),
the language (`1.1` to `2.13`), the Task IR schema (`1.0` to `1.20`) and the Mission IR schema (`1.0` to `1.13`).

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
