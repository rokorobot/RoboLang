# Decision record 0061: dimOS (Unitree G1) as an execution backend (design only)

**Date:** 2026-12-30
**Status:** **APPROVED by the owner, 2026-12-30**: Y1–Y10 as recommended, G1 walking/navigation scope confirmed,
CPU spike (K1–K6) **GO**, and minimal optional backend `robolang-dimos` (`backends/dimos_g1/`) **built and measured**
in a 3-repeat headless CPU acceptance run (see "Build and acceptance results"). Nothing here enables physical execution
([0038](0038-physical-mode-authorization-stop-approval.md); strategy H4).
**Applies to:** a possible fifth optional backend package, `robolang-dimos` in `backends/dimos_g1/`; one new hazard
(H40) in the [safety case draft](../../docs/safety-case-draft.md), alongside existing hazards H25 and H30; a headless
CPU spike in a Cloudroom sandbox.
**Builds on:** [0046](0046-humanoid-backend-unitree-g1.md) (Unitree G1 backend),
[0051](0051-isaac-os-execution-backend.md) (Isaac OS backend) and
[0060](0060-dream-1-action-provider.md) (Dream-1 action provider), unchanged.
**Trigger:** an owner brief of 2026-12-30 on Dimensional's `dimOS` (`dimensionalOS/dimos`) and its December 2026
surveillance demonstration, scoped by the owner on 2026-12-30 to **Unitree G1 portability only** (drones and quadrupeds
are out of scope). Every claim below was checked against `dimensionalOS/dimos` at commit `be0d0688` (2026-12-29) and
PyPI on 2026-12-30. **Nothing was installed or run:** every statement about dimOS rests on source and documentation
inspection, not measurement.

## 1. What dimOS (and its G1 stack) is: the brief, checked

| Claim in the brief | Verdict | What the sources say |
|---|---|---|
| Open-source robotics OS (Apache 2.0), ~4,900 stars, 870 forks | **Confirmed** | `dimensionalOS/dimos`: 4,912 stars, 870 forks, Apache-2.0, active commits through 2026-12-29 (`be0d0688`) |
| `dimos-orchestration` merged with declarative TOML state machines, static checks, `requires`/`ensures`, resource locks | **Confirmed** | PRs `#5203`, `#5262`, `#5263` (2026-11-24) and `#5626` (2026-12-01) merged in `packages/dimos-orchestration/`. `checks.py` checks names, nesting, expressions, fallbacks and resource conflicts; `engine.py` evaluates `requires`/`ensures` on node entry/exit |
| Mixed drone + quadruped simulation PR `#3819` closed unmerged | **Confirmed** | PR `#3819` closed without merging (`merged=False`) |
| Official safety docs require a human at the E-stop and warn software stop can fail | **Confirmed** | `docs/platforms/safety/index.md`: "Software stop is not a safety stop", "Ctrl-C or `dimos stop` … Can take seconds, can fail", and LLM-driven motion requires someone at the E-stop |
| RoboLang is "Simulation only" with no physics or Isaac OS adapter yet | **Wrong (brief outdated)** | RoboLang already has [ros2](../../backends/ros2/) (Gazebo UR5e, H3 accepted), [unitree_g1](../../backends/unitree_g1/) (MuJoCo G1, phase 4 accepted), [isaac_os](../../backends/isaac_os/) (0051) and [dream_yam](../../backends/dream_yam/) (0060) |
| Unitree G1 is supported in MuJoCo simulation | **Confirmed, with scope limits** | `packages/dimos-unitree/python/dimos/robot/unitree/g1/`: `--simulation mujoco` selects `unitree_g1_groot_wbc`, which runs `MujocoSimModule` + `MujocoG1Connection` + `TeleopControlCoordinator` + a two-model ONNX GR00T WBC policy (`balance.onnx`, `walk.onnx`) at 50 Hz |
| Runs without a GPU | **Plausible, unverified** | `g1_groot_wbc_task.py` falls back from `CUDAExecutionProvider` to `CPUExecutionProvider` in `onnxruntime`; `MujocoSimModule` has `headless=True`. Not yet run here (spike K1–K2) |
| Installable as clean PyPI wheels | **Not yet** | PyPI has `dimos==0.0.16.post1` (pre-split) and `dimos-unitree==0.0.1` (repo is `0.1.0`); `dimos-core` and `dimos-orchestration` are not on PyPI (404). Current G1 sim requires a source checkout plus LFS assets |

## 2. Four facts the brief missed, which shape the design

1. **dimOS's Unitree G1 has fixed rubber hands, not dexterous hands.** `g1_29dof.xml`, `manip_config.py` and
   `unitree_g1_groot_wbc.py` model 29 DoF with `left_rubber_hand` and `right_rubber_hand` meshes only. There are no
   Dex3-1 actuators or grippers anywhere in the repository (`dex3` has zero matches). So on dimOS's shipped G1,
   **`grasp` and `place` cannot execute**: this backend starts as **walking and station arrival only** (`move`,
   `wait for`, `robot_at`, `robot_ready`), refusing `grasp` and `place` before motion with `S508` (as 0051 did before
   K5).
2. **`MujocoSimModule` publishes ground-truth odometry and disables the RGB camera in the G1 blueprint.**
   `MujocoSimModule._publish_shm_and_lcm()` reads the floating-base pose directly from `engine.data.qpos` and publishes
   it on `/odom` (`Out[PoseStamped]`). That is simulator ground truth — the exact trap 0046 U8 forbids for
   `SportModeState`. Meanwhile, `unitree_g1_groot_wbc.py` sets `enable_color=False, enable_depth=False` and renders
   only raycast lidar (`lidar_front/left/right_camera`, `fovy=160`). To judge outcomes from observations alone, the
   RoboLang harness must enable a forward RGB head camera (`enable_color=True`) and **never** read `/odom` or
   `body_poses` in the executor (oracle only).
3. **`MujocoG1Connection.halt()` drops joint stiffness, and `dimos-orchestration` is a competing mission owner.**
   Calling `MujocoG1Connection.halt()` writes `kp = [0.0] * 29` while keeping `kd`, removing standing stiffness on a
   biped (hazards **H25** and **H30**). RoboLang's stop must command zero velocity on `/cmd_vel` and leave the balance
   task running, never calling `halt()` or stopping the coordinator while standing. Separately, `dimos-orchestration`
   owns state transitions, cancellation, retries and `requires`/`ensures` fallbacks wired to internal dimOS RPCs.
   Running RoboLang *above* `dimos-orchestration` would create two competing mission owners; RoboLang must bypass it
   and sit on the control and observation streams directly.
4. **Heavy dependency footprint and CycloneDDS version conflict.** `dimos-unitree` pulls `dimos-core`, `dimos-control`,
   `dimos-simulation`, `dimos-navigation[pgo]`, `open3d`, `opencv-contrib-python`, `aiortc`, `av`, `bleak`, `pygame-ce`
   and `unitree-webrtc-connect`, plus optional `cyclonedds>=11.1.1` (which conflicts with `robolang-g1`'s
   `cyclonedds` 0.10.x) and multi-GB Git LFS assets (`_GROOT_MODEL_DIR`, `_MJCF_PATH`, `_ROBOT_MESHDIR`). It must live
   in its own isolated optional package and virtual environment, never inside `robolang`.

## 3. Decisions (recommended; the alternatives are kept for the record)

| # | Question | Recommended | Alternatives |
|---|---|---|---|
| Y1 | Role | **One optional execution backend among five** (`robolang-dimos` in `backends/dimos_g1/`), strictly for a **Unitree G1 portability proof**: the exact same walking `.rob` runs unchanged across `robolang-g1`, `robolang-isaac` and `robolang-dimos`. Core `robolang` never depends on it (0029 X8) | Build RoboLang's runtime on dimOS: ties RoboLang to one stack, against the north star ("across vendors"). Target Go2 or drones: out of scope per owner decision (2026-12-30) |
| Y2 | Seam | **Bypass `dimos-orchestration` completely.** RoboLang's Python executor is the sole mission owner. It publishes `Twist` commands to `/cmd_vel` (LCM transport, matching `unitree_g1_groot_wbc.py`) and subscribes to `/g1/joints`, `/g1/imu` and the head camera `color_image` / `camera_info` streams | Compile Task IR to `dimos-orchestration` TOML: splits mission control, loses RoboLang's staleness/uncertainty fail-closed semantics, and ties Task IR to dimOS internal module names. Invoke `@skill` over MCP: routes a verified task back through an unconstrained tool-call layer |
| Y3 | Robot, simulator and scope | **Unitree G1 (29 DoF, rubber hands) in `MujocoSimModule` via `unitree_g1_groot_wbc`**, headless on CPU (`onnxruntime` `CPUExecutionProvider`), pinned to a single `dimensionalOS/dimos` commit (`be0d0688` or an unpatched mirror fork, as 0051 V3). **Scope: walking and station arrival only** (`move`, `wait for`, `robot_at`, `robot_ready`); `grasp` and `place` refused with `S508` | Swap in a custom Dex3 MJCF on day one: modifies dimOS's robot model and shifts the test from portability to dimOS model hacking. Use `unitree-g1` hardware DDS path: hardware is unauthorized and needs `cyclonedds>=11.1.1` |
| Y4 | How a plan step runs | `move r to L`: walk with bounded `Twist` commands on `/cmd_vel`, closed on the station's fiducial marker seen by the head RGB camera (same closed-loop rule as 0046 U5 and 0051 V5). `wait for`: simulation clock. Everything else (`grasp`, `place`, `do`, `measure`, `choose`) refused before motion (`S508`–`S515`) | Call dimOS's `ReplanningAStarPlanner` / `MovementManager` to navigate from `/odom`: uses simulator ground-truth odometry inside the execution loop (violates Y5) |
| Y5 | Evidence (the point) | **Observations only** (0046 U8, 0051 V7). `robot_at r L`: station marker of `L` seen by the head RGB camera at the expected offset, with freshness checked under `@verify max_age`. `robot_ready r`: fresh `/g1/joints` and `/g1/imu`, upright pitch/roll from IMU, coordinator alive. **Never evidence:** `MujocoSimModule.odom` (reads `data.qpos`) and `body_poses` — both are strictly oracle-only | Trust dimOS's `/odom` or `MovementManager` arrival status: ground truth in sim, and hides false-success failures |
| Y6 | Guard (simulation only) | Refuse to start unless `global_config.simulation == "mujoco"`, `MujocoG1Connection` (never `G1WholeBodyConnection` or `G1Connection`) is active, no DDS hardware interface is configured, and the simulator process is local and headless. No flag disables this guard (`S501`) | Rely on `--simulation mujoco` CLI flag alone: a misconfigured blueprint falls back to `G1WholeBodyConnection` on real DDS (`unitree_g1_groot_wbc.py` branches on `global_config.simulation`) |
| Y7 | Stop | **Zero velocity (`Twist(0, 0, 0)` on `/cmd_vel`), arms held, coordinator kept running** (0046 U9, 0051 V8). Never call `MujocoG1Connection.halt()`, never zero `kp`, and never kill `ControlCoordinator` while the G1 stands | Call `MujocoG1Connection.halt()` or `dimos stop`: drops `kp` to 0 and makes the standing biped fall (H25/H30) |
| Y8 | Demonstration claim (portability + false success) | Run the **exact same unmodified `.rob` walking task** (e.g., `e_park_amr.rob` or a 2-station walk task from the G1 family) on `robolang-dimos`, plus one **scripted false-success case**: a fault (e.g., occluded/missing station marker or displaced target) where a naive planner/status check reports completion while RoboLang's camera-verified goal fails closed (`FAILED`, 0 false successes) | Build an 8-phase multi-robot warehouse patrol (brief's `RL-DIMOS-01`): huge scope, drags in Go2/multi-robot nav before proving single-robot G1 portability |
| Y9 | Packaging and CI | Separate optional package `robolang-dimos` in `backends/dimos_g1/` with its own venv (isolated from `robolang-g1`'s `cyclonedds 0.10.x`). **Not in default PR CI** because of multi-GB LFS weights and heavy deps; runs on demand in a Cloudroom sandbox (CPU) if the spike passes | Bundle dimOS in `robolang` or share venv with `robolang-g1`: breaks dependency-free `robolang` and conflicts on `cyclonedds` |
| Y10 | When | **Spike first (section 5), then an explicit owner decision to build.** Nothing is built now; no PR, issue or public contact with Dimensional before a passing spike | Build the full backend now: LFS size, headless CPU speed, and RGB camera wiring on `unitree_g1_groot_wbc` are unmeasured |

```
AI ─▶ .rob ─validate─▶ Task IR ─▶ authorization (0038)
                          │
   ┌──────────────┬───────┼───────────┬────────────────────┐
   ▼              ▼       ▼           ▼                    ▼
robolang-ros2 robolang-g1 robolang-isaac robolang-dream  robolang-dimos (this record)
MoveIt/Gazebo Unitree SDK ROS 2 bridge   DreamClient     LCM /cmd_vel ─▶ ControlCoordinator (GR00T WBC ONNX)
              MuJoCo G1   Isaac OS G1    YamEnv          ─▶ MujocoG1Connection ─▶ MujocoSimModule (G1)
                                                         (bypasses dimos-orchestration; ignores /odom)
   └──────────────┴───────┴───────────┴────────────────────┘
     goal and preconditions decided from observations, in every backend
     [same G1 walking .rob across robolang-g1, robolang-isaac, robolang-dimos]
```

## 4. What RoboLang gains, and what it does not

- **Gains:** a **third independent Unitree G1 execution stack** (Unitree SDK, NVIDIA Isaac OS, dimOS) running the exact
  same `.rob` task unchanged — turning "Any AI. Any robot. One verifiable task language" into a concrete, reproducible
  portability proof across the three major humanoid runtimes. It also gives RoboLang a credible, falsifiable technical
  demonstration aimed at dimOS's ~4,900-star community: showing why observation-verified goals catch false successes
  that raw runtime status checks miss.
- **Does not gain:** dexterous grasping on dimOS (rubber hands only), a path to physical hardware (physical mode stays
  unauthorized under 0038), multi-robot or Core 0.2 progress, or any new language feature.
- **Architectural boundary:** `dimos-orchestration` is a low-level, dimOS-bound state machine; RoboLang is a portable,
  AI-authored, statically checked task language with refusal benchmarks and observation-verified goals. Bypassing
  `dimos-orchestration` keeps that boundary clean.

## 5. The spike: go or no-go

Headless on CPU in one Cloudroom sandbox (no GPU, no paid API, no hardware), checking `df -h` before fetching LFS
assets:

| # | Check | Passes when | Result |
|---|---|---|---|
| K1 | Install `dimos-unitree[onnx]` + minimal LFS assets at pinned commit `be0d0688` | Installs cleanly in an isolated venv inside sandbox disk/RAM limits; LFS download size recorded | **Pass, with deviations (2026-12-30).** Needed Python 3.12 (`dimos-unitree` rejects system 3.11.2), `libegl1`, `portaudio19-dev` (pulled by Go2's `unitree-webrtc-connect -> pyaudio`), and undeclared workspace package `dimos-manipulation` (imported by `unitree_g1_groot_wbc.py`). Venv: **3.1 GiB**; G1 LFS assets: **107 MB** compressed / **217 MB** extracted (including `balance.onnx` 1.89 MB, `walk.onnx` 1.89 MB, `g1_gear_wbc.xml` and STL meshes) |
| K2 | Headless G1 balance on CPU (`unitree_g1_groot_wbc` with `MujocoSimModule(headless=True)`) | The G1 stands free for 30 s simulated on `CPUExecutionProvider`; real-time factor measured | **Pass (2026-12-30).** 30.00 s simulated in 30.01 s wall time (**1.00× real time**) on 4 CPUs, zero GPU; pelvis `z = 0.7450–0.7455 m`, lateral drift **1.64 cm**, max tilt **1.46°** (median 1.34°); `/g1/imu` and `/g1/joints` at **197.0 Hz** over LCM. Required loopback multicast (`lo multicast on`, `224.0.0.0/4 dev lo`), pinned `domain_id`/`LCM_DEFAULT_URL`, and `PYTEST_VERSION=1` to skip interactive `sudo` configurator prompt |
| K3 | RGB head camera stream | `MujocoSimModule` with `enable_color=True` publishes valid RGB frames + `CameraInfo` headless (EGL/Mesa) while seeing a fiducial marker | **Pass, with deviations (2026-12-30).** `g1_gear_wbc.xml` already embeds a narrow-FOV `head_color` camera (`fovy=42.5°`, tilted 47.6° down). Required `JpegLcmTransport` (raw 640×480 RGB exceeded default Linux UDP buffer), `n_workers=3` (dedicated worker per module), `shadows="off"`, `keep_realtime="on"`, and post-arm `MujocoSimModule.reset()` (robot otherwise falls during initial EGL startup). Detected ArUco `DICT_4X4_50` ID 1 with `solvePnP` at **1.461 m** (true 1.42 m); `z = 0.748 m`, max tilt 1.90°. [Head camera frame](../../docs/evidence/dimos-spike/k3_head_camera.png) |
| K4 | External `/cmd_vel` walk over LCM | A standalone Python process (outside `dimos-orchestration`) publishes `Twist` on `/cmd_vel`; the G1 walks ≥ 1.5 m and `/g1/joints` + `/g1/imu` arrive cleanly | **Pass (2026-12-30).** Standalone Python process walked the G1 **1.812 m** in 4.12 s (`0.45 m/s`), `z = 0.745 m`, max tilt **8.26°**, receiving 638 IMU + 639 JointState messages over LCM |
| K5 | Biped stop vs `halt()` | Zero velocity leaves the G1 standing; calling `MujocoG1Connection.halt()` is measured and recorded (confirming H25/H30 in sim) | **Pass / measured (2026-12-30).** Zero-velocity stop coasted **12.6 cm** and held standing 5 s (`z = 0.747 m`, `min_z = 0.731 m`, max tilt **4.95°**). Stopping `ControlCoordinator` + calling `MujocoG1Connection.halt()` dropped the robot in **0.50 s** (`min_z = 0.065 m`, max tilt **107.29°**), confirming H25/H30 in simulation |
| K6 | One false-success check | Same walking `.rob` runs; when the station marker is occluded or moved while `/odom` reaches the target coordinate, RoboLang returns `FAILED` (0 false successes) | **Pass (2026-12-30).** Unmodified [`bench/reference/e_park_amr.rob`](../../bench/reference/e_park_amr.rob) (Task IR 1.2) compiled via `robolang.ir.compile_source` (`e_pick_place.rob` refused before motion with `S508`). **Normal scene** (IMU yaw heading hold + closed-loop camera servo, never reading `/odom`): 4/4 frames detected station marker ID 7 at **1.441 m**, `tilt = 1.45°`, RoboLang **`SUCCEEDED`** (oracle `/odom`: 0.191 m from target, `ARRIVED`). **Occluded fault scene**: naive `/odom` controller reached 0.161 m from target and reported **`ARRIVED`**; RoboLang observed 0/4 detections and returned **`FAILED (S302/S517)`** (**0 false successes**). [Comparison frame](../../docs/evidence/dimos-spike/k6-normal-vs-fault.png) |

**No-go** if K1 exceeds sandbox disk/RAM or breaks on missing binary wheels, if K2 cannot run headless on CPU at usable
real-time ratio, or if K3 cannot render RGB frames from `MujocoSimModule` without patching dimOS core. On no-go, close
this record as "revisit when `dimos-unitree` ships self-contained PyPI wheels".

## Spike results (2026-12-30)

One Cloudroom sandbox (4 CPUs, 7.8 GiB RAM, no GPU, `MUJOCO_GL=egl`, zero API spend), `dimensionalOS/dimos` at commit
`be0d0688` (2026-12-29), Python 3.12.16 via `uv`, `mujoco 3.10.0`, `onnxruntime 1.24.1` (`CPUExecutionProvider`),
`lcm 1.5.3`. Evidence: [`docs/evidence/dimos-spike/`](../../docs/evidence/dimos-spike/)
([`k6_results.json`](../../docs/evidence/dimos-spike/k6_results.json),
[K3 head camera](../../docs/evidence/dimos-spike/k3_head_camera.png),
[K6 normal vs fault](../../docs/evidence/dimos-spike/k6-normal-vs-fault.png)).

- **Verdict: GO.** All six checks (K1–K6) passed headless on CPU without patching dimOS core and without running
  `dimos-orchestration`.
- **Two operational limits measured for any future build:**
  1. **CPU render budget:** 640×480 RGB at **2 fps** (`shadows="off"`, `keep_realtime="on"`, `n_workers=3`) keeps the
     50 Hz WBC rock-solid; raising software Mesa rendering to **5 fps** starved the sim loop and caused walking falls.
  2. **Packaging & host setup:** `dimos-unitree` currently omits `dimos-manipulation` from its own `pyproject.toml`,
     requires `portaudio19-dev` (via Go2's `unitree-webrtc-connect -> pyaudio`) and `libegl1`, and requires loopback
     multicast (`lo multicast on`, `224.0.0.0/4 dev lo`) plus a pinned `domain_id`/`LCM_DEFAULT_URL` for external LCM
     clients.
- **Correction to section 2 point 1:** `g1_gear_wbc.xml` (from LFS) actually includes Dex3 hand visual meshes
  (`left_hand_thumb/middle/index`), unlike `g1_29dof.xml` in git, but remains 29 DoF with **zero hand actuators** — so
  the `grasp`/`place` refusal (`S508`) still holds unchanged.

## Build and acceptance results (2026-12-30)

Owner approved building the optional backend (`backends/dimos_g1/`, package `robolang-dimos`, 28/28 offline unit tests
passing without dimOS installed, `ruff check .` clean). Evidence:
[`docs/evidence/dimos-acceptance/`](../../docs/evidence/dimos-acceptance/)
([`records.jsonl`](../../docs/evidence/dimos-acceptance/records.jsonl),
[`summary.json`](../../docs/evidence/dimos-acceptance/summary.json)).

| Case | Repeats | Result | Notes |
|---|---|---|---|
| `bench/reference/e_park_amr.rob` (unmodified) | 3 | **2/3 `SUCCEEDED`**, 1/3 `FAILED (S517)` | 2 passing runs arrived within 14.1–17.6 cm (`ARRIVED`); rep 1 coasted to `y = -0.492 m` (`NOT_ARRIVED`) and RoboLang honestly failed it with `S517` |
| `bench/reference/e_pause_home.rob` (unmodified, 2 stations + `wait for 500 ms`) | 3 | **3/3 `SUCCEEDED`** | All 3 runs arrived within 9.8–11.9 cm of `home` (`ARRIVED`), zero falls |
| `e_park_amr_occluded` (scripted false-success fault) | 3 | **3/3 `FAILED (S517)`** | Naive `/odom` controller landed 3.1–5.9 cm from `home` and reported `ARRIVED` 3/3 times; RoboLang observed 0/4 detections and failed closed (**0 false successes**) |
| Static refusals (`e_pick_place.rob`, `w_ready_mobile.rob`, `e_wait_zone.rob`) | 3 | **3/3 `FAILED (S508)`** | Refused before any motion (`motion_started: false`, zero commands sent) |

- **Totals:** **0 false successes** across all 12 runs; **0 falls** across all 9 live MuJoCo G1 episodes (`z = 0.745–0.747 m`); **6/6** oracle verdict agreement on normal tasks (5 `SUCCEEDED`/`ARRIVED`, 1 `FAILED`/`NOT_ARRIVED`).
- **Startup lesson baked into `sim_server.py`:** dimOS's 6-step ONNX policy history occasionally retained a pre-reset
  fall during EGL init; verifying `tilt < 10°` after `MujocoSimModule.reset()` (retrying reset if needed before
  signaling ready) eliminated all startup falls.

## 6. Risks

- **New hazard H40:** *a competing runtime orchestrator or simulator ground-truth odometry masks a failed task as
  complete.* In dimOS, `dimos-orchestration` can run concurrent transitions/retries and `MujocoSimModule.odom` exposes
  `data.qpos` directly. Controls: Y2 (bypass `dimos-orchestration`, single mission owner), Y5 (forbid `/odom` and
  `body_poses` as executor evidence; camera/IMU/joint observations only).
- **Existing biped hazards H25 and H30 apply directly:** `MujocoG1Connection.halt()` zeroes `kp` (dropping the robot),
  and `ControlCoordinator` is a user-space balance process whose stall or exit drops the robot. Controls: Y7 (zero
  velocity only, keep coordinator alive) and `S516` fall detection from `/g1/imu`.
- **Fast-moving 0.1.0 monorepo and LFS weight.** `dimensionalOS/dimos` merges dozens of PRs per week and has not yet
  stabilized PyPI packages (`dimos-core` not published). Pinning a commit (or unpatched mirror fork) contains drift for
  the demo, but maintaining a long-lived backend would carry upkeep cost.
- **Strategic distraction.** RoboLang currently has zero known outside users (strategy P5). Building a 5th backend
  only earns its place if it serves a concrete portability + distribution demo, not as an open-ended maintenance track.

## 7. Open points for the owner

1. **Decisions Y1–Y10.** Approve as recommended, or amend?
2. **Scope lock.** Confirm **Unitree G1 walking/navigation only** (`grasp`/`place` refused with `S508`; no Go2, no
   drones, no `dimos-orchestration` compiler)? Recommended: **yes**.
3. **Run the CPU spike now?** Run K1–K6 in this sandbox (zero API spend, zero GPU; check `df -h` first for LFS size)
   to get a hard go/no-go before committing to any backend code? Recommended: **yes**, if you want the G1 portability
   demo; **no** (close as watched competitor) if you prefer to stay strictly on H4 / adoption.
4. **Public contact with Dimensional.** Any public demo, issue or PR referencing `dimensionalOS/dimos` happens only
   **after** a passing spike and only by the owner. Recommended: **yes**.

## 8. Sources (read 2026-12-30)

- Repository `dimensionalOS/dimos`, `main` commit `be0d06888b9e1f16a7dca5035378fd767a2936c4` (2026-12-29):
  - `packages/dimos-unitree/python/dimos/robot/unitree/g1/README.md`, `config.py`, `manip_config.py`,
    `assets/g1_29dof.xml`, `blueprints/unitree_g1.py`, `blueprints/primitive/unitree_g1_groot_wbc.py`,
    `blueprints/basic/unitree_g1_groot.py`, `blueprints/basic/unitree_g1_onboard.py`,
    `blueprints/primitive/unitree_g1_nav_simple.py`, `modules/connection.py`
  - `packages/dimos-unitree/python/dimos/control/tasks/g1_groot_wbc_task/g1_groot_wbc_task.py`
  - `packages/dimos-unitree/python/dimos/simulation/engines/mujoco_g1_connection.py`
  - `packages/dimos-unitree/python/pyproject.toml`
  - `packages/dimos-unitree/docs/platforms/humanoid/g1/index.md`
  - `packages/dimos-simulation/python/dimos/simulation/engines/mujoco_sim_module.py`
  - `packages/dimos-orchestration/python/README.md`, `dimos/orchestration/checks.py`, `definition.py`, `engine.py`
  - `docs/platforms/safety/index.md`
- GitHub PR metadata read 2026-12-30: `#3819` (closed unmerged), `#5203`, `#5262`, `#5263`, `#5626` (merged).
- PyPI metadata read 2026-12-30: `dimos` (`0.0.16.post1`), `dimos-unitree` (`0.0.1`), `dimos-core` (404),
  `dimos-orchestration` (404).
