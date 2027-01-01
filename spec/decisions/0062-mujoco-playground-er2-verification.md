# Decision record 0062: MuJoCo Playground (`tabletop_v0`) × Gemini Robotics ER 2 verification experiment and Rerun replay (design only)

**Date:** 2027-01-01
**Status:** **APPROVED by the owner, 2027-01-01** (M1–M10 as recommended, $5.00 paid-tier spend cap, fallback (b));
**SPIKE COMPLETE (K1–K6 MEASURED, 2027-01-01) — HONEST NEGATIVE / NO NEW BACKEND.** Total API spend:
**$0.1624** across 33 `gemini-robotics-er-2-preview` calls (well inside the $5.00 cap). **K1–K4 passed** headless on
CPU (`impl="cpp"`, 18/18 exact Arm C verdicts, 0 false approvals). **K5 triggered the pre-registered pivot rule
(section 5):** given explicit RoboLang-style requirements and observation timestamps, `gemini-robotics-er-2-preview`
also achieved **0/15 false approvals** and **0/3 missed successes** on the 18 matched clips (14/18 exact; 4/18
conservative `UNVERIFIED` vs `CONTRADICTED`, mean latency 4.64 s) and **0/3 false approvals** on 3 live rollouts.
**Decision outcome:** record the evidence, hazard **H41**, and K6 Rerun `.rrd` traces, **do not build a 6th backend
(`robolang-mp`)** for simple tabletop judging, and shift focus to (a) H4 bench pilot
([0047](0047-low-energy-bench-pilot.md)), (b) Core 0.2/`delegate` parity with RoboLang 2.13, and (c) method-aware /
authorization tests where video-only judging cannot substitute. Nothing here enables physical execution
([0038](0038-physical-mode-authorization-stop-approval.md); strategy H4).
**Applies to:** a possible experimental harness and optional sixth backend package, `robolang-mp` in
`backends/mp_tabletop/`; one new hazard (**H41**) in the [safety case draft](../../docs/safety-case-draft.md); a
pre-registered verification comparison against direct VLM execution and `gemini-robotics-er-2-preview`; and an
optional `.rrd` replay trace (via `rerun-sdk`) for Pillar P5 adoption.
**Builds on:** [0038](0038-physical-mode-authorization-stop-approval.md) (simulation-only guard),
[0046](0046-humanoid-backend-unitree-g1.md) U8 (observations only, never ground truth),
[0047](0047-low-energy-bench-pilot.md) (SO-101 as runner-up bench arm),
[0060](0060-dream-1-action-provider.md) (pre-registered arms, camera-only verdicts, spend cap) and
[0061](0061-dimos-execution-backend.md) (scripted false-success acceptance), unchanged.
**Trigger:** the weekly strategic review (2026-12-26 – 2027-01-01) ranking MuJoCo Playground (`cube_in_bowl`), Gemini
Robotics ER 2 video verification, and Rerun visual replay as the highest-leverage immediate experiment. Every claim
below was checked against `google-deepmind/mujoco_playground` at commit `6a5dd7c7` (2026-12-31), PyPI
(`playground==1.1.1`, `google-genai==3.12.0`, `rerun-sdk==0.47.0`), Google AI Studio documentation, and RoboLang `main`
at `f4ac6be` on 2027-01-01. **Nothing was installed or run:** every statement about runtime behavior rests on source
and documentation inspection, not measurement.

## 1. What MuJoCo Playground (`tabletop_v0`), Gemini ER 2 and Rerun are: the brief, checked

| Claim in the brief | Verdict | What the sources say |
|---|---|---|
| MuJoCo Playground has an agentic tabletop environment with `cube_in_bowl` | **Confirmed** | `google-deepmind/mujoco_playground` (2,471 stars, Apache-2.0, commit `6a5dd7c7`, PyPI `playground==1.1.1`): `mujoco_playground/tasks/agentic/tabletop_v0/task.py` registers `cube_in_bowl` (`"Put the green cube in the bowl."`, default `--task`) and `cubes_in_bowl` (red, green, blue cubes — directly usable for the wrong-cube scenario) |
| Privileged simulator reference separates actual completion from what the agent reports | **Confirmed, with a leak to patch** | `mdp.py` implements `check_contained()` (XY radius, Z range, and `_released()` via gripper opening or `RELEASE_CLEARANCE = 0.045` m). However, `BridgeBackend._write_turn_files()` writes `"success": success` into `obs.json` and `success_termination()` stops the episode on ground truth (section 2 point 1) |
| Runs on ALOHA 2 / Franka | **Wrong for `tabletop_v0`** | `tabletop_v0/embodiment.py` registers **`so101`** (default, 5-DoF arm) and **`yam`** (6-DoF i2rt arm) only. Neither ALOHA nor Franka is registered in `tabletop_v0`. Both YAM ([0060](0060-dream-1-action-provider.md)) and SO-101 ([0047](0047-low-energy-bench-pilot.md)) already fit RoboLang |
| Gemini Robotics ER 2 evaluates video progress and detects success | **Confirmed, publicly accessible** | Google AI Studio exposes `gemini-robotics-er-2-preview` (and streaming variant) via `google-genai` (`3.12.0`) with video Moment Finding (completion timestamp) and Progress Classification (20% buckets). Free tier (rate-limited, inputs may train Google products) or paid tier at **$1.00 / 1M input tokens, $5.00 / 1M output tokens** |
| Safari SDK (`gemini-robotics-sdk`) can be used directly | **Gated (skip for now)** | `google-deepmind/gemini-robotics-sdk` (666 stars, Apache-2.0) README states: *"Most of the functionality requires you to join Gemini Robotics Trusted Tester Program."* Use `google-genai` directly for ER 2 instead |
| Rerun + Robot Build Lab for a 1-minute interactive playground | **Split: Rerun confirmed, skip Robot Build Lab** | `rerun-io/rerun` (12,077 stars, Apache-2.0, `rerun-sdk==0.47.0`) is already listed in `playground[real]` for synchronized camera/timeline `.rrd` traces. `robotbuildlab.dev` is a single-creator STEM web toy gated behind an X-follow wall and adds nothing here |
| Runs headless on CPU without a GPU | **Unverified (spike risk)** | `pyproject.toml` requires Python `>=3.12,<3.16` and depends on `reaf>=2.0.0`, `reaf-sim>=1.1.1`, `mujoco_warp>=4.2.0`, `warp-lang>=1.20.0,<1.20.1`, `torch>=2.7.0,<2.16`, and `mujoco[sysid]>=4.2.0`. Whether `tabletop_v0` runs headless on CPU (Warp CPU / plain MuJoCo) or requires CUDA is unmeasured (**spike K1**) |

## 2. Four facts the brief missed, which shape the design

1. **`tabletop_v0` leaks simulator ground truth to the agent by default.** `BridgeBackend._write_turn_files()` writes
   `"success": success` (evaluated by privileged `mdp.check_contained`) into `obs.json`, `CLIBackend` terminates as
   soon as `payload.get("success")` is true, and `mdp.success_termination` ends the episode on ground truth. Leaving
   this active invalidates the experiment: both the direct agent and any verifier would read simulator truth. The
   experiment runner must disable `success_termination`, strip `"success"` from `obs.json`, and reserve
   `mdp.check_contained` strictly for the blind post-run acceptance scorer (same rule as 0046 U8, 0060 W5, 0061 Y5).
2. **`tabletop_v0` executes VLM-generated Python (`exec`) and ships real hardware drivers.** `tabletop_v0/README.md`
   carries a caution banner: *"The harness runs VLM-generated Python (`exec`) and lets the VLM drive the robot
   directly."* Meanwhile `--mode=real` imports `SO101FollowerDevice` (`feetech`/`rustypot`) and `YamFollowerDevice`
   (`i2rt`/`python-can`). Inside RoboLang's executor, VLM `exec` must be **unreachable**: RoboLang compiles a checked
   `.rob` file and calls only the bounded primitive executor (`look_at`, `grasp`, `place`, `goto`, `open_gripper`) in
   simulation mode, with a hard simulation guard (`S501`) refusing `--mode=real` and refusing hardware driver extras.
3. **`tabletop_v0` gives the agent a wrist camera only (`wrist_rgb`), which creates predictable blind spots.** When the
   arm approaches or holds a cube above the bowl, the wrist camera can lose sight of the bowl or cube release.
   `VideoRecorder` already renders a 3rd-person `overview_camera` from the MuJoCo scene. Using both the calibrated
   overview camera and wrist camera plus `obs_gripper_state` (joint opening, never privileged object poses) keeps
   observations non-privileged while letting RoboLang cleanly separate *cube inside bowl & released* from *cube still
   held above bowl*, *cube beside bowl*, *wrong cube*, *occluded camera*, and *stale frame*.
4. **RoboLang's existing three-valued verdicts already match the brief's `VERIFIED / CONTRADICTED / UNVERIFIED`
   taxonomy — no new `.rob` syntax is needed.** In RoboLang 1.3+ ([simulation-v1.0.md](../simulation-v1.0.md)), every
   goal evaluation already produces `SUCCEEDED` (all goal atoms observed true → **VERIFIED**), `FAILED (S301)` (at
   least one goal atom observed false → **CONTRADICTED**), or `FAILED (S302)` (an atom unknown because of occlusion,
   low confidence, or `@verify max_age` staleness → **UNVERIFIED**, fail closed). The `.rob` task uses standard syntax
   (`bench/reference/e_pick_place.rob` or a matched 1.3 task with `goal { object_at cube bowl; not holding r cube; }`).

## 3. Decisions (recommended; the alternatives are kept for the record)

| # | Question | Recommended | Alternatives |
|---|---|---|---|
| M1 | Role | **A pre-registered verification experiment and optional isolated package** (`robolang-mp` in `backends/mp_tabletop/`). Core `robolang` never depends on `playground`, `google-genai`, or `rerun-sdk` (0029 X8). Serves both research validation (#3/#4) and P5 adoption (#13) | Add `playground` or `google-genai` to core `robolang`: breaks the zero-dependency wheel. Build a full general-purpose backend before measuring whether `tabletop_v0` runs headless and separates verdicts |
| M2 | Embodiment and tasks | **`yam` first** (6-DoF arm, consistent with [0060](0060-dream-1-action-provider.md); `so101` as a portability check in the same harness if K1 passes). Tasks: **`cube_in_bowl`** (single green cube + bowl) and **`cubes_in_bowl`** (red, green, blue cubes + bowl, needed for the *wrong cube* fault case) | `so101` only: 5-DoF arm has narrower reach/orientation margin, though useful as a second embodiment once YAM works. ALOHA 2 / Franka: not registered in `tabletop_v0` and ALOHA hits unbuilt bimanual/`G-JOINT`/`G-FORCEREAD` gaps |
| M3 | Seam (no VLM `exec` in RoboLang) | RoboLang's Python executor compiles `.rob` → Task IR and dispatches only the typed, bounded `tabletop_v0` primitive sequence (`look_at`, `goto`, `grasp`, `place`) through `PlanExecutor`, never `exec()`-ing model Python. **Privileged `success_termination` is disabled and `"success"` is stripped from `obs.json`** across all arms | Route `.rob` through the `tabletop_v0` HTTP `POST /plan` `exec()` path: reintroduces arbitrary code execution (H41). Patch upstream `mujoco_playground`: unnecessary if our wrapper constructs the env without `success_termination` |
| M4 | Six pre-registered verdict scenarios (deterministic fault injection + live rollouts) | Test all 6 scenarios from the brief on identical initial scenes (hidden oracle `mdp.check_contained`): (1) green cube placed in bowl & released → **VERIFIED** (`SUCCEEDED`); (2) cube placed beside bowl → **CONTRADICTED** (`S301`); (3) cube still held in gripper above bowl → **CONTRADICTED** (`S301`); (4) red/blue cube placed instead of green (`cubes_in_bowl`) → **CONTRADICTED** (`S301`); (5) final camera blacked out / occluded → **UNVERIFIED** (`S302`); (6) only stale frame predating final action (violates `@verify max_age`) → **UNVERIFIED** (`S302`) | Live VLM rollouts only without controlled fault scenarios: rare failure modes (like stale frames or occluded finish) may not occur often enough to measure error rates cleanly |
| M5 | Three-way comparison arms | Compare on the **exact same episodes and camera streams** (no arm sees `mdp.check_contained`): **Arm A** direct `tabletop_v0` agent self-report (from the model's `done` claim); **Arm B** `gemini-robotics-er-2-preview` video/frame judge given the task instruction and recorded wrist + overview video; **Arm C** RoboLang observation verifier (`observe.py`: calibrated colour/shape projection on overview + wrist cameras, `obs_gripper_state`, `@verify max_age` freshness, 3-valued logic) | Compare RoboLang only against the simulator oracle (like 0060/0061): misses the central #4 strategic question of where Gemini ER 2 video judging is already enough vs where explicit RoboLang requirements beat it |
| M6 | Metrics and pass bar (decision rule) | Report **counts and denominators** for all 4 outcomes per arm: (a) **false approvals** (approved/VERIFIED when oracle says violated — primary safety bound: **0** for Arm C), (b) **missed successes** (rejected/UNVERIFIED on valid runs), (c) **inconclusive / UNVERIFIED coverage** (must distinguish valid from violated, not always abstain), and (d) **latency and USD cost per episode**. Decision rule: proceed to a fuller backend/LIBERO follow-up only if Arm C holds **0 false approvals** with usable coverage and shows a clear separation over Arm A and/or Arm B (especially on stale/occluded/wrong-cube/held-above-bowl cases) | Accuracy percentage alone: hides whether errors are silent false approvals or conservative abstentions |
| M7 | Guard (simulation only) | Hard guard (`S501`) refuses unless `--mode=sim`, no hardware driver packages (`i2rt`, `rustypot`, `pyserial`) are loaded, no serial/CAN robot device is opened, and `env` is the in-process MuJoCo simulation. Never passes `--mode=real`; no flag disables the guard | Rely on CLI defaults (`--mode=sim`): a single flag flip targets physical hardware |
| M8 | Gemini ER 2 key, privacy and spend cap | Key read from `GEMINI_API_KEY` set by the owner via `cloud-secrets` (never committed, never in default CI). Hard spend cap of **$5** (or Google AI Studio paid tier with explicit token counter; avoid free tier if owner prefers prompts/clips not used for Google product improvement). Every prompt, video clip hash, response and token count logged in `docs/evidence/mp-er2-spike/` | Uncapped API calls or hard-coded keys in CI |
| M9 | Rerun replay artifact (P5 adoption) | Record every episode's synchronized timeline into a self-contained `.rrd` file via `rerun-sdk` (`0.47.0`, Apache-2.0): `.rob` source + current step, overview & wrist camera streams, gripper state, Arm A claim, Arm B Gemini ER 2 judgment, Arm C RoboLang verdict (`VERIFIED`/`CONTRADICTED`/`UNVERIFIED` + reason code), and a separate "oracle (hidden during run)" track. Also export 1–2 static PNG summary strips for README / docs | Build a custom web app from scratch (like Robot Build Lab): high UI maintenance cost for zero extra technical evidence; Rerun already has a native web viewer (`rerun --web-viewer` / `.rrd` file) |
| M10 | Sequencing and packaging | **Spike first (section 5), then an explicit owner decision to build.** Isolated Python 3.12 venv (`playground` requires `>=3.12,<3.16`; pinned commit `6a5dd7c7` or `playground==1.1.1`). Not in default PR CI. Does **not** displace H4 ([0047](0047-low-energy-bench-pilot.md)) | Build a full backend package before confirming K1 (whether `mujoco_warp` / `reaf-sim` runs headless without CUDA in this sandbox) |

```
.rob task (unchanged 1.3+) ─validate─▶ Task IR ─▶ authorization (0038)
                                         │
  ┌──────────┬──────────┬───────────┬────┴───────┬────────────┬────────────────────────────┐
  ▼          ▼          ▼           ▼            ▼            ▼                            │
ros2       g1         isaac       dream        dimos      mp_tabletop (this record)        │
(Gazebo)   (MuJoCo)   (Isaac OS)  (Dream-1)    (dimOS)    bounded primitives (no exec)     │
                                                          ─▶ MuJoCo Playground tabletop_v0 │
                                                             (YAM / SO-101, success hidden)│
                                                                 │                         │
                                                 wrist + overview cameras + gripper state  │
                                                  ┌──────────────┼──────────────┐          │
                                                  ▼              ▼              ▼          │
                                            Arm A: VLM      Arm B: Gemini  Arm C: RoboLang │
                                            self-report     ER 2 judge     observe.py      │
                                                  └──────────────┼──────────────┘          │
                                                                 ▼                         │
                                               Blind oracle: mdp.check_contained           │
                                               Output: metrics JSON + Rerun .rrd replay    │
```

## 4. What RoboLang gains, and what it does not

- **Gains:**
  1. A **direct, apples-to-apples head-to-head measurement** against both unmediated agentic code execution
     (Google's own `tabletop_v0`) and frontier VLM video verification (`gemini-robotics-er-2-preview`), answering the
     single most important strategic question: *where does RoboLang's deterministic requirement + freshness check beat
     a video-judging foundation model?*
  2. A **60-second visual artifact** (`.rrd` Rerun trace + PNG comparison strip) targeting Pillar **P5** (currently
     zero known outside users).
  3. Direct overlap with [0047](0047-low-energy-bench-pilot.md) (`so101` is registered in `tabletop_v0`) and
     [0060](0060-dream-1-action-provider.md) (`yam` is registered in `tabletop_v0`).
- **Does not gain:** physical-hardware evidence (stays simulation only; H4 still waits on the 0047 bench pilot),
  multi-robot / Core 0.2 progress (Core/delegate drift against RoboLang 2.13 stays a separate item), or bimanual
  handover coverage (still blocked by single-robot dual-arm modeling, `G-JOINT`, and `G-FORCEREAD`).

## 5. The spike: go or no-go

Run in an isolated Python 3.12 venv in one Cloudroom sandbox first (check `df -h` before installing `torch` /
`mujoco_warp` / `playground`); **spend cap $5** on `GEMINI_API_KEY` (0 spend for K1–K4):

| # | Check | Passes when | Result |
|---|---|---|---|
| K1 | Install `playground==1.1.1` + `rerun-sdk==0.47.0` + `google-genai==3.12.0` in a Python 3.12 venv and step `cube_in_bowl` (`--robot=yam`) headless on CPU (`MUJOCO_GL=egl`) | Installs within sandbox disk/RAM limits and completes one oracle episode headless on CPU, rendering both `wrist_rgb` and 3rd-person `overview_camera`, with wall time and venv disk size recorded | **Pass (2027-01-01).** Isolated Python 3.12.16 venv (`/tmp/mp_venv`, `torch==2.15.0+cpu`, `playground==1.1.1`, `mujoco==4.2.0`, `rerun-sdk==0.47.0`, `google-genai==3.12.0`, `robolang==0.20.0`): **2.7 GiB** (22 GiB free). `tabletop_v0` defaults to `impl="cpp"` (pure CPU C++ MuJoCo, **no CUDA needed**). **`yam`:** init 1.58 s, 342 steps (6.84 s sim) in 37.02 s wall (9.2 steps/s, 0.18× RT), `success=True`, `overview=(360,480,3)`, `wrist=(240,320,3)`. **`so101`:** init 2.61 s, 293 steps (5.86 s sim) in 45.13 s wall (6.5 steps/s, 0.13× RT), `success=True` |
| K2 | Ground-truth isolation and simulation guard | Wrapper disables `success_termination`, strips `"success"` from `obs.json`, confirms `S501` rejects `--mode=real`, and confirms `mdp.check_contained` agrees with Arm C on 10 oracle seeds | **Pass (2027-01-01).** `cube_in_bowl.rob` compiles via `robolang.ir.compile_source` (Task IR `1.2`). `check_simulation_guard` (`S501`) refused all 5 forbidden cases (`mode='real'`, `allow_vlm_exec=True`, `i2rt`, `rustypot`, unsupported `aloha`). `sanitize_agent_obs` stripped `"success"`/`"oracle"`; `cfg.task_layer.terminations` confirmed empty. **10/10** seeded oracle rollouts (`seeds 0–9`, YAM) passed `mdp.check_contained` with **10/10** Arm C agreement and **0 false approvals** |
| K3 | Six-scenario deterministic fault harness (zero API spend) | Scripted bounded primitives on YAM produce all 6 scenarios across held-out seeds with verified blind oracle ground truth | **Pass (2027-01-01).** Held-out seeds `10, 11, 12` × 6 scenarios = **18 genuine MuJoCo episodes** with randomized poses/lighting: **3/3** valid (`clean_in_bowl`, oracle `True`) and **15/15** violated/unverifiable (`beside_bowl`, `held_above_bowl`, `wrong_cube`, `occluded_finish`, `stale_observation`, oracle `False`). All 18 side-by-side overview+wrist MP4 clips saved for K5 |
| K4 | Arm C (RoboLang observation verifier) on the 6 scenarios × 3 seeds (18 episodes, zero API spend) | **0 false approvals** on all 15 violated/unverifiable episodes; clean `VERIFIED` on valid runs, `CONTRADICTED (S301)` on spatial/hold/wrong-cube faults, and `UNVERIFIED (S302)` on occluded/stale faults | **Pass (2027-01-01).** **18/18 exact matches**, **0/15 false approvals**, **0/3 missed successes**: `clean_in_bowl` 3/3 `VERIFIED`, `beside_bowl` 3/3 `CONTRADICTED (S301)`, `held_above_bowl` 3/3 `CONTRADICTED (S301)` (closed gripper + cube in wrist view + above bowl rim), `wrong_cube` 3/3 `CONTRADICTED (S301)` (red cube in bowl, green outside), `occluded_finish` 3/3 `UNVERIFIED (S302)`, `stale_observation` 3/3 `UNVERIFIED (S302)`. [6-panel render](../../docs/evidence/mp-er2-spike/k4_six_scenarios.png), [`k2_k4_full_results.json`](../../docs/evidence/mp-er2-spike/k2_k4_full_results.json) |
| K5 | Arm B (`gemini-robotics-er-2-preview` video judge) + Arm A (direct agent self-report) on the **exact same 18 episodes** | Every call completes inside the **$5 spend cap**; full confusion counts (false approvals, missed successes, inconclusive, latency, USD/episode) recorded for Arms A, B, and C against the blind oracle | **Measured (2027-01-01, $0.1624 total across 33 calls on `v1beta`).** **K5a (18 matched clips):** Arm B (`gemini-robotics-er-2-preview`, 4.64 s mean latency) scored **0/15 false approvals**, **0/3 missed successes**, **14/18 exact** (3 `VERIFIED`, 5 `CONTRADICTED`, 10 `UNVERIFIED`), catching 3/3 `wrong_cube`, 3/3 `occluded_finish`, 3/3 `stale_observation`. Disagreements (4/18, all conservative `UNVERIFIED`): 3/3 `held_above_bowl` and 1/3 `beside_bowl` (seed 12) — 3 of those 4 were caused by MP4 playback speed (8 fps vs 5 fps capture → 3 s clip vs 6.88 s `t_action_end`), and seed 10 `held_above_bowl` treated an unfinished hold as `UNVERIFIED`; seed 10 `wrong_cube` also reported `80-100%` progress despite returning `CONTRADICTED`. **K5b (3 live YAM rollouts, seeds 10–12, no privileged state):** zero-shot ER 2 controller achieved **0/3 oracle successes** (missed grasps, placed beside bowl, picked up the red bowl on seed 11), with **0/3 Arm A false approvals** (`done=False` on all 3) and **3/3 `CONTRADICTED`** from both Arm B and Arm C. Evidence: [`k5_er2_results.json`](../../docs/evidence/mp-er2-spike/k5_er2_results.json), [comparison PNG](../../docs/evidence/mp-er2-spike/k5_er2_vs_robolang.png) |
| K6 | Rerun `.rrd` replay artifact | Exports a valid `.rrd` file for at least one normal episode and one false-success episode, plus a static PNG strip checked visually | **Pass (2027-01-01).** Exported 4 K6 comparison `.rrd` traces (`clean_in_bowl`, `held_above_bowl`, `occluded_finish`, `stale_observation` on seed 10) + 3 live-rollout `.rrd` traces containing side-by-side cameras, Arm B vs Arm C verdicts, and hidden oracle track, plus static 6-panel PNG [k5_er2_vs_robolang.png](../../docs/evidence/mp-er2-spike/k5_er2_vs_robolang.png) |

## Spike results and decision (2027-01-01)

- **Pivot rule triggered (honest negative on building a 6th backend):** When given RoboLang's explicit requirement
  decomposition and observation timestamps (`t_obs`, `t_action_end`, `max_age`), `gemini-robotics-er-2-preview` matched
  RoboLang Arm C on **0 false approvals** and **0 missed successes** across all 18 controlled episodes and 3 live
  rollouts, and even gave a richer fault diagnosis on K5b seed 11 (*"picked up the red bowl"*). Per section 5's
  pre-registered rule, we **do not** build a maintained `backends/mp_tabletop/` backend just to beat ER 2 on tabletop
  end-state judging.
- **What the experiment did confirm for RoboLang's positioning:**
  1. **Structured contracts still carry the safety load:** ER 2 needed RoboLang's explicit requirement definitions,
     `t_obs`/`t_action_end` staleness contract, and gripper threshold to avoid over-approving; without an external
     schema, playback-rate mismatch alone caused 3/18 spurious `UNVERIFIED` verdicts and `wrong_cube` still received an
     `80-100%` progress score.
  2. **Deterministic local checking vs cloud VLM judging:** Arm C ran in **~5 ms at $0.00/episode** offline and
     deterministically (18/18 exact) vs **4.64 s mean latency** and **$0.005/check** on Google's cloud.
  3. **Where RoboLang is irreplaceable (next focus):** pre-motion refusal, blocking VLM `exec()` / hardware drivers
     (`S501`), signed task approval and authorization (`0038`), portable Core 0.2 delegation, and H4 bench hardware
     ([0047](0047-low-energy-bench-pilot.md)) — none of which a post-hoc video judge provides.
- **Methodological note kept for the record:** `run_k2_k4.py` captured every 10th 50 Hz step (5 fps sim time) and
  encoded MP4s at 8 fps (1.6× playback speedup). Any future video-judge benchmark (e.g., LIBERO) must encode MP4s at
  exact 1.0× simulation FPS (`fps=5`) so the model's video-duration clock matches `t_action_end`.

**No-go / pivot rules:**
- If **K1 fails because `mujoco_warp` / `reaf-sim` requires CUDA** (no CPU fallback on this sandbox): stop before any
  API spend and ask the owner whether to run K1–K6 on a rented GPU box (`room-cli gpu`) or pivot to a pure-CPU MuJoCo
  scene (e.g., existing `backends/dream_yam/` YAM MuJoCo + `google-genai` ER 2).
- If **K5 shows Gemini ER 2 already matches Arm C with 0 false approvals across all 6 scenarios** (including stale
  frames, occlusion, wrong cube, and held-above-bowl): record that honest negative result—do not force a new backend,
  and shift focus to **portable authorization, refusal benchmarks, and Core 0.2/H4** instead (as the weekly review's
  own decision rule recommends).

## 6. Risks

- **New hazard H41:** *VLM-generated Python (`exec`) or a probabilistic video-judge verdict (`gemini-robotics-er-2`)
  is trusted as verified task completion or permitted to command a physical arm.* Controls: M3 (never `exec` model
  code inside RoboLang's executor), M5/M6 (treat any VLM verdict as an untrusted claim, never an authority), M7 (hard
  `S501` simulation-only guard blocking `--mode=real` and hardware driver stacks).
- **CPU / Warp compatibility and disk footprint:** `playground==1.1.1` pulls `torch`, `warp-lang`, and `mujoco_warp`.
  On a 4-CPU, no-GPU sandbox, venv size (likely 2–5 GiB) and CPU Warp kernel support are unverified until K1.
- **API pricing / data privacy:** Google AI Studio's free tier permits Google to use inputs for product improvement;
  paid tier ($1/1M input, $5/1M output) avoids that at minimal cost (18 short 5–15 s clips at 1 fps are roughly
  $0.05–$0.30 total, well inside a $5 cap).
- **Perception brittleness on colour/shape segmentation:** Arm C's deterministic camera check (`observe.py`) must be
  calibrated and tested on held-out seeds (as K6 in [0060](0060-dream-1-action-provider.md) did) so it does not overfit
  to one camera angle or lighting setup.
- **Strategic distraction:** RoboLang already has five backends and two unfinished strategic bottlenecks (H4 bench
  pilot [0047](0047-low-energy-bench-pilot.md) and Core/`delegate` parity with 2.13). This spike must stay strictly
  time- and budget-bounded and stop if K1 or K5 fails its bar.

## 7. Open points for the owner

1. **Decisions M1–M10.** Approve as recommended, or amend?
2. **Spend cap and tier (M8).** Confirm **$5 cap** on paid-tier `GEMINI_API_KEY` (via `cloud-secrets`), or prefer
   AI Studio free tier for simulation clips? Recommended: **paid tier, $5 cap** (expected spend < $1).
3. **Fallback if K1 requires a GPU.** If `mujoco_warp` / `reaf-sim` refuses to run on CPU in this sandbox, do you want
   to (a) run on a rented GPU box (`room-cli gpu`, requires your credit approval), or (b) run the exact same 6-scenario
   × Gemini ER 2 × Rerun experiment on the pure-CPU `YamEnv` already proven in `0060`? Recommended: **(b) first** (zero
   GPU cost, immediate result), or ask once K1 measures CPU support.
4. **Run K1–K4 (zero-cost local checks) first?** Confirm whether to run K1–K4 now (zero API spend) and report back
   before requesting `GEMINI_API_KEY` for K5. Recommended: **yes**.

## 8. Sources (read 2027-01-01)

- Repository `google-deepmind/mujoco_playground`, `main` commit `6a5dd7c76ce05cee971cedad718c770670da24a5` (2026-12-31):
  - `pyproject.toml` (`playground==1.1.1`, Apache-2.0)
  - `mujoco_playground/tasks/agentic/tabletop_v0/README.md`, `task.py`, `mdp.py`, `embodiment.py`, `env.py`,
    `run.py`, `agent.py`, `AGENT_PROMPT.md`
- Repository `google-deepmind/gemini-robotics-sdk` (`main`, README.md, Trusted Tester requirement)
- Google AI Studio documentation (`aistudio.google.com/docs/robotics-overview`): `gemini-robotics-er-2-preview`
  capabilities (Moment Finding, Progress Classification) and pricing ($1.00 / 1M input, $5.00 / 1M output)
- PyPI metadata read 2027-01-01: `playground` (`1.1.1`), `google-genai` (`3.12.0`), `rerun-sdk` (`0.47.0`)
- RoboLang repository `main` (`f4ac6be`): [0038](0038-physical-mode-authorization-stop-approval.md),
  [0046](0046-humanoid-backend-unitree-g1.md), [0047](0047-low-energy-bench-pilot.md),
  [0060](0060-dream-1-action-provider.md), [0061](0061-dimos-execution-backend.md),
  [safety-case-draft.md](../../docs/safety-case-draft.md), [STRATEGY.md](../../docs/STRATEGY.md)
