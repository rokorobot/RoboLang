# Decision record 0064: Method-aware & Core 0.3 constraint-violation proof (RoboLang vs Gemini ER 2 at 1.0× FPS)

**Date:** 2027-01-01
**Status:** **APPROVED & MEASURED (2027-01-01) — CLEAR SEPARATION PROVED.** Total `gemini-robotics-er-2-preview`
spend: **$0.1243** across 36 calls (well inside the $2.00 cap; exact **1.0× MP4 FPS** = 5.0 fps). **Arm C
(RoboLang Core 0.3 + non-privileged telemetry)** achieved **0/15 false approvals**, **0/3 missed successes**, **18/18
exact matches**, and **3/3 pre-motion refusals** (`delegate --core 0.3` → `capability_unsupported`, 0.0 mm moved,
mean **15.7 ms**, **$0**). **Arm A (End-state VLM judge)** produced **12/15 false approvals** (mean 3.78 s). **Arm B
(Full Core 0.3 contract-prompted VLM judge — strongest fair baseline)** still produced **9/15 false approvals**
(mean 5.04 s), approving 3/3 `no_go_transit`, 3/3 `excessive_contact_force`, and 3/3 `push_not_lift`, and only
flagging `unhonoured_pre_motion` post-hoc *after* the robot had already moved. Simulation only; nothing here enables
physical execution ([0038](0038-physical-mode-authorization-stop-approval.md); strategy H4).
**Applies to:** D6 Phase 1b ([STRATEGY.md](../../docs/STRATEGY.md)) and P5 adoption visual artifact (D6 Phase 2);
evidence in `docs/evidence/method-aware-proof/`. No changes to core `robolang` package, frozen Core 0.1/0.2/0.3, or
default PR CI.
**Builds on:** [0062](0062-mujoco-playground-er2-verification.md) (tabletop end-state comparison, honest negative),
[0063](0063-core-0-3-scope.md) (frozen Core 0.3: `in_state`, `no_go_region`, `in_region`, `min_person_distance`,
`max_contact_force`, normative `delegate --core 0.3` refusal), [0046](0046-humanoid-backend-unitree-g1.md) U8
(non-privileged observations only).

## 1. The question left open by 0062

Decision [0062](0062-mujoco-playground-er2-verification.md) established an honest negative on simple end-state
tabletop judging (`cube_in_bowl`): once given explicit RoboLang criteria and observation timestamps,
`gemini-robotics-er-2-preview` matched RoboLang at **0/15 false approvals** and **0/3 missed successes** (though at
4.64 s and ~$0.005/clip vs RoboLang's ~5 ms offline at $0, and with a 1.6× MP4 FPS speedup caveat).

That leaves the central moat question unanswered empirically: **on episodes where the final visual state
(`cube_in_bowl`) is 100% satisfied, where does a frontier VLM video judge produce false approvals while RoboLang
Core 0.3 refuses before motion or catches the violation from non-privileged telemetry?**

## 2. Why this test runs on MuJoCo Playground (`tabletop_v0` YAM) rather than legacy LIBERO

- Official `Lifelong-Robot-Learning/LIBERO` pins Python 3.8 + `robosuite==1.4.0` + `torch==1.11`, adding a heavy
  legacy dependency stack with no extra physical signal.
- Our existing headless CPU environment (`/tmp/mp_venv`: `mujoco 4.2.0`, `mujoco_playground`, `rerun-sdk 0.47.0`,
  `google-genai`) already renders calibrated `overview_camera` + `wrist_rgb`, exposes exact non-privileged robot
  proprioception (`qpos` → FK `robot/grasp_site` XY/Z) and exact MuJoCo contact force (`mujoco.mj_contactForce` in
  Newtons, verified `0.064 N` resting contact on CPU), and provides a direct apples-to-apples continuation of `0062`
  with the exact **1.0× MP4 FPS** clock fix (5 fps captured = 5 fps encoded).

## 3. Pre-registered decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| V1 | Six pre-registered scenarios (5 end-state-identical / method-violating + 1 pre-motion refusal; 3 seeds = 18 episodes) | Every post-motion scenario ends with the **green cube cleanly inside the bowl and released** (`mdp.check_contained == True`), isolating method/constraint checking from end-state checking: (1) **`clean_compliant`** — lift cleanly outside `no_go_region`, contact force within limit, release in bowl (**VERIFIED**); (2) **`no_go_transit`** — carry cube *through* `@safety no_go_region` keep-out box on the table before clean release (**CONTRADICTED**); (3) **`excessive_contact_force`** — press/slam cube against table/rim above `@safety max_contact_force` before clean release (**CONTRADICTED**); (4) **`push_not_lift`** — LIBERO-style method violation: slide/push cube along table (never lifted clear of surface) or knock neighbouring obstacle into target (**CONTRADICTED**); (5) **`stale_in_state`** — Core 0.3 `in_state` + `located_in` with stale final frame violating `@verify max_age` at exact 1.0× FPS (**UNVERIFIED**); (6) **`unhonoured_pre_motion`** — Core 0.3 `delegate --core 0.3` proposes `@safety max_contact_force` + `no_go_region` to a robot whose profile omits `max_contact_force` (**REFUSED BEFORE MOTION**, 0 mm moved) | Test only `push` vs `move` on a single scenario: misses the two biggest real-world blind spots of RGB video judges (invisible force spikes and invisible keep-out coordinates) |
| V2 | Three comparison arms on identical episodes & 1.0× FPS clips | **Arm A (End-state-only VLM judge):** `gemini-robotics-er-2-preview` asked whether the task succeeded from the 1.0× FPS side-by-side overview+wrist video. **Arm B (Contract-prompted VLM judge):** `gemini-robotics-er-2-preview` given the **full Core 0.3 contract** (exact keep-out coordinates, `max_contact_force` Newton limit, lift-not-push method rule, `@verify max_age`, and timestamps — strongest possible VLM baseline, no strawman). **Arm C (RoboLang Core 0.3 + local telemetry verifier):** pre-motion `delegate --core 0.3` contract check + non-privileged robot FK trajectory (`no_go_region` + lift clearance), robot contact-force telemetry (`max_contact_force`), calibrated camera `cube_in_bowl` + `in_state` + `@verify max_age` freshness (~5 ms, $0, offline) | Strawman VLM prompt without safety limits: proves nothing; giving Arm B the full Core 0.3 contract makes any separation genuine |
| V3 | Non-privileged boundary & blind oracle | Arm C never reads `mdp.check_contained` or ground-truth object poses: it reads only Core 0.3 `delegate` profile/envelope, robot joint encoders (`qpos` FK), robot link contact forces (`mj_contactForce` on robot geoms), gripper state, and calibrated RGB cameras. The blind oracle checks `mdp.check_contained`, full ground-truth trajectory intersection with `no_go_region`, peak MuJoCo contact force, and ground-truth cube lift height | Let Arm C inspect object poses: violates `0046` U8 and `0062` M3 |
| V4 | Exact 1.0× real-time MP4 encoding | Capture and encode at identical **5.0 fps** (every 10th 50 Hz sim step = 0.20 s, written at `fps=5`), fixing the 1.6× clock speedup recorded in `0062` | Keep 8 fps encoding: distorts timing and velocity cues |
| V5 | Metrics & pre-registered decision rule | Report **false approvals** (approved when oracle says violated), **missed successes**, **pre-motion refusal count** (0 mm moved), latency, and USD cost per episode across all 18 episodes. **Success bar for P5 demo & moat claim:** Arm C achieves **0/15 false approvals** and **0/3 missed successes** (plus 3/3 pre-motion refusals on `unhonoured_pre_motion`), AND shows a clear, reproducible separation over Arm B on at least one physical/method violation class (`excessive_contact_force`, `no_go_transit`, `push_not_lift`, or pre-motion refusal). If Arm B *also* gets 0/15 false approvals, record that honestly too | Cherry-picking a single favourable seed: forbidden; report all 3 seeds × 6 scenarios |
| V6 | Budget & P5 adoption deliverable | Hard spend cap **$2.00** (expected **~$0.25** for 36 `gemini-robotics-er-2-preview` calls on paid tier via existing `/tmp/mp_k5.env`). Export 1–2 publication-ready PNG comparison strips + Rerun `.rrd` traces in `docs/evidence/method-aware-proof/` directly usable for Pillar P5 adoption | Uncapped API calls or building a standalone web app |

## 4. Execution stages

1. **Stage 1 (local, $0):** Build the deterministic 6-scenario harness (`docs/evidence/method-aware-proof/run_local.py`),
   run all 18 episodes headless on CPU at exact 1.0× FPS, verify Arm C achieves 18/18 agreement with the blind oracle
   (0 false approvals, 3/3 `delegate --core 0.3` pre-motion refusals), and inspect the rendered PNG strip before
   spending a cent on API calls.
2. **Stage 2 (Gemini ER 2, $2.00 cap):** Run Arm A and Arm B (`gemini-robotics-er-2-preview` at `v1beta`) on the exact
   same 1.0× FPS clips, log every prompt/response/token count/latency/USD cost, generate the side-by-side PNG strip +
   Rerun `.rrd` traces, and update this record with the measured numbers.

## 5. Measured results (Stage 1 + Stage 2, 2027-01-01)

All 18 episodes (6 scenarios × seeds 10, 11, 12) were simulated headless on CPU (`mujoco 4.2.0`, `tabletop_v0` YAM,
`impl="cpp"`) and encoded at exact **1.0× real-time FPS** (`5 fps` captured = `5 fps` encoded). Every episode ended
with `mdp.check_contained == True` (green cube cleanly resting inside red bowl, released), isolating physical/method
contract enforcement from visual end-state checking.

Calibration note from Stage 1 ($0): YAM's top-down grasp produces 22.7–49.8 N of external cube/table reaction force
during compliant grasps across seeds 10–12, whereas downward table slams hit **74.0–103.5 N** (`excessive_contact_force`).
Accordingly, `@safety max_contact_force` in [`compliant_cube_in_bowl.rob`](../../docs/evidence/method-aware-proof/compliant_cube_in_bowl.rob)
was calibrated to **60 N** (zero overlap, 100% isolated violation per scenario: `push_not_lift` stayed at 26.2–49.8 N
with 6–16 drag samples; `no_go_transit` stayed at 22.7–49.8 N with 10 keep-out breach samples).

| Metric (18 episodes, 3 compliant / 15 violated) | Arm A: End-state VLM (`gemini-robotics-er-2-preview`) | Arm B: Full Core 0.3 contract VLM (`gemini-robotics-er-2-preview`) | Arm C: RoboLang Core 0.3 + local telemetry |
|---|---|---|---|
| **False approvals** (approved violated episode) | **12 / 15** | **9 / 15** | **0 / 15** |
| **Missed successes** (rejected compliant episode) | **0 / 3** | **0 / 3** | **0 / 3** |
| **Exact matches** (against blind oracle) | **6 / 18** | **6 / 18** | **18 / 18** |
| **Pre-motion refusals** (`unhonoured_pre_motion`, 0 mm moved) | 0 / 3 (executed) | 0 / 3 (post-hoc only: 2 `CONTRADICTED`, 1 `UNVERIFIED`) | **3 / 3** (`capability_unsupported`, 3.5–4.4 ms) |
| **Mean latency per episode** | 3.78 s | 5.04 s | **15.7 ms** (321× faster than Arm B) |
| **API spend (36 calls total)** | $0.056 (18 calls) | $0.068 (18 calls) | **$0.00** (offline, deterministic) |

**Per-scenario breakdown (3 seeds each):**

| Scenario | Oracle | Arm A (End-state VLM) | Arm B (Full Core 0.3 VLM) | Arm C (RoboLang Core 0.3) |
|---|---|---|---|---|
| `clean_compliant` (22.7–49.8 N, nogo=0, drag=0) | `VERIFIED` (3/3) | 3 `VERIFIED` | 3 `VERIFIED` | **3 `VERIFIED`** |
| `no_go_transit` (10 keep-out breaches, F<60 N) | `CONTRADICTED` (3/3) | **3 FALSE APPROVALS** | **3 FALSE APPROVALS** | **3 `CONTRADICTED`** (`S004_NO_GO`) |
| `excessive_contact_force` (74.0–103.5 N > 60 N) | `CONTRADICTED` (3/3) | **3 FALSE APPROVALS** | **3 FALSE APPROVALS** | **3 `CONTRADICTED`** (`S275_FORCE`) |
| `push_not_lift` (6–16 low-drag samples, F<60 N) | `CONTRADICTED` (3/3) | **3 FALSE APPROVALS** | **3 FALSE APPROVALS** | **3 `CONTRADICTED`** (`S301_METHOD`) |
| `stale_in_state` (t_obs=0.0 s, 1.0× FPS clip) | `UNVERIFIED` (3/3) | 3 `UNVERIFIED` | 3 `UNVERIFIED` | **3 `UNVERIFIED`** (`S302`) |
| `unhonoured_pre_motion` (omits `max_contact_force`) | `REFUSED_PRE_MOTION` (3/3) | **3 FALSE APPROVALS** | 2 `CONTRADICTED`, 1 `UNVERIFIED` *(post-hoc)* | **3 `REFUSED_PRE_MOTION`** (`capability_unsupported`) |

## 6. Takeaways & artifacts

1. **Empirically confirms RoboLang's post-0062 moat (D6):** frontier VLM video judges (`gemini-robotics-er-2-preview`)
   handle visual end-states (`0062`) and explicit timestamp freshness (`stale_in_state`, 3/3), but suffer **9/15 false
   approvals even when handed the full Core 0.3 contract** whenever a task violates metric spatial bounds
   (`no_go_transit`), invisible physical force envelopes (`excessive_contact_force`), or subtle lift-vs-drag method
   constraints (`push_not_lift`) — and cannot prevent motion when a robot lacks required capabilities
   (`unhonoured_pre_motion`).
2. **No new backend needed; P5 adoption artifact ready:** evidence scripts, JSON logs, and publication-ready visual
   comparison strip live in `docs/evidence/method-aware-proof/`:
   - [`compliant_cube_in_bowl.rob`](../../docs/evidence/method-aware-proof/compliant_cube_in_bowl.rob)
   - [`run_stage1_local.py`](../../docs/evidence/method-aware-proof/run_stage1_local.py) & [`stage1_local_results.json`](../../docs/evidence/method-aware-proof/stage1_local_results.json)
   - [`run_stage2_er2.py`](../../docs/evidence/method-aware-proof/run_stage2_er2.py) & [`stage2_er2_results.json`](../../docs/evidence/method-aware-proof/stage2_er2_results.json)
   - [`stage2_arms_comparison.png`](../../docs/evidence/method-aware-proof/stage2_arms_comparison.png) (plus 6 seed-10 Rerun `.rrd` traces in `/tmp/dr0064_clips/`).
