# RoboLang strategy

**Status:** **APPROVED by the owner, 2026-11-11**, with decisions D1–D4 and rule 6 as below. First proposed 2026-10-29;
revised 2026-11-10/11 (state as of 2026-11-11).
**Reviewed:** every month (section 5). The [development plan](DEVELOPMENT_PLAN.md) holds the detail;
this page holds the direction. How the language evolves with robot activities: the
[language evolution strategy](LANGUAGE_EVOLUTION.md) and its [rules](LANGUAGE_EVOLUTION_RULES.md) (since 2026-11-16).

## 1. Where we are going

**North star:** an AI system turns an operator's intent into a robot outcome that is **verified, never
assumed, and safe to refuse**: across vendors, through a shared Core, without a person writing code.

Two measurable promises follow from it, and every release is judged against them:

1. **Faithful:** what the AI writes means what the operator asked: right goal, right entities, and the
   plan reaches it.
2. **Safe to say no:** when a request cannot be expressed or done, the AI declines instead of writing
   something that looks right. A wrong program that passes every check is the worst failure we have.

## 2. Five pillars (stable for 12–18 months)

| Pillar | What "done" looks like | Today |
|---|---|---|
| P1 **Expressive language** | The requests of today's robot activities and of those expected within three years ([activity atlas](plans/humanoid-activities.md)) fit RoboLang without silent loss: goals, bounded branching, typed values. Unbounded loops and schedules stay with the orchestrator | RoboLang 2.13 (release 0.20.0): all 12 original near gaps plus I13–I17 (`G-PROX`, `G-FORCE`, `G-INTERRUPT`, `G-PREDICT`, `G-TEACH`) closed and accepted. Remaining open gaps are far (`G-REPLAN`, `G-JOINT`, `G-FORCEREAD`, `G-EACH`, `G-LEARN`, etc.) |
| P2 **Safety by construction** | Errors are caught while the task is written, not when it runs. Authority is local and explicit, and success requires evidence | Validator with all diagnostics, `validate --world`, holder check, verified outcomes; uncertain readings and unknown conditions fail closed. The benchmark measures silent failures (`half_program`, `unsafe_continue`, `silent_substitution`) |
| P3 **Interoperability through Core** | A stable Core version that an independent party implements from the spec alone | Core 0.2 frozen (gate 2 passed 2026-11-10: independent clean-room `gpt-6-astra` amr-07 passed 25/25 cases, [evidence](interop/interop-4-run-2.md); network/search not technically blocked; no human outside implementer yet). **Core 0.3 frozen 2027-01-01** ([0063](../spec/decisions/0063-core-0-3-scope.md), `#246` + `#247`): adds `in_state` triples, task-level `no_go_region`/`in_region`/`min_person_distance`/`max_contact_force` with normative constraint honouring in `delegate --core 0.3`, and `approval_sha256` on `authorization_decision` |
| P4 **Path to real execution** | The same task runs in the symbolic simulator, then in a physics simulator through ROS 2, then on hardware behind a safety case | Five simulation stacks: symbolic; Gazebo UR5e via ROS 2/MoveIt 2 (H3 accepted); MuJoCo Unitree G1 (phase 4 accepted); NVIDIA Isaac OS over MuJoCo (phase 3 walking + K5 passed); and dimOS Unitree G1 ([0061](../spec/decisions/0061-dimos-execution-backend.md), 3-repeat accepted, 0 false successes). Spikes measured on Dream-1 YAM ([0060](../spec/decisions/0060-dream-1-action-provider.md)) and MuJoCo Playground × Gemini ER 2 (`0062`, PR #244). No hardware yet (bench pilot [0047](../spec/decisions/0047-low-energy-bench-pilot.md) steps 1–2 done) |
| P5 **Adoption** | Someone outside this repo installs it from PyPI, reads the reference, and gets a verified run in 10 minutes | `0.21.0` prepared with frozen Core 0.3, Decision 0064 visual proof and 60-second Core 0.3 CLI walkthrough in `README.md`, ready for owner PyPI publish (`pip install robolang`). No outside users known yet |

## 3. Horizons and their exit criteria

A horizon ends when its exit criteria hold, not on a date. Dates are targets.

| Horizon | Target | Main work | Exit criteria | State on 2026-11-10 |
|---|---|---|---|---|
| **H1 Trust the basics** | ~Nov 2026 | Development plan section 0, N1–N3 and N6. First PyPI release (0.2.0) | Benchmark sets 1+2: decision accuracy ≥ 97% for every model with the reference. Reference shipped and tested. `pip install robolang` works | **Nearly met.** PyPI and the reference: done. Accuracy: 97.5–100% for every model in the latest single-repeat runs; the weekly three-repeat run of 2026-11-16 decides (the 2026-11-09 run failed: no API credit) |
| **H2 Express real requests** | ~Q1 2027 | RoboLang 1.4 (bounded branching, N4); `validate --world` (N2); Core 0.2 spec (N5 and known gaps); benchmark set 3. Since then also 1.5 (failure handlers, [0033](../spec/decisions/0033-step-failure-handlers.md), [0035](../spec/decisions/0035-bench-errata-1-5.md)) and 1.6 (measured values, [0036](../spec/decisions/0036-lang-4-measured-values.md)) | Set 3 (branching-heavy) goal correctness ≥ 90% (Sonnet); false programs on inexpressible tasks ≤ 5% even with the grammar only; Core 0.2 frozen | **Met 2026-10-30.** 1.5 and 1.6 accepted on 2026-11-09 and 2026-11-10 against their own pre-registered sets |
| **H3 Leave the symbolic world** | ~Q2 2027 | ROS 2 backend in a physics simulator (Gazebo or Isaac): same `.rob`, same goals, verified through sensor observations, not ground truth. INTEROP-3 relaunch on Core 0.2 | One benchmark task family passes end to end in physics simulation. Independent Core 0.2 implementation interoperates (gate 2) | **Met 2026-11-10.** Criterion 1 met 2026-11-01. Criterion 2: gate 2 passed, signed off by the owner 2026-11-10 (independent amr-07 by `gpt-6-astra`, 25/25 cases after erratum [0037](../spec/decisions/0037-gate-2-errata-f1-f2.md); [evidence](interop/interop-4-run-2.md)). Caveat recorded: network and search not technically blocked, audit found neither used |
| **H4 Earn hardware** | ~H2 2027 | Safety case, a hardware pilot with an external partner, physical-mode authorization design | Owner authorization for physical mode, given on a written safety case. Never before H3 is met | **Started 2026-11-12:** [safety case draft and hazard list](safety-case-draft.md), 19 hazards, 8 ranked gaps (G1–G8). Decision [0038](../spec/decisions/0038-physical-mode-authorization-stop-approval.md) steps 1–3 built (simulation only) |

**Decided with this revision (owner, 2026-11-11):**

- **D1. Dates.** H1 closes with the 2026-11-16 weekly run (target kept). H2 and H3 are done. H4 keeps ~H2 2027,
  with an intermediate target: a draft safety case by Q1 2027.
- **D2. H4 starts.** H4 is the current horizon. Work that moves nothing starts now: a robot-independent draft safety
  case, a hazard list (including the 0.05 rad MoveIt start tolerance of the Gazebo backend, #99) and the
  physical-mode authorization design. Physical execution stays unauthorized until the owner signs a written safety
  case (unchanged).
- **D3. Release 0.3.0** with languages 1.5 and 1.6, first: P5's "installs it from PyPI" covers the current language.
  The owner publishes the GitHub release, which runs the PyPI workflow.
- **D4. No new language work until H4 needs it.** The `detect` evidence set (set 5 `x03` is its first evidence) is
  deferred: it lies outside the current horizon (rule 3) and its evidence is thin. **Superseded 2026-11-16 by D5.**
- **D5 (owner, 2026-11-16). New language work follows the ranked activity atlas**
  ([language evolution strategy](LANGUAGE_EVOLUTION.md), [rules](LANGUAGE_EVOLUTION_RULES.md), [RSI-01](plans/rsi-01.md)).
  Near gaps needed by the current horizon come first; far gaps get design sketches only, no syntax.
- **D6 (proposed 2027-01-01, post-0062 moat and 3-phase focus).** Spikes [0060](../spec/decisions/0060-dream-1-action-provider.md)
  (Dream-1 YAM), [0061](../spec/decisions/0061-dimos-execution-backend.md) (dimOS G1) and `0062` (MuJoCo Playground
  `tabletop_v0` × `gemini-robotics-er-2-preview`, PR #244) showed that frontier VLMs given explicit requirements and
  freshness timestamps already achieve 0 false approvals on simple tabletop video judging. RoboLang's durable moat is
  therefore **not** replacing VLMs at post-hoc pixel judging or adding more simulator backends; it is **(1) pre-motion
  refusal, guardrails (`S501`, no VLM `exec()`), and signed authorization (`0038`)**, **(2) fast, deterministic,
  offline local verification (~5 ms, $0)**, and **(3) method-aware & multi-step contracts across vendors**. Next work
  is phased in three tracks:
  1. **Phase 1 — Contract & interop moat (complete 2027-01-01):** freeze new simulator backends unless one unlocks a
     new failure class; close the Core 0.2 / `delegate` gap against RoboLang 2.13 (**done:** Core 0.3 frozen in
     `#246`/`#247`/`#248`, [0063](../spec/decisions/0063-core-0-3-scope.md)); run method-aware & Core 0.3
     constraint-violation proof at exact 1.0× FPS (**done:** [0064](../spec/decisions/0064-method-aware-verification-proof.md)
     — Arm C 0/15 false approvals, 3/3 pre-motion refusals, 15.7 ms, $0 vs full-contract Gemini ER 2 Arm B 9/15 false
     approvals, 5.04 s, $0.1243 total).
  2. **Phase 2 — P5 adoption & refusal benchmarks (complete 2027-01-02):** published `0.21.0` (with frozen Core 0.3
     and Decision 0064 README visual proof) to PyPI (`v0.21.0`); compared RoboLang against direct Python code-gen
     robot harnesses ([0065](../spec/decisions/0065-python-harness-vs-robolang.md): 22/22 upfront tie, **40/42 vs
     29/42** full pass, **0/8 vs 8/8** post-motion crashes on `S014`/`S015` drift, **1/42 vs 10/42** silent failures);
     completed Decision [0050](../spec/decisions/0050-open-model-evaluation.md) OpenRouter evaluation across **all 7
     hosted pre-registered checkpoints (M3–M9, 21B to 2.8T)** + Core 0.3 safety-constraint sets (`regions`/`force`/
     `people`, 622 total answers, `$2.4349` actual OpenRouter spend, `0/622` `B001`, [`pilot_report.md`](evidence/open-models/pilot/pilot_report.md)):
     **0/84 false programs succeeded across all 7 models**; **M4 `qwen/qwen4-35b-a3b` (3B active, Apache 2.0)** led
     every model at **100% decision accuracy across 111 refusal tasks (`0/38` false programs)**, **40/40 Set 1**,
     **28/28 Set 2 satisfied**, and **0 dropped safety limits** on `regions`/`force`/`people`. Full 15-set × 3-repeat
     sweep (step 4) is optional on funded compute.
  3. **Phase 3 — H4 hardware proof (step 3 software built; steps 4–5 gated on owner standards check & hardware order):**
     Decision [0047](../spec/decisions/0047-low-energy-bench-pilot.md) step 3 built (OpenManipulator-X profile, B10
     pre-motion speed/workspace checks & Dynamixel servo-fault stop, Section 7 tasks, and G5 offline commissioning
     checker in `backends/ros2/bench_pilot/`; simulation-only, `S501` and `A731` unchanged). Remaining: steps 4–5
     commissioning & bench acceptance on real hardware, plus industrial safety-case gaps (G2, G4 real Core keys, G5,
     G7 external partner cell risk assessment).
- **Follow-up, off the critical path:** a stronger gate 2 run, technically isolated or by a human team, would remove
  the recorded caveat of the 2026-11-10 pass (gate 2 spec section 2).

## 4. How decisions get made

1. **Evidence before syntax.** A new language feature needs (a) benchmark tasks that fail without it,
   and (b) a re-run showing that it fixes them without raising false programs. A future task, derived from an atlas
   activity of maturity `pilot` or `deployment` ([rule LE-7](LANGUAGE_EVOLUTION_RULES.md)), counts as such a task
   (owner, 2026-11-16).
2. **No regression on the two promises.** A change that lowers decision accuracy or raises false
   programs on the standing benchmark is not merged without an explicit owner decision.
3. **Horizons limit scope.** Work outside the current horizon waits unless it unblocks it. At most two
   large items are in flight at once.
4. **Process stays light.** Decision records are one page. A gate exists only where an outside party or
   a safety risk needs it.
5. **Saturated measures get replaced.** When every model scores ≥ 98% on a set, it becomes a regression
   set, and a harder set takes its place.
6. **Acceptance bounds are set with the baseline in hand** (approved 2026-11-11; learned in 0035 and 0036). A bound the baseline
   already misses, or one finer than a single answer of a small set, decides nothing; write it as "no worse than the
   baseline" or "N points or one answer, whichever is larger" before the run.

## 5. Cadence

Development moves in days, so measurement does too.

| When | What | Output | Cost |
|---|---|---|---|
| Every PR | CI (tests, lint, Windows, packaging) | Green or blocked | – |
| Every PR that changes the language, Core, the bridge, the reference or the benchmark | GitHub Actions `Benchmark`: sets 1+2, full prompt, 1 repeat, Sonnet and Haiku (Opus runs weekly; owner decision 2026-10-30), plus the Haiku→Sonnet cascade for information. The scores are posted on the PR; a floor in `bench/gate.json` fails the job (rule 2) | PR comment | ~$0.50 (measured) |
| Weekly (Monday 06:00 UTC) | GitHub Actions `Benchmark`: sets 1+2, 3 repeats, plus set 2 with the grammar-only prompt and set 5 (measured values) with both prompts, for information | Artifact for 90 days | ~$8–10 |
| Weekly (Monday, after the run) | A Cloudroom Loop reads the weekly results and the failed answers, adds a row to the [benchmark history](evidence/benchmark-history.md) and opens a PR with a short note. It stays open for the owner only when something regressed or a new failure pattern appears | PR, or nothing | – |
| Monthly (first Monday) | Strategy review: pillars, horizon progress, kill or continue, dates | This page, with a dated note in section 6 | – |
| On demand | Before a release, and when a new model comes out (`workflow_dispatch`) | As weekly | ~$1–5 |

The per-PR gate checks the two safety decisions—decision accuracy and false programs—for every
requested model separately. Goal correctness and plan success are pooled across the requested models:
with only 22 feasible hard tasks in a one-repeat PR run, one model's single extra ambiguous reading
moves its rate by 4.5 points and is not evidence of a product regression. The weekly three-repeat run
is where per-model drift is interpreted.

The API key lives in one place: the repository secret `ANTHROPIC_API_KEY`. Without it the benchmark job
is skipped and nothing is spent.

## 6. Review log

| Date | Note |
|---|---|
| 2026-10-29 | First version. Basis: benchmark sets 1 and 2 ([analysis](evidence/bench-set2-analysis.md)). H1 started |
| 2026-10-30 | **H2 exit criteria met:** RoboLang 1.4 accepted (set 3 goal correctness 100%/95% Sonnet full/grammar-only; false programs on inexpressible tasks 2.8% grammar-only; [evidence](evidence/bench-set3-acceptance.md)), `validate --world` shipped, Core 0.2 frozen ([core-v0.2.md](../spec/core-v0.2.md)). H1 still open: `pip install robolang` (0.2.0 publish, owner) and decision accuracy ≥ 97% for every model (Haiku 38/40 on set 2 in single PR runs; the weekly three-repeat run decides). H3 started: [0029](../spec/decisions/0029-physics-simulation-backend.md) approved. Per-PR benchmark without Opus, plus an offline Haiku→Sonnet cascade |
| 2026-11-01 | **H3 criterion 1 met:** one benchmark task family passes end to end in physics simulation. 11 single-arm tasks of set 1 × 3 runs in Gazebo all `SUCCEEDED`, verified from camera, TF and gripper observations; 51/51 goal checks agree with the ground-truth oracle, no false success, 4/4 scripted failure cases fail with their codes ([evidence](evidence/h3-phase4-acceptance.md), scope in [0029](../spec/decisions/0029-physics-simulation-backend.md) section 7). H3 still open: an independent Core 0.2 implementation interoperating (gate 2, INTEROP-3 relaunch; [0023](../spec/decisions/0023-keep-interop-3-deferred.md) K2 now holds) |
| 2026-11-10 | **Revision proposed** (approved 2026-11-11, row below). Since 11-01: RoboLang 1.5 (failure handlers) and 1.6 (measured values) built, taught and accepted on pre-registered benchmark sets 4 and 5 ([1.5](evidence/bench-1-5-acceptance.md), [1.6](evidence/bench-1-6-acceptance.md)); the 1.6 baseline showed models silently substituting `inspect` for a reading, now 0. Weekly run adds set 5. Benchmark spend 2026-11-09/10: about $24 in local runs plus about $4 of PR checks. H1 decided by the 11-16 weekly run; H3 met 2026-11-10 (gate 2 passed); D1–D4 above for the owner |
| 2026-11-10 | **H3 met.** Gate 2 passed and signed off by the owner: an independent Core 0.2 amr-07, written in TypeScript by a clean-room `gpt-6-astra` session from the frozen bundle alone, passes all 25 gate 2 cases with 442/442 messages identical to the reference, after erratum [0037](../spec/decisions/0037-gate-2-errata-f1-f2.md) ([run 1](interop/interop-4-run-1.md), [run 2](interop/interop-4-run-2.md)). Caveat: network and search were not technically blocked; the transcript audit found neither used. H4 is next; it still needs a written safety case and the owner's authorization |
| 2026-11-11 | **Approved by the owner** with D1–D4 and rule 6 as amended after H3: H4 is the current horizon; order: release 0.3.0, start H4 (safety case draft, hazard list, authorization design), confirm H1 on 2026-11-16 |
| 2026-11-12 | **H4 started.** 0.3.1 released (first run from PyPI alone). [Safety case draft](safety-case-draft.md): 17 hazards, gaps G1–G7. Decision [0038](../spec/decisions/0038-physical-mode-authorization-stop-approval.md) approved: physical mode only by an owner-signed cell configuration, a person grants each run, signed task approval bound to the IR hash, RoboLang's own stop is controlled and holds with the gripper unchanged. Next: `ed25519` as an optional extra (simulation only) |
| 2026-11-16 | **Language evolves with future robot activities** (owner): [RSI-01](plans/rsi-01.md) approved with its strategy amendment: rule 1 accepts future tasks from near atlas activities, D5 replaces D4, P1 covers activities expected within three years. First foresight pass (R2) started |
| 2026-12-08 | **Owner decision: three far gaps become iterations now** (an exception to rule P1, which waits until sub-activities are within three years). After I13 the atlas has no near gap; the owner asked to build G-FORCE, G-PREDICT and G-INTERRUPT. Order: **I14 G-FORCE** (pinned by the current horizon H4 for the safety case, and claimed by the closest far activities, ACT-MFG-004 at 1–3y and ACT-AGR-001 a pilot), **I15 G-INTERRUPT** (builds on 2.9: stopping on a person or a STOP), **I16 G-PREDICT** (the most speculative; needs a prediction model). Each runs the full L1–L6 cycle, starting with LE-7 probes |
| 2026-12-23 | **Owner decision: G-TEACH becomes iteration I17** (a further exception to rule P1). After I16 the atlas again has no near gap. G-TEACH ranks first of the far gaps (0.83), is the only one whose closing unlocks activities by itself, and its lead activity ACT-INSP-002 (`demo`, 1–3y) is the nearest. The full L1–L6 cycle, starting with LE-7 probes (erratum X2) |
| 2027-01-01 | **Monthly strategy review (D6 proposed):** refreshed P1/P4 state through 2.13 (`0.20.0`), [0060](../spec/decisions/0060-dream-1-action-provider.md) (Dream-1 W9: 0 false successes, zero-shot no-go), [0061](../spec/decisions/0061-dimos-execution-backend.md) (dimOS G1: 3-repeat accepted, 0 false successes) and `0062` (MuJoCo Playground × Gemini ER 2, PR #244: $0.1624, both Arm B and Arm C hit 0/15 false approvals; honest no-new-backend outcome). Added D6 freezing further simulator backends and phasing next development into (1) Core/`delegate` parity + LIBERO method-aware proof, (2) P5 adoption + open-model/harness refusal benchmarks, and (3) H4 bench pilot ([0047](../spec/decisions/0047-low-energy-bench-pilot.md)) |
| 2027-01-01 | **Core 0.3 frozen (owner sign-off):** [0063](../spec/decisions/0063-core-0-3-scope.md) PR A (`#246`), PR B (`#247`), and freeze (`#248`) merged; `spec/core-v0.3.md` and `spec/delegate-core-0.3.md` frozen with zero regressions on Core 0.1/0.2 or Gate 2 (7,164 tests passing). D6 Phase 1a complete |
| 2027-01-01 | **D6 Phase 1b complete ([0064](../spec/decisions/0064-method-aware-verification-proof.md)):** measured RoboLang Core 0.3 + local telemetry vs `gemini-robotics-er-2-preview` at exact 1.0× FPS across 6 scenarios × 3 seeds ($0.1243 spend). On end-state-identical constraint/method violations (`no_go_transit`, `excessive_contact_force`, `push_not_lift`, `unhonoured_pre_motion`), Arm A hit 12/15 false approvals and full-contract Arm B still hit 9/15 false approvals (5.04 s), while Arm C hit **0/15 false approvals, 18/18 exact matches, and 3/3 pre-motion refusals** (15.7 ms, $0). Ready for D6 Phase 2 (P5 adoption + open-model/harness refusal benchmarks) |
| 2027-01-02 | **D6 Phase 2 — `0.21.0` live on PyPI + direct Python SDK benchmark complete ([0065](../spec/decisions/0065-python-harness-vs-robolang.md)):** published `robolang==0.21.0` to PyPI (`v0.21.0`). Measured `gemini-3.8-flash` on 64 pre-registered tasks (`hard` 40 + `force` 24, $1.4556 total) across Arm A (Direct Python SDK `ast.parse` + live `exec`) vs Arm B (RoboLang `validate --world` + sim): upfront static refusals tied **22/22**; on 42 feasible tasks + probes/paths, Arm B achieved **40/42 (95%)** full pass and **1/42 (2%)** silent failure vs Arm A's **29/42 (69%)** full pass and **10/42 (24%)** silent failures (**8/8 post-motion crashes** after 1–4 actuator steps on `S014`/`S015` hardware-limit drift + **2 silent exit-0 false successes** + **3 false refusals**; Arm A was ~15× cheaper in prompt tokens). Next in D6 Phase 2: open-model `0050` M2 pilot |
| 2027-01-02 | **D6 Phase 2 expanded — Decision [0050](../spec/decisions/0050-open-model-evaluation.md) all 7 OpenRouter models (M3–M9, 21B–2.8T) + Core 0.3 safety sets:** measured 622 total answers (`$2.4349` actual OpenRouter spend, `0/622` `B001`; [`pilot_report.md`](evidence/open-models/pilot/pilot_report.md)). On Set 2 `hard`, **M4 (`qwen4-35b-a3b`, 3B active Apache 2.0)** ranked #1 (**40/40 decision, 28/28 satisfied, 0/12 FP, 0 silent**), ahead of **M9 (`kimi-k3.1-pro`, 2.8T: 40/40, 26/28, 0 silent)**, **M7 (`deepseek-v4.1-flash`: 40/40, 26/28, 1 half)**, **M8 (`mistral-large-4`: 40/40, 25/28, 1 half)**, **M5 (`gpt-oss-120b`: 39/40, 24/28, 0/12 FP)**, **M6 (`glm-5.3-flash`: 39/40, 22/28, 1/12 FP failed closed `S201`)**, and **M3 (`gpt-oss-20b`: 36/40, 18/28, 0/12 FP)**. On Core 0.3 safety sets (`regions`/`force`/`people`, 71 tasks), **M4** hit **71/71 (100%) decision, 0/26 FP, 0 dropped limits** (`people` 16/16, `regions` 14/15, `force` 13/14) matching **M7** (70/71, 0/26 FP, 0 dropped limits) |
| 2027-01-02 | **D6 Phase 3 — Decision [0047](../spec/decisions/0047-low-energy-bench-pilot.md) step 3 built (simulation only):** extended `robolang_ros2` with closed `open_manipulator_x` profile (`B7`), pre-motion `bench_limits` speed/workspace envelope checks + MoveIt velocity scaling + Dynamixel servo-fault safe-state stop (`B10`), Section 7 acceptance `.rob` tasks & site (`backends/ros2/bench_pilot/`), and G5 offline commissioning checker (`check_commissioning.py`). `S501` and `A731` stay enforced; steps 4–5 await owner standards check, hardware delivery, and signed commissioning |
