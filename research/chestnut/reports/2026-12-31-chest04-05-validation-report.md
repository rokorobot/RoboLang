# CHEST-02A / CHEST-04 / CHEST-05 Validation Report, Test Matrix & Gap Ledger

**Date:** 2026-12-31  
**Workstream:** Isolated research under `research/chestnut/` (no core grammar, Task IR, runtime,
backend, or standing benchmark changes; zero new core dependencies).  
**CHEST-02A Status:** **PREPARED — PENDING INDEPENDENT HUMAN REVIEW** (schema + local-only blind
helper built and verified; no independent human reference is claimed until an unexposed human
reviewer completes the blind pass).  
**CHEST-04 / CHEST-05 Status:** **18/18 controls PASS, 0 false successes, 0 false rejections,
100% deterministic repeatability.**

---

## 1. Owner Decisions Implemented

1. **Stage 1 transfer, Stage 2 bimanual re-grip, and final disengagement separated:** Schema v0.1
   defines distinct `stage1_transfer_complete`, `stage2_bimanual_regrip_start`,
   `stage2_bimanual_regrip_active`, and `final_disengagement` event types; `evaluator.py` tracks
   them separately under `details.transfer_stages` and flags Stage 2 re-grip without final
   disengagement (`C13`).
2. **Evidence classification separated from verdicts:** Every observation carries an explicit
   `evidence_class`, and every claim output reports `evidence_classes_observed`,
   `evidence_classes_required`, and `missing_modalities` separately from `verdict`.
3. **Exactly three evaluator verdicts:** `VERIFIED`, `CONTRADICTED`, `UNVERIFIED`, combined via
   three-state conjunction (`CONTRADICTED` defeats; all `VERIFIED` succeeds; else `UNVERIFIED`).
4. **Four distinct evidence modalities:** `visual_evidence`, `kinematic_inference`,
   `tactile_measurement`, and `mechanical_load_evidence`.
5. **No upward modality promotion:** Visual or kinematic evidence never promotes tactile-verified
   contact ordering (`D_tactile`), mechanical load continuity (`E`), or quantitative force bounds
   (`F`). Missing modalities and uncalibrated force sensors return `UNVERIFIED` (`C14`, `C18`).
6. **CHEST-01 timings remain provisional:** CHEST-01 report explicitly marks all event timings as
   provisional research observations, never frozen ground truth. All CHEST-05 fixtures use 100%
   synthetic timestamps (`ORIGIN = 1_700_000_000 s`) and zero real recording data.

---

## 2. CHEST-02A Preparation Deliverables

- **Schema:** [`schemas/observation-v0.1.schema.json`](../schemas/observation-v0.1.schema.json)
  (JSON Schema Draft 2020-12, `additionalProperties: false` throughout). Encodes opaque
  `episode_id`, `review_status`, `clock` (`clock_domain`, `origin_ns`, `episode_start_ns`,
  `episode_end_ns`, `required_end_ns`, `alignment_uncertainty_ns`,
  `hardware_capture_timestamps_present`), `streams`, `objects`, `actors`, `coverage`
  (`complete_spans`, `missing_observations`), and typed `observations` with `[earliest_ns,
  latest_ns]`, `measurement_uncertainty_ns`, `evidence_source`, `evidence_class`, `fresh_capture`,
  `visibility`, `quality`, `provenance`, and `evidence_refs`.
- **Local-only blind helper:** [`blind_review_helper.py`](../blind_review_helper.py)
  - `prepare --mcap PATH --out-dir DIR`: refuses to export inside the repository; strips the
    filename in favor of an opaque hash ID (`ep_blind_<sha256[:12]>`); reads only raw camera
    streams (never `*.actions.json`, `scene.json`, webviewer manifests, or CHEST-01 reports);
    outputs neutral frames, an offline zero-network HTML scrubber, `BLIND_PROTOCOL.md`, and an
    unfilled `template_observation_v0.1.json`.
  - `validate --bundle PATH`: checks schema compliance, forbidden annotation keys, and interval
    invariants; returns `independent_human_reference_complete: true` **only** when
    `review_status == "independent_human_reference"`, `observations` is non-empty, and every
    record carries `provenance.blind_pass == true`.

---

## 3. CHEST-05 Validation Test Matrix (18 Synthetic Controls)

All 18 controls validate against `observation-v0.1.schema.json`, execute deterministically across
repeated runs (bit-identical JSON output), and produce **0 false successes** and **0 false
rejections** (`43` supported positive claim checks, `22` expected `UNVERIFIED` checks, `18/18`
controls passing, plus explicit `AnnotationLeakageError` boundary verification).

| ID | Origin | Controlled Scenario | Predeclared Expected Verdicts | Observed | Determinism | Status |
|---|---|---|---|---|---|---|
| `C01` | Pilot 12 | Complete closed→open transition, direct pass, strict contact order | A–D: `VERIFIED` | Match | Identical | PASS |
| `C02` | Pilot 12 | Flip external vendor label (`success`/`failure`); inject forbidden keys | A–D: `VERIFIED` (unchanged); direct injection raises `AnnotationLeakageError` | Match | Identical | PASS |
| `C03` | Pilot 12 | Truncate after transfer while keeping original `required_end_ns` | A–D: `UNVERIFIED` | Match | Identical | PASS |
| `C04` | Pilot 12 | Carton opens then clearly recloses at end (`opened_at_least_once` kept) | A–D: `CONTRADICTED`; `opened_at_least_once = VERIFIED` | Match | Identical | PASS |
| `C05` | Pilot 12 | Carton already open from start across complete trace | A: `VERIFIED`; B–D: `CONTRADICTED` | Match | Identical | PASS |
| `C06` | Pilot 12 | Both hands touch tool; original holder retains it (complete coverage) | A–B: `VERIFIED`; C–D: `CONTRADICTED` | Match | Identical | PASS |
| `C07` | Pilot 12 | Tool placed on table then picked up by other hand (indirect pass) | A–B: `VERIFIED`; C–D: `CONTRADICTED`; `holder_change = VERIFIED` | Match | Identical | PASS |
| `C08` | Pilot 12 | Transfer views occluded; visible open ending retained | A–B: `VERIFIED`; C–D: `UNVERIFIED` | Match | Identical | PASS |
| `C09` | Pilot 12 | Overlapping receiver-contact and giver-release uncertainty intervals | A–C: `VERIFIED`; D: `UNVERIFIED` | Match | Identical | PASS |
| `C10` | Pilot 12 | Target carton substituted before endpoint | A–D: `UNVERIFIED` | Match | Identical | PASS |
| `C11` | Pilot 12 | Endpoint open frames carry `fresh_capture: false` (stale timestamps) | A–D: `UNVERIFIED` | Match | Identical | PASS |
| `C12` | Pilot 12 | Consistent left/right exchange across all streams & observations | Role A–D: `VERIFIED`; hand-specific `right→left` re-evaluated to `CONTRADICTED` | Match | Identical | PASS |
| `C13` | CHEST-01 | Stage 1 transfer + Stage 2 bimanual re-grip + separate final disengagement | A–D: `VERIFIED`, 3 stages preserved separately; missing disengagement → C `CONTRADICTED` | Match | Identical | PASS |
| `C14` | CHEST-01 | Visual+kinematic positive trace evaluated on `D_tactile`, `E`, `F` | A–D: `VERIFIED`; `D_tactile`, `E`, `F`: `UNVERIFIED` with explicit `missing_modalities` | Match | Identical | PASS |
| `C15` | CHEST-01 | 1000 Hz streams with `capture_timestamp_present: false` & 30 ms alignment unc. over 15 ms gap | A–C: `VERIFIED`; D: `UNVERIFIED` | Match | Identical | PASS |
| `C16` | CHEST-01 | Receiver touches then withdraws before giver releases; re-contacts after release | A–C: `VERIFIED`; D: `CONTRADICTED` | Match | Identical | PASS |
| `C17` | CHEST-01 | Pure `kinematic_inference` tool observations with no visual/tactile grounding | A–B: `VERIFIED`; C–D: `UNVERIFIED` | Match | Identical | PASS |
| `C18` | CHEST-01 | Uncalibrated force (`F: UNVERIFIED`), calibrated over-limit (`CONTRADICTED`), straddling (`UNVERIFIED`), in-bounds (`VERIFIED`) | E: `VERIFIED`; F: `UNVERIFIED` / `CONTRADICTED` / `VERIFIED` per case | Match | Identical | PASS |

---

## 4. Updated Gap Ledger (CHEST-01 → CHEST-05 Status)

| Gap ID | Owner | Status after CHEST-04/05 | Detail |
|---|---|---|---|
| `missing_recording_license` | `data` | **Open (awaiting Chestnut)** | Drive folder lacks README/LICENSE; draft outreach prepared; zero raw or recording-derived fixtures committed. |
| `independent_human_reference_pending` | `data` | **Open (CHEST-02A execution)** | Blind helper + v0.1 schema ready; requires an actual unexposed human reviewer to annotate `open_box.mcap` locally. |
| `single_positive_episode` | `data` | **Open (awaiting Chestnut)** | Only `N=1` real recording available; paired failed/occluded real episodes requested in outreach draft. |
| `missing_tactile_and_force` | `instrumentation` | **Open (gated cleanly in code)** | Evaluator now enforces honest `UNVERIFIED` + `missing_modalities` on `D_tactile`, `E`, and `F` (`C14`). |
| `unset_protobuf_timestamps` | `instrumentation` | **Modeled in evaluator** | `clock_alignment_uncertainty_ns` + `capture_timestamp_present` explicitly widen ordering intervals (`C15`). |
| `missing_wrist_calibration` | `instrumentation` | **Open (blocks 3D wrist fusion)** | No wrist intrinsics or `/tf_static` in August 2026 sample; awaits Format 1.1 samples. |
| `no_object_state_channels` | `extraction` | **Open (CHEST-02B deferred)** | Requires CHEST-02A human reference first, then CV/VLM extractor validated against frozen reference. |
| `kinematics_insufficient_for_handover` | `extraction` | **Guarded in evaluator** | Pure `kinematic_inference` tool traces stay `UNVERIFIED` (`C17`). |
| `multistage_handover_semantics` | `verification` | **Resolved (Owner Decision #1)** | Stage 1 transfer, Stage 2 bimanual re-grip, and final disengagement are distinct schema events and outputs (`C13`). |
| `visual_contact_vs_load_support` | `verification` | **Resolved (Owner Decisions #4–#5)** | Visual/kinematic never promotes `D_tactile`, `E`, or `F` (`C14`, `C18`). |
| `arm_handover_and_bimanual` | `language` | **Deferred (CHEST-03)** | No RoboLang grammar or Task IR changes; tracked alongside EgoVerse `arm_handover` / `bimanual_hold`. |
| `method_and_temporal_constraints` | `language` | **Deferred (CHEST-03)** | Exercised externally by CHEST-04 evaluator first (`STRATEGY.md` rule 1: evidence before syntax). |

---

## 5. Licensing Audit of `research/chestnut/`

Checked every file under `research/chestnut/`:
- **Raw MCAP files committed:** `0` (`open_box.mcap` stays read-only outside repo at `/tmp/chestnut-audit/open_box.mcap`).
- **Extracted video frames / images committed:** `0` (blind helper refuses any `--out-dir` inside the repository).
- **Recording-derived JSON fixtures or annotations committed:** `0` (all 18 controls in `controls.py` are 100% synthetic).
- **CHEST-01 report remediation applied:** Replaced the 8 verbatim quoted `umi-dataset.js` step strings in `2026-12-31-chest01-capability-report.md` with paraphrased summaries and added an explicit Provisional Status & Licensing Review Notice (Owner Decision #6). Remaining technical metadata in the CHEST-01 report (file byte size, SHA-256, MCAP channel/schema counts, sampling rates, and summarized camera intrinsics) are factual audit measurements; no copyrighted media or verbatim third-party annotations remain in the repository.
- **Still requires Chestnut written confirmation before public release:** Publishing any derived timestamped human reference annotations from `open_box.mcap`, publishing benchmark scores tied to specific Chestnut recordings, or showing illustrative frame excerpts.
