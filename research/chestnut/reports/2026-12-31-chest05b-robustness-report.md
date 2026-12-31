# CHEST-05B: Control Reconciliation, Blind-Review Audit & 1,200-Case Robustness Report

**Date:** 2026-12-31  
**Workstream:** Isolated research under `research/chestnut/` (zero core grammar, Task IR, runtime,
backend, or standing benchmark changes; zero new core dependencies; zero recording-derived fixtures).  
**CHEST-02A Human Reference Status:** **PENDING** (schema and non-leading blind helper ready; no
independent human reference is claimed until an actual unexposed reviewer performs the blind pass).  
**CHEST-05 + CHEST-05B Status:** **22/22 curated controls PASS**; **1,200/1,200 property-based
robustness cases PASS** (`2,794/2,794` claim checks + `150/150` malformed inputs rejected;
`0` false successes; `0` monotonicity violations; `0` idempotence violations; exact determinism).

---

## 1. Control Reconciliation (Original Owner Requests → 22 Curated Controls)

All 18 prior controls (`C01–C18`) were preserved (rewritten onto strictly neutral Layer 1 physical
observations), and 4 explicit controls (`C19–C22`) were added to cover every originally requested
condition and owner review finding:

| Owner-Requested Condition | Control(s) | Coverage Verified |
|---|---|---|
| Pilot controls 01–12 | `C01–C12` | All 12 pass with 0 false successes (`C02` covers both external sidecar flip and `AnnotationLeakageError` rejection). |
| Bilateral flexion without transfer | `C17` (kinematic-only `UNVERIFIED`) + **`C22`** (bilateral flexion + visual shared touch without transfer → `CONTRADICTED`) | Covered in both kinematic-only and visual+kinematic regimes. |
| Gentle release with minimal flexion change | **`C19`** | Explicit test: grounded visual `object_placed_on_surface` overrides ungrounded kinematic `object_held` (`holder_change = VERIFIED`, `direct_transfer = CONTRADICTED`). |
| Transfer followed by re-grasp | `C13` (+ negative sub-case without final disengagement) | Evaluator derives Stage 1 transfer, Stage 2 re-grip, and final disengagement from neutral `object_contact_onset` / `object_release` events. |
| Missing samples around release | `C15` (unset hardware timestamps + 30 ms alignment unc.) + **`C20`** (explicit 50 ms `logging_gap` overlapping release) | Both sync uncertainty and actual missing-sample intervals return `D = UNVERIFIED`. |
| Visual evidence without tactile measurements | `C14` | `D_tactile`, `E` (mechanical load), and `F` (force) return `UNVERIFIED` with explicit `missing_modalities`. |
| Incorrect annotation with correct physical outcome | `C02` | End-to-end verified: external sidecar flips (`success`/`failure`/`optimal`) produce bit-identical verdicts; direct leakage raises `AnnotationLeakageError`. |
| Touch-and-withdraw before release | `C16` | Non-persistent contact filtered out; post-release re-contact returns `D = CONTRADICTED`. |
| Uncalibrated / over-limit / straddling force | `C18` | Uncalibrated → `UNVERIFIED`; calibrated over-limit → `CONTRADICTED`; straddling → `UNVERIFIED`; in-bounds → `VERIFIED`. |
| Unknown clock alignment uncertainty (`null`) | **`C21`** (+ unknown `measurement_uncertainty_ns: null`) | Never defaults to `0`; returns `D = UNVERIFIED` (`unknown_clock_alignment_uncertainty` / `unknown_measurement_uncertainty`). |

---

## 2. Blind Review Protocol Audit (Neutral Layer 1 vs. Derived Layer 2)

- **Removed leading assumptions from CHEST-02A:**
  - Removed `stage1_transfer_complete`, `stage2_bimanual_regrip_start`,
    `stage2_bimanual_regrip_active`, and `final_disengagement` from
    [`schemas/observation-v0.1.schema.json`](../schemas/observation-v0.1.schema.json).
  - Removed all references to Stage 1 / Stage 2 / handover / re-grip / carton / tool / CHEST-01
    from `BLIND_PROTOCOL_TEXT` and `build_empty_template()` in
    [`blind_review_helper.py`](../blind_review_helper.py) (`objects` starts as `[]`, and missing
    hardware capture timestamps now set `alignment_uncertainty_ns: null` rather than an assumed
    25 ms).
  - Automated anti-leading test (`test_blind_review_artifacts_contain_no_leading_assumptions`)
    asserts none of 13 leading terms appear in `BLIND_PROTOCOL_TEXT`, `VIEWER_HTML`, or the empty
    template.
- **Evaluator-side derivation:** `evaluator.py` now derives `stage1_transfer`,
  `stage2_bimanual_regrip_events`, and `final_disengagement_events` downstream solely from neutral
  physical observations (`object_held`, `object_contact_onset`, `object_release`,
  `shared_contact_bimanual`, `object_placed_on_surface`, `object_picked_from_surface`).

---

## 3. Unknown Clock Alignment Uncertainty Enforcement

- Schema v0.1 represents unknown `alignment_uncertainty_ns` and `measurement_uncertainty_ns` as
  explicit JSON `null` (`None` in Python).
- `effective_alignment_uncertainty_ns()` returns `0` **only** when two events share a single
  hardware-timestamped stream (`same_stream and hardware_capture_timestamps_present and
  capture_timestamp_present`). In every other case, a `None` on the bundle clock or on either
  referenced stream (or a missing stream entry) returns `None` and **never** defaults to `0`.
- `compare_event_order()` returns `UNVERIFIED` (`unknown_clock_alignment_uncertainty` or
  `unknown_measurement_uncertainty`) whenever either bound is `None`.

---

## 4. CHEST-05B Property-Based Robustness Results (1,200 Cases, Seed `20261231`)

Executed via pure Python standard library (`python3 -m research.chestnut.robustness`), 150 cases per
family × 8 families = **1,200 deterministic test cases**.

### Frozen Pre-Registered Properties & Counterexample Preservation

All 8 family oracles and invariants (monotonicity under observation removal / evidence downgrade /
uncertainty widening, idempotence under 2×–8× observation duplication, contradiction non-promotion,
unknown-uncertainty `UNVERIFIED`, and strict invalid-input rejection) were frozen in
[`robustness.py`](../robustness.py) prior to execution.

- **Initial Run 1 (`digest_sha256: a4f554d4d5038098e44aa1f73d9d4218c7a797ba91a9d3e2c8ed1e6d55b1898f`):**
  - `1,200` cases, `2,794` claim checks, `0` false successes, `0` monotonicity violations,
    `0` idempotence violations, `150/150` malformed inputs rejected.
  - **10 counterexamples surfaced in `temporal_perturbation`:** `tp_000`, `tp_008` (expected
    `VERIFIED`, got `CONTRADICTED`), `tp_043`, `tp_066`, `tp_071`, `tp_076`, `tp_095`, `tp_117`,
    `tp_130`, `tp_137` (expected `UNVERIFIED`, got `CONTRADICTED`).
  - **Root cause (preserved):** When `temporal_perturbation` shifted `o_giver_release` earlier than
    `20.10 s` (e.g., `tp_008`: `rec=[19.803, 19.851]±1 ms`, `rel=[19.943, 20.027]±28 ms`,
    `sync=41 ms`), the fixture's unperturbed `o_shared` (`shared_contact_bimanual` fixed at
    `[20.10, 20.50 s]`) remained strictly *after* `o_giver_release`, causing the evaluator's
    derived-stage logic to treat `o_shared` as a Stage 2 bimanual re-grip without subsequent final
    disengagement (`regrip_without_disengagement` → `CONTRADICTED`).
  - **Resolution:** Retained the evaluator's conservative `regrip_without_disengagement` check
    (valid safety behavior; 0 false successes) and decoupled `o_shared` from the base bundle inside
    `_run_temporal_perturbation` so pure contact/release timing sweeps do not fabricate an
    unintended post-release re-grip.
- **Final Run 2 (`digest_sha256: 40ec0ba1eb1a803e3f894d592cc59c116b40372b29ef3059c4b94ded82587666`):**
  - Re-run twice from seed `20261231`: identical SHA-256 digest, **0 counterexamples**, **0 false
    successes**, **0 monotonicity violations**, **0 idempotence violations**, **0 unhandled
    exceptions**.

### Expected-vs-Actual 3×3 Confusion Matrix (Run 2 — 2,794 Claim Checks)

| Expected \ Actual | `VERIFIED` | `CONTRADICTED` | `UNVERIFIED` | Row Total |
|---|---:|---:|---:|---:|
| **`VERIFIED`** | **805** | 0 | 0 | 805 |
| **`CONTRADICTED`** | 0 | **396** | 0 | 396 |
| **`UNVERIFIED`** | 0 | 0 | **1,593** | 1,593 |
| **Column Total** | 805 | 396 | 1,593 | **2,794** |

*(Malformed-input family: `150/150` expected `REJECTED_INVALID` → `150` rejected via
`BundleValidationError` or `AnnotationLeakageError`, `0` accepted, `0` unhandled crashes.)*

### Per-Verdict Metrics (Run 2)

| Verdict | Expected | Actual | Exact Matches | Recall | Precision | False Successes |
|---|---:|---:|---:|---:|---:|---:|
| `VERIFIED` | 805 | 805 | 805 | 1.0000 | 1.0000 | 0 |
| `CONTRADICTED` | 396 | 396 | 396 | 1.0000 | 1.0000 | 0 |
| `UNVERIFIED` | 1,593 | 1,593 | 1,593 | 1.0000 | 1.0000 | 0 |

### Per-Family Breakdown (Run 2)

| Test Family | Cases | Claim Checks | Matches | Mismatches | Notes |
|---|---:|---:|---:|---:|---|
| `temporal_perturbation` | 150 | 300 | 300 | 0 | Random contact/release/endpoint sweeps across precedence & 0.50 s windows |
| `observation_removal` | 150 | 313 | 313 | 0 | 1–3 required supporting observations dropped + random logging gaps; 0 monotonicity violations |
| `evidence_downgrade` | 150 | 321 | 321 | 0 | Load→visual/kinematic, tactile→visual/kinematic, uncalibrated, stale, occluded |
| `identity_substitution` | 150 | 360 | 360 | 0 | Carton/tool substitution & loss; consistent L/R swap role invariance + hand-specific flip |
| `contradictory_observations` | 150 | 150 | 150 | 0 | Endpoint reclose/overlap, start overlap, multi-stream release conflict, air-vs-placed, force conflict |
| `timestamp_uncertainty` | 150 | 300 | 300 | 0 | `None` clock/measurement uncertainty + alignment/measurement uncertainty boundary sweeps |
| `duplicate_observations` | 150 | 1,050 | 1,050 | 0 | 2×–8× observation duplication across all 22 base controls; 0 idempotence violations |
| `malformed_inputs` | 150 | *(150 rejections)* | 150 | 0 | 15 malformed & leakage classes; 150/150 rejected via `BundleValidationError`/`AnnotationLeakageError` |
| **Total** | **1,200** | **2,794 (+150 rej.)** | **2,794 (+150)** | **0** | **SHA-256 `40ec0ba1…666`** |
