# CHEST-05C: Independent Counterexample Remediation Report

**Date:** 2026-12-31  
**Baseline Reviewed:** Commit `000665290148e237e551eb28ebcffba8fef9262a` (2/13 independent tests passed; 11 reproduced failures).  
**Acceptance Suite Preserved Unchanged:** [`tests/test_chestnut_independent_review.py`](../tests/test_chestnut_independent_review.py) (copied verbatim without modification).  
**Result:** **13/13 independent regression tests PASS**, **36/36 unit/control pytest tests PASS** (**49/49 total**), **22/22 curated controls PASS**, **1,500/1,500 extended robustness cases PASS** (`3,986/3,986` claim checks + `175/175` malformed rejections, `0` false successes), **`ruff` clean**, zero changes outside `research/chestnut/`.

---

## 1. Root Causes, Fixes & Strict-Validation Rejections (All 11 Reproduced Counterexamples)

| Independent Regression Test | Failure on `0006652` | Root Cause | CHEST-05C Correction | Post-Fix Behavior |
|---|---|---|---|---|
| `test_deleting_pickup_cannot_turn_placement_into_direct_pass` | **P0 False Success:** removing `object_picked_from_surface` turned `C` from `CONTRADICTED` → `VERIFIED` | `_derive_transfer_structure` required *both* `object_placed_on_surface` AND `object_picked_from_surface` to flag indirect transfer. | Any fresh grounded `object_placed_on_surface` OR receiver `object_picked_from_surface` between giver hold and receiver hold disproves direct transfer independently. | `C = CONTRADICTED` (`indirect_transfer_via_surface`) |
| `test_rgb_stream_cannot_supply_physical_measurements` (`D_tactile`, `E`, `F`) | **P0 False Success:** RGB camera `cam_ego` certified `D_tactile`, `E`, and `F` as `VERIFIED` | `validate_bundle` trusted `evidence_class` without checking physical compatibility against `stream.modality`, `evidence_source`, or event type. | Enforced `STREAM_MODALITY_ALLOWED_CLASSES`, `EVIDENCE_SOURCE_ALLOWED_CLASSES`, and physical-contact stream checks on tactile/load/force events (both at validation and as defense-in-depth inside `evaluate_claim_d`/`e`/`f`). | **Rejected via `BundleValidationError`** *(documented strict rejection; original input preserved)* |
| `test_no_open_frame_inside_episode` | **P0 False Success:** open-box observations at `44–45 s` in a `40 s` episode gave `A–D = VERIFIED` | Endpoint filter checked only `latest_ns >= win_start` with no upper-bound check against `episode_end_ns`. | `validate_bundle` now enforces `episode_start_ns <= earliest_ns <= latest_ns <= episode_end_ns` on every observation (plus upper-bound guard inside `_evaluate_endpoint_window`). | **Rejected via `BundleValidationError`** *(documented strict rejection; original input preserved)* |
| `test_requested_direction_is_inherited` | **P0 Hierarchy Violation:** `C = CONTRADICTED` for opposite direction, but `D = VERIFIED` | `evaluate_bundle` passed `expected_giver_side`/`expected_receiver_side` only to `evaluate_claim_c`, not to `D`, `D_tactile`, or `E`. | Added and propagated `expected_giver_side` / `expected_receiver_side` through `evaluate_bundle` → `C`, `D`, `D_tactile`, and `E`. | `C`, `D`, `D_tactile`, `E` all `CONTRADICTED` |
| `test_closed_only_in_middle_with_first_seconds_missing` | False Success: `B = VERIFIED` despite `0–2 s` occlusion and `closed` only at `15–16 s` | `evaluate_claim_b` accepted any `box_state_closed` anywhere before `box_state_open`. | Defined explicit `DEFAULT_START_WINDOW_NS = 2 s`; start-state check inspects only fresh observations inside `[episode_start_ns, episode_start_ns + start_window_ns]` and fails closed on start-window missing coverage. | `B = UNVERIFIED` (`start_window_coverage_missing`) |
| `test_absent_start_state_does_not_prove_already_open` | False Rejection: `B = CONTRADICTED` when start state was absent and first `open` was at `36 s` | `evaluate_claim_b` treated any `open` observation anywhere in the episode as `already_open_at_start`. | Only an `open` observation **inside the initial start window** with complete start coverage yields `already_open_at_start`; absent initial observations yield `UNVERIFIED`. | `B = UNVERIFIED` (`initial_state_unobserved_in_start_window`) |
| `test_no_airborne_or_identity_coverage_during_transfer` | False Success: `C = VERIFIED` with `object_in_air_continuous` & `object_identity_tracked` at `3–4 s` instead of `19.5–20.6 s` | `evaluate_claim_c` checked presence of `in_air`/`tracked` anywhere in the episode instead of covering the actual transfer span. | Added `_intervals_cover()` requiring merged fresh `object_in_air_continuous` and `object_identity_tracked` intervals to cover `[tx_start_ns, tx_end_ns]` (and carton tracking to cover closed→open in Claim B). | `C = UNVERIFIED` (`transfer_interval_coverage_missing`) |
| `test_entire_tool_trace_stale` | False Success: `C = VERIFIED` when every `tool_1` observation had `fresh_capture = False` | `_derive_transfer_structure` did not require `fresh_capture == True`. | Enforced `fresh_capture == True` across `_derive_transfer_structure`, `C`, `D`, `E`, `F`, and Claim B identity tracking. | `C = UNVERIFIED` (`stale_tool_observations_only`) |
| `test_changing_only_review_status_cannot_certify_synthetic_reference` | **P1 Governance Bypass:** flipping `review_status` alone certified synthetic fixture as human reference | `validate_submission` checked only `review_status` and `blind_pass == True`, ignoring synthetic provenance. | Gated `independent_human_reference_complete` on non-synthetic `clock_domain`, non-synthetic `episode_id`, `evidence_source == "blind_human_review"`, non-synthetic `provenance.origin_id`, and no `syn://` `evidence_refs`. | `independent_human_reference_complete = False` (with explicit `human_reference_blockers`) |

### Strict-Validation Rejections Documented Separately

Two previously schema-valid independent counterexamples are now legitimately rejected at `validate_bundle` with `BundleValidationError` (while their original schema-valid inputs remain preserved untouched in `test_chestnut_independent_review.py`):
1. `test_no_open_frame_inside_episode` — observations outside `[episode_start_ns, episode_end_ns]`.
2. `test_rgb_stream_cannot_supply_physical_measurements` (`D_tactile`, `E`, `F`) — RGB stream claiming `tactile_measurement` / `mechanical_load_evidence` / `contact_force_measured`.

---

## 2. Blind Review Exporter Corrections (Requirements #10 & #11)

Updated [`blind_review_helper.py`](../blind_review_helper.py):
- **Removed fabricated 1 ms synchronization guarantee:** `alignment_uncertainty_ns` now remains `None` (unknown) on both `clock` and per-stream entries even when protobuf timestamp fields are populated, unless an externally verified `--alignment-uncertainty-ns` bound is explicitly supplied.
- **Native frame-rate export by default (`--fps 0`):** Exports every native reference-camera frame (60 fps on `open_box.mcap`, preserving 16.7 ms granularity so 200–400 ms contact overlaps are never lost), with optional `--start-s` / `--end-s` / `--fps` flags.
- **Per-camera timestamps & slow-motion playback:** Every `frames_manifest.js` entry records individual `topic`, `frame_index`, `log_time_ns`, and `rel_s` per camera; the offline `index.html` viewer provides single-frame stepping (`-10`, `-1`, `+1`, `+10`, Arrow / `,` / `.` keys), `0.1x / 0.25x / 0.5x / 1.0x` playback, and live per-camera timestamp readout.
- Smoke-tested on `/tmp/chestnut-audit/open_box.mcap` (`--fps 0 --start-s 21.5 --end-s 22.0` → exported outside repo, verified 60 Hz native frames, per-camera timestamps, and `alignment_uncertainty_ns: null`, then deleted).

---

## 3. Extended Robustness Suite Results (1,500 Cases, 10 Families, Seed `20261231`)

Extended [`robustness.py`](../robustness.py) with two new 150-case families (`multi_defect_combinations` and `negative_base_perturbations`) plus out-of-bounds and modality-spoofing malformed cases (`digest_sha256: 93793294898cb816659fb44bc61c0cc283d1c5c040dd8146d600a7daaac497e6`, verified identical across two runs):

### 3×3 Expected-vs-Actual Confusion Matrix (3,986 Claim Checks)

| Expected \ Actual | `VERIFIED` | `CONTRADICTED` | `UNVERIFIED` | Row Total |
|---|---:|---:|---:|---:|
| **`VERIFIED`** | **832** | 0 | 0 | 832 |
| **`CONTRADICTED`** | 0 | **818** | 0 | 818 |
| **`UNVERIFIED`** | 0 | 0 | **2,336** | 2,336 |
| **Column Total** | 832 | 818 | 2,336 | **3,986** |

*(Malformed & invalid-combo inputs: `175/175` rejected via `BundleValidationError` or `AnnotationLeakageError`; `0` accepted; `0` unhandled exceptions.)*

### Per-Verdict & Per-Family Summary

- `VERIFIED`: `832/832` (recall `1.0000`, precision `1.0000`, `0` false successes).
- `CONTRADICTED`: `818/818` (recall `1.0000`, precision `1.0000`, `0` false successes).
- `UNVERIFIED`: `2,336/2,336` (recall `1.0000`, precision `1.0000`, `0` false successes).
- `monotonicity_violations = 0`, `idempotence_violations = 0`, `counterexamples = []`.
- All 10 families (`150` cases each): `temporal_perturbation` (300/300), `observation_removal` (313/313), `evidence_downgrade` (406/406), `identity_substitution` (420/420), `contradictory_observations` (150/150), `timestamp_uncertainty` (300/300), `duplicate_observations` (1,050/1,050), `malformed_inputs` (150/150 rej.), `multi_defect_combinations` (300/300 + 25/25 rej.), `negative_base_perturbations` (747/747).
