# CHEST-05F Remediation Report — Temporal Evidence Relevance, Strict Reference Freezing, and Cross-Claim Episode/Uncertainty Consistency

**Date:** 2026-12-31  
**Baseline commit:** `4e8f9cd454b239d6ed0a9d9522e5325fe1f84c83`  
**Branch:** `room/chestnut-aeronautics-integration-roadmap-qn9f`  
**Scope:** Isolated strictly under `research/chestnut/`. Zero changes to core RoboLang grammar, Task IR, runtime, backends, standing benchmarks, or core dependencies. Zero raw MCAP files, extracted frames, or recording-derived fixtures committed.

---

## 1. Verbatim Preservation & Reproduction on Baseline `4e8f9cd`

All four independent review suites are preserved verbatim without edits:

- `research/chestnut/tests/test_chestnut_independent_review.py` — SHA-256 `85d1913408302ccb97004b94a3b39a928b2121fd55528088bb97a2db3a08352e`
- `research/chestnut/tests/test_chestnut_05c_review.py` — SHA-256 `3e30a2072e85723f5e224405105a8285df95b9a1bfe6dd66ab1a46597aa2ff17`
- `research/chestnut/tests/test_chestnut_05d_review.py` — SHA-256 `721ca1e9dee105492816299ad03db657134493eef7ae5b7d9b54d790090ad40a`
- `research/chestnut/tests/test_chestnut_05e_review.py` — SHA-256 `20bce7cda7b3dea3c782627deb74999d9892c5268897d04e8b507ddfa1b8a9ac` (byte-identical to supplied attachment)

Before implementing fixes, executing `test_chestnut_05e_review.py` on `4e8f9cd` reproduced all **5 failures** (`7 passed, 5 failed, 0 skipped`):

1. **P0** `test_witnessed_release_one_ms_margin[unknown]` — Setting `object_release.measurement_uncertainty_ns = None` promoted Claim `C` from `UNVERIFIED` to `VERIFIED` on a 1 ms margin.
2. **P1** `test_later_acquisition_does_not_reverse_first_contact_order[new_acquisition]` — Adding a later surface pickup + `object_contact_onset` at `27.8 s` after a valid handover and set-down flipped Claim `D` from `VERIFIED` to `CONTRADICTED`.
3. **P0** `test_drop_order_respects_both_streams[7-UNVERIFIED]` — A `mechanical_load_dropped` 7 ms past nominal `tx_end` (`20.600 s`) returned `VERIFIED` despite `compare_event_order(release, drop) == UNVERIFIED` (`17 ms + 5 ms + 5 ms = 27 ms` combined uncertainty).
4. **P1** `test_manifest_binding[missing_episode]` — Removing `window.BLIND_EPISODE_ID` from `frames_manifest.js` left both `manifest_verified` and `independent_human_reference_complete` `True`.
5. **P0** `test_manifest_binding[old_frame]` — Citing a genuine `0.0 s` camera frame for a `1.9–2.0 s` endpoint observation returned `manifest_verified: True`, `independent_human_reference_complete: True`, and Claim `A = VERIFIED`.

---

## 2. Implemented Corrections

### Reference Protection & Strict Freezing (`blind_review_helper.py`, `evaluator.py`)

- **Required non-empty manifest episode ID (`_load_export_manifest`):** Missing or empty `window.BLIND_EPISODE_ID` now raises a `ValueError` and fails manifest verification (`manifest_verified: False`).
- **Temporal relevance for primary evidence (`validate_bundle` & `validate_submission`):**
  - Every timestamped `sample_ref` (`<stream>@<log_time_ns>`) must match the observation's declared `stream_id` and lie within `[earliest_ns - tol, latest_ns + tol]`, where `tol = measurement_uncertainty_ns` if known and `0` when `measurement_uncertainty_ns is None` (unknown uncertainty never grants arbitrary temporal tolerance).
  - Every `direct_observation` citing `<stream>@<log_time_ns>` references must include at least one temporally relevant primary frame on its declared `stream_id`; additional supplementary views (e.g., wrist camera corroborating ego camera) are permitted while still checked against episode bounds and the export manifest.
- **Strict `freeze_reference()` & `freeze` CLI subcommand (separated from draft `validate`):**
  - Requires a present, valid export manifest (`--manifest`), full JSON Schema + evaluator + temporal-relevance structural eligibility, exact `(topic, log_time_ns)` manifest verification, and human attestation fields.
  - Rejects missing manifests (CLI exit `1`), records SHA-256 hashes of both the accepted submission and its export manifest (`submission_sha256`, `manifest_sha256`), optionally writes a freeze receipt outside the repository, and explicitly documents that human independence remains a human declaration.

### Scoring Consistency (`evaluator.py`)

- **Claim C unknown measurement uncertainty (`_derive_transfer_structure`):** Unknown `measurement_uncertainty_ns` on either `object_release` or the receiver hold never falls back to nominal timestamps (`UNVERIFIED`). When cross-stream alignment is unknown (`sync_gr is None`, e.g., `C21`), documented measurement uncertainties and macroscopic sole-possession clearance (`>= 1 s`) are required — borderline margins never promote to `VERIFIED`.
- **Claim D episode scoping (`_derive_transfer_structure` → `evaluate_claim_d`):** Claim `C` now propagates `episode_scope_ns` for the selected acquisition episode (bounded at termination when a later set-down, post-transfer release, or subsequent acquisition occurs). Claim `D` evaluates contact onsets, sustained states, and giver releases strictly within the selected episode while retaining all withdrawals/releases from the episode onward for uncertainty-aware overlap checks.
- **Claim E dual-stream drop boundary uncertainty (`_derive_transfer_structure` → `evaluate_claim_e`):** Claim `C` propagates `transfer_bound_specs` (the exact observations and timestamps defining `[tx_start, tx_end]`). Claim `E` compares outside `mechanical_load_dropped` observations against both start and end boundary observations (camera and force) using `_compare_point_order` with both streams' measurement uncertainties and cross-stream alignment uncertainty (`4 ms → UNVERIFIED`, `7 ms → UNVERIFIED`, `300 ms → VERIFIED`).

---

## 3. Verification Results

- **Combined pytest (`PYTHONPATH=/code/robolang /tmp/chestnut-audit/venv/bin/pytest --import-mode=importlib -v research/chestnut/tests/`):**
  - **93 passed, 0 failed, 0 skipped**:
    - `test_chestnut_independent_review.py`: **13/13 passed** (verbatim)
    - `test_chestnut_05c_review.py`: **11/11 passed** (verbatim)
    - `test_chestnut_05d_review.py`: **12/12 passed** (verbatim)
    - `test_chestnut_05e_review.py`: **12/12 passed** (verbatim)
    - `test_chestnut_evaluator.py`: **45/45 passed** (44 existing + `test_freeze_reference_gates_supporting_views_and_wrong_time` verifying missing-manifest rejection, primary + supporting-view freeze with SHA-256 hashes, CLI `freeze` exit codes, and wrong-time-only rejection even with `measurement_uncertainty_ns=None`)
- **Curated controls (`python3 -ES -m research.chestnut.controls`):** **22/22 passed**, `0` false successes, `0` false rejections.
- **Separated robustness suite (`python3 -ES -m research.chestnut.robustness`, 2 independent runs):**
  - Zero expectation changes; bit-identical across both runs (`digest_sha256: 2e62d92b68d8390104b016f15f2b3082c27385d0c30b1ad139fbca222755c631`):
    - `classification`: **2,189/2,189** (`0` false successes)
    - `consistency_invariance`: **1,348/1,348** (`0` violations)
    - `monotonicity_preservation`: **749/749** (`0` promotions)
    - `rejection_checks`: **175/175** (`0` accepted bugs, `0` unhandled exceptions)
- **Lint (`ruff check --config pyproject.toml research/chestnut/`):** **All checks passed** (0 warnings/errors).

---

## 4. Stop Gate

Ready for independent review before human reference freeze, CHEST-02B automated extraction, or CHEST-03 Task IR integration. No real recordings or human references were committed.
