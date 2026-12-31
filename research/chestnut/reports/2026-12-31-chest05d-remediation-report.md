# CHEST-05D Remediation Report — P0/P1 Counterexamples, Fail-Closed Schema Validation, and Separated Robustness Metrics

**Date:** 2026-12-31  
**Baseline commit:** `4611e698d0411ccf15e6780cce8ca1eadc50acd7`  
**Branch:** `room/chestnut-aeronautics-integration-roadmap-qn9f`  
**Scope:** Isolated strictly under `research/chestnut/`. Zero changes to core RoboLang grammar, Task IR, runtime, backends, standing benchmarks, or core dependencies. Zero raw MCAP files, extracted frames, or recording-derived fixtures committed.

---

## 1. Verbatim Preservation & Reproduction on Baseline `4611e69`

The supplied independent review suite was preserved verbatim without edits:

- `research/chestnut/tests/test_chestnut_05c_review.py` — SHA-256 `3e30a2072e85723f5e224405105a8285df95b9a1bfe6dd66ab1a46597aa2ff17` (byte-identical to supplied attachment).
- `research/chestnut/tests/test_chestnut_independent_review.py` — SHA-256 `85d1913408302ccb97004b94a3b39a928b2121fd55528088bb97a2db3a08352e` (unchanged from CHEST-05C).

Before implementing fixes, executing `test_chestnut_05c_review.py` against commit `4611e69` reproduced all **7 remaining failures** (`4 passed, 7 failed, 0 skipped`; `test_reference_must_have_a_declared_stream` already passed via `4611e69`):

1. **P0-1** `test_coholding_without_possession_change_is_not_a_pass` — Claim `C` returned `VERIFIED` when the second hand held the tool strictly inside the first hand's hold without possession change.
2. **P0-2** `test_simultaneous_hold_cannot_depend_on_input_order` — Reversing simultaneous `object_held` observations flipped Claim `C` from `VERIFIED` to `CONTRADICTED`.
3. **P0-3** `test_receiver_unloads_before_giver_release` — Claim `E` returned `VERIFIED` when the receiver released mechanical load (`20.30..20.35 s`) before the giver released (`20.50..20.55 s`).
4. **P0-4** `test_mechanical_support_from_unrelated_time_cannot_certify_handover` — Claim `E` returned `VERIFIED` from load observations at `0.50..0.80 s` despite a force-coverage gap across `19.50..20.70 s`.
5. **P1-1** `test_later_continued_contact_is_not_a_new_onset` — A post-release `object_contact_sustained` observation caused Claim `D` to return `CONTRADICTED`.
6. **P1-2** `test_duplicate_stream_id_does_not_restore_unknown_alignment` — A duplicate `stream_id` entry overwrote `clock_alignment_uncertainty_ns: null` with `5 ms`, causing Claim `D` to return `VERIFIED`.
7. **P1-4** `test_review_key_survives_javascript_number_precision` — Integer nanosecond keys in `frames_manifest.js` rounded in IEEE-754 binary64 (`1700000000000000123` → `1700000000000000000`).

Additionally confirmed on `4611e69`:

8. **Missing `jsonschema` dependency** — `blind_review_helper.validate_submission()` previously caught `ImportError` and left `valid_schema: True`, failing open when `jsonschema` was absent.

---

## 2. Implemented Fixes

### P0 Fixes (`research/chestnut/evaluator.py`)

- **P0-1 — Possession-change gate on Claim C (`_derive_transfer_structure` / `evaluate_claim_c`):**
  Direct transfer now requires an actual possession change (`has_witnessed_release_to_receiver` or `giver_max_end < receiver_max_end`). If the second hand's hold is strictly contained within the first hand's hold with no possession change, Claim `C` returns `CONTRADICTED` (`coholding_without_possession_change`) under complete coverage, or `UNVERIFIED` (`possession_change_unverified`) when coverage is incomplete.
- **P0-2 — Order-independent simultaneous role resolution (`_derive_transfer_structure`):**
  `giver_side` and `receiver_side` are resolved solely from physical temporal evidence (`earliest_ns`, `latest_ns`, one-sided releases) with zero reliance on observation list order. Ambiguous simultaneous holds set `roles_ambiguous = True`, producing `UNVERIFIED` (`ambiguous_simultaneous_transfer_roles`) identically across all observation permutations.
- **P0-3 — Receiver load-release tracking in Claim E (`evaluate_claim_e`):**
  Tracks `mechanical_load_released` for `receiver_side` against giver load release via `compare_event_order`. Unloading strictly before giver release returns `CONTRADICTED` (`receiver_unloaded_before_giver_release`); overlapping unload/release uncertainty returns `UNVERIFIED` (`receiver_unload_overlaps_giver_release`).
- **P0-4 — Transfer-window binding and force coverage in Claim E (`evaluate_claim_e` / `compare_event_order`):**
  Binds Claim `E` load observations to `claim_c["details"]["transfer_span_ns"]` and checks `_missing_spans` across `{"force", "tactile", "handover", "interaction", "scene"}` for the transfer interval. Unrelated-time load events cannot satisfy handover support, and missing force coverage returns `UNVERIFIED` (`force_coverage_missing_during_transfer`). `compare_event_order` also checks `{"force", "tactile"}` missing spans for physical-contact streams.

### P1 & Validator Fixes

- **P1-1 — Sustained contact vs. new onset (`evaluate_claim_d`):**
  Separates `object_contact_onset` from `object_contact_sustained`. Persistent `object_contact_onset` episodes are paired against Stage 1 release so post-release `object_contact_sustained` is recognized as continued contact rather than a contradicting new onset, while preserving `C16` (touch-and-withdraw followed by post-release re-contact → `CONTRADICTED`).
- **P1-2 — Duplicate `stream_id` rejection (`validate_bundle`):**
  Rejects duplicate `stream_id` declarations with `BundleValidationError`, preventing later entries from silently overwriting `clock_alignment_uncertainty_ns: null`.
- **P1-3 + Missing `jsonschema` fail-closed (`blind_review_helper.validate_submission`):**
  Adds explicit `schema_validated: bool`. When `jsonschema` is unavailable (`ImportError`), `validate_submission()` fails closed (`schema_validated=False`, `valid_schema=False`, `structural_eligible=False`, `independent_human_reference_complete=False`). Separates `structural_eligible` (automated schema/provenance/bundle checks) from `human_independence_attested` (which cannot be certified by software alone).
- **P1-4 — Exact nanosecond strings in `frames_manifest.js` (`blind_review_helper.prepare_blind_pack`):**
  Serializes `ref_log_time_ns` and each camera's `log_time_ns` in `frames_manifest.js` as exact base-10 strings (`str(...)`) while preserving numeric `rel_s`/`ref_rel_s`. Verified end-to-end with Node.js (`vm.runInNewContext` + `BigInt` round-trip): `1700000000000000123` and `1700000000033333457` survive JavaScript execution with zero precision loss.

---

## 3. Separated Robustness Reporting (`research/chestnut/robustness.py`)

Previously, robustness totals conflated independently expected labels with invariance checks and non-`VERIFIED` monotonicity preservation checks. `robustness.py` now reports four strictly separated buckets (1,500 synthetic cases, seed `20261231`, Python stdlib only):

- **Classification (independently specified expected verdicts only):**
  - `total_checks`: `2,189`, `matches`: `2,189`, `mismatches`: `0`, `false_successes`: `0`
  - 3×3 confusion matrix:
    - `VERIFIED`: `471 / 471` (precision `1.0`, recall `1.0`)
    - `CONTRADICTED`: `394 / 394` (precision `1.0`, recall `1.0`)
    - `UNVERIFIED`: `1,324 / 1,324` (precision `1.0`, recall `1.0`)
- **Consistency / invariance (duplication, L/R swap, stream-order permutation):**
  - `total_checks`: `1,348`, `matches`: `1,348`, `violations`: `0`
- **Monotonicity preservation (non-`VERIFIED` stays non-`VERIFIED`; never enters classification confusion matrix):**
  - `total_checks`: `749`, `preserved_non_verified`: `749`, `false_success_promotions`: `0`
  - Explicit transitions: `UNVERIFIED->UNVERIFIED: 594`, `CONTRADICTED->CONTRADICTED: 148`, `UNVERIFIED->CONTRADICTED: 4`, `CONTRADICTED->UNVERIFIED: 3`
- **Rejection checks (malformed, modality-spoof, duplicate `stream_id`):**
  - `total`: `175`, `rejected`: `175`, `accepted_bug`: `0`, `unhandled_exceptions`: `0`
- **Determinism (2 independent runs, byte-identical output):**
  - `digest_sha256`: `2e62d92b68d8390104b016f15f2b3082c27385d0c30b1ad139fbca222755c631`

---

## 4. Verification Results

- **Combined pytest suite (`PYTHONPATH=/code/robolang /tmp/chestnut-audit/venv/bin/pytest -v research/chestnut/tests/`):**
  - **65 passed, 0 failed, 0 skipped** (both export tests executed, zero skips):
    - `test_chestnut_05c_review.py`: **11/11 passed** (verbatim, untouched)
    - `test_chestnut_independent_review.py`: **13/13 passed** (verbatim, untouched)
    - `test_chestnut_evaluator.py`: **41/41 passed** (36 existing + 5 new CHEST-05D regression tests)
- **New CHEST-05D regression tests in `test_chestnut_evaluator.py`:**
  1. `test_robustness_reporting_separates_monotonicity_from_classification` — negative test verifying that interchanging `CONTRADICTED` ↔ `UNVERIFIED` in monotonicity checks never enters `classification.confusion_matrix`, while a classification swap is caught as an off-diagonal mismatch.
  2. `test_legacy_0006652_modality_spoof_downgrades_rejected` — verifies legacy `0006652`-style modality-spoof mutations are rejected with `BundleValidationError` rather than accepted as valid downgrades.
  3. `test_unseen_permutations_of_simultaneous_holds_and_contacts` — verifies all 24 permutations (`4!`) of simultaneous hold and contact observations produce identical verdicts (`C=UNVERIFIED`, `D=UNVERIFIED`).
  4. `test_interrupted_load_transfer_with_post_release_resupport` — verifies receiver support → unload → giver release → post-release re-support returns `E=CONTRADICTED`.
  5. `test_validate_submission_fails_closed_when_jsonschema_missing` — monkeypatches `jsonschema` import to raise `ImportError` and verifies `validate_submission()` fails closed (`schema_validated=False`, `valid_schema=False`, `structural_eligible=False`, `independent_human_reference_complete=False`).
- **Standalone stdlib runners (zero third-party dependencies):**
  - `python3 -m research.chestnut.controls`: **22/22 passed**, `0` false successes, `0` false rejections.
  - `python3 -m research.chestnut.robustness`: **1,500/1,500 cases passed**, bit-identical across two runs.
- **Node.js round-trip verification (`node -e` via `vm.runInNewContext`):**
  - `NODE_ROUNDTRIP_OK: 1700000000000000123, 1700000000033333457` (exact string + `BigInt` equality for `ref_log_time_ns` and all camera `log_time_ns` keys).
- **Lint (`ruff check --config pyproject.toml research/chestnut/`):**
  - **All checks passed** (0 warnings/errors).

---

## 5. Stop Gate

Ready for independent code review before proceeding to CHEST-02A human reference collection, CHEST-02B, or CHEST-03. Independent human reference completion remains **pending** an actual unexposed human reviewer.
