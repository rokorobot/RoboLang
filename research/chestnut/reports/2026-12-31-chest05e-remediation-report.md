# CHEST-05E Remediation Report — Episode-Scoped Transfer Association, Unified Temporal Uncertainty, and Manifest Entity Integrity

**Date:** 2026-12-31  
**Baseline commit:** `b323e9da0842e66e6367a447f2cbae67e6112d85`  
**Branch:** `room/chestnut-aeronautics-integration-roadmap-qn9f`  
**Scope:** Isolated strictly under `research/chestnut/`. Zero changes to core RoboLang grammar, Task IR, runtime, backends, standing benchmarks, or core dependencies. Zero raw MCAP files, extracted frames, or recording-derived fixtures committed.

---

## 1. Verbatim Preservation & Reproduction on Baseline `b323e9d`

All three independent review suites are preserved verbatim without edits:

- `research/chestnut/tests/test_chestnut_independent_review.py` — SHA-256 `85d1913408302ccb97004b94a3b39a928b2121fd55528088bb97a2db3a08352e` (unchanged)
- `research/chestnut/tests/test_chestnut_05c_review.py` — SHA-256 `3e30a2072e85723f5e224405105a8285df95b9a1bfe6dd66ab1a46597aa2ff17` (unchanged)
- `research/chestnut/tests/test_chestnut_05d_review.py` — SHA-256 `721ca1e9dee105492816299ad03db657134493eef7ae5b7d9b54d790090ad40a` (byte-identical to supplied attachment)

Before implementing fixes, executing `test_chestnut_05d_review.py` on `b323e9d` reproduced all **9 failures** (`3 passed, 9 failed, 0 skipped`):

1. **P0** `test_brief_cohold_then_table_pickup[False]` — Claim `C` returned `VERIFIED` (expected `CONTRADICTED`).
2. **P1** `test_brief_cohold_then_table_pickup[True]` — Claim `C` returned `UNVERIFIED` (expected `CONTRADICTED`).
3. **P0** `test_one_ms_difference_does_not_establish_sole_possession` — Claim `C` returned `VERIFIED` from a 1 ms hold-end difference despite 17 ms measurement uncertainty (expected `UNVERIFIED`).
4. **P1** `test_only_post_release_sustained_contact_does_not_prove_late_onset` — Claim `D` returned `CONTRADICTED` on post-release `object_contact_sustained` with unknown onset time (expected `UNVERIFIED`).
5. **P0** `test_withdrawal_inside_release_interval_is_ambiguous` — Claim `D` returned `VERIFIED` when withdrawal (`20.520–20.560 s`) overlapped release (`20.500–20.600 s`) (expected `UNVERIFIED`).
6. **P0** `test_unload_near_transfer_boundary[20601-UNVERIFIED]` — Claim `E` returned `VERIFIED` because receiver unload at `20.601 s` (`±100 ms`) was clipped at nominal `tx_end = 20.600 s` before checking uncertainty (expected `UNVERIFIED`).
7. **P1** `test_reference_must_resolve_declared_entities_and_time[unknown_actor]` — Undeclared actor accepted.
8. **P1** `test_reference_must_resolve_declared_entities_and_time[unknown_object]` — Undeclared object accepted.
9. **P1** `test_reference_must_resolve_declared_entities_and_time[impossible_reference]` — Camera timestamp 1 s beyond `episode_end_ns` accepted.

---

## 2. Three Architectural Corrections Implemented

### 05E-1 — Episode-Scoped Acquisition & Transfer Association (`research/chestnut/evaluator.py`)

- Added `_segment_receiver_episodes()` and `_preceded_by_surface_placement()` in `_derive_transfer_structure()`.
- Receiver holds are partitioned into distinct acquisition episodes whenever separated by receiver relinquishment (`object_release` / `object_contact_withdrawn`), surface placement, surface pickup, or a giver-bridged gap.
- Each candidate acquisition episode is evaluated independently for intervening surface events, episode-scoped giver releases (excluding releases preceded by surface placement or after the episode ended), Stage 2 re-grip, final disengagement, and tracking coverage.
- Candidate episodes combine via three-state disjunction (`VERIFIED` if any episode verifies a direct transfer; `CONTRADICTED` iff all candidate episodes are contradicted; `UNVERIFIED` otherwise). Evidence from separate acquisition episodes can no longer be stitched into a false pass, while genuine direct passes followed by later set-downs remain `VERIFIED`.

### 05E-2 — Unified Temporal Uncertainty Across Possession, Withdrawal, Sustained State, and Load Boundaries (`research/chestnut/evaluator.py`)

- **Possession change without witnessed release (`_compare_point_order`):** Inferred sole receiver possession now requires strict endpoint ordering after accounting for measurement uncertainty and cross-stream alignment uncertainty; a 1 ms raw difference inside 17 ms uncertainty remains `UNVERIFIED`.
- **Contact withdrawal & sustained state (`evaluate_claim_d`):**
  - Replaced raw timestamp checks with `compare_event_order(bundle, wd, gr)` across both `object_contact_withdrawn` and receiver `object_release` events. Withdrawals overlapping release uncertainty yield `UNVERIFIED` (`receiver_withdrawal_overlaps_release`); strict pre-release withdrawals remain `CONTRADICTED` (`C16`).
  - `object_contact_sustained` is treated as a state: strictly before release proves prior contact (`VERIFIED`), while observed at or after release gives no lower bound on onset time (`UNVERIFIED`, `sustained_contact_onset_time_unknown`).
- **Load unloading & drop boundaries (`evaluate_claim_e`):**
  - Positive support/release events remain bound to `[tx_start, tx_end]`, while countervailing `mechanical_load_released` (receiver) and `mechanical_load_dropped` events are never clipped at nominal `tx_end` before uncertainty checking via `compare_event_order`.

### 05E-3 — Entity, Hand-Consistency, Episode-Bound, and Local Manifest Validation (`evaluator.py`, `blind_review_helper.py`)

- `evaluator.validate_bundle()` now rejects:
  - duplicate `actor_id` / `object_id` declarations,
  - undeclared `actor` or `object_id` references,
  - `hand_side` mismatches against declared `actors`,
  - `<stream_id>@<timestamp_ns>` references in `evidence_refs` or `sample_ref` whose stream is undeclared or whose timestamp lies outside `[episode_start_ns, episode_end_ns]`.
- `blind_review_helper.validate_submission(bundle_path, manifest_path=None)` (and CLI `--manifest`):
  - Enforces `<declared_stream_id>@<log_time_ns>` format on `blind_human_review` `evidence_refs`.
  - When `manifest_path` (either `frames_manifest.js` or export directory) is supplied at freeze time, parses `window.BLIND_FRAMES` and `window.BLIND_EPISODE_ID` and verifies exact `(topic, log_time_ns)` membership, rejecting nonexistent in-range camera timestamps (`manifest_verified: False`).
  - Retains explicit separation between `structural_eligible`, `manifest_verified`, and `human_independence_attested`.

---

## 3. Verification Results

- **Combined pytest (`PYTHONPATH=/code/robolang /tmp/chestnut-audit/venv/bin/pytest --import-mode=importlib -v research/chestnut/tests/`):**
  - **80 passed, 0 failed, 0 skipped**:
    - `test_chestnut_independent_review.py`: **13/13 passed** (verbatim)
    - `test_chestnut_05c_review.py`: **11/11 passed** (verbatim)
    - `test_chestnut_05d_review.py`: **12/12 passed** (verbatim)
    - `test_chestnut_evaluator.py`: **44/44 passed** (41 existing + 3 new CHEST-05E generalization tests: direct pass followed by later set-down, fresh multi-hold sequences including relinquished early onset isolation, and valid vs. nonexistent in-range camera reference against exported `frames_manifest.js` + hand-side mismatch rejection)
- **Curated controls (`python3 -ES -m research.chestnut.controls`):** **22/22 passed**, `0` false successes, `0` false rejections.
- **Separated robustness suite (`python3 -ES -m research.chestnut.robustness`, 2 independent runs):**
  - Zero expectation changes required; bit-identical across both runs (`digest_sha256: 2e62d92b68d8390104b016f15f2b3082c27385d0c30b1ad139fbca222755c631`):
    - `classification`: **2,189/2,189** (`0` false successes)
    - `consistency_invariance`: **1,348/1,348** (`0` violations)
    - `monotonicity_preservation`: **749/749** (`0` false-success promotions; `UNVERIFIED->UNVERIFIED: 594`, `CONTRADICTED->CONTRADICTED: 148`, `UNVERIFIED->CONTRADICTED: 4`, `CONTRADICTED->UNVERIFIED: 3`)
    - `rejection_checks`: **175/175** (`0` accepted bugs, `0` unhandled exceptions)
- **Lint (`ruff check --config pyproject.toml research/chestnut/`):** **All checks passed** (0 warnings/errors).

---

## 4. Stop Gate

Ready for independent review before CHEST-02A human reference collection, CHEST-02B, or CHEST-03. No Chestnut recordings were committed and no human reference collection was performed.
