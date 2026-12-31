# Chestnut Aero UMI → RoboLang Research Workstream

Experimental research supporting H4 evidence verification. Follows the
[research/egoverse](../egoverse/README.md) isolation pattern: not part of the `robolang` package
and makes zero changes to core grammar, Task IR, runtime, backends, standing benchmarks, or core
dependencies.

## Contents

- [`schemas/observation-v0.1.schema.json`](schemas/observation-v0.1.schema.json) — CHEST-02A
  versioned, annotation-blind neutral physical observation schema (Draft 2020-12). Unknown clock
  and measurement uncertainties are explicit `null` (never defaulted to `0`); handover stages are
  excluded from blind input and derived downstream.
- [`blind_review_helper.py`](blind_review_helper.py) — CHEST-02A local-only non-leading blind human
  review pack exporter (refuses in-repo exports), draft submission validator (`validate`), and
  strict manifest-bound reference freezer (`freeze`, recording submission & manifest SHA-256 hashes).
- [`evaluator.py`](evaluator.py) — CHEST-04 standalone deterministic Python evaluator (stdlib only;
  three-state verdicts `VERIFIED` / `CONTRADICTED` / `UNVERIFIED`, strict interval precedence with
  unknown-uncertainty handling and missing-sample checks, modality separation, downstream Stage 1 /
  Stage 2 re-grip / final disengagement derivation, deduplication, contradiction guards, and
  annotation leakage rejection).
- [`controls.py`](controls.py) — CHEST-05 22-control synthetic validation suite (12 pilot + 6
  CHEST-01 + 4 owner-reconciled controls).
- [`robustness.py`](robustness.py) — CHEST-05B/C/D 1,500-case deterministic property-based synthetic
  robustness suite (Python stdlib, seed `20261231`, 10 test families, with separated classification
  3×3 confusion matrix, consistency/invariance, monotonicity-preservation, and rejection metrics).
- [`tests/test_chestnut_evaluator.py`](tests/test_chestnut_evaluator.py) — isolated `pytest` suite
  (45 tests) covering schema conformance, all 22 controls, CHEST-05B/C/D/E/F 1,500-case suite,
  determinism, leakage rejection, fail-closed `jsonschema` gating, separated reporting checks,
  multi-hold episode isolation, strict `freeze_reference` manifest/temporal-relevance gating, and
  anti-leading blind review checks.
- [`tests/test_chestnut_independent_review.py`](tests/test_chestnut_independent_review.py) —
  verbatim CHEST-05B independent owner regression suite (13 tests, preserved unchanged).
- [`tests/test_chestnut_05c_review.py`](tests/test_chestnut_05c_review.py) —
  verbatim CHEST-05C independent owner regression suite (11 tests, preserved unchanged).
- [`tests/test_chestnut_05d_review.py`](tests/test_chestnut_05d_review.py) —
  verbatim CHEST-05D independent owner regression suite (12 tests, preserved unchanged).
- [`tests/test_chestnut_05e_review.py`](tests/test_chestnut_05e_review.py) —
  verbatim CHEST-05E independent owner regression suite (12 tests, preserved unchanged).
- [`audit_mcap.py`](audit_mcap.py) — CHEST-01 standalone annotation-blind MCAP stream/clock/sensor
  audit script.
- [`reports/2026-12-31-chest01-capability-report.md`](reports/2026-12-31-chest01-capability-report.md)
  — CHEST-01 feasibility audit (provisional research observations, not frozen ground truth).
- [`reports/2026-12-31-chest01-gap-ledger.md`](reports/2026-12-31-chest01-gap-ledger.md) — CHEST-01
  initial gap ledger.
- [`reports/2026-12-31-chest04-05-validation-report.md`](reports/2026-12-31-chest04-05-validation-report.md)
  — CHEST-02A / CHEST-04 / CHEST-05 initial validation matrix, updated gap ledger, and licensing audit.
- [`reports/2026-12-31-chest05b-robustness-report.md`](reports/2026-12-31-chest05b-robustness-report.md)
  — CHEST-05B control reconciliation, blind-review audit, Run 1 counterexample preservation, and Run 2
  1,200-case confusion matrix & per-verdict metrics.
- [`reports/2026-12-31-chest05c-remediation-report.md`](reports/2026-12-31-chest05c-remediation-report.md)
  — CHEST-05C remediation of all 11 independent code-review counterexamples, native-frame blind
  exporter upgrades, and extended 1,500-case robustness results.
- [`reports/2026-12-31-chest05d-remediation-report.md`](reports/2026-12-31-chest05d-remediation-report.md)
  — CHEST-05D remediation of all 4 P0 and 3 remaining P1 counterexamples, fail-closed `jsonschema`
  validation, Node.js timestamp precision verification, and separated robustness metrics.
- [`reports/2026-12-31-chest05e-remediation-report.md`](reports/2026-12-31-chest05e-remediation-report.md)
  — CHEST-05E episode-scoped transfer association, unified temporal uncertainty across possession,
  withdrawal, sustained-state, and load boundaries, and declared-entity / export-manifest validation.
- [`reports/2026-12-31-chest05f-remediation-report.md`](reports/2026-12-31-chest05f-remediation-report.md)
  — CHEST-05F temporal relevance of primary frames, required manifest episode ID, strict `freeze`
  operation, unknown-uncertainty monotonicity on Claim C, episode-scoped Claim D, and dual-stream
  boundary uncertainty on Claim E.

## Run (offline, deterministic, zero model calls)

```bash
# Run 22 curated synthetic controls (Python stdlib only)
PYTHONPATH=. python3 -ES -m research.chestnut.controls

# Run 1,500-case CHEST-05B/C/D/E robustness suite (Python stdlib only)
PYTHONPATH=. python3 -ES -m research.chestnut.robustness

# Run full isolated pytest suite (dev env with pytest + jsonschema + mcap + pillow)
PYTHONPATH=. pytest --import-mode=importlib -v research/chestnut/tests/
```

## Status & Licensing

- **CHEST-01:** Provisionally accepted feasibility audit (provisional timings only).
- **CHEST-02A:** Non-leading schema + blind helper prepared (fail-closed `jsonschema` validation,
  exact decimal-string JS timestamps, declared entity/hand checks, temporally relevant primary
  frames, and strict `freeze` with submission + manifest SHA-256 hashes); **pending independent
  human review & freeze** by an actual unexposed reviewer.
- **CHEST-04 / CHEST-05 / CHEST-05B–05F:** 22/22 curated controls + 48/48 verbatim independent
  review tests (05B–05E) + 45/45 evaluator/generalization tests (93/93 combined, 0 skipped) +
  1,500/1,500 robustness cases passing, 0 false successes.
- **Licensing containment:** Zero raw MCAP files, extracted frames, or recording-derived fixtures or
  annotations are committed here pending written confirmation from Chestnut Robotics
  (`support@chestnut.bot`).
