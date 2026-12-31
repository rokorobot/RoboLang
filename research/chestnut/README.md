# Chestnut Aero UMI → RoboLang Research Workstream

Experimental research supporting H4 evidence verification. Follows the
[research/egoverse](../egoverse/README.md) isolation pattern: not part of the `robolang` package
and makes zero changes to core grammar, Task IR, runtime, backends, standing benchmarks, or core
dependencies.

## Contents

- [`schemas/observation-v0.1.schema.json`](schemas/observation-v0.1.schema.json) — CHEST-02A
  versioned, annotation-blind minimal physical observation schema (Draft 2020-12).
- [`blind_review_helper.py`](blind_review_helper.py) — CHEST-02A local-only blind human review
  pack exporter (refuses in-repo exports) and submission validator.
- [`evaluator.py`](evaluator.py) — CHEST-04 standalone deterministic Python evaluator (stdlib only;
  three-state verdicts `VERIFIED` / `CONTRADICTED` / `UNVERIFIED`, strict interval precedence with
  clock alignment uncertainty, modality separation, Stage 1 / Stage 2 re-grip / final disengagement
  tracking, annotation leakage rejection).
- [`controls.py`](controls.py) — CHEST-05 18-control purely synthetic validation suite (12 original
  controls + 6 CHEST-01-derived controls).
- [`tests/test_chestnut_evaluator.py`](tests/test_chestnut_evaluator.py) — isolated `pytest` suite
  covering schema conformance, all 18 controls, determinism, leakage rejection, and blind helper
  safety checks.
- [`audit_mcap.py`](audit_mcap.py) — CHEST-01 standalone annotation-blind MCAP stream/clock/sensor
  audit script.
- [`reports/2026-12-31-chest01-capability-report.md`](reports/2026-12-31-chest01-capability-report.md)
  — CHEST-01 feasibility audit (provisional research observations, not frozen ground truth).
- [`reports/2026-12-31-chest01-gap-ledger.md`](reports/2026-12-31-chest01-gap-ledger.md) — CHEST-01
  initial gap ledger.
- [`reports/2026-12-31-chest04-05-validation-report.md`](reports/2026-12-31-chest04-05-validation-report.md)
  — CHEST-02A / CHEST-04 / CHEST-05 test matrix, updated gap ledger, and licensing audit.

## Run (offline, deterministic, zero model calls)

```bash
# Run all 18 synthetic controls (Python stdlib only)
PYTHONPATH=. python -m research.chestnut.controls

# Run full isolated test suite (in a dev env with pytest + jsonschema)
PYTHONPATH=. pytest -v research/chestnut/tests/test_chestnut_evaluator.py

# Prepare a local-only blind human review pack outside the repo (requires mcap + pillow)
PYTHONPATH=. python research/chestnut/blind_review_helper.py prepare \
    --mcap /path/to/open_box.mcap --out-dir /tmp/chestnut-blind-review --fps 2.0
```

## Status & Licensing

- **CHEST-01:** Accepted feasibility audit (provisional timings only).
- **CHEST-02A:** Prepared; **pending independent human review** by an unexposed reviewer.
- **CHEST-04 / CHEST-05:** 18/18 synthetic controls passing, 0 false successes.
- **Licensing containment:** No raw MCAP files, extracted frames, or recording-derived fixtures or
  annotations are committed here pending written confirmation of recording terms from Chestnut
  Robotics (`support@chestnut.bot`).
