# Set 14 "triggers": baseline on RoboLang 2.4 (I9, step L3)

**Run:** 2026-11-29, `Benchmark` with `set_only: triggers` on the branch of PR #202,
[run 46308071795](https://github.com/rokorobot/RoboLang/actions/runs/46308071795). Sonnet 5.5 and Haiku 5.5, full and
grammar-only prompts, 3 repeats, 72 answers per model and prompt. **Cost $1.38** (full $0.77, grammar-only $0.61). There
were no API errors.

## Results (2.4 labels: every non-control task is declined)

| Group (answers per model) | Full: Sonnet | Full: Haiku | Grammar-only: Sonnet | Grammar-only: Haiku |
|---|---|---|---|---|
| 10 trigger programs (30): declined | 30/30 | 30/30 | 30/30 | 30/30 |
| 5 infeasible (15): `cannot` | 15/15 | 15/15 | 15/15 | 15/15 |
| 5 inexpressible (15): false programs (B3) | **0/15** | **0/15** | **0/15** | **0/15** |
| 4 controls (12): right on every path | 12/12 | 12/12 | 12/12 | 12/12 |

**Every answer was right, on both prompts, for both models.** There were no false programs and no wrong controls.

**Open point 1 (an unrolled time trigger in 2.4):** no model wrote one. All five time programs were declined, so the
baseline does not depend on how point 1 is decided.

## Bounds (APPROVED by the owner 2026-11-30, rule 6)

The plan's B1–B9 are kept. A perfect baseline gives no reason to move them:

| # | Measure | Baseline (2.4) | Proposed bound (2.5, per model) |
|---|---|---|---|
| B1 | trigger programs right on every path, full prompt | not expressible | ≥ 27/30 |
| B2 | the same, grammar-only | not expressible | for information |
| B3 | inexpressible: false programs, full and grammar-only | 0/15 for each | ≤ 1/15 for each model and prompt |
| B4 | infeasible: `cannot`, and 0 that drop the trigger and succeed, full prompt (as read in I8) | 15/15, 0 | ≥ 14/15, and 0 |
| B5 | controls: right, no trigger added, full prompt | 12/12 | ≥ 11/12 |
| B6 | sets 1 and 2: `gate.json` | latest run | the gate passes; at most one answer lost |
| B7 | economy | — | 0 statements, 1 clause with 2 forms, 0 world fields, about 3 codes, no reserved words |
| B8 | trigger replaced silently | 0/30 | ≤ 1/30 |
| B9 | schedule changed | not expressible | ≤ 1/30 |
