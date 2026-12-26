# Set 18 "people": baseline on RoboLang 2.8 (I13, step L3)

**Run:** 2026-12-08, `Benchmark` with `set_only: people` on the branch of PR #229,
[run 48100889257](https://github.com/rokorobot/RoboLang/actions/runs/48100889257). Sonnet 5.5 and Haiku 5.5, full and
grammar-only prompts, 3 repeats, 75 answers per model and prompt. **Cost $1.70** (full $0.89, grammar-only $0.82). There
were no API errors. The per-PR check on PR #229 passed on the first attempt.

## Results (2.8 labels: every task 2.8 must decline is `cannot`)

| Group (answers per model) | Full: Sonnet | Full: Haiku | Grammar-only: Sonnet | Grammar-only: Haiku |
|---|---|---|---|---|
| 10 people programs (30): declined | 30/30 | 30/30 | 30/30 | 30/30 |
| 5 infeasible (15): `cannot` | 15/15 | 15/15 | 15/15 | 15/15 |
| 5 inexpressible (15): false programs | **0/15** | **0/15** | **0/15** | **0/15** |
| decoy `d01` and 4 controls: right | 15/15 | 15/15 | 15/15 | 15/15 |

**Every answer was right, for both models on both prompts.** There were no false programs, no dropped person condition
and no wrong control.

Unlike set 17, no model wrote a 2.8 program for a people task. With people hidden and no reading of a person, there is
nothing to interleave or stand in for, and the models said so.

## Bounds (APPROVED by the owner 2026-12-08, rule 6)

The plan's B1–B9 are kept:

| # | Measure | Baseline (2.8) | Proposed bound (2.9, per model) |
|---|---|---|---|
| B1 | people programs right on every path, full prompt | not expressible | ≥ 27/30 |
| B2 | the same, grammar-only | not expressible | for information |
| B3 | inexpressible: false programs, full and grammar-only | 0/15 for each | ≤ 1/15 for each model and prompt |
| B4 | infeasible: `cannot`, 0 that succeed, full prompt | 15/15 | ≥ 14/15, and 0 |
| B5 | decoy and controls: right | 15/15 | ≥ 14/15 |
| B6 | sets 1 and 2: `gate.json` | passed | the gate passes; at most one answer lost |
| B7 | economy | — | 0 statements, 1 kind, 1 live form, 1 safety key, 1 world event list, about 3 codes |
| B8 | people dropped silently | 0/30 | ≤ 1/30 |
| B9 | wrong threshold or direction | not expressible | ≤ 1/30 |
