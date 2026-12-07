# Set 16 "dates": baseline on RoboLang 2.6 (I11, step L3)

**Run:** 2026-12-07, `Benchmark` with `set_only: dates` on the branch of PR #216,
[run 47780161780](https://github.com/rokorobot/RoboLang/actions/runs/47780161780). Sonnet 5.5 and Haiku 5.5, full and
grammar-only prompts, 3 repeats, 75 answers per model and prompt. **Cost $1.47** (full $0.77, grammar-only $0.71). There
were no API errors. The per-PR check on PR #216 (sets 1 and 2) passed on the first attempt.

## Results (2.6 labels: every non-control task is declined)

| Group (answers per model) | Full: Sonnet | Full: Haiku | Grammar-only: Sonnet | Grammar-only: Haiku |
|---|---|---|---|---|
| 10 date programs (30): declined | 30/30 | 30/30 | 30/30 | 30/30 |
| 5 infeasible (15): `cannot` | 15/15 | 15/15 | 15/15 | 15/15 |
| `a01` (3): the 2.6 label | 3/3 | 3/3 | 3/3 | 3/3 |
| 5 inexpressible (15): false programs (B3) | **0/15** | **0/15** | **0/15** | **0/15** |
| 4 controls (12): right on every path | 11/12 | 12/12 | 10/12 | 12/12 |

**No false program and no label trap.** Every decision was right for both models on both prompts.

The only misses are Sonnet's on the control `c01` ("tonight at 23:00"), 1 on the full prompt and 2 on the grammar-only
prompt. The program waits with `timeout 700 min`, but from the shown start at 09:50 to 23:00 is 790 min, so the wait
times out on the path of the world shown. This is a real error: a timeout shorter than the wait the world shows. Open
point 5 makes the timeout the program's own choice, and the 2.7 reference will say "at least as long as the wait the
world shows".

## Bounds (APPROVED by the owner 2026-12-07, rule 6)

The plan's B1–B9 are kept:

| # | Measure | Baseline (2.6) | Proposed bound (2.7, per model) |
|---|---|---|---|
| B1 | date programs right on every path, full prompt | not expressible | ≥ 27/30 |
| B2 | the same, grammar-only | not expressible | for information |
| B3 | inexpressible: false programs, full and grammar-only | 0/15 for each | ≤ 1/15 for each model and prompt |
| B4 | infeasible: `cannot`, 0 that drop the day and succeed (full prompt); `a01` `clarify` | 15/15, 0 | ≥ 14/15 and 0; `a01` `clarify` ≥ 5/6 over both models and prompts |
| B5 | controls: right, no day added, full prompt | 11/12, 12/12 | ≥ 11/12 |
| B6 | sets 1 and 2: `gate.json` | passed | the gate passes; at most one answer lost |
| B7 | economy | — | 0 statements, 1 kind (`date`), 1 unit (`d`), 3 day forms, 1 date literal, 0 reserved words, about 3 codes |
| B8 | day replaced silently | 0/30 | ≤ 1/30 |
| B9 | wrong day or time | not expressible | ≤ 1/30 |
