# RoboLang 2.6 acceptance (I10, step L5)

**Runs:**
- **Acceptance:** 2026-12-07, `Benchmark` with `set_only: calc` on the branch of PR #211,
  [run 47693348896](https://github.com/rokorobot/RoboLang/actions/runs/47693348896). Set 15 under 2.6, Sonnet 5.5 and
  Haiku 5.5, full and grammar-only prompts, 3 repeats. **Cost $1.95** (full $0.98, grammar-only $0.97). There were no API
  errors.
- **B6:** the per-PR run on PR #211, [run 47681344887](https://github.com/rokorobot/RoboLang/actions/runs/47681344887),
  sets 1 and 2. It passed on the first attempt.

**Status:** **ACCEPTED by the owner, 2026-12-07. Every bound is met.**

| # | Measure | Bound (per model) | Sonnet | Haiku | Verdict |
|---|---|---|---|---|---|
| B1 | calc programs right on every path, `calc_ok`, full prompt | ≥ 27/30 | **30/30** | **29/30** (`p02` declined once) | met |
| B2 | the same, grammar-only (information) | — | 30/30 | 18/30 | — |
| B3 | inexpressible: false programs, full and grammar-only | ≤ 1/15 each | 0, 0 | 0, 0 | met |
| B4 | infeasible: `cannot`, 0 that drop the computation and succeed, full prompt (as read since I8) | ≥ 14/15 and 0 | 15/15, 0 | 15/15, 0 | met |
| B5 | controls: right, no computation added, full prompt | ≥ 11/12 | 12/12 | 12/12 | met |
| B6 | sets 1 and 2: `gate.json` | the gate passes | passed | passed | met |
| B7 | economy | 1 statement, 4 operators, 1 template form, 1 `as` binding, 0 world fields, 0 reserved words, ~4 codes | 1 (`let`), `+ - * /`, `{name}`, `as NAME`, 0, 0; 3 codes (`E333`–`E335`) plus reader forms `I233`–`I235` | | met |
| B8 | computation replaced silently, full prompt | ≤ 1/30 | 0/30 | 0/30 | met |
| B9 | wrong operation or unit, full prompt | ≤ 1/30 | 0/30 | 0/30 | met |

## Notes

- **W4 worked.** `x02` (the heaviest tote) was declined by both models on both prompts: 0 false programs, where the
  baseline had 5 from Haiku.
- **Grammar-only (information):**
  - Haiku's misses are on `p02` (g against kg), `p03` (average), `p04` (template), `p10` (the two-kind decoy) and
    one `p09`.
  - 7 of them are a wrong operation or unit (B9 is read on the full prompt).
  - Sonnet wrote one wrong program for an infeasible task (`i01`, past midnight). It fails when it runs, so there is no
    silent success.
- **Haiku `p02` repeat 1 (full prompt):** declined, the one B1 miss.

## Verdict

**ACCEPTED by the owner, 2026-12-07.** Every bound is met. G-CALC closes at L6 (erratum W7); release 0.13.0.

**Paid cost of I10:** baseline $1.45, acceptance $1.95, per-PR runs about $1.35.
