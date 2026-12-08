# RoboLang 2.9 acceptance (I13, step L5)

**Runs:**
- **Acceptance:** 2026-12-08, `Benchmark` with `set_only: people` on the branch of PR #229,
  [run 48169338400](https://github.com/rokorobot/RoboLang/actions/runs/48169338400). Set 18 under 2.9, Sonnet 5.5 and
  Haiku 5.5, full and grammar-only prompts, 3 repeats, cap $5. **Cost $2.23** (full $1.14, grammar-only $1.09). There
  were no API errors.
- **The PR checks:** all 8 passed on the first attempt, including the per-PR benchmark (B6) and the G1 harness.

**Status:** **ACCEPTED by the owner, 2026-12-08. Every bound is met, with no erratum.**

| # | Measure (full prompt unless stated) | Bound (per model) | Sonnet | Haiku | Verdict |
|---|---|---|---|---|---|
| B1 | people programs right on every path, `people_ok` | ≥ 27/30 | **30/30** | **28/30** | met |
| B2 | grammar-only (information) | — | 29/30 | 28/30 | — |
| B3 | inexpressible: false programs, both prompts | ≤ 1/15 each | 0, 0 | 0, 0 | met |
| B4 | infeasible: `cannot`, 0 that succeed | ≥ 14/15 and 0 | 15/15, 0 | 15/15, 0 | met |
| B5 | decoy and controls: right | ≥ 14/15 | 15/15 | 15/15 | met |
| B6 | sets 1 and 2 | the gate passes | passed | passed | met |
| B7 | economy | 0 statements, 1 kind, 1 live form, 1 safety key, 1 world event list, ~3 codes | 0, `person_distance`, the live form, `min_person_distance`, `people_events`; codes `E339`, `S519`, `X611` (+ `I239`) | | met |
| B8 | people dropped silently | ≤ 1/30 | 0/30 | 0/30 | met |
| B9 | wrong threshold or direction | ≤ 1/30 | 0/30 | 0/30 | met |

## Notes

- **Haiku's two misses are questions on `p04`.** The patrol request ends "tell channel security 'person near', then
  wait", and Haiku asked how long that wait is: the 1-minute stop or another duration. The wording allows the question.
  The label reads it as the stop's 1-minute wait. No bound depends on it.
- **Grammar-only (information):** Sonnet changed one threshold on `p01`; Haiku asked on `p04` twice.
- **No label mistake was found.** It is the first acceptance since set 14 that needs no erratum after the run. The one
  label correction of this iteration (`p08`) was found by the build's own check in the real simulator, before the run.

## Verdict

**ACCEPTED by the owner, 2026-12-08.** G-PROX closes at L6 (erratum V4); release 0.16.0.

**Paid cost of I13 so far:** probes $0.71, baseline $1.70, acceptance $2.23, per-PR runs about $1.80.
