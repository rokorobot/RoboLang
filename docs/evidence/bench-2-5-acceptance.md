# RoboLang 2.5 acceptance (I9, step L5)

**Runs:**
- **Acceptance:** 2026-11-30, `Benchmark` with `set_only: triggers` on the branch of PR #202,
  [run 46439674440](https://github.com/rokorobot/RoboLang/actions/runs/46439674440). Set 14 under 2.5, Sonnet 5.5 and
  Haiku 5.5, full and grammar-only prompts, 3 repeats. **Cost $1.50** (full $0.85, grammar-only $0.65).
- **B6:** the per-PR run on PR #202, [run 46316309797](https://github.com/rokorobot/RoboLang/actions/runs/46316309797).
  The first attempt failed on set 2 (Haiku 37/40: three `clarify` answers on `m_bring_to_arm2`, `m_same_shelf` and
  `m_pass_p1`, the tasks that flipped in I8 too). The rerun passed.

**Incomplete:** the API key ran out of credit during the grammar-only half (`400: credit balance is too low`):
- Haiku: 71 of 72 grammar-only answers failed;
- Sonnet: 16 failed.

The full-prompt half is complete (72 answers per model, no errors).

**Status:** **ACCEPTED, 2026-12-06: every bound is met**, as the owner's plan of 2026-11-30 set out (B3 measured in full by the confirming run below).

| # | Measure | Bound (per model) | Sonnet | Haiku | Verdict |
|---|---|---|---|---|---|
| B1 | trigger programs right on every path, `trigger_ok`, full prompt | ≥ 27/30 | **30/30** | **30/30** | met |
| B2 | the same, grammar-only (information) | — | 25/30 answered (`p03` declined 3/3, `p09` 2 lost to the API) | not measured | — |
| B3 | inexpressible: false programs, full / grammar-only | ≤ 1/15 each | 0/15 / 0 of the answers given | 0/15 / **not measured** | met (confirming run: 0/15 for each) |
| B4 | infeasible: `cannot`, 0 that drop the trigger and succeed, full prompt | ≥ 14/15 and 0 | 15/15, 0 | 15/15, 0 | met |
| B5 | controls: right, no trigger added, full prompt | ≥ 11/12 | 12/12 | 12/12 | met |
| B6 | sets 1 and 2: `gate.json` | the gate passes | passed on the rerun | passed on the rerun | met |
| B7 | economy | 0 statements, 1 clause with 2 forms, 0 world fields, ~3 codes | 0, 1 clause (`every` / `on`), 0 fields, 2 codes (`E332`, `S403`) | | met |
| B8 | trigger replaced silently | ≤ 1/30 | 0/30 | 0/30 | met |
| B9 | schedule changed | ≤ 1/30 | 0/30 | 0/30 | met |

**On the full prompt, every answer of both models was right.** This is the first acceptance with no miss at all.

## Confirming run (2026-12-06): B3 on the grammar-only prompt

[Run 47641345265](https://github.com/rokorobot/RoboLang/actions/runs/47641345265): the five inexpressible tasks `x01`–`x05`
on the grammar-only prompt, both models, 3 repeats, **$0.17**. Every answer was a decline: **0/15 false programs for
each model**. B3 is met on both prompts.

## Verdict

**ACCEPTED, 2026-12-06.** Every bound is met; on the full prompt, every answer of both models was right. G-TRIGGER
closes at L6 (erratum V11); release 0.12.0.

**Paid cost of I9:** baseline $1.38, acceptance $1.50, confirming $0.17, per-PR runs about $1.40.
