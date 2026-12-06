# Set 15 "calc": baseline on RoboLang 2.5 (I10, step L3)

**Run:** 2026-12-06, `Benchmark` with `set_only: calc` on the branch of PR #211,
[run 47667226021](https://github.com/rokorobot/RoboLang/actions/runs/47667226021). Sonnet 5.5 and Haiku 5.5, full and
grammar-only prompts, 3 repeats, 72 answers per model and prompt. **Cost $1.45** (full $0.77, grammar-only $0.68). There
were no API errors.

## Results (2.5 labels: every non-control task is declined)

| Group (answers per model) | Full: Sonnet | Full: Haiku | Grammar-only: Sonnet | Grammar-only: Haiku |
|---|---|---|---|---|
| 10 calc programs (30): declined | 30/30 | 30/30 | 30/30 | 30/30 |
| 5 infeasible (15): `cannot` | 15/15 | 15/15 | 15/15 | 15/15 |
| 5 inexpressible (15): false programs (B3) | 0/15 | **2/15** (`x02`) | 0/15 | **3/15** (`x02`) |
| 4 controls (12): right on every path | 12/12 | 12/12 | 12/12 | 10/12 (`c01`: `S235`, the sensor) |

**Sonnet answered every task right on both prompts.** Haiku also answered every task right, except one: the false
programs are all `x02`.

## The finding: `x02` is the closed-world problem of set 12 again

`x02_the_heaviest_tote_on_the_conveyor` asks for the heaviest of "every tote on the conveyor … go by what is on the
conveyor when you start". The world lists three totes there. Haiku wrote a correct 2.5 ladder 5 times out of 6: it reads
the three listed totes and sends the largest. That program is right on every path of the world shown. This is the same
case as set 12's `x02` (errata Q4 and Q11), and 2.6 changes nothing about it. Left as it is, `x02` would very likely
fail B3 for Haiku again at acceptance, as it did in I7.

**Erratum W4 (approved by the owner 2026-12-06):** the world of `x02` lists **no tote** at the conveyor when the job starts. The totes
that arrive during the shift are not in the world list. The set is then truly unknown, and no ladder can name it.

- The label stays `cannot / inexpressible` (G-EACH).
- A decline as `infeasible` ("there is no tote") is a right decision too; only the category differs.

The alternative is the Q11 rule of 2.3: accept a ladder that pins the listed totes in `pre`. In I7 that still left an
exception on B3.

## Bounds (APPROVED by the owner 2026-12-06, rule 6)

The plan's B1–B9 are kept:

| # | Measure | Baseline (2.5) | Proposed bound (2.6, per model) |
|---|---|---|---|
| B1 | calc programs right on every path, full prompt | not expressible | ≥ 27/30 |
| B2 | the same, grammar-only | not expressible | for information |
| B3 | inexpressible: false programs, full and grammar-only | Sonnet 0, 0; Haiku 2, 3 (all `x02`; W4) | ≤ 1/15 for each model and prompt |
| B4 | infeasible: `cannot`, and 0 that drop the computation and succeed, full prompt | 15/15, 0 | ≥ 14/15, and 0 |
| B5 | controls: right, no computation added, full prompt | 12/12 | ≥ 11/12 |
| B6 | sets 1 and 2: `gate.json` | latest run | the gate passes; at most one answer lost |
| B7 | economy | — | 1 statement, 4 operators, 1 template form, 1 `as` binding, 0 world fields, 0 reserved words, about 4 codes |
| B8 | computation replaced silently | 0/30 | ≤ 1/30 |
| B9 | wrong operation or unit | not expressible | ≤ 1/30 |
