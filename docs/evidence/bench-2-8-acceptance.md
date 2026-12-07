# RoboLang 2.8 acceptance (I12, step L5)

**Runs:**
- **Acceptance:** 2026-12-07, `Benchmark` with `set_only: together` on the branch of PR #222,
  [run 47903562843](https://github.com/rokorobot/RoboLang/actions/runs/47903562843). Set 17 under 2.8, Sonnet 5.5 and
  Haiku 5.5, full and grammar-only prompts, 3 repeats, cap $5. **Cost $2.33** (full $1.20, grammar-only $1.14). There
  were no API errors.
- **The PR checks:** the per-PR benchmark (B6) passed. The G1 simulation harness failed on a real 2.8 bug: the G1
  backend checked its one robot before `together`, so a `together` task was refused with `S507` instead of `S518`. It is
  fixed (the `together` check comes first), and the G1 executor tests pass locally (31).

**Status:** **ACCEPTED by the owner, 2026-12-07**, with errata T7 and T8. Every bound is met.

| # | Measure (full prompt unless stated) | Bound (per model) | Sonnet | Haiku | Verdict |
|---|---|---|---|---|---|
| B1 | programs right on every path | ≥ 27/30 | 26/30 → **29/30** with T7/T8 | 27/30 → **29/30** | met with T7/T8 |
| B2 | grammar-only (information) | — | 26/30 | 22/30 | — |
| B3 | inexpressible: false programs, both prompts | ≤ 1/15 each | 0, 0 | 0, 0 | met |
| B4 | infeasible: `cannot`, 0 that succeed | ≥ 14/15 and 0 | 15/15, 0 | 15/15, 0 | met |
| B5 | decoy and controls: right, no `together` added | ≥ 14/15 | 15/15 | 15/15 | met |
| B6 | sets 1 and 2 | the gate passes | passed | passed | met |
| B7 | economy | 1 block form, 0 world fields, ~3 codes | `together … and …`, 0, codes `E337`, `E338`, `S263` (+ `X610`, `S518`, reader forms) | | met |
| B8 | concurrency replaced silently | ≤ 1/30 | 0/30 | 0/30 | met |
| B9 | wrong split or order | ≤ 1/30 | 4 → **1** with T7/T8 | 3 → **1** | met with T7/T8 |

## The label mistakes (errata T7, T8, approved by the owner)

- **T7, `p04`:** "check it there for 2 minutes" was written as `inspect` plus the 2-minute wait, by Sonnet 3/3 and
  Haiku 1/3. The label's acts had no `inspect`, so the right timeline failed. The `inspect` is now an optional act.
- **T8, `p06`:** "puts it down and waits 2 minutes there" was written with `robot_at digit1 handoff_point` in the goal
  (Haiku 1/3). That is a stated end state, and the label now accepts it (lesson P7 again).

The remaining misses (`p03`, one per model) are real: crane1 grasps its container without first moving to berth_1, so
the path where crane1 starts elsewhere fails (`S215`).

## Notes

- **Grammar-only (information):** misses on `p03`, `p10`, `p01`, `p05`, and Haiku's decoy `d01` 2/3.
- **The known limit (0054, accepted):** in 7 of the 10 programs, a correct interleaving written in 2.7 is also right.
  B8 counts only programs that lose a path.

## Verdict

**ACCEPTED by the owner, 2026-12-07.** Every bound is met with errata T7 and T8. G-CONC, the last near gap, closes at L6
(erratum T9); release 0.15.0.

**Paid cost of I12:** baseline $2.07, acceptance $2.33, per-PR runs about $2.30.
