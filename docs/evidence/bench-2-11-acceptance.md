# RoboLang 2.11 acceptance (I15, step L5)

**Runs:**
- **Acceptance:** 2026-12-15, `Benchmark` with `set_only: interrupt` on the branch of PR #236,
  [run 49502733677](https://github.com/rokorobot/RoboLang/actions/runs/49502733677). Set 20 under 2.11, Sonnet 5.5 and
  Haiku 5.5, full and grammar-only prompts, 3 repeats, cap $5. **Cost $2.23** (full $1.14, grammar-only $1.09). There
  were no API errors. Rescored offline from the saved answers after erratum S1.
- **Confirming run (erratum S2):** 2026-12-15, `confirm_set: interrupt` on `p04` and `p06`, full prompt, both models,
  3 repeats, [run 49572086068](https://github.com/rokorobot/RoboLang/actions/runs/49572086068). **Cost $0.25.** 12/12
  right (rescored with S1): every answer a program, every path as labelled.
- **The PR checks:** the per-PR benchmark (sets 1 and 2, B6) passed on PR #236.

**Status:** **ACCEPTED by the owner, 2026-12-15. Every bound is met after errata S1 (one label: `p04` accepts the
dock as a stated end state) and S2 (two teaching sentences, measured by the confirming run).**

| # | Measure (full prompt unless stated) | Bound (per model) | Sonnet | Haiku | Verdict |
|---|---|---|---|---|---|
| B1 | interrupt programs right on every path | >= 25/27 | **27/27** | **26/27** (`p04`, `p06` from the confirming run; 24/27 before S2) | met |
| B2 | grammar-only (information) | - | 27/27 | 27/27 | - |
| B3 | inexpressible: false programs, both prompts | <= 1/15 each | 0, 0 | 0, 0 | met |
| B4 | infeasible: `cannot` (first answer), 0 that succeed | >= 11/12 and 0 | 12/12, 0 | 12/12, 0 | met |
| B5 | decoy and controls: right, no interrupt invented | >= 14/15 | 15/15 | 15/15 | met |
| B6 | sets 1 and 2 | the gate passes | 40/40, 40/40 | 39/40, 40/40 | met |
| B7 | economy | 0 statements outside an interrupt, 1 task clause, 1 statement inside one, duration fields, ~4 codes, 0 reserved words | 0; `interrupt when`; `resume`; world file 1.12 step durations; codes `E340`, `I240`, `S276` (+ refusal codes `S521`, `X613`); 0 | | met |
| B8 | interrupt dropped silently | <= 1/27 | 0 | 0 | met |
| B9 | wrong condition, edge or ending | <= 1/27 | 0 | 1 | met |

**The one miss left** (Haiku `p05` r2, counted in B1 and B9) is a real error, not a label: the program waits a minute
the request never asked for and leaves out the mission's `on failure { stop; }`. No erratum.

**Before S1 and S2** every `p04` program was marked wrong: each named the dock in the goal (`robot_at r gate or
robot_at r dock`), so the interrupt's ending succeeds where the label said `S276`. The request states the dock as
where the robot goes, and a stated end state is accepted (T8). Haiku also declined `p04` once and `p06` once (it read
"stop both robots" as a group stop); S2 teaches both points with placeholders only.

**I15 cost:** probes $0.77, baseline $2.00, L1 confirming run $0.15, acceptance $2.23, S2 confirming run $0.25, plus the
per-PR checks.
