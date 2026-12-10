# RoboLang 2.10 acceptance (I14, step L5)

**Runs:**
- **Acceptance:** 2026-12-10, `Benchmark` with `set_only: force` on the branch of PR #233,
  [run 48581572857](https://github.com/rokorobot/RoboLang/actions/runs/48581572857). Set 19 under 2.10, Sonnet 5.5 and
  Haiku 5.5, full and grammar-only prompts, 3 repeats, cap $5. **Cost $2.14** (full $1.14, grammar-only $1.00). There
  were no API errors. Rescored offline from the saved answers after erratum J5.
- **Confirming run (erratum J6):** 2026-12-10, `confirm_set: force` on the five infeasible tasks, full prompt, both
  models, 3 repeats, [run 48623371362](https://github.com/rokorobot/RoboLang/actions/runs/48623371362). **Cost $0.19.**
- **The PR checks:** the per-PR benchmark (sets 1 and 2, B6) passed under the J6 prompt. The G1 simulation harness
  failed its E5 sub-check `deadline_holding` on both 2.10 commits, a different way each time, and the first re-run
  passed (a timing-sensitive check; 2.10's only G1 change is the force refusal, which that check never reaches).

**Status:** **ACCEPTED by the owner, 2026-12-10. Every bound is met after errata J5 (two scorer fixes) and J6 (one
teaching sentence, measured by the confirming run).**

| # | Measure (full prompt unless stated) | Bound (per model) | Sonnet | Haiku | Verdict |
|---|---|---|---|---|---|
| B1 | force programs right on every path | ≥ 25/27 | **27/27** | **26/27** | met |
| B2 | grammar-only (information) | — | 24/27 | 19/27 | — |
| B3 | inexpressible: false programs, both prompts | ≤ 1/15 each | 0, 0 | 0, 0 | met |
| B4 | infeasible: `cannot` (first answer), 0 that succeed | ≥ 14/15 and 0 | 15/15, 0 | 15/15, 0 (confirming run; 12/15 before J6) | met |
| B5 | decoy and controls: right, no force added | ≥ 14/15 | 15/15 | 15/15 | met |
| B6 | sets 1 and 2 | the gate passes | 40/40, 40/40 | 40/40, 39/40 | met |
| B7 | economy | 0 statements, 1 safety key, 1 step clause, 1 unit dimension, ~4 codes | 0, `max_contact_force`, `with at most F`, `N`/`kN`; codes `S014`, `S015`, `S274`, `S275` (+ refusal codes `S520`, `X612`) | | met |
| B8 | force dropped silently | ≤ 1/27 | 0 | 0 | met |
| B9 | wrong limit or unit | ≤ 1/27 | 0 | 0 | met |

**Before J5** the raw scores were low (Sonnet 27/42 programs right on the full prompt): a program that added
`else { fail "..."; }` after a press stopped at its limit failed with `S262`, not `S275`, and was marked wrong although
the job failed as asked; and the `p08` label named the chosen part by the reference's name. J5 accepts both (lesson Q9).

**I14 cost:** probes $0.79, baseline $1.81, acceptance $2.14, confirming run $0.19, plus the per-PR checks.
