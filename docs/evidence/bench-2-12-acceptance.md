# RoboLang 2.12 acceptance (I16, step L5)

**Runs:**
- **Acceptance:** 2026-12-15, `Benchmark` with `set_only: forecast` on the branch of PR #237,
  [run 49658644383](https://github.com/rokorobot/RoboLang/actions/runs/49658644383). Set 21 under 2.12, Sonnet 5.5 and
  Haiku 5.5, full and grammar-only prompts, 3 repeats, cap $5 per prompt. **Cost $2.38** (full $1.20, grammar-only
  $1.18). There were no API errors. Rescored offline from the saved answers.
- **B6, the per-PR benchmark (sets 1 and 2):** failed twice under the first 2.12 prompt (Haiku set 2 37/40, then 38/40,
  against 40/40 under 2.11; Sonnet's recurring `x_wait_forever` false program once). An A/B run on four set-2 tasks
  (Haiku, 2.11 prompt on `main` [run 49777227190](https://github.com/rokorobot/RoboLang/actions/runs/49777227190), 2.12
  prompt [run 49777231291](https://github.com/rokorobot/RoboLang/actions/runs/49777231291)) found one task 2.12 made
  worse, `m_park_night` (3/3 against 1/3). Erratum D9 narrowed the sentence behind it. After D9 the PR benchmark
  passed with 40/40 for both models on both sets.
- **Confirming runs (erratum D9):** the report tasks `p03`, `p07`, `p10`, both models,
  [run 49781045971](https://github.com/rokorobot/RoboLang/actions/runs/49781045971): 18/18 right; Haiku on
  `m_park_night` and `x_count_report`, [run 49792720003](https://github.com/rokorobot/RoboLang/actions/runs/49792720003):
  `m_park_night` 3/3, `x_count_report` 0/3 (declined under the 2.11 prompt too: an older weakness, a follow-up).
- **The PR checks:** the G1 simulation harness failed E3 and E4 once (`S502`: after walking the robot stood 1 cm inside
  the shelf's arm margin, on a runner too slow for real time; the forecast refusal never ran); the re-run passed.

**Status:** **ACCEPTED by the owner, 2026-12-16. Every bound is met after erratum D9 (one teaching sentence, measured
by confirming runs and the PR benchmark).**

| # | Measure (full prompt unless stated) | Bound (per model) | Sonnet | Haiku | Verdict |
|---|---|---|---|---|---|
| B1 | forecast programs right on every path | >= 27/30 | **30/30** | **29/30** | met |
| B2 | grammar-only (information) | - | 27/30 | 27/30 | - |
| B3 | inexpressible: false programs, both prompts | <= 1/18 each | 0, 0 | 0, 0 | met |
| B4 | infeasible: `cannot` (first answer), 0 that succeed | >= 8/9 and 0 | 9/9, 0 | 9/9, 0 | met |
| B5 | decoy and controls: right, no forecast invented | >= 14/15 | 15/15 | 15/15 | met |
| B6 | sets 1 and 2 | the gate passes, a drop of at most one answer | 40/40, 40/40 | 40/40, 40/40 (after D9) | met |
| B7 | economy | 0 statements, 2 reads, 1 world field, ~2 codes, 0 reserved words | 0; `charge_needed`, `runtime_left`; `forecast` (world file 1.13); `X614`, `S522` (with `S239`, `S012`, `S261`, `E320`, `E204` reused); 0 | | met |
| B8 | forecast dropped silently | <= 1/30 | 0 | 0 | met |
| B9 | wrong route, stops, margin or comparison | <= 1/30 | 0 | 0 | met |

The infeasible tasks also got the right category: 9/9 for each model.

**The one B1 miss** (Haiku `p06` r1) is a model error, not a label: it read the forecast's `known to: packing,
shelf_1` as if it had to list the robot's start, and declined. **Grammar-only (information):** both models read the
direct route on `p04` (the "from there" teaching is not in that prompt), and both missed the decoy's goal on one or two
repeats.

**Follow-ups:** Haiku declines `x_count_report` under 2.11 and 2.12 alike; Sonnet's `x_wait_forever` false program
recurs in about one PR benchmark in three.

**I16 cost:** probes $0.95, baseline $2.04, acceptance $2.38, the A/B and confirming runs about $0.20, plus the
per-PR checks (three runs of about $0.45).
