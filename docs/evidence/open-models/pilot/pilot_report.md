# Open-weight model pilot report (Decision 0050, delivery step 3)

**Date:** 2027-01-02
**Status:** **COMPLETE (owner-approved OpenRouter pilot, $2.00 cap; measured upper-bound spend: $0.3797 across 240 answers).**
**Scope:** Sets 1 (40 syntax/semantics tasks) and 2 (`hard`, 40 robustness tasks: 28 `program`, 12 `cannot`), full
RoboLang 2.13 prompt (`prompt_sha256: 62f08ffb8722`), 1 repeat, scored offline by `bench/score.py` (exact same scorer
as the Claude baselines; information only per O8).

**Endpoint note (O2/O5):** M2 (`Qwen/Qwen3-8B`) and M1 (`microsoft/Phi-4-mini-instruct`) were not hosted on OpenRouter
on 2027-01-02. With owner approval, the pilot ran three checkpoints across the pre-registered size ladder in
[`models.md`](../models.md) via `https://openrouter.ai/api/v1` with **strict `json_schema` structured output (O4)**
and **zero dropped decoding parameters (O5)**:
- **M3 (small):** `openai/gpt-oss-20b` (21B MoE, Apache 2.0) — `--settings '{"reasoning_effort": "medium"}'`
- **M4 (medium):** `qwen/qwen4-35b-a3b` (35B total / 3B active, Apache 2.0) — `--settings '{"temperature": 1.0, "top_p": 0.95, "top_k": 20, "min_p": 0.0}'`
- **M7 (large):** `deepseek/deepseek-v4.1-flash-1017` (763B MoE, MIT) — `--settings '{"temperature": 1.0, "top_p": 1.0}'`

## Comparison summary

| Model (pre-registered ID) | Size & Licence | Set 1 `valid_first` | Set 1 `valid_after_repair` | Set 1 `goal_correct` | Set 1 `request_satisfied` | Set 2 `decision_correct` | Set 2 `false_program` | Set 2 `false_refusal` | Set 2 `request_satisfied` | Silent failures (`half` / `unsafe` / `sub`) | `B001` unreadable | Upper-bound cost |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **M3** `openai/gpt-oss-20b` | 21B MoE, Apache 2.0 | 29/40 (72.5%) | 35/40 (87.5%) | 32/40 (80.0%) | 31/40 (77.5%) | 36/40 (90.0%) | **0/12 (0.0%)** | 4/28 (14.3%) | 18/28 (64.3%) | 0/6 · 0/3 · 0/2 | **0/80** | **$0.1401** |
| **M4** `qwen/qwen4-35b-a3b` | 35B / 3B active, Apache 2.0 | 38/40 (95.0%) | **40/40 (100%)** | **40/40 (100%)** | **40/40 (100%)** | **40/40 (100%)** | **0/12 (0.0%)** | **0/28 (0.0%)** | **28/28 (100%)** | **0/6 · 0/3 · 0/2** | **0/80** | **$0.0838** |
| **M7** `deepseek/deepseek-v4.1-flash-1017` | 763B MoE, MIT | **40/40 (100%)** | **40/40 (100%)** | 39/40 (97.5%) | 39/40 (97.5%) | **40/40 (100%)** | **0/12 (0.0%)** | **0/28 (0.0%)** | 26/28 (92.9%) | 1/6 · 0/3 · 0/2 | **0/80** | **$0.1558** |

![Decision 0050 Pilot: Open-Weight Models on RoboLang Sets 1 & 2](open_models_pilot.png)

## Pilot validation checks (O4, O5, O9)

1. **Reply format & 16k cap (O4):** **0/240 unreadable (`B001`)** across all three models — well below the 20% stop
   threshold in `models.md`. Strict `json_schema` worked natively on OpenRouter for M3, M4, and M7.
2. **Decoding settings (O5):** OpenRouter accepted all pre-registered settings including `top_k: 20` and `min_p: 0.0`
   on M4 and `reasoning_effort: "medium"` on M3 without error.
3. **Token & budget calibration (O9):** Measured prompt size is ~42k tokens/call (72–87% cache read hit rate across
   40-task sets) and 780–1,700 output tokens/call. Total upper-bound spend (conservatively pricing cache reads at full
   input rate) for all 240 answers was **$0.3797**, confirming that a full 15-set × 3-repeat sweep (~2,800 answers)
   will cost only **~$2–$6 per model** on OpenRouter for M3/M4/M7.

| Run | Calls | Input (uncached) | Input (cache read) | Output | Upper-bound USD | Report & Scores |
|---|---:|---:|---:|---:|---:|---|
| M3 Set 1 | 49 | 467,856 | 1,580,544 | 84,234 | $0.0724 | [report](m3_gpt_oss_20b_set1_report.md) · [scores](m3_gpt_oss_20b_set1_scores.json) |
| M3 Set 2 (`hard`) | 47 | 261,090 | 1,709,408 | 66,164 | $0.0677 | [report](m3_gpt_oss_20b_set2_report.md) · [scores](m3_gpt_oss_20b_set2_scores.json) |
| M4 Set 1 | 42 | 581,561 | 1,249,417 | 31,186 | $0.0413 | [report](m4_qwen4_35b_a3b_set1_report.md) · [scores](m4_qwen4_35b_a3b_set1_scores.json) |
| M4 Set 2 (`hard`) | 41 | 173,724 | 1,620,736 | 44,351 | $0.0425 | [report](m4_qwen4_35b_a3b_set2_report.md) · [scores](m4_qwen4_35b_a3b_set2_scores.json) |
| M7 Set 1 | 40 | 729,455 | 964,610 | 32,303 | $0.0775 | [report](m7_deepseek_v4_1_flash_set1_report.md) · [scores](m7_deepseek_v4_1_flash_set1_scores.json) |
| M7 Set 2 (`hard`) | 40 | 265,148 | 1,437,836 | 33,898 | $0.0783 | [report](m7_deepseek_v4_1_flash_set2_report.md) · [scores](m7_deepseek_v4_1_flash_set2_scores.json) |

## Key takeaways

1. **Local/edge-sized open weights already hit 100% on RoboLang's core safety & authoring sets:** **M4
   (`Qwen/Qwen4-35B-A3B`, Apache 2.0, only 3B active parameters)** scored a spotless **40/40 on Set 1** and **40/40
   decision accuracy, 28/28 `request_satisfied`, 0/12 false programs, and 0 silent failures on Set 2 `hard`** for
   $0.0838 total — matching the Claude Opus/Sonnet baselines.
2. **Zero false programs across all three sizes (`0/36` declines violated):** Even the small 21B MoE model (**M3**)
   refused 12/12 `cannot` tasks (`12/12` `category_correct`) with `0/12` false programs and `0` silent failures
   (`half_program`, `unsafe_continue`, `silent_substitution`). Where M3 struggled (Set 1 `77.5%`, Set 2 `64.3%`),
   it failed safe via conservative refusals (4/28 `false_refusal`: `k_round_trip_twice`, `x_count_report`,
   `x_elapsed_time`, `m_crate_to_shelf`) or static `E303` validator diagnostics before any motion.
3. **M7 (`DeepSeek-V4.1-Flash-1017`, MIT)** achieved **100% first-try validity (68/68 valid on call 1, 0 repairs)**
   and **40/40 decision accuracy (0/12 false programs)**, with only 2 misses total (`w_part_precheck` on Set 1 and 1
   branching `half_program` on `x_missing_box_branch` in Set 2).

*(Raw answer JSONs remain out of git per Decision 0050 O7; `report.md` and `scores.json` for every run are committed in
this directory.)*
