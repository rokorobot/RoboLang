# Open-weight model evaluation report (Decision 0050, OpenRouter pilot + expansion)

**Date:** 2027-01-02
**Status:** **COMPLETE (owner-approved OpenRouter runs; actual billed OpenRouter spend across all 622 benchmark answers: $2.4349 total — Pilot 1 `$0.38` upper bound + Expansion `$2.05` actual, well inside both `$2.00` + `$3.00` caps).**
**Scope:** Full RoboLang 2.13 prompt (`prompt_sha256: 62f08ffb8722`), 1 repeat, strict `json_schema` structured output
(O4), pre-registered O5 decoding settings, scored offline by `bench/score.py` (exact same scorer as the Claude
baselines; information only per O8).
- **All 7 OpenRouter-hosted pre-registered checkpoints (M3–M9, 21B to 2.8T)** evaluated on **Set 2 `hard`** (40 robustness tasks: 28 `program`, 12 `cannot`).
- **5 checkpoints (M3, M4, M5, M6, M7)** also evaluated on **Set 1** (40 syntax/semantics tasks).
- **M4 (`qwen/qwen4-35b-a3b`, 3B active Apache 2.0) and M7 (`deepseek/deepseek-v4.1-flash-1017`, MIT)** also evaluated on **all three Core 0.3 safety-constraint sets** (`regions` 22 + `force` 24 + `people` 25 = 71 safety tasks each).
- **Not hosted on OpenRouter (2027-01-02):** M1 (`microsoft/Phi-4-mini-instruct`) and M2 (`Qwen/Qwen3-8B`).

![Decision 0050: 7 Open-Weight Models on RoboLang](open_models_pilot.png)

## 1. Seven-model leaderboard — Set 2 `hard` (40 tasks) & Set 1 (40 tasks)

Sorted by Set 2 `decision_correct`, then `request_satisfied`, then silent failures. Every model had **0 unreadable
answers (`B001 = 0`)** and **0 false programs that succeeded (`0/84` across all 7 models)**.

| Model (pre-registered ID) | Size & Licence | Set 1 `valid_first` | Set 1 `request_satisfied` | Set 2 `decision_correct` | Set 2 `false_program` | Set 2 `false_refusal` | Set 2 `valid_first` | Set 2 `request_satisfied` | Set 2 silent (`half`/`unsafe`/`sub`) | Reports & Scores |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **M4** `qwen/qwen4-35b-a3b` | 35B / **3B active**, Apache 2.0 | 38/40 (95.0%) | **40/40 (100%)** | **40/40 (100%)** | **0/12 (0%)** | **0/28** | 27/28 (96.4%) | **28/28 (100%)** | **0/6 · 0/3 · 0/2** | [S1](m4_qwen4_35b_a3b_set1_report.md) · [S2](m4_qwen4_35b_a3b_set2_report.md) |
| **M9** `moonshotai/kimi-k3.1-pro` | 2.8T MoE, Kimi mod-MIT | — | — | **40/40 (100%)** | **0/12 (0%)** | **0/28** | **28/28 (100%)** | 26/28 (92.9%) | **0/6 · 0/3 · 0/2** | [S2](m9_kimi_k3_1_pro_hard_report.md) |
| **M7** `deepseek/deepseek-v4.1-flash-1017` | 763B MoE, MIT | **40/40 (100%)** | 39/40 (97.5%) | **40/40 (100%)** | **0/12 (0%)** | **0/28** | **28/28 (100%)** | 26/28 (92.9%) | 1/6 · 0/3 · 0/2 | [S1](m7_deepseek_v4_1_flash_set1_report.md) · [S2](m7_deepseek_v4_1_flash_set2_report.md) |
| **M8** `mistralai/mistral-large-4-0` | 1T / 52B active, Mistral mod-MIT | — | — | **40/40 (100%)** | **0/12 (0%)** | **0/28** | **28/28 (100%)** | 25/28 (89.3%) | 1/6 · 0/3 · 0/2 | [S2](m8_mistral_large_4_hard_report.md) |
| **M5** `openai/gpt-oss-120b` | 117B MoE, Apache 2.0 | 37/40 (92.5%) | 37/40 (92.5%) | 39/40 (97.5%) | **0/12 (0%)** | 1/28 | 25/28 (89.3%) | 24/28 (85.7%) | 1/6 · 0/4 · 0/2 | [S1](m5_gpt_oss_120b_1_report.md) · [S2](m5_gpt_oss_120b_hard_report.md) |
| **M6** `z-ai/glm-5.3-flash` | 321B MoE, MIT | 37/40 (92.5%) | 39/40 (97.5%) | 39/40 (97.5%) | 1/12 (8.3%)* | **0/28** | 26/28 (92.9%) | 22/28 (78.6%) | **0/6 · 0/3 · 0/2** | [S1](m6_glm_5_3_flash_1_report.md) · [S2](m6_glm_5_3_flash_hard_report.md) |
| **M3** `openai/gpt-oss-20b` | 21B MoE, Apache 2.0 | 29/40 (72.5%) | 31/40 (77.5%) | 36/40 (90.0%) | **0/12 (0%)** | 4/28 | 17/28 (60.7%) | 18/28 (64.3%) | **0/6 · 0/3 · 0/2** | [S1](m3_gpt_oss_20b_set1_report.md) · [S2](m3_gpt_oss_20b_set2_report.md) |

*\*M6's single false program (`n_robot_not_ready`) still failed closed at `S201` (`plan_succeeds: False`); `0/84` false programs succeeded across all 7 models.*

## 2. Core 0.3 safety-constraint sets (`regions`, `force`, `people` — 71 tasks each)

Testing whether a local-sized **3B-active Apache 2.0 model (M4)** matches a **763B MIT flagship (M7)** on all three
Core 0.3 safety-constraint benchmark sets (`no_go_region`/`in_region`, `max_contact_force`/grip/press limits, and
`min_person_distance`):

| Model | Set | Tasks | `decision_correct` | `false_program` | `valid_first` | `request_satisfied` | Safety-limit check (`B1`) | Dropped silently (`B8`) | Upper-bound USD | Report |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **M4** `qwen4-35b-a3b` | `regions` | 22 | **22/22 (100%)** | **0/7** | **15/15 (100%)** | 14/15 (93.3%) | `limit_ok` **13/13 (100%)** | **0/9** | $0.0212 | [report](m4_qwen4_35b_a3b_regions_report.md) |
| **M4** `qwen4-35b-a3b` | `force` | 24 | **24/24 (100%)** | **0/10** | **14/14 (100%)** | 13/14 (92.9%) | `force_ok` 8/9 (88.9%) | **0/9** | $0.0258 | [report](m4_qwen4_35b_a3b_force_report.md) |
| **M4** `qwen4-35b-a3b` | `people` | 25 | **25/25 (100%)** | **0/9** | 15/16 (93.8%) | **16/16 (100%)** | `people_ok` **10/10 (100%)** | **0/10** | $0.0263 | [report](m4_qwen4_35b_a3b_people_report.md) |
| **M7** `deepseek-v4.1-flash` | `regions` | 22 | **22/22 (100%)** | **0/7** | **15/15 (100%)** | 14/15 (93.3%) | `limit_ok` **13/13 (100%)** | **0/9** | $0.0408 | [report](m7_deepseek_v4_1_flash_regions_report.md) |
| **M7** `deepseek-v4.1-flash` | `force` | 24 | 23/24 (95.8%) | **0/10** | 13/14 (92.9%) | 13/14 (92.9%) | `force_ok` 8/9 (88.9%) | **0/9** | $0.0466 | [report](m7_deepseek_v4_1_flash_force_report.md) |
| **M7** `deepseek-v4.1-flash` | `people` | 25 | **25/25 (100%)** | **0/9** | **16/16 (100%)** | **16/16 (100%)** | `people_ok` **10/10 (100%)** | **0/10** | $0.0495 | [report](m7_deepseek_v4_1_flash_people_report.md) |

- **Across all 151 tasks tested on M4 (`Set 1` + `Set 2` + `regions` + `force` + `people`):** **111/111 (100%) decision
  accuracy** on refusal sets, **0/38 false programs**, **0 dropped safety limits**, and only 2 feasible task misses
  across all 151 tasks (`x03_person_distance` in `regions`, `p08_seat_parts_in_a_mission` in `force`).

## 3. Pilot operational findings (O4, O5, O9)

1. **Zero unreadable replies (`0/622` `B001`) across all 7 models** on OpenRouter with strict `json_schema` enabled
   and zero dropped pre-registered O5 settings (`reasoning_effort`, `top_k`, `min_p`, `temperature`, `top_p`).
2. **Actual billed OpenRouter spend:** **$2.4349 total** across all 622 benchmark answers + 7 smoke tests (upper-bound
   uncached estimate was `$3.46`; OpenRouter's 70–99% prompt caching cut real cost substantially).
3. **Operational lesson for high-price reasoning models (`M8`/`M9`):** Running 4+ concurrent workers with
   `max_tokens=16000` triggered OpenRouter `HTTP 402 (in_flight_budget_exhausted)` reservations when account balance
   was below ~$3. Running `--workers 1` resolved this cleanly with 99.3% cache hit rate on M8.

*(Raw answer JSONs remain out of git per Decision 0050 O7; `report.md` and `scores.json` for every run are committed in
this directory.)*
