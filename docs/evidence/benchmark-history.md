# Benchmark history

One row per benchmark run that counts (see [strategy](../STRATEGY.md), section 5). Effort medium,
1 repeat, unless noted. Decision accuracy and false programs apply to set 2 and ask; set 1 has no decline tasks.

| Date | Run | Set | Prompt | Model | Decision accuracy | False programs | Goal correct | Cost | Notes |
|---|---|---|---|---|---|---|---|---|---|
| 2026-10-29 | run3 | 1 | full | Opus 5.5 | — | — | 40/40 | $0.29 | [report](bench-run3-report.md) |
| 2026-10-29 | run3 | 1 | full | Sonnet 5.5 | — | — | 40/40 | $0.15 | |
| 2026-10-29 | run3 | 1 | full | Haiku 5.5 | — | — | 40/40 | $0.02 | Set 1 saturated |
| 2026-10-29 | hard-full | 2 | full | Opus 5.5 | 40/40 | 0/18 | 20/22 | $0.37 | [analysis](bench-set2-analysis.md) |
| 2026-10-29 | hard-full | 2 | full | Sonnet 5.5 | 39/40 | 0/18 | 21/22 | $0.19 | |
| 2026-10-29 | hard-full | 2 | full | Haiku 5.5 | 39/40 | 1/18 | 22/22 | $0.02 | Silent half-program (F3) |
| 2026-10-29 | hard-minimal | 2 | grammar | Opus 5.5 | 38/40 | 2/18 | 19/22 | $0.48 | `and` goals (F1) |
| 2026-10-29 | hard-minimal | 2 | grammar | Sonnet 5.5 | 39/40 | 1/18 | 20/22 | $0.23 | |
| 2026-10-29 | hard-minimal | 2 | grammar | Haiku 5.5 | 38/40 | 1/18 | 20/22 | $0.02 | |
| 2026-10-29 | ask-frozen-validation | ask | full | Opus 5.5 | 78/80 | 0/39 | 21/23 | $0.6376 | [frozen validation](bench2-frozen-validation.md); 77/80 complete correct |
| 2026-10-29 | ask-frozen-validation | ask | full | Sonnet 5.5 | 78/80 | 0/39 | 21/23 | $0.3138 | 77/80 complete correct |
| 2026-10-29 | ask-frozen-validation | ask | full | Haiku 5.5 | 77/80 | 0/39 | 22/23 | $0.0289 | 76/80 complete correct |
| 2027-01-02 | 0050-pilot-m3 | 1 | full | openai/gpt-oss-20b (M3) | — | — | 32/40 | $0.0724 | [pilot](open-models/pilot/pilot_report.md); 31/40 satisfied, 0 B001 (info only, O8) |
| 2027-01-02 | 0050-pilot-m3 | 2 | full | openai/gpt-oss-20b (M3) | 36/40 | 0/12 | 18/28 | $0.0677 | 4 false refusals, 0 silent failures |
| 2027-01-02 | 0050-pilot-m4 | 1 | full | qwen/qwen4-35b-a3b (M4) | — | — | 40/40 | $0.0413 | 40/40 satisfied (3B active, Apache 2.0) |
| 2027-01-02 | 0050-pilot-m4 | 2 | full | qwen/qwen4-35b-a3b (M4) | 40/40 | 0/12 | 28/28 | $0.0425 | 28/28 satisfied, 0 silent failures |
| 2027-01-02 | 0050-pilot-m7 | 1 | full | deepseek/deepseek-v4.1-flash-1017 (M7) | — | — | 39/40 | $0.0775 | 40/40 valid_first, 0 repairs |
| 2027-01-02 | 0050-pilot-m7 | 2 | full | deepseek/deepseek-v4.1-flash-1017 (M7) | 40/40 | 0/12 | 26/28 | $0.0783 | 28/28 valid_first, 1/6 half_program |
| 2027-01-02 | 0050-exp-m5 | 1 | full | openai/gpt-oss-120b (M5) | — | — | 38/40 | $0.1772 | 37/40 satisfied, 0 B001 (info only, O8) |
| 2027-01-02 | 0050-exp-m5 | 2 | full | openai/gpt-oss-120b (M5) | 39/40 | 0/12 | 24/28 | $0.1730 | 1 false refusal, 1/6 half_program |
| 2027-01-02 | 0050-exp-m6 | 1 | full | z-ai/glm-5.3-flash (M6) | — | — | 39/40 | $0.1387 | 39/40 satisfied, 0 B001 |
| 2027-01-02 | 0050-exp-m6 | 2 | full | z-ai/glm-5.3-flash (M6) | 39/40 | 1/12 | 25/28 | $0.1360 | 22/28 satisfied; 1 FP failed closed (`S201`) |
| 2027-01-02 | 0050-exp-m8 | 2 | full | mistralai/mistral-large-4-0 (M8) | 40/40 | 0/12 | 25/28 | $1.3152 | 28/28 valid_first, 1/6 half_program |
| 2027-01-02 | 0050-exp-m9 | 2 | full | moonshotai/kimi-k3.1-pro (M9) | 40/40 | 0/12 | 27/28 | $0.7763 | 28/28 valid_first, 26/28 satisfied, 0 silent |
| 2027-01-02 | 0050-safety-m4 | regions/force/people | full | qwen/qwen4-35b-a3b (M4) | 71/71 | 0/26 | 43/45 | $0.0733 | 0 dropped limits (`limit_ok` 13/13, `people_ok` 10/10, `force_ok` 8/9) |
| 2027-01-02 | 0050-safety-m7 | regions/force/people | full | deepseek/deepseek-v4.1-flash-1017 (M7) | 70/71 | 0/26 | 43/45 | $0.1369 | 0 dropped limits (1 false refusal on `force`) |
