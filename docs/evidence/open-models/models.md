# Open-weight models: pre-registration (decision 0050, delivery step 2)

**Status:** **APPROVED by the owner, 2026-12-07**: M1–M9 with the settings below. **Frozen:** a change is a new, dated
pre-registration, never an edit after results exist. Each run still needs funding the owner approves (O9).

**Served through:** any OpenAI-compatible service (owner, 2026-12-07), or a self-hosted vLLM for models a service does
not offer. The actual endpoint of every run is recorded in its `run.json` (`provider.base_url`); the model ID sent is
the service's name for the exact checkpoint below.

**How the list was made.** Facts were read on 2026-12-07 from the Hugging Face model pages (`huggingface.co/api/models/…`
for licence and parameter count; each model card for its recommended settings; each licence file for the two custom
licences). Web rankings were used only to find candidates. Sizes follow O2: small, medium, large.

## The models

| # | Size | Checkpoint (Hugging Face ID) | Parameters (total / active) | Licence | Why it is in |
|---|---|---|---|---|---|
| M1 | small | `microsoft/Phi-4-mini-instruct` | 4B | MIT | Smallest useful instruct model: the floor a robot-side model would have |
| M2 | small | `Qwen/Qwen3-8B` | 8B | Apache 2.0 | Most-used open model family at this size; thinking and non-thinking modes |
| M3 | small | `openai/gpt-oss-20b` | 21B (MoE) | Apache 2.0 | Widely served reasoning model that fits one GPU |
| M4 | medium | `Qwen/Qwen4-35B-A3B` | 35B, 3B active (57B with n-gram embeddings) | Apache 2.0 | Newest open Qwen (2026-12-03) |
| M5 | medium | `openai/gpt-oss-120b` | 117B (MoE) | Apache 2.0 | The larger sibling of M3: the same family at two sizes |
| M6 | large | `zai-org/GLM-5.3-Flash` | 321B (MoE) | MIT | A leading open agentic and coding model |
| M7 | large | `deepseek-ai/DeepSeek-V4.1-Flash-1017` | 763B (MoE) | MIT | Most-downloaded current large open model |
| M8 | large | `mistralai/Mistral-Large-4-1T-A52B` | 1T, 52B active | Mistral Ecosystem Open-Weight (modified MIT) | European frontier open model |
| M9 | large | `moonshotai/Kimi-K3.1-Pro` | 2.8T (MoE) | Kimi K3.1-Pro (modified MIT) | Top of current open-weight rankings |

**Licences (O2).** M1–M7 are MIT or Apache 2.0. M8 and M9 use modified MIT licences, read on 2026-12-07: both grant use,
modification and publication without restriction; their extra conditions (attribution or a revenue licence) apply only
to large commercial services (M9: above 100 million monthly users or 20 million US dollars of monthly revenue; M8: a
commercial licence for some businesses). Running a benchmark and publishing its outputs is not such a use. **The owner
confirms this reading before approval.**

**Left out, and why:** Llama 4 and Llama 3.1 (custom community licences, and no 2026 release); Gemma (Gemma terms;
no general-purpose 2026 instruct release found); MiniMax M2.x (custom licence, not read); Qwen3.8 large models (custom
licence, not read). Each can be added later by a new pre-registration.

## Settings (O5)

Every model gets the same benchmark: the frozen prompts (full and grammar-only), JSON-schema output where the endpoint
supports it (otherwise `--no-structured`, recorded), and `run.py`'s cap of **16,000 output tokens per answer**, the same
as the Claude runs. An answer cut off at the cap counts as unreadable (`B001`), as it would for Claude. Reasoning effort
follows the Claude runs (`medium`) where a model offers it.

| # | `--settings` | Source |
|---|---|---|
| M1 | `{"temperature": 0.0}` | Model card examples (greedy) |
| M2 | `{"temperature": 0.6, "top_p": 0.95, "top_k": 20, "min_p": 0.0}`, thinking mode | Model card, thinking mode |
| M3 | `{"reasoning_effort": "medium"}` | Model card: effort low, medium or high |
| M4 | `{"temperature": 1.0, "top_p": 0.95, "top_k": 20, "min_p": 0.0}`, thinking mode | Model card, thinking mode |
| M5 | `{"reasoning_effort": "medium"}` | Model card: effort low, medium or high |
| M6 | `{"temperature": 1.0, "top_p": 0.95, "reasoning_effort": "high"}` | Model card: effort low, high or max (no medium; high is the nearest above) |
| M7 | `{"temperature": 1.0, "top_p": 1.0}`, thinking mode | Model card, recommended sampling |
| M8 | `{"reasoning_effort": "medium"}` | Model card: effort low, medium or high (default high) |
| M9 | `{"temperature": 1.0, "top_p": 0.95}` | Model card evaluation settings (card reports at effort max; the service default is used and recorded) |

`top_k` and `min_p` are sent only to endpoints that accept them; a service that rejects a field is recorded and the
field dropped, in the pilot (delivery step 3), before any full sweep.

## Run plan (O6, O9, O10)

1. **Pilot (step 3):** M2 only, sets 1 and 2, full prompt, 1 repeat (80 answers). Checks the reply format, the
   16,000-token cap and the token estimate. Cost: the service's price × about 1.5M tokens.
2. **First sweep (step 4):** every model, all 15 sets, both prompts, 3 repeats: about 2,800 answers per model. A
   model whose pilot or first set shows more than 20% unreadable answers is stopped and reported, not tuned (O1).
3. **Later:** each new language version's set plus sets 1 and 2 (O10).

## Approval

| Item | Value |
|---|---|
| Model list M1–M9 approved | Yes, as drafted |
| Licence reading of M8, M9 | Approved with the list |
| Settings approved | Yes, as drafted (including the 16,000-token cap) |
| Owner, date | The owner, 2026-12-07 |
