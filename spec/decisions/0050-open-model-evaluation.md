# Decision record 0050: Evaluating open-weight models on the authoring benchmark

**Date:** 2026-11-29
**Status:** **APPROVED by the owner, 2026-11-30**: the recommended option for O1–O10. Delivery steps follow section 4;
the model list (step 2) and every paid run still need the owner. (0049 is claimed by two open proposals, #191 and
#202; this record takes the next free number.)
**Applies to (when decided):** `bench/run.py` and `bench/lib.py` (a second provider), `bench/README.md`, a new
`docs/evidence/open-models/` and the benchmark history; not the language, the reference, the prompts or the scorer.
**Evidence:** every benchmark run so far, from set 1 (0024) to set 13 (0048), used Claude models only
(`bench/run.py`, `DEFAULT_MODELS`). Nothing is known about how open-weight models write RoboLang, and in particular how
often they produce the silent failures the benchmark exists to count (`half_program`, `unsafe_continue`,
`silent_substitution`). The README names open-model evaluation as the next step (#207), and it is the stated purpose of
a compute-grant application.

## 1. The question

Which open-weight models can write robot tasks in RoboLang **safely**: right when the request can be done, and
declining when it cannot, without programs that look right and do less than asked? The answer is useful to anyone who
would put an open model in front of a robot, which is why it is published in full.

## 2. Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| O1 | Scope | Measure only. The same 468 tasks in 15 sets, the frozen prompts (full and grammar-only), the same scorer and labels. No language, prompt or label change is made for open models | Tune prompts per model: results would no longer compare with the Claude runs |
| O2 | Which models | **6 to 10 open-weight models** across sizes (small, medium, large), each with a licence that allows publishing its outputs. The list, exact versions and quantisation are **pre-registered** in `docs/evidence/open-models/models.md` before the first run; a model added later is a new pre-registration | Pick models after seeing early scores: invites choosing flattering results |
| O3 | How they are served | Any **OpenAI-compatible chat endpoint** (a hosted inference service, or vLLM on rented GPUs). `bench/run.py` gains a second provider that calls it with the Python standard library (`urllib`): **no new dependency** | Add the `openai` package to `bench/requirements.txt`: a dependency needs the owner's approval and buys nothing here |
| O4 | Answer format | The same JSON reply contract. Where an endpoint supports structured output, use it; otherwise the same parser reads the reply and an unreadable one is `B001`, as today. One repair round, as today | A looser parser for open models: hides a real weakness |
| O5 | Decoding | One setting per model, from its model card (temperature, maximum tokens, reasoning mode), recorded in `models.md` and in every run's `run.json` | Temperature 0 for all: some models are documented as degrading at 0 |
| O6 | Repeats and prompts | 3 repeats × both prompts × all sets for the first sweep, as the acceptance runs do | One repeat: too few answers to read a 5% rate |
| O7 | What is published | Per model: `report.md` and `scores.json` in `docs/evidence/open-models/`, one comparison table, and the raw answers as a release asset (they stay out of git, as today), with the model's licence noted | Scores only: others cannot check them |
| O8 | Effect on the project | **Information only.** No gate, no merge rule and no language decision changes because of an open-model result. The Claude per-PR gate (`bench/gate.json`) is unchanged | Gate releases on open models too: belongs in a later decision, once results exist |
| O9 | Cost and funding | Runs only on funded compute (a grant or a budget the owner approves per run). Every run has a hard cap (`--max-usd`, or a token cap for self-hosted endpoints) and prints its estimate first, as today | Run on demand: open-ended spend |
| O10 | Cadence | One full sweep per model; then, at each new language version, that version's new set plus sets 1 and 2 as regression | Re-run everything monthly: about four times the compute for little new information |

## 3. Estimate (for O9; to confirm with a pilot of one small model)

One full sweep is 468 tasks × 3 repeats × 2 prompts ≈ 2,800 answers per model. At about 15–20k prompt tokens and 1–4k
output tokens per answer, with about a quarter needing a repair round, that is roughly **50M input and 10M output tokens
per model**; 6–10 models ≈ 0.3–0.6B tokens for the first sweep. The 1.6 runs measured about 10,400 prompt and 800
output tokens per answer; the 2.4 reference is longer, and reasoning models write more.

## 4. Delivery (each its own PR, after approval)

1. The OpenAI-compatible provider in `bench/run.py` (standard library only), with tests against a local fake server.
2. `models.md` pre-registration (O2, O5), approved by the owner before any paid run.
3. A pilot: one small model, sets 1 and 2, to confirm the token estimate and the reply format.
4. The full sweep and the evidence (O7), within the funded budget.

## 5. Needs the owner

O1–O10 approved on 2026-11-30. Still the owner's: the model list of delivery step 2, and the funding of O9.
