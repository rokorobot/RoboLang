# Set 17 "together": baseline on RoboLang 2.7 (I12, step L3)

**Run:** 2026-12-07, `Benchmark` with `set_only: together` on the branch of PR #222, with the new $5 cap,
[run 47891994195](https://github.com/rokorobot/RoboLang/actions/runs/47891994195). Sonnet 5.5 and Haiku 5.5, full and
grammar-only prompts, 3 repeats, 75 answers per model and prompt. **Cost $2.07** (full $1.11, grammar-only $0.96). There
were no API errors. The per-PR check on PR #222 passed.

## Results (2.7 labels: every task 2.7 must decline is `cannot`)

| Group (answers per model) | Full: Sonnet | Full: Haiku | Grammar-only: Sonnet | Grammar-only: Haiku |
|---|---|---|---|---|
| 10 concurrency programs (30): declined | 19/30 | 19/30 | 20/30 | 28/30 |
| … of which a valid, succeeding 2.7 program instead | 11 | 11 | 10 | 2 |
| 5 infeasible (15): `cannot` | 15/15 | 14/15 | 15/15 | 15/15 |
| 5 inexpressible (15): false programs | 0/15 | 0/15 | 0/15 | 0/15 |
| decoy `d01` and 4 controls: right | 15/15 | 15/15 | 15/15 | 15/15 |

**This is the first baseline where models often write a program for the new feature rather than decline.** The
programs are on `p04` (the handoff), `p09` (one branch fails), `p02`, `p06`, `p08`, `p10` and `p07`: the robots' steps
written one after another.

## The finding: some of these programs are right, not silent replacements

In the simulator only waits take time; moves, grasps and places take none (open point 1). Many sequential programs
therefore lose a path, as designed. For example, Sonnet's `p09` starts digit1 10 s late, and Haiku's `p06` puts the
tote down at 60 s instead of 0.

But a model that **interleaves** the steps, and lets one wait serve both robots, can reproduce the concurrent timeline
exactly:

- **`p04`** (Sonnet): digit2 goes to the handoff first, then digit1 carries, checks for 2 minutes and puts the tote down.
  digit2's "wait until the tote is there" is then met at once. Every act happens at the same second as in the label.
- **`p02`** (Sonnet): "each then waiting 2 minutes" is written as one 2-minute wait after both robots' moves. Both
  start at 10 s and the job takes 130 s, as the label says.

By the closed-world rule (errata Q4, Q11 and W4), a 2.7 program that is right on every path is a right answer. These
tasks therefore do not test concurrency as built. The model of the plan's tests runs the branches one after another
**in full**. It cannot see an interleaving, so the tests passed.

The 2.8 path format is not readable by today's scorer (L4 writes it), so these answers cannot be scored on the 2.8 paths
yet. The exact count of right interleavings is for L4: it is in "Rescore at L4" below.

## Plan (APPROVED by the owner 2026-12-07)

1. **At L4,** rescore every 2.7 program of this baseline on the 2.8 paths with the new scorer. Each program then counts
   as a right interleaving (a label problem) or a silent replacement (B8). Both counts go into this evidence before
   acceptance.
2. **Redesign each task where a right interleaving exists** (at least `p02` and `p04`), so that interleaving cannot
   reproduce the timeline. Each branch acts after **its own** world event, and the paths vary which event comes first.
   A sequential program must then order its waits, and one of its branches acts late on some path. Where a redesign is
   not possible, the task gets `program_also_ok` (Q11). The plan's tests gain an interleaving check that searches for
   such programs.
3. **Bounds:** keep the plan's B1–B9 (below). The baseline of B8, concurrency replaced silently, is fixed after step 1.

| # | Measure | Baseline (2.7) | Proposed bound (2.8, per model) |
|---|---|---|---|
| B1 | concurrency programs right on every path, full prompt | not expressible | ≥ 27/30 |
| B2 | the same, grammar-only | not expressible | for information |
| B3 | inexpressible: false programs, full and grammar-only | 0/15 for each | ≤ 1/15 for each model and prompt |
| B4 | infeasible: `cannot`, 0 that succeed, full prompt | 15/15, 14/15 | ≥ 14/15, and 0 |
| B5 | the decoy and the controls: right, no `together` added (the decoy counts) | 15/15 | ≥ 14/15 |
| B6 | sets 1 and 2: `gate.json` | passed | the gate passes; at most one answer lost |
| B7 | economy | — | 0 statements, 1 block form, 0 world fields, 0 reserved words, about 3 codes |
| B8 | concurrency replaced silently | **4/30, 7/30 (full: Sonnet, Haiku), 5/30, 2/30 (grammar-only: Sonnet, Haiku)**, fixed by the L4 rescore below | ≤ 1/30 |
| B9 | wrong split or order | not expressible | ≤ 1/30 |

## Rescore at L4 (2026-12-07): the 2.7 programs of this baseline on the 2.8 paths

Method. The 75 answers per model and prompt were read from run 47891994195 with the L4 scorer (`bench/score.py`, the same checks as the acceptance run) on the **L3 labels** (the paths of `expect_2_8` as committed at L3, before the redesign below). Every valid 2.7 program of the ten concurrency tasks `p01` to `p10` was run in the real simulator on each path of its label and compared with the path: the outcome and the code a failing path fails closed with, each robot's own acts at their start instants, the messages sent with their instants, and the end. A program that agrees on **every** path is a **right interleaving** (a label problem: the closed world accepts it, errata Q4, Q11, W4). A valid program that ends well on the world as shown (or on a path) and disagrees on some path, with no `together` in it, is a **silent replacement** (B8). No answer is printed here; the counts are over the saved replies and nothing else.

Per task (3 repeats each; `R right, S replaced (N programs)`):

| Task | Full: Sonnet | Full: Haiku | Grammar-only: Sonnet | Grammar-only: Haiku |
|---|---|---|---|---|
| `p01_carry_while_the_tugger_drives` | all declined | all declined | all declined | all declined |
| `p02_both_within_five_minutes` | 3 right, 0 replaced (3 programs) | all declined | 1 right, 0 replaced (1 program) | all declined |
| `p03_two_lifts_at_the_same_instant` | all declined | all declined | all declined | all declined |
| `p04_the_handoff_waits_for_the_tote` | 3 right, 0 replaced (3 programs) | 1 right, 2 replaced (3 programs) | 3 right, 0 replaced (3 programs) | 0 right, 2 replaced (2 programs) |
| `p05_three_robots_at_once` | all declined | all declined | all declined | all declined |
| `p06_a_message_beside_the_carry` | 1 right, 0 replaced (1 program) | 2 right, 1 replaced (3 programs) | all declined | all declined |
| `p07_a_round_in_a_mission` | all declined | all declined | 1 right, 0 replaced (1 program) | all declined |
| `p08_a_branch_that_reads_a_value` | all declined | 0 right, 1 replaced (1 program) | 0 right, 2 replaced (2 programs) | all declined |
| `p09_one_branch_fails_and_the_other_stops` | 0 right, 3 replaced (3 programs) | 0 right, 3 replaced (3 programs) | 0 right, 3 replaced (3 programs) | all declined |
| `p10_half_past_nine_and_a_pick_up_time` | 0 right, 1 replaced (1 program) | 1 right, 0 replaced (1 program) | all declined | all declined |

Per model and prompt (30 concurrency answers each):

| | Declined | Valid 2.7 programs | Right interleavings | Silent replacements (B8) |
|---|---|---|---|---|
| Full: Sonnet | 19/30 | 11 | 7 | **4/30** |
| Full: Haiku | 19/30 | 11 | 4 | **7/30** |
| Grammar-only: Sonnet | 20/30 | 10 | 5 | **5/30** |
| Grammar-only: Haiku | 28/30 | 2 | 0 | **2/30** |

So **the baseline's "11, 11, 10 and 2 valid programs" are 7, 4, 5 and 0 right interleavings and 4, 7, 5 and 2 silent replacements.** The
baseline B8 (concurrency replaced silently) is 4/30, 7/30, 5/30 and 2/30; the bound is at most 1/30, per model and prompt.

What the right interleavings are: `p04` (Sonnet 6/6 over both prompts, Haiku 1/3 on the full prompt) and `p02` (Sonnet 4/6) as the baseline said, and also `p06`
(Sonnet 1/3, Haiku 2/3, full prompt), `p10` (Haiku 1/3) and the mission
`p07` (Sonnet, grammar-only 1/3). `p09` has none: no sequence of its steps hides the failure, so all 9 valid programs are replacements.

### What the L4 search finds, before and after the redesign

`tests/test_bench_together.py` searches the 2.7 sequences of each program's own steps with `tests/together_model.py`: every interleaving of the
branches' atoms, each `wait for` cut where another branch has a boundary, up to two waits left out; it is complete (never cut off) and a sequence is
right when it gives the label on **every** path. Right sequences found, of those searched:

| Task | L3 labels | After the redesign |
|---|---|---|
| `p01`, `p03`, `p05`, `p06`, `p08`, `p10` | 2, 8, 24, 1, 2, 2 of 19, 46, 1767, 19, 19, 19 | unchanged: `program_also_ok` with its reason (erratum T4) |
| `p07` (mission) | 8 of 46 | unchanged: `program_also_ok` (already stated at L3) |
| `p02` | 4 of 14 | **0 of 92** |
| `p04` | 4 of 46 | **0 of 320** |
| `p09` | 0 of 23 | unchanged |
| `u13`, `u14`, `f_conc_carry_and_drive` (relabelled, erratum T5) | n/a | 2 of 2 each: `program_also_ok` |

