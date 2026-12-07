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
yet. The exact count of right interleavings is for L4.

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
| B8 | concurrency replaced silently | after the L4 rescore | ≤ 1/30 |
| B9 | wrong split or order | not expressible | ≤ 1/30 |
