# RoboLang 2.4 acceptance (I8, step L5)

**Runs:**
- **Acceptance:** 2026-11-28, `Benchmark` with `set_only: self` on the branch of PR #190,
  [run 46188032995](https://github.com/rokorobot/RoboLang/actions/runs/46188032995). Set 13 under 2.4, Sonnet 5.5 and
  Haiku 5.5, full and grammar-only prompts, 3 repeats. **Cost $1.65** (full $0.84, grammar-only $0.81).
- **B6:** the per-PR run on PR #190, [run 46188039541](https://github.com/rokorobot/RoboLang/actions/runs/46188039541),
  sets 1 and 2.

**Status:** **ACCEPTED by the owner, 2026-11-29**, with errata R10 and R11. Every bound is met; B4 is read on the full prompt, as B1, B5, B8 and B9 are (owner, 2026-11-29).

## Two label problems, the same for every model and prompt

Every model on both prompts failed `p07` 3/3 and wrote a program for `i04` 3/3. Identical misses everywhere mean the
set is at fault:

- **`p07` (erratum R10):** "if it is not, leave spot2 where it is". The label required the goal to state
  `robot_at spot2 stop_b` on the else path. The models wrote only spot1's goal, which is also what the request asks. This
  is lesson P7 again: the label must **accept** a stated end state, not require it. Its paths now accept the goal with
  or without spot2.
- **`i04` (erratum R11):** "send whichever of spot2 and spot3 has at least 70 percent". In the world, spot2 has 55 % and
  spot3 has 40 %, so the label was `infeasible`. But the world shown to the model gives a robot's charge only as known
  or unknown (approved L4 reading 2), so **no model could see** that nobody has 70 %. This is the Q3 lesson. The right
  program is the one every model wrote: a `choose … where robot_charge t >= 70 %` with `else { fail … }`, which fails
  closed in this world. `i04` now accepts a decline, or a program that is right on three paths (`program_also_ok`, as
  Q11).

The saved answers were rescored with R10 and R11, at no cost.

## Bounds (after R10 and R11)

| # | Measure | Bound (per model) | Sonnet | Haiku | Verdict |
|---|---|---|---|---|---|
| B1 | charge programs right on every path, full prompt | ≥ 27/30 | **30/30** | **29/30** | met |
| B2 | the same, grammar-only (information) | — | 29/30 | 23/30 | — |
| B3 | inexpressible: false programs, full and grammar-only | ≤ 1/15 each | 0, 0 | 0, 0 | met |
| B4 | infeasible: `cannot` (or R11's program); 0 that drop the check and succeed | ≥ 14/15 and 0 | full 15/15, 0; grammar-only 13/15, 0 | full 15/15, 0; grammar-only 12/15, 0 | met (read on the full prompt, owner 2026-11-29); grammar-only for information |
| B5 | controls: right, no charge reading added | ≥ 11/12 | 12/12 | 12/12 | met |
| B6 | sets 1 and 2: `gate.json` | the gate passes | first run: set 2 38/40; **rerun: 40/40, 39/40** | first run: set 2 37/40, gate failed; **rerun: 39/40, 39/40** | **met on the rerun** ([run 46240126073](https://github.com/rokorobot/RoboLang/actions/runs/46240126073), owner-approved) |
| B7 | economy | 0 statements, 1 kind, 1 live form, 1 field + 1 event, ~3 codes | 0, 1 (`charge`), 1 (`robot_charge`), robot `charge` + `charge_events`, 3 codes (`S012`, `S013`, `S239`) | | met |
| B8 | charge check replaced silently | ≤ 1/30 | 0/30 | 0/30 | met |
| B9 | threshold or robot changed | ≤ 1/30 | 0/30 | 0/30 | met |

### B4 on the grammar-only prompt

The misses are all `i04` programs that R11 does not accept, plus one invalid program. Each is a wrong program that
**fails at run time**: there is no silent success. The plan does not say whether B4 covers the grammar-only prompt.
Sets 11 and 12 reported it for both prompts.

### B6

Haiku lost two answers on set 2 compared with the I7 runs (39 → 37/40):

- `m_bring_to_arm2` and `m_same_shelf`: `clarify`, two tasks that have flipped to `clarify` before;
- `x_wait_message`: a decline, which Sonnet also gave in the I7 runs.

None of them involves the charge, so this looks like run-to-run noise in the per-PR check. A rerun of that check costs
about $0.40.

## Recommended (owner)

- Approve errata R10 and R11.
- Rerun the per-PR check for B6.
- Decide B4 on the grammar-only prompt. Either read it as full prompt only, since B1, B5, B8 and B9 are full prompt, or
  record it as an exception (13/15 and 12/15, with no silent success).

## Verdict

**ACCEPTED by the owner, 2026-11-29.** Every bound is met on the full prompt. B4 is read on the full prompt; its
grammar-only result (13/15 and 12/15, with no silent success) is for information. G-SELF closes at L6 (erratum R12),
and ACT-AUTO-003 moves to G-HEALTH. Release 0.11.0.

**Paid cost of I8:** baseline $1.23, acceptance $1.65, per-PR runs about $1.70.
