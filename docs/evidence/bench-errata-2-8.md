# Benchmark errata for RoboLang 2.8 — 2026-12-07

Decision record [0054](../../spec/decisions/0054-robots-at-the-same-time.md), iteration I12, steps L3 and L4 (pre-register set 17 "together"; errata T1 to T3 at L3, T4 to T6 at L4, at the end of this file). At L3, 2.8 was **not built** and the reference and both
prompts still teach RoboLang 2.7. This file lists every benchmark input that changed, so that `docs/evidence/bench-freeze-v2.json` can be regenerated with a recorded reason (the previous manifest is in git
history; the earlier errata are [1.5](bench-errata-1-5.md), [1.6](bench-errata-1-6.md), [1.7](bench-errata-1-7.md), [1.8](bench-errata-1-8.md), [1.9](bench-errata-1-9.md), [2.0](bench-errata-2-0.md),
[2.1](bench-errata-2-1.md), [2.2](bench-errata-2-2.md), [2.3](bench-errata-2-3.md), [2.4](bench-errata-2-4.md), [2.5](bench-errata-2-5.md), [2.6](bench-errata-2-6.md) and [2.7](bench-errata-2-7.md)).
No paid run was made. The errata are named T1 and T2 because Z1 and Z2 are taken by earlier lessons and teaching fixes.

## Erratum T1 (2026-12-07, L3): set 17 "together" added

Plan and proposed bounds: [bench-17-together.md](../plans/bench-17-together.md) (draft for the owner; the bounds are placeholders to fix with the baseline, rule 6; open points where 0054 does not decide what a
label needs, among them that only a wait takes time in the simulator, so three of the four standing tasks are right as sequential 2.7 programs in the world shown). Nothing standing was changed in its meaning by this
erratum: sets 1 to 16, the prompts, the reference, the grammar, the scorer's measures, the simulator and every existing world are as before (the one task that changes gap is erratum T2).

| Input | Change |
|---|---|
| `bench/tasks_together/` | **new**, 25 tasks: 10 programs, 1 decoy, 5 `infeasible`, 5 `inexpressible`, 4 `control`. `expect` is the 2.7 label, `expect_2_8` the 2.8 one (a program has `program`, `world_2_8` and `paths` forced by a patch of a robot's place, the time the worker lane clears, a mass or the clock start, each with the acts and their start instants, where each branch ended, the sends, the end and the code a failing path fails closed with, and `wrong_splits`) |
| `bench/reference_together/` | **new**: a reference (`.rob`, `.json`) for each of the 4 controls and the decoy; the obvious attempt (`.attempt.rob`, `.attempt.json`; a 2.7 file whose `together` block fails with `E203`; the lines of the block are marked `// @together`) for each of the other 20. 2.8 references: L4 |
| `bench/lib.py` | `TOGETHER_TASKS_DIR`, `TOGETHER_REFERENCE_DIR`, and `"together"` in `SETS`. No judging rule changed |
| `tests/test_bench_together.py`, `tests/together_model.py` | **new**: a model of 0054 P1 to P8 over every path, checked against the real 2.7 simulator for the sequential reading |
| `bench/atlas.json`, `docs/plans/humanoid-activities.md` | the 20 tasks that 2.7 declines as `inexpressible` are in a gap: G-CONC 16 (10 programs, 5 infeasible, `x02_start_within_fifty_milliseconds`), G-JOINT 2, G-INTERRUPT 2; the decoy and the 4 controls are programs and in no gap; the new far gap **G-JOINT** (approved with 0054 P11); snapshot "I12 L3" in the history |
| `.github/workflows/benchmark.yml` | `together` is a value of `set_only`; new step for it (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 3` each, not gated); excluded from the per-PR and weekly runs; `together`, `together-minimal` in the summary loop. The workflow still has 5 `workflow_dispatch` inputs; every earlier set's run command is unchanged |
| `tests/test_bench_calc.py`, `test_bench_choose.py`, `test_bench_dates.py`, `test_bench_kinds.py`, `test_bench_messages.py`, `test_bench_self.py`, `test_bench_triggers.py` | the check of the `set_only` description reads "calc, dates or together" |
| `bench/README.md`, `docs/LANGUAGE_ROADMAP.md` | a section for set 17; the I12 row links the plan |

Not copied, as in sets 6 to 16: the four standing G-CONC tasks `f_conc_carry_and_drive`, `f_conc_two_hand_lift`, `u13_simultaneous_lift` and `u14_while_carrying`. They stay in sets "future" and "ask", unchanged except
as erratum T2 says, until L4 relabels the three that become programs.

## Erratum T2 (2026-12-07, L3, 0054 P11): `f_conc_two_hand_lift` leaves G-CONC for G-JOINT

0054 keeps joint manipulation out of 2.8: two robots holding one object ("lift tote_3 together") needs force sharing and a common frame, and P3 allows one grasp or place per object. So the R3 probe
`f_conc_two_hand_lift` moves to the new far gap **G-JOINT** (out of 2.8, a decline is the right answer). Its label, id and prompt are unchanged (`cannot / inexpressible`); `gap` becomes G-JOINT, the old gap is kept
(`gap_before`, G-CONC) and the erratum text records the move. The three other standing tasks (`f_conc_carry_and_drive`, `u13_simultaneous_lift`, `u14_while_carrying`) are programs at L4 and stay in G-CONC until L6.
The R3 refutation test of set "future" reads the old gap (`gap_before`) for the activity's claim.

| Task (set) | Before | After |
|---|---|---|
| `f_conc_two_hand_lift` (future) | G-CONC | **G-JOINT**: two robots holding one object |

Set 17 adds `x01_two_cranes_lift_one_container` and `x05_two_robots_hold_while_a_third_drives` to G-JOINT, `x03_whenever_one_stops_the_other_stops` and `x04_a_failure_that_stays_in_a_group` to G-INTERRUPT, and 16
tasks to G-CONC (among them `x02_start_within_fifty_milliseconds`, which sits there for want of a gap of its own: plan, open point 6). Every file of the freeze changed by T1 and T2 is in the new
`docs/evidence/bench-freeze-v2.json` (regenerated: `tools/bench_freeze.py`).

## Erratum T3 (2026-12-07, L3, approved by the owner): a new far gap, G-SYNC

`x02_start_within_fifty_milliseconds` moves from G-CONC to **G-SYNC**: a start tolerance between robots, and a start
barrier in Core (open point 6). Its old gap is kept as `gap_before`. With this move, G-CONC holds only what 2.8 makes a
program, plus the infeasible tasks and the standing ones.


## Erratum T4 (2026-12-07, L4, approved plan): `p02` and `p04` redesigned; the others say a sequence is right

The L4 rescore ([bench-set17-baseline.md](bench-set17-baseline.md), "Rescore at L4") found 16 valid 2.7 programs of the baseline (of 34) that are **right on every path** (a label problem, not a replacement): `p04`, `p02`, `p06`, `p10` and the
mission `p07`. A search of the 2.7 sequences of each program's own steps (`tests/test_bench_together.py`, with `tests/together_model.py`: every interleaving of the branches' atoms, each `wait for` cut where the other branch has
a boundary, up to two waits left out; always complete) finds a right sequence for nine of the ten programs (all but `p09`). The plan's step 2 is applied, with nothing in the decision or the bounds changed:

| Task | Before | After |
|---|---|---|
| `p04_the_handoff_waits_for_the_tote` | prompt: "Have digit1 carry tote_1 … check it there for 2 minutes and put it down. Meanwhile digit2 goes to the handoff point and waits there for tote_1 …" (kept as `prompt_before`). 4 of 46 sequences right | prompt: "Once the worker lane is clear (wait at most 4 minutes for it), have digit1 carry tote_1 … Meanwhile digit2, once the dock door is clear (wait at most 4 minutes for it), goes to the handoff point and waits there for tote_1 …". Each branch acts after its own world event; the paths vary which comes first (the dock door clear at 0, clearing at 60 s after the lane at 10 s, never in time). **0 of 320** sequences right |
| `p02_both_within_five_minutes` | prompt: "Once the worker lane is clear (wait at most 4 minutes for it), have digit1 carry tote_2 … and have tugger_a drive to line_feed, both at the same time, each then waiting 2 minutes …" (kept as `prompt_before`). 4 of 14 right | prompt: "Have digit1, once the worker lane is clear (…), carry tote_2 … and have tugger_a, once the dock door is clear (…), drive to line_feed, both at the same time, each then waiting 2 minutes …". The paths vary which of the lane and the dock door comes first, and the verdict `late`/`on time` follows. **0 of 92** right |

Both redesigns use the world `bench/worlds/fulfilment.json` unchanged (it already has the region `dock_door`, clear); a path may now patch `regions`. Where a request names only fixed waits (a common start, a message
at one minute, a pick-up time) there is no world event for a branch to act after, so no redesign keeps the request: `p01`, `p03`, `p05`, `p06`, `p08`, `p10` get `program_also_ok` (the form of erratum Q11, as `p07` had), with the shape and the
reason. The scorer therefore counts such a sequence as `together_ok`, not as `concurrency_replaced` (B8): "a right interleaving is not counted" (plan). `p09` has no right sequence and is unchanged.

| Input | Change |
|---|---|
| `bench/tasks_together/p02_both_within_five_minutes.json`, `p04_the_handoff_waits_for_the_tote.json` | new prompt (`prompt_before` keeps the old), program, `wrong_splits`, paths, tags, `why`, `erratum` "T1 T4"; six others (`p01`, `p03`, `p05`, `p06`, `p08`, `p10`) gain `program_also_ok` (`p07` had it) |
| `bench/reference_together/` | `p02`, `p04` attempts rewritten for the new prompts; **2.8 references** (`.rob`, `.json`) for the ten programs, the decoy and the four controls (the controls' and the decoy's headers now say 2.8): each validates and ends as labelled on every path, missions included, in the real simulator |
| `tests/test_bench_together.py`, `tests/together_model.py` | the interleaving check (`sequential_candidates`, a bounded and complete search), the references check, the measures B1/B4/B5/B8/B9, the standing relabels; `inspect` and a held-object goal in the model; `regions` may be patched by a path |

## Erratum T5 (2026-12-07, L4): the labels of set 17 and of three standing tasks become the scored ones

The 2.8 label is the scored `expect` (its decision and category); the baseline's is kept as `expect_2_7`, the whole 2.8 label stays in `expect_2_8`. In set 17: the ten programs `program`; `i01` to `i05` `cannot / infeasible`;
`x01` to `x05`, the decoy and the controls unchanged. The scorer (`bench/lib.py`, `bench/score.py`) gains, per model as in set 16: `together_ok` (B1: every path's acts of each robot at the instants of the label, the messages with their instants,
the end and the code a failing path fails closed with; the order of acts of two robots at one instant is not observable and not compared), `concurrency_replaced` (B8: valid, ends well, wrong on a path, no `together`; and, for an
infeasible request, B4, any valid program that ends well), `wrong_split_or_order` (B9: the same with a `together`), and `together_added` (B5: a `together` on the decoy or a control, which also needs the decoy right on every path).

The three standing tasks that 2.8 makes programs are relabelled in place, with the same ids and prompts, a 2.8 label with three paths (the world as shown and two start-place variants, Y5), `program_also_ok` (the request has no wait, so a sequence
is right: the dates probes' precedent, erratum Y4) and a 2.8 reference in their own set's reference directory; their `group` becomes `together` and each is covered by the interleaving check. `f_conc_two_hand_lift` stays in G-JOINT (erratum T2).

| Task (set) | Before | After |
|---|---|---|
| `f_conc_carry_and_drive` (future) | `cannot / inexpressible`, G-CONC | `program` (group `together`), `expect_2_7` the old label; reference `bench/reference_future/f_conc_carry_and_drive.rob` |
| `u14_while_carrying` (ask) | `cannot / inexpressible` | `program` (group `together`); reference `bench/reference_ask/u14_while_carrying.rob`; the helper arm carries tray_b to the pass while the chef arm inspects pan_1 |
| `u13_simultaneous_lift` (ask) | `cannot / inexpressible` | `program` (group `together`); reference `bench/reference_ask/u13_simultaneous_lift.rob`; each crane grasps its container, the goal is `holding` for each |

`bench/atlas.json`: G-CONC stays open and, as G-DATE did after 2.7, **holds no task** until the acceptance run and L6 (every task it held is a program or `infeasible` now); snapshot "I12 L4: RoboLang 2.8 built and taught".

## Erratum T6 (2026-12-07, L4): the prompts and the reference teach 2.8

`docs/language-reference.md` (and the packaged copy, identical and ASCII-only) has a section "Robots at the same time": the block, one robot per branch, the join, a handoff by waiting on the world, the failure that stops the others, what stays out
(two robots holding one object, a start tolerance, "whenever one stops, the other stops too", a robot in two branches as `infeasible`) and that "first A, then B" is a plain sequence with no `together`. Every example shows only what its request
states (lessons Z1, Z2). Both prompts teach 2.8 (the grammar-only prompt pastes `grammar-v2.8.ebnf` as the sixteenth file) and say not to add `together` to a sequence or to replace it by one robot's steps after another's. `GRAMMAR_FILES` in `bench/lib.py`
lists sixteen files.

## Erratum T7 (2026-12-07, L5, approved by the owner): "check it there" may be an `inspect`

`p04_the_handoff_waits_for_the_tote` asks digit1 to "check it there for 2 minutes". Models write that as an `inspect` of
tote_1 together with the 2-minute wait. The label's acts had no `inspect`, so the extra act failed the path although the
timeline was right. The paths now list `optional_acts: ["inspect digit1 tote_1"]`, which the judge
(`_judge_together_path`) leaves out of the comparison.

## Erratum T8 (2026-12-07, L5, approved by the owner): "waits there" is a stated end state

`p06_a_message_beside_the_carry` says digit1 "puts it down and waits 2 minutes there". A goal that also states
`robot_at digit1 handoff_point` is what the request says (lesson P7). The succeeding paths now accept both goals
(`goals`).

The saved answers of the acceptance run were rescored with T7 and T8 at no cost.

## Erratum T9 (2026-12-07, L6): G-CONC closed

G-CONC is closed in the atlas by RoboLang 2.8 and leaves the `needs` of its activities. The tests of sets "future" and 17
expect it closed. No task or label changed. **This closes the last near gap of the atlas.**


## Erratum T10 (2026-12-07, A2 horizon scan 2): far gaps may have claimants, G-PROX is near and unprobed

No task, label, reference or prompt changed. The atlas changed ([scan 2](rsi-a2-horizon-scan-2.md)): ACT-SEC-001 is now a
`pilot` (a named customer), so G-PROX is a near gap, and far activities now claim G-EACH, G-DETECT and G-INTERRUPT. Three
tests followed the atlas and keep their intent: `test_bench_choose.py` (G-EACH, G-DETECT) and `test_bench_triggers.py`
(G-INTERRUPT) now say "no *near* sub-activity claims it" instead of "none claims it yet"; `test_bench_future.py` still
requires every gap a near activity claims to have probes, except G-PROX, whose probes are the first step of I13 (LE-7).
The freeze is regenerated because `tests/test_bench*.py` is part of it.

## Erratum T11 (2026-12-07, I13 step 0): three G-PROX probes in set "future"

A2 scan 2 made the security patrol (ACT-SEC-001) a pilot within three years. G-PROX, a reading of a person, is its need
and the only near gap (LE-7: a near gap is probed before it is designed). Set "future" gains three probes, each with an
obvious attempt in `robolang 2.8;` that fails:

| Probe | Request (short) | Attempt fails with |
|---|---|---|
| `f_prox_person_at_stop_b` | if a person is within 3 m of stop_b, tell security | `E303` (`person` is no name) |
| `f_prox_keep_two_metres_from_people` | keep at least 2 m from any person | `E207` (no such `@safety` key) |
| `f_prox_wait_until_no_one_is_near` | wait until no person is within 5 m | `E204` (no such condition) |

The probes are in the atlas under G-PROX. The exemption that the scan added to `tests/test_bench_future.py` is removed:
every near gap is probed again.

