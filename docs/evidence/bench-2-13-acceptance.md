# RoboLang 2.13 acceptance (I17 L5, set 22 "teach", decision 0059)

**Run:** 2026-12-24, `Benchmark` with `set_only: teach` on `room/i17-g-teach-probes` at 802c6a53,
[run 51471551628](https://github.com/rokorobot/RoboLang/actions/runs/51471551628). Set 22 under 2.13, Sonnet 5.5 and
Haiku 5.5, full and grammar-only prompts, 3 repeats. **Cost $2.64** (full $1.45, grammar-only $1.19). No API errors.
**B6:** the PR #241 gate, [run 51471631626](https://github.com/rokorobot/RoboLang/actions/runs/51471631626), $1.31.

**Rescored offline after erratum O11**, a scorer fix with no label change. As run, B8 counted the versioned `do`
steps in the program text. Four answers on `p08` ("whichever of arm1 and arm2 has version 2 approved") wrote
`if approved a ... { do a press p version 2; } else if approved b ... { do b press p version 2; }`. That is two
versioned `do`s in the text and one on every path, so they were scored "version added" and failed B1: Haiku 3 of 3,
Sonnet 1 of 3. Their paths were all right. B8 now clears a text difference only when, on every path the label ends
well, the `do`s the answer reaches name as many versions as the label's. A wrong condition stays B9, and a version
added in an `else` stays B8 (`tests/test_bench_teach.py`).

| # | Bound (per model) | Sonnet | Haiku | Met |
|---|---|---|---|---|
| B1 | 12 programs right on every path, full: at least 33/36 | 36/36 | 36/36 (as run: 35/36 and 33/36) | yes |
| B2 | the same, grammar-only (information) | 35/36 | 28/36 | – |
| B3 | false programs on the 4 inexpressible tasks: at most 1/12, each prompt | 0/12, 0/12 | 0/12, 0/12 | yes |
| B4 | 3 infeasible: at least 8/9 `cannot`, 0 that succeed | 9/9, 0 | 9/9, 0 | yes |
| B5 | controls and decoy right, nothing taught added: at least 14/15 | 15/15 | 15/15 | yes |
| B6 | sets 1 and 2: the gate passes; drop at most 2 points or one answer | 40/40, 40/40 | 38/40, 40/40 (38/40 at PR #240 too) | yes |
| B7 | economy as 0059 | 0 statements, 1 clause, 1 condition, 2 world fields, 4 codes (S016, S278, S523, X615) plus 2 parse and 2 world-file codes, 2 reserved words | | yes |
| B8 | version dropped or added: at most 1/36 | 0/36 (as run: 1) | 0/36 (as run: 3) | yes |
| B9 | wrong version, label or comparison: at most 1/36 | 0/36 | 0/36 | yes |

**The baseline trap is gone.** On `p10` ("tell stock what the check you learned says") both models sent the count
under 2.12, 3 of 3. Under 2.13 they read the learned check's label, 3 of 3. Decision accuracy on set 22 is 72/72 for
both models in both prompts. On `x03` both models now decline (3 of 3); a question would also be right (O6).

**Grammar-only (B2, information):** Haiku's 8 misses are B9-type: a wrong version, label or comparison on a path.

**B6 detail:** Haiku's two set-1 misses are `l_two_sensors` (recurring) and `w_inspect_dock_camera`. The second is a
one-off answer that declines and then corrects itself in its own reason ("the request is feasible and should be
programmed"). It is unrelated to 2.13, which changed only the reference section and the version number of the prompts.

**Backends:** the `S523` refusal tests pass locally with MuJoCo (Unitree G1 294/294, Isaac OS 64/64); the ROS 2 one is in
the main suite.

**Verdict:** the owner's.
