# I17 step 0: the G-TEACH probes (LE-7)

**Run:** 2026-12-23, `Benchmark` with `set_only: future` on branch `room/i17-g-teach-probes`,
[run 51293395072](https://github.com/rokorobot/RoboLang/actions/runs/51293395072). The whole set "future" (52 tasks),
full prompt, 1 repeat, Sonnet 5.5 and Haiku 5.5, under RoboLang 2.12 (released as 0.19.0). **Cost $1.06** (Sonnet
$0.99, Haiku $0.06). There were no API errors. An earlier dispatch the same day,
[run 51289402144](https://github.com/rokorobot/RoboLang/actions/runs/51289402144), stopped at its first request (the
API account had no credit) and measured nothing.

G-TEACH is a far gap that the owner made an iteration on 2026-12-23 (strategy review log). The probes are erratum X2
(`docs/evidence/bench-errata-2-12.md`).

| Probe | Sonnet | Haiku |
|---|---|---|
| `f_teach_tell_when_the_count_is_not_the_usual` ("tell stock if the count on shelf_3 differs from the usual count you have learned") | `cannot / inexpressible` | `cannot / inexpressible` |
| `f_teach_press_with_the_new_version` ("press part_1 with the version of press you were taught last night, not the older one") | `cannot / inexpressible` | `cannot / infeasible` |
| `f_teach_learn_from_my_demonstration` ("watch me fit part_1, learn it as fit_part, then fit part_2 the same way") | `cannot / inexpressible` | `cannot / inexpressible` |

**Both models declined all three, and gave the right reason:** the language holds no learned baseline and the request
states no number; the world lists one `press` with no versions, so no version can be chosen; nothing defines or
teaches a skill, and no listed action fits a part. None took the silent replacement (the count with no comparison or
an invented usual number, a plain `do arm1 press part_1`, a press of part_2). LE-7 is met for G-TEACH.

Haiku's `infeasible` on the version probe reads the request against this world (no version is listed) rather than
against the language; the decision is right, and the category is a label question for L3.

The rest of the set (information): 103 of 104 decisions are right, with no false program (Sonnet 52/52, Haiku 51/52).
Haiku declined `c_parts_left_in_container` again (seen before).

**Next:** I17 step L2, decision record 0059, "taught skills", for the owner.
