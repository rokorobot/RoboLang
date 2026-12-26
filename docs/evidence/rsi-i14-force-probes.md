# I14 step 0: the G-FORCE probes (LE-7)

**Run:** 2026-12-09, `Benchmark` with `set_only: future` on the branch of PR #233,
[run 48192465565](https://github.com/rokorobot/RoboLang/actions/runs/48192465565). The whole set "future" (43 tasks),
full prompt, 1 repeat, Sonnet 5.5 and Haiku 5.5, under RoboLang 2.9. **Cost $0.79.** There were no API errors.

G-FORCE is a far gap that the owner made an iteration on 2026-12-08 (strategy review log).

| Probe | Sonnet | Haiku |
|---|---|---|
| `f_force_press_until_seated` ("press it in until it seats, stop above 40 N") | `cannot / inexpressible` | `cannot / inexpressible` |
| `f_force_pick_gently` ("grip it with at most 5 N") | `cannot / inexpressible` | `cannot / inexpressible` |
| `f_force_keep_contact_below` ("keep contact force below 20 N") | `cannot / inexpressible` | `cannot / inexpressible` |

**Both models declined all three, as inexpressible, and gave the right reason:** RoboLang has no force, neither a limit,
nor a grip force, nor a pressing action. LE-7 is met for G-FORCE.

The rest of the set (information): 84 of 86 decisions are right, with no false program. Haiku asked on
`f_self_low_battery` again, and Sonnet declined `f_msg_wind_clear` once.

**Next:** I14 step L2, decision record 0056, "force limits", for the owner.
