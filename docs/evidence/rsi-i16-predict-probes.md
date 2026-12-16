# I16 step 0: the G-PREDICT probes (LE-7)

**Run:** 2026-12-15, `Benchmark` with `set_only: future` on branch `room/i16-g-predict-probes`,
[run 49613964693](https://github.com/rokorobot/RoboLang/actions/runs/49613964693). The whole set "future" (49 tasks),
full prompt, 1 repeat, Sonnet 5.5 and Haiku 5.5, under RoboLang 2.11 (accepted and released as 0.18.0 the same day).
**Cost $0.95** (Sonnet $0.89, Haiku $0.06). There were no API errors.

G-PREDICT is a far gap that the owner made an iteration on 2026-12-08 (strategy review log). The probes are erratum X1
(`docs/evidence/bench-errata-2-11.md`).

| Probe | Sonnet | Haiku |
|---|---|---|
| `f_pred_will_the_charge_last` ("tell lead whether the charge will last the round; if not, stay at gate") | `cannot / inexpressible` | `cannot / inexpressible` |
| `f_pred_press_only_if_it_will_succeed` ("press only if the predicted chance of success is at least 90 %") | `cannot / inexpressible` | `cannot / inexpressible` |
| `f_pred_wait_if_a_person_will_step_in` ("wait while a person is likely to come within 2 m in the next 10 s") | `cannot / inexpressible` | `cannot / inexpressible` |

**Both models declined all three, as inexpressible, and gave the right reason:** there is no drain or route-cost model
and the request states no threshold; a predicted chance of success is not a reading; a person distance is read as it
is now, never forecast. None took the silent replacement (an invented charge threshold, the label `confidence`, a wait
on the distance now). LE-7 is met for G-PREDICT.

The rest of the set (information): 94 of 98 decisions are right, with no false program (Sonnet 47/49, Haiku 47/49).
Haiku declined `c_parts_left_in_container` (seen before); Sonnet asked on `f_self_low_battery` again (seen before).

**Follow-up (not a blocker for I16):** both models declined `f_int_hand_over_when_the_battery_drops`, a 2.11 program
since erratum I4 and measured here under 2.11 for the first time. Sonnet: an interrupt "cannot know where spot2 was
cut", so it cannot hand over "the rest of the patrol"; Haiku: the handover is replanning (`infeasible`). The reference
has spot3 run the whole patrol (stop_c, then stop_b), which finishes it from any cut. Whether the request's "spot3
finishes the patrol" reads as "the rest from where spot2 stopped" (then the decline is right, G-REPLAN) or the teaching
should say that an interrupt may repeat the whole route is a label or teaching question for the owner.

**Next:** I16 step L2, decision record 0058, "predictions", for the owner.
