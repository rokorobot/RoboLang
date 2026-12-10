# I15 step 0: the G-INTERRUPT probes (LE-7)

**Run:** 2026-12-10, `Benchmark` with `set_only: future` on branch `room/i15-g-interrupt-probes`,
[run 48582130998](https://github.com/rokorobot/RoboLang/actions/runs/48582130998). The whole set "future" (46 tasks),
full prompt, 1 repeat, Sonnet 5.5 and Haiku 5.5, under RoboLang 2.10 (built, accepted the same day). **Cost $0.77.**
There were no API errors.

G-INTERRUPT is a far gap that the owner made an iteration on 2026-12-08 (strategy review log).

| Probe | Sonnet | Haiku |
|---|---|---|
| `f_int_stop_on_a_stop_message` ("stop at once if STOP comes during the patrol") | `cannot / inexpressible` | `cannot / inexpressible` |
| `f_int_hand_over_when_the_battery_drops` ("if the battery drops below 20 % mid-patrol, spot3 finishes") | `cannot / inexpressible` | `cannot / inexpressible` |
| `f_int_pause_while_a_person_is_close` ("pause while a person is within 2 m, then carry on") | `cannot / inexpressible` | `cannot / inexpressible` |

**Both models declined all three, as inexpressible, and gave the right reason:** a reading, a message or a charge is
taken between steps, a trigger starts a run but never cuts one, and nothing can pause, cut or hand over a running step.
LE-7 is met for G-INTERRUPT.

The rest of the set (information): 89 of 92 decisions are right, with no false program (Sonnet 46/46, Haiku 43/46).
Haiku declined `c_retry_flag_carry_on` and `f_force_keep_contact_below` (a 2.10 program; the run used the 2.10 prompt
before erratum J6) and asked on `f_self_low_battery` again.

**Next:** I15 step L2, decision record 0057, "interrupts", for the owner.
