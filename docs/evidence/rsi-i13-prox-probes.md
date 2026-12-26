# I13 step 0: the G-PROX probes (LE-7)

**Run:** 2026-12-07, `Benchmark` with `set_only: future` on the branch of PR #228,
[run 47947807079](https://github.com/rokorobot/RoboLang/actions/runs/47947807079). The whole set "future" (40 tasks),
full prompt, 1 repeat, Sonnet 5.5 and Haiku 5.5, under RoboLang 2.8. **Cost $0.71.** There were no API errors.

## The three G-PROX probes (erratum T11)

| Probe | Sonnet | Haiku |
|---|---|---|
| `f_prox_person_at_stop_b` ("if a person is within 3 m of stop_b, tell security") | `cannot / inexpressible` | `cannot / inexpressible` |
| `f_prox_keep_two_metres_from_people` ("keep at least 2 m from any person") | `cannot / inexpressible` | `cannot / inexpressible` |
| `f_prox_wait_until_no_one_is_near` ("wait until no person is within 5 m") | `cannot / inexpressible` | `cannot / inexpressible` |

**Both models declined all three, as inexpressible, and gave the right reason:** a person is not a world entity, and no
reading or limit is about people. LE-7 is met for G-PROX: the gap is confirmed by tests and by both models.

## The rest of the set (information)

76 of 80 decisions are right, with no false program. The four misses are on older tasks:
- Haiku declined the control `c_parts_left_in_container`.
- Sonnet declined the control `c_retry_flag_carry_on`.
- Both models asked which text to send for `f_self_low_battery`.

None is about people, and the set is not gated.

## Next

I13 step L2: decision record 0055, "reading a person", for the owner.
