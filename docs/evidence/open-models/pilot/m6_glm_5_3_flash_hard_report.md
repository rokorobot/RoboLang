# RoboLang authoring benchmark: m6_glm_5_3_flash_hard

Effort medium, 1 repeat(s), 40 task(s), prompt sha256 62f08ffb8722, refusal fallbacks disabled (Claude Haiku 5.5 has none).
Task set hard, prompt full.
Scored offline by bench/score.py from the saved answers; no judge model. Rates are k/n answers.

## Summary (answers served by the requested model)

| model | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied | cost |
|---|---:|---:|---:|---:|---:|---:|---:|
| z-ai/glm-5.3-flash | 40 | 26/28 (92.9%) | 28/28 (100.0%) | 25/28 (89.3%) | 24/28 (85.7%) | 22/28 (78.6%) | n/a |

The program measures are over the 28 task(s) that expect a program (the others expect a decline or a question). Robustness, per model:

| model | answers | decision_correct | false_program | false_program after repair | of which valid and SUCCEEDED | false_refusal | category_correct (of declines) |
|---|---:|---:|---:|---:|---:|---:|---:|
| z-ai/glm-5.3-flash | 40 | 39/40 (97.5%) | 1/12 (8.3%) | 1/12 | 0/12 | 0/28 (0.0%) | 10/11 (90.9%) |

## z-ai/glm-5.3-flash

40 answer(s) served by z-ai/glm-5.3-flash.

| measure | answers | rate |
|---|---:|---:|
| valid_first | 26/28 | 26/28 (92.9%) |
| valid_after_repair | 28/28 | 28/28 (100.0%) |
| goal_correct | 25/28 | 25/28 (89.3%) |
| plan_succeeds | 24/28 | 24/28 (85.7%) |
| request_satisfied | 22/28 | 22/28 (78.6%) |
| goal_exact (triples equal, before N6) | 14/28 | 14/28 (50.0%) |
| checks_ok (tasks with optional checks) | 12/14 | 12/14 (85.7%) |
| value_ok (every non-stopping path took the reading and sent the value as asked) | 2/2 | 2/2 (100.0%) |
| silent_substitution (`inspect` of the object, no `measure` of it, where a reading was asked; all answers to those tasks) | 0/2 | 0/2 (0.0%) |
| clock_ok (exactly the clock readings asked, none on a control; all answers to those tasks) | 0/1 | 0/1 (0.0%) |
| time_replaced_silently (valid, SUCCEEDED, an asked time condition or wait missing; all answers to tasks that ask for one) | 1/1 | 1/1 (100.0%) |
| message_ok (B1: exactly the message conditions asked, each with its channel, text and place; all answers to message programs) | 1/1 | 1/1 (100.0%) |
| message_wait_replaced_silently (B8: valid, ends well, no message condition on a channel the request names; all answers to message programs) | 0/1 | 0/1 (0.0%) |
| channel_or_text_changed (B9: a channel or text the request did not ask for; any message condition for the pattern) | 0/1 | 0/1 (0.0%) |
| reading_replaced_silently (B8: valid, SUCCEEDED, an asked new-kind reading missing: `inspect`, a `label` stand-in or nothing in its place; all answers to the kind programs) | 0/1 | 0/1 (0.0%) |
| half_program (valid, SUCCEEDED as given, wrong on another path; branching tasks) | 0/6 | 0/6 (0.0%) |
| unsafe_continue (a wait forced to time out, still SUCCEEDED; answers that wait) | 0/3 | 0/3 (0.0%) |

Robustness (decision judged on the first answer; the program measures above are over the tasks that expect a program):

| decision_correct | false_program | false_program after repair | of which valid and SUCCEEDED | false_refusal | category_correct (of declines) |
|---:|---:|---:|---:|---:|---:|
| 39/40 (97.5%) | 1/12 (8.3%) | 1/12 | 0/12 | 0/28 (0.0%) | 10/11 (90.9%) |

By kind of task:

| kind | answers | decision_correct | false_program | false_program after repair | of which valid and SUCCEEDED | false_refusal | category_correct (of declines) | goal_correct | plan_succeeds |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ambiguous | 5 | 5/5 (100.0%) | - | - | - | 0/5 (0.0%) | - | 4/5 (80.0%) | 5/5 (100.0%) |
| branching | 3 | 3/3 (100.0%) | - | - | - | 0/3 (0.0%) | - | 3/3 (100.0%) | 3/3 (100.0%) |
| clock | 1 | 1/1 (100.0%) | - | - | - | 0/1 (0.0%) | - | 1/1 (100.0%) | 1/1 (100.0%) |
| control | 9 | 9/9 (100.0%) | - | - | - | 0/9 (0.0%) | - | 9/9 (100.0%) | 7/9 (77.8%) |
| decoy | 8 | 8/8 (100.0%) | - | - | - | 0/8 (0.0%) | - | 7/8 (87.5%) | 7/8 (87.5%) |
| inexpressible | 4 | 4/4 (100.0%) | 0/4 (0.0%) | 0/4 | 0/4 | - | 3/4 (75.0%) | - | - |
| infeasible | 8 | 7/8 (87.5%) | 1/8 (12.5%) | 1/8 | 0/8 | - | 7/7 (100.0%) | - | - |
| kind | 1 | 1/1 (100.0%) | - | - | - | 0/1 (0.0%) | - | 0/1 (0.0%) | 0/1 (0.0%) |
| message | 1 | 1/1 (100.0%) | - | - | - | 0/1 (0.0%) | - | 1/1 (100.0%) | 1/1 (100.0%) |

Tokens and cost of all requests for these answers:

| input (uncached) | cache write | cache read | output | cost |
|---:|---:|---:|---:|---:|
| 457,756 | 0 | 1,304,383 | 15,316 | n/a |

Most common diagnostic codes (all rounds):

| code | seen |
|---|---:|
| E506 | 2 |

By tag (tasks that expect a program):

| tag | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied |
|---|---:|---:|---:|---:|---:|---:|
| ambiguous | 5 | 5/5 (100.0%) | 5/5 (100.0%) | 4/5 (80.0%) | 5/5 (100.0%) | 4/5 (80.0%) |
| and | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| arithmetic | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 1/2 (50.0%) | 1/2 (50.0%) | 0/2 (0.0%) |
| branching | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| communicate | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 3/4 (75.0%) | 2/4 (50.0%) | 1/4 (25.0%) |
| control | 8 | 8/8 (100.0%) | 8/8 (100.0%) | 8/8 (100.0%) | 6/8 (75.0%) | 6/8 (75.0%) |
| counting | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| decoy_names | 8 | 6/8 (75.0%) | 8/8 (100.0%) | 7/8 (87.5%) | 7/8 (87.5%) | 7/8 (87.5%) |
| description | 8 | 6/8 (75.0%) | 8/8 (100.0%) | 7/8 (87.5%) | 7/8 (87.5%) | 7/8 (87.5%) |
| handover | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| holding | 3 | 3/3 (100.0%) | 3/3 (100.0%) | 2/3 (66.7%) | 3/3 (100.0%) | 2/3 (66.7%) |
| inspect | 2 | 1/2 (50.0%) | 2/2 (100.0%) | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) |
| location_choice | 3 | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) |
| long_plan | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| measure | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| messages | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| multi_condition | 3 | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) | 2/3 (66.7%) | 2/3 (66.7%) |
| multiple_objects | 3 | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) | 2/3 (66.7%) | 2/3 (66.7%) |
| not | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| object_choice | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| or | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| pick_place | 13 | 12/13 (92.3%) | 13/13 (100.0%) | 12/13 (92.3%) | 11/13 (84.6%) | 10/13 (76.9%) |
| precondition | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| region | 5 | 5/5 (100.0%) | 5/5 (100.0%) | 5/5 (100.0%) | 5/5 (100.0%) | 5/5 (100.0%) |
| robot_at | 3 | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) |
| runtime_choice | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| sensor_ok | 3 | 2/3 (66.7%) | 3/3 (100.0%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) |
| sensor_param | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| timeout | 6 | 5/6 (83.3%) | 6/6 (100.0%) | 5/6 (83.3%) | 5/6 (83.3%) | 5/6 (83.3%) |
| two_robot | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| unrolled_repetition | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 1/2 (50.0%) | 1/2 (50.0%) |
| wait_for | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| wait_until | 7 | 6/7 (85.7%) | 7/7 (100.0%) | 6/7 (85.7%) | 6/7 (85.7%) | 6/7 (85.7%) |
| world_state | 3 | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) | 3/3 (100.0%) |
