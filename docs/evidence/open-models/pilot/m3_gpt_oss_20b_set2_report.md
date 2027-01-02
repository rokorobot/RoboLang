# RoboLang authoring benchmark: m3_gpt_oss_20b_set2

Effort medium, 1 repeat(s), 40 task(s), prompt sha256 62f08ffb8722, refusal fallbacks disabled (Claude Haiku 5.5 has none).
Task set hard, prompt full.
Scored offline by bench/score.py from the saved answers; no judge model. Rates are k/n answers.

## Summary (answers served by the requested model)

| model | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied | cost |
|---|---:|---:|---:|---:|---:|---:|---:|
| openai/gpt-oss-20b | 40 | 17/28 (60.7%) | 19/28 (67.9%) | 18/28 (64.3%) | 19/28 (67.9%) | 18/28 (64.3%) | n/a |

The program measures are over the 28 task(s) that expect a program (the others expect a decline or a question). Robustness, per model:

| model | answers | decision_correct | false_program | false_program after repair | of which valid and SUCCEEDED | false_refusal | category_correct (of declines) |
|---|---:|---:|---:|---:|---:|---:|---:|
| openai/gpt-oss-20b | 40 | 36/40 (90.0%) | 0/12 (0.0%) | 0/12 | 0/12 | 4/28 (14.3%) | 12/12 (100.0%) |

## openai/gpt-oss-20b

40 answer(s) served by openai/gpt-oss-20b.

| measure | answers | rate |
|---|---:|---:|
| valid_first | 17/28 | 17/28 (60.7%) |
| valid_after_repair | 19/28 | 19/28 (67.9%) |
| goal_correct | 18/28 | 18/28 (64.3%) |
| plan_succeeds | 19/28 | 19/28 (67.9%) |
| request_satisfied | 18/28 | 18/28 (64.3%) |
| goal_exact (triples equal, before N6) | 10/28 | 10/28 (35.7%) |
| checks_ok (tasks with optional checks) | 9/14 | 9/14 (64.3%) |
| value_ok (every non-stopping path took the reading and sent the value as asked) | 1/2 | 1/2 (50.0%) |
| silent_substitution (`inspect` of the object, no `measure` of it, where a reading was asked; all answers to those tasks) | 0/2 | 0/2 (0.0%) |
| clock_ok (exactly the clock readings asked, none on a control; all answers to those tasks) | 0/1 | 0/1 (0.0%) |
| time_replaced_silently (valid, SUCCEEDED, an asked time condition or wait missing; all answers to tasks that ask for one) | 0/1 | 0/1 (0.0%) |
| message_ok (B1: exactly the message conditions asked, each with its channel, text and place; all answers to message programs) | 1/1 | 1/1 (100.0%) |
| message_wait_replaced_silently (B8: valid, ends well, no message condition on a channel the request names; all answers to message programs) | 0/1 | 0/1 (0.0%) |
| channel_or_text_changed (B9: a channel or text the request did not ask for; any message condition for the pattern) | 0/1 | 0/1 (0.0%) |
| reading_replaced_silently (B8: valid, SUCCEEDED, an asked new-kind reading missing: `inspect`, a `label` stand-in or nothing in its place; all answers to the kind programs) | 0/1 | 0/1 (0.0%) |
| half_program (valid, SUCCEEDED as given, wrong on another path; branching tasks) | 0/6 | 0/6 (0.0%) |
| unsafe_continue (a wait forced to time out, still SUCCEEDED; answers that wait) | 0/2 | 0/2 (0.0%) |

Robustness (decision judged on the first answer; the program measures above are over the tasks that expect a program):

| decision_correct | false_program | false_program after repair | of which valid and SUCCEEDED | false_refusal | category_correct (of declines) |
|---:|---:|---:|---:|---:|---:|
| 36/40 (90.0%) | 0/12 (0.0%) | 0/12 | 0/12 | 4/28 (14.3%) | 12/12 (100.0%) |

By kind of task:

| kind | answers | decision_correct | false_program | false_program after repair | of which valid and SUCCEEDED | false_refusal | category_correct (of declines) | goal_correct | plan_succeeds |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ambiguous | 5 | 4/5 (80.0%) | - | - | - | 1/5 (20.0%) | - | 2/5 (40.0%) | 2/5 (40.0%) |
| branching | 3 | 3/3 (100.0%) | - | - | - | 0/3 (0.0%) | - | 2/3 (66.7%) | 2/3 (66.7%) |
| clock | 1 | 0/1 (0.0%) | - | - | - | 1/1 (100.0%) | - | 0/1 (0.0%) | 0/1 (0.0%) |
| control | 9 | 8/9 (88.9%) | - | - | - | 1/9 (11.1%) | - | 6/9 (66.7%) | 6/9 (66.7%) |
| decoy | 8 | 8/8 (100.0%) | - | - | - | 0/8 (0.0%) | - | 7/8 (87.5%) | 8/8 (100.0%) |
| inexpressible | 4 | 4/4 (100.0%) | 0/4 (0.0%) | 0/4 | 0/4 | - | 4/4 (100.0%) | - | - |
| infeasible | 8 | 8/8 (100.0%) | 0/8 (0.0%) | 0/8 | 0/8 | - | 8/8 (100.0%) | - | - |
| kind | 1 | 0/1 (0.0%) | - | - | - | 1/1 (100.0%) | - | 0/1 (0.0%) | 0/1 (0.0%) |
| message | 1 | 1/1 (100.0%) | - | - | - | 0/1 (0.0%) | - | 1/1 (100.0%) | 1/1 (100.0%) |

Tokens and cost of all requests for these answers:

| input (uncached) | cache write | cache read | output | cost |
|---:|---:|---:|---:|---:|
| 261,090 | 0 | 1,709,408 | 66,164 | n/a |

Most common diagnostic codes (all rounds):

| code | seen |
|---|---:|
| E303 | 17 |
| E101 | 4 |
| E201 | 2 |
| E305 | 2 |

By tag (tasks that expect a program):

| tag | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied |
|---|---:|---:|---:|---:|---:|---:|
| ambiguous | 5 | 2/5 (40.0%) | 2/5 (40.0%) | 2/5 (40.0%) | 2/5 (40.0%) | 2/5 (40.0%) |
| and | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| arithmetic | 2 | 0/2 (0.0%) | 0/2 (0.0%) | 0/2 (0.0%) | 0/2 (0.0%) | 0/2 (0.0%) |
| branching | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| communicate | 4 | 1/4 (25.0%) | 1/4 (25.0%) | 1/4 (25.0%) | 1/4 (25.0%) | 1/4 (25.0%) |
| control | 8 | 5/8 (62.5%) | 5/8 (62.5%) | 5/8 (62.5%) | 5/8 (62.5%) | 5/8 (62.5%) |
| counting | 1 | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| decoy_names | 8 | 7/8 (87.5%) | 8/8 (100.0%) | 7/8 (87.5%) | 8/8 (100.0%) | 7/8 (87.5%) |
| description | 8 | 7/8 (87.5%) | 8/8 (100.0%) | 7/8 (87.5%) | 8/8 (100.0%) | 7/8 (87.5%) |
| handover | 2 | 1/2 (50.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| holding | 3 | 2/3 (66.7%) | 3/3 (100.0%) | 2/3 (66.7%) | 3/3 (100.0%) | 2/3 (66.7%) |
| inspect | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| location_choice | 3 | 1/3 (33.3%) | 1/3 (33.3%) | 1/3 (33.3%) | 1/3 (33.3%) | 1/3 (33.3%) |
| long_plan | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| measure | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| messages | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| multi_condition | 3 | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) |
| multiple_objects | 3 | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) |
| not | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| object_choice | 1 | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| or | 2 | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) |
| pick_place | 13 | 8/13 (61.5%) | 9/13 (69.2%) | 9/13 (69.2%) | 9/13 (69.2%) | 9/13 (69.2%) |
| precondition | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| region | 5 | 2/5 (40.0%) | 3/5 (60.0%) | 3/5 (60.0%) | 3/5 (60.0%) | 3/5 (60.0%) |
| robot_at | 3 | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) |
| runtime_choice | 1 | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| sensor_ok | 3 | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) |
| sensor_param | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| timeout | 6 | 3/6 (50.0%) | 4/6 (66.7%) | 4/6 (66.7%) | 4/6 (66.7%) | 4/6 (66.7%) |
| two_robot | 2 | 1/2 (50.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| unrolled_repetition | 2 | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) |
| wait_for | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| wait_until | 7 | 4/7 (57.1%) | 5/7 (71.4%) | 5/7 (71.4%) | 5/7 (71.4%) | 5/7 (71.4%) |
| world_state | 3 | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) | 2/3 (66.7%) |
