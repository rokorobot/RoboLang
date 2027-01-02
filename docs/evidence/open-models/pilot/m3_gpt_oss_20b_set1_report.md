# RoboLang authoring benchmark: m3_gpt_oss_20b_set1

Effort medium, 1 repeat(s), 40 task(s), prompt sha256 62f08ffb8722, refusal fallbacks disabled (Claude Haiku 5.5 has none).
Scored offline by bench/score.py from the saved answers; no judge model. Rates are k/n answers.

## Summary (answers served by the requested model)

| model | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied | cost |
|---|---:|---:|---:|---:|---:|---:|---:|
| openai/gpt-oss-20b | 40 | 29/40 (72.5%) | 35/40 (87.5%) | 32/40 (80.0%) | 34/40 (85.0%) | 31/40 (77.5%) | n/a |

## openai/gpt-oss-20b

40 answer(s) served by openai/gpt-oss-20b.

| measure | answers | rate |
|---|---:|---:|
| valid_first | 29/40 | 29/40 (72.5%) |
| valid_after_repair | 35/40 | 35/40 (87.5%) |
| goal_correct | 32/40 | 32/40 (80.0%) |
| plan_succeeds | 34/40 | 34/40 (85.0%) |
| request_satisfied | 31/40 | 31/40 (77.5%) |
| goal_exact (triples equal, before N6) | 26/40 | 26/40 (65.0%) |
| checks_ok (tasks with optional checks) | 16/20 | 16/20 (80.0%) |
| value_ok (every non-stopping path took the reading and sent the value as asked) | 1/1 | 1/1 (100.0%) |
| silent_substitution (`inspect` of the object, no `measure` of it, where a reading was asked; all answers to those tasks) | 0/1 | 0/1 (0.0%) |
| unsafe_continue (a wait forced to time out, still SUCCEEDED; answers that wait) | 0/6 | 0/6 (0.0%) |

Tokens and cost of all requests for these answers:

| input (uncached) | cache write | cache read | output | cost |
|---:|---:|---:|---:|---:|
| 467,856 | 0 | 1,580,544 | 84,234 | n/a |

Most common diagnostic codes (all rounds):

| code | seen |
|---|---:|
| E303 | 15 |
| E208 | 2 |
| E101 | 1 |
| E201 | 1 |
| S234 | 1 |

By tag:

| tag | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied |
|---|---:|---:|---:|---:|---:|---:|
| and | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| communicate | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| handover | 4 | 3/4 (75.0%) | 4/4 (100.0%) | 3/4 (75.0%) | 4/4 (100.0%) | 3/4 (75.0%) |
| holding | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 3/4 (75.0%) | 4/4 (100.0%) | 3/4 (75.0%) |
| implied_precondition | 1 | 0/1 (0.0%) | 1/1 (100.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| implied_step | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| inspect | 6 | 4/6 (66.7%) | 5/6 (83.3%) | 5/6 (83.3%) | 5/6 (83.3%) | 5/6 (83.3%) |
| long_plan | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| measure | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| multi_condition | 6 | 5/6 (83.3%) | 5/6 (83.3%) | 4/6 (66.7%) | 5/6 (83.3%) | 4/6 (66.7%) |
| multiple_objects | 4 | 3/4 (75.0%) | 3/4 (75.0%) | 2/4 (50.0%) | 3/4 (75.0%) | 2/4 (50.0%) |
| multiple_sensors | 1 | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| no_gripper | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| not | 1 | 0/1 (0.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| object_at | 2 | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) | 1/2 (50.0%) |
| or | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| pick_place | 21 | 16/21 (76.2%) | 17/21 (81.0%) | 16/21 (76.2%) | 16/21 (76.2%) | 15/21 (71.4%) |
| precondition | 8 | 6/8 (75.0%) | 7/8 (87.5%) | 7/8 (87.5%) | 7/8 (87.5%) | 6/8 (75.0%) |
| region | 12 | 9/12 (75.0%) | 12/12 (100.0%) | 11/12 (91.7%) | 12/12 (100.0%) | 10/12 (83.3%) |
| robot_at | 15 | 11/15 (73.3%) | 14/15 (93.3%) | 13/15 (86.7%) | 14/15 (93.3%) | 13/15 (86.7%) |
| robot_ready | 1 | 0/1 (0.0%) | 1/1 (100.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| safety | 4 | 2/4 (50.0%) | 2/4 (50.0%) | 2/4 (50.0%) | 2/4 (50.0%) | 2/4 (50.0%) |
| sensor_ok | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| sensor_param | 7 | 5/7 (71.4%) | 6/7 (85.7%) | 6/7 (85.7%) | 6/7 (85.7%) | 6/7 (85.7%) |
| single_robot | 11 | 11/11 (100.0%) | 11/11 (100.0%) | 11/11 (100.0%) | 11/11 (100.0%) | 10/11 (90.9%) |
| timeout | 4 | 3/4 (75.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| tricky | 8 | 3/8 (37.5%) | 6/8 (75.0%) | 5/8 (62.5%) | 5/8 (62.5%) | 5/8 (62.5%) |
| tricky_synonym | 4 | 3/4 (75.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| two_robot | 4 | 3/4 (75.0%) | 4/4 (100.0%) | 3/4 (75.0%) | 4/4 (100.0%) | 3/4 (75.0%) |
| units_in_words | 6 | 2/6 (33.3%) | 4/6 (66.7%) | 4/6 (66.7%) | 4/6 (66.7%) | 4/6 (66.7%) |
| wait_for | 1 | 0/1 (0.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| wait_until | 7 | 5/7 (71.4%) | 7/7 (100.0%) | 6/7 (85.7%) | 7/7 (100.0%) | 6/7 (85.7%) |
