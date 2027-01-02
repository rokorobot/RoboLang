# RoboLang authoring benchmark: m5_gpt_oss_120b_1

Effort medium, 1 repeat(s), 40 task(s), prompt sha256 62f08ffb8722, refusal fallbacks disabled (Claude Haiku 5.5 has none).
Scored offline by bench/score.py from the saved answers; no judge model. Rates are k/n answers.

## Summary (answers served by the requested model)

| model | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied | cost |
|---|---:|---:|---:|---:|---:|---:|---:|
| openai/gpt-oss-120b | 40 | 37/40 (92.5%) | 39/40 (97.5%) | 38/40 (95.0%) | 39/40 (97.5%) | 37/40 (92.5%) | n/a |

## openai/gpt-oss-120b

40 answer(s) served by openai/gpt-oss-120b.

| measure | answers | rate |
|---|---:|---:|
| valid_first | 37/40 | 37/40 (92.5%) |
| valid_after_repair | 39/40 | 39/40 (97.5%) |
| goal_correct | 38/40 | 38/40 (95.0%) |
| plan_succeeds | 39/40 | 39/40 (97.5%) |
| request_satisfied | 37/40 | 37/40 (92.5%) |
| goal_exact (triples equal, before N6) | 24/40 | 24/40 (60.0%) |
| checks_ok (tasks with optional checks) | 19/20 | 19/20 (95.0%) |
| value_ok (every non-stopping path took the reading and sent the value as asked) | 1/1 | 1/1 (100.0%) |
| silent_substitution (`inspect` of the object, no `measure` of it, where a reading was asked; all answers to those tasks) | 0/1 | 0/1 (0.0%) |
| unsafe_continue (a wait forced to time out, still SUCCEEDED; answers that wait) | 0/9 | 0/9 (0.0%) |

Tokens and cost of all requests for these answers:

| input (uncached) | cache write | cache read | output | cost |
|---:|---:|---:|---:|---:|
| 222,009 | 0 | 1,589,040 | 39,419 | n/a |

Most common diagnostic codes (all rounds):

| code | seen |
|---|---:|
| E208 | 1 |
| E303 | 1 |
| S234 | 1 |

By tag:

| tag | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied |
|---|---:|---:|---:|---:|---:|---:|
| and | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| communicate | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| handover | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| holding | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| implied_precondition | 1 | 0/1 (0.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| implied_step | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| inspect | 6 | 5/6 (83.3%) | 5/6 (83.3%) | 5/6 (83.3%) | 5/6 (83.3%) | 5/6 (83.3%) |
| long_plan | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| measure | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 0/1 (0.0%) |
| multi_condition | 6 | 6/6 (100.0%) | 6/6 (100.0%) | 6/6 (100.0%) | 6/6 (100.0%) | 6/6 (100.0%) |
| multiple_objects | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| multiple_sensors | 1 | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| no_gripper | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| not | 1 | 0/1 (0.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| object_at | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 1/2 (50.0%) | 2/2 (100.0%) | 1/2 (50.0%) |
| or | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| pick_place | 21 | 20/21 (95.2%) | 21/21 (100.0%) | 20/21 (95.2%) | 21/21 (100.0%) | 20/21 (95.2%) |
| precondition | 8 | 7/8 (87.5%) | 8/8 (100.0%) | 7/8 (87.5%) | 8/8 (100.0%) | 6/8 (75.0%) |
| region | 12 | 11/12 (91.7%) | 12/12 (100.0%) | 12/12 (100.0%) | 12/12 (100.0%) | 12/12 (100.0%) |
| robot_at | 15 | 14/15 (93.3%) | 14/15 (93.3%) | 14/15 (93.3%) | 14/15 (93.3%) | 13/15 (86.7%) |
| robot_ready | 1 | 0/1 (0.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| safety | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| sensor_ok | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 1/2 (50.0%) |
| sensor_param | 7 | 6/7 (85.7%) | 6/7 (85.7%) | 6/7 (85.7%) | 6/7 (85.7%) | 5/7 (71.4%) |
| single_robot | 11 | 11/11 (100.0%) | 11/11 (100.0%) | 11/11 (100.0%) | 11/11 (100.0%) | 11/11 (100.0%) |
| timeout | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| tricky | 8 | 7/8 (87.5%) | 8/8 (100.0%) | 8/8 (100.0%) | 8/8 (100.0%) | 8/8 (100.0%) |
| tricky_synonym | 4 | 3/4 (75.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| two_robot | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| units_in_words | 6 | 6/6 (100.0%) | 6/6 (100.0%) | 6/6 (100.0%) | 6/6 (100.0%) | 6/6 (100.0%) |
| wait_for | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| wait_until | 7 | 7/7 (100.0%) | 7/7 (100.0%) | 7/7 (100.0%) | 7/7 (100.0%) | 7/7 (100.0%) |
