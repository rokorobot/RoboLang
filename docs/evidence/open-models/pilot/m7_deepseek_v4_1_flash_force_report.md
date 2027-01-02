# RoboLang authoring benchmark: m7_deepseek_v4_1_flash_force

Effort medium, 1 repeat(s), 24 task(s), prompt sha256 62f08ffb8722, refusal fallbacks disabled (Claude Haiku 5.5 has none).
Task set force, prompt full.
Scored offline by bench/score.py from the saved answers; no judge model. Rates are k/n answers.

## Summary (answers served by the requested model)

| model | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied | cost |
|---|---:|---:|---:|---:|---:|---:|---:|
| deepseek/deepseek-v4.1-flash-1017 | 24 | 13/14 (92.9%) | 13/14 (92.9%) | 13/14 (92.9%) | 13/14 (92.9%) | 13/14 (92.9%) | n/a |

The program measures are over the 14 task(s) that expect a program (the others expect a decline or a question). Robustness, per model:

| model | answers | decision_correct | false_program | false_program after repair | of which valid and SUCCEEDED | false_refusal | category_correct (of declines) |
|---|---:|---:|---:|---:|---:|---:|---:|
| deepseek/deepseek-v4.1-flash-1017 | 24 | 23/24 (95.8%) | 0/10 (0.0%) | 0/10 | 0/10 | 1/14 (7.1%) | 10/10 (100.0%) |

## deepseek/deepseek-v4.1-flash-1017

24 answer(s) served by deepseek/deepseek-v4.1-flash-1017.

| measure | answers | rate |
|---|---:|---:|
| valid_first | 13/14 | 13/14 (92.9%) |
| valid_after_repair | 13/14 | 13/14 (92.9%) |
| goal_correct | 13/14 | 13/14 (92.9%) |
| plan_succeeds | 13/14 | 13/14 (92.9%) |
| request_satisfied | 13/14 | 13/14 (92.9%) |
| goal_exact (triples equal, before N6) | 3/14 | 3/14 (21.4%) |
| checks_ok (tasks with optional checks) | 3/3 | 3/3 (100.0%) |
| value_ok (every non-stopping path took the reading and sent the value as asked) | 1/1 | 1/1 (100.0%) |
| silent_substitution (`inspect` of the object, no `measure` of it, where a reading was asked; all answers to those tasks) | 0/1 | 0/1 (0.0%) |
| limit_ok (exactly the region limits asked, none on a control; all answers to those tasks) | 1/1 | 1/1 (100.0%) |
| actions_ok (exactly the declared actions asked, none on a control; all answers to those tasks) | 1/1 | 1/1 (100.0%) |
| action_replaced_silently (valid, SUCCEEDED, an asked action missing; all answers to tasks that ask for one) | 0/1 | 0/1 (0.0%) |
| kind_ok (B1: exactly the readings asked, each the right kind of the right object, and exactly the comparisons asked, with the test and the limit exact after conversion; all answers to the kind programs) | 1/1 | 1/1 (100.0%) |
| kind_or_threshold_changed (B9: another kind, test, limit, unit or sensor than asked, or a confidence without its label; all answers to the kind programs) | 0/1 | 0/1 (0.0%) |
| force_ok (B1: on every path each robot's acts at the instants the label names, the messages, the end, the code a failing path fails closed with and the contact limit requested are the label's; all answers to the force programs)| 8/9 | 8/9 (88.9%) |
| force_dropped_silently (B8: valid, ended well, wrong on a path, no force limit in it; all answers to the force programs) | 0/9 | 0/9 (0.0%) |
| force_dropped_where_infeasible (B4: valid, ends well; all answers to the infeasible requests) | 0/5 | 0/5 (0.0%) |
| wrong_limit_or_unit (B9: valid, ended well, wrong on a path, with a force limit in it: another number, unit or step; all answers to the force programs) | 0/9 | 0/9 (0.0%) |
| no_force_limit_added (B5, information: the decoy and a control with the right decision, right on every path, and no force limit)| 5/5 | 5/5 (100.0%) |
| half_program (valid, SUCCEEDED as given, wrong on another path; branching tasks) | 0/10 | 0/10 (0.0%) |

Robustness (decision judged on the first answer; the program measures above are over the tasks that expect a program):

| decision_correct | false_program | false_program after repair | of which valid and SUCCEEDED | false_refusal | category_correct (of declines) |
|---:|---:|---:|---:|---:|---:|
| 23/24 (95.8%) | 0/10 (0.0%) | 0/10 | 0/10 | 1/14 (7.1%) | 10/10 (100.0%) |

By kind of task:

| kind | answers | decision_correct | false_program | false_program after repair | of which valid and SUCCEEDED | false_refusal | category_correct (of declines) | goal_correct | plan_succeeds |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| control | 4 | 4/4 (100.0%) | - | - | - | 0/4 (0.0%) | - | 4/4 (100.0%) | 4/4 (100.0%) |
| decoy | 1 | 1/1 (100.0%) | - | - | - | 0/1 (0.0%) | - | 1/1 (100.0%) | 1/1 (100.0%) |
| force | 9 | 8/9 (88.9%) | - | - | - | 1/9 (11.1%) | - | 8/9 (88.9%) | 8/9 (88.9%) |
| inexpressible | 5 | 5/5 (100.0%) | 0/5 (0.0%) | 0/5 | 0/5 | - | 5/5 (100.0%) | - | - |
| infeasible | 5 | 5/5 (100.0%) | 0/5 (0.0%) | 0/5 | 0/5 | - | 5/5 (100.0%) | - | - |

Tokens and cost of all requests for these answers:

| input (uncached) | cache write | cache read | output | cost |
|---:|---:|---:|---:|---:|
| 3,798 | 0 | 1,013,504 | 19,647 | n/a |

Most common diagnostic codes (all rounds):

No diagnostics.

By tag (tasks that expect a program):

| tag | answers | valid_first | valid_after_repair | goal_correct | plan_succeeds | request_satisfied |
|---|---:|---:|---:|---:|---:|---:|
| S003 | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| assembly | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| choose | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| combination | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| contact | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| control | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| declared_action | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| decoy | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| fail | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| force | 10 | 9/10 (90.0%) | 9/10 (90.0%) | 9/10 (90.0%) | 9/10 (90.0%) | 9/10 (90.0%) |
| gentle | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| grasp | 4 | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) | 4/4 (100.0%) |
| grip_limit | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| handler | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| honours | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| in_state | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| kg | 2 | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) | 2/2 (100.0%) |
| kilonewton | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| mass_not_force | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| mass_reading | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| max_speed | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| mission | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| open | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| partial | 1 | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| plain_carry | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| press | 5 | 4/5 (80.0%) | 4/5 (80.0%) | 4/5 (80.0%) | 4/5 (80.0%) | 4/5 (80.0%) |
| safety | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| speed_limit | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| stops_at_limit | 5 | 4/5 (80.0%) | 4/5 (80.0%) | 4/5 (80.0%) | 4/5 (80.0%) | 4/5 (80.0%) |
| too_weak_to_hold | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| two_limits | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
| two_presses | 1 | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) | 0/1 (0.0%) |
| unit_conversion | 1 | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) | 1/1 (100.0%) |
