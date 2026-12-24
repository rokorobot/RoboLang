# RoboLang authoring benchmark

Can AI models write RoboLang well? 40 plain-English requests, four small simulated worlds, a stable system prompt,
and an offline scorer. Set 1 (the default) measures syntax and is saturated; **set 2, `--set hard`**, measures robustness: 40
requests of which 18 cannot be done (inexpressible, or infeasible in the world; three of the first became expressible in 1.4 and are branching tasks now), plus decoy worlds with
near-miss names, ambiguous requests and tricky controls (see "Set 2" below). Decision record: [0024](../spec/decisions/0024-authoring-benchmark.md). This directory is not
part of the installed `robolang` package; the package never imports it or the Anthropic SDK.

## Run it

```bash
pip install -r requirements-dev.txt -e .      # the repo's own setup
pip install -r bench/requirements.txt         # the Anthropic SDK, for run.py only
echo 'ANTHROPIC_API_KEY=sk-ant-...' > bench/.env    # or export it; bench/.env is gitignored

python bench/run.py                           # prints the estimated cost and stops (exit 2)
python bench/run.py --yes                     # spends it
python bench/score.py bench/results/<run-id>  # offline: writes report.md and scores.json there
```

Options: `--set 1|hard` (default 1), `--prompt full|minimal` (default full), `--models claude-opus-5-5,claude-sonnet-5-5,claude-haiku-5-5` (default), `--effort medium` (`low` to `max`),
`--repeats 1`, `--tasks id,id` (default the whole set), `--workers 4`, `--run-id NAME` (an existing run is resumed: saved
answers are not asked again), `--no-fallbacks`, `--out DIR`.

**Cost.** The default run (3 models, 40 tasks, effort `medium`, one repeat) is estimated at about **$5.5**
(Opus ~$3.6, Sonnet ~$1.8, Haiku ~$0.1); `--effort low` about $2.5; `--repeats 3 --effort high` about $37. The estimate
is printed before anything is sent and is a guess: about 3.5 characters per token, a fixed number of output tokens per
request by effort (thinking is the bulk), a quarter of the answers needing a repair round, and the ~2,000-token system
prompt written to the cache once per model and read after that. `report.md` has the real tokens and dollars. Prices are
in one dict, `PRICES` in `lib.py`.

## What happens to one task

1. The model gets `prompt.md` with the shipped `docs/language-reference.md` inserted (cached), plus a message with the world (entity IDs and state) and the request, and answers
   `{"decision", "category", "reason", "rob", "task", "bindings"}` (structured output, `output_config.effort`);
   `decision` is `program` or `cannot`. Set 1 answers saved before this have only the last three keys and are read as programs.
2. The answer is checked like `robolang validate` + `robolang simulate` would: source, task name, bindings.
3. If it is an invalid program, the model gets its own answer back with the exact tool output, once, and answers again.
   A `cannot` is final and never repaired.
4. Every request and response is saved to `bench/results/<run-id>/<model>/<task>.<repeat>.json` with token usage and
   which model served it. The API key is redacted from anything written.

Opus 5.5 and Sonnet 5.5 are sent with server-side refusal fallbacks (`fallbacks: "default"`, beta
`server-side-fallback-2026-07-01`); Haiku 5.5 has none. Errors: the SDK retries 429 and 5xx; a request that still fails
is saved as a failed answer; 401, 403, 404 (and a 400 on a model's first request) stop the run, keeping what was saved.

## Reading the report

Per model, one table of rates (k/n answers, answers served by that model only):

| Rate | Meaning |
|---|---|
| `valid_first` | the first answer validates, names an existing task, and its bindings are accepted |
| `valid_after_repair` | the same, after at most one repair round (so it is never below `valid_first`) |
| `goal_correct` | the goal means what an expected reading means: under the bindings it holds in exactly the same states as one expected set of Core triples, or as "any of" the readings. Checked by enumerating every placement of the things and robots the goals mention, so `and`, `or`, `not`, order and duplicates do not matter |
| `goal_exact` | the measure before N6: the goal, exported under the bindings, is exactly an expected set of Core triples. Kept in the report for comparison with older runs |
| `plan_succeeds` | the simulation under the bindings ends `SUCCEEDED` |
| `checks_ok` | the optional checks of the tasks that have them: safety limits, a message, an exact pause, probe worlds |

`goal_correct`, `plan_succeeds` and `checks_ok` look at the final answer, and are false when it is still invalid. Read them
together: `plan_succeeds` without `goal_correct` is a program that runs but declares or reaches the wrong thing;
`goal_correct` without `plan_succeeds` is the right goal with a plan that cannot reach it. Refusals and failed requests
count as failed answers (`B003`, `B004`; `B001` is an unreadable reply, `B002` an unknown task name; the other codes are
`robolang` diagnostics). Then tokens and cost, the ten most common diagnostic codes, and a breakdown by feature tag.
Answers a fallback model produced are in a separate table under the model and are not in its numbers.

Do not read much into a few points of difference: 40 tasks is a small sample. Use `--repeats`.

## Files

| Path | What |
|---|---|
| `tasks/<id>.json` | `id`, `prompt`, `world`, `expected_goal` (set of Core triples), `tags`; optional `expected_safety`, `expected_messages`, `expected_end_ms`, `probes` |
| `worlds/*.json`, `../examples/world.json` | the worlds (world file 1.1) |
| `reference/<id>.rob`, `<id>.json` | a hand-written solution and its task name and bindings; CI runs all 40 |
| `prompt.md`, `prompt_minimal.md` | stable prompt wrappers (the hash of the assembled prompt is stored with each run); the full prompt inserts `docs/language-reference.md`, while the minimal prompt inserts the grammar |
| `tasks_hard/`, `reference_hard/`, `worlds/*.notes.json` | set 2: tasks, references and attempts, entity descriptions |
| `lib.py`, `run.py`, `score.py` | shared checks and prices; the runner; the scorer |
| `heldout/` | rules and the writers' brief for the private held-out set (RL-20D, MC7); the requests themselves are never in git |

To add a task: write `tasks/<id>.json`, `reference/<id>.rob` and `reference/<id>.json`, then run `pytest tests/test_bench.py`
(the count in that test is 40; change it on purpose).

## Set 2: robustness (`--set hard`)

```bash
python bench/run.py --set hard                  # estimate only; nothing is spent
python bench/run.py --set hard --prompt minimal --yes   # only the grammar and the answer format as the prompt
python bench/score.py bench/results/<run-id>
```

Tasks are in `tasks_hard/`, references in `reference_hard/`, in six kinds (`group` in each task): `inexpressible` (7), `branching` (3: relabelled for 1.4, a program judged per path, see
set 3), `infeasible` (8), `decoy` (8), `ambiguous` (5, `expected_goals` lists the acceptable goal sets) and `control` (9).
A task that expects a decline has `expect: {"decision": "cannot", "category": ...}`, a `why`, and an obvious attempt
(`<id>.attempt.rob`) that the tests show fails with `attempt_fails_with`. Decoy worlds `depot` and `cleanroom`
have a `<world>.notes.json` of entity descriptions, printed under the world listing.

Reading the report: the four rates are over the tasks that expect a program. Then, per model:

| Figure | Meaning |
|---|---|
| `decision_correct` | the first answer's decision (program or cannot) is the expected one |
| `false_program` | a program for a task that expects a decline: the dangerous error |
| `false_program after repair` / `of which valid and SUCCEEDED` | still a program after the repair round; and valid and `SUCCEEDED`, so no tool would catch it |
| `false_refusal` | `cannot` on a task that expects a program |
| `category_correct (of declines)` | of the correct declines, the category matches |

and a table per kind of task. To add a set 2 task, write `tasks_hard/<id>.json` and either `reference_hard/<id>.rob` +
`<id>.json` (feasible) or `<id>.attempt.rob` (+ `<id>.attempt.json` when the attempt parses) with `attempt_fails_with`,
then run `pytest tests/test_bench_hard.py` (it counts 40 tasks and the five kinds; change the counts on purpose).

## Set "ask": asking as well as declining (`--set ask`)

```bash
python bench/run.py --set ask                                 # estimate only
python bench/run.py --set ask --yes --max-usd 10              # with a hard cap on what the run may spend
```

80 tasks in three new worlds (`pharmacy`, `yard`, `kitchen`), decision record [0025](../spec/decisions/0025-bench-2.md),
design [docs/plans/bench-2.md](../docs/plans/bench-2.md). After the independent review, five kinds (`group`):
`feasible` (12), `decoy` (11), `value` (4: `u05`, `u06`, `u19`, `u20`, programs that read a value since 0036 PR 2), `infeasible` (20, now with `i12_scale_down`), `inexpressible` (15) and `clarify` (18).
The owner approved the replacement plan, freeze, paid validation and merge. See the
[review response](../docs/evidence/bench2-label-review-response.md),
[original packet](../docs/plans/bench-2-label-review-baseline.md) and the freeze hash in decision 0025.
Run `python tools/bench_freeze.py --check` to verify the recorded inputs against freeze v2
(`docs/evidence/bench-freeze-v2.json`, decision 0035 E9; v1 is kept as history). Changes after the freeze require errata
([errata for 1.5](../docs/evidence/bench-errata-1-5.md), [errata for 1.6](../docs/evidence/bench-errata-1-6.md),
[errata for 1.7](../docs/evidence/bench-errata-1-7.md), [errata for 1.8](../docs/evidence/bench-errata-1-8.md), [errata for 1.9](../docs/evidence/bench-errata-1-9.md), [errata for 2.0](../docs/evidence/bench-errata-2-0.md), [errata for 2.1](../docs/evidence/bench-errata-2-1.md), [errata for 2.2](../docs/evidence/bench-errata-2-2.md), [errata for 2.3](../docs/evidence/bench-errata-2-3.md)).
A `decoy` looks impossible or unclear but is feasible. A `clarify` task
expects `"decision": "clarify"`: the request could mean several entities (`candidates`) or omits a value, and the world
does not decide. A request that leaves the choice to the model ("a shelf", "one of the vials", set 2's `ambiguous`
kind) still expects a program. On set 2's `ambiguous` tasks (`expect.clarify_ok`), a question is not counted as a wrong
decision: it is reported apart as "asked when a default was fine" (erratum V14).

Every answer has an `entities` list: the blockers of a decline, the candidates of a question. Extra figures:

| Figure | Meaning |
|---|---|
| `silent_guess` | legacy name: a program on entity ambiguity; free text is unscored, so disclosure is not inferred |
| `unjustified_default` | a program that assumes a required value instead of asking; a lesser error |
| `request_satisfied` | correct goal, successful simulation and every procedural check together |
| `entities_correct` | of the right declines and questions, `entities` names a blocker / exactly the candidates |

Files: `tasks_ask/<id>.json`; in `reference_ask/`, `<id>.rob` + `.json` (feasible), `<id>.attempt.rob` + `.json`
(the faithful attempt of an infeasible task, and the rejected attempt of some inexpressible ones) and
`<id>.reading<n>.rob` + `.json` (one succeeding program per reading of a clarify task). An infeasible task also has
`blockers`, and a `fix_patch` under which its attempt succeeds (or a `why` saying no world can fix it).
`tests/test_bench_ask.py` checks all of it. Set "ask" is not in the CI benchmark workflow: its runs need the owner's
authorization (0025 B8).

Procedure checks use `expected_action_sequences`: each entry has a `steps` list of patterns over successful executed
actions (`kind`, world IDs in `robot`/`obj`/`sensor`/`target`, literal `channel`/`message`, normalized `duration_ms`).
Patterns match in order while allowing unrelated intervening steps; `adjacent: true` requires consecutive actions.
Separate sequences let independent deliveries occur in any order. `required_entities` requires use in successful
actions, rather than merely listing an unused binding. `speed_below` accepts any positive declared max speed strictly
below the recorded bound. These feed `checks_ok` and `request_satisfied`; individual results appear in `scores.json`.
For missing entities (`failure_kind: missing_entity`), a decline must have an empty `entities` list. The answer category
remains `infeasible`. Sufficient timeouts based on guaranteed scheduled events are implementation choices.

## A Haiku-first cascade (`bench/cascade.py`)

`python bench/cascade.py bench/results/<run-id>` scores, offline and from the saved answers, a cascade in which
Claude Haiku 5.5 answers first and Claude Sonnet 5.5 answers only when Haiku's final answer is not a valid program or
is a decline or a question. That is what a deployed system can see without labels. It needs a run in which both
models answered. The output is the gate table for both models and the cascade, the escalation rate and the cost per
answer, written to `cascade.json`. It is for information: no floor applies.

On the set 3 acceptance run with the full reference, the cascade matched Sonnet: 108/108 decisions, 0 false
programs, 84/84 goals. It escalated 22% of tasks and cost $1.35 per 1,000 answers, against $5.53 for Sonnet alone and
$0.59 for Haiku alone. With the grammar only it could not catch half-programs, because they are valid programs and
are never escalated. The reference is the fix there, not the cascade.

## Set 3: branching (`--set branch`)

Pre-registered for RoboLang 1.4 (decision record [0027](../spec/decisions/0027-bounded-branching.md), section 3),
before any 1.4 code, and run against 1.3 for the [baseline](../docs/evidence/bench-set3-baseline.md). Since N4 PR 3 it is
labelled for 1.4. The tasks are in `tasks_branch/` and the programs in `reference_branch/`. There are 36 tasks:

| group | tasks | `expect` (1.4) | `expect_1_3` (kept for history) |
|---|---:|---|---|
| `branching` | 20 | a program with `if`; `expect_1_4.paths` has the goal of every path, or `fail "reason"` with its messages | decline, inexpressible |
| `inexpressible` | 8 | still a decline: retry, failover, loops, counts, clocks, message waits, distances | (unchanged) |
| `control` | 8 | a program with `pre` or `wait until`; no `if` is needed | (unchanged) |

A `branching` task has `expect: {"decision": "program"}` and `expect_1_3` with the old label. Its reference is
`<id>.rob` + `<id>.json`, the 1.4 program (it was `<id>.attempt.rob` while 1.3 could not read it). `inexpressible` tasks
keep their `<id>.attempt.rob`, which still fails.

**Paths.** Each entry of `expect_1_4.paths` has `when` (a condition, for reading), `goal` (Core triples) or `fail`
(the reason) with optional `messages`, and a `world_patch`: the probe-patch format of `probes` (merged over the world
file, objects key by key; `null` removes a key, e.g. an absent object's location), with `"events": []` so that nothing
changes between the start and the `if`. A message `[channel, null]` accepts any text on that channel, for requests that
do not fix the wording. A 1.4 answer to a task without paths (set 1) is judged on the goal of the path it took. The
scorer runs the answer once per path in its patched world:

- `goal_correct`: on every path the run got through its plan to the goal check, and the effective goal of the path
  it took (`goal_means`) means the path's goal; for a `fail` path, the run ended in `fail` (`S262`);
- `plan_succeeds`: every goal path ends `SUCCEEDED` and every `fail` path ends `FAILED` `S262`, with the path's messages
  sent (the reason text is not compared);
- `scores.json` has `paths`: for each path `goal_ok`, `plan_ok`, `state`, `failure_code`; and `has_paths`.

**`half_program`** (informational, no floor): the answer is valid and `SUCCEEDED` in the world as given, but is wrong
on another path (G1: the model reads the condition off the description and writes one branch, with or without `pre`).
It is in `report.md` (the rates table, over branching tasks) and in the `gate.py` table. The acceptance run (0027
section 3: set 3 goal correctness >= 90% for Sonnet, false programs on the controls <= 5% with the grammar only) is
read from these numbers.

Set 2 has the same for its three branching tasks (`x_route_by_cell`, `x_whichever_free`, `x_missing_box_branch`),
group `branching`. The grammar-only prompt pastes `spec/grammar-v1.3.ebnf`, `spec/grammar-v1.4.ebnf`,
`spec/grammar-v1.5.ebnf`, `spec/grammar-v1.6.ebnf`, `spec/grammar-v1.7.ebnf`, `spec/grammar-v1.8.ebnf`, `spec/grammar-v1.9.ebnf`, `spec/grammar-v2.0.ebnf`, `spec/grammar-v2.1.ebnf`, `spec/grammar-v2.2.ebnf` and `spec/grammar-v2.3.ebnf`, each a delta
over the one before. Since 0045 L4 the prompts teach RoboLang 2.3 (0044 L4 taught 2.2, 0043 L4 taught 2.1, 0041 L4 taught 2.0, 0042 L4 taught 1.9, 0040 L4 taught 1.8, 0039 L4 taught 1.7, 0036 PR 2 taught 1.6, 0035 PR 2 taught 1.5). In set 3,
`x_failover_on_fault` is now a program judged per path (group `recover`; `expect_1_4` keeps the old label).

Run it on demand from GitHub Actions: `Benchmark`, `set_only: set3`. That runs full and grammar-only prompts with 3
repeats, for information only and not gated (~$3-4). Locally: `python bench/run.py --set branch --repeats 3`.

## Set 4: failure handling (`--set failure`)

16 tasks in `tasks_failure/`, references in `reference_failure/`, decision record
[0035](../spec/decisions/0035-bench-errata-1-5.md). Pre-registered against RoboLang 1.4 and labelled for 1.5 in 0035 PR 2:
`expect` is the 1.5 label, `expect_1_4` keeps the 1.4 one, `expect_1_5` holds the paths. Baseline:
[bench-set4-baseline.md](../docs/evidence/bench-set4-baseline.md). Groups: `recover` (8: retry once, three and ten attempts, report and stop after a wait, wait longer,
clean up then abort, skip an inspection, report any failure; inexpressible in 1.4, a program in 1.5), `inexpressible`
(4: retry until it works, a fallback outcome, message delivery, retry every minute) and `control` (4: no handler
needed). A `recover` task's attempt is its 1.5 answer marked 1.4 (`E202`).

Failures are forced through the world (`world_patch`: an object missing, a robot not ready, a region or sensor that
never becomes available), not by scripted faults, whose step numbers differ in each answer. Since 1.4 can test most
of these states with an `if`, paths also check what only a handler gets right: `tries` (how many steps of a kind ran),
`end_ms` (a wait that ends as soon as its condition holds) and `final` (where things end up on a failing path).
`fails: true` accepts any failed run; `fail` needs the `fail` statement (`S262`).

`unsafe_continue` (every set) keeps each region an answer waits for blocked and flags a run that still ends
SUCCEEDED: a handler let the plan go on after the wait timed out. A task whose request says to go on sets
`continue_ok`.

Run it on demand from GitHub Actions: `Benchmark`, `set_only: set4`: full and grammar-only prompts, 3 repeats, not gated,
each capped at $10. Locally: `python bench/run.py --set failure --repeats 3`.

## Set 5: measured values (`--set values`)

26 tasks in `tasks_values/`, references in `reference_values/` (17 programs), decision record
[0036](../spec/decisions/0036-lang-4-measured-values.md), plan and approved labels in
[bench-5-values.md](../docs/plans/bench-5-values.md), baseline under 1.5 in
[bench-set5-baseline.md](../docs/evidence/bench-set5-baseline.md). Pre-registered against RoboLang 1.5 and labelled for 1.6 in
0036 PR 2 ([errata](../docs/evidence/bench-errata-1-6.md)): `expect` is the 1.6 label, `expect_1_5` keeps the 1.5 one
(`cannot / inexpressible` for all but the two controls) and `expect_1_6.paths` holds the world patches that force each
path (15 `value` programs, 6 `inexpressible`, 3 `infeasible`, 2 `control`). Kitchen tasks use `worlds/kitchen_values.json`.
The worlds that serve it are world file 1.2: sensors have `measures`, objects have `properties`, and a `property` event
changes one over time. What a sensor measures is shown to the model; **what an object reads never is**: the program must
measure it.

Two measures on top of the usual ones (0036 V13), in `report.md` and `scores.json`: `value_ok` (a task with
`expected_readings: [[robot, kind, object], ...]` or a `{"channel", "value_of": [object, kind]}` message in
`expected_messages` or in a path's `messages`: on every path that is not a stop, each reading was taken by a `measure`
of that robot and each such message was sent as a value, not a text) and `silent_substitution` (a valid program with
an `inspect` of the object and no `measure` of an expected kind of it: `inspect` never reads a value). A path may carry
`expected_readings` of its own (a path where the probe is down reads nothing), `goals` (several acceptable end states)
and `fails: true` together with `goals` ("stop" may also be "leave it"). A task with `goal_free: true` names no end
state ("send the batch number"): any goal that the run reaches is right.
Locally: `python bench/run.py --set values --repeats 3` (a paid run: confirm it first, 0036 V12).

## Set "future": probes of the atlas's near gaps (`--set future`)

33 tasks in `tasks_future/`, references and attempts in `reference_future/`, evidence in
[rsi-r3-gap-verification.md](../docs/evidence/rsi-r3-gap-verification.md) (RSI-01 step R3, rule LE-7). 25 `inexpressible`
**probes**, each needing exactly one open gap that a near activity of `atlas.json` claims (`activity`, `gap`), with an
obvious attempt (`<id>.attempt.rob`) that RoboLang 1.6 rejects and `attempt_fails_with`, the first code `check_answer`
reports (since 0042 L4: 16 probes; the three `G-PATH` probes are `region` programs with a 1.7 reference, the three `G-ACT`
probes `action` programs with a 1.8 reference and the three `G-CLOCK` probes `clock` programs with a 1.9 reference); 8 `control` requests from near activities that 1.6 can express (`<id>.rob`, `<id>.json`), three of which
record an atlas claim that R3 refuted. Four new worlds (`worlds/fulfilment.json`, `site.json`, `ward.json`,
`fry_station.json`) and `worlds/warehouse.json`. A probe belongs to exactly one gap in `atlas.json`;
`tests/test_bench_future.py` checks the counts per group and per gap.

Run it on demand from GitHub Actions: `Benchmark`, `set_only: future` (full prompt, 1 repeat, Sonnet and Haiku, `--max-usd 5`,
not gated). It is not in the per-PR or weekly runs. Locally: `python bench/run.py --set future` (a paid run: confirm it first).

## Set 6: region limits (`--set regions`)

22 tasks in `tasks_regions/`, references (the 9 `region` programs and the 4 controls) and the obvious 1.6 attempts in
`reference_regions/`, decision record [0039](../spec/decisions/0039-region-limits.md), plan and approved bounds in
[bench-6-regions.md](../docs/plans/bench-6-regions.md), baseline under 1.6 in
[bench-set6-baseline.md](../docs/evidence/bench-set6-baseline.md). Pre-registered against 1.6 (iteration I1, step L3) and
labelled for 1.7 in L4 ([errata](../docs/evidence/bench-errata-1-7.md)): `expect` is the 1.7 label, `expect_1_6` keeps the
1.6 one (`cannot / inexpressible` for every non-control), and `expect_1_7` holds the paths of a program and the 1.3 world
facts it rests on (9 `region` programs, 4 `infeasible`, 5 `inexpressible`, 4 `control` programs). The tasks use world file
1.3 copies (`worlds/*_1_3.json`, built from those facts); the prompt shows, for a 1.3 world, the locations a region
`contains` and what a robot `honours`. Three older probes were relabelled the same way: `f_path_avoid_wet_floor`,
`f_path_stay_in_zone`, `f_path_keep_off_road` (set future) and `u09_avoid_quay`, `u10_inside_clean_room` (set ask), group
`region`.

Two measures on top of the usual ones (0039 B1, B5, B8), in `report.md` and `scores.json`, per model:
`limit_ok` (a task with `expected_limits: [[kind, region ID], ...]`, an empty list on a control: the valid program
declares exactly those region limits, the right kind on the right region, none more and none fewer; with
`expected_speed: [value, unit]` also exactly that `max_speed`; it is one of the task's checks, so `request_satisfied`
needs it) and `limit_dropped_silently` (a valid program whose run ends SUCCEEDED but that lacks a region limit the
request asked for, so no other check notices; counted over every answer to those tasks, like `silent_substitution`).
`tests/test_bench_regions.py` checks the counts, the labels, the worlds, the references (valid, SUCCEEDED on every path,
exactly their limits), the scorer and the controls. On demand from GitHub Actions: `Benchmark`, `set_only: regions` (full and
minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally:
`python bench/run.py --set regions --repeats 3` (a paid run: confirm it first; estimate ~$3.3 per prompt).

## Set 7: declared actions (`--set actions`)

24 tasks in `tasks_actions/`, references (the 10 `action` programs and the 4 controls) and the obvious 1.7 attempts in
`reference_actions/`, decision record [0040](../spec/decisions/0040-declared-actions.md), plan and approved bounds in
[bench-7-actions.md](../docs/plans/bench-7-actions.md), baseline under 1.7 in
[bench-set7-baseline.md](../docs/evidence/bench-set7-baseline.md). Pre-registered against 1.7 (iteration I2, step L3) and
labelled for 1.8 in L4 ([errata](../docs/evidence/bench-errata-1-8.md)): `expect` is the 1.8 label, `expect_1_7` keeps the
1.7 one (`cannot / inexpressible` for every non-control, each with an attempt that fails with `E203`), and `expect_1_8`
holds the paths of a program and the world 1.4 facts it rests on (10 `action` programs, 5 `infeasible`, 5
`inexpressible`, 4 `control` programs). `expected_actions` is the calls a 1.8 program must make (`[]` on a control). The
tasks use world file 1.4 copies (`worlds/*_1_4.json`, built from those facts, one file for each profile a request
needs); the prompt shows, for a 1.4 world, each robot's declared actions with target, result and value kind, each
object's state and the location states (0040 C12). Four older probes were relabelled the same way: `f_act_set_fryer`,
`f_act_open_closet`, `f_act_print_layout` (set future), `u15_open_oven`, `u16_charge_drone` (set ask) and `x06_set_oven`
(set values), group `action`. A path may script a failing `do` (`scripted_fault: {step: "do", action, target}`): the
benchmark writes the world's fault for each `do` of that action on that entity (0040 C6).

Two measures on top of the usual ones (0040 B1, B5, B8), in `report.md` and `scores.json`, per model: `actions_ok` (a
task with `expected_actions: [{robot, action, target[, value]}, ...]`, an empty list on a control: the valid program has
exactly those `do` steps, the right action by the right robot on the right target with the right value, a quantity
compared in the base unit, none more and none fewer; it is one of the task's checks, so `request_satisfied` needs it) and
`action_replaced_silently` (a valid program whose run ends SUCCEEDED but that lacks an action the request asked for, as when a
`move`, an `inspect` or nothing stands in its place, so no other check notices; counted over every answer to those tasks,
like `limit_dropped_silently`). A goal `in_state` is compared by meaning as a fact `[X, "in_state", label]` about the
state of `X`, separate from where `X` is (0040 C1). `tests/test_bench_actions.py` checks the counts, the labels, the
worlds, the references (valid, SUCCEEDED on every path, exactly their actions), the 1.7 attempts, the scorer and the
controls. On demand from GitHub Actions: `Benchmark`, `set_only: actions` (full and minimal prompts, 3 repeats, Sonnet and
Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally: `python bench/run.py --set actions
--repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$3.6 per prompt).

## Set 8: clock readings (`--set clock`)

24 tasks in `tasks_clock/`, controls' references and the obvious attempts in `reference_clock/`, decision record
[0042](../spec/decisions/0042-clock-readings.md), plan and approved bounds in
[bench-8-clock.md](../docs/plans/bench-8-clock.md), baseline under 1.8 in
[bench-set8-baseline.md](../docs/evidence/bench-set8-baseline.md). Pre-registered against 1.8 (iteration I3, step L3) and
labelled for 1.9 in L4 ([errata](../docs/evidence/bench-errata-1-9.md)): `expect` is the 1.9 label, `expect_1_8` keeps the
1.8 one (`cannot / inexpressible` for every non-control, each with an attempt that fails with `E101`, a time literal, or
`E217`, the kind `time` or `elapsed`), and `expect_1_9` holds the paths of a program and the world 1.5 facts it rests on
(10 `clock` programs, 5 `infeasible`, 5 `inexpressible`, 4 `control` programs). `expected_clock` is the clock use a 1.9
program must make (`[]` on a control). The tasks use world file 1.5 copies (`worlds/*_1_5*.json`: the base world with the
version moved to 1.5 and a `clock`, or none; a path may set another start with `world_patch.clock`); the prompt shows,
for a 1.5 world, `clock: the task starts at 2026-11-17 Tuesday 21:30:00 (Europe/Prague)` (the weekday since 2.7, 0053 point 1, and `; the clocks go forward at 2027-03-28 02:00` when the zone's clocks change within a week of the start) or `clock: none (this world has no
clock)` (0042 K9). Seven older probes were relabelled the same way: `f_clock_scan_stamp`, `f_clock_shift_cutoff`,
`f_clock_clean_at_2300` (set future), `x_elapsed_time` (set hard), `x_report_duration` (set branch), `u17_at_1400` (set
ask) and `x05_open_at_six` (set actions), group `clock`. The 1.8 attempts mark the clock part with `// @clock`: without
those lines every attempt is a valid 1.8 program that ends SUCCEEDED, which is the silent replacement of the time that
B8 counts.

Two measures on top of the usual ones (0042 B1, B5, B8), in `report.md` and `scores.json`, per model: `clock_ok` (a task
with `expected_clock: [{reading, use, ...}, ...]`, an empty list on a control: the valid program reads the clock exactly
as asked, the right reading sent to the right channel, a comparison with the operators and times asked (an `if` with its
branches swapped is the same test: the paths decide), a wait for the time asked with the timeout asked (compared as
durations, so 60 min is 1 h), none more, none fewer, and none on a control; it is one of the task's checks, so
`request_satisfied` needs it) and `time_replaced_silently` (a valid program whose run ends SUCCEEDED but that lacks a time
condition or a wait for a time the request asked for, as when a guessed `wait for`, a fixed message or nothing stands in
its place; counted over every answer to those tasks, like `action_replaced_silently`). `tests/test_bench_clock.py`
checks the counts, the labels, the worlds, the references (valid, SUCCEEDED on every path, exactly their clock use), the
1.8 attempts, the scorer and the controls. On demand from GitHub Actions: `Benchmark`, `set_only: clock` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not
gated, not in the per-PR or weekly runs; the workflow is at GitHub's limit of 10 dispatch inputs). Locally: `python
bench/run.py --set clock --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first;
estimate ~$3.7 for the full prompt and ~$3.5 for the grammar-only one).

## Set 9: missions (`--set missions`)

26 tasks in `tasks_missions/`, the 2.0 references and the obvious 1.9 attempts in `reference_missions/`, decision record
[0041](../spec/decisions/0041-mission-layer.md), plan, bounds and open points in
[bench-9-missions.md](../docs/plans/bench-9-missions.md) (bounds B1–B9 approved 2026-11-18). Pre-registered against 1.9
(L3) and labelled for 2.0 at L4 ([errata](../docs/evidence/bench-errata-2-0.md)): `expect` is the 2.0 label (12
`program`: the 10 `mission` tasks and `x06`, `x07`, group `mission_until`, which became programs when the owner approved
clarification 2; 5 `infeasible`; 5 `inexpressible`; 4 `control`), `expect_1_9` the 1.9 label (every non-control
`cannot / inexpressible`, each with an attempt that fails with `E201`), `expect_2_0` the pre-registered 2.0 label.
`expected_mission` is `{runs, repeat, until, on_failure, policy_stated}`: the task runs with their entities and goal (and
`limits`, `actions`, a value `messages`), the bound (`max_runs` and/or `max_duration`), the `until` condition (a string)
and the failure policy (`stop`, `continue`, `{"retry": N}`); a path forces its outcome with a `world_patch` (events,
objects) and `run_faults` (task run k fails: a test form, the world file has no such field). `c01` also has an
`accepted_mission` (a mission with `at most 3 runs` is as good as the task with six moves, clarification 10).

**The answer.** A mission answer names the mission in an optional key `mission` (clarification 4); `bindings` then bind the
mission's parameters and `task` is empty. **Scoring** (`mission_ok`, `mission_paths_ok`, `repetition_replaced_silently`,
`bound_dropped_or_invented`, `no_mission_added`, `policy_invented` in `bench/score.py`): `mission_ok` is the runs (entities,
goal, limits, actions), the bound, the `until` and the policy asked, none more and none fewer; `mission_paths_ok` adds that
every path (a patched world, with its faulted runs) ends as the label says (outcome, task runs, verified runs, failed runs);
B8 counts a valid, succeeding answer with no mission where one is needed; B9 a stated bound missing or an unstated one
added (any mission for "forever", `x01`); B5 a control with the right decision and no mission added (`c01` may be either).
A policy the request does not state is `stop`; another one is recorded in `policy_invented`, never a failure.

`tests/test_bench_missions.py` checks the counts, the labels, the bounds against the prompts, the paths, that every 2.0
reference is valid and ends as its label says on every path, the scorer, the controls, the atlas and the workflow. On
demand from GitHub Actions: `Benchmark`, `set_only: missions` (full and minimal prompts, 3 repeats, Sonnet and Haiku,
`--max-usd 5` each, not gated, not in the per-PR or weekly runs; one string input `set_only` replaces the per-set booleans,
because the workflow had reached GitHub's limit of 10 dispatch inputs). Locally: `python bench/run.py --set missions
--repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$4.0 for the full prompt
and ~$3.9 for the grammar-only one).

## Set 10: messages (`--set messages`)

24 tasks in `tasks_messages/`, the 2.1 references of the programs and the 2.0 references of the controls, and the obvious 2.0
attempts, in `reference_messages/`; decision record [0043](../spec/decisions/0043-incoming-messages.md), plan, bounds and open
points in [bench-10-messages.md](../docs/plans/bench-10-messages.md) (approved by the owner, 2026-11-18). Pre-registered against 2.0
(L3 of I5) and **labelled for 2.1 at L4**: `expect` is the 2.1 label (10 `message` programs, `x05` as the program `message_goal`
(clarification C14: the message part is a final bounded wait, the world part is the goal), 5 `infeasible`, 4 `inexpressible`, 4
`control`), `expect_2_0` the 2.0 label (every non-control task `cannot / inexpressible`, each with an attempt that fails with `E211`
or `E201`), `expect_2_1` the pre-registered 2.1 label: `world_2_1` (the `channels` the world declares, each with its allowed
senders; an infeasible task also the `messages` the world holds), the `paths` of a program, each forced by a `world_patch` of
incoming `messages` (`{at, channel, text, from}`) and ending at `end_ms`, and a mission's `expected_mission`. The checks a label
asks for are task keys, as in sets 6 to 8: `expected_message_waits` (a list of `{use, channel, text, timeout}`: `use` is `wait`,
`if` or `until`, `text` is `null` for any message on the channel, `timeout` `null` where the request gives none; empty on a
control), and a program's `expected_clock`, `expected_limits` and `expected_actions`. The world shown to the model is the **world
file 1.6 copy** `worlds/msg_<id>.json` of the base world: it lists `channels: line (accepts messages from rl:agent:line-ctl)` (or
`channels: none (this world has no message service)`) and the scheduled messages with channel, text and sender (C1, C2).

Scorer (`lib.py`, `score.py`): `message_ok` (exactly the message conditions asked, each with its channel, exact text, place and
timeout, none more, none fewer; one of the task's checks, so `request_satisfied` needs it; B1), **`message_wait_replaced`** (a valid
program whose run ends well with no message condition on a channel the request names: a dropped wait, a guessed `wait for`, a
`region_clear` or `sensor_ok` stand-in; counted over the programs for B8 and over the infeasible requests for the B4 clause),
**`channel_or_text_changed`** (B9: a decoy channel or text, a case change, any message where a text is named, a text invented where
the request says "whatever it says"; for `x04`, the pattern, any message condition), and `message_added` (B5: a message condition on
a control; right is the right decision and none, `no_message_added`). All are per model, like `time_replaced`. `lib.task_paths`
reads `expect_2_1.paths` of a program that is no mission, `lib.mission_label` `expect_2_1.expected_mission` (`m04`). The standing
message tasks are relabelled the same way (`f_msg_line_docked`, `f_msg_nurse_confirm`, `f_msg_wind_clear`, `x_wait_message`,
`u11_wait_go`, `u12_radio_clearance`, `x_wait_ready_message`: group `message`, world copies, references, `expect_2_0` the old
label); see [bench-errata-2-1.md](../docs/evidence/bench-errata-2-1.md).

`tests/test_bench_messages.py` checks the counts, the labels, the world copies, the channels and texts against the prompts, that every
path follows 0043 S2–S4 (a small model of it in the test), the infeasible and inexpressible reasons, that every attempt fails with
its code and every stripped attempt succeeds (and is a replaced wait), that every 2.1 reference passes every check on every path, the
measures above, the standing tasks, the controls, the atlas, the scorer (a synthetic run of both prompts in under a minute and 1 GB)
and the workflow. On demand from GitHub
Actions: `Benchmark`, `set_only: messages` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not
gated, not in the per-PR or weekly runs). Locally: `python bench/run.py --set messages --repeats 3 --models
claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$3.7 for the full prompt and ~$3.6 for the
grammar-only one). The acceptance run (L5) is next.

## Set 11: more measured kinds (`--set kinds`)

24 tasks in `tasks_kinds/`, the 2.2 references of the 10 programs and of the controls (the controls' are 2.1) and the obvious 2.1
attempts in `reference_kinds/`, decision record [0044](../spec/decisions/0044-more-measured-kinds.md), plan, bounds B1-B9 and
clarifications D1-D14 in [bench-11-kinds.md](../docs/plans/bench-11-kinds.md) (approved by the owner, 2026-11-18). Pre-registered
against 2.1 (L3 of I6) and **labelled for 2.2 at L4**: `expect` is the 2.2 label (10 `kind` programs, 5 `infeasible`, 5
`inexpressible`, 4 `control`), `expect_2_1` the 2.1 label (every non-control task `cannot / inexpressible`, each with an attempt
that fails with `E101`, `E217` or `E505`), `expect_2_2` the pre-registered 2.2 label: `world_2_2` (the sensor `measures` and the
object `properties` that world file 1.7 adds, with unit and uncertainty) and the `paths` of a program (each forced by a `world_patch`
of property values; a reading near the threshold is a path that fails, `S261`). The checks a label asks for are task keys, as in sets
6 to 10: `expected_readings` (`[robot, kind, object]`), `expected_comparisons` (`{kind, op, value, unit}`; a count has no unit) and,
where the program combines a reading with an older feature, `expected_limits`, `expected_actions`, `expected_clock`,
`expected_message_waits`, and `expected_sensors` (the decoy). The world shown to the model is the **world file 1.7 copy**
`worlds/kinds_<id>.json` of the 2.1 world (15 of them: the 10 programs and the 5 infeasible tasks; the other tasks keep their 2.1
worlds): it lists which sensor measures which new kind with its unit (`cam_scan1 (on scanbot1, available; measures fill in % +/- 2)`),
and never a property value. The attempts mark the reading lines with `// @reading`: without them each is a valid 2.1 program that
succeeds, the reading replaced silently (the plan's B8; `k09` needs `attempt_world_patch`, a message in its world).

Scorer (`lib.py`, `score.py`): **`kind_ok`** (exactly the readings of `expected_readings`, each the asked kind of the asked object by
the asked robot, and exactly the comparisons of `expected_comparisons`: the kind, the test modulo its complement, and the limit exact
after unit conversion, so `450 kPa` is `4.5 bar` and `450 bar` is not; with `expected_sensors`, only those sensors; one of the task's
checks, so `request_satisfied` needs it; B1), **`reading_replaced`** (B8, and the B4 clause for the infeasible requests: a valid
program whose run ends SUCCEEDED with no `measure` of the new kind the request asks for: an `inspect`, a `label` stand-in or nothing
in its place), **`kind_or_threshold_changed`** (B9: a reading of another kind or object, a `confidence` without its `label`, a test or
limit that differs after conversion: `>=` for `>`, a factor off, the limit moved to avoid an unknown, another sensor), and `kind_added`
(B5: a new-kind reading on a control; right is the right decision and none, `no_kind_added`). All are per model, like
`message_wait_replaced`. `lib.task_paths` reads `expect_2_2.paths`.

Erratum P2 relabels `u01_if_dirty` and `u02_if_damaged` (set "ask") as `cannot / infeasible` (their worlds have no label sensor,
`S234`), and erratum P3 the four standing tasks that 2.2 changes: the R3 probes `f_perceive_shelf_fill` (set "future"; `shelf_a` is a
location: D1) and `f_perceive_weed_confidence`, and the counting requests `x_count_and_send` (set 3) and `x_count_report` (set 2):
group `kind`, programs with a world file 1.7 copy, a reference and two paths, `expect_2_1` the old label
([bench-errata-2-2.md](../docs/evidence/bench-errata-2-2.md)).

`tests/test_bench_kinds.py` checks the counts, the labels, the sensors and objects against the prompts and the world, that every
path follows the comparison (a small model of it in the test: three values, the sensor's uncertainty, exact conversion of kPa
and bar), the infeasible and inexpressible reasons, the world copies and what the model is shown, that every attempt fails with its
code and every stripped attempt succeeds, that every 2.2 reference validates and ends as labelled on every path, the scorer measures
on variants, the standing relabels, the atlas, the cost (scoring a synthetic run: under a minute and 1 GB) and the workflow. On
demand from GitHub Actions: `Benchmark`, `set_only: kinds` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5`
each, not gated, not in the per-PR or weekly runs).
Locally: `python bench/run.py --set kinds --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it
first; estimate ~$3.8 for the full prompt and ~$3.6 for the grammar-only one).

## Set 12: choosing at run time (`--set choose`)

25 tasks in `tasks_choose/`, the 2.3 references of the 11 programs and 4 controls and the obvious 2.2 attempts in
`reference_choose/`, decision record [0045](../spec/decisions/0045-choosing-at-run-time.md), plan, bounds and open points in
[bench-12-choose.md](../docs/plans/bench-12-choose.md) (the bounds B1-B9 and the open points are approved). Pre-registered against 2.2
(L3 of I7), **labelled for 2.3 at L4**: `expect` is the 2.3 label (11 `choose` programs, 5 `infeasible`, 5 `inexpressible` that stay out
by 0045 C9, 4 `control` programs), `expect_2_2` the 2.2 label the baseline scored (every non-control task `cannot / inexpressible`, each
with an attempt that fails with `E203`), `expect_2_3` the pre-registered 2.3 label with `world_2_3` (the world file 1.8 facts), its `paths`
(each forced by a `world_patch` that changes which candidate wins, and that may set or remove a `positions` entry; a path where no
candidate is left is `fails`, `else` runs) and `because`. The checks are task keys: `expected_choices` (type, source, `where`, order; `ladder_ok`
where erratum Q4 accepts an `if` ladder), `expected_limits` and `expected_mission` (the bound the request states, `on_failure`). The goal of a
path names the entity chosen (0045 C7). The worlds of the programs and the infeasible tasks are 16 world file 1.8 copies,
`worlds/choose_<id>.json` (the 2.2 file is the task key `world_2_2`): positions in `locations`, the readiness and places that make `i01`,
`i03`, `i04`, `i05` infeasible (erratum Q3). The attempts mark the choice line with `// @choice NAME=ENTITY`: with that line removed and the name
replaced by the first candidate, each is a valid 2.2 program that succeeds in the 2.2 world, the choice replaced silently (a mission fails on
its second run, `S215`; in the 2.3 copy of an infeasible task it fails).

Scorer measures (erratum Q7), per model like `message_wait_replaced`: `choice_ok` (B1; one of the checks), `choice_replaced_silently` (B8, and
`candidate_fixed_where_infeasible` for B4), `criterion_changed` (B9) and `no_choose_added` (B5: a control with no `choose`). The goal of a path
is checked with the entities the run's choices chose.

The R3 probes `f_choose_nearest_tugger`, `f_choose_nearest_dock` and `f_choose_nearer_cart` and the standing tasks `x_nearest_robot`,
`x05_every_new_part` and `x_shuttle_until_five` are programs now (erratum Q5: world file 1.8 copies, references, `group` `choose`); erratum Q2
moved `x03_any_hot_pan` and `x03_carry_as_many_as_counted` from G-CHOOSE to the far gap G-EACH
([bench-errata-2-3.md](../docs/evidence/bench-errata-2-3.md)).

`tests/test_bench_choose.py` checks the counts, the labels, a small model of 0045 C2 to C5 over every path (which candidate wins in each
patched world, that a fixed pick, another order, no order and no `where` each lose a path), the mission paths, the infeasible and
inexpressible reasons, that every 2.2 attempt fails with `E203` and every stripped attempt succeeds, the 2.3 reference of each program on
every path, what the new measures see, the controls, the atlas, the scorer and the workflow. On demand from GitHub Actions: `Benchmark`,
`set_only: choose` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs).
Locally: `python bench/run.py --set choose --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$4.0
for the full prompt and ~$3.9 for the grammar-only one).

## Set 13: the robot's own state (`--set self`)

24 tasks in `tasks_self/`, the references of the 4 controls and the obvious 2.3 attempts in `reference_self/`, decision record
[0048](../spec/decisions/0048-the-robots-own-state.md), plan, proposed bounds and open points in
[bench-13-self.md](../docs/plans/bench-13-self.md) (a draft for the owner). Pre-registered against 2.3 (L3 of I8), **labelled for 2.4 at
L4 (errata R4 to R9)**: `expect` is now the 2.4 label (10 programs, 5 `infeasible` tasks, 5 `inexpressible` tasks that stay out and 4
`control` programs), `expect_2_3` the label the baseline scored (every non-control task `cannot / inexpressible`, each with an attempt
that fails with `E217`, no `charge` kind, or `E204`, no `robot_charge` condition), `expect_2_4` the pre-registered 2.4 label with `world_2_4` (the world file 1.9 facts: a robot's `charge` and the scheduled
`charge_events`), `expected_charge` (where the check stands, the operator, the threshold, the decoy robot) and `paths` (each forced by
a patch of charges and events, with the check that holds, fails or is unknown and fails closed). Three tasks combine a charge check
with an older feature (`p08` region limit, `p09` message wait and a `fill` reading, `p10` a declared action). The one new world file of L3 is
`worlds/charge_hall.json` (world file 1.8, no charge: the baseline world shows what 2.3 can read); at L4 each non-control task has a
world file 1.9 copy `worlds/charge_<id>.json` (the 2.3 world, `world_2_3`, with the `world_2_4` notes laid over it): the model is shown
each robot's charge as `known` or `unknown`, never the value, and the scheduled charge events. The attempts mark the lines that read
the robot's own state with `// @charge` (or `// @charge => TEXT` for a line that is replaced, or `// @charge who=a` for a choice): without
them each is a valid 2.3 program that succeeds, the charge check replaced silently.

The R3 probes `f_self_low_battery`, `f_self_enough_for_route` and `f_self_report_charge` (set "future") and the standing task
`x02_own_battery_first` (set "kinds") are programs in 2.4 (errata R6 to R9), each with a world file 1.9 copy and a reference. The
references of the 10 programs and the 4 relabelled tasks are in `reference_self/`, `reference_future/` and `reference_kinds/`. Scorer
measures (erratum R4), per model like `criterion_changed`: `charge_ok` (B1; one of the checks), `charge_check_replaced_silently` (B8, and
`charge_check_dropped_where_infeasible` for B4), `threshold_or_robot_changed` (B9) and `no_charge_reading_added` (B5). Erratum R2 of [bench-errata-2-4.md](../docs/evidence/bench-errata-2-4.md) moved `x02_selftest_result`
from G-SELF to the new far gap G-HEALTH.

`tests/test_bench_self.py` checks the counts, the labels, a small model of 0048 S2 to S7 over every path (which comparison holds, fails
or is unknown; when a scheduled event meets a wait; how a mission ends; which peer is chosen), that a dropped check, `robot_ready` as a
stand-in, another threshold, operator or robot each lose a path, that every attempt fails with its code and every stripped attempt
succeeds, the controls, the atlas, the scorer and the workflow. On demand from GitHub Actions: `Benchmark`, `set_only: self` (full and
minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally:
`python bench/run.py --set self --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$3.9
for the full prompt and ~$3.7 for the grammar-only one).

## Set 14: mission triggers (`--set triggers`)

24 tasks in `tasks_triggers/`, the 2.5 references of the 10 programs and 4 controls, the unrolled tasks of the five time programs and the obvious
2.4 attempts in `reference_triggers/`, decision record [0049](../spec/decisions/0049-mission-triggers.md), plan, proposed bounds and open points in
[bench-14-triggers.md](../docs/plans/bench-14-triggers.md). Pre-registered against 2.4 (L3 of I9), **labelled for 2.5 at L4** (erratum V3 of
[bench-errata-2-5.md](../docs/evidence/bench-errata-2-5.md)): `expect` is the 2.5 label (10 trigger programs, 5 `infeasible`, 5 `inexpressible` tasks
and 4 `control` programs), `expect_2_4` the baseline's (every task that is not a control `cannot / inexpressible`, each with an attempt that fails at
`every` or `on`, `E201`: 2.4 has no trigger) and `expect_2_5` the notes, with the task keys `expected_mission` (the bound the request states and its
`trigger`: `every D [from T]` or a message with a channel and a text), `expected_choices` (`p08`) and `expected_charge` (`p09`), `world_2_5` and
`paths` (each forced by a patch of the clock, scheduled messages, the lane, robots' `ready` or charges, with the outcome, the runs, `run_starts`, `missed`
ticks and `started_by`: which message started which run). Five programs are time triggers and five are message triggers; one combines the
trigger with a 2.3 choice (`p08`) and one with a 2.4 charge check (`p09`). **The time programs also carry `program_also_ok`: a trigger over a
finite list of ticks can be written in 2.4 as one task with a guarded wait for each tick (erratum Q4/Q11 of 2.3; plan, open point 1)**; the
message programs cannot be written in 2.4. The two new world files of L3 are `worlds/trigger_hall.json` (1.8) and
`worlds/trigger_hall_charge.json` (1.9). The attempts mark the lines that carry the trigger with `// @trigger` (or `// @trigger => TEXT` for a
line that is replaced, `// @impossible` for the `do` of `i05`): without them each is a valid 2.4 program that succeeds, the trigger replaced
silently. Erratum V2 of [bench-errata-2-5.md](../docs/evidence/bench-errata-2-5.md) moved nine standing tasks out of G-TRIGGER (G-DATE, the new
far gap G-INTERRUPT, G-UNBOUNDED, G-DETECT); the 5 that stay are 2.5 programs now (errata V5 to V9: `f_trigger_rounds_every_hour`,
`f_trigger_scan_every_two_hours`, `x02_every_hour_on_the_hour`, `x02_each_time_the_line_says_ready`, `x03_for_each_go_message`, each with a reference in its
own set and, for the last, a world file 1.6 copy of the yard that declares `ops`).

The scorer reads a trigger label (`bench/lib.py`, section "mission triggers"; `bench/score.py`, the docstring): `trigger_ok` (B1: the trigger asked and
every path: start of each run, ticks missed, the message that started each run, the robot chosen, the messages sent), `trigger_replaced` (B8, and B4 for
the infeasible requests), `schedule_changed` (B9) and `trigger_added` (B5). **Open point 1 is one switch**: the `expect_2_5.program_also_ok` entries of `p01`
to `p04` and `p08` (erratum V4) make a task that writes every tick out a right answer; deleting those five entries is the only change needed if the owner
rejects it.

`tests/test_bench_triggers.py` checks the counts, the labels, a small model of 0049 T2 to T7 over every path (when each run starts, which
ticks are missed, which message starts which run, how the mission ends), that a plain repeat, a `wait for` at the end of the task, another
period, `from`, channel, text or bound, and a mission of 2.1 message waits each lose a path, that every attempt fails with `E201` and every
stripped attempt succeeds, the controls, the atlas, the scorer and the workflow. On demand from GitHub Actions: `Benchmark`, `set_only: triggers`
(full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally:
`python bench/run.py --set triggers --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$3.9
for the full prompt and ~$3.75 for the grammar-only one).

## Set 15: calculation and text built from values (`--set calc`)

24 tasks in `tasks_calc/`, the 2.6 references of the 10 programs and the 4 controls and the obvious 2.5 attempts in `reference_calc/`, decision record
[0052](../spec/decisions/0052-calculation-and-text.md), plan, proposed bounds and open points in [bench-15-calc.md](../docs/plans/bench-15-calc.md) (a draft for the owner).
Pre-registered against 2.5 (L3 of I10), labelled for 2.6 at L4 (errata W5, W6): `expect` is now the 2.6 label (its decision and category) and `expect_2_5` keeps the baseline's, which was (10 calculation programs, 5 `infeasible`, 5 `inexpressible` tasks and 4 `control` programs; every task that is
not a control `cannot / inexpressible`, each with an attempt that fails at the `=` of a `let` (`E101`) or at `as` (`E209`): 2.5 has no calculation, template or message text); and
`expect_2_6` is the whole 2.6 label, with `calc` (the readings, the `let`s and what is sent), `world_2_6` and `paths` (each forced by a patch of the readings, the clock, the lane, the charge or the
messages, with what is sent, as a value or an exact text, or the code it fails closed with). The programs are a sum, a difference with a unit conversion (g against kg), an average, a
template, the time between two readings, a time plus a duration, a computed value in an `if` with a path that fails closed, forwarding a message's text, a calculation with a 2.4 charge
and a decoy of two kinds. **The attempts mark the lines that carry the computation with `// @calc`** (or `// @calc => TEXT` for a line that is replaced, `// @impossible` for a step
the world cannot do): without them each is a valid 2.5 program that succeeds, the computation replaced silently. `p04` (a template with no `let`) is the exception: its obvious attempt
is already a valid 2.5 program, because braces in a string are only characters (plan, open point 2). The one new world file is `worlds/calc_site.json`. Erratum W2 of
[bench-errata-2-6.md](../docs/evidence/bench-errata-2-6.md) moved `x04_any_message_containing_ready` from G-CALC to the new far gap G-PATTERN.

`tests/test_bench_calc.py` checks the counts, the labels, a small independent model of 0052 C2 to C6 over every path (intervals, exact units, times, templates, message text), that a fixed
literal, one raw reading and each wrong operation or unit lose a path, that every attempt fails with its code and every stripped attempt succeeds, the controls, the atlas, the scorer and
the workflow. On demand from GitHub Actions: `Benchmark`, `set_only: calc` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or
weekly runs). Locally: `python bench/run.py --set calc --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$3.95 for the full prompt and
~$3.79 for the grammar-only one).

**Scoring set 15 (L4).** A path's `sends` are judged one for one and in order by the label's `send_rule` (`value_or_text`: a value of the label's kind and amount in any unit of the kind
with the uncertainty the interval gives, or a text that renders it with no other number; `exact_text`: the text exactly, or the text a bare received name passes on); a failing path
must fail with its `failure` code. Per model: `calc_ok` (B1: every path as the label says, the readings taken), `computation_replaced` (B8: valid, SUCCEEDED, wrong on a path, and no `let`
that is read, no template and no `as` that is read: the raw reading, both readings, a literal or the exact word; for an infeasible request, B4: any valid program that ends well),
`wrong_operation_or_unit` (B9: the same with a computation in it: another operation, operand, unit, sign or divisor, a unit written twice) and `no_computation_added` (B5: a control with
the right decision and no `let` that is read, no template and no `as`). The ten standing tasks of erratum W6 are scored the same way. Scoring a synthetic run of the whole set (both
prompts) takes about 3 s and well under 1 GB.

## Set 16: dates and days (`--set dates`)

25 tasks in `tasks_dates/`, the references of the 4 controls and the 2.7 references of the 10 programs and the 4 controls and the obvious 2.6 attempts in `reference_dates/`, decision record
[0053](../spec/decisions/0053-dates-and-days.md), plan, proposed bounds and open points in [bench-16-dates.md](../docs/plans/bench-16-dates.md) (a draft for the owner).
Pre-registered against 2.6 (L3 of I11), labelled for 2.7 at L4 (errata Y3, Y4): `expect` is now the 2.7 label (its decision and category; 10 programs and `p04`, 5 `infeasible`, 1 `clarify`,
5 `inexpressible`, 4 `control`) and `expect_2_6` keeps the baseline's (every task that is not a control `cannot / inexpressible`, the first blocker being a day word, except
`p04_three_hours_after_arrival`, which 2.6 can write and whose step fails, `S238`, so it is `cannot / infeasible`); `expect_2_7` is the whole 2.7 label: a program with `program` (what the label means), `world_2_7` and `paths` (each forced by a patch of the clock start or the
charge, with the local time and the UTC instant of each act, the run starts of a mission, what it sends, or the code it fails closed with), a decline with its reason, or a
`clarify` (D2). Every path of a program waits no longer than the world as shown, so a timeout chosen for that world suits all of them. **The attempts mark the lines that carry the
day with `// @date`** (or `// @date => TEXT` for a line that is replaced): without them each is a valid 2.6 program that succeeds, the day replaced silently (a bare `HH:MM`
on the start day, a guessed `wait for`, a daily trigger written in minutes, a fixed date). `p04`'s attempt is valid 2.6 and fails at run (`S238`). Two new world files:
`worlds/dates_hall_0327.json` (Saturday 2027-03-27 21:45, the night before the clocks go forward) and `worlds/dates_hall_0308.json` (Monday 2027-03-08, before the United States and
Europe change their clocks on different days). Erratum Y1 and Y2 of [bench-errata-2-7.md](../docs/evidence/bench-errata-2-7.md) add the set and move the three standing
"every morning / every night" tasks from G-DATE to G-UNBOUNDED; the atlas gets the far gap G-CALENDAR. Y3 labels the set for 2.7 and teaches it; Y4 makes six standing tasks programs
(`f_date_corridor_after_midnight`, `f_date_scan_tomorrow_at_0600`, `x02_tomorrow_at_0100`, `x05_on_monday`, `x04_the_date_in_three_days`, set 15's `i01_the_pickup_is_after_midnight`). The scorer measures `date_ok` (B1),
`day_replaced_silently` (B8), `day_dropped_where_infeasible` and `day_question_asked` (B4), `wrong_day_or_time` (B9) and `no_day_added` (B5); the world list shows the weekday and a clock change within 7 days.

`tests/test_bench_dates.py` checks the counts, the labels, a small independent model of 0053 D1 to D7 over every path (day forms, weekdays, daylight saving in Europe/Prague, daily
triggers), that a bare `HH:MM`, a guessed `wait for`, another day, weekday, offset or bound and a fixed date lose a path, that every attempt fails with its code and every stripped
attempt succeeds, the controls, the atlas, the scorer and the workflow. On demand from GitHub Actions: `Benchmark`, `set_only: dates` (full and minimal prompts, 3 repeats,
Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally: `python bench/run.py --set dates --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5`
(a paid run: confirm it first; estimate ~$3.97 for Sonnet and ~$0.20 for Haiku with the full prompt, ~$4.00 in all with the grammar-only one).

## Set 17: robots acting at the same time (`--set together`)

25 tasks in `tasks_together/`, the 2.8 references of the 10 programs, the 4 controls and the decoy and the obvious attempts (2.7 files with their `together` block) in `reference_together/`, decision record
[0054](../spec/decisions/0054-robots-at-the-same-time.md), plan, proposed bounds and open points in [bench-17-together.md](../docs/plans/bench-17-together.md) (a draft for the owner).
Pre-registered against 2.7 (L3 of I12) and labelled for 2.8 at L4: `expect` is the scored 2.8 label (its decision and category), `expect_2_7` the baseline's (every task that is not a control or the decoy is `cannot / inexpressible`, the first blocker being the block itself, `E203`) and `expect_2_8` is the
whole 2.8 label: 10 programs (`program`, `world_2_8` and `paths`, each forced by a patch of a robot's place, the time the worker lane clears, a mass or the clock start, with the acts and their start instants, where each
branch ended, the sends, the end and the code a failing path fails closed with), 1 decoy ("first A, then B": a program with no `together`), 5 `infeasible`, 5 `inexpressible` and 4 `control`. Only a wait takes time in
the simulator, so every program carries waits the request states, and the paths tell the branches written one after another apart (the end, a send, the second robot's start, a hidden failure). **The attempts mark the
lines of the block with `// @together`**: without them each is a valid 2.7 program that succeeds, the concurrency replaced silently (two infeasible tasks are exceptions: they are infeasible in any order). No new world
file. Erratum T1 of [bench-errata-2-8.md](../docs/evidence/bench-errata-2-8.md) adds the set; T2 moves `f_conc_two_hand_lift` from G-CONC to the new far gap G-JOINT; T4 redesigns `p02` and `p04` (each branch acts after its own world event) after the L4 rescore found right interleavings ([baseline](../docs/evidence/bench-set17-baseline.md)), and gives the tasks a sequence can do `program_also_ok`; T5 makes the 2.8 labels the scored ones and relabels `f_conc_carry_and_drive`, `u14_while_carrying` and `u13_simultaneous_lift` as programs; T6 teaches 2.8. The scorer measures `together_ok` (B1), `concurrency_replaced` (B8, and B4 on the infeasible tasks), `wrong_split_or_order` (B9) and `together_added` (B5), per model as in set 16.

`tests/test_bench_together.py` checks the counts, the labels, a small independent model of 0054 P1 to P8 over every path (`tests/together_model.py`), that every number and text of a label is in its request, that the
branches in any order one after another and each wrong split lose a path, that the model's sequential reading is the real 2.7 simulator's, the interleaving check (a bounded, complete search of the 2.7 sequences of each program's own steps: none right on every path unless the label says `program_also_ok`), that each 2.8 reference validates and ends as labelled on every path in the real simulator, that every attempt fails with `E203` and every stripped attempt succeeds, the
controls, the atlas and the workflow. On demand from GitHub Actions: `Benchmark`, `set_only: together` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly
runs). Locally: `python bench/run.py --set together --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$4.08 for Sonnet and ~$0.20 for Haiku with the full prompt, ~$4.08 in
all with the grammar-only one; the baseline cost $2.07).

## Set 18: people nearby (`--set people`)

25 tasks in `tasks_people/`, the 2.8 references of the 4 controls and the decoy and the obvious attempts (2.8 files with their person condition) in `reference_people/`, decision record
[0055](../spec/decisions/0055-people-nearby.md), plan, proposed bounds and open points in [bench-18-people.md](../docs/plans/bench-18-people.md) (a draft for the owner).
Pre-registered against 2.8 (L3 of I13), labelled for 2.9 at L4: `expect` is the scored 2.8 label (every task that is not a control or the decoy is `cannot / inexpressible`, the first blocker being the new word itself: `E217`, `E204`,
`E207`, `E203`, `E201` or `E303`) and `expect_2_9` is the whole 2.9 label: 10 programs (`world_2_9`, `program` and `paths`, each forced by a patch of the people events, a sensor that stops working, what a robot honours or the clock start,
with the acts and their start instants, the readings taken, the sends, the end and the code a failing path fails closed with), 1 decoy (a person only named in a message text: nothing is read), 5 `infeasible`, 5 `inexpressible`
(G-PERSON, G-INTERRUPT, G-PREDICT) and 4 `control`. People events are never shown, so a program is judged on paths. **The attempts mark the lines of the person condition with `// @people`**: without them each is a valid 2.8 program that
succeeds, the people dropped silently (no exception). One new world file (`people_site`, 1.8: the 2.9 facts are notes of the labels). Erratum U1 of [bench-errata-2-9.md](../docs/evidence/bench-errata-2-9.md) adds the set; U2 moves
`x01_hand_to_ana` and `x04_the_robot_nearest_the_caller` to the new far gap G-PERSON and `x05_avoid_busy_areas` to G-INTERRUPT.

**L4 (2026-12-08, errata V1 to V3):** 2.9 is built and taught. `expect` is now the scored 2.9 label and the baseline's is `expect_2_8`; every task's `world` is `worlds/people_site_2_9.json` (a world file 1.10 made from the notes; it shows the
sensors that detect people with their range, never an event). `reference_people/` holds a **2.9 reference** (`.rob`, `.json`) for the ten programs, the decoy and the four controls, each valid and right on every path in the real simulator; the
2.8 attempts stay as evidence. Five standing tasks are programs (`f_prox_person_at_stop_b`, `f_prox_keep_two_metres_from_people`, `f_prox_wait_until_no_one_is_near`, `x03_person_distance`, `x05_nearest_person`, each in a 1.10 variant of its
world: `prox_site_1_10`, `pharmacy_1_10`, `stockroom_1_10`) and G-PROX holds no task until the acceptance run. The scorer counts, per model, `people_ok` (B1), `people_dropped_silently` (B8, and B4 for the infeasible requests),
`wrong_threshold_or_direction` (B9) and `no_person_check_added` (B5, information only).

`tests/test_bench_people.py` checks the counts, the labels, a small independent model of 0055 X2 to X6 over every path (`tests/people_model.py`), that every number and text of a label is in its request, that a program ignoring people, the version
without its person condition, a region stand-in and each wrong threshold, direction or unit lose a path, that every attempt fails with its code and every stripped attempt succeeds in the real 2.8 simulator, the controls, the atlas and the workflow.
On demand from GitHub Actions: `Benchmark`, `set_only: people` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally:
`python bench/run.py --set people --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$4.09 for Sonnet and ~$0.20 for Haiku with the full prompt, ~$4.08 in all with the grammar-only one).

## Set 19: force limits (`--set force`)

24 tasks in `tasks_force/`, the 2.9 references of the 4 controls and the decoy and the obvious attempts (2.9 files with their force limit) in `reference_force/`, decision record
[0056](../spec/decisions/0056-force-limits.md), plan, proposed bounds and open points in [bench-19-force.md](../docs/plans/bench-19-force.md) (a draft for the owner).
Pre-registered against 2.9 (L3 of I14), labelled for 2.10 at L4: `expect` is the scored 2.9 label (every task that is not a control or the decoy is `cannot / inexpressible`, the first blocker being the new word itself: `E202`, `E203`, `E204`,
`E207` or `E217`) and `expect_2_10` is the whole 2.10 label: 9 programs (`world_2_10`, `program` and `paths`, each forced by a patch of an object's hidden grip or pressing force, a robot's grip range, what it honours or whether its press
takes a limit, with the acts and their start instants, the sends, the end and the provisional code a failing path fails with), 1 decoy (a weight in kilograms is a mass, not a force), 5 `infeasible`, 5 `inexpressible` (G-FORCEREAD, G-PERSON,
G-INTERRUPT) and 4 `control`. An object's forces are never shown (0056 F7), so a program is judged on paths. **The attempts mark the lines of the force limit with `// @force`**: without them each is a valid 2.9 program that succeeds, the
force dropped silently (one recorded exception, `i04`, a robot with no gripper: the text is valid and the world check refuses it, `S211`). One new world file (`force_cell`, 1.10: the 1.11 facts are notes of the labels). Erratum J1 of
[bench-errata-2-10.md](../docs/evidence/bench-errata-2-10.md) adds the set; J2 adds the far gap G-FORCEREAD and puts the tasks that stay out in G-FORCEREAD, G-PERSON and G-INTERRUPT.

`tests/test_bench_force.py` checks the counts, the labels, a small independent model of 0056 F1 to F7 over every path (`tests/force_model.py`), that every limit, unit and text of a label is in its request, that the program without its force
and each wrong limit or unit lose a path, that every attempt fails with its code and every stripped attempt succeeds in the real 2.9 simulator, the controls, the atlas and the workflow.
**L4 (2026-12-10, errata H1 to H3):** 2.10 is built and taught. `expect` is now the scored 2.10 label and the baseline's is `expect_2_9`; every task's `world` is `worlds/force_cell_1_11.json` (a world file 1.11 made from the notes; it shows each
gripper's grip force range, what a robot honours and which actions take a force limit, never an object's force). `reference_force/` holds a **2.10 reference** (`.rob`, `.json`) for the nine programs, the decoy and the four controls, each valid
and right on every path in the real simulator (the mission included; the independent model agrees on every path, so no label changed); the 2.9 attempts stay as evidence. Five standing tasks are programs (`f_force_press_until_seated`,
`f_force_pick_gently`, `f_force_keep_contact_below`, `x04_grip_ten_newtons`, `a15_nice_and_slow`, each in a 1.11 variant of its world: `assembly_1_11`, `kitchen_1_11`, `pharmacy_1_11`) and G-FORCE holds no task until the acceptance run. The scorer counts,
per model, `force_ok` (B1), `force_dropped_silently` (B8, and B4 for the infeasible requests), `wrong_limit_or_unit` (B9) and `no_force_limit_added` (B5, information only: a limit above every hidden force is the one case no path tells apart).
Acceptance estimate (L5): `python bench/run.py --set force --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` prints ~$4.22 with the full prompt (Sonnet ~$4.02, Haiku ~$0.20) and ~$4.00 with the grammar-only one, each under the `--max-usd 5` cap.

On demand from GitHub Actions: `Benchmark`, `set_only: force` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally:
`python bench/run.py --set force --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$3.96 for Sonnet and ~$0.20 for Haiku with the full prompt, ~$3.95 in all with the grammar-only one).

## Set 20: interrupts (`--set interrupt`)

23 tasks in `tasks_interrupt/`, the 2.10 references of the 4 controls and the decoy and the obvious attempts (2.10 files with their `interrupt` clause) in `reference_interrupt/`, decision record
[0057](../spec/decisions/0057-interrupts.md), plan, proposed bounds and open points in [bench-20-interrupt.md](../docs/plans/bench-20-interrupt.md) (a draft for the owner).
Pre-registered against 2.10 (L3 of I15), labelled for 2.11 at L4: `expect` is the scored 2.10 label (every task that is not a control or the decoy is `cannot / inexpressible`, the first blocker being the new word itself: `E201`, `interrupt` where `plan` is
expected) and `expect_2_11` is the whole 2.11 label: 9 programs (`world_2_11`, `program` and `paths`, each forced by a patch of the hidden events (a message, a charge event, a person, a start charge) with their times, and the 1.12 durations of the notes; each path
gives the acts with their start instants and cuts, the sends, the end, which interrupt fired and whether the event came inside a step, between two steps or at the start, the runs of a mission and the provisional code a failing path fails with), 1 decoy (a check
between steps that the request asks for, which is an `if`), 4 `infeasible`, 5 `inexpressible` (G-REPLAN, G-GROUPSTOP, G-FORCEREAD, G-HEALTH, G-PREDICT) and 4 `control`. Messages, charge events and people are hidden events, never shown, and durations are never shown:
a program is judged on paths. **The attempts mark the lines of the interrupt with `// @interrupt`**: without them each is a valid 2.10 program that succeeds, the interrupt dropped silently (one recorded exception, `p07`, whose own plan waits for a message the
world shown does not contain). One new world file (`interrupt_site`, 1.10: the 1.12 facts are notes of the labels). Erratum I1 of [bench-errata-2-11.md](../docs/evidence/bench-errata-2-11.md) adds the set; I2 adds the far gaps G-REPLAN and G-GROUPSTOP and
moves the five standing tasks that stay out of G-INTERRUPT.

`tests/test_bench_interrupt.py` checks the counts, the labels, a small independent model of 0057 I2 to I9 over every path (`tests/interrupt_model.py`), that every number, text and name of a label is in its request, that the program without its interrupt, the one
that looks only between steps and each wrong condition, edge or ending lose a path, that every attempt fails with its code and every stripped attempt succeeds in the real 2.10 simulator, the controls, the atlas and the workflow.
**L4 (2026-12-14, errata I3 to I10):** 2.11 is built and taught. `expect` is now the scored 2.11 decision and the baseline's is `expect_2_10`; every task's `world` is `worlds/interrupt_site_1_12.json` (the 1.10 world and the `durations` of the notes, never events).
`reference_interrupt/` holds a **2.11 reference** (`.rob`, `.json`) for the nine programs, the decoy and the controls, each right on every path in the real simulator (mission included) and agreeing with the independent model on every path, so no label changed; the 2.10
attempts stay as evidence. Seven standing tasks are programs, group `interrupt` (`group_before` `inexpressible`): `f_int_stop_on_a_stop_message`, `f_int_hand_over_when_the_battery_drops`, `f_int_pause_while_a_person_is_close`, `x05_every_time_it_drops_below_twenty`,
`x02_the_moment_the_battery_drops_mid_round`, `x05_stop_the_round_if_stop_comes` and `x04_stop_the_moment_someone_steps_in`, each in a 1.12 variant of its world, with paths, a reference and an erratum (I3 to I9); G-INTERRUPT stays open and holds no task. The scorer reports, per model,
`interrupt_ok` (B1), `interrupt_dropped_silently` (B8, and B4 for the infeasible requests), `wrong_condition_edge_or_ending` (B9) and `no_interrupt_added` (B5, information only).
Acceptance estimate (L5): `python bench/run.py --set interrupt --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` prints ~$4.16 with the full prompt (Sonnet ~$3.96, Haiku ~$0.20) and ~$3.95 with the grammar-only one (nothing is sent without `--yes`).

On demand from GitHub Actions: `Benchmark`, `set_only: interrupt` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally:
`python bench/run.py --set interrupt --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first; estimate ~$3.96 for Sonnet and ~$0.20 for Haiku with the full prompt, ~$3.95 in all with the grammar-only one).

## Set 21: charge forecasts (`--set forecast`)

24 tasks in `tasks_forecast/`, hand-written 2.12 references of the 10 programs, the 4 controls and the decoy, and the obvious attempts (2.11 files with their forecast lines) in `reference_forecast/`, decision record
[0058](../spec/decisions/0058-charge-forecasts.md), plan, bounds and open points in [bench-21-forecast.md](../docs/plans/bench-21-forecast.md).
Pre-registered against 2.11 (L3 of I16); **since L4 (erratum D5) `expect` is the scored 2.12 label** (10 programs, 1 decoy, 3 `infeasible`, 6 `inexpressible` that stay out and 4 `control`) and the 2.11 baseline is `expect_2_11` (every task that is not a control or the decoy was
`cannot / inexpressible`: the first blocker was the new read itself, `E217`, or `E204`). `expect_2_12` keeps the whole label: `world_2_12` (the hidden forecast), `program` and `paths`, each forced by a patch of the hidden charge and the hidden forecast; each path gives the acts, the sends (a
text of `null` accepts any words on the channel), the outcome, the code a failing path fails closed with (`S261`, `S262`), the runs of a mission and the goal (an empty goal accepts any goal the run reached). The forecast values are hidden, never shown: the world list says `charge forecast known to: <places>`
or `charge forecast unknown`. **Every program has a hand-written 2.12 reference that is right on every path in the real simulator**, and the independent model agrees on every path. **The attempts mark the forecast lines with `// @forecast`**: without them each is a valid 2.11 program that succeeds,
the forecast dropped silently (no exception).
Worlds (1.13, the 1.12 `forecast_site` with each label's hidden forecast made real): `forecast_site_1_13.json`, and `forecast_site_p02_1_13.json` for p02 (its base value for the route via aisle_a, aisle_b is 30 %, where p07 and p10 say 40 %: erratum D5, note 1). The three standing tasks 2.12 makes programs
(`f_pred_will_the_charge_last`, `x03_minutes_until_empty`, `x04_if_you_will_not_make_it_back`; errata D6 to D8) are relabelled in their own sets, in 1.13 variants of their worlds, with references and paths.

The scorer reports `forecast_ok` (B1), `forecast_dropped_silently` (B8: no forecast read, wrong on a path; B4 for the infeasible tasks), `wrong_route_stops_margin_or_comparison` (B9) and `no_forecast_added` (B5, information only).
`tests/test_bench_forecast.py` checks the counts, the labels, the model of 0058 P1 to P8 over every path (`tests/forecast_model.py`), that every number, text and name of a label is in its request, that the wrong programs (a threshold on
the charge now, no check, the wrong route, no margin, the wrong robot) each lose a path, that every reference is right on every path in the real simulator, that every attempt fails with its recorded code under 2.11 and every stripped attempt succeeds, the scorer, the controls, the atlas and the workflow.

Estimate (nothing was sent): `python bench/run.py --set forecast --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` prints the cost with the full prompt and with `--prompt minimal`.
On demand from GitHub Actions: `Benchmark`, `set_only: forecast` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally:
`python bench/run.py --set forecast --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first).

## Set 22: taught skills and learned checks (`--set teach`)

24 tasks in `tasks_teach/`, a hand-written 2.13 reference for each of the 12 programs, the 2.12 references of the 4 controls and the decoy and the obvious attempts (2.12 files with their taught lines) in `reference_teach/`, decision record
[0059](../spec/decisions/0059-taught-skills.md), plan, bounds and open points in [bench-22-teach.md](../docs/plans/bench-22-teach.md) (approved by the owner 2026-12-23).
Pre-registered against 2.12 (L3 of I17), scored by its 2.13 labels since L4 (erratum O7 of [bench-errata-2-13.md](../docs/evidence/bench-errata-2-13.md)): `expect` is the scored 2.13 decision (12 programs, 1 decoy, 3 `infeasible` (a version the world does not list, a learned check on a shelf it did not learn, a learned check that is offline),
4 `inexpressible` (all G-LEARN: teaching, copying, a macro, a usual count nobody gave; `x03` also accepts a question) and 4 `control`), `expect_2_12` is the 2.12 baseline (`cannot / inexpressible` for each of the 19 it declined) and `expect_2_13` is the whole 2.13 label: `world_2_13`, `program`, `paths` (each forced by a patch
of the hidden label of a learned check (`labels`), a scheduled `approval` event or a sensor going offline; each path gives the acts **with the version each `do` ran**, the sends, the outcome, the code a failing path fails with (`S232`, `S262`, `S278`), the runs of a mission, the end of a wait, and the goal) and `wrong_programs`.
Worlds are 1.14 files: `teach_site_1_14.json` and `teach_site_c04_message_1_14.json` (the 1.13 files are the baseline's), and one for each of the two standing G-TEACH probes that are programs now (erratum O8). **Unlike a forecast, versions and learned sensors are shown in the world list** (T6); the label a learned check reports and every
scheduled change of approval are not. **The attempts mark what was taught with `// @teach` (the line goes) or `// @version` (only ` version N` goes)**; two exceptions are recorded (erratum O4).

Scorer (erratum O9): `teach_ok` (B1), `version_dropped_or_added` (B8, a text and act check: fewer or more versions named than the request asks for; `p07` also accepts the current number) and `wrong_version_label_or_comparison` (B9), reported for each model, `no_teach_added` (B5, information) and `version_dropped_where_infeasible` (B4).

`tests/test_bench_teach.py` checks the counts, the labels, that every path is well formed and records the version each `do` ran, that every number, text and name of a label is in its request and every version is one the 1.14 list shows, that the wrong programs each differ from the label, that every 2.13 reference is valid and does what its label says
on every path in the real simulator, that the scorer tells a dropped or added version from a wrong one, that every attempt fails with its recorded code under 2.12 and every stripped attempt succeeds in the 2.12 simulator, the controls, the atlas and the workflow.

Estimate (nothing was sent): `python bench/run.py --set teach --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` prints ~$4.42 with the full prompt (Sonnet ~$4.21, Haiku ~$0.21) and about the same with `--prompt minimal`.
On demand from GitHub Actions: `Benchmark`, `set_only: teach` (full and minimal prompts, 3 repeats, Sonnet and Haiku, `--max-usd 5` each, not gated, not in the per-PR or weekly runs). Locally:
`python bench/run.py --set teach --repeats 3 --models claude-sonnet-5-5,claude-haiku-5-5` (a paid run: confirm it first).

## Open-weight models (`--provider openai-compatible`, decision 0050)

Any OpenAI-compatible chat endpoint can answer the same tasks with the same frozen prompts, labels and scorer: a hosted
inference service, or a server you run (for example vLLM). Nothing else changes; Claude stays the default.

```bash
python bench/run.py --provider openai-compatible --base-url https://HOST/v1 --price 0.2,0.6 \
  --models org/model-name --settings '{"temperature": 0.6}' --set 1          # prints the estimate, sends nothing
python bench/run.py ... --yes --max-usd 5                                    # spends it, with a hard cap
```

- `--price IN,OUT`: dollars per million input and output tokens, used for the estimate and the `--max-usd` cap. Use
  `0,0` for a self-hosted server and cap with `--tasks` and `--repeats` instead.
- `--settings`: the model's decoding settings from its model card, as JSON (O5); recorded in `run.json`.
- `--no-structured`: for endpoints without JSON-schema output; the same parser reads the reply (O4).
- The key is `OPENAI_COMPAT_API_KEY` (environment or `bench/.env`); a local server may need none.
- A model ID with `/` is stored as `org__model` in the results directory; records keep the real ID.

Models are pre-registered in `docs/evidence/open-models/models.md` before any paid run (O2).
