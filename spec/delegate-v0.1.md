# `robolang delegate` v0.1 — a goal crosses the wire, a robot runs its own plan, a verified outcome comes back

**Status:** implemented in `src/robolang/delegate.py`; decision [0020](decisions/0020-delegate.md).
A task that binds a second robot also has a peer, with commitment, lease and custody:
[delegate v0.2](delegate-v0.2.md), decision [0022](decisions/0022-delegate-custody-and-leases.md). This document
describes the delegation of a task with one robot, whose records stay version 0.1.
**Plan:** [`docs/plans/goals-and-core-bridge.md`](../docs/plans/goals-and-core-bridge.md), phases 4 and 5.
**Builds on:** [export-goal](export-goal-v0.1.md), [simulation](simulation-v1.0.md) sections 3 and 10,
[Core 0.1](core-v0.1.md) sections 3, 4, 5.9, 5.10 and 8, decisions R3 (plans never travel) and
[0008](decisions/0008-core-sequencing-per-recipient.md) (sequence per sender, recipient, conversation).

> **Simulation only.** One process, no threads, no network, no ROS 2, no hardware. The signatures
> are `sim-hmac-sha256` under keys anyone can compute, and the verifier is the simulator. A verified
> `succeeded` here shows that the exchange and the checks work, not that a robot did anything.

## 1. Command

```text
robolang delegate FILE --world WORLD [--task NAME] [--bind NAME=ID ...]
                  --from AGENT_ID --to ROBOT_ID [--plans PATH ...] [--robot-world WORLD2] [--lease DURATION]
```

| Option | Meaning |
|---|---|
| `FILE`, `--world`, `--task`, `--bind` | The AI's task. Its goal is exported exactly as `export-goal` does (same message, same codes `X601`, `X602`) |
| `--from`, `--to` | Planner and robot, Core identifiers without `#`. Both are required |
| `--plans` | The robot's plan library: `.rob` files, or directories whose `*.rob` files are read in name order. Default: `FILE` |
| `--robot-world` | The robot's world. Its `tasks.<name>.bindings` bind the library tasks (the robot binds its own plans to its own world). Default: `--world` |
| `--lease` | The lease a peer robot offers (default 60 s). Only a task that binds a second robot uses it: [v0.2](delegate-v0.2.md) |

Output: one line on stderr, `simulation only: delegate <goal> → <robot>: <status> (<note>)` where the
note is `verified`, `not verified`, or the reason codes of a rejection; then the delegate record
(section 4) as JSON on stdout (two-space indent, ASCII, trailing newline). Identical inputs give
identical bytes.

## 2. The exchange

Every message is a full Core 0.1 document, signed with the sender's `<participant>#k1` simulation key
(`export_goal.simulation_key`), and every delivery is checked by the receiver with
`robolang.core.check_message` (all stages, including meaning, so `C402`) under a `Context` that trusts
both participants' keys and the simulator's (`rl:sim:world#sim-1`, which signs evidence). A rejected
delivery stops the exchange. Sequence numbers count per sender, recipient and conversation (0008); a
receiver also rejects a sequence that is not the next one (`C306`). Time is `bridge.core_time`; every
message takes 50 ms to arrive and a participant acts 50 ms after its previous action.

| t (ms) | Step |
|---|---|
| 0 | planner → robot `propose_goal` (from `export_goal`), sequence 1 |
| 50 | the robot matches the goal (section 3) |
| 50 | no match: robot → planner `reject`, reason `capability_unsupported`; the planner records `rejected` |
| 50, 100 | match: robot → planner `assessment` (`feasible`), then `accept` |
| 150 | authorization (section 5); the robot runs the matched task with the symbolic executor in its world |
| end of run | robot → planner `outcome` (`outcome` and `evidence`); the planner verifies it (section 6) |

The outcome payload is the run's `core_outcome` (simulation 10.5) adapted by parameters of
`sim.outcome.core_outcome`: `goal` is the **proposed goal's ID** (not `rl:goal:<local task name>`),
`reported_by` is the **robot**, times count from the start of the run at 150 ms, and `verified_by`
stays `rl:sim:world` with method `criteria_evaluated`. The robot's run record keeps the run's own
view (`rl:goal:<task name>`, reporter `rl:sim:world`, times from 0).

## 3. How the robot matches a goal

The robot reads its library in order (files in the order given, tasks in file order) and takes the
first task for which all of these hold:

1. the task has a goal (RoboLang 1.3);
2. the robot world has bindings for it (`tasks.<name>.bindings`; a missing or invalid entry makes the
   task a non-candidate, it is not an error);
3. `bridge.goal_triples(task, bindings)` holds **the same triples as the proposed `desired_state`, in
   any order** (no duplicates, nothing more, nothing less). The robot re-indexes its outcome to the
   proposal: each criterion result names the index of the proposed criterion, results and evidence are
   listed in that order, and each cited observation states the proposed criterion's subject, so the
   planner checks every criterion against its own goal (amended 2026-10-29, decision record 0020 D2);
4. `--to`'s entity (`rl:robot:arm1` → `arm1`) is bound to one of the task's robot parameters.

The record lists every task considered with one result: `matched`, `taught_unsupported` (RoboLang 2.13: the task names a version or asks if one is approved; checked first of all, before `forecast_unsupported`), `forecast_unsupported` (RoboLang 2.12: the task reads a charge forecast; checked first of all, before `interrupt_unsupported`), `interrupt_unsupported` (RoboLang 2.11: the task has an interrupt; checked first of all, before `force_unsupported`), `no_goal`, `world_E5xx`,
`no_core_form`, `goal_differs`, `robot_not_bound`, `robots_unsupported` (v0.2: the task binds two or more other
robots) or `measure_unsupported` (RoboLang 1.6: the task contains a `measure`, a clock reading of 1.9 and a charge reading of 2.4 (`measure r charge`, `robot_charge r` in an `if`, a `wait until` or a choice's `where`) included; checked right after `no_goal`) or `region_limits_unsupported` (RoboLang 1.7: the task has a region limit, which Core carries no form for; checked after `measure_unsupported`) or `in_state_unsupported` (RoboLang 1.8: the goal has an `in_state`, which Core has no triple for; checked before `region_limits_unsupported`) or `message_unsupported` (RoboLang 2.1: the task has a `message_received`; checked before `in_state_unsupported`) or `choose_unsupported` (RoboLang 2.3: a library task has a `choose`: a robot runs a plan whose IDs are fixed; checked right after `no_goal`) or `together_unsupported` (RoboLang 2.8: a library task has a `together`: Core has no start barrier; checked right after `people_unsupported`, before `choose_unsupported`) or `people_unsupported` (RoboLang 2.9: a library task reads a person (`measure r person_distance`, `person_distance r using S` in an `if` or a `wait until`) or has a `min_person_distance` request: no backend reports people yet; checked right after `no_goal`, before `together_unsupported`). or `force_unsupported` (RoboLang 2.10: a library task has a force limit, `max_contact_force` or a `with at most F` on a `grasp` or a `do`: no backend keeps a force; checked first of all, before `no_goal`). A task of the AI (`FILE`) with a force limit is refused before anything is sent, with `X612` (exit 6; decision 0056 F8). A task of the AI (`FILE`) that reads or asks about people is refused before anything is sent, with `X611` (exit 6; decision 0055 X7). A task of the AI (`FILE`) with a `together` is refused before anything is sent, with `X610` (exit 6; decision 0054 P9). A task of the AI (`FILE`) with a `choose` that comes before its first action is accepted: the planner makes the choices from the world model, sends the goal with them filled in and records them (`choices`, after `robot`, in the delegate record); any other `choose` is refused before anything is sent, with `X609` (exit 6; decision 0045 C8). A task of the AI (`FILE`) that has a `message_received` is refused before anything is sent, with `X608` (exit 6): the robot would need the channel's trust configuration, which is the integrator's (decision 0043 S8). A task of the AI (`FILE`) whose goal has an `in_state` is refused before anything is sent, with `X606` (exit 6). A task of the AI (`FILE`) with a region limit is refused before anything is sent, with `X605` (exit 6). **A mission is refused** the same way, with `X607` (exit 6), whether `--task` or `--mission` names it (RoboLang 2.0, decision 0041 M8): a mission runs on the planner's side, and delegating its runs one by one would need the world, the clock and the lease to carry from one delegated run to the next, which `delegate` (one exchange from one world file) does not do; a mission's tasks can be delegated one at a time. Nothing else is compared: safety limits and
preconditions are the plan's own business, and a failing precondition is an outcome, not a rejection.

## 4. The delegate record

```json
{
  "delegate_record_schema": "robolang.delegate",
  "version": "0.1",
  "mode": "simulation",
  "goal": "rl:goal:handover",
  "planner": "rl:agent:planner-1",
  "robot": "rl:robot:arm1",
  "messages": [ { "t_ms": 50, "document": { "...a Core message...": "" }, "receipt": { "status": "accepted", "code": null } } ],
  "events": [ { "t_ms": 50, "actor": "rl:robot:arm1", "event": "plan_matched", "file": "...", "task": "..." } ],
  "robot_run": { "...the run record (run record 1.2) of the robot's run, or null...": "" },
  "planner_verdict": { "status": "succeeded", "criteria": [ { "criterion": 0, "met": true, "evidence": ["..."], "reason": null } ], "reasons": [] }
}
```

- `messages`: in delivery order. `t_ms` is the delivery time; `document` is what the receiver got
  (after any change in flight); `receipt` is its `check_message` receipt.
- `events` (stable order by `t_ms`): `plans_considered`, `plan_matched` or `no_plan_matched`,
  `authorization`, `run_started`, `run_ended`. Plan paths are shown as given on the command line.
- `robot_run`: null when the robot rejected the goal or the exchange stopped before the run.

## 5. Authorization

The robot holds a **standing authorization in `simulation` mode** (Core 5.10): local configuration, no
message. It covers any goal the robot matched to a local plan, and is recorded as the `authorization`
event (`basis` `standing_authorization`, `mode` `simulation`). A mode other than `simulation` is never
accepted: the API raises `DelegateError` `D701` before anything is sent, and Core 0.1 receivers reject
a physical `mode` in a payload (`C404`). The command has no way to ask for it.

## 6. The planner's verdict

The planner accepts the outcome only after `check_message` accepts it. It then verifies each evidence
observation's signature against the keys it trusts, and re-evaluates each of its own success
criteria against the observations the outcome cites for that criterion: the observed subject, property
and value equal the criterion's; `confidence` ≥ `min_confidence`; and the age at the verification's
`evaluated_at` is within `max_age` and the observation's own `valid_for` (an observation after
`evaluated_at` is stale). `accepted_sources` is satisfied by any participant whose key the planner
holds. Per-criterion `reason`: `evidence_missing`, `signature_invalid`, `criterion_not_met`,
`confidence_too_low` or `evidence_stale`.

`status`:

- `succeeded` only if the robot claimed `succeeded`, the goal ID and reporter are right, every
  criterion is met by the planner's own evaluation, and the robot's per-criterion `met` agrees;
- if the robot claimed `succeeded` and any of that fails: `unknown`, with `reasons` `goal_mismatch`,
  `reporter_mismatch` or `claim_not_supported` (per criterion);
- otherwise the robot's own `failed`, `unknown` or `cancelled`;
- `rejected` when the robot rejected the goal;
- `unknown` with the Core code, stage and pointer when the planner (or the robot) rejected a message.

## 7. Exit status

| Code | Meaning |
|---|---|
| `0` | The planner recorded a verified `succeeded` |
| `1` | FILE or a plan file is not valid RoboLang |
| `2` | Usage: bad arguments, `--bind` or `--lease`, unreadable file, unknown task, several tasks and no `--task`, invalid `--from` or `--to`, no `.rob` file under `--plans` |
| `3` | A world file is not valid, or a `--bind` is wrong |
| `4` | The planner recorded `failed`, `unknown` or `cancelled` |
| `6` | The goal has no Core form (`X601`), an object lacks class or mass (`X602`) the task has a region limit (`X605`) or the goal has an `in_state` (`X606`), or a mission was named (`X607`), or the task names a version or asks if one is approved (`X615`), or the task reads a charge forecast (`X614`), or the task has an interrupt (`X613`), or the task has a `message_received` (`X608`), or a `choose` that the planner cannot make (`X609`), or a `together` (`X610`), or a task that reads or asks about people (`X611`), or a task with a force limit (`X612`) |
| `7` | The robot rejected the goal (no plan matches, or its peer declined), or a participant rejected a message (record on stdout) |

## 8. What is not shown

- **No transport.** Delivery is a function call with a fixed latency: no loss, reordering,
  duplication or timing faults. The sequence checks are applied but never triggered.
- **Simulation-only signatures.** Anyone can compute every key, so a valid signature shows that a
  check happened, never who signed.
- **Ground-truth verification.** The evidence is the simulator's view of the robot's own world (plan
  decision Q1, `rl:sim:world`), not an independent sensor. The robot's world is also the world it
  runs in, so the evidence cannot disagree with the run.
- **The plan's safety limits are not matched to the goal's constraints**, and nothing is enforced.
- **No descriptors or authority messages.** Those are in `arch02`. Assistance, commitment, lease and custody
  are in [v0.2](delegate-v0.2.md), for a task that binds a second robot; a task with one robot has none of them.
- Ordered goal matching only; goals with `or` or `not` have no Core form and are not delegated.
