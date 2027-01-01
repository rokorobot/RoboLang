# `robolang delegate --core 0.3`: `in_state` triples and normative constraint honouring

**Status:** implemented in `src/robolang/delegate.py` (PR B of Core 0.3); decision
[0063](decisions/0063-core-0-3-scope.md) R1, R2, R3, R5, R8. Core 0.3 remains **draft (unfrozen)** until owner sign-off
under 0063 section 5.
**Builds on:** [delegate v0.1](delegate-v0.1.md), [v0.2](delegate-v0.2.md), [delegate Core 0.2](delegate-core-0.2.md),
and [Core 0.3 draft](core-v0.3.md).

Without `--core 0.3`, nothing in `export-goal`, `simulate`, or `delegate` changes.

## 1. Behaviour

`robolang delegate … --core 0.3` (function argument `core="0.3"`):

- **Wire format.** The proposal is the `export-goal --core 0.3` message. Every later message of the exchange
  (`assessment`, `accept`, `reject`, `outcome`, and any peer message) carries `schema_version: "0.3"`. Receivers are
  configured for `{"0.3"}` only.
- **Goals (`in_state`, R1).** Goals carry `alternatives` (as in Core 0.2) whose triples may include `"in_state"` on
  either objects (`rl:thing:...`) or locations (`rl:place:...`), with exact `state_label` string values (1 to 128
  Unicode characters, no control characters).
- **Matching (the robot).** A library task matches when its alternatives equal the proposal's as sets of alternatives,
  each alternative a set of triples (including `"in_state"` triples), in any order. Local library tasks may use `do`
  actions and task-level `@safety` region, person-separation, and contact-force limits; they still cannot use `taught`
  versions/approvals, `forecast`, `interrupt`, step-level force limits (`with at most F`), plan-level `person_distance`
  readings, `together`, `choose`, `measure`/`read_clock`/`read_charge`/`let`, or `message_received`.
- **Normative constraint honouring (R3).** Before accepting a matched library task, the robot inspects every entry in
  `goal.constraints`:
  - `max_speed` (`m/s`): every bound robot in the task must declare a `max_speed` in `"m/s"` (otherwise
    `capability_unsupported`) and the proposed limit must not exceed it (otherwise `capability_insufficient`).
  - `no_go_region` and `in_region`: the world must declare the region and every bound robot must declare the kind in
    `honours` (otherwise `capability_unsupported`); start locations, targets, and `robot_at` goals must obey the
    region limit and not contradict a local region limit (otherwise `capability_insufficient`).
  - `min_person_distance` (`m`): every bound robot must declare `"min_person_distance"` in `honours` (otherwise
    `capability_unsupported`).
  - `max_contact_force` (`N`): every bound robot must declare `"max_contact_force"` in `honours` (otherwise
    `capability_unsupported`).
  - Any other constraint kind (`deadline`, `avoid_place`) is rejected with `capability_unsupported` (fail closed).
- **Constraint inheritance and tightening (R3).** An accepted library plan inherits every proposed constraint before
  running in simulation. If the local library plan already declares a limit of the same kind, the **stricter** limit
  wins (`min` for `max_speed` and `max_contact_force`, `max` for `min_person_distance`). Inherited limits are checked
  and recorded in `robot_run.safety_limits` as requests (`checked_against_profile_not_enforced` /
  `checked_against_world_not_enforced`), never as enforced (safety case C1 / LE-13).
- **Rejection codes.** If no library task matches and at least one matched the goal triples but failed an envelope
  check (`capability_insufficient`), the robot rejects with `capability_insufficient`; otherwise it rejects with
  `capability_unsupported` (exit 7).
- **Outcome and verification (`in_state`, R8).** `sim/outcome.py` emits signed `"in_state"` observations from
  `FinalWorld` object states and `location_states`. An unknown state emits no observation and fails closed (`S302` ->
  `status: "unknown"`, `reasons: [{"code": "evidence_missing"}]`). The planner's `verify_outcome` re-evaluates
  `"in_state"` evidence by exact `(subject, property, value)` match, signature, confidence, and freshness.

## 2. What does not change

Record shape and versions (`0.1` / `0.2`), event names, exit codes, peer custody and leases, Core 0.1 and Core 0.2
exchanges, and the default CLI `--core 0.1`. `physical` mode remains refused (`D701`, `C404`).
