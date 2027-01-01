# RoboLang Core: version 0.3 (a delta over 0.2)

> **FROZEN, 2027-01-01, by the owner.** Normative. It follows [decision record 0063](decisions/0063-core-0-3-scope.md)
> (R1–R10). Every freeze criterion of 0063 section 5 holds: the reference implementation in this repository (the
> schema [`core/message-0.3.schema.json`](core/message-0.3.schema.json), `robolang.core`, `bridge`, `export-goal`,
> `simulate`, and `delegate` with `--core 0.3` across PR A `#246` and PR B `#247`), the conformance fixtures
> ([`tests/fixtures/core_v03/`](../tests/fixtures/core_v03/README.md)), the benchmark-family producer tests across sets
> 6, 7, 18, and 19 (`tests/test_core_v03_producers.py`), zero regressions on Core 0.1/0.2 and Gate 2, and the owner's
> sign-off. A change from now on is a new decision record and, if it changes meaning, a new version. Core 0.1
> ([`core-v0.1.md`](core-v0.1.md)) and Core 0.2 ([`core-v0.2.md`](core-v0.2.md)) remain frozen and untouched. Examples
> are illustrative, with signatures elided.

**Reads with:** [`core-v0.1.md`](core-v0.1.md) and [`core-v0.2.md`](core-v0.2.md). Everything in 0.1 and 0.2 that this
page does not name is unchanged, with its section numbers.
**Version:** `0.3`. Experimental, like 0.1 and 0.2 (RFC-001 6.2).

## 1. Versioning and compatibility (decision 0063 R7)

| Document | `schema_version` in 0.3 | Change |
|---|---|---|
| `robolang.core.message` | `0.1`, `0.2`, or `0.3` | 0.3 adds `"in_state"` triples/observations (section 2), four safety constraint kinds + normative honouring (section 3), and `approval_sha256` on `authorization_decision` (section 4). The 0.1 and 0.2 schema files are not touched |
| `robolang.core.capability-descriptor` | `0.1` | None. It keeps its version and its signature |

- A 0.3 implementation accepts `0.1`, `0.2`, and `0.3` messages when configured for those versions.
- Every message is judged by the rules of **its own** `schema_version`. `"in_state"`, the four new constraint kinds,
  and `approval_sha256` are rejected in `0.1` and `0.2` messages (`C103` for unknown field `approval_sha256`; `C104`
  for unknown `property` or `constraint` kind).
- A receiver configured for `0.1` only, or `0.1` and `0.2`, rejects a `0.3` message with `C102` at stage 1 and sends
  no reply. There is **no version negotiation**.
- A 0.2 `authorization_decision` read by a 0.3 receiver has an implicit `approval_sha256` of `null`.
- A sender must never silently drop `in_state` triples or safety constraints to fit `0.1` or `0.2`.
- A reply uses the `schema_version` of the message it answers.

## 2. Observed state triples: `in_state` (decision 0063 R1)

Extends `property` on `triple` (0.1 5.2), `criterion` (0.1 5.3), and `observation` (0.1 5.6) from
`["located_in", "carried_by"]` to:

```json
["located_in", "carried_by", "in_state"]
```

Value rules:

- When `property` is `"located_in"` or `"carried_by"`, `value` MUST be a Core `identifier` (`^rl:[a-z][a-z_]*:...$`),
  as in 0.1 and 0.2 (`C104` otherwise).
- When `property` is `"in_state"`, `value` MUST be a `state_label`: a string of **1 to 128 Unicode characters** with
  no control characters (U+0000 to U+001F and U+007F) (`C104` otherwise).
- For `"in_state"`, `subject` is any Core `identifier` (typically an object `rl:thing:...` or location `rl:place:...`,
  matching RoboLang 1.8 `in_state TARGET "label"`).
- Exact string equality applies when comparing a criterion's `value` to an observation's `value`. An unknown or
  unobserved state emits no observation and fails closed, as in 0.1 and 0.2.

```json
{
  "subject": "rl:thing:closet",
  "property": "in_state",
  "value": "open"
}
```

## 3. Safety constraints and normative honouring (decision 0063 R2, R3)

Extends `constraint` (0.1 5.4, used in `goal.constraints`, `authorization_decision.constraints`, and
`standing_authorization.constraints`) with four typed request kinds alongside `deadline`, `max_speed`, and
`avoid_place`:

| `kind` | Fields | Canonical unit and bounds |
|---|---|---|
| `no_go_region` | `{ "kind": "no_go_region", "region": <identifier> }` | Core `identifier` (`rl:region:...`) |
| `in_region` | `{ "kind": "in_region", "region": <identifier> }` | Core `identifier` (`rl:region:...`) |
| `min_person_distance` | `{ "kind": "min_person_distance", "limit": { "value": <positive_decimal>, "unit": "m" } }` | Canonical SI `"m"` only; numeric value MUST be **`>= 0.5`** m (`C104`, matching RoboLang 2.9 `E339`) |
| `max_contact_force` | `{ "kind": "max_contact_force", "limit": { "value": <positive_decimal>, "unit": "N" } }` | Canonical SI `"N"` only (`positive_decimal > 0`, matching RoboLang 2.10) |

Form rules checked on every `constraints` list in a 0.3 message (`C104` on violation):

1. **Region count:** at most **8** region constraints (`no_go_region` and `in_region` combined) in a single
   `constraints` list (matching `E324`).
2. **Region uniqueness and non-contradiction:** the same `region` identifier MUST NOT appear more than once across
   `no_go_region` and `in_region` in the same `constraints` list (neither duplicated nor both `no_go_region` and
   `in_region`, matching `E323`).
3. **Minimum person separation:** `min_person_distance.limit.value` MUST be at least `0.5` (exact decimal comparison,
   not floating-point; matching `E339`).
4. **Single distance / force cap:** at most one `min_person_distance` and at most one `max_contact_force` may appear in
   the same `constraints` list.

**Normative honouring rule (R3):**

- Safety constraints are **requests checked against the controller's declared envelope, never enforced by Core**
  (safety case C1, rule LE-13).
- A robot MUST NOT accept a `propose_goal` containing a constraint (`max_speed`, `no_go_region`, `in_region`,
  `min_person_distance`, `max_contact_force`) unless its local controller/profile declares that it honours that
  constraint kind AND the constraint is consistent with its envelope (for example, speed within its limit, and start
  and target locations outside any `no_go_region` and inside any `in_region`). Otherwise it MUST reject the proposal
  with `capability_unsupported` (unhonoured kind) or `capability_insufficient` (limit cannot be met).

## 4. Approval binding on `authorization_decision` (decision 0063 R4)

Adds one required field to `payload_authorization_decision` (0.1 5.8):

| Field | Form | Meaning |
|---|---|---|
| `approval_sha256` | Lowercase 64-character hex SHA-256 (`^[0-9a-f]{64}$`), or `null` | SHA-256 of the canonical signed `robolang.task_approval` document ([0038](decisions/0038-physical-mode-authorization-stop-approval.md) P4, [`authorization-v0.1.md`](authorization-v0.1.md)) |

Rules:

- `approval_sha256` is required on every 0.3 `authorization_decision` (`C104` if missing).
- In `mode: "simulation"`, or when `decision: "denied"`, `approval_sha256` may be a 64-hex hash or `null`.
- When `decision: "granted"` and `mode: "physical"`, `approval_sha256` MUST be a 64-hex hash — `null` is rejected at
  stage 1 (`C104`).
- A well-formed 0.3 `authorization_decision` with `mode: "physical"` and a valid `approval_sha256` passes stage 1
  (form), stage 2 (signature), and stage 3 (freshness), and is rejected at stage 5 by `C404` while physical mode
  remains disabled.

```json
{
  "kind": "authorization_decision",
  "goal": "rl:goal:restock",
  "decision": "granted",
  "mode": "simulation",
  "constraints": [
    { "kind": "max_contact_force", "limit": { "value": "20", "unit": "N" } }
  ],
  "lease": {
    "id": "rl:lease:auth-1",
    "granted_at": "2000-01-01T00:00:00.000Z",
    "expires_at": "2000-01-01T00:05:00.000Z"
  },
  "approval_sha256": "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
}
```

## 5. Validation rules and codes (decision 0063 R9)

No new error codes are added. Existing stage-1 and stage-5 codes cover every 0.3 rule:

| Code | Stage | In 0.3 |
|---|---|---|
| `C102` | form | A `0.1`-only or `0.1`+`0.2` receiver gets a `0.3` message (section 1) |
| `C103` | form | `approval_sha256` on a `0.1` or `0.2` `authorization_decision` |
| `C104` | form | Also: invalid `in_state` label (empty, >128 chars, or control char); non-identifier `value` on `located_in`/`carried_by`; unknown constraint kind or non-SI unit (`cm`, `mm`, `kN`); `min_person_distance < 0.5` m; >8 region constraints; duplicate or contradictory region constraint; duplicate `min_person_distance` or `max_contact_force`; missing or malformed `approval_sha256`; or `approval_sha256: null` when `decision == "granted"` and `mode == "physical"` |
| `C404`, `C401`, `C405`, `C402` | meaning | Unchanged from 0.2, in the same stage-5 precedence order (`C404`, `C401`, `C405`, `C402`). A well-formed 0.3 physical grant with a valid `approval_sha256` hits `C404` |

## 6. What does not change

- The envelope (0.1 section 3), the 20 message types and reserved names (0.1 4.2), `alternatives`, `met_alternative`,
  `declared` reasons (0.2 sections 2–4), things, leases, commitments, capability descriptor (`0.1`), signatures, and
  RFC 8785 canonical form.
- Stage order (0.1 8.1), duplicate/ordering checks, and the rule that evaluating evidence is not a rejection (0.1 8.3).
- `physical` mode remains rejected (`C404`). A valid Core 0.3 document is never permission to act.
- Out of Core 0.3 (0063 R5, R6): taught-skill `version`/`approved` (`X615`), `together` start barriers (`X610`),
  step-level force limits (`with at most`), plan-level `person_distance`/`measure`/`clock`/`forecast`, `interrupt`
  (`X613`), `message_received` (`X608`), missions (`X607`), `absent_from`, discovery/negotiation, and `rad/s` limits.
