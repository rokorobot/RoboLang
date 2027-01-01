# Decision record 0063: Core 0.3, scope and compatibility (D6 Phase 1)

**Date:** 2027-01-01
**Status:** **APPROVED by the owner, 2027-01-01** (R1–R10 as recommended, `version`/`approved` kept out, SI units only on
constraints, PR A started). Core 0.1 and Core 0.2 remain frozen and untouched. Core 0.3 is not frozen until all
criteria of section 5 hold.
**Applies to (when decided):** [`core-v0.3.md`](../core-v0.3.md) (this record's delta over
[`core-v0.2.md`](../core-v0.2.md)), `spec/core/message-0.3.schema.json`, `robolang.core`, `bridge`, `export-goal`,
`delegate`, `sim/outcome.py`, and conformance fixtures in `tests/fixtures/core_v03/`.
**Evidence:**
- [STRATEGY.md](../../docs/STRATEGY.md) **D6 Phase 1 (2027-01-01):** Core/`delegate` parity with RoboLang 2.13 is the
  top product bottleneck after spikes `0060`, `0061`, and `0062`.
- **Measured refusal wall (`src/robolang/export_goal.py`, `delegate.py`):** RoboLang evolved from 1.4 to 2.13 across
  14 releases, yet `export-goal` and `delegate` still refuse every task with region limits (`X605`, 1.7), declared
  action goal states (`X606`, 1.8), people separation limits (`X611`, 2.9), contact force limits (`X612`, 2.10), and
  taught-skill versions (`X615`, 2.13). In particular, **`in_state` (`X606`) blocks delegating every `do` action and
  every learned policy wrapped as a declared action** ([0051](0051-isaac-os-execution-backend.md) V6,
  [0060](0060-dream-1-action-provider.md) W6).
- **Silent constraint gap in `delegate.py`:** `delegate.py` currently never checks `goal.constraints` when matching or
  executing a local library plan; adding safety constraints to Core without a normative honouring rule would allow
  silent constraint drops at the Core boundary.
- **Deferred H4 authorization binding ([0038](0038-physical-mode-authorization-stop-approval.md) step 2):** `0038`
  created a standalone `robolang.run_grant` document solely because Core 0.1/0.2 `authorization_decision` lacked an
  `approval_sha256` field and both versions were frozen (*"A later Core version can carry it"*).

## 1. What Core 0.2 does today (the facts this record rests on)

- A Core 0.2 goal carries `alternatives` (1 to 16 `{desired_state, success_criteria}` entries) and `constraints`
  ([`core-v0.2.md`](../core-v0.2.md) section 2).
- `property` on `triple`, `criterion`, and `observation` is closed to `["located_in", "carried_by"]`, and `value` is
  strictly a Core `identifier` (`^rl:[a-z][a-z_]*:...$`). Neither can express RoboLang 1.8's `in_state TARGET "label"`.
- `constraint` on `goal` and `authorization_decision` is closed to three kinds: `deadline`, `max_speed` (`m/s`), and
  `avoid_place` (`identifier`). It has no form for `no_go_region`, `in_region`, `min_person_distance`, or
  `max_contact_force`.
- `payload_authorization_decision` has `["goal", "decision", "mode", "constraints", "lease"]` with no field binding a
  signed `robolang.task_approval` (`0038` P4).
- Core 0.1 and 0.2 obey strict closed-world validation: every field is required, unknown fields are `C103`,
  unsupported versions are `C102`, there is no version negotiation, and `physical` mode is rejected (`C404`).

## 2. Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| R1 | Observed state triples (`in_state`, closes `X606`) | Add `"in_state"` to `property` on `triple`, `criterion`, and `observation`. When `property == "in_state"`, `value` is a `state_label` string (1 to 128 Unicode characters, no control characters U+0000–U+001F / U+007F — matching `source.sensor` bounds), and `subject` is any `identifier` (`rl:thing:...` or `rl:place:...`). For `located_in` and `carried_by`, `value` remains strictly an `identifier` (`C104` otherwise). Example: `{"subject": "rl:thing:closet", "property": "in_state", "value": "open"}` | (b) Encode labels as fake IDs `rl:state:<label>`: breaks on spaces, slashes, or uppercase labels (e.g. `"200 C"`) or requires percent-encoding inside opaque IDs. (c) Add a separate `state_triple` / `state_value` shape: splits triples into two shapes, breaking Core 0.1 2.3 |
| R2 | Safety constraints on goals (closes `X605` and task-level `X611`/`X612`) | Extend `constraint` with four typed request kinds matching RoboLang 1.7, 2.9, and 2.10: (1) `{"kind": "no_go_region", "region": <identifier>}`; (2) `{"kind": "in_region", "region": <identifier>}`; (3) `{"kind": "min_person_distance", "limit": {"value": <positive_decimal>, "unit": "m"}}` (≥ `"0.5"` m, matching `E339`); (4) `{"kind": "max_contact_force", "limit": {"value": <positive_decimal>, "unit": "N"}}`. Canonical SI units only (`"m"`, `"N"`, exact decimal conversion from `cm`/`mm`/`kN` on export, matching `max_speed` in `"m/s"` and `mass` in `"kg"`). Form rules (`C104`): at most 8 region constraints total (`E324`), no duplicate or contradictory region (`E323`), `min_person_distance >= 0.5` m (`E339`), at most one `min_person_distance` and one `max_contact_force` per `constraints` list | (b) Preserve source units (`cm`, `mm`, `kN`) in Core: forces every independent Core implementer (Gate 2) to re-implement unit conversion and decimal scaling. (c) Put safety limits inside `things` or opaque metadata: hides safety envelopes from authorization and capability rejection |
| R3 | Normative constraint honouring in Core & `delegate` (no silent drops) | Make constraint honouring a **normative Core 0.3 rule**: a robot MUST NOT accept a `propose_goal` unless its local controller/profile declares it can honour every constraint in `goal.constraints` and the constraint is consistent with its envelope (speed within max, start/goal outside `no_go_region` and inside `in_region`); otherwise it MUST reject with `capability_unsupported` (unhonoured kind) or `capability_insufficient` (limit cannot be met). Constraints remain requests checked against the controller's envelope, never enforced by Core (safety case C1 / LE-13). In `delegate --core 0.3`, the matched library plan inherits all proposed `goal.constraints` and checks them against the robot's profile/world before running (stricter limit wins if the library plan also declares one) | (b) Require library `.rob` plans to have byte-identical `@safety` annotations: forces duplicating reusable library plans for every numeric speed/force/distance threshold. (c) Leave constraint matching unimplemented in `delegate`: silently drops safety constraints at the Core boundary (violates north star) |
| R4 | Binding `0038` task approvals into Core `authorization_decision` | Add one required field to `payload_authorization_decision` in Core 0.3: `approval_sha256` — either a 64-char lowercase hex SHA-256 of the canonical `robolang.task_approval` document ([0038](0038-physical-mode-authorization-stop-approval.md) P4), or `null` (allowed in `mode: "simulation"`, or when `decision == "denied"`). When `decision == "granted"` and `mode == "physical"`, `approval_sha256` MUST be a 64-hex string (`C104`, checked directly in the JSON Schema so the rule is testable today rather than masked behind stage-5 `C404`). A well-formed physical grant with a valid `approval_sha256` then reaches stage 5 and is rejected by `C404` while physical mode stays disabled | (b) Embed full `robolang.task_approval` + `cell_configuration` objects inside `authorization_decision`: duplicates `authorization-v0.1/0.2` schemas and bloats Core messages. (c) Stage-5 `C406` after `C404`: unreachable dead code while `C404` unconditionally rejects `mode: "physical"`. (d) Make `approval_sha256` optional (omittable): breaks Core 0.1 2.3 |
| R5 | Exact scope of `X611` and `X612` under `--core 0.3` | Under `--core 0.3`, **task-level `@safety min_person_distance`** and **`@safety max_contact_force`** export cleanly as Core 0.3 constraints. **Step-level force limits (`grasp/do ... with at most F`)** and **plan-level `person_distance` sensor readings (`measure`/`wait until person_distance`)** stay refused on `export-goal` (`X611`/`X612`), because Core goals never carry plan steps (R3) and dropping a per-step limit would be a silent safety loss. In `delegate --core 0.3`, a robot's local library plan may freely use `do` to achieve an `in_state` goal | (b) Add per-object grip force limits to `thing` now: no benchmark task requires cross-agent per-object grip negotiation yet (strategy rule 1: evidence before syntax). (c) Drop per-step limits with a warning: silent safety loss, forbidden |
| R6 | What explicitly stays OUT of Core 0.3 | Out of scope (with reasons in section 3): **taught-skill `version`/`approved` (`X615`, 2.13)** (local skill-store detail, violates R3 "plans stay local"), **`together` (`X610`, 2.8) / `G-SYNC` start barrier** (needs multi-party synchronized start windows → Core 0.4+), **`interrupt` (`X613`, 2.11)**, **`forecast` (`X614`, 2.12)**, **`message_received` (`X608`, 2.1)**, **missions (`X607`, 2.0/2.5)**, **`measure`/`clock`/`calc`**, **`absent_from`**, **discovery/negotiation**, **`rad/s`**, and **real key distribution/revocation (G4)** | Fold `version` (`X615`) or `together` (`X610`) into 0.3: blurs goal vs plan boundary (R3) or drags in multi-robot clock synchronization before a single-robot `in_state` + safety-constraint Core 0.3 is proven |
| R7 | Versioning and compatibility | Messages become `schema_version: "0.3"`, schema file `spec/core/message-0.3.schema.json`. **Core 0.1 and Core 0.2 specs, schema files, fixtures, and Gate 2 bundles are never modified.** Capability descriptor stays `schema_version: "0.1"` (no signature invalidation). A 0.3 receiver accepts `0.1`, `0.2`, and `0.3` (reading 0.1/0.2 messages under their own rules; 0.2 `authorization_decision` has implicit `approval_sha256: null`). A 0.1 or 0.2 receiver rejects 0.3 with `C102`. No version negotiation. Never silently downgrade: `--core 0.1` / `--core 0.2` keep `X605`/`X606`/`X611`/`X612` with messages pointing to `--core 0.3` | (b) Bump `capability-descriptor` to `0.2` to duplicate `honours`: invalidates existing signed descriptors without adding anything not already handled by `propose_goal` → `reject(capability_unsupported)`. (c) Mutate `message-0.2.schema.json`: breaks frozen Core 0.2 and Gate 2 bundle |
| R8 | CLI, bridge, and `sim/outcome.py` behavior | `CORE_VERSIONS = ("0.1", "0.2", "0.3")`, keeping `"0.1"` as the unchanged CLI default (zero breaking change). `bridge.triple_of` maps `ir.InState` → `Triple(core_id(target_type, bound_id), "in_state", label)` (accepting both `object` and `location` targets). `sim/outcome.py` emits signed `"in_state"` observations from `FinalWorld` object/location states (unknown state → no observation → unmet / fail closed). `delegate --core 0.3` matches `in_state` alternatives as sets, enforces constraint honouring (R3), runs matched local plans including `do`, and re-evaluates `in_state` evidence in `verify_outcome` | Switch default `--core` to `0.3` now: breaks existing tests and scripts expecting 0.1 by default |
| R9 | Validation codes and stage precedence | Reuse `C102` (version rejected by 0.1/0.2 receiver), `C103` (unknown field, e.g. `approval_sha256` in 0.1/0.2), and `C104` (invalid `in_state` label or control char, identifier required for `located_in`/`carried_by`, invalid constraint kind/unit/value, duplicate/conflicting region, >8 region constraints, `min_person_distance < 0.5` m, duplicate distance/force constraint, malformed `approval_sha256`, or `approval_sha256: null` on a `granted` + `physical` `authorization_decision`). No new `C4xx` code is needed; stage-5 precedence stays `C404`, `C401`, `C405`, `C402` | Add a new stage-5 `C406` after `C404`: unreachable while `C404` unconditionally rejects physical mode; enforcing the requirement in stage-1 schema (`C104`) keeps it testable now and lets valid physical grants with a hash still hit `C404` cleanly |
| R10 | Freeze criteria and two-PR delivery | Follow [0028](0028-core-0-2-scope.md) section 4: **PR A** (spec `core-v0.3.md`, `message-0.3.schema.json`, `robolang.core` checks, `tests/fixtures/core_v03/`), then **PR B** (`bridge`, `export-goal --core 0.3`, `simulate --core 0.3`, `delegate --core 0.3`, benchmark family tests across sets 6/7/18/19). Core 0.3 freezes only after both PRs pass CI, all 0.1/0.2/Gate 2 tests remain unchanged, and the owner signs off | Single mega-PR or freezing on design approval: harder to review and risks schema churn before producers exercise every rule |

## 3. Audit of every post-0.2 language feature (1.5 to 2.13)

| Language feature | Version | Refusal code today | In Core 0.3? | Reason |
|---|---|---|---|---|
| Step failure handlers (`else { ... }`) | 1.5 | Already works via 0.2 alternatives | **Already covered** | Alternatives carry distinct path goals |
| Measured values (`measure`, comparisons) | 1.6 / 2.2 / 2.4 / 2.6 | `measure_unsupported` in `delegate` | **Out** | Local sensor readings stay inside the robot's plan (R3); goals never hold readings (`E321`) |
| `@safety no_go_region`, `in_region` | 1.7 | `X605` | **In (R2, R3)** | Task-level envelope constraint on `goal.constraints`, checked against robot `honours` |
| `do` + `in_state TARGET "label"` | 1.8 | `X606` | **In (R1, R8)** | Core `"in_state"` triple unlocks delegating every declared action and wrapped learned policy |
| Clock & date readings (`time`, `date`) | 1.9 / 2.7 | Local only | **Out** | Planner/plan execution logic; deadlines already exist in Core (`deadline`) |
| Missions & triggers (`mission`, `repeat`, `every`, `on`) | 2.0 / 2.5 | `X607` | **Out** | Missions stay on the planner side; robots receive one bounded task at a time (0041 M9, H22) |
| Incoming messages (`message_received`) | 2.1 | `X608` | **Out** | Depends on site channel trust configuration (0043 S8, H23) |
| Runtime `choose` before first action | 2.3 | Already grounded by planner (`X609` otherwise) | **Already covered** | Planner grounds pre-action choices before export (0045 C8) |
| Concurrent robots (`together`) | 2.8 | `X610` | **Out (Core 0.4+)** | Requires multi-party start barrier (`G-SYNC`) |
| `@safety min_person_distance` vs `person_distance` readings | 2.9 | `X611` | **Split (R2, R5)** | `@safety min_person_distance` **in** (`goal.constraints`); plan-level `person_distance` readings **out** |
| `@safety max_contact_force` vs step `with at most F` | 2.10 | `X612` | **Split (R2, R5)** | `@safety max_contact_force` **in** (`goal.constraints`); step-level `with at most` **out** |
| `interrupt when` | 2.11 | `X613` | **Out** | Live runtime pre-emption is not a static goal; belongs with streaming `cancel`/`progress` |
| Charge forecasts (`charge_needed`, `runtime_left`) | 2.12 | `X614` | **Out** | Controller estimate read between plan steps, never a goal |
| Taught skill `version` / `approved` | 2.13 | `X615` | **Out (R6 — open point 2)** | Approval lives in the robot's local skill store (0059); goals specify outcomes (`in_state`), not local skill versions |
| Signed task approval hash on `authorization_decision` | H4 (`0038`) | Missing field in 0.1/0.2 | **In (R4)** | Bridges `0038` P4/P9 directly into Core for H4 readiness |

## 4. Concrete Core 0.3 message examples (illustrative, signatures elided)

**`propose_goal` (0.3) with `in_state` + region/force/person constraints:**

```json
{
  "schema": "robolang.core.message",
  "schema_version": "0.3",
  "type": "propose_goal",
  "payload": {
    "goal": {
      "kind": "goal",
      "id": "rl:goal:restock_gentle",
      "requested_by": "rl:agent:planner-1",
      "alternatives": [
        {
          "desired_state": [
            { "subject": "rl:thing:closet", "property": "in_state", "value": "open" },
            { "subject": "rl:thing:kit", "property": "located_in", "value": "rl:place:ward" }
          ],
          "success_criteria": [
            {
              "kind": "observed",
              "subject": "rl:thing:closet",
              "property": "in_state",
              "value": "open",
              "min_confidence": "0.9",
              "max_age": { "value": "10", "unit": "s" },
              "accepted_sources": [ "any_participant_in_domain" ]
            },
            {
              "kind": "observed",
              "subject": "rl:thing:kit",
              "property": "located_in",
              "value": "rl:place:ward",
              "min_confidence": "0.9",
              "max_age": { "value": "10", "unit": "s" },
              "accepted_sources": [ "any_participant_in_domain" ]
            }
          ]
        }
      ],
      "constraints": [
        { "kind": "no_go_region", "region": "rl:region:wet_floor" },
        { "kind": "min_person_distance", "limit": { "value": "2", "unit": "m" } },
        { "kind": "max_contact_force", "limit": { "value": "20", "unit": "N" } }
      ],
      "priority": "normal"
    },
    "things": [
      { "kind": "thing", "id": "rl:thing:closet", "class": "cabinet", "mass": { "value": "40", "unit": "kg", "uncertainty": "2" } },
      { "kind": "thing", "id": "rl:thing:kit", "class": "medical_kit", "mass": { "value": "1.2", "unit": "kg", "uncertainty": "0.1" } }
    ]
  }
}
```

**`authorization_decision` (0.3) carrying `approval_sha256`:**

```json
{
  "kind": "authorization_decision",
  "goal": "rl:goal:restock_gentle",
  "decision": "granted",
  "mode": "simulation",
  "constraints": [
    { "kind": "max_contact_force", "limit": { "value": "20", "unit": "N" } }
  ],
  "lease": { "id": "rl:lease:auth-1", "expires_at": "2000-01-01T00:05:00.000Z" },
  "approval_sha256": "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
}
```

## 5. Freeze criteria (R10)

Core 0.3 is frozen only when **all** of these hold:

1. **PR A (Spec, schema, core validator, fixtures):** `spec/core-v0.3.md`, `spec/core/message-0.3.schema.json`,
   `robolang.core` accepting 0.1/0.2/0.3, and conformance fixtures in `tests/fixtures/core_v03/` covering every new
   valid form, every new `C102`/`C103`/`C104` rejection (plus `C404` on a well-formed physical grant), and backward
   compatibility with 0.1 and 0.2.
2. **PR B (Producers, `delegate --core 0.3`, benchmark family tests):** `bridge`, `export-goal --core 0.3`,
   `simulate --core 0.3`, `delegate --core 0.3` (matching `in_state` alternatives, checking constraint honouring per R3,
   rejecting unhonoured constraints cleanly, and re-evaluating `in_state` evidence), plus end-to-end tests covering
   reference tasks from sets 6 (`regions`), 7 (`actions`), 18 (`people` `@safety`), and 19 (`force` `@safety`).
3. **Zero regressions:** Core 0.1 and Core 0.2 files, fixtures, Gate 1, and the frozen Gate 2 bundle pass unchanged.
4. **Owner sign-off** on the frozen text and fixtures.

## 6. Open points for the owner

1. **Approve R1–R10 as recommended**, or amend any choice?
2. **Taught skill versions (`X615`, R6):** Confirm keeping `version`/`approved` **out** of Core 0.3 (so goals remain
   outcome-only under R3 and approval stays local in the robot's skill store), OR do you want Core 0.3 to carry an
   explicit skill-version constraint? Recommended: **keep out**.
3. **Canonical SI units on Core constraints (R2):** Confirm normalizing `min_person_distance` to `"m"` and
   `max_contact_force` to `"N"` in Core 0.3 (matching `max_speed` in `"m/s"` and `mass` in `"kg"`), rather than carrying
   `cm`/`mm`/`kN` on the wire? Recommended: **yes (SI only)**.
4. **Start PR A now?** Once approved, I can immediately build PR A (`core-v0.3.md`, `message-0.3.schema.json`,
   `robolang.core`, and `tests/fixtures/core_v03/`), followed by PR B (`bridge`, `export-goal`, `simulate`, `delegate`).
