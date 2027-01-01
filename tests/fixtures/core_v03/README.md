# RoboLang Core 0.3 fixtures

Conformance fixtures for the [Core 0.3 draft](../../../spec/core-v0.3.md) (decision
[0063](../../../spec/decisions/0063-core-0-3-scope.md) section 5, criterion 1). `tests/test_core_v03.py` runs them
against `robolang.core`. The 0.1 fixtures in [`../core/`](../core/README.md) and 0.2 fixtures in
[`../core_v02/`](../core_v02/README.md) are unchanged.

- `valid/` accepted by a receiver configured for 0.1, 0.2 and 0.3: goals with `in_state` (object, location, 128-char
  label), goals with `no_go_region`, `in_region`, `min_person_distance` (`0.5` m boundary), `max_contact_force` and 8
  region constraints; outcomes with signed `in_state` observations and `declared` failures; `authorization_decision`
  messages with 64-hex or `null` `approval_sha256`.
- `invalid/` rejected. The file name starts with the expected code. One fixture per new or extended rule, including
  `C102` (0.3 rejected by 0.1/0.2 receivers), `C103` (0.3 field on 0.2 message), `C104` (label/unit/bound/duplicate/
  approval-hash faults), `C404` (well-formed physical grant with valid hash still refused), `C405` and `C402`.
- `expected.json` lists each file with `accepted`, or a code and stage. `receiver_versions` defaults to
  `["0.1","0.2","0.3"]`. Entries starting with `../core/` or `../core_v02/` verify backward compatibility.
