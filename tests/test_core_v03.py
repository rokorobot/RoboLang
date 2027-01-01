"""
Tests for Core 0.3 documents (spec/core-v0.3.md, decision 0063): the 0.3 message schema, the
checks in robolang.core, and the conformance fixtures in tests/fixtures/core_v03/.

Every rule and code of the draft has a fixture; 0.1 and 0.2 documents keep their receipts.
"""

from __future__ import annotations
import copy
import json
from pathlib import Path

import jsonschema
import pytest

from robolang import core
from robolang.core import Context, Key, check_message

ROOT = Path(__file__).parent.parent
FIXTURES = ROOT / "tests" / "fixtures" / "core_v03"
CORE01 = ROOT / "tests" / "fixtures" / "core"
CORE02 = ROOT / "tests" / "fixtures" / "core_v02"
CONTEXT = json.loads((CORE01 / "context.json").read_text(encoding="utf-8"))
EXPECTED = json.loads((FIXTURES / "expected.json").read_text(encoding="utf-8"))
CASES = EXPECTED["cases"]
CASES_01 = json.loads((CORE01 / "cases.json").read_text(encoding="utf-8"))["cases"]
CASES_02 = json.loads((CORE02 / "expected.json").read_text(encoding="utf-8"))["cases"]
KEYS = {ref: Key(k["participant"], k["alg"], bytes.fromhex(k["secret"])) for ref, k in CONTEXT["keys"].items()}
SPEC_SCHEMA = ROOT / "spec" / "core" / core.MESSAGE_SCHEMA_03
ALL_VERSIONS = frozenset({"0.1", "0.2", "0.3"})
CODES = {"C102", "C103", "C104", "C402", "C404", "C405"}

# Faults checked by _form_03() because JSON Schema cannot express decimal >= 0.5 or cross-item uniqueness.
EXTRA_FORM_RULES = {
    "invalid/c104_min_person_distance_below_half_meter.json",
    "invalid/c104_nine_region_constraints.json",
    "invalid/c104_duplicate_region_constraint.json",
    "invalid/c104_contradictory_region_constraint.json",
    "invalid/c104_duplicate_min_person_distance.json",
    "invalid/c104_duplicate_max_contact_force.json",
}


def ms(quantity: dict) -> int:
    return int(quantity["value"]) * {"ms": 1, "s": 1000, "min": 60000}[quantity["unit"]]


def context(receiver: str, versions=ALL_VERSIONS, mode: str = "simulation") -> Context:
    return Context(
        receiver=receiver,
        now_ms=core.time_ms(CONTEXT["now"]),
        clock_tolerance_ms=ms(CONTEXT["clock_tolerance"]),
        max_message_lifetime_ms=ms(CONTEXT["max_message_lifetime"]),
        keys=KEYS,
        authorities=CONTEXT["authorities"],
        mode=mode,
        versions=frozenset(versions),
    )


def load(case) -> tuple[bytes, dict]:
    data = (FIXTURES / case["file"]).read_bytes()
    return data, json.loads(data)


def receipt(case) -> core.Receipt:
    data, document = load(case)
    versions = case.get("receiver_versions", ALL_VERSIONS)
    return check_message(data, context(document["recipient"], versions))


def resign(document: dict) -> bytes:
    payload = document.get("payload", {})
    for key in ("evidence", "observations"):
        for i, obs in enumerate(payload.get(key, [])):
            oref = obs["signature"]["key"]
            payload[key][i] = core.sign_sim(obs, oref, KEYS[oref])
    ref = document["signature"]["key"]
    return json.dumps(core.sign_sim(document, ref, KEYS[ref])).encode()


def check(document: dict, versions=ALL_VERSIONS) -> core.Receipt:
    return check_message(resign(document), context(document["recipient"], versions))


def fixture(name: str) -> dict:
    return json.loads((FIXTURES / name).read_text(encoding="utf-8"))


# -------- schema --------

def test_packaged_schema_03_is_identical_to_the_specification():
    assert core.load_schema(core.MESSAGE_SCHEMA_03) == json.loads(SPEC_SCHEMA.read_text(encoding="utf-8"))
    packaged = ROOT / "src" / "robolang" / "core" / "schemas" / core.MESSAGE_SCHEMA_03
    assert packaged.read_bytes() == SPEC_SCHEMA.read_bytes()


def test_schema_03_is_valid_json_schema_2020_12():
    jsonschema.Draft202012Validator.check_schema(json.loads(SPEC_SCHEMA.read_text(encoding="utf-8")))


def test_01_02_schemas_and_descriptor_remain_untouched():
    assert core.load_schema(core.MESSAGE_SCHEMA)["properties"]["schema_version"] == {"const": "0.1"}
    assert core.load_schema(core.MESSAGE_SCHEMA_02)["properties"]["schema_version"] == {"const": "0.2"}
    assert core.load_schema(core.MESSAGE_SCHEMA_03)["properties"]["schema_version"] == {"const": "0.3"}
    assert core.DESCRIPTOR == ("robolang.core.capability-descriptor", "0.1")


# -------- fixtures --------

@pytest.mark.parametrize("case", CASES, ids=lambda case: case["file"])
def test_fixture_gets_its_stated_receipt(case):
    result = receipt(case)
    if case["expect"] == "accepted":
        assert result.accepted, result
    else:
        assert (result.status, result.code, result.stage) == ("rejected", case["expect"], case["stage"]), result


def schema_cases():
    for case in CASES:
        if case["file"].startswith("../"):
            continue
        yield pytest.param(case, id=case["file"])


@pytest.mark.parametrize("case", list(schema_cases()))
def test_package_validator_agrees_with_jsonschema(case):
    _, document = load(case)
    if document["schema_version"] != "0.3":
        return
    validator = jsonschema.Draft202012Validator(json.loads(SPEC_SCHEMA.read_text(encoding="utf-8")))
    valid = validator.is_valid(document)
    assert (not core.validate(document, core.MESSAGE_SCHEMA_03)) is valid, "robolang.core disagrees with jsonschema"
    if case["expect"] != "C102":
        meaning_or_extra = case["expect"] in ("accepted", "C402", "C404", "C405") or case["file"] in EXTRA_FORM_RULES
        assert valid is meaning_or_extra


def test_every_fixture_file_is_listed_and_exists():
    listed = {case["file"] for case in CASES if not case["file"].startswith("../")}
    on_disk = {p.relative_to(FIXTURES).as_posix() for p in FIXTURES.glob("*/*.json")}
    assert listed == on_disk
    for case in CASES:
        assert (FIXTURES / case["file"]).is_file()


def test_every_expected_code_is_covered():
    assert CODES <= {case["expect"] for case in CASES}


# -------- backward compatibility with 0.1 and 0.2 --------

@pytest.mark.parametrize("case", CASES_02, ids=lambda case: case["file"])
def test_every_02_fixture_keeps_its_receipt_under_a_03_capable_receiver(case):
    data = (CORE02 / case["file"]).read_bytes()
    document = json.loads(data)
    versions = set(case.get("receiver_versions", ["0.1", "0.2"]))
    if "0.2" in versions:
        versions.add("0.3")
    got = check_message(data, context(document["recipient"], versions))
    if case["expect"] == "accepted":
        assert got.accepted, got
    else:
        assert (got.status, got.code, got.stage) == ("rejected", case["expect"], case["stage"]), got


def test_unknown_version_04_is_c102():
    doc = fixture("valid/goal_in_state_object.json")
    doc["schema_version"] = "0.4"
    assert check(doc).code == "C102"


def test_03_only_receiver_rejects_01_and_02_messages():
    data01 = (CORE01 / "valid" / "propose_goal.json").read_bytes()
    data02 = (CORE02 / "valid" / "goal_two_alternatives.json").read_bytes()
    assert check_message(data01, context("rl:robot:arm-02", {"0.3"})).code == "C102"
    assert check_message(data02, context("rl:robot:arm-02", {"0.3"})).code == "C102"


# -------- rule boundary tests --------

def test_in_state_label_boundaries_and_control_characters():
    base = fixture("valid/goal_in_state_location.json")
    for good in ("a", "open", "ready at 200 C", "x" * 128, "日本" * 64, "a\x85b"):
        doc = copy.deepcopy(base)
        doc["payload"]["goal"]["alternatives"][0]["desired_state"][0]["value"] = good
        doc["payload"]["goal"]["alternatives"][0]["success_criteria"][0]["value"] = good
        assert check(doc).accepted, repr(good)
    for bad in ("", "x" * 129, "a\x00b", "a\tb", "a\nb", "a\rb", "a\x1fb", "a\x7fb"):
        doc = copy.deepcopy(base)
        doc["payload"]["goal"]["alternatives"][0]["desired_state"][0]["value"] = bad
        doc["payload"]["goal"]["alternatives"][0]["success_criteria"][0]["value"] = bad
        assert check(doc).code == "C104", repr(bad)


def test_min_person_distance_exact_decimal_boundary():
    base = fixture("valid/goal_safety_constraints.json")
    for val, ok in (("0.5", True), ("0.500", True), ("2", True), ("0.4999999", False), ("0.49", False), ("0.1", False)):
        doc = copy.deepcopy(base)
        doc["payload"]["goal"]["constraints"] = [
            {"kind": "min_person_distance", "limit": {"value": val, "unit": "m"}}
        ]
        got = check(doc)
        assert got.accepted is ok, (val, got)
        if not ok:
            assert (got.code, got.pointer) == ("C104", "/payload/goal/constraints/0/limit/value")


def test_constraints_checks_also_apply_inside_authorization_decision():
    doc = fixture("valid/auth_decision_simulation_with_hash.json")
    doc["payload"]["constraints"] = [
        {"kind": "no_go_region", "region": "rl:region:a"},
        {"kind": "in_region", "region": "rl:region:a"},
    ]
    got = check(doc)
    assert (got.code, got.pointer) == ("C104", "/payload/constraints/1/region")


def test_physical_denied_may_have_null_approval_sha256_and_still_hits_c404():
    doc = fixture("valid/auth_decision_denied_null_hash.json")
    doc["payload"]["mode"] = "physical"
    # Form is valid for denied+physical+null; stage-5 meaning still rejects physical mode with C404.
    got = check(doc)
    assert (got.code, got.stage) == ("C404", "meaning")
