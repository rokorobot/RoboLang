"""Independent, synthetic review of RoboLang b323e9d.

Run from repository root with pytest and jsonschema installed:
    python -m pytest --import-mode=importlib -q /path/to/test_chestnut_05d_review.py
No real annotations or recordings. Human submission tests simulate data entry.
"""

from copy import deepcopy
import json

import jsonschema
import pytest

from research.chestnut.blind_review_helper import SCHEMA_PATH, validate_submission
from research.chestnut.controls import MS, ORIGIN, make_positive_fixture
from research.chestnut.evaluator import (
    CONTRADICTED,
    UNVERIFIED,
    VERIFIED,
    compare_event_order,
    evaluate_bundle,
)

schema = jsonschema.Draft202012Validator(json.loads(SCHEMA_PATH.read_text(encoding="utf-8")))


def times(obs, start_ms, end_ms):
    obs.update(
        earliest_ns=ORIGIN + start_ms * MS,
        latest_ns=ORIGIN + end_ms * MS,
        sample_ref=f"{obs['stream_id']}@{start_ms}ms",
    )
    return obs


def find(data, kind, side=None):
    return next(o for o in data["observations"] if o["event_type"] == kind and (side is None or o["hand_side"] == side))


def add(data, base, key, kind, start, end):
    obs = deepcopy(base)
    obs.update(observation_id=key, event_type=kind, evidence_refs=[f"syn://{key}"])
    data["observations"].append(times(obs, start, end))
    return obs


def remove(data, *kinds):
    data["observations"] = [o for o in data["observations"] if o["event_type"] not in kinds]


def score(data, claim):
    schema.validate(data)
    return evaluate_bundle(data)["claims"][claim]["verdict"]


def test_baseline():
    data = make_positive_fixture(include_load_and_force=True)
    assert [score(data, claim) for claim in "ABCDE"] == [VERIFIED] * 5


@pytest.mark.parametrize("release_observed", [False, True])
def test_brief_cohold_then_table_pickup(release_observed):
    # Right still has the tool when left lets go. Left next obtains it from the table.
    data = make_positive_fixture()
    right = times(find(data, "object_held", "right"), 2000, 20800)
    left = times(find(data, "object_held", "left"), 22200, 30000)
    times(find(data, "shared_contact_bimanual"), 20100, 20350)
    times(find(data, "object_in_air_continuous"), 19500, 20800)
    if release_observed:
        times(find(data, "object_release"), 20950, 21000)
    else:
        remove(data, "object_release")
    add(data, left, "brief_hold", "object_held", 20150, 20300)
    add(data, left, "left_leaves", "object_release", 20320, 20350)
    add(data, right, "placed", "object_placed_on_surface", 20850, 20900)
    add(data, left, "picked", "object_picked_from_surface", 22000, 22100)
    assert score(data, "C") == CONTRADICTED


def test_one_ms_difference_does_not_establish_sole_possession():
    # No release, no supporting contact events, 17 ms uncertainty on each hold.
    data = make_positive_fixture()
    remove(data, "object_release", "shared_contact_bimanual", "object_contact_onset")
    times(find(data, "object_held", "right"), 2000, 22000)
    times(find(data, "object_held", "left"), 20600, 22001)
    assert score(data, "C") == UNVERIFIED


def test_only_post_release_sustained_contact_does_not_prove_late_onset():
    data = make_positive_fixture()
    remove(data, "shared_contact_bimanual")
    obs = times(find(data, "object_contact_onset"), 21100, 21300)
    obs["event_type"] = "object_contact_sustained"
    # Sustained contact is a state. Its first observed sample gives no lower bound on onset.
    assert score(data, "D") == UNVERIFIED


def test_withdrawal_inside_release_interval_is_ambiguous():
    data = make_positive_fixture()
    times(find(data, "shared_contact_bimanual"), 20100, 20400)
    wd = add(data, find(data, "object_contact_onset"), "wd", "object_contact_withdrawn", 20520, 20560)
    rel = find(data, "object_release")
    assert compare_event_order(data, wd, rel)["verdict"] == UNVERIFIED
    assert score(data, "D") == UNVERIFIED


@pytest.mark.parametrize("start,expected", [(20595, UNVERIFIED), (20601, UNVERIFIED), (20900, VERIFIED)])
def test_unload_near_transfer_boundary(start, expected):
    data = make_positive_fixture(include_load_and_force=True)
    remove(data, "contact_force_measured")
    unload = add(data, find(data, "mechanical_load_supported"), "unload", "mechanical_load_released", start, start + 10)
    unload["measurement_uncertainty_ns"] = 100 * MS
    gr = find(data, "mechanical_load_released", "right")
    # Transfer ends at 20.600 s. Crossing that boundary by 1 ms must not erase uncertainty.
    assert compare_event_order(data, gr, unload)["verdict"] == expected
    assert score(data, "E") == expected


def simulated_submission():
    data = make_positive_fixture("ep_blind_abcdef012345")
    obs = find(data, "box_state_closed")
    obs.update(
        evidence_source="blind_human_review",
        reason="visible",
        provenance={"origin_id": "reviewer27", "blind_pass": True},
        evidence_refs=[f"cam_ego@{ORIGIN}"],
        sample_ref=f"cam_ego@{ORIGIN}",
    )
    data.update(review_status="independent_human_reference", observations=[obs])
    return data


@pytest.mark.parametrize("mistake", ["unknown_actor", "unknown_object", "impossible_reference"])
def test_reference_must_resolve_declared_entities_and_time(tmp_path, mistake):
    data = simulated_submission()
    path = tmp_path / "simulated.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    assert validate_submission(path)["structural_eligible"]
    obs = data["observations"][0]
    if mistake == "unknown_actor":
        obs["actor"] = "undeclared_actor"
    elif mistake == "unknown_object":
        obs["object_id"] = "undeclared_object"
    else:
        invalid = f"cam_ego@{data['clock']['episode_end_ns'] + 10**9}"
        obs.update(evidence_refs=[invalid], sample_ref=invalid)
    schema.validate(data)
    path.write_text(json.dumps(data), encoding="utf-8")
    assert not validate_submission(path)["independent_human_reference_complete"]
