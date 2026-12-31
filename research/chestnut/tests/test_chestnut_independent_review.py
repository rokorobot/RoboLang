"""Independent, synthetic-only regression tests for RoboLang CHEST-05B at 0006652.

Run from repository root with its dev dependencies:
python -m pytest -q /path/to/test_chestnut_independent_review.py

Tests express required behavior. Failures on the reviewed revision are intentional.
The fixture is imported from the user's branch, no recordings or annotated data are included.
"""

import json

import jsonschema
import pytest

from research.chestnut.blind_review_helper import SCHEMA_PATH, validate_submission
from research.chestnut.controls import ORIGIN, S, build_all_controls, make_positive_fixture
from research.chestnut.evaluator import (
    BundleValidationError,
    CONTRADICTED,
    UNVERIFIED,
    VERIFIED,
    evaluate_bundle,
)

schema = jsonschema.Draft202012Validator(json.loads(SCHEMA_PATH.read_text(encoding="utf-8")))


def checked(data, **options):
    schema.validate(data)
    return {key: c["verdict"] for key, c in evaluate_bundle(data, **options)["claims"].items()}


def test_positive_baseline():
    out = checked(make_positive_fixture())
    assert all(out[k] == VERIFIED for k in ("A", "B", "C", "D"))


def test_unknown_alignment_blocks_cross_stream_ordering():
    data = make_positive_fixture(hw_timestamps=False, clock_align_unc_ms=None)
    assert checked(data)["D"] == UNVERIFIED


def test_requested_direction_is_inherited():
    data = make_positive_fixture()
    out = checked(data, expected_giver_side="left", expected_receiver_side="right")
    assert out["C"] == CONTRADICTED
    assert out["D"] == CONTRADICTED, out


def test_no_open_frame_inside_episode():
    data = make_positive_fixture()
    for obs in data["observations"]:
        if obs["event_type"] == "box_state_open":
            obs.update(earliest_ns=ORIGIN + 44 * S, latest_ns=ORIGIN + 45 * S, sample_ref="cam_ego@44000ms")
    schema.validate(data)
    try:
        out = checked(data)
    except BundleValidationError:
        return
    assert out["A"] != VERIFIED, out


def test_closed_only_in_middle_with_first_seconds_missing():
    data = make_positive_fixture()
    closed = next(o for o in data["observations"] if o["event_type"] == "box_state_closed")
    closed.update(earliest_ns=ORIGIN + 15 * S, latest_ns=ORIGIN + 16 * S, sample_ref="cam_ego@15000ms")
    data["coverage"]["complete_spans"] = []
    data["coverage"]["missing_observations"] = [
        dict(scope="start", start_ns=ORIGIN, end_ns=ORIGIN + 2 * S, stream_ids=["cam_ego"], reason="occlusion")
    ]
    assert checked(data)["B"] == UNVERIFIED


def test_absent_start_state_does_not_prove_already_open():
    data = make_positive_fixture()
    data["observations"] = [o for o in data["observations"] if o["event_type"] != "box_state_closed"]
    # Complete video coverage, but the first annotated state is open at 36 s.
    assert checked(data)["B"] == UNVERIFIED


def test_no_airborne_or_identity_coverage_during_transfer():
    data = make_positive_fixture()
    for obs in data["observations"]:
        if obs["object_id"] == "tool_1" and obs["event_type"] in {
            "object_in_air_continuous",
            "object_identity_tracked",
        }:
            obs.update(earliest_ns=ORIGIN + 3 * S, latest_ns=ORIGIN + 4 * S, sample_ref="cam_ego@3000ms")
    data["observations"] = [
        o
        for o in data["observations"]
        if o["event_type"] not in {"shared_contact_bimanual", "object_contact_onset", "object_release"}
    ]
    data["coverage"]["complete_spans"] = [
        c for c in data["coverage"]["complete_spans"] if c["scope"] in {"start", "endpoint"}
    ]
    assert checked(data)["C"] == UNVERIFIED


def test_entire_tool_trace_stale():
    data = make_positive_fixture()
    for obs in data["observations"]:
        if obs["object_id"] == "tool_1":
            obs["fresh_capture"] = False
    assert checked(data)["C"] == UNVERIFIED


@pytest.mark.parametrize("claim", ["D_tactile", "E", "F"])
def test_rgb_stream_cannot_supply_physical_measurements(claim):
    data = make_positive_fixture(include_load_and_force=True)
    data["streams"] = [s for s in data["streams"] if s["modality"] != "force"]
    for obs in data["observations"]:
        if obs["stream_id"].startswith("force_") or obs["event_type"] in {"object_contact_onset", "object_release"}:
            obs.update(stream_id="cam_ego", evidence_source="ego_rgb", sample_ref="cam_ego@synthetic")
            if obs["event_type"] in {"object_contact_onset", "object_release"}:
                obs["evidence_class"] = "tactile_measurement"
    schema.validate(data)
    try:
        out = checked(data)
    except BundleValidationError:
        return
    assert out[claim] == UNVERIFIED, out


def test_changing_only_review_status_cannot_certify_synthetic_reference(tmp_path):
    data = make_positive_fixture()
    data["review_status"] = "independent_human_reference"
    schema.validate(data)
    bundle = tmp_path / "synthetic.json"
    bundle.write_text(json.dumps(data), encoding="utf-8")
    result = validate_submission(bundle)
    assert not result["independent_human_reference_complete"], result


def test_deleting_pickup_cannot_turn_placement_into_direct_pass():
    """Keep the original placement. Being aloft earlier cannot establish a direct pass later."""
    data = next(c.bundle for c in build_all_controls() if c.control_id == "C07")
    air = next(
        o
        for o in make_positive_fixture(data["episode_id"])["observations"]
        if o["event_type"] == "object_in_air_continuous"
    )
    air.update(earliest_ns=ORIGIN + 3 * S, latest_ns=ORIGIN + 4 * S, sample_ref="cam_ego@3000ms")
    data["observations"].append(air)
    assert checked(data)["C"] == CONTRADICTED
    data["observations"] = [o for o in data["observations"] if o["event_type"] != "object_picked_from_surface"]
    assert any(o["event_type"] == "object_placed_on_surface" for o in data["observations"])
    assert checked(data)["C"] != VERIFIED
