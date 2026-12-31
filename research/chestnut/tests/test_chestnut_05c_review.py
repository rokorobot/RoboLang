"""Independent follow-up for RoboLang 6aa000c. All inputs are synthetic.

Run from repository root with the project's development dependencies:
    python -m pytest -q /path/to/test_chestnut_05c_review.py
The two optional export checks additionally use mcap, mcap-protobuf-support
and Pillow. They use tiny temporary camera records, never Chestnut data.
"""

import io
import json
from copy import deepcopy

import jsonschema
import pytest

from research.chestnut.blind_review_helper import SCHEMA_PATH, prepare_blind_pack, validate_submission
from research.chestnut.controls import ORIGIN, MS, make_positive_fixture
from research.chestnut.evaluator import BundleValidationError, UNVERIFIED, VERIFIED, evaluate_bundle

schema = jsonschema.Draft202012Validator(json.loads(SCHEMA_PATH.read_text(encoding="utf-8")))


def verdict(data, key):
    schema.validate(data)
    return evaluate_bundle(data)["claims"][key]["verdict"]


def event(data, kind):
    return next(o for o in data["observations"] if o["event_type"] == kind)


def retime(obs, start_ms, end_ms):
    obs.update(
        earliest_ns=ORIGIN + start_ms * MS,
        latest_ns=ORIGIN + end_ms * MS,
        sample_ref=f"{obs['stream_id']}@{start_ms}ms",
    )


def test_positive_baseline():
    data = make_positive_fixture()
    assert [verdict(data, key) for key in "ABCD"] == [VERIFIED] * 4


def test_unknown_clock_remains_unverified():
    data = make_positive_fixture(hw_timestamps=False, clock_align_unc_ms=None)
    assert verdict(data, "D") == UNVERIFIED


def test_coholding_without_possession_change_is_not_a_pass():
    data = make_positive_fixture()
    # The right hand keeps holding from 2 to 30 s. The left joins from 20.6 to 22 s.
    data["observations"] = [o for o in data["observations"] if o["event_type"] != "object_release"]
    for obs in data["observations"]:
        if obs["event_type"] == "object_held":
            if obs["hand_side"] == "right":
                retime(obs, 2000, 30000)
            else:
                retime(obs, 20600, 22000)
        if obs["event_type"] == "object_in_air_continuous":
            retime(obs, 19500, 30000)
    assert verdict(data, "C") != VERIFIED


def test_simultaneous_hold_cannot_depend_on_input_order():
    data = make_positive_fixture()
    data["observations"] = [o for o in data["observations"] if o["event_type"] != "object_release"]
    for obs in data["observations"]:
        if obs["event_type"] == "object_held":
            retime(obs, 20600, 22000)
    schema.validate(data)

    def score():
        return evaluate_bundle(data, expected_giver_side="right", expected_receiver_side="left")["claims"]["C"][
            "verdict"
        ]

    forward = score()
    data["observations"].reverse()
    backward = score()
    assert forward == backward == UNVERIFIED, (forward, backward)


def test_later_continued_contact_is_not_a_new_onset():
    data = make_positive_fixture()
    assert verdict(data, "D") == VERIFIED
    obs = deepcopy(event(data, "object_contact_onset"))
    obs.update(observation_id="held_after", event_type="object_contact_sustained", evidence_refs=["syn://held_after"])
    retime(obs, 21200, 21700)
    data["observations"].append(obs)
    assert verdict(data, "D") == VERIFIED


def test_receiver_unloads_before_giver_release():
    data = make_positive_fixture(include_load_and_force=True)
    data["observations"] = [o for o in data["observations"] if o["event_type"] != "contact_force_measured"]
    release = deepcopy(event(data, "mechanical_load_supported"))
    release.update(
        observation_id="rec_unloads", event_type="mechanical_load_released", evidence_refs=["syn://rec_unloads"]
    )
    retime(release, 20300, 20350)
    data["observations"].append(release)
    assert verdict(data, "E") != VERIFIED


def test_mechanical_support_from_unrelated_time_cannot_certify_handover():
    data = make_positive_fixture(include_load_and_force=True)
    data["observations"] = [o for o in data["observations"] if o["event_type"] != "contact_force_measured"]
    retime(event(data, "mechanical_load_supported"), 500, 600)
    retime(event(data, "mechanical_load_released"), 700, 800)
    data["coverage"]["missing_observations"].append(
        dict(
            start_ns=ORIGIN + 19500 * MS,
            end_ns=ORIGIN + 20700 * MS,
            scope="force",
            stream_ids=["force_left", "force_right"],
            reason="logging_gap",
        )
    )
    assert verdict(data, "E") == UNVERIFIED


def test_duplicate_stream_id_does_not_restore_unknown_alignment():
    data = make_positive_fixture()
    stream = next(s for s in data["streams"] if s["stream_id"] == "cam_left_wrist")
    old = deepcopy(stream)
    stream["alignment_uncertainty_ns"] = None
    assert verdict(data, "D") == UNVERIFIED
    data["streams"].append(old)
    try:
        assert verdict(data, "D") != VERIFIED
    except BundleValidationError:
        pass


def test_reference_must_have_a_declared_stream(tmp_path):
    data = make_positive_fixture("ep_blind_abcdef012345")
    data.update(review_status="independent_human_reference", streams=[])
    obs = event(data, "box_state_closed")
    obs.update(
        evidence_source="blind_human_review",
        provenance={"origin_id": "reviewer27", "blind_pass": True},
        reason="carton in view",
        evidence_refs=["cam_ego@1700000000000000000"],
    )
    data["observations"] = [obs]
    data["coverage"]["complete_spans"] = []
    schema.validate(data)
    with pytest.raises(BundleValidationError):
        evaluate_bundle(data)
    path = tmp_path / "review.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    assert not validate_submission(path)["independent_human_reference_complete"]


@pytest.fixture
def blind_export(tmp_path):
    writer = pytest.importorskip("mcap_protobuf.writer")
    image = pytest.importorskip("PIL.Image")
    from google.protobuf import descriptor_pb2, descriptor_pool, message_factory

    spec = descriptor_pb2.FileDescriptorProto(name="review_image.proto", package="review", syntax="proto3")
    msg = spec.message_type.add(name="CompressedImage")
    msg.field.add(name="data", number=1, type=12, label=1)
    pool = descriptor_pool.DescriptorPool()
    pool.Add(spec)
    cls = message_factory.GetMessageClass(pool.FindMessageTypeByName("review.CompressedImage"))
    buf = io.BytesIO()
    image.new("RGB", (16, 16), "blue").save(buf, format="JPEG")
    source = tmp_path / "frames.mcap"
    with source.open("wb") as stream, writer.Writer(stream) as w:
        for i in range(10):
            t = ORIGIN + 123 + i * 16666667
            w.write_message("/ego_camera", cls(data=buf.getvalue()), log_time=t, publish_time=t)
            if i in (0, 9):
                w.write_message("/left/wrist_camera_upright", cls(data=buf.getvalue()), log_time=t, publish_time=t)
    folder = prepare_blind_pack(source, tmp_path / "output")
    manifest = (folder / "frames_manifest.js").read_text(encoding="utf-8")
    frames = json.loads(manifest.split("window.BLIND_FRAMES = ", 1)[1].strip().rstrip(";"))
    return frames


def test_native_reference_frames_preserved(blind_export):
    assert [f["cameras"]["HEAD"]["frame_index"] for f in blind_export] == list(range(10))


def test_review_key_survives_javascript_number_precision(blind_export):
    # JSON numeric tokens become binary64 Numbers in the viewer. Decimal strings are exact.
    raw = blind_export[0]["cameras"]["HEAD"]["log_time_ns"]
    shown = int(raw) if isinstance(raw, str) else int(float(raw))
    assert shown == ORIGIN + 123
