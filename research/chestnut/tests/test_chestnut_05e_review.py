"""Independent synthetic checks for RoboLang 4e8f9cd. No real reviewer or data.

From the repo root, with the same dependencies as all 80 project tests:
python -m pytest --import-mode=importlib -q /path/to/test_chestnut_05e_review.py
"""

import io
import json

import pytest
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
from mcap_protobuf.writer import Writer
from PIL import Image

from research.chestnut.blind_review_helper import prepare_blind_pack, validate_submission
from research.chestnut.controls import MS, ORIGIN, make_positive_fixture
from research.chestnut.evaluator import UNVERIFIED, VERIFIED, compare_event_order, evaluate_claim_a
from research.chestnut.tests.test_chestnut_05d_review import add, find, score, times


@pytest.mark.parametrize("uncertainty", [17 * MS, None], ids=["bounded", "unknown"])
def test_witnessed_release_one_ms_margin(uncertainty):
    b = make_positive_fixture()
    # Receiver last seen holding just 1 ms past the end of the release interval.
    times(find(b, "object_held", "left"), 20150, 20601)
    find(b, "object_release")["measurement_uncertainty_ns"] = uncertainty
    assert score(b, "C") == UNVERIFIED


@pytest.mark.parametrize("recontact", [False, True], ids=["setdown", "new_acquisition"])
def test_later_acquisition_does_not_reverse_first_contact_order(recontact):
    b = make_positive_fixture()
    left = times(find(b, "object_held", "left"), 20600, 26000)
    add(b, left, "place", "object_placed_on_surface", 26500, 26700)
    add(b, left, "let_go", "object_release", 26750, 26800)
    if recontact:
        add(b, left, "touch_again", "object_contact_onset", 27800, 27900)
        add(b, left, "pick", "object_picked_from_surface", 28000, 28200)
        add(b, left, "new_hold", "object_held", 28300, 30000)
    assert score(b, "C") == VERIFIED
    assert score(b, "D") == VERIFIED


@pytest.mark.parametrize("delta_ms, expected", [(4, UNVERIFIED), (7, UNVERIFIED), (300, VERIFIED)])
def test_drop_order_respects_both_streams(delta_ms, expected):
    b = make_positive_fixture(include_load_and_force=True)
    t = 20600 + delta_ms
    drop = add(b, find(b, "mechanical_load_supported"), "drop", "mechanical_load_dropped", t, t + 1)
    # End of transfer is a camera release at 20.600 s with 17 ms uncertainty.
    # Drop uncertainty is 5 ms, alignment uncertainty is 5 ms.
    release = find(b, "object_release")
    assert compare_event_order(b, release, drop)["verdict"] == expected
    assert score(b, "E") == expected


@pytest.fixture
def pack(tmp_path):
    spec = descriptor_pb2.FileDescriptorProto(name="frame.proto", package="offline", syntax="proto3")
    msg = spec.message_type.add(name="CompressedImage")
    msg.field.add(name="data", number=1, type=12, label=1)
    pool = descriptor_pool.DescriptorPool()
    pool.Add(spec)
    cls = message_factory.GetMessageClass(pool.FindMessageTypeByName("offline.CompressedImage"))
    source = tmp_path / "tiny.mcap"
    t0 = ORIGIN + 123
    with source.open("wb") as stream, Writer(stream) as w:
        for i in range(21):
            t = t0 + i * 100 * MS
            buf = io.BytesIO()
            Image.new("RGB", (16, 16), (i * 10, 20, 120)).save(buf, format="JPEG")
            w.write_message("/ego_camera", cls(data=buf.getvalue()), log_time=t, publish_time=t)
    folder = prepare_blind_pack(source, tmp_path / "out")
    data = json.loads((folder / "template_observation_v0.1.json").read_text(encoding="utf-8"))
    data["review_status"] = "independent_human_reference"
    data["objects"] = [{"object_id": "obj_1", "category": "object"}]
    end = data["clock"]["episode_end_ns"]
    obs = find(make_positive_fixture(), "box_state_open")
    ref = f"/ego_camera@{end}"
    obs.update(
        observation_id="review01",
        episode_id=data["episode_id"],
        object_id="obj_1",
        stream_id="/ego_camera",
        earliest_ns=end - 100 * MS,
        latest_ns=end,
        sample_ref=ref,
        evidence_refs=[ref],
        evidence_source="blind_human_review",
        reason="visible",
        provenance={"origin_id": "reviewer27", "blind_pass": True},
    )
    data["observations"] = [obs]
    return folder, data


@pytest.mark.parametrize("case", ["valid", "absent_frame", "wrong_episode", "missing_episode", "old_frame"])
def test_manifest_binding(pack, case):
    folder, data = pack
    path = folder / "submission.json"
    manifest = folder / "frames_manifest.js"
    text = manifest.read_text(encoding="utf-8")
    obs = data["observations"][0]
    if case == "absent_frame":
        ref = f"/ego_camera@{obs['latest_ns'] - 123}"
        obs.update(sample_ref=ref, evidence_refs=[ref])
    if case == "wrong_episode":
        manifest.write_text(text.replace(data["episode_id"], "ep_blind_000000000001"), encoding="utf-8")
    if case == "missing_episode":
        manifest.write_text(
            "\n".join(line for line in text.splitlines() if "window.BLIND_EPISODE_ID" not in line), encoding="utf-8"
        )
    if case == "old_frame":
        # Exact camera and exact real timestamp, 1.9 s before the claimed interval.
        ref = f"/ego_camera@{data['clock']['episode_start_ns']}"
        obs.update(sample_ref=ref, evidence_refs=[ref])
    path.write_text(json.dumps(data), encoding="utf-8")
    result = validate_submission(path, manifest_path=manifest)
    if case == "valid":
        assert result["manifest_verified"] and result["independent_human_reference_complete"]
        assert evaluate_claim_a(data, carton_id="obj_1")["verdict"] == VERIFIED
    else:
        # Even if structural eligibility is tracked separately, do not clear a bad freeze.
        assert not (result["manifest_verified"] and result["independent_human_reference_complete"])
