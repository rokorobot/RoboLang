"""CHEST-02A / CHEST-04 / CHEST-05 / CHEST-05B pytest suite (isolated in research/chestnut)."""
from __future__ import annotations

import copy
import json
from pathlib import Path

import jsonschema
import pytest

from research.chestnut.blind_review_helper import (
    BLIND_PROTOCOL_TEXT,
    SCHEMA_PATH,
    VIEWER_HTML,
    _ensure_outside_repo,
    build_empty_template,
    validate_submission,
)
from research.chestnut.controls import (
    ORIGIN,
    S,
    build_all_controls,
    make_positive_fixture,
    run_all_controls,
)
from research.chestnut.evaluator import (
    CONTRADICTED,
    EVIDENCE_LOAD,
    EVIDENCE_TACTILE,
    UNVERIFIED,
    VERIFIED,
    AnnotationLeakageError,
    conjoin,
    evaluate_bundle,
    evaluate_claim_c,
    evaluate_claim_f,
    swap_left_right,
)


@pytest.fixture(scope="module")
def observation_schema() -> dict:
    return json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))


def test_all_22_controls_conform_to_observation_v0_1_schema(observation_schema: dict) -> None:
    validator = jsonschema.Draft202012Validator(observation_schema)
    cases = build_all_controls()
    assert len(cases) == 22
    for case in cases:
        errors = list(validator.iter_errors(case.bundle))
        assert not errors, f"{case.control_id} schema errors: {[e.message for e in errors]}"


@pytest.mark.parametrize("case", build_all_controls(), ids=lambda c: c.control_id)
def test_control_case_verdicts_and_determinism(case) -> None:
    r1 = evaluate_bundle(case.bundle)
    r2 = evaluate_bundle(copy.deepcopy(case.bundle))
    assert json.dumps(r1, sort_keys=True) == json.dumps(r2, sort_keys=True)

    for claim_id, expected_verdict in case.expected.items():
        actual_verdict = r1["claims"][claim_id]["verdict"]
        assert actual_verdict == expected_verdict, (
            f"{case.control_id} claim {claim_id}: expected {expected_verdict}, got {actual_verdict} "
            f"({r1['claims'][claim_id]['subclaims']})"
        )


def test_suite_acceptance_zero_false_successes() -> None:
    summary = run_all_controls()
    assert summary["total_controls"] == 22
    assert summary["all_passed"] is True
    assert summary["leakage_boundary_enforced"] is True
    assert summary["counts"]["false_successes"] == 0
    assert summary["counts"]["false_rejections"] == 0
    assert summary["counts"]["supported_positives"] > 0
    assert summary["counts"]["contradicted_expected"] > 0
    assert summary["counts"]["unverified_expected"] > 0


def test_three_state_conjunction_truth_table() -> None:
    assert conjoin(VERIFIED, VERIFIED) == VERIFIED
    assert conjoin(VERIFIED, UNVERIFIED) == UNVERIFIED
    assert conjoin(UNVERIFIED, VERIFIED) == UNVERIFIED
    assert conjoin(UNVERIFIED, UNVERIFIED) == UNVERIFIED
    assert conjoin(VERIFIED, CONTRADICTED) == CONTRADICTED
    assert conjoin(CONTRADICTED, VERIFIED) == CONTRADICTED
    assert conjoin(UNVERIFIED, CONTRADICTED) == CONTRADICTED
    assert conjoin(CONTRADICTED, UNVERIFIED) == CONTRADICTED
    assert conjoin(CONTRADICTED, CONTRADICTED) == CONTRADICTED


def test_c02_annotation_independence_and_leakage_rejection() -> None:
    clean = make_positive_fixture("syn_ctrl_02")
    baseline = evaluate_bundle(clean)

    for sidecar_label in ("success", "failure", "optimal"):
        envelope = {"vendor_sidecar": {"subtask_result": sidecar_label}, "bundle": copy.deepcopy(clean)}
        res = evaluate_bundle(envelope["bundle"])
        assert json.dumps(res, sort_keys=True) == json.dumps(baseline, sort_keys=True)

    for bad_key, bad_val in (
        ("filename", "open_box.mcap"),
        ("vendor_labels", ["cut tape"]),
        ("subtask_result", "success"),
        ("expected_verdict", "VERIFIED"),
        ("stepsModel", "gemini-2.5-pro"),
    ):
        polluted = copy.deepcopy(clean)
        polluted[bad_key] = bad_val
        with pytest.raises(AnnotationLeakageError):
            evaluate_bundle(polluted)

    bad_id = copy.deepcopy(clean)
    bad_id["episode_id"] = "open_box.mcap"
    with pytest.raises(AnnotationLeakageError):
        evaluate_bundle(bad_id)


def test_c04_retains_opened_at_least_once_and_sensitivity() -> None:
    c04 = next(c for c in build_all_controls() if c.control_id == "C04")
    res = evaluate_bundle(c04.bundle)
    claim_a = res["claims"]["A"]
    assert claim_a["verdict"] == CONTRADICTED
    assert claim_a["details"]["opened_at_least_once"] == VERIFIED
    assert claim_a["details"]["opened_at_least_once_refs"]
    assert set(claim_a["details"]["sensitivity"].keys()) == {"0.25s", "0.50s", "1.00s"}


def test_c07_and_c19_separate_holder_change_from_direct_transfer() -> None:
    for cid in ("C07", "C19"):
        case = next(c for c in build_all_controls() if c.control_id == cid)
        res = evaluate_bundle(case.bundle)
        claim_c = res["claims"]["C"]
        assert claim_c["verdict"] == CONTRADICTED
        assert claim_c["details"]["holder_change"] == VERIFIED
        assert claim_c["details"]["direct_transfer"] == CONTRADICTED


def test_c12_left_right_swap_role_invariance_and_hand_specific_reevaluation() -> None:
    orig = make_positive_fixture("syn_ctrl_12_orig")
    swapped = swap_left_right(orig)

    r_orig = evaluate_bundle(orig)
    r_swap = evaluate_bundle(swapped)
    for cid in ("A", "B", "C", "D"):
        assert r_orig["claims"][cid]["verdict"] == r_swap["claims"][cid]["verdict"] == VERIFIED

    assert r_orig["claims"]["C"]["details"]["hand_roles"]["giver_side"] == "right"
    assert r_orig["claims"]["C"]["details"]["hand_roles"]["receiver_side"] == "left"
    assert r_swap["claims"]["C"]["details"]["hand_roles"]["giver_side"] == "left"
    assert r_swap["claims"]["C"]["details"]["hand_roles"]["receiver_side"] == "right"

    hc_orig = evaluate_claim_c(orig, expected_giver_side="right", expected_receiver_side="left")
    hc_swap = evaluate_claim_c(swapped, expected_giver_side="right", expected_receiver_side="left")
    assert hc_orig["verdict"] == VERIFIED
    assert hc_swap["verdict"] == CONTRADICTED


def test_c13_derives_stage1_stage2_and_final_disengagement_from_neutral_observations() -> None:
    c13 = next(c for c in build_all_controls() if c.control_id == "C13")
    res = evaluate_bundle(c13.bundle)
    stages = res["claims"]["C"]["details"]["derived_transfer_stages"]
    assert stages["stage1_transfer"]["giver_release_refs"] == ["o_giver_release"]
    assert stages["stage2_bimanual_regrip_events"] == ["o_prev_holder_recontact"]
    assert stages["final_disengagement_events"] == ["o_prev_holder_final_release"]

    # Negative sub-case: re-grasp without subsequent final disengagement fails Claim C
    no_diseng = make_positive_fixture(
        "syn_ctrl_13_nodis",
        include_stage2_regrip=True,
        include_final_disengagement=False,
    )
    assert evaluate_bundle(no_diseng)["claims"]["C"]["verdict"] == CONTRADICTED


def test_c14_missing_modalities_explicit_and_never_promoted() -> None:
    c14 = next(c for c in build_all_controls() if c.control_id == "C14")
    res = evaluate_bundle(c14.bundle)
    assert res["claims"]["D_tactile"]["verdict"] == UNVERIFIED
    assert EVIDENCE_TACTILE in res["claims"]["D_tactile"]["missing_modalities"]
    assert res["claims"]["E"]["verdict"] == UNVERIFIED
    assert EVIDENCE_LOAD in res["claims"]["E"]["missing_modalities"]
    assert res["claims"]["F"]["verdict"] == UNVERIFIED
    assert EVIDENCE_TACTILE in res["claims"]["F"]["missing_modalities"]


def test_c18_calibrated_force_verified_exceeded_and_straddling() -> None:
    cal_ok = make_positive_fixture("syn_ctrl_18_ok", include_load_and_force=True)
    assert evaluate_claim_f(cal_ok, max_force_n=10.0)["verdict"] == VERIFIED

    cal_high = make_positive_fixture("syn_ctrl_18_high", include_load_and_force=True)
    for o in cal_high["observations"]:
        if o["observation_id"] == "o_force_meas":
            o["measurement"] = {"force_n": 15.0, "force_uncertainty_n": 0.5, "force_calibrated": True}
    assert evaluate_claim_f(cal_high, max_force_n=10.0)["verdict"] == CONTRADICTED

    cal_straddle = make_positive_fixture("syn_ctrl_18_straddle", include_load_and_force=True)
    for o in cal_straddle["observations"]:
        if o["observation_id"] == "o_force_meas":
            o["measurement"] = {"force_n": 9.9, "force_uncertainty_n": 0.3, "force_calibrated": True}
    assert evaluate_claim_f(cal_straddle, max_force_n=10.0)["verdict"] == UNVERIFIED


def test_c20_missing_samples_and_c21_unknown_clock_alignment_reason_codes() -> None:
    c20 = next(c for c in build_all_controls() if c.control_id == "C20")
    r20 = evaluate_bundle(c20.bundle)
    assert r20["claims"]["D"]["verdict"] == UNVERIFIED
    assert r20["claims"]["D"]["subclaims"][1]["reason_code"] == "missing_samples_overlap_ordering_window"

    c21 = next(c for c in build_all_controls() if c.control_id == "C21")
    r21 = evaluate_bundle(c21.bundle)
    assert r21["claims"]["D"]["verdict"] == UNVERIFIED
    assert r21["claims"]["D"]["subclaims"][1]["reason_code"] == "unknown_clock_alignment_uncertainty"

    # Unknown measurement_uncertainty_ns (None) also returns UNVERIFIED, never 0
    unk_meas = make_positive_fixture("syn_ctrl_unk_meas")
    for o in unk_meas["observations"]:
        if o["observation_id"] == "o_rec_contact":
            o["measurement_uncertainty_ns"] = None
    r_unk = evaluate_bundle(unk_meas)
    assert r_unk["claims"]["D"]["verdict"] == UNVERIFIED
    assert r_unk["claims"]["D"]["subclaims"][1]["reason_code"] == "unknown_measurement_uncertainty"


def test_blind_review_artifacts_contain_no_leading_assumptions(tmp_path: Path) -> None:
    leading_terms = (
        "stage 1",
        "stage 2",
        "stage1",
        "stage2",
        "two-stage",
        "handover",
        "re-grip",
        "regrip",
        "open_box",
        "knife",
        "carton_1",
        "tool_1",
        "chest-01",
    )
    tmpl = build_empty_template(
        episode_id="ep_blind_abcdef012345",
        origin_ns=ORIGIN,
        episode_start_ns=ORIGIN,
        episode_end_ns=ORIGIN + 40 * S,
        clock_domain="mcap_log_time",
        alignment_uncertainty_ns=None,
        hardware_capture_timestamps_present=False,
        streams=[],
    )
    blob = (BLIND_PROTOCOL_TEXT + "\n" + VIEWER_HTML + "\n" + json.dumps(tmpl)).lower()
    for term in leading_terms:
        assert term not in blob, f"Leading term {term!r} leaked into blind review artifacts!"

    assert tmpl["objects"] == []
    assert tmpl["clock"]["alignment_uncertainty_ns"] is None

    repo_inside = Path(__file__).resolve().parent / "forbidden_export"
    with pytest.raises(ValueError, match="Refusing to write blind review bundle inside repository"):
        _ensure_outside_repo(repo_inside)

    p = tmp_path / "template.json"
    p.write_text(json.dumps(tmpl, indent=2), encoding="utf-8")
    v = validate_submission(p)
    assert v["valid_schema"] is True
    assert v["independent_human_reference_complete"] is False
    assert v["review_status"] == "template_unfilled"


def test_chest05b_1500_case_robustness_suite_and_determinism() -> None:
    from research.chestnut.robustness import MASTER_SEED, run_robustness_suite

    r1 = run_robustness_suite(MASTER_SEED)
    r2 = run_robustness_suite(MASTER_SEED)
    assert r1["digest_sha256"] == r2["digest_sha256"]
    assert r1["total_cases"] == 1500
    assert r1["all_passed"] is True
    assert r1["false_successes"] == 0
    assert r1["classification"]["total_checks"] > 2000
    assert r1["classification"]["mismatches"] == 0
    assert r1["classification"]["false_successes"] == 0
    assert r1["consistency_invariance"]["total_checks"] > 1000
    assert r1["consistency_invariance"]["violations"] == 0
    assert r1["monotonicity_preservation"]["total_checks"] > 400
    assert r1["monotonicity_preservation"]["false_success_promotions"] == 0
    assert r1["rejection_checks"]["rejected"] == r1["rejection_checks"]["total"] == 175
    assert r1["rejection_checks"]["unhandled_exceptions"] == 0
    assert r1["counterexamples"] == []


def test_robustness_reporting_separates_monotonicity_from_classification() -> None:
    """Negative test for reporting code: interchanging CONTRADICTED<->UNVERIFIED
    passes monotonicity preservation without contributing any exact-label match
    to the classification confusion matrix.
    """
    from research.chestnut.robustness import _record_monotonicity, new_stats

    stats = new_stats()
    _record_monotonicity(stats, "negative_base_perturbations", "neg_test_1", "C", CONTRADICTED, UNVERIFIED)
    _record_monotonicity(stats, "negative_base_perturbations", "neg_test_2", "C", UNVERIFIED, CONTRADICTED)
    assert stats["monotonicity_preservation"]["total_checks"] == 2
    assert stats["monotonicity_preservation"]["preserved_non_verified"] == 2
    assert stats["monotonicity_preservation"]["false_success_promotions"] == 0
    assert stats["classification"]["total_checks"] == 0
    for exp_row in stats["classification"]["confusion_matrix"].values():
        assert all(count == 0 for count in exp_row.values())


def test_legacy_0006652_modality_spoof_downgrades_rejected() -> None:
    """Preserve migration rejections for old 0006652 evidence-downgrade relabelings."""
    from research.chestnut.evaluator import BundleValidationError, EVIDENCE_KINEMATIC, EVIDENCE_VISUAL

    # 1. force_left relabeled to visual_evidence without compatible source/stream change
    b_load = make_positive_fixture("syn_mig_load", include_load_and_force=True)
    for o in b_load["observations"]:
        if o["evidence_class"] == EVIDENCE_LOAD:
            o["evidence_class"] = EVIDENCE_VISUAL
    with pytest.raises(BundleValidationError):
        evaluate_bundle(b_load)

    # 2. cam_right_wrist relabeled to kinematic_inference without moving stream to joints_*
    b_kin = make_positive_fixture("syn_mig_kin")
    for o in b_kin["observations"]:
        if o["object_id"] == "tool_1":
            o["evidence_class"] = EVIDENCE_KINEMATIC
    with pytest.raises(BundleValidationError):
        evaluate_bundle(b_kin)


def test_unseen_permutations_of_simultaneous_holds_and_contacts() -> None:
    """All 6 permutations of simultaneous holds + shared contact must give UNVERIFIED."""
    import itertools

    base = make_positive_fixture("syn_perm_sim")
    base["observations"] = [o for o in base["observations"] if o["event_type"] != "object_release"]
    sim_obs = []
    other_obs = []
    for o in base["observations"]:
        if o["event_type"] in ("object_held", "shared_contact_bimanual"):
            o["earliest_ns"] = ORIGIN + 20_600_000_000
            o["latest_ns"] = ORIGIN + 22_000_000_000
            sim_obs.append(o)
        else:
            other_obs.append(o)
    assert len(sim_obs) == 3

    for perm in itertools.permutations(sim_obs):
        b = copy.deepcopy(base)
        b["observations"] = other_obs + list(perm)
        res = evaluate_bundle(b, expected_giver_side="right", expected_receiver_side="left")
        assert res["claims"]["C"]["verdict"] == UNVERIFIED
        assert res["claims"]["D"]["verdict"] == UNVERIFIED


def test_interrupted_load_transfer_with_post_release_resupport() -> None:
    """Receiver supports -> unloads -> giver releases -> receiver re-supports after mid-air gap -> CONTRADICTED."""
    from research.chestnut.controls import _obs

    b = make_positive_fixture("syn_load_gap", include_load_and_force=True)
    b["observations"] = [o for o in b["observations"] if o["event_type"] != "contact_force_measured"]
    b["observations"].extend(
        [
            _obs(
                "o_rec_unload_mid",
                "syn_load_gap",
                "force_left",
                20.30,
                20.35,
                "hand_left",
                "left",
                "tool_1",
                "mechanical_load_released",
                meas_unc_ms=5.0,
                evidence_source="force_sensor",
                evidence_class=EVIDENCE_LOAD,
            ),
            _obs(
                "o_rec_resupport_late",
                "syn_load_gap",
                "force_left",
                20.58,
                20.60,
                "hand_left",
                "left",
                "tool_1",
                "mechanical_load_supported",
                meas_unc_ms=5.0,
                evidence_source="force_sensor",
                evidence_class=EVIDENCE_LOAD,
            ),
        ]
    )
    assert evaluate_bundle(b)["claims"]["E"]["verdict"] == CONTRADICTED


def test_validate_submission_fails_closed_when_jsonschema_missing(tmp_path: Path, monkeypatch) -> None:
    """Missing jsonschema dependency must fail closed while preserving human attestation status."""
    import sys

    bundle = {
        "schema_version": "0.1",
        "review_status": "independent_human_reference",
        "episode_id": "ep_blind_abcdef012345",
        "clock": {
            "clock_domain": "mcap_log_time",
            "origin_ns": ORIGIN,
            "episode_start_ns": ORIGIN,
            "episode_end_ns": ORIGIN + 40 * S,
            "required_end_ns": ORIGIN + 40 * S,
            "alignment_uncertainty_ns": None,
            "hardware_capture_timestamps_present": False,
        },
        "streams": [
            {
                "stream_id": "/ego_camera",
                "modality": "rgb_ego",
                "sampling_period_ns": 16_680_000,
                "capture_timestamp_present": False,
                "calibration_present": True,
                "alignment_uncertainty_ns": None,
            }
        ],
        "objects": [{"object_id": "obj_1", "category": "object"}],
        "actors": [{"actor_id": "scene", "hand_side": "none"}],
        "coverage": {"complete_spans": [], "missing_observations": []},
        "observations": [
            {
                "observation_id": "h_obs_01",
                "episode_id": "ep_blind_abcdef012345",
                "stream_id": "/ego_camera",
                "sample_ref": f"/ego_camera@{ORIGIN}",
                "earliest_ns": ORIGIN,
                "latest_ns": ORIGIN + 100_000_000,
                "measurement_uncertainty_ns": 17_000_000,
                "actor": "scene",
                "hand_side": "none",
                "object_id": "obj_1",
                "event_type": "box_state_closed",
                "evidence_source": "blind_human_review",
                "evidence_class": "visual_evidence",
                "observation_mode": "direct_observation",
                "fresh_capture": True,
                "visibility": "clear",
                "quality": "high",
                "reason": "blind visual check",
                "provenance": {"origin_id": "human_reviewer_alice", "blind_pass": True},
                "evidence_refs": ["/ego_camera@1700000000000000000"],
            }
        ],
    }
    p = tmp_path / "human_ref.json"
    p.write_text(json.dumps(bundle, indent=2), encoding="utf-8")

    monkeypatch.setitem(sys.modules, "jsonschema", None)
    res = validate_submission(p)
    assert res["schema_validated"] is False
    assert res["valid_schema"] is False
    assert res["structural_eligible"] is False
    assert res["human_independence_attested"] is True
    assert res["independent_human_reference_complete"] is False
    assert any("jsonschema" in e for e in res["errors"])


def test_human_reference_validator_accepts_genuine_blind_human_submission(tmp_path: Path) -> None:
    bundle = {
        "schema_version": "0.1",
        "review_status": "independent_human_reference",
        "episode_id": "ep_blind_abcdef012345",
        "clock": {
            "clock_domain": "mcap_log_time",
            "origin_ns": ORIGIN,
            "episode_start_ns": ORIGIN,
            "episode_end_ns": ORIGIN + 40 * S,
            "required_end_ns": ORIGIN + 40 * S,
            "alignment_uncertainty_ns": None,
            "hardware_capture_timestamps_present": False,
        },
        "streams": [
            {
                "stream_id": "/ego_camera",
                "modality": "rgb_ego",
                "sampling_period_ns": 16_680_000,
                "capture_timestamp_present": False,
                "calibration_present": True,
                "alignment_uncertainty_ns": None,
            }
        ],
        "objects": [{"object_id": "obj_1", "category": "object"}],
        "actors": [{"actor_id": "scene", "hand_side": "none"}],
        "coverage": {"complete_spans": [], "missing_observations": []},
        "observations": [
            {
                "observation_id": "h_obs_01",
                "episode_id": "ep_blind_abcdef012345",
                "stream_id": "/ego_camera",
                "sample_ref": f"/ego_camera@{ORIGIN}",
                "earliest_ns": ORIGIN,
                "latest_ns": ORIGIN + 100_000_000,
                "measurement_uncertainty_ns": 17_000_000,
                "actor": "scene",
                "hand_side": "none",
                "object_id": "obj_1",
                "event_type": "box_state_closed",
                "evidence_source": "blind_human_review",
                "evidence_class": "visual_evidence",
                "observation_mode": "direct_observation",
                "fresh_capture": True,
                "visibility": "clear",
                "quality": "high",
                "reason": "blind visual check",
                "provenance": {"origin_id": "human_reviewer_alice", "blind_pass": True},
                "evidence_refs": ["/ego_camera@1700000000000000000"],
            }
        ],
    }
    p = tmp_path / "human_ref.json"
    p.write_text(json.dumps(bundle, indent=2), encoding="utf-8")
    res = validate_submission(p)
    assert res["valid_schema"] is True
    assert res["independent_human_reference_complete"] is True
    assert res["human_reference_blockers"] == []

    # Human submission claiming tactile/force on an RGB camera stream must fail submission validation
    forged = copy.deepcopy(bundle)
    forged["observations"][0].update(
        event_type="contact_force_measured",
        evidence_class="tactile_measurement",
        measurement={"force_n": 3.0, "force_uncertainty_n": 0.1, "force_calibrated": True},
    )
    p_forged = tmp_path / "human_rgb_force.json"
    p_forged.write_text(json.dumps(forged, indent=2), encoding="utf-8")
    res_forged = validate_submission(p_forged)
    assert res_forged["valid_schema"] is False
    assert res_forged["independent_human_reference_complete"] is False
    assert any("cannot supply" in e for e in res_forged["errors"])


def test_direct_pass_followed_by_later_setdown_remains_verified() -> None:
    """CHEST-05E: A genuine direct hand-to-hand pass followed later by setting the tool down stays VERIFIED."""
    from research.chestnut.controls import _obs

    b = make_positive_fixture("syn_pass_then_setdown", include_load_and_force=True)
    for o in b["observations"]:
        if o["observation_id"] == "o_tool_hold_l":
            o["latest_ns"] = ORIGIN + int(28.0 * S)
    b["observations"].extend(
        [
            _obs(
                "o_left_setdown_later",
                "syn_pass_then_setdown",
                "cam_ego",
                28.2,
                28.4,
                "hand_left",
                "left",
                "tool_1",
                "object_placed_on_surface",
                measurement={"surface_id": "surface_1"},
            ),
            _obs(
                "o_left_release_later",
                "syn_pass_then_setdown",
                "cam_left_wrist",
                28.45,
                28.55,
                "hand_left",
                "left",
                "tool_1",
                "object_release",
            ),
        ]
    )
    res = evaluate_bundle(b)
    for cid in ("A", "B", "C", "D", "E"):
        assert res["claims"][cid]["verdict"] == VERIFIED, (cid, res["claims"][cid])


def test_fresh_multi_hold_sequences() -> None:
    """CHEST-05E: Multi-hold sequences isolate candidate episodes without cross-episode stitching."""
    from research.chestnut.controls import _obs

    # Subcase 1: Early failed co-hold (left releases at 15.3s while right holds), then genuine direct pass at 20.5s
    b1 = make_positive_fixture("syn_multih_1")
    b1["observations"].extend(
        [
            _obs(
                "o_early_contact_l",
                "syn_multih_1",
                "cam_left_wrist",
                14.9,
                15.0,
                "hand_left",
                "left",
                "tool_1",
                "object_contact_onset",
            ),
            _obs(
                "o_early_hold_l",
                "syn_multih_1",
                "cam_left_wrist",
                15.0,
                15.2,
                "hand_left",
                "left",
                "tool_1",
                "object_held",
            ),
            _obs(
                "o_early_rel_l",
                "syn_multih_1",
                "cam_left_wrist",
                15.25,
                15.30,
                "hand_left",
                "left",
                "tool_1",
                "object_release",
            ),
        ]
    )
    res1 = evaluate_bundle(b1)
    assert res1["claims"]["C"]["verdict"] == VERIFIED
    assert res1["claims"]["D"]["verdict"] == VERIFIED

    # If the genuine Episode 2 onset occurred AFTER giver release, the relinquished Episode 1 onset cannot save Claim D!
    b1_late = copy.deepcopy(b1)
    for o in b1_late["observations"]:
        if o["observation_id"] == "o_rec_contact":
            o["earliest_ns"] = ORIGIN + int(20.75 * S)
            o["latest_ns"] = ORIGIN + int(20.80 * S)
    assert evaluate_bundle(b1_late)["claims"]["D"]["verdict"] == CONTRADICTED

    # Subcase 2: Genuine direct pass at 20.5s, later set-down at 26.5s, and same-hand re-pickup at 28.0s
    b2 = make_positive_fixture("syn_multih_2")
    for o in b2["observations"]:
        if o["observation_id"] == "o_tool_hold_l":
            o["latest_ns"] = ORIGIN + int(26.0 * S)
    b2["observations"].extend(
        [
            _obs(
                "o_l_place_26",
                "syn_multih_2",
                "cam_ego",
                26.5,
                26.7,
                "hand_left",
                "left",
                "tool_1",
                "object_placed_on_surface",
            ),
            _obs(
                "o_l_pick_28",
                "syn_multih_2",
                "cam_ego",
                28.0,
                28.2,
                "hand_left",
                "left",
                "tool_1",
                "object_picked_from_surface",
            ),
            _obs(
                "o_l_hold_28",
                "syn_multih_2",
                "cam_left_wrist",
                28.3,
                30.0,
                "hand_left",
                "left",
                "tool_1",
                "object_held",
            ),
        ]
    )
    res2 = evaluate_bundle(b2)
    assert res2["claims"]["C"]["verdict"] == VERIFIED
    assert res2["claims"]["D"]["verdict"] == VERIFIED


def test_validate_submission_manifest_exact_vs_nonexistent_in_range_ref(tmp_path: Path) -> None:
    """CHEST-05E: Valid exported camera ref passes; nonexistent in-range timestamp & hand mismatch fail."""
    import io

    writer = pytest.importorskip("mcap_protobuf.writer")
    image = pytest.importorskip("PIL.Image")
    from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
    from research.chestnut.blind_review_helper import prepare_blind_pack

    spec = descriptor_pb2.FileDescriptorProto(name="mref_image.proto", package="mref", syntax="proto3")
    msg = spec.message_type.add(name="CompressedImage")
    msg.field.add(name="data", number=1, type=12, label=1)
    pool = descriptor_pool.DescriptorPool()
    pool.Add(spec)
    cls = message_factory.GetMessageClass(pool.FindMessageTypeByName("mref.CompressedImage"))
    buf = io.BytesIO()
    image.new("RGB", (16, 16), "green").save(buf, format="JPEG")
    jpg = buf.getvalue()

    mcap_path = tmp_path / "tiny_export.mcap"
    t0 = ORIGIN + 123
    t1 = ORIGIN + 123 + 33_333_333
    with mcap_path.open("wb") as fh, writer.Writer(fh) as w:
        for ts in (t0, t1):
            w.write_message("/ego_camera", cls(data=jpg), log_time=ts, publish_time=ts)

    export_dir = prepare_blind_pack(mcap_path, tmp_path / "pack")
    template = json.loads((export_dir / "template_observation_v0.1.json").read_text(encoding="utf-8"))
    template["review_status"] = "independent_human_reference"
    template["objects"] = [{"object_id": "obj_1", "category": "object"}]
    valid_ref = f"/ego_camera@{t0}"
    template["observations"] = [
        {
            "observation_id": "h_obs_01",
            "episode_id": template["episode_id"],
            "stream_id": "/ego_camera",
            "sample_ref": valid_ref,
            "earliest_ns": t0,
            "latest_ns": t1,
            "measurement_uncertainty_ns": 17_000_000,
            "actor": "scene",
            "hand_side": "none",
            "object_id": "obj_1",
            "event_type": "box_state_closed",
            "evidence_source": "blind_human_review",
            "evidence_class": "visual_evidence",
            "observation_mode": "direct_observation",
            "fresh_capture": True,
            "visibility": "clear",
            "quality": "high",
            "reason": "visible closed container",
            "provenance": {"origin_id": "human_reviewer_bob", "blind_pass": True},
            "evidence_refs": [valid_ref],
        }
    ]

    p_valid = tmp_path / "valid_sub.json"
    p_valid.write_text(json.dumps(template, indent=2), encoding="utf-8")
    r_valid = validate_submission(p_valid, manifest_path=export_dir)
    assert r_valid["manifest_verified"] is True
    assert r_valid["structural_eligible"] is True
    assert r_valid["independent_human_reference_complete"] is True

    # Mutate timestamp to an IN-RANGE but NONEXISTENT frame timestamp (t0 + 500_000 ns)
    ghost = copy.deepcopy(template)
    ghost_ref = f"/ego_camera@{t0 + 500_000}"
    ghost["observations"][0]["sample_ref"] = ghost_ref
    ghost["observations"][0]["evidence_refs"] = [ghost_ref]
    p_ghost = tmp_path / "ghost_sub.json"
    p_ghost.write_text(json.dumps(ghost, indent=2), encoding="utf-8")
    # Without manifest, in-range ref is structurally inside bounds; WITH manifest, nonexistent frame is rejected!
    r_ghost = validate_submission(p_ghost, manifest_path=export_dir)
    assert r_ghost["manifest_verified"] is False
    assert r_ghost["structural_eligible"] is False
    assert r_ghost["independent_human_reference_complete"] is False
    assert any("not found in export manifest" in e for e in r_ghost["errors"])

    # Actor hand_side mismatch (hand_left declared as 'left', observation claims 'right') must fail
    bad_hand = copy.deepcopy(template)
    bad_hand["observations"][0]["actor"] = "hand_left"
    bad_hand["observations"][0]["hand_side"] = "right"
    p_hand = tmp_path / "bad_hand.json"
    p_hand.write_text(json.dumps(bad_hand, indent=2), encoding="utf-8")
    r_hand = validate_submission(p_hand, manifest_path=export_dir)
    assert r_hand["structural_eligible"] is False
    assert r_hand["independent_human_reference_complete"] is False
    assert any("does not match declared hand_side" in e for e in r_hand["errors"])


def test_freeze_reference_gates_supporting_views_and_wrong_time(tmp_path: Path) -> None:
    """CHEST-05F: Strict freeze rejects missing manifest & wrong-time-only refs; accepts primary + supporting views."""
    import io
    import subprocess
    import sys

    writer = pytest.importorskip("mcap_protobuf.writer")
    image = pytest.importorskip("PIL.Image")
    from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
    from research.chestnut.blind_review_helper import freeze_reference, prepare_blind_pack

    spec = descriptor_pb2.FileDescriptorProto(name="frz_image.proto", package="frz", syntax="proto3")
    msg = spec.message_type.add(name="CompressedImage")
    msg.field.add(name="data", number=1, type=12, label=1)
    pool = descriptor_pool.DescriptorPool()
    pool.Add(spec)
    cls = message_factory.GetMessageClass(pool.FindMessageTypeByName("frz.CompressedImage"))
    buf = io.BytesIO()
    image.new("RGB", (16, 16), "purple").save(buf, format="JPEG")
    jpg = buf.getvalue()

    mcap_path = tmp_path / "freeze_export.mcap"
    t0 = ORIGIN + 123
    t_mid = t0 + 1_000_000_000
    t_end = t0 + 2_000_000_000
    with mcap_path.open("wb") as fh, writer.Writer(fh) as w:
        for ts in (t0, t_mid, t_end):
            w.write_message("/ego_camera", cls(data=jpg), log_time=ts, publish_time=ts)
            w.write_message("/left/wrist_camera_upright", cls(data=jpg), log_time=ts, publish_time=ts)

    export_dir = prepare_blind_pack(mcap_path, tmp_path / "pack")
    template = json.loads((export_dir / "template_observation_v0.1.json").read_text(encoding="utf-8"))
    template["review_status"] = "independent_human_reference"
    template["objects"] = [{"object_id": "obj_1", "category": "object"}]
    primary_ref = f"/ego_camera@{t_end}"
    support_view_ref = f"/left/wrist_camera_upright@{t_end}"
    template["observations"] = [
        {
            "observation_id": "h_obs_end",
            "episode_id": template["episode_id"],
            "stream_id": "/ego_camera",
            "sample_ref": primary_ref,
            "earliest_ns": t_end - 100_000_000,
            "latest_ns": t_end,
            "measurement_uncertainty_ns": 17_000_000,
            "actor": "scene",
            "hand_side": "none",
            "object_id": "obj_1",
            "event_type": "box_state_open",
            "evidence_source": "blind_human_review",
            "evidence_class": "visual_evidence",
            "observation_mode": "direct_observation",
            "fresh_capture": True,
            "visibility": "clear",
            "quality": "high",
            "reason": "endpoint open with corroborating wrist camera",
            "provenance": {"origin_id": "human_reviewer_carol", "blind_pass": True},
            "evidence_refs": [primary_ref, support_view_ref],
        }
    ]

    p_valid = tmp_path / "valid_freeze.json"
    p_valid.write_text(json.dumps(template, indent=2), encoding="utf-8")

    # 1. Missing manifest MUST be rejected by strict freeze
    r_no_man = freeze_reference(p_valid, None)
    assert r_no_man["frozen"] is False
    assert r_no_man["manifest_sha256"] is None
    assert any("manifest" in b.lower() for b in r_no_man["freeze_blockers"])

    # 2. Valid primary + supporting view freezes with both SHA-256 hashes recorded
    receipt_path = tmp_path / "freeze_receipt.json"
    r_ok = freeze_reference(p_valid, export_dir, output_path=receipt_path)
    assert r_ok["frozen"] is True
    assert r_ok["episode_id"] == template["episode_id"]
    assert len(r_ok["submission_sha256"]) == 64
    assert len(r_ok["manifest_sha256"]) == 64
    assert receipt_path.exists()

    # 3. CLI `freeze` rejects missing manifest (exit 1) and accepts valid manifest (exit 0)
    cli_fail = subprocess.run(
        [sys.executable, "-m", "research.chestnut.blind_review_helper", "freeze", "--bundle", str(p_valid)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert cli_fail.returncode == 1
    cli_ok = subprocess.run(
        [
            sys.executable,
            "-m",
            "research.chestnut.blind_review_helper",
            "freeze",
            "--bundle",
            str(p_valid),
            "--manifest",
            str(export_dir),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert cli_ok.returncode == 0
    assert json.loads(cli_ok.stdout)["frozen"] is True

    # 4. Wrong-time-only evidence (even with unknown measurement uncertainty) MUST fail freeze
    wrong_time = copy.deepcopy(template)
    old_ref = f"/ego_camera@{t0}"
    wrong_time["observations"][0]["measurement_uncertainty_ns"] = None
    wrong_time["observations"][0]["sample_ref"] = old_ref
    wrong_time["observations"][0]["evidence_refs"] = [old_ref, support_view_ref]
    p_wrong = tmp_path / "wrong_time.json"
    p_wrong.write_text(json.dumps(wrong_time, indent=2), encoding="utf-8")
    r_wrong = freeze_reference(p_wrong, export_dir)
    assert r_wrong["frozen"] is False
    assert r_wrong["validation"]["manifest_verified"] is False
    assert r_wrong["validation"]["independent_human_reference_complete"] is False
