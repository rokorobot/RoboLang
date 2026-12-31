"""CHEST-02A / CHEST-04 / CHEST-05 deterministic pytest suite (isolated in research/chestnut)."""
from __future__ import annotations

import copy
import json
from pathlib import Path

import jsonschema
import pytest

from research.chestnut.blind_review_helper import (
    SCHEMA_PATH,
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


def test_all_18_controls_conform_to_observation_v0_1_schema(observation_schema: dict) -> None:
    validator = jsonschema.Draft202012Validator(observation_schema)
    cases = build_all_controls()
    assert len(cases) == 18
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
    assert summary["total_controls"] == 18
    assert summary["all_passed"] is True
    assert summary["leakage_boundary_enforced"] is True
    assert summary["counts"]["false_successes"] == 0
    assert summary["counts"]["false_rejections"] == 0
    assert summary["counts"]["supported_positives"] > 0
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

    # External sidecar label flip cannot affect clean bundle evaluation
    for sidecar_label in ("success", "failure", "optimal"):
        envelope = {"vendor_sidecar": {"subtask_result": sidecar_label}, "bundle": copy.deepcopy(clean)}
        res = evaluate_bundle(envelope["bundle"])
        assert json.dumps(res, sort_keys=True) == json.dumps(baseline, sort_keys=True)

    # Direct injection of any forbidden annotation key or filename is rejected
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


def test_c07_separates_holder_change_from_direct_transfer() -> None:
    c07 = next(c for c in build_all_controls() if c.control_id == "C07")
    res = evaluate_bundle(c07.bundle)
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

    # Hand-specific check (right->left) passes on orig and is CONTRADICTED after consistent swap
    hc_orig = evaluate_claim_c(orig, expected_giver_side="right", expected_receiver_side="left")
    hc_swap = evaluate_claim_c(swapped, expected_giver_side="right", expected_receiver_side="left")
    assert hc_orig["verdict"] == VERIFIED
    assert hc_swap["verdict"] == CONTRADICTED


def test_c13_preserves_stage1_stage2_and_final_disengagement_separately() -> None:
    c13 = next(c for c in build_all_controls() if c.control_id == "C13")
    res = evaluate_bundle(c13.bundle)
    stages = res["claims"]["C"]["details"]["transfer_stages"]
    assert stages["stage1_transfer_events"] == ["o_stage1_done"]
    assert stages["stage2_bimanual_regrip_events"] == ["o_stage2_regrip"]
    assert stages["final_disengagement_events"] == ["o_final_diseng"]

    # Negative sub-case: Stage 2 re-grip without subsequent final disengagement fails Claim C
    no_diseng = make_positive_fixture(
        "syn_ctrl_13_nodis",
        include_stage2_regrip=True,
        include_final_disengagement=False,
    )
    res_no_diseng = evaluate_bundle(no_diseng)
    assert res_no_diseng["claims"]["C"]["verdict"] == CONTRADICTED


def test_c14_missing_modalities_explicit_and_never_promoted() -> None:
    c14 = next(c for c in build_all_controls() if c.control_id == "C14")
    res = evaluate_bundle(c14.bundle)
    assert res["claims"]["D_tactile"]["verdict"] == UNVERIFIED
    assert EVIDENCE_TACTILE in res["claims"]["D_tactile"]["missing_modalities"]
    assert res["claims"]["E"]["verdict"] == UNVERIFIED
    assert EVIDENCE_LOAD in res["claims"]["E"]["missing_modalities"]
    assert res["claims"]["F"]["verdict"] == UNVERIFIED
    assert EVIDENCE_TACTILE in res["claims"]["F"]["missing_modalities"]


def test_c18_calibrated_force_verified_and_exceeded_contradicted() -> None:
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


def test_blind_review_helper_refuses_in_repo_export_and_never_falsely_completes(tmp_path: Path) -> None:
    repo_inside = Path(__file__).resolve().parent / "forbidden_export"
    with pytest.raises(ValueError, match="Refusing to write blind review bundle inside repository"):
        _ensure_outside_repo(repo_inside)

    # Empty template validates against schema but is NEVER marked as a completed human reference
    tmpl = build_empty_template(
        episode_id="ep_blind_abcdef012345",
        origin_ns=ORIGIN,
        episode_start_ns=ORIGIN,
        episode_end_ns=ORIGIN + 40 * S,
        clock_domain="mcap_log_time",
        alignment_uncertainty_ns=25_000_000,
        hardware_capture_timestamps_present=False,
        streams=[],
    )
    p = tmp_path / "template.json"
    p.write_text(json.dumps(tmpl, indent=2), encoding="utf-8")
    v = validate_submission(p)
    assert v["valid_schema"] is True
    assert v["independent_human_reference_complete"] is False
    assert v["review_status"] == "template_unfilled"
