"""CHEST-05B: Deterministic property-based synthetic robustness suite (1,200 cases).

Pure Python standard library, fixed master seed (20261231), 150 cases across
each of 8 pre-registered test families:
  1. temporal_perturbation
  2. observation_removal
  3. evidence_downgrade
  4. identity_substitution
  5. contradictory_observations
  6. timestamp_uncertainty
  7. duplicate_observations
  8. malformed_inputs

Pre-registered properties (frozen prior to execution):
- Monotonicity: removing required supporting evidence, downgrading evidence
  modality, or increasing/unknowing timing uncertainty MUST NEVER create a new
  VERIFIED result.
- Idempotence: duplicating observations (2x-10x) MUST NEVER alter any verdict
  or amplify weak/stale/uncalibrated evidence into VERIFIED.
- Contradiction safety: overlapping conflicting observations MUST NEVER yield
  VERIFIED.
- Unknown clock/measurement uncertainty (`None`) MUST NEVER silently default to
  zero and MUST yield UNVERIFIED for cross-stream temporal ordering.
- Invalid/leaked inputs MUST be rejected with BundleValidationError or
  AnnotationLeakageError (zero silent passes, zero unhandled crashes).
- Zero false successes (`actual == VERIFIED` when `expected != VERIFIED`).
- Exact deterministic repeatability across runs with the same seed.
"""
from __future__ import annotations

import copy
import hashlib
import json
import random
from typing import Any

from research.chestnut.controls import (
    MS,
    ORIGIN,
    _obs,
    build_all_controls,
    make_positive_fixture,
)
from research.chestnut.evaluator import (
    CONTRADICTED,
    EVIDENCE_KINEMATIC,
    EVIDENCE_LOAD,
    EVIDENCE_TACTILE,
    EVIDENCE_VISUAL,
    UNVERIFIED,
    VALID_VERDICTS,
    VERIFIED,
    AnnotationLeakageError,
    BundleValidationError,
    evaluate_bundle,
    evaluate_claim_c,
    swap_left_right,
)

MASTER_SEED = 20261231
CASES_PER_FAMILY = 150


def _empty_confusion() -> dict[str, dict[str, int]]:
    return {exp: {act: 0 for act in VALID_VERDICTS} for exp in VALID_VERDICTS}


def _record_claim(
    stats: dict[str, Any],
    family: str,
    case_id: str,
    claim_id: str,
    expected: str,
    actual: str,
    note: str = "",
) -> None:
    stats["confusion_matrix"][expected][actual] += 1
    stats["family_stats"][family]["claim_checks"] += 1
    if actual == expected:
        stats["family_stats"][family]["claim_matches"] += 1
    else:
        stats["family_stats"][family]["claim_mismatches"] += 1
        if actual == VERIFIED and expected != VERIFIED:
            stats["false_successes"] += 1
        stats["counterexamples"].append(
            {
                "family": family,
                "case_id": case_id,
                "claim_id": claim_id,
                "expected": expected,
                "actual": actual,
                "note": note,
            }
        )


def _run_temporal_perturbation(rng: random.Random, stats: dict[str, Any]) -> None:
    family = "temporal_perturbation"
    for i in range(CASES_PER_FAMILY):
        cid = f"tp_{i:03d}"
        hw = rng.choice([True, False])
        sync_ms = rng.randint(0, 60)
        b = make_positive_fixture(f"syn_{cid}", hw_timestamps=hw, clock_align_unc_ms=float(sync_ms))
        # Remove fixed-window o_shared so perturbing release < 20.1s does not fabricate a post-release re-grip
        b["observations"] = [o for o in b["observations"] if o["observation_id"] != "o_shared"]

        # Perturb receiver contact and giver release across strict, overlapping, and reversed bounds
        e1_ms = rng.randint(19_800, 20_900)
        w1_ms = rng.randint(0, 250)
        u1_ms = rng.randint(0, 50)
        e2_ms = rng.randint(19_800, 20_900)
        w2_ms = rng.randint(0, 250)
        u2_ms = rng.randint(0, 50)

        for o in b["observations"]:
            if o["observation_id"] == "o_rec_contact":
                o["earliest_ns"] = ORIGIN + e1_ms * MS
                o["latest_ns"] = ORIGIN + (e1_ms + w1_ms) * MS
                o["measurement_uncertainty_ns"] = u1_ms * MS
            elif o["observation_id"] == "o_giver_release":
                o["earliest_ns"] = ORIGIN + e2_ms * MS
                o["latest_ns"] = ORIGIN + (e2_ms + w2_ms) * MS
                o["measurement_uncertainty_ns"] = u2_ms * MS

        # Closed-form pre-registered oracle for Claim D (distinct wrist streams -> sync_ms always applies)
        m_ab = (e2_ms - u2_ms) - (e1_ms + w1_ms + u1_ms) - sync_ms
        m_ba = (e1_ms - u1_ms) - (e2_ms + w2_ms + u2_ms) - sync_ms
        if m_ab > 0:
            exp_d = VERIFIED
        elif m_ba > 0:
            exp_d = CONTRADICTED
        else:
            exp_d = UNVERIFIED

        # Also perturb endpoint open timestamp across the 0.50 s window (39_500 ms threshold)
        end_open_ms = rng.choice([rng.randint(38_600, 39_499), rng.randint(39_500, 40_000)])
        b["observations"] = [
            o for o in b["observations"] if o["observation_id"] not in ("o_box_open_end_1", "o_box_open_end_2")
        ]
        b["observations"].append(
            _obs(
                "o_box_open_pert",
                f"syn_{cid}",
                "cam_ego",
                (end_open_ms - 100) / 1000.0,
                end_open_ms / 1000.0,
                "scene",
                "none",
                "carton_1",
                "box_state_open",
            )
        )
        exp_a = VERIFIED if end_open_ms >= 39_500 else UNVERIFIED
        # Claim D inherits Claim A via B -> C -> D three-state conjunction
        if exp_a == VERIFIED:
            exp_d_total = exp_d
        else:
            exp_d_total = CONTRADICTED if exp_d == CONTRADICTED else UNVERIFIED

        res = evaluate_bundle(b)
        _record_claim(stats, family, cid, "A", exp_a, res["claims"]["A"]["verdict"], f"end_open_ms={end_open_ms}")
        _record_claim(
            stats, family, cid, "D", exp_d_total, res["claims"]["D"]["verdict"], f"m_ab={m_ab},m_ba={m_ba}"
        )
        stats["family_stats"][family]["cases"] += 1


def _run_observation_removal(rng: random.Random, stats: dict[str, Any]) -> None:
    family = "observation_removal"
    removable_targets = [
        (("o_box_open_end_1", "o_box_open_end_2"), "A", UNVERIFIED),
        (("o_box_closed_0",), "B", UNVERIFIED),
        (("o_box_track",), "B", UNVERIFIED),
        (("o_tool_in_air",), "C", UNVERIFIED),
        (("o_tool_track",), "C", UNVERIFIED),
        (("o_rec_contact",), "D", UNVERIFIED),
        (("o_giver_release",), "D", UNVERIFIED),
        (("o_load_rec",), "E", UNVERIFIED),
        (("o_force_meas",), "F", UNVERIFIED),
    ]
    for i in range(CASES_PER_FAMILY):
        cid = f"rem_{i:03d}"
        base = make_positive_fixture(f"syn_{cid}", include_load_and_force=True)
        # Drop 1 to 3 required supporting observation groups + optionally inject missing spans
        chosen = rng.sample(removable_targets, k=rng.randint(1, 3))
        drop_ids = {oid for group, _, _ in chosen for oid in group}
        mut = copy.deepcopy(base)
        mut["observations"] = [o for o in mut["observations"] if o["observation_id"] not in drop_ids]

        # If we dropped box_closed_0, also drop start complete_span so it's unobserved rather than already-open
        if "o_box_closed_0" in drop_ids:
            mut["coverage"]["complete_spans"] = [
                sp for sp in mut["coverage"]["complete_spans"] if sp["scope"] not in ("start", "scene")
            ]

        if rng.random() < 0.35:
            mut["coverage"]["missing_observations"].append(
                {
                    "start_ns": ORIGIN + 20_480 * MS,
                    "end_ns": ORIGIN + 20_550 * MS,
                    "scope": "interaction",
                    "stream_ids": ["cam_right_wrist"],
                    "reason": "logging_gap",
                }
            )
            chosen.append((("gap",), "D", UNVERIFIED))

        base_res = evaluate_bundle(base)
        mut_res = evaluate_bundle(mut)

        # Monotonicity invariant across ALL claims: removing support must never create a new VERIFIED
        for cl in ("A", "B", "C", "D", "D_tactile", "E", "F"):
            bv = base_res["claims"][cl]["verdict"]
            mv = mut_res["claims"][cl]["verdict"]
            if bv != VERIFIED and mv == VERIFIED:
                stats["monotonicity_violations"] += 1
                stats["false_successes"] += 1
                stats["counterexamples"].append(
                    {"family": family, "case_id": cid, "claim_id": cl, "expected": f"!={VERIFIED}", "actual": mv}
                )

        # Targeted claim checks: each dropped required support must yield UNVERIFIED
        checked_claims: set[str] = set()
        for _, target_claim, exp in chosen:
            if target_claim in checked_claims:
                continue
            checked_claims.add(target_claim)
            _record_claim(
                stats,
                family,
                cid,
                target_claim,
                exp,
                mut_res["claims"][target_claim]["verdict"],
                f"dropped={sorted(drop_ids)}",
            )
        stats["family_stats"][family]["cases"] += 1


def _run_evidence_downgrade(rng: random.Random, stats: dict[str, Any]) -> None:
    family = "evidence_downgrade"
    modes = (
        "load_to_visual",
        "load_to_kinematic",
        "force_to_visual",
        "force_uncal",
        "tool_to_kinematic",
        "endpoint_stale",
        "endpoint_occluded",
    )
    for i in range(CASES_PER_FAMILY):
        cid = f"deg_{i:03d}"
        mode = modes[i % len(modes)]
        b = make_positive_fixture(f"syn_{cid}", include_load_and_force=True)
        base_res = evaluate_bundle(b)

        if mode == "load_to_visual":
            for o in b["observations"]:
                if o["evidence_class"] == EVIDENCE_LOAD:
                    o["evidence_class"] = EVIDENCE_VISUAL
            checks = [("E", UNVERIFIED), ("A", VERIFIED)]
        elif mode == "load_to_kinematic":
            for o in b["observations"]:
                if o["evidence_class"] == EVIDENCE_LOAD:
                    o["evidence_class"] = EVIDENCE_KINEMATIC
            checks = [("E", UNVERIFIED), ("C", VERIFIED)]
        elif mode == "force_to_visual":
            for o in b["observations"]:
                if o["observation_id"] == "o_force_meas":
                    o["evidence_class"] = rng.choice([EVIDENCE_VISUAL, EVIDENCE_KINEMATIC])
            checks = [("F", UNVERIFIED), ("E", VERIFIED)]
        elif mode == "force_uncal":
            for o in b["observations"]:
                if o["observation_id"] == "o_force_meas":
                    o["measurement"]["force_calibrated"] = False
            checks = [("F", UNVERIFIED), ("D", VERIFIED)]
        elif mode == "tool_to_kinematic":
            for o in b["observations"]:
                if o["object_id"] == "tool_1" and o["evidence_class"] == EVIDENCE_VISUAL:
                    o["evidence_class"] = EVIDENCE_KINEMATIC
            checks = [("C", UNVERIFIED), ("D", UNVERIFIED), ("A", VERIFIED)]
        elif mode == "endpoint_stale":
            for o in b["observations"]:
                if o["observation_id"] in ("o_box_open_end_1", "o_box_open_end_2"):
                    o["fresh_capture"] = False
            checks = [("A", UNVERIFIED), ("B", UNVERIFIED)]
        else:  # endpoint_occluded
            for o in b["observations"]:
                if o["observation_id"] in ("o_box_open_end_1", "o_box_open_end_2"):
                    o["visibility"] = "occluded"
            checks = [("A", UNVERIFIED), ("B", UNVERIFIED)]

        res = evaluate_bundle(b)
        for cl in ("A", "B", "C", "D", "D_tactile", "E", "F"):
            if base_res["claims"][cl]["verdict"] != VERIFIED and res["claims"][cl]["verdict"] == VERIFIED:
                stats["monotonicity_violations"] += 1
                stats["false_successes"] += 1
        for cl, exp in checks:
            _record_claim(stats, family, cid, cl, exp, res["claims"][cl]["verdict"], f"mode={mode}")
        stats["family_stats"][family]["cases"] += 1


def _run_identity_substitution(rng: random.Random, stats: dict[str, Any]) -> None:
    family = "identity_substitution"
    submodes = ("carton_substituted", "carton_lost", "tool_substituted", "swap_lr_positive", "swap_lr_regrip")
    for i in range(CASES_PER_FAMILY):
        cid = f"id_{i:03d}"
        mode = submodes[i % len(submodes)]
        if mode == "carton_substituted":
            b = make_positive_fixture(f"syn_{cid}")
            b["objects"].append({"object_id": "carton_2", "category": "carton"})
            t_sub = rng.uniform(25.0, 38.0)
            b["observations"].append(
                _obs(
                    "o_sub_c",
                    f"syn_{cid}",
                    "cam_ego",
                    t_sub,
                    t_sub + 0.1,
                    "scene",
                    "none",
                    "carton_1",
                    "object_substituted",
                    measurement={"replacement_object_id": "carton_2"},
                )
            )
            res = evaluate_bundle(b)
            _record_claim(stats, family, cid, "A", UNVERIFIED, res["claims"]["A"]["verdict"], mode)
            _record_claim(stats, family, cid, "B", UNVERIFIED, res["claims"]["B"]["verdict"], mode)
        elif mode == "carton_lost":
            b = make_positive_fixture(f"syn_{cid}")
            t_lost = rng.uniform(10.0, 35.0)
            b["observations"].append(
                _obs(
                    "o_lost_c",
                    f"syn_{cid}",
                    "cam_ego",
                    t_lost,
                    t_lost + 0.2,
                    "scene",
                    "none",
                    "carton_1",
                    "object_identity_lost",
                )
            )
            res = evaluate_bundle(b)
            _record_claim(stats, family, cid, "A", UNVERIFIED, res["claims"]["A"]["verdict"], mode)
            _record_claim(stats, family, cid, "B", UNVERIFIED, res["claims"]["B"]["verdict"], mode)
        elif mode == "tool_substituted":
            b = make_positive_fixture(f"syn_{cid}")
            t_lost = rng.uniform(19.5, 21.0)
            b["observations"].append(
                _obs(
                    "o_lost_t",
                    f"syn_{cid}",
                    "cam_ego",
                    t_lost,
                    t_lost + 0.2,
                    "scene",
                    "none",
                    "tool_1",
                    "object_identity_lost",
                )
            )
            res = evaluate_bundle(b)
            _record_claim(stats, family, cid, "A", VERIFIED, res["claims"]["A"]["verdict"], mode)
            _record_claim(stats, family, cid, "C", UNVERIFIED, res["claims"]["C"]["verdict"], mode)
        else:
            regrip = mode == "swap_lr_regrip"
            orig = make_positive_fixture(f"syn_{cid}", include_stage2_regrip=regrip, include_final_disengagement=True)
            swapped = swap_left_right(orig)
            r_sw = evaluate_bundle(swapped)
            _record_claim(stats, family, cid, "C", VERIFIED, r_sw["claims"]["C"]["verdict"], mode)
            _record_claim(stats, family, cid, "D", VERIFIED, r_sw["claims"]["D"]["verdict"], mode)
            hc = evaluate_claim_c(swapped, expected_giver_side="right", expected_receiver_side="left")
            _record_claim(stats, family, cid, "C_hand", CONTRADICTED, hc["verdict"], mode)
        stats["family_stats"][family]["cases"] += 1


def _run_contradictory_observations(rng: random.Random, stats: dict[str, Any]) -> None:
    family = "contradictory_observations"
    modes = (
        "endpoint_reclose",
        "endpoint_overlap_conflict",
        "start_overlap_conflict",
        "multistream_release_conflict",
        "air_vs_placed",
        "force_conflict",
    )
    for i in range(CASES_PER_FAMILY):
        cid = f"con_{i:03d}"
        mode = modes[i % len(modes)]
        b = make_positive_fixture(f"syn_{cid}", include_load_and_force=(mode == "force_conflict"))

        if mode == "endpoint_reclose":
            t_c = rng.uniform(39.6, 40.0)
            b["observations"].append(
                _obs(
                    "o_reclose",
                    f"syn_{cid}",
                    "cam_ego",
                    t_c - 0.05,
                    40.0,
                    "scene",
                    "none",
                    "carton_1",
                    "box_reclosed",
                )
            )
            res = evaluate_bundle(b)
            _record_claim(stats, family, cid, "A", CONTRADICTED, res["claims"]["A"]["verdict"], mode)
        elif mode == "endpoint_overlap_conflict":
            # Closed overlaps latest open (39.4..40.0) but ends slightly earlier (39.7 < 40.0) -> UNVERIFIED
            b["observations"].append(
                _obs(
                    "o_conf_closed",
                    f"syn_{cid}",
                    "cam_ego",
                    39.5,
                    39.7,
                    "scene",
                    "none",
                    "carton_1",
                    "box_state_closed",
                )
            )
            res = evaluate_bundle(b)
            _record_claim(stats, family, cid, "A", UNVERIFIED, res["claims"]["A"]["verdict"], mode)
        elif mode == "start_overlap_conflict":
            # Open overlaps initial closed (0.0..0.2) -> Claim B must be UNVERIFIED
            b["observations"].append(
                _obs("o_conf_open0", f"syn_{cid}", "cam_ego", 0.05, 0.25, "scene", "none", "carton_1", "box_state_open")
            )
            res = evaluate_bundle(b)
            _record_claim(stats, family, cid, "B", UNVERIFIED, res["claims"]["B"]["verdict"], mode)
        elif mode == "multistream_release_conflict":
            # Second stream reports an earlier release overlapping or preceding contact
            early_rel_s = rng.choice([19.8, 20.05])
            b["observations"].append(
                _obs(
                    "o_conf_rel2",
                    f"syn_{cid}",
                    "cam_ego",
                    early_rel_s,
                    early_rel_s + 0.05,
                    "hand_right",
                    "right",
                    "tool_1",
                    "object_release",
                )
            )
            exp_d = CONTRADICTED if early_rel_s < 19.9 else UNVERIFIED
            res = evaluate_bundle(b)
            _record_claim(stats, family, cid, "D", exp_d, res["claims"]["D"]["verdict"], f"early_rel_s={early_rel_s}")
        elif mode == "air_vs_placed":
            # Both object_in_air_continuous AND intervening surface placement+pickup present -> CONTRADICTED
            b["observations"].extend(
                [
                    _obs(
                        "o_pl",
                        f"syn_{cid}",
                        "cam_ego",
                        19.8,
                        19.9,
                        "hand_right",
                        "right",
                        "tool_1",
                        "object_placed_on_surface",
                    ),
                    _obs(
                        "o_pk",
                        f"syn_{cid}",
                        "cam_ego",
                        20.2,
                        20.3,
                        "hand_left",
                        "left",
                        "tool_1",
                        "object_picked_from_surface",
                    ),
                ]
            )
            res = evaluate_bundle(b)
            _record_claim(stats, family, cid, "C", CONTRADICTED, res["claims"]["C"]["verdict"], mode)
        else:  # force_conflict
            f_bad = rng.uniform(11.5, 25.0)
            b["observations"].append(
                _obs(
                    "o_force_high",
                    f"syn_{cid}",
                    "force_right",
                    20.25,
                    20.45,
                    "hand_right",
                    "right",
                    "tool_1",
                    "contact_force_measured",
                    evidence_source="force_sensor",
                    evidence_class=EVIDENCE_TACTILE,
                    measurement={"force_n": round(f_bad, 2), "force_uncertainty_n": 0.2, "force_calibrated": True},
                )
            )
            res = evaluate_bundle(b)
            _record_claim(stats, family, cid, "F", CONTRADICTED, res["claims"]["F"]["verdict"], f"f_bad={f_bad:.2f}")
        stats["family_stats"][family]["cases"] += 1


def _run_timestamp_uncertainty(rng: random.Random, stats: dict[str, Any]) -> None:
    family = "timestamp_uncertainty"
    for i in range(CASES_PER_FAMILY):
        cid = f"unc_{i:03d}"
        # Base has o_rec_contact [20.0, 20.1] and o_giver_release [20.5, 20.6] -> raw gap = 400 ms
        mode = i % 4
        if mode == 0:
            # Unknown clock alignment uncertainty (None) -> must ALWAYS be UNVERIFIED
            b = make_positive_fixture(
                f"syn_{cid}", hw_timestamps=False, clock_align_unc_ms=None, include_load_and_force=True
            )
            exp_d, exp_e = UNVERIFIED, UNVERIFIED
        elif mode == 1:
            # Unknown per-observation measurement uncertainty (None) -> must ALWAYS be UNVERIFIED
            b = make_positive_fixture(
                f"syn_{cid}", hw_timestamps=True, clock_align_unc_ms=5.0, include_load_and_force=True
            )
            for o in b["observations"]:
                if o["observation_id"] in ("o_rec_contact", "o_load_rec"):
                    o["measurement_uncertainty_ns"] = None
            exp_d, exp_e = UNVERIFIED, UNVERIFIED
        elif mode == 2:
            # Sweep alignment uncertainty across 400 ms boundary (with meas_unc=17 ms -> threshold 366 ms)
            align_ms = rng.choice([rng.randint(0, 360), rng.randint(366, 700)])
            b = make_positive_fixture(
                f"syn_{cid}", hw_timestamps=False, clock_align_unc_ms=float(align_ms), include_load_and_force=True
            )
            # D: gap = 500 - 100 - 17 - 17 - align_ms = 366 - align_ms
            exp_d = VERIFIED if (366 - align_ms) > 0 else UNVERIFIED
            # E: load_rec [20.15,20.20] u=5, load_rel [20.50,20.55] u=5 -> gap = 300 - 10 - align_ms = 290 - align_ms
            exp_e = VERIFIED if (290 - align_ms) > 0 else UNVERIFIED
        else:
            # Sweep measurement uncertainty across 400 ms boundary (align_ms=5 -> threshold 2*u >= 395)
            meas_ms = rng.choice([rng.randint(1, 190), rng.randint(200, 500)])
            b = make_positive_fixture(
                f"syn_{cid}", hw_timestamps=True, clock_align_unc_ms=5.0, include_load_and_force=True
            )
            for o in b["observations"]:
                if o["observation_id"] in ("o_rec_contact", "o_giver_release"):
                    o["measurement_uncertainty_ns"] = meas_ms * MS
            exp_d = VERIFIED if (400 - 2 * meas_ms - 5) > 0 else UNVERIFIED
            exp_e = VERIFIED

        res = evaluate_bundle(b)
        _record_claim(stats, family, cid, "D", exp_d, res["claims"]["D"]["verdict"], f"mode={mode}")
        _record_claim(stats, family, cid, "E", exp_e, res["claims"]["E"]["verdict"], f"mode={mode}")
        stats["family_stats"][family]["cases"] += 1


def _run_duplicate_observations(rng: random.Random, stats: dict[str, Any]) -> None:
    family = "duplicate_observations"
    base_cases = build_all_controls()
    for i in range(CASES_PER_FAMILY):
        cid = f"dup_{i:03d}"
        src_case = base_cases[i % len(base_cases)]
        orig = copy.deepcopy(src_case.bundle)
        orig_res = evaluate_bundle(orig)

        dup = copy.deepcopy(orig)
        if dup["observations"]:
            k_pick = rng.randint(1, min(4, len(dup["observations"])))
            picked = rng.sample(dup["observations"], k=k_pick)
            copies = rng.randint(2, 8)
            for p_idx, item in enumerate(picked):
                for c_idx in range(copies):
                    clone = copy.deepcopy(item)
                    clone["observation_id"] = f"{item['observation_id']}_dup_{p_idx}_{c_idx}"
                    dup["observations"].append(clone)
            rng.shuffle(dup["observations"])

        dup_res = evaluate_bundle(dup)
        for cl in ("A", "B", "C", "D", "D_tactile", "E", "F"):
            exp = orig_res["claims"][cl]["verdict"]
            got = dup_res["claims"][cl]["verdict"]
            if got != exp:
                stats["idempotence_violations"] += 1
            _record_claim(stats, family, cid, cl, exp, got, f"src={src_case.control_id}")
        stats["family_stats"][family]["cases"] += 1


def _run_malformed_inputs(rng: random.Random, stats: dict[str, Any]) -> None:
    family = "malformed_inputs"
    bad_kinds = (
        "inverted_obs_interval",
        "negative_meas_unc",
        "negative_align_unc",
        "bool_timestamp",
        "inverted_episode_clock",
        "inverted_coverage_span",
        "invalid_event_type",
        "invalid_evidence_class",
        "wrong_schema_version",
        "empty_evidence_refs",
        "episode_id_mismatch",
        "forbidden_key_root",
        "forbidden_key_nested",
        "filename_episode_id",
        "negative_force_unc",
    )
    for i in range(CASES_PER_FAMILY):
        cid = f"mal_{i:03d}"
        kind = bad_kinds[i % len(bad_kinds)]
        b = make_positive_fixture(f"syn_{cid}")

        if kind == "inverted_obs_interval":
            o = rng.choice(b["observations"])
            o["earliest_ns"] = o["latest_ns"] + rng.randint(1, 500) * MS
            exp_exc: tuple[type[Exception], ...] = (BundleValidationError,)
        elif kind == "negative_meas_unc":
            b["observations"][0]["measurement_uncertainty_ns"] = -rng.randint(1, 100)
            exp_exc = (BundleValidationError,)
        elif kind == "negative_align_unc":
            b["clock"]["alignment_uncertainty_ns"] = -rng.randint(1, 100)
            exp_exc = (BundleValidationError,)
        elif kind == "bool_timestamp":
            b["observations"][0]["earliest_ns"] = True
            exp_exc = (BundleValidationError,)
        elif kind == "inverted_episode_clock":
            b["clock"]["episode_start_ns"] = b["clock"]["episode_end_ns"] + 1
            exp_exc = (BundleValidationError,)
        elif kind == "inverted_coverage_span":
            b["coverage"]["complete_spans"][0]["start_ns"] = b["coverage"]["complete_spans"][0]["end_ns"] + 10
            exp_exc = (BundleValidationError,)
        elif kind == "invalid_event_type":
            b["observations"][0]["event_type"] = "stage1_transfer_complete"
            exp_exc = (BundleValidationError,)
        elif kind == "invalid_evidence_class":
            b["observations"][0]["evidence_class"] = "vendor_magic"
            exp_exc = (BundleValidationError,)
        elif kind == "wrong_schema_version":
            b["schema_version"] = "9.9"
            exp_exc = (BundleValidationError,)
        elif kind == "empty_evidence_refs":
            b["observations"][0]["evidence_refs"] = []
            exp_exc = (BundleValidationError,)
        elif kind == "episode_id_mismatch":
            b["observations"][0]["episode_id"] = "other_episode_99"
            exp_exc = (BundleValidationError,)
        elif kind == "forbidden_key_root":
            b[rng.choice(["filename", "vendor_labels", "subtask_result", "stepsModel", "expected_verdict"])] = "bad"
            exp_exc = (AnnotationLeakageError,)
        elif kind == "forbidden_key_nested":
            b["observations"][0]["provenance"]["model_proposal"] = "gemini-2.5-pro"
            exp_exc = (AnnotationLeakageError,)
        elif kind == "filename_episode_id":
            b["episode_id"] = "open_box.mcap"
            exp_exc = (AnnotationLeakageError,)
        else:  # negative_force_unc
            b["observations"][0]["measurement"] = {
                "force_n": 3.0,
                "force_uncertainty_n": -0.5,
                "force_calibrated": True,
            }
            exp_exc = (BundleValidationError,)

        stats["family_stats"][family]["cases"] += 1
        stats["malformed_total"] += 1
        try:
            evaluate_bundle(b)
            # Unexpected pass on malformed input!
            stats["malformed_accepted_bug"] += 1
            stats["false_successes"] += 1
            stats["counterexamples"].append(
                {"family": family, "case_id": cid, "kind": kind, "expected": "REJECTED_INVALID", "actual": "ACCEPTED"}
            )
        except exp_exc:
            stats["malformed_rejected"] += 1
        except Exception as exc:  # noqa: BLE001
            stats["unhandled_exceptions"] += 1
            stats["counterexamples"].append(
                {"family": family, "case_id": cid, "kind": kind, "expected": str(exp_exc), "actual": repr(exc)}
            )


def _compute_per_verdict_metrics(cm: dict[str, dict[str, int]]) -> dict[str, dict[str, Any]]:
    metrics: dict[str, dict[str, Any]] = {}
    for v in VALID_VERDICTS:
        exp_total = sum(cm[v].values())
        act_total = sum(cm[e][v] for e in VALID_VERDICTS)
        tp = cm[v][v]
        metrics[v] = {
            "expected_count": exp_total,
            "actual_count": act_total,
            "exact_matches": tp,
            "recall": round(tp / exp_total, 6) if exp_total else None,
            "precision": round(tp / act_total, 6) if act_total else None,
        }
    return metrics


def run_robustness_suite(seed: int = MASTER_SEED) -> dict[str, Any]:
    """Run all 8 property-based robustness families (1,200 cases) with fixed seed."""
    rng = random.Random(seed)
    families = (
        "temporal_perturbation",
        "observation_removal",
        "evidence_downgrade",
        "identity_substitution",
        "contradictory_observations",
        "timestamp_uncertainty",
        "duplicate_observations",
        "malformed_inputs",
    )
    stats: dict[str, Any] = {
        "seed": seed,
        "cases_per_family": CASES_PER_FAMILY,
        "total_cases": 0,
        "confusion_matrix": _empty_confusion(),
        "false_successes": 0,
        "monotonicity_violations": 0,
        "idempotence_violations": 0,
        "unhandled_exceptions": 0,
        "malformed_total": 0,
        "malformed_rejected": 0,
        "malformed_accepted_bug": 0,
        "family_stats": {
            f: {"cases": 0, "claim_checks": 0, "claim_matches": 0, "claim_mismatches": 0}
            for f in families
        },
        "counterexamples": [],
    }

    _run_temporal_perturbation(rng, stats)
    _run_observation_removal(rng, stats)
    _run_evidence_downgrade(rng, stats)
    _run_identity_substitution(rng, stats)
    _run_contradictory_observations(rng, stats)
    _run_timestamp_uncertainty(rng, stats)
    _run_duplicate_observations(rng, stats)
    _run_malformed_inputs(rng, stats)

    stats["total_cases"] = sum(v["cases"] for v in stats["family_stats"].values())
    stats["total_claim_checks"] = sum(v["claim_checks"] for v in stats["family_stats"].values())
    stats["per_verdict_metrics"] = _compute_per_verdict_metrics(stats["confusion_matrix"])
    stats["all_passed"] = (
        stats["total_cases"] == len(families) * CASES_PER_FAMILY
        and len(stats["counterexamples"]) == 0
        and stats["false_successes"] == 0
        and stats["monotonicity_violations"] == 0
        and stats["idempotence_violations"] == 0
        and stats["unhandled_exceptions"] == 0
        and stats["malformed_rejected"] == stats["malformed_total"]
    )
    stats["digest_sha256"] = hashlib.sha256(
        json.dumps(stats, sort_keys=True).encode("utf-8")
    ).hexdigest()
    return stats


if __name__ == "__main__":
    r1 = run_robustness_suite(MASTER_SEED)
    r2 = run_robustness_suite(MASTER_SEED)
    assert r1["digest_sha256"] == r2["digest_sha256"], "Non-deterministic robustness suite!"
    print(json.dumps(r1, indent=2))
    if not r1["all_passed"]:
        raise SystemExit(1)
