"""CHEST-04 standalone deterministic physical evidence evaluator.

Pure Python standard library implementation with zero core RoboLang or third-party
runtime dependencies. Operates strictly on versioned `observation-v0.1` bundles
and rejects any input carrying filenames, vendor/model labels, task titles, or
expected verdicts.

Owner decisions enforced in code:
1. Stage 1 transfer, Stage 2 bimanual re-grip, and final disengagement are
   preserved and reported as separate events.
2. Evidence classification (`evidence_class`) is kept strictly separate from
   verification verdicts.
3. Exactly three verdicts exist: VERIFIED, CONTRADICTED, UNVERIFIED.
4. Visual evidence, kinematic inference, tactile measurement, and mechanical
   load evidence are distinct modalities.
5. Visual or kinematic evidence never promotes tactile or quantitative force
   verification.
"""
from __future__ import annotations

import copy
import re
from typing import Any

VERIFIED = "VERIFIED"
CONTRADICTED = "CONTRADICTED"
UNVERIFIED = "UNVERIFIED"
VALID_VERDICTS = (VERIFIED, CONTRADICTED, UNVERIFIED)

EVIDENCE_VISUAL = "visual_evidence"
EVIDENCE_KINEMATIC = "kinematic_inference"
EVIDENCE_TACTILE = "tactile_measurement"
EVIDENCE_LOAD = "mechanical_load_evidence"
VALID_EVIDENCE_CLASSES = frozenset(
    {EVIDENCE_VISUAL, EVIDENCE_KINEMATIC, EVIDENCE_TACTILE, EVIDENCE_LOAD}
)

GROUNDED_OBJECT_CLASSES = frozenset({EVIDENCE_VISUAL, EVIDENCE_TACTILE, EVIDENCE_LOAD})
TACTILE_OR_LOAD_CLASSES = frozenset({EVIDENCE_TACTILE, EVIDENCE_LOAD})

DEFAULT_ENDPOINT_WINDOW_NS = 500_000_000  # 0.50 s pilot convention
SENSITIVITY_WINDOWS_NS = (250_000_000, 500_000_000, 1_000_000_000)  # 0.25, 0.50, 1.00 s

FORBIDDEN_ANNOTATION_KEYS = frozenset(
    {
        "filename",
        "file_name",
        "source_filename",
        "task_title",
        "task_name",
        "vendor_labels",
        "supplied_labels",
        "actions",
        "subtasks",
        "subtask_result",
        "action_score",
        "expected_verdict",
        "expected_verdicts",
        "steps",
        "stepsModel",
        "model_proposal",
    }
)

_FILENAME_LEAK_RE = re.compile(r"\.(mcap|mp4|json|bag|db3)\b", re.IGNORECASE)


class AnnotationLeakageError(ValueError):
    """Raised when forbidden vendor labels, filenames, or outcomes enter the evaluator."""


class BundleValidationError(ValueError):
    """Raised when an observation bundle violates v0.1 structural invariants."""


def conjoin(*verdicts: str) -> str:
    """Three-state conjunction logic.

    - Any CONTRADICTED defeats the conjunction -> CONTRADICTED.
    - All VERIFIED -> VERIFIED.
    - Otherwise (at least one UNVERIFIED, no CONTRADICTED) -> UNVERIFIED.
    """
    if not verdicts:
        return UNVERIFIED
    for v in verdicts:
        if v not in VALID_VERDICTS:
            raise ValueError(f"Invalid verdict: {v!r}")
    if CONTRADICTED in verdicts:
        return CONTRADICTED
    if all(v == VERIFIED for v in verdicts):
        return VERIFIED
    return UNVERIFIED


def _find_forbidden_keys(obj: Any, prefix: str = "") -> list[str]:
    hits: list[str] = []
    if isinstance(obj, dict):
        for k, v in obj.items():
            path = f"{prefix}.{k}" if prefix else str(k)
            if k in FORBIDDEN_ANNOTATION_KEYS:
                hits.append(path)
            hits.extend(_find_forbidden_keys(v, path))
    elif isinstance(obj, list):
        for i, item in enumerate(obj):
            hits.extend(_find_forbidden_keys(item, f"{prefix}[{i}]"))
    return hits


def validate_bundle(bundle: dict[str, Any]) -> None:
    """Enforce annotation independence and v0.1 structural invariants."""
    if not isinstance(bundle, dict):
        raise BundleValidationError("Observation bundle must be a JSON object")

    forbidden = _find_forbidden_keys(bundle)
    if forbidden:
        raise AnnotationLeakageError(
            f"Annotation/label leakage rejected at evaluator boundary: {forbidden}"
        )

    if bundle.get("schema_version") != "0.1":
        raise BundleValidationError(f"Unsupported schema_version: {bundle.get('schema_version')!r}")

    ep_id = bundle.get("episode_id")
    if not isinstance(ep_id, str) or not ep_id:
        raise BundleValidationError("episode_id must be a non-empty string")
    if _FILENAME_LEAK_RE.search(ep_id):
        raise AnnotationLeakageError(f"episode_id appears to leak a filename: {ep_id!r}")

    clock = bundle.get("clock")
    if not isinstance(clock, dict):
        raise BundleValidationError("Missing clock metadata object")
    for req in (
        "clock_domain",
        "origin_ns",
        "episode_start_ns",
        "episode_end_ns",
        "alignment_uncertainty_ns",
        "hardware_capture_timestamps_present",
    ):
        if req not in clock:
            raise BundleValidationError(f"Missing clock.{req}")
    if clock["episode_start_ns"] > clock["episode_end_ns"]:
        raise BundleValidationError("clock.episode_start_ns > clock.episode_end_ns")
    if clock["alignment_uncertainty_ns"] < 0:
        raise BundleValidationError("clock.alignment_uncertainty_ns must be >= 0")

    observations = bundle.get("observations")
    if not isinstance(observations, list):
        raise BundleValidationError("observations must be a list")

    for idx, obs in enumerate(observations):
        if not isinstance(obs, dict):
            raise BundleValidationError(f"observations[{idx}] must be an object")
        if obs.get("episode_id") != ep_id:
            raise BundleValidationError(f"observations[{idx}].episode_id does not match bundle")
        if obs.get("earliest_ns", 0) > obs.get("latest_ns", -1):
            raise BundleValidationError(f"observations[{idx}]: earliest_ns > latest_ns")
        if obs.get("measurement_uncertainty_ns", -1) < 0:
            raise BundleValidationError(f"observations[{idx}]: measurement_uncertainty_ns < 0")
        ev_cls = obs.get("evidence_class")
        if ev_cls not in VALID_EVIDENCE_CLASSES:
            raise BundleValidationError(f"observations[{idx}]: invalid evidence_class {ev_cls!r}")
        refs = obs.get("evidence_refs")
        if not isinstance(refs, list) or not refs:
            raise BundleValidationError(f"observations[{idx}]: evidence_refs must be non-empty")


def _stream_map(bundle: dict[str, Any]) -> dict[str, dict[str, Any]]:
    return {s["stream_id"]: s for s in bundle.get("streams", [])}


def effective_alignment_uncertainty_ns(
    bundle: dict[str, Any],
    obs_a: dict[str, Any],
    obs_b: dict[str, Any],
) -> int:
    """Compute cross-event synchronization uncertainty in nanoseconds.

    Sampling frequency alone does NOT establish timing accuracy. When hardware
    capture timestamps are absent on the bundle or on either stream, or when
    comparing events across distinct streams, the documented clock and stream
    alignment uncertainties widen the comparison interval.
    """
    clock = bundle["clock"]
    smap = _stream_map(bundle)
    sa = smap.get(obs_a["stream_id"], {})
    sb = smap.get(obs_b["stream_id"], {})

    hw_bundle = bool(clock.get("hardware_capture_timestamps_present", False))
    hw_a = bool(sa.get("capture_timestamp_present", False))
    same_stream = obs_a["stream_id"] == obs_b["stream_id"]

    if same_stream and hw_bundle and hw_a:
        return 0

    return max(
        int(clock.get("alignment_uncertainty_ns", 0)),
        int(sa.get("alignment_uncertainty_ns", 0)),
        int(sb.get("alignment_uncertainty_ns", 0)),
    )


def compare_event_order(
    bundle: dict[str, Any],
    first: dict[str, Any],
    second: dict[str, Any],
) -> dict[str, Any]:
    """Strict interval precedence test: does `first` strictly precede `second`?

    Incorporates both per-event measurement uncertainty and cross-stream /
    host-logging alignment uncertainty.
    """
    sync_unc = effective_alignment_uncertainty_ns(bundle, first, second)
    first_latest_eff = int(first["latest_ns"]) + int(first["measurement_uncertainty_ns"])
    second_earliest_eff = int(second["earliest_ns"]) - int(second["measurement_uncertainty_ns"])
    margin_ab = second_earliest_eff - first_latest_eff - sync_unc

    second_latest_eff = int(second["latest_ns"]) + int(second["measurement_uncertainty_ns"])
    first_earliest_eff = int(first["earliest_ns"]) - int(first["measurement_uncertainty_ns"])
    margin_ba = first_earliest_eff - second_latest_eff - sync_unc

    if margin_ab > 0:
        verdict = VERIFIED
        reason_code = "strict_precedence_verified"
    elif margin_ba > 0:
        verdict = CONTRADICTED
        reason_code = "strict_reverse_order"
    else:
        verdict = UNVERIFIED
        reason_code = "overlapping_uncertainty_intervals"

    return {
        "verdict": verdict,
        "reason_code": reason_code,
        "sync_uncertainty_ns": sync_unc,
        "margin_first_before_second_ns": margin_ab,
        "margin_second_before_first_ns": margin_ba,
        "first_effective_interval_ns": [first_earliest_eff, first_latest_eff],
        "second_effective_interval_ns": [second_earliest_eff, second_latest_eff],
    }


def _collect_classes(obs_list: list[dict[str, Any]]) -> list[str]:
    return sorted({o["evidence_class"] for o in obs_list})


def _collect_refs(obs_list: list[dict[str, Any]]) -> list[str]:
    refs: set[str] = set()
    for o in obs_list:
        refs.add(o["observation_id"])
        refs.update(o.get("evidence_refs", []))
    return sorted(refs)


def _missing_spans(
    bundle: dict[str, Any],
    scopes: set[str],
    start_ns: int | None = None,
    end_ns: int | None = None,
) -> list[dict[str, Any]]:
    hits = []
    for m in bundle.get("coverage", {}).get("missing_observations", []):
        if m.get("scope") not in scopes:
            continue
        if start_ns is not None and m["end_ns"] < start_ns:
            continue
        if end_ns is not None and m["start_ns"] > end_ns:
            continue
        hits.append(m)
    return hits


def _has_complete_coverage(bundle: dict[str, Any], scopes: set[str]) -> bool:
    return any(c.get("scope") in scopes for c in bundle.get("coverage", {}).get("complete_spans", []))


def _subclaim(
    name: str,
    verdict: str,
    reason_code: str,
    explanation: str,
    obs_list: list[dict[str, Any]] | None = None,
    extra: dict[str, Any] | None = None,
) -> dict[str, Any]:
    obs_list = obs_list or []
    out: dict[str, Any] = {
        "name": name,
        "verdict": verdict,
        "reason_code": reason_code,
        "explanation": explanation,
        "evidence_classes": _collect_classes(obs_list),
        "evidence_refs": _collect_refs(obs_list),
    }
    if extra:
        out["details"] = extra
    return out


def _evaluate_endpoint_window(
    bundle: dict[str, Any],
    carton_id: str,
    window_ns: int,
) -> dict[str, Any]:
    clock = bundle["clock"]
    end_ns = int(clock["episode_end_ns"])
    req_end_ns = clock.get("required_end_ns")
    win_start = max(int(clock["episode_start_ns"]), end_ns - window_ns)

    # 1. Truncation check
    trunc_missing = [
        m for m in _missing_spans(bundle, {"endpoint", "scene"}) if m.get("reason") == "truncated"
    ]
    if (req_end_ns is not None and end_ns < int(req_end_ns)) or trunc_missing:
        return _subclaim(
            "fresh_endpoint_open_state",
            UNVERIFIED,
            "episode_truncated",
            "Recording ended before required end time; endpoint state cannot be verified.",
            extra={"episode_end_ns": end_ns, "required_end_ns": req_end_ns},
        )

    # 2. Target identity check
    id_breaks = [
        o
        for o in bundle["observations"]
        if o["object_id"] == carton_id
        and o["event_type"] in ("object_substituted", "object_identity_lost")
    ]
    if id_breaks:
        return _subclaim(
            "fresh_endpoint_open_state",
            UNVERIFIED,
            "target_identity_unverified",
            "Target carton identity was lost or substituted before endpoint.",
            id_breaks,
        )

    # 3. Gather all grounded carton state observations
    state_types = ("box_state_open", "box_flaps_separated", "box_state_closed", "box_reclosed")
    carton_obs = [
        o
        for o in bundle["observations"]
        if o["object_id"] == carton_id
        and o["event_type"] in state_types
        and o["evidence_class"] in GROUNDED_OBJECT_CLASSES
        and o["visibility"] != "occluded"
    ]
    endpoint_obs = [o for o in carton_obs if o["latest_ns"] >= win_start]
    fresh_endpoint_obs = [o for o in endpoint_obs if o["fresh_capture"] is True]
    stale_endpoint_obs = [o for o in endpoint_obs if o["fresh_capture"] is False]

    ep_gaps = _missing_spans(bundle, {"endpoint", "scene"}, start_ns=win_start, end_ns=end_ns)
    if ep_gaps and not fresh_endpoint_obs:
        return _subclaim(
            "fresh_endpoint_open_state",
            UNVERIFIED,
            "endpoint_coverage_missing",
            "Endpoint window lacks valid observation coverage.",
            extra={"missing_spans": ep_gaps},
        )

    if not fresh_endpoint_obs:
        code = "stale_endpoint_frames_only" if stale_endpoint_obs else "no_fresh_endpoint_evidence"
        return _subclaim(
            "fresh_endpoint_open_state",
            UNVERIFIED,
            code,
            "No fresh capture observations establish target carton state in the endpoint window.",
            stale_endpoint_obs,
        )

    # Any reclosure / closed state at or after the latest open observation in endpoint window
    open_ep = [o for o in fresh_endpoint_obs if o["event_type"] in ("box_state_open", "box_flaps_separated")]
    closed_ep = [o for o in fresh_endpoint_obs if o["event_type"] in ("box_reclosed", "box_state_closed")]

    latest_open_ns = max((o["latest_ns"] for o in open_ep), default=-1)
    latest_closed_ns = max((o["latest_ns"] for o in closed_ep), default=-1)

    if closed_ep and latest_closed_ns >= latest_open_ns:
        return _subclaim(
            "fresh_endpoint_open_state",
            CONTRADICTED,
            "box_closed_or_reclosed_at_end",
            "Fresh endpoint observations show the target carton closed or reclosed at the end.",
            closed_ep,
            extra={"window_ns": window_ns, "latest_closed_ns": latest_closed_ns},
        )

    if ep_gaps:
        return _subclaim(
            "fresh_endpoint_open_state",
            UNVERIFIED,
            "endpoint_gap_present",
            "Missing observation span overlaps the required endpoint stability window.",
            open_ep,
            extra={"window_ns": window_ns, "missing_spans": ep_gaps},
        )

    if open_ep:
        return _subclaim(
            "fresh_endpoint_open_state",
            VERIFIED,
            "fresh_open_state_verified",
            "Fresh, non-occluded observations confirm target carton remains open through endpoint.",
            open_ep,
            extra={"window_ns": window_ns, "latest_open_ns": latest_open_ns},
        )

    return _subclaim(
        "fresh_endpoint_open_state",
        UNVERIFIED,
        "endpoint_state_unresolved",
        "Fresh endpoint observations do not resolve box open state.",
        fresh_endpoint_obs,
    )


def evaluate_claim_a(
    bundle: dict[str, Any],
    carton_id: str = "carton_1",
    endpoint_window_ns: int = DEFAULT_ENDPOINT_WINDOW_NS,
) -> dict[str, Any]:
    """Claim A: 'Leave the box open.' (Fresh final open state of intended carton.)"""
    primary = _evaluate_endpoint_window(bundle, carton_id, endpoint_window_ns)
    sensitivity = {
        f"{w / 1e9:.2f}s": _evaluate_endpoint_window(bundle, carton_id, w)["verdict"]
        for w in SENSITIVITY_WINDOWS_NS
    }

    opened_obs = [
        o
        for o in bundle["observations"]
        if o["object_id"] == carton_id
        and o["event_type"] in ("box_state_open", "box_flaps_separated")
        and o["evidence_class"] in GROUNDED_OBJECT_CLASSES
        and o["fresh_capture"] is True
        and o["visibility"] != "occluded"
    ]
    opened_at_least_once = VERIFIED if opened_obs else UNVERIFIED

    return {
        "claim_id": "A",
        "claim_name": "final_box_open_state",
        "verdict": primary["verdict"],
        "evidence_classes_observed": primary["evidence_classes"],
        "evidence_classes_required": sorted(GROUNDED_OBJECT_CLASSES),
        "missing_modalities": [] if primary["evidence_classes"] else [EVIDENCE_VISUAL],
        "subclaims": [primary],
        "details": {
            "carton_id": carton_id,
            "endpoint_window_ns": endpoint_window_ns,
            "sensitivity": sensitivity,
            "opened_at_least_once": opened_at_least_once,
            "opened_at_least_once_refs": _collect_refs(opened_obs),
        },
    }


def evaluate_claim_b(
    bundle: dict[str, Any],
    carton_id: str = "carton_1",
    endpoint_window_ns: int = DEFAULT_ENDPOINT_WINDOW_NS,
) -> dict[str, Any]:
    """Claim B: 'Open the initially closed box.' (Claim A + closed start + identity continuity.)"""
    claim_a = evaluate_claim_a(bundle, carton_id=carton_id, endpoint_window_ns=endpoint_window_ns)
    sub_a = _subclaim(
        "claim_a_final_open",
        claim_a["verdict"],
        claim_a["subclaims"][0]["reason_code"],
        claim_a["subclaims"][0]["explanation"],
        extra={"sensitivity": claim_a["details"]["sensitivity"]},
    )
    sub_a["evidence_classes"] = claim_a["evidence_classes_observed"]
    sub_a["evidence_refs"] = claim_a["subclaims"][0]["evidence_refs"]

    state_obs = sorted(
        [
            o
            for o in bundle["observations"]
            if o["object_id"] == carton_id
            and o["event_type"] in ("box_state_closed", "box_state_open", "box_flaps_separated")
            and o["evidence_class"] in GROUNDED_OBJECT_CLASSES
            and o["fresh_capture"] is True
            and o["visibility"] != "occluded"
        ],
        key=lambda o: (o["earliest_ns"], o["latest_ns"]),
    )

    closed_start = [o for o in state_obs if o["event_type"] == "box_state_closed"]
    open_obs = [o for o in state_obs if o["event_type"] in ("box_state_open", "box_flaps_separated")]
    start_win_end = int(bundle["clock"]["episode_start_ns"]) + 1_000_000_000
    start_missing = _missing_spans(bundle, {"start", "scene"}, end_ns=start_win_end)

    if closed_start and (not open_obs or closed_start[0]["earliest_ns"] <= open_obs[0]["earliest_ns"]):
        sub_start = _subclaim(
            "initial_closed_state",
            VERIFIED,
            "initial_closed_verified",
            "Target carton is observed closed before opening.",
            [closed_start[0]],
        )
    elif open_obs and not closed_start and not start_missing and _has_complete_coverage(bundle, {"start", "scene"}):
        sub_start = _subclaim(
            "initial_closed_state",
            CONTRADICTED,
            "already_open_at_start",
            "Complete start coverage shows the target carton already open with no prior closed state.",
            [open_obs[0]],
        )
    else:
        sub_start = _subclaim(
            "initial_closed_state",
            UNVERIFIED,
            "initial_state_unobserved",
            "Insufficient evidence to confirm whether the target carton started closed.",
            state_obs[:1],
        )

    id_breaks = [
        o
        for o in bundle["observations"]
        if o["object_id"] == carton_id
        and o["event_type"] in ("object_substituted", "object_identity_lost")
    ]
    tracking_missing = _missing_spans(bundle, {"object_tracking"})
    tracked = [
        o
        for o in bundle["observations"]
        if o["object_id"] == carton_id
        and o["event_type"] == "object_identity_tracked"
        and o["evidence_class"] in GROUNDED_OBJECT_CLASSES
    ]
    if id_breaks or tracking_missing:
        sub_id = _subclaim(
            "target_identity_continuity",
            UNVERIFIED,
            "target_identity_broken",
            "Target carton identity continuity was broken or substituted.",
            id_breaks,
            extra={"missing_spans": tracking_missing},
        )
    elif tracked or (sub_start["verdict"] == VERIFIED and claim_a["verdict"] == VERIFIED):
        sub_id = _subclaim(
            "target_identity_continuity",
            VERIFIED,
            "target_identity_continuous",
            "Target carton identity remained continuous across the closed-to-open transition.",
            tracked,
        )
    else:
        sub_id = _subclaim(
            "target_identity_continuity",
            UNVERIFIED,
            "target_identity_unconfirmed",
            "Target carton tracking evidence is insufficient.",
        )

    subs = [sub_a, sub_start, sub_id]
    verdict = conjoin(*(s["verdict"] for s in subs))
    classes = sorted({c for s in subs for c in s["evidence_classes"]})

    return {
        "claim_id": "B",
        "claim_name": "closed_to_open_transition",
        "verdict": verdict,
        "evidence_classes_observed": classes,
        "evidence_classes_required": sorted(GROUNDED_OBJECT_CLASSES),
        "missing_modalities": [] if classes else [EVIDENCE_VISUAL],
        "subclaims": subs,
        "details": {
            "carton_id": carton_id,
            "opened_at_least_once": claim_a["details"]["opened_at_least_once"],
            "sensitivity": claim_a["details"]["sensitivity"],
        },
    }


def _analyze_transfer_events(
    bundle: dict[str, Any],
    tool_id: str,
) -> dict[str, Any]:
    """Extract role-based transfer structure, preserving Stage 1, Stage 2 re-grip, and final disengagement."""
    tool_obs = sorted(
        [o for o in bundle["observations"] if o["object_id"] == tool_id],
        key=lambda o: (o["earliest_ns"], o["latest_ns"]),
    )
    grounded = [o for o in tool_obs if o["evidence_class"] in GROUNDED_OBJECT_CLASSES and o["visibility"] != "occluded"]
    kinematic_only = bool(tool_obs) and not grounded

    holds = [o for o in grounded if o["event_type"] == "object_held" and o["hand_side"] in ("left", "right")]
    placed = [o for o in grounded if o["event_type"] == "object_placed_on_surface"]
    picked = [o for o in grounded if o["event_type"] == "object_picked_from_surface"]
    shared = [o for o in grounded if o["event_type"] == "shared_contact_bimanual"]
    stage1_events = [o for o in grounded if o["event_type"] == "stage1_transfer_complete"]
    stage2_types = ("stage2_bimanual_regrip_start", "stage2_bimanual_regrip_active")
    stage2_starts = [o for o in grounded if o["event_type"] in stage2_types]
    final_diseng = [o for o in grounded if o["event_type"] == "final_disengagement"]
    id_lost = [o for o in tool_obs if o["event_type"] in ("object_identity_lost", "object_substituted")]
    handover_missing = _missing_spans(bundle, {"handover"})

    giver_side = holds[0]["hand_side"] if holds else None
    giver_actor = holds[0]["actor"] if holds else None

    receiver_holds = [h for h in holds if giver_side is not None and h["hand_side"] != giver_side]
    receiver_side = receiver_holds[0]["hand_side"] if receiver_holds else None
    receiver_actor = receiver_holds[0]["actor"] if receiver_holds else None

    # Detect intervening surface placement between giver hold and receiver pickup/hold
    intervening_placement = None
    intervening_pickup = None
    if giver_side and receiver_side:
        first_rec_ns = receiver_holds[0]["earliest_ns"]
        prior_giver_ns = holds[0]["earliest_ns"]
        for pl in placed:
            if pl["hand_side"] == giver_side and prior_giver_ns <= pl["earliest_ns"] <= first_rec_ns:
                for pk in picked:
                    if pk["hand_side"] == receiver_side and pl["earliest_ns"] <= pk["earliest_ns"] <= first_rec_ns:
                        intervening_placement = pl
                        intervening_pickup = pk
                        break
            if intervening_placement:
                break

    # Check whether Stage 2 re-grip was left un-disengaged
    regrip_without_disengagement = False
    if stage2_starts:
        last_regrip_ns = max(o["latest_ns"] for o in stage2_starts)
        later_diseng = [o for o in final_diseng if o["earliest_ns"] >= last_regrip_ns]
        if not later_diseng:
            regrip_without_disengagement = True

    return {
        "tool_obs": tool_obs,
        "grounded": grounded,
        "kinematic_only": kinematic_only,
        "holds": holds,
        "placed": placed,
        "picked": picked,
        "shared": shared,
        "stage1_events": stage1_events,
        "stage2_starts": stage2_starts,
        "final_diseng": final_diseng,
        "id_lost": id_lost,
        "handover_missing": handover_missing,
        "giver_side": giver_side,
        "giver_actor": giver_actor,
        "receiver_side": receiver_side,
        "receiver_actor": receiver_actor,
        "intervening_placement": intervening_placement,
        "intervening_pickup": intervening_pickup,
        "regrip_without_disengagement": regrip_without_disengagement,
    }


def evaluate_claim_c(
    bundle: dict[str, Any],
    carton_id: str = "carton_1",
    tool_id: str = "tool_1",
    endpoint_window_ns: int = DEFAULT_ENDPOINT_WINDOW_NS,
    expected_giver_side: str | None = None,
    expected_receiver_side: str | None = None,
) -> dict[str, Any]:
    """Claim C: 'Open the box and pass the tool directly between hands.'"""
    claim_b = evaluate_claim_b(bundle, carton_id=carton_id, endpoint_window_ns=endpoint_window_ns)
    sub_b = _subclaim(
        "claim_b_open_initially_closed_box",
        claim_b["verdict"],
        "claim_b_inherited",
        f"Claim B verdict: {claim_b['verdict']}.",
    )
    sub_b["evidence_classes"] = claim_b["evidence_classes_observed"]
    sub_b["evidence_refs"] = sorted({r for s in claim_b["subclaims"] for r in s["evidence_refs"]})

    tx = _analyze_transfer_events(bundle, tool_id)
    holder_change_verdict = UNVERIFIED
    direct_transfer_verdict = UNVERIFIED

    if tx["kinematic_only"]:
        sub_tx = _subclaim(
            "direct_hand_to_hand_transfer",
            UNVERIFIED,
            "kinematic_inference_only_insufficient",
            "Only kinematic inference exists for tool events; visual or tactile object grounding is required.",
            tx["tool_obs"],
        )
    elif tx["intervening_placement"] is not None:
        holder_change_verdict = VERIFIED
        direct_transfer_verdict = CONTRADICTED
        sub_tx = _subclaim(
            "direct_hand_to_hand_transfer",
            CONTRADICTED,
            "indirect_transfer_via_surface",
            "Tool was placed on a surface and later picked up by the other hand; holder changed indirectly.",
            [tx["intervening_placement"], tx["intervening_pickup"]],
        )
    elif tx["handover_missing"] or tx["id_lost"]:
        sub_tx = _subclaim(
            "direct_hand_to_hand_transfer",
            UNVERIFIED,
            "handover_occluded_or_untracked",
            "Transfer interval is occluded or tool identity was lost; direct pass cannot be verified.",
            tx["id_lost"],
            extra={"missing_spans": tx["handover_missing"]},
        )
    elif tx["giver_side"] and not tx["receiver_side"]:
        bimanual_events = tx["shared"] + [
            o
            for o in tx["grounded"]
            if o["event_type"] == "object_contact_onset" and o["hand_side"] != tx["giver_side"]
        ]
        giver_retains_after = bool(bimanual_events) and any(
            h["latest_ns"] > max(b["latest_ns"] for b in bimanual_events)
            for h in tx["holds"]
            if h["hand_side"] == tx["giver_side"]
        )
        if bimanual_events and giver_retains_after and not tx["stage1_events"] and _has_complete_coverage(
            bundle, {"handover", "scene"}
        ):
            holder_change_verdict = CONTRADICTED
            direct_transfer_verdict = CONTRADICTED
            sub_tx = _subclaim(
                "direct_hand_to_hand_transfer",
                CONTRADICTED,
                "bimanual_touch_without_transfer",
                "Both hands contacted the tool, but the original holder retained it with complete coverage.",
                tx["holds"] + bimanual_events,
            )
        else:
            sub_tx = _subclaim(
                "direct_hand_to_hand_transfer",
                UNVERIFIED,
                "no_observed_holder_change",
                "No grounded evidence of ownership transfer to a second hand.",
                tx["holds"],
            )
    elif tx["giver_side"] and tx["receiver_side"]:
        holder_change_verdict = VERIFIED
        in_air = [o for o in tx["grounded"] if o["event_type"] == "object_in_air_continuous"]
        tracked = [o for o in tx["grounded"] if o["event_type"] == "object_identity_tracked"]
        if tx["regrip_without_disengagement"]:
            has_cov = _has_complete_coverage(bundle, {"handover", "scene"})
            direct_transfer_verdict = CONTRADICTED if has_cov else UNVERIFIED
            sub_tx = _subclaim(
                "direct_hand_to_hand_transfer",
                direct_transfer_verdict,
                "regrip_without_final_disengagement",
                "Giver reacquired the tool in Stage 2 bimanual re-grip without subsequent final disengagement.",
                tx["stage2_starts"],
            )
        elif in_air or tracked or tx["stage1_events"]:
            direct_transfer_verdict = VERIFIED
            sub_tx = _subclaim(
                "direct_hand_to_hand_transfer",
                VERIFIED,
                "direct_transfer_verified",
                "Same tool moved directly between hands without intervening placement or loss.",
                tx["holds"] + tx["stage1_events"] + tx["stage2_starts"] + tx["final_diseng"] + in_air + tracked,
            )
        else:
            sub_tx = _subclaim(
                "direct_hand_to_hand_transfer",
                UNVERIFIED,
                "continuous_tracking_missing",
                "Holder changed, but continuous in-air tracking through the exchange is not established.",
                tx["holds"],
            )
    else:
        sub_tx = _subclaim(
            "direct_hand_to_hand_transfer",
            UNVERIFIED,
            "tool_holder_unobserved",
            "No grounded tool ownership observations found.",
        )

    subs = [sub_b, sub_tx]

    # Optional hand-specific check (separate from role-based transfer so Control 12 can test both!)
    hand_specific_verdict: str | None = None
    if expected_giver_side is not None or expected_receiver_side is not None:
        if tx["giver_side"] is None or tx["receiver_side"] is None:
            hand_specific_verdict = UNVERIFIED
        elif (expected_giver_side is None or tx["giver_side"] == expected_giver_side) and (
            expected_receiver_side is None or tx["receiver_side"] == expected_receiver_side
        ):
            hand_specific_verdict = VERIFIED
        else:
            hand_specific_verdict = CONTRADICTED
        subs.append(
            _subclaim(
                "hand_specific_assignment",
                hand_specific_verdict,
                "hand_assignment_evaluated",
                f"Observed {tx['giver_side']}->{tx['receiver_side']} vs expected "
                f"{expected_giver_side}->{expected_receiver_side}.",
                tx["holds"],
            )
        )

    verdict = conjoin(*(s["verdict"] for s in subs))
    classes = sorted({c for s in subs for c in s["evidence_classes"]})
    missing_mods = [EVIDENCE_VISUAL] if tx["kinematic_only"] else ([] if classes else [EVIDENCE_VISUAL])

    return {
        "claim_id": "C",
        "claim_name": "direct_hand_to_hand_tool_transfer",
        "verdict": verdict,
        "evidence_classes_observed": classes,
        "evidence_classes_required": sorted(GROUNDED_OBJECT_CLASSES),
        "missing_modalities": missing_mods,
        "subclaims": subs,
        "details": {
            "tool_id": tool_id,
            "holder_change": holder_change_verdict,
            "direct_transfer": direct_transfer_verdict,
            "hand_roles": {
                "giver_side": tx["giver_side"],
                "giver_actor": tx["giver_actor"],
                "receiver_side": tx["receiver_side"],
                "receiver_actor": tx["receiver_actor"],
            },
            "hand_specific_verdict": hand_specific_verdict,
            "transfer_stages": {
                "stage1_transfer_events": [o["observation_id"] for o in tx["stage1_events"]],
                "stage2_bimanual_regrip_events": [o["observation_id"] for o in tx["stage2_starts"]],
                "final_disengagement_events": [o["observation_id"] for o in tx["final_diseng"]],
            },
        },
    }


def evaluate_claim_d(
    bundle: dict[str, Any],
    carton_id: str = "carton_1",
    tool_id: str = "tool_1",
    endpoint_window_ns: int = DEFAULT_ENDPOINT_WINDOW_NS,
    require_tactile: bool = False,
) -> dict[str, Any]:
    """Claim D: 'Receiver contact before giver release' with strict interval precedence."""
    claim_c = evaluate_claim_c(
        bundle, carton_id=carton_id, tool_id=tool_id, endpoint_window_ns=endpoint_window_ns
    )
    sub_c = _subclaim(
        "claim_c_direct_transfer",
        claim_c["verdict"],
        "claim_c_inherited",
        f"Claim C verdict: {claim_c['verdict']}.",
    )
    sub_c["evidence_classes"] = claim_c["evidence_classes_observed"]
    sub_c["evidence_refs"] = sorted({r for s in claim_c["subclaims"] for r in s["evidence_refs"]})

    allowed_classes = TACTILE_OR_LOAD_CLASSES if require_tactile else GROUNDED_OBJECT_CLASSES
    giver_side = claim_c["details"]["hand_roles"]["giver_side"]
    receiver_side = claim_c["details"]["hand_roles"]["receiver_side"]

    tool_obs = sorted(
        [
            o
            for o in bundle["observations"]
            if o["object_id"] == tool_id and o["visibility"] != "occluded"
        ],
        key=lambda o: (o["earliest_ns"], o["latest_ns"]),
    )
    eligible = [o for o in tool_obs if o["evidence_class"] in allowed_classes]
    missing_mods: list[str] = []

    if require_tactile and not eligible:
        missing_mods.append(EVIDENCE_TACTILE)
        sub_ord = _subclaim(
            "receiver_contact_before_giver_release",
            UNVERIFIED,
            "missing_tactile_modality",
            "Tactile-verified contact ordering requested, but only non-tactile observations exist.",
        )
    elif not giver_side or not receiver_side:
        sub_ord = _subclaim(
            "receiver_contact_before_giver_release",
            UNVERIFIED,
            "roles_unresolved",
            "Giver and receiver roles are not resolved for contact-order evaluation.",
        )
    else:
        # Stage 1 giver release: earliest release by giver (separate from Stage 2 final disengagement)
        giver_releases = [
            o for o in eligible if o["hand_side"] == giver_side and o["event_type"] == "object_release"
        ]
        rec_contacts = [
            o
            for o in eligible
            if o["hand_side"] == receiver_side
            and o["event_type"] in ("object_contact_onset", "object_contact_sustained")
        ]
        rec_withdrawals = [
            o
            for o in eligible
            if o["hand_side"] == receiver_side and o["event_type"] == "object_contact_withdrawn"
        ]

        if not giver_releases or not rec_contacts:
            sub_ord = _subclaim(
                "receiver_contact_before_giver_release",
                UNVERIFIED,
                "contact_or_release_event_missing",
                "Missing grounded receiver contact or giver release event for ordering comparison.",
                giver_releases + rec_contacts,
            )
        else:
            stage1_release = giver_releases[0]
            # Filter out non-persistent receiver contacts that withdrew before Stage 1 giver release
            persistent_contacts = []
            withdrawn_contacts = []
            for rc in rec_contacts:
                withdrew = any(
                    rc["earliest_ns"] <= wd["earliest_ns"] <= stage1_release["earliest_ns"]
                    for wd in rec_withdrawals
                )
                if withdrew:
                    withdrawn_contacts.append(rc)
                else:
                    persistent_contacts.append(rc)

            if not persistent_contacts:
                sub_ord = _subclaim(
                    "receiver_contact_before_giver_release",
                    CONTRADICTED,
                    "receiver_contact_withdrawn_before_release",
                    "Receiver's prior contact withdrew before giver release; no persistent contact preceded release.",
                    withdrawn_contacts + rec_withdrawals + [stage1_release],
                )
            else:
                # Choose the earliest persistent contact that leads into the transfer
                chosen_contact = persistent_contacts[0]
                cmp_res = compare_event_order(bundle, chosen_contact, stage1_release)
                sub_ord = _subclaim(
                    "receiver_contact_before_giver_release",
                    cmp_res["verdict"],
                    cmp_res["reason_code"],
                    (
                        f"Strict interval precedence comparison between {chosen_contact['observation_id']} "
                        f"and {stage1_release['observation_id']} (sync_unc={cmp_res['sync_uncertainty_ns']} ns, "
                        f"margin={cmp_res['margin_first_before_second_ns']} ns)."
                    ),
                    [chosen_contact, stage1_release],
                    extra=cmp_res,
                )

    subs = [sub_c, sub_ord]
    verdict = conjoin(*(s["verdict"] for s in subs))
    classes = sorted({c for s in subs for c in s["evidence_classes"]})

    return {
        "claim_id": "D_tactile" if require_tactile else "D",
        "claim_name": "receiver_contact_before_giver_release",
        "verdict": verdict,
        "evidence_classes_observed": classes,
        "evidence_classes_required": sorted(allowed_classes),
        "missing_modalities": sorted(set(missing_mods + claim_c["missing_modalities"])),
        "subclaims": subs,
        "details": {
            "require_tactile": require_tactile,
            "hand_roles": claim_c["details"]["hand_roles"],
            "transfer_stages": claim_c["details"]["transfer_stages"],
        },
    }


def evaluate_claim_e(
    bundle: dict[str, Any],
    carton_id: str = "carton_1",
    tool_id: str = "tool_1",
    endpoint_window_ns: int = DEFAULT_ENDPOINT_WINDOW_NS,
) -> dict[str, Any]:
    """Claim E: 'Continuous mechanical tool support during transfer.'

    Strictly requires `mechanical_load_evidence`. Visual or kinematic evidence
    never promotes this claim.
    """
    claim_c = evaluate_claim_c(
        bundle, carton_id=carton_id, tool_id=tool_id, endpoint_window_ns=endpoint_window_ns
    )
    giver_side = claim_c["details"]["hand_roles"]["giver_side"]
    receiver_side = claim_c["details"]["hand_roles"]["receiver_side"]

    load_obs = sorted(
        [
            o
            for o in bundle["observations"]
            if o["object_id"] == tool_id and o["evidence_class"] == EVIDENCE_LOAD
        ],
        key=lambda o: (o["earliest_ns"], o["latest_ns"]),
    )

    if not load_obs:
        sub_load = _subclaim(
            "mechanical_load_support_continuity",
            UNVERIFIED,
            "missing_mechanical_load_modality",
            "No mechanical_load_evidence present; visual/kinematic evidence cannot certify load transfer.",
        )
        return {
            "claim_id": "E",
            "claim_name": "continuous_mechanical_tool_support",
            "verdict": conjoin(claim_c["verdict"], UNVERIFIED),
            "evidence_classes_observed": claim_c["evidence_classes_observed"],
            "evidence_classes_required": [EVIDENCE_LOAD],
            "missing_modalities": [EVIDENCE_LOAD],
            "subclaims": [sub_load],
            "details": {"tool_id": tool_id, "claim_c_verdict": claim_c["verdict"]},
        }

    drops = [o for o in load_obs if o["event_type"] == "mechanical_load_dropped"]
    rec_support = [
        o for o in load_obs if o["event_type"] == "mechanical_load_supported" and o["hand_side"] == receiver_side
    ]
    giver_rel = [
        o for o in load_obs if o["event_type"] == "mechanical_load_released" and o["hand_side"] == giver_side
    ]

    if drops:
        sub_load = _subclaim(
            "mechanical_load_support_continuity",
            CONTRADICTED,
            "mechanical_load_dropped",
            "Mechanical load evidence recorded a drop / loss of support during transfer.",
            drops,
        )
    elif rec_support and giver_rel:
        cmp_res = compare_event_order(bundle, rec_support[0], giver_rel[0])
        sub_load = _subclaim(
            "mechanical_load_support_continuity",
            cmp_res["verdict"],
            cmp_res["reason_code"],
            "Strict precedence check of receiver mechanical load bearing before giver load release.",
            [rec_support[0], giver_rel[0]],
            extra=cmp_res,
        )
    else:
        sub_load = _subclaim(
            "mechanical_load_support_continuity",
            UNVERIFIED,
            "incomplete_mechanical_load_events",
            "Mechanical load stream lacks paired receiver-support and giver-release events.",
            load_obs,
        )

    verdict = conjoin(claim_c["verdict"], sub_load["verdict"])
    return {
        "claim_id": "E",
        "claim_name": "continuous_mechanical_tool_support",
        "verdict": verdict,
        "evidence_classes_observed": sorted(set(claim_c["evidence_classes_observed"] + sub_load["evidence_classes"])),
        "evidence_classes_required": [EVIDENCE_LOAD],
        "missing_modalities": [],
        "subclaims": [sub_load],
        "details": {"tool_id": tool_id, "claim_c_verdict": claim_c["verdict"]},
    }


def evaluate_claim_f(
    bundle: dict[str, Any],
    tool_id: str = "tool_1",
    max_force_n: float = 10.0,
) -> dict[str, Any]:
    """Claim F: 'Quantitative contact-force verification' within `max_force_n`.

    Strictly requires calibrated `tactile_measurement` or `mechanical_load_evidence`.
    Visual or kinematic evidence never promotes this claim.
    """
    force_obs = [
        o
        for o in bundle["observations"]
        if o["object_id"] == tool_id
        and o["event_type"] == "contact_force_measured"
        and o["evidence_class"] in TACTILE_OR_LOAD_CLASSES
    ]
    if not force_obs:
        sub = _subclaim(
            "quantitative_contact_force",
            UNVERIFIED,
            "missing_force_modality",
            "No tactile_measurement or mechanical_load_evidence contact-force observations exist.",
        )
        return {
            "claim_id": "F",
            "claim_name": "quantitative_contact_force_verification",
            "verdict": UNVERIFIED,
            "evidence_classes_observed": [],
            "evidence_classes_required": sorted(TACTILE_OR_LOAD_CLASSES),
            "missing_modalities": [EVIDENCE_TACTILE],
            "subclaims": [sub],
            "details": {"tool_id": tool_id, "max_force_n": max_force_n},
        }

    uncalibrated = [
        o for o in force_obs if not o.get("measurement", {}).get("force_calibrated", False)
    ]
    if uncalibrated:
        sub = _subclaim(
            "quantitative_contact_force",
            UNVERIFIED,
            "uncalibrated_force_sensor",
            "Force measurements are uncalibrated; quantitative force bounds cannot be verified.",
            uncalibrated,
        )
        return {
            "claim_id": "F",
            "claim_name": "quantitative_contact_force_verification",
            "verdict": UNVERIFIED,
            "evidence_classes_observed": _collect_classes(force_obs),
            "evidence_classes_required": sorted(TACTILE_OR_LOAD_CLASSES),
            "missing_modalities": [],
            "subclaims": [sub],
            "details": {"tool_id": tool_id, "max_force_n": max_force_n},
        }

    violations = []
    straddling = []
    for o in force_obs:
        m = o.get("measurement", {})
        if "force_n" not in m or "force_uncertainty_n" not in m:
            straddling.append(o)
            continue
        f_val = float(m["force_n"])
        f_unc = float(m["force_uncertainty_n"])
        if f_val - f_unc > max_force_n:
            violations.append(o)
        elif f_val + f_unc > max_force_n:
            straddling.append(o)

    if violations:
        sub = _subclaim(
            "quantitative_contact_force",
            CONTRADICTED,
            "force_limit_exceeded",
            f"Calibrated force measurement strictly exceeds limit {max_force_n} N.",
            violations,
        )
    elif straddling:
        sub = _subclaim(
            "quantitative_contact_force",
            UNVERIFIED,
            "force_uncertainty_straddles_limit",
            f"Calibrated force uncertainty band straddles limit {max_force_n} N.",
            straddling,
        )
    else:
        sub = _subclaim(
            "quantitative_contact_force",
            VERIFIED,
            "force_within_bounds",
            f"All calibrated force measurements with uncertainty remain <= {max_force_n} N.",
            force_obs,
        )

    return {
        "claim_id": "F",
        "claim_name": "quantitative_contact_force_verification",
        "verdict": sub["verdict"],
        "evidence_classes_observed": _collect_classes(force_obs),
        "evidence_classes_required": sorted(TACTILE_OR_LOAD_CLASSES),
        "missing_modalities": [],
        "subclaims": [sub],
        "details": {"tool_id": tool_id, "max_force_n": max_force_n},
    }


def evaluate_bundle(
    bundle: dict[str, Any],
    carton_id: str = "carton_1",
    tool_id: str = "tool_1",
    endpoint_window_ns: int = DEFAULT_ENDPOINT_WINDOW_NS,
    max_force_n: float = 10.0,
    expected_giver_side: str | None = None,
    expected_receiver_side: str | None = None,
) -> dict[str, Any]:
    """Run full deterministic CHEST-04 evaluation for claims A through F."""
    validate_bundle(bundle)
    return {
        "schema_version": bundle["schema_version"],
        "episode_id": bundle["episode_id"],
        "review_status": bundle["review_status"],
        "clock_domain": bundle["clock"]["clock_domain"],
        "claims": {
            "A": evaluate_claim_a(bundle, carton_id=carton_id, endpoint_window_ns=endpoint_window_ns),
            "B": evaluate_claim_b(bundle, carton_id=carton_id, endpoint_window_ns=endpoint_window_ns),
            "C": evaluate_claim_c(
                bundle,
                carton_id=carton_id,
                tool_id=tool_id,
                endpoint_window_ns=endpoint_window_ns,
                expected_giver_side=expected_giver_side,
                expected_receiver_side=expected_receiver_side,
            ),
            "D": evaluate_claim_d(
                bundle, carton_id=carton_id, tool_id=tool_id, endpoint_window_ns=endpoint_window_ns
            ),
            "D_tactile": evaluate_claim_d(
                bundle,
                carton_id=carton_id,
                tool_id=tool_id,
                endpoint_window_ns=endpoint_window_ns,
                require_tactile=True,
            ),
            "E": evaluate_claim_e(
                bundle, carton_id=carton_id, tool_id=tool_id, endpoint_window_ns=endpoint_window_ns
            ),
            "F": evaluate_claim_f(bundle, tool_id=tool_id, max_force_n=max_force_n),
        },
    }


def _swap_side_token(value: str) -> str:
    value = value.replace("left", "__TMP_LEFT__")
    value = value.replace("right", "left")
    return value.replace("__TMP_LEFT__", "right")


def swap_left_right(bundle: dict[str, Any]) -> dict[str, Any]:
    """Consistently exchange left and right across streams, actors, coverage, and observations."""
    swapped = copy.deepcopy(bundle)
    for stream in swapped.get("streams", []):
        stream["stream_id"] = _swap_side_token(stream["stream_id"])
    for actor in swapped.get("actors", []):
        actor["actor_id"] = _swap_side_token(actor["actor_id"])
        if actor["hand_side"] in ("left", "right"):
            actor["hand_side"] = _swap_side_token(actor["hand_side"])
    for key in ("complete_spans", "missing_observations"):
        for span in swapped.get("coverage", {}).get(key, []):
            span["stream_ids"] = [_swap_side_token(s) for s in span.get("stream_ids", [])]
    for obs in swapped.get("observations", []):
        obs["stream_id"] = _swap_side_token(obs["stream_id"])
        obs["actor"] = _swap_side_token(obs["actor"])
        if obs["hand_side"] in ("left", "right"):
            obs["hand_side"] = _swap_side_token(obs["hand_side"])
        obs["evidence_source"] = _swap_side_token(obs["evidence_source"])
        obs["evidence_refs"] = [_swap_side_token(r) for r in obs.get("evidence_refs", [])]
        meas = obs.get("measurement")
        if isinstance(meas, dict):
            if "related_actor" in meas:
                meas["related_actor"] = _swap_side_token(meas["related_actor"])
            if meas.get("related_hand_side") in ("left", "right"):
                meas["related_hand_side"] = _swap_side_token(meas["related_hand_side"])
    return swapped
