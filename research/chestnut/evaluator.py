"""CHEST-04 standalone deterministic physical evidence evaluator (CHEST-05C hardened).

Pure Python standard library implementation with zero core RoboLang or third-party
runtime dependencies. Operates strictly on versioned neutral `observation-v0.1`
bundles and derives higher-level handover stages (Stage 1 transfer, Stage 2
bimanual re-grip, final disengagement) downstream from neutral physical
observations.

Core safety & verification invariants enforced:
1. Temporal bounds: every observation must lie within `[episode_start_ns, episode_end_ns]`.
2. Initial-state window: Claim B requires actual fresh grounded evidence inside the
   initial observation window (`[episode_start_ns, episode_start_ns + start_window_ns]`);
   absent start observations return UNVERIFIED, never VERIFIED or false CONTRADICTED.
3. Transfer-interval coverage: Claim C requires continuous fresh grounded `object_in_air_continuous`
   and `object_identity_tracked` covering the actual transfer interval `[tx_start_ns, tx_end_ns]`.
4. Freshness across all claims: stale (`fresh_capture == False`) observations never certify
   endpoint state, initial state, transfer, contact ordering, load, or force.
5. Placement monotonicity: an intervening `object_placed_on_surface` (or receiver
   `object_picked_from_surface`) disproves direct transfer even if the paired pickup
   (or placement) observation is absent or removed.
6. Constraint inheritance: `expected_giver_side` and `expected_receiver_side` propagate
   through Claim C into Claims D, D_tactile, and E.
7. Modality compatibility: stream modality, `evidence_source`, `evidence_class`, and
   physical event types must be physically consistent; RGB/depth/human streams can never
   certify tactile, mechanical load, or quantitative force claims.
8. Unknown clock/measurement uncertainty (`None`) never defaults to zero.
"""
from __future__ import annotations

import copy
import json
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

VALID_EVENT_TYPES = frozenset(
    {
        "box_state_closed",
        "box_state_open",
        "box_flaps_separated",
        "box_reclosed",
        "object_identity_tracked",
        "object_identity_lost",
        "object_substituted",
        "object_held",
        "object_contact_onset",
        "object_contact_sustained",
        "object_contact_withdrawn",
        "object_release",
        "shared_contact_bimanual",
        "object_placed_on_surface",
        "object_picked_from_surface",
        "object_in_air_continuous",
        "mechanical_load_supported",
        "mechanical_load_released",
        "mechanical_load_dropped",
        "contact_force_measured",
    }
)

VALID_HAND_SIDES = frozenset({"left", "right", "both", "none", "unknown"})
VALID_VISIBILITIES = frozenset({"clear", "partial", "occluded", "not_applicable"})

# Physical modality capability compatibility maps
STREAM_MODALITY_ALLOWED_CLASSES: dict[str, frozenset[str]] = {
    "rgb_ego": frozenset({EVIDENCE_VISUAL}),
    "rgb_wrist": frozenset({EVIDENCE_VISUAL}),
    "depth": frozenset({EVIDENCE_VISUAL}),
    "human_review": frozenset({EVIDENCE_VISUAL}),
    "pose": frozenset({EVIDENCE_KINEMATIC}),
    "joints": frozenset({EVIDENCE_KINEMATIC}),
    "tactile": frozenset({EVIDENCE_TACTILE, EVIDENCE_LOAD}),
    "force": frozenset({EVIDENCE_TACTILE, EVIDENCE_LOAD}),
}

EVIDENCE_SOURCE_ALLOWED_CLASSES: dict[str, frozenset[str]] = {
    "ego_rgb": frozenset({EVIDENCE_VISUAL}),
    "wrist_rgb_left": frozenset({EVIDENCE_VISUAL}),
    "wrist_rgb_right": frozenset({EVIDENCE_VISUAL}),
    "ego_depth": frozenset({EVIDENCE_VISUAL}),
    "blind_human_review": frozenset({EVIDENCE_VISUAL}),
    "joint_states": frozenset({EVIDENCE_KINEMATIC}),
    "wrist_pose": frozenset({EVIDENCE_KINEMATIC}),
    "tactile_array": frozenset({EVIDENCE_TACTILE, EVIDENCE_LOAD}),
    "force_sensor": frozenset({EVIDENCE_TACTILE, EVIDENCE_LOAD}),
    "synthetic_fixture": VALID_EVIDENCE_CLASSES,  # still bounded by stream.modality
}

MECHANICAL_LOAD_EVENTS = frozenset(
    {"mechanical_load_supported", "mechanical_load_released", "mechanical_load_dropped"}
)
FORCE_EVENTS = frozenset({"contact_force_measured"})
PHYSICAL_CONTACT_MODALITIES = frozenset({"tactile", "force"})

GROUNDED_OBJECT_CLASSES = frozenset({EVIDENCE_VISUAL, EVIDENCE_TACTILE, EVIDENCE_LOAD})
TACTILE_OR_LOAD_CLASSES = frozenset({EVIDENCE_TACTILE, EVIDENCE_LOAD})

DEFAULT_START_WINDOW_NS = 2_000_000_000  # 2.00 s initial-state window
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
    """Raised when an observation bundle violates v0.1 structural or physical modality invariants."""


def _is_nonneg_int(val: Any) -> bool:
    return isinstance(val, int) and not isinstance(val, bool) and val >= 0


def _is_opt_nonneg_int(val: Any) -> bool:
    return val is None or _is_nonneg_int(val)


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
    """Enforce annotation independence, temporal bounds, and physical modality invariants."""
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
    if not _is_nonneg_int(clock["origin_ns"]):
        raise BundleValidationError("clock.origin_ns must be a non-negative integer")
    if not _is_nonneg_int(clock["episode_start_ns"]) or not _is_nonneg_int(clock["episode_end_ns"]):
        raise BundleValidationError("clock.episode_start_ns and episode_end_ns must be non-negative integers")
    ep_start = int(clock["episode_start_ns"])
    ep_end = int(clock["episode_end_ns"])
    if ep_start > ep_end:
        raise BundleValidationError("clock.episode_start_ns > clock.episode_end_ns")
    if not _is_opt_nonneg_int(clock.get("required_end_ns")):
        raise BundleValidationError("clock.required_end_ns must be a non-negative integer or null")
    if not _is_opt_nonneg_int(clock["alignment_uncertainty_ns"]):
        raise BundleValidationError("clock.alignment_uncertainty_ns must be a non-negative integer or null")
    if not isinstance(clock["hardware_capture_timestamps_present"], bool):
        raise BundleValidationError("clock.hardware_capture_timestamps_present must be boolean")

    streams = bundle.get("streams")
    if not isinstance(streams, list):
        raise BundleValidationError("streams must be a list")
    stream_modalities: dict[str, str] = {}
    for idx, st in enumerate(streams):
        if not isinstance(st, dict) or not isinstance(st.get("stream_id"), str) or not st["stream_id"]:
            raise BundleValidationError(f"streams[{idx}] must have a non-empty stream_id")
        sid_decl = st["stream_id"]
        if sid_decl in stream_modalities:
            raise BundleValidationError(f"streams[{idx}]: duplicate stream_id {sid_decl!r}")
        mod = st.get("modality")
        if mod not in STREAM_MODALITY_ALLOWED_CLASSES:
            raise BundleValidationError(f"streams[{idx}]: invalid modality {mod!r}")
        if not _is_opt_nonneg_int(st.get("alignment_uncertainty_ns")):
            raise BundleValidationError(f"streams[{idx}].alignment_uncertainty_ns must be >= 0 or null")
        if not isinstance(st.get("capture_timestamp_present"), bool):
            raise BundleValidationError(f"streams[{idx}].capture_timestamp_present must be boolean")
        stream_modalities[sid_decl] = mod

    cov = bundle.get("coverage")
    if not isinstance(cov, dict):
        raise BundleValidationError("Missing coverage object")
    for key in ("complete_spans", "missing_observations"):
        spans = cov.get(key)
        if not isinstance(spans, list):
            raise BundleValidationError(f"coverage.{key} must be a list")
        for idx, sp in enumerate(spans):
            if not isinstance(sp, dict):
                raise BundleValidationError(f"coverage.{key}[{idx}] must be an object")
            if not _is_nonneg_int(sp.get("start_ns")) or not _is_nonneg_int(sp.get("end_ns")):
                raise BundleValidationError(f"coverage.{key}[{idx}] timestamps must be non-negative integers")
            if sp["start_ns"] > sp["end_ns"]:
                raise BundleValidationError(f"coverage.{key}[{idx}]: start_ns > end_ns")

    observations = bundle.get("observations")
    if not isinstance(observations, list):
        raise BundleValidationError("observations must be a list")

    for idx, obs in enumerate(observations):
        if not isinstance(obs, dict):
            raise BundleValidationError(f"observations[{idx}] must be an object")
        if obs.get("episode_id") != ep_id:
            raise BundleValidationError(f"observations[{idx}].episode_id does not match bundle")
        if not _is_nonneg_int(obs.get("earliest_ns")) or not _is_nonneg_int(obs.get("latest_ns")):
            raise BundleValidationError(f"observations[{idx}]: earliest_ns and latest_ns must be >= 0 ints")
        if obs["earliest_ns"] > obs["latest_ns"]:
            raise BundleValidationError(f"observations[{idx}]: earliest_ns > latest_ns")
        if obs["earliest_ns"] < ep_start or obs["latest_ns"] > ep_end:
            raise BundleValidationError(
                f"observations[{idx}]: interval [{obs['earliest_ns']}, {obs['latest_ns']}] "
                f"falls outside episode bounds [{ep_start}, {ep_end}]"
            )
        if not _is_opt_nonneg_int(obs.get("measurement_uncertainty_ns")):
            raise BundleValidationError(f"observations[{idx}]: measurement_uncertainty_ns must be >= 0 or null")
        ev_type = obs.get("event_type")
        if ev_type not in VALID_EVENT_TYPES:
            raise BundleValidationError(f"observations[{idx}]: invalid event_type {ev_type!r}")
        ev_cls = obs.get("evidence_class")
        if ev_cls not in VALID_EVIDENCE_CLASSES:
            raise BundleValidationError(f"observations[{idx}]: invalid evidence_class {ev_cls!r}")
        ev_src = obs.get("evidence_source")
        if ev_src not in EVIDENCE_SOURCE_ALLOWED_CLASSES:
            raise BundleValidationError(f"observations[{idx}]: invalid evidence_source {ev_src!r}")
        if obs.get("hand_side") not in VALID_HAND_SIDES:
            raise BundleValidationError(f"observations[{idx}]: invalid hand_side {obs.get('hand_side')!r}")
        if obs.get("visibility") not in VALID_VISIBILITIES:
            raise BundleValidationError(f"observations[{idx}]: invalid visibility {obs.get('visibility')!r}")
        if not isinstance(obs.get("fresh_capture"), bool):
            raise BundleValidationError(f"observations[{idx}]: fresh_capture must be boolean")
        refs = obs.get("evidence_refs")
        if not isinstance(refs, list) or not refs:
            raise BundleValidationError(f"observations[{idx}]: evidence_refs must be non-empty")

        # Strict physical consistency: stream_id -> stream.modality -> evidence_source -> evidence_class -> event_type
        sid = obs.get("stream_id")
        if sid not in stream_modalities:
            raise BundleValidationError(f"observations[{idx}]: undeclared stream_id {sid!r}")
        s_mod = stream_modalities[sid]
        if ev_cls not in STREAM_MODALITY_ALLOWED_CLASSES[s_mod]:
            raise BundleValidationError(
                f"observations[{idx}]: stream {sid!r} (modality={s_mod!r}) cannot supply "
                f"evidence_class={ev_cls!r}"
            )
        if ev_cls not in EVIDENCE_SOURCE_ALLOWED_CLASSES[ev_src]:
            raise BundleValidationError(
                f"observations[{idx}]: evidence_source={ev_src!r} cannot supply "
                f"evidence_class={ev_cls!r}"
            )
        if ev_type in MECHANICAL_LOAD_EVENTS and (
            ev_cls != EVIDENCE_LOAD or s_mod not in PHYSICAL_CONTACT_MODALITIES
        ):
            raise BundleValidationError(
                f"observations[{idx}]: {ev_type!r} requires mechanical_load_evidence from a force/tactile stream"
            )
        if ev_type in FORCE_EVENTS and (
            ev_cls not in TACTILE_OR_LOAD_CLASSES or s_mod not in PHYSICAL_CONTACT_MODALITIES
        ):
            raise BundleValidationError(
                f"observations[{idx}]: {ev_type!r} requires tactile/load evidence from a force/tactile stream"
            )

        meas = obs.get("measurement")
        if meas is not None:
            if not isinstance(meas, dict):
                raise BundleValidationError(f"observations[{idx}].measurement must be an object")
            if any(k in meas for k in ("force_n", "force_uncertainty_n", "force_calibrated")):
                if s_mod not in PHYSICAL_CONTACT_MODALITIES or ev_cls not in TACTILE_OR_LOAD_CLASSES:
                    raise BundleValidationError(
                        f"observations[{idx}]: force measurement fields require a force/tactile stream"
                    )
            if "force_uncertainty_n" in meas:
                fu = meas["force_uncertainty_n"]
                if isinstance(fu, bool) or not isinstance(fu, (int, float)) or fu < 0:
                    raise BundleValidationError(f"observations[{idx}].measurement.force_uncertainty_n must be >= 0")


def _deduplicate_observations(observations: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Collapse exact physical duplicates so repeated records cannot amplify evidence."""
    seen: set[tuple[Any, ...]] = set()
    unique: list[dict[str, Any]] = []
    for o in observations:
        meas_key = json.dumps(o.get("measurement"), sort_keys=True) if "measurement" in o else None
        sig = (
            o["stream_id"],
            o["earliest_ns"],
            o["latest_ns"],
            o["measurement_uncertainty_ns"],
            o["actor"],
            o["hand_side"],
            o["object_id"],
            o["event_type"],
            o["evidence_source"],
            o["evidence_class"],
            o["observation_mode"],
            o["fresh_capture"],
            o["visibility"],
            o["quality"],
            meas_key,
        )
        if sig not in seen:
            seen.add(sig)
            unique.append(o)
    return unique


def _stream_map(bundle: dict[str, Any]) -> dict[str, dict[str, Any]]:
    return {s["stream_id"]: s for s in bundle.get("streams", [])}


def _stream_is_physical_contact(bundle: dict[str, Any], obs: dict[str, Any]) -> bool:
    s = _stream_map(bundle).get(obs["stream_id"])
    return s is not None and s.get("modality") in PHYSICAL_CONTACT_MODALITIES


def _intervals_cover(obs_list: list[dict[str, Any]], start_ns: int, end_ns: int) -> bool:
    """Return True iff the merged union of `[earliest_ns, latest_ns]` spans covers `[start_ns, end_ns]`."""
    if not obs_list:
        return False
    spans = sorted((int(o["earliest_ns"]), int(o["latest_ns"])) for o in obs_list)
    cur_s, cur_e = spans[0]
    for s, e in spans[1:]:
        if s <= cur_e:
            cur_e = max(cur_e, e)
        else:
            if cur_s <= start_ns and cur_e >= end_ns:
                return True
            cur_s, cur_e = s, e
    return cur_s <= start_ns and cur_e >= end_ns


def effective_alignment_uncertainty_ns(
    bundle: dict[str, Any],
    obs_a: dict[str, Any],
    obs_b: dict[str, Any],
) -> int | None:
    """Compute cross-event synchronization uncertainty in nanoseconds, or None if unknown.

    Unknown clock or stream alignment uncertainty NEVER defaults to zero.
    Only when both events share a single hardware-timestamped stream can
    cross-stream alignment uncertainty be zero.
    """
    clock = bundle["clock"]
    smap = _stream_map(bundle)
    sa = smap.get(obs_a["stream_id"])
    sb = smap.get(obs_b["stream_id"])

    hw_bundle = bool(clock["hardware_capture_timestamps_present"])
    hw_a = bool(sa["capture_timestamp_present"]) if sa is not None else False
    same_stream = obs_a["stream_id"] == obs_b["stream_id"]

    if same_stream and hw_bundle and hw_a:
        return 0

    clock_unc = clock["alignment_uncertainty_ns"]
    sa_unc = sa["alignment_uncertainty_ns"] if sa is not None else None
    sb_unc = sb["alignment_uncertainty_ns"] if sb is not None else None

    if clock_unc is None or sa_unc is None or sb_unc is None:
        return None

    return max(int(clock_unc), int(sa_unc), int(sb_unc))


def _missing_spans(
    bundle: dict[str, Any],
    scopes: set[str],
    start_ns: int | None = None,
    end_ns: int | None = None,
    stream_ids: set[str] | None = None,
) -> list[dict[str, Any]]:
    hits = []
    for m in bundle.get("coverage", {}).get("missing_observations", []):
        if m.get("scope") not in scopes:
            continue
        if start_ns is not None and m["end_ns"] < start_ns:
            continue
        if end_ns is not None and m["start_ns"] > end_ns:
            continue
        if stream_ids is not None:
            m_streams = set(m.get("stream_ids", []))
            if m_streams and not (m_streams & stream_ids):
                continue
        hits.append(m)
    return hits


def compare_event_order(
    bundle: dict[str, Any],
    first: dict[str, Any],
    second: dict[str, Any],
) -> dict[str, Any]:
    """Strict interval precedence test: does `first` strictly precede `second`?"""
    u_first = first["measurement_uncertainty_ns"]
    u_second = second["measurement_uncertainty_ns"]
    if u_first is None or u_second is None:
        return {
            "verdict": UNVERIFIED,
            "reason_code": "unknown_measurement_uncertainty",
            "sync_uncertainty_ns": effective_alignment_uncertainty_ns(bundle, first, second),
            "margin_first_before_second_ns": None,
            "margin_second_before_first_ns": None,
        }

    sync_unc = effective_alignment_uncertainty_ns(bundle, first, second)
    if sync_unc is None:
        return {
            "verdict": UNVERIFIED,
            "reason_code": "unknown_clock_alignment_uncertainty",
            "sync_uncertainty_ns": None,
            "margin_first_before_second_ns": None,
            "margin_second_before_first_ns": None,
        }

    first_earliest_eff = int(first["earliest_ns"]) - int(u_first)
    first_latest_eff = int(first["latest_ns"]) + int(u_first)
    second_earliest_eff = int(second["earliest_ns"]) - int(u_second)
    second_latest_eff = int(second["latest_ns"]) + int(u_second)

    rel_streams = {first["stream_id"], second["stream_id"]}
    gap_scopes = {"handover", "interaction", "scene"}
    if _stream_is_physical_contact(bundle, first) or _stream_is_physical_contact(bundle, second):
        gap_scopes |= {"force", "tactile"}
    gaps_first = _missing_spans(
        bundle,
        gap_scopes,
        start_ns=max(0, first_earliest_eff),
        end_ns=first_latest_eff,
        stream_ids=rel_streams,
    )
    gaps_second = _missing_spans(
        bundle,
        gap_scopes,
        start_ns=max(0, second_earliest_eff),
        end_ns=second_latest_eff,
        stream_ids=rel_streams,
    )
    if gaps_first or gaps_second:
        return {
            "verdict": UNVERIFIED,
            "reason_code": "missing_samples_overlap_ordering_window",
            "sync_uncertainty_ns": sync_unc,
            "margin_first_before_second_ns": None,
            "margin_second_before_first_ns": None,
            "overlapping_missing_spans": gaps_first + gaps_second,
        }

    margin_ab = second_earliest_eff - first_latest_eff - sync_unc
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


def _has_complete_coverage(bundle: dict[str, Any], scopes: set[str]) -> bool:
    return any(c.get("scope") in scopes for c in bundle.get("coverage", {}).get("complete_spans", []))


def _intervals_overlap(a: dict[str, Any], b: dict[str, Any]) -> bool:
    return a["earliest_ns"] <= b["latest_ns"] and b["earliest_ns"] <= a["latest_ns"]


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
    obs_unique: list[dict[str, Any]],
    carton_id: str,
    window_ns: int,
) -> dict[str, Any]:
    clock = bundle["clock"]
    start_ns = int(clock["episode_start_ns"])
    end_ns = int(clock["episode_end_ns"])
    req_end_ns = clock.get("required_end_ns")
    win_start = max(start_ns, end_ns - window_ns)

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
        for o in obs_unique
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

    # 3. Grounded carton state observations strictly within episode bounds & overlapping endpoint window
    state_types = ("box_state_open", "box_flaps_separated", "box_state_closed", "box_reclosed")
    carton_obs = [
        o
        for o in obs_unique
        if o["object_id"] == carton_id
        and o["event_type"] in state_types
        and o["evidence_class"] in GROUNDED_OBJECT_CLASSES
        and o["visibility"] != "occluded"
        and start_ns <= o["earliest_ns"] <= o["latest_ns"] <= end_ns
    ]
    endpoint_obs = [o for o in carton_obs if o["latest_ns"] >= win_start and o["earliest_ns"] <= end_ns]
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

    open_ep = [o for o in fresh_endpoint_obs if o["event_type"] in ("box_state_open", "box_flaps_separated")]
    closed_ep = [o for o in fresh_endpoint_obs if o["event_type"] in ("box_reclosed", "box_state_closed")]

    latest_open_ns = max((o["latest_ns"] for o in open_ep), default=-1)
    latest_closed_ns = max((o["latest_ns"] for o in closed_ep), default=-1)

    if closed_ep and open_ep:
        latest_open_obs = [o for o in open_ep if o["latest_ns"] == latest_open_ns]
        overlapping_conflict = any(
            _intervals_overlap(c, op) for c in closed_ep for op in latest_open_obs
        )
        if latest_closed_ns >= latest_open_ns:
            return _subclaim(
                "fresh_endpoint_open_state",
                CONTRADICTED,
                "box_closed_or_reclosed_at_end",
                "Fresh endpoint observations show the target carton closed or reclosed at the end.",
                closed_ep,
                extra={"window_ns": window_ns, "latest_closed_ns": latest_closed_ns},
            )
        if overlapping_conflict:
            return _subclaim(
                "fresh_endpoint_open_state",
                UNVERIFIED,
                "contradictory_endpoint_observations",
                "Overlapping open and closed observations conflict in the endpoint window.",
                closed_ep + latest_open_obs,
                extra={"window_ns": window_ns},
            )
    elif closed_ep:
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
    *,
    _obs_unique: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Claim A: 'Leave the box open.' (Fresh final open state of intended carton.)"""
    if _obs_unique is None:
        validate_bundle(bundle)
        _obs_unique = _deduplicate_observations(bundle["observations"])

    primary = _evaluate_endpoint_window(bundle, _obs_unique, carton_id, endpoint_window_ns)
    sensitivity = {
        f"{w / 1e9:.2f}s": _evaluate_endpoint_window(bundle, _obs_unique, carton_id, w)["verdict"]
        for w in SENSITIVITY_WINDOWS_NS
    }

    opened_obs = [
        o
        for o in _obs_unique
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
    start_window_ns: int = DEFAULT_START_WINDOW_NS,
    *,
    _obs_unique: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Claim B: 'Open the initially closed box.' (Claim A + closed start in start window + identity continuity.)"""
    if _obs_unique is None:
        validate_bundle(bundle)
        _obs_unique = _deduplicate_observations(bundle["observations"])

    claim_a = evaluate_claim_a(
        bundle, carton_id=carton_id, endpoint_window_ns=endpoint_window_ns, _obs_unique=_obs_unique
    )
    sub_a = _subclaim(
        "claim_a_final_open",
        claim_a["verdict"],
        claim_a["subclaims"][0]["reason_code"],
        claim_a["subclaims"][0]["explanation"],
        extra={"sensitivity": claim_a["details"]["sensitivity"]},
    )
    sub_a["evidence_classes"] = claim_a["evidence_classes_observed"]
    sub_a["evidence_refs"] = claim_a["subclaims"][0]["evidence_refs"]

    ep_start = int(bundle["clock"]["episode_start_ns"])
    ep_end = int(bundle["clock"]["episode_end_ns"])
    start_win_end = min(ep_end, ep_start + start_window_ns)

    state_obs = sorted(
        [
            o
            for o in _obs_unique
            if o["object_id"] == carton_id
            and o["event_type"] in ("box_state_closed", "box_state_open", "box_flaps_separated")
            and o["evidence_class"] in GROUNDED_OBJECT_CLASSES
            and o["fresh_capture"] is True
            and o["visibility"] != "occluded"
        ],
        key=lambda o: (o["earliest_ns"], o["latest_ns"]),
    )

    # Strictly restrict initial-state evaluation to observations overlapping the initial start window
    start_state_obs = [o for o in state_obs if o["earliest_ns"] <= start_win_end]
    closed_in_start = [o for o in start_state_obs if o["event_type"] == "box_state_closed"]
    open_in_start = [o for o in start_state_obs if o["event_type"] in ("box_state_open", "box_flaps_separated")]
    start_missing = _missing_spans(bundle, {"start", "scene"}, start_ns=ep_start, end_ns=start_win_end)

    if start_missing:
        sub_start = _subclaim(
            "initial_closed_state",
            UNVERIFIED,
            "start_window_coverage_missing",
            "Initial observation window has missing or occluded coverage.",
            extra={"start_window_ns": start_window_ns, "missing_spans": start_missing},
        )
    elif closed_in_start:
        first_closed = closed_in_start[0]
        overlapping_or_prior_open = [
            op for op in open_in_start if op["earliest_ns"] <= first_closed["latest_ns"]
        ]
        if overlapping_or_prior_open:
            sub_start = _subclaim(
                "initial_closed_state",
                UNVERIFIED,
                "contradictory_initial_box_state",
                "Open and closed observations overlap or conflict within the initial observation window.",
                [first_closed] + overlapping_or_prior_open,
            )
        else:
            sub_start = _subclaim(
                "initial_closed_state",
                VERIFIED,
                "initial_closed_verified",
                "Target carton is observed closed within the initial observation window.",
                [first_closed],
            )
    elif open_in_start and _has_complete_coverage(bundle, {"start", "scene"}):
        sub_start = _subclaim(
            "initial_closed_state",
            CONTRADICTED,
            "already_open_at_start",
            "Complete initial-window coverage shows the target carton already open with no prior closed state.",
            [open_in_start[0]],
        )
    else:
        sub_start = _subclaim(
            "initial_closed_state",
            UNVERIFIED,
            "initial_state_unobserved_in_start_window",
            "No fresh grounded state observation exists inside the initial observation window.",
            extra={"start_window_ns": start_window_ns},
        )

    id_breaks = [
        o
        for o in _obs_unique
        if o["object_id"] == carton_id
        and o["event_type"] in ("object_substituted", "object_identity_lost")
    ]
    tracking_missing = _missing_spans(bundle, {"object_tracking"})
    tracked = [
        o
        for o in _obs_unique
        if o["object_id"] == carton_id
        and o["event_type"] == "object_identity_tracked"
        and o["evidence_class"] in GROUNDED_OBJECT_CLASSES
        and o["fresh_capture"] is True
        and o["visibility"] != "occluded"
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
    elif tracked:
        # Verify tracking covers from initial closed observation to endpoint open observation
        cov_start = closed_in_start[0]["earliest_ns"] if closed_in_start else ep_start
        ep_open_end = max(
            (o["latest_ns"] for o in state_obs if o["event_type"] in ("box_state_open", "box_flaps_separated")),
            default=ep_end,
        )
        if _intervals_cover(tracked, cov_start, ep_open_end):
            sub_id = _subclaim(
                "target_identity_continuity",
                VERIFIED,
                "target_identity_continuous",
                "Fresh target carton identity tracking spans continuously from start to endpoint.",
                tracked,
            )
        else:
            sub_id = _subclaim(
                "target_identity_continuity",
                UNVERIFIED,
                "target_identity_coverage_incomplete",
                "Target carton identity tracking does not cover the full closed-to-open transition span.",
                tracked,
            )
    else:
        sub_id = _subclaim(
            "target_identity_continuity",
            UNVERIFIED,
            "target_identity_unconfirmed",
            "Explicit fresh target-carton tracking evidence is missing.",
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
            "start_window_ns": start_window_ns,
            "opened_at_least_once": claim_a["details"]["opened_at_least_once"],
            "sensitivity": claim_a["details"]["sensitivity"],
        },
    }


def _derive_transfer_structure(
    bundle: dict[str, Any],
    obs_unique: list[dict[str, Any]],
    tool_id: str,
) -> dict[str, Any]:
    """Derive role-based transfer stages strictly from fresh neutral physical observations."""
    tool_obs = sorted(
        [o for o in obs_unique if o["object_id"] == tool_id],
        key=lambda o: (o["earliest_ns"], o["latest_ns"]),
    )
    grounded_any_freshness = [
        o
        for o in tool_obs
        if o["evidence_class"] in GROUNDED_OBJECT_CLASSES and o["visibility"] != "occluded"
    ]
    grounded = [o for o in grounded_any_freshness if o["fresh_capture"] is True]
    stale_only = bool(grounded_any_freshness) and not grounded
    kinematic_only = bool(tool_obs) and not grounded_any_freshness

    holds = [o for o in grounded if o["event_type"] == "object_held" and o["hand_side"] in ("left", "right")]
    placed = [o for o in grounded if o["event_type"] == "object_placed_on_surface"]
    picked = [o for o in grounded if o["event_type"] == "object_picked_from_surface"]
    shared = [o for o in grounded if o["event_type"] == "shared_contact_bimanual"]
    releases = [o for o in grounded if o["event_type"] == "object_release"]
    contacts = [
        o for o in grounded if o["event_type"] in ("object_contact_onset", "object_contact_sustained")
    ]
    withdrawals = [o for o in grounded if o["event_type"] == "object_contact_withdrawn"]
    id_lost = [o for o in tool_obs if o["event_type"] in ("object_identity_lost", "object_substituted")]
    handover_missing = _missing_spans(bundle, {"handover"})

    # Resolve giver/receiver strictly from physical temporal evidence (zero input-order dependence!)
    left_holds = [h for h in holds if h["hand_side"] == "left"]
    right_holds = [h for h in holds if h["hand_side"] == "right"]

    giver_side: str | None = None
    giver_actor: str | None = None
    receiver_side: str | None = None
    receiver_actor: str | None = None
    roles_ambiguous = False

    if left_holds and not right_holds:
        giver_side = "left"
        giver_actor = left_holds[0]["actor"]
    elif right_holds and not left_holds:
        giver_side = "right"
        giver_actor = right_holds[0]["actor"]
    elif left_holds and right_holds:
        l_start = min(h["earliest_ns"] for h in left_holds)
        l_end = max(h["latest_ns"] for h in left_holds)
        r_start = min(h["earliest_ns"] for h in right_holds)
        r_end = max(h["latest_ns"] for h in right_holds)
        l_rel_to_r = any(r["hand_side"] == "left" and r["latest_ns"] < r_end for r in releases)
        r_rel_to_l = any(r["hand_side"] == "right" and r["latest_ns"] < l_end for r in releases)

        if r_start < l_start:
            giver_side, receiver_side = "right", "left"
        elif l_start < r_start:
            giver_side, receiver_side = "left", "right"
        elif r_end < l_end and not l_rel_to_r:
            giver_side, receiver_side = "right", "left"
        elif l_end < r_end and not r_rel_to_l:
            giver_side, receiver_side = "left", "right"
        elif r_rel_to_l and not l_rel_to_r:
            giver_side, receiver_side = "right", "left"
        elif l_rel_to_r and not r_rel_to_l:
            giver_side, receiver_side = "left", "right"
        else:
            # Simultaneous holds with no unambiguous direction -> UNVERIFIED for every permutation
            roles_ambiguous = True

        if giver_side == "right":
            giver_actor = right_holds[0]["actor"]
            receiver_actor = left_holds[0]["actor"]
        elif giver_side == "left":
            giver_actor = left_holds[0]["actor"]
            receiver_actor = right_holds[0]["actor"]

    giver_holds = [h for h in holds if giver_side is not None and h["hand_side"] == giver_side]
    receiver_holds = [h for h in holds if receiver_side is not None and h["hand_side"] == receiver_side]

    # Intervening surface placement OR receiver surface pickup disproves direct transfer
    # even when the paired pickup (or placement) observation is absent or removed!
    intervening_placement = None
    intervening_pickup = None
    if giver_side and receiver_side:
        prior_giver_ns = min(h["earliest_ns"] for h in giver_holds)
        first_rec_ns = min(h["earliest_ns"] for h in receiver_holds)
        for pl in placed:
            if prior_giver_ns <= pl["earliest_ns"] <= first_rec_ns:
                intervening_placement = pl
                for pk in picked:
                    if pk["hand_side"] == receiver_side and pl["earliest_ns"] <= pk["earliest_ns"] <= first_rec_ns:
                        intervening_pickup = pk
                        break
                break
        if intervening_placement is None:
            for pk in picked:
                if pk["hand_side"] == receiver_side and prior_giver_ns <= pk["earliest_ns"] <= first_rec_ns:
                    intervening_pickup = pk
                    break

    # Compute the exact transfer interval [tx_start_ns, tx_end_ns] that continuous tracking must cover
    transfer_span_ns: tuple[int, int] | None = None
    if giver_side and receiver_side:
        first_rec_start = min(h["earliest_ns"] for h in receiver_holds)
        prior_giver_holds = [h for h in giver_holds if h["earliest_ns"] <= first_rec_start]
        giver_last_end = (
            max(h["latest_ns"] for h in prior_giver_holds)
            if prior_giver_holds
            else giver_holds[0]["latest_ns"]
        )
        tx_start = min(giver_last_end, first_rec_start)
        tx_end = max(giver_last_end, first_rec_start)
        transfer_span_ns = (tx_start, tx_end)

    # Derive Stage 1 transfer, Stage 2 bimanual re-grip, final disengagement, and actual possession change
    derived_stage1: dict[str, Any] | None = None
    derived_stage2_regrip: list[dict[str, Any]] = []
    derived_final_disengagement: list[dict[str, Any]] = []
    regrip_without_disengagement = False
    possession_changed = False
    contained_cohold = False

    if giver_side and receiver_side and intervening_placement is None and intervening_pickup is None:
        giver_releases = [r for r in releases if r["hand_side"] == giver_side]
        rec_max_end = max(h["latest_ns"] for h in receiver_holds)
        giver_max_end = max(h["latest_ns"] for h in giver_holds)
        stage1_releases: list[dict[str, Any]] = []
        if giver_releases:
            first_rel = giver_releases[0]
            stage1_releases = [r for r in giver_releases if _intervals_overlap(r, first_rel)]
            stage1_end_ns = max(r["latest_ns"] for r in stage1_releases)
            # Extend transfer_span_ns to cover Stage 1 release if needed
            if transfer_span_ns is not None:
                transfer_span_ns = (
                    min(transfer_span_ns[0], min(r["earliest_ns"] for r in stage1_releases)),
                    max(transfer_span_ns[1], stage1_end_ns),
                )

            regrip_candidates = [
                o
                for o in (contacts + holds + shared)
                if o["earliest_ns"] > stage1_end_ns
                and (o["hand_side"] == giver_side or o["event_type"] == "shared_contact_bimanual")
            ]
            derived_stage2_regrip = regrip_candidates

            if derived_stage2_regrip:
                regrip_start_ns = min(o["earliest_ns"] for o in derived_stage2_regrip)
                regrip_end_ns = max(o["latest_ns"] for o in derived_stage2_regrip)
                later_diseng = [
                    o
                    for o in (giver_releases + [w for w in withdrawals if w["hand_side"] == giver_side])
                    if o not in stage1_releases and o["earliest_ns"] >= regrip_start_ns
                ]
                derived_final_disengagement = later_diseng
                if not later_diseng or max(o["latest_ns"] for o in later_diseng) < regrip_end_ns:
                    regrip_without_disengagement = True

            # Witnessed giver release with continuing receiver possession (and no unbroken giver hold past rec)
            unbroken_giver_past_rec = any(
                h["earliest_ns"] <= stage1_end_ns < h["latest_ns"] and h["latest_ns"] >= rec_max_end
                for h in giver_holds
            )
            if rec_max_end > stage1_end_ns and not unbroken_giver_past_rec:
                possession_changed = True
        else:
            # Without a witnessed release, only unambiguous continuing sole receiver possession qualifies
            if giver_max_end < rec_max_end:
                possession_changed = True
            elif giver_max_end > rec_max_end:
                contained_cohold = True

        derived_stage1 = {
            "giver_side": giver_side,
            "receiver_side": receiver_side,
            "giver_release_refs": [r["observation_id"] for r in stage1_releases],
            "receiver_hold_refs": [h["observation_id"] for h in receiver_holds[:1]],
        }

    return {
        "tool_obs": tool_obs,
        "grounded": grounded,
        "stale_only": stale_only,
        "kinematic_only": kinematic_only,
        "holds": holds,
        "placed": placed,
        "picked": picked,
        "shared": shared,
        "releases": releases,
        "contacts": contacts,
        "withdrawals": withdrawals,
        "id_lost": id_lost,
        "handover_missing": handover_missing,
        "giver_side": giver_side,
        "giver_actor": giver_actor,
        "receiver_side": receiver_side,
        "receiver_actor": receiver_actor,
        "roles_ambiguous": roles_ambiguous,
        "possession_changed": possession_changed,
        "contained_cohold": contained_cohold,
        "intervening_placement": intervening_placement,
        "intervening_pickup": intervening_pickup,
        "transfer_span_ns": transfer_span_ns,
        "derived_stage1": derived_stage1,
        "derived_stage2_regrip": derived_stage2_regrip,
        "derived_final_disengagement": derived_final_disengagement,
        "regrip_without_disengagement": regrip_without_disengagement,
    }


def evaluate_claim_c(
    bundle: dict[str, Any],
    carton_id: str = "carton_1",
    tool_id: str = "tool_1",
    endpoint_window_ns: int = DEFAULT_ENDPOINT_WINDOW_NS,
    start_window_ns: int = DEFAULT_START_WINDOW_NS,
    expected_giver_side: str | None = None,
    expected_receiver_side: str | None = None,
    *,
    _obs_unique: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Claim C: 'Open the box and pass the tool directly between hands.'"""
    if _obs_unique is None:
        validate_bundle(bundle)
        _obs_unique = _deduplicate_observations(bundle["observations"])

    claim_b = evaluate_claim_b(
        bundle,
        carton_id=carton_id,
        endpoint_window_ns=endpoint_window_ns,
        start_window_ns=start_window_ns,
        _obs_unique=_obs_unique,
    )
    sub_b = _subclaim(
        "claim_b_open_initially_closed_box",
        claim_b["verdict"],
        "claim_b_inherited",
        f"Claim B verdict: {claim_b['verdict']}.",
    )
    sub_b["evidence_classes"] = claim_b["evidence_classes_observed"]
    sub_b["evidence_refs"] = sorted({r for s in claim_b["subclaims"] for r in s["evidence_refs"]})

    tx = _derive_transfer_structure(bundle, _obs_unique, tool_id)
    holder_change_verdict = UNVERIFIED
    direct_transfer_verdict = UNVERIFIED

    if tx["stale_only"]:
        sub_tx = _subclaim(
            "direct_hand_to_hand_transfer",
            UNVERIFIED,
            "stale_tool_observations_only",
            "All grounded tool observations carry stale capture timestamps.",
            tx["tool_obs"],
        )
    elif tx["kinematic_only"]:
        sub_tx = _subclaim(
            "direct_hand_to_hand_transfer",
            UNVERIFIED,
            "kinematic_inference_only_insufficient",
            "Only kinematic inference exists for tool events; visual or tactile object grounding is required.",
            tx["tool_obs"],
        )
    elif tx["intervening_placement"] is not None or tx["intervening_pickup"] is not None:
        holder_change_verdict = VERIFIED
        direct_transfer_verdict = CONTRADICTED
        ev_list = [x for x in (tx["intervening_placement"], tx["intervening_pickup"]) if x is not None]
        sub_tx = _subclaim(
            "direct_hand_to_hand_transfer",
            CONTRADICTED,
            "indirect_transfer_via_surface",
            "Intervening surface placement or surface pickup disproves direct hand-to-hand transfer.",
            ev_list,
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
        if bimanual_events and giver_retains_after and _has_complete_coverage(
            bundle, {"handover", "interaction", "scene"}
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
    elif tx["roles_ambiguous"]:
        sub_tx = _subclaim(
            "direct_hand_to_hand_transfer",
            UNVERIFIED,
            "simultaneous_hold_direction_ambiguous",
            "Both hands hold simultaneously with no physical evidence resolving transfer direction.",
            tx["holds"],
        )
    elif tx["giver_side"] and tx["receiver_side"]:
        if not tx["possession_changed"]:
            if tx["contained_cohold"] and _has_complete_coverage(bundle, {"handover", "interaction", "scene"}):
                holder_change_verdict = CONTRADICTED
                direct_transfer_verdict = CONTRADICTED
                sub_tx = _subclaim(
                    "direct_hand_to_hand_transfer",
                    CONTRADICTED,
                    "coholding_without_possession_change",
                    "Second hand co-held inside original holder's unbroken hold; no possession change occurred.",
                    tx["holds"],
                )
            else:
                sub_tx = _subclaim(
                    "direct_hand_to_hand_transfer",
                    UNVERIFIED,
                    "possession_change_unverified",
                    "No witnessed giver release or unambiguous sole receiver possession establishes transfer.",
                    tx["holds"],
                )
        else:
            holder_change_verdict = VERIFIED
            in_air = [o for o in tx["grounded"] if o["event_type"] == "object_in_air_continuous"]
            tracked = [o for o in tx["grounded"] if o["event_type"] == "object_identity_tracked"]
            tx_start, tx_end = tx["transfer_span_ns"]
            in_air_covers = _intervals_cover(in_air, tx_start, tx_end)
            tracked_covers = _intervals_cover(tracked, tx_start, tx_end)

            if tx["regrip_without_disengagement"]:
                has_cov = _has_complete_coverage(bundle, {"handover", "interaction", "scene"})
                direct_transfer_verdict = CONTRADICTED if has_cov else UNVERIFIED
                sub_tx = _subclaim(
                    "direct_hand_to_hand_transfer",
                    direct_transfer_verdict,
                    "regrip_without_final_disengagement",
                    "Previous holder re-grasped the tool after Stage 1 without subsequent final disengagement.",
                    tx["derived_stage2_regrip"],
                )
            elif in_air_covers and tracked_covers:
                direct_transfer_verdict = VERIFIED
                sub_tx = _subclaim(
                    "direct_hand_to_hand_transfer",
                    VERIFIED,
                    "direct_transfer_verified",
                    "Same tool remained continuously airborne and tracked across the full transfer interval.",
                    tx["holds"]
                    + tx["derived_stage2_regrip"]
                    + tx["derived_final_disengagement"]
                    + in_air
                    + tracked,
                    extra={"transfer_span_ns": [tx_start, tx_end]},
                )
            else:
                sub_tx = _subclaim(
                    "direct_hand_to_hand_transfer",
                    UNVERIFIED,
                    "transfer_interval_coverage_missing",
                    "Holder changed, but fresh airborne and identity tracking do not cover the transfer interval.",
                    tx["holds"] + in_air + tracked,
                    extra={
                        "transfer_span_ns": [tx_start, tx_end],
                        "in_air_covers": in_air_covers,
                        "tracked_covers": tracked_covers,
                    },
                )
    else:
        sub_tx = _subclaim(
            "direct_hand_to_hand_transfer",
            UNVERIFIED,
            "tool_holder_unobserved",
            "No fresh grounded tool ownership observations found.",
        )

    subs = [sub_b, sub_tx]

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
            "transfer_span_ns": list(tx["transfer_span_ns"]) if tx["transfer_span_ns"] else None,
            "hand_roles": {
                "giver_side": tx["giver_side"],
                "giver_actor": tx["giver_actor"],
                "receiver_side": tx["receiver_side"],
                "receiver_actor": tx["receiver_actor"],
            },
            "hand_specific_verdict": hand_specific_verdict,
            "derived_transfer_stages": {
                "stage1_transfer": tx["derived_stage1"],
                "stage2_bimanual_regrip_events": [o["observation_id"] for o in tx["derived_stage2_regrip"]],
                "final_disengagement_events": [o["observation_id"] for o in tx["derived_final_disengagement"]],
            },
        },
    }


def evaluate_claim_d(
    bundle: dict[str, Any],
    carton_id: str = "carton_1",
    tool_id: str = "tool_1",
    endpoint_window_ns: int = DEFAULT_ENDPOINT_WINDOW_NS,
    start_window_ns: int = DEFAULT_START_WINDOW_NS,
    expected_giver_side: str | None = None,
    expected_receiver_side: str | None = None,
    require_tactile: bool = False,
    *,
    _obs_unique: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Claim D: 'Receiver contact before giver release' with inherited constraints & strict precedence."""
    if _obs_unique is None:
        validate_bundle(bundle)
        _obs_unique = _deduplicate_observations(bundle["observations"])

    claim_c = evaluate_claim_c(
        bundle,
        carton_id=carton_id,
        tool_id=tool_id,
        endpoint_window_ns=endpoint_window_ns,
        start_window_ns=start_window_ns,
        expected_giver_side=expected_giver_side,
        expected_receiver_side=expected_receiver_side,
        _obs_unique=_obs_unique,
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
            for o in _obs_unique
            if o["object_id"] == tool_id
            and o["visibility"] != "occluded"
            and o["fresh_capture"] is True
        ],
        key=lambda o: (o["earliest_ns"], o["latest_ns"]),
    )
    eligible = [
        o
        for o in tool_obs
        if o["evidence_class"] in allowed_classes
        and (not require_tactile or _stream_is_physical_contact(bundle, o))
    ]
    missing_mods: list[str] = []

    if require_tactile and not eligible:
        missing_mods.append(EVIDENCE_TACTILE)
        sub_ord = _subclaim(
            "receiver_contact_before_giver_release",
            UNVERIFIED,
            "missing_tactile_modality",
            "Tactile-verified contact ordering requires fresh observations from a tactile/force stream.",
        )
    elif not giver_side or not receiver_side:
        sub_ord = _subclaim(
            "receiver_contact_before_giver_release",
            UNVERIFIED,
            "roles_unresolved",
            "Giver and receiver roles are not resolved for contact-order evaluation.",
        )
    else:
        final_diseng_ids = set(
            claim_c["details"]["derived_transfer_stages"]["final_disengagement_events"]
        )
        giver_releases = [
            o
            for o in eligible
            if o["hand_side"] == giver_side
            and o["event_type"] == "object_release"
            and o["observation_id"] not in final_diseng_ids
        ]
        rec_onsets = [
            o
            for o in eligible
            if o["hand_side"] == receiver_side and o["event_type"] == "object_contact_onset"
        ]
        rec_sustained = [
            o
            for o in eligible
            if o["hand_side"] == receiver_side and o["event_type"] == "object_contact_sustained"
        ]
        rec_withdrawals = [
            o
            for o in eligible
            if o["hand_side"] == receiver_side and o["event_type"] == "object_contact_withdrawn"
        ]

        if not giver_releases or not (rec_onsets or rec_sustained):
            sub_ord = _subclaim(
                "receiver_contact_before_giver_release",
                UNVERIFIED,
                "contact_or_release_event_missing",
                "Missing fresh grounded receiver contact or giver release event for ordering comparison.",
                giver_releases + rec_onsets + rec_sustained,
            )
        else:
            earliest_rel_ns = giver_releases[0]["earliest_ns"]
            # Pair persistent contact episodes with Stage 1 release:
            # - Onsets that withdrew before Stage 1 release cannot satisfy D.
            # - Later `object_contact_sustained` after a persistent onset is continued contact, NOT a new onset!
            persistent_onsets = []
            withdrawn_contacts = []
            for rc in rec_onsets:
                withdrew = any(
                    rc["earliest_ns"] <= wd["earliest_ns"] <= earliest_rel_ns
                    for wd in rec_withdrawals
                )
                if withdrew:
                    withdrawn_contacts.append(rc)
                else:
                    persistent_onsets.append(rc)

            if persistent_onsets:
                persistent_contacts = persistent_onsets
            else:
                # Fallback to sustained contact episodes only when no persistent onset exists
                persistent_contacts = [
                    rc
                    for rc in rec_sustained
                    if not any(
                        rc["earliest_ns"] <= wd["earliest_ns"] <= earliest_rel_ns
                        for wd in rec_withdrawals
                    )
                ]

            if not persistent_contacts:
                sub_ord = _subclaim(
                    "receiver_contact_before_giver_release",
                    CONTRADICTED,
                    "receiver_contact_withdrawn_before_release",
                    "Receiver's prior contact withdrew before giver release; no persistent contact preceded release.",
                    withdrawn_contacts + rec_withdrawals + giver_releases,
                )
            else:
                comparisons = [
                    compare_event_order(bundle, rc, gr)
                    for rc in persistent_contacts
                    for gr in giver_releases
                ]
                ord_verdict = conjoin(*(c["verdict"] for c in comparisons))
                primary_cmp = next(
                    (c for c in comparisons if c["verdict"] == ord_verdict),
                    comparisons[0],
                )
                sub_ord = _subclaim(
                    "receiver_contact_before_giver_release",
                    ord_verdict,
                    primary_cmp["reason_code"],
                    (
                        f"Strict interval precedence across {len(comparisons)} Stage 1 pair(s) "
                        f"(sync_unc={primary_cmp['sync_uncertainty_ns']} ns, "
                        f"margin={primary_cmp['margin_first_before_second_ns']} ns)."
                    ),
                    persistent_contacts + giver_releases,
                    extra={"primary": primary_cmp, "pair_count": len(comparisons)},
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
            "hand_specific_verdict": claim_c["details"]["hand_specific_verdict"],
            "derived_transfer_stages": claim_c["details"]["derived_transfer_stages"],
        },
    }


def evaluate_claim_e(
    bundle: dict[str, Any],
    carton_id: str = "carton_1",
    tool_id: str = "tool_1",
    endpoint_window_ns: int = DEFAULT_ENDPOINT_WINDOW_NS,
    start_window_ns: int = DEFAULT_START_WINDOW_NS,
    expected_giver_side: str | None = None,
    expected_receiver_side: str | None = None,
    *,
    _obs_unique: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Claim E: 'Continuous mechanical tool support during transfer.'

    Strictly requires fresh `mechanical_load_evidence` from a force/tactile stream
    and inherits all Claim C constraints.
    """
    if _obs_unique is None:
        validate_bundle(bundle)
        _obs_unique = _deduplicate_observations(bundle["observations"])

    claim_c = evaluate_claim_c(
        bundle,
        carton_id=carton_id,
        tool_id=tool_id,
        endpoint_window_ns=endpoint_window_ns,
        start_window_ns=start_window_ns,
        expected_giver_side=expected_giver_side,
        expected_receiver_side=expected_receiver_side,
        _obs_unique=_obs_unique,
    )
    giver_side = claim_c["details"]["hand_roles"]["giver_side"]
    receiver_side = claim_c["details"]["hand_roles"]["receiver_side"]
    transfer_span = claim_c["details"].get("transfer_span_ns")

    all_load_obs = sorted(
        [
            o
            for o in _obs_unique
            if o["object_id"] == tool_id
            and o["evidence_class"] == EVIDENCE_LOAD
            and o["fresh_capture"] is True
            and _stream_is_physical_contact(bundle, o)
        ],
        key=lambda o: (o["earliest_ns"], o["latest_ns"]),
    )

    if not all_load_obs:
        sub_load = _subclaim(
            "mechanical_load_support_continuity",
            UNVERIFIED,
            "missing_mechanical_load_modality",
            "No fresh mechanical_load_evidence from a force/tactile stream is present.",
        )
        return {
            "claim_id": "E",
            "claim_name": "continuous_mechanical_tool_support",
            "verdict": conjoin(claim_c["verdict"], UNVERIFIED),
            "evidence_classes_observed": claim_c["evidence_classes_observed"],
            "evidence_classes_required": [EVIDENCE_LOAD],
            "missing_modalities": [EVIDENCE_LOAD],
            "subclaims": [sub_load],
            "details": {
                "tool_id": tool_id,
                "claim_c_verdict": claim_c["verdict"],
                "hand_specific_verdict": claim_c["details"]["hand_specific_verdict"],
            },
        }

    # Bind mechanical load evidence strictly to the transfer interval & check force/tactile gaps
    if transfer_span is None:
        sub_load = _subclaim(
            "mechanical_load_support_continuity",
            UNVERIFIED,
            "transfer_interval_unresolved",
            "Transfer interval is unresolved; mechanical load continuity cannot be bound to handover.",
        )
        return {
            "claim_id": "E",
            "claim_name": "continuous_mechanical_tool_support",
            "verdict": conjoin(claim_c["verdict"], UNVERIFIED),
            "evidence_classes_observed": claim_c["evidence_classes_observed"],
            "evidence_classes_required": [EVIDENCE_LOAD],
            "missing_modalities": [],
            "subclaims": [sub_load],
            "details": {
                "tool_id": tool_id,
                "claim_c_verdict": claim_c["verdict"],
                "hand_specific_verdict": claim_c["details"]["hand_specific_verdict"],
            },
        }

    tx_start, tx_end = int(transfer_span[0]), int(transfer_span[1])
    force_gaps = _missing_spans(
        bundle,
        {"force", "tactile", "handover", "interaction", "scene"},
        start_ns=tx_start,
        end_ns=tx_end,
    )
    load_obs = [o for o in all_load_obs if o["latest_ns"] >= tx_start and o["earliest_ns"] <= tx_end]

    drops = [o for o in load_obs if o["event_type"] == "mechanical_load_dropped"]
    rec_support = [
        o for o in load_obs if o["event_type"] == "mechanical_load_supported" and o["hand_side"] == receiver_side
    ]
    rec_unload = [
        o for o in load_obs if o["event_type"] == "mechanical_load_released" and o["hand_side"] == receiver_side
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
    elif force_gaps:
        sub_load = _subclaim(
            "mechanical_load_support_continuity",
            UNVERIFIED,
            "force_coverage_missing_during_transfer",
            "Force/tactile recording gap overlaps the transfer interval; load continuity is unverified.",
            load_obs,
            extra={"transfer_span_ns": [tx_start, tx_end], "missing_spans": force_gaps},
        )
    elif rec_support and giver_rel:
        # Track BOTH hands' load state through giver release, including receiver unloading!
        persistent_rec_support = []
        interrupted_contradicted = False
        interrupted_unverified = False
        interrupted_refs: list[dict[str, Any]] = []

        for rs in rec_support:
            subsequent_unloads = [rr for rr in rec_unload if rr["latest_ns"] >= rs["earliest_ns"]]
            if not subsequent_unloads:
                persistent_rec_support.append(rs)
                continue
            unloaded_before_release = False
            unload_overlaps_release = False
            for rr in subsequent_unloads:
                for gr in giver_rel:
                    u_cmp = compare_event_order(bundle, rr, gr)
                    if u_cmp["verdict"] == VERIFIED:
                        unloaded_before_release = True
                        interrupted_refs.extend([rs, rr, gr])
                    elif u_cmp["verdict"] == UNVERIFIED:
                        unload_overlaps_release = True
                        interrupted_refs.extend([rs, rr, gr])
            if unloaded_before_release:
                interrupted_contradicted = True
            elif unload_overlaps_release:
                interrupted_unverified = True
            else:
                # Receiver unloaded strictly AFTER giver released -> persisted through transfer!
                persistent_rec_support.append(rs)

        if not persistent_rec_support:
            if interrupted_contradicted:
                sub_load = _subclaim(
                    "mechanical_load_support_continuity",
                    CONTRADICTED,
                    "receiver_unloaded_before_giver_release",
                    "Receiver released mechanical load before giver released; support continuity failed.",
                    interrupted_refs,
                )
            elif interrupted_unverified:
                sub_load = _subclaim(
                    "mechanical_load_support_continuity",
                    UNVERIFIED,
                    "receiver_unload_overlaps_giver_release",
                    "Receiver load release overlaps giver release uncertainty; support continuity is unresolved.",
                    interrupted_refs or (rec_support + rec_unload + giver_rel),
                )
            else:
                sub_load = _subclaim(
                    "mechanical_load_support_continuity",
                    UNVERIFIED,
                    "mechanical_load_continuity_unverified",
                    "Receiver mechanical load continuity through giver release could not be established.",
                    rec_support + rec_unload + giver_rel,
                )
        else:
            cmps = [compare_event_order(bundle, rs, gr) for rs in persistent_rec_support for gr in giver_rel]
            load_verdict = conjoin(*(c["verdict"] for c in cmps))
            primary = next((c for c in cmps if c["verdict"] == load_verdict), cmps[0])
            sub_load = _subclaim(
                "mechanical_load_support_continuity",
                load_verdict,
                primary["reason_code"],
                "Strict precedence check of persistent receiver mechanical load bearing through giver load release.",
                persistent_rec_support + giver_rel,
                extra=primary,
            )
    else:
        sub_load = _subclaim(
            "mechanical_load_support_continuity",
            UNVERIFIED,
            "no_load_evidence_in_transfer_window" if not load_obs else "incomplete_mechanical_load_events",
            "Transfer interval lacks paired receiver-support and giver-release mechanical load events.",
            load_obs,
            extra={"transfer_span_ns": [tx_start, tx_end]},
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
        "details": {
            "tool_id": tool_id,
            "claim_c_verdict": claim_c["verdict"],
            "hand_specific_verdict": claim_c["details"]["hand_specific_verdict"],
        },
    }


def evaluate_claim_f(
    bundle: dict[str, Any],
    tool_id: str = "tool_1",
    max_force_n: float = 10.0,
    *,
    _obs_unique: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Claim F: 'Quantitative contact-force verification' within `max_force_n`.

    Strictly requires fresh, calibrated `tactile_measurement` or `mechanical_load_evidence`
    from a force/tactile stream.
    """
    if _obs_unique is None:
        validate_bundle(bundle)
        _obs_unique = _deduplicate_observations(bundle["observations"])

    force_obs = [
        o
        for o in _obs_unique
        if o["object_id"] == tool_id
        and o["event_type"] == "contact_force_measured"
        and o["evidence_class"] in TACTILE_OR_LOAD_CLASSES
        and o["fresh_capture"] is True
        and _stream_is_physical_contact(bundle, o)
    ]
    if not force_obs:
        sub = _subclaim(
            "quantitative_contact_force",
            UNVERIFIED,
            "missing_force_modality",
            "No fresh tactile/force stream contact-force observations exist.",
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

    violations = []
    uncalibrated = []
    straddling = []
    for o in force_obs:
        m = o.get("measurement", {})
        if not m.get("force_calibrated", False):
            uncalibrated.append(o)
            continue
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
    elif uncalibrated:
        sub = _subclaim(
            "quantitative_contact_force",
            UNVERIFIED,
            "uncalibrated_force_sensor",
            "Force measurements are uncalibrated; quantitative force bounds cannot be verified.",
            uncalibrated,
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
    start_window_ns: int = DEFAULT_START_WINDOW_NS,
    max_force_n: float = 10.0,
    expected_giver_side: str | None = None,
    expected_receiver_side: str | None = None,
) -> dict[str, Any]:
    """Run full deterministic CHEST-04 evaluation for claims A through F."""
    validate_bundle(bundle)
    obs_unique = _deduplicate_observations(bundle["observations"])
    return {
        "schema_version": bundle["schema_version"],
        "episode_id": bundle["episode_id"],
        "review_status": bundle["review_status"],
        "clock_domain": bundle["clock"]["clock_domain"],
        "claims": {
            "A": evaluate_claim_a(
                bundle, carton_id=carton_id, endpoint_window_ns=endpoint_window_ns, _obs_unique=obs_unique
            ),
            "B": evaluate_claim_b(
                bundle,
                carton_id=carton_id,
                endpoint_window_ns=endpoint_window_ns,
                start_window_ns=start_window_ns,
                _obs_unique=obs_unique,
            ),
            "C": evaluate_claim_c(
                bundle,
                carton_id=carton_id,
                tool_id=tool_id,
                endpoint_window_ns=endpoint_window_ns,
                start_window_ns=start_window_ns,
                expected_giver_side=expected_giver_side,
                expected_receiver_side=expected_receiver_side,
                _obs_unique=obs_unique,
            ),
            "D": evaluate_claim_d(
                bundle,
                carton_id=carton_id,
                tool_id=tool_id,
                endpoint_window_ns=endpoint_window_ns,
                start_window_ns=start_window_ns,
                expected_giver_side=expected_giver_side,
                expected_receiver_side=expected_receiver_side,
                _obs_unique=obs_unique,
            ),
            "D_tactile": evaluate_claim_d(
                bundle,
                carton_id=carton_id,
                tool_id=tool_id,
                endpoint_window_ns=endpoint_window_ns,
                start_window_ns=start_window_ns,
                expected_giver_side=expected_giver_side,
                expected_receiver_side=expected_receiver_side,
                require_tactile=True,
                _obs_unique=obs_unique,
            ),
            "E": evaluate_claim_e(
                bundle,
                carton_id=carton_id,
                tool_id=tool_id,
                endpoint_window_ns=endpoint_window_ns,
                start_window_ns=start_window_ns,
                expected_giver_side=expected_giver_side,
                expected_receiver_side=expected_receiver_side,
                _obs_unique=obs_unique,
            ),
            "F": evaluate_claim_f(bundle, tool_id=tool_id, max_force_n=max_force_n, _obs_unique=obs_unique),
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
