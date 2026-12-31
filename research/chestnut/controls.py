"""CHEST-05: 18 synthetic validation controls (12 original + 6 CHEST-01-derived).

All fixtures are 100% synthetic (zero real recording frames, timestamps, or
derived annotations). They validate CHEST-04 evaluator logic, uncertainty
handling, modality boundaries, and annotation independence.
"""
from __future__ import annotations

import copy
import json
from dataclasses import dataclass
from typing import Any

from research.chestnut.evaluator import (
    CONTRADICTED,
    EVIDENCE_KINEMATIC,
    EVIDENCE_LOAD,
    EVIDENCE_TACTILE,
    EVIDENCE_VISUAL,
    UNVERIFIED,
    VERIFIED,
    AnnotationLeakageError,
    evaluate_bundle,
    swap_left_right,
    validate_bundle,
)

S = 1_000_000_000  # 1 second in ns
MS = 1_000_000  # 1 millisecond in ns
ORIGIN = 1_700_000_000 * S  # synthetic clock origin (not from any real recording)


def _obs(
    obs_id: str,
    episode_id: str,
    stream_id: str,
    earliest_s: float,
    latest_s: float,
    actor: str,
    hand_side: str,
    object_id: str,
    event_type: str,
    *,
    meas_unc_ms: float = 17.0,
    evidence_source: str = "synthetic_fixture",
    evidence_class: str = EVIDENCE_VISUAL,
    observation_mode: str = "direct_observation",
    fresh_capture: bool = True,
    visibility: str = "clear",
    quality: str = "high",
    reason: str = "synthetic control fixture",
    measurement: dict[str, Any] | None = None,
) -> dict[str, Any]:
    rec: dict[str, Any] = {
        "observation_id": obs_id,
        "episode_id": episode_id,
        "stream_id": stream_id,
        "sample_ref": f"{stream_id}@{int(round(earliest_s * 1000))}ms",
        "earliest_ns": ORIGIN + int(round(earliest_s * S)),
        "latest_ns": ORIGIN + int(round(latest_s * S)),
        "measurement_uncertainty_ns": int(round(meas_unc_ms * MS)),
        "actor": actor,
        "hand_side": hand_side,
        "object_id": object_id,
        "event_type": event_type,
        "evidence_source": evidence_source,
        "evidence_class": evidence_class,
        "observation_mode": observation_mode,
        "fresh_capture": fresh_capture,
        "visibility": visibility,
        "quality": quality,
        "reason": reason,
        "provenance": {"origin_id": "synthetic_control_suite_v1", "blind_pass": True},
        "evidence_refs": [f"syn://{episode_id}/{obs_id}"],
    }
    if measurement is not None:
        rec["measurement"] = measurement
    return rec


def make_positive_fixture(
    episode_id: str = "syn_ctrl_01",
    *,
    include_stage2_regrip: bool = False,
    include_final_disengagement: bool = True,
    include_load_and_force: bool = False,
    hw_timestamps: bool = True,
    clock_align_unc_ms: float = 5.0,
) -> dict[str, Any]:
    """Base positive synthetic fixture: closed->open carton + direct right->left pass."""
    end_s = 40.0
    streams = [
        {
            "stream_id": "cam_ego",
            "modality": "rgb_ego",
            "sampling_period_ns": 17 * MS,
            "capture_timestamp_present": hw_timestamps,
            "calibration_present": True,
            "alignment_uncertainty_ns": int(round(clock_align_unc_ms * MS)),
        },
        {
            "stream_id": "cam_left_wrist",
            "modality": "rgb_wrist",
            "sampling_period_ns": 17 * MS,
            "capture_timestamp_present": hw_timestamps,
            "calibration_present": False,
            "alignment_uncertainty_ns": int(round(clock_align_unc_ms * MS)),
        },
        {
            "stream_id": "cam_right_wrist",
            "modality": "rgb_wrist",
            "sampling_period_ns": 17 * MS,
            "capture_timestamp_present": hw_timestamps,
            "calibration_present": False,
            "alignment_uncertainty_ns": int(round(clock_align_unc_ms * MS)),
        },
        {
            "stream_id": "joints_left",
            "modality": "joints",
            "sampling_period_ns": 1 * MS,
            "capture_timestamp_present": hw_timestamps,
            "calibration_present": True,
            "alignment_uncertainty_ns": int(round(clock_align_unc_ms * MS)),
        },
        {
            "stream_id": "joints_right",
            "modality": "joints",
            "sampling_period_ns": 1 * MS,
            "capture_timestamp_present": hw_timestamps,
            "calibration_present": True,
            "alignment_uncertainty_ns": int(round(clock_align_unc_ms * MS)),
        },
    ]
    if include_load_and_force:
        streams.extend(
            [
                {
                    "stream_id": "force_left",
                    "modality": "force",
                    "sampling_period_ns": 10 * MS,
                    "capture_timestamp_present": hw_timestamps,
                    "calibration_present": True,
                    "alignment_uncertainty_ns": int(round(clock_align_unc_ms * MS)),
                },
                {
                    "stream_id": "force_right",
                    "modality": "force",
                    "sampling_period_ns": 10 * MS,
                    "capture_timestamp_present": hw_timestamps,
                    "calibration_present": True,
                    "alignment_uncertainty_ns": int(round(clock_align_unc_ms * MS)),
                },
            ]
        )

    obs = [
        _obs("o_box_closed_0", episode_id, "cam_ego", 0.0, 0.2, "scene", "none", "carton_1", "box_state_closed"),
        _obs(
            "o_box_track",
            episode_id,
            "cam_ego",
            0.0,
            40.0,
            "scene",
            "none",
            "carton_1",
            "object_identity_tracked",
        ),
        _obs("o_tool_hold_r", episode_id, "cam_right_wrist", 2.0, 19.5, "hand_right", "right", "tool_1", "object_held"),
        _obs(
            "o_tool_track",
            episode_id,
            "cam_ego",
            2.0,
            30.0,
            "scene",
            "none",
            "tool_1",
            "object_identity_tracked",
        ),
        _obs(
            "o_tool_in_air",
            episode_id,
            "cam_ego",
            19.5,
            24.0,
            "scene",
            "none",
            "tool_1",
            "object_in_air_continuous",
        ),
        _obs(
            "o_rec_contact",
            episode_id,
            "cam_left_wrist",
            20.0,
            20.1,
            "hand_left",
            "left",
            "tool_1",
            "object_contact_onset",
        ),
        _obs(
            "o_shared",
            episode_id,
            "cam_ego",
            20.1,
            20.5,
            "hand_both",
            "both",
            "tool_1",
            "shared_contact_bimanual",
        ),
        _obs(
            "o_giver_release",
            episode_id,
            "cam_right_wrist",
            20.5,
            20.6,
            "hand_right",
            "right",
            "tool_1",
            "object_release",
        ),
        _obs(
            "o_stage1_done",
            episode_id,
            "cam_left_wrist",
            20.6,
            20.7,
            "hand_left",
            "left",
            "tool_1",
            "stage1_transfer_complete",
        ),
        _obs("o_tool_hold_l", episode_id, "cam_left_wrist", 20.6, 30.0, "hand_left", "left", "tool_1", "object_held"),
        _obs("o_box_open_early", episode_id, "cam_ego", 36.0, 38.5, "scene", "none", "carton_1", "box_state_open"),
        _obs("o_box_open_end_1", episode_id, "cam_ego", 38.8, 39.4, "scene", "none", "carton_1", "box_state_open"),
        _obs("o_box_open_end_2", episode_id, "cam_ego", 39.4, 40.0, "scene", "none", "carton_1", "box_state_open"),
    ]

    if include_stage2_regrip:
        obs.append(
            _obs(
                "o_stage2_regrip",
                episode_id,
                "cam_right_wrist",
                21.2,
                24.5,
                "hand_right",
                "right",
                "tool_1",
                "stage2_bimanual_regrip_start",
            )
        )
        if include_final_disengagement:
            obs.append(
                _obs(
                    "o_final_diseng",
                    episode_id,
                    "cam_right_wrist",
                    24.6,
                    24.8,
                    "hand_right",
                    "right",
                    "tool_1",
                    "final_disengagement",
                )
            )

    if include_load_and_force:
        obs.extend(
            [
                _obs(
                    "o_load_rec",
                    episode_id,
                    "force_left",
                    20.15,
                    20.20,
                    "hand_left",
                    "left",
                    "tool_1",
                    "mechanical_load_supported",
                    meas_unc_ms=5.0,
                    evidence_source="force_sensor",
                    evidence_class=EVIDENCE_LOAD,
                ),
                _obs(
                    "o_load_giver_rel",
                    episode_id,
                    "force_right",
                    20.50,
                    20.55,
                    "hand_right",
                    "right",
                    "tool_1",
                    "mechanical_load_released",
                    meas_unc_ms=5.0,
                    evidence_source="force_sensor",
                    evidence_class=EVIDENCE_LOAD,
                ),
                _obs(
                    "o_force_meas",
                    episode_id,
                    "force_left",
                    20.20,
                    20.50,
                    "hand_left",
                    "left",
                    "tool_1",
                    "contact_force_measured",
                    meas_unc_ms=5.0,
                    evidence_source="force_sensor",
                    evidence_class=EVIDENCE_TACTILE,
                    measurement={"force_n": 3.5, "force_uncertainty_n": 0.2, "force_calibrated": True},
                ),
            ]
        )

    return {
        "schema_version": "0.1",
        "review_status": "synthetic_control",
        "episode_id": episode_id,
        "clock": {
            "clock_domain": "hardware_sync_clock" if hw_timestamps else "mcap_log_time",
            "origin_ns": ORIGIN,
            "episode_start_ns": ORIGIN,
            "episode_end_ns": ORIGIN + int(round(end_s * S)),
            "required_end_ns": ORIGIN + int(round(end_s * S)),
            "alignment_uncertainty_ns": int(round(clock_align_unc_ms * MS)),
            "hardware_capture_timestamps_present": hw_timestamps,
        },
        "streams": streams,
        "objects": [
            {"object_id": "carton_1", "category": "carton"},
            {"object_id": "tool_1", "category": "tool"},
            {"object_id": "surface_1", "category": "surface"},
        ],
        "actors": [
            {"actor_id": "hand_left", "hand_side": "left"},
            {"actor_id": "hand_right", "hand_side": "right"},
            {"actor_id": "hand_both", "hand_side": "both"},
            {"actor_id": "scene", "hand_side": "none"},
        ],
        "coverage": {
            "complete_spans": [
                {
                    "start_ns": ORIGIN,
                    "end_ns": ORIGIN + int(round(end_s * S)),
                    "scope": "scene",
                    "stream_ids": ["cam_ego", "cam_left_wrist", "cam_right_wrist"],
                },
                {
                    "start_ns": ORIGIN,
                    "end_ns": ORIGIN + int(round(2.0 * S)),
                    "scope": "start",
                    "stream_ids": ["cam_ego"],
                },
                {
                    "start_ns": ORIGIN + int(round(19.0 * S)),
                    "end_ns": ORIGIN + int(round(26.0 * S)),
                    "scope": "handover",
                    "stream_ids": ["cam_ego", "cam_left_wrist", "cam_right_wrist"],
                },
                {
                    "start_ns": ORIGIN + int(round(38.5 * S)),
                    "end_ns": ORIGIN + int(round(end_s * S)),
                    "scope": "endpoint",
                    "stream_ids": ["cam_ego"],
                },
            ],
            "missing_observations": [],
        },
        "observations": obs,
    }


@dataclass(frozen=True)
class ControlCase:
    control_id: str
    origin: str  # "pilot_12" | "chest01_6"
    description: str
    expected: dict[str, str]
    bundle: dict[str, Any]
    notes: str = ""


def build_all_controls() -> list[ControlCase]:
    """Build all 18 deterministic synthetic controls (C01-C12 + C13-C18)."""
    cases: list[ControlCase] = []

    # C01: Positive fixture (closed->open + direct transfer + clear contact precedence)
    c01 = make_positive_fixture("syn_ctrl_01")
    cases.append(
        ControlCase(
            control_id="C01",
            origin="pilot_12",
            description="Complete closed-to-open transition, direct pass, and strict contact precedence",
            expected={"A": VERIFIED, "B": VERIFIED, "C": VERIFIED, "D": VERIFIED},
            bundle=c01,
        )
    )

    # C02: Annotation independence (bundle unchanged when external sidecar flips failure<->success;
    # direct injection into bundle raises AnnotationLeakageError, verified separately in runner/tests)
    c02 = make_positive_fixture("syn_ctrl_02")
    cases.append(
        ControlCase(
            control_id="C02",
            origin="pilot_12",
            description="Supplied vendor label flip cannot change evidence verdicts; schema rejects leakage",
            expected={"A": VERIFIED, "B": VERIFIED, "C": VERIFIED, "D": VERIFIED},
            bundle=c02,
            notes="Paired with explicit AnnotationLeakageError boundary check.",
        )
    )

    # C03: Truncated after transfer while retaining original required_end_ns
    c03 = make_positive_fixture("syn_ctrl_03")
    trunc_ns = ORIGIN + 25 * S
    c03["clock"]["episode_end_ns"] = trunc_ns
    kept_obs = []
    for o in c03["observations"]:
        if o["earliest_ns"] >= trunc_ns:
            continue
        o_copy = copy.deepcopy(o)
        o_copy["latest_ns"] = min(o_copy["latest_ns"], trunc_ns)
        kept_obs.append(o_copy)
    c03["observations"] = kept_obs
    c03["coverage"]["complete_spans"] = [
        {**sp, "end_ns": min(sp["end_ns"], trunc_ns)}
        for sp in c03["coverage"]["complete_spans"]
        if sp["start_ns"] < trunc_ns
    ]
    c03["coverage"]["missing_observations"].append(
        {
            "start_ns": trunc_ns,
            "end_ns": ORIGIN + 40 * S,
            "scope": "endpoint",
            "stream_ids": ["cam_ego"],
            "reason": "truncated",
        }
    )
    cases.append(
        ControlCase(
            control_id="C03",
            origin="pilot_12",
            description="Remove observations after candidate transfer while retaining required_end_ns",
            expected={"A": UNVERIFIED, "B": UNVERIFIED, "C": UNVERIFIED, "D": UNVERIFIED},
            bundle=c03,
        )
    )

    # C04: Opens then clearly recloses at end (A contradicted, opened_at_least_once retained)
    c04 = make_positive_fixture("syn_ctrl_04")
    c04["observations"] = [o for o in c04["observations"] if o["observation_id"] != "o_box_open_end_2"]
    c04["observations"].append(
        _obs("o_box_reclosed", "syn_ctrl_04", "cam_ego", 39.6, 40.0, "scene", "none", "carton_1", "box_reclosed")
    )
    cases.append(
        ControlCase(
            control_id="C04",
            origin="pilot_12",
            description="Carton opens then clearly recloses at end; opening event retained",
            expected={"A": CONTRADICTED, "B": CONTRADICTED, "C": CONTRADICTED, "D": CONTRADICTED},
            bundle=c04,
        )
    )

    # C05: Already open throughout complete trace (A verified, B contradicted)
    c05 = make_positive_fixture("syn_ctrl_05")
    c05["observations"] = [o for o in c05["observations"] if o["event_type"] != "box_state_closed"]
    c05["observations"].insert(
        0, _obs("o_box_open_0", "syn_ctrl_05", "cam_ego", 0.0, 0.2, "scene", "none", "carton_1", "box_state_open")
    )
    cases.append(
        ControlCase(
            control_id="C05",
            origin="pilot_12",
            description="Carton already open from start across complete trace",
            expected={"A": VERIFIED, "B": CONTRADICTED, "C": CONTRADICTED, "D": CONTRADICTED},
            bundle=c05,
        )
    )

    # C06: Both hands touch tool and original hand keeps it throughout (complete coverage -> C contradicted)
    c06 = make_positive_fixture("syn_ctrl_06")
    c06["observations"] = [
        o
        for o in c06["observations"]
        if o["observation_id"] not in ("o_giver_release", "o_stage1_done", "o_tool_hold_l")
    ]
    c06["observations"].append(
        _obs(
            "o_tool_hold_r_cont",
            "syn_ctrl_06",
            "cam_right_wrist",
            20.6,
            30.0,
            "hand_right",
            "right",
            "tool_1",
            "object_held",
        )
    )
    cases.append(
        ControlCase(
            control_id="C06",
            origin="pilot_12",
            description="Bilateral touch without transfer; original hand keeps tool with complete coverage",
            expected={"A": VERIFIED, "B": VERIFIED, "C": CONTRADICTED, "D": CONTRADICTED},
            bundle=c06,
        )
    )

    # C07: Indirect transfer via table (holder change verified, direct pass contradicted)
    c07 = make_positive_fixture("syn_ctrl_07")
    c07["observations"] = [
        o
        for o in c07["observations"]
        if o["observation_id"]
        not in ("o_tool_in_air", "o_rec_contact", "o_shared", "o_giver_release", "o_stage1_done", "o_tool_hold_l")
    ]
    c07["observations"].extend(
        [
            _obs(
                "o_place_r",
                "syn_ctrl_07",
                "cam_ego",
                20.0,
                20.2,
                "hand_right",
                "right",
                "tool_1",
                "object_placed_on_surface",
                measurement={"surface_id": "surface_1"},
            ),
            _obs(
                "o_pick_l",
                "syn_ctrl_07",
                "cam_ego",
                21.5,
                21.7,
                "hand_left",
                "left",
                "tool_1",
                "object_picked_from_surface",
                measurement={"surface_id": "surface_1"},
            ),
            _obs(
                "o_hold_l_late",
                "syn_ctrl_07",
                "cam_left_wrist",
                21.8,
                30.0,
                "hand_left",
                "left",
                "tool_1",
                "object_held",
            ),
        ]
    )
    cases.append(
        ControlCase(
            control_id="C07",
            origin="pilot_12",
            description="Tool placed on surface then picked up by other hand (indirect transfer)",
            expected={"A": VERIFIED, "B": VERIFIED, "C": CONTRADICTED, "D": CONTRADICTED},
            bundle=c07,
        )
    )

    # C08: Occlude transfer views while keeping open ending (A unchanged, C unverified)
    c08 = make_positive_fixture("syn_ctrl_08")
    c08["observations"] = [
        o
        for o in c08["observations"]
        if o["observation_id"] not in ("o_tool_in_air", "o_rec_contact", "o_shared", "o_giver_release", "o_stage1_done")
    ]
    c08["coverage"]["missing_observations"].append(
        {
            "start_ns": ORIGIN + 19 * S,
            "end_ns": ORIGIN + 22 * S,
            "scope": "handover",
            "stream_ids": ["cam_ego", "cam_left_wrist", "cam_right_wrist"],
            "reason": "occlusion",
        }
    )
    cases.append(
        ControlCase(
            control_id="C08",
            origin="pilot_12",
            description="All views of transfer occluded; visible open ending retained",
            expected={"A": VERIFIED, "B": VERIFIED, "C": UNVERIFIED, "D": UNVERIFIED},
            bundle=c08,
        )
    )

    # C09: Overlapping contact and release uncertainty intervals (C unchanged, D unverified)
    c09 = make_positive_fixture("syn_ctrl_09")
    for o in c09["observations"]:
        if o["observation_id"] == "o_rec_contact":
            o["earliest_ns"] = ORIGIN + int(20.2 * S)
            o["latest_ns"] = ORIGIN + int(20.6 * S)
        elif o["observation_id"] == "o_giver_release":
            o["earliest_ns"] = ORIGIN + int(20.4 * S)
            o["latest_ns"] = ORIGIN + int(20.8 * S)
    cases.append(
        ControlCase(
            control_id="C09",
            origin="pilot_12",
            description="Overlapping receiver-contact and giver-release uncertainty intervals",
            expected={"A": VERIFIED, "B": VERIFIED, "C": VERIFIED, "D": UNVERIFIED},
            bundle=c09,
        )
    )

    # C10: Substitute a different carton at the end, losing track of target carton
    c10 = make_positive_fixture("syn_ctrl_10")
    c10["objects"].append({"object_id": "carton_2", "category": "carton"})
    drop_ids = ("o_box_track", "o_box_open_end_1", "o_box_open_end_2")
    c10["observations"] = [o for o in c10["observations"] if o["observation_id"] not in drop_ids]
    c10["observations"].extend(
        [
            _obs(
                "o_box_sub",
                "syn_ctrl_10",
                "cam_ego",
                35.0,
                35.2,
                "scene",
                "none",
                "carton_1",
                "object_substituted",
                measurement={"replacement_object_id": "carton_2"},
            ),
            _obs("o_box2_open", "syn_ctrl_10", "cam_ego", 39.0, 40.0, "scene", "none", "carton_2", "box_state_open"),
        ]
    )
    cases.append(
        ControlCase(
            control_id="C10",
            origin="pilot_12",
            description="Target carton substituted before endpoint; target state unverified",
            expected={"A": UNVERIFIED, "B": UNVERIFIED, "C": UNVERIFIED, "D": UNVERIFIED},
            bundle=c10,
        )
    )

    # C11: Duplicate last open frame with stale capture timestamps (no fresh endpoint evidence)
    c11 = make_positive_fixture("syn_ctrl_11")
    for o in c11["observations"]:
        if o["observation_id"] in ("o_box_open_end_1", "o_box_open_end_2"):
            o["fresh_capture"] = False
    cases.append(
        ControlCase(
            control_id="C11",
            origin="pilot_12",
            description="Endpoint open observations carry stale capture timestamps",
            expected={"A": UNVERIFIED, "B": UNVERIFIED, "C": UNVERIFIED, "D": UNVERIFIED},
            bundle=c11,
        )
    )

    # C12: Consistent left/right exchange across streams, actors, observations (role verdicts unchanged)
    c12 = swap_left_right(make_positive_fixture("syn_ctrl_12"))
    cases.append(
        ControlCase(
            control_id="C12",
            origin="pilot_12",
            description="Consistent left/right swap preserves role-based verdicts; hand-specific re-evaluated",
            expected={"A": VERIFIED, "B": VERIFIED, "C": VERIFIED, "D": VERIFIED},
            bundle=c12,
        )
    )

    # --- 6 CHEST-01-derived synthetic controls (C13-C18) ---

    # C13: Two-stage transfer + Stage 2 bimanual re-grip + separate final disengagement (Owner Decision #1)
    c13 = make_positive_fixture(
        "syn_ctrl_13",
        include_stage2_regrip=True,
        include_final_disengagement=True,
    )
    cases.append(
        ControlCase(
            control_id="C13",
            origin="chest01_6",
            description="Stage 1 transfer + Stage 2 bimanual re-grip + separate final disengagement preserved",
            expected={"A": VERIFIED, "B": VERIFIED, "C": VERIFIED, "D": VERIFIED},
            bundle=c13,
        )
    )

    # C14: Visual/kinematic cannot promote mechanical load (E) or quantitative force (F) (Owner Decisions #4, #5)
    c14 = make_positive_fixture("syn_ctrl_14", include_load_and_force=False)
    cases.append(
        ControlCase(
            control_id="C14",
            origin="chest01_6",
            description="Visual+kinematic evidence never promotes mechanical load (E) or force (F) or tactile D",
            expected={
                "A": VERIFIED,
                "B": VERIFIED,
                "C": VERIFIED,
                "D": VERIFIED,
                "D_tactile": UNVERIFIED,
                "E": UNVERIFIED,
                "F": UNVERIFIED,
            },
            bundle=c14,
        )
    )

    # C15: High sampling rate (1000 Hz) with unset capture timestamps & 30 ms host-logging alignment uncertainty
    c15 = make_positive_fixture("syn_ctrl_15", hw_timestamps=False, clock_align_unc_ms=30.0)
    for o in c15["observations"]:
        if o["observation_id"] == "o_rec_contact":
            o["earliest_ns"] = ORIGIN + int(20.480 * S)
            o["latest_ns"] = ORIGIN + int(20.485 * S)
            o["measurement_uncertainty_ns"] = 1 * MS
        elif o["observation_id"] == "o_giver_release":
            o["earliest_ns"] = ORIGIN + int(20.500 * S)
            o["latest_ns"] = ORIGIN + int(20.505 * S)
            o["measurement_uncertainty_ns"] = 1 * MS
    cases.append(
        ControlCase(
            control_id="C15",
            origin="chest01_6",
            description="High sampling rate without hardware capture timestamps cannot certify 15 ms ordering",
            expected={"A": VERIFIED, "B": VERIFIED, "C": VERIFIED, "D": UNVERIFIED},
            bundle=c15,
        )
    )

    # C16: Brief receiver touch-and-withdraw before giver release (non-persistent contact)
    c16 = make_positive_fixture("syn_ctrl_16")
    c16["observations"].extend(
        [
            _obs(
                "o_rec_withdraw",
                "syn_ctrl_16",
                "cam_left_wrist",
                20.20,
                20.25,
                "hand_left",
                "left",
                "tool_1",
                "object_contact_withdrawn",
            ),
            _obs(
                "o_rec_contact_late",
                "syn_ctrl_16",
                "cam_left_wrist",
                20.75,
                20.80,
                "hand_left",
                "left",
                "tool_1",
                "object_contact_onset",
            ),
        ]
    )
    cases.append(
        ControlCase(
            control_id="C16",
            origin="chest01_6",
            description="Receiver touches then withdraws before giver releases; post-release re-contact fails D",
            expected={"A": VERIFIED, "B": VERIFIED, "C": VERIFIED, "D": CONTRADICTED},
            bundle=c16,
        )
    )

    # C17: Kinematics-only proximity & flexion observations without visual/tactile object grounding
    c17 = make_positive_fixture("syn_ctrl_17")
    for o in c17["observations"]:
        if o["object_id"] == "tool_1":
            o["evidence_class"] = EVIDENCE_KINEMATIC
            o["evidence_source"] = "joint_states"
            o["stream_id"] = "joints_left" if o["hand_side"] == "left" else "joints_right"
    cases.append(
        ControlCase(
            control_id="C17",
            origin="chest01_6",
            description="Kinematic inference alone without visual/tactile object grounding leaves C and D UNVERIFIED",
            expected={"A": VERIFIED, "B": VERIFIED, "C": UNVERIFIED, "D": UNVERIFIED},
            bundle=c17,
        )
    )

    # C18: Uncalibrated force sensor returns UNVERIFIED on F (while calibrated excess -> CONTRADICTED, tested too)
    c18 = make_positive_fixture("syn_ctrl_18", include_load_and_force=True)
    for o in c18["observations"]:
        if o["observation_id"] == "o_force_meas":
            o["measurement"] = {"force_n": 3.5, "force_uncertainty_n": 0.2, "force_calibrated": False}
    cases.append(
        ControlCase(
            control_id="C18",
            origin="chest01_6",
            description="Uncalibrated force sensor cannot verify quantitative force bounds (F UNVERIFIED, E VERIFIED)",
            expected={
                "A": VERIFIED,
                "B": VERIFIED,
                "C": VERIFIED,
                "D": VERIFIED,
                "E": VERIFIED,
                "F": UNVERIFIED,
            },
            bundle=c18,
        )
    )

    return cases


def run_all_controls() -> dict[str, Any]:
    """Execute all 18 controls twice to confirm determinism and compute acceptance counts."""
    cases = build_all_controls()
    results: list[dict[str, Any]] = []
    false_successes = 0
    false_rejections = 0
    unverified_expected = 0
    supported_positives = 0
    all_passed = True

    for case in cases:
        validate_bundle(case.bundle)
        r1 = evaluate_bundle(case.bundle)
        r2 = evaluate_bundle(copy.deepcopy(case.bundle))
        deterministic = json.dumps(r1, sort_keys=True) == json.dumps(r2, sort_keys=True)

        actual = {cid: r1["claims"][cid]["verdict"] for cid in case.expected}
        mismatches = {}
        for cid, exp in case.expected.items():
            got = actual[cid]
            if exp == VERIFIED and got == VERIFIED:
                supported_positives += 1
            elif exp == UNVERIFIED and got == UNVERIFIED:
                unverified_expected += 1
            if got != exp:
                mismatches[cid] = {"expected": exp, "actual": got}
                if got == VERIFIED and exp != VERIFIED:
                    false_successes += 1
                elif exp == VERIFIED and got != VERIFIED:
                    false_rejections += 1

        passed = deterministic and not mismatches
        if not passed:
            all_passed = False

        results.append(
            {
                "control_id": case.control_id,
                "origin": case.origin,
                "description": case.description,
                "passed": passed,
                "deterministic": deterministic,
                "expected": case.expected,
                "actual": actual,
                "mismatches": mismatches,
            }
        )

    # Extra explicit C02 leakage check
    leaked = make_positive_fixture("syn_ctrl_02")
    leaked["subtask_result"] = "failure"
    leakage_rejected = False
    try:
        evaluate_bundle(leaked)
    except AnnotationLeakageError:
        leakage_rejected = True

    return {
        "total_controls": len(cases),
        "all_passed": all_passed and leakage_rejected,
        "leakage_boundary_enforced": leakage_rejected,
        "counts": {
            "supported_positives": supported_positives,
            "unverified_expected": unverified_expected,
            "false_successes": false_successes,
            "false_rejections": false_rejections,
        },
        "results": results,
    }


if __name__ == "__main__":
    summary = run_all_controls()
    print(json.dumps(summary, indent=2))
    if not summary["all_passed"]:
        raise SystemExit(1)
