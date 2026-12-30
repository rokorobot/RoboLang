"""Observation-only verification for the dimOS Unitree G1 backend (decision 0061 Y5, H40).

Every predicate (`robot_ready`, `robot_at`) is decided exclusively from onboard sensors:
- `/g1/imu` orientation quaternion (upright check and heading hold);
- `/g1/joints` freshness;
- `/color_image` + `/camera_info` ArUco `DICT_4X4_50` detections with `solvePnP`.

Simulator ground-truth odometry (`/odom`, `body_poses`) is never accepted here. Unknown or stale
observations always fail closed (`"unknown"` -> `S302`/`S517`).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Sequence

import numpy as np

from . import S302_GOAL_UNVERIFIED, S516_ROBOT_FELL, S517_LOCALIZATION_LOST

DEFAULT_MARKER_LEN_M = 0.288  # 0.36 m plate with 32 px quiet border on 256 px inner ArUco square
DEFAULT_MAX_TILT_DEG = 15.0
DEFAULT_FALL_TILT_DEG = 40.0
DEFAULT_MAX_SENSOR_AGE_S = 0.5
DEFAULT_MAX_FRAME_AGE_S = 3.0


@dataclass(frozen=True)
class StationSpec:
    """Expected visual observation for a named station (marker ID and pelvis/camera acceptance window)."""

    name: str
    marker_id: int
    min_range_m: float = 1.10
    max_range_m: float = 1.70
    max_lateral_m: float = 0.30
    min_agreeing_frames: int = 3
    min_agreeing_ratio: float = 0.75
    # Test-oracle target coordinate (x, y) in world frame, strictly for oracle comparison, never used in verdicts.
    oracle_xy: tuple[float, float] = (2.0, 0.0)


@dataclass(frozen=True)
class MarkerDetection:
    """One ArUco marker pose estimated by solvePnP in the OpenCV camera frame (x right, y down, z forward)."""

    marker_id: int
    x_cam_m: float
    y_cam_m: float
    z_cam_m: float
    range_m: float
    age_s: float


@dataclass(frozen=True)
class ReadyVerdict:
    """Verdict for `robot_ready r` from `/g1/imu` and `/g1/joints`."""

    value: str  # "true" | "false" | "unknown"
    failure_code: str | None
    tilt_deg: float
    imu_age_s: float
    joints_age_s: float
    reason: str


@dataclass(frozen=True)
class StationVerdict:
    """Verdict for `robot_at r L` from fresh head-camera frames and `robot_ready`."""

    value: str  # "true" | "unknown"
    failure_code: str | None
    frames_checked: int
    agreeing_detections: int
    median_range_m: float | None
    median_lateral_m: float | None
    reason: str


def quat_tilt_deg(w: float, x: float, y: float, z: float) -> float:
    """Tilt angle (degrees) between body +Z and world +Z from unit quaternion (w, x, y, z)."""
    cos_t = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
    return math.degrees(math.acos(cos_t))


def quat_yaw_rad(w: float, x: float, y: float, z: float) -> float:
    """Yaw angle (radians) around world +Z from unit quaternion (w, x, y, z)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def detect_aruco_marker(
    img: np.ndarray,
    camera_matrix: np.ndarray,
    *,
    target_id: int,
    marker_len_m: float = DEFAULT_MARKER_LEN_M,
    age_s: float = 0.0,
) -> tuple[MarkerDetection | None, Any, Any]:
    """Detect `target_id` (ArUco DICT_4X4_50) and solve 3D pose in camera frame. Imports cv2 lazily."""
    import cv2

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())
    gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY) if img.ndim == 3 else img
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return None, corners, ids
    dist = np.zeros(5, dtype=np.float64)
    half = marker_len_m / 2.0
    obj_pts = np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float64,
    )
    for corner, mid in zip(corners, ids.flatten()):
        if int(mid) == target_id:
            ok, _rvec, tvec = cv2.solvePnP(obj_pts, corner[0].astype(np.float64), camera_matrix, dist)
            if ok:
                xc, yc, zc = float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])
                det = MarkerDetection(
                    marker_id=target_id,
                    x_cam_m=xc,
                    y_cam_m=yc,
                    z_cam_m=zc,
                    range_m=float(np.linalg.norm(tvec)),
                    age_s=age_s,
                )
                return det, corners, ids
    return None, corners, ids


def evaluate_robot_ready(
    *,
    imu_age_s: float,
    joints_age_s: float,
    tilt_deg: float,
    max_sensor_age_s: float = DEFAULT_MAX_SENSOR_AGE_S,
    max_tilt_deg: float = DEFAULT_MAX_TILT_DEG,
    fall_tilt_deg: float = DEFAULT_FALL_TILT_DEG,
) -> ReadyVerdict:
    """Evaluate `robot_ready r` strictly from IMU and joint freshness plus upright posture."""
    if not math.isfinite(imu_age_s) or imu_age_s > max_sensor_age_s:
        return ReadyVerdict(
            value="unknown",
            failure_code=S302_GOAL_UNVERIFIED,
            tilt_deg=tilt_deg,
            imu_age_s=imu_age_s,
            joints_age_s=joints_age_s,
            reason=f"stale IMU reading (age {imu_age_s:.3f}s > {max_sensor_age_s}s)",
        )
    if not math.isfinite(joints_age_s) or joints_age_s > max_sensor_age_s:
        return ReadyVerdict(
            value="unknown",
            failure_code=S302_GOAL_UNVERIFIED,
            tilt_deg=tilt_deg,
            imu_age_s=imu_age_s,
            joints_age_s=joints_age_s,
            reason=f"stale joint reading (age {joints_age_s:.3f}s > {max_sensor_age_s}s)",
        )
    if not math.isfinite(tilt_deg) or tilt_deg >= fall_tilt_deg:
        return ReadyVerdict(
            value="false",
            failure_code=S516_ROBOT_FELL,
            tilt_deg=tilt_deg,
            imu_age_s=imu_age_s,
            joints_age_s=joints_age_s,
            reason=f"robot fell or lost balance (IMU tilt {tilt_deg:.2f} deg >= {fall_tilt_deg} deg)",
        )
    if tilt_deg > max_tilt_deg:
        return ReadyVerdict(
            value="false",
            failure_code=S302_GOAL_UNVERIFIED,
            tilt_deg=tilt_deg,
            imu_age_s=imu_age_s,
            joints_age_s=joints_age_s,
            reason=f"robot not upright (IMU tilt {tilt_deg:.2f} deg > {max_tilt_deg} deg)",
        )
    return ReadyVerdict(
        value="true",
        failure_code=None,
        tilt_deg=tilt_deg,
        imu_age_s=imu_age_s,
        joints_age_s=joints_age_s,
        reason="fresh IMU and joints, robot upright",
    )


def evaluate_robot_at(
    detections: Sequence[MarkerDetection],
    *,
    frames_checked: int,
    station: StationSpec,
    ready: ReadyVerdict,
    max_frame_age_s: float = DEFAULT_MAX_FRAME_AGE_S,
) -> StationVerdict:
    """Evaluate `robot_at r L` from agreeing fresh head-camera marker detections. Fails closed on unknown."""
    if ready.value != "true":
        return StationVerdict(
            value="unknown",
            failure_code=ready.failure_code or S302_GOAL_UNVERIFIED,
            frames_checked=frames_checked,
            agreeing_detections=0,
            median_range_m=None,
            median_lateral_m=None,
            reason=f"robot not ready: {ready.reason}",
        )
    if frames_checked <= 0:
        return StationVerdict(
            value="unknown",
            failure_code=S517_LOCALIZATION_LOST,
            frames_checked=0,
            agreeing_detections=0,
            median_range_m=None,
            median_lateral_m=None,
            reason=f"no head-camera frames observed for station {station.name!r}",
        )

    agreeing = [
        d
        for d in detections
        if d.marker_id == station.marker_id
        and 0.0 <= d.age_s <= max_frame_age_s
        and station.min_range_m <= d.range_m <= station.max_range_m
        and abs(d.x_cam_m) <= station.max_lateral_m
    ]
    ratio = len(agreeing) / frames_checked
    med_range = round(float(np.median([d.range_m for d in agreeing])), 4) if agreeing else None
    med_lat = round(float(np.median([d.x_cam_m for d in agreeing])), 4) if agreeing else None

    if len(agreeing) >= station.min_agreeing_frames and ratio >= station.min_agreeing_ratio:
        return StationVerdict(
            value="true",
            failure_code=None,
            frames_checked=frames_checked,
            agreeing_detections=len(agreeing),
            median_range_m=med_range,
            median_lateral_m=med_lat,
            reason=(
                f"station {station.name!r} marker {station.marker_id} verified "
                f"({len(agreeing)}/{frames_checked} frames, median range {med_range} m)"
            ),
        )

    return StationVerdict(
        value="unknown",
        failure_code=S517_LOCALIZATION_LOST,
        frames_checked=frames_checked,
        agreeing_detections=len(agreeing),
        median_range_m=med_range,
        median_lateral_m=med_lat,
        reason=(
            f"station {station.name!r} marker {station.marker_id} not verified "
            f"({len(agreeing)}/{frames_checked} agreeing frames; "
            f"fail-closed {S302_GOAL_UNVERIFIED}/{S517_LOCALIZATION_LOST})"
        ),
    )


__all__ = [
    "DEFAULT_FALL_TILT_DEG",
    "DEFAULT_MARKER_LEN_M",
    "DEFAULT_MAX_FRAME_AGE_S",
    "DEFAULT_MAX_SENSOR_AGE_S",
    "DEFAULT_MAX_TILT_DEG",
    "MarkerDetection",
    "ReadyVerdict",
    "StationSpec",
    "StationVerdict",
    "detect_aruco_marker",
    "evaluate_robot_at",
    "evaluate_robot_ready",
    "quat_tilt_deg",
    "quat_yaw_rad",
]
