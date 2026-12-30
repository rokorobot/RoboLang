"""Offline tests for observation-only predicates and fail-closed verdicts (decision 0061 Y5)."""

from __future__ import annotations

import math

import pytest

from robolang_dimos import S302_GOAL_UNVERIFIED, S516_ROBOT_FELL, S517_LOCALIZATION_LOST
from robolang_dimos.observe import (
    MarkerDetection,
    StationSpec,
    evaluate_robot_at,
    evaluate_robot_ready,
    quat_tilt_deg,
    quat_yaw_rad,
)


def test_quaternion_helpers():
    assert quat_tilt_deg(1.0, 0.0, 0.0, 0.0) == pytest.approx(0.0, abs=1e-6)
    # 90 deg rotation around X -> tilt 90 deg
    s = math.sqrt(0.5)
    assert quat_tilt_deg(s, s, 0.0, 0.0) == pytest.approx(90.0, abs=1e-4)
    # 90 deg rotation around Z -> yaw +pi/2, tilt 0
    assert quat_tilt_deg(s, 0.0, 0.0, s) == pytest.approx(0.0, abs=1e-6)
    assert quat_yaw_rad(s, 0.0, 0.0, s) == pytest.approx(math.pi / 2, abs=1e-6)


def test_robot_ready_fresh_stale_and_fallen():
    ok = evaluate_robot_ready(imu_age_s=0.05, joints_age_s=0.05, tilt_deg=1.4)
    assert ok.value == "true" and ok.failure_code is None

    stale = evaluate_robot_ready(imu_age_s=1.2, joints_age_s=0.05, tilt_deg=1.0)
    assert stale.value == "unknown" and stale.failure_code == S302_GOAL_UNVERIFIED

    fallen = evaluate_robot_ready(imu_age_s=0.02, joints_age_s=0.02, tilt_deg=85.0)
    assert fallen.value == "false" and fallen.failure_code == S516_ROBOT_FELL


def test_robot_at_passes_and_fails_closed():
    station = StationSpec(name="home", marker_id=7)
    ready = evaluate_robot_ready(imu_age_s=0.02, joints_age_s=0.02, tilt_deg=1.2)

    good = [MarkerDetection(7, 0.04, 0.1, 1.43, 1.44, age_s=0.2) for _ in range(4)]
    v_ok = evaluate_robot_at(good, frames_checked=4, station=station, ready=ready)
    assert v_ok.value == "true" and v_ok.failure_code is None
    assert v_ok.agreeing_detections == 4

    # Occluded marker -> 0 detections -> fail closed S517
    v_occ = evaluate_robot_at([], frames_checked=4, station=station, ready=ready)
    assert v_occ.value == "unknown" and v_occ.failure_code == S517_LOCALIZATION_LOST

    # Out-of-range marker (stopped too far away) -> fail closed
    too_far = [MarkerDetection(7, 0.0, 0.1, 2.2, 2.21, age_s=0.2) for _ in range(4)]
    v_far = evaluate_robot_at(too_far, frames_checked=4, station=station, ready=ready)
    assert v_far.value == "unknown" and v_far.failure_code == S517_LOCALIZATION_LOST

    # Stale frames -> fail closed
    stale = [MarkerDetection(7, 0.0, 0.1, 1.4, 1.41, age_s=5.0) for _ in range(4)]
    v_stale = evaluate_robot_at(stale, frames_checked=4, station=station, ready=ready)
    assert v_stale.value == "unknown" and v_stale.failure_code == S517_LOCALIZATION_LOST
