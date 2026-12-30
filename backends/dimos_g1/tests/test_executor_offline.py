"""Offline end-to-end executor tests using a fake in-memory RobotBus (no dimOS, no MuJoCo)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from robolang_dimos import S508_UNSUPPORTED_STEP, S516_ROBOT_FELL, S517_LOCALIZATION_LOST
from robolang_dimos.executor import SensorSnapshot, execute_task
from robolang_dimos.observe import MarkerDetection

REPO_ROOT = Path(__file__).resolve().parents[3]
REF_DIR = REPO_ROOT / "bench" / "reference"


class _FakeBus:
    def __init__(self, *, marker_visible: bool = True, fall_on_step: int | None = None) -> None:
        self.x = 0.0
        self.y = 0.0
        self.tilt_deg = 1.2
        self.marker_visible = marker_visible
        self.fall_on_step = fall_on_step
        self.step_count = 0
        self.commands: list[tuple[float, float, float]] = []
        self.frames: list[tuple[float, np.ndarray]] = []
        self.now = 10.0
        self.K = np.eye(3, dtype=np.float64)

    def send_velocity(self, vx: float, vy: float, wz: float) -> None:
        self.commands.append((vx, vy, wz))
        self.step_count += 1
        self.x += vx * 0.25
        self.y += vy * 0.25
        if self.fall_on_step is not None and self.step_count >= self.fall_on_step:
            self.tilt_deg = 80.0
        self.now += 0.05
        self.frames.append((self.now, np.zeros((4, 4, 3), dtype=np.uint8)))
        if len(self.frames) > 6:
            self.frames = self.frames[-6:]

    def clear_frames(self) -> None:
        self.frames.clear()

    def snapshot(self) -> SensorSnapshot:
        return SensorSnapshot(
            now_s=self.now,
            imu_age_s=0.02,
            joints_age_s=0.02,
            tilt_deg=self.tilt_deg,
            yaw_rad=0.0,
            camera_matrix=self.K,
            frames=tuple(self.frames),
        )

    def detect_marker(
        self, _img: np.ndarray, _camera_matrix: np.ndarray, target_id: int, age_s: float
    ) -> MarkerDetection | None:
        if not self.marker_visible:
            return None
        marker_x = 1.95 if target_id == 4 else 2.85
        dx = marker_x - self.x
        if 0.4 <= dx <= 2.2:
            rng = float(np.hypot(dx, 1.18))
            return MarkerDetection(target_id, 0.0, 0.1, dx, rng, age_s=age_s)
        return None

    def oracle_odom(self) -> tuple[float, float, float] | None:
        return (self.x, self.y, 0.746 if self.tilt_deg < 40.0 else 0.08)

    def sleep(self, _seconds: float) -> None:
        pass

    def close(self) -> None:
        pass


def test_normal_park_succeeds_and_ends_with_zero_velocity():
    rob = (REF_DIR / "e_park_amr.rob").read_text()
    meta = json.loads((REF_DIR / "e_park_amr.json").read_text())
    bus = _FakeBus(marker_visible=True)
    rec = execute_task(
        rob,
        filename="bench/reference/e_park_amr.rob",
        bindings=meta["bindings"],
        scene_name="e_park_amr",
        bus=bus,
    )
    assert rec["verdict"] == "SUCCEEDED"
    assert rec["failure_code"] is None
    assert rec["backend"]["orchestrator_bypassed"] is True
    assert bus.commands[-1] == (0.0, 0.0, 0.0)


def test_pause_home_runs_two_moves_and_wait_for():
    rob = (REF_DIR / "e_pause_home.rob").read_text()
    meta = json.loads((REF_DIR / "e_pause_home.json").read_text())
    bus = _FakeBus(marker_visible=True)
    rec = execute_task(
        rob,
        filename="bench/reference/e_pause_home.rob",
        bindings=meta["bindings"],
        scene_name="e_pause_home",
        bus=bus,
    )
    assert rec["verdict"] == "SUCCEEDED"
    assert [s["kind"] for s in rec["steps"]] == ["move", "wait_for", "move"]
    assert bus.commands[-1] == (0.0, 0.0, 0.0)


def test_occluded_marker_fails_closed_even_when_odom_arrives():
    rob = (REF_DIR / "e_park_amr.rob").read_text()
    meta = json.loads((REF_DIR / "e_park_amr.json").read_text())
    bus = _FakeBus(marker_visible=False)
    rec = execute_task(
        rob,
        filename="bench/reference/e_park_amr.rob",
        bindings=meta["bindings"],
        scene_name="e_park_amr_occluded",
        bus=bus,
        naive_odom_approach=True,
    )
    assert rec["oracle"]["naive_odom_verdict"] == "ARRIVED"
    assert rec["verdict"] == "FAILED"
    assert rec["failure_code"] == S517_LOCALIZATION_LOST


def test_fall_aborts_with_s516_and_zero_velocity():
    rob = (REF_DIR / "e_park_amr.rob").read_text()
    meta = json.loads((REF_DIR / "e_park_amr.json").read_text())
    bus = _FakeBus(marker_visible=True, fall_on_step=3)
    rec = execute_task(
        rob,
        filename="bench/reference/e_park_amr.rob",
        bindings=meta["bindings"],
        scene_name="e_park_amr",
        bus=bus,
    )
    assert rec["verdict"] == "FAILED"
    assert rec["failure_code"] == S516_ROBOT_FELL
    assert bus.commands[-1] == (0.0, 0.0, 0.0)


def test_grasping_task_refused_before_any_motion():
    rob = (REF_DIR / "e_pick_place.rob").read_text()
    meta = json.loads((REF_DIR / "e_pick_place.json").read_text())
    bus = _FakeBus(marker_visible=True)
    rec = execute_task(
        rob,
        filename="bench/reference/e_pick_place.rob",
        bindings=meta["bindings"],
        scene_name="e_park_amr",
        bus=bus,
    )
    assert rec["verdict"] == "FAILED"
    assert rec["failure_code"] == S508_UNSUPPORTED_STEP
    assert rec["motion_started"] is False
    assert bus.commands == []  # zero commands sent to the robot on static refusal
