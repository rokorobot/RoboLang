"""Decision 0047 delivery step 3 tests: OpenManipulator-X profile, B10 checks, servo faults,
G5 commissioning checker, and Section 7 bench-pilot tasks (simulation-only)."""
from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
ROS2_ROOT = ROOT / "backends" / "ros2"
PILOT_DIR = ROS2_ROOT / "bench_pilot"
for path in (ROS2_ROOT, PILOT_DIR):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import check_commissioning  # noqa: E402
from robolang import ir  # noqa: E402
from robolang_ros2 import observe, ros  # noqa: E402
from robolang_ros2.executor import SAFE_STATE, BackendFailure, BenchLimits, Site, execute  # noqa: E402
from robolang_ros2.profiles import OPEN_MANIPULATOR_X, UR5E, decode_dynamixel_errors  # noqa: E402
from robolang_ros2.site import read_site  # noqa: E402

SITE_FILE = PILOT_DIR / "open_manipulator_x_site.json"
DOWN_OMX = (0.0, 0.707107, 0.0, 0.707107)


class BenchFakeOps:
    """Fake ROS operations supporting velocity scaling and Dynamixel servo fault injection."""

    def __init__(self, snap=None, grasp_snap=None, fault_on_call: int | None = None):
        self.calls: list[tuple] = []
        self.time = 0
        self.velocity_scale: float | None = None
        self.snap = snap
        self.grasp_snap = grasp_snap if grasp_snap is not None else snap
        self._fault_on_call = fault_on_call
        self._motion_count = 0
        self._fault_active: str | None = None
        self._placed = False

    def set_velocity_scale(self, scale: float) -> None:
        self.velocity_scale = scale
        self.calls.append(("set_velocity_scale", scale))

    def check_servos(self) -> str | None:
        return self._fault_active

    def guard(self, model: str) -> None:
        self.calls.append(("guard", model))

    def now_ms(self) -> int:
        self.time += 10
        return self.time

    def move(self, pose: dict) -> None:
        self._motion_count += 1
        self.calls.append(("move", pose))
        if self._fault_on_call == self._motion_count:
            self._fault_active = "joint2: overload+overheating"

    def grip(self, closed: bool) -> None:
        self.calls.append(("grip", closed))

    def attach(self, model: str) -> None:
        self.calls.append(("attach", model))

    def detach(self, model: str) -> None:
        self._placed = True
        self.calls.append(("detach", model))

    def wait_ms(self, duration: int) -> None:
        self.calls.append(("wait_ms", duration))

    def hold(self) -> None:
        self.calls.append(("hold",))

    def confirm_stopped(self) -> dict:
        self.calls.append(("confirm",))
        return {"confirmed": True, "after_ms": 0, "max_motion_rad": 0.0, "samples": 6,
                "window_ms": 500, "tolerance_rad": 0.001}

    def versions(self) -> dict[str, str]:
        return {"ros": "lyrical", "ros-lyrical-open-manipulator-x-description": "4.0.0"}

    def observe(self, marker_ids: list[int], ready: bool = False) -> observe.Snapshot:
        in_grasp = bool(self.calls) and self.calls[-1][0] == "move" and not self._placed
        self.calls.append(("observe", tuple(marker_ids), ready))
        return self.grasp_snap if in_grasp else self.snap


def omx_snapshot(marker=(0.22, 0.1, 0.03), tool=(0.22, 0.1, 0.14), grip=0.01, ready=1.0, t=1500):
    markers = {} if marker is None else {
        11: observe.Reading("overhead", "aruco_fiducial", marker, None, 1.0, t - 100)
    }
    ready_r = None if ready is None else observe.Reading(
        "controller_manager", "ros2_control_state", (ready,), None, 1.0, t
    )
    return observe.Snapshot(
        t,
        markers,
        observe.Reading("tf", "tf_end_effector_link", tool, DOWN_OMX, 1.0, t),
        observe.Reading("joint_states", "gripper_joint_state", (grip,), None, 1.0, t),
        ready_r,
    )


def _load_site_dict() -> dict:
    return json.loads(SITE_FILE.read_text(encoding="utf-8"))


# -------- Profile & site validation (B7, B10, E3, E5) --------


def test_open_manipulator_x_site_loads_cleanly():
    site = read_site(SITE_FILE)
    assert site.robot_profile == "open_manipulator_x"
    assert site.profile == OPEN_MANIPULATOR_X
    assert site.start_tolerance == 0.01
    assert site.bench_limits is not None
    assert site.bench_limits.max_speed_mps == 0.25


@pytest.mark.parametrize("edit", [
    lambda d: d.__setitem__("robot_profile", "kuka_iiwa"),
    lambda d: d.__setitem__("robot_profile", "ur5e"),  # ur5e is not bench_eligible for bench_limits
    lambda d: d.__setitem__("physical_mode", True),
    lambda d: d["bench_limits"].__setitem__("max_speed_mps", 0.30),  # > 0.25 m/s (E3)
    lambda d: d["bench_limits"].__setitem__("max_speed_mps", 0.0),
    lambda d: d["bench_limits"]["workspace"].__setitem__("max", [0.40, 0.40, 0.40]),  # hypot=0.566 > 0.50 (E5)
    lambda d: d["poses"]["place_pad"].__setitem__("position", [0.36, 0.1, 0.14]),  # outside workspace
    lambda d: d["grasps"]["foam_block"].__setitem__("position", [0.22, -0.1, 0.36]),  # approach +0.06 > 0.40
    lambda d: d["regions"]["place_pad"].__setitem__("max", [0.36, 0.16, 0.1]),  # region outside workspace
])
def test_bench_site_rejects_limit_and_envelope_breaches(tmp_path, edit):
    data = _load_site_dict()
    edit(data)
    path = tmp_path / "bad_site.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(BackendFailure) as exc:
        read_site(path)
    assert exc.value.code == "S507"


# -------- B10 pre-motion speed, workspace & unsupported limit checks --------


def test_b10_accepts_and_scales_linear_speed_within_bench_limit():
    site = read_site(SITE_FILE)
    task = ir.compile_source((PILOT_DIR / "move_to_pick.rob").read_text(encoding="utf-8")).ir.tasks[0]
    snap = omx_snapshot(tool=(0.22, -0.1, 0.14))
    ops = BenchFakeOps(snap=snap)
    record = execute(task, {"r": "omx1", "dst": "pick_pad"}, site, ops)
    assert record["state"] == "SUCCEEDED"
    assert record["backend"]["robot_profile"] == "open_manipulator_x"
    assert record["backend"]["velocity_scale"] == 0.8
    assert ops.velocity_scale == pytest.approx(0.8)


def test_b10_accepts_half_bench_speed_and_scales_to_0_5():
    site = read_site(SITE_FILE)
    src = """robolang 1.3;
    task half_speed(robot r, location dst) {
        @safety max_speed 0.125 m/s;
        goal { robot_at r dst; }
        plan { move r to dst; }
    }"""
    task = ir.compile_source(src).ir.tasks[0]
    ops = BenchFakeOps(snap=omx_snapshot(tool=(0.22, -0.1, 0.14)))
    record = execute(task, {"r": "omx1", "dst": "pick_pad"}, site, ops)
    assert record["state"] == "SUCCEEDED"
    assert record["backend"]["velocity_scale"] == 0.5


def test_b10_refuses_speed_above_measured_bench_top_speed_before_motion():
    site = read_site(SITE_FILE)
    src = """robolang 1.3;
    task too_fast(robot r, location dst) {
        @safety max_speed 0.30 m/s;
        goal { robot_at r dst; }
        plan { move r to dst; }
    }"""
    task = ir.compile_source(src).ir.tasks[0]
    ops = BenchFakeOps(snap=omx_snapshot())
    record = execute(task, {"r": "omx1", "dst": "pick_pad"}, site, ops)
    assert record["state"] == "FAILED"
    assert record["failure"]["code"] == "S508"
    assert record["failure"]["step"] is None
    assert not any(call[0] == "move" for call in ops.calls)


def test_b10_refuses_angular_speed_and_region_limits_before_motion():
    site = read_site(SITE_FILE)
    cases = [
        (
            """robolang 1.3;
            task t(robot r, location dst) {
                @safety max_speed 0.5 rad/s;
                goal { robot_at r dst; }
                plan { move r to dst; }
            }""",
            {"r": "omx1", "dst": "pick_pad"},
        ),
        (
            """robolang 1.7;
            task t(robot r, location dst, region keepout) {
                @safety no_go_region keepout;
                goal { robot_at r dst; }
                plan { move r to dst; }
            }""",
            {"r": "omx1", "dst": "pick_pad", "keepout": "pick_pad"},
        ),
    ]
    for src, bindings in cases:
        task = ir.compile_source(src).ir.tasks[0]
        ops = BenchFakeOps(snap=omx_snapshot())
        record = execute(task, bindings, site, ops)
        assert record["state"] == "FAILED"
        assert record["failure"]["code"] == "S508"
        assert not any(call[0] == "move" for call in ops.calls)


def test_b10_refuses_out_of_workspace_pose_on_programmatic_site_before_motion():
    site = read_site(SITE_FILE)
    tight = BenchLimits(0.25, {"frame": "base_link", "min": [-0.1, -0.1, 0.0], "max": [0.1, 0.1, 0.3]})
    narrow_site = Site(**{**site.__dict__, "bench_limits": tight})
    task = ir.compile_source((PILOT_DIR / "move_to_pick.rob").read_text(encoding="utf-8")).ir.tasks[0]
    ops = BenchFakeOps(snap=omx_snapshot())
    record = execute(task, {"r": "omx1", "dst": "pick_pad"}, narrow_site, ops)
    assert record["state"] == "FAILED"
    assert record["failure"]["code"] == "S508"
    assert not any(call[0] == "move" for call in ops.calls)


# -------- B10 Dynamixel servo errors & 0038 P7 safe-state stop --------


def test_dynamixel_error_decoding():
    assert decode_dynamixel_errors(0x00) == ()
    assert decode_dynamixel_errors(0x20) == ("overload",)
    assert decode_dynamixel_errors(0x05) == ("input_voltage", "overheating")
    assert ros.servo_fault_from_status({"joint1": 0, "joint2": 0x24}) == "joint2: overheating+overload"
    assert ros.servo_fault_from_status({"joint1": 0, "joint2": 0}) is None


def test_b10_servo_fault_fails_step_and_holds_without_touching_gripper():
    site = read_site(SITE_FILE)
    task = ir.compile_source((PILOT_DIR / "pick_place_foam_block.rob").read_text(encoding="utf-8")).ir.tasks[0]
    ops = BenchFakeOps(snap=omx_snapshot(), fault_on_call=1)
    record = execute(
        task,
        {"r": "omx1", "blk": "foam_block", "src": "pick_pad", "dst": "place_pad"},
        site,
        ops,
    )
    assert record["state"] == "FAILED"
    assert record["failure"]["code"] == "S503"
    assert "overload" in record["failure"]["message"]
    assert record["stop"]["reason"] == "step_failed"
    assert record["stop"]["safe_state"] == SAFE_STATE
    assert record["stop"]["hold"] == "sent"
    assert record["stop"]["confirmation"]["confirmed"] is True
    assert not any(call[0] == "grip" for call in ops.calls)


# -------- Section 7 acceptance tasks & OpenManipulator-X observations --------


def test_section7_pick_place_foam_block_succeeds_and_missing_block_fails_s506():
    site = read_site(SITE_FILE)
    task = ir.compile_source((PILOT_DIR / "pick_place_foam_block.rob").read_text(encoding="utf-8")).ir.tasks[0]
    bindings = {"r": "omx1", "blk": "foam_block", "src": "pick_pad", "dst": "place_pad"}

    # Task 2: foam block observed under gripper at pick_pad -> SUCCEEDED at place_pad
    grasp_snap = omx_snapshot(marker=(0.22, -0.1, 0.03), tool=(0.22, -0.1, 0.08), grip=0.01)
    goal_snap = omx_snapshot(marker=(0.22, 0.1, 0.03), tool=(0.22, 0.1, 0.14), grip=0.01)
    ops_ok = BenchFakeOps(snap=goal_snap, grasp_snap=grasp_snap)
    rec_ok = execute(task, bindings, site, ops_ok)
    assert rec_ok["state"] == "SUCCEEDED"
    assert rec_ok["core_outcome"]["outcome"]["status"] == "succeeded"

    # Task 3: same .rob file unchanged, foam block absent -> fails S506 before gripper closes!
    missing_snap = omx_snapshot(marker=None, tool=(0.22, -0.1, 0.08), grip=0.01)
    ops_miss = BenchFakeOps(snap=goal_snap, grasp_snap=missing_snap)
    rec_miss = execute(task, bindings, site, ops_miss)
    assert rec_miss["state"] == "FAILED"
    assert rec_miss["failure"]["code"] == "S506"
    assert not any(call[0] == "grip" for call in ops_miss.calls)
    assert rec_miss["stop"]["hold"] == "sent"


def test_open_manipulator_x_prismatic_gripper_holding_observation():
    site = read_site(SITE_FILE)
    cond = ir.Holding("r", "blk")
    policy = observe.Policy.of(
        ir.compile_source((PILOT_DIR / "pick_place_foam_block.rob").read_text(encoding="utf-8")).ir.tasks[0]
    )
    bound = {"r": "omx1", "blk": "foam_block"}

    closed_snap = omx_snapshot(marker=(0.22, 0.0, 0.08), tool=(0.22, 0.0, 0.14), grip=-0.01)
    open_snap = omx_snapshot(marker=(0.22, 0.0, 0.08), tool=(0.22, 0.0, 0.14), grip=0.01)
    assert observe.evaluate(cond, bound, site, closed_snap, policy) == "true"
    assert observe.evaluate(cond, bound, site, open_snap, policy) == "false"


def test_robot_ready_from_supports_open_manipulator_x_controllers():
    urdf = '<robot name="open_manipulator_x"><ros2_control name="OMXSystem"/></robot>'
    hw = "Hardware Component 1\n  name: OMXSystem\n  state: id=3 label=active\n"
    ctrls = (
        "joint_state_broadcaster [joint_state_broadcaster/JointStateBroadcaster] active\n"
        "arm_controller [joint_trajectory_controller/JointTrajectoryController] active\n"
        "gripper_controller [joint_trajectory_controller/JointTrajectoryController] active\n"
    )
    assert ros.robot_ready_from(hw, ctrls, urdf, "open_manipulator_x", OPEN_MANIPULATOR_X.ready_controllers) is True
    assert ros.robot_ready_from(hw, ctrls, urdf, "open_manipulator_x", UR5E.ready_controllers) is False


# -------- G5 / H03 offline commissioning checker --------


def test_commissioning_checker_passes_bench_site_and_catches_overlap(tmp_path):
    default_tasks = [
        (PILOT_DIR / "move_to_pick.rob", "bench_move", {"r": "omx1", "dst": "pick_pad"}),
        (
            PILOT_DIR / "pick_place_foam_block.rob",
            "bench_pick_place",
            {"r": "omx1", "blk": "foam_block", "src": "pick_pad", "dst": "place_pad"},
        ),
    ]
    report = check_commissioning.check_commissioning(SITE_FILE, default_tasks)
    assert report["ok"] is True
    assert len(report["cameras"]) == 2 and all(c["ok"] for c in report["cameras"])
    assert len(report["tasks"]) == 2

    # Overlapping regions fail G5 commissioning check
    bad = copy.deepcopy(_load_site_dict())
    bad["regions"]["place_pad"] = copy.deepcopy(bad["regions"]["pick_pad"])
    bad_path = tmp_path / "overlap.json"
    bad_path.write_text(json.dumps(bad), encoding="utf-8")
    bad_report = check_commissioning.check_commissioning(bad_path, default_tasks)
    assert bad_report["ok"] is False
    assert any("overlap" in err for err in bad_report["errors"])
