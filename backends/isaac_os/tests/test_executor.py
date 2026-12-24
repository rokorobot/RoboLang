"""Refusals before any motion: `grasp` and `place` are S508 on `e_pick_place`, and no command is sent."""
from pathlib import Path

import pytest
from conftest import G1_SITES

from robolang import ir
from robolang_g1 import site as S
from robolang_g1.executor import BackendFailure
from robolang_isaac.executor import BACKEND_KIND, execute, mark, refuse
from robolang_isaac.robot import IsaacRobot

REFERENCE = Path(__file__).resolve().parents[3] / "bench" / "reference"
PICK_PLACE_SITE = S.load_site(G1_SITES / "pick_place.json")
PICK_PLACE_BIND = {"r": "robot_1", "box": "box_1", "src": "loc_a", "dst": "loc_b"}


def task(name):
    return ir.compile_source((REFERENCE / f"{name}.rob").read_text(), f"{name}.rob").ir.tasks[0]


class FakeOps:
    """Every operation the executor could use, recording it; the robot is the real class with a fake publisher."""

    def __init__(self):
        self.calls, self.pose, self.events, self.observations = [], [0.0, 0.0, 0.0], [], []
        self.identity, self.perc, self.t = {"stance_model": "supported"}, None, 0
        self.published = []
        r = self.robot = IsaacRobot.__new__(IsaacRobot)
        r.silenced, r.low_tick, r.commands_sent = False, 0, {"set_velocity": 0, "arm_sdk": 0, "hand": 0}
        r._init_walking(lambda *v: self.published.append(v))

    def __getattr__(self, name):  # anything else the executor calls is a recorded no-op returning an empty dict
        def call(*args, **kwargs):
            self.calls.append(name)
            if name in ("move", "grasp", "place", "wait_ms", "snapshot", "hold", "confirm_stopped"):
                raise AssertionError(f"{name} must not be reached")
            return {}

        return call

    def guard(self, model=None):
        self.calls.append("guard")

    def now_ms(self):
        return self.t

    def versions(self):
        return {"arch": "test"}

    def status(self):
        return {"sim_time": 0.0, "wall_elapsed": 0.0, "slow_windows": [], "stalls": 0, "worst_second_ratio": 1.0,
                "step_compute_ms": {"max": 1.0}, "gc": None, "camera": None}


def test_pick_place_is_refused_with_s508_before_any_command():
    ops = FakeOps()
    record = execute(task("e_pick_place"), PICK_PLACE_BIND, PICK_PLACE_SITE, ops)
    ops.robot.close()
    assert record["state"] == "FAILED"
    assert record["failure"]["code"] == "S508" and "grasp" in record["failure"]["message"]
    assert record["failure"]["step"] is None and record["steps"] == [] and record["stop"] is None
    assert ops.calls == ["guard"]  # the guard ran; then the refusal: no move, no snapshot, no hold
    assert ops.robot.commands_sent == {"set_velocity": 0, "arm_sdk": 0, "hand": 0}
    assert set(ops.published) <= {(0.0, 0.0, 0.0)}  # (the thread's zero velocity, never a command)
    assert record["backend"]["kind"] == BACKEND_KIND and record["backend"]["controller"]["kind"] == "external"


def test_the_g1_executor_alone_would_have_run_it():
    """The refusal is this backend's: the G1 rules accept the same task (so the test above shows the extra rule)."""
    from robolang_g1.executor import refuse as g1_refuse

    g1_refuse(task("e_pick_place"), PICK_PLACE_BIND, PICK_PLACE_SITE)
    with pytest.raises(BackendFailure) as caught:
        refuse(task("e_pick_place"), PICK_PLACE_BIND, PICK_PLACE_SITE)
    assert caught.value.code == "S508"


def test_a_place_alone_is_refused_too():
    source = """robolang 1.3;
task t(robot r, object box, location dst) {
    goal { object_at box dst; }
    plan { place r box at dst; }
}"""
    t = ir.compile_source(source, "t.rob").ir.task("t")
    with pytest.raises(BackendFailure, match="place") as caught:
        refuse(t, {"r": "robot_1", "box": "box_1", "dst": "loc_b"}, PICK_PLACE_SITE)
    assert caught.value.code == "S508"


def test_people_are_refused_with_s519_before_any_other_refusal():
    """RoboLang 2.9 (decision 0055 X7): a person reading is refused first, ahead of the S508 of a `place`."""
    source = ("robolang 2.9;\ntask t(robot r, object box, location dst, sensor lidar) {\n"
              "  goal { object_at box dst; }\n"
              "  plan { measure r person_distance using lidar as d; place r box at dst; }\n}\n")
    t = ir.compile_source(source, "t.rob").ir.task("t")
    with pytest.raises(BackendFailure, match="people") as caught:
        refuse(t, {"r": "robot_1", "box": "box_1", "dst": "loc_b", "lidar": "l1"}, PICK_PLACE_SITE)
    assert caught.value.code == "S519"


def test_a_walking_task_passes_the_refusals():
    source = ("robolang 1.3;\ntask t(robot r, location a) {\n  goal { robot_at r a; }\n"
              "  plan { move r to a; wait for 2 s; }\n}\n")
    t = ir.compile_source(source, "t.rob").ir.task("t")
    assert refuse(t, {"r": "robot_1", "a": "loc_a"}, PICK_PLACE_SITE)


def test_the_record_keeps_the_launchers_readiness_as_readiness():
    record = mark({"backend": {"kind": "unitree-g1-mujoco"}}, {"graph_compiled": True, "enabled": True})
    c = record["backend"]["controller"]
    assert record["backend"]["kind"] == BACKEND_KIND and c["name"] == "wbc_g1_ros2"
    assert c["readiness"]["graph_compiled"] is True and "not evidence" in c["readiness"]["note"]


def test_force_limits_are_refused_with_s520_before_any_other_refusal():
    """RoboLang 2.10 (decision 0056 F8): a force limit is refused first, ahead of the S508 of a `place`."""
    source = ("robolang 2.10;\ntask t(robot r, object box, location dst) {\n  @safety max_contact_force 20 N;\n"
              "  goal { object_at box dst; }\n"
              "  plan { place r box at dst; }\n}\n")
    t = ir.compile_source(source, "t.rob").ir.task("t")
    with pytest.raises(BackendFailure, match="force") as caught:
        refuse(t, {"r": "robot_1", "box": "box_1", "dst": "loc_b"}, PICK_PLACE_SITE)
    assert caught.value.code == "S520"


def test_interrupts_are_refused_with_s521_before_any_other_refusal():
    """RoboLang 2.11 (decision 0057 I10): an interrupt is refused first, ahead of S520 (force) and S508 (`place`)."""
    source = ("robolang 2.11;\ntask t(robot r, object box, location dst) {\n  @safety max_contact_force 20 N;\n"
              "  goal { object_at box dst; }\n"
              '  interrupt when message_received "ops" with "STOP" { fail "stopped"; }\n'
              "  plan { place r box at dst; }\n}\n")
    t = ir.compile_source(source, "t.rob").ir.task("t")
    with pytest.raises(BackendFailure, match="interrupt") as caught:
        refuse(t, {"r": "robot_1", "box": "box_1", "dst": "loc_b"}, PICK_PLACE_SITE)
    assert caught.value.code == "S521"


def test_charge_forecasts_are_refused_with_s522_before_any_other_refusal():
    """RoboLang 2.12 (decision 0058 P9): a forecast is refused first, ahead of S521 (an interrupt), S520 and S508."""
    source = ("robolang 2.12;\ntask t(robot r, object box, location dst) {\n  @safety max_contact_force 20 N;\n"
              "  goal { object_at box dst; }\n"
              '  interrupt when message_received "ops" with "STOP" { fail "stopped"; }\n'
              "  plan { measure r charge_needed to dst as need; place r box at dst; }\n}\n")
    t = ir.compile_source(source, "t.rob").ir.task("t")
    with pytest.raises(BackendFailure, match="forecast") as caught:
        refuse(t, {"r": "robot_1", "box": "box_1", "dst": "loc_b"}, PICK_PLACE_SITE)
    assert caught.value.code == "S522"


def test_taught_skills_are_refused_with_s523_before_any_other_refusal():
    """RoboLang 2.13 (decision 0059 T12): a named version or an approval is refused first, ahead of S522 and S521."""
    source = ("robolang 2.13;\ntask t(robot r, object box, location dst) {\n  @safety max_contact_force 20 N;\n"
              "  goal { object_at box dst; }\n"
              '  interrupt when message_received "ops" with "STOP" { fail "stopped"; }\n'
              "  plan { measure r charge_needed to dst as need; do r press box version 2; }\n}\n")
    t = ir.compile_source(source, "t.rob").ir.task("t")
    with pytest.raises(BackendFailure, match="taught") as caught:
        refuse(t, {"r": "robot_1", "box": "box_1", "dst": "loc_b"}, PICK_PLACE_SITE)
    assert caught.value.code == "S523"
