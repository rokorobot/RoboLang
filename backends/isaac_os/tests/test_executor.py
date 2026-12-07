"""The refusals are the G1 backend's (since K5 `grasp` and `place` run, phase 4); the record names the controller."""
from pathlib import Path

from conftest import G1_SITES

from robolang import ir
from robolang_g1 import site as S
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


def test_pick_place_passes_the_refusals_since_k5():
    names = refuse(task("e_pick_place"), PICK_PLACE_BIND, PICK_PLACE_SITE)
    assert names  # the G1 rules, and nothing more


def test_a_g1_refusal_still_applies():
    """An unbound name is refused by the G1 rules before any motion, through this backend's executor."""
    ops = FakeOps()
    record = execute(task("e_pick_place"), {**PICK_PLACE_BIND, "dst": "nowhere"}, PICK_PLACE_SITE, ops)
    ops.robot.close()
    assert record["state"] == "FAILED" and record["steps"] == []
    assert ops.robot.commands_sent == {"set_velocity": 0, "arm_sdk": 0, "hand": 0}
    assert record["backend"]["kind"] == BACKEND_KIND and record["backend"]["controller"]["kind"] == "external"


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
