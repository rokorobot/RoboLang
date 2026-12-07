"""The robot's walking command and the controller's freshness, with a fake publisher: no DDS, no rclpy.

The robot is built from `_init_walking` (what `__init__` does after the DDS wiring), the way the walking part runs."""
import sys
import threading
import time

import pytest

from robolang_isaac import ARM_JOINTS, ARM_WEIGHT, CONTROLLER_ALIVE_S
from robolang_isaac.robot import IsaacRobot


class Recorder:
    def __init__(self):
        self.sent: list[tuple[float, tuple]] = []  # (wall time, (vx, vy, wz))

    def __call__(self, vx, vy, wz):
        self.sent.append((time.monotonic(), (vx, vy, wz)))

    def values(self, since: float = 0.0):
        return [v for t, v in self.sent if t >= since]


@pytest.fixture
def robot():
    made = []

    def make():
        pub = Recorder()
        r = IsaacRobot.__new__(IsaacRobot)
        r.silenced, r.low_tick, r.commands_sent = False, 0, {"set_velocity": 0, "arm_sdk": 0, "hand": 0}
        r._arm_stop, r.arm_target, r._arm_thread = threading.Event(), None, None
        r._lock = threading.Lock()
        r._init_walking(pub)
        made.append(r)
        return r, pub

    yield make
    for r in made:
        r.close()


def test_there_is_no_loco_client():
    assert IsaacRobot._make_loco() is None


def test_publishes_zero_at_50_hz_by_default(robot):
    r, pub = robot()
    time.sleep(1.0)
    assert 35 <= len(pub.sent) <= 60  # 50 Hz, with slack for a loaded host
    assert set(pub.values()) == {(0.0, 0.0, 0.0)}
    gaps = [b[0] - a[0] for a, b in zip(pub.sent, pub.sent[1:])]
    assert sum(gaps) / len(gaps) == pytest.approx(0.02, abs=0.004)


def test_a_velocity_lasts_its_duration_in_simulation_time_then_returns_to_zero(robot):
    r, pub = robot()
    r.low_tick = 10_000
    assert r.set_velocity(0.4, 0.1, -0.2, 2.0) == 0
    assert r.commands_sent["set_velocity"] == 1
    time.sleep(0.3)
    r.low_tick = 11_900  # 1.9 s of simulation time have passed: still commanded (wall time does not matter)
    mark = time.monotonic()
    time.sleep(0.3)
    assert set(pub.values(mark)) == {(0.4, 0.1, -0.2)}
    r.low_tick = 12_000  # the 2 s are up
    time.sleep(0.1)  # (a message may have been in flight)
    mark = time.monotonic()
    time.sleep(0.3)
    assert len(pub.values(mark)) >= 10 and set(pub.values(mark)) == {(0.0, 0.0, 0.0)}


def test_a_new_command_replaces_the_old_and_a_zero_command_stops(robot):
    r, pub = robot()
    r.set_velocity(0.4, 0.0, 0.0, 5.0)
    time.sleep(0.2)
    assert r.set_velocity(0.0, 0.0, 0.0, 1.0) == 0  # the executor's hold
    time.sleep(0.1)
    mark = time.monotonic()
    time.sleep(0.2)
    assert set(pub.values(mark)) == {(0.0, 0.0, 0.0)}


def test_a_bad_duration_is_refused_and_sends_nothing(robot):
    r, pub = robot()
    assert r.set_velocity(0.4, 0.0, 0.0, 0.0) != 0
    assert r.set_velocity(0.4, 0.0, 0.0, float("nan")) != 0
    assert r.commands_sent["set_velocity"] == 0
    time.sleep(0.1)
    assert set(pub.values()) == {(0.0, 0.0, 0.0)}


def test_after_silence_only_zero_is_sent(robot):
    r, pub = robot()
    r.set_velocity(0.4, 0.0, 0.0, 5.0)
    time.sleep(0.1)
    r.silence()
    time.sleep(0.05)  # (the loop may be in its last pass)
    since = time.monotonic()
    assert r.set_velocity(0.4, 0.0, 0.0, 5.0) == -1
    time.sleep(0.2)
    assert set(pub.values(since)) == {(0.0, 0.0, 0.0)}  # the stop: zero velocity, still published
    assert r.commands_sent["set_velocity"] == 1


def test_fsm_id_follows_the_freshness_of_rt_lowcmd(robot):
    r, _ = robot()
    assert r.fsm_id() == (1, None)  # no rt/lowcmd yet: no controller
    r._on_lowcmd(object())
    assert r.fsm_id() == (0, 500)
    r.low_tick += int(CONTROLLER_ALIVE_S * 1000)  # the robot's clock moves on (rt/lowstate), no rt/lowcmd
    assert r.fsm_id() == (0, 500)
    r.low_tick += 20
    assert r.fsm_id() == (1, None) and not r.controller_alive()  # it stopped
    r._on_lowcmd(object())
    assert r.fsm_id() == (0, 500)
    time.sleep(CONTROLLER_ALIVE_S + 0.05)  # a pause of this process alone (no rt/lowstate either) is not a stop
    assert r.fsm_id() == (0, 500)


def test_arm_targets_go_to_ros2_with_the_arm_joints_and_the_weight(robot):
    r, _ = robot()
    r.arm_weight, r._arm_msg = 0.0, None
    arm = []
    r._publish_arm = lambda names, positions: arm.append((tuple(names), list(positions)))
    q = [0.01 * i for i in range(29)]
    r.set_arm(q, [0.0] * 29, [0.0] * 29, 0.25)
    r.start_arm_sdk()
    time.sleep(0.2)
    r.stop_arm_sdk()
    assert arm and r.commands_sent["arm_sdk"] == len(arm)
    names, positions = arm[-1]
    assert names == (*ARM_JOINTS, ARM_WEIGHT) and names[0] == "left_shoulder_pitch_joint"
    assert positions == pytest.approx([*q[15:29], 0.25])  # SDK 15-28: no waist, no legs
    assert r.commands_sent["set_velocity"] == 0


def test_arm_targets_are_not_sent_after_silence(robot):
    r, _ = robot()
    r.arm_weight, r._arm_msg = 0.0, None
    arm = []
    r._publish_arm = lambda names, positions: arm.append(positions)
    r.set_arm([0.0] * 29, [0.0] * 29, [0.0] * 29, 1.0)
    r.silenced = True
    r.start_arm_sdk()
    time.sleep(0.1)
    r.stop_arm_sdk()
    assert arm == []


def test_the_hold_of_the_executor_needs_no_arm(robot):
    r, _ = robot()
    assert r.hold_arm() is False  # `G1Operations.hold`: "the walking controller's own" arms


def test_rclpy_is_not_imported_by_the_package():
    import robolang_isaac.cli
    import robolang_isaac.controller
    import robolang_isaac.ops
    import robolang_isaac.sim  # noqa: F401

    assert "rclpy" not in sys.modules
