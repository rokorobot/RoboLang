"""The guard (S501): the ROS 2 network is checked before any ROS 2 node exists, and the controller must be external.

(That the G1 backend refuses `controller: external` is in backends/unitree_g1/tests/test_guard.py.)"""
import json
import subprocess
import sys

import pytest

from robolang_isaac import guard

GOOD = {"ROS_DOMAIN_ID": "7", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}


def test_a_confined_ros_environment_passes():
    guard.check_ros_env(GOOD)
    guard.check_ros_env({**GOOD, "ROS_DOMAIN_ID": " 1 "})


@pytest.mark.parametrize("env, why", [
    ({"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}, "not set"),
    ({**GOOD, "ROS_DOMAIN_ID": ""}, "not set"),
    ({**GOOD, "ROS_DOMAIN_ID": "0"}, "real robot"),
    ({**GOOD, "ROS_DOMAIN_ID": "00"}, "real robot"),
    ({**GOOD, "ROS_DOMAIN_ID": "abc"}, "not a number"),
    ({**GOOD, "ROS_DOMAIN_ID": "-3"}, "invalid"),
    ({"ROS_DOMAIN_ID": "7"}, "LOCALHOST"),
    ({**GOOD, "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"}, "LOCALHOST"),
    ({**GOOD, "ROS_AUTOMATIC_DISCOVERY_RANGE": "localhost"}, "LOCALHOST"),
    ({**GOOD, "ROS_AUTOMATIC_DISCOVERY_RANGE": "OFF"}, "LOCALHOST"),
])
def test_ros_environment_refusals(env, why):
    with pytest.raises(guard.GuardError, match=why) as caught:
        guard.check_ros_env(env)
    assert caught.value.code == "S501"


CHECK = """
import json, os, sys
from robolang_isaac import guard
from unitree_sdk2py.core.channel import ChannelFactory
try:
    guard.require_simulation()
    result = {"refused": False}
except guard.GuardError as exc:
    result = {"refused": True, "code": exc.code, "reason": exc.reason}
result["dds_participant_created"] = bool(ChannelFactory._ChannelFactory__initialized)
result["rclpy_imported"] = "rclpy" in sys.modules
print(json.dumps(result))
"""


@pytest.mark.parametrize("env", [
    {"ROS_DOMAIN_ID": "0", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"},
    {"ROS_DOMAIN_ID": "5", "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"},
    {"ROS_DOMAIN_ID": "5"},
    {},
])
def test_the_guard_refuses_before_any_dds_participant_or_ros_node(env):
    """In a fresh process (the DDS channel factory is a per-process singleton): refused, nothing created."""
    import os

    clean = {k: v for k, v in os.environ.items() if not k.startswith("ROS_")}
    out = subprocess.run([sys.executable, "-c", CHECK], capture_output=True, text=True, timeout=60,
                         env={**clean, **env})
    assert out.returncode == 0, out.stderr
    result = json.loads(out.stdout.strip().splitlines()[-1])
    assert result == {"refused": True, "code": "S501", "reason": result["reason"], "dds_participant_created": False,
                      "rclpy_imported": False}


class FakeStandIn:
    def __init__(self, **extra):
        self.t, self.extra = 5.0, extra

    def Identity(self):
        self.t += 0.2
        return 0, {"simulation": True, "domain": 1, "sim_time": self.t, "stance_model": "supported", **self.extra}


@pytest.fixture
def fake_dds(monkeypatch):
    pytest.importorskip("unitree_sdk2py")
    import unitree_sdk2py.core.channel as channel
    from robolang_g1 import guard as g1_guard

    for k, v in GOOD.items():
        monkeypatch.setenv(k, v)
    monkeypatch.setattr(channel, "ChannelFactoryInitialize", lambda *a, **k: None)

    def use(**extra):
        fake = FakeStandIn(**extra)
        monkeypatch.setattr(g1_guard, "sim_client", lambda: fake)

    return use


def test_the_external_stand_in_passes(fake_dds):
    fake_dds(controller="external")
    _, identity = guard.require_simulation(timeout=5.0)
    assert identity["controller"] == "external"


@pytest.mark.parametrize("extra", [{}, {"controller": "internal"}, {"controller": None}])
def test_the_g1_stand_in_with_its_own_policy_is_refused(fake_dds, extra):
    fake_dds(**extra)
    with pytest.raises(guard.GuardError, match="controller") as caught:
        guard.require_simulation(timeout=5.0)
    assert caught.value.code == "S501"


def test_the_ros_check_comes_before_the_stand_in_is_asked(fake_dds, monkeypatch):
    fake_dds(controller="external")
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    with pytest.raises(guard.GuardError, match="real robot"):
        guard.require_simulation(timeout=5.0)


def test_the_real_publisher_checks_the_environment_before_it_imports_rclpy(monkeypatch):
    from robolang_isaac.robot import ros2_twist_publisher

    monkeypatch.delenv("ROS_DOMAIN_ID", raising=False)
    with pytest.raises(guard.GuardError):
        ros2_twist_publisher()
    assert "rclpy" not in sys.modules
