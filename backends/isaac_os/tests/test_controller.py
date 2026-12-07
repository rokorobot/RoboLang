"""The launcher against a fake `wbc_g1_ros2`: a script that prints what the real one prints, and its environment."""
import json
import stat
import sys
import time

import pytest

from robolang_isaac import controller
from robolang_isaac.controller import Controller, ControllerError

ENV = {"ROS_DOMAIN_ID": "7", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "PATH": "/usr/bin",
       "LD_LIBRARY_PATH": "/opt/ros/lib"}

FAKE = """#!{python}
import os, signal, sys, time
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
print("args", sys.argv[1:], flush=True)
print("RMW", os.environ.get("RMW_IMPLEMENTATION"), flush=True)
print("LD", os.environ.get("LD_LIBRARY_PATH"), flush=True)
print("[info] RoboLang: the graph compiled (plan.ok, 2 diagnostics).", flush=True)
time.sleep({delay})
if {crash}:
    sys.exit(3)
print("[info] start_up: the robot is enabled", flush=True)
time.sleep(60)
"""


@pytest.fixture
def fake(tmp_path):
    def make(delay=0.3, crash=False):
        exe = tmp_path / "wbc_g1_ros2"
        exe.write_text(FAKE.format(python=sys.executable, delay=delay, crash=crash))
        exe.chmod(exe.stat().st_mode | stat.S_IEXEC)
        return Controller([str(exe), "--config-path", "x.yaml"], tmp_path / "logs" / "controller.log",
                          unitree_lib="/opt/unitree/lib", env=ENV)

    made = []

    def track(*a, **k):
        c = make(*a, **k)
        made.append(c)
        return c

    yield track
    for c in made:
        if c.alive():
            c.proc.kill()
            c.proc.wait()


def test_starts_with_the_environment_waits_for_enabled_then_frees_the_stand_in(fake):
    c = fake()
    c.start()
    freed = []
    record = c.start_up(lambda: freed.append(time.monotonic()), timeout=20)
    assert freed and record["enabled"] and record["enabled_after_s"] >= 0.2 and record["stance_free"] is True
    assert record["graph_compiled"] is True and record["compile_diagnostics"] == 2  # readiness, from the log
    text = c.log.read_text()
    assert "RMW rmw_fastrtps_cpp" in text
    assert "LD /opt/unitree/lib:/opt/ros/lib" in text  # Unitree's CycloneDDS first, the rest kept
    assert "--config-path" in text
    json.dumps(record)  # it is the launcher's record: plain data


def test_the_stand_in_is_freed_only_after_the_robot_is_enabled(fake):
    c = fake(delay=0.5)
    c.start()
    seen = []
    c.start_up(lambda: seen.append(controller.ENABLED in c.log.read_text()), timeout=20)
    assert seen == [True]


def test_a_controller_that_exits_before_it_is_enabled_is_an_error(fake):
    c = fake(delay=0.1, crash=True)
    c.start()
    freed = []
    with pytest.raises(ControllerError, match="exited"):
        c.start_up(lambda: freed.append(1), timeout=20)
    assert not freed and c.compiled is True


def test_a_controller_that_never_enables_times_out(fake):
    c = fake(delay=30)
    c.start()
    with pytest.raises(ControllerError, match="not enabled"):
        c.wait_enabled(timeout=1.0)


def test_never_stopped_while_the_stand_in_runs_and_stopped_after_it(fake):
    c = fake(delay=0.1)
    c.start()
    c.start_up(lambda: None, timeout=20)
    with pytest.raises(ControllerError, match="stand-in still runs"):
        c.stop(lambda: True)
    assert c.alive()  # it stands: the controller is the balance
    assert c.stop(lambda: False) == 0  # the stand-in is gone: SIGTERM, a clean exit
    assert not c.alive()


def test_the_ros_network_is_checked_before_the_process_exists(fake, tmp_path):
    for bad in ({"ROS_DOMAIN_ID": "0"}, {"ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"}):
        c = fake()
        c.env.update(bad)
        with pytest.raises(controller.guard.GuardError) as caught:
            c.start()
        assert caught.value.code == "S501"
        assert c.proc is None and not c.log.exists()  # nothing was started, not even a log


def test_compile_failure_is_noted(tmp_path):
    exe = tmp_path / "bad"
    exe.write_text(f"#!{sys.executable}\nprint('Unable to compile the Unitree G1 WBC graph.', flush=True)\n")
    exe.chmod(exe.stat().st_mode | stat.S_IEXEC)
    c = Controller([str(exe)], tmp_path / "c.log", env=ENV)
    c.start()
    with pytest.raises(ControllerError):
        c.wait_enabled(timeout=10)
    assert c.compiled is False and c.record()["graph_compiled"] is False
