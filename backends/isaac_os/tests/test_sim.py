"""The stand-in with the controller outside it, without DDS: a scripted `rt/lowcmd` stands in for the WBC.

The holder below is test-only: it sends the start-up pose (`graph/config/g1_start_up_nohands.yaml`, the last waypoint
and the hold gains) at 50 Hz, as the start-up routine does while it holds the robot."""
import re

import numpy as np
import pytest
from conftest import SITE, needs_assets

from robolang_isaac import LOWCMD_TIMEOUT_S
from robolang_isaac.sim import ExternalSimulator, make_service

pytestmark = needs_assets

# regex -> value over the joint names, later entries override earlier ones (as the file's "most specific match wins")
POSE = {".*": 0.0, ".*_hip_pitch_joint": -0.2408, ".*_knee_joint": 0.6235, ".*_ankle_pitch_joint": -0.3107,
        "left_shoulder_roll_joint": 0.1, "right_shoulder_roll_joint": -0.1, ".*_shoulder_pitch_.*": -0.15,
        ".*_elbow_.*": 0.15, ".*_wrist_roll_.*": -0.1, ".*_wrist_pitch_.*": -0.4, "left_shoulder_yaw_joint": 0.85,
        "right_shoulder_yaw_joint": -0.85, "left_wrist_yaw_joint": -0.15, "right_wrist_yaw_joint": 0.15}
KP = {".*": 100.0, ".*_hip_.*": 350.0, ".*_knee_joint": 300.0, ".*_ankle_.*": 450.0}
KD = {".*": 2.0, ".*_hip_.*": 10.0, ".*_knee_joint": 10.0, ".*_ankle_.*": 10.0}
LEGS = slice(0, 12)


def table(sim, values: dict) -> np.ndarray:
    m = sim.model
    names = [m.joint(int(np.where(m.jnt_qposadr == a)[0][0])).name for a in sim.robot.qadr]
    out = np.zeros(29)
    for pattern, value in values.items():
        for i, name in enumerate(names):
            if re.fullmatch(pattern, name):
                out[i] = value
    return out


class Holder:
    """A scripted `rt/lowcmd` publisher: every 20 ms of simulation time, the start-up pose with the hold gains."""

    def __init__(self, sim):
        self.sim, self.q, self.kp, self.kd = sim, table(sim, POSE), table(sim, KP), table(sim, KD)

    def run(self, seconds: float, publish: bool = True) -> None:
        sim = self.sim
        for _ in range(round(seconds / sim.model.opt.timestep)):
            if publish and sim.n % 10 == 0:  # 50 Hz at dt 0.002
                sim.set_lowcmd(self.q, np.zeros(29), self.kp, self.kd, np.zeros(29))
            sim.step()

    def joint_error(self) -> float:
        d, r = self.sim.data, self.sim.robot
        return float(np.max(np.abs(d.qpos[r.qadr] - self.q)))


@pytest.fixture
def sim():
    return ExternalSimulator(SITE, camera=False)


def pelvis_z(sim) -> float:
    return float(sim.data.xpos[sim.robot.pelvis][2])


def tilt(sim) -> float:
    w, x, y, z = sim.data.xquat[sim.robot.pelvis]
    return float(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))


def test_starts_supported_and_has_no_walking_policy(sim):
    assert sim.stance.name == "supported" and sim.stance.phase == "hold"
    with pytest.raises(RuntimeError, match="no policy"):
        sim.stance.targets((0, 0, 0), True)
    assert sim._command() == (0.0, 0.0, 0.0) and "sport" in sim.commands  # (the parent's bookkeeping, never used)
    assert sim.commands["lowcmd"] == {"count": 0, "last_sim_time": None}


def test_zero_torque_until_a_command_arrives(sim):
    for _ in range(100):
        sim.step()
    assert not sim.data.actuator_force[:29].any()
    assert sim._lowcmd is None


def test_holds_the_start_up_pose_on_supported_and_goes_limp_when_the_command_stops(sim):
    holder = Holder(sim)
    holder.run(2.0)
    assert sim.fell_at is None and tilt(sim) < 0.05 and pelvis_z(sim) > 0.75  # upright, welded at standing height
    assert holder.joint_error() < 0.15  # every joint at the start-up pose (arms sag 0.1 rad)
    assert np.abs(sim.data.actuator_force[:29]).max() > 1.0  # ... by torque
    assert sim.commands["lowcmd"]["count"] == 100  # 2 s at 50 Hz
    # the holder stops: for LOWCMD_TIMEOUT_S the last command is still in force ...
    holder.run(LOWCMD_TIMEOUT_S - 0.02, publish=False)
    assert np.abs(sim.data.actuator_force[:29]).max() > 0.5
    # ... and after it the joints get exactly zero torque
    holder.run(0.1, publish=False)
    assert not sim.data.actuator_force[:29].any()
    before = sim.data.qpos[sim.robot.qadr][LEGS].copy()
    holder.run(1.5, publish=False)
    assert not sim.data.actuator_force[:29].any()
    assert np.abs(sim.data.qpos[sim.robot.qadr][LEGS] - before).max() > 0.2  # the legs gave way
    holder.run(0.5)  # a new command takes over again
    assert np.abs(sim.data.actuator_force[:29]).max() > 1.0


def test_a_stale_command_is_measured_in_simulation_time(sim):
    holder = Holder(sim)
    holder.run(0.5)
    last = sim._lowcmd.sim_time  # stepping without publishing is what makes the command stale, not the wall clock
    while sim.sim_time < last + LOWCMD_TIMEOUT_S - 0.01:
        sim.step()
    assert sim.sim_time - last < LOWCMD_TIMEOUT_S and np.abs(sim.data.actuator_force[:29]).max() > 0.0
    for _ in range(20):
        sim.step()
    assert not sim.data.actuator_force[:29].any()


def test_without_the_controller_a_released_robot_falls(sim):
    holder = Holder(sim)
    holder.run(1.0)
    assert sim.set_stance("free") == {"model": "free", "phase": "free"}
    holder.run(0.5, publish=False)  # no controller: the pelvis is free and the legs are limp
    holder.run(3.0, publish=False)
    assert sim.fell_at is not None
    with pytest.raises(ValueError, match="not standing"):
        sim.set_stance("supported")
    with pytest.raises(ValueError, match="unknown"):
        sim.set_stance("hovering")


def test_rt_arm_sdk_is_ignored(sim):
    from robolang_g1.sim.standin import ArmCommand

    holder = Holder(sim)
    holder.run(2.0)
    arm = ArmCommand(1.0, np.ones(29), np.zeros(29), np.full(29, 200.0), np.full(29, 5.0), np.zeros(29))
    sim.set_arm(arm)
    holder.run(0.5)
    assert sim._arm is None and holder.joint_error() < 0.15


def test_identity_says_the_controller_is_external(sim):
    import json

    service = make_service(sim)
    handlers = {}
    service._RegistHandler = lambda api, fn, lease: handlers.__setitem__(api, fn)
    service._SetApiVersion = lambda v: None
    service.Init()
    from robolang_g1 import API_IDENTITY

    code, data = handlers[API_IDENTITY]("")
    identity = json.loads(data)
    assert code == 0 and identity["controller"] == "external"
    assert identity["simulation"] is True and identity["domain"] == 1 and identity["stance_model"] == "supported"


def test_a_lowcmd_message_becomes_the_pd_law(sim):
    """The DDS callback's parsing, with a stand-in message: 29 body motors are read, the 30th is not."""
    from types import SimpleNamespace as NS

    from robolang_isaac.sim import ExternalBridge

    bridge = ExternalBridge.__new__(ExternalBridge)
    bridge.sim = sim
    motors = [NS(q=0.1 * i, dq=0.01 * i, kp=10.0 + i, kd=1.0 + i, tau=0.5) for i in range(30)]
    bridge._on_lowcmd(NS(motor_cmd=motors))
    cmd = sim._lowcmd
    assert cmd.q.shape == (29,) and cmd.q[28] == pytest.approx(2.8) and cmd.kp[0] == 10.0 and cmd.tau[5] == 0.5
    q, dq = np.zeros(29), np.ones(29)
    tau = sim.motor_torque(q, dq)  # kp (q* - q) + kd (dq* - dq) + tau
    assert tau[3] == pytest.approx(13.0 * 0.3 + 4.0 * (0.03 - 1.0) + 0.5)


def test_arm_targets_are_counted_from_the_lowcmd_gains_in_the_free_stance(sim):
    from robolang_isaac.sim import WBC_ARM_KP

    q, z = np.zeros(29), np.zeros(29)
    kp = np.full(29, 100.0)  # the start-up routine's gains
    sim.set_lowcmd(q, z, kp, z, z)  # supported: never counted
    wbc = kp.copy()
    wbc[15:29] = WBC_ARM_KP
    sim.stance.name = "free"  # (the name is all the count looks at)
    sim.set_lowcmd(q, z, wbc, z, z)  # the WBC's own arms
    assert sim.commands["arm_sdk"]["count"] == 0
    blended = wbc.copy()
    blended[22] = 0.5 * 90.0 + 0.5 * 200.0  # the right shoulder at weight 0.5
    sim.set_lowcmd(q, z, blended, z, z)
    assert sim.commands["arm_sdk"]["count"] == 1 and sim.commands["lowcmd"]["count"] == 3
