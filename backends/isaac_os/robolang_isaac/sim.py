"""The stand-in with the controller outside it: MuJoCo plus a motor driver, for NVIDIA's whole-body controller.

    python -m robolang_isaac.sim --site SITE.json --run-dir DIR [--oracle PATH] [--stance supported|free] ...

The G1 stand-in (`robolang_g1.sim.standin`) balances the robot with its own walking policy and answers the `sport`
service. This one has neither. The controller (`wbc_g1_ros2`, Isaac OS) is another process that reads `rt/lowstate` and
writes `rt/lowcmd` (unitree_hg `LowCmd_`), as it does on the robot. At every 2 ms physics step the 29 body motors get
the PD law of the last `rt/lowcmd`, as a motor driver does:

    torque = kp (q* - q) + kd (dq* - dq) + tau

With no `rt/lowcmd` yet, or none for LOWCMD_TIMEOUT_S (simulation time), they get zero torque. `rt/arm_sdk` is ignored:
the controller owns all 29 motors. RoboLang's arm targets reach the robot inside `rt/lowcmd` (the graph's arm blend,
K5); the stand-in counts them as `arm_sdk` commands, so the oracle can still tell whether an arm was commanded: an
`rt/lowcmd` in the free stance whose arm gains are not the WBC's own (WBC_ARM_KP). Everything else is the G1
stand-in: the camera, `rt/lowstate` and the IMU model, the hands, the oracle, and the `robolang_sim` service, whose
identity adds `"controller": "external"`.

The robot starts in the `supported` stance (pelvis welded to a mocap body), because Isaac OS's start-up routine needs
the robot held while it moves to its pose and holds it for 60 s. The session sets `free` once the controller is enabled
(`robolang_isaac.controller`). The walking policy of the G1 stand-in is loaded (its default pose is the model's start
pose) and never run.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
from dataclasses import dataclass

import mujoco
import numpy as np
from robolang_g1 import DOMAIN, INTERFACE, assets
from robolang_g1.sim.scene import HAND_ACT, N_BODY, STAND_HEIGHT
from robolang_g1.sim.stance import Body, Stance
from robolang_g1.sim.standin import HAND_DEFAULT, Bridge, Simulator, make_services

from . import CONTROLLER, LOWCMD_TIMEOUT_S

STANCES = ("supported", "free")
# The WBC's own gains for the 14 arm joints (SDK 15-28; graph/config/wbc_g1_robolang_sim.yaml, default_kp). Any other
# value there in the free stance means the arm blend is in force (the start-up routine's gains come before `free`).
WBC_ARM_KP = np.array([90.0, 60.0, 20.0, 60.0, 4.0, 4.0, 4.0] * 2)


@dataclass(frozen=True)
class LowCommand:
    """The last `rt/lowcmd`: when it arrived (simulation time) and the 29 body motors' PD targets."""

    sim_time: float
    q: np.ndarray
    dq: np.ndarray
    kp: np.ndarray
    kd: np.ndarray
    tau: np.ndarray


class PelvisSupport(Stance):
    """Only the pelvis weld of the G1 stand-in's `supported` stance: `supported` (welded) or `free`. Balance is not
    here: the legs are the controller's."""

    def __init__(self, body: Body, name: str):
        super().__init__(body)
        self._weld, self._mocap = body.robot.support_weld, body.robot.support_mocap
        self.name = name
        if name == "supported":
            self.engage()
        else:
            self.release()

    def engage(self) -> None:
        """Weld the pelvis where it is, upright (yaw kept) at standing height."""
        m, d, r = self.body.model, self.body.data, self.body.robot
        mujoco.mj_forward(m, d)
        pos, (w, x, y, z) = d.xpos[r.pelvis], d.xquat[r.pelvis]
        yaw = float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        d.mocap_pos[self._mocap] = [pos[0], pos[1], STAND_HEIGHT]
        d.mocap_quat[self._mocap] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        d.eq_active[self._weld] = 1

    def release(self) -> None:
        self.body.data.eq_active[self._weld] = 0

    def targets(self, command, policy_due: bool):
        raise RuntimeError("the legs are the external controller's: there is no policy here")

    @property
    def phase(self) -> str:
        return "hold" if self.name == "supported" else "free"

    @property
    def standing(self) -> bool:
        return True  # nothing here to wait for: the controller decides when the robot stands


class ExternalSimulator(Simulator):
    """The G1 stand-in's simulator, its joints driven by `rt/lowcmd` and nothing else."""

    def __init__(self, site, stance: str = "supported", **kwargs):
        if stance not in STANCES:
            raise ValueError(f"unknown stance {stance!r}; available: {list(STANCES)}")
        super().__init__(site, stance="supported", **kwargs)  # (the parent's stance is replaced below)
        self.stance = PelvisSupport(Body(self.model, self.data, self.robot, self.policy), stance)
        self._lowcmd: LowCommand | None = None
        self.commands["lowcmd"] = {"count": 0, "last_sim_time": None}

    def set_lowcmd(self, q, dq, kp, kd, tau) -> None:
        """A `rt/lowcmd` arrived (any thread): it is the PD law from now until the next one."""
        self._lowcmd = LowCommand(self.sim_time, *(np.asarray(v, float) for v in (q, dq, kp, kd, tau)))
        self.note_command("lowcmd")
        if self.stance.name == "free" and np.any(np.abs(self._lowcmd.kp[15:29] - WBC_ARM_KP) > 1e-3):
            self.note_command("arm_sdk")  # RoboLang's arm targets, blended in by the graph

    def set_arm(self, command) -> None:
        """`rt/arm_sdk` is ignored: the controller owns the arms too."""

    def set_stance(self, model: str) -> dict:
        """`supported` welds the pelvis where it is (only upright), `free` lets go. The robot is never moved."""
        if model not in STANCES:
            raise ValueError(f"unknown stance {model!r}")
        if model != self.stance.name:
            if model == "supported" and self.fallen_now():
                raise ValueError("the robot is not standing")
            self.stance = PelvisSupport(Body(self.model, self.data, self.robot, self.policy), model)
        return {"model": self.stance.name, "phase": self.stance.phase}

    def motor_torque(self, q: np.ndarray, dq: np.ndarray) -> np.ndarray:
        """The 29 body motors' torque: the last `rt/lowcmd`'s PD law, or zero if there is none or it is stale."""
        cmd = self._lowcmd
        if cmd is None or self.sim_time - cmd.sim_time > LOWCMD_TIMEOUT_S:
            return np.zeros(N_BODY)
        return cmd.kp * (cmd.q - q) + cmd.kd * (cmd.dq - dq) + cmd.tau

    def step(self) -> None:
        """One physics step, as `Simulator.step` but with the body torque from `rt/lowcmd` (no policy, no arm blend)."""
        m, d, r = self.model, self.data, self.robot
        ctrl = np.zeros(m.nu)
        ctrl[:N_BODY] = self.motor_torque(d.qpos[r.qadr], d.qvel[r.dadr])
        for side, first in HAND_ACT.items():
            hq, hdq = d.qpos[r.hand_qadr[side]], d.qvel[r.hand_dadr[side]]
            c = self._hand[side]
            if c is None:
                ctrl[first:first + 7] = HAND_DEFAULT[0] * (0 - hq) - HAND_DEFAULT[1] * hdq
            else:
                ctrl[first:first + 7] = c.kp * (c.q - hq) + c.kd * (c.dq - hdq) + c.tau
        d.ctrl[:] = np.clip(ctrl, self._lo, self._hi)
        if self._push is not None:
            force, torque, until = self._push
            on = self.sim_time < until
            d.xfrc_applied[self._torso_dof_body, :3] = force if on else 0.0
            d.xfrc_applied[self._torso_dof_body, 3:] = torque if on else 0.0
            if not on:
                self._push = None
        mujoco.mj_step(m, d)
        self.n += 1
        self.sim_time = float(d.time)
        if self.fell_at is None and self.fallen_now():
            self.fell_at = self.sim_time
        if self.on_step is not None:
            self.on_step(self)


class ExternalBridge(Bridge):
    """The G1 stand-in's DDS side, plus a subscription to `rt/lowcmd` (and none of `rt/arm_sdk`'s effect)."""

    def __init__(self, sim: ExternalSimulator):
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_

        super().__init__(sim)
        sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
        sub.Init(self._on_lowcmd, 10)
        self.subs.append(sub)

    def _on_lowcmd(self, msg) -> None:
        f = np.array([[c.q, c.dq, c.kp, c.kd, c.tau] for c in msg.motor_cmd[:N_BODY]], float)
        self.sim.set_lowcmd(f[:, 0], f[:, 1], f[:, 2], f[:, 3], f[:, 4])

    def _on_arm(self, msg) -> None:
        """Ignored (see `ExternalSimulator.set_arm`)."""


def make_service(sim: ExternalSimulator, test_hooks: bool = False):
    """The `robolang_sim` service of the G1 stand-in with `controller` added to its identity. The `sport` service the
    G1 helper also builds is never initialised or started: there is no walking service here."""
    _, service = make_services(sim, test_hooks)
    identity = service.identity

    def identity_with_controller(parameter):
        code, data = identity(parameter)
        return code, json.dumps({**json.loads(data), "controller": CONTROLLER})

    service.identity = identity_with_controller  # (looked up by Init when it registers the handler)
    return service


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--site", required=True, help="site file (JSON, schema robolang-g1-site/1)")
    parser.add_argument("--run-dir", required=True, help="where the head camera frames go (DIR/head/)")
    parser.add_argument("--oracle", help="write ground truth for the test harness to this file")
    parser.add_argument("--stance", default="supported", choices=list(STANCES),
                        help="supported (the pelvis welded: the start-up routine needs it) or free")
    parser.add_argument("--imu-seed", type=int, help="the seed of the IMU's bias and noise (default: random, printed)")
    parser.add_argument("--imu-bias", type=float, help="the gyro's z bias in rad/s, instead of the drawn one")
    parser.add_argument("--ideal-imu", action="store_true",
                        help="measurement only: publish MuJoCo's exact IMU (no bias, no noise, no yaw drift)")
    parser.add_argument("--no-gc-freeze", action="store_true",
                        help="measurement only: leave the garbage collector as it is")
    parser.add_argument("--test-hooks", action="store_true",
                        help="harness only: also answer robolang_sim's push, cover-camera and place-object")
    args = parser.parse_args(argv)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    sim = ExternalSimulator(args.site, stance=args.stance, run_dir=args.run_dir, oracle=args.oracle,
                            imu_seed=args.imu_seed, imu_bias=args.imu_bias, imu_ideal=args.ideal_imu)
    sim.watch_gc()
    ChannelFactoryInitialize(DOMAIN, INTERFACE)  # domain 1 and loopback are not options
    bridge = ExternalBridge(sim)
    service = make_service(sim, args.test_hooks)
    service.Init()
    service.Start()
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    sim.start()
    if not args.no_gc_freeze:
        sim.freeze_gc()
    print(json.dumps({"ready": True, "pid": os.getpid(), "domain": DOMAIN, "interface": INTERFACE,
                      "controller": CONTROLLER, "stance_model": sim.stance.name, "run_dir": str(args.run_dir),
                      "imu": sim.imu.truth(), "versions": assets.versions()}), flush=True)
    try:
        sim.run(stop)
    finally:
        sim.stop()
        del bridge
    print(json.dumps({"stopped": True, **sim.status()}), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
