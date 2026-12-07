"""The G1 operations on the Isaac OS robot: the same walking, looking and verdicts, another robot class and guard."""
from __future__ import annotations

import json
from pathlib import Path

from robolang_g1 import site as site_mod

from robolang_g1.executor import BackendFailure
from robolang_g1.ops import G1Operations

from . import ARM_FIRST, CONTROLLER_ALIVE_S, guard
from .robot import IsaacRobot


# The WBC turns in place on a yaw rate alone; the G1 stand-in's policy cannot, so the G1 operations turn by a sideways
# shuffle, which under the WBC moves 0.2-0.34 m sideways and turns twice what the G1 tables expect (phase 2b: the robot
# swung by up to 1.4 rad while it scanned for a marker, and the belief drifted with each burst).
TURN_WZ = 0.4  # rad/s
TURN_SHARE = 0.8  # of the remaining angle commanded per burst: the IMU closes the rest

# How the WBC answers a command, measured in MuJoCo with scripts/exp_wbc_response.py (phase 2). Until it exists the G1
# stand-in policy's numbers are used, and they do not fit (docs/evidence/isaac-backend-phase2.md).
MOTION_MODEL = Path(__file__).with_name("wbc_motion.json")


# The carry pose's arms (SDK 15-28): the G1 stand-in policy's standing pose (unitree_rl_lab g1_29dof velocity v0,
# deploy.yaml default_joint_pos), in which the G1 backend's grasp, carry and place were planned and accepted. The WBC
# holds its arms nearly straight (elbows about 0.06 rad), the hands against the thighs: planned from there, no carry
# pose cleared the held object by 2 cm, and every grasp was S502 (phase 4 development run).
G1_CARRY_ARMS = (0.3, 0.25, 0.0, 0.97, 0.15, 0.0, 0.0, 0.3, -0.25, 0.0, 0.97, -0.15, 0.0, 0.0)


def load_motion_model(path: Path = MOTION_MODEL) -> dict | None:
    """{"walk_gains": [walk, back, side], "response": [[correction, [forward, left, heading]], ...]} or None."""
    if not path.exists():
        return None
    data = json.loads(path.read_text(encoding="utf-8"))
    table = {tuple(tuple(burst) for burst in key): tuple(value) for key, value in data["response"]}
    table.setdefault((), (0.0, 0.0, 0.0))
    return {"walk_gains": tuple(data["walk_gains"]), "tables": (table, table)}  # (this backend never carries)


class IsaacOperations(G1Operations):
    robot_class = IsaacRobot
    # The waist is the WBC's (part of its balance): the arm blend takes joints 15-28 only, so a reach never leans.
    waist_lean = (0.0,)

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        model = load_motion_model()
        if model is not None:
            self.walk_gains, self.response_tables = model["walk_gains"], model["tables"]

    def guard(self, model: str | None = None) -> None:
        """The G1 set-up, then the carry pose's arms from the G1 policy's standing pose (G1_CARRY_ARMS): the arm blend
        takes the arms there for arm work and carrying."""
        super().guard(model)
        self.q_carry[ARM_FIRST : ARM_FIRST + len(G1_CARRY_ARMS)] = G1_CARRY_ARMS

    @staticmethod
    def _require_simulation():
        return guard.require_simulation()

    def turn_to(self, yaw: float, tolerance: float = 0.06) -> None:
        """Turn in place to the map heading `yaw` on the yaw rate alone, with a look after each burst (as the G1's)."""
        for _ in range(12):
            remaining = site_mod.wrap(yaw - self.pose[2])
            if abs(remaining) <= tolerance:
                return
            sign = 1.0 if remaining > 0 else -1.0
            seconds = min(max(TURN_SHARE * abs(remaining) / TURN_WZ, 0.4), 3.0)
            self.command(0.0, 0.0, sign * TURN_WZ, seconds)
            self.settle(4.0)
            self.look(frames=2)

    def _arm_stance(self, model: str, settle: bool = True) -> str:
        """Arm work in the free stance, whatever the site names: the WBC balances the robot while the arms work. (The
        G1 stand-in welds the pelvis for arm work, 0046 U4, because its walking policy cannot hold a reach.)"""
        return super()._arm_stance("free", settle)

    def check(self) -> None:
        """The G1 check (a fall: S516; a stop request or the deadline), then the controller: no `rt/lowcmd` for
        CONTROLLER_ALIVE_S is S503. A robot that falls because of it is S516 first (the tilt is checked first)."""
        super().check()
        if not self.robot.controller_alive():
            raise BackendFailure("S503", f"the controller stopped: no rt/lowcmd for {CONTROLLER_ALIVE_S} s")
