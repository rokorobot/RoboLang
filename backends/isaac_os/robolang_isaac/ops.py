"""The G1 operations on the Isaac OS robot: the same walking, looking and verdicts, another robot class and guard."""
from __future__ import annotations

from robolang_g1.executor import BackendFailure
from robolang_g1.ops import G1Operations

from . import LOWCMD_TIMEOUT_S, guard
from .robot import IsaacRobot


class IsaacOperations(G1Operations):
    robot_class = IsaacRobot

    @staticmethod
    def _require_simulation():
        return guard.require_simulation()

    def check(self) -> None:
        """The G1 check (a fall: S516; a stop request or the deadline), then the controller: no `rt/lowcmd` for
        LOWCMD_TIMEOUT_S is S503. A robot that falls because of it is S516 first (the tilt is checked first)."""
        super().check()
        if not self.robot.controller_alive():
            raise BackendFailure("S503", f"the controller stopped: no rt/lowcmd for {LOWCMD_TIMEOUT_S} s")
