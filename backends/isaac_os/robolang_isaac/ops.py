"""The G1 operations on the Isaac OS robot: the same walking, looking and verdicts, another robot class and guard."""
from __future__ import annotations

import json
from pathlib import Path

from robolang_g1.executor import BackendFailure
from robolang_g1.ops import G1Operations

from . import LOWCMD_TIMEOUT_S, guard
from .robot import IsaacRobot


# How the WBC answers a command, measured in MuJoCo with scripts/exp_wbc_response.py (phase 2). Until it exists the G1
# stand-in policy's numbers are used, and they do not fit (docs/evidence/isaac-backend-phase2.md).
MOTION_MODEL = Path(__file__).with_name("wbc_motion.json")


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

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        model = load_motion_model()
        if model is not None:
            self.walk_gains, self.response_tables = model["walk_gains"], model["tables"]

    @staticmethod
    def _require_simulation():
        return guard.require_simulation()

    def check(self) -> None:
        """The G1 check (a fall: S516; a stop request or the deadline), then the controller: no `rt/lowcmd` for
        LOWCMD_TIMEOUT_S is S503. A robot that falls because of it is S516 first (the tilt is checked first)."""
        super().check()
        if not self.robot.controller_alive():
            raise BackendFailure("S503", f"the controller stopped: no rt/lowcmd for {LOWCMD_TIMEOUT_S} s")
