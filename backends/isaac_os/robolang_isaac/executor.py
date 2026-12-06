"""The G1 executor (`robolang_g1.executor`) with this backend's refusals and record."""
from __future__ import annotations

from robolang import ir
from robolang_g1 import executor as g1
from robolang_g1.executor import BackendFailure, Stop

BACKEND_KIND = "isaac-os-g1-mujoco"
CONTROLLER_NAME = "wbc_g1_ros2"


def refuse(task: ir.Task, bindings: dict[str, str], site: dict) -> dict[str, str]:
    """The G1 refusals, and `grasp` and `place` too: S508, before any motion (arm targets are not supported, K5)."""
    names = g1.refuse(task, bindings, site)
    for step in task.steps:
        if isinstance(step, (ir.Grasp, ir.Place)):
            raise BackendFailure("S508", f"{step.KIND} is refused: this backend walks only (K5: arm targets)")
    return names


def mark(record: dict, readiness: dict | None = None) -> dict:
    """Say in the record whose controller balanced the robot. `readiness` (the launcher's record: the graph compiled,
    when the robot was enabled) is kept as readiness, never as evidence of a task outcome (0051 V7)."""
    backend = record.setdefault("backend", {})
    backend["kind"] = BACKEND_KIND
    backend["controller"] = {"name": CONTROLLER_NAME, "kind": "external"}
    if readiness is not None:
        backend["controller"]["readiness"] = {**readiness, "note": "readiness, not evidence of a task outcome"}
    return record


def execute(task: ir.Task, bindings: dict[str, str], site: dict, ops, stop: Stop | None = None,
            readiness: dict | None = None) -> dict:
    return mark(g1.execute(task, bindings, site, ops, stop, refuse_with=refuse), readiness)
