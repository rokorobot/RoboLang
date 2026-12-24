"""
Taught skills and learned checks in a world (RoboLang 2.13, decision 0059; spec/simulation-v1.0.md section 31).

A taught skill is a declared action whose world entry lists its versions (world file 1.14). A version the world does not
list is S016 (checked with the other `do` problems in `actions.py`); a `do` of a version that is not approved fails when
it is reached with S278 (the executor). A learned check is a sensor with `learned`: it reports a label only for the
things it learned on; any other thing gives no reading (S239), which fails closed. This module holds the one check that
depends only on the task and the world, and that runs before the run reaches `AUTHORIZED` and in `validate --world`:
S012 for a read that can never succeed.
"""

from __future__ import annotations
from decimal import Decimal

from .. import ir
from .actions import ActionProblem
from .charge import UNKNOWN_CHARGE, _ends_in_fail
from .world import World


def learned_problems(task: ir.Task, world: World, bound: dict[str, str],
                     elapsed_ms: Decimal = Decimal(0)) -> list[ActionProblem]:
    """
    S012 (decision 0059 T5, as 0058 P6 does for a forecast): a `measure r label of x using s` of a learned sensor `s`
    that did not learn `x`, with no fallback. Its reading is unknown at every look, so the task is refused before
    anything moves. Only a step that every run reaches is checked (one in the plan's own sequence, not in an `if`
    branch or a handler), and only in the first run of a mission.
    """
    if elapsed_ms:
        return []
    problems: list[ActionProblem] = []
    for index, (label, step) in enumerate(ir.walk_task(task), start=1):
        if "." in label or not isinstance(step, ir.Measure) or not _ends_in_fail(step.orelse):
            continue
        sensor_id = bound[step.sensor] if task.typed_sensors and step.sensor in bound else step.sensor
        sensor = world.sensors.get(sensor_id)
        thing = bound.get(step.obj)
        if sensor is None or sensor.learned is None or thing is None or thing in sensor.learned.on:
            continue
        problems.append(ActionProblem(
            UNKNOWN_CHARGE, f"'measure {step.robot} {step.reading} of {step.obj} using {step.sensor}': sensor "
                            f"'{sensor_id}' learned on {', '.join(sensor.learned.on)} and not on '{thing}', so the "
                            "reading is unknown and the step fails closed",
            bound.get(step.robot), index, label))
    return problems
