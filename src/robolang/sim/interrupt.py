"""
Interrupts against a world (RoboLang 2.11, decision 0057; spec/simulation-v1.0.md section 29).

An interrupt is a task clause `interrupt when CONDITION { STEPS }`: the first instant the condition becomes true while
the plan runs, the running step is cut and the interrupt's steps run (I1, I3). This module holds what depends only on
the task and the world, and the codes of a run:

- the checks before the run (open point 4 of docs/plans/bench-20-interrupt.md): an interrupt on a fact that can never be
  known is refused, as a wait on the same fact is. A sensor the condition reads is not declared or not on the robot
  (S231), is not available (S232) or has an unknown availability (S233) and no event ever makes it available; a robot
  whose charge it reads has none and no event gives it one (S012); a message channel the world does not declare (S011,
  in `messages.py`); a clock reading in a world with no clock (S237). The steps of an interrupt are checked like a
  handler's (S006 to S009, S211, ...) by the checks of every step, which read `ir.walk_task`;
- S276: an interrupt reached its end, and the task's goal does not hold (I6);
- S277: a person is read by a robot that an interrupt cut between places (I5, open point 6): it reads nothing.
"""

from __future__ import annotations
from decimal import Decimal

from .. import ir
from .actions import ActionProblem
from .charge import UNKNOWN_CHARGE, _values
from .world import World

INTERRUPTED = "S276"  # an interrupt reached its end and the goal was not reached (provisional name of the plan: kept)
READS_NOTHING = "S277"  # a robot that was cut between places reads no person
NO_CLOCK = "S237"  # the code of a clock reading in a world with no clock (RoboLang 1.9)
BETWEEN = "(between places)"  # where a robot is after an interrupt cut its move (I5); shown as null in a record
FACT_SENSOR = "sensor_available"  # the fact of an event that changes a sensor's availability


def atoms(condition: ir.Condition):
    """The comparison and sensor atoms of a condition, in order (the ones that read something live)."""
    stack = [condition]
    while stack:
        node = stack.pop()
        if isinstance(node, (ir.And, ir.Or)):
            stack.extend(reversed(node.conditions))
        elif isinstance(node, ir.Not):
            stack.append(node.condition)
        else:
            yield node


def _sensor_problem(world: World, name: str, robot: str | None, what: str) -> tuple[str, str] | None:
    sensor = world.sensors.get(name)
    if sensor is None:
        return "S231", f"{what}: sensor '{name}' is not declared in the world"
    if robot is not None and sensor.robot != robot:
        mounted = f"mounted on '{sensor.robot}'" if sensor.robot else "not mounted on any robot"
        return "S231", f"{what}: sensor '{name}' is {mounted}, not on robot '{robot}'"
    if sensor.available is True or any(e.fact == FACT_SENSOR and e.target == name and e.value is True
                                       for e in world.events):
        return None
    if sensor.available is None:
        return "S233", f"{what}: the availability of sensor '{name}' is unknown and no event makes it available"
    return "S232", f"{what}: sensor '{name}' is not available and no event makes it available"


def interrupt_problems(task: ir.Task, world: World, bound: dict[str, str]) -> list[ActionProblem]:
    """
    Every interrupt whose condition reads a fact that can never be known in this world (decision 0057 I3: unknown is
    never true, so such an interrupt could never fire, and a stop that cannot fire is refused, not dropped). The
    problems are in the order the interrupts are written; the label of each is `i1`, `i2`, ... A robot or sensor a
    `choose` binds is not checked.
    """
    problems = []
    for number, interrupt in enumerate(task.interrupts or (), start=1):
        label = f"i{number}"
        for node in atoms(interrupt.condition):
            if not isinstance(node, ir.Compare):
                continue
            found = None
            left = node.left
            if isinstance(left, ir.LivePerson) and left.robot in bound and left.sensor in bound:
                found = _sensor_problem(world, bound[left.sensor], bound[left.robot], f"'interrupt when "
                                        f"person_distance {left.robot} using {left.sensor}'")
            elif isinstance(left, ir.LiveReading) and left.sensor in bound:
                found = _sensor_problem(world, bound[left.sensor], None, f"'interrupt when {left.reading} of "
                                        f"{left.obj} using {left.sensor}'")
            elif isinstance(left, ir.LiveCharge) and left.robot in bound:
                robot = bound[left.robot]
                if not _values(world, robot, Decimal("Infinity")):
                    found = UNKNOWN_CHARGE, (f"'interrupt when robot_charge {left.robot}': robot '{robot}' has no "
                                             "charge in this world and no scheduled event gives it one, so the "
                                             "condition is never known and could never fire")
            elif isinstance(left, ir.LiveClock) and left.reading == "time" and world.clock is None:
                found = NO_CLOCK, "'interrupt when clock_time': the world has no clock, so the condition is never known"
            if found is not None:
                problems.append(ActionProblem(found[0], found[1], None, None, label))
    return problems
