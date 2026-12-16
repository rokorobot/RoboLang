"""
The robot's own charge in a world (RoboLang 2.4, decision 0048; spec/simulation-v1.0.md section 22), and its forecasts
(RoboLang 2.12, decision 0058; section 30): a forecast a robot has none of, or does not cover, is an unknown one (S239,
S012) as a charge it does not have is.

A robot has a charge in `%` (world file 1.9: `charge`, a value and an optional uncertainty), or none, which is an
unknown charge. The charge changes only by the scheduled `charge_events` of the world: there is no drain and no charging
model, and `do r charge charger` changes no reading (S4, open point 7). A reading of an unknown charge fails the step
(S239), which fails closed. This module holds what depends only on the task and the world: the checks S012 and S013 that
run before the run reaches `AUTHORIZED` and in `validate --world` (open point 3), and the text of a reading.
"""

from __future__ import annotations
from decimal import Decimal

from .. import ir
from ..measured import compare_intervals, reading_interval
from .actions import ActionProblem
from .values import duration_ms_of
from .world import FACT_CHARGE, Charge, World

NO_CHARGE = "S239"  # a reading of a charge the robot does not have: the step fails (fails closed)
UNKNOWN_CHARGE = "S012"  # a reading of a robot that never has a charge, with no fallback: fails before the run
NEVER_MET = "S013"  # a wait that no charge the world ever gives can meet, with no fallback: fails before the run


def _ends_in_fail(handler: tuple[ir.Step, ...] | None) -> bool:
    """No handler, or one that always ends in `fail`: there is no fallback for the step (the rule of E329)."""
    return handler is None or not handler or isinstance(handler[-1], ir.Fail)


def _required(condition: ir.Condition):
    """The comparisons a condition requires: the condition itself or the members of an `and` (not under `or`/`not`)."""
    if isinstance(condition, ir.And):
        for inner in condition.conditions:
            yield from _required(inner)
    elif isinstance(condition, ir.Compare):
        yield condition


def _values(world: World, robot: str, until_ms: Decimal) -> list[Charge]:
    """Every charge the world gives `robot` up to `until_ms`: the one it starts with, then each scheduled event."""
    start = world.robots[robot].charge
    given = [] if start is None else [start]
    return given + [e.value for e in world.events if e.fact == FACT_CHARGE and e.target == robot
                    and e.at_ms <= until_ms]


def _places(world: World, task: ir.Task, bound: dict[str, str]) -> dict[str, set[str]]:
    """Where each robot may be at a look: its start, then the target of each move (every move of a branch adds one)."""
    return {robot: {world.robots[robot].location} for robot in set(bound.values()) if robot in world.robots}


def charge_problems(task: ir.Task, world: World, bound: dict[str, str],
                    elapsed_ms: Decimal = Decimal(0)) -> list[ActionProblem]:
    """
    S012 and S013 (decision 0048 S4, open point 3): a step of the plan's own sequence that cannot work in this world and
    has no fallback fails before the run.

    - S012: a `measure r charge`, or a `wait until robot_charge r ...`, of a robot that has no charge and is given none
      by any event. Its reading is unknown at every look.
    - S013: a `wait until robot_charge r OP T` (alone or as a member of an `and`) that none of the charges the world
      gives the robot, up to the end of the wait, can ever meet.

    "No fallback" is no failure handler, or one that always ends in `fail`. Only a step that every run reaches is
    checked (one in the plan's own sequence, not in an `if` branch or a handler), as K3 does for the clock, and only in
    the first run of a mission: a later run starts from a world that the runs before it have changed. The latest a wait
    can start is after every earlier `wait for` and every earlier `wait until` ran to its timeout.
    """
    if elapsed_ms:
        return []
    problems: list[ActionProblem] = []
    latest = Decimal(0)  # the latest simulated time the next step can start
    where = _places(world, task, bound)
    for index, (label, step) in enumerate(ir.walk_task(task), start=1):
        if "." in label:  # a step in a branch, a handler or an interrupt: a move there may or may not happen
            if isinstance(step, ir.Move) and step.robot in bound and bound[step.robot] in where \
                    and not label.startswith("i") and step.target in bound:
                where[bound[step.robot]].add(bound[step.target])
            continue
        if isinstance(step, ir.ReadCharge) and _ends_in_fail(step.orelse):
            robot = bound.get(step.robot)
            if robot is not None and not _values(world, robot, Decimal("Infinity")):
                problems.append(ActionProblem(
                    UNKNOWN_CHARGE, f"'measure {step.robot} charge': robot '{robot}' has no charge in this world and "
                                    "no scheduled event gives it one, so the reading is unknown and the step fails "
                                    "closed", robot, index, label))
        elif isinstance(step, ir.ReadForecast) and _ends_in_fail(step.orelse):
            problem = _forecast_problem(world, bound, step, where, index, label)
            if problem is not None:
                problems.append(problem)
        elif isinstance(step, ir.Move) and step.robot in bound:
            robot, target = bound[step.robot], bound.get(step.target)
            if robot in where and target is not None:
                where[robot] = {target}
        elif isinstance(step, ir.WaitFor):
            latest += duration_ms_of(step.duration)
        elif isinstance(step, ir.WaitUntil):
            end = latest + duration_ms_of(step.timeout)
            if _ends_in_fail(step.orelse):
                problems += _wait_problems(step, world, bound, index, label, end)
            latest = end
        elif isinstance(step, ir.Together):  # RoboLang 2.8: the block ends when its longest branch does
            latest += max(_branch_wait_ms(branch) for branch in step.branches)
    return problems


def _forecast_problem(world: World, bound: dict[str, str], step: ir.ReadForecast, where: dict[str, set[str]],
                      index: int, label: str) -> ActionProblem | None:
    """
    S012 for a forecast (RoboLang 2.12, decision 0058 P6): a `measure r charge_needed ...` or `runtime_left` of a robot
    that has no forecast, no estimate of that kind, or no entry for the route from any place it may be at, with no
    fallback. The read is unknown at every look, so the task is refused before anything moves.
    """
    robot = bound.get(step.robot)
    if robot is None or robot not in world.robots:
        return None
    forecast = world.robots[robot].forecast
    text = f"'measure {step.robot} {step.reading}"
    if step.reading == "runtime_left":
        if forecast is not None and forecast.runtime_left is not None:
            return None
        why = "has no runtime forecast"
    else:
        stops = tuple(bound.get(stop) for stop in step.via)
        target = bound.get(step.to)
        if target is None or None in stops:
            return None
        text += f" to {step.to}" + (f" via {', '.join(step.via)}" if step.via else "")
        if forecast is not None and any(forecast.route(origin, target, stops) is not None for origin in where[robot]):
            return None
        why = "has no forecast" if forecast is None else "has no forecast for this route from where it is"
    return ActionProblem(UNKNOWN_CHARGE, f"{text}': robot '{robot}' {why}, so the reading is unknown and the step "
                                         "fails closed", robot, index, label)


def _branch_wait_ms(steps: tuple[ir.Step, ...]) -> Decimal:
    """The longest the waits that every run of a branch reaches can take: `wait for`, `wait until` to its timeout."""
    total = Decimal(0)
    for step in steps:
        if isinstance(step, ir.WaitFor):
            total += duration_ms_of(step.duration)
        elif isinstance(step, ir.WaitUntil):
            total += duration_ms_of(step.timeout)
    return total


def _wait_problems(step: ir.WaitUntil, world: World, bound: dict[str, str], index: int, label: str,
                   end_ms: Decimal) -> list[ActionProblem]:
    problems: list[ActionProblem] = []
    for atom in _required(step.condition):
        if not isinstance(atom.left, ir.LiveCharge) or atom.left.robot not in bound \
                or not isinstance(atom.right, ir.QuantityLit):
            continue
        robot = bound[atom.left.robot]
        given = _values(world, robot, end_ms)
        text = f"'wait until robot_charge {atom.left.robot} {atom.op} {ir.decimal_text(atom.right.value)} %'"
        if not _values(world, robot, Decimal("Infinity")):
            problems.append(ActionProblem(
                UNKNOWN_CHARGE, f"{text}: robot '{robot}' has no charge in this world and no scheduled event gives "
                                "it one, so the wait never sees a value and times out", robot, index, label))
            continue
        limit = reading_interval(atom.right.value, Decimal(0), atom.right.unit)
        if not any(compare_intervals(atom.op, reading_interval(c.value, c.uncertainty, "%"), limit) is True
                   for c in given):
            problems.append(ActionProblem(
                NEVER_MET, f"{text}: no charge that this world gives robot '{robot}' by the end of the wait meets it "
                           "(the charge changes only by the scheduled charge events), so the wait would time out",
                robot, index, label))
    return problems
