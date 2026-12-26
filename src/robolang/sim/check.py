"""
Authoring-time world checks (`robolang validate --world`, spec/simulation-v1.0.md section 11).

The failures a run would certainly hit that depend only on the task, the world's robot profiles and sensors, and the
bindings, never on the state during the run. A 1.3 plan is a straight line, so a plan with one of these can never
succeed in this world. A branching plan (RoboLang 1.4) is checked path by path as straight lines (decision 0027 B6):
a step of a branch is an error on every path through that branch. Nothing is executed and no state is read.
"""

from __future__ import annotations
from dataclasses import dataclass

from .. import ir
from .actions import action_problems
from .charge import charge_problems
from .taught import learned_problems
from .choice import choice_problems
from .clock import clock_problems
from ..measured import PERSON
from .executor import _sensor_id
from .force import contact_problems, step_problems
from .interrupt import interrupt_problems
from .messages import message_problems
from .regions import limit_problems, separation_problems
from .world import World


@dataclass(frozen=True)
class Finding:
    """
    A certain run failure. `where` is ("safety", i), ("steps", i) or ("goal", i): the task's i-th limit, top-level plan
    step or goal condition, from 0. `label` is the step's path label (ir.walk) when it is inside a branch, else "".
    """

    code: str
    message: str
    where: tuple[str, int]
    label: str = ""


def _speed(value, unit: str) -> str:
    return f"{ir.decimal_text(value)} {unit}"


def check_task(task: ir.Task, world: World) -> list[Finding]:
    """Every certain failure of `task` against `world` under the world's bindings (load_world applied --bind)."""
    bound = dict(world.task.bindings)
    robots = [bound[p.name] for p in task.parameters if p.type == "robot"]
    findings = []
    for index, limit in enumerate(task.safety):  # section 4.3, but every limit, not only the first that fails
        if isinstance(limit, ir.RegionLimit):  # section 15.3, every problem
            problems = limit_problems(task, world, bound, limit)
            findings += [Finding(p.code, p.message, ("safety", index)) for p in problems]
            continue
        if isinstance(limit, ir.SeparationLimit):  # RoboLang 2.9 (decision 0055 X5): S003 for a robot that moves
            findings += [Finding(p.code, p.message, ("safety", index))
                         for p in separation_problems(task, world, bound, limit)]
            continue
        if isinstance(limit, ir.ContactLimit):  # RoboLang 2.10 (decision 0056 F3): S003 for a robot that acts
            findings += [Finding(p.code, p.message, ("safety", index))
                         for p in contact_problems(task, world, bound, limit)]
            continue
        unit = limit.limit.unit
        if unit is None:
            continue
        for robot in robots:
            speeds = {s.unit: s.value for s in world.robots[robot].max_speed}
            if unit not in speeds:
                declared = ", ".join(sorted(speeds)) or "none"
                findings.append(Finding("S002", f"max_speed is in {unit}, but robot '{robot}' declares no maximum "
                                                f"in {unit} (its units: {declared})", ("safety", index)))
                break
            if limit.limit.value > speeds[unit]:
                findings.append(Finding("S001", f"max_speed {_speed(limit.limit.value, unit)} is above the maximum "
                                                f"of robot '{robot}' ({_speed(speeds[unit], unit)})",
                                        ("safety", index)))
                break
    # section 16.3 (RoboLang 1.8), section 17.3 (RoboLang 1.9, K3), section 19.3 (RoboLang 2.1, S011) and section 21.3
    # (RoboLang 2.3, S273) and section 22.3 (RoboLang 2.4, S012, S013), every problem
    for problem in (*step_problems(task, world, bound), *action_problems(task, world, bound),
                    *clock_problems(task, world, bound),
                    *message_problems(task, world), *choice_problems(task, world, bound),
                    *charge_problems(task, world, bound), *learned_problems(task, world, bound),
                    *interrupt_problems(task, world, bound)):
        if problem.goal is not None:
            findings.append(Finding(problem.code, problem.message, ("goal", problem.goal)))
            continue
        if problem.precondition is not None:
            findings.append(Finding(problem.code, problem.message, ("preconditions", problem.precondition - 1)))
            continue
        findings.append(_finding(problem.code, problem.message, problem.label))
    for label, step in ir.walk_task(task):  # section 4.5; every step of every branch, each reported once
        problem = _step_problem(task, world, bound, step)
        if problem:
            findings.append(_finding(problem[0], problem[1], label))
    return findings


def _finding(code: str, message: str, label: str) -> Finding:
    """
    The finding of a problem at `label`. A step of an interrupt (RoboLang 2.11) has the label `i1.2` (the second step of
    the first interrupt) and a finding is at ("interrupts", 0) with that label; the condition of an interrupt is `i1`.
    """
    if label.startswith("i"):
        nested = "." in label
        return Finding(code, f"{message} (on path {_branch_of(label)})" if nested and label.count(".") > 1 else message,
                       ("interrupts", int(label[1:].split(".")[0]) - 1), label)
    nested = "." in label
    return Finding(code, f"{message} (on path {_branch_of(label)})" if nested else message,
                   ("steps", int(label.split(".")[0]) - 1), label if nested else "")


def _branch_of(label: str) -> str:
    """The innermost branch a step is in, as a path label: "3.else.2.then.1" -> "3.else.2.then"."""
    return label.rsplit(".", 1)[0]


def _step_problem(task: ir.Task, world: World, bound: dict[str, str], step: ir.Step):
    """(code, message) if `step` certainly fails in this world, else None."""
    if getattr(step, "robot", None) is not None and step.robot not in bound:
        return None  # RoboLang 2.3: the robot is bound by a `choose`; the step is checked when it runs
    if isinstance(step, ir.Grasp) and not world.robots[bound[step.robot]].gripper:
        return "S211", f"robot '{bound[step.robot]}' has no gripper"
    if isinstance(step, (ir.Inspect, ir.Measure, ir.ReadPerson)):
        robot, sensor_id = bound[step.robot], _sensor_id(task, bound, step.sensor)
        sensor = world.sensors.get(sensor_id)
        if sensor is None:
            return "S231", f"sensor '{sensor_id}' is not declared in the world"
        if sensor.robot != robot:
            mounted = f"mounted on '{sensor.robot}'" if sensor.robot else "not mounted on any robot"
            return "S231", f"sensor '{sensor_id}' is {mounted}, not on robot '{robot}'"
        if isinstance(step, ir.Measure) and sensor.measure(step.reading) is None:
            return "S234", f"sensor '{sensor_id}' does not measure {step.reading} (world file 1.2 'measures')"
        if isinstance(step, ir.ReadPerson) and sensor.measure(PERSON) is None:  # RoboLang 2.9 (decision 0055 X2)
            return "S234", f"sensor '{sensor_id}' does not detect people (no 'person_distance' in its 'measures')"
    return None
