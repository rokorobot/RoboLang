"""
Force limits against a world (RoboLang 2.10, decision 0056; spec/simulation-v1.0.md section 28).

The checks of `@safety max_contact_force F;` and of the step clause `with at most F` that depend only on the task, the
world's robot profiles and the bindings, and then what a limit means at run time. A limit is a request that the robot's
own controller keeps: nothing here measures or enforces a force (F1, F3). The checks run in this order, before
anything moves (open point 6 of docs/plans/bench-19-force.md):

- S003: a robot that acts in the task does not declare that it honours `max_contact_force` (as a region limit);
- S014: a `grasp` limit below the smallest grip force the robot declares, or a gripper that declares no range (F4;
  a robot with no gripper is S211 at the grasp, as without a limit; a limit above the robot's largest force is not
  refused, point 3);
- S015: a `do` limit on an action that does not take a force limit (F5).

A refusal is never handled by an `else`. At run time a grasp fails with S274 when the object's hidden `grip_needed` is
above the limit (or above the robot's largest force, when a limit is given) and a declared action with S275 when the
object's hidden `press_force_needed` is above the limit; exactly at the limit holds, and an object with no hidden force
is never stopped (points 7, 9). `else` handles both stops.
"""

from __future__ import annotations
from decimal import Decimal

from .. import ir
from ..measured import convert
from .actions import ActionProblem
from .regions import RegionProblem
from .world import World

GRIP_DECLINED = "S014"  # a grip limit below the range, or a gripper with no range (a refusal, never handled)
NO_FORCE_ACTION = "S015"  # a limit on an action that takes none (a refusal, never handled)
GRIP_STOPPED = "S274"  # the grip cannot hold the object within the limit (a run-time failure, handled by `else`)
PRESS_STOPPED = "S275"  # the action stopped at its limit and did not reach its state (handled by `else`)


def newtons(quantity: ir.Quantity) -> Decimal:
    """A force limit in N, exactly (1 kN = 1000 N)."""
    return convert(quantity.value, quantity.unit, "N")


def shown(quantity: ir.Quantity) -> str:
    return f"{ir.decimal_text(newtons(quantity))} N"


def _actors(task: ir.Task, bound: dict[str, str]) -> list[str]:
    """The robots that move, grasp, place or do something in the task, on any path, in parameter order."""
    steps = [step for _, step in ir.walk(task.steps)]
    return [bound[p.name] for p in task.parameters if p.type == "robot" and any(
        isinstance(s, (ir.Move, ir.Grasp, ir.Place, ir.Do)) and s.robot == p.name for s in steps)]


def contact_problems(task: ir.Task, world: World, bound: dict[str, str],
                     limit: ir.ContactLimit) -> list[RegionProblem]:
    """S003 (decision 0056 F3): every robot that acts must declare that it honours `max_contact_force`."""
    return [RegionProblem("S003", f"robot '{robot}' acts in this task but does not declare that it honours "
                                  f"{limit.kind} (its 'honours': {', '.join(world.robots[robot].honours) or 'none'})",
                          robot)
            for robot in _actors(task, bound) if limit.kind not in world.robots[robot].honours]


def grip_problem(world: World, robot: str, limit: ir.Quantity) -> str | None:
    """Why `robot` cannot be asked to grip with at most `limit` (S014), or None. No gripper: S211 at the grasp."""
    profile = world.robots[robot]
    if not profile.gripper:
        return None
    if profile.grip_force is None:
        return f"robot '{robot}' has a gripper but declares no grip force range, so a grip limit cannot be checked"
    if newtons(limit) < profile.grip_force.minimum:
        return (f"a grip limit of {shown(limit)} is below the smallest grip force robot '{robot}' declares "
                f"({ir.decimal_text(profile.grip_force.minimum)} N)")
    return None


def press_problem(world: World, robot: str, action: str) -> str | None:
    """Why `action` of `robot` cannot be asked to stop at a force (S015), or None. An undeclared action is S006."""
    declared = world.robots[robot].action(action)
    if declared is None or declared.force_limit:
        return None
    return f"action '{action}' of robot '{robot}' does not take a force limit"


def step_problems(task: ir.Task, world: World, bound: dict[str, str]) -> list[ActionProblem]:
    """Every S014 (in step order) and then every S015 of the task's `with at most` clauses."""
    found: dict[str, list[ActionProblem]] = {GRIP_DECLINED: [], NO_FORCE_ACTION: []}
    for index, (label, step) in enumerate(ir.walk(task.steps), start=1):
        if not isinstance(step, (ir.Grasp, ir.Do)) or step.limit is None or step.robot not in bound:
            continue  # a robot a `choose` binds is checked when the step runs
        robot = bound[step.robot]
        if isinstance(step, ir.Grasp):
            message = grip_problem(world, robot, step.limit)
            code = GRIP_DECLINED
        else:
            message = press_problem(world, robot, step.action)
            code = NO_FORCE_ACTION
        if message is not None:
            found[code].append(ActionProblem(code, message, robot, index, label))
    return found[GRIP_DECLINED] + found[NO_FORCE_ACTION]


def grip_stops(world: World, robot: str, obj: str, limit: ir.Quantity) -> bool:
    """True when the grip cannot hold `obj` within `limit` (and within what the robot can make): S274."""
    needed = world.objects[obj].grip_needed
    if needed is None:
        return False
    effective = newtons(limit)
    profile = world.robots[robot].grip_force
    if profile is not None:
        effective = min(effective, profile.maximum)
    return needed > effective


def press_stops(world: World, target: str, limit: ir.Quantity) -> bool:
    """True when the action stops at its limit (S275): the object's hidden `press_force_needed` is above it."""
    obj = world.objects.get(target)
    return obj is not None and obj.press_force_needed is not None and obj.press_force_needed > newtons(limit)
