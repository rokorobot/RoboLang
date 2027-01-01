"""
The mapping from RoboLang 1.3 tasks to RoboLang Core 0.1 (docs/plans/goals-and-core-bridge.md).

Shared by the Core-shaped outcome of a simulated run and by `export-goal`, so that both give the
same identifiers and the same triples for one goal.

- A world entity ID becomes a Core identifier by prefix: object `box1` -> `rl:thing:box1`,
  location `table` -> `rl:place:table`, robot `arm1` -> `rl:robot:arm1` (plan decision Q5).
- A goal is exportable when it is a conjunction of outcome atoms: `object_at` and `robot_at`
  -> `located_in`, `holding` -> `carried_by` (Core 0.1 section 5.2). Top-level goal entries
  and explicit `and` operands have the same meaning and are flattened in source order. Any
  other condition (`or`, `not`, `robot_ready`, ...) is valid locally but has no Core form
  (plan decision Q3). Flattened outcome atom i is Core success criterion i.
- Simulated time t (ms from the start of the run) becomes a Core time counted from SIM_EPOCH.
"""

from __future__ import annotations
from collections.abc import Mapping
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from decimal import ROUND_FLOOR, Decimal

from . import ir
from .core import time_ms

CORE_KIND = {"robot": "robot", "object": "thing", "location": "place", "region": "region", "sensor": "sensor"}
SIM_EPOCH = datetime(2000, 1, 1, tzinfo=timezone.utc)  # Core time of simulated t = 0
MAX_STATE_LABEL_LEN = 128  # Core 0.3 (decision 0063 R1)


def valid_state_label(label: str) -> bool:
    """Core 0.3 `state_label`: 1 to 128 Unicode characters with no control characters (U+0000..U+001F, U+007F)."""
    return 1 <= len(label) <= MAX_STATE_LABEL_LEN and not any(ord(ch) < 0x20 or ord(ch) == 0x7F for ch in label)


def core_id(param_type: str, entity_id: str) -> str:
    """The Core identifier of a world entity bound to a parameter of `param_type`."""
    return f"rl:{CORE_KIND[param_type]}:{entity_id}"


def core_time(t_ms: Decimal | int) -> str:
    """Simulated time as a Core 0.1 time (RFC 3339, UTC, millisecond precision, rounded down)."""
    ms = int(Decimal(t_ms).to_integral_value(rounding=ROUND_FLOOR))
    t = SIM_EPOCH + timedelta(milliseconds=ms)
    return t.strftime("%Y-%m-%dT%H:%M:%S.") + f"{t.microsecond // 1000:03d}Z"


def core_time_after(time: str, delta_ms: int) -> str:
    """A Core time `delta_ms` after the Core time `time`, in the millisecond form of `core_time`."""
    total = time_ms(time) + delta_ms
    t = datetime.fromtimestamp(total // 1000, tz=timezone.utc)
    return t.strftime("%Y-%m-%dT%H:%M:%S.") + f"{total % 1000:03d}Z"


@dataclass(frozen=True)
class Triple:
    subject: str
    property: str  # located_in, carried_by, or (Core 0.3) in_state
    value: str

    def as_dict(self) -> dict:
        return {"subject": self.subject, "property": self.property, "value": self.value}


class NotExportable(ValueError):
    """The goal has a condition without a Core form. `index` counts goal conditions from 1. `code` is the X6xx code."""

    code = "X601"

    def __init__(self, index: int, kind: str):
        super().__init__(f"goal condition {index} ('{kind}') has no RoboLang Core 0.1 form")
        self.index = index
        self.kind = kind


def triple_of(condition: ir.Condition, bindings: dict[str, str],
              param_types: Mapping[str, str] | None = None) -> Triple | None:
    """
    The Core triple an outcome atom states, with parameters replaced by bound IDs; None for other conditions.
    When `param_types` is supplied (Core 0.3, decision 0063 R1), `ir.InState` maps to an `"in_state"` triple
    whose subject uses the bound target's parameter type (`object` -> `rl:thing:...`, `location` -> `rl:place:...`).
    """
    if isinstance(condition, ir.ObjectAt):
        return Triple(core_id("object", bindings[condition.obj]), "located_in",
                      core_id("location", bindings[condition.location]))
    if isinstance(condition, ir.RobotAt):
        return Triple(core_id("robot", bindings[condition.robot]), "located_in",
                      core_id("location", bindings[condition.location]))
    if isinstance(condition, ir.Holding):
        return Triple(core_id("object", bindings[condition.obj]), "carried_by",
                      core_id("robot", bindings[condition.robot]))
    if isinstance(condition, ir.InState) and param_types is not None and condition.target in param_types:
        return Triple(core_id(param_types[condition.target], bindings[condition.target]),
                      "in_state", condition.label)
    return None


def flatten_atoms(conditions: tuple[ir.Condition, ...], *,
                  allow_in_state: bool = False) -> tuple[ir.Condition, ...]:
    """The outcome atoms of goal conditions in semantic order, flattening conjunctions; reject every other form."""

    def flatten(condition: ir.Condition):
        if isinstance(condition, ir.And):
            for child in condition.conditions:
                yield from flatten(child)
        else:
            yield condition

    admitted = (ir.ObjectAt, ir.RobotAt, ir.Holding, ir.InState) if allow_in_state \
        else (ir.ObjectAt, ir.RobotAt, ir.Holding)
    atoms = tuple(atom for condition in conditions for atom in flatten(condition))
    for index, condition in enumerate(atoms, start=1):
        if not isinstance(condition, admitted):
            raise NotExportable(index, condition.KIND)
    return atoms


def path_goals(task: ir.Task) -> list[tuple[str, tuple[ir.Condition, ...] | None]]:
    """
    The effective goal of every path of the plan (decision 0027 B2): (label, conditions), or None as the
    conditions of a path that ends in `fail`. The label is "then", "else/then", ... and "" for no `if` at all; a step
    with a failure handler (RoboLang 1.5, decision 0033) has the sides "ok" (it succeeded) and "failed" (its handler).
    """
    out: list[tuple[str, tuple[ir.Condition, ...] | None]] = []

    def walk(steps, goal, label):
        for i, step in enumerate(steps):
            if isinstance(step, ir.Fail):
                out.append((label, None))
                return
            handler = ir.handler_of(step)
            if isinstance(step, ir.If) or handler is not None:
                sides = (("then", step.then, step.goal_then), ("else", step.orelse, step.goal_else)) \
                    if isinstance(step, ir.If) else (("ok", (), None), ("failed", handler, None))
                for side, body, branch_goal in sides:
                    walk((*body, *steps[i + 1:]), goal + (branch_goal or ()), f"{label}/{side}" if label else side)
                return
        out.append((label, goal))

    walk(task.steps, task.goal or (), "")
    return out


def distinct_path_goals(task: ir.Task) -> list[tuple[str, tuple[ir.Condition, ...] | None]]:
    """
    The distinct effective goals of the plan's paths, as `path_goals` gives them but each goal once, with the label of
    the first path (depth-first, `then` before `else`, `ok` before `failed`) that has it. Linear in the plan, not in
    its paths: every step with a failure handler doubles the paths, so a plan of 40 handled steps has 2^40 of them
    (erratum W2); the walk is memoised on the position in the plan, what follows it, and the goal so far.
    """
    memo: dict = {}
    alive: list = []  # keeps every sequence used in a key alive, so an id() is never reused within this walk

    def walk(seq, i, cont, goal):
        alive.append(seq)
        key = (id(seq), i, tuple((id(s), j) for s, j in cont), goal)
        if key in memo:
            return memo[key]
        result: list = []
        while True:
            if i >= len(seq):
                if not cont:
                    result = [("", goal)]
                    break
                (seq, i), cont = cont[-1], cont[:-1]
                continue
            step = seq[i]
            if isinstance(step, ir.Fail):
                result = [("", None)]
                break
            handler = ir.handler_of(step)
            if isinstance(step, ir.If) or handler is not None:
                sides = (("then", step.then, step.goal_then), ("else", step.orelse, step.goal_else)) \
                    if isinstance(step, ir.If) else (("ok", (), None), ("failed", handler, None))
                rest = cont + ((seq, i + 1),)
                seen: set = set()
                for side, body, branch_goal in sides:
                    for label, g in walk(tuple(body), 0, rest, goal + tuple(branch_goal or ())):
                        if g not in seen:
                            seen.add(g)
                            result.append((f"{side}/{label}" if label else side, g))
                break
            i += 1
        memo[key] = result
        return result

    return walk(tuple(task.steps), 0, (), tuple(task.goal or ()))


class PathsDiffer(NotExportable):
    """A branching task whose paths do not all have one goal: Core 0.1 cannot state "any of" (decision 0027 B7)."""

    code = "X603"

    def __init__(self, detail: str):
        ValueError.__init__(
            self,
            f"the paths of the plan do not all have the same goal ({detail}); Core 0.1 cannot state \"any of\" "
            "goals (decision 0027 B7); Core 0.2 can: use --core 0.2",
        )
        self.index = 0
        self.kind = "paths"


def goal_atoms(task: ir.Task) -> tuple[ir.Condition, ...]:
    """
    The goal's outcome atoms in semantic order. A branching task has one only if every path has that same goal
    (B7); otherwise PathsDiffer. Raises NotExportable for a condition without a Core form.
    """
    if task.goal is None:
        raise NotExportable(0, "no goal")
    if not task.branching:
        return flatten_atoms(task.goal)
    goals = {label: None if goal is None else flatten_atoms(goal) for label, goal in distinct_path_goals(task)}
    failing = [f"path {label} ends in fail" for label, goal in goals.items() if goal is None]
    if failing:
        raise PathsDiffer(failing[0])
    first_label, first = next(iter(goals.items()))
    for label, goal in goals.items():
        if goal != first:
            raise PathsDiffer(f"path {first_label} and path {label} differ")
    return first


def goal_triples(task: ir.Task, bindings: dict[str, str]) -> tuple[Triple, ...]:
    """One triple per flattened goal atom, in order. Raise NotExportable without a Core form."""
    triples = []
    for condition in goal_atoms(task):
        triple = triple_of(condition, bindings)
        assert triple is not None  # goal_atoms admits only the three mapped outcome atom types
        triples.append(triple)
    return tuple(triples)


# -------- Core 0.2: alternatives (spec/core-v0.2.md section 7, decision 0028 C6) --------

MAX_ALTERNATIVES = 16  # decision 0028 Q2


class TooManyAlternatives(NotExportable):
    """The goal has more distinct alternatives than Core 0.2 allows (decision 0028 Q2)."""

    code = "X604"

    def __init__(self, count: int):
        ValueError.__init__(
            self, f"the goal has {count} distinct alternatives; Core 0.2 allows at most {MAX_ALTERNATIVES}")
        self.index = 0
        self.kind = "alternatives"


class NoAlternative(NotExportable):
    """Every path of the plan ends in `fail`: the goal has no alternative to reach."""

    def __init__(self):
        ValueError.__init__(self, "every path of the plan ends in fail, so the goal has no alternative")
        self.index = 0
        self.kind = "fail"


class NeedsCore02(NotExportable):
    """The goal is exportable only as two or more alternatives, which Core 0.1 cannot state (decision 0028 C8)."""

    def __init__(self, original: NotExportable, count: int):
        ValueError.__init__(
            self, f"{original}; the goal has {count} alternatives, which Core 0.1 cannot state: use --core 0.2")
        self.index, self.kind, self.code = original.index, original.kind, original.code


def alternatives_of(conditions: tuple[ir.Condition, ...], *,
                    allow_in_state: bool = False) -> list[tuple[ir.Condition, ...]]:
    """
    The alternatives (each a tuple of outcome atoms in source order) of one effective goal: a single top-level
    `or` gives one per operand, anything else is one conjunction. Raises NotExportable for any other form.
    """
    if len(conditions) == 1 and isinstance(conditions[0], ir.Or):
        try:
            return [flatten_atoms((operand,), allow_in_state=allow_in_state) for operand in conditions[0].conditions]
        except NotExportable as error:
            raise NotExportable(1, error.kind) from None  # the whole `or` is goal condition 1
    return [flatten_atoms(conditions, allow_in_state=allow_in_state)]


def goal_alternatives(task: ir.Task, bindings: dict[str, str], *,
                      allow_in_state: bool = False,
                      param_types: Mapping[str, str] | None = None) -> tuple[tuple[ir.Condition, ...], ...]:
    """
    The alternatives of the task's goal for Core 0.2/0.3 (decision 0028 C6, 0063 R1): the distinct effective goals of
    its paths, depth-first with `then` before `else` (source order); a path ending in `fail` adds none; goals with the
    same set of triples are one alternative (the first one's atom order is kept); a top-level `or` adds one
    alternative per operand. At most 16 (TooManyAlternatives). Raises NotExportable for any other condition.
    """
    if task.goal is None:
        raise NotExportable(0, "no goal")
    types = {p.name: p.type for p in task.parameters} if param_types is None else param_types
    found: dict[frozenset[Triple], tuple[ir.Condition, ...]] = {}
    for _, goal in distinct_path_goals(task):
        for atoms in () if goal is None else alternatives_of(goal, allow_in_state=allow_in_state):
            found.setdefault(frozenset(triple_of(atom, bindings, types) for atom in atoms), atoms)
    if not found:
        raise NoAlternative()
    if len(found) > MAX_ALTERNATIVES:
        raise TooManyAlternatives(len(found))
    return tuple(found.values())


def alternative_triples(task: ir.Task, bindings: dict[str, str], *,
                        allow_in_state: bool = False,
                        param_types: Mapping[str, str] | None = None) -> tuple[tuple[Triple, ...], ...]:
    """`goal_alternatives` as triples, one tuple per alternative; triple i is criterion i of that alternative."""
    types = {p.name: p.type for p in task.parameters} if param_types is None else param_types
    return tuple(
        tuple(triple_of(atom, bindings, types) for atom in atoms)
        for atoms in goal_alternatives(task, bindings, allow_in_state=allow_in_state, param_types=types)
    )
