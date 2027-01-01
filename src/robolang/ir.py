"""
Versioned task IR for RoboLang (spec/ir-schema-v1.0.md; schema 1.1 for RoboLang 1.2: ir-schema-v1.1.md;
schema 1.2 for RoboLang 1.3: ir-schema-v1.2.md; schema 1.3 for RoboLang 1.4: ir-schema-v1.3.md; schema 1.4 for
RoboLang 1.5: ir-schema-v1.4.md; schema 1.5 for RoboLang 1.6: ir-schema-v1.5.md; schema 1.6 for
RoboLang 1.7: ir-schema-v1.6.md; schema 1.7 for RoboLang 1.8: ir-schema-v1.7.md; schema 1.8 for RoboLang 1.9:
ir-schema-v1.8.md). RoboLang 2.0 keeps Task IR 1.8 for its tasks and adds the Mission IR 1.0 document
(`robolang.mission-ir`, spec/mission-ir-v1.0.md), which holds the tasks and the missions of a file. RoboLang 2.1 has
Task IR 1.9 (ir-schema-v1.9.md: the condition `message_received`) and, for a file with a mission, Mission IR 1.1.
RoboLang 2.2 has Task IR 1.10 (ir-schema-v1.10.md: the kinds fill, confidence, pressure and count) and Mission IR 1.2.
RoboLang 2.3 has Task IR 1.11 (ir-schema-v1.11.md: the step `choose`) and Mission IR 1.3.
RoboLang 2.4 has Task IR 1.12 (ir-schema-v1.12.md: the step `read_charge` and the operand `charge`) and Mission IR 1.4.
RoboLang 2.5 keeps Task IR 1.12 and has Mission IR 1.5 (mission-ir-v1.0.md: a `repeat` may hold a `trigger`).
RoboLang 2.6 has Task IR 1.13 (ir-schema-v1.13.md: the step `let`, a `template`, a `binding` on `message_received`)
and Mission IR 1.6.
RoboLang 2.7 has Task IR 1.14 (ir-schema-v1.14.md: a `day` on a time literal, the `date` operand, the reading
`date`, the unit `d`) and Mission IR 1.7 (an `every` trigger may start on a day and run every `d`).
RoboLang 2.8 has Task IR 1.15 (ir-schema-v1.15.md: the step `together`) and Mission IR 1.8.
RoboLang 2.9 has Task IR 1.16 (ir-schema-v1.16.md: the step `read_person`, the operand `person` and the safety kind
`min_person_distance`) and Mission IR 1.9.
RoboLang 2.10 has Task IR 1.17 (ir-schema-v1.17.md: a `limit` on the steps `grasp` and `do`, and the safety kind
`max_contact_force`) and Mission IR 1.10.
RoboLang 2.11 has Task IR 1.18 (ir-schema-v1.18.md: a task's `interrupts`, and the step `resume`) and Mission IR 1.11.
RoboLang 2.12 has Task IR 1.19 (ir-schema-v1.19.md: the step `read_forecast`) and Mission IR 1.12.
RoboLang 2.13 has Task IR 1.20 (ir-schema-v1.20.md: a `version` on the step `do`, and the condition `approved`) and
Mission IR 1.13.

The IR is a description of validated tasks with source details removed:
no spans, comments or formatting. Two sources that differ only in layout
produce identical IR.

IR produced through the compiler API comes from statically validated source.
IR objects constructed directly or received externally carry no such guarantee.
Either way the IR is data, not permission: holding one never authorizes
anything to be executed.
"""

from __future__ import annotations
import dataclasses
import json
from dataclasses import dataclass, field
from decimal import Decimal
from typing import ClassVar, Union

from . import nodes as ast
from .diagnostics import Diagnostic
from .parser import DEFAULT_VERSION
from .measured import EBin, EDate, ELit, ERef, ETime, parse_template
from .tokens import LIVE_CLOCK, since
from .validator import check, validate

IR_SCHEMA = "robolang.task-ir"
IR_SCHEMA_VERSION = "1.0"
LANGUAGE_VERSION = DEFAULT_VERSION
# Language version -> the IR schema version it compiles to (ir-schema-v1.1.md section 1).
IR_SCHEMA_VERSIONS = {"1.1": "1.0", "1.2": "1.1", "1.3": "1.2", "1.4": "1.3", "1.5": "1.4", "1.6": "1.5", "1.7": "1.6",
                     "1.8": "1.7", "1.9": "1.8", "2.0": "1.8", "2.1": "1.9",
                     "2.2": "1.10", "2.3": "1.11", "2.4": "1.12", "2.5": "1.12", "2.6": "1.13",
                     "2.7": "1.14", "2.8": "1.15", "2.9": "1.16", "2.10": "1.17", "2.11": "1.18",
                     "2.12": "1.19", "2.13": "1.20"}  # 2.0: 1.8
MISSION_IR_SCHEMA = "robolang.mission-ir"
# Language version (of a file that has a mission) -> Mission IR version: 1.1 holds Task IR 1.9 tasks (RoboLang 2.1),
# 1.2 holds Task IR 1.10 tasks (RoboLang 2.2)
MISSION_IR_SCHEMA_VERSIONS = {"2.0": "1.0", "2.1": "1.1", "2.2": "1.2", "2.3": "1.3", "2.4": "1.4", "2.5": "1.5",
                               "2.6": "1.6", "2.7": "1.7", "2.8": "1.8", "2.9": "1.9", "2.10": "1.10", "2.11": "1.11",
                               "2.12": "1.12", "2.13": "1.13"}
MISSION_IR_SCHEMA_VERSION = MISSION_IR_SCHEMA_VERSIONS["2.0"]  # the first version


# a task has no goal of its own (1.4 on)
_BRANCHING = since("1.4")


def _key(name: str):
    """Field whose JSON key differs from its Python attribute name."""
    return field(metadata={"key": name})


def _handler():
    """Schema 1.4 (RoboLang 1.5, decision 0033): the steps run when this step fails; None (no key) without one."""
    return field(default=None, kw_only=True, metadata={"key": "else", "omit_none": True})


@dataclass(frozen=True)
class Quantity:
    """A number with the unit written in the source. `unit` is None when none was given."""

    value: Decimal
    unit: str | None


@dataclass(frozen=True)
class Parameter:
    name: str
    type: str


@dataclass(frozen=True)
class SafetyLimit:
    """A declared limit. Declared is not enforced: nothing in this package enforces it."""

    kind: str
    limit: Quantity


@dataclass(frozen=True)
class SeparationLimit:
    """
    Schema 1.16 (RoboLang 2.9, decision 0055 X5): the robots of the task are asked to keep at least `limit` from any
    person (`kind` "min_person_distance"; `limit` in m, cm or mm). A request the robot must declare it honours, as a
    region limit: nothing in this package enforces it.
    """

    kind: str
    limit: Quantity


@dataclass(frozen=True)
class ContactLimit:
    """
    Schema 1.17 (RoboLang 2.10, decision 0056 F3): the robots of the task are asked to keep any contact force at or
    below `limit` (`kind` "max_contact_force"; `limit` in N or kN, as written). A request the robot must declare it
    honours, as a region limit: nothing in this package enforces it.
    """

    kind: str
    limit: Quantity


@dataclass(frozen=True)
class RegionLimit:
    """
    Schema 1.6 (RoboLang 1.7, decision 0039): the robots of the task must stay out of (`kind` "no_go_region") or
    inside ("in_region") the region parameter `region`, in every motion of the task. A request, as `max_speed` is:
    nothing in this package enforces it.
    """

    kind: str
    region: str


@dataclass(frozen=True)
class Verify:
    """RoboLang 1.3 `@verify`: only the keys the source declares. Parameters of how the goal is checked."""

    min_confidence: Decimal | None = field(metadata={"omit_none": True})
    max_age: Quantity | None = field(metadata={"omit_none": True})


# -------- conditions --------

@dataclass(frozen=True)
class RobotReady:
    KIND: ClassVar[str] = "robot_ready"
    robot: str


@dataclass(frozen=True)
class RegionClear:
    KIND: ClassVar[str] = "region_clear"
    region: str


@dataclass(frozen=True)
class ObjectExists:
    KIND: ClassVar[str] = "object_exists"
    obj: str = _key("object")


@dataclass(frozen=True)
class SensorOk:
    """`sensor` is a world sensor ID in schemas 1.0 and 1.1, the name of a sensor parameter in 1.2."""

    KIND: ClassVar[str] = "sensor_ok"
    sensor: str


@dataclass(frozen=True)
class ObjectAt:
    """Schema 1.2."""

    KIND: ClassVar[str] = "object_at"
    obj: str = _key("object")
    location: str = _key("location")


@dataclass(frozen=True)
class RobotAt:
    """Schema 1.2."""

    KIND: ClassVar[str] = "robot_at"
    robot: str
    location: str


@dataclass(frozen=True)
class Holding:
    """Schema 1.2."""

    KIND: ClassVar[str] = "holding"
    robot: str
    obj: str = _key("object")


@dataclass(frozen=True)
class And:
    """Schema 1.1. Two or more operands; never directly contains an `And` (grouping is flattened)."""

    KIND: ClassVar[str] = "and"
    conditions: tuple[Condition, ...]


@dataclass(frozen=True)
class Or:
    """Schema 1.1. Two or more operands; never directly contains an `Or` (grouping is flattened)."""

    KIND: ClassVar[str] = "or"
    conditions: tuple[Condition, ...]


@dataclass(frozen=True)
class Not:
    """Schema 1.1. Never removed or pushed inward."""

    KIND: ClassVar[str] = "not"
    condition: Condition


@dataclass(frozen=True)
class BindingRef:
    """Schema 1.5: a comparison operand naming the binding of an earlier `measure`."""

    KIND: ClassVar[str] = "binding"
    name: str


@dataclass(frozen=True)
class QuantityLit:
    """
    Schema 1.5: a comparison operand `60 degC`: the number and unit as written, never converted. Schema 1.10 (RoboLang
    2.2): a count's literal has no unit (no `unit` key).
    """

    KIND: ClassVar[str] = "quantity"
    value: Decimal
    unit: str | None = field(default=None, metadata={"omit_none": True})


@dataclass(frozen=True)
class TextLit:
    """Schema 1.5: a comparison operand that is a string."""

    KIND: ClassVar[str] = "text"
    value: str


@dataclass(frozen=True)
class LiveReading:
    """Schema 1.5: a comparison operand read when the `wait_until` that holds it is evaluated. `reading` is a kind."""

    KIND: ClassVar[str] = "live"
    reading: str
    obj: str = _key("object")
    sensor: str = _key("sensor")


@dataclass(frozen=True)
class TimeLit:
    """
    Schema 1.8 (RoboLang 1.9, decision 0042 T2): a time of day, always `HH:MM:SS` (`22:00` is `22:00:00`). Schema 1.14
    (RoboLang 2.7, decision 0053 D1): `day` names its day, counted from the start day of the task (of the mission, for a
    trigger): a whole number of days from 0 to 366 (`tomorrow` is 1), or a weekday name, the first one on or after the
    start day. No `day` is the start day.
    """

    KIND: ClassVar[str] = "time"
    value: str
    day: int | str | None = field(default=None, metadata={"omit_none": True})


@dataclass(frozen=True)
class DateLit:
    """Schema 1.14 (RoboLang 2.7, decision 0053 D3): a calendar date, `YYYY-MM-DD`."""

    KIND: ClassVar[str] = "date"
    value: str


@dataclass(frozen=True)
class LiveClock:
    """Schema 1.8: `clock_time` (`reading` "time") or `clock_elapsed` ("elapsed"), read when the wait is evaluated."""

    KIND: ClassVar[str] = "clock"
    reading: str


@dataclass(frozen=True)
class LiveCharge:
    """
    Schema 1.12 (RoboLang 2.4, decision 0048 S3): the charge of `robot` in %, read when the `wait_until` (or the
    mission's `until`) that holds it is evaluated.
    """

    KIND: ClassVar[str] = "charge"
    robot: str


@dataclass(frozen=True)
class LivePerson:
    """
    Schema 1.16 (RoboLang 2.9, decision 0055 X4): the distance from `robot` to the nearest person `sensor` detects, read
    when the `wait_until` (or the mission's `until`) that holds it is evaluated.
    """

    KIND: ClassVar[str] = "person"
    robot: str
    sensor: str


Operand = Union[BindingRef, QuantityLit, TextLit, LiveReading, TimeLit, DateLit, LiveClock, LiveCharge, LivePerson]


@dataclass(frozen=True)
class InState:
    """Schema 1.7 (RoboLang 1.8, decision 0040 A2): true when the observed state of `target` is `label`."""

    KIND: ClassVar[str] = "in_state"
    target: str
    label: str


@dataclass(frozen=True)
class Approved:
    """
    Schema 1.20 (RoboLang 2.13, decision 0059 T4): true when the world says that version `version` of the action
    `action` of `robot` is approved. A fact of the world, read like `robot_ready`; a version the world does not list,
    or a robot with no such action, gives no known answer (the condition is unknown and fails closed).
    """

    KIND: ClassVar[str] = "approved"
    robot: str
    action: str
    version: int


@dataclass(frozen=True)
class Compare:
    """Schema 1.5: `left op right`; `left` is a binding or a live reading, `right` a binding, quantity or text."""

    KIND: ClassVar[str] = "compare"
    left: BindingRef | LiveReading | LiveClock | LiveCharge | LivePerson
    op: str
    right: BindingRef | QuantityLit | TextLit | TimeLit | DateLit


@dataclass(frozen=True)
class MessageReceived:
    """
    Schema 1.9 (RoboLang 2.1, decision 0043 S1): a message has arrived on `channel` (with exactly `text`, when there is
    one: no `text` key means any message on the channel).
    """

    KIND: ClassVar[str] = "message_received"
    channel: str
    text: str | None = field(default=None, metadata={"omit_none": True})
    binding: str | None = field(default=None, metadata={"omit_none": True})  # schema 1.13: `as NAME`


Condition = Union[RobotReady, RegionClear, ObjectExists, SensorOk, ObjectAt, RobotAt, Holding, And, Or, Not, Compare,
                  InState, MessageReceived, Approved]


# -------- steps --------

@dataclass(frozen=True)
class Move:
    KIND: ClassVar[str] = "move"
    robot: str
    target: str
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class Grasp:
    """Schema 1.17 (RoboLang 2.10, decision 0056 F4): `limit`, when given, is the most grip force (N or kN)."""

    KIND: ClassVar[str] = "grasp"
    robot: str
    obj: str = _key("object")
    limit: Quantity | None = field(default=None, kw_only=True, metadata={"omit_none": True})
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class Place:
    KIND: ClassVar[str] = "place"
    robot: str
    obj: str = _key("object")
    target: str = _key("target")
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class Inspect:
    """`sensor` is a world sensor ID in schemas 1.0 and 1.1, the name of a sensor parameter in 1.2."""

    KIND: ClassVar[str] = "inspect"
    robot: str
    obj: str = _key("object")
    sensor: str = _key("sensor")
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class Measure:
    """Schema 1.5: read `reading` (a kind) of `obj` with `sensor`, bind it to `binding`. A failed read has `orelse`."""

    KIND: ClassVar[str] = "measure"
    robot: str
    reading: str
    obj: str = _key("object")
    sensor: str = _key("sensor")
    binding: str = _key("binding")
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class ReadClock:
    """
    Schema 1.8 (RoboLang 1.9, decision 0042 T1): read the clock of `robot` (`reading` "time", the time of day, or
    "elapsed", the time since the task started) and bind it to `binding`. It reads no object and no sensor.
    """

    KIND: ClassVar[str] = "read_clock"
    robot: str
    reading: str
    binding: str = _key("binding")
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class ReadCharge:
    """
    Schema 1.12 (RoboLang 2.4, decision 0048 S1): read the charge of `robot` in % and bind it to `binding`. It reads no
    object and no sensor. A robot with no known charge fails the step.
    """

    KIND: ClassVar[str] = "read_charge"
    robot: str
    binding: str = _key("binding")
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class ReadForecast:
    """
    Schema 1.19 (RoboLang 2.12, decision 0058 P2, P3): read the controller's forecast for `robot` and bind it to
    `binding`. `reading` "charge_needed": the charge, in %, that a drive from where `robot` is now, through the stops
    `via` in order, to `to` uses. `reading` "runtime_left": how long `robot` can still run, an elapsed time (`to` and
    `via` are absent). The forecast is a reading with an uncertainty; a robot with no forecast, or a route the forecast
    does not cover, gives none, and the step fails.
    """

    KIND: ClassVar[str] = "read_forecast"
    robot: str
    reading: str
    to: str | None = field(default=None, kw_only=True, metadata={"omit_none": True})
    via: tuple[str, ...] | None = field(default=None, kw_only=True, metadata={"omit_none": True})
    binding: str = _key("binding")
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class ReadPerson:
    """
    Schema 1.16 (RoboLang 2.9, decision 0055 X2): read, with `sensor`, the distance from `robot` to the nearest person
    detects and bind it to `binding`. It reads no object: a person is never named (X1). Nobody in range is a known
    value larger than the sensor's range (X3).
    """

    KIND: ClassVar[str] = "read_person"
    robot: str
    sensor: str
    binding: str = _key("binding")
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class BinaryOp:
    """Schema 1.13 (RoboLang 2.6, decision 0052 C2): `left op right` in a `let`, `op` one of `+ - * /`."""

    KIND: ClassVar[str] = "binary"
    op: str
    left: Expression
    right: Expression


Expression = Union[BindingRef, QuantityLit, TimeLit, DateLit, BinaryOp]


@dataclass(frozen=True)
class Let:
    """
    Schema 1.13 (RoboLang 2.6, decision 0052 C1): bind `binding` to the value of `expression`, computed exactly with
    its uncertainty. It reads nothing from the world. It has no failure handler: a time that leaves the day fails it.
    """

    KIND: ClassVar[str] = "let"
    binding: str = _key("binding")
    expression: Expression = _key("expression")


@dataclass(frozen=True)
class Do:
    """
    Schema 1.7 (RoboLang 1.8, decision 0040 A1, A5): the robot is asked to do the action its profile declares, on
    `target` (an object or a location), with `value` (a quantity or a text) when given. A request: the effect counts
    only through an `in_state` condition.
    """

    KIND: ClassVar[str] = "do"
    robot: str
    action: str
    target: str
    value: QuantityLit | TextLit | None = field(default=None, metadata={"omit_none": True})
    limit: Quantity | None = field(default=None, kw_only=True, metadata={"omit_none": True})  # schema 1.17 (2.10)
    # schema 1.20 (RoboLang 2.13, decision 0059 T3): run version `version` of the action, a whole number the world
    # lists; None (no key) runs the current version
    version: int | None = field(default=None, kw_only=True, metadata={"omit_none": True})
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class WaitFor:
    KIND: ClassVar[str] = "wait_for"
    duration: Quantity


@dataclass(frozen=True)
class WaitUntil:
    KIND: ClassVar[str] = "wait_until"
    condition: Condition
    timeout: Quantity
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class Placeholder:
    """Schema 1.13: a `{name}` of a message template, written `{"name": NAME}` in the IR."""

    name: str


@dataclass(frozen=True)
class Communicate:
    """
    Exactly one of `message` (text, sent as it is), `binding` (schema 1.5: a `measure`'s value) and `template`
    (schema 1.13: the text pieces and placeholders of a message with `{name}` in it, in order) is set.
    """

    KIND: ClassVar[str] = "communicate"
    robot: str
    channel: str
    message: str | None = field(default=None, metadata={"omit_none": True})
    binding: str | None = field(default=None, kw_only=True, metadata={"omit_none": True})
    template: tuple[str | Placeholder, ...] | None = field(default=None, kw_only=True, metadata={"omit_none": True})


@dataclass(frozen=True)
class If:
    """
    Schema 1.3. The condition is evaluated once, when the step is reached. `orelse` is empty when the
    source has no `else`. `goal_then` and `goal_else` are the goal conditions of that branch, or None.
    """

    KIND: ClassVar[str] = "if"
    condition: Condition
    then: tuple[Step, ...]
    orelse: tuple[Step, ...] = _key("else")
    goal_then: tuple[Condition, ...] | None
    goal_else: tuple[Condition, ...] | None


@dataclass(frozen=True)
class Fail:
    """Schema 1.3. Ends the run as failed with `reason`; only the last step of a branch."""

    KIND: ClassVar[str] = "fail"
    reason: str


@dataclass(frozen=True)
class ChooseList:
    """Schema 1.11 (RoboLang 2.3, decision 0045 C2): the candidates written as a list, in the order written."""

    KIND: ClassVar[str] = "list"
    candidates: tuple[str, ...]


@dataclass(frozen=True)
class ObjectsAt:
    """Schema 1.11: the objects at `location` when the choice is made, in the order the world lists them."""

    KIND: ClassVar[str] = "objects_at"
    location: str


@dataclass(frozen=True)
class AllRobots:
    """Schema 1.11: every robot the world declares, in the order the world lists them."""

    KIND: ClassVar[str] = "robots"


@dataclass(frozen=True)
class Order:
    """Schema 1.11: `mode` is "nearest" or "farthest"; `reference` names a location, robot or object parameter."""

    mode: str
    reference: str


@dataclass(frozen=True)
class Choose:
    """
    Schema 1.11 (RoboLang 2.3, decision 0045 C1): bind `name` to one entity of `type` (robot, object or location) from
    `source`, keeping those for which `where` holds, ordered by `order`; with none left, `orelse` runs (it always ends
    in a `fail`). From here on `name` is used as a parameter is.
    """

    KIND: ClassVar[str] = "choose"
    type: str
    name: str
    source: ChooseList | ObjectsAt | AllRobots
    where: Condition | None = field(metadata={"omit_none": True})
    order: Order | None = field(metadata={"omit_none": True})
    orelse: tuple[Step, ...] = _key("else")


@dataclass(frozen=True)
class Together:
    """
    Schema 1.15 (RoboLang 2.8, decision 0054 P1): the `branches` (2 to 8, each a list of steps for one robot) run at the
    same time, from the instant the block starts; the block ends when every branch has ended. `orelse` is the failure
    handler of the block (P5), None (no key) without one.
    """

    KIND: ClassVar[str] = "together"
    branches: tuple[tuple[Step, ...], ...]
    orelse: tuple[Step, ...] | None = _handler()


@dataclass(frozen=True)
class Resume:
    """
    Schema 1.18 (RoboLang 2.11, decision 0057 I7): the last step of an interrupt. The step the interrupt cut starts
    again from its beginning, and the plan carries on; with nothing cut the plan carries on with the next step.
    """

    KIND: ClassVar[str] = "resume"


Step = Union[Move, Grasp, Place, Inspect, Measure, ReadClock, ReadCharge, ReadForecast, ReadPerson, Do, WaitFor,
             WaitUntil, Communicate, If, Fail, Choose, Let, Together, Resume]
# the step kinds with a failure handler
HANDLED = (Move, Grasp, Place, Inspect, Measure, ReadClock, ReadCharge, ReadForecast, ReadPerson, Do, WaitUntil, Choose,
           Together)


def reads_person_distance(task: Task) -> bool:
    """True when the task reads a person's distance (a `read_person` step or a `person_distance` condition)."""
    def live(condition) -> bool:
        if isinstance(condition, (And, Or)):
            return any(live(inner) for inner in condition.conditions)
        if isinstance(condition, Not):
            return live(condition.condition)
        return isinstance(condition, Compare) and isinstance(condition.left, LivePerson)

    return any(
        isinstance(step, ReadPerson) or (isinstance(step, (If, WaitUntil)) and live(step.condition))
        for _, step in walk(task.steps))


def reads_people(task: Task) -> bool:
    """
    True when the task reads or asks about people (RoboLang 2.9, decision 0055 X7): a `read_person` step, a
    `person_distance` in the condition of an `if` or a `wait until`, or a `min_person_distance` request. Core 0.1/0.2
    and the backends refuse it; Core 0.3 exports task-level `min_person_distance` while still refusing live readings.
    """
    return bool(task.separation_limits) or reads_person_distance(task)


def uses_step_force(task: Task) -> bool:
    """True when the task has a per-step force limit (`grasp` or `do` with `with at most F`)."""
    return any(isinstance(step, (Grasp, Do)) and step.limit is not None for _, step in walk(task.steps))


def uses_force(task: Task) -> bool:
    """
    True when the task asks for a force limit (RoboLang 2.10, decision 0056 F8): a `max_contact_force` request, or a
    `limit` on a `grasp` or a `do`. Core 0.1/0.2 and the backends refuse it; Core 0.3 exports task-level
    `max_contact_force` while still refusing per-step limits.
    """
    return bool(task.contact_limits) or uses_step_force(task)


def uses_forecast(task: Task) -> bool:
    """
    True when the task reads a forecast (RoboLang 2.12, decision 0058 P9): a `read_forecast` step, in the plan or in an
    interrupt. `delegate`, `export-goal` and the ROS 2, G1 and Isaac OS backends refuse it before any other check: Core
    has no form for a forecast and no backend reports one.
    """
    return any(isinstance(step, ReadForecast) for _, step in walk_task(task))


def uses_taught(task: Task) -> bool:
    """
    True when the task names a version of a skill or asks whether one is approved (RoboLang 2.13, decision 0059 T9): a
    `do` with a `version`, or an `approved` condition anywhere (a `pre`, an `if`, a `wait until`, a choice's `where`).
    `delegate`, `export-goal` and the ROS 2, G1 and Isaac OS backends refuse it before any other check: Core has no
    form for a version and no backend keeps one.
    """
    def asks(condition) -> bool:
        if isinstance(condition, (And, Or)):
            return any(asks(inner) for inner in condition.conditions)
        if isinstance(condition, Not):
            return asks(condition.condition)
        return isinstance(condition, Approved)

    if any(asks(c) for c in task.preconditions) or any(asks(c) for c in task.goal or ()):
        return True
    if any(asks(i.condition) for i in task.interrupts or ()):
        return True
    for _, step in walk_task(task):
        if isinstance(step, Do) and step.version is not None:
            return True
        if isinstance(step, (If, WaitUntil)) and asks(step.condition):
            return True
        if isinstance(step, Choose) and step.where is not None and asks(step.where):
            return True
    return False


def uses_interrupt(task: Task) -> bool:
    """
    True when the task has an interrupt (RoboLang 2.11, decision 0057 I10). `delegate`, `export-goal` and the ROS 2, G1
    and Isaac OS backends refuse it before any other check: no backend can show that its stop is what the request means.
    """
    return bool(task.interrupts)


def reads_charge(task: Task) -> bool:
    """
    True when the task reads the robot's own charge (RoboLang 2.4, decision 0048 S8): a `read_charge` step, or a
    `robot_charge` in the condition of an `if`, a `wait until` or a choice's `where`. `delegate` and the backends
    refuse it.
    """
    def live(condition) -> bool:
        if isinstance(condition, (And, Or)):
            return any(live(inner) for inner in condition.conditions)
        if isinstance(condition, Not):
            return live(condition.condition)
        return isinstance(condition, Compare) and isinstance(condition.left, LiveCharge)

    for _, step in walk(task.steps):
        if isinstance(step, ReadCharge) or (isinstance(step, (If, WaitUntil)) and live(step.condition)) \
                or (isinstance(step, Choose) and step.where is not None and live(step.where)):
            return True
    return False


def computes(task: Task) -> bool:
    """
    True when the task computes or builds text (RoboLang 2.6, decision 0052 C8): a `let`, a message template, or a
    `message_received ... as`. Such a task holds values, which `delegate` and the backends refuse like `measure`.
    """
    def binds(condition) -> bool:
        if isinstance(condition, (And, Or)):
            return any(binds(inner) for inner in condition.conditions)
        if isinstance(condition, Not):
            return binds(condition.condition)
        return isinstance(condition, MessageReceived) and condition.binding is not None

    return any(isinstance(step, Let) or (isinstance(step, Communicate) and step.template is not None)
               or (isinstance(step, (If, WaitUntil)) and binds(step.condition)) for _, step in walk(task.steps))


def neutral_expression(node: Expression):
    """A `let` expression as `measured` reads it (`evaluate`, `expression_text`): the E-nodes, with no location."""
    if isinstance(node, BinaryOp):
        return EBin(node.op, neutral_expression(node.left), neutral_expression(node.right), None)
    if isinstance(node, BindingRef):
        return ERef(node.name, None)
    if isinstance(node, TimeLit):
        hours, minutes, seconds = (int(part) for part in node.value.split(":"))
        return ETime(hours * 3600 + minutes * 60 + seconds, None, node.day)
    if isinstance(node, DateLit):
        return EDate(node.value, None)
    return ELit(node.value, node.unit, None)


def template_text(parts) -> str:
    """A message template as source text: `{name}` for a placeholder, `{{` and `}}` for the braces in the text."""
    return "".join(f"{{{part.name}}}" if isinstance(part, Placeholder) else part.replace("{", "{{").replace("}", "}}")
                   for part in parts)


def handler_of(step: Step) -> tuple[Step, ...] | None:
    """The failure handler of a step (schema 1.4), or None."""
    return step.orelse if isinstance(step, HANDLED) else None


# -------- structure --------

@dataclass(frozen=True)
class Interrupt:
    """
    Schema 1.18 (RoboLang 2.11, decision 0057 I1): while the plan runs, the first instant `condition` becomes true cuts
    the running step and runs `steps`, which end in a `fail`, a `resume`, or their end (the goal then decides).
    """

    condition: Condition
    steps: tuple[Step, ...]


@dataclass(frozen=True)
class Task:
    name: str
    parameters: tuple[Parameter, ...]
    # in source order; a RegionLimit is schema 1.6, a SeparationLimit schema 1.16, a ContactLimit schema 1.17
    safety: tuple[SafetyLimit | RegionLimit | SeparationLimit | ContactLimit, ...]
    preconditions: tuple[Condition, ...]
    goal: tuple[Condition, ...] | None = field(metadata={"omit_none": True})  # 1.2 on; () if only branches give goals
    verify: Verify | None = field(default=None, kw_only=True, metadata={"omit_none": True})  # schema 1.2, if declared
    # schema 1.18 (RoboLang 2.11, decision 0057 I1): at most four, in the order written; None (no key) without one
    interrupts: tuple[Interrupt, ...] | None = field(default=None, kw_only=True, metadata={"omit_none": True})
    steps: tuple[Step, ...]
    # RoboLang 2.7 (decision 0053 D5): the task is of a 2.7 file or a schema 1.14 document: a time carries its date and
    # may cross midnight. Not part of the IR text (it is the schema version's meaning), and not compared.
    dated: bool = field(default=False, kw_only=True, compare=False, metadata={"skip": True})

    @property
    def speed_limits(self) -> tuple[SafetyLimit, ...]:
        return tuple(s for s in self.safety if isinstance(s, SafetyLimit))

    @property
    def region_limits(self) -> tuple[RegionLimit, ...]:
        return tuple(s for s in self.safety if isinstance(s, RegionLimit))

    @property
    def separation_limits(self) -> tuple[SeparationLimit, ...]:
        return tuple(s for s in self.safety if isinstance(s, SeparationLimit))

    @property
    def contact_limits(self) -> tuple[ContactLimit, ...]:
        return tuple(s for s in self.safety if isinstance(s, ContactLimit))

    @property
    def goal_states(self) -> tuple[InState, ...]:
        """Every `in_state` atom of the goal: the task's and each `if` branch's (RoboLang 1.8)."""
        lists = [self.goal or ()]
        for _, step in walk(self.steps):
            if isinstance(step, If):
                lists += [step.goal_then or (), step.goal_else or ()]
        found: list[InState] = []

        def visit(condition: Condition):
            if isinstance(condition, InState):
                found.append(condition)
            if isinstance(condition, Not):
                visit(condition.condition)
            for inner in getattr(condition, "conditions", ()):
                visit(inner)

        for goals in lists:
            for condition in goals:
                visit(condition)
        return tuple(found)

    @property
    def typed_sensors(self) -> bool:
        """True for a schema 1.2 or 1.3 task (RoboLang 1.3, 1.4), which has a `goal` key: its sensors are parameters."""
        return self.goal is not None

    @property
    def branching(self) -> bool:
        """True when the plan has more than one path: an `if` or a `fail` (schema 1.3), or a failure handler (1.4)."""
        return any(isinstance(step, (If, Fail)) or handler_of(step) is not None for step in self.steps)


def walk(steps: tuple[Step, ...], prefix: str = ""):
    """
    Every step in source order, depth first (an `if`, then its `then` steps, then its `else` steps; a step with a
    failure handler, then the handler's steps; a `together`, then each branch's steps in written order, then its
    handler's), as (path label, step): the label is the step's position in its list, joined by `.then.` / `.else.`
    for a nested one, for example "3", "3.then.1", "3.else.2.then.1" (a handler's steps are under `.else.`; a
    branch's, schema 1.15, under `.branch1.`, `.branch2.`, ...). The step's index is its 1-based place in this order.
    """
    for position, step in enumerate(steps, start=1):
        label = f"{prefix}{position}"
        yield label, step
        if isinstance(step, If):
            yield from walk(step.then, f"{label}.then.")
            yield from walk(step.orelse, f"{label}.else.")
        elif isinstance(step, Together):  # schema 1.15: each branch in written order, then the handler
            for number, branch in enumerate(step.branches, start=1):
                yield from walk(branch, f"{label}.branch{number}.")
            if step.orelse is not None:
                yield from walk(step.orelse, f"{label}.else.")
        elif handler_of(step) is not None:
            yield from walk(step.orelse, f"{label}.else.")


def walk_task(task: Task):
    """
    The plan's steps as `walk` gives them, then the steps of each interrupt in the order written, each under the label
    prefix `i1.`, `i2.`, ... (schema 1.18). The index of a step is its 1-based place in this order: the plan first, then
    the interrupts, which is the numbering of a run's steps.
    """
    yield from walk(task.steps)
    for number, interrupt in enumerate(task.interrupts or (), start=1):
        yield from walk(interrupt.steps, f"i{number}.")


@dataclass(frozen=True)
class Run:
    """Mission IR 1.0 (RoboLang 2.0): run `task` with `arguments`, parameters of the mission, in the task's order."""

    task: str
    arguments: tuple[str, ...]


@dataclass(frozen=True)
class EveryTrigger:
    """
    Mission IR 1.5 (RoboLang 2.5, decision 0049 T2): a run starts at `from` (a time of day, `HH:MM:SS`; the start of the
    mission when there is none), then every `period` (in `s` or `min`, at least one second).
    """

    KIND: ClassVar[str] = "every"
    period: Quantity
    start: str | None = field(default=None, metadata={"omit_none": True, "key": "from"})
    # Mission IR 1.7 (RoboLang 2.7, decision 0053 D7): the day of `from`, as `TimeLit.day` (none: the start day); the
    # period may be in `d` too
    start_day: int | str | None = field(default=None, metadata={"omit_none": True, "key": "from_day"})


@dataclass(frozen=True)
class MessageTrigger:
    """
    Mission IR 1.5 (RoboLang 2.5, decision 0049 T4): each accepted message on `channel` (with exactly `text`, when there
    is one: no `text` key means any message on the channel) starts one run.
    """

    KIND: ClassVar[str] = "message"
    channel: str
    text: str | None = field(default=None, metadata={"omit_none": True})


Trigger = Union[EveryTrigger, MessageTrigger]


@dataclass(frozen=True)
class Repeat:
    """
    Mission IR 1.0: the runs repeat until a bound is reached or `until` holds. At least one of `max_runs` (a count),
    `max_duration` and a time-of-day `until` is there (decision 0041 M2). Mission IR 1.5: a `trigger` (never a bound)
    says when each run starts.
    """

    max_runs: int | None = field(metadata={"omit_none": True})
    max_duration: Quantity | None = field(metadata={"omit_none": True})
    trigger: Trigger | None = field(metadata={"omit_none": True})
    until: Condition | None = field(metadata={"omit_none": True})


@dataclass(frozen=True)
class OnFailure:
    """Mission IR 1.0: `policy` is "stop", "continue" or "retry"; `retries` (at least 1) is there for "retry" only."""

    policy: str
    retries: int | None = field(default=None, metadata={"omit_none": True})


@dataclass(frozen=True)
class Mission:
    """Mission IR 1.0 (RoboLang 2.0, decision 0041): runs tasks one after another. `repeat` is None for one run."""

    name: str
    parameters: tuple[Parameter, ...]
    repeat: Repeat | None = field(metadata={"omit_none": True})
    runs: tuple[Run, ...]
    on_failure: OnFailure


@dataclass(frozen=True)
class TaskIR:
    """The tasks of a file and, in a 2.0 file that has missions, its missions (the Mission IR document)."""

    tasks: tuple[Task, ...]
    language_version: str = LANGUAGE_VERSION
    ir_schema: str = IR_SCHEMA
    ir_schema_version: str = IR_SCHEMA_VERSION
    missions: tuple[Mission, ...] = ()

    def task(self, name: str) -> Task | None:
        return next((t for t in self.tasks if t.name == name), None)

    def mission(self, name: str) -> Mission | None:
        return next((m for m in self.missions if m.name == name), None)

    def select(self, name: str) -> TaskIR:
        """The same document restricted to one task (and no mission). Raises KeyError for an unknown name."""
        selected = self.task(name)
        if selected is None:
            raise KeyError(name)
        return dataclasses.replace(self, tasks=(selected,), missions=())


@dataclass(frozen=True)
class CompileResult:
    ir: TaskIR
    program: ast.Program
    warnings: tuple[Diagnostic, ...]


# -------- AST -> IR --------

def _quantity(node: ast.Duration | ast.Speed) -> Quantity:
    return Quantity(node.value, node.unit.value if node.unit else None)


def _force(node: ast.QuantityLit | None) -> Quantity | None:
    return None if node is None else Quantity(node.value, node.unit)


def _condition(node: ast.Condition) -> Condition:
    if isinstance(node, (ast.And, ast.Or)):
        kind = And if isinstance(node, ast.And) else Or
        conditions: list[Condition] = []
        for operand in node.operands:
            lowered = _condition(operand)
            conditions.extend(lowered.conditions if isinstance(lowered, kind) else (lowered,))
        return kind(tuple(conditions))  # canonical form: grouping flattened, order kept (section 2.1)
    if isinstance(node, ast.Not):
        return Not(_condition(node.operand))
    if isinstance(node, ast.RobotReady):
        return RobotReady(node.robot.text)
    if isinstance(node, ast.RegionClear):
        return RegionClear(node.region.text)
    if isinstance(node, ast.ObjectExists):
        return ObjectExists(node.obj.text)
    if isinstance(node, ast.ObjectAt):
        return ObjectAt(node.obj.text, node.location.text)
    if isinstance(node, ast.RobotAt):
        return RobotAt(node.robot.text, node.location.text)
    if isinstance(node, ast.Holding):
        return Holding(node.robot.text, node.obj.text)
    if isinstance(node, ast.Compare):
        return Compare(_operand(node.left), node.op, _operand(node.right))
    if isinstance(node, ast.InState):
        return InState(node.target.text, node.label.value)
    if isinstance(node, ast.MessageReceived):
        return MessageReceived(node.channel.value, None if node.text is None else node.text.value,
                               None if node.binding is None else node.binding.text)
    if isinstance(node, ast.Approved):
        return Approved(node.robot.text, node.action.text, int(node.version.value))
    return SensorOk(_sensor(node.sensor))


def _operand(node) -> Operand:
    if isinstance(node, ast.Name):
        return BindingRef(node.text)
    if isinstance(node, ast.QuantityLit):
        return QuantityLit(node.value, node.unit)
    if isinstance(node, ast.LiveReading):
        return LiveReading(node.kind.text, node.obj.text, _sensor(node.sensor))
    if isinstance(node, ast.LiveClock):
        return LiveClock(LIVE_CLOCK[node.word.text])
    if isinstance(node, ast.LiveCharge):
        return LiveCharge(node.robot.text)
    if isinstance(node, ast.LivePerson):
        return LivePerson(node.robot.text, _sensor(node.sensor))
    if isinstance(node, ast.TimeLit):
        return TimeLit(time_text(node.seconds), node.day)
    if isinstance(node, ast.DateLit):
        return DateLit(node.value)
    return TextLit(node.value)


def time_text(seconds: int) -> str:
    """The canonical `HH:MM:SS` of a second of the day."""
    return f"{seconds // 3600:02d}:{seconds // 60 % 60:02d}:{seconds % 60:02d}"


def _sensor(node: ast.StringLit | ast.Name) -> str:
    return node.text if isinstance(node, ast.Name) else node.value


def _branch(branch: ast.Branch | None, calc: bool) -> tuple[tuple[Step, ...], tuple[Condition, ...] | None]:
    if branch is None:
        return (), None
    goal = tuple(_condition(c) for c in branch.goal.conditions) if branch.goal else None
    return tuple(_step(s, calc) for s in branch.statements), goal


def _step(node: ast.Statement, calc: bool) -> Step:
    step = _plain_step(node, calc)
    if getattr(node, "handler", None) is None:
        return step
    orelse, _ = _branch(node.handler, calc)  # a handler has no goal block (decision 0034)
    return dataclasses.replace(step, orelse=orelse)


def _expression(node: ast.Expression) -> Expression:
    if isinstance(node, ast.BinaryOp):
        return BinaryOp(node.op, _expression(node.left), _expression(node.right))
    return _operand(node)


def _message(node: ast.Communicate, calc: bool) -> Communicate:
    """A message of a 2.6 file is a template (decision 0052 C5): `{{` and `}}` are braces, `{name}` a placeholder."""
    if not calc:
        return Communicate(node.robot.text, node.channel.value, node.message.value)
    parts, _ = parse_template(node.message.value)  # a malformed template was reported by the validator
    if all(kind == "text" for kind, _ in parts):
        return Communicate(node.robot.text, node.channel.value, "".join(text for _, text in parts))
    return Communicate(node.robot.text, node.channel.value,
                       template=tuple(text if kind == "text" else Placeholder(text) for kind, text in parts))


def _plain_step(node: ast.Statement, calc: bool) -> Step:
    if isinstance(node, ast.Resume):
        return Resume()
    if isinstance(node, ast.Together):
        return Together(tuple(tuple(_step(s, calc) for s in b.statements) for b in node.branches))
    if isinstance(node, ast.Let):
        return Let(node.name.text, _expression(node.expression))
    if isinstance(node, ast.If):
        then, goal_then = _branch(node.then, calc)
        orelse, goal_else = _branch(node.orelse, calc)
        return If(_condition(node.condition), then, orelse, goal_then, goal_else)
    if isinstance(node, ast.Fail):
        return Fail(node.reason.value)
    if isinstance(node, ast.Move):
        return Move(node.robot.text, node.target.text)
    if isinstance(node, ast.Grasp):
        return Grasp(node.robot.text, node.obj.text, limit=_force(node.limit))
    if isinstance(node, ast.Place):
        return Place(node.robot.text, node.obj.text, node.target.text)
    if isinstance(node, ast.Inspect):
        return Inspect(node.robot.text, node.obj.text, _sensor(node.sensor))
    if isinstance(node, ast.Measure):
        return Measure(node.robot.text, node.kind.text, node.obj.text, _sensor(node.sensor), node.binding.text)
    if isinstance(node, ast.MeasureClock):
        return ReadClock(node.robot.text, node.kind.text, node.binding.text)
    if isinstance(node, ast.MeasureCharge):
        return ReadCharge(node.robot.text, node.binding.text)
    if isinstance(node, ast.MeasureForecast):
        return ReadForecast(node.robot.text, node.kind.text, node.binding.text,
                            to=None if node.target is None else node.target.text,
                            via=None if node.target is None else tuple(v.text for v in node.via))
    if isinstance(node, ast.MeasurePerson):
        return ReadPerson(node.robot.text, _sensor(node.sensor), node.binding.text)
    if isinstance(node, ast.Do):
        return Do(node.robot.text, node.action.text, node.target.text,
                  None if node.value is None else _operand(node.value), limit=_force(node.limit),
                  version=None if node.version is None else int(node.version.value))
    if isinstance(node, ast.WaitFor):
        return WaitFor(_quantity(node.duration))
    if isinstance(node, ast.WaitUntil):
        return WaitUntil(_condition(node.condition), _quantity(node.timeout))
    if isinstance(node, ast.Choose):
        return Choose(node.type.text, node.name.text, _source(node.source),
                      None if node.where is None else _condition(node.where),
                      None if node.order is None else Order(node.order.word.text, node.order.reference.text), ())
    if isinstance(node.message, ast.Name):
        return Communicate(node.robot.text, node.channel.value, binding=node.message.text)
    return _message(node, calc)


def _source(node: ast.ChooseList | ast.ObjectsAt | ast.AllRobots) -> ChooseList | ObjectsAt | AllRobots:
    if isinstance(node, ast.ChooseList):
        return ChooseList(tuple(n.text for n in node.names))
    return ObjectsAt(node.location.text) if isinstance(node, ast.ObjectsAt) else AllRobots()


def _verify(node: ast.Task) -> Verify | None:
    declared = {a.key.text: a.value for a in node.verify}
    if not declared:
        return None
    max_age = declared.get("max_age")
    return Verify(declared.get("min_confidence"), _quantity(max_age) if max_age else None)


def _task(node: ast.Task, language: str) -> Task:
    calc = language in since("2.6")
    goal = tuple(_condition(c) for c in node.goal.conditions) if node.goal else None
    return Task(
        name=node.name.text,
        parameters=tuple(Parameter(p.name.text, p.type.value) for p in node.params),
        safety=tuple(
            RegionLimit(a.key.text, a.region.text) if isinstance(a, ast.RegionAnnotation)
            else SeparationLimit(a.key.text, Quantity(a.distance.value, a.distance.unit))
            if isinstance(a, ast.SeparationAnnotation)
            else ContactLimit(a.key.text, Quantity(a.force.value, a.force.unit))
            if isinstance(a, ast.ContactAnnotation) else SafetyLimit(a.key.text, _quantity(a.value))
            for a in node.annotations
        ),
        preconditions=tuple(_condition(c) for c in node.pre.conditions) if node.pre else (),
        # 1.4 on: no task goal, the branches give them
        goal=() if goal is None and language in _BRANCHING else goal,
        steps=tuple(_step(s, calc) for s in node.plan.statements),
        interrupts=tuple(Interrupt(_condition(i.condition), tuple(_step(s, calc) for s in i.body.statements))
                         for i in node.interrupts) or None,
        verify=_verify(node),
        dated=language in since("2.7"),
    )


def _trigger(node: ast.Trigger | None) -> Trigger | None:
    if isinstance(node, ast.EveryTrigger):
        return EveryTrigger(_quantity(node.period), None if node.start is None else time_text(node.start.seconds),
                            None if node.start is None else node.start.day)
    if isinstance(node, ast.MessageTrigger):
        return MessageTrigger(node.channel.value, None if node.text is None else node.text.value)
    return None


def _mission(node: ast.Mission) -> Mission:
    repeat = node.repeat
    failure = node.on_failure
    return Mission(
        name=node.name.text,
        parameters=tuple(Parameter(p.name.text, p.type.value) for p in node.params),
        repeat=None if repeat is None else Repeat(
            None if repeat.max_runs is None else repeat.max_runs.value,
            None if repeat.max_duration is None else _quantity(repeat.max_duration),
            _trigger(repeat.trigger),
            None if repeat.until is None else _condition(repeat.until)),
        runs=tuple(Run(r.task.text, tuple(a.text for a in r.args)) for r in node.runs),
        on_failure=OnFailure("stop") if failure is None else
        OnFailure(failure.policy.text, None if failure.retries is None else failure.retries.value),
    )


def _lower(program: ast.Program) -> TaskIR:
    language = program.version.version if program.version else LANGUAGE_VERSION
    return TaskIR(tuple(_task(t, language) for t in program.tasks), language, IR_SCHEMA, IR_SCHEMA_VERSIONS[language],
                  tuple(_mission(m) for m in program.missions))


def compile_program(program: ast.Program, filename: str = "<string>") -> TaskIR:
    """
    Lower a parsed program to IR. The program is statically validated first, so
    an IR cannot be produced from a program that breaks a static rule.
    """
    validate(program, filename)
    return _lower(program)


def compile_source(source: str, filename: str = "<string>") -> CompileResult:
    """Lex, parse, validate and lower `source`. Raises RoboLangError listing every error."""
    result = check(source, filename)
    return CompileResult(_lower(result.program), result.program, result.warnings)


# -------- IR -> JSON --------

def decimal_text(value: Decimal) -> str:
    """Canonical exact text: plain digits, no exponent, no insignificant zeros ("0.50" -> "0.5")."""
    text = format(value, "f")
    if "." in text:
        text = text.rstrip("0").rstrip(".")
    return text


def to_dict(node):
    """JSON-ready form with a fixed key order. Numbers become exact strings, never floats."""
    if isinstance(node, Decimal):
        return decimal_text(node)
    if isinstance(node, tuple):
        return [to_dict(item) for item in node]
    if isinstance(node, TaskIR) and node.missions:  # the Mission IR document (spec/mission-ir-v1.0.md)
        return {
            "ir_schema": MISSION_IR_SCHEMA,
            "ir_schema_version": MISSION_IR_SCHEMA_VERSIONS[node.language_version],
            "task_ir_schema_version": node.ir_schema_version,
            "language_version": node.language_version,
            "tasks": to_dict(node.tasks),
            "missions": to_dict(node.missions),
        }
    if isinstance(node, TaskIR):
        return {
            "ir_schema": node.ir_schema,
            "ir_schema_version": node.ir_schema_version,
            "language_version": node.language_version,
            "tasks": to_dict(node.tasks),
        }
    if dataclasses.is_dataclass(node):
        out = {"kind": node.KIND} if hasattr(node, "KIND") else {}
        for f in dataclasses.fields(node):
            if f.metadata.get("skip") or (f.metadata.get("omit_none") and getattr(node, f.name) is None):
                continue
            out[f.metadata.get("key", f.name)] = to_dict(getattr(node, f.name))
        return out
    return node


def to_json(ir: TaskIR) -> str:
    """Deterministic JSON text: fixed key order, two-space indent, ASCII only, trailing newline."""
    return json.dumps(to_dict(ir), indent=2, ensure_ascii=True) + "\n"
