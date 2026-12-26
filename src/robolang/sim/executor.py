"""
Execution of a task against a world (spec/simulation-v1.0.md section 4).

`run` is pure and deterministic: no wall clock, no randomness, no I/O. It copies the facts of
the `World` into private state and never mutates the `World`. The result holds the data of the
run record (section 5); serializing it is not done here.
"""

from __future__ import annotations
import datetime as dt
from dataclasses import dataclass
from decimal import Decimal
from fractions import Fraction

from .. import ir
from ..measured import (
    COUNT, LABEL, PERSON, TEXT, Beyond, Interval, TimeOutOfDay, Val, compare_beyond, compare_intervals,
    convert, evaluate, exact_interval, expression_names, expression_text, reading_interval, shown, to_base, to_val,
)
from .actions import NOT_APPROVED, _step_problem as _action_problem, action_problems
from .charge import NO_CHARGE, charge_problems
from .choice import NO_CANDIDATE, Choice, choice_problems, choose
from .clock import (
    DAY_S, S240, NoSuchTime, clock_problems, date_ordinal, literal_s,
)
from .force import contact_problems, grip_problem, grip_stops, press_problem, press_stops, step_problems
from .interrupt import BETWEEN, INTERRUPTED, interrupt_problems
from .taught import learned_problems
from .regions import CHECKED, limit_problems, separation_problems
from .messages import ReceivedMessage, message_events, message_problems, received, same_text
from .render import render_template
from .values import Truth, duration_ms_of
from .world import Approval, Charge, Property, World


@dataclass(frozen=True)
class Failure:
    code: str
    phase: str  # "authorization", "precondition", "step" or "goal"
    step: int | None
    precondition: int | None
    safety_limit: int | None
    robot: str | None
    reason: str | None = None  # S262: the reason of the `fail` statement


@dataclass(frozen=True)
class LimitResult:
    limit: ir.SafetyLimit | ir.RegionLimit | ir.SeparationLimit | ir.ContactLimit
    # unit_unspecified_not_enforced, checked_against_profile_not_enforced (max_speed),
    # checked_against_world_not_enforced (a region limit, RoboLang 1.7), failed_check, not_checked
    status: str


@dataclass(frozen=True)
class PreconditionResult:
    index: int
    condition: ir.Condition
    result: Truth | None  # None: not evaluated
    source: str | None = None  # goal only, RoboLang 1.4: "task" or the label of the branch, e.g. "3.then"


@dataclass(frozen=True)
class Observation:
    object: str
    present: bool | None
    location: str | None
    held_by: str | None


@dataclass(frozen=True)
class Reading:
    """
    A measured value (RoboLang 1.6, decision 0036 V8): `value` +- `uncertainty` in `unit` (a Decimal; for a label
    the text, with no unit and no uncertainty; for a count, no unit and uncertainty 0), of `subject` as read by `sensor`
    at `t_ms`.
    """

    subject: str
    kind: str
    value: Decimal | str
    unit: str | None
    uncertainty: Decimal | None
    sensor: str
    t_ms: Decimal
    # RoboLang 2.6 (decision 0052 clarification 10): the exact (value, uncertainty) of a computed value whose shown
    # `value` and `uncertainty` were cut to 28 significant digits; None when what is shown is exact
    exact: tuple[Fraction, Fraction] | None = None
    # RoboLang 2.9 (decision 0055 X3): nobody is in the sensor's range. Then `value` is the range (m) and the reading is
    # a known value larger than it, and nothing more
    beyond: bool = False


@dataclass(frozen=True)
class Computation:
    """RoboLang 2.6 (decision 0052 C9): what a `let` computed: its expression as written and the values it read."""

    expression: str
    inputs: tuple[tuple[str, Reading], ...]


@dataclass(frozen=True)
class Message:
    robot: str
    channel: str
    message: str | None  # None when a measured value is sent
    status: str = "recorded"
    value: Reading | None = None  # RoboLang 1.6: the typed value sent (decision 0036 V8)


@dataclass(frozen=True)
class ActionRequest:
    """
    RoboLang 1.8 (decision 0040 A7): what a `do` asked of the robot's controller. `value` is the quantity or text of
    the step, `result` the state label the profile declares. The status is always "requested": the effect counts only
    through an `in_state` condition.
    """

    robot: str
    action: str
    target: str
    value: ir.QuantityLit | ir.TextLit | None
    result: str
    status: str = "requested"
    version: int | None = None  # RoboLang 2.13 (decision 0059 T3): the version that ran; None: the action has none


@dataclass(frozen=True)
class StepResult:
    index: int
    step: ir.Step
    status: str  # succeeded, failed, not_run; RoboLang 2.11: cut (an interrupt stopped it, it changed nothing)
    t_start_ms: Decimal | None
    t_end_ms: Decimal | None
    observation: Observation | None
    message: Message | None
    condition_result: Truth | None
    path: str = ""  # the label of the step (ir.walk), e.g. "3.then.1"
    handled: str | None = None  # RoboLang 1.5: the code of a failure its handler took over (decision 0033 F2)
    reading: Reading | None = None  # RoboLang 1.6: what a `measure` read
    action: ActionRequest | None = None  # RoboLang 1.8: what a `do` requested
    computation: Computation | None = None  # RoboLang 2.6: what a `let` computed


@dataclass(frozen=True)
class Decision:
    """One `if` that was reached (RoboLang 1.4). `branch` is "then", "else" or "none" (the condition was unknown)."""

    step: str  # path label of the `if`
    index: int
    condition_result: Truth
    branch: str
    t_ms: Decimal


@dataclass(frozen=True)
class AppliedEvent:
    t_ms: Decimal
    fact: str
    target: str
    value: bool | Property | Charge | Approval


@dataclass(frozen=True)
class Interruption:
    """
    RoboLang 2.11 (decision 0057 I3 to I8): one interrupt that fired. `interrupt` is its number (1-based, in the order
    written), `where` is "start" (before any step of the run began), "between" (between two steps: nothing was cut) or
    "inside" (it cut the running steps `cut`, as step numbers). `ending` is "fail" (it ended in a
    `fail`, or a step of it failed), "resume" or "end" (it reached its end: the goal decides).
    """

    interrupt: int
    t_ms: Decimal
    where: str
    cut: tuple[int, ...]
    ending: str


@dataclass(frozen=True)
class RobotState:
    ready: bool | None
    location: str | None  # None: an interrupt cut its move and it is between places (RoboLang 2.11, decision 0057 I5)
    holding: str | None


@dataclass(frozen=True)
class ObjectState:
    present: bool | None
    location: str | None
    held_by: str | None
    state: str | None = None  # RoboLang 1.8, world file 1.4


@dataclass(frozen=True)
class RegionState:
    clear: bool | None


@dataclass(frozen=True)
class SensorState:
    robot: str | None
    available: bool | None


@dataclass(frozen=True)
class FinalWorld:
    """Each field is a tuple of (id, state) pairs sorted by ID (section 5.4)."""

    robots: tuple[tuple[str, RobotState], ...]
    objects: tuple[tuple[str, ObjectState], ...]
    regions: tuple[tuple[str, RegionState], ...]
    sensors: tuple[tuple[str, SensorState], ...]
    location_states: tuple[tuple[str, str], ...] = ()  # world file 1.4: the locations that have a state, by ID


@dataclass(frozen=True)
class BranchResult:
    """
    RoboLang 2.8 (decision 0054 P4, P5): one branch of a `together`. `robot` is the robot its steps name (None when
    none does); `first` and `count` are the index of its first step and the number of steps written in it (its
    nested steps included); `outcome` is "completed", "failed" (its own unhandled failure, at step `failed_at`) or
    "stopped" (another branch failed: it stopped before step `stopped_before`, its next step boundary).
    """

    number: int
    robot: str | None
    first: int
    count: int
    outcome: str
    t_start_ms: Decimal
    t_end_ms: Decimal
    failed_at: int | None = None
    stopped_before: int | None = None


@dataclass(frozen=True)
class BlockResult:
    """RoboLang 2.8: one `together` that was reached: its step, its start and its join, and each branch."""

    index: int
    path: str
    status: str  # succeeded, failed
    t_start_ms: Decimal
    t_end_ms: Decimal
    failed_branch: int | None
    branches: tuple[BranchResult, ...]


@dataclass(frozen=True)
class RunResult:
    task_name: str
    bindings: tuple[tuple[str, str], ...]
    states: tuple[str, ...]
    state: str
    failure: Failure | None
    cancelled_before_step: int | None
    safety_limits: tuple[LimitResult, ...]
    preconditions: tuple[PreconditionResult, ...]
    goal: tuple[PreconditionResult, ...] | None  # None for a task without a goal (RoboLang 1.1, 1.2)
    steps: tuple[StepResult, ...]
    events_applied: tuple[AppliedEvent, ...]
    end_t_ms: Decimal
    final_world: FinalWorld
    decisions: tuple[Decision, ...] = ()
    messages: tuple[ReceivedMessage, ...] = ()  # RoboLang 2.1: what arrived from the start of the run to its end
    choices: tuple[Choice, ...] = ()  # RoboLang 2.3 (decision 0045 C7): every choice that was reached, in order
    blocks: tuple[BlockResult, ...] = ()  # RoboLang 2.8 (decision 0054): every `together` that was reached, in order
    interruptions: tuple[Interruption, ...] = ()  # RoboLang 2.11 (decision 0057): every interrupt that fired, in order
    attempts: tuple[StepResult, ...] = ()  # RoboLang 2.11: every step that ran or was cut, each time, in order


class SimulationInputError(ValueError):
    """`run` was given a task and a world that do not belong together. Nothing was run."""


SHARED_OBJECT = "S263"  # RoboLang 2.8 (decision 0054 P3): a branch takes an object another branch holds


class _StepFailed(Exception):
    def __init__(self, code: str, condition_result: Truth | None = None, reason: str | None = None):
        super().__init__(code)
        self.code = code
        self.reason = reason
        self.condition_result = condition_result  # a `wait until` that timed out records its last value


class _Cut(Exception):
    """
    RoboLang 2.11 (decision 0057 I5): an interrupt fires at `t`, inside a running step. Raised inside a step that waits
    or takes time; for a branch of a `together` it is thrown into the branch (`resume`: the cut step starts again).
    """

    def __init__(self, index: int = 0, t: Decimal = Decimal(0), resume: bool = False):
        super().__init__(index)
        self.index, self.t, self.resume = index, t, resume


class _RunOver(Exception):
    """An interrupt ended the run: with a `fail` (the failure is set), or by reaching its end (the goal decides)."""


class _Hooks:
    """What a step that takes time needs from the run when the task has interrupts (RoboLang 2.11, decision 0057)."""

    def __init__(self, sleep, watch, marks):
        self.sleep, self.watch, self.marks = sleep, watch, marks


class _Wait:
    """
    What a branch of a `together` waits for (RoboLang 2.8): a time (`wake`), or a condition up to `deadline`.
    RoboLang 2.11: `boundary` is a branch that has just finished a step and waits for the interrupts to be looked at,
    at that instant, before its next step starts.
    """

    def __init__(self, wake: Decimal | None = None, condition: ir.Condition | None = None,
                 deadline: Decimal | None = None, last: Truth | None = None, boundary: bool = False):
        self.wake, self.condition, self.deadline, self.last = wake, condition, deadline, last
        self.boundary = boundary


class _Block:
    """One `together` being run: a failure or a cancel of any branch stops the others at their next step."""

    def __init__(self) -> None:
        self.stopping = False
        self.failure: Failure | None = None  # the first branch failure, in the order it happened (P5)
        self.failed_branch: int | None = None
        self.cancelled: int | None = None
        self.results: list[BranchResult] = []
        self.interrupted = False  # RoboLang 2.11: an interrupt ended the run while the block ran


class _Branch:
    def __init__(self, number: int, block: _Block, robot: str | None, first: int, count: int, start: Decimal):
        self.number, self.block, self.robot = number, block, robot
        self.first, self.count, self.start = first, count, start
        self.gen = None
        self.wait: _Wait | None = None
        self.done = False
        self.end = start
        self.failure: Failure | None = None
        self.stopped_before: int | None = None
        self.current: tuple[int, ir.Step, str, Decimal] | None = None  # (index, step, label, start) while it runs one


class _State:
    """The private mutable copy of the world facts."""

    def __init__(self, world: World):
        self.world = world
        self.params: frozenset[str] = frozenset()  # the task's parameters; a run sets it, a name outside it is a choice
        self.ready = {k: v.ready for k, v in world.robots.items()}
        self.location = {k: v.location for k, v in world.robots.items()}
        self.holding: dict[str, str | None] = {k: None for k in world.robots}
        self.present = {k: v.present for k, v in world.objects.items()}
        self.at = {k: v.location for k, v in world.objects.items()}
        self.held_by = {k: v.held_by for k, v in world.objects.items()}
        for name, holder in self.held_by.items():
            if holder is not None:
                self.holding[holder] = name
        self.clear = {k: v.clear for k, v in world.regions.items()}
        self.available = {k: v.available for k, v in world.sensors.items()}
        self.props = {k: {p.kind: p for p in v.properties} for k, v in world.objects.items()}  # world file 1.2
        # world file 1.7 (decision 0044 D1): the fill and count of a location, read as an object's are
        self.props.update({k: {p.kind: p for p in world.location_properties.get(k, ())} for k in world.locations})
        self.charge = {k: v.charge for k, v in world.robots.items()}  # world file 1.9: None is an unknown charge
        # world file 1.14 (decision 0059 T4): (robot, action, version) -> approved; changed only by scheduled events
        self.approved = {(r.id, a.name, v.number): v.approved
                         for r in world.robots.values() for a in r.actions for v in a.versions}
        self.near: dict[str, Decimal] = {}  # world file 1.10: location -> metres to the nearest person (none: nobody)
        self.moving: dict[str, str] = {}  # RoboLang 2.11: a robot on its way -> its target
        self.cut_to: dict[str, str] = {}  # RoboLang 2.11: a robot cut between places -> the target of its cut move
        self.state = {k: v.state for k, v in world.objects.items()}  # world file 1.4
        self.location_state = dict(world.location_states)
        self.request: ActionRequest | None = None  # what the step just run requested (RoboLang 1.8)
        self.computation: Computation | None = None  # what the step just run computed (RoboLang 2.6)
        self.values: dict[str, Reading] = {}  # the bindings of `measure` (RoboLang 1.6)
        self.clock = Decimal(0)
        self.origin = Decimal(0)  # the clock when the current run reached RUNNING (a mission's later runs start later)
        # RoboLang 2.7 (decision 0053 D1): the clock a day form is counted from: the start of the task run, and the
        # start of the mission when the mission's own `until` is evaluated
        self.day_origin = Decimal(0)
        self.incoming = message_events(world)  # RoboLang 2.1: the world's messages, in time order
        self.message_origin = Decimal(0)  # a message counts from here: the start of the run (a mission until: its own)
        self.next_event = 0
        self.applied: list[AppliedEvent] = []
        self.advance(Decimal(0))  # RoboLang 2.9 (decision 0055 X6): a people event at 0 is there at the first reading

    def advance(self, t: Decimal) -> None:
        """Set the clock to `t` and apply every event with at <= t not yet applied (4.2)."""
        self.clock = t
        events = self.world.events
        while self.next_event < len(events) and events[self.next_event].at_ms <= t:
            event = events[self.next_event]
            self.next_event += 1
            if event.fact == "message":  # held by the world: it counts through a `message_received` condition
                continue
            if event.fact == "robot_ready":
                self.ready[event.target] = event.value
            elif event.fact == "region_clear":
                self.clear[event.target] = event.value
            elif event.fact == "property":
                self.props[event.target][event.value.kind] = event.value
            elif event.fact == "charge":  # world file 1.9 (decision 0048 S4): the only thing that changes a charge
                self.charge[event.target] = event.value
            elif event.fact == "person":  # world file 1.10 (decision 0055 X6): the latest event at a place counts
                self.near[event.target] = event.value
            elif event.fact == "approval":  # world file 1.14 (decision 0059 T4): a person (de)approves a version
                self.approved[(event.target, event.value.action, event.value.version)] = event.value.approved
            else:
                self.available[event.target] = event.value
            if event.fact != "person":  # X9: the record holds only the distances read, not where people are
                self.applied.append(AppliedEvent(event.at_ms, event.fact, event.target, event.value))

    def freeze(self) -> FinalWorld:
        w = self.world
        return FinalWorld(
            tuple((k, RobotState(self.ready[k], None if self.location[k] == BETWEEN else self.location[k],
                                 self.holding[k])) for k in sorted(w.robots)),
            tuple((k, ObjectState(self.present[k], self.at[k], self.held_by[k], self.state[k]))
                  for k in sorted(w.objects)),
            tuple((k, RegionState(self.clear[k])) for k in sorted(w.regions)),
            tuple((k, SensorState(w.sensors[k].robot, self.available[k])) for k in sorted(w.sensors)),
            tuple(sorted(self.location_state.items())),
        )


def _require_ready(ready: bool | None) -> None:
    if ready is not True:
        raise _StepFailed("S202" if ready is None else "S201")


def _object_at(state: _State, obj: str, location: str) -> Truth:
    """Present, not held, and at `location`. An absent object is not there; an unknown one may be."""
    present = state.present[obj]
    if present is not True:
        return Truth.of(present)
    return Truth.of(state.held_by[obj] is None and state.at[obj] == location)


def _holding(state: _State, robot: str, obj: str) -> Truth:
    present = state.present[obj]
    if present is not True:
        return Truth.of(present)
    return Truth.of(state.holding[robot] == obj)


def _sensor_id(task: ir.Task, bound: dict[str, str], name: str) -> str:
    """The world sensor a task's `sensor_ok` or `inspect` names: a bound parameter in 1.3, else the ID itself."""
    return bound[name] if task.typed_sensors else name


def _take(state: _State, sensor_id: str, kind: str, obj: str, robot: str | None) -> Reading:
    """
    One reading of `kind` of `obj` by sensor `sensor_id` now (decision 0036 V2, V9), or _StepFailed. Everything is
    checked before the reading exists, in this order: the sensor is declared (and, for a `measure`, mounted on `robot`:
    S231), available (S232, S233), declares the kind (S234); the object is present (S213, S214); a contact reading
    has the robot at the object (S235); the object has a value for the kind (S236). A live reading in a `wait until`
    has no robot: `robot` is None, and a contact reading uses the robot the sensor is mounted on. RoboLang 2.2 (decision
    0044 D1): `obj` may be a location, which is always there (no S213, S214) and is where the robot is when it is.
    """
    sensor = state.world.sensors.get(sensor_id)
    if sensor is None or (robot is not None and sensor.robot != robot):
        raise _StepFailed("S231")
    available = state.available[sensor_id]
    if available is not True:
        raise _StepFailed("S233" if available is None else "S232")
    measure = sensor.measure(kind)
    if measure is None:
        raise _StepFailed("S234")
    if sensor.learned is not None and obj not in sensor.learned.on:  # RoboLang 2.13 (decision 0059 T5)
        raise _StepFailed(NO_CHARGE)  # S239: a learned sensor reports for the things it learned only
    place = obj in state.world.locations  # a location is not an object: it has no presence, and it is where it is
    present = True if place else state.present[obj]
    if present is not True:
        raise _StepFailed("S214" if present is None else "S213")
    if measure.contact:
        holder = robot if robot is not None else sensor.robot
        # an object the robot holds is at the robot; otherwise it must be at the robot's location
        if holder is None or not (obj == state.location[holder] if place
                                  else state.held_by[obj] == holder or state.at[obj] == state.location[holder]):
            raise _StepFailed("S235")
    prop = state.props[obj].get(kind)
    if prop is None:
        raise _StepFailed("S236")
    if kind == LABEL:
        return Reading(obj, kind, prop.value, None, None, sensor_id, state.clock)
    if kind == COUNT:  # exact: no unit, uncertainty 0 (decision 0044 K3)
        return Reading(obj, kind, prop.value, None, Decimal(0), sensor_id, state.clock)
    return Reading(obj, kind, convert(prop.value, prop.unit, measure.unit), measure.unit, measure.uncertainty,
                   sensor_id, state.clock)


def _person_reading(state: _State, sensor_id: str, robot: str) -> Reading:
    """
    One reading of the distance from `robot` to the nearest person `sensor_id` detects, now (RoboLang 2.9, decision
    0055 X2, X3). The sensor is declared and on `robot` (S231), available (S232, S233) and declares `person_distance`
    (S234). A person who is within the sensor's range at the robot's place is read as that distance, with the sensor's
    uncertainty; with nobody within range the reading is **beyond** it: known, larger than the range and nothing more.
    """
    sensor = state.world.sensors.get(sensor_id)
    if sensor is None or sensor.robot != robot:
        raise _StepFailed("S231")
    available = state.available[sensor_id]
    if available is not True:
        raise _StepFailed("S233" if available is None else "S232")
    measure = sensor.measure(PERSON)
    if measure is None:
        raise _StepFailed("S234")
    where = state.moving.get(robot, state.location[robot])  # RoboLang 2.11: a moving robot reads its target's people
    if where == BETWEEN:  # a robot cut between places reads the people of its cut move's target (0057 erratum I11)
        where = state.cut_to[robot]
    near = state.near.get(where)
    if near is None or near > measure.range:
        return Reading(robot, PERSON, measure.range, "m", Decimal(0), sensor_id, state.clock, beyond=True)
    return Reading(robot, PERSON, near, "m", measure.uncertainty, sensor_id, state.clock)


def _clock_reading(state: _State, kind: str, robot: str | None, dated: bool = False) -> Reading:
    """
    One reading of the world clock now (RoboLang 1.9, decision 0042). `time` is the clock's start plus the simulated
    time, in seconds since midnight of the start day (S237 with no clock, S238 once the day has ended: T4, T7);
    `elapsed` is the simulated time since the run reached `RUNNING` (K6). Exact: uncertainty 0 (T7). RoboLang 2.7
    (`dated`, decision 0053 D3, D5): a `time` never leaves its day for a reason of its own (it is an instant, told in
    local time from the zone), and `date` is the local calendar date, as a day number.
    """
    if kind == "elapsed":
        return Reading(robot or "clock", kind, (state.clock - state.origin) / 1000, "s", Decimal(0), "clock",
                       state.clock)
    clock = state.world.clock
    if clock is None:
        raise _StepFailed("S237")
    if kind == "date":
        try:
            return Reading(robot or "clock", kind, Decimal(date_ordinal(clock, state.clock)), None, Decimal(0),
                           "clock", state.clock)
        except NoSuchTime:
            raise _StepFailed(S240) from None
    seconds = clock.start_s + state.clock / 1000
    if seconds >= DAY_S and not dated:
        raise _StepFailed("S238")
    return Reading(robot or "clock", kind, seconds, "s", Decimal(0), "clock", state.clock)


def _charge_reading(state: _State, robot: str) -> Reading:
    """
    One reading of the charge of `robot` now (RoboLang 2.4, decision 0048 S1, S4): its value in %, with the uncertainty
    of the world's fact (exact when the world gives none). A robot with no charge in the world has an unknown one: the
    step fails (S239), which fails closed.
    """
    charge = state.charge[robot]
    if charge is None:
        raise _StepFailed(NO_CHARGE)
    return Reading(robot, "charge", charge.value, "%", charge.uncertainty, "robot", state.clock)


def _forecast_reading(state: _State, bound: dict[str, str], step: ir.ReadForecast) -> Reading:
    """
    One reading of the controller's forecast for the robot now (RoboLang 2.12, decision 0058 P1, P2, P3, P6): the charge
    in % a drive from where the robot is now, through the stops in order, to the target uses, or how long it can still
    run, each with the uncertainty of the world's estimate (exact when it gives none). A robot with no forecast, or a
    forecast that does not cover the route (or a robot between places, which no route starts from), gives no reading:
    the step fails (S239), which fails closed. Nothing in the world is changed: the charge still falls only by event.
    """
    robot = bound[step.robot]
    forecast = state.world.robots[robot].forecast
    if forecast is None:
        raise _StepFailed(NO_CHARGE)
    if step.reading == "runtime_left":
        runtime = forecast.runtime_left
        if runtime is None:
            raise _StepFailed(NO_CHARGE)
        return Reading(robot, "elapsed", runtime.value, runtime.unit, runtime.uncertainty, "robot", state.clock)
    entry = forecast.route(state.location[robot], bound[step.to], tuple(bound[stop] for stop in step.via))
    if entry is None:
        raise _StepFailed(NO_CHARGE)
    return Reading(robot, "charge", entry.value, "%", entry.uncertainty, "robot", state.clock)


def _val(reading: Reading) -> Val:
    """A binding's value as a calculation reads it: exact, with its uncertainty."""
    if reading.exact is not None:
        return Val(reading.kind, reading.exact[0], reading.unit, reading.exact[1])
    return to_val(reading.kind, reading.value, reading.unit, reading.uncertainty)


def _literal_value(clock, day, seconds, origin) -> Fraction:
    """The seconds, as a `time` reading counts them, of a time literal with its day (RoboLang 2.7). S237: no clock."""
    if clock is None:
        raise _StepFailed("S237")
    return Fraction(literal_s(clock, day, seconds, origin))


def _let(state: _State, step: ir.Let, dated: bool = False) -> Reading:
    """RoboLang 2.6 (decision 0052 C2 to C4, C9): the value of the expression, exact, with its uncertainty. S238."""
    expression = ir.neutral_expression(step.expression)
    clock = state.world.clock
    try:
        if dated:  # RoboLang 2.7 (decision 0053 D5): a literal carries its day, and a time may cross midnight
            value = evaluate(
                expression, lambda name: _val(state.values[name]),
                lambda e: _literal_value(clock, e.day, e.seconds, state.day_origin),
                lambda e: Fraction(dt.date.fromisoformat(e.value).toordinal()))
        else:
            value = evaluate(expression, lambda name: _val(state.values[name]))
    except TimeOutOfDay:  # a time before midnight or at or past the next one: fails closed (C3, point 7)
        raise _StepFailed("S238") from None
    except NoSuchTime:
        raise _StepFailed(S240) from None
    spread = abs(value.spread)
    shown_value, shown_spread = shown(value.value), shown(spread)
    exact = None if Fraction(shown_value) == value.value and Fraction(shown_spread) == spread \
        else (value.value, spread)
    reading = Reading(step.binding, value.kind, shown_value, value.unit, shown_spread, "let", state.clock, exact)
    state.computation = Computation(expression_text(expression), tuple(
        (name, state.values[name]) for name in expression_names(expression)))
    state.values[step.binding] = reading
    return reading


def _bind_message(state: _State, condition: ir.Condition) -> None:
    """RoboLang 2.6 (0052 C6): `message_received ... as NAME`, true now: bind the text of the first message that
    made it true (it arrived from an allowed sender, with the text asked for, at or after the run's start)."""
    if not isinstance(condition, ir.MessageReceived) or condition.binding is None:
        return
    allowed = state.world.channels[condition.channel]
    for event in state.incoming:
        if event.at_ms >= state.message_origin and event.target == condition.channel and event.value.sender in allowed \
                and (condition.text is None or same_text(condition.text, event.value.text)):
            state.values[condition.binding] = Reading(event.target, TEXT, event.value.text, None, None, "message",
                                                      event.at_ms)
            return


def _side(task: ir.Task, state: _State, bound: dict[str, str],
          operand: ir.Operand) -> Interval | Beyond | str | None:
    """A comparison operand as an interval (a quantity) or text (a label); None when a live reading cannot be taken."""
    if isinstance(operand, ir.QuantityLit):
        point = to_base(operand.value, operand.unit)
        return Interval(point, point)
    if isinstance(operand, ir.TimeLit):  # RoboLang 1.9: milliseconds since midnight, as a reading of `time` is
        hours, minutes, seconds = (int(part) for part in operand.value.split(":"))
        point = Decimal((hours * 3600 + minutes * 60 + seconds) * 1000)
        if task is not None and task.dated:  # RoboLang 2.7 (decision 0053 D1, D6): its day, from the zone
            if state.world.clock is None:
                raise _StepFailed("S237")
            try:
                point = literal_s(state.world.clock, operand.day, hours * 3600 + minutes * 60 + seconds,
                                  state.day_origin) * 1000
            except NoSuchTime:
                raise _StepFailed(S240) from None
        return Interval(point, point)
    if isinstance(operand, ir.DateLit):  # RoboLang 2.7 (decision 0053 D3): a day number
        point = Decimal(dt.date.fromisoformat(operand.value).toordinal())
        return Interval(point, point)
    if isinstance(operand, ir.TextLit):
        return operand.value
    if isinstance(operand, ir.LiveClock):  # not taken with no clock or after the day's end: the step fails (T7, T4)
        reading = _clock_reading(state, operand.reading, None, task is not None and task.dated)
        return reading_interval(reading.value, reading.uncertainty, reading.unit)
    if isinstance(operand, ir.LiveCharge):  # RoboLang 2.4 (decision 0048 S3): an unknown charge is unknown
        try:
            reading = _charge_reading(state, bound[operand.robot])
        except _StepFailed:
            return None
        return reading_interval(reading.value, reading.uncertainty, reading.unit)
    if isinstance(operand, ir.LivePerson):  # RoboLang 2.9 (decision 0055 X4): a sensor that fails is unknown
        try:
            reading = _person_reading(state, _sensor_id(task, bound, operand.sensor), bound[operand.robot])
        except _StepFailed:
            return None
    elif isinstance(operand, ir.LiveReading):
        try:
            reading = _take(state, _sensor_id(task, bound, operand.sensor), operand.reading, bound[operand.obj], None)
        except _StepFailed:
            return None  # the reading cannot be taken now: this comparison is unknown (decision 0036 V4)
    else:
        reading = state.values[operand.name]
    if reading.beyond:
        return Beyond(to_base(reading.value, reading.unit))
    if isinstance(reading.value, str):
        return reading.value
    if reading.exact is not None:  # a computed value cut for display: compare it as it is, not as it is shown
        return exact_interval(*reading.exact, reading.unit)
    return reading_interval(reading.value, reading.uncertainty, reading.unit)


def _compare(task: ir.Task, state: _State, bound: dict[str, str], condition: ir.Compare) -> Truth:
    left = _side(task, state, bound, condition.left)
    right = _side(task, state, bound, condition.right)
    if left is None or right is None:
        return Truth.UNKNOWN
    if isinstance(left, str):  # labels are exact (V7)
        return Truth.of((left == right) == (condition.op == "=="))
    if isinstance(left, Beyond) or isinstance(right, Beyond):  # RoboLang 2.9 (decision 0055 X3)
        return Truth.of(compare_beyond(condition.op, left, right))
    both = (left, right)  # a computed value may be a fraction: compare every bound as one
    left, right = (Interval(Fraction(i.lo), Fraction(i.hi)) for i in both)
    return Truth.of(compare_intervals(condition.op, left, right))


def _evaluate(task: ir.Task, state: _State, bound: dict[str, str], condition: ir.Condition) -> Truth:
    if isinstance(condition, ir.Compare):
        return _compare(task, state, bound, condition)
    if isinstance(condition, ir.Not):
        return _evaluate(task, state, bound, condition.condition).negate()
    if isinstance(condition, ir.And):
        return Truth.all_of(_evaluate(task, state, bound, c) for c in condition.conditions)
    if isinstance(condition, ir.Or):
        return Truth.any_of(_evaluate(task, state, bound, c) for c in condition.conditions)
    if isinstance(condition, ir.RobotReady):
        return Truth.of(state.ready[bound[condition.robot]])
    if isinstance(condition, ir.RegionClear):
        return Truth.of(state.clear[bound[condition.region]])
    if isinstance(condition, ir.ObjectExists):
        return Truth.of(state.present[bound[condition.obj]])
    if isinstance(condition, ir.ObjectAt):
        return _object_at(state, bound[condition.obj], bound[condition.location])
    if isinstance(condition, ir.RobotAt):
        return Truth.of(state.location[bound[condition.robot]] == bound[condition.location])
    if isinstance(condition, ir.Holding):
        return _holding(state, bound[condition.robot], bound[condition.obj])
    if isinstance(condition, ir.MessageReceived):
        return _message_received(state, condition)
    if isinstance(condition, ir.Approved):  # RoboLang 2.13 (decision 0059 T4): a version not listed is unknown
        return Truth.of(state.approved.get((bound[condition.robot], condition.action, condition.version)))
    if isinstance(condition, ir.InState):  # RoboLang 1.8 (decision 0040 A2): no known state is unknown, fail closed
        target = bound[condition.target]
        held = state.state[target] if target in state.state else state.location_state.get(target)
        return Truth.UNKNOWN if held is None else Truth.of(held == condition.label)
    sensor = _sensor_id(task, bound, condition.sensor)
    if sensor in state.available:
        return Truth.of(state.available[sensor])
    return Truth.UNKNOWN  # no sensor of that name is declared


def _message_received(state: _State, condition: ir.MessageReceived) -> Truth:
    """
    RoboLang 2.1 (decision 0043): true once a message from an allowed sender has arrived on the channel, with the
    text when there is one, at or after the start of the run (S2, C4) and no later than now; latched (C7). A channel
    with no message yet is false (S5). A world with no channels has no message service: unknown, fails closed (C1).
    """
    allowed = state.world.channels.get(condition.channel)
    if allowed is None:
        return Truth.UNKNOWN
    for event in state.incoming:
        if event.at_ms > state.clock:
            break
        if event.at_ms >= state.message_origin and event.target == condition.channel and event.value.sender in allowed \
                and (condition.text is None or same_text(condition.text, event.value.text)):
            return Truth.TRUE
    return Truth.FALSE


def _authorize(task: ir.Task, world: World, bindings: tuple[tuple[str, str], ...],
               elapsed_ms: Decimal = Decimal(0)):
    """Section 4.3. Returns (limit results, Failure or None). `elapsed_ms`: the time gone before a mission's run."""
    bound = dict(bindings)
    robots = [bound[p.name] for p in task.parameters if p.type == "robot"]
    statuses: list[str] = []
    failure = None
    for index, limit in enumerate(task.safety, start=1):
        if failure is not None:
            statuses.append("not_checked")
            continue
        if isinstance(limit, ir.RegionLimit):  # section 15.3: the first problem fails the run
            problems = limit_problems(task, world, bound, limit)
            if problems:
                statuses.append("failed_check")
                failure = Failure(problems[0].code, "authorization", None, None, index, problems[0].robot)
            else:
                statuses.append(CHECKED)
            continue
        if isinstance(limit, ir.SeparationLimit):  # RoboLang 2.9 (decision 0055 X5): a request, never enforced
            problems = separation_problems(task, world, bound, limit)
            if problems:
                statuses.append("failed_check")
                failure = Failure(problems[0].code, "authorization", None, None, index, problems[0].robot)
            else:
                statuses.append(CHECKED)
            continue
        if isinstance(limit, ir.ContactLimit):  # RoboLang 2.10 (decision 0056 F3): a request, never enforced
            problems = contact_problems(task, world, bound, limit)
            if problems:
                statuses.append("failed_check")
                failure = Failure(problems[0].code, "authorization", None, None, index, problems[0].robot)
            else:
                statuses.append(CHECKED)
            continue
        if limit.limit.unit is None:
            statuses.append("unit_unspecified_not_enforced")
            continue
        code, culprit = None, None
        for robot in robots:
            speeds = {s.unit: s.value for s in world.robots[robot].max_speed}
            if limit.limit.unit not in speeds:
                code, culprit = "S002", robot
            elif limit.limit.value > speeds[limit.limit.unit]:
                code, culprit = "S001", robot
            if code is not None:
                break
        if code is None:
            statuses.append("checked_against_profile_not_enforced")
        else:
            statuses.append("failed_check")
            failure = Failure(code, "authorization", None, None, index, culprit)
    if failure is None:  # RoboLang 1.8: the declared actions, after the limits (decision 0040 A6, C7)
        problems = step_problems(task, world, bound) or action_problems(task, world, bound) \
            or clock_problems(task, world, bound, elapsed_ms) \
            or message_problems(task, world) or choice_problems(task, world, bound) \
            or charge_problems(task, world, bound, elapsed_ms) or learned_problems(task, world, bound, elapsed_ms) \
            or interrupt_problems(task, world, bound)
        if problems:
            failure = Failure(problems[0].code, "authorization", problems[0].step, problems[0].precondition, None,
                              problems[0].robot)
    return tuple(LimitResult(lim, status) for lim, status in zip(task.safety, statuses)), failure


def _region_guard(task: ir.Task, state: _State, bound: dict[str, str], step: ir.Move | ir.Place) -> None:
    """
    A region limit is checked before the run for the robots and places a task names (S003, S004). A robot or a
    place that a `choose` bound (RoboLang 2.3) is known only now: the step then fails with the same code when the
    robot does not honour the limit or the place is where the limit forbids (decision 0045 C11).
    """
    world = state.world
    for limit in task.separation_limits:  # RoboLang 2.9 (decision 0055 X5): a robot a `choose` bound
        if step.robot not in state.params and limit.kind not in world.robots[bound[step.robot]].honours:
            raise _StepFailed("S003")
    for limit in task.region_limits:
        region = bound[limit.region]
        if step.robot not in state.params and limit.kind not in world.robots[bound[step.robot]].honours:
            raise _StepFailed("S003")
        if step.target not in state.params:
            contains = world.regions[region].contains
            if contains is not None and ((bound[step.target] in contains) == (limit.kind == "no_go_region")):
                raise _StepFailed("S004")


def _force_guard(task: ir.Task, state: _State, bound: dict[str, str], step: ir.Step) -> None:
    """
    RoboLang 2.10 (decision 0056): the checks before the run for a robot a `choose` bound (RoboLang 2.3) are made when
    its step runs, with the same code: a contact limit the robot does not honour (S003), a grip limit below its range
    (S014) and an action that takes no force limit (S015).
    """
    if step.robot in state.params:
        return
    world, robot = state.world, bound[step.robot]
    for limit in task.contact_limits:
        if limit.kind not in world.robots[robot].honours:
            raise _StepFailed("S003")
    if isinstance(step, ir.Grasp) and step.limit is not None and grip_problem(world, robot, step.limit):
        raise _StepFailed("S014")
    if isinstance(step, ir.Do) and step.limit is not None and press_problem(world, robot, step.action):
        raise _StepFailed("S015")


def _step_ms(state: _State, bound: dict[str, str], step: ir.Step) -> Decimal:
    """
    The time a step takes (RoboLang 2.11, decision 0057 I4): the robot's time for a `move`, `grasp`, `place` or `do` in
    the world, 0 where it gives none, and 0 for a `move` to where the robot already is (it is no act).
    """
    if isinstance(step, ir.Move):
        robot = bound[step.robot]
        if state.location[robot] == bound[step.target]:
            return Decimal(0)
        return state.world.robots[robot].step_ms("move", state.location[robot], bound[step.target])
    if isinstance(step, (ir.Grasp, ir.Place, ir.Do)):
        return state.world.robots[bound[step.robot]].step_ms(step.KIND)
    return Decimal(0)


def _execute(task: ir.Task, state: _State, bound: dict[str, str], step: ir.Step, defer: list | None = None,
             hooks: _Hooks | None = None):
    """
    Perform one step. Returns (observation, message, condition_result, reading). Raises _StepFailed.

    RoboLang 2.11 (decision 0057): with `defer` (a list), the effect of a `move`, `grasp`, `place` or `do` is not made
    now: its checks are, and the effect is appended to `defer` to be made when the step's time has passed (a step that
    an interrupt cuts changes nothing). `hooks` lets a wait be cut by an interrupt.
    """
    def commit(effect) -> None:
        defer.append(effect) if defer is not None else effect()

    if isinstance(step, (ir.Move, ir.Grasp, ir.Place, ir.Do)):
        _force_guard(task, state, bound, step)
    if isinstance(step, (ir.Move, ir.Place)):
        _region_guard(task, state, bound, step)
    if isinstance(step, ir.Move):
        robot = bound[step.robot]
        _require_ready(state.ready[robot])
        target = bound[step.target]
        commit(lambda: state.location.__setitem__(robot, target))  # a held object has no location of its own
    elif isinstance(step, ir.Grasp):
        robot, obj = bound[step.robot], bound[step.obj]
        _require_ready(state.ready[robot])
        if not state.world.robots[robot].gripper:
            raise _StepFailed("S211")
        if state.holding[robot] is not None:
            raise _StepFailed("S212")
        if state.present[obj] is not True:
            raise _StepFailed("S214" if state.present[obj] is None else "S213")
        if state.at[obj] != state.location[robot]:
            raise _StepFailed("S215")
        if step.limit is not None and grip_stops(state.world, robot, obj, step.limit):  # RoboLang 2.10 (0056 F4)
            raise _StepFailed("S274")  # the grip cannot hold it within the limit: nothing is held

        def take():
            state.at[obj] = None
            state.held_by[obj] = robot
            state.holding[robot] = obj
        commit(take)
    elif isinstance(step, ir.Place):
        robot, obj, target = bound[step.robot], bound[step.obj], bound[step.target]
        _require_ready(state.ready[robot])
        if state.holding[robot] != obj:
            raise _StepFailed("S221")
        if state.location[robot] != target:
            raise _StepFailed("S222")

        def put():
            state.at[obj] = target
            state.held_by[obj] = None
            state.holding[robot] = None
        commit(put)
    elif isinstance(step, ir.Do):  # RoboLang 1.8 (decision 0040 A7, C2)
        robot, target = bound[step.robot], bound[step.target]
        _require_ready(state.ready[robot])
        action = state.world.robots[robot].action(step.action)
        problem = _action_problem(state.world, bound, step)  # also for a robot or target a `choose` bound (2.3)
        if action is None or problem is not None:  # authorization has failed such a run already, except for a choice
            raise _StepFailed("S006" if problem is None else problem[0])
        where = state.at[target] if target in state.at else target  # an object is where it is; a location is itself
        if state.held_by.get(target) != robot and where != state.location[robot]:
            raise _StepFailed("S271")
        ran = step.version if step.version is not None else action.current  # RoboLang 2.13: the current one
        if ran is not None and state.approved[(robot, action.name, ran)] is not True:  # decision 0059 T4
            raise _StepFailed(NOT_APPROVED)  # S278: nothing happens, as for any failed `do`
        if step.limit is not None and press_stops(state.world, target, step.limit):  # RoboLang 2.10 (0056 F5)
            raise _StepFailed("S275")  # it stopped at its limit: the state is not reached, the step has not succeeded

        def act():
            if target in state.state:
                state.state[target] = action.result
            else:
                state.location_state[target] = action.result
            state.request = ActionRequest(robot, action.name, target, step.value, action.result, version=ran)
        commit(act)
    elif isinstance(step, ir.Inspect):
        robot, obj = bound[step.robot], bound[step.obj]
        sensor_id = _sensor_id(task, bound, step.sensor)
        sensor = state.world.sensors.get(sensor_id)
        if sensor is None or sensor.robot != robot:
            raise _StepFailed("S231")
        available = state.available[sensor_id]
        if available is not True:
            raise _StepFailed("S233" if available is None else "S232")
        return Observation(obj, state.present[obj], state.at[obj], state.held_by[obj]), None, None, None
    elif isinstance(step, ir.Measure):
        reading = _take(state, _sensor_id(task, bound, step.sensor), step.reading, bound[step.obj], bound[step.robot])
        state.values[step.binding] = reading
        return None, None, None, reading
    elif isinstance(step, ir.ReadClock):  # RoboLang 1.9 (decision 0042 T1): the robot is recorded, not consulted (K1)
        reading = _clock_reading(state, step.reading, bound[step.robot], task.dated)
        state.values[step.binding] = reading
        return None, None, None, reading
    elif isinstance(step, ir.Let):  # RoboLang 2.6 (decision 0052 C1)
        return None, None, None, _let(state, step, task.dated)
    elif isinstance(step, ir.ReadForecast):  # RoboLang 2.12 (decision 0058 P1): a reading the controller reports
        reading = _forecast_reading(state, bound, step)
        state.values[step.binding] = reading
        return None, None, None, reading
    elif isinstance(step, ir.ReadPerson):  # RoboLang 2.9 (decision 0055 X2): the robot's own surroundings
        reading = _person_reading(state, _sensor_id(task, bound, step.sensor), bound[step.robot])
        state.values[step.binding] = reading
        return None, None, None, reading
    elif isinstance(step, ir.ReadCharge):  # RoboLang 2.4 (decision 0048 S1, point 4): any robot of the task
        reading = _charge_reading(state, bound[step.robot])
        state.values[step.binding] = reading
        return None, None, None, reading
    elif isinstance(step, ir.WaitFor):
        end = state.clock + duration_ms_of(step.duration)
        state.advance(end) if hooks is None else hooks.sleep(end)
    elif isinstance(step, ir.WaitUntil):
        t0 = state.clock
        deadline = t0 + duration_ms_of(step.timeout)
        value = _evaluate(task, state, bound, step.condition)
        while value is not Truth.TRUE:
            pending = [e.at_ms for e in state.world.events[state.next_event:] if t0 < e.at_ms <= deadline]
            pending += [m for m in _clock_marks(state, step.condition, task) if state.clock < m <= deadline]
            if hooks is not None:  # RoboLang 2.11: the instants at which an interrupt's condition can change
                pending += [m for m in hooks.marks() if state.clock < m <= deadline]
            if not pending:
                state.advance(deadline)
                raise _StepFailed("S241", value)
            state.advance(min(pending))
            value = _evaluate(task, state, bound, step.condition)
            if value is not Truth.TRUE and hooks is not None and state.clock < deadline:
                hooks.watch()  # an interrupt may cut the wait here (strictly inside it, never at its end)
        _bind_message(state, step.condition)
        return None, None, value, None
    else:
        if step.binding is not None:  # the typed value of an earlier `measure` (decision 0036 V8)
            return None, Message(bound[step.robot], step.channel, None, value=state.values[step.binding]), None, None
        if step.template is not None:  # RoboLang 2.6 (decision 0052 C5): the text with each value written in
            return None, Message(bound[step.robot], step.channel, render_template(
                step.template, state.values, state.world.clock if task.dated else None)), None, None
        return None, Message(bound[step.robot], step.channel, step.message), None, None
    return None, None, None, None


def _clock_marks(state: _State, condition: ir.Condition, task: ir.Task) -> list[Decimal]:
    """
    The simulated times at which a live clock in `condition` can change what it decides (K5): each compared time, the
    millisecond after it (for `>` and `<=`), and the end of the day. A wait ends at the first of these, or of an event,
    where the condition is true: at the exact instant, not at the next look.
    """
    marks: list[Decimal] = []
    stack = [condition]
    while stack:
        node = stack.pop()
        if isinstance(node, (ir.And, ir.Or)):
            stack.extend(node.conditions)
        elif isinstance(node, ir.Not):
            stack.append(node.condition)
        elif isinstance(node, ir.Compare) and isinstance(node.left, ir.LiveClock):
            if isinstance(node.right, ir.BindingRef):
                reading = state.values[node.right.name]
                limit = to_base(reading.value, reading.unit)
            else:
                limit = _side(task, state, {}, node.right).lo
            at = limit - state.world.clock.start_s * 1000 if node.left.reading == "time" else limit
            marks += [at, at + 1]
            if node.left.reading == "time" and not task.dated:
                marks.append(Decimal(DAY_S - state.world.clock.start_s) * 1000)
    return marks


def _names(node, typed_sensors: bool) -> list[str]:
    """The parameter names a condition or step refers to (a sensor is a parameter name only in 1.3)."""
    if isinstance(node, (ir.And, ir.Or)):
        return [name for condition in node.conditions for name in _names(condition, typed_sensors)]
    if isinstance(node, ir.If):
        conditions = (node.condition, *(node.goal_then or ()), *(node.goal_else or ()))
        return [name for condition in conditions for name in _names(condition, typed_sensors)]
    if isinstance(node, ir.Fail):
        return []
    if isinstance(node, ir.Choose):  # the where is over the chosen name, which is no parameter
        source = node.source
        named = list(source.candidates) if isinstance(source, ir.ChooseList) \
            else [source.location] if isinstance(source, ir.ObjectsAt) else []
        found = [*named, *([node.order.reference] if node.order else [])]
        return found + [n for n in _names(node.where, typed_sensors) if n != node.name] if node.where else found
    if isinstance(node, ir.Compare):  # only a live reading names parameters: its object and sensor, or its robot
        return [name for side in (node.left, node.right)
                if isinstance(side, (ir.LiveReading, ir.LiveCharge, ir.LivePerson))
                for name in ((side.obj, side.sensor) if isinstance(side, ir.LiveReading)
                             else (side.robot, side.sensor) if isinstance(side, ir.LivePerson) else (side.robot,))]
    if isinstance(node, (ir.WaitUntil, ir.Not)):
        return _names(node.condition, typed_sensors)
    fields = ("robot", "region", "obj", "target", "location") + (("sensor",) if typed_sensors else ())
    return [getattr(node, f) for f in fields if hasattr(node, f)]


def _nested(step: ir.Step) -> int:
    """How many steps are written inside `step` (its branches, then-steps, else-steps, handler)."""
    return sum(1 for _ in ir.walk((step,))) - 1


_ACTING = (ir.Move, ir.Grasp, ir.Place, ir.Inspect, ir.Measure, ir.ReadClock, ir.ReadCharge, ir.ReadForecast,
           ir.ReadPerson, ir.Do, ir.Communicate)


def _branch_robot(steps: tuple[ir.Step, ...]) -> str | None:
    """The robot parameter a branch's steps name (one, by the static rule P2), or None for a branch with none."""
    for _, step in ir.walk(steps):
        if isinstance(step, _ACTING):
            return step.robot
    return None


def _goal_not_evaluated(goal: list[tuple[str, ir.Condition]] | None) -> tuple[PreconditionResult, ...] | None:
    """The goal of a run that ended before the last step succeeded: recorded, never evaluated."""
    if goal is None:
        return None
    return tuple(PreconditionResult(i, c, None, source) for i, (source, c) in enumerate(goal, start=1))


def _goal_failure(goal: tuple[PreconditionResult, ...]) -> Failure | None:
    """Section 4.8: any false condition is S301, else any unknown one is S302, else the goal is met."""
    results = [g.result for g in goal]
    if Truth.FALSE in results:
        return Failure("S301", "goal", None, None, None, None)
    if Truth.UNKNOWN in results:
        return Failure("S302", "goal", None, None, None, None)
    return None


def _check_inputs(task: ir.Task, world: World) -> None:
    """The trust boundary of `run`: the world must have been validated for this very task."""
    if not isinstance(task, ir.Task) or not isinstance(world, World):
        raise SimulationInputError("run() needs an ir.Task and a World from load_world")
    if world.task.name != task.name:
        raise SimulationInputError(f"the world was validated for task '{world.task.name}', not '{task.name}'")
    bound = dict(world.task.bindings)
    if [name for name, _ in world.task.bindings] != [p.name for p in task.parameters]:
        raise SimulationInputError(f"the world's bindings do not match the parameters of task '{task.name}'")
    for parameter in task.parameters:
        if not world.binds(parameter.type, bound[parameter.name]):
            raise SimulationInputError(f"parameter '{parameter.name}' is not bound to a {parameter.type}")
    steps = [step for _, step in ir.walk_task(task)]
    for _, step in ir.walk_task(task):
        if isinstance(step, ir.Together) and any(isinstance(inner, ir.Together) for branch in step.branches
                                                 for _, inner in ir.walk(branch)):
            raise SimulationInputError(f"task '{task.name}' has a 'together' inside a 'together' (decision 0054 P11)")
    chosen = {step.name for step in steps if isinstance(step, ir.Choose)}  # RoboLang 2.3: bound by a choice
    for node in (*task.preconditions, *(task.goal or ()), *steps, *(i.condition for i in task.interrupts or ())):
        for name in _names(node, task.typed_sensors):
            if name not in bound and name not in chosen:
                raise SimulationInputError(f"task '{task.name}' refers to '{name}', which is not a parameter")
    script = world.task
    for index in (*script.faults, *(() if script.cancel_before_step is None else (script.cancel_before_step,))):
        if not 1 <= index <= len(steps):
            raise SimulationInputError(f"the world scripts step {index}, outside the plan of task '{task.name}'")


def run(task: ir.Task, world: World, state: _State | None = None) -> RunResult:
    """
    Run `task` against `world` in simulation (section 4). Never mutates `world`.

    `state` is for a mission (RoboLang 2.0, decision 0041, spec/simulation-v1.0.md section 18): the one world and clock
    of the mission, carried from one task run to the next. The run reads its facts, time and events from it, and its
    times are mission time; the readings of an earlier run are gone. Without it the run starts a world of its own.

    `task` must come from the compiler (`compile_source`) or from `ir_reader.read_ir`, which re-validates
    a Task IR document in full, and `world` from `load_world` for that same task, as `robolang simulate`
    does. `run` re-checks that they belong together and raises `SimulationInputError` otherwise, before
    anything runs. A `Task` built by hand has had no static validation at all and is not supported.
    """
    _check_inputs(task, world)
    bindings = world.task.bindings
    bound = dict(bindings)  # a `choose` adds its name here, for the rest of this run only (each run chooses afresh)
    if state is None:
        state = _State(world)
    state.params = frozenset(bound)
    state.values, state.request, state.origin = {}, None, state.clock
    state.day_origin = state.clock
    state.message_origin = state.clock  # S2: a run starts fresh; a message from before it does not count
    applied_before = len(state.applied)
    limits, authorization = _authorize(task, world, bindings, state.clock)
    flat = list(ir.walk_task(task))

    def not_run(done: dict[int, StepResult]) -> tuple[StepResult, ...]:
        """Every step in order: the ones that ran, and `not_run` for the rest (also those of a branch not taken)."""
        return tuple(
            done.get(i) or StepResult(i, step, "not_run", None, None, None, None, None, label)
            for i, (label, step) in enumerate(flat, start=1)
        )

    effective = None if task.goal is None else [("task", c) for c in task.goal]  # (source, condition) (section 12)
    if authorization is not None:
        return RunResult(
            task.name, bindings, ("CREATED", "VALIDATED", "FAILED"), "FAILED", authorization, None, limits,
            tuple(PreconditionResult(i, c, None) for i, c in enumerate(task.preconditions, start=1)),
            _goal_not_evaluated(effective), not_run({}), (), state.clock, state.freeze(),
        )

    states = ["CREATED", "VALIDATED", "AUTHORIZED", "RUNNING"]
    failure = None
    cancelled = None

    pre = tuple(
        PreconditionResult(i, c, _evaluate(task, state, bound, c)) for i, c in enumerate(task.preconditions, start=1)
    )
    for p in pre:
        if p.result is not Truth.TRUE:
            failure = Failure("S101" if p.result is Truth.FALSE else "S102", "precondition", None, p.index, None, None)
            break

    attempts: list[StepResult] = []  # RoboLang 2.11: every step that ran or was cut, each time

    class Done(dict):
        """The last result of each step; every result set is also kept, in order, in `attempts`."""

        def __setitem__(self, key, value):
            super().__setitem__(key, value)
            attempts.append(value)

    done: dict[int, StepResult] = Done()
    decisions: list[Decision] = []
    choices: list[Choice] = []
    blocks: list[BlockResult] = []

    # RoboLang 2.11 (decision 0057): the interrupts of the task, the truth of each at the last look (an edge is a look
    # at which the condition is true and was not at the one before; nothing is true before the plan starts, I3),
    # whether one is running (they are masked while one runs, I8) and how the last one ended
    interrupts = task.interrupts or ()
    interruptions: list[Interruption] = []
    last = [Truth.FALSE] * len(interrupts)
    first_of: list[int] = []  # the index of the first step of each interrupt: after the plan and the earlier ones
    offset = sum(1 for _ in ir.walk(task.steps)) + 1
    for item in interrupts:
        first_of.append(offset)
        offset += sum(1 for _ in ir.walk(item.steps))
    masked = False
    resumed = False
    interrupted_end = False

    def armed() -> bool:
        return bool(interrupts) and not masked

    def watched_marks() -> list[Decimal]:
        return [m for item in interrupts for m in _clock_marks(state, item.condition, task)]

    def look(item: ir.Interrupt) -> Truth:
        try:
            return _evaluate(task, state, bound, item.condition)
        except _StepFailed:  # a clock reading that cannot be taken is unknown: an interrupt never fires on it (I3)
            return Truth.UNKNOWN

    def edges() -> int | None:
        """Look at every interrupt now: the first written that has an edge fires (I3, I8)."""
        found = None
        for j, item in enumerate(interrupts):
            value = look(item)
            if value is Truth.TRUE and last[j] is not Truth.TRUE and found is None:
                found = j
            last[j] = value
        return found

    def rearm() -> None:
        """After a `resume` (I7): a condition still true is no new edge; it must become true again."""
        for j, item in enumerate(interrupts):
            last[j] = look(item)

    def instants(t0: Decimal, t1: Decimal) -> list[Decimal]:
        """The instants strictly inside (t0, t1) at which an interrupt's condition can change: the world's events."""
        found = {e.at_ms for e in state.world.events[state.next_event:] if t0 < e.at_ms < t1}
        return sorted(found | {m for m in watched_marks() if t0 < m < t1})

    def interior() -> None:
        """Looked at strictly inside a running step: an interrupt that fires cuts it (I5)."""
        if armed():
            found = edges()
            if found is not None:
                raise _Cut(found, state.clock)

    def sleep(end: Decimal) -> None:
        """Let time pass up to `end`, looking at the interrupts at each instant strictly inside (never at `end`)."""
        if armed():
            for t in instants(state.clock, end):
                state.advance(t)
                interior()
        state.advance(end)

    hooks = _Hooks(sleep, interior, watched_marks) if interrupts else None

    def note_cut(i: int, step: ir.Step, label: str, start: Decimal, t: Decimal) -> None:
        """A cut step is not done and changes nothing, but a cut `move` leaves its robot between places (I5)."""
        done[i] = StepResult(i, step, "cut", start, t, None, None, None, label)
        if isinstance(step, ir.Move):
            state.location[bound[step.robot]] = BETWEEN
            state.cut_to[bound[step.robot]] = bound[step.target]
            state.moving.pop(bound[step.robot], None)

    def fire(k: int, cuts: tuple[int, ...]) -> None:
        """
        Run interrupt `k` (0-based) at the clock now, with every interrupt masked. Returns when it ended in a `resume`
        (the interrupts are armed again); raises _RunOver when it failed (the failure is set) or reached its end (the
        goal decides, I6).
        """
        nonlocal masked, resumed, interrupted_end
        at, where = state.clock, "inside" if cuts else ("start" if not attempts else "between")
        masked, resumed = True, False
        try:
            over = bool(drive(execute(interrupts[k].steps, first_of[k], f"i{k + 1}.")))
        finally:
            masked = False
        ending = "fail" if over else "resume" if resumed else "end"
        interruptions.append(Interruption(k + 1, at, where, cuts, ending))
        if over:
            raise _RunOver
        if resumed:
            rearm()
            return
        interrupted_end = True
        raise _RunOver

    def between() -> None:
        """Before a step starts: an interrupt that fires now cuts nothing, and if it resumes the step then starts."""
        while armed():
            found = edges()
            if found is None:
                return
            fire(found, ())

    def timed(step: ir.Step) -> tuple:
        """One step of the plan, with its time (RoboLang 2.11): its effect is made when the time has passed (I4, I5)."""
        defer: list = []
        outcome = _execute(task, state, bound, step, defer, hooks)
        ms = _step_ms(state, bound, step)
        if ms > 0:
            mover = bound[step.robot] if isinstance(step, ir.Move) else None
            if mover is not None:
                state.moving[mover] = bound[step.target]
            try:
                sleep(state.clock + ms)
            finally:
                state.moving.pop(mover, None)
        for effect in defer:
            effect()
        return outcome

    def attempt(step: ir.Step, i: int, label: str, start: Decimal) -> tuple[tuple, Decimal]:
        """A step of the plan outside a `together`: cut by an interrupt, it starts again if that resumes (I7)."""
        while True:
            try:
                return timed(step), start
            except _Cut as cut:
                note_cut(i, step, label, start, cut.t)
                fire(cut.index, (i,))
                start = state.clock

    def drive(generator):
        """Run a generator that is not a branch of a `together`: it never waits for the scheduler. Its value."""
        try:
            next(generator)
        except StopIteration as stop:
            return stop.value
        raise AssertionError("a wait outside a branch yielded")

    def wait_in_branch(step: ir.WaitFor | ir.WaitUntil):
        """
        A wait in a branch of a `together` (RoboLang 2.8): it hands the scheduler what it waits for and goes on when
        the scheduler says so. The scheduler throws `_StepFailed` into it when a `wait until` times out.
        """
        if isinstance(step, ir.WaitFor):
            yield _Wait(wake=state.clock + duration_ms_of(step.duration))
            return None
        deadline = state.clock + duration_ms_of(step.timeout)
        value = _evaluate(task, state, bound, step.condition)
        if value is not Truth.TRUE:
            yield _Wait(condition=step.condition, deadline=deadline, last=value)
            value = Truth.TRUE
        _bind_message(state, step.condition)
        return value

    def act_in_branch(step: ir.Step):
        """
        A step of a branch (RoboLang 2.11, decision 0057 I4): its checks are made now and its effect when its time has
        passed. A step that takes time hands the scheduler the instant it ends.
        """
        defer: list = []
        outcome = _execute(task, state, bound, step, defer)
        ms = _step_ms(state, bound, step)
        if ms > 0:
            mover = bound[step.robot] if isinstance(step, ir.Move) else None
            if mover is not None:
                state.moving[mover] = bound[step.target]
            try:
                yield _Wait(wake=state.clock + ms)
            finally:
                state.moving.pop(mover, None)
        for effect in defer:
            effect()
        return outcome

    def cuttable(make, branch: _Branch, i: int, step: ir.Step, label: str, started: list):
        """
        Run `make()` for a step of a branch. An interrupt cuts it where it waits: the scheduler throws `_Cut` here, and
        when that resumes the step starts again from its beginning, at the clock now (decision 0057 I7).
        """
        while True:
            branch.current = (i, step, label, started[0])
            try:
                return (yield from make())
            except _Cut:
                started[0] = state.clock
            finally:
                branch.current = None

    def shared_object(step: ir.Grasp | ir.Place, branch: _Branch, rivals: list[_Branch]) -> None:
        """RoboLang 2.8 (decision 0054 P3): a grasp of an object that another branch holds fails (S263)."""
        holder = state.held_by[bound[step.obj]]
        if isinstance(step, ir.Grasp) and holder is not None and holder != bound[step.robot] \
                and any(r is not branch and r.robot is not None and bound.get(r.robot, r.robot) == holder
                        for r in rivals):
            raise _StepFailed(SHARED_OBJECT)

    def execute(steps: tuple[ir.Step, ...], first: int, prefix: str, ctx: _Branch | None = None,
                rivals: list[_Branch] = ()):
        """
        Run a list of steps whose first has index `first`. A generator: it yields only inside a branch of a `together`
        (`ctx`), where a wait hands control back to the scheduler; its value is True when the run is over (failed or
        cancelled).
        """
        nonlocal failure, cancelled, resumed
        i = first
        took_time = False  # RoboLang 2.11: the step before took time, in a branch: look at the interrupts first
        for position, step in enumerate(steps, start=1):
            label = f"{prefix}{position}"
            if ctx is not None and ctx.block.stopping:  # P5: another branch failed: stop at this step boundary
                ctx.stopped_before = i if ctx.stopped_before is None else ctx.stopped_before
                return True
            if world.task.cancel_before_step == i:
                cancelled = i
                if ctx is not None and ctx.stopped_before is None:
                    ctx.stopped_before = i
                return True
            if took_time and ctx is not None and armed():  # the instant a step ends is between steps (decision 0057 I5)
                yield _Wait(wake=state.clock, boundary=True)
            took_time = False
            if ctx is None and not isinstance(step, ir.Resume):
                try:
                    between()
                except _RunOver:
                    return True
            start = state.clock
            try:
                if i in world.task.faults:
                    raise _StepFailed("S251")
                if isinstance(step, ir.Resume):  # RoboLang 2.11 (decision 0057 I7): the last step of an interrupt
                    resumed = True
                    done[i] = StepResult(i, step, "succeeded", start, state.clock, None, None, None, label)
                    i += 1
                    continue
                if isinstance(step, ir.Fail):
                    raise _StepFailed("S262", reason=step.reason)
                if isinstance(step, ir.If):
                    value = _evaluate(task, state, bound, step.condition)
                    if value is Truth.UNKNOWN:  # decision 0027 B3: no branch is taken on missing evidence
                        decisions.append(Decision(label, i, value, "none", state.clock))
                        raise _StepFailed("S261", value)
                    side = "then" if value is Truth.TRUE else "else"
                    if value is Truth.TRUE:
                        _bind_message(state, step.condition)
                    decisions.append(Decision(label, i, value, side, state.clock))
                    done[i] = StepResult(i, step, "succeeded", start, state.clock, None, None, value, label)
                    body, branch_goal = (step.then, step.goal_then) if side == "then" else (step.orelse, step.goal_else)
                    if branch_goal and effective is not None:
                        effective.extend((f"{label}.{side}", c) for c in branch_goal)
                    size_then = sum(1 for _ in ir.walk(step.then))
                    first_branch = i + 1 if side == "then" else i + 1 + size_then
                    if (yield from execute(body, first_branch, f"{label}.{side}.", ctx, rivals)):
                        return True
                    i += 1 + size_then + sum(1 for _ in ir.walk(step.orelse))
                    continue
                state.request = state.computation = None
                if isinstance(step, ir.Together):  # RoboLang 2.8 (decision 0054)
                    block = together(step, i, label, start)
                    blocks.append(BlockResult(i, label, "failed" if block.failure or block.interrupted
                                              else "succeeded", start, state.clock, block.failed_branch,
                                              tuple(block.results)))
                    if block.interrupted:  # RoboLang 2.11: an interrupt cut every branch, and ended the run
                        done[i] = StepResult(i, step, "cut", start, state.clock, None, None, None, label)
                        return True
                    done[i] = StepResult(i, step, "failed" if block.failure else "succeeded", start, state.clock,
                                         None, None, None, label,
                                         block.failure.code if block.failure and step.orelse is not None else None)
                    if block.cancelled is not None:
                        done.pop(i)
                        cancelled = block.cancelled
                        return True
                    lead = _nested(step) - sum(1 for _ in ir.walk(step.orelse or ()))
                    if block.failure is not None:
                        if step.orelse is None:
                            failure = block.failure
                            return True
                        if (yield from execute(step.orelse, i + 1 + lead, f"{label}.else.", ctx, rivals)):
                            return True
                    i += 1 + _nested(step)
                    continue
                if isinstance(step, ir.Choose):  # RoboLang 2.3 (decision 0045): bind the name, or run the `else`
                    choice = choose(state, bound, step, label, i, lambda b, c: _evaluate(task, state, b, c))
                    choices.append(choice)
                    if choice.chosen is None:
                        raise _StepFailed(NO_CANDIDATE)
                    bound[step.name] = choice.chosen
                    observation = message = condition_result = reading = None
                elif ctx is not None and isinstance(step, (ir.WaitFor, ir.WaitUntil)):
                    started = [start]
                    condition_result = yield from cuttable(lambda: wait_in_branch(step), ctx, i, step, label, started)
                    start = started[0]
                    observation = message = reading = None
                    state.request = state.computation = None  # another branch ran while this one waited
                else:
                    if ctx is not None and isinstance(step, (ir.Grasp, ir.Place)):
                        shared_object(step, ctx, rivals)
                    if ctx is not None:
                        started = [start]
                        observation, message, condition_result, reading = yield from cuttable(
                            lambda: act_in_branch(step), ctx, i, step, label, started)
                        start = started[0]
                    else:
                        (observation, message, condition_result, reading), start = attempt(step, i, label, start)
                took_time = ctx is not None and state.clock > start
            except _RunOver:  # RoboLang 2.11: an interrupt failed the run or reached its end
                return True
            except _StepFailed as exc:
                handler = ir.handler_of(step)
                if ctx is not None and ctx.block.stopping:
                    # a wait that timed out after another branch had failed: this branch is stopped, not handled
                    ctx.stopped_before = i if ctx.stopped_before is None else ctx.stopped_before
                    done[i] = StepResult(i, step, "failed", start, state.clock, None, None, exc.condition_result, label)
                    return True
                if handler is None:
                    failure = Failure(exc.code, "step", i, None, None, None, exc.reason)
                    done[i] = StepResult(i, step, "failed", start, state.clock, None, None, exc.condition_result, label)
                    return True
                # decision 0033: the failed step changed nothing; its handler runs, then the plan goes on
                done[i] = StepResult(i, step, "failed", start, state.clock, None, None, exc.condition_result, label,
                                     exc.code)
                lead = _nested(step) - sum(1 for _ in ir.walk(handler))
                if (yield from execute(handler, i + 1 + lead, f"{label}.else.", ctx, rivals)):
                    return True
                i += 1 + _nested(step)
                continue
            done[i] = StepResult(
                i, step, "succeeded", start, state.clock, observation, message, condition_result, label,
                reading=reading, action=state.request, computation=state.computation,
            )
            i += 1 + sum(1 for _ in ir.walk(ir.handler_of(step) or ()))  # a handler not needed is not run
        return False

    def together(step: ir.Together, index: int, label: str, t0: Decimal) -> _Block:
        """
        RoboLang 2.8 (decision 0054 P4, P5): run the branches of `step` on the one clock, all from `t0`. At one instant
        the branches take their steps in written order, and go round again while any of them can go on (a branch
        that waits for another's result goes on at the instant the other made it true). Time moves to the next
        instant at which a branch can go on. A branch that fails (or the world's cancel) stops the others at their
        next step boundary: a wait that has started finishes.
        """
        nonlocal failure, cancelled
        block = _Block()
        branches: list[_Branch] = []
        next_index = index + 1
        for number, steps in enumerate(step.branches, start=1):
            count = sum(1 for _ in ir.walk(steps))
            robot = _branch_robot(steps)
            branches.append(_Branch(number, block, None if robot is None else bound.get(robot, robot), next_index,
                                    count, t0))
            next_index += count
        seen: dict[str, int] = {}
        for branch in branches:  # two parameters bound to one robot: the branches would share it (P2 at run time)
            if branch.robot is not None and seen.setdefault(branch.robot, branch.number) != branch.number:
                block.failure = Failure(SHARED_OBJECT, "step", index, None, None, branch.robot)
                block.stopping = True
        for branch, steps in zip(branches, step.branches):
            branch.gen = execute(steps, branch.first, f"{label}.branch{branch.number}.", branch, branches)

        def resume(branch: _Branch, thrown: _StepFailed | None) -> None:
            nonlocal failure, cancelled
            branch.wait = None
            try:
                branch.wait = branch.gen.throw(thrown) if thrown is not None else next(branch.gen)
                return
            except StopIteration:
                pass
            branch.done, branch.end = True, state.clock
            if failure is not None:  # its own unhandled failure: held by the block until the join
                branch.failure, failure = failure, None
                block.stopping = True
                if block.failure is None:
                    block.failure, block.failed_branch = branch.failure, branch.number
            if cancelled is not None:
                block.cancelled, cancelled, block.stopping = cancelled, None, True

        def interrupt_here() -> bool:
            """
            RoboLang 2.11 (decision 0057 I9): an interrupt that fires now cuts the running step of every branch (one
            that has just finished a step is not cut: its next step starts after the interrupt), runs once, and, if
            it resumes, every cut step starts again. True when it ended the run.
            """
            found = edges()
            if found is None:
                return False
            running = [b for b in branches if not b.done and b.current is not None]
            for branch in running:
                index, cut_step, cut_label, cut_start = branch.current
                note_cut(index, cut_step, cut_label, cut_start, state.clock)
            try:
                fire(found, tuple(b.current[0] for b in running))
            except _RunOver:
                for branch in branches:  # every branch stops where it is: an interrupt ended the run
                    if not branch.done:
                        branch.stopped_before = branch.current[0] if branch.current else branch.first
                        branch.gen.close()
                        branch.done, branch.end, branch.wait = True, state.clock, None
                block.interrupted = True
                return True
            for branch in running:
                resume(branch, _Cut(found, state.clock, True))
            return False

        now = state.clock
        while True:
            state.advance(now)
            progress = True
            while progress:
                progress = False
                for branch in branches:
                    if branch.done:
                        continue
                    wait, thrown = branch.wait, None
                    if wait is not None and wait.boundary:  # RoboLang 2.11: held until the interrupts were looked at
                        continue
                    if wait is not None and wait.condition is None:  # `wait for`: until its time
                        if now < wait.wake:
                            continue
                    elif wait is not None:  # `wait until`: until the condition is true, or its timeout
                        try:
                            wait.last = _evaluate(task, state, bound, wait.condition)
                        except _StepFailed as exc:
                            thrown = exc
                        else:
                            if wait.last is not Truth.TRUE:
                                if now < wait.deadline:
                                    continue
                                thrown = _StepFailed("S241", wait.last)
                    resume(branch, thrown)
                    progress = True
            live = [b for b in branches if not b.done]
            if not live:
                break
            if armed() and interrupt_here():
                break
            if armed():  # an interrupt that fired and resumed: the clock may have moved, and branches were restarted
                if state.clock != now:
                    now = state.clock
                    continue
                held = [b for b in live if b.wait is not None and b.wait.boundary]
                for branch in held:  # the interrupts were looked at: these start their next step now
                    branch.wait.boundary = False
                if held:
                    continue
            times = []
            for branch in live:
                wait = branch.wait
                if wait.condition is None:
                    times.append(wait.wake)
                    if armed():
                        times += [e.at_ms for e in state.world.events[state.next_event:] if now < e.at_ms]
                        times += [m for m in watched_marks() if now < m]
                    continue
                times.append(wait.deadline)
                times += [e.at_ms for e in state.world.events[state.next_event:] if now < e.at_ms <= wait.deadline]
                times += [m for m in _clock_marks(state, wait.condition, task) if now < m <= wait.deadline]
                if armed():
                    times += [m for m in watched_marks() if now < m <= wait.deadline]
            now = min(times)
        for branch in branches:
            if branch.failure is not None:
                outcome, failed_at = "failed", branch.failure.step
            elif branch.stopped_before is not None:
                outcome, failed_at = "stopped", None
            else:
                outcome, failed_at = "completed", None
            block.results.append(BranchResult(branch.number, branch.robot, branch.first, branch.count, outcome,
                                              branch.start, branch.end, failed_at, branch.stopped_before))
        return block

    if failure is None:
        drive(execute(task.steps, 1, ""))
    results = not_run(done)

    goal = _goal_not_evaluated(effective)
    if failure is None and cancelled is None and effective is not None:
        goal = tuple(
            PreconditionResult(i, c, _evaluate(task, state, bound, c), source)
            for i, (source, c) in enumerate(effective, 1)
        )
        failure = _goal_failure(goal)
        if failure is not None and interrupted_end:  # RoboLang 2.11 (decision 0057 I6): the interrupt ended the run
            failure = Failure(INTERRUPTED, "goal", None, None, None, None)

    states.append("FAILED" if failure is not None else "CANCELLED" if cancelled is not None else "SUCCEEDED")
    return RunResult(
        task.name, bindings, tuple(states), states[-1], failure, cancelled, limits, pre, goal, results,
        tuple(state.applied[applied_before:]), state.clock, state.freeze(), tuple(decisions),
        received(state.incoming, world, state.origin, state.clock), tuple(choices),
        tuple(blocks), tuple(interruptions), tuple(attempts),
    )
