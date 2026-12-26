"""
World file, schemas 1.0 to 1.14 (spec/simulation-v1.0.md sections 3, 14, 15, 16, 17 and 19).

`load_world` reads the bytes of a world file and returns a validated, immutable `World`,
or raises `WorldError` for the first error found (codes E501 to E519, sections 3.9, 14.1, 15.1, 16.1, 17.1 and 19.1).
Validation runs after the task is selected (3.8). Nothing here executes a task.
"""

from __future__ import annotations
import datetime
import json
import re
from collections.abc import Mapping
import dataclasses
from dataclasses import dataclass
from decimal import Decimal
from types import MappingProxyType

from .. import ir
from ..measured import AREA_KINDS, COUNT, KINDS, KINDS_V2_2, LABEL, convert
from ..tokens import FORCE_KEY, FORCE_UNITS, KIND_UNITS_V2_2, MAX_VERSION, PERSON_KIND, SEPARATION_KEY
from .values import DURATION_UNITS, SPEED_UNITS, Speed, duration_ms, parse_decimal

WORLD_SCHEMA = "robolang.sim.world"
WORLD_SCHEMA_VERSION = "1.0"
# 1.1 adds `class` and `mass` to objects (3.3); 1.2 measured values (14); 1.3 region limits (15); 1.4 actions (16);
# 1.5 the clock (17); 1.6 channels and incoming messages (19); 1.7 four more measured kinds (20); 1.8 the position of
# a location (21, decision 0045 C5)
WORLD_SCHEMA_VERSIONS = ("1.0", "1.1", "1.2", "1.3", "1.4", "1.5", "1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12",
                         "1.13", "1.14")
_MEASURED = (
    "1.2", "1.3", "1.4", "1.5", "1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14")  # measured values
_REGIONS = (
    "1.3", "1.4", "1.5", "1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14")  # `contains` and `honours`
# `actions`, `state`, `location_states`
_ACTIONS = ("1.4", "1.5", "1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14")
_CLOCKS = ("1.5", "1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14")  # the world files with a `clock`
# the world files with `channels` and `messages`
_CHANNELS = ("1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14")
# fill, confidence, pressure, count, `location_properties`
_KINDS = ("1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14")
_POSITIONS = (
    "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14")  # the world files whose `locations` may carry a `position`
_CHARGES = ("1.9", "1.10", "1.11", "1.12", "1.13", "1.14")  # a robot's `charge`, `charge_events` (0048 S4)
_PEOPLE = (
    "1.10", "1.11", "1.12", "1.13", "1.14")  # `person_distance`, `min_person_distance`, `people_events` (0055 X6)
# a robot's `grip_force`, an action's `force_limit`, an object's `grip_needed` (0056 F7)
_FORCES = ("1.11", "1.12", "1.13", "1.14")
_DURATIONS = ("1.12", "1.13", "1.14")  # a robot's `durations`: what a step takes (decision 0057 I4)
_FORECASTS = ("1.13", "1.14")  # a robot's `forecast`: the controller's estimates (decision 0058 P5)
_TEACH = ("1.14",)  # an action's `taught_by`, `versions` and `current`; a sensor's `learned`; approval events (0059)
TAUGHT_BY = ("demonstration", "teleoperation", "program")  # how a skill was taught (decision 0059 T1)
FACT_APPROVAL = "approval"  # the fact of an `approval` event: a version becomes approved or is withdrawn (0059 T4)
FACT_PERSON = "person"  # the fact of a `people_events` entry, an event like the others (decision 0055 X6)
FACT_CHARGE = "charge"  # the fact of a `charge_events` entry, an event like the others (decision 0048 S4)
MAX_POSITION_CHARS = 32
SENDER = re.compile(r"rl:(agent|robot):[A-Za-z0-9][A-Za-z0-9._:@-]{0,127}")  # a sender of a message (world file 1.6)
FACT_MESSAGE = "message"  # the fact of a `messages` entry, which is an event like the others (decision 0043 S6)
HONOURS = ("no_go_region", "in_region")  # what a robot profile may declare it honours (world file 1.3)
HONOURS_V1_10 = (*HONOURS, SEPARATION_KEY)  # world file 1.10 (decision 0055 X5): also `min_person_distance`
HONOURS_V1_11 = (*HONOURS_V1_10, FORCE_KEY)  # world file 1.11 (decision 0056 F3): also `max_contact_force`
ACTION_TARGETS = ("object", "location")  # what a declared action may act on (world file 1.4, decision 0040 A3)
CLI_BINDINGS_SOURCE = "--bind"

_CLOCK_START = re.compile(r"([0-9]{4})-([0-9]{2})-([0-9]{2})T([0-9]{2}):([0-9]{2}):([0-9]{2})")  # local time, no offset
_ZONE = re.compile(r"UTC|[A-Za-z][A-Za-z_]*(/[A-Za-z0-9_+-]+)+")  # an IANA zone name, by form: no database is read
_TAUGHT = re.compile(r"([0-9]{4}-[0-9]{2}-[0-9]{2})(?:[ T]([0-9]{2}:[0-9]{2}(?::[0-9]{2})?))?")  # a taught time
_COORDINATE = re.compile(r"-?[0-9]+(\.[0-9]+)?")
_ID = re.compile(r"[A-Za-z][A-Za-z0-9_]*")
_ACTION_NAME = re.compile(r"[a-z][a-z0-9_]*")  # a declared action's name (world file 1.4)
_CLASS = re.compile(r"[a-z][a-z_]{0,63}")  # a Core 0.1 thing class (core-v0.1.md section 5.5)
_SIGNED_DECIMAL = re.compile(r"-?[0-9]+(\.[0-9]+)?")  # a property value may be below zero (a freezer: -18 degC)
_FACT_KIND = {"robot_ready": "robot", "region_clear": "region", "sensor_available": "sensor"}
_BOM = b"\xef\xbb\xbf"


class WorldError(Exception):
    """A world-file error. `pointer` is an RFC 6901 JSON Pointer; "" is the whole document."""

    def __init__(self, code: str, pointer: str, message: str, filename: str = "<world>"):
        super().__init__(f"{code} at {pointer or '(document)'}: {message}")
        self.code = code
        self.pointer = pointer
        self.message = message
        self.filename = filename

    def format(self) -> str:
        """The diagnostic of spec section 2.4."""
        return f"{self.filename}: error[{self.code}] at {self.pointer or '(document)'}: {self.message}"


@dataclass(frozen=True)
class Region:
    id: str
    clear: bool | None
    contains: tuple[str, ...] | None = None  # world file 1.3: the locations inside it; None: not listed, so unknown


@dataclass(frozen=True)
class Action:
    """
    World file 1.4 (decision 0040 A3): an action a robot's profile declares. `target` is "object" or "location";
    `result` is the state label the action leaves its target in; `value` is the measured kind of the value it takes
    (`temperature`, `mass`, `distance` or `label`), or None when it takes none.
    """

    name: str
    target: str
    result: str
    value: str | None = None
    force_limit: bool = False  # world file 1.11 (decision 0056 F5): the action takes `with at most F`
    taught_by: str | None = None  # world file 1.14 (decision 0059 T1): how a taught skill was taught
    versions: tuple["Version", ...] = ()  # world file 1.14 (decision 0059 T2): none listed, none can be named
    current: int | None = None  # world file 1.14: the number of the version a `do` with no `version` runs

    def version(self, number: int) -> "Version | None":
        return next((v for v in self.versions if v.number == number), None)


@dataclass(frozen=True)
class Version:
    """World file 1.14 (decision 0059 T2): one version of a taught action: its number, when it was taught, approval."""

    number: int
    taught: str  # "2026-11-30" or "2026-12-22 21:40": as the world list shows it
    approved: bool


@dataclass(frozen=True)
class Learned:
    """
    World file 1.14 (decision 0059 T5): what a learned sensor learned on (objects or locations), when, and the labels
    it reports. It reports only for the entities in `on`; any other entity gives no reading.
    """

    on: tuple[str, ...]
    since: str
    until: str | None
    labels: tuple[str, ...]


@dataclass(frozen=True)
class Approval:
    """World file 1.14 (decision 0059 T4): the value of an `approval` event; its `target` is the robot."""

    action: str
    version: int
    approved: bool


@dataclass(frozen=True)
class Clock:
    """
    World file 1.5 (decision 0042 T7): simulated time 0 is `start`, a local date and time in `zone`. The `time` of a
    reading is `start` plus the simulated time, on the calendar day of `start` only (T4). The zone is recorded and
    checked by form; no zone database is read, so a change of offset during a run is not modelled (section 17).
    """

    start: str  # as written: "2026-11-17T21:30:00"
    zone: str  # "Europe/Prague"
    start_s: int  # the second of the day `start` falls on

    @property
    def date(self) -> str:
        return self.start[:10]


@dataclass(frozen=True)
class Robot:
    id: str
    ready: bool | None
    location: str
    gripper: bool
    max_speed: tuple[Speed, ...]
    honours: tuple[str, ...] = ()  # world file 1.3: the region limits it can honour; before 1.3 it honours none (C1)
    actions: tuple[Action, ...] = ()  # world file 1.4: the actions it declares; before 1.4 it declares none
    charge: "Charge | None" = None  # world file 1.9 (decision 0048 S4): None is an unknown charge
    grip_force: "GripRange | None" = None  # world file 1.11 (decision 0056 F4): None: no range is declared
    durations: "Durations | None" = None  # world file 1.12 (decision 0057 I4): None: every step takes no time
    forecast: "Forecast | None" = None  # world file 1.13 (decision 0058 P5): None: the robot has no forecast

    def action(self, name: str) -> Action | None:
        return next((a for a in self.actions if a.name == name), None)

    def step_ms(self, kind: str, source: str | None = None, target: str | None = None) -> Decimal:
        """The time in ms a `move`, `grasp`, `place` or `do` takes (0057 I4); 0 where the world gives none."""
        found = self.durations
        if found is None:
            return Decimal(0)
        if kind == "move":
            for start, end, ms in found.travel:
                if (start, end) == (source, target):
                    return ms
        return getattr(found, kind) or Decimal(0)


@dataclass(frozen=True)
class Durations:
    """
    World file 1.12 (decision 0057 I4): the time, in ms, of each kind of step of a robot. `move` is one time for every
    move; `travel` gives the time between two locations and takes the place of `move` there. None: no time.
    """

    move: Decimal | None = None
    travel: tuple[tuple[str, str, Decimal], ...] = ()
    grasp: Decimal | None = None
    place: Decimal | None = None
    do: Decimal | None = None


@dataclass(frozen=True)
class RouteForecast:
    """World file 1.13 (decision 0058 P5): the charge in % a drive from `origin` through `via` to `target` uses."""

    origin: str
    target: str
    via: tuple[str, ...]
    value: Decimal
    uncertainty: Decimal


@dataclass(frozen=True)
class Runtime:
    """World file 1.13 (decision 0058 P3, P5): how long the robot can still run, `value` +- `uncertainty` in `unit`."""

    value: Decimal
    unit: str
    uncertainty: Decimal


@dataclass(frozen=True)
class Forecast:
    """
    World file 1.13 (decision 0058 P5): what the robot's controller estimates. A table of `charge_needed` entries and a
    `runtime_left` estimate; either may be missing, and a missing one gives no reading. Never shown to the model.
    """

    charge_needed: tuple[RouteForecast, ...] = ()
    runtime_left: Runtime | None = None

    def route(self, origin: str, target: str, via: tuple[str, ...]) -> RouteForecast | None:
        """The entry for exactly this route, or None: the forecast does not cover it."""
        return next((e for e in self.charge_needed if (e.origin, e.target, e.via) == (origin, target, via)), None)

    def reaches(self) -> tuple[str, ...]:
        """The places the table reaches: where an entry ends and the stops it passes, sorted (no value)."""
        return tuple(sorted({place for e in self.charge_needed for place in (e.target, *e.via)}))


@dataclass(frozen=True)
class GripRange:
    """World file 1.11 (decision 0056 F4, F7): the grip force a gripper can make, `minimum` to `maximum`, in N."""

    minimum: Decimal
    maximum: Decimal


@dataclass(frozen=True)
class Charge:
    """World file 1.9 (decision 0048 S4): a robot's charge in %, 0 to 100, `value` +- `uncertainty` (0: exact)."""

    value: Decimal
    uncertainty: Decimal


@dataclass(frozen=True)
class Mass:
    """World file 1.1: a mass in kg with its uncertainty, in the same unit."""

    value: Decimal
    uncertainty: Decimal
    unit: str = "kg"


@dataclass(frozen=True)
class Property:
    """World file 1.2: what a sensor would read of an object: a Decimal with a `unit`, or for a label, text."""

    kind: str
    value: Decimal | str
    unit: str | None


@dataclass(frozen=True)
class WorldObject:
    id: str
    present: bool | None
    location: str | None
    held_by: str | None
    object_class: str | None = None  # world file 1.1
    mass: Mass | None = None  # world file 1.1
    properties: tuple[Property, ...] = ()  # world file 1.2, in file order
    state: str | None = None  # world file 1.4: its state label; None: no state is known (`in_state` is unknown)
    # world file 1.11 (decision 0056 F7): hidden forces in N; None: the world gives none (a grasp and a press succeed)
    grip_needed: Decimal | None = None
    press_force_needed: Decimal | None = None


@dataclass(frozen=True)
class Measures:
    """World file 1.2: a kind a sensor can read. `unit` and `uncertainty` are None for a label."""

    kind: str
    unit: str | None
    uncertainty: Decimal | None
    contact: bool  # a contact reading needs the robot at the object's location
    range: Decimal | None = None  # world file 1.10 (decision 0055 X3): a person sensor's range, in `unit` (m)


@dataclass(frozen=True)
class Sensor:
    name: str
    robot: str | None
    available: bool | None
    measures: tuple[Measures, ...] = ()  # world file 1.2, in file order
    learned: Learned | None = None  # world file 1.14 (decision 0059 T5): a sensor the robot was taught

    def measure(self, kind: str) -> Measures | None:
        return next((m for m in self.measures if m.kind == kind), None)


@dataclass(frozen=True)
class Incoming:
    """World file 1.6 (decision 0043 S6): the `value` of a `message` event; the event's `target` is the channel."""

    text: str
    sender: str  # `rl:agent:NAME`, or `rl:robot:ID` for a robot of the world (C6)


@dataclass(frozen=True)
class Event:
    """
    `value` is a Property for the fact `property` (world file 1.2, `target` an object), an Incoming for the fact
    `message` (world file 1.6, `target` a channel), a Charge for the fact `charge` (world file 1.9, `target` a robot),
    else a flag.
    """

    at_ms: Decimal
    fact: str
    target: str
    # a Decimal (metres): the fact `person`, world file 1.10; an Approval: the fact `approval`, world file 1.14
    value: bool | Property | Incoming | Charge | Decimal | Approval


@dataclass(frozen=True)
class TaskScript:
    name: str
    bindings: tuple[tuple[str, str], ...]  # in task parameter order
    faults: tuple[int, ...]  # sorted
    cancel_before_step: int | None


@dataclass(frozen=True)
class World:
    """A validated, read-only snapshot. Its mappings cannot be changed; execution works on a copy."""

    locations: tuple[str, ...]
    regions: Mapping[str, Region]
    robots: Mapping[str, Robot]
    objects: Mapping[str, WorldObject]
    sensors: Mapping[str, Sensor]
    events: tuple[Event, ...]  # stably sorted by at_ms: equal times keep file order
    task: TaskScript
    schema_version: str = WORLD_SCHEMA_VERSION
    # world file 1.4: location -> its state label (default_factory: Python 3.11 rejects a mappingproxy default)
    location_states: Mapping[str, str] = dataclasses.field(default_factory=lambda: MappingProxyType({}))
    clock: Clock | None = None  # world file 1.5: None is no clock (a `time` reading then fails the step)
    # world file 1.6: channel -> its allowed senders; empty is no message service (message conditions are unknown)
    channels: Mapping[str, tuple[str, ...]] = dataclasses.field(default_factory=lambda: MappingProxyType({}))
    # world file 1.7 (decision 0044 D1): location -> the fill and count a sensor would read of it, in file order
    location_properties: Mapping[str, tuple["Property", ...]] = dataclasses.field(
        default_factory=lambda: MappingProxyType({}))
    # world file 1.8 (decision 0045 C5): location -> its (x, y) position in metres; a location not here has none
    positions: Mapping[str, tuple[Decimal, Decimal]] = dataclasses.field(default_factory=lambda: MappingProxyType({}))

    def kind_of(self, entity_id: str) -> str | None:
        if entity_id in self.locations:
            return "location"
        if entity_id in self.regions:
            return "region"
        if entity_id in self.robots:
            return "robot"
        if entity_id in self.objects:
            return "object"
        if entity_id in self.sensors:
            return "sensor"  # last: a sensor sharing an ID with an entity is read as the entity
        return None

    def binds(self, param_type: str, entity_id: str) -> bool:
        """True if a parameter of `param_type` may be bound to `entity_id` (a sensor parameter: any sensor)."""
        if param_type == "sensor":
            return entity_id in self.sensors
        return self.kind_of(entity_id) == param_type


# -------- reading the JSON --------

class _Float:
    """Stands in for any JSON number that is not an integer; numbers are only step indices."""


class _ReadError(Exception):
    pass


def _pairs(pairs):
    out = {}
    for key, value in pairs:
        if key in out:
            raise _ReadError(f"duplicate key {key!r}")
        out[key] = value
    return out


def _reject_constant(name):
    raise _ReadError(f"{name} is not allowed")


def _article(word: str) -> str:
    """'a robot', 'an object'."""
    return f"an {word}" if word[0] in "aeiou" else f"a {word}"


def _missing(names) -> str:
    """"missing required field 'a'" or "missing required fields 'a', 'b'"."""
    quoted = ", ".join(f"'{n}'" for n in names)
    return f"missing required field{'s' if len(names) > 1 else ''} {quoted}"


def _pointer(*parts) -> str:
    return "".join("/" + str(p).replace("~", "~0").replace("/", "~1") for p in parts)


class _Loader:
    def __init__(self, filename: str, task: ir.Task, cli_bindings: Mapping[str, str] | None = None):
        self.filename = filename
        self.task = task
        self.cli_bindings = cli_bindings
        self.version = WORLD_SCHEMA_VERSION
        self.positions: dict[str, tuple[Decimal, Decimal]] = {}

    def fail(self, code: str, pointer: str, message: str, filename: str | None = None):
        raise WorldError(code, pointer, message, self.filename if filename is None else filename)

    # -- document --

    def read(self, data: bytes):
        if data.startswith(_BOM):
            data = data[len(_BOM):]
        try:
            text = data.decode("utf-8")
        except UnicodeDecodeError as exc:
            self.fail("E501", "", f"not valid UTF-8: {exc.reason}")
        try:
            return json.loads(
                text, object_pairs_hook=_pairs, parse_constant=_reject_constant, parse_float=lambda s: _Float()
            )
        except _ReadError as exc:
            self.fail("E501", "", str(exc))
        except ValueError as exc:  # json.JSONDecodeError and over-long integers
            self.fail("E501", "", f"not valid JSON: {exc}")

    # -- form helpers --

    def obj(self, value, pointer, allowed, what):
        """`value` must be an object with no field outside `allowed`."""
        if not isinstance(value, dict):
            self.fail("E504", pointer, f"{what} must be an object")
        for key in value:
            if key not in allowed:
                self.fail("E503", pointer + _pointer(key), f"unknown field '{key}'")
        return value

    def require(self, value, pointer, *names, code="E504"):
        """Report every missing field of `names` in one error, so a writer can fix them all at once."""
        missing = [n for n in names if n not in value]
        if missing:
            self.fail(code, pointer, _missing(missing))

    def need(self, value, pointer, name):
        if name not in value:
            self.fail("E504", pointer, f"missing required field '{name}'")
        return value[name]

    def boolean(self, value, pointer):
        if type(value) is not bool:
            self.fail("E504", pointer, "must be true or false")
        return value

    def optional_bool(self, parent, pointer, name):
        if name not in parent:
            return None
        return self.boolean(parent[name], pointer + _pointer(name))

    def string(self, value, pointer, what="value"):
        if not isinstance(value, str):
            self.fail("E504", pointer, f"{what} must be a string")
        return value

    def entity_id(self, value, pointer):
        if not isinstance(value, str):
            self.fail("E504", pointer, "an ID must be a string")
        if _ID.fullmatch(value) is None:
            self.fail("E504", pointer, f"not an entity ID: {value!r}")
        return value

    def step(self, value, pointer):
        if type(value) is not int or value < 1:
            self.fail("E504", pointer, "must be a positive integer")
        return value

    def quantity(self, value, pointer, units, what, zero_ok=False):
        q = self.obj(value, pointer, ("value", "unit"), what)
        self.require(q, pointer, "value", "unit")
        text = self.need(q, pointer, "value")
        unit = self.need(q, pointer, "unit")
        try:
            number = parse_decimal(text)
        except ValueError:
            self.fail("E504", pointer + _pointer("value"), "must be a decimal string such as \"2.5\"")
        if not isinstance(unit, str) or unit not in units:
            self.fail("E504", pointer + _pointer("unit"), f"unit must be one of {', '.join(units)}")
        if number < 0 or (number == 0 and not zero_ok):
            self.fail("E504", pointer + _pointer("value"),
                      "must be zero or more" if zero_ok else "must be greater than zero")
        return number, unit

    def mapping(self, doc, name):
        """An optional collection of entities keyed by ID."""
        if name not in doc:
            return {}
        value = doc[name]
        pointer = _pointer(name)
        if not isinstance(value, dict):
            self.fail("E504", pointer, f"'{name}' must be an object")
        for key in value:
            self.entity_id(key, pointer + _pointer(key))
        return value

    # -- the whole file --

    def load(self, data: bytes) -> World:
        doc = self.read(data)
        if not isinstance(doc, dict):
            self.fail("E504", "", "the world file must be a JSON object")
        if "world_schema" not in doc or "world_schema_version" not in doc:
            missing = [n for n in ("world_schema", "world_schema_version", "locations", "tasks") if n not in doc]
            versions = ", ".join(repr(v) for v in WORLD_SCHEMA_VERSIONS)
            self.fail("E502", "", f"{_missing(missing)}; 'world_schema' is {WORLD_SCHEMA!r} and "
                                  f"'world_schema_version' one of {versions}")
        for name, accepted in (("world_schema", (WORLD_SCHEMA,)), ("world_schema_version", WORLD_SCHEMA_VERSIONS)):
            if not isinstance(doc[name], str) or doc[name] not in accepted:
                expected = " or ".join(repr(a) for a in accepted)
                self.fail("E502", _pointer(name), f"unsupported {name}: expected {expected}")
        self.version = doc["world_schema_version"]
        top = (
            "world_schema", "world_schema_version", "locations", "regions", "robots",
            "objects", "sensors", "events", "tasks",
        ) + (("location_states",) if self.version in _ACTIONS else ()) + (("clock",) if self.version in _CLOCKS else ())
        top += ("channels", "messages") if self.version in _CHANNELS else ()
        top += ("location_properties",) if self.version in _KINDS else ()
        top += ("charge_events",) if self.version in _CHARGES else ()
        top += ("people_events",) if self.version in _PEOPLE else ()
        self.obj(doc, "", top, "the world file")
        self.require(doc, "", "locations", "tasks")
        locations = self.locations(self.need(doc, "", "locations"))
        regions_raw = self.mapping(doc, "regions")
        robots_raw = self.mapping(doc, "robots")
        objects_raw = self.mapping(doc, "objects")
        sensors_raw = doc.get("sensors", {})
        if not isinstance(sensors_raw, dict):
            self.fail("E504", "/sensors", "'sensors' must be an object")
        events_raw = doc.get("events", [])
        if not isinstance(events_raw, list):
            self.fail("E504", "/events", "'events' must be an array")
        tasks_raw = self.need(doc, "", "tasks")
        if not isinstance(tasks_raw, dict):
            self.fail("E504", "/tasks", "'tasks' must be an object")

        # Form of every section, in the document order of the fields above.
        location_states = self.location_states(doc, locations)
        location_properties = self.location_properties(doc, locations)
        clock = self.clock(doc)
        regions = {k: self.region(k, v) for k, v in regions_raw.items()}
        robots = {k: self.robot(k, v) for k, v in robots_raw.items()}
        objects = {k: self.object(k, v) for k, v in objects_raw.items()}
        sensors = {k: self.sensor(k, v) for k, v in sensors_raw.items()}
        events = [self.event(i, v) for i, v in enumerate(events_raw)]
        channels = self.channels(doc)
        events += self.messages(doc)
        events += self.charge_events(doc)
        events += self.people_events(doc)
        entries = {k: self.task_entry(k, v) for k, v in tasks_raw.items()}

        # Identity: IDs are unique across the four kinds (3.2). Duplicates inside
        # `locations` were reported above; object keys cannot repeat (E501).
        seen = set(locations)
        for kind, ids in (("regions", regions), ("robots", robots), ("objects", objects)):
            for entity in ids:
                if entity in seen:
                    self.fail("E509", _pointer(kind, entity), f"duplicate entity ID '{entity}'")
                seen.add(entity)

        world = World(tuple(locations), regions, robots, objects, sensors, (), TaskScript(self.task.name, (), (), None))

        self.check_regions(world)
        self.check_robots(world)
        self.check_objects(world)
        self.check_sensors(world)
        self.check_learned(world, location_properties, events)
        self.check_approvals(world, events)
        self.check_events(world, events)
        self.check_channels(world, channels, events)
        script = self.check_task(world, entries)
        ordered = tuple(sorted(events, key=lambda e: e.at_ms))  # stable: ties keep file order
        return World(
            world.locations,
            MappingProxyType(regions),
            MappingProxyType(robots),
            MappingProxyType(objects),
            MappingProxyType(sensors),
            ordered,
            script,
            self.version,
            MappingProxyType(location_states),
            clock,
            MappingProxyType(channels),
            MappingProxyType(location_properties),
            MappingProxyType(self.positions),
        )

    # -- sections: form --

    def locations(self, value):
        if not isinstance(value, list):
            self.fail("E504", "/locations", "'locations' must be an array")
        if self.version in _POSITIONS:  # an entry is an ID, or `{ "id": ID, "position": [x, y] }` (decision 0045 C5)
            value = [self.positioned(item, i) for i, item in enumerate(value)]
        out = [self.entity_id(item, _pointer("locations", i)) for i, item in enumerate(value)]
        for i, item in enumerate(out):
            if item in out[:i]:
                self.fail("E509", _pointer("locations", i), f"duplicate entity ID '{item}'")
        return out

    def positioned(self, item, index):
        """A 1.8 location entry: its ID. The position, when it has one, is kept in `self.positions`."""
        if not isinstance(item, dict):
            return item
        pointer = _pointer("locations", index)
        self.obj(item, pointer, ("id", "position"), "a location")
        self.require(item, pointer, "id")
        entity = self.entity_id(item["id"], pointer + _pointer("id"))
        if "position" in item:
            at = pointer + _pointer("position")
            raw = item["position"]
            if not isinstance(raw, list) or len(raw) != 2:
                self.fail("E504", at, "a position is [x, y]: two numbers, in metres")
            if entity in self.positions:  # a duplicate ID is reported by the caller; keep the first
                return entity
            self.positions[entity] = tuple(self.coordinate(c, at + _pointer(i)) for i, c in enumerate(raw))
        return entity

    def coordinate(self, value, pointer):
        """One coordinate in metres: a whole number, or an exact decimal in a string ("12.5", "-3"): never a float."""
        if type(value) is int:
            return Decimal(value)
        if isinstance(value, str) and len(value) <= MAX_POSITION_CHARS and _COORDINATE.fullmatch(value):
            return Decimal(value)
        self.fail("E504", pointer, "a coordinate is a whole number or an exact decimal in a string such as \"12.5\" "
                                   "(no float, no exponent)")

    def label(self, value, pointer, what="a state"):
        """A state label (world file 1.4): a non-empty string."""
        text = self.string(value, pointer, what)
        if text == "":
            self.fail("E504", pointer, f"{what} must not be empty")
        return text

    def location_states(self, doc, locations):
        """`location_states: { LOCATION: "label" }` (world file 1.4, decision 0040 C5)."""
        if "location_states" not in doc:
            return {}
        pointer = _pointer("location_states")
        raw = doc["location_states"]
        if not isinstance(raw, dict):
            self.fail("E504", pointer, "'location_states' must be an object")
        for key, label in raw.items():
            self.entity_id(key, pointer + _pointer(key))
            if key not in locations:
                self.fail("E505", pointer + _pointer(key), f"'{key}' is not a declared location")
            self.label(label, pointer + _pointer(key))
        return dict(raw)

    def location_properties(self, doc, locations):
        """
        `location_properties: { LOCATION: { "fill": {...}, "count": {...} } }` (world file 1.7, decision 0044 D1): what
        a sensor would read of a place (a shelf, a bay) that is a location. Only `fill` and `count`, as the language
        reads them.
        """
        if "location_properties" not in doc:
            return {}
        pointer = _pointer("location_properties")
        raw = doc["location_properties"]
        if not isinstance(raw, dict):
            self.fail("E504", pointer, "'location_properties' must be an object")
        out = {}
        for key, item in raw.items():
            kp = pointer + _pointer(key)
            self.entity_id(key, kp)
            if key not in locations:
                self.fail("E505", kp, f"'{key}' is not a declared location")
            if not isinstance(item, dict):
                self.fail("E504", kp, "the properties of a location must be an object")
            props = []
            for kind, value in item.items():
                if self.kind(kind, kp + _pointer(kind)) not in AREA_KINDS:
                    self.fail("E512", kp + _pointer(kind), f"a location holds {' or '.join(AREA_KINDS)}, not '{kind}'")
                props.append(self.property_value(kind, value, kp + _pointer(kind)))
            out[key] = tuple(props)
        return out

    def clock(self, doc) -> Clock | None:
        """`clock: { "start": "2026-11-17T21:30:00", "zone": "Europe/Prague" }` (world file 1.5, decision 0042 T7)."""
        if "clock" not in doc:
            return None
        pointer = _pointer("clock")
        raw = self.obj(doc["clock"], pointer, ("start", "zone"), "the clock")
        self.require(raw, pointer, "start", "zone")
        start = self.string(raw["start"], pointer + _pointer("start"), "the clock start")
        found = _CLOCK_START.fullmatch(start)
        try:
            if found is None:
                raise ValueError
            year, month, day, hour, minute, second = (int(part) for part in found.groups())
            datetime.date(year, month, day)
            if hour > 23 or minute > 59 or second > 59:
                raise ValueError
        except ValueError:
            self.fail("E518", pointer + _pointer("start"), f"not a start time: {start!r}; write a local date and time "
                                                           "such as '2026-11-17T21:30:00' (no offset)")
        zone = self.string(raw["zone"], pointer + _pointer("zone"), "the clock zone")
        if _ZONE.fullmatch(zone) is None:
            self.fail("E518", pointer + _pointer("zone"), f"not a time zone name: {zone!r}; write an IANA name such "
                                                          "as 'Europe/Prague', or 'UTC'")
        return Clock(start, zone, hour * 3600 + minute * 60 + second)

    def channels(self, doc) -> dict[str, tuple[str, ...]]:
        """`channels: { "line": { "from": ["rl:agent:line-ctl"] } }` (world file 1.6, decision 0043 S4)."""
        if "channels" not in doc:
            return {}
        pointer = _pointer("channels")
        raw = doc["channels"]
        if not isinstance(raw, dict):
            self.fail("E504", pointer, "'channels' must be an object")
        if not raw:
            self.fail("E519", pointer, "'channels' declares no channel: leave it out for a world with no message "
                                       "service, or declare at least one channel")
        out = {}
        for name, value in raw.items():
            cp = pointer + _pointer(name)
            if name == "" or name != name.strip():
                self.fail("E519", cp, f"not a channel name: {name!r}; use text without spaces at either end")
            self.obj(value, cp, ("from",), "a channel")
            senders = self.need(value, cp, "from")
            if not isinstance(senders, list):
                self.fail("E504", cp + _pointer("from"), "'from' must be an array of senders")
            if not senders:
                self.fail("E519", cp + _pointer("from"), "a channel needs at least one allowed sender")
            for i, sender in enumerate(senders):
                self.sender(sender, cp + _pointer("from", i))
            if len(set(senders)) != len(senders):
                self.fail("E519", cp + _pointer("from"), "a sender is listed twice")
            out[name] = tuple(senders)
        return out

    def sender(self, value, pointer):
        """`rl:agent:NAME`, or `rl:robot:ID` for a robot of the world (checked in `check_channels`)."""
        if not isinstance(value, str) or SENDER.fullmatch(value) is None:
            self.fail("E504", pointer, f"not a sender: {value!r}; write 'rl:agent:NAME' or 'rl:robot:ROBOT_ID'")
        return value

    def messages(self, doc) -> list[Event]:
        """`messages: [ { "at", "channel", "text", "from" } ]`: incoming messages, events like the others (0043 S6)."""
        if "messages" not in doc:
            return []
        if not isinstance(doc["messages"], list):
            self.fail("E504", "/messages", "'messages' must be an array")
        events = []
        for i, value in enumerate(doc["messages"]):
            p = _pointer("messages", i)
            self.obj(value, p, ("at", "channel", "text", "from"), "a message")
            self.require(value, p, "at", "channel", "text", "from")
            number, unit = self.quantity(value["at"], p + _pointer("at"), tuple(DURATION_UNITS), "a message time",
                                         zero_ok=True)
            channel = self.string(value["channel"], p + _pointer("channel"), "channel")
            text = self.string(value["text"], p + _pointer("text"), "text")
            if text == "":
                self.fail("E519", p + _pointer("text"), "a message has text")
            events.append(Event(duration_ms(number, unit), FACT_MESSAGE, channel,
                                Incoming(text, self.sender(value["from"], p + _pointer("from")))))
        return events

    def actions(self, value, p):
        """`actions: { NAME: { "target": "object"|"location", "result": "label", "value": KIND } }` (0040 A3)."""
        if "actions" not in value:
            return ()
        ap = p + _pointer("actions")
        raw = value["actions"]
        if not isinstance(raw, dict):
            self.fail("E504", ap, "'actions' must be an object")
        out = []
        for name, item in raw.items():
            ip = ap + _pointer(name)
            if not _ACTION_NAME.fullmatch(name):
                self.fail("E504", ip, f"not an action name: {name!r}; use lowercase letters, digits and '_', "
                                      "starting with a letter")
            keys = ("target", "result", "value") + (("force_limit",) if self.version in _FORCES else ())
            keys += ("taught_by", "versions", "current") if self.version in _TEACH else ()
            a = self.obj(item, ip, keys, "an action")
            self.require(a, ip, "target", "result")
            target = self.string(a["target"], ip + _pointer("target"), "a target")
            if target not in ACTION_TARGETS:
                self.fail("E517", ip + _pointer("target"), f"unknown action target '{target}'; an action acts on "
                                                           f"{' or '.join(ACTION_TARGETS)}")
            result = self.label(a["result"], ip + _pointer("result"), "a result")
            kind = None
            if "value" in a:
                kind = self.string(a["value"], ip + _pointer("value"), "a value kind")
                if kind not in KINDS:
                    self.fail("E517", ip + _pointer("value"), f"unknown value kind '{kind}'; the kinds are "
                                                               f"{', '.join(KINDS)}")
            takes = self.boolean(a["force_limit"], ip + _pointer("force_limit")) if "force_limit" in a else False
            out.append(Action(name, target, result, kind, takes, *self.taught(a, ip)))
        return tuple(out)

    def taught(self, a, p) -> tuple[str | None, tuple[Version, ...], int | None]:
        """
        `"taught_by": "demonstration", "versions": [ { "number": 1, "taught": "2026-11-30", "approved": true }, ... ],
        "current": 1` (world file 1.14, decision 0059 T1, T2): how the skill was taught, its versions and the number of
        the one a `do` with no `version` runs. `versions` and `current` go together; the current version is approved
        (E520).
        """
        taught_by = None
        if "taught_by" in a:
            taught_by = self.string(a["taught_by"], p + _pointer("taught_by"), "how it was taught")
            if taught_by not in TAUGHT_BY:
                self.fail("E504", p + _pointer("taught_by"), f"unknown way of teaching '{taught_by}'; one of "
                                                              f"{', '.join(TAUGHT_BY)}")
        if ("versions" in a) != ("current" in a):
            self.fail("E504", p + _pointer("current" if "versions" in a else "versions"),
                      "'versions' and 'current' go together: the versions an action has, and the one that is current")
        if "versions" not in a:
            return taught_by, (), None
        vp = p + _pointer("versions")
        if not isinstance(a["versions"], list) or not a["versions"]:
            self.fail("E504", vp, "'versions' must be an array of at least one version")
        found: list[Version] = []
        for i, item in enumerate(a["versions"]):
            ip = vp + _pointer(i)
            self.obj(item, ip, ("number", "taught", "approved"), "a version")
            self.require(item, ip, "number", "taught", "approved")
            number = self.version_number(item["number"], ip + _pointer("number"))
            if any(v.number == number for v in found):
                self.fail("E520", ip + _pointer("number"), f"version {number} is listed twice")
            found.append(Version(number, self.taught_time(item["taught"], ip + _pointer("taught")),
                                 self.boolean(item["approved"], ip + _pointer("approved"))))
        current = self.version_number(a["current"], p + _pointer("current"))
        chosen = next((v for v in found if v.number == current), None)
        if chosen is None:
            self.fail("E520", p + _pointer("current"), f"the current version {current} is not one of the versions "
                      f"listed ({', '.join(str(v.number) for v in found)})")
        if not chosen.approved:
            self.fail("E520", p + _pointer("current"), f"the current version {current} is not approved: the "
                                                       "current version is always approved (decision 0059 T2)")
        return taught_by, tuple(found), current

    def version_number(self, value, p) -> int:
        """A version number: a whole number from 1 to 999 (a JSON integer)."""
        if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= MAX_VERSION:
            self.fail("E504", p, f"a version number is a whole number from 1 to {MAX_VERSION}")
        return value

    def taught_time(self, value, p) -> str:
        """`2026-11-30` or `2026-12-22 21:40` (also `T` between, and seconds): a local date, maybe with the time."""
        self.string(value, p, "a taught time")
        match = _TAUGHT.fullmatch(value)
        try:
            if match is None:
                raise ValueError(value)
            datetime.date.fromisoformat(match.group(1))
            if match.group(2) is not None:
                datetime.time.fromisoformat(match.group(2))
        except ValueError:
            self.fail("E504", p, f"not a date or a date and time: {value!r}; write '2026-11-30' or '2026-12-22 21:40'")
        return value if match.group(2) is None else f"{match.group(1)} {match.group(2)[:5]}" + (
            match.group(2)[5:] if match.group(2)[5:] not in ("", ":00") else "")

    def region(self, name, value):
        p = _pointer("regions", name)
        self.obj(value, p, ("clear",) + (("contains",) if self.version in _REGIONS else ()), "a region")
        contains = None
        if "contains" in value:
            cp = p + _pointer("contains")
            if not isinstance(value["contains"], list):
                self.fail("E504", cp, "'contains' must be an array of location IDs")
            contains = tuple(self.entity_id(item, cp + _pointer(i)) for i, item in enumerate(value["contains"]))
            for i, item in enumerate(contains):
                if item in contains[:i]:
                    self.fail("E504", cp + _pointer(i), f"'{item}' is listed twice")
        return Region(name, self.optional_bool(value, p, "clear"), contains)

    def robot(self, name, value):
        p = _pointer("robots", name)
        allowed = ("ready", "location", "gripper", "max_speed") + (("honours",) if self.version in _REGIONS else ())
        allowed += ("actions",) if self.version in _ACTIONS else ()
        allowed += ("charge",) if self.version in _CHARGES else ()
        allowed += ("grip_force",) if self.version in _FORCES else ()
        allowed += ("durations",) if self.version in _DURATIONS else ()
        allowed += ("forecast",) if self.version in _FORECASTS else ()
        self.obj(value, p, allowed, "a robot")
        self.require(value, p, "location", "gripper")
        ready = self.optional_bool(value, p, "ready")
        location = self.entity_id(self.need(value, p, "location"), p + _pointer("location"))
        gripper = self.boolean(self.need(value, p, "gripper"), p + _pointer("gripper"))
        speeds = []
        if "max_speed" in value:
            mp = p + _pointer("max_speed")
            if not isinstance(value["max_speed"], list):
                self.fail("E504", mp, "'max_speed' must be an array")
            for i, item in enumerate(value["max_speed"]):
                number, unit = self.quantity(item, mp + _pointer(i), SPEED_UNITS, "a speed")
                speeds.append(Speed(number, unit))
        honours = []
        if "honours" in value:
            hp = p + _pointer("honours")
            if not isinstance(value["honours"], list):
                self.fail("E504", hp, "'honours' must be an array")
            for i, item in enumerate(value["honours"]):
                if not isinstance(item, str):
                    self.fail("E504", hp + _pointer(i), "an ability must be a string")
                abilities = HONOURS_V1_11 if self.version in _FORCES else HONOURS_V1_10 if self.version in _PEOPLE \
                    else HONOURS
                if item not in abilities:
                    self.fail("E516", hp + _pointer(i), f"unknown ability '{item}'; a robot may honour "
                                                        f"{', '.join(abilities)}")
                if item in honours:
                    self.fail("E504", hp + _pointer(i), f"'{item}' is listed twice")
                honours.append(item)
        charge = self.charge(value["charge"], p + _pointer("charge")) if "charge" in value else None
        grip = self.grip_force(value["grip_force"], p + _pointer("grip_force")) if "grip_force" in value else None
        times = self.durations(value["durations"], p + _pointer("durations")) if "durations" in value else None
        forecast = self.forecast(value["forecast"], p + _pointer("forecast")) if "forecast" in value else None
        return Robot(name, ready, location, gripper, tuple(speeds), tuple(honours), self.actions(value, p), charge,
                     grip, times, forecast)

    def forecast(self, value, p) -> Forecast:
        """
        `{ "charge_needed": [ { "from", "to", "via": [...], "value": "45", "unit": "%", "uncertainty": "2" } ],
        "runtime_left": { "value": "95", "unit": "min", "uncertainty": "5" } }` (world file 1.13, decision 0058 P5).
        Each entry is the charge a drive from `from` through the stops `via` in order to `to` uses; `via` may be
        empty or left out. Either key may be left out. The charge still changes only by scheduled events: nothing
        drains it.
        """
        self.obj(value, p, ("charge_needed", "runtime_left"), "a forecast")
        entries = []
        if "charge_needed" in value:
            tp = p + _pointer("charge_needed")
            if not isinstance(value["charge_needed"], list):
                self.fail("E504", tp, "'charge_needed' must be an array")
            for i, item in enumerate(value["charge_needed"]):
                ip = tp + _pointer(i)
                self.obj(item, ip, ("from", "to", "via", "value", "unit", "uncertainty"), "a charge forecast")
                self.require(item, ip, "from", "to", "value", "unit")
                origin = self.string(item["from"], ip + _pointer("from"), "location")
                target = self.string(item["to"], ip + _pointer("to"), "location")
                stops = []
                if "via" in item:
                    if not isinstance(item["via"], list):
                        self.fail("E504", ip + _pointer("via"), "'via' must be an array")
                    stops = [self.string(stop, ip + _pointer("via", k), "location")
                             for k, stop in enumerate(item["via"])]
                if any((e.origin, e.target, e.via) == (origin, target, tuple(stops)) for e in entries):
                    self.fail("E504", ip, f"the forecast from '{origin}' to '{target}' through {stops} is given twice")
                entries.append(RouteForecast(origin, target, tuple(stops), *self.estimate(item, ip, "%", 100)))
        runtime = None
        if "runtime_left" in value:
            rp = p + _pointer("runtime_left")
            self.obj(value["runtime_left"], rp, ("value", "unit", "uncertainty"), "a runtime forecast")
            number, unit = self.quantity({k: v for k, v in value["runtime_left"].items() if k != "uncertainty"}, rp,
                                         tuple(DURATION_UNITS), "a runtime", zero_ok=True)
            runtime = Runtime(number, unit, self.spread(value["runtime_left"], rp))
        return Forecast(tuple(entries), runtime)

    def spread(self, value, p) -> Decimal:
        """An optional `uncertainty` (a decimal string, zero allowed); absent means exact."""
        if "uncertainty" not in value:
            return Decimal(0)
        try:
            spread = parse_decimal(value["uncertainty"])
        except ValueError:
            self.fail("E504", p + _pointer("uncertainty"), "must be a decimal string such as \"2\" (zero allowed)")
        if spread < 0:
            self.fail("E504", p + _pointer("uncertainty"), "must be zero or more")
        return spread

    def estimate(self, item, p, unit, top) -> tuple[Decimal, Decimal]:
        """A forecast's `value` and `uncertainty`: a decimal string from 0 to `top` in `unit`."""
        try:
            number = parse_decimal(self.need(item, p, "value"))
        except ValueError:
            self.fail("E504", p + _pointer("value"), "must be a decimal string such as \"45\"")
        if self.need(item, p, "unit") != unit:
            self.fail("E504", p + _pointer("unit"), f"unit must be {unit}")
        if not 0 <= number <= top:
            self.fail("E504", p + _pointer("value"), f"a forecast of charge is from 0 to {top} %")
        return number, self.spread(item, p)

    def durations(self, value, p) -> Durations:
        """
        `{ "move": T, "travel": [ { "from", "to", "time": T } ], "grasp": T, "place": T, "do": T }` (world file 1.12,
        decision 0057 I4), each T a duration `{ "value": "40", "unit": "s" }` (zero allowed). A step with no time given
        takes none.
        """
        self.obj(value, p, ("move", "travel", "grasp", "place", "do"), "durations")

        def time(item, at) -> Decimal:
            number, unit = self.quantity(item, at, tuple(DURATION_UNITS), "a step time", zero_ok=True)
            return duration_ms(number, unit)

        single = {key: time(value[key], p + _pointer(key)) if key in value else None
                  for key in ("move", "grasp", "place", "do")}
        travel = []
        if "travel" in value:
            tp = p + _pointer("travel")
            if not isinstance(value["travel"], list):
                self.fail("E504", tp, "'travel' must be an array")
            for i, item in enumerate(value["travel"]):
                ip = tp + _pointer(i)
                self.obj(item, ip, ("from", "to", "time"), "a travel time")
                self.require(item, ip, "from", "to", "time")
                start = self.string(item["from"], ip + _pointer("from"), "location")
                end = self.string(item["to"], ip + _pointer("to"), "location")
                if any(start == a and end == b for a, b, _ in travel):
                    self.fail("E504", ip, f"the travel time from '{start}' to '{end}' is given twice")
                travel.append((start, end, time(item["time"], ip + _pointer("time"))))
        return Durations(single["move"], tuple(travel), single["grasp"], single["place"], single["do"])

    def newtons(self, value, p, what) -> Decimal:
        """A force in N or kN (world file 1.11, decision 0056 F2), as an exact number of newtons."""
        number, unit = self.quantity(value, p, FORCE_UNITS, what)
        return convert(number, unit, "N")

    def grip_force(self, value, p) -> GripRange:
        """`{ "min": { "value": "2", "unit": "N" }, "max": { ... } }` (world file 1.11, decision 0056 F4)."""
        self.obj(value, p, ("min", "max"), "a grip force range")
        self.require(value, p, "min", "max")
        low = self.newtons(value["min"], p + _pointer("min"), "a smallest grip force")
        high = self.newtons(value["max"], p + _pointer("max"), "a largest grip force")
        if low > high:
            self.fail("E504", p + _pointer("min"), "the smallest grip force is above the largest")
        return GripRange(low, high)

    def charge(self, value, p) -> Charge:
        """
        `{ "value": "64", "unit": "%", "uncertainty": "1" }` (world file 1.9, decision 0048 S4, open point 1): a
        decimal string from 0 to 100 and a spread; `uncertainty` is optional and absent means exact. A robot without
        a `charge` has an unknown one.
        """
        self.obj(value, p, ("value", "unit", "uncertainty"), "a charge")
        self.require(value, p, "value", "unit")
        try:
            number = parse_decimal(self.need(value, p, "value"))
        except ValueError:
            self.fail("E504", p + _pointer("value"), "must be a decimal string such as \"64\"")
        if self.need(value, p, "unit") != "%":
            self.fail("E504", p + _pointer("unit"), "unit must be %")
        if not 0 <= number <= 100:
            self.fail("E504", p + _pointer("value"), "a charge is from 0 to 100 %")
        spread = Decimal(0)
        if "uncertainty" in value:
            try:
                spread = parse_decimal(value["uncertainty"])
            except ValueError:
                self.fail("E504", p + _pointer("uncertainty"), "must be a decimal string such as \"1\" (zero allowed)")
        return Charge(number, spread)

    def person_measure(self, value, p) -> Measures:
        """
        `person_distance: { "range": { "value": "10", "unit": "m" }, "uncertainty": { "value": "0.1", "unit": "m" } }`
        (world file 1.10, decision 0055 X6): what the sensor reads of the nearest person, within `range` (X3). Both are
        distances in m, cm or mm; they are kept in m, exactly.
        """
        self.obj(value, p, ("range", "uncertainty"), "a person_distance measure")
        self.require(value, p, "range", "uncertainty")
        distance_units = KIND_UNITS_V2_2["distance"]
        reach, reach_unit = self.quantity(value["range"], p + _pointer("range"), distance_units, "a range")
        spread, spread_unit = self.quantity(value["uncertainty"], p + _pointer("uncertainty"), distance_units,
                                            "an uncertainty", zero_ok=True)
        return Measures(PERSON_KIND, "m", convert(spread, spread_unit, "m"), False, convert(reach, reach_unit, "m"))

    def people_events(self, doc) -> list[Event]:
        """
        `people_events: [ { "at", "near", "distance" } ]` (world file 1.10, decision 0055 X6): from `at` on, the nearest
        person to a robot at location `near` is `distance` away (in m, cm or mm). People are not entities: nothing but
        this distance is known. The latest event at a place that has begun is the one a reading uses; `at` may be 0.
        """
        if "people_events" not in doc:
            return []
        if not isinstance(doc["people_events"], list):
            self.fail("E504", "/people_events", "'people_events' must be an array")
        events = []
        for i, value in enumerate(doc["people_events"]):
            p = _pointer("people_events", i)
            self.obj(value, p, ("at", "near", "distance"), "a people event")
            self.require(value, p, "at", "near", "distance")
            number, unit = self.quantity(value["at"], p + _pointer("at"), tuple(DURATION_UNITS), "an event time",
                                         zero_ok=True)
            place = self.string(value["near"], p + _pointer("near"), "location")
            reach, reach_unit = self.quantity(value["distance"], p + _pointer("distance"),
                                              KIND_UNITS_V2_2["distance"], "a distance")
            events.append(Event(duration_ms(number, unit), FACT_PERSON, place, convert(reach, reach_unit, "m")))
        return events

    def charge_events(self, doc) -> list[Event]:
        """
        `charge_events: [ { "at", "robot", "charge" } ]` (world file 1.9, decision 0048 S4, point 1): at `at` (after the
        start) the charge of `robot` becomes `charge`. The only thing that changes a charge: there is no drain and no
        charging model, and `do r charge charger` changes no reading (point 7).
        """
        if "charge_events" not in doc:
            return []
        if not isinstance(doc["charge_events"], list):
            self.fail("E504", "/charge_events", "'charge_events' must be an array")
        events = []
        for i, value in enumerate(doc["charge_events"]):
            p = _pointer("charge_events", i)
            self.obj(value, p, ("at", "robot", "charge"), "a charge event")
            self.require(value, p, "at", "robot", "charge")
            number, unit = self.quantity(value["at"], p + _pointer("at"), tuple(DURATION_UNITS), "an event time")
            robot = self.string(value["robot"], p + _pointer("robot"), "robot")
            events.append(Event(duration_ms(number, unit), FACT_CHARGE, robot,
                                self.charge(value["charge"], p + _pointer("charge"))))
        return events

    def object(self, name, value):
        p = _pointer("objects", name)
        allowed = ("present", "location", "held_by") + (("class", "mass") if self.version != "1.0" else ())
        allowed += ("properties",) if self.version in _MEASURED else ()
        allowed += ("state",) if self.version in _ACTIONS else ()
        allowed += ("grip_needed", "press_force_needed") if self.version in _FORCES else ()
        self.obj(value, p, allowed, "an object")
        present = self.optional_bool(value, p, "present")
        refs = []
        for field in ("location", "held_by"):
            if field in value:
                self.entity_id(value[field], p + _pointer(field))
            refs.append(value.get(field))
        state = self.label(value["state"], p + _pointer("state")) if "state" in value else None
        needs = [self.newtons(value[key], p + _pointer(key), "a force") if key in value else None
                 for key in ("grip_needed", "press_force_needed")]
        return WorldObject(name, present, refs[0], refs[1], self.object_class(value, p), self.mass(value, p),
                           self.properties(value, p), state, *needs)

    def kind(self, kind, pointer):
        """A measured kind (E512)."""
        if not isinstance(kind, str):
            self.fail("E504", pointer, "a kind must be a string")
        kinds = KINDS_V2_2 if self.version in _KINDS else KINDS
        if kind not in kinds:
            self.fail("E512", pointer, f"unknown kind '{kind}'; the kinds are {', '.join(kinds)}")
        return kind

    def unit(self, kind, unit, pointer):
        """The unit of a quantity of `kind` (E504 if not text, E513 if of another kind)."""
        if not isinstance(unit, str):
            self.fail("E504", pointer, "a unit must be a string")
        units = KIND_UNITS_V2_2[kind]
        if unit not in units:
            self.fail("E513", pointer, f"'{unit}' is not a unit of {kind}; the units of {kind} are {', '.join(units)}")
        return unit

    def properties(self, value, p):
        if "properties" not in value:
            return ()
        pp = p + _pointer("properties")
        raw = value["properties"]
        if not isinstance(raw, dict):
            self.fail("E504", pp, "'properties' must be an object")
        return tuple(self.property_value(self.kind(kind, pp + _pointer(kind)), item, pp + _pointer(kind))
                     for kind, item in raw.items())

    def property_value(self, kind, raw, pointer):
        """
        `{ "value": "72", "unit": "degC" }`, or for a label `{ "value": "LOT-7731" }` (decision 0036 V9). A count is
        `{ "value": "14" }`: a whole number, no unit (decision 0044 D2). A fill or confidence is 0 to 100 `%`.
        """
        if kind == COUNT:
            if isinstance(raw, dict) and "unit" in raw:
                self.fail("E514", pointer + _pointer("unit"), "a count has no unit")
            item = self.obj(raw, pointer, ("value",), "a property")
            text = self.need(item, pointer, "value")
            if not isinstance(text, str) or not text.isascii() or not text.isdigit():
                self.fail("E504", pointer + _pointer("value"), "a count is a whole number such as \"14\" (not below 0)")
            return Property(kind, Decimal(text), None)
        if kind == LABEL:
            if isinstance(raw, dict) and "unit" in raw:
                self.fail("E514", pointer + _pointer("unit"), "a label has no unit")
            item = self.obj(raw, pointer, ("value",), "a property")
            text = self.string(self.need(item, pointer, "value"), pointer + _pointer("value"), "a label")
            if text == "":
                self.fail("E504", pointer + _pointer("value"), "a label must not be empty")
            return Property(kind, text, None)
        item = self.obj(raw, pointer, ("value", "unit"), "a property")
        self.require(item, pointer, "value", "unit")
        text = self.need(item, pointer, "value")
        if not isinstance(text, str) or _SIGNED_DECIMAL.fullmatch(text) is None:
            self.fail("E504", pointer + _pointer("value"), "must be a decimal string such as \"72\" or \"-18\"")
        unit = self.unit(kind, self.need(item, pointer, "unit"), pointer + _pointer("unit"))
        if unit == "%" and not 0 <= Decimal(text) <= 100:
            self.fail("E504", pointer + _pointer("value"), f"a {kind} is 0 to 100 %, not {text}")
        return Property(kind, Decimal(text), unit)

    def object_class(self, value, p):
        if "class" not in value:
            return None
        cp = p + _pointer("class")
        if not isinstance(value["class"], str) or _CLASS.fullmatch(value["class"]) is None:
            self.fail("E504", cp, "a class is a lowercase word (a-z and _, at most 64 characters)")
        return value["class"]

    def mass(self, value, p):
        if "mass" not in value:
            return None
        mp = p + _pointer("mass")
        m = self.obj(value["mass"], mp, ("value", "unit", "uncertainty"), "a mass")
        self.require(m, mp, "value", "unit", "uncertainty")
        number, _ = self.quantity({k: m[k] for k in ("value", "unit") if k in m}, mp, ("kg",), "a mass")
        try:
            uncertainty = parse_decimal(self.need(m, mp, "uncertainty"))
        except ValueError:
            self.fail("E504", mp + _pointer("uncertainty"), "must be a decimal string such as \"0.5\" (zero allowed)")
        return Mass(number, uncertainty)

    def sensor(self, name, value):
        p = _pointer("sensors", name)
        if name == "":
            self.fail("E504", p, "a sensor name must not be empty")
        keys = ("robot", "available") + (("measures",) if self.version in _MEASURED else ())
        self.obj(value, p, keys + (("learned",) if self.version in _TEACH else ()), "a sensor")
        robot = None
        if "robot" in value:
            robot = self.entity_id(value["robot"], p + _pointer("robot"))
        learned = self.learned(value["learned"], p + _pointer("learned")) if "learned" in value else None
        return Sensor(name, robot, self.optional_bool(value, p, "available"), self.measures(value, p), learned)

    def learned(self, value, p) -> Learned:
        """
        `{ "on": ["shelf_3"], "from": "2026-12-16", "to": "2026-12-22", "labels": ["usual", "unusual"] }` (world file
        1.14, decision 0059 T5): what the sensor learned on, when (`to` may be left out), and the labels it reports.
        """
        self.obj(value, p, ("on", "from", "to", "labels"), "what a sensor learned")
        self.require(value, p, "on", "from", "labels")
        lists = {}
        for key in ("on", "labels"):
            if not isinstance(value[key], list) or not value[key]:
                self.fail("E504", p + _pointer(key), f"'{key}' must be an array of at least one entry")
            lists[key] = value[key]
        on = [self.entity_id(item, p + _pointer("on", i)) for i, item in enumerate(lists["on"])]
        labels = [self.label(item, p + _pointer("labels", i), "a label") for i, item in enumerate(lists["labels"])]
        for key, entries in (("on", on), ("labels", labels)):
            for i, entry in enumerate(entries):
                if entry in entries[:i]:
                    self.fail("E504", p + _pointer(key, i), f"'{entry}' is listed twice")
        since = self.taught_time(value["from"], p + _pointer("from"))
        until = self.taught_time(value["to"], p + _pointer("to")) if "to" in value else None
        return Learned(tuple(on), since, until, tuple(labels))

    def measures(self, value, p):
        """`measures: { KIND: { "unit": "degC", "uncertainty": "0.5", "contact": true } }`; a label: `contact` only."""
        if "measures" not in value:
            return ()
        mp = p + _pointer("measures")
        raw = value["measures"]
        if not isinstance(raw, dict):
            self.fail("E504", mp, "'measures' must be an object")
        out = []
        for kind, item in raw.items():
            kp = mp + _pointer(kind)
            if kind == PERSON_KIND and self.version in _PEOPLE:  # world file 1.10 (decision 0055 X6)
                out.append(self.person_measure(item, kp))
                continue
            self.kind(kind, kp)
            exact = kind in (LABEL, COUNT)  # a label has neither; a count is exact (decision 0044 D2)
            if exact:
                for field in ("unit", "uncertainty"):
                    if isinstance(item, dict) and field in item:
                        self.fail("E514", kp + _pointer(field), f"a {kind} has no {field}" + (
                            ": a count is exact (decision 0044 D2)" if kind == COUNT else ""))
                fields = ("contact",)
            else:
                fields = ("unit", "uncertainty", "contact")
            m = self.obj(item, kp, fields, "a measure")
            self.require(m, kp, *fields)
            unit = uncertainty = None
            if kind == COUNT:
                uncertainty = Decimal(0)
            elif kind != LABEL:
                unit = self.unit(kind, self.need(m, kp, "unit"), kp + _pointer("unit"))
                try:
                    uncertainty = parse_decimal(self.need(m, kp, "uncertainty"))
                except ValueError:
                    self.fail("E504", kp + _pointer("uncertainty"),
                              "must be a decimal string such as \"0.5\" (zero allowed)")
            contact = self.boolean(self.need(m, kp, "contact"), kp + _pointer("contact"))
            out.append(Measures(kind, unit, uncertainty, contact))
        return tuple(out)

    def approval_event(self, value, p):
        """
        `{ "at": T, "approval": { "robot": "arm1", "action": "press", "version": 2, "approved": false } }` (world file
        1.14, decision 0059 T4): a person approves a version, or withdraws its approval, in the skill store.
        """
        self.obj(value, p, ("at", "approval"), "an approval event")
        number, unit = self.quantity(self.need(value, p, "at"), p + _pointer("at"), tuple(DURATION_UNITS),
                                     "an event time", zero_ok=True)
        ap = p + _pointer("approval")
        self.obj(value["approval"], ap, ("robot", "action", "version", "approved"), "an approval")
        self.require(value["approval"], ap, "robot", "action", "version", "approved")
        change = value["approval"]
        return Event(duration_ms(number, unit), FACT_APPROVAL, self.entity_id(change["robot"], ap + _pointer("robot")),
                     Approval(self.string(change["action"], ap + _pointer("action"), "an action"),
                              self.version_number(change["version"], ap + _pointer("version")),
                              self.boolean(change["approved"], ap + _pointer("approved"))))

    def event(self, index, value):
        p = _pointer("events", index)
        if self.version in _TEACH and isinstance(value, dict) and "approval" in value:
            return self.approval_event(value, p)
        allowed = ("at", "fact", "target", "value") + (("property",) if self.version in _MEASURED else ())
        self.obj(value, p, allowed, "an event")
        self.require(value, p, "at", "fact", "target", "value")
        at = self.need(value, p, "at")
        fact = self.need(value, p, "fact")
        target = self.need(value, p, "target")
        flag = self.need(value, p, "value")
        number, unit = self.quantity(at, p + _pointer("at"), tuple(DURATION_UNITS), "an event time")
        facts = (*_FACT_KIND, *(("property",) if self.version in _MEASURED else ()))
        if not isinstance(fact, str) or fact not in facts:
            self.fail("E504", p + _pointer("fact"), f"fact must be one of {', '.join(facts)}")
        self.string(target, p + _pointer("target"), "target")
        if fact == "property":  # world file 1.2: an object's property takes a new value
            kind = self.kind(self.need(value, p, "property"), p + _pointer("property"))
            return Event(duration_ms(number, unit), fact, target,
                         self.property_value(kind, flag, p + _pointer("value")))
        if "property" in value:
            self.fail("E503", p + _pointer("property"), "unknown field 'property': only the fact 'property' has one")
        self.boolean(flag, p + _pointer("value"))
        return Event(duration_ms(number, unit), fact, target, flag)

    def task_entry(self, name, value):
        p = _pointer("tasks", name)
        self.obj(value, p, ("bindings", "faults", "cancel"), "a task entry")
        bp = p + _pointer("bindings")
        if "bindings" not in value and self.cli_bindings is not None and name == self.task.name:
            raw = {}  # --bind replaces the bindings, so the selected task's entry may leave them out
        else:
            raw = self.need(value, p, "bindings")
        if not isinstance(raw, dict):
            self.fail("E504", bp, "'bindings' must be an object")
        for key, target in raw.items():
            self.string(target, bp + _pointer(key), "a binding")
        faults = []
        if "faults" in value:
            fp = p + _pointer("faults")
            if not isinstance(value["faults"], list):
                self.fail("E504", fp, "'faults' must be an array")
            for i, item in enumerate(value["faults"]):
                ip = fp + _pointer(i)
                self.obj(item, ip, ("step",), "a fault")
                faults.append((i, self.step(self.need(item, ip, "step"), ip + _pointer("step"))))
        cancel = None
        if "cancel" in value:
            cp = p + _pointer("cancel")
            self.obj(value["cancel"], cp, ("before_step",), "a cancellation")
            cancel = self.step(self.need(value["cancel"], cp, "before_step"), cp + _pointer("before_step"))
        return raw, faults, cancel

    # -- sections: meaning --

    def check_regions(self, world):
        for name, region in world.regions.items():
            for i, location in enumerate(region.contains or ()):
                if world.kind_of(location) != "location":
                    self.fail("E505", _pointer("regions", name, "contains", i),
                              f"'{location}' is not a declared location")

    def check_robots(self, world):
        for name, robot in world.robots.items():
            p = _pointer("robots", name)
            if world.kind_of(robot.location) != "location":
                self.fail("E505", p + _pointer("location"), f"'{robot.location}' is not a declared location")
            for i, entry in enumerate(robot.forecast.charge_needed if robot.forecast else ()):  # world file 1.13
                for key, places in (("from", (entry.origin,)), ("to", (entry.target,)), ("via", entry.via)):
                    for place in places:
                        if world.kind_of(place) != "location":
                            self.fail("E505", p + _pointer("forecast", "charge_needed", i, key),
                                      f"'{place}' is not a declared location")
            for i, (start, end, _) in enumerate(robot.durations.travel if robot.durations else ()):
                for key, place in (("from", start), ("to", end)):
                    if world.kind_of(place) != "location":
                        self.fail("E505", p + _pointer("durations", "travel", i, key),
                                  f"'{place}' is not a declared location")
            seen = set()
            for i, speed in enumerate(robot.max_speed):
                if speed.unit in seen:
                    self.fail("E511", p + _pointer("max_speed", i), f"second max_speed with unit '{speed.unit}'")
                seen.add(speed.unit)

    def check_objects(self, world):
        holding = {}
        for name, obj in world.objects.items():
            p = _pointer("objects", name)
            if obj.location is not None and world.kind_of(obj.location) != "location":
                self.fail("E505", p + _pointer("location"), f"'{obj.location}' is not a declared location")
            if obj.held_by is not None and world.kind_of(obj.held_by) != "robot":
                self.fail("E505", p + _pointer("held_by"), f"'{obj.held_by}' is not a declared robot")
            positions = [f for f, v in (("location", obj.location), ("held_by", obj.held_by)) if v is not None]
            if obj.present is True:
                if len(positions) != 1:
                    self.fail("E510", p, "a present object has exactly one of 'location' and 'held_by'")
            elif positions:
                self.fail("E510", p + _pointer(positions[0]), "an object not known to be present has no position")
            if obj.held_by is not None:
                if not world.robots[obj.held_by].gripper:
                    self.fail("E510", p + _pointer("held_by"), f"robot '{obj.held_by}' has no gripper")
                if obj.held_by in holding:
                    self.fail("E510", p + _pointer("held_by"), f"{obj.held_by} already holds '{holding[obj.held_by]}'")
                holding[obj.held_by] = name

    def check_sensors(self, world):
        for name, sensor in world.sensors.items():
            if sensor.robot is not None and world.kind_of(sensor.robot) != "robot":
                self.fail("E505", _pointer("sensors", name, "robot"), f"'{sensor.robot}' is not a declared robot")

    def check_channels(self, world, channels, events):
        """Meaning of the channels and the messages: robot senders are robots of the world, a message has a channel."""
        for name, senders in channels.items():
            for i, sender in enumerate(senders):
                if sender.startswith("rl:robot:") and sender[len("rl:robot:"):] not in world.robots:
                    self.fail("E519", _pointer("channels", name, "from", i),
                              f"'{sender}' is not a robot of this world (declared robots: "
                              f"{', '.join(sorted(world.robots)) or 'none'})")
        numbered = [e for e in events if e.fact == FACT_MESSAGE]
        for i, event in enumerate(numbered):
            if event.target not in channels:
                declared = ", ".join(sorted(channels)) or "none"
                self.fail("E519", _pointer("messages", i, "channel"),
                          f"'{event.target}' is not a channel of this world (declared channels: {declared})")
            sender = event.value.sender
            if sender.startswith("rl:robot:") and sender[len("rl:robot:"):] not in world.robots:
                self.fail("E519", _pointer("messages", i, "from"), f"'{sender}' is not a robot of this world")

    def check_learned(self, world, location_properties, events):
        """
        E505, E521 (world file 1.14): a learned sensor learned on declared things, it measures a label, and every label
        the world gives a thing it learned on (its own, and each `property` event's) is one of the labels it reports.
        """
        for name, sensor in world.sensors.items():
            if sensor.learned is None:
                continue
            p = _pointer("sensors", name, "learned")
            for i, entity in enumerate(sensor.learned.on):
                if world.kind_of(entity) not in ("object", "location"):
                    self.fail("E505", p + _pointer("on", i), f"'{entity}' is not a declared object or location")
            measure = sensor.measure(LABEL)
            if measure is None:
                self.fail("E521", p, f"sensor '{name}' is learned and reports labels, so it must measure 'label' "
                                     "(world file 'measures')")
            for entity in sensor.learned.on:
                given = [prop for prop in (*world.objects[entity].properties, *location_properties.get(entity, ()))
                         if prop.kind == LABEL] if entity in world.objects or entity in location_properties else []
                given += [e.value for e in events if e.fact == "property" and e.target == entity
                          and e.value.kind == LABEL]
                for prop in given:
                    if prop.value not in sensor.learned.labels:
                        self.fail("E521", p + _pointer("labels"), f"sensor '{name}' reports only "
                                  f"{', '.join(sensor.learned.labels)}, and the world gives '{entity}' the label "
                                  f"'{prop.value}'")

    def check_approvals(self, world, events):
        """E505, E520 (world file 1.14): an approval event names a listed version and never withdraws the current."""
        for i, event in enumerate(events):
            if event.fact != FACT_APPROVAL:
                continue
            p = _pointer("events", i, "approval")
            if world.kind_of(event.target) != "robot":
                self.fail("E505", p + _pointer("robot"), f"'{event.target}' is not a declared robot")
            change = event.value
            action = world.robots[event.target].action(change.action)
            if action is None or action.version(change.version) is None:
                listed = "none" if action is None or not action.versions else ", ".join(
                    str(v.number) for v in action.versions)
                self.fail("E520", p + _pointer("version"), f"robot '{event.target}' has no version {change.version} of "
                                                           f"'{change.action}' (versions listed: {listed})")
            if not change.approved and action.current == change.version:
                self.fail("E520", p + _pointer("approved"), f"the current version {change.version} of "
                                                            f"'{change.action}' is always approved: its approval is "
                                                            "not withdrawn (decision 0059 T2)")

    def check_events(self, world, events):
        charged = [e for e in events if e.fact == FACT_CHARGE]
        for i, event in enumerate(charged):  # world file 1.9: the target is a declared robot
            if world.kind_of(event.target) != "robot":
                self.fail("E505", _pointer("charge_events", i, "robot"), f"'{event.target}' is not a declared robot")
        for i, event in enumerate(e for e in events if e.fact == FACT_PERSON):  # world file 1.10: a declared location
            if world.kind_of(event.target) != "location":
                self.fail("E505", _pointer("people_events", i, "near"), f"'{event.target}' is not a declared location")
        for i, event in enumerate(events):
            if event.fact in (FACT_MESSAGE, FACT_CHARGE, FACT_PERSON, FACT_APPROVAL):  # a message: check_channels
                continue
            p = _pointer("events", i, "target")
            if event.fact == "property":  # the target is a declared object (E515 if it is not declared at all)
                if event.target in world.locations and event.value.kind in AREA_KINDS:  # world file 1.7 (0044 D1)
                    continue
                if event.target not in world.objects:
                    if world.kind_of(event.target) is None and event.target not in world.sensors:
                        self.fail("E515", p, f"'{event.target}' is not a declared object")
                    self.fail("E511", p, f"'property' needs an object, not '{event.target}'")
                continue
            expected = _FACT_KIND[event.fact]
            kind = world.kind_of(event.target)
            is_sensor = event.target in world.sensors  # sensors are named, not entities (3.2)
            if (is_sensor if expected == "sensor" else kind == expected):
                continue
            if kind is None and not is_sensor:
                self.fail("E505", p, f"'{event.target}' is not declared")
            self.fail("E511", p, f"'{event.fact}' needs a {expected}, not '{event.target}'")

    def check_task(self, world, entries):
        name = self.task.name
        p = _pointer("tasks", name)
        if self.cli_bindings is not None:
            # --bind replaces the entry's bindings entirely; its faults and cancel still apply.
            raw, faults, cancel = entries.get(name, ({}, [], None))
            bound = self.check_bindings(world, self.cli_bindings, _pointer("bindings"), CLI_BINDINGS_SOURCE)
        else:
            if name not in entries:
                self.fail("E506", "/tasks", f"no entry for task '{name}'")
                return None
            raw, faults, cancel = entries[name]
            bound = self.check_bindings(world, raw, p + _pointer("bindings"), self.filename)
        flat = [step for _, step in ir.walk(self.task.steps)]  # a step's number counts through both branches of an `if`
        count = len(flat)
        seen = set()
        for i, step in faults:
            fp = p + _pointer("faults", i, "step")
            if step > count:
                self.fail("E511", fp, f"step {step} is outside the plan (1 to {count})")
                return None
            if isinstance(flat[step - 1], ir.If):
                self.fail("E511", fp, f"step {step} is an 'if' and cannot be faulted")
                return None
            if step in seen:
                self.fail("E511", fp, f"step {step} is faulted twice")
                return None
            seen.add(step)
        if cancel is not None and cancel > count:
            self.fail("E511", p + _pointer("cancel", "before_step"), f"step {cancel} is outside 1 to {count}")
            return None
        return TaskScript(name, tuple(bound), tuple(sorted(seen)), cancel)

    def check_bindings(self, world, raw, bp, source):
        """Every parameter bound once to an entity of its type; no other names. `source` is named in diagnostics."""
        bound = []
        for parameter in self.task.parameters:
            if parameter.name not in raw:
                self.fail("E506", bp, f"parameter '{parameter.name}' is not bound", source)
                return bound
            target = raw[parameter.name]
            kind = world.kind_of(target)
            if kind == "sensor" and not self.task.typed_sensors:
                kind = None  # before RoboLang 1.3 a sensor cannot be bound: it stays undeclared
            if kind is None:
                self.fail("E505", bp + _pointer(parameter.name), f"'{target}' is not declared", source)
                return bound
            if not world.binds(parameter.type, target):
                self.fail(
                    "E507", bp + _pointer(parameter.name),
                    f"parameter '{parameter.name}' is {_article(parameter.type)}, '{target}' is {_article(kind)}",
                    source,
                )
                return bound
            bound.append((parameter.name, target))
        names = {parameter.name for parameter in self.task.parameters}
        for key in raw:
            if key not in names:
                self.fail("E508", bp + _pointer(key), f"'{key}' is not a parameter of task '{self.task.name}'", source)
                return bound
        return bound


def load_world(data: bytes, filename: str, task: ir.Task, bindings: Mapping[str, str] | None = None) -> World:
    """
    Validate a world file for the selected `task`. Raises WorldError on the first error.

    `bindings` (parameter name -> entity ID, from `--bind`) replaces the task entry's bindings
    entirely; the entry may then be absent. Its errors name `CLI_BINDINGS_SOURCE` as the file.
    """
    return _Loader(filename, task, bindings).load(data)
