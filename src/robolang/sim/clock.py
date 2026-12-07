"""
The clock of a world (RoboLang 1.9, decision 0042; spec/simulation-v1.0.md section 17).

`time` is the world's `clock.start` plus the simulated time, on the calendar day of the start only (T4; a file below
2.7); `elapsed` is the simulated time since the run reached `RUNNING` (K6). Readings are exact. This module holds what
depends only on the task, the world and the bindings: the check K3 (a wait for a time that has already passed) that runs
before the run reaches `AUTHORIZED` and in `validate --world`, and the text of a reading (T8).

RoboLang 2.7 (decision 0053): a time carries its date. A day form (`tomorrow 06:00`, `+4d 08:00`, `monday 09:00`) is
resolved against the world's `clock.start` and `clock.zone` with the standard library's `zoneinfo`: the day is counted
from the start day (D1), a local time that does not exist that day (spring forward) fails closed (S240, D6), and a local
time that occurs twice (fall back) is its first occurrence (D6). A reading of `time` stays a number of seconds, counted
from `start_s` seconds before the start (so a bare `22:00` is 79 200 on a day without a clock change), and it is an
instant: every comparison and sum is made on instants, and the local text of an instant is told from the zone (D5).
"""

from __future__ import annotations
import datetime as dt
from decimal import Decimal
from functools import lru_cache

from .. import ir
from ..measured import day_text
from ..tokens import WEEKDAYS
from .actions import ActionProblem
from .world import Clock, World

DAY_S = 86400  # one day only (T4; a file below 2.7)
S240 = "S240"  # RoboLang 2.7 (decision 0053 D6): a local time that does not exist that day (or whose zone is unknown)
UTC = dt.timezone.utc


class NoSuchTime(Exception):
    """A day form names a local time that does not exist (the clocks go forward), or the zone cannot be read: S240."""


@lru_cache(maxsize=None)
def _zone(name: str) -> dt.tzinfo:
    if name == "UTC":
        return UTC
    try:
        from zoneinfo import ZoneInfo, ZoneInfoNotFoundError
    except ImportError as error:  # pragma: no cover - Python 3.9 and later have zoneinfo
        raise NoSuchTime(f"this Python has no zoneinfo: cannot tell the local time in {name}") from error
    try:
        return ZoneInfo(name)
    except (ZoneInfoNotFoundError, ImportError, ValueError, OSError) as error:
        raise NoSuchTime(f"the time zone '{name}' is not in this machine's zone database (on Windows: pip install "
                         "tzdata)") from error


@lru_cache(maxsize=None)
def _start_local(start: str) -> dt.datetime:
    return dt.datetime.fromisoformat(start)


def _to_utc(local: dt.datetime, zone: dt.tzinfo) -> dt.datetime | None:
    """The UTC instant of a local wall time (the first one when it occurs twice), or None when it does not exist."""
    utc = local.replace(tzinfo=zone).astimezone(UTC)
    return utc if utc.astimezone(zone).replace(tzinfo=None) == local else None


@lru_cache(maxsize=None)
def _start_utc(start: str, zone: str) -> dt.datetime:
    local = _start_local(start)
    return _to_utc(local, _zone(zone)) or local.replace(tzinfo=_zone(zone)).astimezone(UTC)


def start_date(clock: Clock) -> dt.date:
    return _start_local(clock.start).date()


def local_at(clock: Clock, t_ms: Decimal) -> dt.datetime:
    """The local wall time (naive) at `t_ms` milliseconds after the clock's start."""
    return (_start_utc(clock.start, clock.zone) + dt.timedelta(milliseconds=int(t_ms))).astimezone(
        _zone(clock.zone)).replace(tzinfo=None)


def utc_at(clock: Clock, t_ms: Decimal) -> dt.datetime:
    return _start_utc(clock.start, clock.zone) + dt.timedelta(milliseconds=int(t_ms))


def stamp(moment: dt.datetime) -> str:
    """`2026-11-18T06:00:00` (local, naive) or `2026-11-18T05:00:00Z` (UTC); milliseconds only when there are some."""
    text = moment.replace(tzinfo=None).isoformat(timespec="milliseconds" if moment.microsecond else "seconds")
    return text + ("Z" if moment.tzinfo is not None else "")


def instant_entry(clock: Clock | None, t_ms: Decimal) -> dict | None:
    """RoboLang 2.7 (decision 0053 D8): where simulated time `t_ms` falls, as local date and time and as UTC instant."""
    if clock is None:
        return None
    try:
        return {"local": stamp(local_at(clock, t_ms)), "utc": stamp(utc_at(clock, t_ms))}
    except NoSuchTime:
        return None


def day_date(clock: Clock, day: int | str | None, origin_ms: Decimal = Decimal(0)) -> dt.date:
    """
    The date a day form names, counted from the start day (D1): an offset, or the first weekday on or after it. The
    start day is that of the world's clock, or (`origin_ms`) of the task run that starts later in a mission.
    """
    first = start_date(clock) if not origin_ms else local_at(clock, origin_ms).date()
    if day is None:
        return first
    if isinstance(day, int):
        return first + dt.timedelta(days=day)
    return first + dt.timedelta(days=(WEEKDAYS.index(day) - first.weekday()) % 7)


def resolve_ms(clock: Clock, day: int | str | None, seconds: int, extra_days: int = 0,
               origin_ms: Decimal = Decimal(0)) -> Decimal:
    """
    Simulated time, in ms after the clock's start, of the local `seconds` of the day a day form names (D1), `extra_days`
    calendar days later (a daily trigger keeps its local time, point 6). Negative: it has already passed. Raises
    NoSuchTime for a local time that does not exist that day (S240). `origin_ms`: the start of the task run the day is
    counted from (a run of a mission starts later than the clock's start; a task alone starts at it).
    """
    return _resolve(clock.start, clock.zone, day, seconds, extra_days, origin_ms)


@lru_cache(maxsize=4096)
def _resolve(start: str, zone: str, day: int | str | None, seconds: int, extra_days: int,
             origin_ms: Decimal) -> Decimal:
    clock = Clock(start, zone, 0)
    date = day_date(clock, day, origin_ms) + dt.timedelta(days=extra_days)
    local = dt.datetime.combine(date, dt.time()) + dt.timedelta(seconds=seconds)
    target = _to_utc(local, _zone(zone))
    if target is None:
        raise NoSuchTime(f"{stamp(local)} does not exist in {zone}: the clocks go forward that day")
    return Decimal((target - _start_utc(start, zone)) // dt.timedelta(milliseconds=1))


def literal_s(clock: Clock, day: int | str | None, seconds: int, origin_ms: Decimal = Decimal(0)) -> Decimal:
    """A time literal as a reading of `time` is counted: seconds after `start_s` seconds before the start."""
    return clock.start_s + resolve_ms(clock, day, seconds, 0, origin_ms) / 1000


def date_ordinal(clock: Clock, t_ms: Decimal) -> int:
    """The local calendar date at `t_ms`, as `date.toordinal()` (the value of a reading of kind `date`, D3)."""
    return local_at(clock, t_ms).date().toordinal()


def local_text(clock: Clock, value: Decimal) -> str:
    """RoboLang 2.7: a `time` reading (counted as `literal_s`) as the local `HH:MM:SS` (a fraction is cut off)."""
    local = local_at(clock, (value - clock.start_s) * 1000)
    return f"{local.hour:02d}:{local.minute:02d}:{local.second:02d}"


def date_text(value: Decimal) -> str:
    return dt.date.fromordinal(int(value)).isoformat()


def weekday_name(date: dt.date) -> str:
    return WEEKDAYS[date.weekday()]


def clock_text(kind: str, value: Decimal) -> str:
    """T8, K8: a `time` as `HH:MM:SS` (a fraction of a second is cut off), an `elapsed` as seconds with the unit."""
    if kind == "time":
        whole = int(value)
        return f"{whole // 3600:02d}:{whole // 60 % 60:02d}:{whole % 60:02d}"
    return f"{ir.decimal_text(value)} s"


def _seconds(text: str) -> int:
    hours, minutes, seconds = (int(part) for part in text.split(":"))
    return hours * 3600 + minutes * 60 + seconds


def literal_ms(world: World, literal: ir.TimeLit, dated: bool, origin_ms: Decimal = Decimal(0)) -> Decimal:
    """
    Simulated time (ms after the start) of a time literal. A file below 2.7: the second of the start day. RoboLang 2.7:
    its day, from the zone (D1, D6): raises NoSuchTime.
    """
    if not dated:
        return Decimal((_seconds(literal.value) - world.clock.start_s) * 1000)
    return resolve_ms(world.clock, literal.day, _seconds(literal.value), 0, origin_ms)


def _required(condition: ir.Condition):
    """The comparisons a condition requires: the condition itself or the members of an `and` (not under `or`/`not`)."""
    if isinstance(condition, ir.And):
        for inner in condition.conditions:
            yield from _required(inner)
    elif isinstance(condition, ir.Compare):
        yield condition


def clock_problems(task: ir.Task, world: World, bound: dict[str, str],
                   elapsed_ms: Decimal = Decimal(0)) -> list[ActionProblem]:
    """
    K3: a `wait until clock_time >= T` (or `> T`) whose T is before the clock's start fails before the run: "at 09:00"
    must never silently mean "now". Only a wait that every run reaches is checked, that is, one in the plan's own
    sequence: a wait in an `if` branch or a failure handler may not run, and a time test around it is exactly how "if it
    is already after 9, go now" is written. A world with no clock is not checked here: the `time` reading fails the step
    (T7). `elapsed_ms` is the time already gone when the run starts: a run of a mission (RoboLang 2.0) starts after the
    runs before it, and its start time is the clock's start plus that. A time equal to the start has not passed.
    RoboLang 2.7 (decision 0053): the same check for a time with its day, so `monday 09:00` on a Monday after 09:00 is
    S010 (D2, "today" or "next week" is a question, not a guess), and a local time that does not exist that day is S240.
    """
    if world.clock is None:
        return []
    now = world.clock.start_s + elapsed_ms / 1000
    problems = []
    for index, (label, step) in enumerate(ir.walk(task.steps), start=1):
        if not isinstance(step, ir.WaitUntil) or "." in label:
            continue
        for atom in _required(step.condition):
            if not (isinstance(atom.left, ir.LiveClock) and atom.left.reading == "time" and atom.op in (">=", ">")
                    and isinstance(atom.right, ir.TimeLit)):
                continue
            shown = f"{day_text(atom.right.day)} {atom.right.value}".lstrip()
            try:
                passed = literal_ms(world, atom.right, task.dated, elapsed_ms) < elapsed_ms
            except NoSuchTime as error:
                problems.append(ActionProblem(S240, f"'wait until clock_time {atom.op} {shown}': {error}; the wait "
                                                    "fails closed rather than act an hour off", None, index, label))
                continue
            if passed:
                start = clock_text("time", Decimal(int(now))) if not task.dated else local_text(world.clock, now)
                problems.append(ActionProblem(
                    "S010", f"'wait until clock_time {atom.op} {shown}': the clock "
                            f"{'is at' if elapsed_ms else 'starts at'} {start} on "
                            f"{world.clock.date if not task.dated else local_at(world.clock, elapsed_ms).date()}, "
                            f"so {shown} has already passed and the wait would not "
                            "wait; to act at once when it is already past that time, read it with 'measure' and "
                            "use 'if'",
                    None, index, label))
    return problems
