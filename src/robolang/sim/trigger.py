"""
Mission triggers (RoboLang 2.5, decision 0049; spec/simulation-v1.0.md section 23).

A trigger says when each run of a mission starts: the ticks of `every D [from T]`, or the messages that `on
message_received` accepts. This module holds the pure parts: the ticks and the ticks a run swallowed (T2, T3), the
accepted messages (T4), the time at which a time-of-day `until` holds, and the checks that need only the mission and
the world (S011, S237 and S403, found before any run).
"""

from __future__ import annotations
from dataclasses import dataclass
from decimal import ROUND_CEILING, ROUND_FLOOR, Decimal

from .. import ir
from ..measured import day_text
from .clock import S240, NoSuchTime, literal_ms, resolve_ms
from .messages import same_text
from .values import duration_ms_of
from .world import Event, World

S403 = "S403"  # the first tick is not before the `until`: no run can ever start (decision 0049 T6, open point 5)


@dataclass(frozen=True)
class StartedBy:
    """What started a run (T10): a `tick` (its time), a `message` (the one that did), or a `retry` of the last run."""

    kind: str
    t_ms: Decimal  # the time of the tick, the arrival of the message, or the start of the retry
    channel: str | None = None
    text: str | None = None
    sender: str | None = None


@dataclass(frozen=True)
class MissedTick:
    """T3, open point 8: a tick that fell inside run number `run`, while the bounds would still have allowed a start."""

    t_ms: Decimal
    run: int


def period_ms(trigger: ir.EveryTrigger) -> Decimal:
    """The period in ms; a day is 24 h of elapsed time (decision 0053 D4)."""
    return duration_ms_of(trigger.period)


def next_tick(base: Decimal, period: Decimal, now: Decimal) -> Decimal:
    """The first tick at or after `now`: a `from` that has passed takes the next tick after the start (T2)."""
    steps = ((now - base) / period).to_integral_value(rounding=ROUND_CEILING)
    return base + max(Decimal(0), steps) * period


class Schedule:
    """
    The ticks of an `every D [from T]` trigger (decision 0049 T2), in mission time (ms after the clock's start).
    RoboLang 2.7 (`dated`, decision 0053 D1, D7, point 6): `from` may name a day, counted from the mission's start day,
    and a period in `d` keeps its local time: each tick is that many calendar days after the one before, at the same
    local time, so a daylight-saving change moves it by an hour of elapsed time and never drifts the local time. A
    period in `s` or `min` is elapsed time, and `d` in a sum stays 24 h. A tick on a local time that does not exist that
    day raises NoSuchTime (S240, D6).
    """

    def __init__(self, trigger: ir.EveryTrigger, world: World, dated: bool):
        self.trigger, self.world, self.dated = trigger, world, dated
        self.period = period_ms(trigger)
        self.calendar = dated and trigger.period.unit == "d"
        self._first: Decimal | None = None

    def tick(self, k: int) -> Decimal:
        """Tick number `k` (0 is the `from` tick, which may be before the start; the start itself with no `from`)."""
        trigger, clock = self.trigger, self.world.clock
        if self.calendar:
            seconds = clock.start_s if trigger.start is None else seconds_of(trigger.start)
            day = None if trigger.start is None else trigger.start_day
            return resolve_ms(clock, day, seconds, k * int(trigger.period.value))
        if trigger.start is None:
            base = Decimal(0)
        elif self.dated:
            base = resolve_ms(clock, trigger.start_day, seconds_of(trigger.start))
        else:
            base = Decimal((seconds_of(trigger.start) - clock.start_s) * 1000)
        return base + k * self.period

    @property
    def base(self) -> Decimal:
        """The mission time of the `from` tick (it may be before the start), or 0, the start, with no `from`."""
        if self._first is None:
            self._first = self.tick(0)
        return self._first

    def at_or_after(self, now: Decimal) -> Decimal:
        """The first tick at or after `now`: a `from` that has passed takes the next tick after the start (T2)."""
        if not self.calendar:
            return next_tick(self.base, self.period, now)
        k = max(0, int(((now - self.base) / self.period).to_integral_value(rounding=ROUND_FLOOR)) - 1)
        while True:
            at = self.tick(k)
            if at >= now:
                return at
            k += 1

    def after(self, at: Decimal) -> Decimal:
        """The first tick after `at`."""
        return self.at_or_after(at + 1)

    def inside(self, start: Decimal, end: Decimal) -> list[Decimal]:
        """The ticks strictly inside a run from `start` to `end`: not one at its start (its own) or at its end."""
        ticks = []
        tick = self.after(start)
        while tick < end:
            ticks.append(tick)
            tick = self.after(tick)
        return ticks


def seconds_of(text: str) -> int:
    hours, minutes, seconds = (int(part) for part in text.split(":"))
    return hours * 3600 + minutes * 60 + seconds


def accepted_messages(trigger: ir.MessageTrigger, world: World, incoming: tuple[Event, ...]) -> list[Event]:
    """T4: the messages after the start (open point 7) on the channel, from an allowed sender, with the text if any."""
    allowed = world.channels.get(trigger.channel, ())
    return [e for e in incoming if e.at_ms > 0 and e.target == trigger.channel and e.value.sender in allowed
            and (trigger.text is None or same_text(trigger.text, e.value.text))]


def time_of_day_moment(until: ir.Condition | None, world: World, dated: bool = False) -> Decimal | None:
    """
    The mission time at which the time-of-day part of an `until` holds (`clock_time >= T`, one millisecond after for
    `>`), alone or in an `or`: the earliest one. None when there is none, or the world has no clock. RoboLang 2.7: `T`
    may name a day, counted from the start of the mission (a weekday too, decision 0053 point 10); NoSuchTime (S240)
    when it does not exist.
    """
    if until is None or world.clock is None:
        return None
    if isinstance(until, ir.Or):
        found = [m for m in (time_of_day_moment(c, world, dated) for c in until.conditions) if m is not None]
        return min(found) if found else None
    if (isinstance(until, ir.Compare) and isinstance(until.left, ir.LiveClock) and until.left.reading == "time"
            and until.op in (">", ">=") and isinstance(until.right, ir.TimeLit)):
        moment = literal_ms(world, until.right, dated)
        return moment + (1 if until.op == ">" else 0)
    return None


def trigger_problem(trigger: ir.Trigger, until: ir.Condition | None, world: World,
                    dated: bool = False) -> tuple[str, str, str] | None:
    """
    (code, ended_by, message) when no run can ever start, found before any run: S011 a channel the world does not
    declare (T8; a world with no channels declares none), S237 a time trigger in a world with no clock, S403 a `from`
    that is not before the `until` (a time-of-day `until` that holds at the first tick, open point 5; RoboLang 2.7: the
    first tick has its day, decision 0053 point 7), S240 a `from` or an `until` on a local time that does not exist.
    """
    if isinstance(trigger, ir.MessageTrigger):
        if trigger.channel not in world.channels:
            declared = ", ".join(f"'{c}'" for c in sorted(world.channels)) or "none"
            return ("S011", "undeclared_channel", f"the trigger names channel '{trigger.channel}', which the world "
                                                  f"does not declare (channels: {declared})")
        return None
    if world.clock is None:
        return ("S237", "no_clock", "this world has no clock: a time trigger and a time of day cannot be read")
    try:
        if trigger.start is not None and until is not None:
            first = Schedule(trigger, world, dated).base
            moment = time_of_day_moment(until, world, dated)
            if moment is not None and first >= moment:
                shown = f"{day_text(trigger.start_day)} {trigger.start}".lstrip()
                return (S403, "cannot_start", f"the first tick, {shown}, is not before the until: no run can "
                                              "ever start")
        elif trigger.start is not None:
            Schedule(trigger, world, dated).base
        time_of_day_moment(until, world, dated)
    except NoSuchTime as error:
        return (S240, "no_such_time", f"{error}: the mission fails closed rather than act an hour off")
    return None
