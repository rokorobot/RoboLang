"""
Mission triggers (RoboLang 2.5, decision 0049; spec/simulation-v1.0.md section 23).

A trigger says when each run of a mission starts: the ticks of `every D [from T]`, or the messages that `on
message_received` accepts. This module holds the pure parts: the ticks and the ticks a run swallowed (T2, T3), the
accepted messages (T4), the time at which a time-of-day `until` holds, and the checks that need only the mission and
the world (S011, S237 and S403, found before any run).
"""

from __future__ import annotations
from dataclasses import dataclass
from decimal import ROUND_CEILING, Decimal

from .. import ir
from .messages import same_text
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
    return trigger.period.value * (60000 if trigger.period.unit == "min" else 1000)


def tick_base_ms(trigger: ir.EveryTrigger, world: World) -> Decimal:
    """Mission time of the `from` tick (it may be before the start), or 0, the start of the mission, with no `from`."""
    if trigger.start is None:
        return Decimal(0)
    hours, minutes, seconds = (int(part) for part in trigger.start.split(":"))
    return Decimal((hours * 3600 + minutes * 60 + seconds - world.clock.start_s) * 1000)


def next_tick(base: Decimal, period: Decimal, now: Decimal) -> Decimal:
    """The first tick at or after `now`: a `from` that has passed takes the next tick after the start (T2)."""
    steps = ((now - base) / period).to_integral_value(rounding=ROUND_CEILING)
    return base + max(Decimal(0), steps) * period


def ticks_inside(base: Decimal, period: Decimal, start: Decimal, end: Decimal) -> list[Decimal]:
    """The ticks strictly inside a run from `start` to `end` (a tick at its start is its own, at its end the next's)."""
    first = next_tick(base, period, start)
    ticks = []
    tick = first if first > start else first + period
    while tick < end:
        ticks.append(tick)
        tick += period
    return ticks


def accepted_messages(trigger: ir.MessageTrigger, world: World, incoming: tuple[Event, ...]) -> list[Event]:
    """T4: the messages after the start (open point 7) on the channel, from an allowed sender, with the text if any."""
    allowed = world.channels.get(trigger.channel, ())
    return [e for e in incoming if e.at_ms > 0 and e.target == trigger.channel and e.value.sender in allowed
            and (trigger.text is None or same_text(trigger.text, e.value.text))]


def time_of_day_moment(until: ir.Condition | None, world: World) -> Decimal | None:
    """
    The mission time at which the time-of-day part of an `until` holds (`clock_time >= T`, one millisecond after for
    `>`), alone or in an `or`: the earliest one. None when there is none, or the world has no clock.
    """
    if until is None or world.clock is None:
        return None
    if isinstance(until, ir.Or):
        found = [m for m in (time_of_day_moment(c, world) for c in until.conditions) if m is not None]
        return min(found) if found else None
    if (isinstance(until, ir.Compare) and isinstance(until.left, ir.LiveClock) and until.left.reading == "time"
            and until.op in (">", ">=") and isinstance(until.right, ir.TimeLit)):
        hours, minutes, seconds = (int(part) for part in until.right.value.split(":"))
        moment = Decimal((hours * 3600 + minutes * 60 + seconds - world.clock.start_s) * 1000)
        return moment + (1 if until.op == ">" else 0)
    return None


def trigger_problem(trigger: ir.Trigger, until: ir.Condition | None, world: World) -> tuple[str, str, str] | None:
    """
    (code, ended_by, message) when no run can ever start, found before any run: S011 a channel the world does not
    declare (T8; a world with no channels declares none), S237 a time trigger in a world with no clock, S403 a `from`
    that is not before the `until` (a time-of-day `until` that holds at the first tick, open point 5).
    """
    if isinstance(trigger, ir.MessageTrigger):
        if trigger.channel not in world.channels:
            declared = ", ".join(f"'{c}'" for c in sorted(world.channels)) or "none"
            return ("S011", "undeclared_channel", f"the trigger names channel '{trigger.channel}', which the world "
                                                  f"does not declare (channels: {declared})")
        return None
    if world.clock is None:
        return ("S237", "no_clock", "this world has no clock: a time trigger and a time of day cannot be read")
    if trigger.start is not None and until is not None:
        first = tick_base_ms(trigger, world)
        moment = time_of_day_moment(until, world)
        if moment is not None and first >= moment:
            return (S403, "cannot_start", f"the first tick, {trigger.start}, is not before the until: no run can "
                                          "ever start")
    return None
