"""
How a value reads inside a message (RoboLang 2.6, decision 0052 C5 and clarification 1): the number and the unit, no
uncertainty; a time of day as `HH:MM:SS`; an elapsed time in seconds; a label or a message text as it is.
"""

from __future__ import annotations
from decimal import Decimal

from .. import ir
from ..measured import DATE, ELAPSED, LABEL, TEXT, TIME, convert
from .clock import clock_text, date_text, local_text


def render(reading, clock=None) -> str:
    """
    The text of a reading (a measured, read or computed value) as a template shows it. `clock`, in a RoboLang 2.7 task
    (decision 0053 point 2): a `time` is its local `HH:MM:SS` (never its date) and a `date` is `YYYY-MM-DD`.
    """
    kind, value = reading.kind, reading.value
    if kind in (TEXT, LABEL):
        return value
    if kind == DATE:
        return date_text(value)
    if kind == TIME:
        return clock_text(TIME, value) if clock is None else local_text(clock, value)
    if kind == ELAPSED:
        seconds = value if reading.unit in (None, "s") else convert(value, reading.unit, "s")
        return clock_text(ELAPSED, seconds)
    number = ir.decimal_text(value if isinstance(value, Decimal) else Decimal(value))
    return number if reading.unit is None else f"{number} {reading.unit}"


def render_template(parts, values, clock=None) -> str:
    """A message template with each `{name}` replaced by the rendering of the binding `values[name]`."""
    return "".join(part if isinstance(part, str) else render(values[part.name], clock) for part in parts)
