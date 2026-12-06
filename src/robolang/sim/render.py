"""
How a value reads inside a message (RoboLang 2.6, decision 0051 C5 and clarification 1): the number and the unit, no
uncertainty; a time of day as `HH:MM:SS`; an elapsed time in seconds; a label or a message text as it is.
"""

from __future__ import annotations
from decimal import Decimal

from .. import ir
from ..measured import ELAPSED, LABEL, TEXT, TIME, convert
from .clock import clock_text


def render(reading) -> str:
    """The text of a reading (a measured, read or computed value) as a template shows it."""
    kind, value = reading.kind, reading.value
    if kind in (TEXT, LABEL):
        return value
    if kind == TIME:
        return clock_text(TIME, value)
    if kind == ELAPSED:
        seconds = value if reading.unit in (None, "s") else convert(value, reading.unit, "s")
        return clock_text(ELAPSED, seconds)
    number = ir.decimal_text(value if isinstance(value, Decimal) else Decimal(value))
    return number if reading.unit is None else f"{number} {reading.unit}"


def render_template(parts, values) -> str:
    """A message template with each `{name}` replaced by the rendering of the binding `values[name]`."""
    return "".join(part if isinstance(part, str) else render(values[part.name]) for part in parts)
