"""
Measured values (RoboLang 1.6, spec/robolang-v1.6.md, decision 0036; four more kinds in 2.2, decision 0044): kinds,
units, exact comparison, and the static rules for bindings. Nothing here executes anything.

Two parts, both used by the compiler's validator and by the IR reader so that the two cannot disagree:

- units and comparison: exact decimal conversion within a kind, and the three-valued comparison of two readings
  `v +- u` (V5, V6, V7);
- `Scopes`, the binding and kind rules (V1, V3, V4, V5, V6): a name is bound by `measure`, visible after it in its
  block and nested blocks, and every comparison and every sent value is checked against what is visible there.
  It reads steps and conditions through small adapters, as `paths.py` does, so it works on the AST (source
  positions) and on IR dictionaries (JSON pointers) alike.
"""

from __future__ import annotations
import re
from dataclasses import dataclass
from decimal import Context, Decimal, localcontext
from fractions import Fraction
from typing import Callable, Iterable, NamedTuple

from .tokens import CHARGE_KIND, KIND_UNITS, KIND_UNITS_V2_2, PERSON_KIND, KIND_UNITS_V2_9, MAX_DIGITS

KINDS = tuple(KIND_UNITS)  # the kinds of 1.6
KINDS_V2_2 = tuple(KIND_UNITS_V2_2)  # RoboLang 2.2 (decision 0044 K1): also fill, confidence, pressure and count
LABEL = "label"
COUNT = "count"  # exact (uncertainty 0), compared with a whole number that has no unit; also takes == and != (K3, D2)
AREA_KINDS = ("fill", "count")  # a reading of these may name a location as well as an object (decision 0044 D1)
ORDERING = ("<", "<=", ">", ">=")  # for quantities; labels take == and != (V6)

# unit -> (kind, factor to the kind's base unit, offset). Base units: degC, g, mm. K = degC + 273.15 exactly.
_UNITS = {
    "degC": ("temperature", Decimal(1), Decimal(0)),
    "K": ("temperature", Decimal(1), Decimal("-273.15")),
    "g": ("mass", Decimal(1), Decimal(0)),
    "kg": ("mass", Decimal(1000), Decimal(0)),
    "mm": ("distance", Decimal(1), Decimal(0)),
    "cm": ("distance", Decimal(10), Decimal(0)),
    "m": ("distance", Decimal(1000), Decimal(0)),
    # RoboLang 1.9 (decision 0042 T2): an `elapsed` value compares with a duration; base unit ms. A `time` of day has no
    # unit: it is a number of milliseconds since midnight (`time_ms`).
    "ms": ("elapsed", Decimal(1), Decimal(0)),
    "s": ("elapsed", Decimal(1000), Decimal(0)),
    "min": ("elapsed", Decimal(60000), Decimal(0)),
    # RoboLang 2.7 (decision 0053 D4): `d` is a day of 24 h of elapsed time (86 400 000 ms); still no `h` (0042)
    "d": ("elapsed", Decimal(86400000), Decimal(0)),
    # RoboLang 2.2 (decision 0044 K2): `%` is a unit of two kinds (fill and confidence), 0 to 100, its own base unit.
    # Pressure converts exactly: base unit Pa, 1 kPa = 1000 Pa, 1 bar = 100 kPa = 100000 Pa.
    "%": ("fill", Decimal(1), Decimal(0)),
    "Pa": ("pressure", Decimal(1), Decimal(0)),
    "kPa": ("pressure", Decimal(1000), Decimal(0)),
    "bar": ("pressure", Decimal(100000), Decimal(0)),
    # RoboLang 2.10 (decision 0056 F2): force is a unit dimension that no reading has. It converts exactly: base unit N,
    # 1 kN = 1000 N. It is never compared with another dimension (E319).
    "N": ("force", Decimal(1), Decimal(0)),
    "kN": ("force", Decimal(1000), Decimal(0)),
}
FORCE = "force"
assert {u for units in KIND_UNITS_V2_2.values() for u in units} | {"ms", "s", "min", "d", "N", "kN"} == set(_UNITS)
CLOCK_UNITS = {"time": (), "elapsed": ("ms", "s", "min", "d"), "date": ()}  # the clock kinds (1.9, 2.7) and their units
TIME = "time"
ELAPSED = "elapsed"
DATE = "date"  # RoboLang 2.7 (decision 0053 D3): a calendar date; compared with `==` too, `date + 3 d` is a date
CHARGE = CHARGE_KIND  # RoboLang 2.4 (decision 0048 S1): the robot's own charge, in %; compared like fill
PERSON = PERSON_KIND  # RoboLang 2.9 (decision 0055 X2): the distance to the nearest detected person, in m, cm or mm


TEXT = "text"  # RoboLang 2.6 (0052 C6): the text a message carried; only passed on, never read as a number
UNKNOWN_KIND = "?"  # a `let` whose expression was reported: bound so that its uses do not report again
PERCENT_KINDS = ("fill", "confidence", CHARGE)  # the kinds a `%` literal may take (decision 0052 point 6)
PCT = "%"  # the kind of a `%` literal alone: it takes the kind of the operand it meets


def kind_units(kind: str) -> tuple[str, ...]:
    """The units a kind compares with: a measured kind's, or a clock kind's. A count has none."""
    return KIND_UNITS_V2_9[kind] if kind in KIND_UNITS_V2_9 else CLOCK_UNITS[kind]
_EXACT = Context(prec=200)  # world and source numbers have at most a few dozen digits: arithmetic here is exact


def unit_kind(unit: str) -> str | None:
    """The kind a unit belongs to (for `%`, the first of its two kinds), or None for a word that is not a unit."""
    return _UNITS[unit][0] if unit in _UNITS else None


def unit_kinds(unit: str) -> tuple[str, ...]:
    """Every kind a unit belongs to: `%` is a unit of fill, confidence (decision 0044 K2, D3) and charge (0048 S1)."""
    kinds = tuple(kind for kind, units in KIND_UNITS_V2_9.items() if unit in units)
    other = unit_kind(unit)
    return kinds or ((other,) if other else ())


def to_base(value: Decimal, unit: str | None) -> Decimal:
    """`value` in `unit` as an exact decimal in the kind's base unit (degC, g, mm, %, Pa). A count has no unit."""
    if unit is None:
        return value
    _, factor, offset = _UNITS[unit]
    with localcontext(_EXACT):
        return value * factor + offset


def spread_to_base(uncertainty: Decimal, unit: str | None) -> Decimal:
    """An uncertainty is a difference, so it scales but does not shift (1 K = 1 degC)."""
    if unit is None:
        return uncertainty
    with localcontext(_EXACT):
        return uncertainty * _UNITS[unit][1]


def convert(value: Decimal, unit: str, target: str) -> Decimal:
    """`value` in `unit` expressed in `target`, exactly. Both units must be of one kind."""
    _, factor, offset = _UNITS[target]
    with localcontext(_EXACT):
        return (to_base(value, unit) - offset) / factor


class Interval(NamedTuple):
    """The values a reading may have: `lo` to `hi`, both included. A literal is a point (lo == hi)."""

    lo: Decimal
    hi: Decimal


def reading_interval(value: Decimal, uncertainty: Decimal, unit: str | None) -> Interval:
    centre, spread = to_base(value, unit), spread_to_base(uncertainty, unit)
    with localcontext(_EXACT):
        return Interval(centre - spread, centre + spread)


def exact_interval(value: Fraction, spread: Fraction, unit: str | None) -> Interval:
    """The interval of an exact computed value `value +- spread` in `unit`, in the kind's base unit (RoboLang 2.6)."""
    if unit is None:
        return Interval(value - spread, value + spread)
    _, factor, offset = _UNITS[unit]
    centre, width = value * _frac(factor) + _frac(offset), spread * _frac(factor)
    return Interval(centre - width, centre + width)


class Beyond(NamedTuple):
    """
    RoboLang 2.9 (decision 0055 X3): nobody is in the sensor's range, so the reading is a known value **larger than**
    `floor` (the range, in the kind's base unit) and nothing more.
    """

    floor: Decimal


def compare_beyond(op: str, a: "Interval | Beyond", b: "Interval | Beyond") -> bool | None:
    """
    `a OP b` when a side is `Beyond` (X3): decided only against a value that cannot exceed the range (a limit above the
    range is unknown, and fails closed); two readings with nobody in range are unknown. `op` is an ordering operator.
    """
    if isinstance(a, Beyond) and isinstance(b, Beyond):
        return None
    if isinstance(a, Beyond):
        return None if b.hi > a.floor else op in (">", ">=")
    return None if a.hi > b.floor else op in ("<", "<=")


def compare_intervals(op: str, a: Interval, b: Interval) -> bool | None:
    """
    `a OP b` over every value in the two intervals (V7): True if every pair of values satisfies it, False if none
    does, None (unknown) otherwise. With uncertainty 0 on both sides this is the ordinary comparison. `==` and `!=`
    are for a count (decision 0044 K3).
    """
    if op == "<":
        return True if a.hi < b.lo else False if a.lo >= b.hi else None
    if op == "<=":
        return True if a.hi <= b.lo else False if a.lo > b.hi else None
    if op == ">":
        return True if a.lo > b.hi else False if a.hi <= b.lo else None
    if op == ">=":
        return True if a.lo >= b.hi else False if a.hi < b.lo else None
    if op in ("==", "!="):  # a count is exact (decision 0044 K3): both sides are points, so this is never unknown
        same = True if a.lo == a.hi == b.lo == b.hi else False if a.hi < b.lo or a.lo > b.hi else None
        return same if op == "==" or same is None else not same
    raise ValueError(f"not an ordering operator: {op!r}")


# -------- binding and kind rules --------

@dataclass(frozen=True)
class Operand:
    """One side of a comparison, as the rules see it. `at` is whatever locates it in a diagnostic."""

    # "binding", "quantity", "text", "live", and (RoboLang 1.9) "time" or "clock" (`clock_time`); (2.4) "charge";
    # (2.7) "date"; (2.9) "person" (`person_distance r using S`)
    form: str
    at: object
    name: str | None = None  # binding: its name
    unit: str | None = None  # quantity: its unit
    kind: str | None = None  # live or clock: the measured or clock kind
    whole: bool | None = None  # a quantity with no unit (RoboLang 2.2): is the number whole? None if it has a unit


@dataclass(frozen=True)
class Atom:
    """One comparison `left op right` found in a condition."""

    left: Operand
    op: str
    right: Operand
    at: object


class View(NamedTuple):
    """What the rules read from one step. Every body is a sequence of step handles the adapter understands."""

    shape: str = "step"  # "step", "if", "together" (RoboLang 2.8) or "fail"
    condition: object = None  # the condition an `if` or `wait until` evaluates, as a condition handle
    live_ok: bool = False  # a live reading is allowed in `condition` (a `wait until`)
    goals: tuple = ()  # the goal conditions of an `if`'s branches, as condition handles
    then: tuple = ()
    orelse: tuple = ()
    handler: tuple | None = None  # the failure handler's steps, or None
    measure: tuple | None = None  # (binding name, kind, where) of a `measure`
    send: Operand | None = None  # the binding a `communicate` sends
    let: tuple | None = None  # RoboLang 2.6: (binding name, expression, where) of a `let`; the expression is E-nodes
    then_bind: tuple | None = None  # 2.6: (name, kind, where) an `if` on `message_received ... as` binds in `then`
    template: tuple = ()  # RoboLang 2.6: (name, where) of each `{name}` in a message template
    branches: tuple = ()  # RoboLang 2.8: the steps of each branch of a `together`; a binding is local to it (P6)


def article(param_type: str) -> str:
    return f"an {param_type}" if param_type == "object" else f"a {param_type}"


class Scopes:
    """
    The rules of decision 0036 V1, V3, V4, V5 and V6 over a task's plan.

    `report(rule, message, at)` receives each violation; `rule` is one of "scope", "clash", "kind", "operator",
    "goal" and "live" (E317 to E322, I218 to I223). `view(step)` gives a `View`; `atoms(condition)` the comparisons
    in a condition handle, in order.
    """

    def __init__(self, params: dict[str, str], view: Callable[[object], View],
                 atoms: Callable[[object], Iterable[Atom]], report: Callable[[str, str, object], None]):
        self._params = params
        self._view = view
        self._atoms = atoms
        self._report = report
        self._declared: dict[str, str] = {}  # every binding of the task -> its kind (the first declaration)

    # -- entry points --

    def forbid(self, conditions: Iterable[object], where: str):
        """V1: a `pre` or `goal` block states facts about the world, never a comparison of values."""
        for condition in conditions:
            for atom in self._atoms(condition):
                self._report("goal", f"a comparison of measured values cannot appear in {where}: goals and "
                                     "preconditions state facts about the world, not values (decision 0036 V1); "
                                     "compare in an 'if' or a 'wait until'", atom.at)

    def plan(self, steps: tuple):
        self._block(steps, {}, frozenset())

    # -- blocks --

    def _block(self, steps, scope: dict[str, str], retry: frozenset[str]) -> dict[str, str] | None:
        """
        Check `steps` with the bindings visible at their start. Returns the bindings visible at their end, or None
        when the block always ends in `fail` (it has no normal exit). A binding made in an `if` branch or a failure
        handler is not visible after it (V3), except as `_handled_measure` says.
        """
        scope = dict(scope)
        for step in steps:
            view = self._view(step)
            if view.shape == "fail":
                return None
            if view.condition is not None:
                self._condition(view.condition, scope, view.live_ok)
            if view.send is not None:
                self._use(view.send.name, view.send.at, scope, "a value to send")
            for name, at in view.template:
                self._use(name, at, scope, "a value in a message template", "template")
            if view.let is not None:
                name, expression, at = view.let
                kind = self._type(expression, scope)
                if kind == PCT:
                    self._report("kind", "a '%' alone has no kind: add it to or subtract it from a fill, confidence "
                                         "or charge (decision 0052 point 6)", expression.at)
                    kind = None
                self._declare(name, kind or UNKNOWN_KIND, at, retry)
                scope[name] = kind or UNKNOWN_KIND
            if view.shape == "if":
                self.forbid(view.goals, "a branch 'goal' block")
                then_scope = scope
                if view.then_bind is not None:  # `if message_received "CH" as NAME`: the text, in `then` only
                    name, kind, at = view.then_bind
                    self._declare(name, kind, at, retry)
                    then_scope = {**scope, name: kind}
                self._block(view.then, then_scope, retry)
                self._block(view.orelse, scope, retry)
            elif view.shape == "together":  # RoboLang 2.8 (decision 0054 P6): a branch sees the bindings made before
                for branch in view.branches:  # the block, and what it binds is not visible in another branch or after
                    self._block(branch, scope, retry)
                if view.handler is not None:
                    self._block(view.handler, scope, retry)
            elif view.measure is not None:
                self._handled_measure(view, scope, retry)
            elif view.handler is not None:
                self._block(view.handler, scope, retry)
        return scope

    def _handled_measure(self, view: View, scope: dict[str, str], retry: frozenset[str]):
        name, kind, at = view.measure
        self._declare(name, kind, at, retry)
        if view.handler is None:
            scope[name] = kind
            return
        # In its own handler the name is not visible, and a `measure` there may bind it again (a retry, V3 b).
        end = self._block(view.handler, scope, retry | {name})
        if end is None or end.get(name) == kind:  # every normal exit of the handler also binds it (or has none)
            scope[name] = kind

    def _declare(self, name: str, kind: str, at: object, retry: frozenset[str]):
        if name in self._params:
            self._report("clash", f"binding '{name}' has the name of {article(self._params[name])} parameter; a "
                                  "binding must not share a name with a parameter", at)
        elif name not in self._declared:
            self._declared[name] = kind
        elif name not in retry:
            self._report("clash", f"binding '{name}' is already bound in this task; a name is bound once, except "
                                  "that a 'measure' in the handler of a 'measure' may bind the same name again "
                                  "(a retry)", at)
        elif self._declared[name] != kind:
            self._report("kind", f"the retry binds '{name}' as {self._declared[name]} first and {kind} here; a "
                                 "retry reads the same kind", at)

    # -- uses --

    def _use(self, name: str, at: object, scope: dict[str, str], what: str, rule: str = "scope") -> str | None:
        """The kind of the visible binding `name`, or None after reporting why it cannot be used."""
        if name in scope:
            return None if scope[name] == UNKNOWN_KIND else scope[name]
        if name in self._params:
            self._report(rule, f"'{name}' is {article(self._params[name])}, not a measured value: {what} must "
                               "be a binding made by 'measure' or 'let'", at)
        else:
            self._report(rule, f"'{name}' is not a visible binding here: a 'measure ... as {name}' or 'let {name} = "
                               "...' must come before this point in this block or an enclosing one, and a binding "
                               "made inside an 'if' branch or a failure handler is not visible after it", at)
        return None

    def _type(self, e, scope: dict[str, str]) -> str | None:
        """
        The kind of a `let` expression (decision 0052 C2, points 5 and 6), or None after reporting why it has none.
        `+` and `-` take two values of one kind (a time and an elapsed time make a time, two times an elapsed time); a
        plain number is a count's literal; `*` and `/` take a plain number literal on one side (on the right for `/`).
        """
        if isinstance(e, ERef):
            kind = self._use(e.name, e.at, scope, "an operand of a calculation")
            if kind in (LABEL, TEXT):
                self._report("kind", f"'{e.name}' is {'a label' if kind == LABEL else 'text'}, not a number: a "
                                     "calculation takes readings and computed values", e.at)
                return None
            return kind
        if isinstance(e, ELit):
            if e.unit is None and e.value != e.value.to_integral_value():
                self._report("count", "a number with no unit here is a count, and a count is a whole number "
                                      "(decision 0044 D2); a plain number with a fraction can only scale a value", e.at)
                return None
            return literal_kind(e.unit)
        if isinstance(e, ETime):
            return TIME
        if isinstance(e, EDate):
            return DATE
        if e.op in "+-":
            lk, rk = self._type(e.left, scope), self._type(e.right, scope)
            if lk is None or rk is None:
                return None
            if DATE in (lk, rk):  # RoboLang 2.7 (decision 0053 D3): a date moves by whole days and by nothing else
                if lk == DATE and _whole_days(e.right):
                    return DATE
                self._report("kind", "a date takes only a whole number of days, written as a literal: 'due + 3 d' or "
                                     "'due - 3 d'; two dates are not added or subtracted, and a date and a time are "
                                     "not mixed (decision 0053 D3)", e.at)
                return None
            if lk == rk:
                if lk == PCT or (lk == TIME and e.op == "+"):
                    what = "two '%' literals have no kind" if lk == PCT else "two times of day cannot be added"
                    self._report("kind", what + (": add a '%' to a fill, confidence or charge" if lk == PCT else
                                                 ": add a duration to a time, or subtract two times"), e.at)
                    return None
                return ELAPSED if lk == TIME else lk
            if PCT in (lk, rk):
                other = rk if lk == PCT else lk
                if other in PERCENT_KINDS:
                    return other
            elif (lk, rk) == (TIME, ELAPSED):
                return TIME
            hint = " (a time and a duration make a time)" if {lk, rk} & {TIME, ELAPSED} else ""
            verb = "add {rk} to" if e.op == "+" else "subtract {rk} from"
            self._report("kind", f"cannot {verb.format(rk=rk)} "
                                 f"{lk}: '{e.op}' takes two values of one kind{hint}", e.at)
            return None
        # `*` and `/`: a plain number literal scales a value (decision 0052 C2); anything else is G-RATE (C12)
        if e.op == "/" and not _plain(e.right) or e.op == "*" and not (_plain(e.left) or _plain(e.right)):
            what = "the right side of '/'" if e.op == "/" else "one side of '*'"
            self._report("scale", f"{what} must be a plain number such as 2: '*' and '/' scale a value by a number, "
                                  "they never multiply or divide two readings (decision 0052 C2, C12)", e.at)
            return None
        if e.op == "/" and e.right.value == 0:
            self._report("zero", "division by zero (decision 0052 C2)", e.right.at)
            return None
        value = e.left if _plain(e.right) else e.right
        kind = COUNT if _plain(value) else self._type(value, scope)
        if kind in (TIME, DATE, LABEL, TEXT):
            self._report("kind", f"{kind} cannot be scaled by a number", e.at)
            return None
        return kind

    def _condition(self, condition: object, scope: dict[str, str], live_ok: bool):
        for atom in self._atoms(condition):
            self._atom(atom, scope, live_ok)

    def _atom(self, atom: Atom, scope: dict[str, str], live_ok: bool):
        left, right = atom.left, atom.right
        if left.form == "clock":  # RoboLang 1.9 (decision 0042 T6): `clock_time` or `clock_elapsed`
            if not live_ok:
                self._report("live", f"a live clock reading ('clock_{left.kind}') is allowed only in the condition "
                                     f"of a 'wait until'; elsewhere 'measure r {left.kind} as t;' it and compare the "
                                     "binding", left.at)
            kind = left.kind
        elif left.form == "charge":  # RoboLang 2.4 (decision 0048 S3): `robot_charge r`
            if not live_ok:
                self._report("live", "a live charge reading ('robot_charge r') is allowed only in the condition of a "
                                     "'wait until' or a mission's 'until'; elsewhere 'measure r charge as c;' it and "
                                     "compare the binding", left.at)
            kind = CHARGE
        elif left.form == "person":  # RoboLang 2.9 (decision 0055 X4): `person_distance r using S`
            if not live_ok:
                self._report("live", "a live person reading ('person_distance r using S') is allowed only in the "
                                     "condition of a 'wait until' or a mission's 'until'; elsewhere 'measure r "
                                     "person_distance using S as d;' it and compare the binding", left.at)
            kind = PERSON
        elif left.form == "live":
            if not live_ok:
                self._report("live", f"a live reading ('{left.kind} of ... using ...') is allowed only in the "
                                     "condition of a 'wait until'; elsewhere 'measure' it and compare the binding",
                             left.at)
            kind = left.kind
        else:
            kind = self._use(left.name, left.at, scope, "the left side of a comparison")
        if right.form == "binding":
            other = self._use(right.name, right.at, scope, "the right side of a comparison")
            if TEXT in (kind, other):
                self._report("kind", "a message text is only passed on, in a template or as a value to send: it "
                                     "is never compared or read as a number (decision 0052 C6)", right.at)
                return
        elif right.form == "text":
            other = LABEL
        elif right.form == "time":
            other = TIME
        elif right.form == "date":  # RoboLang 2.7 (decision 0053 D3)
            other = DATE
        elif right.unit is None:  # RoboLang 2.2: a bare number, which only a count compares with (decision 0044 D2, D3)
            other = COUNT
        else:
            fits = unit_kinds(right.unit)
            other = kind if kind in fits else (fits[0] if fits else None)  # `%` fits fill and confidence
        if kind is None or other is None:
            return
        if kind == TEXT:
            self._report("kind", "a message text is only passed on, in a template or as a value to send: it is never "
                                 "compared or read as a number (decision 0052 C6)", left.at)
            return
        if right.form == "quantity" and right.unit is None and kind == COUNT:
            if right.whole is False:
                self._report("count", "a count is compared with a whole number: a count is exact and cannot be "
                                      "2.5 (decision 0044 D2)", right.at)
        elif right.form == "quantity" and right.unit is None and kind != LABEL:
            self._report("unit", "a number needs its unit: " + (
                f"{kind} is compared with {', '.join(f'{u!r}' for u in kind_units(kind))}" if kind_units(kind)
                else "a time of day compares with a time such as 22:00") + " ('percent' and a bare fraction are not "
                "accepted: write '25 %')", right.at)
        elif right.form == "quantity" and kind != LABEL and other != kind:
            hint = (f"(units of {kind}: {', '.join(kind_units(kind))})" if kind_units(kind)
                    else "(a count takes no unit: write the number alone)" if kind == COUNT
                    else "(a time of day compares with a time such as 22:00)")
            self._report("kind", f"'{right.unit}' is a unit of {other}, but the left side is {kind} {hint}", right.at)
        elif other != kind:
            what = "a string" if right.form == "text" else "a quantity" if right.form == "quantity" \
                else "a time of day" if right.form == "time" else "a date" if right.form == "date" \
                else f"'{right.name}' ({other})"
            self._report("kind", f"cannot compare {kind} with {what}: both sides must be the same kind "
                                 "(a label is compared with a string or another label)", right.at)
        elif kind == LABEL and atom.op in ORDERING:
            self._report("operator", f"a label is compared with '==' or '!=', not '{atom.op}': labels have no order",
                         atom.at)
        elif kind in (TIME, ELAPSED) and atom.op not in ORDERING:
            self._report("operator", f"{kind} is compared with '<', '<=', '>' or '>=', not '{atom.op}': two instants "
                                     "are almost never equal at the moment they are checked", atom.at)
        elif kind not in (LABEL, COUNT, DATE) and atom.op not in ORDERING:  # a date is exact: `==` too (0053 D3)
            self._report("operator", f"{kind} is compared with '<', '<=', '>' or '>=', not '{atom.op}': a reading "
                                     "has an uncertainty, so equality is almost never decidable", atom.at)


# -------- calculation (RoboLang 2.6, decision 0052) --------

class ERef(NamedTuple):
    """A binding in a `let` expression. `at` is whatever locates it in a diagnostic (a span, or a JSON pointer)."""

    name: str
    at: object


class ELit(NamedTuple):
    """A quantity `20 kg`; `unit` None is a plain number (a scale factor, or a count's literal)."""

    value: Decimal
    unit: str | None
    at: object


class ETime(NamedTuple):
    """A time of day, as the second of the day; RoboLang 2.7: `day` is its day (an offset, a weekday name, or None)."""

    seconds: int
    at: object
    day: int | str | None = None


class EDate(NamedTuple):
    """RoboLang 2.7 (decision 0053 D3): a date literal, `YYYY-MM-DD`."""

    value: str
    at: object


class EBin(NamedTuple):
    """`left op right`, `op` one of `+ - * /`."""

    op: str
    left: object
    right: object
    at: object


def _plain(e) -> bool:
    return isinstance(e, ELit) and e.unit is None


def _whole_days(e) -> bool:
    """A literal in whole days (`3 d`): the only thing a date moves by (RoboLang 2.7, decision 0053 D3)."""
    return isinstance(e, ELit) and e.unit == "d" and e.value == e.value.to_integral_value()


def day_text(day: int | str | None) -> str:
    """A day as written in front of a time: `tomorrow`, `+4d`, a weekday name; "" for the start day."""
    return "" if day is None else day if isinstance(day, str) else "tomorrow" if day == 1 else f"+{day}d"


_PRECEDENCE = {"+": 1, "-": 1, "*": 2, "/": 2}


def expression_text(e, parent: int = 0, right: bool = False) -> str:
    """The expression as written, with the parentheses it needs: `(w1 + w2) / 2` (the record shows it, C9)."""
    if isinstance(e, ERef):
        return e.name
    if isinstance(e, ELit):
        return ir_decimal(e.value) + ("" if e.unit is None else f" {e.unit}")
    if isinstance(e, ETime):
        clock = f"{e.seconds // 3600:02d}:{e.seconds // 60 % 60:02d}:{e.seconds % 60:02d}"
        return f"{day_text(e.day)} {clock}".lstrip()
    if isinstance(e, EDate):
        return e.value
    mine = _PRECEDENCE[e.op]
    text = f"{expression_text(e.left, mine)} {e.op} {expression_text(e.right, mine, True)}"
    return f"({text})" if mine < parent or (mine == parent and right) else text


def ir_decimal(value: Decimal) -> str:
    """Canonical text of an exact decimal: plain digits, no exponent, no insignificant zeros (as `ir.decimal_text`)."""
    text = format(value, "f")
    return text.rstrip("0").rstrip(".") if "." in text else text


def expression_names(e) -> list[str]:
    """The binding names an expression reads, in order, each once."""
    if isinstance(e, ERef):
        return [e.name]
    if isinstance(e, EBin):
        return list(dict.fromkeys(expression_names(e.left) + expression_names(e.right)))
    return []


_TEMPLATE_NAME = re.compile(r"[A-Za-z][A-Za-z0-9_]*")


def parse_template(text: str) -> tuple[tuple[tuple[str, str], ...], str | None]:
    """
    A message text of a 2.6 file read as a template (decision 0052 C5, clarification 2): `{name}` is a binding, `{{` and
    `}}` are the braces themselves. Returns (parts, problem): parts are ("text", t) and ("name", n) in order, and
    `problem` is None or why the text is not a template (a lone `}`, a `{` that does not hold a name and close).
    """
    parts: list[tuple[str, str]] = []
    literal: list[str] = []
    i = 0
    while i < len(text):
        ch = text[i]
        if ch == "{" and text[i + 1:i + 2] == "{":
            literal.append("{")
            i += 2
        elif ch == "}" and text[i + 1:i + 2] == "}":
            literal.append("}")
            i += 2
        elif ch == "}":
            return (), "a lone '}' in a message: write '}}' for the brace itself (decision 0052 C5)"
        elif ch == "{":
            end = text.find("}", i)
            name = text[i + 1:end] if end > 0 else ""
            if not _TEMPLATE_NAME.fullmatch(name):
                return (), ("a '{' in a message must hold the name of a binding and close, as '{total}'; write '{{' "
                           "for the brace itself (decision 0052 C5)")
            if literal:
                parts.append(("text", "".join(literal)))
                literal = []
            parts.append(("name", name))
            i = end + 1
        else:
            literal.append(ch)
            i += 1
    if literal:
        parts.append(("text", "".join(literal)))
    return tuple(parts), None


class Val(NamedTuple):
    """
    A computed value: `value` +- `spread` in `unit`, exact (Fractions), of `kind`. A time of day is in seconds since
    midnight (unit "s", kind "time"); a count has no unit. `kind` is PCT for a `%` literal that has met no operand.
    """

    kind: str
    value: Fraction
    unit: str | None
    spread: Fraction


class TimeOutOfDay(Exception):
    """
    A time that is before midnight or at or after the next one: it is not a time of the day the task started on (a file
    below 2.7; RoboLang 2.7 carries the date with the time, decision 0053 D5).
    """


def _frac(d: Decimal) -> Fraction:
    return Fraction(d)


def to_val(reading_kind: str, value: Decimal, unit: str | None, uncertainty: Decimal | None) -> Val:
    return Val(reading_kind, _frac(value), unit, _frac(uncertainty or Decimal(0)))


def _convert(value: Fraction, unit: str | None, target: str | None) -> Fraction:
    if unit == target or unit is None or target is None:
        return value
    _, factor, offset = _UNITS[unit]
    _, t_factor, t_offset = _UNITS[target]
    return (value * _frac(factor) + _frac(offset) - _frac(t_offset)) / _frac(t_factor)


def _convert_spread(spread: Fraction, unit: str | None, target: str | None) -> Fraction:
    if unit == target or unit is None or target is None:
        return spread
    return spread * _frac(_UNITS[unit][1]) / _frac(_UNITS[target][1])


def literal_kind(unit: str | None) -> str:
    """The kind of a literal: a plain number is a count's, `%` waits for its other operand (point 6)."""
    if unit is None:
        return COUNT
    return PCT if unit == "%" else _UNITS[unit][0]


def combine(op: str, left: Val, right: Val, crossing: bool = False) -> Val:
    """
    `left + right` or `left - right` of the same kind (C2): the left operand's unit, the spreads add (C4). `crossing`
    (RoboLang 2.7, decision 0053 D5): a time may leave the day it started on, because it carries its date.
    """
    lk, rk = left.kind, right.kind
    if lk == DATE:  # `date + 3 d`: whole days; the static rules have checked the right side is a literal in `d`
        days = _convert(right.value, right.unit, "d")
        return Val(DATE, left.value + days if op == "+" else left.value - days, None, Fraction(0))
    if lk == rk:
        kind = ELAPSED if lk == TIME and op == "-" else lk
    elif PCT in (lk, rk):
        kind = rk if lk == PCT else lk
    elif (lk, rk) == (TIME, ELAPSED):
        kind = TIME
    else:
        raise ValueError(f"cannot combine {lk} with {rk}")
    unit = left.unit if left.unit is not None else "%" if kind == PCT else left.unit
    other = _convert(right.value, right.unit, unit)
    spread = left.spread + _convert_spread(right.spread, right.unit, unit)
    value = left.value + other if op == "+" else left.value - other
    if kind == TIME and not crossing and not 0 <= value < 86400:
        raise TimeOutOfDay
    return Val(kind, value, unit, spread)


def scale(op: str, value: Val, factor: Decimal) -> Val:
    """`value * factor` or `value / factor` (C2): the spread scales with it (C4)."""
    k = _frac(factor)
    if op == "/":
        k = 1 / k
    return Val(value.kind, value.value * k, value.unit, value.spread * abs(k))


def evaluate(e, lookup: Callable[[str], Val], world_time: Callable[[ETime], Fraction] | None = None,
             world_date: Callable[[EDate], Fraction] | None = None) -> Val:
    """
    The value of a `let` expression, exactly. `lookup` gives the value of a binding. Raises TimeOutOfDay in a file
    below 2.7. RoboLang 2.7 (decision 0053 D5): `world_time` gives the second, counted from the clock's start of day,
    of a time literal with its day, and `world_date` the day number of a date literal; a time may then cross midnight.
    """
    crossing = world_time is not None
    if isinstance(e, ERef):
        return lookup(e.name)
    if isinstance(e, ELit):
        return Val(literal_kind(e.unit), _frac(e.value), e.unit, Fraction(0))
    if isinstance(e, ETime):
        return Val(TIME, world_time(e) if crossing else Fraction(e.seconds), "s", Fraction(0))
    if isinstance(e, EDate):
        return Val(DATE, world_date(e), None, Fraction(0))
    if e.op in "+-":
        return combine(e.op, evaluate(e.left, lookup, world_time, world_date),
                       evaluate(e.right, lookup, world_time, world_date), crossing)
    if _plain(e.right):
        return scale(e.op, evaluate(e.left, lookup, world_time, world_date), e.right.value)
    return scale("*", evaluate(e.right, lookup, world_time, world_date), e.left.value)  # `2 * w`: number on the left


def shown(value: Fraction) -> Decimal:
    """A computed number as a decimal of at most MAX_DIGITS significant digits (decision 0052 clarification 10)."""
    with localcontext(Context(prec=MAX_DIGITS)):
        return Decimal(value.numerator) / Decimal(value.denominator)
