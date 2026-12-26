"""Token definitions and word sets for RoboLang v1.1 to v2.0 (robolang-v1.1.md section 3, v1.2 2.2, v1.3 2.2)."""

from __future__ import annotations
from dataclasses import dataclass
from enum import Enum

from .nodes import Span


class TokenKind(Enum):
    IDENT = "identifier"
    KEYWORD = "keyword"
    NUMBER = "number"
    TIME = "time of day"  # RoboLang 1.9 files only: 22:00 or 22:00:00
    DATE = "date"  # RoboLang 2.7 files only: 2026-12-08 (decision 0053 D3)
    STRING = "string"
    SPEED_UNIT = "speed unit"
    PERCENT = "%"  # RoboLang 2.2 files only: the unit of a `fill` or `confidence` (decision 0044 K2)
    PLUS = "+"  # RoboLang 2.6 files only: the operators of a `let` expression and its `=` (decision 0052 C1, C2)
    MINUS = "-"
    STAR = "*"
    SLASH = "/"
    EQUALS = "="
    OPERATOR = "comparison operator"  # RoboLang 1.6 files only
    AT_SAFETY = "@safety"
    AT_VERIFY = "@verify"  # RoboLang 1.3 files only
    LPAREN = "("
    RPAREN = ")"
    LBRACE = "{"
    RBRACE = "}"
    COMMA = ","
    SEMICOLON = ";"
    EOF = "end of file"


@dataclass(frozen=True)
class Token:
    kind: TokenKind
    text: str                  # exact source text
    span: Span
    value: str | None = None   # decoded content, for STRING tokens


PARAM_TYPES = ("robot", "object", "location", "region")
STATEMENTS = ("move", "grasp", "place", "inspect", "wait", "communicate")
STATEMENTS_V1_6 = STATEMENTS + ("measure",)
STATEMENTS_V1_8 = STATEMENTS_V1_6 + ("do",)  # RoboLang 1.8: a declared action (decision 0040 A1)
CONDITIONS = ("robot_ready", "region_clear", "object_exists", "sensor_ok")

KEYWORDS = frozenset(
    ("robolang", "task", "pre", "plan", "to", "at", "using", "with", "for", "until", "timeout")
    + PARAM_TYPES + STATEMENTS + CONDITIONS
)

# Words of constructs documented for v1 but not part of v1.1 (spec section 8.2).
FUTURE_RESERVED = frozenset(
    ("with_approach", "in_region", "no_go_region", "require_guard", "message_received", "scalar", "duration")
)

RESERVED = KEYWORDS | FUTURE_RESERVED

# Reserved in RoboLang 1.2 files only; in 1.1 files they are names (spec/robolang-v1.2.md section 2.2).
OPERATORS = ("and", "or", "not")
RESERVED_V1_2 = RESERVED | frozenset(OPERATORS)

# RoboLang 1.3 adds the goal block, three outcome atoms and the sensor parameter type
# (spec/robolang-v1.3.md sections 2.2 and 3).
PARAM_TYPES_V1_3 = PARAM_TYPES + ("sensor",)
CONDITIONS_V1_3 = CONDITIONS + ("object_at", "robot_at", "holding")
CONDITIONS_V1_8 = CONDITIONS_V1_3 + ("in_state",)  # RoboLang 1.8 (decision 0040 A2)
RESERVED_V1_3 = RESERVED_V1_2 | frozenset(("goal", "sensor", "object_at", "robot_at", "holding"))

# RoboLang 1.4 adds bounded branching (spec/robolang-v1.4.md, decision 0027 B9).
RESERVED_V1_4 = RESERVED_V1_3 | frozenset(("if", "else", "fail"))

# RoboLang 1.5 adds step failure handlers (`<step> else { ... }`, decision 0033) and no new words.
# RoboLang 1.6 adds measured values (decision 0036 V10): `measure` and `as` are reserved. Kind names, `of` and units
# are recognised by position and are not reserved.
RESERVED_V1_6 = RESERVED_V1_4 | frozenset(("measure", "as"))
# RoboLang 1.7 adds region limits (decision 0039 P1): `@safety no_go_region R;` and `@safety in_region R;`. Both words
# have been reserved since 1.1, so there is no new word.
# RoboLang 1.8 adds declared actions (decision 0040 A1, A2): `do` and `in_state` are reserved. An action name is a
# name that the robot's profile declares; it is recognised by position and is not reserved.
RESERVED_V1_8 = RESERVED_V1_6 | frozenset(("do", "in_state"))
# RoboLang 1.9 adds clock readings (decision 0042 T1, T6): `clock_time` and `clock_elapsed` are reserved. The kind names
# `time` and `elapsed` are recognised by position (after `measure r`) and are not reserved.
CLOCK_KINDS = ("time", "elapsed")
LIVE_CLOCK = {"clock_time": "time", "clock_elapsed": "elapsed"}  # the live names (T6) -> the kind they read
RESERVED_V1_9 = RESERVED_V1_8 | frozenset(LIVE_CLOCK)
# RoboLang 2.0 adds the mission layer (decision 0041 M1, M10): seven reserved words. `at`, `for`, `until` and `else`
# are reserved already; `most`, `on` and `failure` are recognised by position and are not reserved.
MISSION_WORDS = ("mission", "repeat", "run", "runs", "stop", "continue", "retry")
RESERVED_V2_0 = RESERVED_V1_9 | frozenset(MISSION_WORDS)
MAX_MISSION_RUNS = 1000  # a mission's run count, and the most runs any mission makes (spec/robolang-v2.0.md section 3)
MAX_RETRIES = 100  # `retry N`
# RoboLang 2.1 adds incoming messages (decision 0043 S1): the condition `message_received "CH" with "TEXT"`. The word
# has been reserved since 1.1 and `with` is a keyword already, so there is no new reserved word.
CONDITIONS_V2_1 = CONDITIONS_V1_8 + ("message_received",)
# RoboLang 2.2 adds four measured kinds (decision 0044 K1) and the unit token `%` (K2). The kind names are recognised by
# position (after `measure r` and before `of`) and are not reserved (D10): `count` may still be a name.
NEW_KINDS_V2_2 = ("fill", "confidence", "pressure", "count")
# RoboLang 2.3 adds the statement `choose` (decision 0045 C1, point 10). `choose`, `from`, `where`, `nearest`,
# `farthest`, `objects` and `robots` are recognised by position and are not reserved: a 2.2 program that uses them as
# names still parses, and in a file below 2.3 `choose` is an unknown statement (E203).
CHOOSE_TYPES = ("robot", "object", "location")
# RoboLang 2.4 adds the robot's own charge (decision 0048 S1, S3): the kind `charge` (after `measure r`) and the live
# `robot_charge r` (in a `wait until` and a mission's `until`). Both are recognised by position and are not reserved
# (S3): `charge` is already a world action name, and a 2.3 program may use either word as a name.
CHARGE_KIND = "charge"
LIVE_CHARGE = "robot_charge"
# RoboLang 2.5 adds one optional trigger per mission `repeat` (decision 0049 T1): `every D [from T]` or `on
# message_received "CH" [with "TEXT"]`, between the bounds and the block. `every`, `on` and `from` are recognised by
# position and are not reserved (T1); in a file below 2.5 they keep their error (E201).
TRIGGER_EVERY = "every"
TRIGGER_ON = "on"
TRIGGER_PERIOD_UNITS = ("s", "min")  # T2: no `ms` and no `h` (0042); the period is at least one second
# RoboLang 2.6 adds calculation and text built from values (decision 0052): the statement `let NAME = EXPRESSION;`
# (C1), the operators `+ - * /` and parentheses in it (C2), message templates `"... {name} ..."` (C5) and `as NAME`
# after a `message_received` (C6). `let` is recognised by position and is not reserved (C1): a 2.5 program that uses it
# as a name still parses, and in a file below 2.6 `let` is an unknown statement (E203) and `=`, `+`, `-`, `*` are E101.
LET_WORD = "let"
CALC_OPERATORS = ("+", "-", "*", "/")
MAX_EXPRESSION_DEPTH = 8  # parentheses inside one expression (E333), as MAX_CONDITION_DEPTH bounds a condition
MAX_EXPRESSION_OPERATORS = 32  # operators in one expression (E333): a tree is never deeper than this
MAX_DIGITS = 28  # a computed value shows at most this many significant digits (decision 0052 clarification 10)
# RoboLang 2.7 adds dates and days (decision 0053): a time literal may name its day (`tomorrow 06:00`, `+2d 01:00`,
# `monday 09:00`, D1), the kind `date` (`measure r date as d;`, the literal `2026-12-08`, D3) and the duration unit `d`
# (D4). Day words, `date` and `d` are recognised by position and are not reserved (D9): a 2.6 program that uses them
# as names still parses, and in a file below 2.7 a day form, a date literal and `1 d` keep their errors (E209, E201,
# E206, E217). Still no `h` (0042).
WEEKDAYS = ("monday", "tuesday", "wednesday", "thursday", "friday", "saturday", "sunday")
DAY_TOMORROW = "tomorrow"
DATE_KIND = "date"
CLOCK_KINDS_V2_7 = CLOCK_KINDS + (DATE_KIND,)
DAY_UNIT = "d"  # one day of 24 h of elapsed time (D4)
DURATION_UNITS_V2_7 = ("ms", "s", "min", DAY_UNIT)
TRIGGER_PERIOD_UNITS_V2_7 = TRIGGER_PERIOD_UNITS + (DAY_UNIT,)
MAX_DAY_OFFSET = 366  # `+Nd`: N from 0 to 366 (D1, D9)
# RoboLang 2.8 adds robots acting at the same time (decision 0054): the block `together { STEPS } and { STEPS } [and
# { ... }] [else { ... }]`, 2 to 8 branches, wherever a step stands. `together` is recognised by position and is not
# reserved (P1): a 2.7 program that uses it as a name still parses, and in a file below 2.8 it is an unknown statement
# (E203). `and` and `else` are reserved already, so there is no new reserved word.
TOGETHER_WORD = "together"
MAX_BRANCHES = 8  # branches of one `together` (P1)
# RoboLang 2.9 adds people nearby (decision 0055): the kind `person_distance` (X2), read with `measure r person_distance
# using S as N;` (no `of`) and live as `person_distance r using S` in a `wait until` and a mission's `until` (X4), and
# the safety key `min_person_distance` (X5). All three words are recognised by position and are not reserved: a 2.8
# program that uses them as names still parses, and in a file below 2.9 they keep their errors (E217, E204, E207).
PERSON_KIND = "person_distance"
LIVE_PERSON = "person_distance"
SEPARATION_KEY = "min_person_distance"
MIN_SEPARATION_MM = 500  # `min_person_distance` is at least 0.5 m (X5, E339)
# RoboLang 2.10 adds force limits (decision 0056): the unit dimension force (`N`, `kN`, F2), the safety key
# `max_contact_force` (F3) and the step clause `with at most F` on a `grasp` (F4) and on a declared action `do` (F5).
# `most` is recognised by position as in a mission's `repeat at most`, and `max_contact_force` is a key, so there is no
# new reserved word: in a file below 2.10 each keeps its error (E202, E207, E206).
FORCE_KEY = "max_contact_force"
FORCE_UNITS = ("N", "kN")
# RoboLang 2.11 adds interrupts (decision 0057): the task clause `interrupt when CONDITION { STEPS }`, after `goal` and
# before `plan`, at most four (I1), and the step `resume;`, only as the last step of an interrupt (I7). `interrupt`,
# `when` and `resume` are recognised by position and are not reserved: a 2.10 program that uses them as names still
# parses, and in a file below 2.11 the clause keeps its error (E201) and `resume` is an unknown statement (E203).
INTERRUPT_WORD = "interrupt"
RESUME_WORD = "resume"
MAX_INTERRUPTS = 4
# RoboLang 2.12 adds charge forecasts (decision 0058): two measured kinds after `measure r`, `charge_needed to L [via A,
# B, ...]` (P2) and `runtime_left` (P3). Both are recognised by position and are not reserved: a 2.11 program may use
# either word as a name, and `via` is a word only after the location of `charge_needed`. There is no live form (P4).
FORECAST_KINDS = ("charge_needed", "runtime_left")
VIA_WORD = "via"
# RoboLang 2.13 adds taught skills and learned checks (decision 0059): the clause `version N` on a `do` (T3) and the
# condition `approved r ACTION version N` (T4). `version` and `approved` are RESERVED from 2.13 (T3, T4): a 2.12
# program that uses either as a name still parses, and in a 2.12 file the clause and the condition keep their errors
# (E202 and E204). A learned check is a sensor with labels: no syntax (T5).
APPROVED_WORD = "approved"
VERSION_WORD = "version"
MAX_VERSION = 999  # a version is a whole number from 1 to 999 (E341)
RESERVED_V2_13 = RESERVED_V2_0 | frozenset((APPROVED_WORD, VERSION_WORD))
CONDITIONS_V2_13 = CONDITIONS_V2_1 + (APPROVED_WORD,)
# Every language version, oldest first. `since("1.6")` is the versions from 1.6 on.
VERSIONS = ("1.1", "1.2", "1.3", "1.4", "1.5", "1.6", "1.7", "1.8", "1.9", "2.0", "2.1", "2.2", "2.3", "2.4", "2.5",
            "2.6", "2.7", "2.8", "2.9", "2.10", "2.11", "2.12", "2.13")


def since(first: str) -> tuple[str, ...]:
    """The language versions from `first` on (a feature added in `first` is in each of them)."""
    return VERSIONS[VERSIONS.index(first):]


# Language version -> its reserved words. Versions not listed read as 1.1.
RESERVED_BY_VERSION = {
    "1.2": RESERVED_V1_2, "1.3": RESERVED_V1_3, "1.4": RESERVED_V1_4, "1.5": RESERVED_V1_4, "1.6": RESERVED_V1_6,
    "1.7": RESERVED_V1_6, "1.8": RESERVED_V1_8, "1.9": RESERVED_V1_9, "2.0": RESERVED_V2_0,
    "2.1": RESERVED_V2_0, "2.2": RESERVED_V2_0, "2.3": RESERVED_V2_0, "2.4": RESERVED_V2_0,
    "2.5": RESERVED_V2_0, "2.6": RESERVED_V2_0, "2.7": RESERVED_V2_0, "2.8": RESERVED_V2_0,
    "2.9": RESERVED_V2_0, "2.10": RESERVED_V2_0, "2.11": RESERVED_V2_0, "2.12": RESERVED_V2_0,
    "2.13": RESERVED_V2_13,
}

# Recognized only in their grammatical position; not reserved.
SAFETY_KEYS = ("max_speed",)
REGION_LIMITS = ("no_go_region", "in_region")  # RoboLang 1.7 (decision 0039): the keys of a region limit
MAX_REGION_LIMITS = 8  # decision 0039 P4
VERIFY_KEYS = ("min_confidence", "max_age")  # RoboLang 1.3
SPEED_UNITS = ("m/s", "rad/s")
DURATION_UNITS = ("ms", "s", "min")

# RoboLang 1.6 measured values (decision 0036 V5): kind -> its units, in the order the spec lists them.
KIND_UNITS = {"temperature": ("degC", "K"), "mass": ("g", "kg"), "distance": ("mm", "cm", "m"), "label": ()}
# RoboLang 2.2 (decision 0044 K1, K2): `%` for fill and confidence (0 to 100), Pa, kPa and bar for pressure; a count has
# no unit. The 1.6 mapping above stays for files below 2.2 and for the kinds a world action takes.
KIND_UNITS_V2_2 = {**KIND_UNITS, "fill": ("%",), "confidence": ("%",), "pressure": ("Pa", "kPa", "bar"), "count": ()}
# RoboLang 2.4 (decision 0048 S1): the robot's own charge, in `%` (0 to 100) like fill and confidence.
KIND_UNITS_V2_4 = {**KIND_UNITS_V2_2, CHARGE_KIND: ("%",)}
# RoboLang 2.9 (decision 0055 X2): the distance to the nearest person, in m, cm or mm like a distance.
KIND_UNITS_V2_9 = {**KIND_UNITS_V2_4, PERSON_KIND: ("mm", "cm", "m")}
COMPARISON_OPERATORS = ("<", "<=", ">", ">=", "==", "!=")

ESCAPES = {'"': '"', "\\": "\\", "n": "\n", "t": "\t"}
