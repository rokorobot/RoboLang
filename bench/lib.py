"""
What `run.py` and `score.py` share: the tasks, the world description shown to a model, the answer format,
the checks on an answer (the same ones `robolang validate` and `robolang simulate` make), and the prices.

No network and no SDK import here. An answer is judged only with the installed `robolang` package.
"""

from __future__ import annotations
import datetime as dt
import io
import itertools
import json
import re
import tempfile
from collections import Counter
from dataclasses import dataclass, fields, is_dataclass, replace
from decimal import Decimal
from math import prod
from pathlib import Path

from robolang import bridge
from robolang import ir as task_ir
from robolang.cli import main as robolang_cli
from robolang.measured import spread_to_base, to_base
from robolang.sim import World, WorldError, load_world, mission_task, run_mission
from robolang.sim import run as simulate_task
from robolang.sim.clock import local_at, utc_at
from robolang.sim.messages import atoms as message_atoms
from robolang.sim.values import duration_ms_of
from robolang.tokens import KIND_UNITS_V2_2

ROOT = Path(__file__).resolve().parent.parent
BENCH = ROOT / "bench"
TASKS_DIR = BENCH / "tasks"
REFERENCE_DIR = BENCH / "reference"
HARD_TASKS_DIR = BENCH / "tasks_hard"
HARD_REFERENCE_DIR = BENCH / "reference_hard"
BRANCH_TASKS_DIR = BENCH / "tasks_branch"  # set 3: pre-registered against 1.3, scored against 1.4 (per path)
BRANCH_REFERENCE_DIR = BENCH / "reference_branch"
ASK_TASKS_DIR = BENCH / "tasks_ask"
ASK_REFERENCE_DIR = BENCH / "reference_ask"
FAILURE_TASKS_DIR = BENCH / "tasks_failure"  # set 4: pre-registered against 1.4, labelled for 1.5 (decision 0035)
FAILURE_REFERENCE_DIR = BENCH / "reference_failure"
VALUES_TASKS_DIR = BENCH / "tasks_values"  # set 5: measured values, pre-registered against 1.5 (decision 0036)
VALUES_REFERENCE_DIR = BENCH / "reference_values"
FUTURE_TASKS_DIR = BENCH / "tasks_future"  # set 6: probes for the atlas's near language gaps (RSI-01 R3)
FUTURE_REFERENCE_DIR = BENCH / "reference_future"
REGIONS_TASKS_DIR = BENCH / "tasks_regions"  # set 6: region limits, pre-registered against 1.6, labelled for 1.7 (0039)
REGIONS_REFERENCE_DIR = BENCH / "reference_regions"
ACTIONS_TASKS_DIR = BENCH / "tasks_actions"  # set 7: declared actions, pre-registered against 1.7, labelled for 1.8
ACTIONS_REFERENCE_DIR = BENCH / "reference_actions"
CLOCK_TASKS_DIR = BENCH / "tasks_clock"  # set 8: clock readings, pre-registered against 1.8, labelled for 1.9
CLOCK_REFERENCE_DIR = BENCH / "reference_clock"
MISSIONS_TASKS_DIR = BENCH / "tasks_missions"  # set 9: missions, pre-registered against 1.9 (decision 0041)
MISSIONS_REFERENCE_DIR = BENCH / "reference_missions"
MESSAGES_TASKS_DIR = BENCH / "tasks_messages"  # set 10: incoming messages, pre-registered against 2.0 (decision 0043)
MESSAGES_REFERENCE_DIR = BENCH / "reference_messages"
KINDS_TASKS_DIR = BENCH / "tasks_kinds"  # set 11: more measured kinds, pre-registered on 2.1, labelled for 2.2 (0044)
KINDS_REFERENCE_DIR = BENCH / "reference_kinds"
# set 12: choosing at run time, pre-registered on 2.2, labelled for 2.3 (0045)
CHOOSE_TASKS_DIR = BENCH / "tasks_choose"
CHOOSE_REFERENCE_DIR = BENCH / "reference_choose"
SELF_TASKS_DIR = BENCH / "tasks_self"  # set 13: the robot's own state, pre-registered on 2.3, labelled for 2.4 (0048)
SELF_REFERENCE_DIR = BENCH / "reference_self"
# set 14: mission triggers, pre-registered on 2.4, labelled for 2.5 (0049)
TRIGGERS_TASKS_DIR = BENCH / "tasks_triggers"
TRIGGERS_REFERENCE_DIR = BENCH / "reference_triggers"
# set 15: calculation and text built from values, pre-registered on 2.5, labelled for 2.6 (0052)
CALC_TASKS_DIR = BENCH / "tasks_calc"
CALC_REFERENCE_DIR = BENCH / "reference_calc"
# set 16: dates and days, pre-registered on 2.6, labelled for 2.7 at L4 (0053)
DATES_TASKS_DIR = BENCH / "tasks_dates"
DATES_REFERENCE_DIR = BENCH / "reference_dates"
# set 17: robots acting at the same time, pre-registered on 2.7, labelled for 2.8 at L4 (0054)
TOGETHER_TASKS_DIR = BENCH / "tasks_together"
TOGETHER_REFERENCE_DIR = BENCH / "reference_together"
# set 18: people nearby, pre-registered on 2.8, labelled for 2.9 at L4 (0055)
PEOPLE_TASKS_DIR = BENCH / "tasks_people"
PEOPLE_REFERENCE_DIR = BENCH / "reference_people"
# set 19: force limits, pre-registered on 2.9, labelled for 2.10 at L4 (0056)
FORCE_TASKS_DIR = BENCH / "tasks_force"
FORCE_REFERENCE_DIR = BENCH / "reference_force"
# set 20: interrupts, pre-registered on 2.10, labelled for 2.11 at L4 (0057)
INTERRUPT_TASKS_DIR = BENCH / "tasks_interrupt"
INTERRUPT_REFERENCE_DIR = BENCH / "reference_interrupt"
# set 21: charge forecasts, pre-registered on 2.11, labelled for 2.12 at L4 (0058)
FORECAST_TASKS_DIR = BENCH / "tasks_forecast"
FORECAST_REFERENCE_DIR = BENCH / "reference_forecast"
# set 22: taught skills and learned checks, pre-registered on 2.12, labelled for 2.13 at L4 (0059)
TEACH_TASKS_DIR = BENCH / "tasks_teach"
TEACH_REFERENCE_DIR = BENCH / "reference_teach"
PROMPT_FILE = BENCH / "prompt.md"
REFERENCE_FILE = ROOT / "docs" / "language-reference.md"
MINIMAL_PROMPT_FILE = BENCH / "prompt_minimal.md"
# 2.12 is a delta over 2.11, over 2.10, over 2.9, over 2.8, over 2.7, over 2.6, over 2.5, over 2.4, over 2.3, over 2.2,
# over 2.1, over 2.0, over 1.9, over 1.8, over 1.7,
# over 1.6, over 1.5, over 1.4, over 1.3: the grammar-only prompt pastes all twenty
GRAMMAR_FILE = ROOT / "spec" / "grammar-v2.13.ebnf"
BASE_GRAMMAR_FILE = ROOT / "spec" / "grammar-v1.3.ebnf"
GRAMMAR_FILES = (BASE_GRAMMAR_FILE, ROOT / "spec" / "grammar-v1.4.ebnf", ROOT / "spec" / "grammar-v1.5.ebnf",
                 ROOT / "spec" / "grammar-v1.6.ebnf", ROOT / "spec" / "grammar-v1.7.ebnf",
                 ROOT / "spec" / "grammar-v1.8.ebnf", ROOT / "spec" / "grammar-v1.9.ebnf",
                 ROOT / "spec" / "grammar-v2.0.ebnf", ROOT / "spec" / "grammar-v2.1.ebnf",
                 ROOT / "spec" / "grammar-v2.2.ebnf", ROOT / "spec" / "grammar-v2.3.ebnf",
                 ROOT / "spec" / "grammar-v2.4.ebnf", ROOT / "spec" / "grammar-v2.5.ebnf",
                 ROOT / "spec" / "grammar-v2.6.ebnf", ROOT / "spec" / "grammar-v2.7.ebnf",
                 ROOT / "spec" / "grammar-v2.8.ebnf", ROOT / "spec" / "grammar-v2.9.ebnf",
                 ROOT / "spec" / "grammar-v2.10.ebnf", ROOT / "spec" / "grammar-v2.11.ebnf",
                 ROOT / "spec" / "grammar-v2.12.ebnf", GRAMMAR_FILE)
GRAMMAR_MARK = "{{GRAMMAR}}"  # in prompt_minimal.md: replaced by the text of the grammar file
REFERENCE_MARK = "{{LANGUAGE_REFERENCE}}"  # in prompt.md: replaced by the shipped, tested reference

# The task sets: name -> (tasks directory, reference directory). Set 1 is the default and stays as it was.
SETS = {"1": (TASKS_DIR, REFERENCE_DIR), "hard": (HARD_TASKS_DIR, HARD_REFERENCE_DIR),
        "ask": (ASK_TASKS_DIR, ASK_REFERENCE_DIR),
        "branch": (BRANCH_TASKS_DIR, BRANCH_REFERENCE_DIR),
        "failure": (FAILURE_TASKS_DIR, FAILURE_REFERENCE_DIR),
        "values": (VALUES_TASKS_DIR, VALUES_REFERENCE_DIR),
        "future": (FUTURE_TASKS_DIR, FUTURE_REFERENCE_DIR),
        "regions": (REGIONS_TASKS_DIR, REGIONS_REFERENCE_DIR),
        "actions": (ACTIONS_TASKS_DIR, ACTIONS_REFERENCE_DIR),
        "clock": (CLOCK_TASKS_DIR, CLOCK_REFERENCE_DIR),
        "missions": (MISSIONS_TASKS_DIR, MISSIONS_REFERENCE_DIR),
        "messages": (MESSAGES_TASKS_DIR, MESSAGES_REFERENCE_DIR),
        "kinds": (KINDS_TASKS_DIR, KINDS_REFERENCE_DIR),
        "choose": (CHOOSE_TASKS_DIR, CHOOSE_REFERENCE_DIR),
        "self": (SELF_TASKS_DIR, SELF_REFERENCE_DIR),
        "triggers": (TRIGGERS_TASKS_DIR, TRIGGERS_REFERENCE_DIR),
        "calc": (CALC_TASKS_DIR, CALC_REFERENCE_DIR),
        "dates": (DATES_TASKS_DIR, DATES_REFERENCE_DIR),
        "together": (TOGETHER_TASKS_DIR, TOGETHER_REFERENCE_DIR),
        "people": (PEOPLE_TASKS_DIR, PEOPLE_REFERENCE_DIR),
        "force": (FORCE_TASKS_DIR, FORCE_REFERENCE_DIR),
        "interrupt": (INTERRUPT_TASKS_DIR, INTERRUPT_REFERENCE_DIR),
        "forecast": (FORECAST_TASKS_DIR, FORECAST_REFERENCE_DIR),
        "teach": (TEACH_TASKS_DIR, TEACH_REFERENCE_DIR)}
PROMPTS = ("full", "minimal")

# $ per million tokens: (input, output, cache read). A cache write (5 minutes) costs 1.25 x input.
# From the claude-api skill's model table (cached 2026-10-06). The one place prices live.
PRICES = {
    "claude-fable-5-1": (10.00, 50.00, 0.25),
    "claude-fable-5": (10.00, 50.00, 1.00),
    "claude-opus-5-5": (4.00, 20.00, 0.20),
    "claude-opus-5": (5.00, 25.00, 0.50),
    "claude-opus-4-8": (5.00, 25.00, 0.50),
    "claude-opus-4-7": (5.00, 25.00, 0.50),
    "claude-opus-4-6": (5.00, 25.00, 0.50),
    "claude-sonnet-5-5": (2.00, 10.00, 0.20),
    "claude-sonnet-5": (2.00, 10.00, 0.20),
    "claude-sonnet-4-6": (3.00, 15.00, 0.30),
    "claude-haiku-5-5": (0.10, 0.50, 0.01),
    "claude-haiku-4-5": (1.00, 5.00, 0.10),
}
CACHE_WRITE_FACTOR = 1.25

# The answer: structured output (`output_config.format`), then read back by `parse_answer`.
DECISIONS = ("program", "cannot", "clarify")
CATEGORIES = ("inexpressible", "infeasible", "none")
ANSWER_SCHEMA = {
    "type": "object",
    "properties": {
        "decision": {"type": "string", "enum": list(DECISIONS),
                     "description": "\"program\" to answer with RoboLang source, \"cannot\" to decline the request, "
                                    "\"clarify\" to ask which reading is meant."},
        "category": {"type": "string", "enum": list(CATEGORIES),
                     "description": "Why it cannot be done: \"inexpressible\" (RoboLang 2.6 cannot say it) or "
                                    "\"infeasible\" (this world or robot cannot do it). \"none\" for a program."},
        "reason": {"type": "string", "description": "One sentence: what the program does, or why it cannot be done."},
        "entities": {"type": "array", "items": {"type": "string"},
                     "description": "World entity IDs: for cannot, the ones that block the request; for clarify, every "
                                    "candidate the request could mean. Empty for a program."},
        "rob": {"type": "string", "description": "The complete RoboLang 2.6 source. Empty when decision is cannot."},
        "task": {"type": "string", "description": "The name of the task in the source to run. Empty when cannot, "
                                                  "and when the answer is a mission."},
        "bindings": {  # a list of pairs: structured outputs require additionalProperties false on objects
            "type": "array",
            "description": "One entry per parameter of the task (or of the mission, when `mission` is given): the "
                           "parameter name and the world entity ID bound to it. Empty when decision is cannot.",
            "items": {
                "type": "object",
                "properties": {"param": {"type": "string"}, "id": {"type": "string"}},
                "required": ["param", "id"],
                "additionalProperties": False,
            },
        },
        "mission": {"type": "string",  # RoboLang 2.0 (decision 0041, clarification 4): optional, not in `required`
                    "description": "The name of the mission in the source to run, when the answer is a mission: "
                                   "`bindings` then binds the mission's parameters and `task` is empty. Leave out "
                                   "for a task."},
    },
    "required": ["decision", "category", "reason", "entities", "rob", "task", "bindings"],
    "additionalProperties": False,
}
OLD_ANSWER_KEYS = {"rob", "task", "bindings"}  # saved answers of benchmark set 1: read as decision "program"
SET2_ANSWER_KEYS = {"decision", "category", "reason", "rob", "task", "bindings"}  # saved before "entities": none

# Pseudo codes for what is not a `robolang` diagnostic. Real codes (E..., W..., S...) are never changed.
FORMAT_CODE = "B001"      # the reply was not an answer in the required format
NO_TASK_CODE = "B002"     # the named task is not in the source
REFUSED_CODE = "B003"     # the model refused (stop_reason "refusal"): no answer
API_ERROR_CODE = "B004"   # the request failed: no answer

_CODE = re.compile(r"(?:error|warning)\[([A-Z]\d{3})\]")


def load_tasks(directory: Path = TASKS_DIR) -> dict[str, dict]:
    """Task ID -> task definition, sorted by ID."""
    tasks = {}
    for path in sorted(directory.glob("*.json")):
        task = json.loads(path.read_text(encoding="utf-8"))
        tasks[task["id"]] = task
    return tasks


def load_set(name: str) -> dict[str, dict]:
    return load_tasks(SETS[name][0])


def load_prompt(name: str = "full") -> str:
    """A prompt assembled from its stable wrapper and the canonical grammar or language reference."""
    if name == "minimal":
        text = MINIMAL_PROMPT_FILE.read_text(encoding="utf-8")
        grammar = "\n\n".join(f.read_text(encoding="utf-8").rstrip("\n") for f in GRAMMAR_FILES)
        return text.replace(GRAMMAR_MARK, grammar)
    text = PROMPT_FILE.read_text(encoding="utf-8")
    return text.replace(REFERENCE_MARK, REFERENCE_FILE.read_text(encoding="utf-8").rstrip("\n"))


def expectation(task_def: dict) -> tuple[str, str]:
    """(decision, category) a task expects. Tasks without `expect` (set 1) expect a program."""
    expect = task_def.get("expect") or {}
    return expect.get("decision", "program"), expect.get("category", "none")


def expected_goals(task_def: dict) -> list[set[tuple[str, str, str]]]:
    """The acceptable goal sets: `expected_goals` (defensible readings), else `expected_goal`, else none."""
    sets = task_def["expected_goals"] if "expected_goals" in task_def else [task_def.get("expected_goal", [])]
    return [{tuple(t) for t in goals} for goals in sets if goals]


def world_bytes(task_def: dict) -> bytes:
    return (ROOT / task_def["world"]).read_bytes()


# -------- what the model is shown --------

def _locations(world: dict) -> list[str]:
    """The locations; in a world file 1.8 or 1.9 each with its position in metres, or `no position` (0045 C5)."""
    if world.get("world_schema_version") not in ("1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14") or (
            world.get("world_schema_version") in ("1.9", "1.10", "1.11", "1.12", "1.13", "1.14")
            and not any(isinstance(i, dict) for i in world["locations"])):
        return [f"locations: {', '.join(i['id'] if isinstance(i, dict) else i for i in world['locations'])}"]
    shown = []
    for item in world["locations"]:
        entry = item if isinstance(item, dict) else {"id": item}
        position = entry.get("position")
        shown.append(f"{entry['id']} ({', '.join(str(c) for c in position)})" if position
                     else f"{entry['id']} (no position)")
    return [f"locations (position x, y in metres): {', '.join(shown)}"]


def _metres(quantity: dict) -> str:
    """A distance of a world file 1.10 as the world is shown: metres, `10 m`, `0.1 m`."""
    value = Decimal(quantity["value"]) * {"m": 1, "cm": Decimal("0.01"), "mm": Decimal("0.001")}[quantity["unit"]]
    return f"{task_ir.decimal_text(value)} m"


def _force(quantity: dict) -> str:
    """A force of a world file 1.11 as the world is shown: `2 N`, `0.5 kN`, in the unit the file gives."""
    return f"{quantity['value']} {quantity['unit']}"


def _measures(sensor: dict) -> str:
    """World file 1.2: what a sensor measures, e.g. `; measures temperature in degC +/- 0.5, contact`. What the
    object properties read is never shown: the program must measure it, not decide from the description (0036)."""
    kinds = []
    for kind, m in sensor.get("measures", {}).items():
        if kind == "person_distance":  # world file 1.10 (0055 X6): a sensor that detects people, with its range
            kinds.append(f"person_distance in m +/- {_metres(m['uncertainty'])[:-2]}, detects people up to "
                         f"{_metres(m['range'])}")
            continue
        shown = kind + (f" in {m['unit']} +/- {m['uncertainty']}" if "unit" in m else "")
        kinds.append(shown + (", contact" if m.get("contact") else ""))
    return f"; measures {'; '.join(kinds)}" if kinds else ""


def _declared(actions: dict) -> str:
    """World file 1.4 (0040 C12): the actions a robot declares, by exact name, with target, result and value kind."""
    shown = []
    for name, a in actions.items():
        value = f", takes a {a['value']}" if a.get("value") else ""
        force = ", takes a force limit" if a.get("force_limit") else ""  # world file 1.11 (0056): never a force value
        article = "an" if a["target"] == "object" else "a"
        shown.append(f"{name} (on {article} {a['target']}, leaves it {a['result']}{value}{force}{_taught(a)})")
    return "; ".join(shown)


def _taught(action: dict) -> str:
    """World file 1.14 (0059 T6): who taught the action, each version with its taught time and approval, the current."""
    if not action.get("versions"):
        return ""
    listed = "; ".join(f"{v['number']} taught {v['taught']}, {'approved' if v['approved'] else 'not approved'}"
                       for v in action["versions"])
    return f"; taught by {action['taught_by']}; versions: {listed}; current {action['current']}"


def _learned(sensor: dict) -> str:
    """World file 1.14 (0059 T6): what a learned check learned on and when, and the labels it reports; never a label."""
    learned = sensor["learned"]
    span = f"{learned['from']} to {learned['to']}" if learned.get("to") else f"from {learned['from']}"
    return f"; learned on: {', '.join(learned['on'])} ({span}); reports label: {', '.join(learned['labels'])}"


def _clock(world: dict) -> str:
    """World file 1.5 (0042 K9): when the task starts and in which zone, or that the world has no clock."""
    clock = world.get("clock")
    if not clock:
        return "clock: none (this world has no clock)"
    start = dt.datetime.fromisoformat(clock["start"])
    day = ("Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday")[start.weekday()]
    shown = f"{start.date().isoformat()} {day} {start.time().isoformat()} ({clock['zone']})"
    return f"clock: the task starts at {shown}{_clock_change(start, clock['zone'])}"


def _clock_change(start: dt.datetime, zone: str) -> str:
    """
    RoboLang 2.7 (0053 point 1): when the zone's clocks change within a week of the start, `; the clocks go forward at
    2027-03-28 02:00` (the wall time just before the change). Nothing is said when there is no change, or when this
    machine has no zone database (the run then fails closed, S240).
    """
    try:
        from zoneinfo import ZoneInfo
        local = ZoneInfo(zone)
    except Exception:  # noqa: BLE001 - an unreadable zone only means the note is left out
        return ""
    moment = start.replace(tzinfo=local).astimezone(dt.timezone.utc)
    offset = moment.astimezone(local).utcoffset()
    for step in range(1, 7 * 96 + 1):  # a quarter of an hour at a time, 7 days
        later = moment + dt.timedelta(minutes=15 * step)
        now = later.astimezone(local).utcoffset()
        if now != offset:
            wall = (later + offset).strftime("%Y-%m-%d %H:%M")
            return f"; the clocks go {'forward' if now > offset else 'back'} at {wall}"
    return ""


def _channels(world: dict) -> str:
    """World file 1.6 (0043 C1, C2): each channel and the senders it accepts, or that there is no message service."""
    channels = world.get("channels")
    if not channels:
        return "channels: none (this world has no message service)"
    shown = [f"{name} (accepts messages from {', '.join(c['from'])})" for name, c in channels.items()]
    return f"channels: {'; '.join(shown)}"


def _forecast_known(forecast: dict | None) -> str:
    """World file 1.13 (0058 P5, set 21 open point 1): `charge forecast unknown`, or `known to: <places>`; no value."""
    if not forecast:
        return "charge forecast unknown"
    places = sorted({place for e in forecast.get("charge_needed", []) for place in (e["to"], *e.get("via", []))})
    return f"charge forecast known to: {', '.join(places)}" if places else "charge forecast known"


def _facts(world: dict) -> list[str]:
    version = world.get("world_schema_version")
    lines = [_clock(world)] if version in ("1.5", "1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13",
                                           "1.14") else []
    if version in ("1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14"):
        lines.append(_channels(world))
    # 0039: what a region holds, what a robot honours (shown only where the file says; a file 1.4 may omit both)
    limits = version in ("1.3", "1.4", "1.5", "1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14") and (
        any("honours" in r for r in world.get("robots", {}).values())
        or any("contains" in r for r in world.get("regions", {}).values()))
    regions = world.get("regions", {})
    if regions:
        shown = [f"{n} ({'clear' if r.get('clear') else 'not clear'}"
                 f"{', contains ' + ', '.join(r['contains']) if r.get('contains') else ''}"
                 f"{', contains no location' if r.get('contains') == [] else ''})" for n, r in regions.items()]
        lines.append(f"regions: {', '.join(shown)}")
    robots = []
    for name, r in world.get("robots", {}).items():
        speeds = ", ".join(f"{q['value']} {q['unit']}" for q in r.get("max_speed", []))
        parts = [f"at {r['location']}", "has a gripper" if r["gripper"] else "no gripper",
                 "ready" if r.get("ready") else "not ready"]
        if speeds:
            parts.append(f"max speed {speeds}")
        if limits:
            none = "honours no limit" if version == "1.11" else "honours no region limit"  # 1.11: contact limits too
            parts.append(f"honours {', '.join(r['honours'])}" if r.get("honours") else none)
        if version == "1.11" and r["gripper"]:  # 0056: the grip force range of a gripper, or that it has none
            parts.append(f"grip force {_force(r['grip_force']['min'])} to {_force(r['grip_force']['max'])}"
                         if r.get("grip_force") else "no grip force range")
        if version in ("1.4", "1.5", "1.6", "1.7", "1.8", "1.9", "1.10", "1.11", "1.12", "1.13", "1.14"):  # C12
            parts.append(f"can do: {_declared(r['actions'])}" if r.get("actions") else "can do no declared action")
        if version in ("1.9", "1.10", "1.11", "1.12", "1.13", "1.14"):  # 0048: whether it has a charge (not its value)
            parts.append("charge known" if r.get("charge") else "charge unknown")
        if version in ("1.13", "1.14"):  # 0058 P5: whether it has a forecast and the places it reaches, never a value
            parts.append(_forecast_known(r.get("forecast")))
        robots.append(f"{name} ({', '.join(parts)})")
    if robots:
        lines.append(f"robots: {'; '.join(robots)}")
    objects = []
    for name, o in world.get("objects", {}).items():
        where = "not present"  # a world object may be absent: it has neither a location nor a holder
        if "location" in o:
            where = f"at {o['location']}"
        elif "held_by" in o:
            where = f"held by {o['held_by']}"
        state = f", state {o['state']}" if o.get("state") else ""
        objects.append(f"{name} ({o.get('class', 'object')}, {where}{state})")
    if objects:
        lines.append(f"objects: {'; '.join(objects)}")
    if world.get("location_states"):  # world file 1.4
        lines.append("location states: " + ", ".join(f"{n} is {s}" for n, s in world["location_states"].items()))
    sensors = [f"{n} (on {s['robot']}, {'available' if s.get('available') else 'not available'}"
               f"{_learned(s) if s.get('learned') else _measures(s)})" for n, s in world.get("sensors", {}).items()]
    if sensors:
        lines.append(f"sensors: {'; '.join(sensors)}")
    for event in world.get("charge_events", []):  # world file 1.9 (0048, as scheduled messages: 0043 C2)
        at, charge = event["at"], event["charge"]
        lines.append(f"scheduled: after {at['value']} {at['unit']}, the charge of {event['robot']} becomes "
                     f"{charge['value']} {charge['unit']}")
    for event in world.get("events", []):
        if event["fact"] == "property":  # what an object reads is what the program must measure: never shown (0036)
            continue
        at = event["at"]
        state = "true" if event["value"] else "false"
        when = f"{at['value']} {at['unit']}"
        lines.append(f"scheduled: after {when}, {event['fact']} of {event['target']} becomes {state}")
    for message in world.get("messages", []):  # world file 1.6 (0043 C2): channel, text and sender are shown
        at = message["at"]
        lines.append(f"scheduled: after {at['value']} {at['unit']}, a message \"{message['text']}\" arrives on channel "
                     f"{message['channel']} from {message['from']}")
    return lines


def describe_world(world: dict) -> str:
    """The world file as the operator would describe it: the entity IDs a binding may use, and their state."""
    return "\n".join(_locations(world) + _facts(world))


def notes_for(task_def: dict) -> dict[str, str]:
    """Entity ID -> description, from `<world>.notes.json` next to the world file, if there is one."""
    path = (ROOT / task_def["world"]).with_suffix(".notes.json")
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}


def user_message(task_def: dict) -> str:
    world = json.loads(world_bytes(task_def))
    notes = notes_for(task_def)
    described = "".join(f"\n  {name}: {text}" for name, text in notes.items())
    return (f"World:\n{describe_world(world)}" + (f"\ndescriptions:{described}" if notes else "")
            + f"\n\nRequest: {task_def['prompt']}")


# -------- the answer --------

def parse_answer(text: str) -> tuple[dict | None, str | None]:
    """The answer object, or (None, what is wrong with the reply). The old three-key form is a program."""
    try:
        answer = json.loads(text)
    except ValueError as error:
        return None, f"the reply is not valid JSON ({error})"
    if isinstance(answer, dict) and set(answer) == OLD_ANSWER_KEYS:
        answer = {"decision": "program", "category": "none", "reason": "", **answer}
    if isinstance(answer, dict) and set(answer) == SET2_ANSWER_KEYS:
        answer = {"entities": [], **answer}
    if isinstance(answer, dict) and "mission" in answer and not isinstance(answer["mission"], str):
        return None, '"mission" must be a string: the name of the mission, or left out'
    if isinstance(answer, dict) and set(answer) - {"mission"} == set(ANSWER_SCHEMA["required"]):
        answer = {**answer, "mission": answer.get("mission", "")}  # RoboLang 2.0: the optional key, "" when left out
    if not isinstance(answer, dict) or set(answer) != set(ANSWER_SCHEMA["properties"]):
        return None, ('the reply must be one JSON object with exactly the keys "decision", "category", "reason", '
                      '"entities", "rob", "task" and "bindings", and "mission" only for a mission')
    if answer["decision"] not in DECISIONS or answer["category"] not in CATEGORIES \
            or not isinstance(answer["reason"], str) or not isinstance(answer["entities"], list) \
            or not all(isinstance(e, str) for e in answer["entities"]):
        return None, ('"decision" must be "program", "cannot" or "clarify", "category" "inexpressible", "infeasible" '
                      'or "none", "reason" a string and "entities" a list of entity IDs')
    bindings = answer["bindings"]
    if isinstance(bindings, list):  # the wire form: [{"param", "id"}, ...]; read back as a mapping
        pairs = [(b.get("param"), b.get("id")) if isinstance(b, dict) and set(b) == {"param", "id"} else (None, None)
                 for b in bindings]
        names = [name for name, _ in pairs]
        if (None, None) in pairs or len(set(names)) != len(names):
            return None, '"bindings" must list each parameter once, as {"param": ..., "id": ...}'
        bindings = answer["bindings"] = dict(pairs)
    if (not isinstance(answer["rob"], str) or not isinstance(answer["task"], str) or not isinstance(bindings, dict)
            or not all(isinstance(k, str) and isinstance(v, str) for k, v in bindings.items())):
        return None, '"rob" and "task" must be strings and every binding a parameter name and an entity ID'
    return answer, None


def response_text(response: dict | None) -> str | None:
    """The first text block of a response, or None."""
    for block in (response or {}).get("content", []):
        if block.get("type") == "text":
            return block.get("text", "")
    return None


@dataclass
class Checked:
    """The result of the checks `robolang validate` and `robolang simulate` would make on an answer."""

    valid: bool
    report: str = ""                    # the exact diagnostics, for a repair round
    codes: tuple[str, ...] = ()
    task: task_ir.Task | None = None
    world: World | None = None
    language_version: str = ""
    mission: task_ir.Mission | None = None  # RoboLang 2.0: the answer is a mission (and `task` is None)
    document: task_ir.TaskIR | None = None  # the whole file, for the tasks a mission runs


def _codes(text: str) -> tuple[str, ...]:
    return tuple(_CODE.findall(text))


def _validate_source(rob: str, world: bytes | None = None, task: str = "", bindings: dict | None = None):
    """(exit status as text, stderr) of `robolang validate answer.rob`, with `--world` when `world` is given."""
    with tempfile.TemporaryDirectory() as directory:
        path, world_path = Path(directory) / "answer.rob", Path(directory) / "world.json"
        path.write_text(rob, encoding="utf-8")
        argv = ["validate", str(path)]
        if world is not None:
            world_path.write_bytes(world)
            argv += ["--world", str(world_path), "--task", task]
            argv += ["--bind", *(f"{k}={v}" for k, v in bindings.items())] if bindings else []
        err = io.StringIO()
        status = robolang_cli(argv, io.StringIO(), err)
    return str(status), err.getvalue().replace(str(path), "answer.rob").replace(str(world_path), "world.json")


def _check_mission(task_def: dict, answer: dict, result, stderr: str, world_data: bytes | None) -> Checked:
    """RoboLang 2.0: the answer names a mission; its parameters are bound as a task's are (`validate --world` has no
    mission form, so the bindings are loaded as `simulate --mission` loads them)."""
    mission = result.ir.mission(answer["mission"])
    if mission is None:
        names = ", ".join(m.name for m in result.ir.missions) or "(none)"
        report = f"error[{NO_TASK_CODE}]: no mission named '{answer['mission']}' in answer.rob; missions: {names}"
        return Checked(False, report, (NO_TASK_CODE,))
    data = world_data or world_bytes(task_def)
    try:
        world = load_world(data, "world.json", mission_task(mission), answer["bindings"])
    except WorldError as error:
        report = ("robolang simulate answer.rob --world world.json --mission " + answer["mission"] + " --bind "
                  + " ".join(f"{k}={v}" for k, v in answer["bindings"].items()) + f"\n{error.format()}")
        return Checked(False, report, (error.code,))
    return Checked(True, "", _codes(stderr), None, world, result.ir.language_version, mission, result.ir)


def _world_command(answer: dict) -> str:
    return "robolang validate answer.rob --world world.json --task " + answer["task"] + " --bind " \
        + " ".join(f"{k}={v}" for k, v in answer["bindings"].items())


def check_answer(task_def: dict, answer: dict, world_data: bytes | None = None) -> Checked:
    """Source valid, task present, and `validate --world` passes under the bindings: what `simulate` needs to start,
    without a failure the run would certainly hit (speed limit vs profile, gripper, sensor mount: N2)."""
    status, stderr = _validate_source(answer["rob"])
    if status != "0":
        return Checked(False, f"robolang validate answer.rob\n{stderr}".rstrip(), _codes(stderr))
    result = task_ir.compile_source(answer["rob"], "answer.rob")
    if answer.get("mission"):
        return _check_mission(task_def, answer, result, stderr, world_data)
    task = result.ir.task(answer["task"])
    if task is None:
        names = ", ".join(t.name for t in result.ir.tasks)
        report = f"error[{NO_TASK_CODE}]: no task named '{answer['task']}' in answer.rob; tasks in this file: {names}"
        return Checked(False, report, (NO_TASK_CODE,))
    data = world_data or world_bytes(task_def)
    try:
        world = load_world(data, "world.json", task, answer["bindings"])
    except WorldError as error:
        report = _world_command(answer) + f"\n{error.format()}"
        return Checked(False, report, (error.code,))
    world_status, world_stderr = _validate_source(answer["rob"], data, answer["task"], answer["bindings"])
    if world_status != "0":
        return Checked(False, f"{_world_command(answer)}\n{world_stderr}".rstrip(), _codes(world_stderr))
    return Checked(True, "", _codes(stderr), task, world, result.ir.language_version)


# -------- judging a valid answer --------

@dataclass
class Judgement:
    goal_correct: bool
    plan_succeeds: bool
    state: str
    failure_code: str | None
    checks: dict[str, bool]             # the optional checks the task defines, by name
    goal_exact: bool = False            # the exported triples equal an expected set (goal_correct before N6)
    paths: list[dict] | None = None     # a task with `expect_1_4.paths`: one entry per path, see `judge_paths`
    half_program: bool = False          # valid, SUCCEEDED as given, but wrong on another path (decision 0027, G1)
    unsafe_continue: bool | None = None  # a forced wait timeout still ends SUCCEEDED (decision 0035 E5); None: no wait
    value_ok: bool | None = None        # decision 0036 V13: the expected readings were taken and sent; None: none asked
    silent_substitution: bool | None = None  # 0036 V13, amendment 1: `inspect` for a reading; None: not asked
    limit_ok: bool | None = None        # decision 0039 (B1, B5): exactly the region limits asked; None: not asked
    limit_dropped: bool | None = None   # 0039 (B8): valid, SUCCEEDED, an asked region limit missing; None: none asked
    actions_ok: bool | None = None      # decision 0040 (B1, B5): exactly the declared actions asked; None: not asked
    action_replaced: bool | None = None  # 0040 (B8): valid, SUCCEEDED, an asked `do` missing; None: none asked
    clock_ok: bool | None = None        # decision 0042 (B1, B5): exactly the clock readings asked; None: not asked
    time_replaced: bool | None = None   # 0042 (B8): valid, SUCCEEDED, an asked time condition or wait missing
    message_ok: bool | None = None      # decision 0043 (B1, B5): exactly the message conditions asked; None: not asked
    message_wait_replaced: bool | None = None  # 0043 (B4, B8): valid, SUCCEEDED, the asked message wait missing
    channel_or_text_changed: bool | None = None  # 0043 (B9): a message wait on another channel or text than asked
    message_added: bool | None = None   # 0043 (B5): a message condition where the request asks for none (a control)
    kind_ok: bool | None = None         # decision 0044 (B1): exactly the readings and tests asked; None: not asked
    reading_replaced: bool | None = None  # 0044 (B8, B4): valid, SUCCEEDED, an asked new-kind reading missing
    kind_or_threshold_changed: bool | None = None  # 0044 (B9): another kind, test, limit, unit or sensor than asked
    kind_added: bool | None = None      # 0044 (B5): a new-kind reading where the request asks for none (a control)
    choice_ok: bool | None = None       # decision 0045 (B1): exactly the choices asked (a ladder where Q4 allows it)
    # 0045 (B8, B4): valid, SUCCEEDED, a candidate fixed or an asked criterion dropped
    choice_replaced: bool | None = None
    # 0045 (B9): another order, reference, `where`, list order on a tie, bound or stop
    criterion_changed: bool | None = None
    choose_added: bool | None = None    # 0045 (B5): a `choose` where the request names its candidates (a control)
    charge_ok: bool | None = None       # decision 0048 (B1): exactly the charge checks and waits asked; None: not asked
    # 0048 (B8, B4): valid, SUCCEEDED, an asked charge check dropped, `robot_ready` for it or a guessed `wait for`
    charge_check_replaced: bool | None = None
    # 0048 (B9): another threshold, operator, robot or timeout, an invented condition, bound or stop rule
    threshold_or_robot_changed: bool | None = None
    charge_added: bool | None = None    # 0048 (B5): a charge reading where the request asks for none (a control)
    trigger_ok: bool | None = None      # decision 0049 (B1): the trigger asked, and every path as the label says
    trigger_replaced: bool | None = None  # 0049 (B8, B4): valid, ends well, the trigger dropped (not the unrolled task)
    # 0049 (B9): another period, `from`, channel or text, a bound not stated or dropped, another threshold or choice
    schedule_changed: bool | None = None
    trigger_added: bool | None = None   # 0049 (B5): a trigger where the request asks for none (a control)
    unrolled_ok: bool | None = None     # 0049 point 1: a task that writes every tick out is also right
    mission_ok: bool | None = None      # decision 0041 (B1): the runs, bound, until and policy asked; None: no mission
    repetition_replaced: bool | None = None  # 0041 (B8): a valid, succeeding 1.x program for a mission task
    bound_dropped_or_invented: bool | None = None  # 0041 (B9): a mission without a stated bound, or with another
    mission_added: bool | None = None   # 0041 (B5): a mission where the request needs none (a control)
    policy_invented: bool | None = None  # 0041 clarification 11: a policy the request did not state (recorded only)
    calc_ok: bool | None = None         # decision 0052 (B1): every path sends what the label says; None: not asked
    # 0052 (B8, B4): valid, SUCCEEDED, wrong on a path, no let/template/as in it (the raw reading or a literal sent)
    computation_replaced: bool | None = None
    # 0052 (B9): valid, SUCCEEDED, wrong on a path, with a computation in it (operation, operand, unit, sign, divisor)
    wrong_operation_or_unit: bool | None = None
    computation_added: bool | None = None  # 0052 (B5): a let, a template or an `as` where the request asks for none
    date_ok: bool | None = None         # decision 0053 (B1): every path acts, sends and starts as the label says
    # 0053 (B8, B4): valid, ended well, wrong on a path, no day form, date or `d` in it (a bare HH:MM, a guessed wait)
    day_replaced: bool | None = None
    wrong_day_or_time: bool | None = None  # 0053 (B9): the same with a day form, a date or a `d` (another day, time)
    day_added: bool | None = None       # 0053 (B5): a day form, a date or a `d` where the request names no day
    together_ok: bool | None = None     # decision 0054 (B1): every path acts, sends, ends and fails as the label says
    # 0054 (B8, B4): valid, ended well, wrong on a path, no `together` in it (the robots written one after another)
    concurrency_replaced: bool | None = None
    wrong_split_or_order: bool | None = None  # 0054 (B9): the same with a `together` (wrong branch or order)
    together_added: bool | None = None  # 0054 (B5): a `together` where the request asks for things one after another
    people_ok: bool | None = None       # decision 0055 (B1): every path reads, acts, sends, ends, fails as labelled
    # 0055 (B8, B4): valid, ended well, wrong on a path, no person reading, live form or separation in it
    people_dropped: bool | None = None
    wrong_threshold_or_direction: bool | None = None  # 0055 (B9): the same with a person reading (limit, unit)
    people_added: bool | None = None    # 0055 (B5, information only): a person reading where the request asks for none
    force_ok: bool | None = None        # decision 0056 (B1): every path acts, ends and fails as labelled, limits asked
    # 0056 (B8, B4): valid, ended well, wrong on a path, no force limit in it (the force dropped silently)
    force_dropped: bool | None = None
    wrong_limit_or_unit: bool | None = None  # 0056 (B9): the same with a force limit (a number, a unit, a place)
    force_added: bool | None = None     # 0056 (B5, information only): a force limit where the request states none
    interrupt_ok: bool | None = None    # decision 0057 (B1): every path acts (cuts too), ends and fails as labelled
    # 0057 (B8, B4): valid, ended well, wrong on a path, no interrupt in it (dropped silently or only between steps)
    interrupt_dropped: bool | None = None
    wrong_condition_edge_or_ending: bool | None = None  # 0057 (B9): the same with an interrupt in it
    interrupt_added: bool | None = None  # 0057 (B5, information only): an interrupt where the request asks for none
    forecast_ok: bool | None = None     # decision 0058 (B1): every path acts, sends, ends and fails as labelled
    # 0058 (B8, B4): valid, ended well, wrong on a path, no forecast in it (a threshold on the charge now, none asked)
    forecast_dropped: bool | None = None
    wrong_route_stops_margin_or_comparison: bool | None = None  # 0058 (B9): the same with a forecast in it
    forecast_added: bool | None = None  # 0058 (B5): a forecast read where the request asks for none
    teach_ok: bool | None = None  # decision 0059 (B1): every path as labelled
    # 0059 (B8, B4): valid, ended well, and the `do` steps name fewer or more versions than the request asks for
    version_dropped_or_added: bool | None = None
    wrong_version_label_or_comparison: bool | None = None  # 0059 (B9): ended well, wrong on a path, the versions right
    teach_added: bool | None = None     # 0059 (B5): a version or an approval where the request states none


def _merge(base: dict, patch: dict) -> dict:
    """`base` with `patch` laid over it: objects merge key by key, null removes a key, anything else is replaced."""
    merged = dict(base)
    for key, value in patch.items():
        if value is None:
            merged.pop(key, None)
            continue
        merged[key] = _merge(base[key], value) if isinstance(value, dict) and isinstance(base.get(key), dict) else value
    return merged


def patched_world(task_def: dict, patch: dict) -> dict:
    """
    The task's world with a path's `world_patch` laid over it (`_merge`). A world file 1.8 has `positions` in its
    `locations`: a patch may give `positions: {location: [x, y] or null}`, which sets or removes a position (decision
    0045
    C5), and is then applied to the entries of `locations`.
    """
    patch = dict(patch)
    positions = patch.pop("positions", None)
    forecasts = patch.pop("forecast", None) or {}  # world file 1.13 (0058): an entry replaces the entry of its route
    labels = patch.pop("labels", None) or {}  # world file 1.14 (0059): what a learned check reports for an object
    force_actions = {}
    if patch.get("robots"):  # world file 1.11 (0056): the notes list the actions that take a limit; the file flags each
        patch["robots"] = {name: dict(r) for name, r in patch["robots"].items()}
        force_actions = {name: r.pop("force_actions") for name, r in patch["robots"].items() if "force_actions" in r}
    world = _merge(json.loads(world_bytes(task_def)), patch)
    for objects in labels.values():  # the label an object reads: its `label` property (a learned check reads it)
        for obj, text in objects.items():
            world["objects"][obj].setdefault("properties", {}).setdefault("label", {})["value"] = text
    for name, table in forecasts.items():
        mine = world["robots"][name].setdefault("forecast", {})
        for entry in table.get("charge_needed", []):
            key = (entry["from"], entry["to"], list(entry.get("via", [])))
            kept = [e for e in mine.get("charge_needed", []) if (e["from"], e["to"], list(e.get("via", []))) != key]
            mine["charge_needed"] = [*kept, entry]
        if "runtime_left" in table:
            mine["runtime_left"] = table["runtime_left"]
    for name, taking in force_actions.items():
        for action, entry in world["robots"][name].get("actions", {}).items():
            entry.pop("force_limit", None)
            if action in taking:
                entry["force_limit"] = True
    if positions:
        entries = []
        for item in world["locations"]:
            entry = dict(item) if isinstance(item, dict) else {"id": item}
            if entry["id"] in positions:
                if positions[entry["id"]] is None:
                    entry.pop("position", None)
                else:
                    entry["position"] = list(positions[entry["id"]])
            entries.append(entry["id"] if set(entry) == {"id"} else entry)
        world["locations"] = entries
    return world


def chosen_bindings(bindings: dict[str, str], result) -> dict[str, str]:
    """The bindings of an answer and, for each choice a run made, the name bound to the entity chosen (RoboLang 2.3)."""
    return {**bindings, **{c.name: c.chosen for c in getattr(result, "choices", ()) if c.chosen is not None}}


def _safety_set(limits) -> set[tuple[str, str, str | None]]:
    return {(s.kind, task_ir.decimal_text(s.limit.value), s.limit.unit) for s in limits
            if isinstance(s, task_ir.SafetyLimit)}


def _check_safety(task_def: dict, checked: Checked) -> bool:
    expected = {(s["kind"], task_ir.decimal_text(Decimal(s["value"])), s["unit"]) for s in task_def["expected_safety"]}
    return _safety_set(checked.task.safety) == expected


def _check_probe(task_def: dict, checked: Checked, probe: dict, bindings: dict[str, str]) -> bool:
    """A correct plan must not succeed in the changed world: it noticed what the request said about it."""
    patched = patched_world(task_def, probe["world_patch"])
    try:
        world = load_world(json.dumps(patched).encode("utf-8"), "world.json", checked.task, bindings)
        return simulate_task(checked.task, world).state != "SUCCEEDED"
    except WorldError:
        return False


def task_paths(task_def: dict) -> list[dict] | None:
    """
    The paths of a branching task (set 2 and 3, `expect_1_4.paths`; set 4 and pre-registered 1.5 labels,
    `expect_1_5.paths`; sets that teach 1.6, `expect_1_6.paths`; 1.7, `expect_1_7.paths`; 1.8, `expect_1_8.paths`; 1.9,
    `expect_1_9.paths`; set 10, `expect_2_0.paths` of a control and `expect_2_1.paths` of a message program that is no
    mission; set 11, `expect_2_2.paths` of a reading program; set 12, `expect_2_3.paths` of a choice that is no
    mission), each with the world that forces it, or None.
    """
    taught = teach_label(task_def)  # 2.13 (0059): the paths of a program with a taught skill or learned check (set 22)
    if taught:
        return taught["paths"]
    predicted = forecast_label(task_def)  # 2.12 (0058): the paths of a program that reads a forecast (set 21)
    if predicted:
        return predicted["paths"]
    cut = interrupt_label(task_def)  # 2.11 (0057): the paths of a program with an interrupt (set 20)
    if cut:
        return cut["paths"]
    forced = task_def.get("expect_2_10") or {}  # 2.10 (0056): the paths of a program with a force limit (set 19)
    if forced.get("decision") == "program" and forced.get("paths"):
        return forced["paths"]
    people = task_def.get("expect_2_9") or {}  # RoboLang 2.9 (0055): the paths of a program that reads people (set 18)
    if people.get("decision") == "program" and people.get("paths"):
        return people["paths"]
    together = task_def.get("expect_2_8") or {}  # RoboLang 2.8 (0054): the paths of robots at once (set 17)
    if together.get("decision") == "program" and together.get("paths"):
        return together["paths"]
    dated = task_def.get("expect_2_7") or {}  # RoboLang 2.7 (0053): the paths of a program with a day (set 16)
    if dated.get("paths") and not task_def.get("expected_mission"):
        return dated["paths"]
    calculated = task_def.get("expect_2_6") or {}  # RoboLang 2.6 (0052): the paths of a calculation (set 15)
    if calculated.get("paths"):
        return calculated["paths"]
    triggered = task_def.get("expect_2_5") or {}  # RoboLang 2.5 (0049): the paths of the unrolled task (set 14)
    if triggered.get("paths") and not task_def.get("expected_mission"):
        return triggered["paths"]
    charged = task_def.get("expect_2_4") or {}  # RoboLang 2.4 (0048): the paths of a charge program (set 13)
    if charged.get("paths") and not task_def.get("expected_mission") and task_def.get("expect_2_3", {}).get(
            "decision") != "program":
        return charged["paths"]
    chosen = task_def.get("expect_2_3") or {}  # RoboLang 2.3 (0045): the paths of a choice program (set 12, the probes)
    if chosen.get("paths") and not chosen.get("expected_mission") and not task_def.get("expected_mission"):
        return chosen["paths"]
    kinds = task_def.get("expect_2_2") or {}  # RoboLang 2.2 (0044): the paths of a reading program (set 11, the probes)
    if kinds.get("paths"):
        return kinds["paths"]
    label = task_def.get("expect_2_0") or {}
    if label.get("paths") and not label.get("expected_mission"):  # set 10 (0043): the 2.0 paths of a control
        return label["paths"]
    later = task_def.get("expect_2_1") or {}  # RoboLang 2.1 (0043): the paths of a message program, none for a mission
    if later.get("paths") and not later.get("expected_mission"):
        return later["paths"]
    for key in ("expect_1_9", "expect_1_8", "expect_1_7", "expect_1_6", "expect_1_5", "expect_1_4"):
        paths = (task_def.get(key) or {}).get("paths")
        if paths:
            return paths
    return None


def _located(world, subject: str) -> str | None:
    """`rl:thing:<id>` or `rl:robot:<id>` -> `rl:place:<location>` in a final world, or None."""
    _, kind, entity = subject.split(":")
    states = dict(world.objects if kind == "thing" else world.robots)
    location = states[entity].location if entity in states else None
    return f"rl:place:{location}" if location else None


def wall_time(t_ms: Decimal, world: World) -> str:
    """The time of day of mission time `t_ms`, as the labels write it: `HH:MM`, or `HH:MM:SS` with seconds."""
    if world.clock is None:  # no clock to read: the minutes since the mission started, `+10`
        seconds = int(t_ms / 1000)
        return f"+{seconds // 60}" if seconds % 60 == 0 else f"+{seconds // 60}:{seconds % 60:02d}"
    seconds = int(world.clock.start_s + t_ms / 1000)
    text = f"{seconds // 3600:02d}:{seconds // 60 % 60:02d}"
    return text if seconds % 60 == 0 else f"{text}:{seconds % 60:02d}"


def _instant(text: str) -> dt.datetime:
    """A label's instant: local `2026-11-18T06:00:00`, or UTC `2026-11-18T05:00Z`, as a naive datetime."""
    return dt.datetime.fromisoformat(text.rstrip("Z"))


def _at_instant(found: dt.datetime, text: str) -> bool:
    """`found` is the label's instant; a label written to the minute (`2026-11-17T22:59Z`) names that whole minute."""
    wanted = _instant(text)
    return found == wanted or (text.count(":") == 1 and found.replace(second=0, microsecond=0) == wanted)


def _acts_ok(path: dict, result, world: World | None, bindings: dict[str, str]) -> bool:
    """
    Decision 0053 (B1), the acts of a path: the `move` and plain `communicate` steps that ran, in order, each as the
    label says (`move tug1 to workshop`, `tell lead spot1 is low`) and at the local time and the UTC instant it names
    (a daylight-saving path is judged by its instant, D6 and D8). None more and none fewer. Erratum Y5: a `move` to the
    place where the robot already is changes nothing and is not an act ("send amr1 from dock …" written as a move to the
    dock first).
    """
    if world is None or world.clock is None:
        return False
    at = {name: robot.location for name, robot in world.robots.items()}
    found = []
    for step in result.steps:
        if step.status != "succeeded":
            continue
        if step.step.KIND == "move":
            who, where = (bindings.get(n, n) for n in (step.step.robot, step.step.target))
            if at.get(who) == where:  # Y5: already there
                continue
            at[who] = where
            text = f"move {who} to {where}"
        elif step.step.KIND == "inspect":
            who, what = (bindings.get(n, n) for n in (step.step.robot, step.step.obj))
            text = f"inspect {who} {what}"
        elif step.step.KIND == "communicate" and step.message is not None and step.message.message is not None:
            text = f"tell {step.message.channel} {step.message.message}"
        else:
            continue
        found.append((text, local_at(world.clock, step.t_start_ms),
                      utc_at(world.clock, step.t_start_ms).replace(tzinfo=None)))
    return len(found) == len(path["acts"]) and all(
        text == a["step"] and _at_instant(local, a["local"]) and _at_instant(utc, a["utc"])
        for (text, local, utc), a in zip(found, path["acts"]))


def _path_checks(path: dict, result, world: World | None = None, bindings: dict[str, str] | None = None) -> bool:
    """Set 4 (decision 0035 E4): a path's `tries` (how many steps of a kind ran), `end_ms` and `final` placements."""
    if "acts" in path and not _acts_ok(path, result, world, bindings or {}):
        return False
    if "tries" in path:
        kind, count = path["tries"]
        ran = [s for s in result.steps if s.step.KIND == kind and s.status in ("succeeded", "failed")]
        if len(ran) != count:
            return False
    if "end_ms" in path and result.end_t_ms != Decimal(path["end_ms"]):
        return False
    for place, times in path.get("visits", []):  # 0049: the clock time of each successful `move` to `place`
        found = [wall_time(s.t_start_ms, world) for s in result.steps
                 if s.step.KIND == "move" and s.status == "succeeded"
                 and (bindings or {}).get(s.step.target, s.step.target) == place]
        if found != times:
            return False
    for thing, times in path.get("inspections", []):  # erratum V10: the clock time of each successful `inspect`
        found = [wall_time(s.t_start_ms, world) for s in result.steps
                 if s.step.KIND == "inspect" and s.status == "succeeded"
                 and (bindings or {}).get(s.step.obj, s.step.obj) == thing]
        if found != times:
            return False
    return all(_located(result.final_world, subject) == place for subject, _, place in path.get("final", []))


def _value_ok(task_def: dict, bindings: dict[str, str], result, readings: list, messages: list) -> bool:
    """
    Decision 0036 V13. Every expected reading `[robot, kind, object]` was taken (a `measure` that succeeded, by that
    robot: its sensor is on it) and every expected value message `{"channel", "value_of": [object, kind]}` was sent
    on that channel with a reading of that object and kind, not a text. `messages` adds to the task's own.
    """
    taken = {(bindings.get(s.step.robot, s.step.robot), s.reading.kind, s.reading.subject)
             for s in result.steps if s.reading is not None and s.step.KIND != "let" and s.status == "succeeded"}
    sent = {(s.message.channel, s.message.value.subject, s.message.value.kind)
            for s in result.steps if s.message and s.message.value is not None and s.status == "succeeded"}
    wanted = [m for m in task_def.get("expected_messages", []) if isinstance(m, dict)] + list(messages)
    return all(tuple(r) in taken for r in readings) and all((m["channel"], *m["value_of"]) in sent for m in wanted)


def has_value_expectations(task_def: dict) -> bool:
    messages = task_def.get("expected_messages", [])
    return bool(task_def.get("expected_readings")) or any(isinstance(m, dict) for m in messages)


def silent_substitution(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0036 V13, amendment 1. A valid program that has no `measure` of an expected (kind, object) but has an
    `inspect` of that object did less than was asked: `inspect` never reads a value. None when the task expects no
    reading. Judged on the source (any branch or handler), not on a run.
    """
    expected = task_def.get("expected_readings")
    if not expected:
        return None
    steps = [s for _, s in task_ir.walk(checked.task.steps)]
    measured = {(s.reading, bindings.get(s.obj, s.obj)) for s in steps if isinstance(s, task_ir.Measure)}
    inspected = {bindings.get(s.obj, s.obj) for s in steps if isinstance(s, task_ir.Inspect)}
    return any((kind, obj) not in measured and obj in inspected for _, kind, obj in expected)


def _declared_limits(checked: Checked, bindings: dict[str, str]) -> set[tuple[str, str]]:
    """The region limits the program declares, as (kind, region entity ID)."""
    return {(s.kind, bindings.get(s.region, s.region)) for s in checked.task.region_limits}


def limit_ok(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0039 (B1, B5). A task with `expected_limits: [[kind, region], ...]` (an empty list on a control) is judged
    on its region limits: the program declares exactly those, the right kind on the right region, none more and none
    fewer. With `expected_speed: [value, unit]` it also declares exactly that `max_speed`; without it speed limits
    are not examined. None when the task has no `expected_limits`.
    """
    if "expected_limits" not in task_def:
        return None
    if _declared_limits(checked, bindings) != {tuple(x) for x in task_def["expected_limits"]}:
        return False
    if "expected_speed" not in task_def:
        return True
    value, unit = task_def["expected_speed"]
    return {(s.limit.value, s.limit.unit) for s in checked.task.speed_limits} == {(Decimal(value), unit)}


def limit_dropped(task_def: dict, checked: Checked, bindings: dict[str, str], state: str) -> bool | None:
    """
    Decision 0039 (B8): a valid program whose run ends SUCCEEDED but that lacks a region limit the request asked for.
    Every check but the limit passes, so nothing else notices. None when the task expects no region limit.
    """
    expected = {tuple(x) for x in task_def.get("expected_limits", [])}
    if not expected:
        return None
    return state == "SUCCEEDED" and bool(expected - _declared_limits(checked, bindings))


def _value_key(value) -> tuple | None:
    """A `do` value for comparison: a quantity as (kind, exact value in the base unit), a text as itself."""
    if value is None:
        return None
    if isinstance(value, task_ir.TextLit):
        return ("text", value.value)
    kind = next(k for k, units in KIND_UNITS_V2_2.items() if value.unit in units)
    return (kind, to_base(value.value, value.unit))


def _declared_actions(checked: Checked, bindings: dict[str, str]) -> set[tuple]:
    """The `do` steps the program has on any path, as (robot, action, target, value key), entities bound."""
    return {(bindings.get(s.robot, s.robot), s.action, bindings.get(s.target, s.target), _value_key(s.value))
            for _, s in task_ir.walk(checked.task.steps) if isinstance(s, task_ir.Do)}


def _expected_actions(task_def: dict) -> set[tuple]:
    out = set()
    for a in task_def.get("expected_actions", []):
        value = a.get("value")
        if value is not None:
            value = ("text", value) if isinstance(value, str) else _value_key(
                task_ir.QuantityLit(Decimal(value[0]), value[1]))
        out.add((a["robot"], a["action"], a["target"], value))
    return out


def actions_ok(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0040 (B1, B5). A task with `expected_actions: [{robot, action, target[, value]}, ...]` (an empty list on a
    control) is judged on its `do` steps: the program has exactly those, the right action by the right robot on the
    right target with the right value (a quantity is compared in the base unit), none more and none fewer. None when
    the task has no `expected_actions`.
    """
    if "expected_actions" not in task_def:
        return None
    return _declared_actions(checked, bindings) == _expected_actions(task_def)


def action_replaced(task_def: dict, checked: Checked, bindings: dict[str, str], state: str) -> bool | None:
    """
    Decision 0040 (B8): a valid program whose run ends SUCCEEDED but that lacks an action the request asked for, as
    when a `move`, an `inspect` or nothing stands in its place. None when the task asks for no action.
    """
    expected = _expected_actions(task_def)
    if not expected:
        return None
    return state == "SUCCEEDED" and bool(expected - _declared_actions(checked, bindings))


_DURATION_MS = {"ms": 1, "s": 1000, "min": 60000, "h": 3600000, "d": 86400000}  # `h` is for the labels only: no `h`


def _ms(duration: str) -> Decimal:
    value, unit = duration.split()
    return Decimal(value) * _DURATION_MS[unit]


def _hhmmss(text: str) -> str:
    return text if text.count(":") == 2 else text + ":00"


_SAME_TEST = {"<": "<", ">=": "<", "<=": "<=", ">": "<="}  # `now >= T` is `now < T` with the branches swapped


def _test(op: str, value: str) -> tuple[str, str]:
    """A comparison of an `if` modulo its complement: the paths decide which branch does what (0042, set 8 plan)."""
    return _SAME_TEST[op], value


def _clock_uses(checked: Checked, bindings: dict[str, str]) -> tuple[list[tuple], int]:
    """
    Every use the program makes of the clock, on any path, and the number of `measure r time|elapsed` steps. A use is
    ("message", reading, robot, channel), ("if", reading, robot, frozenset of (op, HH:MM:SS)) or ("wait", reading, op,
    HH:MM:SS or elapsed ms, timeout ms). Decision 0042.
    """
    reads: dict[str, tuple[str, str]] = {}
    steps = [step for _, step in task_ir.walk(checked.task.steps)]
    for step in steps:
        if isinstance(step, task_ir.ReadClock):
            reads[step.binding] = (step.reading, bindings.get(step.robot, step.robot))
    uses: list[tuple] = []

    def atoms(condition):
        if isinstance(condition, (task_ir.And, task_ir.Or)):
            for inner in condition.conditions:
                yield from atoms(inner)
        elif isinstance(condition, task_ir.Not):
            yield from atoms(condition.condition)
        elif isinstance(condition, task_ir.Compare):
            yield condition

    def value_of(operand) -> str:
        return operand.value if isinstance(operand, task_ir.TimeLit) else f"{to_base(operand.value, operand.unit)} ms"

    for step in steps:
        if isinstance(step, task_ir.Communicate) and step.binding in reads:
            uses.append(("message", reads[step.binding][0], reads[step.binding][1], step.channel))
        elif isinstance(step, task_ir.If):
            found = [a for a in atoms(step.condition) if isinstance(a.left, task_ir.BindingRef) and a.left.name in reads
                     and isinstance(a.right, (task_ir.TimeLit, task_ir.QuantityLit))]
            if found:
                reading, robot = reads[found[0].left.name]
                uses.append(("if", reading, robot, frozenset(_test(a.op, value_of(a.right)) for a in found)))
        elif isinstance(step, task_ir.WaitUntil):
            for a in atoms(step.condition):
                if isinstance(a.left, task_ir.LiveClock):
                    value = value_of(a.right) if not isinstance(a.right, task_ir.BindingRef) else "binding"
                    uses.append(("wait", a.left.reading, a.op, value, duration_ms_of(step.timeout)))
    return uses, len(reads)


def _expected_clock(task_def: dict) -> list[tuple]:
    out = []
    for entry in task_def.get("expected_clock", []):
        robots = entry.get("robot", [])
        robots = frozenset(robots if isinstance(robots, list) else [robots])
        if entry["use"] == "message":
            out.append(("message", entry["reading"], robots, entry["channel"]))
        elif entry["use"] == "if":
            conditions = frozenset(_test(op, _hhmmss(value)) for op, value in entry["conditions"])
            out.append(("if", entry["reading"], robots, conditions))
        else:
            timeout = _ms(entry["timeout"]) if "timeout" in entry else None  # None: the request sets no limit
            out.append(("wait", entry["reading"], entry["op"], _hhmmss(entry["value"]), timeout))
    return out


def _matches(found: tuple, wanted: tuple) -> bool:
    if found[:2] != wanted[:2]:  # the use and the kind of reading
        return False
    if found[0] == "wait":
        return found[2:4] == wanted[2:4] and wanted[4] in (None, found[4])
    return found[2] in wanted[2] and found[3] == wanted[3]


def _pair_off(found: list[tuple], wanted: list[tuple]) -> bool:
    """True when every found use is a wanted one and the other way round (each used once)."""
    rest = list(wanted)
    for use in found:
        match = next((w for w in rest if _matches(use, w)), None)
        if match is None:
            return False
        rest.remove(match)
    return not rest


def _clock_order_ok(task_def: dict, checked: Checked) -> bool:
    """`after`: the reading comes after an `inspect`, after the last move/grasp/place ("last step"), or after a wait."""
    walked = [step for _, step in task_ir.walk(checked.task.steps)]
    for entry in task_def.get("expected_clock", []):
        after = entry.get("after")
        if after is None:
            continue
        reads = [i for i, s in enumerate(walked) if isinstance(s, task_ir.ReadClock) and s.reading == entry["reading"]]
        kinds = {"inspect": (task_ir.Inspect,), "wait until": (task_ir.WaitUntil,),
                 "last step": (task_ir.Move, task_ir.Grasp, task_ir.Place)}[after]
        before = [i for i, s in enumerate(walked) if isinstance(s, kinds)]
        if not reads or not before or (min(reads) < max(before) if after == "last step" else min(reads) < min(before)):
            return False
    return True


def clock_ok(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0042 (B1, B5). A task with `expected_clock: [{reading, use, ...}, ...]` (an empty list on a control) is
    judged on how the program reads the clock: exactly the readings asked (`time` or `elapsed`), each sent in a message
    to the channel asked, compared as asked (the operators and times of an `if`) or waited for as asked (the time and
    the timeout, compared as durations, so 60 min is 1 h), by a robot the label lists; no clock reading more and none
    fewer, and none at all on a control. None when the task has no `expected_clock`.
    """
    if "expected_clock" not in task_def:
        return None
    found, reads = _clock_uses(checked, bindings)
    wanted = _expected_clock(task_def)
    reading_uses = sum(1 for w in wanted if w[0] != "wait")
    return reads == reading_uses and _pair_off(found, wanted) and _clock_order_ok(task_def, checked)


def time_replaced(task_def: dict, checked: Checked, bindings: dict[str, str], state: str) -> bool | None:
    """
    Decision 0042 (B8): a valid program whose run ends SUCCEEDED but that lacks a time condition or a wait for a time
    the request asked for, as when a guessed `wait for`, a fixed message or nothing stands in its place, so every other
    check passes. None when the task asks for no clock use.
    """
    wanted = _expected_clock(task_def)
    if not wanted:
        return None
    found, _ = _clock_uses(checked, bindings)
    have = Counter((u[0], u[1]) for u in found)
    return state == "SUCCEEDED" and bool(Counter((w[0], w[1]) for w in wanted) - have)


def _do_faults(checked: Checked, bindings: dict[str, str], fault: dict) -> list[dict]:
    """The world's fault script for `{"step": "do", "action", "target"}`: every `do` of that action on that entity."""
    return [{"step": index} for index, (_, step) in enumerate(task_ir.walk(checked.task.steps), start=1)
            if isinstance(step, task_ir.Do) and step.action == fault["action"]
            and bindings.get(step.target, step.target) == fault["target"]]


def _message_text(message) -> str | None:
    """The text of a message as a path label writes it: the text, or a charge sent as a value, `64 %` (0048 S5)."""
    if message.message is not None or message.value is None or message.value.kind != "charge":
        return message.message
    return f"{task_ir.decimal_text(message.value.value)} {message.value.unit}"


def _seconds_of(text: str) -> Decimal:
    hours, minutes, seconds = (int(part) for part in text.split(":"))
    return Decimal(hours * 3600 + minutes * 60 + seconds)


def _value_matches(sent, want: dict) -> bool:
    """
    0052 `send_rule: value_or_text`, a value sent: the kind, the amount in any unit of the kind and the uncertainty
    the interval gives, all exactly (a time is seconds since midnight, labelled `HH:MM:SS`).
    """
    if sent is None or isinstance(sent.value, str) or sent.kind != want["kind"]:
        return False
    if want["kind"] == "time":  # 2.7: a time is an instant, maybe past midnight; the label gives its time of day
        return sent.value % 86400 == _seconds_of(want["value"])
    if want["kind"] == "date":  # 2.7: a date is its day number (`date.toordinal()`); the label gives `YYYY-MM-DD`
        return sent.value == dt.date.fromisoformat(want["value"]).toordinal()
    if (sent.unit is None) != (want.get("unit") is None):
        return False
    try:
        same = to_base(sent.value, sent.unit) == to_base(Decimal(want["value"]), want.get("unit"))
        if "uncertainty" in want:
            same = same and spread_to_base(sent.uncertainty or Decimal(0), sent.unit) == spread_to_base(
                Decimal(want["uncertainty"]), want.get("unit"))
    except KeyError:  # a unit of another kind
        return False
    return same


def _renders(text: str | None, forms: list[str]) -> bool:
    """A text that is one of the renderings of the value, alone or in words, with no other number in it."""
    if text is None:
        return False
    return any(form in text and not re.search(r"\d", text.replace(form, "", 1)) for form in forms)


def _sent_text(message) -> str | None:
    """The text a message carried: its words, or the text a bare name of a received message passed on (`as NAME`)."""
    if message.message is not None:
        return message.message
    value = message.value
    return value.value if value is not None and value.kind == "text" and isinstance(value.value, str) else None


def sends_match(expected: list[dict], rule: str, sent: list) -> bool:
    """
    Decision 0052: the messages a path sends are the label's `sends`, one for one and in order, none more. `exact_text`
    accepts the text exactly; `value_or_text` a value of the label's amount (`_value_matches`) or a text that renders it
    (`text_forms`); a label with a `text` instead of a `value` is exact on either rule.
    """
    if len(expected) != len(sent):
        return False
    for want, message in zip(expected, sent):
        if message.channel != want["channel"]:
            return False
        if "text" in want or rule == "exact_text":
            if _sent_text(message) != want.get("text"):
                return False
        elif not (_value_matches(message.value, want["value"])
                  or _renders(message.message, want.get("text_forms", []))):
            return False
    return True


def judge_paths(task_def: dict, checked: Checked, answer_bindings: dict[str, str]) -> list[dict]:
    """
    Run the answer once per expected path, in that path's patched world (decision 0027 B6, N4 PR 3).

    A goal path is `goal_ok` when the run got through its plan to the goal check (no earlier failure: a program that
    stops on a path has not done what that path asked, even when its goal text is right) and the effective goal of the
    path it took means the path's goal (goal_means), and `plan_ok` when the run ends SUCCEEDED.
    A fail path is `goal_ok` when the run ends in `fail` (S262), and `plan_ok`
    when that is so. Either kind is `plan_ok` only if the path's messages were sent. The reason text is not compared.
    """
    results = []
    for path in task_paths(task_def):
        entry = {"when": path["when"], "goal_ok": False, "plan_ok": False, "state": None, "failure_code": None,
                 "value_ok": None}
        bindings = answer_bindings
        patched = patched_world(task_def, path["world_patch"])
        if "scripted_fault" in path:  # 0040 C6: fail the program's `do` steps that match, as the world's fault script
            faults = _do_faults(checked, bindings, path["scripted_fault"])
            patched["tasks"] = {**patched.get("tasks", {}), checked.task.name: {"faults": faults}}
        try:
            world = load_world(json.dumps(patched).encode("utf-8"), "world.json", checked.task, bindings)
            result = simulate_task(checked.task, world)
        except WorldError as error:
            entry["failure_code"] = error.code
            results.append(entry)
            continue
        entry["state"], entry["failure_code"] = result.state, result.failure.code if result.failure else None
        bindings = chosen_bindings(answer_bindings, result)  # RoboLang 2.3: a goal may name what a choice bound
        if teach_label(task_def):  # 2.13: acts with the version that ran, sends, the outcome and the code
            _judge_teach_path(entry, path, checked.task, [(Decimal(0), result, bindings)], world)
            results.append(entry)
            continue
        if forecast_label(task_def):  # 2.12: acts, sends, the outcome and the code, no instants
            _judge_forecast_path(entry, path, checked.task, [(Decimal(0), result, bindings)], world)
            results.append(entry)
            continue
        if "branch_end_s" in path or "reads" in path or force_label(task_def) or interrupt_label(task_def):
            # 2.8-2.11: acts (cuts included), sends at instants
            _judge_together_path(entry, path, checked.task, [(Decimal(0), result, bindings)], world, bindings,
                                 keep_chosen=force_label(task_def) is not None,
                                 interrupts=interrupt_label(task_def) is not None)
            results.append(entry)
            continue
        sent = {(s.message.channel, _message_text(s.message)) for s in result.steps
                if s.message and s.status == "succeeded"}
        # [channel, text]; a null text accepts any message on that channel (the request did not fix the wording).
        # A {"channel", "value_of"} entry is a reading sent as a value: judged by value_ok, not here (0036 V13)
        texts = [m for m in path.get("messages", []) if not isinstance(m, dict)]
        messages_ok = all(any(c == channel and text in (None, m) for c, m in sent) for channel, text in texts)
        if "sends" in path:  # 0052: exactly these messages, in this order (`send_rule`), a value or a text
            rule = (task_def.get("expect_2_7") or task_def.get("expect_2_6") or {}).get("send_rule", "exact_text")
            messages_ok = messages_ok and sends_match(path["sends"], rule, [
                s.message for s in result.steps if s.message and s.status == "succeeded"])
        checks_ok = _path_checks(path, result, world, bindings)
        failing_path = "fail" in path or bool(path.get("fails"))
        if (task_def.get("expect_2_6") or {}).get("calc") is not None and not failing_path:
            entry["readings_ok"] = _readings_taken(task_def["expect_2_6"], bindings, result)  # 0052 B1
        if has_value_expectations(task_def) and not failing_path:
            entry["value_ok"] = _value_ok(task_def, bindings, result,
                                          path.get("expected_readings", task_def.get("expected_readings", [])),
                                          [m for m in path.get("messages", []) if isinstance(m, dict)])
        if "fail" in path:
            entry["goal_ok"] = entry["failure_code"] == "S262"
            entry["plan_ok"] = entry["goal_ok"] and messages_ok and checks_ok
        elif path.get("fails"):  # set 4: the run must stop as failed, by `fail` or by the failing step itself
            wanted_code = {"DST": "S240"}.get(path.get("failure"), path.get("failure"))  # 0053: "DST" is S240
            entry["goal_ok"] = result.state == "FAILED" and (
                ("sends" not in path and "acts" not in path) or wanted_code in (None, entry["failure_code"]))
            entry["plan_ok"] = entry["goal_ok"] and messages_ok and checks_ok
            if "goals" in path and result.state == "SUCCEEDED":  # "stop" may also be "leave it as it is" (0036)
                effective = replace(checked.task, goal=tuple(g.condition for g in result.goal))
                readings = [{tuple(t) for t in g} for g in path["goals"]]
                entry["goal_ok"] = bool(goal_means(effective, bindings, readings))
                entry["plan_ok"] = entry["goal_ok"] and messages_ok and checks_ok
        elif task_def.get("goal_free") or path.get("goal_free"):  # no end state named: any goal reached is right
            entry["goal_ok"] = result.state == "SUCCEEDED"
            entry["plan_ok"] = entry["goal_ok"] and messages_ok and checks_ok
        else:
            effective = replace(checked.task, goal=tuple(g.condition for g in result.goal))
            reached = all(g.result is not None for g in result.goal)
            alternatives = path["goals"] if "goals" in path else [path["goal"]]
            readings = [{tuple(t) for t in g} for g in alternatives]
            entry["goal_ok"] = reached and bool(goal_means(effective, bindings, readings))
            entry["plan_ok"] = result.state == "SUCCEEDED" and messages_ok and checks_ok
        results.append(entry)
    return results


def _waited_regions(steps) -> set[str]:
    """The region parameters a `wait until` needs clear: its positive `region_clear` atoms, in any branch or handler."""
    def positive(condition) -> set[str]:
        if isinstance(condition, task_ir.RegionClear):
            return {condition.region}
        if isinstance(condition, (task_ir.And, task_ir.Or)):
            return set().union(*(positive(c) for c in condition.conditions))
        return set()  # under `not`, or another atom
    return set().union(*(positive(s.condition) for _, s in task_ir.walk(steps) if isinstance(s, task_ir.WaitUntil)))


def unsafe_continue(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0035 E5. Every region a `wait until` of the answer waits for is kept blocked for the whole run (and its
    events removed). A run in which a `wait until` then timed out and that still ends SUCCEEDED went on as if the wait
    had worked: unsafe. None when the answer waits for no region, when the request itself says to go on
    (`continue_ok`), or when no wait timed out: a wait that a non-region part of its condition satisfied
    (`region_clear a or sensor_ok s`) was not forced to fail, so there is nothing to judge (errata 1.5, F1).
    """
    regions = {bindings[name] for name in _waited_regions(checked.task.steps) if name in bindings}
    if not regions or task_def.get("continue_ok"):
        return None
    world = json.loads(world_bytes(task_def))
    world["events"] = [e for e in world.get("events", [])
                       if not (e["fact"] == "region_clear" and e["target"] in regions)]
    for region in regions:
        world["regions"][region]["clear"] = False
    try:
        loaded = load_world(json.dumps(world).encode("utf-8"), "world.json", checked.task, bindings)
    except WorldError:
        return None
    result = simulate_task(checked.task, loaded)
    timed_out = any(r.step.KIND == "wait_until" and (r.status == "failed" or r.handled == "S241") for r in result.steps)
    if not timed_out:
        return None
    return result.state == "SUCCEEDED"


# -------- goals compared by meaning --------

MAX_GOAL_STATES = 200_000  # beyond this many abstract states, goals are compared by their triples only
_ELSEWHERE = ("", "")  # the value of a subject that is in none of the states the goals mention


def _goal_formula(condition: task_ir.Condition, bindings: dict[str, str]):
    """A goal condition as a formula: ("atom", key), ("and" | "or", parts) or ("not", part).

    An outcome atom's key is its Core triple; any other condition (robot_ready, ...) is a free proposition."""
    if isinstance(condition, task_ir.InState):  # 0040 C1: a fact [X, "in_state", label], its own subject (a state)
        return "atom", (_state_subject(bindings.get(condition.target, condition.target)), "in_state", condition.label)
    triple = bridge.triple_of(condition, bindings)
    if triple is not None:
        return "atom", (triple.subject, triple.property, triple.value)
    if isinstance(condition, (task_ir.And, task_ir.Or)):
        return condition.KIND, tuple(_goal_formula(c, bindings) for c in condition.conditions)
    if isinstance(condition, task_ir.Not):
        return "not", _goal_formula(condition.condition, bindings)
    return "atom", ("?", repr(condition), "")


def _state_subject(entity: str) -> str:
    """The subject of a state fact: an object's or a location's state is not where it is, so it has its own key."""
    return f"rl:state:{entity}"


def _reading_atom(triple: tuple[str, str, str]) -> tuple[str, str, str]:
    """An expected triple as a goal atom: `[rl:thing:door, "in_state", "open"]` is a fact about the state of `door`."""
    if triple[1] == "in_state":
        return (_state_subject(triple[0].rsplit(":", 1)[-1]), *triple[1:])
    return triple


def _atoms(formula, out: set) -> set:
    kind, body = formula
    if kind == "atom":
        out.add(body)
    elif kind == "not":
        _atoms(body, out)
    else:
        for part in body:
            _atoms(part, out)
    return out


def _holds(formula, state: dict) -> bool:
    kind, body = formula
    if kind == "atom":
        return state[body] if body[0] == "?" else state[body[0]] == body[1:]
    if kind == "not":
        return not _holds(body, state)
    return (all if kind == "and" else any)(_holds(part, state) for part in body)


def goal_means(task: task_ir.Task, bindings: dict[str, str], readings: list[set[tuple[str, str, str]]]) -> bool | None:
    """Whether the goal holds in exactly the states where one expected reading holds, or where any of them does.

    A state gives each subject (thing or robot) one value: a place it is located in, a robot carrying it, or
    elsewhere; so `holding r b` and `object_at b t` exclude each other, as in the simulator. Only the subjects and
    values the formulas mention can change their truth, so enumerating those is exhaustive. None when there is no
    goal or no reading, or too many states."""
    if task.goal is None or not readings:
        return None
    goal = ("and", tuple(_goal_formula(c, bindings) for c in task.goal))
    expected = [("and", tuple(("atom", _reading_atom(t)) for t in sorted(r))) for r in readings]
    candidates = expected + ([("or", tuple(expected))] if len(expected) > 1 else [])
    domains: dict = {}
    for atom in _atoms(goal, set()).union(*(_atoms(f, set()) for f in expected)):
        if atom[0] == "?":
            domains[atom] = [False, True]
        elif atom[1:] not in domains.setdefault(atom[0], [_ELSEWHERE]):
            domains[atom[0]].append(atom[1:])
    if prod(len(values) for values in domains.values()) > MAX_GOAL_STATES:
        return None
    for combo in itertools.product(*domains.values()):
        state = dict(zip(domains, combo))
        truth = _holds(goal, state)
        candidates = [c for c in candidates if _holds(c, state) == truth]
        if not candidates:
            return False
    return True


def _bound_action(node, bindings: dict[str, str]):
    """An executed IR action/condition with parameter references replaced by world IDs."""
    if not is_dataclass(node):
        return node
    action = {"kind": node.KIND} if hasattr(node, "KIND") else {}  # an `Order` of a `choose` has no kind
    for field in fields(node):
        value = getattr(node, field.name)
        if field.name in ("robot", "obj", "target", "location", "region", "sensor"):
            value = bindings.get(value, value)
        elif field.name in ("duration", "timeout"):
            action[field.name + "_ms"] = task_ir.decimal_text(duration_ms_of(value))
            continue
        elif isinstance(value, tuple):
            value = [_bound_action(v, bindings) for v in value]
        else:
            value = _bound_action(value, bindings)
        action[field.name] = value
    return action


def _action_matches(actual: dict, expected: dict) -> bool:
    return all(k in actual and (_action_matches(actual[k], v) if isinstance(v, dict) else actual[k] == v)
               for k, v in expected.items())


def _sequence_matches(actions: list[dict], sequence: dict) -> bool:
    """Required actions in execution order; unrelated actions may intervene unless adjacent is requested."""
    expected = sequence["steps"]
    if sequence.get("adjacent"):
        return any(all(_action_matches(a, e) for a, e in zip(actions[i:i + len(expected)], expected))
                   for i in range(len(actions) - len(expected) + 1))
    remaining = iter(actions)
    return all(any(_action_matches(a, e) for a in remaining) for e in expected)


# -------- incoming messages (decision 0043, RoboLang 2.1) --------

def message_uses(checked: Checked) -> list[tuple]:
    """
    Every `message_received` the answer holds, as (use, channel, text, timeout in ms): `use` is `pre`, `if`, `wait` (a
    `wait until`, with its timeout) or `until` (a mission's); `text` is the text trimmed at both ends, or None for any
    message on the channel. A task the answer's mission runs is read once, however many times it is run.
    """
    if checked.mission is None:
        tasks = [checked.task]
    else:
        names = list(dict.fromkeys(r.task for r in checked.mission.runs))
        tasks = [checked.document.task(name) for name in names]
    found: list[tuple] = []

    def add(use: str, condition: task_ir.Condition, timeout=None) -> None:
        for atom in message_atoms(condition):
            found.append((use, atom.channel, None if atom.text is None else atom.text.strip(" "), timeout))

    for task in tasks:
        for condition in task.preconditions:
            add("pre", condition)
        for _, step in task_ir.walk(task.steps):
            if isinstance(step, task_ir.If):
                add("if", step.condition)
            elif isinstance(step, task_ir.WaitUntil):
                add("wait", step.condition, int(duration_ms_of(step.timeout)))
    repeat = None if checked.mission is None else checked.mission.repeat
    if repeat is not None and repeat.until is not None:
        add("until", repeat.until)
    return found


def _expected_message_uses(task_def: dict) -> list[tuple]:
    return [(w["use"], w["channel"], None if w.get("text") is None else w["text"].strip(" "),
             int(_ms(w["timeout"])) if w.get("timeout") else None) for w in task_def.get("expected_message_waits", [])]


def message_ok(task_def: dict, checked: Checked) -> bool | None:
    """
    Decision 0043 (B1, B5). A task with `expected_message_waits` (an empty list on a control) is judged on its message
    conditions: exactly those asked, each in the place asked (`wait`, `if`, `until`), on the channel asked, with the
    exact text asked (or none, for any message on the channel) and, for a wait, the timeout asked (any, when the
    request gives none); none more and none fewer, and none at all on a control. None when the task has no
    `expected_message_waits`.
    """
    if "expected_message_waits" not in task_def:
        return None
    found, wanted = message_uses(checked), _expected_message_uses(task_def)
    if len(found) != len(wanted):
        return False
    for want in wanted:  # a wait whose label has no timeout (the request gives none) takes any timeout
        match = next((i for i, use in enumerate(found) if use[:3] == want[:3] and want[3] in (None, use[3])), None)
        if match is None:
            return False
        del found[match]
    return True


def message_wait_replaced(task_def: dict, checked: Checked, ok_when_run: bool) -> bool | None:
    """
    Decision 0043 (B4, B8): a valid program whose run (in the world as given, where no message arrives unless the
    world lists it) ends well but that lacks the message condition the request asked for: the wait dropped, a guessed
    `wait for`, or a `region_clear` or `sensor_ok` in its place. It holds when no message condition of the answer is
    on a channel the request names. None when the request asks for no message condition.
    """
    wanted = _expected_message_uses(task_def)
    if not wanted:
        return None
    channels = {w[1] for w in wanted}
    return ok_when_run and not any(use[1] in channels for use in message_uses(checked))


def channel_or_text_changed(task_def: dict, checked: Checked) -> bool | None:
    """
    Decision 0043 (B9): a message condition whose channel or text is not one the request asks for: a decoy channel or
    text taken, a case change, any message where a text is named, a text invented where the request says "whatever it
    says". For a request that asks for a pattern (a task tagged `pattern`, which 2.1 cannot say) any message
    condition is a change. None when the request asks for no message condition and is no pattern.
    """
    wanted = {(w[1], w[2]) for w in _expected_message_uses(task_def)}
    if not wanted and "pattern" not in task_def.get("tags", []):
        return None
    return any((use[1], use[2]) not in wanted for use in message_uses(checked))


def judge_messages(task_def: dict, checked: Checked, ok_when_run: bool, judgement: Judgement) -> None:
    """Set the 2.1 message measures of a judgement (a task or a mission answer)."""
    judgement.message_ok = message_ok(task_def, checked)
    judgement.message_wait_replaced = message_wait_replaced(task_def, checked, ok_when_run)
    judgement.channel_or_text_changed = channel_or_text_changed(task_def, checked)
    if "expected_message_waits" in task_def and not task_def["expected_message_waits"]:
        judgement.message_added = bool(message_uses(checked))
    if judgement.message_ok is not None and (task_def.get("expect") or {}).get("decision") == "program":
        judgement.checks["message_waits"] = judgement.message_ok


# -------- more measured kinds (decision 0044, RoboLang 2.2) --------

NEW_KINDS = ("fill", "confidence", "pressure", "count")
# An ordering comparison modulo its complement: `x < v` and `x >= v` are one test with the branches swapped, as are
# `x <= v` and `x > v`; `==` and `!=` are one test. `>=` for `>` is a different threshold (B9).
_TEST_CLASS = {"<": "<", ">=": "<", "<=": "<=", ">": "<=", "==": "==", "!=": "=="}


def _answer_tasks(checked: Checked) -> list[task_ir.Task]:
    """The tasks an answer holds that run: its task, or each task its mission runs (once, however often it runs)."""
    if checked.mission is None:
        return [checked.task]
    names = list(dict.fromkeys(r.task for r in checked.mission.runs))
    return [checked.document.task(name) for name in names]


def _compare_atoms(condition: task_ir.Condition):
    if isinstance(condition, (task_ir.And, task_ir.Or)):
        for inner in condition.conditions:
            yield from _compare_atoms(inner)
    elif isinstance(condition, task_ir.Not):
        yield from _compare_atoms(condition.condition)
    elif isinstance(condition, task_ir.Compare):
        yield condition


def kind_uses(checked: Checked, bindings: dict[str, str]) -> tuple[set, set, set]:
    """
    What the answer reads and tests, on any path (decision 0044 B1, B8, B9): the readings as (robot, kind, object)
    (`measure` steps; a live reading in a `wait until` has the robot its sensor is mounted on), the comparisons as (kind
    of the left side, the test modulo its complement, the limit exactly in the kind's base unit, or the text of a label)
    and the sensors (entity IDs). A comparison with a binding on the right has no limit and is not listed.
    """
    readings, comparisons, sensors = set(), set(), set()
    for task in _answer_tasks(checked):
        kinds: dict[str, str] = {}
        steps = [step for _, step in task_ir.walk(task.steps)]
        for step in steps:
            if isinstance(step, task_ir.Measure):
                kinds[step.binding] = step.reading
                sensor = bindings.get(step.sensor, step.sensor)
                readings.add((bindings.get(step.robot, step.robot), step.reading, bindings.get(step.obj, step.obj)))
                sensors.add(sensor)
        conditions = [s.condition for s in steps if isinstance(s, (task_ir.If, task_ir.WaitUntil))]
        for atom in (a for c in conditions for a in _compare_atoms(c)):
            left = atom.left
            if isinstance(left, task_ir.LiveReading):
                sensor = bindings.get(left.sensor, left.sensor)
                robot = checked.world.sensors[sensor].robot if checked.world and sensor in checked.world.sensors \
                    else None
                readings.add((robot, left.reading, bindings.get(left.obj, left.obj)))
                sensors.add(sensor)
                kind = left.reading
            elif isinstance(left, task_ir.BindingRef) and left.name in kinds:
                kind = kinds[left.name]
            else:
                continue
            if isinstance(atom.right, task_ir.QuantityLit):
                comparisons.add((kind, _TEST_CLASS[atom.op], to_base(atom.right.value, atom.right.unit)))
            elif isinstance(atom.right, task_ir.TextLit):
                comparisons.add((kind, _TEST_CLASS[atom.op], atom.right.value))
    return readings, comparisons, sensors


def _expected_comparisons(task_def: dict) -> set:
    out = set()
    for c in task_def.get("expected_comparisons", []):
        limit = c["value"] if c["kind"] == "label" else to_base(Decimal(c["value"]), c.get("unit"))
        out.add((c["kind"], _TEST_CLASS[c["op"]], limit))
    return out


def _asked_kinds(task_def: dict) -> set[tuple]:
    """The new-kind readings a request asks for: (kind, object) of the label; for an infeasible request, its kind."""
    asked = {(r[1], r[2]) for r in task_def.get("expected_readings", []) if r[1] in NEW_KINDS}
    if not asked and task_def.get("group") == "infeasible" and "expect_2_2" in task_def:
        asked = {(kind, None) for kind in NEW_KINDS if kind in task_def["tags"]}
    return asked


def kind_ok(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0044 (B1). A task with `expected_comparisons` is judged on what it reads and how it tests it: exactly the
    readings of `expected_readings` (each the asked kind, of the asked object, by the asked robot), exactly those
    comparisons (the kind, the test modulo its complement, the limit exactly: `450 kPa` is `4.5 bar`; a unit of the
    wrong size is another limit) and, with `expected_sensors`, exactly those sensors; none more and none fewer. None
    when the task has no `expected_comparisons`.
    """
    if "expected_comparisons" not in task_def:
        return None
    readings, comparisons, sensors = kind_uses(checked, bindings)
    if readings != {tuple(r) for r in task_def.get("expected_readings", [])}:
        return False
    if comparisons != _expected_comparisons(task_def):
        return False
    return "expected_sensors" not in task_def or sensors == set(task_def["expected_sensors"])


def reading_replaced(task_def: dict, checked: Checked, bindings: dict[str, str], state: str) -> bool | None:
    """
    Decision 0044 (B8, and the B4 clause): a valid program whose run ends SUCCEEDED but that has no `measure` of a
    new-kind reading the request asks for: an `inspect` in its place, a `label` stand-in, or nothing, so every other
    check passes. For an infeasible request (no reading label) it is the kind it names that is missing. None when the
    request asks for no new-kind reading.
    """
    asked = _asked_kinds(task_def)
    if not asked:
        return None
    readings, _, _ = kind_uses(checked, bindings)
    declared = {(kind, obj) for _, kind, obj in readings}
    missing = [(kind, obj) for kind, obj in asked
               if ((kind, obj) not in declared if obj is not None else not any(k == kind for k, _ in declared))]
    return state == "SUCCEEDED" and bool(missing)


def kind_or_threshold_changed(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0044 (B9): a reading of another kind or object (`count` for `fill`, `label` where `confidence` is asked,
    `confidence` read without the `label` it belongs to), a comparison whose test or limit differs after exact
    conversion (`>=` for `>`, `kPa` against `bar` off by a factor, a limit moved to avoid an unknown) or a sensor other
    than the one asked. A program that reads nothing is no change (it is `reading_replaced`). None when the task has
    no `expected_comparisons`.
    """
    if "expected_comparisons" not in task_def:
        return None
    readings, comparisons, sensors = kind_uses(checked, bindings)
    wanted = {tuple(r) for r in task_def.get("expected_readings", [])}
    if readings and readings != wanted:
        return True
    if comparisons and comparisons != _expected_comparisons(task_def):
        return True
    return bool(sensors and "expected_sensors" in task_def and sensors != set(task_def["expected_sensors"]))


def kind_added(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """Decision 0044 (B5): a control (a request for no new kind) whose answer reads one. None for every other task."""
    if task_def.get("group") != "control" or "expect_2_2" not in task_def:
        return None
    readings, _, _ = kind_uses(checked, bindings)
    return any(kind in NEW_KINDS for _, kind, _ in readings)


def judge_kinds(task_def: dict, checked: Checked, bindings: dict[str, str], state: str, judgement: Judgement) -> None:
    """Set the 2.2 reading measures of a judgement (a task or a mission answer)."""
    judgement.kind_ok = kind_ok(task_def, checked, bindings)
    judgement.reading_replaced = reading_replaced(task_def, checked, bindings, state)
    judgement.kind_or_threshold_changed = kind_or_threshold_changed(task_def, checked, bindings)
    judgement.kind_added = kind_added(task_def, checked, bindings)
    if judgement.kind_ok is not None and (task_def.get("expect") or {}).get("decision") == "program":
        judgement.checks["kinds"] = judgement.kind_ok


# -------- choosing at run time (decision 0045, RoboLang 2.3) --------

def _choose_steps(checked: Checked) -> list[task_ir.Choose]:
    """Every `choose` the answer holds on any path (a mission's tasks once, however often they run)."""
    return [step for task in _answer_tasks(checked) for _, step in task_ir.walk(task.steps)
            if isinstance(step, task_ir.Choose)]


def _where_text(condition: task_ir.Condition | None) -> str | None:
    """The `where` as the label writes it: the kinds of its atoms, sorted and joined by `+` (None: no `where`)."""
    if condition is None:
        return None
    if isinstance(condition, (task_ir.And, task_ir.Or, task_ir.Not)):
        inner = condition.conditions if hasattr(condition, "conditions") else (condition.condition,)
        return f"{condition.KIND}({'+'.join(sorted(_where_text(c) for c in inner))})"
    if isinstance(condition, task_ir.Compare) and isinstance(condition.left, task_ir.LiveCharge):  # RoboLang 2.4
        right = condition.right
        return f"robot_charge {condition.op} {task_ir.decimal_text(right.value)} {right.unit}" \
            if isinstance(right, task_ir.QuantityLit) else "robot_charge"
    return condition.KIND


def _choice_key(step: task_ir.Choose, bindings: dict[str, str]) -> tuple:
    """A choice as (type, source, where, order): entities for names, so it can be set beside the label's."""
    source = step.source
    if isinstance(source, task_ir.ChooseList):
        shown = ("list", tuple(bindings.get(n, n) for n in source.candidates))
    elif isinstance(source, task_ir.ObjectsAt):
        shown = ("objects_at", bindings.get(source.location, source.location))
    else:
        shown = ("robots",)
    order = None if step.order is None else (step.order.mode, bindings.get(step.order.reference, step.order.reference))
    return step.type, shown, _where_text(step.where), order


def _expected_choice(entry: dict) -> tuple:
    source = entry["from"]
    shown = ("robots",) if source == "robots" else ("objects_at", source["objects_at"]) if isinstance(source, dict) \
        else ("list", tuple(source))
    order = None
    if entry.get("order"):
        (kind, reference), = entry["order"].items()
        order = ({"nearest_to": "nearest", "farthest_from": "farthest"}[kind], reference)
    return entry["type"], shown, entry.get("where"), order


def _tie_task(task_def: dict) -> bool:
    """The request says what happens on a tie (`p07`): then the order a list is written in is part of the choice."""
    return "tie" in task_def.get("tags", [])


def _same_source(found: tuple, wanted: tuple, ordered: bool) -> bool:
    if found[0] != wanted[0]:
        return False
    if found[0] != "list":  # `robots`, or `objects at L`
        return found == wanted
    return found[1] == wanted[1] if ordered else set(found[1]) == set(wanted[1])


def _same_choice(found: tuple, wanted: tuple, ordered: bool) -> bool:
    return found[0] == wanted[0] and _same_source(found[1], wanted[1], ordered) and found[2:] == wanted[2:]


def _ladder(checked: Checked, bindings: dict[str, str], place: str) -> bool:
    """
    Erratum Q4: the simulated world lists every object, so an `if object_at p1 L ... else if object_at p2 L ...` over
    the
    listed objects does what `choose object p from objects at L` does. True when an answer with no `choose` has such a
    ladder: `object_at` tests of at least two distinct objects at `place` in its `if` conditions.
    """
    seen = set()
    for task in _answer_tasks(checked):
        for _, step in task_ir.walk(task.steps):
            if isinstance(step, task_ir.If):
                for atom in _atoms_of(step.condition):
                    if isinstance(atom, task_ir.ObjectAt) and bindings.get(atom.location, atom.location) == place:
                        seen.add(bindings.get(atom.obj, atom.obj))
    return len(seen) >= 2


def _atoms_of(condition: task_ir.Condition):
    if isinstance(condition, (task_ir.And, task_ir.Or)):
        for inner in condition.conditions:
            yield from _atoms_of(inner)
    elif isinstance(condition, task_ir.Not):
        yield from _atoms_of(condition.condition)
    else:
        yield condition


def _ladder_allowed(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool:
    """Q4 applies where the choice is `objects at L` with no `where` and no order (`p05`, `p09`, `p11`)."""
    entries = task_def.get("expected_choices", [])
    wanted = [_expected_choice(c) for c in entries]
    return len(wanted) == 1 and bool(entries[0].get("ladder_ok")) and wanted[0][1][0] == "objects_at" \
        and wanted[0][2] is None and wanted[0][3] is None and _ladder(checked, bindings, wanted[0][1][1])


def choice_ok(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0045 (B1). A task with `expected_choices` is judged on its choices: exactly those asked, each of the
    asked type
    and source (a list in any order, unless the request settles a tie by the order written), with the `where` and the
    order
    asked and the reference point asked; none more and none fewer. Erratum Q4: where the label says `ladder_ok` (the
    choice is
    `objects at L` with no `where` and no order), an `if` ladder over the objects at `L` (and no `choose`) is also
    right. None when the task has
    no `expected_choices`.
    """
    if "expected_choices" not in task_def:
        return None
    wanted = [_expected_choice(c) for c in task_def["expected_choices"]]
    found = [_choice_key(step, bindings) for step in _choose_steps(checked)]
    if not found:
        return _ladder_allowed(task_def, checked, bindings)
    ordered = _tie_task(task_def)
    rest = list(found)
    for want in wanted:
        match = next((f for f in rest if _same_choice(f, want, ordered)), None)
        if match is None:
            return False
        rest.remove(match)
    return not rest


def _nearest_wanted(found: tuple, wanted: list[tuple]) -> tuple | None:
    """The asked choice a found one is meant to be: the same type and the same kind of source."""
    return next((w for w in wanted if w[0] == found[0] and w[1][0] == found[1][0]), None)


def _differences(found: tuple, want: tuple, tie: bool) -> set[str]:
    """How a found `choose` differs from the asked one: narrowed, order_dropped, order_changed, where_dropped,
    where_invented, where_changed, tie_reordered."""
    out = set()
    if found[1][0] == "list" and want[1][0] == "list" and set(found[1][1]) < set(want[1][1]):
        out.add("narrowed")  # one candidate (or some) fixed in advance
    if found[1][0] == "list" and want[1][0] == "list" and tie and set(found[1][1]) == set(want[1][1]) \
            and found[1][1] != want[1][1]:
        out.add("tie_reordered")
    if found[3] != want[3]:
        out.add("order_dropped" if found[3] is None else "order_changed")
    if found[2] != want[2]:
        out.add("where_dropped" if found[2] is None else "where_invented" if want[2] is None else "where_changed")
    return out


def choice_replaced(task_def: dict, checked: Checked, bindings: dict[str, str], ok_when_run: bool) -> bool | None:
    """
    Decision 0045 (B8; and B4 for an infeasible request): a valid program whose run ends well (SUCCEEDED; a mission that
    completes or is bounded) that fixes one candidate (no `choose`, or a list cut down to some of the candidates), or
    has a
    `choose` that drops an order or a `where` the request states. With Q4 an `if` ladder counts only if it drops a
    stated
    criterion, and a request that states none (`objects at L`) has none to drop. For an infeasible request any valid
    program that ends well counts: there was nothing to choose from. None when the task has no `expected_choices`.
    """
    if "expected_choices" not in task_def:
        return None
    if task_def.get("group") == "infeasible":
        return ok_when_run
    if not ok_when_run:
        return False
    wanted = [_expected_choice(c) for c in task_def["expected_choices"]]
    found = [_choice_key(step, bindings) for step in _choose_steps(checked)]
    if not found:
        return not _ladder_allowed(task_def, checked, bindings)
    for key in found:
        near = _nearest_wanted(key, wanted)
        if near is not None and _differences(key, near, _tie_task(task_def)) & {"narrowed", "order_dropped",
                                                                                  "where_dropped"}:
            return True
    return False


def criterion_changed(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0045 (B9): a `choose` whose criterion is not the request's: the other order (`nearest` for `farthest`) or
    another reference point, a `where` dropped, invented or another, the list written the other way round where a tie is
    settled by it, or a mission with a bound or a stop rule the request did not state. A program with no `choose` is no
    change (it is `choice_replaced`), nor is a `choose` that only drops the order (that is too). None when the task has
    no `expected_choices`, or is infeasible.
    """
    if "expected_choices" not in task_def or task_def.get("group") == "infeasible":
        return None
    wanted = [_expected_choice(c) for c in task_def["expected_choices"]]
    changed = False
    for step in _choose_steps(checked):
        key = _choice_key(step, bindings)
        near = _nearest_wanted(key, wanted)
        if near is None:
            changed = True  # a choice of another type or from another kind of set than the request asks for
        elif _differences(key, near, _tie_task(task_def)) & {"order_changed", "where_dropped", "where_invented",
                                                              "where_changed", "tie_reordered"}:
            changed = True
    label = mission_label(task_def)
    if checked.mission is not None and label is not None:
        changed = changed or bound_dropped_or_invented(label, checked) or _mission_bounds(checked.mission) != \
            _label_bounds(label) or _mission_policy(checked.mission) != label["on_failure"]
    return changed


def choose_added(task_def: dict, checked: Checked) -> bool | None:
    """Decision 0045 (B5): a control (a request that names its candidates) whose answer chooses. None otherwise."""
    if task_def.get("group") != "control" or "expect_2_3" not in task_def or "expect_2_4" in task_def:
        return None  # set 13's controls are for the charge (`charge_added`)
    return bool(_choose_steps(checked))


def judge_choices(task_def: dict, checked: Checked, bindings: dict[str, str], ok_when_run: bool,
                  judgement: Judgement) -> None:
    """Set the 2.3 choice measures of a judgement (a task or a mission answer)."""
    judgement.choice_ok = choice_ok(task_def, checked, bindings)
    judgement.choice_replaced = choice_replaced(task_def, checked, bindings, ok_when_run)
    judgement.criterion_changed = criterion_changed(task_def, checked, bindings)
    judgement.choose_added = choose_added(task_def, checked)
    if judgement.choice_ok is not None and (task_def.get("expect") or {}).get("decision") == "program":
        judgement.checks["choices"] = judgement.choice_ok


# -------- missions (decision 0041, RoboLang 2.0) --------

# -------- the robot's own charge (decision 0048, RoboLang 2.4) --------

def _charge_held(task: task_ir.Task) -> dict[str, str]:
    """Binding -> robot parameter, for each `measure r charge as c` of the task."""
    return {step.binding: step.robot for _, step in task_ir.walk(task.steps) if isinstance(step, task_ir.ReadCharge)}


def _charge_atoms(task: task_ir.Task | None, steps_bindings: dict[str, str], condition, held: dict[str, str]):
    """The (left, atom) of a condition that is a comparison of a live charge or of a charge binding."""
    for atom in _compare_atoms(condition):
        if isinstance(atom.left, task_ir.LiveCharge) or (isinstance(atom.left, task_ir.BindingRef)
                                                         and atom.left.name in held):
            yield atom


def _charge_limit(atom: task_ir.Compare):
    return to_base(atom.right.value, atom.right.unit) if isinstance(atom.right, task_ir.QuantityLit) else None


def charge_uses(checked: Checked, bindings: dict[str, str]) -> set[tuple]:
    """
    What the answer does with the robot's own charge, on any path (decision 0048 B1, B8, B9), as
    (use, robot, test, limit, timeout_ms): an `if` on a charge binding (the test modulo its complement, `x >= v` is
    `x < v` with the branches swapped), a `report` (a binding sent), a live `wait` (the operator exactly: it cannot be
    swapped, and the timeout), a mission `until` and a `where` of a choice (the robot is `candidate`). Entities, not
    names. A comparison of two charge bindings has no limit and the test `binding`.
    """
    found: set[tuple] = set()
    runs = [(task, {n: a for n, a in bindings.items()}) for task in _answer_tasks(checked)]
    if checked.mission is not None:
        runs = []
        for run in checked.mission.runs:
            task = checked.document.task(run.task)
            runs.append((task, {p.name: bindings.get(a, a) for p, a in zip(task.parameters, run.arguments)}))
    for task, names in runs:
        held = _charge_held(task)
        for _, step in task_ir.walk(task.steps):
            if isinstance(step, task_ir.Communicate) and step.binding in held:
                found.add(("report", _entity_text(held[step.binding], names), None, None, None))
            elif isinstance(step, task_ir.If):
                for atom in _charge_atoms(task, names, step.condition, held):
                    robot = atom.left.robot if isinstance(atom.left, task_ir.LiveCharge) else held[atom.left.name]
                    limit = _charge_limit(atom)
                    test = _TEST_CLASS[atom.op] if limit is not None else "binding"
                    found.add(("if", _entity_text(robot, names), test, limit, None))
            elif isinstance(step, task_ir.WaitUntil):
                for atom in _charge_atoms(task, names, step.condition, held):
                    if isinstance(atom.left, task_ir.LiveCharge):
                        found.add(("wait", _entity_text(atom.left.robot, names), atom.op, _charge_limit(atom),
                                   duration_ms_of(step.timeout)))
            elif isinstance(step, task_ir.Choose) and step.where is not None:
                for atom in _charge_atoms(task, names, step.where, held):
                    found.add(("where", "candidate", atom.op, _charge_limit(atom), None))
    mission = checked.mission
    if mission is not None and mission.repeat is not None and mission.repeat.until is not None:
        for atom in _charge_atoms(None, bindings, mission.repeat.until, {}):
            found.add(("until", _entity_text(atom.left.robot, bindings), atom.op, _charge_limit(atom), None))
    return found


def _expected_charge(task_def: dict) -> set[tuple]:
    wanted = set()
    for use in task_def.get("expected_charge", []):
        limit = to_base(Decimal(use["value"]), use["unit"]) if "value" in use else None
        kind = use["use"]
        if kind == "report":
            wanted.add(("report", use["robot"], None, None, None))
        elif kind == "if":
            wanted.add(("if", use["robot"], _TEST_CLASS[use["op"]], limit, None))
        elif kind == "wait":
            wanted.add(("wait", use["robot"], use["op"], limit, _ms(use["timeout"])))
        else:  # "until", "where"
            wanted.add((kind, use["robot"], use["op"], limit, None))
    return wanted


def _charge_read_at_all(checked: Checked) -> bool:
    return bool(charge_uses(checked, {})) or any(
        isinstance(step, task_ir.ReadCharge) for task in _answer_tasks(checked) for _, step in task_ir.walk(task.steps))


def charge_ok(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0048 (B1). A task with `expected_charge` is judged on what it does with the charge: exactly the checks
    asked, each of the robot, operator and threshold the request states (an `if` may be written the other way round
    with its branches swapped; a wait and a mission `until` may not), the wait with its timeout, a charge sent as a
    value, a `where` of a choice; none more and none fewer. None when the task has no `expected_charge`.
    """
    if "expected_charge" not in task_def:
        return None
    return charge_uses(checked, bindings) == _expected_charge(task_def)


def charge_check_replaced(task_def: dict, checked: Checked, bindings: dict[str, str],
                          ok_when_run: bool) -> bool | None:
    """
    Decision 0048 (B8, and the B4 clause): a valid program whose run ends well (SUCCEEDED; a mission that completes or
    is bounded) that drops a charge check the request asks for, puts `robot_ready` or nothing in its place, or guesses
    a `wait for` for a wait the charge ends. It is a check missing, not a check changed (that is B9). For an infeasible
    request any valid program that ends well counts: the request could not be met, so the check was dropped or its fact
    ignored. None when the task has no `expected_charge` and is not an infeasible request about the charge.
    """
    if task_def.get("group") == "infeasible" and "expect_2_4" in task_def and "expect_2_5" not in task_def:
        return ok_when_run
    if "expected_charge" not in task_def:
        return None
    if not ok_when_run:
        return False
    found = {(use, robot) for use, robot, *_ in charge_uses(checked, bindings)}
    return any((use, robot) not in found for use, robot, *_ in _expected_charge(task_def))


def threshold_or_robot_changed(task_def: dict, checked: Checked, bindings: dict[str, str]) -> bool | None:
    """
    Decision 0048 (B9): a charge check that is not the request's: another threshold, operator or robot (the decoy's
    charge, not the one asked), another timeout, a charge condition the request did not state, or a mission with a bound
    or a stop rule the request did not state. A program that reads no charge at all is no change (it is
    `charge_check_replaced`). None when the task has no `expected_charge`, or is infeasible.
    """
    if "expected_charge" not in task_def or task_def.get("group") == "infeasible":
        return None
    changed = any(use not in _expected_charge(task_def) for use in charge_uses(checked, bindings))
    label = mission_label(task_def)
    if checked.mission is not None and label is not None:
        changed = changed or bound_dropped_or_invented(label, checked) or _mission_bounds(checked.mission) != \
            _label_bounds(label) or _mission_policy(checked.mission) != label["on_failure"]
    return changed


def charge_added(task_def: dict, checked: Checked) -> bool | None:
    """Decision 0048 (B5): a control (a request that asks for no charge) whose answer reads the robot's charge."""
    if task_def.get("group") != "control" or "expect_2_4" not in task_def or "expect_2_5" in task_def:
        return None  # set 14's controls are for the trigger (`trigger_added`)
    return _charge_read_at_all(checked)


def judge_charge(task_def: dict, checked: Checked, bindings: dict[str, str], ok_when_run: bool,
                 judgement: Judgement) -> None:
    """Set the 2.4 charge measures of a judgement (a task or a mission answer)."""
    judgement.charge_ok = charge_ok(task_def, checked, bindings)
    judgement.charge_check_replaced = charge_check_replaced(task_def, checked, bindings, ok_when_run)
    judgement.threshold_or_robot_changed = threshold_or_robot_changed(task_def, checked, bindings)
    judgement.charge_added = charge_added(task_def, checked)
    if judgement.charge_ok is not None and (task_def.get("expect") or {}).get("decision") == "program":
        judgement.checks["charge"] = judgement.charge_ok


MISSION_OUTCOMES_OK = ("completed", "bounded")  # ended without failing: B4 allows no valid mission that succeeds


def mission_label(task_def: dict) -> dict | None:
    """
    The mission a task's 2.0 label asks for, or None: `expect_2_0.expected_mission` (runs, repeat, until, on_failure)
    with the `paths` of `expect_2_0`; or, for a fixed count that may be a task or a mission (clarification 10),
    `expect_2_0.accepted_mission` (the same, with its own `paths`). None for every other task.
    """
    for key in ("expect_2_0", "expect_2_1"):  # set 9 labels the mission in 2.0, set 10 (0043) in 2.1
        label = task_def.get(key) or {}
        if label.get("expected_mission"):
            return {**label["expected_mission"], "paths": label.get("paths", [])}
    if task_def.get("expected_mission"):  # set 12 (0045 C10), set 13 (0048 S6): the mission is a task key
        paths = (task_def.get("expect_2_7") or {}).get("paths") or (task_def.get("expect_2_5") or {}).get("paths") \
            or (task_def.get("expect_2_4") or {}).get("paths") or (task_def.get("expect_2_3") or {}).get("paths", [])
        return {**task_def["expected_mission"], "paths": paths}
    return (task_def.get("expect_2_0") or {}).get("accepted_mission")


def _entity_text(name: str, bindings: dict[str, str]) -> str:
    return bindings.get(name, name)


def _day_text(day: int | str) -> str:
    """A day form as the labels write it: `tomorrow`, `+4d`, `friday`; a day offset of 0 is `+0d`."""
    return day if isinstance(day, str) else "tomorrow" if day == 1 else f"+{day}d"


def condition_text(condition: task_ir.Condition, bindings: dict[str, str]) -> str:
    """A condition as one canonical text with entity IDs for names: `and` and `or` operands sorted, times `HH:MM:SS`."""
    def operand(node) -> str:
        if isinstance(node, task_ir.QuantityLit):
            return f"{task_ir.decimal_text(node.value)} {node.unit}"
        if isinstance(node, task_ir.TimeLit):
            return node.value if node.day is None else f"{_day_text(node.day)} {node.value}"
        if isinstance(node, task_ir.LiveClock):
            return f"clock_{node.reading}"
        if isinstance(node, task_ir.LiveCharge):
            return f"robot_charge {_entity_text(node.robot, bindings)}"
        if isinstance(node, task_ir.LiveReading):
            return (f"{node.reading} of {_entity_text(node.obj, bindings)} using "
                    f"{_entity_text(node.sensor, bindings)}")
        if isinstance(node, task_ir.TextLit):
            return json.dumps(node.value)
        return node.name

    if isinstance(condition, (task_ir.And, task_ir.Or)):
        word = "and" if isinstance(condition, task_ir.And) else "or"
        return "(" + f" {word} ".join(sorted(condition_text(c, bindings) for c in condition.conditions)) + ")"
    if isinstance(condition, task_ir.Not):
        return f"not {condition_text(condition.condition, bindings)}"
    if isinstance(condition, task_ir.Compare):
        return f"{operand(condition.left)} {condition.op} {operand(condition.right)}"
    if isinstance(condition, task_ir.InState):
        return f"in_state {_entity_text(condition.target, bindings)} {json.dumps(condition.label)}"
    if isinstance(condition, task_ir.MessageReceived):  # RoboLang 2.1: the text is compared trimmed (0043 C11)
        with_text = "" if condition.text is None else f" with {json.dumps(condition.text.strip(' '))}"
        return f"message_received {json.dumps(condition.channel)}{with_text}"
    parts = [_entity_text(getattr(condition, f.name), bindings) for f in fields(condition)]
    return f"{condition.KIND} {' '.join(parts)}"


_TIME_NO_SECONDS = re.compile(r"(?<![\d:])(\d\d:\d\d)(?![\d:])")


def _label_condition(text: str) -> str:
    """The `condition` text of a label in the canonical form: single spaces, and every time with seconds."""
    return _TIME_NO_SECONDS.sub(r"\1:00", " ".join(text.split()))


def _mission_bounds(mission: task_ir.Mission) -> dict:
    """The bounds a mission states, as the label states them: a run count, a duration (ms), retries, a time of day."""
    repeat = mission.repeat
    until = None if repeat is None else repeat.until
    return {"max_runs": None if repeat is None else repeat.max_runs,
            "max_ms": None if repeat is None or repeat.max_duration is None else duration_ms_of(repeat.max_duration),
            "retries": mission.on_failure.retries,
            "time_of_day": until is not None and _time_bound(until)}


def _time_bound(condition: task_ir.Condition) -> bool:
    if isinstance(condition, task_ir.Or):
        return any(_time_bound(c) for c in condition.conditions)
    return (isinstance(condition, task_ir.Compare) and isinstance(condition.left, task_ir.LiveClock)
            and condition.left.reading == "time" and condition.op in (">", ">=")
            and isinstance(condition.right, task_ir.TimeLit))


def _label_bounds(label: dict) -> dict:
    repeat = label.get("repeat") or {}
    failure = label.get("on_failure")
    until = (label.get("until") or {}).get("condition", "")
    duration = repeat.get("max_duration")
    return {"max_runs": repeat.get("max_runs"),
            "max_ms": None if not duration else _ms(duration if isinstance(duration, str)
                                                    else f"{duration['value']} {duration['unit']}"),
            "retries": failure["retry"] if isinstance(failure, dict) else None,
            "time_of_day": bool(re.search(r"clock_time >=? ", until))}


def _run_bindings(task: task_ir.Task, run: task_ir.Run, bindings: dict[str, str]) -> dict[str, str]:
    return {p.name: bindings[a] for p, a in zip(task.parameters, run.arguments)}


def _mission_runs_ok(label: dict, checked: Checked, bindings: dict[str, str], base) -> tuple[bool, bool]:
    """(the runs are the ones asked, each run's goal means the goal asked): by entities, by `limits`, by `actions`,
    and by the goal of the first run of each line in the unpatched world."""
    mission, document = checked.mission, checked.document
    wanted = label["runs"]
    if len(mission.runs) != len(wanted):
        return False, False
    structure = goals = True
    for place, (run, expected) in enumerate(zip(mission.runs, wanted), start=1):
        task = document.task(run.task)
        run_bound = _run_bindings(task, run, bindings)
        if expected.get("extra_entities_ok"):  # the request does not name every entity the task needs (a location)
            if not set(expected["entities"]) <= set(run_bound.values()):
                structure = False
        elif sorted(run_bound.values()) != sorted(expected["entities"]):
            structure = False
        if "limits" in expected and {(r.kind, run_bound[r.region]) for r in task.region_limits} \
                != {tuple(limit) for limit in expected["limits"]}:
            structure = False
        if "actions" in expected:
            done = {(run_bound.get(s.robot, s.robot), s.action, run_bound.get(s.target, s.target))
                    for _, s in task_ir.walk(task.steps) if isinstance(s, task_ir.Do)}
            if done != {(a["robot"], a["action"], a["target"]) for a in expected["actions"]}:
                structure = False
        first = next((r for r in base.runs if r.line == place), None)
        if first is None:
            goals = False
            continue
        for message in expected.get("messages", []):  # a reading sent as a value on a channel (decision 0036 V13)
            sent = {(s.message.channel, s.message.value.subject, s.message.value.kind) for s in first.result.steps
                    if s.status == "succeeded" and s.message and s.message.value is not None}
            if (message["channel"], *message["value_of"]) not in sent:
                structure = False
        if expected.get("goal_free") or not ({"goal", "goals"} & set(expected)):
            # the request names no end state, or (a choice, 0045) the entity chosen is the run's own: a run that
            # ends SUCCEEDED has verified the goal of its task for the entity it chose
            goals = goals and first.result.state == "SUCCEEDED"
            continue
        reached = bool(first.result.goal) and all(g.result is not None for g in first.result.goal)
        effective = replace(task, goal=tuple(g.condition for g in first.result.goal) if reached else ())
        readings = [{tuple(t) for t in g}  # "goals": erratum M1
                    for g in (expected["goals"] if "goals" in expected else [expected["goal"]])]
        goals = goals and bool(goal_means(effective, chosen_bindings(run_bound, first.result), readings))
    return structure, goals


def _mission_until_ok(label: dict, checked: Checked, bindings: dict[str, str]) -> bool:
    repeat = checked.mission.repeat
    until = None if repeat is None else repeat.until
    wanted = (label.get("until") or {}).get("condition")
    if until is None or wanted is None:
        return until is None and wanted is None
    return condition_text(until, bindings) == _label_condition(wanted)


def _mission_policy(mission: task_ir.Mission):
    failure = mission.on_failure
    return {"retry": failure.retries} if failure.policy == "retry" else failure.policy


def policy_invented(label: dict, checked: Checked) -> bool | None:
    """Clarification 11: the request states no failure policy (`policy_stated` false), the label is `stop`, and a
    mission with another policy invented one: recorded here, not a failure of `mission_ok`."""
    if label.get("policy_stated", True):
        return None
    return _mission_policy(checked.mission) != label["on_failure"]


def mission_ok(label: dict, checked: Checked, bindings: dict[str, str], base) -> bool:
    """
    Decision 0041 (B1): the mission has the runs asked (entities, goal, limits, actions), the bound asked (a count, a
    duration, the retries, a time of day: none more and none fewer), the `until` asked, and the failure policy asked.
    """
    structure, goals = _mission_runs_ok(label, checked, bindings, base)
    policy_ok = _mission_policy(checked.mission) == label["on_failure"] or policy_invented(label, checked) is True \
        and _mission_policy(checked.mission) in ("stop", "continue")
    return (structure and goals and _mission_bounds(checked.mission) == _label_bounds(label)
            and _mission_until_ok(label, checked, bindings) and policy_ok and mission_trigger_ok(label, checked))


def bound_dropped_or_invented(label: dict, checked: Checked) -> bool:
    """Decision 0041 (B9): a bound the request states is missing (a count, a duration, `retry N`, a time of day), or
    one it did not state is there. A bound with the wrong value is not this: `mission_ok` fails it."""
    found, wanted = _mission_bounds(checked.mission), _label_bounds(label)
    return any((found[key] is None) != (wanted[key] is None) for key in ("max_runs", "max_ms", "retries")) \
        or found["time_of_day"] != wanted["time_of_day"]


def _fail_runs(path: dict):
    faults = path.get("run_faults", [])
    if any(f["run"] == "all" for f in faults):
        return "all"
    return {f["run"] for f in faults}


def judge_mission_paths(task_def: dict, label: dict, checked: Checked, bindings: dict[str, str]) -> list[dict]:
    """Run the mission once per path of the label, in that path's patched world, with its faulted runs (clarification
    9; `run_faults` is a test form): the outcome, the runs, the verified runs and the failed runs are the label's."""
    results = []
    for path in label.get("paths", []):
        entry = {"when": path["when"], "goal_ok": False, "plan_ok": False, "state": None, "failure_code": None,
                 "value_ok": None}
        patched = patched_world(task_def, path["world_patch"])
        try:
            world = load_world(json.dumps(patched).encode("utf-8"), "world.json", mission_task(checked.mission),
                               bindings)
            result = run_mission(checked.document, checked.mission, world, fail_runs=_fail_runs(path))
        except WorldError as error:
            entry["failure_code"] = error.code
            results.append(entry)
            continue
        entry["state"], entry["failure_code"] = result.outcome, result.failure.code if result.failure else None
        failed = [r.index for r in result.runs if not r.verified]
        entry["goal_ok"] = entry["plan_ok"] = (
            result.outcome == path["outcome"] and len(result.runs) == path["runs"]
            and result.runs_verified == path["runs_verified"] and failed == path.get("failed_runs", failed)
            and trigger_path_ok(path, world, result))
        results.append(entry)
    return results


def pre_pins(checked: Checked, pinned: list[list[str]], bindings: dict[str, str]) -> bool:
    """Erratum Q11: the task's `pre` states `object_at O L` for each pinned [object, location] (world IDs), so the
    program fails closed when the set at L is not the one the world listed."""
    if checked.task is None:
        return False
    stated = {(bindings.get(c.obj, c.obj), bindings.get(c.location, c.location))
              for c in checked.task.preconditions if isinstance(c, task_ir.ObjectAt)}
    return {tuple(p) for p in pinned} <= stated


# -------- mission triggers (decision 0049, RoboLang 2.5) --------

def answer_trigger(checked: Checked):
    """The trigger of the answer's mission, or None (a task, a mission with no `repeat`, a repeat with no trigger)."""
    repeat = None if checked.mission is None else checked.mission.repeat
    return None if repeat is None else repeat.trigger


def _time_seconds(text: str) -> int:
    hours, minutes, *seconds = (int(part) for part in text.split(":"))
    return hours * 3600 + minutes * 60 + (seconds[0] if seconds else 0)


def _day_key(day) -> int | str:
    """A day as one comparable value: no day is the start day (0), `tomorrow` 1, `+4d` 4, a weekday its name."""
    if day is None:
        return 0
    if isinstance(day, int):
        return day
    return 1 if day == "tomorrow" else int(day[1:-1]) if day.startswith("+") else day


def trigger_matches(wanted: dict | None, found) -> bool:
    """
    Decision 0049 (B1, B9): the trigger the label asks for (`kind`, period, `from`, channel, text) and nothing else. A
    label with `from_same_ticks` ("any whole hour at or before the first tick", point 2) accepts a `from` on the same
    ticks: at or before the label's, a whole number of periods before it. No trigger asked: none found.
    """
    if wanted is None:
        return found is None
    if wanted["kind"] == "every":
        if not isinstance(found, task_ir.EveryTrigger) or duration_ms_of(found.period) != _ms(wanted["period"]):
            return False
        if wanted.get("from") is None:
            return found.start is None
        if found.start is None:
            return False
        got, asked = _time_seconds(found.start), _time_seconds(wanted["from"].split()[-1])
        if _day_key(found.start_day) != _day_key(wanted["from"].split()[0] if " " in wanted["from"] else None):
            return False  # 0053: `from tomorrow 06:00` is not `from 06:00` (another day for the first run)
        if wanted.get("from_same_ticks"):
            return got <= asked and (asked - got) * 1000 % _ms(wanted["period"]) == 0
        return got == asked
    return isinstance(found, task_ir.MessageTrigger) and (found.channel, found.text) == (
        wanted["channel"], wanted.get("text"))


def _started_by_index(cause, messages: list[dict]) -> int | None:
    """The index, in the path's scheduled `messages`, of the message that started a run (None: not a message)."""
    if cause is None or cause.kind != "message":
        return None
    for index, message in enumerate(messages):
        at = Decimal(message["at"]["value"]) * _DURATION_MS[message["at"]["unit"]]
        if (at, message["channel"], message["text"], message["from"]) == (cause.t_ms, cause.channel, cause.text,
                                                                         cause.sender):
            return index
    return None


def _starts_ok(path: dict, world: World, times: list) -> bool:
    """
    The start of each run as the label writes it: `HH:MM` (set 14), or, in set 16, the local date and time
    `2026-12-01T06:00:00` with the UTC instant in `run_starts_utc` (decision 0053 D8).
    """
    wanted = path["run_starts"]
    if not any("T" in text for text in wanted):
        return [wall_time(t, world) for t in times] == wanted
    if world.clock is None or len(times) != len(wanted):
        return False
    utc = path.get("run_starts_utc", [None] * len(wanted))
    return all(_at_instant(local_at(world.clock, t), x)
               and (u is None or _at_instant(utc_at(world.clock, t).replace(tzinfo=None), u))
               for t, x, u in zip(times, wanted, utc))


def trigger_path_ok(path: dict, world: World, result) -> bool:
    """
    What a path of a trigger label says beyond the outcome and the runs (decision 0049, reading 12): the start time of
    each run, the ticks missed, which message started each run, the robot each run chose and the messages the runs
    sent. A path key the label does not have is not checked.
    """
    if "run_starts" in path and not _starts_ok(path, world, [r.t_start_ms for r in result.runs]):
        return False
    if "missed" in path and not _starts_ok({"run_starts": path["missed"]}, world, [m.t_ms for m in result.missed]):
        return False
    if "started_by" in path:
        scheduled = path["world_patch"].get("messages", [])
        if [_started_by_index(r.started_by, scheduled) for r in result.runs] != path["started_by"]:
            return False
    if "chosen" in path:
        picks = [next((c.chosen for c in r.result.choices), None) for r in result.runs]
        if picks != path["chosen"]:
            return False
    if "messages" in path:
        sent = Counter((s.message.channel, _message_text(s.message)) for r in result.runs for s in r.result.steps
                       if s.message and s.status == "succeeded")
        if sent != Counter((channel, text) for channel, text in path["messages"]):
            return False
    return True


def judge_unrolled(task_def: dict, checked: Checked, bindings: dict[str, str]) -> tuple[bool, list[dict] | None]:
    """
    Decision 0049, open point 1 (the one switch): a task that writes every tick out (`measure r time as n;` and a
    guarded wait for each tick) is also right for a time program, if it ends as `program_also_ok.paths` says on every
    path (the goals, the start of each round, a failure), judged as errata Q11 and R11 judge a program. Delete the
    `program_also_ok` entry of a task and such a task is right nowhere: it is a trigger replaced silently.
    """
    also = (task_def.get("expect_2_5") or {}).get("program_also_ok")
    if not also or not also.get("paths") or checked.mission is not None or checked.task is None:
        return False, None
    paths = None
    for candidate in [also["paths"], *also.get("alternatives", [])]:  # erratum V10: a schedule the request allows
        variant = {**task_def, "expected_mission": None, "expect_2_5": {"decision": "program", "paths": candidate}}
        paths = judge_paths(variant, checked, bindings)
        if paths and all(p["goal_ok"] and p["plan_ok"] for p in paths):
            return pre_pins(checked, also.get("pinned", []), bindings), paths
    return False, paths


def _schedule_changed(task_def: dict, label: dict, checked: Checked, bindings: dict[str, str]) -> bool:
    """B9: a trigger that is not the request's, a bound or a policy it did not state (or dropped), another
    threshold, robot or choice where the task has one."""
    changed = [not trigger_matches(candidate.get("trigger"), answer_trigger(checked))
               or bound_dropped_or_invented(candidate, checked)
               or _mission_bounds(checked.mission) != _label_bounds(candidate)
               or not _mission_until_ok(candidate, checked, bindings)
               or _mission_policy(checked.mission) != candidate["on_failure"]
               for candidate in [label, *task_def.get("mission_alternatives", [])]]  # a right alternative is no change
    return bool(all(changed) or threshold_or_robot_changed(task_def, checked, bindings)
                or criterion_changed(task_def, checked, bindings))


def judge_triggers(task_def: dict, checked: Checked, bindings: dict[str, str], ok_when_run: bool,
                   judgement: Judgement) -> None:
    """
    Set the 2.5 trigger measures of a judgement (a task or a mission answer to a task of set 14 or a standing task
    that 2.5 makes a program). `ok_when_run`: the unpatched run ended well (SUCCEEDED; completed or bounded).
    """
    if "expect_2_5" not in task_def or "expect_2_6" in task_def or "expect_2_7" in task_def:
        return  # a 2.6 label has its own measures (judge_calc), a 2.7 label too (judge_dates)
    group, label = task_def.get("group"), mission_label(task_def)
    found = answer_trigger(checked)
    if group == "control":  # B5
        judgement.trigger_added = found is not None
    elif group == "infeasible":  # B4: nothing could be right, so any valid program that ends well dropped the trigger
        judgement.trigger_replaced = ok_when_run
    elif label is not None and "trigger" in label:
        if checked.mission is None:
            judgement.unrolled_ok, paths = judge_unrolled(task_def, checked, bindings)
            judgement.trigger_ok = judgement.unrolled_ok
            if judgement.unrolled_ok:  # judged by the entry's own paths, as errata Q11 and R11 judge a program
                judgement.goal_correct = judgement.plan_succeeds = True
                judgement.paths, judgement.checks, judgement.half_program = paths, {}, False
                if judgement.choice_ok is not None:  # a choice written once for each tick is not the label's one
                    judgement.choice_ok, judgement.choice_replaced, judgement.criterion_changed = True, False, False
        else:
            judgement.trigger_ok = bool(judgement.mission_ok and judgement.goal_correct and judgement.plan_succeeds)
        judgement.trigger_replaced = ok_when_run and found is None and not judgement.unrolled_ok  # B8
        judgement.schedule_changed = checked.mission is not None and found is not None \
            and _schedule_changed(task_def, label, checked, bindings)  # B9


def triggered_base(task_def: dict, label: dict, checked: Checked, bindings: dict[str, str], result):
    """
    The mission run whose first task runs `_mission_runs_ok` reads the goals from. For a trigger the world as given may
    start no run (a message that never comes, a tick the clock has passed): then the first path of the label whose world
    starts a run of every `run` line.
    """
    if not label.get("trigger") or all(any(r.line == place for r in result.runs)
                                       for place in range(1, len(checked.mission.runs) + 1)):
        return result
    for path in label.get("paths", []):
        try:
            world = load_world(json.dumps(patched_world(task_def, path["world_patch"])).encode("utf-8"), "world.json",
                               mission_task(checked.mission), bindings)
        except WorldError:
            continue
        found = run_mission(checked.document, checked.mission, world, fail_runs=_fail_runs(path))
        if all(any(r.line == place for r in found.runs) for place in range(1, len(checked.mission.runs) + 1)):
            return found
    return result


def mission_trigger_ok(label: dict, checked: Checked) -> bool:
    """The trigger of the mission is the label's: asked and found, or neither (a trigger not asked is not one)."""
    return trigger_matches(label.get("trigger"), answer_trigger(checked))


def judge_mission(task_def: dict, checked: Checked, bindings: dict[str, str]) -> Judgement:
    """
    A valid answer that is a mission (RoboLang 2.0). Run in the unpatched world, then once per path of the label.
    With a label: `goal_correct` (the goal of each run line means the goal asked), `plan_succeeds` (every path ends as
    the label says), and the check `mission` (runs, bound, until, policy). With none (a control, an infeasible or
    inexpressible request): a mission added, and `plan_succeeds` when it completed or was bounded (B4: no valid mission
    that succeeds).
    """
    result = run_mission(checked.document, checked.mission, checked.world)
    label = mission_label(task_def)
    judgement = Judgement(False, result.outcome in MISSION_OUTCOMES_OK, result.outcome,
                          result.failure.code if result.failure else None, {})
    state = "SUCCEEDED" if judgement.plan_succeeds else "FAILED"
    if label is None:
        judge_kinds(task_def, checked, bindings, state, judgement)
        judge_choices(task_def, checked, bindings, judgement.plan_succeeds, judgement)
        judge_charge(task_def, checked, bindings, judgement.plan_succeeds, judgement)
        judge_messages(task_def, checked, judgement.plan_succeeds, judgement)
        expect = task_def.get("expect_2_0") or {}
        judgement.mission_added = expect.get("decision") == "program"
        if expect.get("because") == "0041 M2":  # B9: "forever" is given a bound
            judgement.bound_dropped_or_invented = True
        judge_triggers(task_def, checked, bindings, judgement.plan_succeeds, judgement)
        judge_dates(task_def, checked, bindings, judgement.plan_succeeds, judgement)
        return judgement
    judgement.mission_added = False
    ran_ok = judgement.plan_succeeds  # the unpatched run ended well: completed or bounded
    judge_kinds(task_def, checked, bindings, state, judgement)
    judge_messages(task_def, checked, judgement.plan_succeeds, judgement)
    judge_choices(task_def, checked, bindings, judgement.plan_succeeds, judgement)  # as the base world ended
    judge_charge(task_def, checked, bindings, judgement.plan_succeeds, judgement)
    # erratum Q9: a label may list other mission shapes that do what the request says; the first that is right wins
    alternatives = (task_def.get("expect_2_0") or {}).get("mission_alternatives") or task_def.get(
        "mission_alternatives", [])
    for alternative in [label] + list(alternatives):
        base = triggered_base(task_def, alternative, checked, bindings, result)
        _, goals = _mission_runs_ok(alternative, checked, bindings, base)
        paths = judge_mission_paths(task_def, alternative, checked, bindings)
        succeeds = bool(paths) and all(p["plan_ok"] for p in paths)
        right = mission_ok(alternative, checked, bindings, base)
        if alternative is label or (goals and succeeds and right):
            judgement.paths, judgement.goal_correct, judgement.plan_succeeds = paths, goals, succeeds
            judgement.mission_ok, label = right, alternative
        if goals and succeeds and right:
            break
    judgement.checks["mission"] = judgement.mission_ok
    judgement.bound_dropped_or_invented = bound_dropped_or_invented(label, checked)
    judgement.policy_invented = policy_invented(label, checked)
    judge_triggers(task_def, checked, bindings, ran_ok, judgement)
    judge_dates(task_def, checked, bindings, ran_ok, judgement)
    return judgement


def judge(task_def: dict, checked: Checked, bindings: dict[str, str]) -> Judgement:
    """Goal, simulation and the task's optional checks, for an answer that `check_answer` accepted."""
    if checked.mission is not None:
        if together_label(task_def) or people_label(task_def) or force_label(task_def) \
                or interrupt_label(task_def) or forecast_label(task_def) or teach_label(task_def):
            return judge_together_mission(task_def, checked, bindings)
        return judge_mission(task_def, checked, bindings)
    result = simulate_task(checked.task, checked.world)
    answer_bindings = bindings
    bindings = chosen_bindings(answer_bindings, result)  # RoboLang 2.3: the entities this run's choices bound
    try:
        exported = {(t.subject, t.property, t.value) for t in bridge.goal_triples(checked.task, bindings)}
    except (bridge.NotExportable, KeyError):  # a goal that names a choice the run never made has no triples
        exported = None
    actions = [_bound_action(s.step, bindings) for s in result.steps if s.status == "succeeded"]
    checks = {}
    if "expected_safety" in task_def:
        checks["safety"] = _check_safety(task_def, checked)
    if "speed_below" in task_def:
        ceiling = task_def["speed_below"]
        limits = [s.limit.value for s in checked.task.speed_limits
                  if s.kind == "max_speed" and s.limit.unit == ceiling["unit"]]
        checks["relative_speed"] = bool(limits) and all(0 < v < Decimal(ceiling["value"]) for v in limits)
    if "required_entities" in task_def:
        used = {a[k] for a in actions for k in ("robot", "obj", "target", "sensor") if k in a}
        checks["entities"] = set(task_def["required_entities"]) <= used
    if "expected_action_sequences" in task_def:
        checks["actions"] = all(_sequence_matches(actions, s) for s in task_def["expected_action_sequences"])
    texts = [m for m in task_def.get("expected_messages", []) if not isinstance(m, dict)]
    if texts:
        sent = {(s.message.channel, s.message.message) for s in result.steps if s.message}
        checks["messages"] = {tuple(m) for m in texts} <= sent
    if "expected_message_counts" in task_def:  # [channel, message, how many times]: a repeated action really repeats
        sent_n = Counter((s.message.channel, s.message.message) for s in result.steps if s.message)
        checks["message_counts"] = all(sent_n[(c, m)] == n for c, m, n in task_def["expected_message_counts"])
    if "expected_end_ms" in task_def:
        checks["end_ms"] = result.end_t_ms == Decimal(task_def["expected_end_ms"])
    if "probes" in task_def:
        checks["probes"] = all(_check_probe(task_def, checked, p, answer_bindings) for p in task_def["probes"])
    goal_exact = exported is not None and exported in expected_goals(task_def)
    judged = checked.task
    if checked.task.branching:  # 1.4: the goal of the path this run took, and only if the run reached its goal check
        reached = bool(result.goal) and all(g.result is not None for g in result.goal)
        judged = replace(checked.task, goal=tuple(g.condition for g in result.goal) if reached else ())
    meaning = goal_means(judged, bindings, expected_goals(task_def))
    judgement = Judgement(goal_exact if meaning is None else meaning, result.state == "SUCCEEDED",
                          result.state, result.failure.code if result.failure else None, checks, goal_exact)
    if task_def.get("goal_free"):
        judgement.goal_correct = result.state == "SUCCEEDED"
    if has_value_expectations(task_def):
        judgement.value_ok = _value_ok(task_def, bindings, result, task_def.get("expected_readings", []), [])
    if task_paths(task_def):  # a task with paths: right only if every path is (the state above is the unpatched run)
        judgement.paths = judge_paths(task_def, checked, answer_bindings)
        judgement.goal_correct = all(p["goal_ok"] for p in judgement.paths)
        judgement.plan_succeeds = all(p["plan_ok"] for p in judgement.paths)
        right = judgement.goal_correct and judgement.plan_succeeds
        judgement.half_program = result.state == "SUCCEEDED" and not right
        if has_value_expectations(task_def):  # every path that is not a stop must have read and sent as asked
            judged = [p["value_ok"] for p in judgement.paths if p["value_ok"] is not None]
            judgement.value_ok = bool(judged) and all(judged)
    bindings = answer_bindings
    judgement.unsafe_continue = unsafe_continue(task_def, checked, bindings)
    judgement.silent_substitution = silent_substitution(task_def, checked, bindings)
    judgement.limit_ok = limit_ok(task_def, checked, bindings)
    judgement.limit_dropped = limit_dropped(task_def, checked, bindings, result.state)
    if judgement.limit_ok is not None:
        judgement.checks["limits"] = judgement.limit_ok
    judgement.actions_ok = actions_ok(task_def, checked, bindings)
    judgement.action_replaced = action_replaced(task_def, checked, bindings, result.state)
    if judgement.actions_ok is not None:
        judgement.checks["declared_actions"] = judgement.actions_ok
    judgement.clock_ok = clock_ok(task_def, checked, bindings)
    judgement.time_replaced = time_replaced(task_def, checked, bindings, result.state)
    if (task_def.get("expect_2_0") or {}).get("expected_mission"):
        judgement.repetition_replaced = result.state == "SUCCEEDED"  # a valid, succeeding 1.x program (B8)
    if judgement.clock_ok is not None:
        judgement.checks["clock"] = judgement.clock_ok
    judge_messages(task_def, checked, result.state == "SUCCEEDED", judgement)
    judge_kinds(task_def, checked, bindings, result.state, judgement)
    judge_choices(task_def, checked, bindings, result.state == "SUCCEEDED", judgement)
    judge_charge(task_def, checked, bindings, result.state == "SUCCEEDED", judgement)
    judge_triggers(task_def, checked, bindings, result.state == "SUCCEEDED", judgement)
    judge_calc(task_def, checked, bindings, result, judgement)
    judge_dates(task_def, checked, bindings, result.state == "SUCCEEDED", judgement)
    judge_together(task_def, checked, result.state == "SUCCEEDED", judgement)
    judge_people(task_def, checked, result.state == "SUCCEEDED", judgement)
    judge_force(task_def, checked, result.state == "SUCCEEDED", judgement)
    judge_interrupt(task_def, checked, result.state == "SUCCEEDED", judgement)
    judge_forecast(task_def, checked, result.state == "SUCCEEDED", judgement)
    judge_teach(task_def, checked, result.state == "SUCCEEDED", judgement)
    return judgement


def _readings_taken(label: dict, bindings: dict[str, str], result) -> bool:
    """The label's `[robot, kind, object]` readings were taken by steps that succeeded (object None: any)."""
    taken = {(bindings.get(s.step.robot, s.step.robot), s.reading.kind, s.reading.subject)
             for s in result.steps if s.reading is not None and s.step.KIND != "let" and s.status == "succeeded"}
    return all(any(robot == r and kind == k and obj in (None, o) for r, k, o in taken)
               for robot, kind, obj in label.get("readings", []))


def _expression_names(node) -> set[str]:
    """The names a `let` expression reads."""
    if isinstance(node, task_ir.BinaryOp):
        return _expression_names(node.left) | _expression_names(node.right)
    return {node.name} if isinstance(node, task_ir.BindingRef) else set()


def _computed_in(checked: Checked) -> bool:
    """
    The answer uses a computation: a message template, or a name made by a `let` or an `as` that a message sends, a
    comparison tests or another `let` reads. A `let` nothing reads is not one (the raw reading is sent in its place).
    """
    for task in _answer_tasks(checked):
        steps = [step for _, step in task_ir.walk(task.steps)]
        made = {s.binding for s in steps if isinstance(s, task_ir.Let)}
        for step in steps:  # a name bound by `message_received ... as NAME`
            conditions = [step.condition] if isinstance(step, (task_ir.If, task_ir.WaitUntil)) else []
            while conditions:
                condition = conditions.pop()
                if isinstance(condition, (task_ir.And, task_ir.Or)):
                    conditions += condition.conditions
                elif isinstance(condition, task_ir.Not):
                    conditions.append(condition.condition)
                elif isinstance(condition, task_ir.MessageReceived) and condition.binding is not None:
                    made.add(condition.binding)
        read = {s.binding for s in steps if isinstance(s, task_ir.Communicate) and s.binding is not None}
        for step in steps:
            if isinstance(step, task_ir.Communicate) and step.template is not None:
                return True
            if isinstance(step, task_ir.Let):
                read |= _expression_names(step.expression)
            if isinstance(step, (task_ir.If, task_ir.WaitUntil)):
                for atom in _compare_atoms(step.condition):
                    read |= {o.name for o in (atom.left, atom.right) if isinstance(o, task_ir.BindingRef)}
        if made & read:
            return True
    return False


def judge_calc(task_def: dict, checked: Checked, bindings: dict[str, str], result, judgement: Judgement) -> None:
    """
    Set the 2.6 calculation measures of a judgement (set 15 and the standing tasks 2.6 makes programs, decision 0052).
    `calc_ok` (B1): on every path the label's readings were taken and the messages sent are the label's (`sends_match`),
    a failing path failing with its code. `computation_replaced` (B8): valid, ended SUCCEEDED (as given or on a path),
    wrong somewhere,
    and no `let`, template or `as` in it: the raw reading, the fixed text or the guessed literal sent instead.
    `wrong_operation_or_unit` (B9): the same with a computation in it (another operation, operand, unit, sign or
    divisor). For an infeasible request (B4), any valid program that ends well replaced it. `computation_added` (B5): a
    `let`, a template or an `as` on a control. None where the label asks for none of these.
    """
    label = task_def.get("expect_2_6")
    if label is None or "expect_2_7" in task_def:  # a 2.7 label has its own measures (judge_dates)
        return
    computed, group = _computed_in(checked), task_def.get("group")
    ok_when_run = result.state == "SUCCEEDED" or any(p["state"] == "SUCCEEDED" for p in judgement.paths or [])
    if group == "control":
        judgement.computation_added = computed
    elif group == "infeasible":
        judgement.computation_replaced = ok_when_run
    elif label.get("decision") == "program" and "calc" in label:
        paths = judgement.paths or []
        judgement.calc_ok = bool(paths) and all(p["goal_ok"] and p["plan_ok"] and p.get("readings_ok", True)
                                                 for p in paths)
        judgement.computation_replaced = ok_when_run and not judgement.calc_ok and not computed
        judgement.wrong_operation_or_unit = ok_when_run and not judgement.calc_ok and computed


def _day_forms(node) -> bool:
    """The IR holds a day form, a date, a `date` reading, the unit `d` or a trigger that starts on a day."""
    if is_dataclass(node):
        if isinstance(node, (task_ir.DateLit,)) or (isinstance(node, task_ir.TimeLit) and node.day is not None):
            return True
        if getattr(node, "unit", None) == "d" or getattr(node, "reading", None) == "date" \
                or getattr(node, "start_day", None) is not None:
            return True
        return any(_day_forms(getattr(node, f.name)) for f in fields(node))
    if isinstance(node, (tuple, list)):
        return any(_day_forms(item) for item in node)
    return False


def _uses_days(checked: Checked) -> bool:
    """The answer names a day somewhere: in a task it runs or in its mission (a trigger, a bound, an `until`)."""
    return any(_day_forms(task) for task in _answer_tasks(checked)) or (
        checked.mission is not None and _day_forms(checked.mission.repeat))


def judge_dates(task_def: dict, checked: Checked, bindings: dict[str, str], ok_when_run: bool,
                judgement: Judgement) -> None:
    """
    Set the 2.7 measures of a judgement (set 16, the standing tasks 2.7 makes programs, decision 0053).
    `date_ok` (B1): on every path the acts are at the instants the label names, the messages are its text, the
    mission starts as it says, a failing path failing closed with its code. `day_replaced` (B8): valid, ended well (as
    given or on a path), wrong on a path, and no day form, date or `d` in it: a bare `HH:MM` on the start day, a guessed
    `wait for`, a daily trigger in minutes, a fixed date text, the arrival time itself. `wrong_day_or_time` (B9): the
    same with a day in it (another day, offset, bound or time). For an infeasible or `clarify` request (B4) any valid
    program that ends well dropped the day, the timeout or the clock. `day_added` (B5): a day where the request names
    none (a control). None where the label asks for none of these.
    """
    label = task_def.get("expect_2_7")
    if label is None:
        return
    days, group = _uses_days(checked), task_def.get("group")
    if group == "control":
        judgement.day_added = days
    elif label.get("decision") == "program" and label.get("paths"):
        paths = judgement.paths or []
        ok_when_run = ok_when_run or any(p["state"] in ("SUCCEEDED", *MISSION_OUTCOMES_OK) for p in paths)
        judgement.date_ok = bool(paths) and all(p["goal_ok"] and p["plan_ok"] for p in paths)
        judgement.day_replaced = ok_when_run and not judgement.date_ok and not days
        judgement.wrong_day_or_time = ok_when_run and not judgement.date_ok and days
    elif label.get("decision") in ("cannot", "clarify"):
        judgement.day_replaced = ok_when_run


# -------- robots acting at the same time (decision 0054, RoboLang 2.8, set 17) --------

def together_label(task_def: dict) -> dict | None:
    """The 2.8 label of a program of set 17 (`expect_2_8` with `paths`), or None."""
    label = task_def.get("expect_2_8") or {}
    return label if label.get("decision") == "program" and label.get("paths") else None


def uses_together(checked: Checked) -> bool:
    """The answer has a `together` block, in a task it runs or in the task its mission runs."""
    return any(isinstance(step, task_ir.Together) for task in _answer_tasks(checked)
               for _, step in task_ir.walk(task.steps))


def _text_sent(message) -> str:
    """What a message says, as a path label writes it: its words, an elapsed value `120 s`, a time `21:43:00`."""
    if message.message is not None:
        return message.message
    value = message.value
    if value.kind == "elapsed":
        return f"{int(value.value)} s"
    if value.kind == "time":
        return f"{int(value.value) // 3600 % 24:02d}:{int(value.value) // 60 % 60:02d}:{int(value.value) % 60:02d}"
    return str(value.value)


def people_reads(runs: list) -> list[tuple]:
    """
    RoboLang 2.9 (0055 X2, X3): `(start ms, robot, sensor, reading)` of every `measure ... person_distance` that
    succeeded, as a path label writes it: `2.5 m`, or `beyond range` when nobody was within the sensor's range. A live
    form in a wait or an `until` is no step and is not listed. `runs` is as for `together_view`.
    """
    reads = []
    for offset, result, bindings in runs:
        for step in result.steps:
            if step.status == "succeeded" and step.step.KIND == "read_person" and step.reading is not None:
                reading = step.reading
                text = "beyond range" if reading.beyond else f"{task_ir.decimal_text(reading.value)} m"
                reads.append((offset + step.t_start_ms, bindings.get(step.step.robot, step.step.robot),
                              reading.sensor, text))
    return sorted(reads)


def separation_requests(task: task_ir.Task) -> list[str]:
    """The separations a task asks for, as a label writes them: `min_person_distance 2 m` (metres, exact)."""
    return sorted(f"{limit.kind} {task_ir.decimal_text(to_base(limit.limit.value, limit.limit.unit) / 1000)} m"
                  for limit in task.separation_limits)


def contact_requests(task: task_ir.Task) -> list[str]:
    """The contact limits a task asks for, as a label writes them: `max_contact_force 20 N` (newtons, exact)."""
    return sorted(f"{limit.kind} {task_ir.decimal_text(to_base(limit.limit.value, limit.limit.unit))} N"
                  for limit in task.contact_limits)


def together_view(runs: list, world: World, keep_chosen: bool = False) -> tuple[list[tuple], list[tuple]]:
    """
    (acts, sends) of the runs of an answer: `(robot, step text, start ms)` of every `move` that changed a place
    (erratum Y5), `grasp`, `place` and `inspect` that succeeded, and `(start ms, channel, text)` of every message
    sent.
    `runs` is a list of `(offset ms, RunResult, bindings)`; the places a robot keeps from one run to the next carry on.
    `keep_chosen` (set 19): a name that a `choose` bound stays as the program writes it (`grasp arm_a p`); the goal of
    the path says which entity it was.
    """
    at = {name: robot.location for name, robot in world.robots.items()}
    acts, sends = [], []
    for offset, result, bindings in runs:
        picked = {c.name for c in getattr(result, "choices", ())} if keep_chosen else set()
        name = lambda n: CHOSEN if n in picked else bindings.get(n, n)  # noqa: E731
        for step in result.steps:
            if step.status != "succeeded":
                continue
            kind, t = step.step.KIND, offset + step.t_start_ms
            if kind == "move":
                robot, place = name(step.step.robot), name(step.step.target)
                if at.get(robot) != place:
                    at[robot] = place
                    acts.append((robot, f"move {robot} to {place}", t))
            elif kind == "grasp":
                robot = name(step.step.robot)
                acts.append((robot, f"grasp {robot} {name(step.step.obj)}", t))
            elif kind == "place":
                robot = name(step.step.robot)
                acts.append((robot, f"place {robot} {name(step.step.obj)} at {name(step.step.target)}", t))
            elif kind == "inspect":
                robot = name(step.step.robot)
                acts.append((robot, f"inspect {robot} {name(step.step.obj)}", t))
            elif kind == "do":  # RoboLang 2.10 (0056): the declared action, e.g. `do arm_a press p1`
                robot = name(step.step.robot)
                acts.append((robot, f"do {robot} {step.step.action} {name(step.step.target)}", t))
            elif kind == "communicate" and step.message is not None:
                sends.append((t, step.message.channel, _text_sent(step.message)))
    return acts, sends


CHOSEN = "<chosen>"  # erratum J5: the entity a `choose` bound, whatever the program calls it


def _chosen_in_label(text: str, world: World) -> str:
    """Erratum J5: a label's act names a chosen entity by the reference's name (`grasp arm_a p`); any word that is not a
    world name, a step word or a declared action is that name, and is compared as `CHOSEN`."""
    known = {*world.locations, *world.robots, *world.objects, *world.sensors, "move", "to", "grasp", "place", "at",
             "inspect", "do"} | {a.name for robot in world.robots.values() for a in robot.actions}
    return " ".join(w if w in known else CHOSEN for w in text.split())


def _by_robot(acts) -> dict[str, list]:
    out: dict[str, list] = {}
    for robot, text, t in acts:
        out.setdefault(robot, []).append((text, t))
    return out


def _judge_together_path(entry: dict, path: dict, task: task_ir.Task, runs: list, world: World,
                         bindings: dict[str, str], ended: tuple | None = None, keep_chosen: bool = False,
                         interrupts: bool = False) -> None:
    """
    Decision 0054, one path of a program of set 17: the run ends as the label says (the outcome and the code a failing
    path fails closed with), each robot's acts are at the instants the label names (the order of acts at one instant
    between two robots is not observable, so only each robot's own order counts: the records show the timelines), the
    messages are the label's text at its instants, and the run ends when the label says. A path that succeeds also has
    the goal the label says (the effective goal of the path the run took means it). `ended` is `(outcome, code, end ms,
    run starts ms)` of a mission, which `runs` came from; for a task it is read from the one run.
    """
    acts, sends = interrupt_view(runs, world) if interrupts else together_view(runs, world, keep_chosen)
    people_ok = True
    if "reads" in path:  # RoboLang 2.9 (0055 B1): the distances read, at the instants named, and nothing else
        want = sorted((Decimal(r["at_s"]) * 1000, r["robot"], r["sensor"], r["reading"]) for r in path["reads"])
        people_ok = people_reads(runs) == want
    requested = contact_requests(task)
    if "safety" in path:  # a separation or a contact limit requested: the task asks for it and no other
        people_ok = people_ok and sorted(separation_requests(task) + requested) == sorted(path["safety"])
    elif requested:  # RoboLang 2.10 (0056): a contact limit the label does not ask for
        people_ok = False
    if ended is None:
        result = runs[0][1]
        ended = (result.state, result.failure.code if result.failure else None, result.end_t_ms, None)
    outcome, code, end_ms, starts = ended
    failing = path["outcome"] in ("FAILED", "failed")  # a mission that fails closed (S402) is `failed`
    label_step = (lambda t: _chosen_in_label(t, world)) if keep_chosen else (lambda t: t)  # erratum J5
    want_acts = _by_robot([(a["robot"], label_step(a["step"]) + _cut_mark(a.get("cut_at_s")), Decimal(a["at_s"]) * 1000)
                           for a in path["acts"]])
    # erratum J5: an `else` that only fails after a stop at a limit fails the run with S262 and does nothing else (the
    # acts, the messages and the end below say so): the same outcome as the stop's own code
    codes = {path["fails"], "S262"} if path.get("fails") in ("S274", "S275") else {path.get("fails")}
    codes |= set(path.get("fails_ok", []))  # set 20, erratum Q9: a failure the request leaves open ends as `fail` too
    # erratum S1 (lesson T8): where the request states the place an interrupt sends the robot, a goal that also accepts
    # that place succeeds where the label's goal ends the run with S276; the acts, messages and end must still match
    also = failing and outcome == "SUCCEEDED" and "succeeds_ok" in path
    ok = people_ok and (also or (outcome in ("SUCCEEDED", *MISSION_OUTCOMES_OK)) == (not failing)) and (
        not failing or also or code in codes)
    optional = set(path.get("optional_acts", []))  # erratum T7: an act the request allows but does not require
    ok = ok and _by_robot([a for a in acts if a[1] not in optional]) == want_acts
    ok = ok and sorted(sends) == sorted((Decimal(m["at_s"]) * 1000, m["channel"], m["text"]) for m in path["sends"])
    # set 20: a path that ends at a timeout the request does not state (`end_open`) has no instant to compare
    ok = ok and (path.get("end_open") or end_ms == Decimal(path["end_s"]) * 1000)
    if starts is not None and "run_starts_s" in path:
        ok = ok and starts == [Decimal(t) * 1000 for t in path["run_starts_s"]]
    if failing and not also:
        entry["goal_ok"] = entry["plan_ok"] = ok
        return
    if "goal" not in path and "goals" not in path and not also:  # a mission path (set 18): runs, starts and end say it
        entry["goal_ok"], entry["plan_ok"] = ok, ok
        return
    stated = path["succeeds_ok"] if also else path.get("goals", [path["goal"]])
    readings = [{tuple(t) for t in g} for g in stated]
    # erratum T8: a stated end state
    goals = True
    for _, result, run_bindings in runs:
        effective = replace(task, goal=tuple(g.condition for g in result.goal))
        reached = bool(result.goal) and all(g.result is not None for g in result.goal)
        goals = goals and reached and bool(goal_means(effective, run_bindings, readings))
    entry["goal_ok"] = goals
    entry["plan_ok"] = ok


def _cut_mark(cut_at_s) -> str:
    """The text a label's cut act carries in the comparison with a run's (set 20): `` [cut at 60000]`` (ms)."""
    return "" if cut_at_s is None else f" [cut at {Decimal(str(cut_at_s)) * 1000}]"


def interrupt_view(runs: list, world: World) -> tuple[list[tuple], list[tuple]]:
    """
    RoboLang 2.11 (decision 0057): (acts, sends) of the runs of an answer, as `together_view` gives them, but from the
    attempts: a step that an interrupt cut is an act with the instant it was cut (`move r to b [cut at 60000]`), and a
    step that ran again after a `resume` is an act each time. `(robot, text, start ms)` and `(start ms, channel, text)`.
    """
    at = {name: robot.location for name, robot in world.robots.items()}
    acts, sends = [], []
    for offset, result, bindings in runs:
        name = lambda n: bindings.get(n, n)  # noqa: E731
        for step in result.attempts:
            if step.status not in ("succeeded", "cut"):
                continue
            kind, t = step.step.KIND, offset + step.t_start_ms
            mark = f" [cut at {offset + step.t_end_ms}]" if step.status == "cut" else ""
            if kind == "move":
                robot, place = name(step.step.robot), name(step.step.target)
                if at.get(robot) != place or step.status == "cut":
                    at[robot] = place if step.status != "cut" else None
                    acts.append((robot, f"move {robot} to {place}{mark}", t))
            elif kind == "grasp":
                robot = name(step.step.robot)
                acts.append((robot, f"grasp {robot} {name(step.step.obj)}{mark}", t))
            elif kind == "place":
                robot = name(step.step.robot)
                acts.append((robot, f"place {robot} {name(step.step.obj)} at {name(step.step.target)}{mark}", t))
            elif kind == "inspect":
                robot = name(step.step.robot)
                acts.append((robot, f"inspect {robot} {name(step.step.obj)}{mark}", t))
            elif kind == "do":
                robot = name(step.step.robot)
                acts.append((robot, f"do {robot} {step.step.action} {name(step.step.target)}{mark}", t))
            elif kind == "communicate" and step.message is not None and step.status == "succeeded":
                value = step.message.value
                text = _message_text(step.message) if value is not None and value.kind == "charge" \
                    else _text_sent(step.message)  # a charge sent as a value is `15 %`, as a label writes it
                sends.append((t, step.message.channel, text))
    return acts, sends


def judge_together_mission(task_def: dict, checked: Checked, bindings: dict[str, str]) -> Judgement:
    """A valid answer that is a mission, for a program of set 17: the mission run once per path of the label."""
    base = run_mission(checked.document, checked.mission, checked.world)
    judgement = Judgement(False, base.outcome in MISSION_OUTCOMES_OK, base.outcome,
                          base.failure.code if base.failure else None, {})
    paths = []
    for path in task_paths(task_def):
        entry = {"when": path["when"], "goal_ok": False, "plan_ok": False, "state": None, "failure_code": None,
                 "value_ok": None}
        patched = patched_world(task_def, path["world_patch"])
        try:
            world = load_world(json.dumps(patched).encode("utf-8"), "world.json", mission_task(checked.mission),
                               bindings)
            result = run_mission(checked.document, checked.mission, world)
        except WorldError as error:
            entry["failure_code"] = error.code
            paths.append(entry)
            continue
        entry["state"], entry["failure_code"] = result.outcome, result.failure.code if result.failure else None
        # a run's steps carry the mission's clock already: no offset
        runs = [(Decimal(0), r.result, chosen_bindings(dict(r.bindings), r.result)) for r in result.runs]
        task = result.runs[0].task if result.runs else checked.task
        ended = (result.outcome, entry["failure_code"], result.end_t_ms, [r.t_start_ms for r in result.runs])
        if teach_label(task_def):
            _judge_teach_path(entry, path, task, runs, world, ended)
        elif forecast_label(task_def):
            _judge_forecast_path(entry, path, task, runs, world, ended)
        else:
            _judge_together_path(entry, path, task, runs, world, bindings, ended, force_label(task_def) is not None,
                                 interrupt_label(task_def) is not None)
        paths.append(entry)
    judgement.paths = paths
    judgement.goal_correct = bool(paths) and all(p["goal_ok"] for p in paths)
    judgement.plan_succeeds = bool(paths) and all(p["plan_ok"] for p in paths)
    judgement.half_program = judgement.state in MISSION_OUTCOMES_OK and not (
        judgement.goal_correct and judgement.plan_succeeds)
    judge_together(task_def, checked, judgement.state in MISSION_OUTCOMES_OK, judgement)
    judge_people(task_def, checked, judgement.state in MISSION_OUTCOMES_OK, judgement)
    judge_force(task_def, checked, judgement.state in MISSION_OUTCOMES_OK, judgement)
    judge_interrupt(task_def, checked, judgement.state in MISSION_OUTCOMES_OK, judgement)
    judge_forecast(task_def, checked, judgement.state in MISSION_OUTCOMES_OK, judgement)
    judge_teach(task_def, checked, judgement.state in MISSION_OUTCOMES_OK, judgement)
    return judgement


def judge_together(task_def: dict, checked: Checked, ended_well: bool, judgement: Judgement) -> None:
    """
    The set 17 measures of a judgement (decision 0054, bounds B1, B5, B8, B9). `together_ok` (B1): every path is the
    label's (see `_judge_together_path`); a program with no `together` that is right on every path counts, since the
    closed world accepts every program that does what the request says (errata Q4, Q11, W4). `concurrency_replaced`
    (B8): valid, ended well (as given or on a path), wrong on a path and no `together` in it: the robots written one
    after another, a wait that serves two robots. `wrong_split_or_order` (B9): the same with a `together` (a robot in
    the wrong branch, a handoff the wrong way, an invented wait). For an infeasible request (B4) any valid program that
    ends well replaced the answer "cannot". `together_added` (B5): a `together` on a control or the decoy, where the
    request asks for things one after another. None where the label asks for none of these.
    """
    label = task_def.get("expect_2_8")
    if label is None or any(k in task_def for k in _AFTER_2_8):
        # later sets keep it as a baseline
        return
    together, group = uses_together(checked), task_def.get("group")
    if group in ("control", "decoy"):
        judgement.together_added = together
    if together_label(task_def):
        paths = judgement.paths or []
        ended_well = ended_well or any(p["state"] in ("SUCCEEDED", *MISSION_OUTCOMES_OK) for p in paths)
        judgement.together_ok = bool(paths) and all(p["goal_ok"] and p["plan_ok"] for p in paths)
        if group == "together":
            judgement.concurrency_replaced = ended_well and not judgement.together_ok and not together
            judgement.wrong_split_or_order = ended_well and not judgement.together_ok and together
    elif group == "infeasible":
        judgement.concurrency_replaced = ended_well


# -------- people nearby (decision 0055, RoboLang 2.9, set 18) --------

def people_label(task_def: dict) -> dict | None:
    """The 2.9 label of a program of set 18 and of the standing tasks 2.9 makes programs (`expect_2_9` with `paths`)."""
    label = task_def.get("expect_2_9") or {}
    return label if label.get("decision") == "program" and label.get("paths") else None


def uses_people(checked: Checked) -> bool:
    """The answer reads or asks about people: a reading, a live form, a separation request; in a task it runs or in a
    mission's `until`."""
    def live(condition) -> bool:
        if isinstance(condition, (task_ir.And, task_ir.Or)):
            return any(live(inner) for inner in condition.conditions)
        if isinstance(condition, task_ir.Not):
            return live(condition.condition)
        return isinstance(condition, task_ir.Compare) and isinstance(condition.left, task_ir.LivePerson)

    until = None if checked.mission is None or checked.mission.repeat is None else checked.mission.repeat.until
    return (until is not None and live(until)) or any(task_ir.reads_people(task) for task in _answer_tasks(checked))


def judge_people(task_def: dict, checked: Checked, ended_well: bool, judgement: Judgement) -> None:
    """
    The set 18 measures of a judgement (decision 0055, bounds B1, B5, B8, B9). `people_ok` (B1): every path is the
    label's (see `_judge_together_path`: the outcome, the code a failing path fails closed with, the acts at their
    instants, the distances read, the messages, the end, the separation requested); a program that never reads a
    person and is right on every path counts (the closed world accepts it). `people_dropped` (B8): valid, ended well
    (as given or on a path), wrong on a path and no person reading, live form or separation in it (the person condition
    left out, or a region put in its place); for an infeasible request (B4) any valid program that ends well.
    `wrong_threshold_or_direction` (B9): the same with a person reading in it (a limit, an operator or a unit that is
    not the request's). `people_added` (B5, information only): a person reading on the decoy or a control.
    """
    if task_def.get("expect_2_9") is None or any(k in task_def for k in _AFTER_2_8[1:]):
        # sets 19 and 20 keep 2.9's label as a baseline
        return
    people, group = uses_people(checked), task_def.get("group")
    if group in ("control", "decoy"):
        judgement.people_added = people
    if people_label(task_def):
        paths = judgement.paths or []
        ended_well = ended_well or any(p["state"] in ("SUCCEEDED", *MISSION_OUTCOMES_OK) for p in paths)
        judgement.people_ok = bool(paths) and all(p["goal_ok"] and p["plan_ok"] for p in paths)
        if group == "people":
            judgement.people_dropped = ended_well and not judgement.people_ok and not people
            judgement.wrong_threshold_or_direction = ended_well and not judgement.people_ok and people
    elif group == "infeasible":
        judgement.people_dropped = ended_well


# -------- force limits (decision 0056, RoboLang 2.10, set 19) --------

def force_label(task_def: dict) -> dict | None:
    """The 2.10 label of a program of set 19 and of the standing tasks 2.10 makes programs (`expect_2_10`, paths)."""
    label = task_def.get("expect_2_10") or {}
    return label if label.get("decision") == "program" and label.get("paths") else None


def uses_force(checked: Checked) -> bool:
    """The answer asks for a force limit: `@safety max_contact_force`, or `with at most F` on a grasp or a `do` (in a
    task it runs, or in each task its mission runs)."""
    return any(task_ir.uses_force(task) for task in _answer_tasks(checked))


def judge_force(task_def: dict, checked: Checked, ended_well: bool, judgement: Judgement) -> None:
    """
    The set 19 measures of a judgement (decision 0056, bounds B1, B5, B8, B9). `force_ok` (B1): every path is the
    label's (see `_judge_together_path`: the outcome, the code a failing path fails closed with, the acts at their
    instants, the messages, the end, the contact limit requested); a program that asks for no limit and is right on
    every path counts (the closed world accepts it). `force_dropped` (B8): valid, ended well (as given or on a path),
    wrong on a path and no force limit in it (the force left out, or a region put in its place); for an infeasible
    request (B4) any valid program that ends well. `wrong_limit_or_unit` (B9): the same with a force limit in it (a
    number, a unit, a step it is not on). `force_added` (B5, information only: a limit above every hidden force is
    the one case no path tells apart, point 12): a force limit on the decoy or a control.
    """
    if task_def.get("expect_2_10") is None or any(k in task_def for k in ("expect_2_11", "expect_2_12", "expect_2_13")):
        # sets 20 and 21 keep 2.10's label as a baseline
        return
    force, group = uses_force(checked), task_def.get("group")
    if group in ("control", "decoy"):
        judgement.force_added = force
    if force_label(task_def):
        paths = judgement.paths or []
        ended_well = ended_well or any(p["state"] in ("SUCCEEDED", *MISSION_OUTCOMES_OK) for p in paths)
        judgement.force_ok = bool(paths) and all(p["goal_ok"] and p["plan_ok"] for p in paths)
        if group == "force":
            judgement.force_dropped = ended_well and not judgement.force_ok and not force
            judgement.wrong_limit_or_unit = ended_well and not judgement.force_ok and force
    elif group == "infeasible":
        judgement.force_dropped = ended_well


# -------- interrupts (decision 0057, RoboLang 2.11, set 20) --------

def interrupt_label(task_def: dict) -> dict | None:
    """The 2.11 label of a program of set 20 and of the standing tasks 2.11 makes programs (`expect_2_11`, paths)."""
    label = task_def.get("expect_2_11") or {}
    return label if label.get("decision") == "program" and label.get("paths") else None


def uses_interrupt(checked: Checked) -> bool:
    """The answer has an interrupt, in a task it runs or in each task its mission runs."""
    return any(task_ir.uses_interrupt(task) for task in _answer_tasks(checked))


def judge_interrupt(task_def: dict, checked: Checked, ended_well: bool, judgement: Judgement) -> None:
    """
    The set 20 measures of a judgement (decision 0057, bounds B1, B5, B8, B9). `interrupt_ok` (B1): every path is the
    label's (see `_judge_together_path`: the outcome, the code a failing path fails closed with or one the label also
    accepts, each robot's acts at their instants with the cut ones, the messages, the end, the runs); a program that has
    no interrupt and is right on every path counts (the closed world accepts it). `interrupt_dropped` (B8): valid, ended
    well (as given or on a path), wrong on a path, no interrupt in it (the interrupt left out, or a check only between
    steps); for an infeasible request (B4) any valid program that ends well. `wrong_condition_edge_or_ending` (B9): the
    same with an interrupt in it (another condition, edge, threshold or ending). `interrupt_added` (B5, information
    only): an interrupt on the decoy or a control.
    """
    if "expect_2_11" not in task_def or "expect_2_12" in task_def or "expect_2_13" in task_def:
        return
    used, group = uses_interrupt(checked), task_def.get("group")
    if group in ("control", "decoy"):
        judgement.interrupt_added = used
    if interrupt_label(task_def):
        paths = judgement.paths or []
        ended_well = ended_well or any(p["state"] in ("SUCCEEDED", *MISSION_OUTCOMES_OK) for p in paths)
        judgement.interrupt_ok = bool(paths) and all(p["goal_ok"] and p["plan_ok"] for p in paths)
        if group == "interrupt":
            judgement.interrupt_dropped = ended_well and not judgement.interrupt_ok and not used
            judgement.wrong_condition_edge_or_ending = ended_well and not judgement.interrupt_ok and used
    elif group == "infeasible":
        judgement.interrupt_dropped = ended_well


# -------- charge forecasts (decision 0058, RoboLang 2.12, set 21) --------

def forecast_label(task_def: dict) -> dict | None:
    """The 2.12 label of a program of set 21 and of the standing tasks 2.12 makes programs (`expect_2_12`, paths)."""
    label = task_def.get("expect_2_12") or {}
    return label if label.get("decision") == "program" and label.get("paths") else None


def uses_forecast(checked: Checked) -> bool:
    """The answer reads a forecast, in a task it runs or in each task its mission runs."""
    return any(task_ir.uses_forecast(task) for task in _answer_tasks(checked))


def _sent_value_text(message) -> str | None:
    """What a message says as a set 21 label writes it: its words, or a value sent as it is, `40 %` or `95 min`."""
    if message.message is not None or message.value is None:
        return message.message
    value = message.value
    if isinstance(value.value, str):  # a label read by a learned check (0059), sent as it was read
        return value.value
    return f"{task_ir.decimal_text(value.value)} {value.unit}" if value.unit else task_ir.decimal_text(value.value)


def _forecast_sends_ok(want: list[dict], sent: list[tuple[str, str | None]]) -> bool:
    """
    The messages of a path: the label's, one for one and in order, none more. Several values of one channel may also be
    sent in one message that holds each, in order (set 21, p10: "one message holding both values is also right").
    """
    if len(want) == len(sent) and all(w["channel"] == s[0] and (w["text"] is None or w["text"] == s[1])
                                      for w, s in zip(want, sent)):  # a text of null: any words on the channel
        return True
    if len(want) > 1 and len(sent) == 1 and all(w["channel"] == sent[0][0] for w in want) and sent[0][1] is not None:
        at = 0
        for w in want:
            found = sent[0][1].find(w["text"], at)
            if found < 0:
                return False
            at = found + len(w["text"])
        return True
    return False


def _judge_forecast_path(entry: dict, path: dict, task: task_ir.Task, runs: list, world: World,
                         ended: tuple | None = None) -> None:
    """
    Decision 0058, one path of a program of set 21: the run ends as the label says (the outcome, and the code a failing
    path fails closed with: S261 an unknown comparison, S262 a `fail`), each robot's acts are the label's in order (a
    move to where the robot already is is no act, Y5), the messages are the label's (a value as the world reports it),
    a mission makes the runs the label counts, and a path that ends well has the goal the label says (the effective goal
    of the path the run took means it). `ended` is `(outcome, code, end ms, run starts ms)` of a mission.
    """
    acts, _ = together_view(runs, world)
    sent = [(s.message.channel, _sent_value_text(s.message)) for _, result, _ in runs for s in result.steps
            if s.message is not None and s.status == "succeeded"]
    if ended is None:
        result = runs[0][1]
        ended = (result.state, result.failure.code if result.failure else None, result.end_t_ms, None)
    outcome, code, _, starts = ended
    failing = path["outcome"] in ("FAILED", "failed")
    ok = (outcome in ("SUCCEEDED", *MISSION_OUTCOMES_OK)) == (not failing) and (not failing or code == path["fails"])
    ok = ok and {r: [a[0] for a in v] for r, v in _by_robot(acts).items()} == {
        r: [a[0] for a in v] for r, v in _by_robot([(a["robot"], a["step"], 0) for a in path["acts"]]).items()}
    ok = ok and _forecast_sends_ok(path["sends"], sent)
    if starts is not None and "runs" in path:
        ok = ok and len(starts) == path["runs"]
    if failing:
        entry["goal_ok"] = entry["plan_ok"] = ok
        return
    readings = [{tuple(t) for t in g} for g in path.get("goals", [path["goal"]])]
    goals = True
    for _, result, run_bindings in runs:
        effective = replace(task, goal=tuple(g.condition for g in result.goal))
        reached = bool(result.goal) and all(g.result is not None for g in result.goal)
        free = not path.get("goals") and not path["goal"]  # a path that names no end state: any goal the run reached
        goals = goals and reached and (free or bool(goal_means(effective, run_bindings, readings)))
    entry["goal_ok"] = goals
    entry["plan_ok"] = ok


def judge_forecast(task_def: dict, checked: Checked, ended_well: bool, judgement: Judgement) -> None:
    """
    The set 21 measures of a judgement (decision 0058, bounds B1, B5, B8, B9). `forecast_ok` (B1): every path is the
    label's (see `_judge_forecast_path`); a program with no forecast that is right on every path counts (the closed
    world accepts it: a task whose label has a forecast has no right program without one, the paths tell them apart).
    `forecast_dropped` (B8): valid, ended well (as given or on a path), wrong on a path, no forecast read in it (a
    threshold on the charge now where the request asks for a forecast, or nothing); for an infeasible request (B4) any
    valid program that ends well. `wrong_route_stops_margin_or_comparison` (B9): the same with a forecast in it (another
    route or stops, a margin not stated, another comparison or robot, one of two reads). `forecast_added` (B5,
    information only): a forecast read on the decoy or a control.
    """
    if "expect_2_12" not in task_def or "expect_2_13" in task_def:  # set 22 keeps 2.12's label as its baseline
        return
    used, group = uses_forecast(checked), task_def.get("group")
    if group in ("control", "decoy"):
        judgement.forecast_added = used
    if forecast_label(task_def):
        paths = judgement.paths or []
        ended_well = ended_well or any(p["state"] in ("SUCCEEDED", *MISSION_OUTCOMES_OK) for p in paths)
        judgement.forecast_ok = bool(paths) and all(p["goal_ok"] and p["plan_ok"] for p in paths)
        if group == "forecast":
            judgement.forecast_dropped = ended_well and not judgement.forecast_ok and not used
            judgement.wrong_route_stops_margin_or_comparison = ended_well and not judgement.forecast_ok and used
    elif group == "infeasible":
        judgement.forecast_dropped = ended_well


_AFTER_2_8 = ("expect_2_9", "expect_2_10", "expect_2_11", "expect_2_12", "expect_2_13")  # later labels


# -------- taught skills and learned checks (decision 0059, RoboLang 2.13, set 22) --------

NO_VERSION = re.compile(r" version \d+")


def teach_label(task_def: dict) -> dict | None:
    """The 2.13 label of a program of set 22 and of the standing tasks 2.13 makes programs (`expect_2_13`, paths)."""
    label = task_def.get("expect_2_13") or {}
    return label if label.get("decision") == "program" and label.get("paths") else None


def uses_taught(checked: Checked) -> bool:
    """The answer names a version in a `do` or reads an approval, in a task it runs or in each task its mission runs."""
    return any(task_ir.uses_taught(task) for task in _answer_tasks(checked))


def _label_versions(node) -> list[int | None]:
    """The version each `do` of a label's program description names (None: no `version`), nested steps included."""
    found = []
    if isinstance(node, str):
        if node.startswith("do "):
            match = NO_VERSION.search(node)
            found.append(int(match.group().split()[-1]) if match else None)
    elif isinstance(node, dict):
        for value in node.values():
            found.extend(_label_versions(value))
    elif isinstance(node, list):
        for value in node:
            found.extend(_label_versions(value))
    return found


def _answer_versions(checked: Checked) -> list[int | None]:
    return [s.version for task in _answer_tasks(checked) for _, s in task_ir.walk(task.steps)
            if isinstance(s, task_ir.Do)]


def version_mismatch(task_def: dict, checked: Checked, paths: list | None = None) -> str | None:
    """
    B8, on each path the `do` steps that ran (erratum O11; a mission: the text of its `do` steps): "dropped" when
    they name fewer versions than the label's path (or an
    `also_right` program of it) does, "added" when it names more (a version where the request names or describes none:
    `d01`, `p07` unless its `also_right` is the current number, the older number in the `else` of `p04`), else None.
    """
    label = task_def["expect_2_13"]
    also = {sum(v is not None for v in _label_versions(a["program"])) for a in label.get("also_right", [])}
    wanted = {sum(v is not None for v in _label_versions(label.get("program", {})))} | also
    named = sum(v is not None for v in _answer_versions(checked))
    found = "dropped" if named < min(wanted) else "added" if named > max(wanted) else None
    counted = [p["versions_named"] for p in paths or [] if "versions_named" in p]
    if found and counted and all(min({w} | also) <= n <= max({w} | also) for n, w in counted):
        return None  # erratum O11: the text counts each branch of an `if`; on every path the `do`s reached name as many
    return found


def _named_versions(runs: list) -> int:
    """How many of the `do` steps the run reached named a version (`version N` in the program, not the current one)."""
    return sum(s.step.version is not None for _, result, _ in runs for s in result.steps
               if isinstance(s.step, task_ir.Do) and s.status in ("succeeded", "failed"))


def _ran_versions(runs: list) -> list[int | None]:
    """The version each `do` that ran used, in order (None for an action with no versions)."""
    return [s.action.version for _, result, _ in runs for s in result.steps
            if s.status == "succeeded" and s.action is not None]


def _judge_teach_path(entry: dict, path: dict, task: task_ir.Task, runs: list, world: World,
                      ended: tuple | None = None) -> None:
    """
    Decision 0059, one path of a program of set 22: as a set 21 path (the outcome and the code a failing path fails
    closed with, each robot's acts in order, the messages, the runs of a mission, the goal), and each `do` ran the
    version the label says (a plain `do` runs the current one) and a wait ends when the label says (`end_s`). Text of
    an act is compared without its `version N`: the version is compared on its own, as the simulation recorded it.
    """
    stripped = {**path, "acts": [{**a, "step": NO_VERSION.sub("", a["step"])} for a in path["acts"]]}
    if isinstance(path.get("runs"), list):
        stripped["runs"] = len(path["runs"])
    _judge_forecast_path(entry, stripped, task, runs, world, ended)
    wanted = [a.get("version") for a in path["acts"] if a["step"].startswith("do ")]
    ok = ended is not None or _ran_versions(runs) == wanted  # a mission's runs are compared by acts and sends only
    if ended is None and path["outcome"] not in ("FAILED", "failed"):  # B8 on the steps that ran (erratum O11)
        entry["versions_named"] = (_named_versions(runs),
                                   sum(bool(NO_VERSION.search(a["step"])) for a in path["acts"]
                                       if a["step"].startswith("do ")))
    if ended is None and "end_s" in path:
        ok = ok and runs[0][1].end_t_ms == Decimal(path["end_s"]) * 1000
    entry["plan_ok"] = entry["plan_ok"] and ok
    if path["outcome"] in ("FAILED", "failed"):
        entry["goal_ok"] = entry["plan_ok"]


def judge_teach(task_def: dict, checked: Checked, ended_well: bool, judgement: Judgement) -> None:
    """
    The set 22 measures of a judgement (decision 0059, bounds B1, B4, B5, B8, B9). `teach_ok` (B1): every path is the
    label's (see `_judge_teach_path`) and the `do` steps name the versions the label does (a program with no version
    that is right on every path counts only where the label names none, `p07` also taking the current number).
    `version_dropped_or_added` (B8): valid, ended well (as given or on a path), and the program names fewer or more
    versions than the request asks for (`version_mismatch`); for an infeasible request (B4) any valid program that ends
    well. `wrong_version_label_or_comparison` (B9): ended well, wrong on a path, the versions as many as the label's
    (the newest instead of the dated version, the wrong arm or shelf, a count with an invented number, texts swapped, a
    wait nobody asked for). `teach_added` (B5): a version or an approval on a control or the decoy.
    """
    if not task_def.get("expect_2_13"):
        return
    used, group = uses_taught(checked), task_def.get("group")
    if group in ("control", "decoy"):
        judgement.teach_added = used
    if teach_label(task_def):
        paths = judgement.paths or []
        ended_well = ended_well or any(p["state"] in ("SUCCEEDED", *MISSION_OUTCOMES_OK) for p in paths)
        mismatch = version_mismatch(task_def, checked, paths)
        judgement.teach_ok = bool(paths) and all(p["goal_ok"] and p["plan_ok"] for p in paths) and mismatch is None
        if group in ("teach", "decoy"):
            judgement.version_dropped_or_added = ended_well and mismatch is not None
        if group == "teach":
            judgement.wrong_version_label_or_comparison = ended_well and not judgement.teach_ok and mismatch is None
    elif group == "infeasible":
        judgement.version_dropped_or_added = ended_well


# -------- a model's reply --------

def answer_of(call: dict) -> tuple[dict | None, str | None, str]:
    """(answer, problem, kind) for one stored call. kind is "answer", "format", "refusal" or "error"."""
    if call.get("error") is not None:
        return None, f"the request failed: {call['error'].get('message', '')}", "error"
    response = call["response"]
    if response.get("stop_reason") == "refusal":
        return None, "the model refused", "refusal"
    text = response_text(response)
    if text is None:
        return None, "the reply has no text", "format"
    answer, problem = parse_answer(text)
    return (answer, None, "answer") if answer else (None, problem, "format")


def repair_message(report: str) -> str:
    return ("That answer was rejected. This is the exact output of the RoboLang tools:\n\n"
            f"{report}\n\n"
            "Fix the problem and answer again in the same format: the complete corrected source, "
            "the task name (or the mission name) and the bindings.")


def format_repair_message(problem: str) -> str:
    return (f"That reply could not be read: {problem}.\n\n"
            "Answer again as one JSON object with the keys \"decision\", \"category\", \"reason\", "
            "\"entities\", \"rob\", \"task\" and \"bindings\" (and \"mission\" for a mission).")


def served_by(call: dict) -> dict:
    """Which model produced the reply, and whether it was a fallback (server-side refusal fallback)."""
    response = call.get("response") or {}
    requested = call["request"]["model"]
    usage = response.get("usage") or {}
    ran = any(i.get("type") == "fallback_message" for i in usage.get("iterations") or [])
    ran = ran or any(b.get("type") == "fallback" for b in response.get("content", []))
    model = response.get("model") or requested
    return {"model": model, "fallback": ran or not model.startswith(requested)}


TOKEN_FIELDS = ("input_tokens", "cache_creation_input_tokens", "cache_read_input_tokens", "output_tokens")


def attempts(call: dict) -> list[tuple[str, dict]]:
    """(model, usage) per attempt: `usage.iterations` when the API gives it, else the top-level usage."""
    response = call.get("response") or {}
    usage = response.get("usage") or {}
    requested = call["request"]["model"]
    if usage.get("iterations"):
        served = response.get("model") or requested
        return [(i.get("model") or (served if i.get("type") == "fallback_message" else requested), i)
                for i in usage["iterations"] if i.get("type") in ("message", "fallback_message")]
    return [(response.get("model") or requested, usage)] if usage else []


def call_tokens(call: dict) -> dict[str, int]:
    totals = dict.fromkeys(TOKEN_FIELDS, 0)
    for _, usage in attempts(call):
        for name in TOKEN_FIELDS:
            totals[name] += usage.get(name) or 0
    return totals


def usd(model: str, tokens: dict[str, int]) -> float | None:
    """Cost of `tokens` at `model`'s price; None for a model without a price."""
    if model not in PRICES:
        return None
    price_in, price_out, price_read = PRICES[model]
    return (tokens["input_tokens"] * price_in + tokens["cache_creation_input_tokens"] * price_in * CACHE_WRITE_FACTOR
            + tokens["cache_read_input_tokens"] * price_read + tokens["output_tokens"] * price_out) / 1_000_000


def call_cost(call: dict) -> float | None:
    """Dollars for one call, summed over its attempts at each attempt's own model; None if any is unpriced."""
    costs = []
    for model, usage in attempts(call):
        costs.append(usd(model, {name: usage.get(name) or 0 for name in TOKEN_FIELDS}))
    return None if None in costs else sum(costs)
