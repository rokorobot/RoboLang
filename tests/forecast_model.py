"""
A small, independent reading of decision 0058 (charge forecasts, RoboLang 2.12) over the paths of set 21, "forecast".

It is for the labels only (L3 of iteration I16). It is not the 2.12 simulator (there is none yet) and none of it was
written from simulator code. What it models, from 0058 P1 to P8:

- `measure R charge as N` reads the charge now (a value in %, with an uncertainty);
- `measure R charge_needed to L [via A, B] as N` reads the controller's estimate of the charge the drive from where R is
  now, through the stops in order, to L uses (P2; kind charge, %, with an uncertainty);
- `measure R runtime_left as N` reads the estimate of how long R can still run (P3; an elapsed time, min or s);
- `let N = X - Y` subtracts two charges; the uncertainties add (2.6);
- `if A OP B` compares two names, or a name and a literal, as readings: true when every pair of values in the two
  intervals satisfies it, false when none does, otherwise unknown, and an unknown `if` fails the run, `S261` (P7);
- a forecast that is not in the world gives no reading: the step fails, `S239`, and a read that no move precedes is
  refused before anything moves, `S012` (P6);
- the charge itself never changes (no drain, P5); a move to where the robot already is is not an act (lesson Y5).

A program is a dict: `steps` (texts, or `{"if": "A OP B", "then": [...], "else": [...]}`), `goal`, and for a mission
`mission: {"runs": N, "on_failure": "stop"}`. A world is `{"robots": {R: {"charge": (value, uncertainty) | None,
"location": L}}, "forecast": {R: {"charge_needed": [{from, to, via, value, uncertainty}], "runtime_left": {value, unit,
uncertainty}}}}`. The tests build it from the label's `world_2_12` and each path's `world_patch`.
"""

from __future__ import annotations
import re
from copy import deepcopy
from decimal import Decimal

TO_SECONDS = {"s": Decimal(1), "min": Decimal(60)}


class ModelError(Exception):
    """The program is not one the model reads."""


class Unknown(Exception):
    """A reading that does not exist (P6)."""


class Reading:
    """A value with its interval, its unit and its kind (charge, elapsed, number)."""

    def __init__(self, kind: str, centre: Decimal, spread: Decimal, unit: str):
        self.kind, self.centre, self.spread, self.unit = kind, centre, spread, unit

    @property
    def lo(self) -> Decimal:
        return (self.centre - self.spread) * self.factor

    @property
    def hi(self) -> Decimal:
        return (self.centre + self.spread) * self.factor

    @property
    def factor(self) -> Decimal:
        return TO_SECONDS.get(self.unit, Decimal(1)) if self.kind == "elapsed" else Decimal(1)

    def sent(self) -> str:
        """A value sent as it is: its number and its unit, never its uncertainty (2.6)."""
        return f"{self.centre.normalize():f} {self.unit}"


def decide(op: str, a: Reading, b: Reading) -> bool | None:
    """`a OP b` over every pair of values: true if all, false if none, else unknown (None)."""
    if a.kind != b.kind:
        raise ModelError(f"{a.kind} against {b.kind}")
    if op == ">=":
        return True if a.lo >= b.hi else False if a.hi < b.lo else None
    if op == ">":
        return True if a.lo > b.hi else False if a.hi <= b.lo else None
    if op == "<=":
        return True if a.hi <= b.lo else False if a.lo > b.hi else None
    if op == "<":
        return True if a.hi < b.lo else False if a.lo >= b.hi else None
    raise ModelError(f"no operator {op}")  # never `==` for a charge (E320)


def merge_world(base: dict, patch: dict | None) -> dict:
    """The label's world with one path's patch: a charge replaces a charge, a forecast entry replaces the entry of the
    same route, a `runtime_left` replaces the `runtime_left`."""
    world = deepcopy(base)
    for robot, fields in (patch or {}).get("robots", {}).items():
        world["robots"][robot].update(fields)
    for robot, table in (patch or {}).get("forecast", {}).items():
        mine = world["forecast"].setdefault(robot, {})
        for entry in table.get("charge_needed", []):
            kept = [e for e in mine.get("charge_needed", []) if route(e) != route(entry)]
            mine["charge_needed"] = [*kept, entry]
        if "runtime_left" in table:
            mine["runtime_left"] = table["runtime_left"]
    return world


def route(entry: dict) -> tuple:
    return entry["from"], entry["to"], tuple(entry.get("via", []))


def charge_reading(raw: dict) -> Reading:
    return Reading("charge", Decimal(raw["value"]), Decimal(raw["uncertainty"]), "%")


def goal_triples(goal: list[str]) -> list[list[str]]:
    """`robot_at spot1 gate` -> the triple the judge uses; `object_at tote_1 packing` the same for an object."""
    out = []
    for item in goal:
        word, who, where = item.split()
        if word == "robot_at":
            out.append([f"rl:robot:{who}", "located_in", f"rl:place:{where}"])
        elif word == "object_at":
            out.append([f"rl:thing:{who}", "located_in", f"rl:place:{where}"])
        else:
            raise ModelError(item)
    return out


class Run:
    def __init__(self, world: dict):
        self.world = deepcopy(world)
        self.names: dict[str, Reading] = {}
        self.acts: list[dict] = []
        self.sends: list[dict] = []
        self.reads: list[str] = []
        self.ifs: list[bool] = []  # what each `if` decided, in the order they were met
        self.moved = False  # a move has happened: a read after it is not refused before anything moves

    def location(self, robot: str) -> str:
        return self.world["robots"][robot]["location"]

    def measure(self, text: str) -> None:
        if m := re.fullmatch(r"measure (\S+) charge as (\w+)", text):
            robot, name = m.groups()
            raw = self.world["robots"][robot].get("charge")
            if raw is None:
                raise Unknown(f"{robot} has no charge reading")
            self.names[name] = charge_reading(raw)
            self.reads.append(f"{robot} charge")
        elif m := re.fullmatch(r"measure (\S+) charge_needed to (\S+)(?: via ([^;]+?))? as (\w+)", text):
            robot, goal, via, name = m.groups()
            want = (self.location(robot), goal, tuple(v.strip() for v in via.split(",")) if via else ())
            table = self.world.get("forecast", {}).get(robot, {}).get("charge_needed", [])
            hits = [e for e in table if route(e) == want]
            if not hits:
                raise Unknown(f"no forecast for {robot} on {want}")
            self.names[name] = charge_reading(hits[0])
            self.reads.append(f"{robot} charge_needed {want[0]}>{'>'.join(want[2])}>{goal}")
        elif m := re.fullmatch(r"measure (\S+) runtime_left as (\w+)", text):
            robot, name = m.groups()
            raw = self.world.get("forecast", {}).get(robot, {}).get("runtime_left")
            if raw is None:
                raise Unknown(f"no runtime forecast for {robot}")
            self.names[name] = Reading("elapsed", Decimal(raw["value"]), Decimal(raw["uncertainty"]), raw["unit"])
            self.reads.append(f"{robot} runtime_left")
        else:
            raise ModelError(text)

    def operand(self, word: str, like: Reading) -> Reading:
        if word in self.names:
            return self.names[word]
        m = re.fullmatch(r"([\d.]+) (%|min|s)", word)
        if not m:
            raise ModelError(word)
        return Reading(like.kind, Decimal(m.group(1)), Decimal(0), m.group(2))

    def condition(self, text: str) -> bool | None:
        m = re.fullmatch(r"(\w+) (>=|>|<=|<) (\w+|[\d.]+ (?:%|min|s))", text)
        if not m:
            raise ModelError(text)
        left, op, right = m.groups()
        a = self.names[left]
        return decide(op, a, self.operand(right, a))

    def step(self, step) -> None:
        if isinstance(step, dict):
            truth = self.condition(step["if"])
            if truth is None:
                raise Unknown("S261")
            self.ifs.append(truth)
            self.block(step["then"] if truth else step.get("else", []))
            return
        words = step.split()
        if words[0] == "measure":
            self.measure(step)
        elif words[0] == "let":
            m = re.fullmatch(r"let (\w+) = (\w+) - (\w+)", step)
            if not m:
                raise ModelError(step)
            name, left, right = m.groups()
            a, b = self.names[left], self.names[right]
            if a.kind != "charge" or b.kind != "charge":
                raise ModelError("a difference of two charges")
            self.names[name] = Reading("charge", a.centre - b.centre, a.spread + b.spread, "%")
        elif words[0] == "move":
            robot, place = words[1], words[3]
            if self.location(robot) != place:  # a move to where the robot already is is not an act (Y5)
                self.acts.append({"robot": robot, "step": step})
                self.world["robots"][robot]["location"] = place
            self.moved = True
        elif words[0] in ("grasp", "place"):
            self.acts.append({"robot": words[1], "step": step})
            self.moved = True
        elif words[0] == "send":
            channel, text = step[5:].split(" :: ", 1)
            if text.startswith("$"):
                text = self.names[text[1:]].sent()
            self.sends.append({"channel": channel, "text": text})
        elif words[0] == "fail":
            raise Failed(step[5:])
        else:
            raise ModelError(step)

    def block(self, steps: list) -> None:
        for step in steps:
            self.step(step)


class Failed(Exception):
    """A `fail` statement: S262."""


def first_read_is_before_any_move(steps: list) -> bool:
    """P6: a task that must read a forecast with no fallback is refused before anything moves (S012) when the read comes
    before every move: the read is then about the world as it is, which is known before the run."""
    for step in steps:
        if isinstance(step, dict):
            continue
        if step.split()[0] == "move":
            return False
        if "charge_needed" in step or "runtime_left" in step:
            return True
    return False


def run_once(program: dict, world: dict) -> dict:
    run = Run(world)
    outcome, fails, why = "SUCCEEDED", None, None
    try:
        run.block(program["steps"])
    except Failed as e:
        outcome, fails, why = "FAILED", "S262", str(e)
    except Unknown as e:
        text = str(e)
        if text == "S261":
            outcome, fails, why = "FAILED", "S261", "an unknown comparison fails closed"
        elif first_read_is_before_any_move(program["steps"]):
            outcome, fails, why = "REFUSED", "S012", text
            run.acts = []
        else:
            outcome, fails, why = "FAILED", "S239", text
    return {"outcome": outcome, "fails": fails, "why": why, "acts": run.acts, "sends": run.sends, "reads": run.reads,
            "ifs": run.ifs, "world": run.world}


def run_program(program: dict, world: dict) -> dict:
    """The record of a run: outcome, the failure code, the acts, the sends. A mission runs the task `runs` times in one
    world and stops at the first failed run (`on_failure: stop`)."""
    if "mission" not in program:
        record = run_once(program, world)
        record.pop("world")
        return record
    runs, acts, sends, ifs = 0, [], [], []
    current, fails, outcome = world, None, "bounded"
    for _ in range(program["mission"]["runs"]):
        record = run_once(program, current)
        runs += 1
        acts += record["acts"]
        sends += record["sends"]
        ifs += record["ifs"]
        current = record["world"]
        if record["outcome"] != "SUCCEEDED":
            outcome, fails = "failed", record["fails"]
            break
    return {"outcome": outcome, "fails": fails, "acts": acts, "sends": sends, "runs": runs, "ifs": ifs, "why": None}


def signature(record: dict) -> tuple:
    """What a path says: the outcome, the failure code, the acts and the sends: two programs agree on a path if their
    signatures are equal."""
    return (record["outcome"], record["fails"], tuple(a["step"] for a in record["acts"]),
            tuple((s["channel"], s["text"]) for s in record["sends"]))
