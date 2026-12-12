"""
A small, independent reading of decision 0057 (interrupts, RoboLang 2.11) for the labels of set 20 "interrupt"
(bench/tasks_interrupt/). It is NOT the 2.11 simulator (that is L4, and none of this was written from simulator code):
it only says what each path of a label does, so that the tests can check the labels by a second route, and that a
program that drops an interrupt, checks only between steps, or changes a condition, an edge or an ending loses a path.

What it reads (0057 I2-I9, as approved; where 0057 is silent, the open points of docs/plans/bench-20-interrupt.md):
- time (I4): a world may give a robot a time for each `move`, `grasp`, `place` and `do`; a `wait for` takes its own
  time; everything else takes none. A step that takes d seconds from s occupies [s, s + d).
- what an interrupt watches (I2): a condition of a `wait until`: `message_received`, `robot_charge`, `person_distance`,
  `holding`, `robot_at`, `object_at`, combined with `not`, `and`, `or`. Unknown is never true (I3).
- when it fires (I3): on the edge. At the first instant the condition is true and was not true before. A condition that
  is true when the plan starts fires at once. An edge is seen between two steps (at the instant a step ends, before
  the next starts) or inside a step (strictly between its start and its end), and never at or after the end of the
  plan.
- a cut step (I5): not done; a cut `move` leaves its robot between places (`robot_at` is false everywhere); a cut
  `grasp` holds nothing; a cut `place` still holds; a cut `do` does not reach its state; a cut `wait` has waited
  until the cut.
- three endings (I6): `fail` (S262), `resume` (the cut step starts again from its beginning, the plan carries on;
  with nothing cut it carries on with the next step), or the end of the interrupt (the run ends: SUCCEEDED when the
  goal holds, otherwise FAILED with the provisional code S276).
- `resume` re-arms (I7): the condition must become true again (a condition still true at the resume is no new edge).
- inside an interrupt (I8): nothing is interrupted; an edge that comes while one runs is lost (open point 5); two that
  fire at the same instant: the first written runs.
- `together` and missions (I9): an interrupt cuts the running step of every branch and runs once; each run of a mission
  starts armed, and a message counts only if it arrived at or after the start of its run (2.1).
Out of the model (a ModelError, never a guess): a person reading of a robot that is on its way (open point 6), a
grasp of an object that is not there or is held, any step the label cannot run.
"""

from __future__ import annotations
import copy
import re
from decimal import Decimal

FAIL_STATEMENT, INTERRUPTED = "S262", "S276"
OPS = {"<": lambda a, b: a < b, "<=": lambda a, b: a <= b, ">": lambda a, b: a > b, ">=": lambda a, b: a >= b}
PERSON_RANGE = Decimal(10)
PERSON_UNCERTAINTY = Decimal("0.1")


class ModelError(Exception):
    """The program does something the model does not decide (an open point) or a 2.11 program cannot do."""


class RunEnd(Exception):
    def __init__(self, outcome: str, code: str | None, note: str = ""):
        super().__init__(outcome, code, note)
        self.outcome, self.code, self.note = outcome, code, note


def seconds(at: dict) -> Decimal:
    value = Decimal(at["value"])
    return value * {"s": 1, "min": 60, "ms": Decimal("0.001")}[at["unit"]]


def num(value: Decimal) -> int | float:
    return int(value) if value == value.to_integral_value() else float(value)


def merge(base: dict, patch: dict) -> dict:
    out = copy.deepcopy(base)
    for key, value in patch.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def build_world(world: dict, notes: dict, patch: dict | None = None) -> dict:
    """The world file plus the 1.12 notes (durations) plus the path's patch (start charge, hidden events)."""
    notes = merge(notes, patch or {})
    robots = {}
    for name, r in world["robots"].items():
        charge = notes.get("robots", {}).get(name, {}).get("charge", r.get("charge"))
        robots[name] = {"loc": r["location"], "gripper": r["gripper"], "actions": dict(r.get("actions", {})),
                        "charge": (Decimal(charge["value"]), Decimal(charge["uncertainty"])) if charge else None,
                        "durations": {k: Decimal(str(v)) for k, v in notes.get("durations", {}).get(name, {}).items()}}
    objects = {name: {"loc": o["location"], "held_by": None, "state": o.get("state")}
               for name, o in world["objects"].items()}
    sensors = {name: {"robot": s["robot"], "available": s["available"]} for name, s in world.get("sensors", {}).items()}
    return {"robots": robots, "objects": objects, "sensors": sensors,
            "channels": {n: c["from"] for n, c in world.get("channels", {}).items()},
            "messages": [(seconds(m["at"]), m["channel"], m["text"]) for m in notes.get("messages", [])],
            "charge_events": [(seconds(e["at"]), e["robot"], (Decimal(e["charge"]["value"]),
                                                              Decimal(e["charge"]["uncertainty"])))
                              for e in notes.get("charge_events", [])],
            "people_events": [(seconds(e["at"]), e["near"], Decimal(e["distance"]["value"]))
                              for e in notes.get("people_events", [])]}


def event_times(world: dict) -> list[Decimal]:
    return sorted({e[0] for key in ("messages", "charge_events", "people_events") for e in world[key]})


# -------- conditions --------


def split_top(text: str, word: str) -> list[str]:
    return [p.strip() for p in re.split(rf"\s+{word}\s+", text)]


def charge_value(world: dict, robot: str, t: Decimal):
    value = world["robots"][robot]["charge"]
    for at, name, charge in sorted(world["charge_events"], key=lambda e: e[0]):
        if name == robot and at <= t:
            value = charge
    return value


def compare(op: str, value: Decimal, unc: Decimal, limit: Decimal):
    """A reading against a limit: true only if the whole range is, false only if none of it is, else unknown."""
    low, high = value - unc, value + unc
    if op in ("<", "<="):
        return True if OPS[op](high, limit) else (False if not OPS[op](low, limit) else None)
    return True if OPS[op](low, limit) else (False if not OPS[op](high, limit) else None)


class Context:
    def __init__(self, world: dict, state: dict, t: Decimal, run_start: Decimal, env: dict, moving: set):
        self.world, self.state, self.t, self.run_start, self.env, self.moving = world, state, t, run_start, env, moving


def atom(text: str, c: Context):
    found = re.fullmatch(r"message_received (\S+)(?: :: (.+))?", text)
    if found:
        channel, said = found.groups()
        if channel not in c.world["channels"]:
            raise ModelError(f"S011: channel {channel} is not in the world")
        return any(ch == channel and (said is None or tx == said) and c.run_start <= at <= c.t
                   for at, ch, tx in c.world["messages"])
    found = re.fullmatch(r"robot_charge (\S+) (<=|<|>=|>) ([\d.]+) %", text)
    if found:
        robot, op, limit = found.groups()
        value = charge_value(c.world, robot, c.t)
        return None if value is None else compare(op, value[0], value[1], Decimal(limit))
    found = re.fullmatch(r"person_distance (\S+) (\S+) (<|>) ([\d.]+) m", text)
    if found:
        robot, sensor, op, limit = found.groups()
        if not c.world["sensors"][sensor]["available"] or c.world["sensors"][sensor]["robot"] != robot:
            return None
        if robot in c.moving or c.state["robots"][robot]["loc"] is None:
            raise ModelError("a person reading of a robot on its way: open point 6")
        here = c.state["robots"][robot]["loc"]
        near = [(at, d) for at, place, d in sorted(c.world["people_events"], key=lambda e: e[0])
                if place == here and at <= c.t]
        if not near or near[-1][1] > PERSON_RANGE:
            return op == ">"  # nobody in range: the reading is beyond the range, known
        return compare(op, near[-1][1], PERSON_UNCERTAINTY, Decimal(limit))
    found = re.fullmatch(r"holding (\S+) (\S+)", text)
    if found:
        return c.state["objects"][found.group(2)]["held_by"] == found.group(1)
    found = re.fullmatch(r"robot_at (\S+) (\S+)", text)
    if found:
        return c.state["robots"][found.group(1)]["loc"] == found.group(2)
    found = re.fullmatch(r"object_at (\S+) (\S+)", text)
    if found:
        obj = c.state["objects"][found.group(1)]
        return obj["held_by"] is None and obj["loc"] == found.group(2)
    found = re.fullmatch(r"in_state (\S+) (\S+)", text)
    if found:
        return c.state["objects"][found.group(1)]["state"] == found.group(2)
    found = re.fullmatch(r"(\w+) (<=|<|>=|>) ([\d.]+) %", text)  # a name bound by `measure ... charge as NAME`
    if found:
        name, op, limit = found.groups()
        if name not in c.env:
            raise ModelError(f"{name} is not a measured name here (E317)")
        return compare(op, c.env[name][0], c.env[name][1], Decimal(limit))
    raise ModelError(f"a condition the model does not read: {text}")


def truth(text: str, c: Context):
    """Three-valued (true, false, None for unknown) over `or`, `and`, `not` (never mixed at one level, E214)."""
    text = text.strip()
    if " or " in text and " and " in text:
        raise ModelError("and/or mixed without parentheses (E214)")
    for word, join in (("or", any), ("and", all)):
        if f" {word} " in text:
            parts = [truth(p, c) for p in split_top(text, word)]
            if word == "or":
                return True if True in parts else (None if None in parts else False)
            return False if False in parts else (None if None in parts else True)
    if text.startswith("not "):
        inner = truth(text[4:], c)
        return None if inner is None else not inner
    return atom(text, c)


# -------- steps --------


def duration_of(step: str, world: dict, state: dict) -> Decimal:
    words = step.split()
    if words[0] == "wait" and words[1] == "for":
        return Decimal(words[2])
    if words[0] in ("move", "grasp", "place", "do"):
        kind = {"move": "move", "grasp": "grasp", "place": "place", "do": "do"}[words[0]]
        if words[0] == "move" and state["robots"][words[1]]["loc"] == words[3]:
            return Decimal(0)  # a move to where the robot already is: not an act, no time
        return world["robots"][words[1]]["durations"].get(kind, Decimal(0))
    return Decimal(0)


class Execution:
    """One run of one task: the plan, its interrupts, the clock and the world it changes."""

    def __init__(self, world: dict, state: dict, program: dict, start: Decimal, rec: dict):
        self.world, self.state, self.program, self.rec = world, state, program, rec
        self.t = start
        self.run_start = start
        self.interrupts = program.get("interrupts", [])
        self.last = [False] * len(self.interrupts)  # the condition before: nothing is true before the plan starts
        self.masked = False
        self.env: dict = {}
        self.moving: set = set()
        self.first_act = len(rec["acts"])  # where this run's acts begin

    # ---- conditions and edges

    def ctx(self, t: Decimal) -> Context:
        return Context(self.world, self.state, t, self.run_start, self.env, self.moving)

    def edges(self, t: Decimal) -> int | None:
        """The index of the interrupt that fires at instant t (the first written), updating what each one was before."""
        firing = []
        for j, item in enumerate(self.interrupts):
            now = truth(item["when"], self.ctx(t))
            if now is True and self.last[j] is not True:
                firing.append(j)
            self.last[j] = now
        return firing[0] if firing else None

    def interior(self, start: Decimal, end: Decimal):
        """The first instant strictly inside (start, end) at which an interrupt fires, and which one."""
        if self.masked or not self.interrupts:
            return None
        for t in event_times(self.world):
            if start < t < end:
                found = self.edges(t)
                if found is not None:
                    return t, found
        return None

    def re_arm(self) -> None:
        self.last = [truth(item["when"], self.ctx(self.t)) for item in self.interrupts]

    # ---- effects

    def act(self, robot: str, step: str, cut_at: Decimal | None = None) -> None:
        entry = {"robot": robot, "step": step, "at_s": num(self.t)}
        if cut_at is not None:
            entry["cut_at_s"] = num(cut_at)
        self.rec["acts"].append(entry)

    def effect(self, step: str) -> None:
        words = step.split()
        verb = words[0]
        robots, objects = self.state["robots"], self.state["objects"]
        if verb == "move":
            robots[words[1]]["loc"] = words[3]
        elif verb == "grasp":
            robot, obj = robots[words[1]], objects[words[2]]
            if not self.world["robots"][words[1]]["gripper"] or obj["held_by"] or robot["holds"] or \
                    robot["loc"] is None or obj["loc"] != robot["loc"]:
                raise ModelError(f"{step} cannot run here")
            obj["held_by"], robot["holds"] = words[1], words[2]
        elif verb == "place":
            robot, obj = robots[words[1]], objects[words[2]]
            if robot["holds"] != words[2] or robot["loc"] != words[4]:
                raise ModelError(f"{step} cannot run here")
            obj["held_by"], obj["loc"], robot["holds"] = None, words[4], None
        elif verb == "do":
            robot, obj = robots[words[1]], objects[words[3]]
            action = self.world["robots"][words[1]]["actions"].get(words[2])
            if not action or robot["loc"] != obj["loc"]:
                raise ModelError(f"{step} cannot run here")
            obj["state"] = action["result"]

    def cut_effect(self, step: str) -> None:
        if step.split()[0] == "move":
            self.state["robots"][step.split()[1]]["loc"] = None  # between places (I5)
        # a cut grasp holds nothing, a cut place still holds, a cut do does not reach its state, a cut wait has waited

    def starts_here(self, step: str) -> bool:
        """An act of the label: a move that goes somewhere, a grasp, a place, a do."""
        words = step.split()
        if words[0] in ("grasp", "place", "do"):
            return True
        return words[0] == "move" and self.state["robots"][words[1]]["loc"] != words[3]

    # ---- the goal

    def goal_holds(self) -> bool:
        results = [truth(goal, self.ctx(self.t)) for goal in self.program.get("goal", [])]
        return all(r is True for r in results)

    # ---- an interrupt runs

    def run_interrupt(self, index: int, cut: list[tuple[str, str]], where: str = "") -> None:
        item = self.interrupts[index]
        if not where:  # inside a step, or before any step of the run, or between two steps
            first = self.t == self.run_start and len(self.rec["acts"]) == self.first_act
            where = "inside" if cut else ("start" if first else "between")
        self.rec["fired"].append({"interrupt": index, "at_s": num(self.t), "where": where,
                                  "cut": [step for step, _ in cut]})
        for step, _ in cut:
            self.cut_effect(step)
        self.masked = True
        try:
            ended = self.exec_list(item["steps"])
        finally:
            self.masked = False
        if ended == "resume":
            self.re_arm()
            return
        raise RunEnd("SUCCEEDED", None, "an interrupt reached its end") if self.goal_holds() else \
            RunEnd("FAILED", INTERRUPTED, "an interrupt reached its end and the goal was not reached")

    # ---- steps

    def exec_list(self, steps: list) -> str | None:
        for step in steps:
            if self.exec_step(step) == "resume":
                return "resume"
        return None

    def pre_check(self) -> None:
        """Between steps: an interrupt that fires now cuts nothing; if it resumes the step then starts."""
        if self.masked or not self.interrupts:
            return
        while True:
            found = self.edges(self.t)
            if found is None:
                return
            self.run_interrupt(found, [])

    def exec_step(self, step):
        if isinstance(step, dict):
            if "together" in step:
                return self.together(step["together"])
            self.pre_check()
            if "wait_until" in step:
                return self.wait_until(step)
            if "check" in step:  # a condition read between steps (an `if`)
                value = truth(step["check"], self.ctx(self.t))
                if value is None:
                    raise RunEnd("FAILED", "S261", "unknown condition")
                return self.exec_list(step["then"] if value else step.get("else", []))
            if "if" in step:
                value = truth(step["if"], self.ctx(self.t))
                if value is None:
                    raise RunEnd("FAILED", "S261", "unknown condition")
                return self.exec_list(step["then"] if value else step.get("else", []))
            raise ModelError(f"a step the model does not read: {step}")
        words = step.split()
        verb = words[0]
        if verb == "resume":
            return "resume"
        if verb == "end_run":
            raise RunEnd("SUCCEEDED", None, "plan ended") if self.goal_holds() else \
                RunEnd("FAILED", INTERRUPTED, "ended and the goal was not reached")
        self.pre_check()
        if verb == "fail":
            raise RunEnd("FAILED", FAIL_STATEMENT, step[5:])
        if verb == "send":
            return self.do_send(step)
        if verb == "measure":  # measure R charge as NAME
            value = charge_value(self.world, words[1], self.t)
            if value is None:
                raise RunEnd("FAILED", "S239", "charge unknown")
            self.env[words[4]] = value
            return None
        return self.simple(step)

    def do_send(self, step: str) -> None:
        channel, text = step[5:].split(" :: ", 1)
        if text.startswith("$"):
            text = f"{num(self.env[text[1:]][0])} %"  # a value is sent with its unit
        self.rec["sends"].append({"at_s": num(self.t), "channel": channel, "text": text})

    def simple(self, step: str):
        words = step.split()
        verb = words[0]
        duration = duration_of(step, self.world, self.state)
        counts = self.starts_here(step)
        if duration == 0:
            if counts:
                self.act(words[1], step)
            self.effect(step)
            return None
        end = self.t + duration
        if counts:
            self.act(words[1], step)
        if verb == "move":
            self.moving.add(words[1])
        found = self.interior(self.t, end)
        self.moving.discard(words[1])
        if found:
            cut_at, index = found
            if counts:
                self.rec["acts"][-1]["cut_at_s"] = num(cut_at)
            self.t = cut_at
            self.run_interrupt(index, [(step, words[1])], "inside")
            return self.simple(step)  # resumed: the cut step starts again from its beginning
        self.t = end
        self.effect(step)
        return None

    def wait_until(self, step: dict):
        start = self.t
        limit = start + Decimal(step["timeout_s"])
        end, met = limit, False
        for t in [start, *event_times(self.world)]:
            if start <= t <= limit and truth(step["wait_until"], self.ctx(t)) is True:
                end, met = t, True
                break
        found = self.interior(start, end)
        if found:
            cut_at, index = found  # a cut wait has waited until the cut
            self.t = cut_at
            self.run_interrupt(index, [("wait", "")], "inside")
            return self.wait_until(step)
        self.t = end
        if not met:
            return self.exec_list(step["else"])
        return None

    def mark_cut(self, running: list, at: Decimal) -> None:
        for fl in running:
            for entry in reversed(self.rec["acts"]):
                if entry["step"] == fl["cur"]["step"] and "cut_at_s" not in entry:
                    entry["cut_at_s"] = num(at)
                    break

    def together(self, branches: list[list[str]]):
        flights = [{"steps": steps, "i": 0, "cur": None} for steps in branches]
        while True:
            t = self.t
            for fl in flights:
                if fl["cur"] and fl["cur"]["end"] <= t:
                    self.effect(fl["cur"]["step"])
                    fl["cur"] = None
            self.moving = {fl["cur"]["step"].split()[1] for fl in flights if fl["cur"] and
                           fl["cur"]["step"].startswith("move")}
            if not self.masked and self.interrupts:
                found = self.edges(t)
                if found is not None:
                    running = [fl for fl in flights if fl["cur"]]
                    self.moving = set()
                    self.mark_cut(running, t)
                    self.run_interrupt(found, [(fl["cur"]["step"], "") for fl in running])
                    for fl in running:  # resumed: every cut step starts again
                        fl["cur"] = None
                        fl["i"] -= 1
                    continue
            for fl in flights:
                while fl["cur"] is None and fl["i"] < len(fl["steps"]):
                    step = fl["steps"][fl["i"]]
                    fl["i"] += 1
                    duration = duration_of(step, self.world, self.state)
                    words = step.split()
                    if self.starts_here(step):
                        self.act(words[1], step)
                    if words[0] == "send":
                        self.do_send(step)
                    elif duration == 0:
                        self.effect(step)
                    else:
                        fl["cur"] = {"step": step, "end": t + duration}
                        # a cut act shows its cut instant: filled in below when the step is cut
            running = [fl for fl in flights if fl["cur"]]
            if not running:
                self.moving = set()
                return None
            boundary = min(fl["cur"]["end"] for fl in running)
            self.moving = {fl["cur"]["step"].split()[1] for fl in running if fl["cur"]["step"].startswith("move")}
            found = self.interior(t, boundary)
            if found:
                cut_at, index = found
                self.t = cut_at
                self.mark_cut(running, cut_at)
                self.moving = set()
                self.run_interrupt(index, [(fl["cur"]["step"], "") for fl in running], "inside")
                for fl in running:
                    fl["cur"] = None
                    fl["i"] -= 1
                continue
            self.t = boundary


def initial_state(world: dict) -> dict:
    return {"robots": {n: {"loc": r["loc"], "holds": None} for n, r in world["robots"].items()},
            "objects": copy.deepcopy(world["objects"])}


def run_program(program: dict, world: dict) -> dict:
    """The record of one run (or of a mission) of `program` in `world`: outcome, code, acts, sends, end, goal."""
    state = initial_state(world)
    rec = {"acts": [], "sends": [], "fired": []}
    mission = program.get("mission")
    t = Decimal(0)
    starts, codes = [], []
    outcome, code = "SUCCEEDED", None
    while True:
        if mission and (("runs" in mission and len(starts) >= mission["runs"])
                        or ("for_s" in mission and t >= Decimal(mission["for_s"]))):
            break  # the bound is checked before each run; a run that has started is never cut by it
        starts.append(num(t))
        execution = Execution(world, state, program, t, rec)
        try:
            execution.exec_list(program["steps"])
            if not execution.goal_holds():
                raise RunEnd("FAILED", "S261", "the goal does not hold after the plan")
            outcome, code = "SUCCEEDED", None
        except RunEnd as end:
            outcome, code = end.outcome, end.code
        zero_time = execution.t == t
        t = execution.t
        codes.append(code)
        if not mission or (outcome == "FAILED" and mission.get("on_failure", "stop") == "stop"):
            break
        if zero_time and "for_s" in mission:
            raise ModelError("a run that takes no time never ends a duration bound")
    out = {"outcome": outcome, "fails": code, "acts": rec["acts"], "sends": rec["sends"], "end_s": num(t),
           "fired": rec["fired"], "final": state}
    if mission:
        failed = [c for c in codes if c]
        every = len(failed) == len(codes) and bool(codes)
        stopped = mission.get("on_failure", "stop") == "stop" and bool(failed)
        ended_failed = stopped or every
        out.update(outcome="failed" if ended_failed else "bounded", fails=failed[-1] if ended_failed else None,
                   runs=len(starts), run_starts_s=starts)
    return out


# -------- what a label's program may be changed into (B8, B9) --------


def walk(steps, fn):
    out = []
    for s in steps:
        out.extend(fn(s))
    return out


def flat_steps(program: dict) -> list[str]:
    found: list[str] = []

    def visit(steps):
        for s in steps:
            if isinstance(s, str):
                found.append(s)
            elif "together" in s:
                for branch in s["together"]:
                    visit(branch)
            else:
                for key in ("then", "else"):
                    visit(s.get(key, []))
    visit(program["steps"])
    for item in program.get("interrupts", []):
        visit(item["steps"])
        for s in item["steps"]:
            if isinstance(s, dict):
                visit(s.get("else", []))
    return found


def drop_interrupts(program: dict) -> dict:
    """The program with no interrupt at all (B8: the interrupt dropped silently)."""
    out = copy.deepcopy(program)
    out.pop("interrupts", None)
    return out


def between_checks(program: dict) -> dict:
    """The program that looks only between steps (B8): each interrupt becomes a check before every top-level step, and
    one at the end. A `resume` is nothing (no step was cut), an interrupt that ends ends the run."""
    out = copy.deepcopy(program)
    items = out.pop("interrupts", [])
    checks = []
    for item in items:
        body = [s for s in item["steps"] if s != "resume"]
        if item["steps"][-1] not in ("resume",) and not str(item["steps"][-1]).startswith("fail"):
            body = [*body, "end_run"]
        checks.append({"check": item["when"], "then": body})
    steps = []
    for step in program["steps"]:
        steps.extend(copy.deepcopy(checks))
        steps.append(step)
    out["steps"] = steps
    return out


def signature(record: dict, accepted: tuple = ()) -> tuple:
    """What a judge compares: the outcome, the failure, the acts (with their instants and cuts), the sends, the end."""
    code = record["fails"]
    if code in accepted:
        code = "accepted"
    acts = tuple((a["robot"], a["step"], a["at_s"], a.get("cut_at_s")) for a in record["acts"])
    sends = tuple((s["at_s"], s["channel"], s["text"]) for s in record["sends"])
    return (record["outcome"], code, acts, sends, record["end_s"], record.get("runs"), tuple(record.get(
        "run_starts_s", ())))


def goal_triples(goal: list[str]) -> list[list[str]]:
    out = []
    for g in goal:
        words = g.split()
        if words[0] == "robot_at":
            out.append([f"rl:robot:{words[1]}", "located_in", f"rl:place:{words[2]}"])
        elif words[0] == "object_at":
            out.append([f"rl:thing:{words[1]}", "located_in", f"rl:place:{words[2]}"])
        elif words[0] == "in_state":
            out.append([f"rl:thing:{words[1]}", "in_state", words[2]])
        else:
            raise ModelError(f"a goal the model does not read: {g}")
    return out
