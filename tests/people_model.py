"""
A small, independent reading of decision 0055 (X2 to X6) for benchmark set 18, "people" (bench/tasks_people/): a
timeline model of a program that reads the distance to the nearest detected person. It is used by
tests/test_bench_people.py to check the labels of the paths (acts with start times, sends, the readings taken, the end,
the failure) and to run the wrong readings (the person condition dropped, a wrong threshold, a wrong direction). It is
NOT the 2.9 simulator: there is none yet (that is L4). The world is the one the task names (a 2.8 world file) with the
2.9 facts of `expect_2_9.world_2_9` laid over it (sensors that detect people, what a robot honours, `people_events`)
and a path's `world_patch` over both.

Time is whole seconds. Only a wait takes time (language reference, "What symbolic simulation requires"): a `move`, a
`grasp`, a `place`, a `measure` and a `communicate` take none. People are never entities: a reading is the distance to
the nearest person the sensor detects (X2). `people_events` {at, near, distance} say how close the nearest person is to
a robot at location `near` from time `at` on; before the first event at a location nobody is there. A distance above
the sensor's `range` is nobody detected: a reading **larger than the range**, which is known (X3). An unavailable sensor
is unknown and fails closed (X3). A comparison is true only if the whole range of the reading is on one side, false only
if it is on the other, and otherwise unknown (0036 V7); a threshold above the range cannot be decided for a reading
larger than the range (it is unknown).

A program is `{"steps": [...], "safety": ["min_person_distance 2 m"], "runs": N, "until": COND}` (`runs` and `until` for
a mission). A step is a string:

    move R to L | grasp R O | place R O at L | wait for N s | fail TEXT
    measure R person_distance S as NAME | measure R time as NAME
    wait until region_clear X timeout N s | wait until clock HH:MM timeout N s
    send CHANNEL :: TEXT                (TEXT may hold {NAME}: a time reading as HH:MM:SS)

or a dict: `{"if": COND, "then": [...], "else": [...]}`, `{"wait_until": COND, "timeout_s": N, "else": [...]}` or
`{"together": [{"robot": R, "steps": [...]}, ...]}`. A condition is `NAME OP N UNIT` or `person_distance R S OP N UNIT`
(OP one of < <= > >=; UNIT m, cm or mm).
"""

from __future__ import annotations
import copy
import datetime as dt
from decimal import Decimal

UNIT_M = {"m": Decimal(1), "cm": Decimal("0.01"), "mm": Decimal("0.001")}
UNIT_S = {"s": 1, "min": 60}


class ModelError(Exception):
    """The program or label is not one the model can read: a bug in the label, never a path's outcome."""


class Fail(Exception):
    def __init__(self, code: str, text: str = ""):
        super().__init__(code)
        self.code, self.text = code, text


def merge(base: dict, patch: dict) -> dict:
    """Objects merge key by key, null removes a key, anything else (a list too) replaces."""
    out = dict(base)
    for key, value in patch.items():
        if value is None:
            out.pop(key, None)
        elif isinstance(value, dict) and isinstance(base.get(key), dict):
            out[key] = merge(base[key], value)
        else:
            out[key] = value
    return out


def metres(quantity: dict | str) -> Decimal:
    if isinstance(quantity, str):
        number, unit = quantity.split()
        quantity = {"value": number, "unit": unit}
    return Decimal(quantity["value"]) * UNIT_M[quantity["unit"]]


def seconds(quantity: dict) -> int:
    return int(Decimal(quantity["value"]) * UNIT_S[quantity["unit"]])


def hms(total: int) -> str:
    return f"{total // 3600 % 24:02d}:{total // 60 % 60:02d}:{total % 60:02d}"


def build_world(base: dict, notes: dict, patch: dict | None = None) -> dict:
    """The model's world: the 2.8 file's robots, sensors, regions, events and clock, the 2.9 notes and a patch."""
    world = {"robots": {n: {"location": r["location"], "honours": list(r.get("honours", []))}
                        for n, r in base["robots"].items()},
             "objects": {n: dict(location=o.get("location")) for n, o in base.get("objects", {}).items()},
             "sensors": {n: {"robot": s["robot"], "available": bool(s.get("available")),
                             "measures": sorted(s.get("measures", {}))} for n, s in base.get("sensors", {}).items()},
             "regions": {n: {"clear": bool(r.get("clear"))} for n, r in base.get("regions", {}).items()},
             "events": [dict(e) for e in base.get("events", [])],
             "clock": {"start": base["clock"]["start"]} if base.get("clock") else None,
             "people_events": []}
    for name, kinds in notes.get("sensors", {}).items():
        world["sensors"].setdefault(name, {"robot": None, "available": True, "measures": []})
        world["sensors"][name]["person_distance"] = kinds["person_distance"]
        world["sensors"][name]["measures"] = sorted({*world["sensors"][name]["measures"], "person_distance"})
    for name, robot in notes.get("robots", {}).items():
        world["robots"][name] = merge(world["robots"][name], robot)
    world["people_events"] = copy.deepcopy(notes.get("people_events", []))
    return merge(world, patch or {})


class Run:
    def __init__(self, world: dict):
        self.world = world
        self.t = 0
        self.loc = {n: r["location"] for n, r in world["robots"].items()}
        self.held: dict[str, str] = {}
        self.obj = {n: o["location"] for n, o in world["objects"].items()}
        self.acts: list[dict] = []
        self.sends: list[dict] = []
        self.reads: list[dict] = []
        self.bound: dict[str, dict] = {}
        self.branch_end: dict[str, int] = {}
        self.seen_robots: list[str] = []

    # ---- the world ----

    def start_seconds(self) -> int:
        start = dt.datetime.fromisoformat(self.world["clock"]["start"])
        return start.hour * 3600 + start.minute * 60 + start.second

    def region_clear(self, region: str, t: int) -> bool:
        clear = self.world["regions"][region]["clear"]
        for e in self.world["events"]:
            if e["fact"] == "region_clear" and e["target"] == region and seconds(e["at"]) <= t:
                clear = e["value"]
        return clear

    def reading(self, robot: str, sensor: str, t: int) -> tuple:
        """('value', metres) or ('beyond',): what the sensor reads of the nearest person at `t` (X2, X3)."""
        spec = self.world["sensors"].get(sensor)
        if spec is None or spec["robot"] != robot:
            raise Fail("S231")
        if not spec["available"]:
            raise Fail("S232")
        if "person_distance" not in spec["measures"]:
            raise Fail("S234")
        near = None
        for e in self.world["people_events"]:  # the last event at the robot's place that has begun, in file order
            if e["near"] == self.loc[robot] and seconds(e["at"]) <= t:
                near = metres(e["distance"])
        if near is None or near > metres(spec["person_distance"]["range"]):
            return ("beyond",)
        return ("value", near)

    def sensor_numbers(self, sensor: str) -> tuple[Decimal, Decimal]:
        spec = self.world["sensors"][sensor]["person_distance"]
        return metres(spec["range"]), metres(spec["uncertainty"])

    # ---- conditions ----

    def compare(self, reading: tuple, sensor: str, op: str, limit: Decimal) -> bool | None:
        """True, False or None (unknown), by 0036 V7 and X3."""
        top, unc = self.sensor_numbers(sensor)
        if reading[0] == "beyond":  # larger than the range: decided only for a limit not above the range
            if limit > top:
                return None
            return op in (">", ">=")
        low, high = reading[1] - unc, reading[1] + unc
        if op == "<":
            return True if high < limit else False if low >= limit else None
        if op == "<=":
            return True if high <= limit else False if low > limit else None
        if op == ">":
            return True if low > limit else False if high <= limit else None
        return True if low >= limit else False if high < limit else None

    def condition(self, text: str, robot: str | None) -> bool | None:
        words = text.split()
        if words[0] == "person_distance":
            _, who, sensor, op, number, unit = words
            return self.compare(self.reading(who, sensor, self.t), sensor, op, metres(f"{number} {unit}"))
        name, op, number, unit = words
        bound = self.bound[name]
        return self.compare(bound["reading"], bound["sensor"], op, metres(f"{number} {unit}"))

    # ---- steps ----

    def act(self, robot: str, step: str):
        self.acts.append({"robot": robot, "step": step, "at_s": self.t})

    def steps(self, steps: list, robot: str | None = None):
        for step in steps:
            self.step(step, robot)

    def step(self, step, robot: str | None):
        if isinstance(step, dict):
            if "if" in step:
                value = self.condition(step["if"], robot)
                if value is None:
                    raise Fail("S261")
                self.steps(step["then"] if value else step.get("else", []), robot)
            elif "wait_until" in step:
                self.wait_until_person(step, robot)
            elif "together" in step:
                self.together(step["together"])
            else:
                raise ModelError(step)
            return
        w = step.split()
        if w[0] == "move":
            who, to = w[1], w[3]
            self.mark(who)
            if self.loc[who] != to:
                self.act(who, step)
                if who in self.held:
                    self.obj[self.held[who]] = to
                self.loc[who] = to
        elif w[0] == "grasp":
            self.mark(w[1])
            self.act(w[1], step)
            self.held[w[1]] = w[2]
            self.obj[w[2]] = None
        elif w[0] == "place":
            self.mark(w[1])
            self.act(w[1], step)
            self.obj[w[2]] = w[4]
            self.held.pop(w[1], None)
        elif w[:2] == ["wait", "for"]:
            self.t += int(w[2])
        elif w[:3] == ["wait", "until", "region_clear"]:
            self.wait_region(w[3], int(w[5]))
        elif w[:3] == ["wait", "until", "clock"]:
            self.wait_clock(w[3], int(w[5]))
        elif w[0] == "measure" and w[2] == "person_distance":
            reading = self.reading(w[1], w[3], self.t)
            self.bound[w[5]] = {"kind": "person", "reading": reading, "sensor": w[3]}
            self.reads.append(self.read_entry(w[1], w[3], reading))
        elif w[0] == "measure" and w[2] == "time":
            self.bound[w[4]] = {"kind": "time", "secs": self.start_seconds() + self.t}
        elif w[0] == "send":
            channel, text = step[5:].split(" :: ")
            for name, bound in self.bound.items():
                if bound["kind"] == "time":
                    text = text.replace("{" + name + "}", hms(bound["secs"]))
            self.sends.append({"at_s": self.t, "channel": channel, "text": text})
        elif w[0] == "fail":
            raise Fail("S262", step[5:])
        else:
            raise ModelError(step)

    def mark(self, robot: str):
        if robot not in self.seen_robots:
            self.seen_robots.append(robot)

    def read_entry(self, robot: str, sensor: str, reading: tuple) -> dict:
        shown = "beyond range" if reading[0] == "beyond" else f"{reading[1].normalize():f} m"
        return {"at_s": self.t, "robot": robot, "sensor": sensor, "reading": shown}

    def wait_region(self, region: str, timeout: int):
        end = self.t + timeout
        times = sorted({self.t, *(seconds(e["at"]) for e in self.world["events"] if self.t < seconds(e["at"]) <= end)})
        for moment in times:
            if self.region_clear(region, moment):
                self.t = moment
                return
        self.t = end
        raise Fail("S262", "region not clear in time")

    def wait_clock(self, target: str, timeout: int):
        hour, minute = (int(x) for x in target.split(":"))
        delta = hour * 3600 + minute * 60 - (self.start_seconds() + self.t)
        if delta < 0:
            raise Fail("S010")
        if delta > timeout:
            self.t += timeout
            raise Fail("S262", "the time did not come")
        self.t += delta

    def wait_until_person(self, step: dict, robot: str | None):
        """The live form (X4): looked at when the wait starts and when an event begins; unknown keeps waiting."""
        end = self.t + step["timeout_s"]
        events = self.world["people_events"] + self.world["events"]
        times = sorted({self.t, *(seconds(e["at"]) for e in events if self.t < seconds(e["at"]) <= end)})
        start = self.t
        for moment in times:
            self.t = moment
            try:
                if step["wait_until"].startswith("region_clear"):  # the region stand-in: a world fact, not a person
                    value = self.region_clear(step["wait_until"].split()[1], moment)
                else:
                    value = self.condition(step["wait_until"], robot)
            except Fail as failure:
                if failure.code != "S232":
                    raise
                value = None  # a sensor that is not working is unknown: the wait goes on
            if value:
                return
        self.t = end
        if end == start and step["timeout_s"] == 0:
            raise ModelError("a wait with no time")
        self.steps(step["else"], robot)

    def together(self, branches: list):
        t0, events = self.t, []
        before = (dict(self.loc), dict(self.held), dict(self.obj))
        failures, ends = [], {}
        for index, branch in enumerate(branches):
            sub = copy.copy(self)
            sub.acts, sub.sends, sub.reads, sub.bound = [], [], [], dict(self.bound)
            sub.loc, sub.held, sub.obj = dict(self.loc), dict(self.held), dict(self.obj)
            sub.seen_robots = []
            sub.t = t0
            try:
                sub.steps(branch["steps"], branch["robot"])
            except Fail as failure:
                failures.append((sub.t, index, failure))
            ends[branch["robot"]] = sub.t
            events.append((index, sub))
        if failures:
            first = min(failures, key=lambda f: (f[0], f[1]))
            for index, sub in events:
                if index != first[1] and any(a["at_s"] > first[0] for a in sub.acts):
                    raise ModelError("a branch acts after another one failed: the label does not depend on it")
        for _, sub in events:  # what a branch changed (each started from a copy of the world before the block)
            for mine, theirs, was in ((self.loc, sub.loc, before[0]), (self.held, sub.held, before[1]),
                                      (self.obj, sub.obj, before[2])):
                mine.update({k: v for k, v in theirs.items() if was.get(k) != v})
            for r in sub.seen_robots:
                self.mark(r)
        self.acts += sorted((a for _, s in events for a in s.acts), key=lambda a: a["at_s"])
        self.sends += sorted((x for _, s in events for x in s.sends), key=lambda a: a["at_s"])
        self.reads += sorted((x for _, s in events for x in s.reads), key=lambda a: a["at_s"])
        self.branch_end.update(ends)
        self.t = max(ends.values())
        if failures:
            first = min(failures, key=lambda f: (f[0], f[1]))
            raise first[2]


def check_safety(program: dict, world: dict):
    """A limit is a request checked against what the robot honours before anything moves (S003, 0039, 0055 X5)."""
    moving = {w[1] for w in (s.split() for s in flat_steps(program)) if w[0] == "move"}
    for request in program.get("safety", []):
        key = request.split()[0]
        if key == "min_person_distance" and metres(request.split(" ", 1)[1]) < Decimal("0.5"):
            raise ModelError("a separation under 0.5 m is not a request (X5)")
        for robot in moving:
            if key not in world["robots"][robot]["honours"] and key != "max_speed":
                raise Fail("S003")


def flat_steps(program: dict) -> list:
    out = []

    def walk(steps):
        for s in steps:
            if isinstance(s, str):
                out.append(s)
            elif "if" in s:
                walk(s["then"])
                walk(s.get("else", []))
            elif "wait_until" in s:
                walk(s["else"])
            elif "together" in s:
                for b in s["together"]:
                    walk(b["steps"])
    walk(program["steps"])
    return out


def check_clock(program: dict, run: Run):
    """A clock time that has passed when the task starts is refused before anything moves (S010)."""
    for step in flat_steps(program):
        w = step.split()
        if w[:3] == ["wait", "until", "clock"]:
            hour, minute = (int(x) for x in w[3].split(":"))
            if hour * 3600 + minute * 60 < run.start_seconds():
                raise Fail("S010")


def run_program(program: dict, world: dict) -> dict:
    """One task, or a mission when the program has `runs`: the record a path's label is made of."""
    if program.get("runs"):
        return run_mission(program, world)
    run = Run(world)
    record = {"outcome": "SUCCEEDED", "fails": None}
    try:
        check_safety(program, world)
        check_clock(program, run)
        run.steps(program["steps"])
    except Fail as failure:
        record.update(outcome="FAILED", fails=failure.code)
    return finish(record, run, program)


def run_mission(program: dict, world: dict) -> dict:
    run = Run(world)
    starts, record = [], {"outcome": "bounded", "fails": None}
    try:
        check_safety(program, world)
        for _ in range(program["runs"]):
            starts.append(run.t)
            run.steps(program["steps"])
            if program.get("until"):
                value = run.condition(program["until"], None)
                if value is None:
                    raise Fail("S402")
                if value:
                    record["outcome"] = "completed"
                    break
    except Fail as failure:
        record.update(outcome="failed", fails=failure.code)
    record["run_starts_s"], record["runs"] = starts, len(starts)
    return finish(record, run, program)


def finish(record: dict, run: Run, program: dict) -> dict:
    goal = [[f"rl:robot:{r}", "located_in", f"rl:place:{run.loc[r]}"] for r in run.seen_robots]
    goal += [["rl:thing:" + o, "located_in", "rl:place:" + w] for o, w in run.obj.items()
             if w != run.world["objects"][o]["location"] and w is not None]
    record.update(acts=run.acts, sends=run.sends, reads=run.reads, end_s=run.t, goal=goal,
                  safety=sorted(program.get("safety", [])), code=record["fails"],
                  final={"robots": dict(run.loc), "objects": dict(run.obj)})
    if run.branch_end:
        record["branch_end_s"] = dict(run.branch_end)
    return record


def goal_holds(goal: list, final: dict) -> bool:
    for subject, _, place in goal:
        kind, name = subject.split(":")[1:]
        where = final["robots"][name] if kind == "robot" else final["objects"][name]
        if where != place.split(":")[-1]:
            return False
    return True


def signature(record: dict):
    """Everything a path tells apart: the outcome, the acts with their start instants, the sends, the end of each
    branch, the end, the limits asked for and, for a mission, how many runs started when."""
    acts = tuple((a["robot"], a["step"], a["at_s"]) for a in record["acts"])
    sends = tuple((s["at_s"], s["channel"], s["text"]) for s in record["sends"])
    ends = tuple(sorted(record.get("branch_end_s", {}).items()))
    return (record["outcome"], record["fails"], acts, sends, ends, record["end_s"], tuple(record["safety"]),
            tuple(record.get("run_starts_s", ())))


# ---- the person condition dropped: what a program that ignores people does (B8) ----

def drop_people(program: dict, mode: str) -> dict:
    """The program without its person condition: every reading, wait and limit about people is gone, and an `if`
    on a reading takes only its `else` (mode `never`) or only its `then` (mode `always`)."""
    names: set[str] = set()

    def walk(steps: list) -> list:
        out = []
        for s in steps:
            if isinstance(s, str):
                if " person_distance " in s and s.startswith("measure"):
                    names.add(s.split()[-1])
                else:
                    out.append(s)
            elif "if" in s:
                condition = s["if"].split()
                if condition[0] in names or condition[0] == "person_distance":
                    out += walk(s["then"] if mode == "always" else s.get("else", []))
                else:
                    out.append({**s, "then": walk(s["then"]), "else": walk(s.get("else", []))})
            elif "wait_until" in s:
                continue
            elif "together" in s:
                out.append({"together": [{**b, "steps": walk(b["steps"])} for b in s["together"]]})
            else:
                out.append(s)
        return out
    changed = {**program, "steps": walk(program["steps"]), "safety": [
        r for r in program.get("safety", []) if not r.startswith("min_person_distance")]}
    if str(program.get("until", "")).startswith("person_distance"):
        changed.pop("until")
    return changed
