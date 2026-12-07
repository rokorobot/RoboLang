"""
A small, independent reading of decision 0054 (P1 to P8) for benchmark set 17, "together" (bench/tasks_together/):
a timeline model of branches that act at the same time. It is used by tests/test_bench_together.py to check the labels
of the paths (acts with start times, sends, the end of each branch, the end of the run, the failure) and to run the
wrong readings (the branches written one after another, a robot in the wrong branch, an invented wait). It is NOT the
2.8 simulator: there is none yet (that is L4). Its sequential reading is checked against the real 2.7 simulator.

The world is the one the task names, with a path's `world_patch` laid over it. Time is whole seconds. Only a wait takes
time (language reference, "What symbolic simulation requires"): a `move`, a `grasp`, a `place`, a `measure` and a
`communicate` take none. All branches start at the instant the block starts (P4) and, at one instant, take their steps
in written order. A branch that fails stops the others at their next step boundary: a started step is never cut (P5).

A program is `{"before": [steps], "branches": [{"robot": r, "steps": [steps]}], "after": [steps]}`. A step is a string:

    move R to L | grasp R O | place R O at L | wait for N s
    wait until region_clear X timeout N s | wait until object_at O L timeout N s | wait until robot_at R L timeout N s
    wait until clock HH:MM timeout N s | measure elapsed as NAME | measure time as NAME | measure mass O as NAME
    send CHANNEL :: TEXT          (TEXT may hold {NAME} and {NAME+SECONDS})

or `{"if": "NAME > N", "then": [steps], "else": [steps]}` (an elapsed name in seconds, a mass name in kg).
"""

from __future__ import annotations
import copy
import datetime as dt
import re


class ModelError(Exception):
    """The program or label is not one the model can read: a bug in the label, never a path's outcome."""


def merge(base: dict, patch: dict) -> dict:
    """The same rule as bench/lib.py `_merge`: objects merge key by key, null removes a key, anything else replaces."""
    out = dict(base)
    for key, value in patch.items():
        if value is None:
            out.pop(key, None)
        elif isinstance(value, dict) and isinstance(base.get(key), dict):
            out[key] = merge(base[key], value)
        else:
            out[key] = value
    return out


def seconds(quantity: dict) -> int:
    unit = {"ms": 0.001, "s": 1, "min": 60}[quantity["unit"]]
    value = float(quantity["value"]) * unit
    return int(value)


def hms(total: int) -> str:
    return f"{total // 3600 % 24:02d}:{total // 60 % 60:02d}:{total % 60:02d}"


class Branch:
    def __init__(self, robot: str | None, steps: list):
        self.robot = robot
        self.todo = list(steps)
        self.resume = 0
        self.cond = None  # (test(now) -> bool, deadline, wake) while the branch waits for the world
        self.done = False
        self.end: int | None = None
        self.names: dict = {}


class Run:
    """One run of a task in a world: `acts`, `sends`, the end of each branch, the end of the run and how it ended."""

    def __init__(self, world: dict, stop_on_failure: bool = True):
        self.stop_on_failure = stop_on_failure  # P5: False is the alternative 0054 rejected (the others finish)
        self.robots = {n: {"at": r["location"], "ready": r.get("ready", False), "gripper": r.get("gripper", False),
                           "holds": None} for n, r in world["robots"].items()}
        self.objects = {}
        for name, o in world.get("objects", {}).items():
            held = o.get("held_by")
            self.objects[name] = {"at": o.get("location"), "held": held, "present": o.get("present", True),
                                  "mass": o.get("properties", {}).get("mass")}
            if held:
                self.robots[held]["holds"] = name
        self.regions = {n: r.get("clear", False) for n, r in world.get("regions", {}).items()}
        self.events = sorted((seconds(e["at"]), e["target"], e["value"]) for e in world.get("events", [])
                             if e["fact"] == "region_clear")
        clock = world.get("clock")
        self.clock = dt.datetime.fromisoformat(clock["start"]) if clock else None
        self.acts: list[dict] = []
        self.sends: list[dict] = []
        self.branch_end: dict[str, int] = {}
        self.names: dict = {}
        self.stopping = False
        self.failure: tuple[str, int] | None = None
        self.wake: list[int] = []
        self.now = 0

    # ---- the world ----

    def apply_events(self, now: int) -> None:
        for at, target, value in self.events:
            if at <= now:
                self.regions[target] = value

    def holds(self, test: tuple, now: int) -> bool:
        kind = test[0]
        if kind == "region_clear":
            return self.regions.get(test[1], False)
        if kind == "object_at":
            o = self.objects[test[1]]
            return o["present"] and not o["held"] and o["at"] == test[2]
        if kind == "robot_at":
            return self.robots[test[1]]["at"] == test[2]
        if kind == "clock":
            return now >= test[1]
        raise ModelError(test)

    def fail(self, code: str, now: int) -> None:
        if self.failure is None:
            self.failure = (code, now)
        self.stopping = self.stop_on_failure

    # ---- steps ----

    def act(self, robot: str, text: str, now: int) -> None:
        self.acts.append({"robot": robot, "step": text, "at_s": now})

    def step(self, branch: Branch, now: int) -> bool:
        """Take the branch's next step at `now`; True when the branch is waiting (it stops running steps)."""
        names = branch.names
        item = branch.todo.pop(0)
        if isinstance(item, dict):
            name, op, value = item["if"].split()
            have = names[name]
            truth = have > float(value) if op == ">" else have < float(value) if op == "<" else None
            if truth is None:
                raise ModelError(item)
            branch.todo[0:0] = item["then"] if truth else item.get("else", [])
            return False
        words = item.split()
        verb = words[0]
        if verb == "move":
            robot, place = words[1], words[3]
            r = self.robots[robot]
            if not r["ready"]:
                self.fail("PRE", now)
                return False
            if r["at"] != place:  # a move to where the robot already is, is not an act (erratum Y5)
                self.act(robot, item, now)
                r["at"] = place
                if r["holds"]:
                    self.objects[r["holds"]]["at"] = place
        elif verb == "grasp":
            robot, thing = words[1], words[2]
            r, o = self.robots[robot], self.objects[thing]
            if not (r["ready"] and r["gripper"] and not r["holds"] and o["present"] and not o["held"]
                    and o["at"] == r["at"]):
                self.fail("PRE", now)
                return False
            self.act(robot, item, now)
            r["holds"], o["held"], o["at"] = thing, robot, None
        elif verb == "place":
            robot, thing, place = words[1], words[2], words[4]
            r, o = self.robots[robot], self.objects[thing]
            if not (r["ready"] and r["holds"] == thing and r["at"] == place):
                self.fail("PRE", now)
                return False
            self.act(robot, item, now)
            r["holds"], o["held"], o["at"] = None, None, place
        elif verb == "inspect":  # inspect R O: an act of a ready robot (a sensor that is available is assumed)
            robot = words[1]
            if not self.robots[robot]["ready"]:
                self.fail("PRE", now)
                return False
            self.act(robot, item, now)
        elif verb == "wait" and words[1] == "for":
            branch.resume = now + int(words[2])
            return True
        elif verb == "wait" and words[1] == "until":
            return self.wait_until(branch, words, now)
        elif verb == "measure":
            if words[1] == "elapsed":
                names[words[3]] = now
            elif words[1] == "time":
                if self.clock is None:
                    self.fail("S237", now)
                    return False
                names[words[3]] = ("time", self.clock.hour * 3600 + self.clock.minute * 60 + self.clock.second + now)
            else:  # measure mass O as NAME
                mass = self.objects[words[2]]["mass"]
                names[words[4]] = float(mass["value"]) if mass else None
        elif verb == "send":
            channel, text = item[5:].split(" :: ")
            for name, value in names.items():
                if isinstance(value, tuple):
                    text = re.sub(r"\{%s\+(\d+)\}" % name, lambda m: hms(value[1] + int(m.group(1))), text)
                    text = text.replace("{%s}" % name, hms(value[1]))
                else:
                    text = text.replace("{%s}" % name, f"{value} s")
            record = {"at_s": now, "channel": channel.strip(), "text": text}
            if branch.robot:  # a message in a branch names the robot of that branch; after the block any robot may
                record["robot"] = branch.robot
            self.sends.append(record)
        else:
            raise ModelError(item)
        return False

    def wait_until(self, branch: Branch, words: list, now: int) -> bool:
        timeout = int(words[-2])
        what = words[2]
        if what == "clock":
            hour, minute = (int(x) for x in words[3].split(":"))
            if self.clock is None:
                self.fail("S237", now)
                return False
            target = (dt.datetime.combine(self.clock.date(), dt.time(hour, minute)) - self.clock).seconds \
                if dt.datetime.combine(self.clock.date(), dt.time(hour, minute)) >= self.clock else None
            if target is None:
                self.fail("S010", now)  # a time before the start fails before anything moves
                return False
            test = ("clock", target)
            self.wake.append(target)
        elif what == "region_clear":
            test = ("region_clear", words[3])
        else:
            test = (what, *words[3:-2])
        if self.holds(test, now):
            return False
        branch.cond = (test, now + timeout)
        return True

    # ---- time ----

    def drive(self, branches: list[Branch], t0: int) -> int:
        """Run the branches from t0 on one clock; the instant the last one has ended."""
        now = t0
        for b in branches:
            b.resume, b.cond, b.done = t0, None, False
        while True:
            self.apply_events(now)
            progress = True
            while progress:
                progress = False
                for b in branches:
                    if b.done:
                        continue
                    if b.cond is not None:
                        test, deadline = b.cond
                        if self.holds(test, now):
                            b.cond, progress = None, True
                        elif now >= deadline:
                            b.cond, b.done, b.end, progress = None, True, now, True
                            self.fail("S262", now)
                            continue
                        else:
                            continue
                    elif b.resume > now:
                        continue
                    self.run_steps(b, now)
                    progress = True
            live = [b for b in branches if not b.done]
            if not live:
                break
            later = [b.resume for b in live if b.cond is None and b.resume > now]
            later += [b.cond[1] for b in live if b.cond is not None and b.cond[1] > now]
            later += [t for t in (e[0] for e in self.events) if t > now]
            later += [t for t in self.wake if t > now]
            now = min(later)
        return max((b.end for b in branches), default=t0)

    def run_steps(self, b: Branch, now: int) -> None:
        b.resume = now
        while True:
            if self.stopping or not b.todo:
                b.done, b.end = True, now
                return
            if self.step(b, now):
                return


def branches_of(program: dict) -> list[Branch]:
    return [Branch(b["robot"], b["steps"]) for b in program["branches"]]


def run_program(program: dict, world: dict, mode: str = "together", stop_on_failure: bool = True) -> dict:
    """The record of one run. `mode` is "together" (P4: one clock) or "sequential" (the branches written one after
    another in the order given, which is what RoboLang 2.7 does with the same steps)."""
    run = Run(world, stop_on_failure)
    now = 0
    for part in ("before",):
        main = Branch(None, program.get(part, []))
        now = run.drive([main], now)
    run.names.update(main.names)
    if not run.failure:
        blocks = branches_of(program)
        if mode == "together":
            for b in blocks:
                b.names = dict(run.names)
            now = run.drive(blocks, now)
            ended = blocks
        else:
            ended = []
            for b in blocks:
                if run.stopping:
                    break
                b.names = dict(run.names)
                now = run.drive([b], now)
                ended.append(b)
        for b in ended:
            run.branch_end[b.robot] = b.end
    if not run.failure:
        after = Branch(None, program.get("after", []))
        after.names = dict(run.names)
        now = run.drive([after], now)
    return {"outcome": "FAILED" if run.failure else "SUCCEEDED", "code": run.failure[0] if run.failure else None,
            "acts": run.acts, "sends": run.sends, "branch_end_s": dict(run.branch_end), "end_s": now,
            "final": {"robots": {n: r["at"] for n, r in run.robots.items()},
                      "objects": {n: (o["at"] if not o["held"] else f"held:{o['held']}")
                                  for n, o in run.objects.items()}}}


def run_mission(program: dict, world: dict, runs: int, mode: str = "together") -> dict:
    """A mission that runs the task `runs` times, one after another (the world carries over). Each run starts when the
    last ended; the record adds `run_starts_s`."""
    record: dict = {"acts": [], "sends": [], "run_starts_s": [], "outcome": "SUCCEEDED", "code": None}
    state = copy.deepcopy(world)
    offset = 0
    for _ in range(runs):
        one = run_program(program, state, mode)
        record["run_starts_s"].append(offset)
        record["acts"] += [{**a, "at_s": a["at_s"] + offset} for a in one["acts"]]
        record["sends"] += [{**s, "at_s": s["at_s"] + offset} for s in one["sends"]]
        record["branch_end_s"] = {r: t + offset for r, t in one["branch_end_s"].items()}
        offset += one["end_s"]
        if one["outcome"] == "FAILED":
            record["outcome"], record["code"] = "FAILED", one["code"]
            break
        for name, place in one["final"]["robots"].items():
            state["robots"][name]["location"] = place
        for name, place in one["final"]["objects"].items():
            if place.startswith("held:"):
                continue
            state["objects"][name]["location"] = place
        state["events"] = []  # the world's events were consumed by the first run (the clock goes on, they do not)
    record["end_s"] = offset
    return record


def goal_holds(goal: list, final: dict) -> bool:
    """A goal as triples `[rl:thing:tote_1, located_in, rl:place:cart_3]` against a record's `final`."""
    for subject, prop, place in goal:
        _, kind, name = subject.split(":", 2)
        where = final["robots" if kind == "robot" else "objects"].get(name)
        if prop == "carried_by":  # a robot holds the object
            if where != f"held:{place.split(':', 2)[2]}":
                return False
        elif where != place.split(":", 2)[2]:
            return False
    return True


# -------- the 2.7 programs that could be right (the interleaving check, L4) --------

def _atoms(steps: list) -> list[list]:
    """The steps of a branch as atoms: each wait alone, each run of other steps together (only a wait takes time, so
    where the zero-time steps of two branches fall between two waits is not observable)."""
    def is_wait(step) -> bool:
        return isinstance(step, str) and step.startswith("wait ")

    out: list[list] = []
    for step in steps:
        if is_wait(step) or not out or is_wait(out[-1][0]):
            out.append([step])
        else:
            out[-1].append(step)
    return out


def _split_waits(branches: list[list[list]]) -> list[list[tuple]]:
    """Each `wait for N s` cut where another branch's own `wait for` timeline has a boundary inside it: a 2.7
    program may wait for part of the time, act, and wait for the rest (the re-timing a sequence needs)."""
    def marks(atoms) -> set[int]:
        total, out = 0, set()
        for atom in atoms:
            m = re.fullmatch(r"wait for (\d+) s", atom[0]) if isinstance(atom[0], str) else None
            if m:
                total += int(m.group(1))
                out.add(total)
        return out

    cut = []
    for i, atoms in enumerate(branches):
        others = set().union(*(marks(a) for j, a in enumerate(branches) if j != i)) if len(branches) > 1 else set()
        total, new = 0, []
        for origin, atom in enumerate(atoms):  # each atom keeps the place it had, so a whole wait can be left out
            m = re.fullmatch(r"wait for (\d+) s", atom[0]) if isinstance(atom[0], str) else None
            if not m:
                new.append((origin, atom))
                continue
            length, start = int(m.group(1)), total
            points = sorted(b - start for b in others if start < b < start + length)
            edges = [0, *points, length]
            new += [(origin, [f"wait for {b - a} s"]) for a, b in zip(edges, edges[1:])]
            total += length
        cut.append(new)
    return cut


def _orders(sizes: list[int]):
    """Every way to merge sequences of these lengths, as the list of the sequence each place takes, lazily."""
    if not any(sizes):
        yield []
        return
    for i, n in enumerate(sizes):
        if n:
            rest = list(sizes)
            rest[i] -= 1
            for tail in _orders(rest):
                yield [i, *tail]


def sequential_candidates(program: dict, limit: int = 3000, dropped: int = 2):
    """
    Every RoboLang 2.7 program that writes the branches' own steps in one sequence (no `together`): each interleaving
    of the branches' atoms (`_atoms`, with each `wait for` cut where another branch has a boundary, `_split_waits`),
    with at most `dropped` of the waits left out (one wait that serves two robots). The `before` and `after` steps
    stay where they are. Yields `{"before": ..., "branches": [], "after": ...}` for the model's sequential mode, at
    most `limit` of them (a bounded search). The steps of a branch keep their order.
    """
    import itertools
    lists = _split_waits([_atoms(b["steps"]) for b in program["branches"]])
    waits = sorted({(i, o) for i, atoms in enumerate(lists) for o, a in atoms if a[0].startswith("wait ")})
    count = 0
    for k in range(0, dropped + 1):
        for gone in itertools.combinations(waits, k):
            kept = [[a for o, a in atoms if (i, o) not in gone] for i, atoms in enumerate(lists)]
            for order in _orders([len(a) for a in kept]):
                seen = [0] * len(kept)
                merged: list = []
                for i in order:
                    merged += kept[i][seen[i]]
                    seen[i] += 1
                candidate = {"before": list(program.get("before", [])) + merged, "branches": [],
                             "after": list(program.get("after", []))}
                if "runs" in program:
                    candidate["runs"] = program["runs"]
                yield candidate
                count += 1
                if count >= limit:
                    return
