"""
A small, independent reading of decision 0056 (force limits, RoboLang 2.10) for the labels of set 19
"force" (bench/tasks_force/). It is NOT the 2.10 simulator (that is L4): it only says what each path of a label does, so
that the tests can check the labels by a second route, and that a program that drops a limit, or changes its value or
unit, loses a path.

What it reads (0056 F1-F7, as approved; where 0056 is silent: the open points of docs/plans/bench-19-force.md):
- a force is a limit that the controller keeps: `@safety max_contact_force F;` is a request, checked against the
  robot's `honours` (S003, F3) and never enforced; `grasp r o with at most F;` is checked against the robot's
  `grip_force` range
  (F below its minimum, or no range declared: S014, before anything moves, F4) and, in the run, the object's hidden
  `grip_needed` above F fails the grasp (S274, F4); `do r press o with at most F;` needs the action to support a force
  limit (S015, F5) and the object's hidden `press_force_needed` above F stops it at the limit and fails (S275, F5);
- `kN` is converted exactly to `N` (F2);
- a step that fails at run time takes its `else` handler, as in 2.9 (a failed `do` or `grasp` changes nothing);
- only a `wait` takes time; a mission runs its task again and again (one clock, one world), `on failure { stop; }`.
The codes are provisional names: L4 gives them their numbers.
"""

from __future__ import annotations
import copy
import json
import re
from decimal import Decimal

PRE_RUN = {"grip_below_range": "S014", "no_force_support": "S015", "not_honoured": "S003"}
GRIP_STOPPED, PRESS_STOPPED, FAIL_STATEMENT = "S274", "S275", "S262"
LIMIT = re.compile(r" with at most ([\d.]+) (N|kN)$")


class ModelError(Exception):
    """The program does something a 2.10 program cannot (a label or wrong program the model cannot run)."""


def newtons(value: str, unit: str) -> Decimal:
    if unit not in ("N", "kN"):
        raise ModelError(f"a force is in N or kN, not {unit} (E319)")
    amount = Decimal(value) * (1000 if unit == "kN" else 1)
    if amount <= 0:
        raise ModelError("a force limit is above zero")
    return amount


def show_n(amount: Decimal) -> str:
    text = f"{amount.normalize():f}"
    return f"{text} N"


def merge(base: dict, patch: dict) -> dict:
    out = copy.deepcopy(base)
    for key, value in patch.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def build_world(world: dict, notes: dict, patch: dict | None = None) -> dict:
    """The world file plus the 2.10 notes (the robot's range, what it honours and which actions take a limit, the hidden
    forces of the objects) plus the path's patch: the state a run starts in."""
    notes = merge(notes, patch or {})
    robots = {}
    for name, r in world["robots"].items():
        note = notes.get("robots", {}).get(name, {})
        grip = note.get("grip_force")
        robots[name] = {
            "location": r["location"], "gripper": r["gripper"],
            "honours": list(note.get("honours", r.get("honours", []))),
            "grip_force": None if not grip else (Decimal(grip["min"]["value"]), Decimal(grip["max"]["value"])),
            "force_actions": set(note.get("force_actions", [])), "actions": dict(r.get("actions", {}))}
    objects = {}
    for name, o in world["objects"].items():
        note = notes.get("objects", {}).get(name, {})
        objects[name] = {"location": note.get("location", o.get("location")), "held_by": None, "state": o.get("state"),
                         "grip_needed": Decimal(note["grip_needed"]["value"]) if "grip_needed" in note else None,
                         "press_force_needed": (Decimal(note["press_force_needed"]["value"])
                                                if "press_force_needed" in note else None)}
    return {"robots": robots, "objects": objects, "locations": [i if isinstance(i, str) else i["id"]
                                                               for i in world["locations"]], "time": 0}


# -------- steps --------


def flat_steps(program: dict) -> list[str]:
    """Every step text of a program (handlers and the task of a mission included)."""
    found: list[str] = []

    def walk(steps):
        for s in steps:
            if isinstance(s, str):
                found.append(s)
            elif "choose" in s:
                found.append("choose " + s["choose"]["name"])
                walk(s["choose"]["else"])
            else:
                found.append(s["step"])
                walk(s.get("else", []))
    walk(program["steps"])
    return found


def strip_limit(step: str) -> str:
    return LIMIT.sub("", step)


def limit_of(step: str) -> Decimal | None:
    found = LIMIT.search(step)
    return newtons(found.group(1), found.group(2)) if found else None


def drop_force(program: dict) -> dict:
    """The program without its force: every `with at most` clause and every contact limit gone (B8)."""
    def walk(steps):
        out = []
        for s in steps:
            if isinstance(s, str):
                out.append(strip_limit(s))
            elif "choose" in s:
                out.append({"choose": {**s["choose"], "else": walk(s["choose"]["else"])}})
            else:
                out.append({"step": strip_limit(s["step"]), "else": walk(s.get("else", []))})
        return out
    dropped = copy.deepcopy(program)
    dropped["steps"] = walk(program["steps"])
    dropped["safety"] = [x for x in program.get("safety", []) if not x.startswith("max_contact_force")]
    if not dropped["safety"]:
        dropped.pop("safety")
    return dropped


def safety_shown(requests: list[str]) -> list[str]:
    out = []
    for text in requests:
        key, _, rest = text.partition(" ")
        if key == "max_contact_force":
            value, unit = rest.split()
            out.append(f"max_contact_force {show_n(newtons(value, unit))}")
        else:
            out.append(text)
    return out


def substitute(step: str, env: dict) -> str:
    return " ".join(env.get(word, word) for word in step.split(" "))


class Stop(Exception):
    def __init__(self, code: str):
        super().__init__(code)
        self.code = code


class Run:
    def __init__(self, world: dict):
        self.w = world
        self.acts: list[dict] = []
        self.sends: list[dict] = []

    # one step that does something; `Stop` is a failure of the step
    def do_step(self, text: str, step_text: str) -> None:
        w, words = self.w, text.split()
        verb = words[0]
        if verb == "move":
            robot = self.robot(words[1])
            if w["robots"][robot]["location"] == words[3]:
                return
            if words[3] not in w["locations"]:
                raise ModelError(f"no place {words[3]}")
            w["robots"][robot]["location"] = words[3]
            for o in w["objects"].values():
                if o["held_by"] == robot:
                    o["location"] = words[3]
            self.act(robot, step_text)
        elif verb == "grasp":
            robot, obj = self.robot(words[1]), self.obj(words[2])
            r, o = w["robots"][robot], w["objects"][obj]
            if not r["gripper"]:
                raise ModelError("S211: no gripper")
            if o["location"] != r["location"] or o["held_by"]:
                raise ModelError(f"S212: {robot} cannot reach {obj}")
            needed, limit = o["grip_needed"], limit_of(text)
            if limit is not None and needed is not None and needed > limit:
                raise Stop(GRIP_STOPPED)  # the grip cannot hold the object within the limit (F4): nothing is carried
            o["held_by"] = robot
            self.act(robot, step_text)
        elif verb == "place":
            robot, obj = self.robot(words[1]), self.obj(words[2])
            o = w["objects"][obj]
            if o["held_by"] != robot:
                raise ModelError(f"{robot} does not hold {obj}")
            if w["robots"][robot]["location"] != words[4]:
                raise ModelError("S212: the robot is not at the place")
            o["held_by"], o["location"] = None, words[4]
            self.act(robot, step_text)
        elif verb == "do":
            robot, action, obj = self.robot(words[1]), words[2], self.obj(words[3])
            declared = w["robots"][robot]["actions"].get(action)
            if declared is None:
                raise ModelError(f"S006: {robot} does not list {action}")
            o = w["objects"][obj]
            if o["location"] != w["robots"][robot]["location"]:
                raise ModelError("S271: the robot is not at the target")
            limit = limit_of(text)
            if limit is not None and o["press_force_needed"] is not None and o["press_force_needed"] > limit:
                raise Stop(PRESS_STOPPED)  # it stops at its limit and fails (F5): the part is not reported seated
            o["state"] = declared["result"]
            self.act(robot, step_text)
        elif verb == "send":
            channel, _, message = text[5:].partition(" :: ")
            self.sends.append({"at_s": w["time"], "channel": channel, "text": message})
        elif verb == "wait":
            w["time"] += int(words[2])
        elif verb == "fail":
            raise Stop(FAIL_STATEMENT)
        else:
            raise ModelError(f"unknown step {text}")

    def robot(self, name: str) -> str:
        if name not in self.w["robots"]:
            raise ModelError(f"no robot {name}")
        return name

    def obj(self, name: str) -> str:
        if name not in self.w["objects"]:
            raise ModelError(f"no object {name}")
        return name

    def act(self, robot: str, step: str) -> None:
        self.acts.append({"robot": robot, "step": strip_limit(step), "at_s": self.w["time"]})

    def steps(self, steps: list, env: dict) -> None:
        for s in steps:
            if isinstance(s, str):
                self.do_step(substitute(s, env), s)
            elif "choose" in s:
                c = s["choose"]
                place = c["from"]
                found = [n for n, o in self.w["objects"].items() if o["location"] == place and not o["held_by"]]
                if not found:
                    self.steps(c["else"], env)  # the handler ends in `fail`
                    continue
                env = {**env, c["name"]: found[0]}
            else:
                try:
                    self.do_step(substitute(s["step"], env), s["step"])
                except Stop as stop:
                    if not s.get("else") or stop.code in PRE_RUN.values():
                        raise
                    self.steps(s["else"], env)


def pre_run_failure(program: dict, world: dict) -> str | None:
    """The checks before anything moves: a contact limit needs `honours` (S003, F3); a grip limit needs a range it is
    not below (S014, F4); a pressing limit needs an action that takes one (S015, F5)."""
    robots = {step.split()[1] for step in flat_steps(program) if step.split()[0] in ("move", "grasp", "place", "do")}
    for request in program.get("safety", []):
        if request.startswith("max_contact_force"):
            value, unit = request.split()[1:]
            newtons(value, unit)
            if any("max_contact_force" not in world["robots"][r]["honours"] for r in robots):
                return PRE_RUN["not_honoured"]
    for step in flat_steps(program):
        words = step.split()
        limit = limit_of(step) if words[0] in ("grasp", "do") else None
        if limit is None:
            continue
        robot = world["robots"][words[1]]
        if words[0] == "grasp":
            if robot["gripper"] and (robot["grip_force"] is None or limit < robot["grip_force"][0]):
                return PRE_RUN["grip_below_range"]
        elif words[2] not in robot["force_actions"]:
            return PRE_RUN["no_force_support"]
    return None


def goal_holds(goal: list, final: dict) -> bool:
    for subject, predicate, value in goal:
        name = subject.split(":")[-1]
        if predicate == "in_state":
            if final["objects"][name]["state"] != value:
                return False
        elif subject.startswith("rl:robot:"):
            if final["robots"][name]["location"] != value.split(":")[-1]:
                return False
        elif final["objects"][name]["location"] != value.split(":")[-1]:
            return False
    return True


def run_task(program: dict, world: dict, env: dict | None = None) -> dict:
    """One run of a task: `acts`, `sends`, the end instant and how it ended (`fails` is a code)."""
    run = Run(world)
    failure = pre_run_failure(program, world)
    if failure is None:
        try:
            run.steps(program["steps"], dict(env or {}))
        except Stop as stop:
            failure = stop.code
    return {"outcome": "FAILED" if failure else "SUCCEEDED", "fails": failure, "acts": run.acts, "sends": run.sends,
            "end_s": world["time"], "safety": safety_shown(program.get("safety", [])), "final": world}


def run_program(program: dict, world: dict) -> dict:
    """A task, or a mission that repeats it (`program["mission"] = {"runs": N}`; a failed run ends it: `stop`)."""
    mission = program.get("mission")
    if not mission:
        return run_task(program, world)
    acts: list[dict] = []
    sends: list[dict] = []
    starts: list[int] = []
    failure = None
    failed_runs = 0
    for _ in range(mission["runs"]):
        starts.append(world["time"])
        record = run_task(program, world)
        acts += record["acts"]
        sends += record["sends"]
        if record["fails"]:
            failure, failed_runs = record["fails"], failed_runs + 1
            if mission.get("on_failure", "stop") == "stop":
                break
    if mission.get("on_failure") == "continue" and failed_runs < len(starts):
        failure = None  # a run that failed is recorded and the mission goes on; it fails only if every run failed
    return {"outcome": "failed" if failure else "bounded", "fails": failure, "acts": acts, "sends": sends,
            "end_s": world["time"], "safety": safety_shown(program.get("safety", [])), "final": world,
            "runs": len(starts), "run_starts_s": starts}


def signature(record: dict) -> str:
    """What a path observes of a run: acts without the limit text, sends, end, failure code, the contact limit
    requested, and for a mission the runs and their starts."""
    return json.dumps({k: record.get(k) for k in (
        "outcome", "fails", "acts", "sends", "end_s", "safety", "runs", "run_starts_s")}, sort_keys=True)
