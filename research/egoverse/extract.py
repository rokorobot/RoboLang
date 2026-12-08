"""
RL-DATA-01 pilot: EgoVerse `annotation_v1` spans -> candidate RoboLang 2.8 source + a symbolic world.

Deterministic and rule-based: no model, no network. Every emitted statement and condition carries
an evidence record (span index, frames, text, rule) and one classification:

  observed   stated by the annotation span itself
  inferred   added by this extractor to make the program well-formed (an implied move or grasp,
             a modelled release, an assumed result label, an assumed start location)
  specified  an engineering requirement, not from the data (robot_ready)

Spans that cannot be represented are never dropped silently: they are listed as `excluded`
(noise such as "mistake", or the robot's reset) or `unsupported` (a construct this pilot or
RoboLang cannot express), each with a reason.

The output is a *candidate* only. It reaches the trust boundary of spec/ir-schema-v1.0.md section 2
as untrusted source text, and is accepted only through `compile_source`.
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field

LANGUAGE = "2.8"
ROBOT = "r"
ROBOT_ENTITY = "yam1"
START = "start"

# Words RoboLang reserves (docs/language-reference.md, "File and task structure").
RESERVED = set("""robolang task pre plan goal robot object location region sensor move grasp place inspect wait
communicate to at using with for until timeout robot_ready region_clear object_exists sensor_ok object_at robot_at
holding and or not in_region with_approach no_go_region require_guard message_received scalar duration if else fail
measure as do in_state clock_time clock_elapsed mission repeat run runs stop continue retry""".split())

# Declared actions the extractor may request, with the result label it assumes (an inference: the
# EgoVerse annotation names the verb, never the end state). Only open/close are state-like enough to
# be checked in the goal; the others are recorded but not checked.
ACTIONS = {
    "open": "open", "close": "closed", "turn_over": "turned_over", "flip_over": "flipped_over",
    "rotate": "rotated", "press": "pressed",
}
CHECKED_ACTIONS = {"open", "close"}

_PICK = re.compile(r"^(?:pick up|grab) (?:the |a piece of |several )?(?P<obj>.+?)"
                   r"(?: from (?P<loc>.+?))?(?: with the (?P<arm>left|right) arm)?$")
_PLACE = re.compile(r"^(?:place|put) (?:the )?(?P<obj>.+?) (?P<prep>into|in|on|at) (?P<loc>.+)$")
_INSERT = re.compile(r"^insert (?:the )?(?P<obj>.+?) into (?P<loc>.+)$")
_MOVE = re.compile(r"^move (?:the )?(?P<obj>.+?) to (?P<loc>.+)$")
_DO = re.compile(r"^(?P<verb>open|close|turn over|flip over|rotate|press) (?:the )?(?P<obj>.+?)"
                 r"(?: (?P<prep>at|on|in) (?P<loc>.+))?$")
_SURFACE = re.compile(r"^(?:the )?(?P<pos>.+?) of (?:the )?(?P<surface>board|table)$")
# What a span needed that the candidate could not carry. `owner` says where the fix belongs:
# language (RoboLang cannot express it), data (the annotation does not state it), extractor (a rule
# is missing here), noise (not a task step at all).
GAPS = {
    "set_iteration": ("language", "The same steps repeat over a set of like objects. RoboLang has no 'for each', so "
                                  "every instance is written out by name and the count is fixed."),
    "bimanual_hold": ("language", "The demonstration holds a second object while holding the first. A RoboLang robot "
                                  "holds one object, so a release of the first is inferred."),
    "arm_handover": ("language", "A hand-over between the robot's own two arms. RoboLang addresses a robot, "
                                 "not one of its arms."),
    "arm_assignment": ("language", "The span says which arm acts. RoboLang cannot address one arm of a robot."),
    "containment": ("language", "A container is moved with objects inside it. RoboLang locations do not move with "
                                "objects, so the contents stay where they were."),
    "insertion": ("language", "An insertion becomes a placement. Fit, alignment and force cannot be stated."),
    "assumed_result": ("data", "A declared action whose end state the data never names. The result label is "
                               "assumed by the extractor."),
    "ungrounded_intent": ("data", "The task text states an intent that no span grounds."),
    "location_conflict": ("data", "A span names a location that contradicts where the object was tracked."),
    "held_at_end": ("data", "An object is still held when the recording ends. No goal can be stated for it."),
    "no_rule": ("extractor", "No extraction rule matches the phrasing."),
    "noise": ("noise", "Not a task step: an operator mistake, a vague adjustment, the end-of-recording reset, "
                       "or a repeated pick-up."),
}

_EXCLUDED = {
    "mistake": "operator error marker, not a task step",
    "adjust": "unspecified adjustment, no object or result",
    "reset both arms": "robot reset at the end of the recording, not part of the task",
}


def ident(text: str) -> str:
    name = re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_")
    if not name or not name[0].isalpha():
        name = "x_" + name
    return name + "_" if name in RESERVED else name


def noun(text: str) -> str:
    text = re.sub(r"^(?:the|a|an) ", "", text.strip())
    text = re.sub(r"s$", "", text) if text.endswith(("cards", "legos")) else text
    return ident(text)


def location(text: str, prep: str) -> str:
    text = text.strip()
    m = _SURFACE.match(text)
    if m:
        return ident(f"{m['surface']} {m['pos']}")
    prefix = {"into": "in", "in": "in", "from": "in", "on": "on", "at": "at", "to": "at"}[prep]
    return ident(f"{prefix} {re.sub(r'^(?:the|a) ', '', text)}")


@dataclass
class Evidence:
    kind: str            # "stmt", "pre", "goal", "excluded", "unsupported"
    text: str            # the RoboLang text, or the span text for excluded/unsupported
    classification: str  # observed / inferred / specified / excluded / unsupported
    rule: str
    span: int | None = None
    frames: tuple[int, int] | None = None
    source: str | None = None


@dataclass
class Candidate:
    task_name: str
    source: str
    world: dict
    evidence: list[Evidence]
    objects: list[str]
    locations: list[str]
    actions: list[str]
    gaps: list[dict] = field(default_factory=list)

    @property
    def emitted(self) -> bool:
        return bool(self.source)


class _Builder:
    def __init__(self) -> None:
        self.plan: list[tuple[str, Evidence]] = []
        self.evidence: list[Evidence] = []
        self.robot_loc = START
        self.held: str | None = None
        self.current: dict[str, str] = {}       # noun -> current instance
        self.count: dict[str, int] = {}         # noun -> instances so far
        self.loc: dict[str, str | None] = {}    # instance -> location (None while held)
        self.init: dict[str, tuple[str, str]] = {}  # instance -> (location, classification)
        self.placed: set[str] = set()
        self.state: dict[str, tuple[str, str]] = {}  # instance -> (last verb, its result label)
        self.actions: dict[str, str] = {}       # declared action -> result label
        self.gaps: list[dict] = []
        self.noun_of: dict[str, str] = {}       # instance -> noun
        self.created_at: dict[str, int] = {}    # instance -> span index that introduced it
        self.span: tuple[int, dict] | None = None

    # -- emission --
    def emit(self, stmt: str, cls: str, rule: str) -> None:
        i, a = self.span
        ev = Evidence("stmt", stmt, cls, rule, i, (a["start_idx"], a["end_idx"]), a["text"])
        self.plan.append((stmt, ev))
        self.evidence.append(ev)

    def skip(self, cls: str, category: str, reason: str) -> None:
        i, a = self.span
        self.evidence.append(Evidence(cls, a["text"], cls, reason, i, (a["start_idx"], a["end_idx"]), a["text"]))
        self.gap(category, reason)

    def gap(self, category: str, detail: str, span: int | None = -1) -> None:
        assert category in GAPS, category
        i, a = self.span if span == -1 else (span, None)
        self.gaps.append({"category": category, "span": i, "detail": detail})

    # -- world tracking --
    def new_instance(self, n: str, at: str | None) -> str:
        k = self.count.get(n, 0) + 1
        self.count[n] = k
        inst = n if k == 1 else f"{n}_{k}"
        self.current[n] = inst
        self.noun_of[inst] = n
        self.created_at[inst] = self.span[0]
        if at:
            self.init[inst] = (at, "observed")
        else:
            at = ident(f"{n} origin")
            self.init[inst] = (at, "inferred")
        self.loc[inst] = at
        return inst

    def go(self, to: str, cls: str, rule: str) -> None:
        if self.robot_loc != to:
            self.emit(f"move {ROBOT} to {to};", cls, rule)
            self.robot_loc = to

    def release_other(self, keep: str) -> None:
        if self.held and self.held != keep:
            other = self.held
            self.emit(f"place {ROBOT} {other} at {self.robot_loc};", "inferred",
                      "single-gripper model: set down the held object before taking another (bimanual hold)")
            self.loc[other], self.held = self.robot_loc, None
            self.placed.add(other)
            self.gap("bimanual_hold", f"{other} set down at {self.robot_loc} to take another object")

    def take(self, inst: str, cls: str, rule: str) -> None:
        if self.held == inst:
            return
        self.release_other(inst)
        self.go(self.loc[inst], cls, rule)
        self.emit(f"grasp {ROBOT} {inst};", cls, rule)
        self.held, self.loc[inst] = inst, None

    def put(self, inst: str, at: str, cls: str, rule: str) -> None:
        inside = ident(f"in {self.noun_of[inst]}")
        contents = sorted(o for o, where in self.loc.items() if where == inside)
        if contents:
            self.gap("containment", f"{inst} moved to {at} with {', '.join(contents)} inside; they stay at {inside}")
        self.go(at, cls, rule)
        self.emit(f"place {ROBOT} {inst} at {at};", cls, rule)
        self.held, self.loc[inst] = None, at
        self.placed.add(inst)

    def instance_for_use(self, n: str, at: str | None) -> str:
        inst = self.current.get(n)
        return inst if inst else self.new_instance(n, at)

    # -- span rules --
    def span_rule(self, i: int, a: dict) -> None:
        self.span = (i, a)
        text = re.sub(r"\.$", "", a["text"].strip().lower())
        if text in _EXCLUDED:
            return self.skip("excluded", "noise", _EXCLUDED[text])
        if text.startswith("pass "):
            return self.skip("unsupported", "arm_handover", "hand-over between the robot's own arms")
        if m := _PICK.match(text):
            n, at = noun(m["obj"]), location(m["loc"], "from") if m["loc"] else None
            if m["arm"]:
                self.gap("arm_assignment", f"'{m['arm']}' arm named; the candidate uses the robot as a whole")
            inst = self.current.get(n)
            if inst and self.held == inst:
                return self.skip("excluded", "noise", "repeated pick-up of the object already held")
            # A new instance only when the last one was deposited into a container ("in_*") and the
            # pick-up is from elsewhere: one more LEGO, card or pen. A singleton re-picked from a
            # differently named surface keeps its identity, at its tracked location.
            here = self.loc.get(inst) if inst else None
            if inst is None or (at is not None and here and here.startswith("in_") and here != at):
                inst = self.new_instance(n, at)
            elif at is not None and here is not None and here != at:
                self.gap("location_conflict", f"{inst} picked from {at} but tracked at {here}; tracked kept")
            return self.take(inst, "observed", "pick up X from L -> move to L; grasp X")
        if m := _PLACE.match(text) or _INSERT.match(text):
            insert = text.startswith("insert")
            n, at = noun(m["obj"]), location(m["loc"], "into" if insert else m["prep"])
            inst = self.instance_for_use(n, None)
            if self.held != inst:
                self.take(inst, "inferred", "place without a preceding pick-up: grasp implied")
            rule = "insert X into Y -> place X at in_Y (insertion precision not modelled)" if insert \
                else "place X in/on/at L -> move to L; place X at L"
            if insert:
                self.gap("insertion", f"{inst} into {at}: modelled as a placement")
            return self.put(inst, at, "inferred" if insert else "observed", rule)
        if m := _MOVE.match(text):
            n, at = noun(m["obj"]), location(m["loc"], "to")
            inst = self.instance_for_use(n, None)
            if self.held != inst:
                self.take(inst, "inferred", "move X to L: grasp of X implied")
            return self.put(inst, at, "observed", "move X to L -> carry X to L and set it down")
        if m := _DO.match(text):
            verb, n = ident(m["verb"]), noun(m["obj"])
            loc_text = (m["loc"] or "").strip()
            at, part = None, None
            if loc_text and _SURFACE.match(loc_text):
                at = location(loc_text, m["prep"])
            elif loc_text:
                # "open the button on the card holder": an action on a part acts on its owner.
                part, n = n, noun(loc_text)
            inst = self.instance_for_use(n, at)
            if self.held != inst:
                self.go(self.loc[inst], "inferred", "a declared action needs the robot at its target")
            action = f"{verb}_{part}" if part else verb
            label = f"{part}_{ACTIONS[verb]}" if part else ACTIONS[verb]
            self.actions[action] = label
            self.state[inst] = (verb, label)
            what = f"'{m['verb']}' on part '{part}' of {inst}" if part else f"'{m['verb']}'"
            self.gap("assumed_result", f"do {action} {inst}: result '{label}' assumed")
            return self.emit(f"do {ROBOT} {action} {inst};", "inferred",
                             f"{what} as a declared action; result label '{label}' assumed")
        return self.skip("unsupported", "no_rule", "no extraction rule matches this phrasing")


def extract(episode: dict) -> Candidate:
    b = _Builder()
    spans = sorted(enumerate(episode["annotations"]), key=lambda s: (s[1]["start_idx"], s[0]))
    for i, a in spans:
        b.span_rule(i, a)

    task_name = ident(f"{episode['task']} {episode['episode_hash'][:8]}")
    b.span = None
    pre = [(f"robot_ready {ROBOT};", Evidence("pre", f"robot_ready {ROBOT};", "specified",
                                              "engineering requirement: robot ready before any motion"))]
    for inst, (at, cls) in b.init.items():
        c = f"object_at {inst} {at};"
        pre.append((c, Evidence("pre", c, cls, "initial position from the first span naming the object"
                                if cls == "observed" else "initial position not stated: placeholder location")))
    goal = []
    for inst in b.init:
        if inst in b.placed and b.loc[inst] is not None:
            c = f"object_at {inst} {b.loc[inst]};"
            goal.append((c, Evidence("goal", c, "observed", "final placement observed in the demonstration")))
        elif b.loc[inst] is None:
            b.gap("held_at_end", f"{inst} is still held at the end: no goal stated for it", None)
    for inst, (verb, label) in b.state.items():
        if verb in CHECKED_ACTIONS:
            c = f'in_state {inst} "{label}";'
            goal.append((c, Evidence("goal", c, "inferred", f"last declared action on {inst} was '{verb}'")))
    for n, k in b.count.items():
        if k > 1:
            second = f"{n}_2"
            b.gap("set_iteration", f"{k} instances of {n} written out one by one", b.created_at[second])
    if "by color" in episode.get("task_description", "").lower():
        b.gap("ungrounded_intent", "task says 'by color'; no span names a colour or a per-colour container", None)

    for g in b.gaps:
        a = episode["annotations"][g["span"]] if g["span"] is not None else None
        g["text"] = a["text"] if a else None
        g["frames"] = [a["start_idx"], a["end_idx"]] if a else None

    objects = list(b.init)
    locs = sorted({at for at, _ in b.init.values()} | {loc for loc in b.loc.values() if loc}
                  | {s.split(" to ")[-1].rstrip(";") for s, _ in b.plan if s.startswith("move ")}
                  | {s.split(" at ")[-1].rstrip(";") for s, _ in b.plan if s.startswith("place ")})
    evidence = [e for _, e in pre] + [e for _, e in goal] + b.evidence
    world = _world(b, objects, locs, task_name)
    if not goal or not b.plan:
        return Candidate(task_name, "", world, evidence, objects, locs, sorted(b.actions), b.gaps)

    params = [f"robot {ROBOT}"] + [f"object {o}" for o in objects] + [f"location {loc}" for loc in locs]
    lines = [
        f"robolang {LANGUAGE};",
        f"// Candidate extracted from EgoVerse episode {episode['episode_hash']} ({episode['license']}).",
        f"// Task: {episode['task']}. Evidence: [class #span]. Not a reviewed program.",
        "",
        f"task {task_name}({', '.join(params)}) {{",
        "    pre {",
        *(f"        {c} // [{e.classification}]" for c, e in pre),
        "    }",
        "    goal {",
        *(f"        {c} // [{e.classification}]" for c, e in goal),
        "    }",
        "    plan {",
        *(f"        {s} // [{e.classification} #{e.span}]" for s, e in b.plan),
        "    }",
        "}",
        "",
    ]
    return Candidate(task_name, "\n".join(lines), world, evidence, objects, locs, sorted(b.actions), b.gaps)


def _world(b: _Builder, objects: list[str], locs: list[str], task_name: str) -> dict:
    """A symbolic world in which the demonstration's initial state holds (world file 1.4: declared actions)."""
    return {
        "world_schema": "robolang.sim.world",
        "world_schema_version": "1.4",
        "locations": sorted(set(locs) | {START}),
        "regions": {},
        "robots": {ROBOT_ENTITY: {
            "ready": True, "location": START, "gripper": True,
            "actions": {a: {"target": "object", "result": b.actions[a]} for a in sorted(b.actions)},
        }},
        "objects": {o: {"present": True, "location": b.init[o][0]} for o in objects},
        "sensors": {},
        "events": [],
        "tasks": {task_name: {"bindings": {ROBOT: ROBOT_ENTITY} | {o: o for o in objects}
                                          | {loc: loc for loc in locs}}},
    }
