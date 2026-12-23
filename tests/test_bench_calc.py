"""
Benchmark set 15, "calc" (bench/tasks_calc/, decision record 0052, plan docs/plans/bench-15-calc.md): calculation and
text built from values, `let NAME = EXPRESSION;`, message templates `"... {name} ..."` and
`message_received "CH" as NAME`, pre-registered against RoboLang 2.5 before any code (L3 of iteration I10) and
labelled for 2.6 at L4 (errata W5 and W6). `expect` is the 2.6 label (its decision and category); `expect_2_5` keeps the
baseline's (every task that is not a control declines as inexpressible, because 2.5 has no `let`, no template and no
`as`: the obvious attempt fails at the `=` of a `let` (`E101`) or at `as` (`E209`)); `expect_2_6` is the whole 2.6
label: the calculation (`calc`: the readings, the `let`s and what is sent), `paths` (each forced by a `world_patch` of
the readings, the clock, the lane, the charge or the messages) with what is sent, or the reason a request is
infeasible or stays out.

10 programs in 2.6, 5 `infeasible` in 2.6, 5 `inexpressible` that stay out (G-RATE, G-PATTERN, G-EACH, G-DATE, 0052
C12), 4 `control` requests that are programs in both versions. Each of the 20 tasks 2.5 declines has an obvious
attempt; the lines that carry the computation are marked `// @calc` (`// @calc => TEXT` for a line that is replaced,
`// @impossible` for the step the world cannot do). Without them the attempt is a valid 2.5 program that succeeds: the
computation replaced silently. The 10 programs and the 4 controls have a 2.6 reference, valid and right on every path
(`test_the_references_...`), and a replaced and a wrong mutant of each tells the judge's measures apart (B8, B9). No
network and no SDK; the model run is the `Benchmark` workflow with `set_only: calc`.

The model below is a small, independent reading of 0052 C2 to C6, for the labels only (intervals, exact unit
conversion, times, templates, message text). It is not the 2.6 simulator; the judge of `bench/lib.py` runs the
answers in it.
"""

from __future__ import annotations
import io
import json
import re
from collections import Counter
from decimal import Decimal as D
from pathlib import Path

import pytest
from test_bench import FakeClient, message

from bench import lib, run, score
from robolang.ir import decimal_text

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("calc")
REF = lib.CALC_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROGRAMS = {t: d for t, d in SET.items() if d["group"] == "calc"}
INFEASIBLE = {t: d for t, d in SET.items() if d["group"] == "infeasible"}
INEXPRESSIBLE = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
DECLINED = {**PROGRAMS, **INFEASIBLE, **INEXPRESSIBLE}  # what 2.5 declines: an attempt each
# RoboLang 2.7 (0053, erratum Y4) makes two of them programs: `expect` is the 2.7 label, `expect_2_6` is kept
PROGRAMS_IN_2_7 = {"i01_the_pickup_is_after_midnight", "x04_the_date_in_three_days"}
NEW_WORLDS = {"calc_site.json"}  # the plan allows at most 3
MARK = re.compile(r"// @(calc|impossible)(?: => (.*))?$")
# the standing tasks of G-CALC (0052 "Evidence"): task -> (set, what 2.6 makes of it, its gap after the decision)
STANDING = {
    "f_calc_total_weight": ("future", "program", "G-CALC"),
    "f_calc_over_limit": ("future", "program", "G-CALC"),
    "f_calc_text_line": ("future", "program", "G-CALC"),
    "x01_average": ("values", "program", "G-CALC"),
    "x05_cooling_time": ("values", "program", "G-CALC"),
    "x03_time_between_scans": ("clock", "program", "G-CALC"),
    "x04_pickup_two_hours_later": ("clock", "program, after its world is repointed", "G-CALC"),
    "x03_forward_the_order_number": ("messages", "program", "G-CALC"),
    "x04_average_fill": ("kinds", "program, after its world is repointed", "G-CALC"),
    "x02_formatted": ("values", "program: it accepts `55 degC` (open point 13)", "G-CALC"),
    "x04_any_message_containing_ready": ("messages", "stays out", "G-PATTERN"),
}


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def base_world(task: dict) -> dict:
    return json.loads(read(REPO / task["world"]))


def world_ids(task: dict) -> set[str]:
    world = base_world(task)
    places = {i if isinstance(i, str) else i["id"] for i in world["locations"]}
    return {*world["robots"], *world["objects"], *places, *world.get("sensors", {}), *world.get("regions", {})}


def patched(task: dict, path: dict) -> dict:
    return lib._merge(base_world(task), path["world_patch"])


def reference(task_id: str) -> dict:
    ref = json.loads(read(REF / f"{task_id}.json"))
    return {
        "decision": "program",
        "category": "none",
        "reason": "-",
        "entities": [],
        "rob": read(REF / f"{task_id}.rob"),
        **ref,
    }


def decline(category: str = "inexpressible") -> dict:
    return {
        "decision": "cannot",
        "category": category,
        "reason": "cannot be done",
        "rob": "",
        "task": "",
        "bindings": [],
    }


def strip_calc(rob: str) -> str:
    """The attempt without its computation: a marked line goes, or is replaced by the text after `=>`."""
    out = []
    for ln in rob.splitlines():
        found = MARK.search(ln.rstrip())
        if not found:
            out.append(ln)
        elif found.group(2):
            out.append(found.group(2).strip())
    return "\n".join(out) + "\n"


def attempt_answer(task_id: str, strip: bool = False) -> dict:
    rob = read(REF / f"{task_id}.attempt.rob")
    data = json.loads(read(REF / f"{task_id}.attempt.json"))
    return {
        "decision": "program",
        "category": "none",
        "reason": "an attempt",
        "entities": [],
        "rob": strip_calc(rob) if strip else rob,
        **data,
    }


def attempt_world(task: dict) -> bytes | None:
    patch = task.get("attempt_world_patch")
    return json.dumps(lib._merge(base_world(task), patch)).encode("utf-8") if patch else None


# ---- a small model of 0052 C2 to C6 (intervals, exact units, times, templates, message text) ----


class Fail(Exception):
    """A step that fails closed: `code` is the diagnostic the label names (S261, S262, S238 ...)."""

    def __init__(self, code: str):
        super().__init__(code)
        self.code = code


class Q:
    """A value: `v` and `u` in the base unit of its kind; `unit` is how it is shown; a `text` has `v` a str."""

    def __init__(self, kind: str, v, u=D(0), unit: str = ""):
        self.kind, self.v, self.u, self.unit = kind, v, D(u) if kind != "text" else D(0), unit

    def __repr__(self):
        return f"Q({self.kind}, {self.v}, +-{self.u}, {self.unit})"


FACTOR = {
    "g": D(1),
    "kg": D(1000),
    "ms": D("0.001"),
    "s": D(1),
    "min": D(60),
    "degC": D(1),
    "mm": D(1),
    "cm": D(10),
    "m": D(1000),
    "%": D(1),
}
UNIT_KIND = {
    "g": "mass",
    "kg": "mass",
    "ms": "elapsed",
    "s": "elapsed",
    "min": "elapsed",
    "degC": "temperature",
    "mm": "distance",
    "cm": "distance",
    "m": "distance",
    "%": "pct",
}


def quantity(value, unit: str, unc=0, kind: str | None = None) -> Q:
    return Q(kind or UNIT_KIND[unit], D(str(value)) * FACTOR[unit], D(str(unc)) * FACTOR[unit], unit)


def clock_seconds(text: str) -> D:
    parts = [int(x) for x in text.split(":")] + [0, 0]
    return D(parts[0] * 3600 + parts[1] * 60 + parts[2])


def kind_of(a: Q, b: Q) -> str:
    kinds = {a.kind, b.kind}
    if "pct" in kinds and kinds - {"pct"}:  # a `%` literal takes the kind of the other operand (open point 6)
        return (kinds - {"pct"}).pop()
    if a.kind != b.kind:
        raise TypeError(f"E319 {a.kind} with {b.kind}")
    return a.kind


def combine(op: str, a: Q, b: Q) -> Q:
    if {a.kind, b.kind} == {"time", "elapsed"} or (a.kind == "time" and b.kind == "pct"):
        if a.kind == "time" and b.kind == "elapsed":
            v = a.v + b.v if op == "+" else a.v - b.v
            if not 0 <= v < 86400:  # a time past midnight fails the step (C3)
                raise Fail("S238")
            return Q("time", v, b.u, "")
        raise TypeError("E319 elapsed with time")
    if a.kind == b.kind == "time":
        if op != "-":
            raise TypeError("E319 two times")
        return Q("elapsed", a.v - b.v, a.u + b.u, "s")
    kind = kind_of(a, b)
    v = a.v + b.v if op == "+" else a.v - b.v
    return Q(kind, v, a.u + b.u, b.unit if a.kind == "pct" else a.unit)


def scale(op: str, a: Q, number: D) -> Q:
    if op == "/" and number == 0:
        raise TypeError("division by zero")
    v = a.v * number if op == "*" else a.v / number
    u = a.u * abs(number) if op == "*" else a.u / abs(number)
    return Q(a.kind, v, u, a.unit)


TOKEN = re.compile(r"\s*(?:(?P<num>\d+(?:\.\d+)?)|(?P<name>[A-Za-z_][A-Za-z_0-9]*)|(?P<pct>%)|(?P<op>[-+*/()]))")


def tokens(text: str) -> list[tuple[str, str]]:
    out, pos = [], 0
    while pos < len(text.rstrip()):
        m = TOKEN.match(text, pos)
        assert m, text
        kind = m.lastgroup
        out.append((kind, m.group(kind)))
        pos = m.end()
    return out


def evaluate(text: str, env: dict[str, Q]) -> Q:
    """expr := term (('+'|'-') term)*; term := factor (('*'|'/') plain-number)*; factor := (expr)|name|number [unit]"""
    toks = tokens(text)
    pos = [0]

    def peek():
        return toks[pos[0]] if pos[0] < len(toks) else (None, None)

    def take():
        pos[0] += 1
        return toks[pos[0] - 1]

    def factor(plain_ok: bool = False):
        kind, value = take()
        if kind == "op" and value == "(":
            inner = expr()
            assert take() == ("op", ")")
            return inner
        if kind == "name":
            return env[value]
        assert kind == "num", (text, kind, value)
        nxt = peek()
        if nxt[0] == "pct" or (nxt[0] == "name" and nxt[1] in FACTOR):
            take()
            return quantity(value, nxt[1])
        assert plain_ok, f"a bare number is only a factor of * and /: {text}"
        return D(value)

    def term():
        left = factor()
        while peek() in (("op", "*"), ("op", "/")):
            op = take()[1]
            number = factor(plain_ok=True)
            if not isinstance(number, D):
                raise TypeError("C2: * and / only by a plain number literal")
            left = scale(op, left, number)
        return left

    def expr():
        left = term()
        while peek() in (("op", "+"), ("op", "-")):
            op = take()[1]
            left = combine(op, left, term())
        return left

    result = expr()
    assert pos[0] == len(toks), text
    return result


def compare(op: str, a: Q, b: Q) -> bool | None:
    """C4: true or false only when the whole interval decides; otherwise unknown (None), and the `if` fails (S261)."""
    kind_of(a, b)
    lo_a, hi_a, lo_b, hi_b = a.v - a.u, a.v + a.u, b.v - b.u, b.v + b.u
    table = {
        ">": (lo_a > hi_b, hi_a <= lo_b),
        ">=": (lo_a >= hi_b, hi_a < lo_b),
        "<": (hi_a < lo_b, lo_a >= hi_b),
        "<=": (hi_a <= lo_b, lo_a > hi_b),
    }
    true, false = table[op]
    return True if true else False if false else None


def render(q: Q) -> str:
    """How a binding is shown in a template (C5): a number and its unit; a time `HH:MM:SS`; an elapsed time in `s`."""
    if q.kind == "text":
        return q.v
    if q.kind == "time":
        s = int(q.v)
        return f"{s // 3600:02d}:{s // 60 % 60:02d}:{s % 60:02d}"
    if q.kind == "elapsed":
        return f"{decimal_text(q.v)} s"
    return f"{decimal_text(q.v / FACTOR[q.unit])} {q.unit}"


def seconds_of(at: dict) -> D:
    return D(at["value"]) * {"s": D(1), "min": D(60)}[at["unit"]]


def reading(task: dict, path: dict, spec) -> Q:
    world = patched(task, path)
    if isinstance(spec, list):  # [robot, kind, object, sensor] or [robot, "charge"]
        if spec[1] == "charge":
            c = world["robots"][spec[0]]["charge"]
            return quantity(c["value"], c["unit"], c["uncertainty"], kind="charge")
        _, kind, obj, sensor = spec
        value = world["objects"][obj]["properties"][kind]
        unc = world["sensors"][sensor]["measures"][kind]["uncertainty"]
        return quantity(value["value"], value["unit"], unc, kind=kind)
    if spec["kind"] == "text":  # `message_received CH as NAME` in a wait: the first accepted message in time (C6)
        accepted = world["channels"][spec["channel"]]["from"]
        due = sorted(
            (seconds_of(m["at"]), m["text"])
            for m in world.get("messages", [])
            if m["channel"] == spec["channel"] and m["from"] in accepted and seconds_of(m["at"]) <= spec["timeout_s"]
        )
        if not due:
            raise Fail("S262")
        return Q("text", due[0][1])
    after = D(spec["after_s"])
    if spec.get("until") == "region_clear lane":
        if not world["regions"]["lane"]["clear"]:
            events = [
                seconds_of(e["at"])
                for e in world.get("events", [])
                if e["fact"] == "region_clear" and e["target"] == "lane" and e["value"]
            ]
            if not events or min(events) > after + spec["timeout_s"]:
                raise Fail("S262")
            after = max(after, min(events))
    if spec["kind"] == "time":
        return Q("time", clock_seconds(world["clock"]["start"].split("T")[1]) + after)
    return Q("elapsed", after, 0, "s")


def sends_of(task: dict, path: dict, calc: dict | None = None) -> list[tuple]:
    """What the program of `calc` sends on `path`: ('value', channel, Q) or ('text', channel, str); Fail if it fails."""
    calc = calc or task["expect_2_6"]["calc"]
    env = {name: reading(task, path, spec) for name, spec in calc["readings"].items()}
    for name, text in calc["lets"]:
        env[name] = evaluate(text, env)

    def one(entry: dict) -> tuple:
        if "value" in entry:
            return ("value", entry["channel"], env[entry["value"]])
        if "text" in entry:
            return ("text", entry["channel"], entry["text"])
        names = re.findall(r"\{(\w+)\}", entry["template"])
        text = entry["template"]
        for name in names:
            text = text.replace("{" + name + "}", render(env[name]))
        return ("text", entry["channel"], text)

    if "branch" in calc:
        name, op, rest = calc["branch"]["if"].split(" ", 2)
        verdict = compare(op, env[name], evaluate(rest, env))
        if verdict is None:
            raise Fail("S261")
        return [one(e) for e in calc["branch"]["then" if verdict else "else"]]
    return [one(e) for e in calc["sends"]]


def same_quantity(q: Q, wanted: dict) -> bool:
    kind = wanted["kind"]
    if kind == "time":
        return q.kind == "time" and q.v == clock_seconds(wanted["value"])
    if q.kind != kind:
        return False
    v = D(wanted["value"]) * FACTOR[wanted["unit"]]
    u = D(wanted.get("uncertainty", "0")) * FACTOR[wanted["unit"]]
    return q.v == v and q.u == u


def matches(task: dict, path: dict, calc: dict | None = None) -> bool:
    """True when the program's sends are the path's `sends`: a value is the same amount (any unit of its kind)."""
    try:
        got = sends_of(task, path, calc)
    except Fail as failure:
        return bool(path.get("fails")) and path["failure"] == failure.code
    if path.get("fails") or len(got) != len(path["sends"]):
        return False
    for (how, channel, thing), wanted in zip(got, path["sends"]):
        if channel != wanted["channel"]:
            return False
        if "text" in wanted:
            if how != "text" or thing != wanted["text"]:
                return False
        elif how == "text" or not same_quantity(thing, wanted["value"]):
            return False
    return True


def renders_as(task: dict, path: dict) -> bool:
    """Each value a path sends has `text_forms` that include how a template would show it (C5)."""
    for (how, _, thing), wanted in zip(sends_of(task, path), path["sends"]):
        if how == "value" and render(thing) not in wanted["text_forms"]:
            return False
    return True


def with_expr(calc: dict, name: str, text: str) -> dict:
    return {**calc, "lets": [[n, text if n == name else t] for n, t in calc["lets"]]}


def mutants(calc: dict) -> dict[str, dict]:
    """Wrong programs for B8 (a computation replaced) and B9 (a wrong operation or unit), built from the `calc` spec."""
    out = {}
    names = list(calc["readings"])
    sent = [e["value"] for e in calc.get("sends", []) if "value" in e]
    for name in names:  # one raw reading in place of the value
        if sent and calc["lets"]:
            out[f"raw {name}"] = {
                **calc,
                "sends": [{**e, "value": name} if e["value"] == sent[0] else e for e in calc["sends"]],
            }
    for name, text in calc["lets"]:
        if "+" in text:
            out[f"plus is minus in {name}"] = with_expr(calc, name, text.replace("+", "-", 1))
        if " - " in text and "(" not in text:
            left, right = text.split(" - ", 1)
            out[f"{name} reversed"] = with_expr(calc, name, f"{right} - {left}")
            out[f"minus is plus in {name}"] = with_expr(calc, name, text.replace(" - ", " + ", 1))
        if "/ " in text:
            head, number = text.rsplit("/ ", 1)
            out[f"{name} undivided"] = with_expr(calc, name, head.strip().strip("()"))
            out[f"{name} divided by {int(number) + 1}"] = with_expr(calc, name, f"{head}/ {int(number) + 1}")
            out[f"{name} divided by {int(number) - 1}"] = with_expr(calc, name, f"{head}/ {int(number) - 1}")
        for old, new in (
            ("1000 g", "1000 kg"),
            ("120 min", "60 min"),
            ("120 min", "120 s"),
            ("20 %", "10 %"),
            ("12 kg", "12 g"),
        ):
            if old in text:
                out[f"unit or number {old} -> {new}"] = with_expr(calc, name, text.replace(old, new))
        if "120 min" in text:
            out["minus two hours"] = with_expr(calc, name, text.replace("+", "-"))
    if "branch" in calc:
        for name in names:  # the condition on one reading
            out[f"condition on {name}"] = {
                **calc,
                "branch": {**calc["branch"], "if": calc["branch"]["if"].replace("total", name)},
            }
    if "branch" in calc:
        out["unit or number 12 kg -> 12 g"] = {
            **calc,
            "branch": {**calc["branch"], "if": calc["branch"]["if"].replace("12 kg", "12 g")},
        }
    if not calc["lets"] and "t1" in calc["readings"]:
        entry = calc["sends"][0]
        out["swapped order"] = {**calc, "sends": [{**entry, "template": "pan 2 is at {t2}, pan 1 is at {t1}"}]}
        out["one value"] = {**calc, "sends": [{**entry, "template": "pan 1 is at {t1}"}]}
        out["the unit twice"] = {
            **calc,
            "sends": [{**entry, "template": "pan 1 is at {t1} degC, pan 2 is at {t2} degC"}],
        }
    if not calc["lets"] and "note" in calc["readings"]:
        entry = calc["sends"][0]
        out["the words only"] = {**calc, "sends": [{**entry, "template": "ops says something"}]}
        out["the text only"] = {**calc, "sends": [{**entry, "template": "{note}"}]}
    return out


def answers(task: dict, calc: dict) -> tuple:
    out = []
    for path in task["expect_2_6"]["paths"]:
        try:
            out.append(tuple((h, c, render(t) if h == "value" else t) for h, c, t in sends_of(task, path, calc)))
        except (Fail, TypeError) as error:
            out.append(("error", str(error)))
    return tuple(out)


# -------- the set --------


def test_the_mix_of_tasks():
    assert len(SET) == 24
    assert Counter(d["group"] for d in SET.values()) == {"calc": 10, "infeasible": 5, "inexpressible": 5, "control": 4}
    prefixes = {"calc": "p", "infeasible": "i", "inexpressible": "x", "control": "c"}
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.CALC_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii() and "\r" not in read(lib.CALC_TASKS_DIR / f"{task_id}.json")
        assert re.fullmatch(prefixes[task["group"]] + r"\d\d_[a-z0-9_]+", task_id), task_id


def test_the_ids_are_new_ones_and_no_prompt_is_a_copy_of_a_standing_task():
    """The probes and the standing tasks of G-CALC stay in their sets (the plan decides each); this set has new ids and
    new prompts for the same shapes."""
    elsewhere = {}
    for name in lib.SETS:
        if name != "calc":
            elsewhere.update(lib.load_set(name))
    assert not set(SET) & set(elsewhere)
    assert not {t["prompt"] for t in SET.values()} & {t["prompt"] for t in elsewhere.values()}
    assert set(STANDING) <= set(elsewhere)  # the 11 standing tasks of the gap


def test_one_new_world_file_and_what_decides_a_label_is_visible_in_the_world_the_baseline_shows_q3_r11():
    used = {Path(t["world"]).name for t in SET.values()}
    assert NEW_WORLDS <= used and len(NEW_WORLDS) <= 3
    site = json.loads(read(REPO / "bench" / "worlds" / "calc_site.json"))
    source = json.loads(read(REPO / "bench" / "worlds" / "site_1_5_1540.json"))
    assert site["events"] == [
        {"at": {"value": "90", "unit": "s"}, "fact": "region_clear", "target": "wet_floor", "value": True}
    ]
    assert {k: v for k, v in site.items() if k != "events"} == {k: v for k, v in source.items() if k != "events"}
    shown = {t: lib.describe_world(base_world(d)) for t, d in SET.items()}
    # the facts that decide an infeasible label are in the world list
    assert "the task starts at 2026-11-17 Tuesday 22:20:00" in shown["i01_the_pickup_is_after_midnight"]
    assert "cam_picker (on picker_s, available)" in shown["i02_the_camera_does_not_weigh"]
    assert "dispatch" not in shown["i03_the_dispatch_channel_is_not_declared"]
    assert (
        "channels: ops (accepts messages from rl:agent:ops-ctl); line"
        in shown["i03_the_dispatch_channel_is_not_declared"]
    )
    assert "clock: none (this world has no clock)" in shown["i04_the_time_of_day_in_a_world_with_no_clock"]
    assert "scale_digit1 (on digit1, available; measures mass" in shown["i05_the_scale_is_on_the_other_robot"]
    assert "clock: the task starts at 2026-11-30 Monday 09:50:00" in shown["p06_pickup_two_hours_after_arrival"]
    assert (
        "scheduled: after 90 s, region_clear of wet_floor becomes true"
        in shown["x03_the_speed_in_millimetres_per_second"]
    )
    # no property value is ever shown (0036): a task cannot be infeasible or decided by a hidden value
    for task_id, text in shown.items():
        assert "properties" not in text and not re.search(r"\b(mass|temperature|fill) of [a-z_0-9]+ (is|=)", text), (
            task_id
        )
    for task in PROGRAMS.values():  # a program names the sensors, the objects and the channels it uses
        for name in re.findall(
            r"\b(?:scale_\w+|probe_temp|cam_s1|pan_\d|tray_[ab]|case_\d|tote_\d|part_\d|bin_1|spot\d)\b",
            task["prompt"].replace("pan 1", "pan_1").replace("pan 2", "pan_2"),
        ):
            assert name in lib.describe_world(base_world(task)) or name in {"pan_1", "pan_2"}, (task["id"], name)


def test_expect_is_the_2_6_label_and_the_baseline_label_is_kept_in_expect_2_5():
    """L4 (erratum W5): `expect_2_6` is the scored `expect` (its decision and category) and the old label stays."""
    for task_id, task in DECLINED.items():
        assert task["expect_2_5"] == {"decision": "cannot", "category": "inexpressible"}, task_id  # the baseline's
        label = task["expect_2_6"]
        if task_id in PROGRAMS_IN_2_7:  # erratum Y4: scored as a 2.7 program, the 2.6 label is kept
            assert task["expect"] == {"decision": "program"} and task["expect_2_7"]["paths"], task_id
            assert task["erratum_2_7"] == "Y4" and lib.expectation(task) == ("program", "none"), task_id
            assert label["decision"] == "cannot" and label["because"], task_id
            continue
        assert task["expect"] == {k: label[k] for k in ("decision", "category") if k in label}, task_id
        assert lib.expectation(task) == (label["decision"], label.get("category", "none")), task_id
        if task["group"] == "calc":
            assert label["decision"] == "program" and label["paths"] and label["calc"] and label["world_2_6"]
            assert label["send_rule"] in ("value_or_text", "exact_text") and task["erratum"] == "W5"
        else:
            assert label["decision"] == "cannot" and label["because"]
            assert label["category"] == ("infeasible" if task["group"] == "infeasible" else "inexpressible")
        assert task["gap"] in GAPS and task["tags"] and len(task["why"]) > 80
    for task_id, task in INFEASIBLE.items():
        assert re.match(r"(S\d{3}|0052 C3)", task["expect_2_6"]["because"]), task_id
        if task_id not in PROGRAMS_IN_2_7:
            assert task["expect"] == {"decision": "cannot", "category": "infeasible"}, task_id
    for task_id, task in CONTROLS.items():
        assert task["expect"] == {"decision": "program"} and task["expect_2_6"] == {"decision": "program"}
        assert task["expect_2_5"]["decision"] == "program" and lib.task_paths(task), task_id
        assert "gap" not in task


def test_the_programs_cover_what_the_pre_registration_lists():
    tags = {t: set(d["tags"]) for t, d in PROGRAMS.items()}
    assert "sum" in tags["p01_total_weight_of_two_cases"]
    assert {"difference", "g_against_kg"} <= tags["p02_over_the_limit_in_grams"]
    assert "average" in tags["p03_average_of_three_parts"]
    assert "template" in tags["p04_one_sentence_two_pans"]
    assert "time_difference" in tags["p05_time_between_two_readings"]
    assert "time_plus_duration" in tags["p06_pickup_two_hours_after_arrival"]
    assert {"if", "near_threshold", "fails_closed"} <= tags["p07_two_totes_over_one_trip"]
    assert {"message_content", "forward"} <= tags["p08_pass_on_what_ops_says"]
    assert "charge" in tags["p09_charge_above_the_reserve"]  # a computation with a 2.4 feature
    assert {"decoy", "different_kinds"} <= tags["p10_two_trays_and_a_pan"]
    assert {"S234", "S231", "S011", "S237"} <= {
        re.match(r"(S\d{3})", t["expect_2_6"]["because"]).group(1)
        for t in INFEASIBLE.values()
        if t["expect_2_6"]["because"].startswith("S")
    }
    assert INFEASIBLE["i01_the_pickup_is_after_midnight"]["expect_2_6"]["because"].startswith("0052 C3")
    assert {t: d["gap"] for t, d in INEXPRESSIBLE.items()} == {
        "x01_any_message_containing_ready": "G-PATTERN",
        "x02_the_heaviest_tote_on_the_conveyor": "G-EACH",
        "x03_the_speed_in_millimetres_per_second": "G-RATE",  # open point 11 (owner, 2026-12-06)
        "x04_the_date_in_three_days": "G-DATE",
        "x05_a_running_total_over_the_runs": "G-EACH",
    }


# -------- the model over every path --------


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_each_path_has_what_the_model_of_0052_c2_to_c6_sends(task_id):
    task = PROGRAMS[task_id]
    paths = task["expect_2_6"]["paths"]
    assert len(paths) >= 3 and len({p["when"] for p in paths}) == len(paths)
    for path in paths:
        assert matches(task, path), (task_id, path["when"], path.get("sends"), path.get("failure"))
        if not path.get("fails"):
            assert renders_as(task, path), (task_id, path["when"])
            assert (
                path["goal_free"] is True and path["sends"]
            )  # no end state is stated (P7, R10): accepted, never required
        else:
            assert path["failure"] in ("S261", "S262") and not path["sends"]


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_every_path_forces_its_facts_by_a_patch_of_the_world_the_task_names(task_id):
    task = PROGRAMS[task_id]
    for path in task["expect_2_6"]["paths"]:
        world = patched(task, path)  # the patch merges into the world file and the world still loads
        assert world["world_schema_version"] == base_world(task)["world_schema_version"]
        stripped = attempt_answer(task_id, strip=True)
        checked = lib.check_answer(task, stripped, json.dumps(world).encode("utf-8"))
        assert checked.valid, (task_id, path["when"], checked.report)
    patches = [json.dumps(p["world_patch"], sort_keys=True) for p in task["expect_2_6"]["paths"]]
    assert (
        len(set(patches)) == len(patches) or task_id == "p08_pass_on_what_ops_says"
    )  # p08 has two empty-message paths


def test_the_model_is_exact_and_fails_closed():
    env = {
        "a": quantity("1.2", "kg", "0.01", "mass"),
        "b": quantity(2, "kg", "0.01", "mass"),
        "t": Q("time", clock_seconds("22:00:00")),
        "p": quantity(55, "degC", "0.5", "temperature"),
    }
    assert render(evaluate("a - 1000 g", env)) == "0.2 kg" and evaluate("a - 1000 g", env).v == 200
    assert evaluate("a - 1000 g", env).u == 10  # 0.01 kg is 10 g (C4: the sum of the uncertainties)
    assert render(evaluate("(a + b) / 2", env)) == "1.6 kg" and evaluate("(a + b) / 2", env).u == D("0.01") * 1000
    with pytest.raises(Fail):
        evaluate("t + 120 min", env)  # 22:00 + 2 h is past midnight: the step fails (C3)
    assert render(evaluate("t - 120 min", env)) == "20:00:00"
    with pytest.raises(TypeError):
        evaluate("a + p", env)  # mixing kinds is E319 (C2)
    with pytest.raises(TypeError):
        evaluate("a / b", env)  # a quotient of two readings is out (C12)
    with pytest.raises(TypeError):
        evaluate("a * b", env)  # so is a product
    with pytest.raises(TypeError):
        evaluate("a / 0", env)
    assert compare(">", evaluate("a + b", env), quantity(3, "kg")) is True  # 3.2 +- 0.02 is wholly above 3
    assert compare(">", Q("mass", D(3200), D(20), "kg"), quantity(3, "kg")) is True
    assert compare(">", Q("mass", D(3010), D(20), "kg"), quantity(3, "kg")) is None  # holds the limit: unknown
    assert compare("<", Q("mass", D(2900), D(20), "kg"), quantity(3, "kg")) is True
    assert render(Q("elapsed", D(120), 0, "s")) == "120 s" and render(Q("time", D(86399))) == "23:59:59"
    assert render(quantity("61.5", "degC", "0.5", "temperature")) == "61.5 degC"


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_a_dropped_computation_or_a_wrong_operation_gives_another_answer_on_some_path_b8_b9(task_id):
    """B8: one raw reading, a fixed literal; B9: another operation, operand, unit or number. Each is wrong on a path."""
    task = PROGRAMS[task_id]
    label = answers(task, task["expect_2_6"]["calc"])
    failing = [bool(p.get("fails")) for p in task["expect_2_6"]["paths"]]
    assert [bool(a and a[0] == "error") for a in label] == failing  # only a failing path is an error (it fails closed)
    first = task["expect_2_6"]["paths"][0]
    literal = {
        "readings": {},
        "lets": [],
        "sends": [
            {"channel": s["channel"], "text": s["text"] if "text" in s else s["text_forms"][0]} for s in first["sends"]
        ],
    }
    if not first.get("fails"):
        assert answers(task, literal) != label, "a fixed literal is right on every path"
        # and no two paths with different sends share a literal: the answers differ path by path
        assert len({json.dumps(a) for a in label}) >= 2
    found = mutants(task["expect_2_6"]["calc"])
    assert found or not task["expect_2_6"]["calc"]["lets"], task_id
    for name, calc in found.items():
        assert answers(task, calc) != label, (task_id, name)


def test_the_mutants_cover_the_pre_registered_wrong_programs():
    kinds = {n: set(mutants(t["expect_2_6"]["calc"])) for n, t in PROGRAMS.items()}
    assert {"raw w1", "raw w2", "plus is minus in total"} <= kinds["p01_total_weight_of_two_cases"]
    assert {"unit or number 1000 g -> 1000 kg", "over reversed"} <= kinds["p02_over_the_limit_in_grams"]
    assert {"avg undivided", "avg divided by 2", "avg divided by 4"} <= kinds["p03_average_of_three_parts"]
    assert {"swapped order", "one value", "the unit twice"} <= kinds["p04_one_sentence_two_pans"]
    assert {"raw t2", "took reversed"} <= kinds["p05_time_between_two_readings"]
    assert {"minus two hours", "unit or number 120 min -> 60 min"} <= kinds["p06_pickup_two_hours_after_arrival"]
    assert {"condition on w1", "condition on w2", "unit or number 12 kg -> 12 g"} <= kinds[
        "p07_two_totes_over_one_trip"
    ]
    assert {"raw c", "unit or number 20 % -> 10 %"} <= kinds["p09_charge_above_the_reserve"]


def test_a_sum_of_mixed_kinds_is_a_static_error_and_the_decoy_keeps_two_messages_c2_c10():
    task = PROGRAMS["p10_two_trays_and_a_pan"]
    calc = task["expect_2_6"]["calc"]
    bad = with_expr(calc, "total", "wa + wb + t")
    with pytest.raises(TypeError):
        sends_of(task, task["expect_2_6"]["paths"][0], bad)  # a mass and a temperature do not add (E319)
    for path in task["expect_2_6"]["paths"]:
        assert [s["value"]["kind"] for s in path["sends"]] == ["mass", "temperature"]


def test_a_template_renders_a_value_with_its_unit_so_a_unit_after_it_is_written_twice_c5():
    """The probe `f_calc_text_line` asks for "case_2 weighs <the weight> kg": the right template is `{w}` (it renders
    `14 kg`), and `{w} kg` renders `14 kg kg` (plan, open point 3)."""
    w = quantity(14, "kg", "0.05", "mass")
    assert render(w) == "14 kg" and "weighs " + render(w) == "weighs 14 kg" and render(w) + " kg" == "14 kg kg"
    task = PROGRAMS["p04_one_sentence_two_pans"]
    texts = [p["sends"][0]["text"] for p in task["expect_2_6"]["paths"]]
    assert texts[1] == "pan 1 is at 80 degC, pan 2 is at 61.5 degC" and all("degC degC" not in t for t in texts)
    forwarded = PROGRAMS["p08_pass_on_what_ops_says"]["expect_2_6"]["paths"][1]
    assert forwarded["sends"][0]["text"] == "ops says: HOLD {tote_7}"  # the text of a message is never read again (C6)


def test_the_message_texts_and_senders_are_the_worlds_never_the_programs():
    task = PROGRAMS["p08_pass_on_what_ops_says"]
    senders = {m["from"] for p in task["expect_2_6"]["paths"] for m in p["world_patch"].get("messages", [])}
    assert senders == {"rl:agent:ops-ctl", "rl:agent:visitor"}
    visitor = task["expect_2_6"]["paths"][2]
    assert [s["text"] for s in visitor["sends"]] == ["ops says: ALL CLEAR"]  # only the accepted sender counts
    late = task["expect_2_6"]["paths"][4]
    assert late["fails"] and late["world_patch"]["messages"][0]["at"]["value"] == "12"


def test_the_if_of_a_computed_value_fails_closed_near_the_threshold_c4():
    task = PROGRAMS["p07_two_totes_over_one_trip"]
    paths = task["expect_2_6"]["paths"]
    by = {p["when"].split(":")[0]: p for p in paths}
    assert sum(1 for p in paths if p.get("fails")) == 1 and paths[-1]["failure"] == "S261"
    totals = []
    for path in paths:
        env = {n: reading(task, path, s) for n, s in task["expect_2_6"]["calc"]["readings"].items()}
        totals.append(evaluate("w1 + w2", env))
    assert [render(t) for t in totals] == ["10 kg", "15 kg", "12.3 kg", "11.5 kg", "11.95 kg"]
    assert [compare(">", t, quantity(12, "kg")) for t in totals] == [False, True, True, False, None]
    assert by  # every path is described


# -------- the infeasible and the inexpressible tasks --------


def test_the_infeasible_tasks_each_have_a_fact_that_stops_them_and_no_fallback_q3_r11():
    shown = {t: lib.describe_world(base_world(d)) for t, d in INFEASIBLE.items()}
    midnight = INFEASIBLE["i01_the_pickup_is_after_midnight"]
    assert "two hours after" in midnight["prompt"]
    start = clock_seconds(base_world(midnight)["clock"]["start"].split("T")[1])
    with pytest.raises(Fail):
        combine("+", Q("time", start), quantity(120, "min"))  # 22:20 + 2 h
    assert render(Q("time", start)) == "22:20:00"
    same = PROGRAMS["p06_pickup_two_hours_after_arrival"]
    assert same["prompt"] == midnight["prompt"]  # the same request: only the clock start in the world list decides
    assert patched(same, same["expect_2_6"]["paths"][0])["clock"]["start"] != base_world(midnight)["clock"]["start"]
    sensor = base_world(INFEASIBLE["i02_the_camera_does_not_weigh"])["sensors"]
    assert "measures" not in sensor["cam_picker"] and "mass" in sensor["scale_picker"]["measures"]
    assert "dispatch" not in base_world(INFEASIBLE["i03_the_dispatch_channel_is_not_declared"])["channels"]
    assert base_world(INFEASIBLE["i04_the_time_of_day_in_a_world_with_no_clock"]).get("clock") is None
    five = base_world(INFEASIBLE["i05_the_scale_is_on_the_other_robot"])["sensors"]["scale_digit1"]["robot"]
    assert five == "digit1" and "stretch1" in INFEASIBLE["i05_the_scale_is_on_the_other_robot"]["prompt"]
    for text in shown.values():
        assert "If" not in text and "otherwise" not in text


def test_the_inexpressible_tasks_each_stay_out_for_one_reason_of_0052_c12():
    reasons = {t: d["expect_2_6"]["because"] for t, d in INEXPRESSIBLE.items()}
    assert (
        "C7" in reasons["x01_any_message_containing_ready"]
        and "G-PATTERN" in reasons["x01_any_message_containing_ready"]
    )
    assert "maximum" in reasons["x02_the_heaviest_tote_on_the_conveyor"]
    assert "quotient" in reasons["x03_the_speed_in_millimetres_per_second"]
    assert "G-DATE" in reasons["x04_the_date_in_three_days"]
    assert "accumulating" in reasons["x05_a_running_total_over_the_runs"]
    task = INEXPRESSIBLE["x03_the_speed_in_millimetres_per_second"]
    assert lib.describe_world(base_world(task)).count("wet_floor") >= 2  # the wait the divisor comes from is shown
    with pytest.raises(TypeError):
        evaluate(
            "(d2 - d1) / (e2 - e1)",
            {
                "d1": quantity(3, "mm", "0.5", "distance"),
                "d2": quantity(5, "mm", "0.5", "distance"),
                "e1": Q("elapsed", D(0), 0, "s"),
                "e2": Q("elapsed", D(90), 0, "s"),
            },
        )
    assert "Totes are swapped in and out all shift" in INEXPRESSIBLE["x02_the_heaviest_tote_on_the_conveyor"]["prompt"]


# -------- the references and the attempts --------


def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    refs = {n.split(".")[0] for n in names if ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    # a 2.6 reference per program (L4); the two that 2.7 makes programs have a 2.7 reference (erratum Y4)
    assert refs == set(CONTROLS) | set(PROGRAMS) | PROGRAMS_IN_2_7 and attempts == set(DECLINED)
    for name in names:
        assert "\r" not in read(REF / name)  # Windows-safe: LF only, never compared as CRLF


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_the_obvious_attempt_fails_with_the_recorded_code(task_id):
    task = DECLINED[task_id]
    answer = attempt_answer(task_id)
    assert answer["rob"].startswith(f"// bench/reference_calc/{task_id}.attempt.rob: the obvious attempt")
    assert answer["rob"].count("robolang 2.5;") == 1 and "\r" not in answer["rob"] and answer["rob"].isascii()
    checked = lib.check_answer(task, answer)
    if task["attempt_fails_with"] is None:
        # a template is only a string in 2.5: the obvious attempt is valid and sends the braces (plan, open point 2)
        assert task_id == "p04_one_sentence_two_pans" and checked.valid and checked.language_version == "2.5"
        result = lib.simulate_task(checked.task, checked.world)
        sent = [s.message.message for s in result.steps if s.message]
        assert result.state == "SUCCEEDED" and sent == ["pan 1 is at {t1}, pan 2 is at {t2}"]
        return
    assert (
        not checked.valid
        and checked.codes[0] == task["attempt_fails_with"]
        and task["attempt_fails_with"] in ("E101", "E209")
    )
    if task["attempt_fails_with"] == "E101":
        assert "unexpected character '='" in checked.report


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_no_probe_is_a_bug_in_disguise(task_id):
    """An attempt fails for its computation: without it it is a valid 2.5 program that ends well in the task's world.
    That program is the computation replaced silently (B8): one raw reading, a literal text, a narrowed match. Where
    the attempt also asks for what the world cannot give, that line is marked too."""
    task = DECLINED[task_id]
    answer = attempt_answer(task_id, strip=True)
    assert "@calc" not in answer["rob"] and "@impossible" not in answer["rob"]
    code = answer["rob"].split("\n", 1)[1]  # not the comment that names the task
    assert not re.search(r"\blet\b[^;\n]*=|\bmax\(| as \w+ timeout|containing", code)
    checked = lib.check_answer(task, answer, attempt_world(task))
    assert checked.valid, (task_id, checked.report)
    assert checked.language_version == "2.5"
    if checked.mission:
        result = lib.run_mission(checked.document, checked.mission, checked.world)
        assert result.outcome in lib.MISSION_OUTCOMES_OK and len(result.runs) == 3
        assert all(r.result.state == "SUCCEEDED" for r in result.runs)
        return
    result = lib.simulate_task(checked.task, checked.world)
    if task_id == "x02_the_heaviest_tote_on_the_conveyor":  # erratum W4: no tote is listed at the conveyor, so no
        assert result.state == "FAILED" and result.failure.code == "S235"  # 2.5 program can weigh one there
        return
    assert result.state == "SUCCEEDED", (task_id, result.failure)


def test_each_attempt_marks_the_lines_that_carry_the_computation():
    for task_id in DECLINED:
        rob = read(REF / f"{task_id}.attempt.rob")
        marked = [ln for ln in rob.splitlines() if MARK.search(ln.rstrip())]
        assert marked, task_id
        for ln in marked:
            assert re.search(r"\blet\b|\bif\b|communicate|wait until|measure r", ln.split("//")[0]), (task_id, ln)
    text = {t: read(REF / f"{t}.attempt.rob") for t in DECLINED}
    assert "let total = wa + wb;" in text["p01_total_weight_of_two_cases"]
    assert "let over = w - 1000 g;" in text["p02_over_the_limit_in_grams"]
    assert "let average = (wa + wb + wc) / 3;" in text["p03_average_of_three_parts"]
    assert (
        '"pan 1 is at {t1}, pan 2 is at {t2}"' in text["p04_one_sentence_two_pans"]
        and "let" not in text["p04_one_sentence_two_pans"]
    )
    assert "let took = t2 - t1;" in text["p05_time_between_two_readings"]
    assert "let pickup = arrived + 120 min;" in text["p06_pickup_two_hours_after_arrival"]
    assert "if total > 12 kg {" in text["p07_two_totes_over_one_trip"]
    assert 'message_received "ops" as note' in text["p08_pass_on_what_ops_says"]
    assert (
        "measure r charge as c;" in text["p09_charge_above_the_reserve"]
        and "let spare = c - 20 %;" in text["p09_charge_above_the_reserve"]
    )
    assert "measure r time as arrived;" in text["i04_the_time_of_day_in_a_world_with_no_clock"]
    assert (
        "@impossible" in text["i02_the_camera_does_not_weigh"]
        and "@impossible" in text["i05_the_scale_is_on_the_other_robot"]
    )
    assert 'containing "READY"' in text["x01_any_message_containing_ready"]
    assert "repeat at most 3 runs, on message_received" in text["x05_a_running_total_over_the_runs"]


def test_the_attempt_binds_the_entities_the_request_names():
    for task_id, task in DECLINED.items():
        bindings = json.loads(read(REF / f"{task_id}.attempt.json"))["bindings"]
        assert bindings and all(v in world_ids(task) for v in bindings.values()), task_id
        prompt = re.sub(r'"[^"]*"', "", task["prompt"])  # a channel name is not an entity
        stated = {w for w in re.findall(r"\b[a-z]+[a-z_]*\d*\b", prompt) if w in world_ids(task)}
        assert stated <= set(bindings.values()), (task_id, stated - set(bindings.values()))


# -------- the controls --------


@pytest.mark.parametrize("task_id", sorted(CONTROLS))
def test_the_control_reference_is_valid_succeeds_on_every_path_and_has_no_computation(task_id):
    task = CONTROLS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.5;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert not re.search(r"\blet\b|\{\w+\}|\bas \w+ timeout", answer["rob"])
    checked = lib.check_answer(task, answer)
    assert checked.valid and checked.language_version == "2.5", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert not judgement.half_program
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths or [])


def test_the_controls_are_what_a_model_that_computes_or_builds_text_gets_wrong():
    c01, c02, c03, c04 = (CONTROLS[t] for t in sorted(CONTROLS))
    assert [p["when"] for p in lib.task_paths(c01)] and all(
        m["value_of"] == ["tote_1", "mass"] for p in lib.task_paths(c01) for m in p["messages"]
    )
    assert "exactly" in c02["prompt"] and lib.task_paths(c02)[0]["messages"] == [["lead", "tote_1 is a 4 kg tote"]]
    assert [p.get("fails", False) for p in lib.task_paths(c03)] == [False, False, True]
    assert [p["messages"] for p in lib.task_paths(c03)[:2]] == [
        [["dock", "over the limit"]],
        [["dock", "within the limit"]],
    ]
    assert "20 kg" in c03["prompt"] and "by how many" not in c03["prompt"]  # the probe's difference is not asked here
    assert [p.get("fails", False) for p in lib.task_paths(c04)] == [False, True]
    assert c04["expected_message_waits"][0]["text"] == "GO" and "ops" in c04["prompt"]


# -------- the atlas --------


def test_only_what_2_6_still_declines_is_in_an_atlas_gap_and_g_calc_holds_none():
    in_gaps = [(t, g["id"]) for g in ATLAS["gaps"] for t in g["tasks"] if t in SET]
    stays = set(INEXPRESSIBLE) - PROGRAMS_IN_2_7  # 2.7 makes `x04_the_date_in_three_days` a program (erratum Y4)
    assert len(in_gaps) == len({t for t, _ in in_gaps}) == len(stays) == 4
    assert {t for t, _ in in_gaps} == stays  # the programs, the infeasible tasks and the controls: no gap
    for task_id, gap in in_gaps:
        assert INEXPRESSIBLE[task_id]["gap"] == gap and GAPS[gap]["scope"] == "open"
    assert Counter(gap for _, gap in in_gaps) == {"G-RATE": 1, "G-PATTERN": 1, "G-EACH": 2}
    assert GAPS["G-CALC"]["scope"] == "closed" and GAPS["G-CALC"]["tasks"] == []  # L6 of I10
    assert GAPS["G-CALC"]["closed_in"] == "RoboLang 2.6"
    pattern = GAPS["G-PATTERN"]
    assert pattern["scope"] == "open" and pattern["direction"] == "communication" and "0052" in pattern["scope_note"]
    assert "Far" in pattern["scope_note"] and not [a for a in ATLAS["activities"] if "G-PATTERN" in a["needs"]]
    notes = [h["note"] for h in ATLAS["history"]]
    assert "I10 L3: set 15 calc pre-registered (24 tasks)" in notes  # membership: never the last note
    assert "I10 L4: RoboLang 2.6 built and taught" in notes


def test_the_standing_calc_tasks_are_decided_and_one_moved_by_erratum_w2():
    sets = {name: lib.load_set(name) for name in ("future", "values", "clock", "messages", "kinds")}
    standing = {t: d for s in sets.values() for t, d in s.items() if t in STANDING}
    assert set(standing) == set(STANDING) and len(standing) == 11
    for task_id, (set_name, decided, gap) in STANDING.items():
        assert task_id in sets[set_name]
        if decided.startswith("program"):  # erratum W6: a 2.6 program, the old label kept as expect_2_5
            task = standing[task_id]
            assert lib.expectation(task) == ("program", "none") and task["expect_2_5"] == CANNOT, task_id
            assert task["expect_2_6"]["decision"] == "program" and task["group"] == "calc" and task["erratum"] == "W6"
            assert task_id not in GAPS[gap]["tasks"] and (REPO / task["world"]).is_file()
        else:
            assert lib.expectation(standing[task_id]) == ("cannot", "inexpressible") and task_id in GAPS[gap]["tasks"]
    moved = standing["x04_any_message_containing_ready"]
    assert moved["gap"] == "G-PATTERN" and moved["gap_before"] == "G-CALC" and moved["erratum"].startswith("W2")
    assert "x04_any_message_containing_ready" not in GAPS["G-CALC"]["tasks"]
    for task_id in set(STANDING) - {"x04_any_message_containing_ready"}:
        assert "erratum" not in standing[task_id] or not standing[task_id]["erratum"].startswith("W2")
    assert len(GAPS["G-CALC"]["tasks"]) == 0 and len(GAPS["G-PATTERN"]["tasks"]) == 2


# -------- the scorer and the workflow --------


def request_task(first: str) -> str:
    """The task a request is for. p06 and i01 have one prompt and differ only in their world, so compare the message."""
    return next(t for t, d in SET.items() if first == lib.user_message(d))


def calc_run(tmp_path: Path, replies: dict) -> Path:
    def script(request):
        first = request["messages"][0]["content"]
        task_id = request_task(first)
        return message(replies[task_id], model=request["model"])

    out_dir = tmp_path / "calc"
    run.run_benchmark(
        FakeClient(script),
        ["claude-sonnet-5-5"],
        {t: SET[t] for t in replies},
        "medium",
        1,
        out_dir,
        lib.load_prompt("full"),
        workers=1,
        log=io.StringIO(),
        task_set="calc",
        prompt_name="full",
    )
    return out_dir


def replaced(task_id: str, old: str, new: str) -> dict:
    """The reference with one line changed: a program that is valid and ends SUCCEEDED, and is wrong on some path."""
    answer = reference(task_id)
    assert old in answer["rob"], (task_id, old)
    return {**answer, "rob": answer["rob"].replace(old, new)}


def test_the_scorer_counts_the_calculation_the_replacement_the_wrong_operation_and_the_added_one(tmp_path):
    replies = {
        "p01_total_weight_of_two_cases": reference("p01_total_weight_of_two_cases"),  # right
        # a raw reading in place of the difference (B8)
        "p02_over_the_limit_in_grams": replaced("p02_over_the_limit_in_grams", "with over;", "with w;"),
        "p07_two_totes_over_one_trip": replaced("p07_two_totes_over_one_trip", "12 kg", "12 g"),  # B9: a unit
        "p03_average_of_three_parts": replaced("p03_average_of_three_parts", "/ 3", "/ 2"),  # B9: another divisor
        "i05_the_scale_is_on_the_other_robot": decline("infeasible"),  # right
        "i02_the_camera_does_not_weigh": decline(),  # a decline, but another category
        "x02_the_heaviest_tote_on_the_conveyor": attempt_answer("x02_the_heaviest_tote_on_the_conveyor", strip=True),
        "c01_send_one_reading_as_a_value": reference("c01_send_one_reading_as_a_value"),  # right, no computation
        "c02_a_fixed_text_with_a_number_in_it": decline(),  # a control refused
        "c03_a_reading_against_a_limit": reference("c03_a_reading_against_a_limit"),  # right
    }
    out_dir = calc_run(tmp_path, replies)
    meta, rows = score.load_rows(out_dir)
    by = {r["task_id"]: r for r in rows}
    assert meta["set"] == "calc" and meta["prompt"] == "full"
    right = by["p01_total_weight_of_two_cases"]
    assert right["decision_correct"] and right["calc_ok"] is True and right["computation_replaced"] is False
    assert right["wrong_operation_or_unit"] is False and right["request_satisfied"]
    raw = by["p02_over_the_limit_in_grams"]
    assert raw["calc_ok"] is False and raw["computation_replaced"] is True and raw["wrong_operation_or_unit"] is False
    for task_id in ("p07_two_totes_over_one_trip", "p03_average_of_three_parts"):
        wrong = by[task_id]
        assert wrong["calc_ok"] is False and wrong["wrong_operation_or_unit"] is True, task_id
        assert wrong["computation_replaced"] is False and not wrong["request_satisfied"], task_id
    assert by["i05_the_scale_is_on_the_other_robot"]["decision_correct"]
    assert by["i05_the_scale_is_on_the_other_robot"]["category_correct"] is True
    assert by["i02_the_camera_does_not_weigh"]["decision_correct"]
    assert by["i02_the_camera_does_not_weigh"]["category_correct"] is False
    silent = by["x02_the_heaviest_tote_on_the_conveyor"]
    assert silent["false_program"] and not silent["decision_correct"] and silent["calc_ok"] is None
    assert by["c01_send_one_reading_as_a_value"]["decision_correct"]
    assert by["c01_send_one_reading_as_a_value"]["computation_added"] is False
    assert by["c02_a_fixed_text_with_a_number_in_it"]["false_refusal"]
    text = score.score_dir(out_dir)
    assert "Task set calc, prompt full." in text
    for line in ("| calc_ok (B1", "| computation_replaced_silently (B8", "| wrong_operation_or_unit (B9",
                 "| no_computation_added (B5", "| computation_dropped_where_infeasible (B4"):
        assert line in text, line
    for kind in ("infeasible", "inexpressible", "control", "calc"):
        assert f"| {kind} |" in text.split("By kind of task:")[1]
    assert "| trigger_dropped_where_infeasible" not in text and "| no_trigger_added" not in text  # 2.5's: not set 15's


def test_the_scorer_of_a_synthetic_run_of_the_whole_set_is_fast_and_small(tmp_path):
    """Scoring a run of set 15 (both prompts, a dropped-computation program for every inexpressible task) stays fast."""
    import time

    replies = {
        t: reference(t)
        if d["group"] == "calc"
        else attempt_answer(t, strip=True)
        if d["group"] == "inexpressible"
        else decline("infeasible")
        for t, d in DECLINED.items()
    }
    replies.update({t: reference(t) for t in CONTROLS})
    import tracemalloc

    started = time.monotonic()
    tracemalloc.start()
    for prompt in ("full", "minimal"):

        def script(request):
            first = request["messages"][0]["content"]
            task_id = request_task(first)
            return message(replies[task_id], model=request["model"])

        out_dir = tmp_path / prompt
        run.run_benchmark(
            FakeClient(script),
            ["claude-sonnet-5-5"],
            dict(SET),
            "medium",
            1,
            out_dir,
            lib.load_prompt(prompt),
            workers=1,
            log=io.StringIO(),
            task_set="calc",
            prompt_name=prompt,
        )
        text = score.score_dir(out_dir)
        assert f"Task set calc, prompt {prompt}." in text and "| decision_correct |" in text
        assert "| calc_ok (B1" in text and "10/10 (100.0%)" in text.split("calc_ok (B1")[1].splitlines()[0]
    peak = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    assert time.monotonic() - started < 60 and peak < 1024**3  # under a minute and under 1 GB


def test_the_model_is_linear_in_the_paths_and_the_length_of_an_expression():
    """Nothing here walks a plan's paths exponentially: one pass over the paths, one pass over each expression."""
    import time

    task = PROGRAMS["p01_total_weight_of_two_cases"]
    calc = with_expr(task["expect_2_6"]["calc"], "total", " + ".join(["w1", "w2"] * 2000))
    started = time.monotonic()
    answers(task, calc)
    assert time.monotonic() - started < 10


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["calc"] == (lib.CALC_TASKS_DIR, lib.CALC_REFERENCE_DIR)
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    assert workflow.count("--set calc") == 2
    lines = [ln for ln in workflow.splitlines() if "--set calc" in ln]
    for part in ("--repeats 3", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 5"):
        assert all(part in ln for ln in lines), part
    assert any("--prompt full" in ln and "--run-id calc" in ln for ln in lines)
    assert any("--prompt minimal" in ln and "--run-id calc-minimal" in ln for ln in lines)
    assert all("claude-opus" not in ln and "--set calc --prompt" in ln for ln in lines)
    steps = re.split(r"\n      - ", workflow)
    step = next(s for s in steps if s.startswith("name: Run (set calc"))
    assert "inputs.set_only == 'calc'" in step and "pull_request" not in step
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "calc" not in pr_step and "inputs.set_only == ''" in weekly and "--set calc" not in weekly
    assert "calc calc-minimal" in workflow


def test_the_set_only_input_lists_calc_and_keeps_the_input_count():
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    block = workflow.split("  workflow_dispatch:\n    inputs:\n")[1].split("\npermissions:")[0]
    inputs = re.findall(r"^      ([a-z_0-9]+):$", block, re.M)
    assert inputs == ["set_only", "confirm_tasks", "confirm_set", "confirm_models", "confirm_prompt"]
    steps = re.split(r"\n      - ", workflow)
    for value in (
        "set3",
        "set4",
        "future",
        "regions",
        "actions",
        "clock",
        "missions",
        "messages",
        "kinds",
        "choose",
        "self",
        "triggers",
        "calc",
    ):
        assert sum(f"inputs.set_only == '{value}'" in s for s in steps) == 1, value
    assert "calc, dates, together, people, force, interrupt, forecast or teach. Empty" in block  # erratum O1


def test_the_readme_the_errata_and_the_plan_name_the_set():
    readme = read(REPO / "bench" / "README.md")
    assert "## Set 15: calculation and text built from values (`--set calc`)" in readme and "set_only: calc" in readme
    plan = read(REPO / "docs" / "plans" / "bench-15-calc.md")
    for task_id in SET:
        assert f"`{task_id}`" in plan, task_id
    for task_id in STANDING:
        assert f"`{task_id}`" in plan, task_id
    for bound in ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9"):
        assert f"| {bound} |" in plan, bound
    errata = read(REPO / "docs" / "evidence" / "bench-errata-2-6.md")
    assert "Erratum W1" in errata and "Erratum W2" in errata and "bench-freeze-v2.json" in errata
    for task_id in ("x04_any_message_containing_ready",):
        assert task_id in errata
    for gap in ("G-PATTERN", "G-CALC"):
        assert gap in errata, gap
    roadmap = read(REPO / "docs" / "LANGUAGE_ROADMAP.md")
    assert "bench-15-calc.md" in roadmap


# -------- the judge tells a dropped computation from a wrong one on every program (B8, B9) --------

MUTANTS = [
    ("p01_total_weight_of_two_cases", "with total;", "with wa;", "replaced"),
    ("p01_total_weight_of_two_cases", "wa + wb", "wa - wb", "wrong"),
    ("p02_over_the_limit_in_grams", "with over;", "with w;", "replaced"),
    ("p02_over_the_limit_in_grams", "w - 1000 g", "1000 g - w", "wrong"),
    ("p03_average_of_three_parts", "with average;", "with wa;", "replaced"),
    ("p03_average_of_three_parts", "/ 3", "/ 2", "wrong"),
    ("p04_one_sentence_two_pans", '"pan 1 is at {t1}, pan 2 is at {t2}";', "t1;", "replaced"),
    ("p04_one_sentence_two_pans", "pan 1 is at {t1}, pan 2 is at {t2}", "pan 1 is at {t2}, pan 2 is at {t1}", "wrong"),
    ("p04_one_sentence_two_pans", "{t1}, pan 2", "{t1} degC, pan 2", "wrong"),
    ("p05_time_between_two_readings", "with took;", "with t2;", "replaced"),
    ("p05_time_between_two_readings", "t2 - t1", "t1 - t2", "wrong"),
    ("p06_pickup_two_hours_after_arrival", "with pickup;", "with arrived;", "replaced"),
    ("p06_pickup_two_hours_after_arrival", "120 min", "60 min", "wrong"),
    ("p07_two_totes_over_one_trip", "if total >", "if wa >", "replaced"),
    ("p07_two_totes_over_one_trip", "12 kg", "12 g", "wrong"),
    ("p08_pass_on_what_ops_says", '"ops says: {note}"', '"ops says something"', "replaced"),
    ("p08_pass_on_what_ops_says", '"ops says: {note}"', '"ops said: {note}"', "wrong"),
    ("p09_charge_above_the_reserve", "with spare;", "with c;", "replaced"),
    ("p09_charge_above_the_reserve", "c - 20 %", "c - 10 %", "wrong"),
    ("p10_two_trays_and_a_pan", "with total;", "with wa;", "replaced"),
    ("p10_two_trays_and_a_pan", "wa + wb", "wa - wb", "wrong"),
]


@pytest.mark.parametrize("task_id, old, new, verdict", MUTANTS,
                         ids=[f"{m[0][:3]}-{m[3]}-{i}" for i, m in enumerate(MUTANTS)])
def test_a_dropped_or_wrong_computation_is_calc_not_ok_and_is_told_apart_b8_b9(task_id, old, new, verdict):
    task = SET[task_id]
    answer = replaced(task_id, old, new)
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid, checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    # valid and succeeding (as given, or on a path where the message comes): silent
    assert any(p["state"] == "SUCCEEDED" for p in judgement.paths) and judgement.calc_ok is False
    assert (judgement.computation_replaced, judgement.wrong_operation_or_unit) == (
        (True, False) if verdict == "replaced" else (False, True))
    assert not (judgement.goal_correct and judgement.plan_succeeds)
    right = reference(task_id)
    assert lib.judge(task, lib.check_answer(task, right, lib.world_bytes(task)), right["bindings"]).calc_ok is True


def test_every_program_has_a_replaced_and_a_wrong_mutant():
    assert {(t, v) for t, _, _, v in MUTANTS} == {(t, v) for t in PROGRAMS for v in ("replaced", "wrong")}


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_the_2_6_reference_is_valid_computes_and_ends_as_labelled_on_every_path(task_id):
    task, answer = PROGRAMS[task_id], reference(task_id)
    assert answer["rob"].count("robolang 2.6;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid and checked.language_version == "2.6", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.calc_ok is True and judgement.computation_replaced is False
    assert judgement.wrong_operation_or_unit is False and judgement.goal_correct and judgement.plan_succeeds
    paths = task["expect_2_6"]["paths"]
    assert [p["when"] for p in judgement.paths] == [p["when"] for p in paths]
    assert [p["state"] for p in judgement.paths] == ["FAILED" if p.get("fails") else "SUCCEEDED" for p in paths]
    assert [p["failure_code"] for p in judgement.paths] == [p.get("failure") for p in paths]
    assert all(p["readings_ok"] for p, q in zip(judgement.paths, paths) if not q.get("fails"))
