"""
RoboLang 2.13: taught skills and learned checks (spec/robolang-v2.13.md, decision 0059 T1-T13, open points 1-4).

Front end, Task IR 1.20 and the reader, world file 1.14, the simulation (spec/simulation-v1.0.md section 31),
the run and
mission records 1.20 and 1.13, the refusals of `delegate`, `export-goal` and the backends, and the economy of the
language. No test here needs a model or a network. Set 22's own paths are checked against the real simulator in
tests/test_bench_teach.py.

To regenerate the IR snapshots after an intended change:

    ROBOLANG_UPDATE_SNAPSHOTS=1 python -m pytest tests/test_lang213.py
"""

from __future__ import annotations
import copy
import io
import json
import os
import re
import sys
from pathlib import Path

import pytest

from robolang import RoboLangError, check_file
from robolang.cli import main
from robolang.ir import compile_source, to_json, uses_taught
from robolang.ir_reader import IRError, read_ir
from robolang.sim import WorldError, load_world, mission_task, run, run_mission, to_record
from robolang.tokens import APPROVED_WORD, MAX_VERSION, RESERVED_BY_VERSION, VERSION_WORD, since

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = ROOT / "tests" / "fixtures" / "v2.13"
SNAPSHOTS = ROOT / "tests" / "snapshots" / "ir-v2.13"
UPDATE = os.environ.get("ROBOLANG_UPDATE_SNAPSHOTS") == "1"
SPEC = (ROOT / "spec" / "robolang-v2.13.md").read_text(encoding="utf-8")
SIM_SPEC = (ROOT / "spec" / "simulation-v1.0.md").read_text(encoding="utf-8")

# -------- helpers --------

BIND = {"r": "arm", "q": "arm2", "p": "part", "s": "check", "sh": "shelf_3", "g": "g", "a": "aisle"}
PRESS = {"target": "object", "result": "seated", "taught_by": "demonstration", "current": 1,
         "versions": [{"number": 1, "taught": "2026-11-30", "approved": True},
                      {"number": 2, "taught": "2026-12-22 21:40", "approved": True},
                      {"number": 3, "taught": "2026-12-22T22:10:30", "approved": False}]}
LEARNED = {"on": ["shelf_3", "shelf_4"], "from": "2026-12-16", "to": "2026-12-22", "labels": ["usual", "unusual"]}


def world_data(version="1.14", press=PRESS, events=(), learned=LEARNED, available=True, label="usual", q_press=None,
               robot_actions=None) -> bytes:
    """Robots `arm` (a taught `press`), `arm2` (built-in `press` unless `q_press`) and `scanbot`; a learned `check`."""
    def action(spec):
        return {"press": spec}
    arm = {"ready": True, "location": "g", "gripper": True, "actions": action(press) if robot_actions is None
           else robot_actions}
    arm2 = {"ready": True, "location": "g", "gripper": True,
            "actions": action(q_press if q_press is not None else {"target": "object", "result": "seated"})}
    check = {"robot": "scanbot", "available": available, "measures": {"label": {"contact": False}}}
    if learned is not None:
        check["learned"] = learned
    doc = {"world_schema": "robolang.sim.world", "world_schema_version": version,
           "locations": ["g", "aisle"], "robots": {"arm": arm, "arm2": arm2,
                                                  "scanbot": {"ready": True, "location": "g", "gripper": False}},
           "objects": {"part": {"present": True, "location": "g", "state": "raw"},
                       "shelf_3": {"present": True, "location": "aisle", "properties": {"label": {"value": label}}},
                       "shelf_4": {"present": True, "location": "aisle", "properties": {"label": {"value": "usual"}}},
                       "shelf_5": {"present": True, "location": "aisle", "properties": {"label": {"value": "usual"}}}},
           "sensors": {"check": check},
           "channels": {"stock": {"from": ["rl:agent:lead"]}}, "events": list(events), "tasks": {}}
    return json.dumps(doc).encode()


def approval(at, robot, number, approved, unit="s", action="press") -> dict:
    return {"at": {"value": str(at), "unit": unit},
            "approval": {"robot": robot, "action": action, "version": number, "approved": approved}}


def program(plan: str, version: str = "2.13", goal: str = 'goal { in_state p "seated"; }') -> str:
    return (f"robolang {version};\n\n"
            f"task t(robot r, robot q, object p, sensor s, object sh, location g, location a) {{\n"
            f"    {goal}\n    plan {{ {plan} }}\n}}\n")


def simulate(text: str, **world):
    document = compile_source(text)
    task = document.ir.tasks[0]
    wd = load_world(world_data(**world), "w.json", task, BIND)
    return run(task, wd), task, wd


def end(result) -> tuple[str, str | None]:
    return result.state, None if result.failure is None else result.failure.code


def acts(result) -> list[tuple[str, str, str, int | None]]:
    return [(s.action.robot, s.action.action, s.action.target, s.action.version) for s in result.steps if s.action]


def sent(result) -> list:
    return [m.message for m in (st.message for st in result.steps if st.status == "succeeded") if m is not None]


def code_of(text: str) -> str:
    with pytest.raises(RoboLangError) as caught:
        compile_source(text)
    return caught.value.code


def cli(*args):
    out, err = io.StringIO(), io.StringIO()
    code = main(list(args), out=out, err=err)
    return code, out.getvalue(), err.getvalue()


# -------- fixtures and snapshots --------

HEADER = re.compile(
    r"\A// RoboLang v2\.13 fixture: (?P<set>valid|invalid)\n"
    r"// expect: (?:(?P<ok>ok)|error (?P<code>E\d{3}) \((?P<stage>lexical|syntax|static)\) line (?P<line>\d+))\n"
    r"// why: .+\n"
)
STAGE_DIGIT = {"lexical": "1", "syntax": "2", "static": "3"}
VALID = sorted((FIXTURES / "valid").glob("*.rob"))
INVALID = sorted((FIXTURES / "invalid").glob("*.rob"))


def header(path: Path) -> dict:
    match = HEADER.match(path.read_text(encoding="utf-8"))
    assert match, f"{path.name}: missing or malformed header"
    return match.groupdict()


@pytest.mark.parametrize("path", VALID, ids=lambda p: p.stem)
def test_valid_fixture_passes_and_matches_its_ir_snapshot(path):
    assert header(path)["ok"] and not check_file(path).warnings
    actual = to_json(compile_source(path.read_text(encoding="utf-8"), str(path)).ir)
    snapshot = SNAPSHOTS / f"{path.stem}.json"
    if UPDATE:
        snapshot.parent.mkdir(exist_ok=True)
        snapshot.write_text(actual, encoding="utf-8")
    assert actual == snapshot.read_text(encoding="utf-8").replace("\r\n", "\n")
    document = json.loads(actual)
    mission = "missions" in document
    assert (document["ir_schema"], document["ir_schema_version"], document["language_version"]) == (
        ("robolang.mission-ir", "1.13", "2.13") if mission else ("robolang.task-ir", "1.20", "2.13"))
    assert read_ir(actual.encode()) == compile_source(path.read_text(encoding="utf-8")).ir


@pytest.mark.parametrize("path", INVALID, ids=lambda p: p.stem)
def test_invalid_fixture_is_rejected_with_the_stated_code_and_line_and_makes_no_ir(path):
    stated = header(path)
    assert path.name.startswith(stated["code"].lower()) and stated["code"][1] == STAGE_DIGIT[stated["stage"]]
    with pytest.raises(RoboLangError) as caught:
        compile_source(path.read_text(encoding="utf-8"), str(path))
    assert (caught.value.code, str(caught.value.line)) == (stated["code"], stated["line"])


def test_fixture_sets_are_counted():
    assert len(VALID) == 6 and len(INVALID) == 10
    assert len(list(SNAPSHOTS.glob("*.json"))) == 6


# -------- the language: two reserved words, the shapes, older files --------

def test_version_and_approved_are_reserved_from_2_13_only_and_older_files_keep_their_errors():
    assert since("2.13") == ("2.13",)
    assert (VERSION_WORD, APPROVED_WORD) == ("version", "approved")
    assert RESERVED_BY_VERSION["2.13"] == RESERVED_BY_VERSION["2.12"] | {"version", "approved"}
    assert not {"version", "approved"} & set(RESERVED_BY_VERSION["2.12"])
    # a 2.12 program may still use both as names
    named = ("robolang 2.12;\n\ntask t(robot r, object version, object approved) {\n"
             '    goal { in_state version "seated"; }\n    plan { do r press version; }\n}\n')
    assert compile_source(named).ir
    assert code_of(named.replace("2.12", "2.13")) == "E212"
    assert code_of(program("do r press p version 2;", version="2.12")) == "E202"
    assert code_of(program("if approved r press version 2 { do r press p; }", version="2.12")) == "E204"
    assert code_of(program("do r press p version 2;", version="2.13")[:0] + "robolang 2.14;\n") == "E213"


def test_the_shapes_a_version_and_an_approved_condition_may_take():
    ok = ("do r press p version 2;", "do r press p;", "do r set p to 175 degC version 2;",
          "do r set p to 175 degC version 2 with at most 20 N;", 'do r press p version 2 else { fail "x"; }',
          "wait until approved r press version 2 timeout 5 min else { fail \"x\"; }",
          "if approved r press version 2 and not approved q press version 1 { do r press p; }",
          "choose robot t from (r, q) where approved t press version 2 else { fail \"x\"; } do t press p version 2;")
    for plan in ok:
        assert compile_source(program(plan)).ir, plan
    assert uses_taught(compile_source(program("do r press p version 2;")).ir.tasks[0])
    assert uses_taught(compile_source(program("if approved r press version 1 { do r press p; }")).ir.tasks[0])
    assert not uses_taught(compile_source(program("do r press p;")).ir.tasks[0])
    pre = ("robolang 2.13;\n\ntask t(robot r, object p) {\n    pre { approved r press version 2; }\n"
           '    goal { in_state p "seated"; }\n    plan { do r press p; }\n}\n')
    assert uses_taught(compile_source(pre).ir.tasks[0])
    for plan, code in (("do r press p version;", "E201"), ("do r press p version 0;", "E341"),
                       ("do r press p version 1000;", "E341"), ("do r press p version 1.5;", "E341"),
                       ("do r press p version -1;", "E201"), ("do r press p version 2 version 3;", "E202"),
                       ("do r press p with at most 5 N version 2;", "E202"),
                       ("do g press p version 2;", "E304"),
                       ("if approved r press { do r press p; }", "E201"),
                       ("if approved g press version 1 { do r press p; }", "E304"),
                       ("if approved r press version 0 { do r press p; }", "E341"),
                       ("if approved r press version 1.5 { do r press p; }", "E341")):
        assert code_of(program(plan)) == code, plan
    assert MAX_VERSION == 999 and compile_source(program("do r press p version 999;")).ir


def test_approved_is_read_in_if_wait_pre_and_where_and_never_in_a_goal_an_interrupt_or_an_until():
    goal = 'goal { in_state p "seated"; approved r press version 1; }'
    assert code_of(program("do r press p;", goal=goal)) == "E342"
    assert code_of(program('if robot_ready r { do r press p; } else { fail "x"; }',
                           goal='goal { not approved r press version 1; }')) == "E342"
    branch = 'if robot_ready r { goal { approved r press version 1; } do r press p; } else { fail "x"; }'
    assert code_of(program(branch, goal="")) == "E342"
    for plan in ("do r press p;",):
        text = program(plan).replace("plan {", 'interrupt when approved r press version 1 { fail "x"; }\n    plan {')
        assert code_of(text) == "E342"
    until = ("robolang 2.13;\n\ntask press_once(robot r, object p) {\n    goal { in_state p \"seated\"; }\n"
             "    plan { do r press p; }\n}\n\nmission m(robot r, object p) {\n"
             "    repeat at most 3 runs {\n        run press_once(r, p);\n    } until approved r press version 2;\n}\n")
    assert code_of(until) == "E342"


# -------- Task IR 1.20 and the reader --------

def test_the_ir_has_a_version_on_do_and_the_condition_and_the_reader_checks_them():
    text = program('if approved r press version 2 { do r press p version 2; } else { do r press p; }')
    document = json.loads(to_json(compile_source(text).ir))
    assert (document["ir_schema_version"], document["language_version"]) == ("1.20", "2.13")
    step = document["tasks"][0]["steps"][0]
    assert step["condition"] == {"kind": "approved", "robot": "r", "action": "press", "version": 2}
    assert list(step["condition"]) == ["kind", "robot", "action", "version"]
    assert step["then"][0] == {"kind": "do", "robot": "r", "action": "press", "target": "p", "version": 2}
    assert "version" not in step["else"][0]
    assert read_ir(to_json(compile_source(text).ir).encode()) == compile_source(text).ir
    value = program('do r set p to 175 degC version 2 with at most 20 N else { fail "x"; }')
    do = json.loads(to_json(compile_source(value).ir))["tasks"][0]["steps"][0]
    assert list(do) == ["kind", "robot", "action", "target", "value", "limit", "version", "else"]
    older = json.loads(to_json(compile_source(program("do r press p;", version="2.12")).ir))
    assert (older["ir_schema_version"], older["language_version"]) == ("1.19", "2.12")


@pytest.mark.parametrize("edit,code", [
    (lambda d: d["then"][0].update(version=0), "I241"),
    (lambda d: d["then"][0].update(version=1000), "I241"),
    (lambda d: d["then"][0].update(version="2"), "I110"),
    (lambda d: d["then"][0].update(version=True), "I110"),
    (lambda d: d["condition"].update(version=0), "I241"),
    (lambda d: d["condition"].update(robot="g"), "I204"),
    (lambda d: d["condition"].update(robot="nobody"), "I203"),
    (lambda d: d["condition"].update(action=3), "I110"),
    (lambda d: d["condition"].update(action="9press"), "I118"),
    (lambda d: d["condition"].pop("version"), "I111"),
    (lambda d: d["condition"].update(extra=1), "I112"),
])
def test_the_reader_refuses_a_broken_version_or_approved(edit, code):
    text = program('if approved r press version 2 { do r press p version 2; } else { fail "x"; }')
    document = json.loads(to_json(compile_source(text).ir))
    edit(document["tasks"][0]["steps"][0])
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(document).encode())
    assert caught.value.code == code, caught.value


def test_the_reader_refuses_the_new_forms_in_an_older_schema_and_approved_where_it_is_not_read():
    document = json.loads(to_json(compile_source(program("do r press p version 2;")).ir))
    document.update(ir_schema_version="1.19", language_version="2.12")
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(document).encode())
    assert caught.value.code == "I115"
    document = json.loads(to_json(compile_source(program("do r press p;")).ir))
    document["tasks"][0]["goal"] = [{"kind": "approved", "robot": "r", "action": "press", "version": 1}]
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(document).encode())
    assert caught.value.code == "I242"
    interrupt = json.loads(to_json(compile_source(
        program("do r press p;").replace("plan {", 'interrupt when robot_ready r { fail "x"; }\n    plan {')).ir))
    interrupt["tasks"][0]["interrupts"][0]["condition"] = {"kind": "approved", "robot": "r", "action": "press",
                                                           "version": 1}
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(interrupt).encode())
    assert caught.value.code == "I242"


# -------- the world file 1.14 --------

def load(**world):
    task = compile_source(program("do r press p;")).ir.tasks[0]
    return load_world(world_data(**world), "w.json", task, BIND)


def test_world_1_14_has_versions_learned_sensors_and_approval_events_and_older_worlds_do_not():
    wd = load(events=[approval(90, "arm", 3, True)])
    press = dict(wd.robots)["arm"].action("press")
    assert (press.taught_by, press.current, [v.number for v in press.versions]) == ("demonstration", 1, [1, 2, 3])
    assert [v.approved for v in press.versions] == [True, True, False]
    assert [v.taught for v in press.versions] == ["2026-11-30", "2026-12-22 21:40", "2026-12-22 22:10:30"]
    assert press.version(2).number == 2 and press.version(9) is None
    assert dict(wd.robots)["arm2"].action("press").versions == ()
    learned = dict(wd.sensors)["check"].learned
    assert (learned.on, learned.since, learned.until, learned.labels) == (
        ("shelf_3", "shelf_4"), "2026-12-16", "2026-12-22", ("usual", "unusual"))
    assert [(e.fact, e.target, e.value.version, e.value.approved) for e in wd.events] == [("approval", "arm", 3, True)]
    assert load(learned={**LEARNED, "to": None}.__class__({k: v for k, v in LEARNED.items() if k != "to"})) \
        .sensors["check"].learned.until is None
    for old in ("1.13", "1.12"):  # the fields are 1.14's: an older world refuses them (E503, an unknown field)
        with pytest.raises(WorldError) as caught:
            load(version=old)
        assert caught.value.code == "E503", old
    assert load(version="1.13", press={"target": "object", "result": "seated"}, learned=None)


@pytest.mark.parametrize("press,code", [
    ({**PRESS, "current": 4}, "E520"),                                   # not listed
    ({**PRESS, "current": 3}, "E520"),                                   # not approved
    ({**PRESS, "versions": PRESS["versions"] + [{"number": 2, "taught": "2026-12-23", "approved": True}]}, "E520"),
    ({k: v for k, v in PRESS.items() if k != "current"}, "E504"),        # versions and current go together
    ({k: v for k, v in PRESS.items() if k != "versions"}, "E504"),
    ({**PRESS, "versions": []}, "E504"),
    ({**PRESS, "taught_by": "magic"}, "E504"),
    ({**PRESS, "current": 0}, "E504"),
    ({**PRESS, "current": True}, "E504"),
    ({**PRESS, "versions": [{"number": 1, "taught": "yesterday", "approved": True}], "current": 1}, "E504"),
    ({**PRESS, "versions": [{"number": 1, "taught": "2026-13-45", "approved": True}], "current": 1}, "E504"),
    ({**PRESS, "versions": [{"number": 1, "taught": "2026-11-30", "approved": "yes"}], "current": 1}, "E504"),
    ({**PRESS, "versions": [{"number": 1, "taught": "2026-11-30"}], "current": 1}, "E504"),
    ({**PRESS, "versions": [{"number": 1000, "taught": "2026-11-30", "approved": True}], "current": 1000}, "E504"),
])
def test_a_bad_taught_action_is_a_world_error(press, code):
    with pytest.raises(WorldError) as caught:
        load(press=press)
    assert caught.value.code == code, caught.value


@pytest.mark.parametrize("learned,code", [
    ({**LEARNED, "on": ["nowhere"]}, "E505"),
    ({**LEARNED, "on": []}, "E504"),
    ({**LEARNED, "labels": []}, "E504"),
    ({**LEARNED, "labels": ["usual", "usual"]}, "E504"),
    ({**LEARNED, "labels": ["unusual"]}, "E521"),                        # the world gives shelf_3 the label usual
    ({k: v for k, v in LEARNED.items() if k != "from"}, "E504"),
    ({**LEARNED, "from": "2026-99-01"}, "E504"),
    ({**LEARNED, "extra": 1}, "E503"),
])
def test_a_bad_learned_sensor_is_a_world_error(learned, code):
    with pytest.raises(WorldError) as caught:
        load(learned=learned)
    assert caught.value.code == code, caught.value


def test_a_learned_sensor_must_measure_a_label():
    doc = json.loads(world_data())
    doc["sensors"]["check"]["measures"] = {"count": {"contact": False}}
    task = compile_source(program("do r press p;")).ir.tasks[0]
    with pytest.raises(WorldError) as caught:
        load_world(json.dumps(doc).encode(), "w.json", task, BIND)
    assert caught.value.code == "E521"


@pytest.mark.parametrize("event,code", [
    (approval(0, "arm", 9, True), "E520"),                               # not a listed version
    (approval(0, "arm", 1, False), "E520"),                              # the current version is always approved
    (approval(0, "arm2", 1, True), "E520"),                              # arm2's press lists none
    (approval(0, "arm", 1, True, action="weld"), "E520"),                # an action it does not declare
    (approval(0, "nobody", 1, True), "E505"),
    ({"at": {"value": "1", "unit": "s"}, "approval": {"robot": "arm"}}, "E504"),
    ({"at": {"value": "1", "unit": "s"}, "approval": {"robot": "arm", "action": "press", "version": 3,
                                                       "approved": True}, "fact": "robot_ready"}, "E503"),
    ({"at": {"value": "-1", "unit": "s"}, "approval": {"robot": "arm", "action": "press", "version": 3,
                                                        "approved": True}}, "E504"),
])
def test_a_bad_approval_event_is_a_world_error(event, code):
    with pytest.raises(WorldError) as caught:
        load(events=[event])
    assert caught.value.code == code, caught.value


# -------- the simulation: versions, approval, learned checks --------

def test_a_named_version_runs_and_a_plain_do_runs_the_current_one_and_the_act_records_the_version():
    result, task, wd = simulate(program("do r press p version 2;"))
    assert end(result) == ("SUCCEEDED", None) and acts(result) == [("arm", "press", "part", 2)]
    result, _, _ = simulate(program("do r press p;"))
    assert end(result) == ("SUCCEEDED", None) and acts(result) == [("arm", "press", "part", 1)]
    result, _, _ = simulate(program("do q press p;"), q_press=None)
    assert acts(result) == [("arm2", "press", "part", None)]  # a built-in action has no version
    record = to_record(result, task=task, run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.13", world_clock=wd.clock)
    assert record["run_record_schema_version"] == "1.20"
    assert record["steps"][0]["action"]["version"] is None


def test_a_do_of_a_version_that_is_not_approved_fails_when_it_is_reached_s278_and_nothing_happens():
    result, _, _ = simulate(program("do r press p version 3;"))
    assert end(result) == ("FAILED", "S278") and acts(result) == []
    assert dict(result.final_world.objects)["part"].state == "raw"
    handled = simulate(program('do r press p version 3 else { do r press p; }'))[0]
    assert end(handled) == ("SUCCEEDED", None) and acts(handled) == [("arm", "press", "part", 1)]
    # the act is recorded as the version that ran, for the record
    task = compile_source(program("do r press p version 2;")).ir.tasks[0]
    result, _, wd = simulate(program("do r press p version 2;"))
    record = to_record(result, task=task, run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.13", world_clock=wd.clock)
    assert record["steps"][0]["action"]["version"] == 2
    assert list(record["steps"][0]["action"]) == ["robot", "action", "target", "value", "version", "result", "status"]


def test_approval_changes_by_scheduled_events_in_both_directions():
    withdrawn = [approval(0, "arm", 2, False)]
    assert end(simulate(program("do r press p version 2;"), events=withdrawn)[0]) == ("FAILED", "S278")
    plan = ("if approved r press version 2 { do r press p version 2; } else { do r press p; }")
    assert acts(simulate(program(plan))[0]) == [("arm", "press", "part", 2)]
    assert acts(simulate(program(plan), events=withdrawn)[0]) == [("arm", "press", "part", 1)]
    granted = [approval(10, "arm", 3, True, unit="min")]
    wait = 'wait until approved r press version 3 timeout 30 min else { fail "no"; } do r press p version 3;'
    result, _, _ = simulate(program(wait), events=granted)
    assert end(result) == ("SUCCEEDED", None) and result.end_t_ms == 600_000 and acts(result)[0][3] == 3
    never = simulate(program(wait))[0]
    assert end(never) == ("FAILED", "S262") and acts(never) == [] and never.end_t_ms == 1_800_000
    late = simulate(program(wait), events=[approval(31, "arm", 3, True, unit="min")])[0]
    assert end(late) == ("FAILED", "S262") and late.end_t_ms == 1_800_000
    # a withdrawal that arrives while the program waits is seen by the `do` that follows
    twice = [approval(5, "arm", 3, True, unit="min"), approval(6, "arm", 3, False, unit="min")]
    result = simulate(program('wait for 7 min; do r press p version 3;'), events=twice)[0]
    assert end(result) == ("FAILED", "S278")


def test_a_choice_by_approval_picks_the_first_approved_candidate_and_fails_with_none():
    plan = 'choose robot t from (r, q) where approved t press version 2 else { fail "none"; } do t press p version 2;'
    kwargs = dict(q_press=PRESS)
    assert acts(simulate(program(plan), **kwargs)[0]) == [("arm", "press", "part", 2)]
    one = simulate(program(plan), events=[approval(0, "arm", 2, False)], **kwargs)[0]
    assert acts(one) == [("arm2", "press", "part", 2)]
    both = simulate(program(plan), events=[approval(0, "arm", 2, False), approval(0, "arm2", 2, False)], **kwargs)[0]
    assert end(both) == ("FAILED", "S262") and acts(both) == []


def test_a_version_the_world_does_not_list_is_s016_before_anything_moves():
    result, _, _ = simulate(program("move r to a; do r press p version 9;", goal="goal { robot_at r a; }"))
    assert end(result) == ("FAILED", "S016") and result.failure.phase == "authorization"
    assert [s.status for s in result.steps] == ["not_run", "not_run"]
    result, _, _ = simulate(program("do q press p version 1;"))  # arm2's press lists none
    assert end(result) == ("FAILED", "S016")
    # a world with the check on: validate --world names it
    text = program("do r press p version 9;")
    task = compile_source(text).ir.tasks[0]
    wd = load_world(world_data(), "w.json", task, BIND)
    from robolang.sim.check import check_task
    findings = check_task(task, wd)
    assert [f.code for f in findings] == ["S016"] and "versions listed: 1, 2, 3" in findings[0].message


def test_an_approved_condition_on_a_version_the_world_does_not_list_is_unknown_and_fails_closed():
    result, _, _ = simulate(program("if approved r press version 9 { do r press p; } else { do r press p version 2; }"))
    assert end(result) == ("FAILED", "S261") and acts(result) == []


def test_a_learned_check_reads_a_label_only_for_what_it_learned_on():
    plan = 'move r to a; measure r label of sh using s as l; if l == "unusual" { communicate r to "stock" with "odd"; }'
    text = program(plan, goal="goal { robot_at r a; }").replace("robot r, robot q", "robot r, robot q")
    bind = {**BIND, "r": "scanbot"}

    def go(**world):
        document = compile_source(text)
        task = document.ir.tasks[0]
        return run(task, load_world(world_data(**world), "w.json", task, bind))
    assert sent(go()) == [] and end(go()) == ("SUCCEEDED", None)
    assert sent(go(label="unusual")) == ["odd"]
    assert end(go(available=False)) == ("FAILED", "S232")
    other = {**bind, "sh": "shelf_5"}  # a shelf it did not learn on: no reading
    task = compile_source(text).ir.tasks[0]
    refused = run(task, load_world(world_data(), "w.json", task, other))
    assert end(refused) == ("FAILED", "S012") and refused.failure.phase == "authorization"
    handled = program("move r to a; measure r label of sh using s as l else { move r to g; }",
                      goal="goal { robot_at r g; }")
    task = compile_source(handled).ir.tasks[0]
    result = run(task, load_world(world_data(), "w.json", task, other))
    assert end(result) == ("SUCCEEDED", None)  # the reading is refused (S239), the handler ran
    assert [s.handled for s in result.steps if s.handled] == ["S239"]


def test_a_1_13_world_behaves_exactly_as_before_for_a_2_13_task_that_names_no_version():
    result, _, _ = simulate(program("do r press p;"), version="1.13", press={"target": "object", "result": "seated"},
                            learned=None)
    assert end(result) == ("SUCCEEDED", None) and acts(result) == [("arm", "press", "part", None)]
    result, _, _ = simulate(program("do r press p version 1;"), version="1.13",
                            press={"target": "object", "result": "seated"}, learned=None)
    assert end(result) == ("FAILED", "S016")  # an action that lists no versions has none that can be named


def test_a_mission_reads_the_world_again_in_every_run():
    text = ('robolang 2.13;\n\ntask round(robot r, object p) {\n    goal { in_state p "seated"; }\n'
            '    plan { if approved r press version 2 { do r press p version 2; } else { fail "no"; } }\n}\n\n'
            'mission m(robot r, object p) {\n    repeat at most 3 runs {\n        run round(r, p);\n    };\n}\n')
    document = compile_source(text)
    mission = document.ir.mission("m")
    world = load_world(world_data(), "w.json", mission_task(mission), {"r": "arm", "p": "part"})
    result = run_mission(document.ir, mission, world)
    assert len(result.runs) == 3 and all(r.result.state == "SUCCEEDED" for r in result.runs)
    assert json.loads(to_json(document.ir))["ir_schema_version"] == "1.13"


def test_the_records_are_1_20_and_1_13_and_the_older_ones_do_not_change():
    result, task, wd = simulate(program("do r press p version 2;"))
    record = to_record(result, task=task, run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.13", world_clock=wd.clock)
    assert record["run_record_schema_version"] == "1.20"
    withdrawn = simulate(program("wait for 3 s; do r press p;"), events=[approval(1, "arm", 3, True)])
    record = to_record(withdrawn[0], task=withdrawn[1], run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.13", world_clock=withdrawn[2].clock)
    assert record["events_applied"] == [{"t_ms": "1000", "fact": "approval", "target": "arm",
                                         "value": {"action": "press", "version": 3, "approved": True}}]
    old, task, wd = simulate(program("do r press p;", version="2.12"))
    record = to_record(old, task=task, run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.12", world_clock=wd.clock)
    assert record["run_record_schema_version"] == "1.19" and "version" not in record["steps"][0]["action"]


# -------- delegate, export-goal, the backends --------

@pytest.fixture
def files(tmp_path):
    rob = tmp_path / "t.rob"
    rob.write_text(program("do r press p version 2;", goal='goal { in_state p "seated"; }'), encoding="utf-8")
    world = tmp_path / "w.json"
    doc = json.loads(world_data())
    doc["tasks"]["t"] = {"bindings": BIND}
    world.write_bytes(json.dumps(doc).encode())
    return str(rob), str(world)


def test_export_goal_and_delegate_refuse_a_version_and_an_approved_condition_with_x615(files, tmp_path):
    asking = tmp_path / "asking.rob"
    asking.write_text(program("if approved r press version 2 { do r press p; } else { fail \"x\"; }"), encoding="utf-8")
    for source in (files[0], str(asking)):
        for command in ("export-goal", "delegate"):
            code, out, err = cli(command, source, "--world", files[1], "--from", "rl:agent:planner", "--to",
                                 "rl:robot:arm")
            assert (code, out) == (6, "") and "error[X615]" in err, (command, source)


def test_a_version_is_refused_before_a_forecast_and_a_library_task_is_taught_unsupported_first_of_all():
    from robolang import delegate
    task = compile_source(program("do r press p version 2;")).ir.tasks[0]
    assert delegate._consider(None, task, b"", "w.json", "arm", (), "0.1") == ("taught_unsupported", None)
    plain = compile_source(program("do r press p;")).ir.tasks[0]
    assert delegate._consider(None, plain, b"", "w.json", "arm", (), "0.1")[0] != "taught_unsupported"
    both = ('robolang 2.13;\ntask t(robot r, object p, location g) {\n  goal { robot_at r g; }\n'
            '  plan { measure r runtime_left as t; do r press p version 2; move r to g; }\n}\n')
    assert delegate._consider(None, compile_source(both).ir.tasks[0], b"", "w.json", "arm", (),
                              "0.1") == ("taught_unsupported", None)


def test_the_ros2_backend_refuses_a_version_with_s523_before_any_motion_and_before_a_forecast():
    pytest.importorskip("jsonschema")
    sys.path.insert(0, str(ROOT / "backends" / "ros2"))
    from robolang_ros2.executor import execute
    from test_ros2_executor import FakeOps, fixture
    _, bindings, site = fixture()
    text = ("robolang 2.13;\ntask transfer(robot r, object o, location dst) {\n  goal { robot_at r dst; }\n"
            "  plan { measure r runtime_left as t; if approved r press version 2 { move r to dst; } "
            'else { fail "x"; } }\n}\n')
    ops = FakeOps()
    record = execute(compile_source(text).ir.tasks[0], dict(bindings), site, ops)
    assert record["failure"]["code"] == "S523" and ops.calls == [("guard", "ur")]


# -------- the spec and the economy --------

def test_the_version_names_2_13_and_its_schemas():
    from robolang import cli as cli_module
    text = cli_module.version_text()
    assert "2.11, 2.12 and 2.13" in text and "1.18, 1.19 and 1.20" in text and "1.12 and 1.13)" in text
    meaning = cli_module._FAILURE_MEANING
    assert "learned sensor" in meaning["S239"] and "learned sensor" in meaning["S012"]
    assert cli_module._FAILURE_MEANING["S016"] and cli_module._FAILURE_MEANING["S278"]


def test_the_spec_lists_the_new_codes_and_the_hazard():
    for code in ("E341", "E342", "I241", "I242", "E520", "E521", "S016", "S278", "S523", "X615", "taught_unsupported",
                 "H38", "S239", "S012", "S261"):
        assert code in SPEC, code
    assert "## 31. RoboLang 2.13" in SIM_SPEC and "`E521`" in SIM_SPEC and "`S278`" in SIM_SPEC
    for name in ("grammar-v2.13.ebnf", "ir-schema-v1.20.md"):
        assert (ROOT / "spec" / name).exists() and name in SPEC
    safety = (ROOT / "docs" / "safety-case-draft.md").read_text(encoding="utf-8")
    assert "| H38 |" in safety and "S523" in safety and "X615" in safety and "a person's decision" in safety
    assert "`S278`" not in (ROOT / "docs" / "evidence" / "bench-errata-2-11.md").read_text(encoding="utf-8")


def test_the_economy_no_statement_one_clause_one_condition_two_reserved_words_two_world_fields_one_event():
    from robolang import tokens
    from robolang.sim import world as world_module
    assert tokens.STATEMENTS_V1_8 == ("move", "grasp", "place", "inspect", "wait", "communicate", "measure", "do")
    assert tokens.RESERVED_V2_13 == tokens.RESERVED_V2_0 | {"version", "approved"} == RESERVED_BY_VERSION["2.13"]
    assert tokens.CONDITIONS_V2_13 == tokens.CONDITIONS_V2_1 + ("approved",)
    assert world_module.WORLD_SCHEMA_VERSIONS[-1] == "1.14" and world_module._TEACH == ("1.14",)
    assert world_module.TAUGHT_BY == ("demonstration", "teleoperation", "program")
    assert world_module.FACT_APPROVAL == "approval"
    new_codes = {"E341", "E342", "E520", "E521", "S016", "S278", "S523", "X615"}
    assert len(new_codes) == 8  # with I241 and I242, the reader's: the numbers of spec section 13


def test_a_copy_of_the_world_is_not_changed_by_a_run():
    task = compile_source(program("do r press p version 2;")).ir.tasks[0]
    wd = load_world(world_data(events=[approval(0, "arm", 2, False)]), "w.json", task, BIND)
    before = copy.deepcopy(dict(wd.robots)["arm"].action("press").versions)
    run(task, wd)
    run(task, wd)
    assert dict(wd.robots)["arm"].action("press").versions == before and before[1].approved is True
