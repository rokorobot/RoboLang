"""
RoboLang 2.9: people nearby (spec/robolang-v2.9.md, decision 0055 X1-X11 and the 12 clarifications of 2026-12-08).

Front end, Task IR 1.16 and the reader, the simulation (spec/simulation-v1.0.md section 27), the run and mission
records 1.16 and 1.9, the refusals of `delegate`, `export-goal` and the backends, and the economy of the language. No
test here needs a model or a network.

To regenerate the IR snapshots after an intended change:

    ROBOLANG_UPDATE_SNAPSHOTS=1 python -m pytest tests/test_lang29.py
"""

from __future__ import annotations
import dataclasses
import io
import json
import os
import re
import sys
from pathlib import Path

import pytest

from robolang import RoboLangError, check_file
from robolang.cli import main
from robolang.ir import compile_source, to_json
from robolang.ir_reader import IRError, read_ir
from robolang.sim import WorldError, load_world, mission_task, run, run_mission, to_record
from robolang.tokens import RESERVED_BY_VERSION, since

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = ROOT / "tests" / "fixtures" / "v2.9"
SNAPSHOTS = ROOT / "tests" / "snapshots" / "ir-v2.9"
UPDATE = os.environ.get("ROBOLANG_UPDATE_SNAPSHOTS") == "1"
SPEC = (ROOT / "spec" / "robolang-v2.9.md").read_text(encoding="utf-8")
SIM_SPEC = (ROOT / "spec" / "simulation-v1.0.md").read_text(encoding="utf-8")

# -------- helpers --------


def quantity(value, unit="m") -> dict:
    return {"value": str(value), "unit": unit}


def world_data(events=(), range_m="10", spread="0.1", honours=("min_person_distance",), version="1.10",
               available=True, on_robot="r", person=True) -> bytes:
    """One robot `r` at `a` with the person sensor `lidar`; a second robot `q`; locations a, b, c."""
    measures = {"distance": {"unit": "m", "uncertainty": "0.05", "contact": False}}
    if person:
        measures["person_distance"] = {"range": quantity(range_m), "uncertainty": quantity(spread)}
    doc = {
        "world_schema": "robolang.sim.world", "world_schema_version": version,
        "locations": ["a", "b", "c"],
        "robots": {"r": {"ready": True, "location": "a", "gripper": False, "honours": list(honours)},
                   "q": {"ready": True, "location": "a", "gripper": False, "honours": []}},
        "sensors": {"lidar": {"robot": on_robot, "available": available, "measures": measures}},
        "channels": {"lead": {"from": ["rl:agent:lead"]}},
        "people_events": list(events), "tasks": {},
    }
    return json.dumps(doc).encode()


def event(at, near, distance, unit="m", at_unit="s") -> dict:
    return {"at": quantity(at, at_unit), "near": near, "distance": quantity(distance, unit)}


def source(plan: str, ann: str = "", version: str = "2.9", params="robot r, location a, location b, sensor lidar",
           goal="robot_at r a;") -> str:
    body = "\n".join("        " + line for line in plan.strip("\n").split("\n"))
    lead = f"    {ann}\n" if ann else ""
    return f"robolang {version};\n\ntask t({params}) {{\n{lead}    goal {{ {goal} }}\n    plan {{\n{body}\n    }}\n}}\n"


BIND = {"r": "r", "a": "a", "b": "b", "lidar": "lidar"}


def simulate(plan: str, ann: str = "", bindings=None, **world):
    task = compile_source(source(plan, ann)).ir.task("t")
    wd = load_world(world_data(**world), "w.json", task, bindings or BIND)
    result = run(task, wd)
    record = to_record(result, task=task, run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.9", world_clock=wd.clock)
    return result, record


def end(result) -> tuple[str, str | None]:
    return result.state, None if result.failure is None else result.failure.code


def code_of(text: str) -> str:
    with pytest.raises(RoboLangError) as caught:
        compile_source(text)
    return caught.value.code


def cli(*args):
    out, err = io.StringIO(), io.StringIO()
    code = main(list(args), out=out, err=err)
    return code, out.getvalue(), err.getvalue()


READ = "measure r person_distance using lidar as d;\nif d %s { communicate r to \"lead\" with \"near\"; }"


def decided(op_limit: str, **world) -> tuple[bool | None, str | None]:
    """(whether the message was sent, the failure code) of a reading compared with a limit."""
    result, record = simulate(READ % op_limit, **world)
    sent = any(s["step"]["kind"] == "communicate" and s["status"] == "succeeded" for s in record["steps"])
    return sent, None if result.failure is None else result.failure.code


# -------- fixtures and snapshots --------

HEADER = re.compile(
    r"\A// RoboLang v2\.9 fixture: (?P<set>valid|invalid)\n"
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
def test_valid_fixture_passes_and_matches_its_task_ir_snapshot(path):
    assert header(path)["ok"] and not check_file(path).warnings
    actual = to_json(compile_source(path.read_text(encoding="utf-8"), str(path)).ir)
    snapshot = SNAPSHOTS / f"{path.stem}.json"
    if UPDATE:
        snapshot.parent.mkdir(exist_ok=True)
        snapshot.write_text(actual, encoding="utf-8")
    assert actual == snapshot.read_text(encoding="utf-8").replace("\r\n", "\n")
    document = json.loads(actual)
    assert (document["ir_schema"], document["ir_schema_version"], document["language_version"]) == (
        "robolang.task-ir", "1.16", "2.9")
    assert read_ir(actual.encode()) == compile_source(path.read_text(encoding="utf-8")).ir


@pytest.mark.parametrize("path", INVALID, ids=lambda p: p.stem)
def test_invalid_fixture_is_rejected_with_the_stated_code_and_line_and_makes_no_ir(path):
    stated = header(path)
    assert path.name.startswith(stated["code"].lower()) and stated["code"][1] == STAGE_DIGIT[stated["stage"]]
    with pytest.raises(RoboLangError) as caught:
        compile_source(path.read_text(encoding="utf-8"), str(path))
    assert (caught.value.code, str(caught.value.line)) == (stated["code"], stated["line"])


def test_fixture_sets_are_counted():
    assert len(VALID) == 8 and len(INVALID) == 9
    assert len(list(SNAPSHOTS.glob("*.json"))) == 8


# -------- the language: position, not reserved, older files --------

def test_person_distance_is_no_new_word_and_older_files_keep_their_errors():
    assert since("2.9") == ("2.9", "2.10", "2.11", "2.12", "2.13")
    assert RESERVED_BY_VERSION["2.9"] == RESERVED_BY_VERSION["2.8"]
    assert "person_distance" not in RESERVED_BY_VERSION["2.9"]
    for version in ("1.6", "2.4", "2.8"):
        assert code_of(source("measure r person_distance using lidar as d;", version=version)) == "E217"
        wait = "wait until person_distance r using lidar > 1 m timeout 5 s;"
        assert code_of(source(wait, version=version)) in ("E204", "E203")
        assert code_of(source("move r to a;", "@safety min_person_distance 2 m;", version=version)) == "E207"
    legal = source("move person_distance to a;", params="robot person_distance, location a", version="2.9",
                   goal="robot_at person_distance a;")
    assert compile_source(legal).ir.language_version == "2.9"


@pytest.mark.parametrize("separation,code", [("2 m", None), ("500 mm", None), ("50 cm", None), ("0.5 m", None),
                                             ("499 mm", "E339"), ("49 cm", "E339"), ("0.4 m", "E339"),
                                             ("0 m", "E339")])
def test_a_separation_of_at_least_half_a_metre_is_stated_and_below_it_is_e339(separation, code):
    text = source("move r to a;", f"@safety min_person_distance {separation};")
    if code:
        assert code_of(text) == code
    else:
        assert compile_source(text).ir.task("t").separation_limits[0].kind == "min_person_distance"


def test_a_person_reading_is_a_distance_and_nothing_else():
    assert code_of(source("measure r person_distance of r using lidar as d;")) == "E201"
    assert code_of(source("measure r person_distance using lidar as d;\nif d < 3 s { wait for 1 s; }")) == "E319"
    assert code_of(source("wait until person_distance r using lidar > 3 m;")) == "E209"  # a wait needs its timeout


def test_the_live_form_is_for_waits_and_a_missions_until_only():
    text = source("if person_distance r using lidar < 3 m { wait for 1 s; }")
    assert code_of(text) == "E322"


def test_the_sensor_of_a_reading_is_a_sensor_parameter():
    text = source("measure r person_distance using b as d;")
    assert code_of(text) == "E304"


# -------- the Task IR and the reader --------

def test_the_ir_of_a_reading_and_its_versions():
    ir = compile_source(source(READ % "< 3 m", "@safety min_person_distance 2 m;")).ir
    assert (ir.ir_schema_version, ir.language_version) == ("1.16", "2.9")
    task = ir.task("t")
    document = json.loads(to_json(ir))
    steps = document["tasks"][0]["steps"]
    assert steps[0]["kind"] == "read_person" and steps[0]["sensor"] == "lidar"
    assert document["tasks"][0]["safety"] == [{"kind": "min_person_distance", "limit": quantity(2)}]
    from robolang import ir as ir_module
    assert ir_module.reads_people(task)
    assert not ir_module.reads_people(compile_source(source("move r to a;")).ir.task("t"))
    assert read_ir(to_json(ir).encode()) == ir


def test_the_reader_restates_the_rules_of_a_reading():
    ir = compile_source(source(READ % "< 3 m", "@safety min_person_distance 2 m;")).ir
    document = json.loads(to_json(ir))
    bad = json.loads(json.dumps(document))
    bad["tasks"][0]["steps"][0]["sensor"] = "r"
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(bad).encode())
    assert caught.value.code == "I204"
    older = json.loads(json.dumps(document))
    older["ir_schema_version"], older["language_version"] = "1.15", "2.8"
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(older).encode())
    assert caught.value.code == "I115"


# -------- the simulation (section 27) --------

def test_a_reading_is_the_distance_with_the_sensors_uncertainty_and_nobody_in_range_is_known():
    result, record = simulate("measure r person_distance using lidar as d;", events=[event(0, "a", "2.5")])
    reading = record["steps"][0]["reading"]
    assert end(result) == ("SUCCEEDED", None)
    assert (reading["kind"], reading["value"], reading["unit"], reading["uncertainty"]) == (
        "person_distance", "2.5", "m", "0.1")
    result, record = simulate("measure r person_distance using lidar as d;")
    reading = record["steps"][0]["reading"]
    assert reading["value"] == "10" and reading["beyond_range"] is True and reading["uncertainty"] == "0"


@pytest.mark.parametrize("op_limit,sent", [("< 3 m", True), ("<= 3 m", True), ("> 3 m", False), (">= 3 m", False),
                                           ("< 2800 mm", True), ("< 280 cm", True), ("< 2.5 m", None)])
def test_a_reading_of_2_5_m_is_compared_with_every_unit_and_the_closed_interval(op_limit, sent):
    got, failure = decided(op_limit, events=[event(0, "a", "2.5")], spread="0")
    if sent is None:  # 2.5 m against < 2.5 m: with the uncertainty 0.1 the interval holds the limit: unknown
        assert (got, failure) == (False, None)  # an exact 2.5 m is not below 2.5 m
        _, failure = decided(op_limit, events=[event(0, "a", "2.5")])
        assert failure == "S261"
    else:
        assert (got, failure) == (sent, None)


def test_nobody_in_range_is_far_for_every_limit_up_to_the_range_and_unknown_beyond_it():
    assert decided("< 3 m") == (False, None)
    assert decided("<= 10 m") == (False, None)
    assert decided("> 3 m") == (True, None)
    assert decided(">= 10 m") == (True, None)
    assert decided("< 3000 cm")[1] == "S261" and decided("> 11 m")[1] == "S261"
    assert decided("< 3 m", range_m="2")[1] == "S261"  # a 2 m sensor says nothing about 3 m


def test_an_uncertain_reading_near_the_limit_is_unknown_and_fails_closed():
    assert decided("< 3 m", events=[event(0, "a", "2.95")])[1] == "S261"
    assert decided("< 3 m", events=[event(0, "a", "2.8")]) == (True, None)
    assert decided("< 3 m", events=[event(0, "a", "3.2")]) == (False, None)


def test_an_event_at_zero_is_there_at_the_first_reading_and_the_latest_event_counts():
    plan = "wait for 30 s;\n" + READ % "< 3 m"
    sent, _ = (lambda r: (any(s["step"]["kind"] == "communicate" and s["status"] == "succeeded"
                             for s in r[1]["steps"]), r[0]))(
        simulate(plan, events=[event(10, "a", "1"), event(20, "a", "8")]))
    assert sent is False  # the person at 1 m left at 20 s
    result, record = simulate(plan, events=[event(10, "a", "8"), event(20, "a", "1")])
    assert record["steps"][1]["reading"]["value"] == "1"


def test_a_person_is_read_where_the_robot_is_and_only_there():
    assert decided("< 3 m", events=[event(0, "b", "1")]) == (False, None)  # the robot is at a, the person near b
    plan = "move r to b;\n" + READ % "< 3 m"
    result, record = simulate(plan, events=[event(0, "b", "1")])
    assert any(s["step"]["kind"] == "communicate" and s["status"] == "succeeded" for s in record["steps"])


def test_a_sensor_that_cannot_read_fails_with_its_code_s231_s232_s234():
    assert decided("< 3 m", available=False)[1] == "S232"
    assert decided("< 3 m", on_robot="q")[1] == "S231"
    assert decided("< 3 m", person=False)[1] == "S234"


def test_a_failure_handler_takes_over_from_a_failed_reading():
    plan = "measure r person_distance using lidar as d else { communicate r to \"lead\" with \"no sensor\"; }"
    result, record = simulate(plan, available=False)
    assert end(result)[0] == "SUCCEEDED" and record["steps"][0]["handled"] is not None


def test_the_live_form_waits_until_the_person_leaves_and_unknown_waits_on():
    plan = "wait until person_distance r using lidar > 5 m timeout 60 s else { wait for 1 s; }"
    result, record = simulate(plan, events=[event(0, "a", "1"), event(25, "a", "9")])
    assert end(result) == ("SUCCEEDED", None) and record["end_t_ms"] == "25000"
    for world in ({"events": [event(0, "a", "1")]}, {"available": False}):  # met never; unknown waits on
        result, record = simulate(plan, **world)
        assert record["steps"][0]["status"] == "failed" and record["steps"][0]["t_end_ms"] == "60000"


def test_nothing_about_a_person_but_the_distance_read_is_recorded_x9():
    result, record = simulate(READ % "< 3 m", events=[event(0, "a", "1", at_unit="s"), event(5, "b", "2")])
    text = json.dumps(record)
    assert record["events_applied"] == []
    assert "people_events" not in text and "near" not in json.dumps(record["events_applied"])
    assert record["run_record_schema_version"] == "1.16"
    assert "person" not in {key for step in record["steps"] for key in step if key != "reading"}


def test_the_world_file_1_10_checks_people_events_and_sensors():
    task = compile_source(source("move r to a;")).ir.task("t")
    for mutate in (lambda w: w["people_events"].append(event(1, "nowhere", "2")),
                   lambda w: w["people_events"].append({"at": quantity(1, "s"), "near": "a"}),
                   lambda w: w["people_events"].append(event(1, "a", "2", unit="kg")),
                   lambda w: w["sensors"]["lidar"]["measures"]["person_distance"].update(range=quantity(0)),
                   lambda w: w["sensors"]["lidar"]["measures"]["person_distance"].update(extra=1)):
        doc = json.loads(world_data(events=[event(0, "a", "3")]))
        mutate(doc)
        with pytest.raises(WorldError):
            load_world(json.dumps(doc).encode(), "w.json", task, BIND)
    for older in ("1.9", "1.8"):  # people are a 1.10 field only
        doc = json.loads(world_data(version=older))
        with pytest.raises(WorldError):
            load_world(json.dumps(doc).encode(), "w.json", task, BIND)


def test_a_separation_is_checked_against_honours_and_never_enforced():
    plan = "move r to b;\nmove r to a;"
    result, record = simulate(plan, "@safety min_person_distance 2 m;", events=[event(0, "b", "0.5")])
    assert end(result) == ("SUCCEEDED", None)  # a person at 0.5 m changes nothing
    assert record["safety_limits"][0]["status"] == "checked_against_world_not_enforced"
    result, _ = simulate(plan, "@safety min_person_distance 2 m;", honours=())
    assert end(result)[1] == "S003"
    result, _ = simulate("wait for 1 s;", "@safety min_person_distance 2 m;", honours=())  # no robot moves: passes
    assert end(result) == ("SUCCEEDED", None)


def test_a_robot_bound_by_choose_is_checked_when_it_moves():
    text = ("robolang 2.9;\n\ntask t(robot r, robot q, location a) {\n    @safety min_person_distance 2 m;\n"
            "    goal { robot_at q a; }\n    plan {\n        choose robot c from (q) else { fail \"none\"; }\n"
            "        move c to a;\n    }\n}\n")
    ir = compile_source(text).ir
    task = ir.task("t")
    doc = json.loads(world_data(honours=("min_person_distance",)))
    wd = load_world(json.dumps(doc).encode(), "w.json", task, {"r": "r", "q": "q", "a": "a"})
    assert end(run(task, wd)) == ("FAILED", "S003")  # q moves and does not honour min_person_distance
    doc["robots"]["q"]["honours"] = ["min_person_distance"]
    wd = load_world(json.dumps(doc).encode(), "w.json", task, {"r": "r", "q": "q", "a": "a"})
    assert end(run(task, wd)) == ("SUCCEEDED", None)


# -------- missions --------

MISSION = """robolang 2.9;

task round(robot r, location a, location b, sensor lidar) {
    goal { robot_at r a; }
    plan { move r to b; wait for 10 min; move r to a; }
}

mission patrol(robot r, location a, location b, sensor lidar) {
    repeat at most 6 runs {
        run round(r, a, b, lidar);
    } until person_distance r using lidar < 3 m;
}
"""


def mission_result(events=(), **world):
    document = compile_source(MISSION).ir
    mission = document.mission("patrol")
    wd = load_world(world_data(events=events, **world), "w.json", mission_task(mission), BIND)
    return run_mission(document, mission, wd)


def test_a_missions_until_reads_after_each_run_at_the_robots_place():
    result = mission_result()
    assert (result.outcome, result.ended_by, len(result.runs)) == ("bounded", "run_bound", 6)
    result = mission_result(events=[event(25, "a", "1", at_unit="min")])
    assert (result.outcome, result.ended_by, len(result.runs)) == ("completed", "until", 3)
    result = mission_result(events=[event(0, "a", "1")])
    assert (result.outcome, len(result.runs)) == ("completed", 1)


def test_an_unknown_until_ends_the_mission_failed():
    result = mission_result(available=False)
    assert result.outcome == "failed"
    result = mission_result(events=[event(0, "a", "2.95")])
    assert result.outcome == "failed"


# -------- delegate, export-goal, the backends --------

@pytest.fixture
def files(tmp_path):
    rob = tmp_path / "t.rob"
    rob.write_text(source(READ % "< 3 m", "@safety min_person_distance 2 m;"), encoding="utf-8")
    world = tmp_path / "w.json"
    doc = json.loads(world_data(events=[event(0, "a", "2.5")]))
    doc["tasks"]["t"] = {"bindings": BIND}
    world.write_bytes(json.dumps(doc).encode())
    return str(rob), str(world)


def test_export_goal_and_delegate_refuse_people_with_x611(files):
    for command in (["export-goal", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:r"],
                    ["delegate", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:r"]):
        code, out, err = cli(*command)
        assert (code, out) == (6, "") and "error[X611]" in err


def test_a_library_task_that_reads_a_person_is_people_unsupported():
    from robolang import delegate
    task = compile_source(source(READ % "< 3 m")).ir.task("t")
    assert delegate._consider(None, task, b"", "w.json", "r", (), "0.1") == ("people_unsupported", None)


def test_the_ros2_backend_refuses_people_with_s519_before_any_motion():
    pytest.importorskip("jsonschema")
    sys.path.insert(0, str(ROOT / "backends" / "ros2"))
    from robolang_ros2.executor import execute
    from test_ros2_executor import FakeOps, fixture
    _, bindings, site = fixture()
    text = ("robolang 2.9;\ntask transfer(robot r, location dst, sensor lidar) {\n  goal { robot_at r dst; }\n"
            "  plan { measure r person_distance using lidar as d; move r to dst; }\n}\n")
    ops = FakeOps()
    record = execute(compile_source(text).ir.tasks[0], dict(bindings), site, ops)
    assert record["failure"]["code"] == "S519" and ops.calls == [("guard", "ur")]


# -------- the command line --------

def test_validate_inspect_and_simulate_a_reading(files):
    assert cli("validate", files[0])[0] == 0
    code, out, _ = cli("inspect", files[0])
    assert code == 0 and "person_distance" in out and "min_person_distance" in out
    code, out, _ = cli("simulate", files[0], "--world", files[1])
    assert code == 0


def test_the_version_names_2_9_and_its_schemas():
    from robolang import cli as cli_module
    text = cli_module.version_text()
    assert "2.8, 2.9, 2.10, 2.11, 2.12 and 2.13" in text and "1.15, 1.16, 1.17, 1.18, 1.19 and 1.20" in text


# -------- the spec --------

def test_the_spec_lists_the_new_codes_and_the_hazard():
    for code in ("E339", "I239", "S519", "X611", "people_unsupported", "H34"):
        assert code in SPEC, code
    assert "## 27. RoboLang 2.9" in SIM_SPEC
    for name in ("grammar-v2.9.ebnf", "ir-schema-v1.16.md"):
        assert (ROOT / "spec" / name).exists() and name in SPEC
    safety = (ROOT / "docs" / "safety-case-draft.md").read_text(encoding="utf-8")
    row = next(line for line in safety.splitlines() if line.startswith("| H34 |"))
    for control in ("S261", "S232", "S003", "E339", "X611", "S519", "LE-13"):
        assert control in row, control
    assert "| H33 |" in safety


def test_the_grammar_says_what_2_9_cannot_say():
    grammar = (ROOT / "spec" / "grammar-v2.9.ebnf").read_text(encoding="utf-8")
    for needed in ("G-PERSON", "G-INTERRUPT", "G-PREDICT", "cannot say", "E339"):
        assert needed in grammar, needed
    assert grammar.isascii()


# -------- Python 3.11 and the economy --------

def test_no_dataclass_of_2_9_has_a_mutable_default_python_3_11():
    from robolang import ir, nodes
    from robolang.sim import executor
    for module in (ir, nodes, executor):
        for _, cls in vars(module).items():
            if dataclasses.is_dataclass(cls) and isinstance(cls, type):
                for f in dataclasses.fields(cls):
                    assert f.default is dataclasses.MISSING or f.default.__class__.__hash__ is not None, (cls, f.name)


def test_the_economy_no_statement_one_kind_one_live_form_one_key_no_reserved_word():
    from robolang import tokens
    from robolang.sim import world as world_module
    assert tokens.STATEMENTS_V1_8 == ("move", "grasp", "place", "inspect", "wait", "communicate", "measure", "do")
    assert (tokens.PERSON_KIND, tokens.SEPARATION_KEY, tokens.MIN_SEPARATION_MM) == (
        "person_distance", "min_person_distance", 500)
    assert tokens.RESERVED_V2_0 == RESERVED_BY_VERSION["2.9"]
    assert world_module.WORLD_SCHEMA_VERSIONS[-1] == "1.14"  # 2.10 added world file 1.11
