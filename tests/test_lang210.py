"""
RoboLang 2.10: force limits (spec/robolang-v2.10.md, decision 0056 F1-F11, open points 1-4, set 19 clarifications).

Front end, Task IR 1.17 and the reader, the simulation (spec/simulation-v1.0.md section 28), the run and mission records
1.17 and 1.10, the refusals of `delegate`, `export-goal` and the backends, and the economy of the language. No test here
needs a model or a network.

To regenerate the IR snapshots after an intended change:

    ROBOLANG_UPDATE_SNAPSHOTS=1 python -m pytest tests/test_lang210.py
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
FIXTURES = ROOT / "tests" / "fixtures" / "v2.10"
SNAPSHOTS = ROOT / "tests" / "snapshots" / "ir-v2.10"
UPDATE = os.environ.get("ROBOLANG_UPDATE_SNAPSHOTS") == "1"
SPEC = (ROOT / "spec" / "robolang-v2.10.md").read_text(encoding="utf-8")
SIM_SPEC = (ROOT / "spec" / "simulation-v1.0.md").read_text(encoding="utf-8")

# -------- helpers --------


def force(value, unit="N") -> dict:
    return {"value": str(value), "unit": unit}


def world_data(version="1.11", honours=("max_contact_force",), grip=(2, 20), press=True, grip_needed=4,
               press_needed=25, gripper=True, q_honours=("max_contact_force",), hidden=True) -> bytes:
    """Robot `r` (a gripper, a grip range, `press` and `open`) at `a`, robot `q` (no gripper), a part `p` at `a`."""
    if version != "1.11":  # the force fields are 1.11 only
        honours, q_honours, press = (), (), False
    robot = {"ready": True, "location": "a", "gripper": gripper, "honours": list(honours),
             "actions": {"press": {"target": "object", "result": "seated", **({"force_limit": True} if press else {})},
                         "open": {"target": "object", "result": "open"}}}
    if grip is not None and version == "1.11":
        robot["grip_force"] = {"min": force(grip[0]), "max": force(grip[1])}
    obj = {"present": True, "location": "a", "class": "part"}
    if hidden and version == "1.11":
        if grip_needed is not None:
            obj["grip_needed"] = force(grip_needed)
        if press_needed is not None:
            obj["press_force_needed"] = force(press_needed)
    doc = {"world_schema": "robolang.sim.world", "world_schema_version": version,
           "locations": ["a", "b", "c"],
           "robots": {"r": robot, "q": {"ready": True, "location": "a", "gripper": False, "honours": list(q_honours)}},
           "objects": {"p": obj}, "channels": {"lead": {"from": ["rl:agent:lead"]}}, "tasks": {}}
    return json.dumps(doc).encode()


def source(plan: str, ann: str = "", version: str = "2.10", params="robot r, object p, location a, location b",
           goal="robot_at r a;") -> str:
    body = "\n".join("        " + line for line in plan.strip("\n").split("\n"))
    lead = f"    {ann}\n" if ann else ""
    return f"robolang {version};\n\ntask t({params}) {{\n{lead}    goal {{ {goal} }}\n    plan {{\n{body}\n    }}\n}}\n"


BIND = {"r": "r", "p": "p", "a": "a", "b": "b"}


def simulate(plan: str, ann: str = "", bindings=None, goal="robot_at r a;", **world):
    task = compile_source(source(plan, ann, goal=goal)).ir.task("t")
    wd = load_world(world_data(**world), "w.json", task, bindings or BIND)
    result = run(task, wd)
    record = to_record(result, task=task, run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.10", world_clock=wd.clock)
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


def state_of(result, name: str):
    return dict(result.final_world.objects)[name].state


def acts(record) -> list[str]:
    return [s["step"]["kind"] for s in record["steps"] if s["status"] == "succeeded"]


# -------- fixtures and snapshots --------

HEADER = re.compile(
    r"\A// RoboLang v2\.10 fixture: (?P<set>valid|invalid)\n"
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
        "robolang.task-ir", "1.17", "2.10")
    assert read_ir(actual.encode()) == compile_source(path.read_text(encoding="utf-8")).ir


@pytest.mark.parametrize("path", INVALID, ids=lambda p: p.stem)
def test_invalid_fixture_is_rejected_with_the_stated_code_and_line_and_makes_no_ir(path):
    stated = header(path)
    assert path.name.startswith(stated["code"].lower()) and stated["code"][1] == STAGE_DIGIT[stated["stage"]]
    with pytest.raises(RoboLangError) as caught:
        compile_source(path.read_text(encoding="utf-8"), str(path))
    assert (caught.value.code, str(caught.value.line)) == (stated["code"], stated["line"])


def test_fixture_sets_are_counted():
    assert len(VALID) == 8 and len(INVALID) == 12
    assert len(list(SNAPSHOTS.glob("*.json"))) == 8


# -------- the language: position, not reserved, older files, the unit --------

def test_force_limits_are_no_new_word_and_older_files_keep_their_errors():
    assert since("2.10") == ("2.10", "2.11", "2.12", "2.13")
    assert RESERVED_BY_VERSION["2.10"] == RESERVED_BY_VERSION["2.9"]
    assert "most" not in RESERVED_BY_VERSION["2.10"] and "max_contact_force" not in RESERVED_BY_VERSION["2.10"]
    for version in ("1.3", "2.4", "2.9"):
        assert code_of(source("grasp r p with at most 5 N;", version=version)) == "E202"
        assert code_of(source("move r to a;", "@safety max_contact_force 20 N;", version=version)) == "E207"
    legal = source("move most to a;", params="robot most, location a", goal="robot_at most a;")
    assert compile_source(legal).ir.language_version == "2.10"


@pytest.mark.parametrize("clause,code", [("5 N", None), ("0.05 kN", None), ("1 kN", None), ("0.001 N", None),
                                         ("0 N", "E305"), ("0 kN", "E305"), ("5", "E206"), ("5 g", "E206"),
                                         ("5 m/s", "E206"), ("5 Nm", "E206")])
def test_a_force_limit_is_in_n_or_kn_and_above_zero(clause, code):
    for text in (source(f"grasp r p with at most {clause};"),
                 source("move r to a;", f"@safety max_contact_force {clause};"),
                 source(f"do r press p with at most {clause};")):
        if code:
            assert code_of(text) == code
        else:
            assert compile_source(text).ir.language_version == "2.10"


def test_the_clause_is_after_a_grasp_and_a_do_only_and_before_the_handler():
    assert code_of(source("move r to a with at most 5 N;")) == "E202"
    assert code_of(source("place r p at a with at most 5 N;")) == "E202"
    assert code_of(source("grasp r p else { fail \"x\"; } with at most 5 N;")) in ("E201", "E202")
    assert code_of(source("grasp r p with 5 N;")) == "E201"
    assert code_of(source("grasp r p with at least 5 N;")) == "E201"
    text = source("do r press p with at most 5 N else { fail \"x\"; }")
    assert compile_source(text).ir.task("t").steps[0].orelse is not None


def test_there_is_no_force_kind_and_a_force_is_never_compared_with_another_dimension():
    params = "robot r, object p, sensor s, location a"
    assert code_of(source("measure r force of p using s as f;", params=params)) == "E217"
    mass = "measure r mass of p using s as m;\nif m > 5 N { wait for 1 s; }"
    assert code_of(source(mass, params=params)) == "E319"
    twice = "@safety max_contact_force 20 N;\n    @safety max_contact_force 30 N;"
    assert code_of(source("move r to a;", twice)) == "E306"


# -------- the Task IR and the reader --------

def test_the_ir_of_a_limit_and_its_versions():
    plan = ("grasp r p with at most 0.05 kN;\nplace r p at a;\ndo r press p with at most 40 N else { fail \"x\"; }\n"
            "grasp r p;")
    ir = compile_source(source(plan, "@safety max_contact_force 20 N;")).ir
    assert (ir.ir_schema_version, ir.language_version) == ("1.17", "2.10")
    document = json.loads(to_json(ir))
    steps = document["tasks"][0]["steps"]
    assert steps[0]["limit"] == force("0.05", "kN") and steps[2]["limit"] == force(40) and "limit" not in steps[3]
    assert list(steps[2]) == ["kind", "robot", "action", "target", "limit", "else"]
    assert document["tasks"][0]["safety"] == [{"kind": "max_contact_force", "limit": force(20)}]
    from robolang import ir as ir_module
    assert ir_module.uses_force(ir.task("t"))
    assert not ir_module.uses_force(compile_source(source("move r to a;")).ir.task("t"))
    assert not ir_module.uses_force(compile_source(source("grasp r p;")).ir.task("t"))
    assert read_ir(to_json(ir).encode()) == ir


def test_the_reader_restates_the_rules_of_a_limit():
    document = json.loads(to_json(compile_source(source("grasp r p with at most 5 N;",
                                                       "@safety max_contact_force 20 N;")).ir))

    def bad(change):
        broken = json.loads(json.dumps(document))
        change(broken["tasks"][0])
        with pytest.raises(IRError) as caught:
            read_ir(json.dumps(broken).encode())
        return caught.value.code

    assert bad(lambda t: t["steps"][0]["limit"].update(unit="g")) == "I117"
    assert bad(lambda t: t["steps"][0]["limit"].update(value="0")) == "I205"
    assert bad(lambda t: t["safety"][0]["limit"].update(unit="m")) == "I117"
    assert bad(lambda t: t["safety"][0]["limit"].update(value="0")) == "I205"
    assert bad(lambda t: t["safety"].append({"kind": "max_contact_force", "limit": force(3)})) == "I206"
    assert bad(lambda t: t["steps"][0].update(extra=1)) == "I112"
    older = json.loads(json.dumps(document))
    older["ir_schema_version"], older["language_version"] = "1.16", "2.9"
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(older).encode())
    assert caught.value.code in ("I115", "I114")


# -------- the simulation (section 28) --------

PRESS = "do r press p with at most %s;"
GRASP = "grasp r p with at most %s;"


def test_a_grasp_within_its_limit_at_it_and_above_it():
    assert end(simulate(GRASP % "5 N")[0]) == ("SUCCEEDED", None)  # needs 4 N
    assert end(simulate(GRASP % "4 N")[0]) == ("SUCCEEDED", None)  # exactly at the limit holds (point 7)
    result, record = simulate(GRASP % "3 N")
    assert end(result) == ("FAILED", "S274") and acts(record) == []  # nothing is held
    assert end(simulate(GRASP % "0.004 kN")[0]) == ("SUCCEEDED", None)  # kN is exact
    assert end(simulate(GRASP % "0.003 kN")[0]) == ("FAILED", "S274")


def test_a_press_within_its_limit_at_it_and_above_it():
    goal = 'in_state p "seated";'
    result, record = simulate(PRESS % "40 N", goal=goal)
    assert end(result) == ("SUCCEEDED", None) and state_of(result, "p") == "seated"
    assert end(simulate(PRESS % "25 N", goal=goal)[0]) == ("SUCCEEDED", None)  # exactly at the limit holds
    result, record = simulate(PRESS % "24 N", goal=goal)
    assert end(result) == ("FAILED", "S275") and acts(record) == []
    assert state_of(result, "p") is None  # the state was not reached
    assert end(simulate(PRESS % "0.025 kN", goal=goal)[0]) == ("SUCCEEDED", None)
    assert end(simulate(PRESS % "0.024 kN", goal=goal)[0]) == ("FAILED", "S275")


def test_no_hidden_force_is_no_stop_and_a_step_with_no_limit_is_never_stopped():
    assert end(simulate(GRASP % "2 N", grip_needed=None)[0]) == ("SUCCEEDED", None)
    assert end(simulate(PRESS % "1 N", press_needed=None)[0]) == ("SUCCEEDED", None)
    assert end(simulate("grasp r p;", grip_needed=19)[0]) == ("SUCCEEDED", None)
    assert end(simulate("do r press p;", press_needed=99)[0]) == ("SUCCEEDED", None)


def test_a_limit_above_the_robots_largest_force_is_not_refused_and_the_effective_limit_is_the_smaller_point_3():
    assert end(simulate(GRASP % "100 N")[0]) == ("SUCCEEDED", None)
    assert end(simulate(GRASP % "100 N", grip_needed=21)[0]) == ("FAILED", "S274")  # above what it can make
    assert end(simulate(GRASP % "100 N", grip_needed=20)[0]) == ("SUCCEEDED", None)


def test_a_grip_limit_below_the_range_or_with_no_range_is_s014_before_anything_moves():
    for world in ({"grip": (8, 20)}, {"grip": None}, {"version": "1.10"}):
        result, record = simulate("move r to a;\n" + GRASP % "5 N", **world)
        assert end(result) == ("FAILED", "S014") and acts(record) == []
    assert end(simulate("move r to a;\n" + GRASP % "8 N", grip=(8, 20))[0]) == ("SUCCEEDED", None)  # at the minimum
    assert end(simulate(GRASP % "5 N", gripper=False, grip=None)[0]) == ("FAILED", "S211")  # no gripper: not S014


def test_a_limit_on_an_action_that_takes_none_is_s015_and_an_undeclared_action_is_s006():
    result, record = simulate("move r to a;\n" + PRESS % "5 N", press=False)
    assert end(result) == ("FAILED", "S015") and acts(record) == []
    assert end(simulate("do r open p with at most 5 N;")[0]) == ("FAILED", "S015")  # `open` takes no limit
    assert end(simulate("do r polish p with at most 5 N;")[0]) == ("FAILED", "S006")
    assert end(simulate("do r press p with at most 5 N;", version="1.10")[0]) == ("FAILED", "S015")


def test_the_contact_limit_is_checked_for_every_robot_that_acts_and_never_enforced():
    ann = "@safety max_contact_force 20 N;"
    result, record = simulate("move r to b;", ann, goal="robot_at r b;")
    assert end(result) == ("SUCCEEDED", None)
    assert record["safety_limits"][0]["status"] == "checked_against_world_not_enforced"
    result, record = simulate("move r to b;", ann, honours=())
    assert end(result) == ("FAILED", "S003") and acts(record) == []
    assert record["safety_limits"][0]["status"] == "failed_check"
    assert end(simulate("grasp r p;", ann, honours=())[0])[1] == "S003"  # a robot that grasps acts
    assert end(simulate("wait for 1 s;", ann, honours=())[0]) == ("SUCCEEDED", None)  # no robot acts
    assert end(simulate("move r to b;", ann, honours=(), version="1.10")[0])[1] == "S003"  # an older world honours none


def test_the_checks_come_in_the_order_s003_s014_s015():
    ann = "@safety max_contact_force 20 N;"
    plan = PRESS % "5 N" + "\n" + GRASP % "1 N"
    assert end(simulate(plan, ann, honours=(), press=False)[0])[1] == "S003"
    assert end(simulate(plan, ann, press=False)[0])[1] == "S014"  # every grip limit before any action limit
    assert end(simulate(plan, press=False, grip=(2, 20))[0])[1] == "S014"
    assert end(simulate(PRESS % "5 N" + "\n" + GRASP % "5 N", press=False)[0])[1] == "S015"


def test_an_else_handles_a_stop_at_the_limit_and_never_a_refusal():
    handler = " else { communicate r to \"lead\" with \"stopped\"; }"
    result, record = simulate((GRASP % "3 N").rstrip(";") + handler)
    assert end(result) == ("SUCCEEDED", None) and record["steps"][0]["handled"] is not None
    result, record = simulate((PRESS % "5 N").rstrip(";") + handler)
    assert end(result) == ("SUCCEEDED", None) and record["steps"][0]["handled"] is not None
    for world, code in (({"grip": (8, 20)}, "S014"), ({"honours": ()}, "S003")):
        result, record = simulate((GRASP % "5 N").rstrip(";") + handler, "@safety max_contact_force 20 N;", **world)
        assert end(result) == ("FAILED", code) and acts(record) == []
    result, _ = simulate((PRESS % "5 N").rstrip(";") + handler, press=False)
    assert end(result) == ("FAILED", "S015")


def test_a_failed_step_never_reports_success_and_a_later_step_is_not_run():
    result, record = simulate((GRASP % "3 N") + "\nmove r to b;")
    assert end(result) == ("FAILED", "S274")
    assert [s["status"] for s in record["steps"]] == ["failed", "not_run"]


def test_a_robot_bound_by_choose_is_checked_when_its_step_runs():
    text = ("robolang 2.10;\n\ntask t(robot r, robot q, object p, location a) {\n    @safety max_contact_force 20 N;\n"
            "    goal { robot_at q a; }\n    plan {\n        choose robot c from (q) else { fail \"none\"; }\n"
            "        move c to a;\n    }\n}\n")
    task = compile_source(text).ir.task("t")
    bind = {"r": "r", "q": "q", "p": "p", "a": "a"}
    wd = load_world(world_data(q_honours=()), "w.json", task, bind)
    assert end(run(task, wd)) == ("FAILED", "S003")  # q moves and does not honour max_contact_force
    wd = load_world(world_data(), "w.json", task, bind)
    assert end(run(task, wd)) == ("SUCCEEDED", None)
    text = text.replace("move c to a;", "grasp c p with at most 5 N;")
    task = compile_source(text).ir.task("t")
    wd = load_world(world_data(), "w.json", task, bind)
    assert end(run(task, wd))[1] == "S211"  # q has no gripper


def test_the_world_file_1_11_checks_its_new_fields():
    task = compile_source(source("move r to a;")).ir.task("t")
    base = json.loads(world_data())
    mutations = (
        lambda w: w["robots"]["r"]["grip_force"].update(min=force(30)),
        lambda w: w["robots"]["r"]["grip_force"].update(max=force(0)),
        lambda w: w["robots"]["r"]["grip_force"]["min"].update(unit="kg"),
        lambda w: w["robots"]["r"]["grip_force"].update(extra=1),
        lambda w: w["robots"]["r"]["actions"]["press"].update(force_limit="yes"),
        lambda w: w["objects"]["p"].update(grip_needed={"value": "-1", "unit": "N"}),
        lambda w: w["objects"]["p"].update(press_force_needed=force(1, "kg")),
        lambda w: w["robots"]["r"]["honours"].append("max_contact_forces"),
    )
    for mutate in mutations:
        doc = json.loads(json.dumps(base))
        mutate(doc)
        with pytest.raises(WorldError):
            load_world(json.dumps(doc).encode(), "w.json", task, BIND)
    for older in ("1.10", "1.9"):  # the force fields are 1.11 only
        for add in (lambda w: w["robots"]["r"].update(grip_force={"min": force(2), "max": force(3)}),
                    lambda w: w["objects"]["p"].update(grip_needed=force(1)),
                    lambda w: w["robots"]["r"]["actions"]["press"].update(force_limit=True),
                    lambda w: w["robots"]["r"]["honours"].append("max_contact_force")):
            doc = json.loads(world_data(version=older, hidden=False, grip=None, press=False, honours=()))
            add(doc)
            with pytest.raises(WorldError):
                load_world(json.dumps(doc).encode(), "w.json", task, BIND)
    kn = json.loads(world_data())
    kn["robots"]["r"]["grip_force"] = {"min": force("0.002", "kN"), "max": force("0.02", "kN")}
    world = load_world(json.dumps(kn).encode(), "w.json", task, BIND)
    assert str(world.robots["r"].grip_force.minimum) == "2.000" or world.robots["r"].grip_force.minimum == 2


def test_the_records_name_2_10_and_the_hidden_forces_are_not_in_them():
    result, record = simulate(GRASP % "5 N" + "\n" + PRESS % "40 N", "@safety max_contact_force 20 N;")
    assert record["run_record_schema_version"] == "1.17" and record["inputs"]["ir_schema_version"] == "1.17"
    assert record["inputs"]["language_version"] == "2.10"
    text = json.dumps(record)
    assert "grip_needed" not in text and "press_force_needed" not in text


# -------- missions --------

MISSION = """robolang 2.10;

task seat(robot r, object p, location a) {
    goal { robot_at r a; }
    plan { do r press p with at most 40 N; wait for 30 s; }
}

mission seating(robot r, object p, location a) {
    repeat at most 3 runs {
        run seat(r, p, a);
    };
}
"""


def mission_result(**world):
    document = compile_source(MISSION).ir
    mission = document.mission("seating")
    wd = load_world(world_data(**world), "w.json", mission_task(mission), {"r": "r", "p": "p", "a": "a"})
    return run_mission(document, mission, wd)


def test_a_mission_runs_a_task_with_a_limit_and_a_stop_ends_it_failed():
    result = mission_result()
    assert (result.outcome, len(result.runs)) == ("bounded", 3)
    result = mission_result(press_needed=45)
    assert result.outcome == "failed" and len(result.runs) == 1
    assert end(result.runs[0].result) == ("FAILED", "S275")
    assert end(mission_result(press=False).runs[0].result) == ("FAILED", "S015")
    document = json.loads(to_json(compile_source(MISSION).ir))
    assert (document["ir_schema_version"], document["task_ir_schema_version"]) == ("1.10", "1.17")
    assert read_ir(json.dumps(document).encode())


# -------- delegate, export-goal, the backends --------

@pytest.fixture
def files(tmp_path):
    rob = tmp_path / "t.rob"
    rob.write_text(source(GRASP % "5 N", "@safety max_contact_force 20 N;"), encoding="utf-8")
    world = tmp_path / "w.json"
    doc = json.loads(world_data())
    doc["tasks"]["t"] = {"bindings": BIND}
    world.write_bytes(json.dumps(doc).encode())
    return str(rob), str(world)


def test_export_goal_and_delegate_refuse_force_limits_with_x612(files):
    for command in (["export-goal", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:r"],
                    ["delegate", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:r"]):
        code, out, err = cli(*command)
        assert (code, out) == (6, "") and "error[X612]" in err


@pytest.mark.parametrize("plan,ann", [(GRASP % "5 N", ""), (PRESS % "5 N", ""),
                                      ("move r to a;", "@safety max_contact_force 5 N;")])
def test_a_library_task_with_a_force_limit_is_force_unsupported_first_of_all(plan, ann):
    from robolang import delegate
    task = compile_source(source(plan, ann)).ir.task("t")
    assert delegate._consider(None, task, b"", "w.json", "r", (), "0.1") == ("force_unsupported", None)
    plain = compile_source(source("move r to a;")).ir.task("t")
    assert delegate._consider(None, plain, b"", "w.json", "r", (), "0.1")[0] != "force_unsupported"


def test_the_ros2_backend_refuses_force_with_s520_before_any_motion():
    pytest.importorskip("jsonschema")
    sys.path.insert(0, str(ROOT / "backends" / "ros2"))
    from robolang_ros2.executor import execute
    from test_ros2_executor import FakeOps, fixture
    _, bindings, site = fixture()
    text = ("robolang 2.10;\ntask transfer(robot r, object o, location dst) {\n  goal { robot_at r dst; }\n"
            "  plan { grasp r o with at most 5 N; move r to dst; }\n}\n")
    ops = FakeOps()
    record = execute(compile_source(text).ir.tasks[0], dict(bindings), site, ops)
    assert record["failure"]["code"] == "S520" and ops.calls == [("guard", "ur")]


# -------- the command line --------

def test_validate_inspect_and_simulate_a_limit(files):
    assert cli("validate", files[0])[0] == 0
    code, out, _ = cli("inspect", files[0])
    assert code == 0 and "grasp r p with at most 5 N" in out and "max_contact_force 20 N" in out
    code, out, _ = cli("simulate", files[0], "--world", files[1])
    assert code == 0
    code, out, err = cli("simulate", files[0], "--world", files[1])
    assert code == 0 and "S274" not in out


def test_the_version_names_2_10_and_its_schemas():
    from robolang import cli as cli_module
    text = cli_module.version_text()
    assert "2.9, 2.10, 2.11, 2.12 and 2.13" in text and "1.16, 1.17, 1.18, 1.19 and 1.20" in text
    for code in ("S014", "S015", "S274", "S275"):
        assert cli_module._FAILURE_MEANING[code]


# -------- the spec --------

def test_the_spec_lists_the_new_codes_and_the_hazard():
    for code in ("S014", "S015", "S274", "S275", "S520", "X612", "force_unsupported", "H35"):
        assert code in SPEC, code
    assert "## 28. RoboLang 2.10" in SIM_SPEC
    for name in ("grammar-v2.10.ebnf", "ir-schema-v1.17.md"):
        assert (ROOT / "spec" / name).exists() and name in SPEC
    safety = (ROOT / "docs" / "safety-case-draft.md").read_text(encoding="utf-8")
    row = next(line for line in safety.splitlines() if line.startswith("| H35 |"))
    for control in ("S003", "S014", "S015", "S274", "S275", "X612", "S520", "LE-13", "ISO 10218"):
        assert control in row, control
    assert "| H34 |" in safety and "| H39 |" not in safety


def test_the_grammar_says_what_2_10_cannot_say():
    grammar = (ROOT / "spec" / "grammar-v2.10.ebnf").read_text(encoding="utf-8")
    for needed in ("G-FORCEREAD", "G-INTERRUPT", "G-PERSON", "cannot say", "ramp", "slip", "until it gives", "mass"):
        assert needed in grammar, needed
    assert grammar.isascii()


# -------- Python 3.11 and the economy --------

def test_no_dataclass_of_2_10_has_a_mutable_default_python_3_11():
    from robolang import ir, nodes
    from robolang.sim import executor, force as force_module, world
    for module in (ir, nodes, executor, force_module, world):
        for _, cls in vars(module).items():
            if dataclasses.is_dataclass(cls) and isinstance(cls, type):
                for f in dataclasses.fields(cls):
                    assert f.default is dataclasses.MISSING or f.default.__class__.__hash__ is not None, (cls, f.name)


def test_the_economy_no_statement_one_key_one_clause_one_unit_dimension_no_reserved_word():
    from robolang import tokens
    from robolang.measured import unit_kind
    from robolang.sim import world as world_module
    assert tokens.STATEMENTS_V1_8 == ("move", "grasp", "place", "inspect", "wait", "communicate", "measure", "do")
    assert (tokens.FORCE_KEY, tokens.FORCE_UNITS) == ("max_contact_force", ("N", "kN"))
    assert {unit_kind("N"), unit_kind("kN")} == {"force"}
    assert tokens.RESERVED_V2_0 == RESERVED_BY_VERSION["2.10"]
    assert world_module.WORLD_SCHEMA_VERSIONS[-1] == "1.14"
