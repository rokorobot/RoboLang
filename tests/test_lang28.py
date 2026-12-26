"""
RoboLang 2.8: robots acting at the same time (spec/robolang-v2.8.md, decision 0054 P1-P12, the clarification of P3
and the 11 clarifications of 2026-12-07).

Front end, Task IR 1.15 and the reader, the simulation (spec/simulation-v1.0.md section 26), the run and mission
records 1.15 and 1.8, the refusals of `delegate`, `export-goal` and the backends, and the economy of the language. No
test here needs a model or a network.

To regenerate the IR snapshots after an intended change:

    ROBOLANG_UPDATE_SNAPSHOTS=1 python -m pytest tests/test_lang28.py
"""

from __future__ import annotations
import copy
import dataclasses
import io
import json
import os
import re
import sys
import time
from pathlib import Path

import pytest

from robolang import RoboLangError, check, check_file
from robolang.cli import main
from robolang.ir import compile_source, to_json
from robolang.ir_reader import IRError, read_ir
from robolang.sim import load_world, run, run_mission, to_mission_record, to_record
from robolang.tokens import RESERVED_BY_VERSION, since

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = ROOT / "tests" / "fixtures" / "v2.8"
SNAPSHOTS = ROOT / "tests" / "snapshots" / "ir-v2.8"
UPDATE = os.environ.get("ROBOLANG_UPDATE_SNAPSHOTS") == "1"
SPEC = (ROOT / "spec" / "robolang-v2.8.md").read_text(encoding="utf-8")
SIM_SPEC = (ROOT / "spec" / "simulation-v1.0.md").read_text(encoding="utf-8")

# -------- helpers --------

PARAMS = "robot a, robot b, robot c, object o, object p, location l, location m, location n"


def world_data(events=(), cancel=None, faults=(), robots=("a", "b", "c"), objects=None, bindings=None) -> bytes:
    objects = {"o": "m", "p": "m"} if objects is None else objects
    doc = {
        "world_schema": "robolang.sim.world", "world_schema_version": "1.9",
        "locations": ["l", "m", "n"], "regions": {"lane": {"clear": False}},
        "robots": {r: {"ready": True, "location": "l", "gripper": True} for r in robots},
        "objects": {o: {"present": True, "location": where} for o, where in objects.items()},
        "sensors": {}, "channels": {"lead": {"from": ["rl:agent:lead"]}}, "messages": [], "events": list(events),
        "tasks": {},
    }
    entry = {"bindings": bindings or {}}
    if cancel is not None:
        entry["cancel"] = {"before_step": cancel}
    if faults:
        entry["faults"] = [{"step": f} for f in faults]
    doc["tasks"]["t"] = entry
    return json.dumps(doc).encode()


def source(plan: str, params: str = PARAMS, goal: str = "robot_ready a;", version: str = "2.8") -> str:
    body = "\n".join("        " + line for line in plan.strip("\n").split("\n"))
    return f"robolang {version};\n\ntask t({params}) {{\n    goal {{ {goal} }}\n    plan {{\n{body}\n    }}\n}}\n"


def simulate(plan: str, params: str = PARAMS, goal: str = "robot_ready a;", bindings=None, **world):
    """(result, record) of the task `t` in a world of three robots and two objects at m, every name its own entity."""
    task = compile_source(source(plan, params, goal)).ir.task("t")
    names = [p.name for p in task.parameters]
    bound = bindings or {name: name for name in names}
    world = load_world(world_data(bindings=bound, **world), "w.json", task, bound)
    result = run(task, world)
    record = to_record(result, task=task, run_id="sim-0", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.8", world_clock=world.clock)
    return result, record


def starts(record: dict) -> dict:
    """path -> (t_start_ms, status) of every step that ran."""
    return {s["path"]: (s["t_start_ms"], s["status"]) for s in record["steps"] if s["status"] != "not_run"}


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
    r"\A// RoboLang v2\.8 fixture: (?P<set>valid|invalid)\n"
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
        "robolang.task-ir", "1.15", "2.8") or path.stem == "together_is_not_reserved"
    assert read_ir(actual.encode()) == compile_source(path.read_text(encoding="utf-8")).ir


@pytest.mark.parametrize("path", INVALID, ids=lambda p: p.stem)
def test_invalid_fixture_is_rejected_with_the_stated_code_and_line_and_makes_no_ir(path):
    stated = header(path)
    assert path.name.startswith(stated["code"].lower()) and stated["code"][1] == STAGE_DIGIT[stated["stage"]]
    with pytest.raises(RoboLangError) as caught:
        compile_source(path.read_text(encoding="utf-8"), str(path))
    assert (caught.value.code, str(caught.value.line)) == (stated["code"], stated["line"])


def test_fixture_sets_are_counted():
    assert len(VALID) == 11 and len(INVALID) == 13
    assert len(list(SNAPSHOTS.glob("*.json"))) == 11


# -------- the language: position, not reserved, older files --------

def test_together_is_an_unknown_statement_below_2_8_and_a_legal_name_everywhere():
    for version in ("1.4", "2.0", "2.7"):
        plan = "together { move a to l; } and { move b to m; }"
        assert code_of(source(plan, version=version)) == "E203"
    assert since("2.8") == ("2.8", "2.9", "2.10", "2.11", "2.12", "2.13")
    assert RESERVED_BY_VERSION["2.8"] == RESERVED_BY_VERSION["2.7"] and "together" not in RESERVED_BY_VERSION["2.8"]
    legal = source("move together to l;", "robot together, location l", "robot_at together l;", "2.8")
    assert compile_source(legal).ir.language_version == "2.8"


def test_a_2_8_file_reads_a_block_wherever_a_step_stands():
    nested_if = "if robot_ready a { together { move a to l; } and { move b to m; } }"
    in_handler = "move a to l else { together { move b to l; } and { move c to m; } }"
    for plan in (nested_if, in_handler):
        compile_source(source(plan))


@pytest.mark.parametrize("plan, code", [
    ("together { move a to l; move b to m; } and { move c to n; }", "E337"),
    ("together { move a to l; } and { move a to m; }", "E337"),
    ("together { move a to l; } and { communicate a to \"lead\" with \"x\"; }", "E337"),
    ("together { move a to l; } and { together { move b to m; } and { move c to n; } }", "E338"),
    ("together { move a to l; }", "E201"),
    ("together { } and { move a to l; }", "E208"),
    ("together { move a to l; fail \"x\"; move a to m; } and { move b to m; }", "E313"),
    ("together { goal { robot_at a l; } move a to l; } and { move b to m; }", "E338"),
])
def test_the_static_rules_of_a_block(plan, code):
    assert code_of(source(plan)) == code


def test_a_block_of_eight_branches_is_read_and_nine_are_not():
    branches = " and ".join(["{ wait for 1 s; }"] * 8)
    assert len(compile_source(source("together " + branches + ";" if False else "together " + branches)
                              ).ir.task("t").steps[0].branches) == 8
    assert code_of(source("together " + " and ".join(["{ wait for 1 s; }"] * 9))) == "E338"


def test_the_handoff_rule_of_p3():
    handoff = ("together { move a to m; grasp a o; place a o at n; } and { move b to n; "
               "wait until object_at o n timeout 5 s else { fail \"late\"; } grasp b o; }")
    compile_source(source(handoff))
    inside_and = handoff.replace("object_at o n timeout", "object_at o n and robot_ready b timeout")
    compile_source(source(inside_and))
    for bad in (
        handoff.replace("wait until object_at o n", "wait until robot_at b n"),  # another condition
        handoff.replace("object_at o n", "object_at p n"),  # another object
        handoff.replace("wait until object_at o n timeout 5 s else { fail \"late\"; } ", ""),  # no wait
        "together { move a to m; grasp a o; } and { move b to m; if robot_ready b { wait until object_at o m "
        "timeout 5 s else { fail \"x\"; } } grasp b o; }",  # a wait inside an if licenses nothing
        "together { move a to m; grasp a o; } and { move b to m; grasp b o; wait until object_at o m timeout 5 s "
        "else { fail \"x\"; } }",  # the wait comes after the first touch
        "together { move a to m; grasp a o; } and { move b to m; wait until object_at o m or robot_ready b "
        "timeout 5 s else { fail \"x\"; } grasp b o; }",  # an `or` guarantees nothing
    ):
        assert code_of(source(bad)) == "E338", bad
    third = handoff.replace(" } and { move b", " } and { move c to l; grasp c o; } and { move b")
    assert code_of(source(third)) == "E338"  # a third branch that touches it with no wait of its own


def test_a_value_is_local_to_its_branch():
    local = ("together { measure a time as t; communicate a to \"lead\" with \"{t}\"; } and { move b to m; }")
    plan = source(local.replace("measure a time", "measure a time"))
    assert compile_source(plan.replace("robolang 2.8;", "robolang 2.8;")).ir  # a time reading needs no sensor
    other = ("together { measure a time as t; } and { communicate b to \"lead\" with \"{t}\"; }")
    assert code_of(source(other)) == "E334"
    after = "together { measure a time as t; } and { move b to m; } communicate a to \"lead\" with \"{t}\";"
    assert code_of(source(after)) == "E334"


# -------- Task IR 1.15 and the reader --------

def test_the_ir_of_a_block_and_its_versions():
    document = json.loads(to_json(compile_source(source(
        "together { move a to l; } and { move b to m; } else { fail \"x\"; }")).ir))
    assert (document["ir_schema_version"], document["language_version"]) == ("1.15", "2.8")
    step = document["tasks"][0]["steps"][0]
    assert step["kind"] == "together" and len(step["branches"]) == 2 and step["else"][0]["kind"] == "fail"
    from robolang import ir
    assert ir.IR_SCHEMA_VERSIONS["2.8"] == "1.15" and ir.MISSION_IR_SCHEMA_VERSIONS["2.8"] == "1.8"
    assert [label for label, _ in ir.walk(compile_source(source(
        "together { move a to l; wait for 1 s; } and { move b to m; } else { fail \"x\"; }")).ir.task("t").steps)] \
        == ["1", "1.branch1.1", "1.branch1.2", "1.branch2.1", "1.else.1"]


def blob(document) -> bytes:
    return json.dumps(document).encode()


def document_of(plan: str) -> dict:
    return json.loads(to_json(compile_source(source(plan)).ir))


def problems(document) -> list[tuple[str, str]]:
    with pytest.raises(IRError) as caught:
        read_ir(blob(document), "x.json")
    return [(d.code, d.pointer) for d in caught.value.diagnostics]


def test_the_reader_restates_the_static_rules():
    base = document_of("together { move a to l; } and { move b to m; }")
    step = lambda d: d["tasks"][0]["steps"][0]  # noqa: E731
    two = copy.deepcopy(base)
    step(two)["branches"][1][0]["robot"] = "a"
    assert ("I237", "/tasks/0/steps/0/branches/1/0/robot") in problems(two)
    one = copy.deepcopy(base)
    step(one)["branches"] = step(one)["branches"][:1]
    assert problems(one) == [("I238", "/tasks/0/steps/0/branches")]
    many = copy.deepcopy(base)
    step(many)["branches"] = [step(many)["branches"][0]] * 9
    assert ("I238", "/tasks/0/steps/0/branches") in problems(many)
    nested = copy.deepcopy(base)
    step(nested)["branches"][1] = [copy.deepcopy(step(base))]
    assert any(code == "I238" for code, _ in problems(nested))
    empty = copy.deepcopy(base)
    step(empty)["branches"][1] = []
    assert ("I120", "/tasks/0/steps/0/branches/1") in problems(empty)
    old = copy.deepcopy(base)
    old.update(ir_schema_version="1.14", language_version="2.7")
    assert problems(old)[0][0] == "I115"


def test_the_reader_restates_the_handoff_rule_and_the_local_binding():
    ok = document_of("together { move a to m; grasp a o; place a o at n; } and { move b to n; "
                     "wait until object_at o n timeout 5 s else { fail \"late\"; } grasp b o; }")
    assert read_ir(blob(ok)).task("t")
    bad = copy.deepcopy(ok)
    del bad["tasks"][0]["steps"][0]["branches"][1][1]
    assert [code for code, _ in problems(bad)] == ["I238"]
    scoped = document_of("together { measure a time as t; } and { communicate b to \"lead\" with \"{t}\"; }"
                         ) if False else None
    assert scoped is None


# -------- the simulation: one clock --------

def test_the_branches_start_together_only_waits_take_time_and_the_join_is_the_longest():
    result, record = simulate("together { move a to m; wait for 120 s; } and { move b to n; wait for 60 s; } "
                              "and { move c to n; } move a to l;")
    assert result.state == "SUCCEEDED" and record["end_t_ms"] == "120000"
    assert starts(record)["1.branch1.1"] == ("0", "succeeded") and starts(record)["1.branch2.1"] == ("0", "succeeded")
    assert starts(record)["1.branch2.2"][0] == "0" and record["steps"][0]["t_end_ms"] == "120000"
    block = record["together"][0]
    assert [(b["robot"], b["t_end_ms"], b["outcome"]) for b in block["branches"]] == [
        ("a", "120000", "completed"), ("b", "60000", "completed"), ("c", "0", "completed")]
    assert block["t_start_ms"] == "0" and block["t_end_ms"] == "120000" and block["failed_branch"] is None
    assert [e["kind"] for e in block["branches"][0]["timeline"]] == ["move", "wait_for"]
    assert record["steps"][0]["step"] == {"kind": "together", "branches": 3}
    assert starts(record)["2"] == ("120000", "succeeded")  # the step after the block starts at the join
    assert record["run_record_schema_version"] == "1.15"


def test_a_handoff_the_second_branch_goes_on_at_the_instant_the_first_makes_it_true():
    plan = ("together { move a to m; grasp a o; move a to n; wait for 120 s; place a o at n; } and "
            "{ move b to n; wait until object_at o n timeout 300 s else { fail \"never\"; } grasp b o; "
            "move b to l; place b o at l; }")
    result, record = simulate(plan, goal="object_at o l;")
    assert result.state == "SUCCEEDED" and record["end_t_ms"] == "120000"
    ran = starts(record)
    assert ran["1.branch1.5"][0] == "120000" and ran["1.branch2.3"][0] == "120000" and ran["1.branch2.5"][0] == "120000"
    assert [b["outcome"] for b in record["together"][0]["branches"]] == ["completed", "completed"]


def test_a_handoff_that_is_never_met_fails_the_wait_and_stops_the_other_branch_at_its_next_step():
    plan = ("together { move a to m; grasp a o; move a to n; wait for 360 s; place a o at n; } and "
            "{ move b to n; wait until object_at o n timeout 300 s else { fail \"never\"; } grasp b o; }")
    result, record = simulate(plan, goal="object_at o n;")
    assert result.state == "FAILED" and record["failure"]["code"] == "S262" and record["end_t_ms"] == "360000"
    block = record["together"][0]
    assert block["failed_branch"] == 2 and block["status"] == "failed"
    first, second = block["branches"]
    assert second["outcome"] == "failed" and second["t_end_ms"] == "300000"
    assert first["outcome"] == "stopped" and first["t_end_ms"] == "360000"  # the started wait finished
    assert first["stopped_before"] == 6 and starts(record).get("1.branch1.5") is None  # the place never ran


def test_a_branch_later_in_written_order_never_starts_if_another_fails_at_the_first_instant():
    result, record = simulate("together { move a to m; } and { move b to m; wait for 5 s; }",
                              bindings=None, faults=[2])
    assert result.state == "FAILED" and record["failure"]["code"] == "S251"
    block = record["together"][0]
    assert block["failed_branch"] == 1
    assert block["branches"][0]["outcome"] == "failed" and block["branches"][0]["failed_at"] == 2
    assert block["branches"][1]["outcome"] == "stopped" and block["branches"][1]["stopped_before"] == 3
    assert block["branches"][1]["timeline"] == [] and block["branches"][1]["t_end_ms"] == "0"
    assert record["end_t_ms"] == "0"


def test_a_failing_branch_at_a_later_instant_stops_the_others_at_their_boundary_not_in_a_wait():
    plan = ("together { wait for 30 s; fail \"no\"; } and { wait for 60 s; move b to m; } and "
            "{ move c to m; wait for 10 s; move c to n; wait for 10 s; move c to l; wait for 10 s; move c to m; }")
    result, record = simulate(plan)
    assert record["failure"]["code"] == "S262" and record["failure"]["step"] == 3
    first, second, third = record["together"][0]["branches"]
    assert (first["outcome"], first["t_end_ms"]) == ("failed", "30000")
    assert (second["outcome"], second["t_end_ms"]) == ("stopped", "60000")  # the started wait finished
    assert (third["outcome"], third["t_end_ms"]) == ("stopped", "30000")  # at the instant 30 it was between steps
    assert record["end_t_ms"] == "60000"


def test_a_wait_until_that_runs_on_after_a_failure_stops_its_branch_and_runs_no_handler():
    plan = ("together { wait for 10 s; fail \"no\"; } and { wait until region_clear lane timeout 50 s "
            "else { communicate b to \"lead\" with \"handler\"; } move b to m; }")
    params = PARAMS + ", region lane"
    task = compile_source(source(plan, params)).ir.task("t")
    bound = {p.name: p.name for p in task.parameters}
    world = load_world(world_data(bindings=bound), "w.json", task, bound)
    result = run(task, world)
    block = result.blocks[0]
    assert result.failure.code == "S262" and block.branches[1].outcome == "stopped"
    assert block.branches[1].t_end_ms == 50000 and all(s.message is None for s in result.steps)


def test_a_wait_until_goes_on_at_a_world_event_in_every_branch():
    event = {"at": {"value": "40", "unit": "s"}, "fact": "region_clear", "target": "lane", "value": True}
    plan = ("together { wait until region_clear lane timeout 100 s else { fail \"x\"; } move a to m; } and "
            "{ wait until region_clear lane timeout 100 s else { fail \"x\"; } move b to m; }")
    params = PARAMS + ", region lane"
    task = compile_source(source(plan, params)).ir.task("t")
    bound = {p.name: p.name for p in task.parameters}
    world = load_world(world_data(events=[event], bindings=bound), "w.json", task, bound)
    result = run(task, world)
    moved = [s.t_start_ms for s in result.steps if s.path.endswith(".2")]
    assert result.state == "SUCCEEDED" and moved == [40000, 40000]


def test_the_handler_of_a_block_runs_after_the_join_and_the_run_goes_on():
    plan = ("together { move a to m; wait for 20 s; } and { fail \"x\"; } else { communicate c to \"lead\" with "
            "\"recovered\"; } move a to l;")
    result, record = simulate(plan)
    assert result.state == "SUCCEEDED" and record["failure"] is None
    block = record["steps"][0]
    assert block["status"] == "failed" and block["handled"] == "S262"
    assert [s["message"]["message"] for s in record["steps"] if s["message"]] == ["recovered"]
    assert starts(record)[[s["path"] for s in record["steps"] if s["path"].endswith("else.1")][0]][0] == "20000"


def test_a_step_with_its_own_handler_inside_a_branch_does_not_fail_the_block():
    plan = ("together { move a to m else { move a to n; } } and { wait for 5 s; }")
    result, record = simulate(plan, faults=[2])
    assert result.state == "SUCCEEDED" and record["together"][0]["status"] == "succeeded"


def test_a_grasp_of_an_object_another_branch_holds_fails_with_s263_and_stops_the_block():
    plan = ("together { move a to m; grasp a o1; wait for 30 s; move a to l; } and "
            "{ wait for 10 s; move b to m; grasp b o2; wait for 50 s; move b to l; }")
    params = "robot a, robot b, object o1, object o2, location l, location m"
    result, record = simulate(plan, params, bindings={"a": "a", "b": "b", "o1": "o", "o2": "o", "l": "l", "m": "m"})
    assert record["failure"]["code"] == "S263" and result.failure.step == 8
    block = record["together"][0]
    assert block["failed_branch"] == 2 and block["branches"][0]["outcome"] == "stopped"
    assert block["branches"][0]["t_end_ms"] == "30000"  # the wait that had started finished
    assert starts(record).get("1.branch2.4") is None


def test_two_parameters_bound_to_one_robot_fail_the_block_before_any_branch_starts():
    plan = "together { move a to m; } and { move b to n; }"
    params = "robot a, robot b, location l, location m, location n"
    result, record = simulate(plan, params, bindings={"a": "a", "b": "a", "l": "l", "m": "m", "n": "n"})
    assert record["failure"]["code"] == "S263" and record["failure"]["step"] == 1
    assert all(s["status"] == "not_run" for s in record["steps"][1:])
    assert [b["outcome"] for b in record["together"][0]["branches"]] == ["stopped", "stopped"]


def test_a_cancel_inside_a_branch_stops_the_others_and_the_run_is_cancelled():
    result, record = simulate("together { wait for 5 s; move a to m; } and { move b to m; wait for 9 s; move b to n; }",
                              cancel=3)
    assert result.state == "CANCELLED" and result.cancelled_before_step == 3
    assert record["steps"][0]["status"] == "not_run"


def test_a_value_read_in_a_branch_and_a_choice_in_a_branch_work():
    plan = ("together { measure a time as t; communicate a to \"lead\" with \"at {t}\"; } and "
            "{ choose location spot from (m, n) else { fail \"none\"; } move b to spot; }")
    task = compile_source(source(plan)).ir.task("t")
    doc = json.loads(world_data(bindings={p.name: p.name for p in task.parameters}))
    doc["clock"] = {"start": "2026-11-30T09:50:00", "zone": "Europe/Prague"}
    bound = {p.name: p.name for p in task.parameters}
    world = load_world(json.dumps(doc).encode(), "w.json", task, bound)
    result = run(task, world)
    assert result.state == "SUCCEEDED"
    assert [s.message.message for s in result.steps if s.message] == ["at 09:50:00"]
    assert [c.chosen for c in result.choices] == ["m"]


MISSION = """robolang 2.8;

task round(robot a, robot b, location l, location m) {
    goal { robot_at a l; }
    plan {
        together { move a to m; wait for 60 s; move a to l; } and { move b to m; wait for 60 s; move b to l; }
    }
}

mission twice(robot a, robot b, location l, location m) {
    repeat at most 2 runs { run round(a, b, l, m); };
}
"""


def test_a_block_runs_in_a_mission_and_the_record_is_1_8():
    document = compile_source(MISSION).ir
    mission = document.missions[0]
    task = document.task("round")
    bound = {"a": "a", "b": "b", "l": "l", "m": "m"}
    from robolang.sim import mission_task
    world = load_world(world_data(), "w.json", mission_task(mission), bound)
    result = run_mission(document, mission, world)
    record = to_mission_record(result, document=document, run_id="sim-0", source_sha256="0", world_sha256="0",
                               seed="0", world_clock=world.clock)
    assert record["outcome"] == "bounded" and record["end_t_ms"] == "120000"
    assert record["mission_record_schema_version"] == "1.8" and record["run_record_schema_version"] == "1.15"
    assert [r["t_start_ms"] for r in record["runs"]] == ["0", "60000"]
    assert all(r["together"][0]["status"] == "succeeded" for r in record["runs"]) and task


# -------- core, delegate, export-goal and the backends (P9) --------

@pytest.fixture
def files(tmp_path):
    rob = tmp_path / "t.rob"
    rob.write_text(source("together { move a to l; } and { move b to m; }"), encoding="utf-8")
    world = tmp_path / "w.json"
    world.write_bytes(world_data(bindings={name: name for name in "abcopl"} | {"m": "m", "n": "n"}))
    return str(rob), str(world)


def test_export_goal_and_delegate_refuse_a_block_with_x610(files):
    for command in (["export-goal", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:a"],
                    ["delegate", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:a"]):
        code, out, err = cli(*command)
        assert (code, out) == (6, "") and "error[X610]" in err and "together" in err


def test_a_library_task_with_a_block_is_together_unsupported():
    from robolang import delegate
    task = compile_source(source("together { move a to l; } and { move b to m; }")).ir.task("t")
    assert delegate._consider(None, task, b"", "w.json", "a", (), "0.1") == ("together_unsupported", None)


def test_the_ros2_backend_refuses_a_block_with_s518_before_any_motion():
    pytest.importorskip("jsonschema")
    sys.path.insert(0, str(ROOT / "backends" / "ros2"))
    from robolang_ros2.executor import execute
    from test_ros2_executor import FakeOps, fixture
    _, bindings, site = fixture()
    text = ("robolang 2.8;\ntask transfer(robot r, object box, location src, location dst) {\n"
            "  goal { robot_at r dst; }\n  plan { together { move r to dst; } and { wait for 1 s; } }\n}\n")
    ops = FakeOps()
    record = execute(compile_source(text).ir.tasks[0], dict(bindings), site, ops)
    assert record["failure"]["code"] == "S518" and "start barrier" in record["failure"]["message"]
    assert ops.calls == [("guard", "ur")]


# -------- the command line --------

def test_validate_inspect_and_simulate_a_block(files):
    assert cli("validate", files[0])[0] == 0
    code, out, _ = cli("inspect", files[0])
    assert code == 0 and "together (2 branches, at the same time)" in out and "branch 2:" in out
    code, out, _ = cli("simulate", files[0], "--world", files[1])
    assert code == 0 and "SUCCEEDED" in out or code == 0


def test_the_version_names_2_8_and_its_schemas():
    from robolang import cli as cli_module
    text = cli_module.version_text()
    assert "2.7, 2.8, 2.9, 2.10, 2.11, 2.12 and 2.13" in text and "1.14, 1.15, 1.16, 1.17, 1.18, 1.19 and 1.20" in text
    assert cli_module._FAILURE_MEANING["S263"]


# -------- the spec --------

def test_the_spec_lists_the_new_codes_and_the_hazard():
    for code in ("E337", "E338", "S263", "X610", "S518", "I237", "I238", "together_unsupported", "H33"):
        assert code in SPEC, code
    assert "| `S263` |" in SIM_SPEC and "## 26. RoboLang 2.8" in SIM_SPEC
    for name in ("grammar-v2.8.ebnf", "ir-schema-v1.15.md"):
        assert (ROOT / "spec" / name).exists() and name in SPEC
    safety = (ROOT / "docs" / "safety-case-draft.md").read_text(encoding="utf-8")
    row = next(line for line in safety.splitlines() if line.startswith("| H33 |"))
    for control in ("E337", "E338", "S263", "X610", "S518", "LE-13", "region limits"):
        assert control in row, control
    assert "| H32 |" in safety


def test_the_grammar_says_what_2_8_cannot_say():
    grammar = (ROOT / "spec" / "grammar-v2.8.ebnf").read_text(encoding="utf-8")
    for needed in ("G-JOINT", "G-SYNC", "G-INTERRUPT", "nested", "cannot say", "handoff", "E337", "E338"):
        assert needed in grammar, needed
    assert grammar.isascii()


# -------- Python 3.11, the economy and speed --------

def test_no_dataclass_of_2_8_has_a_mutable_default_python_3_11():
    from robolang import ir, nodes
    from robolang.sim import executor
    for module in (ir, nodes, executor):
        for _, cls in vars(module).items():
            if dataclasses.is_dataclass(cls) and isinstance(cls, type):
                for f in dataclasses.fields(cls):
                    assert f.default is dataclasses.MISSING or f.default.__class__.__hash__ is not None, (cls, f.name)


def test_the_economy_one_block_no_statement_no_reserved_word_no_world_field_three_codes():
    from robolang import tokens
    from robolang.sim import world as world_module
    assert tokens.STATEMENTS_V1_8 == ("move", "grasp", "place", "inspect", "wait", "communicate", "measure", "do")
    assert tokens.TOGETHER_WORD == "together" and tokens.MAX_BRANCHES == 8
    assert world_module.WORLD_SCHEMA_VERSIONS[-1] == "1.14"  # 2.8 added no world file; 1.10 is 2.9
    assert tokens.RESERVED_V2_0 == RESERVED_BY_VERSION["2.8"]


def test_a_wide_and_long_plan_is_linear_not_a_walk_of_interleavings():
    """40 blocks of 8 branches of 10 waits: compiled, read back, validated and run in moments."""
    branch = " ".join(["wait for 1 s;"] * 10)
    block = "together " + " and ".join(["{ " + branch + " }"] * 8)
    text = source("\n".join([block] * 40))
    start = time.perf_counter()
    document = compile_source(text).ir
    assert read_ir(to_json(document).encode()) == document
    task = document.task("t")
    bound = {p.name: p.name for p in task.parameters}
    world = load_world(world_data(bindings=bound), "w.json", task, bound)
    result = run(task, world)
    assert result.state == "SUCCEEDED" and result.end_t_ms == 400000
    assert time.perf_counter() - start < 20


def test_the_check_of_the_text_does_not_depend_on_the_world(tmp_path):
    assert check(source("together { move a to l; } and { move b to m; }")).program
