"""
RoboLang 2.11: interrupts (spec/robolang-v2.11.md, decision 0057 I1-I13, open points 1-4, set 20 clarifications).

Front end, Task IR 1.18 and the reader, the simulation (spec/simulation-v1.0.md section 29), the run and mission records
1.18 and 1.11, the refusals of `delegate`, `export-goal` and the backends, and the economy of the language. No test here
needs a model or a network. The independent model of the set 20 paths is tests/interrupt_model.py
(tests/test_bench_interrupt.py compares the two).

To regenerate the IR snapshots after an intended change:

    ROBOLANG_UPDATE_SNAPSHOTS=1 python -m pytest tests/test_lang211.py
"""

from __future__ import annotations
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
from robolang.ir import uses_interrupt
from robolang.ir_reader import read_ir
from robolang.sim import WorldError, load_world, mission_task, run, run_mission, to_record
from robolang.tokens import MAX_INTERRUPTS, RESERVED_BY_VERSION, since

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = ROOT / "tests" / "fixtures" / "v2.11"
SNAPSHOTS = ROOT / "tests" / "snapshots" / "ir-v2.11"
UPDATE = os.environ.get("ROBOLANG_UPDATE_SNAPSHOTS") == "1"
SPEC = (ROOT / "spec" / "robolang-v2.11.md").read_text(encoding="utf-8")
SIM_SPEC = (ROOT / "spec" / "simulation-v1.0.md").read_text(encoding="utf-8")

# -------- helpers --------

STOP = 'message_received "lead" with "STOP"'
BIND = {"r": "r", "a": "a", "b": "b", "c": "c"}


def seconds(value) -> dict:
    return {"value": str(value), "unit": "s"}


def world_data(version="1.12", move=40, messages=(), charge=None, q_move=100, sensor=None, charge_events=()) -> bytes:
    """Robots `r` and `q` at `a`, three places, a channel `lead`; each robot's `move` takes `move` / `q_move` s."""
    def robot(duration):
        found = {"ready": True, "location": "a", "gripper": True}
        if duration is not None and version == "1.12":
            found["durations"] = {"move": seconds(duration), "grasp": seconds(5)}
        return found
    r = robot(move)
    if charge is not None:
        r["charge"] = {"value": str(charge), "unit": "%", "uncertainty": "1"}
    doc = {"world_schema": "robolang.sim.world", "world_schema_version": version,
           "locations": ["a", "b", "c"], "robots": {"r": r, "q": robot(q_move)},
           "objects": {"p": {"present": True, "location": "a", "class": "part"}},
           "channels": {"lead": {"from": ["rl:agent:lead"]}}, "tasks": {},
           "messages": [{"at": seconds(at), "channel": "lead", "text": text, "from": "rl:agent:lead"}
                        for at, text in messages]}
    if sensor is not None:
        doc["sensors"] = {"s": {"robot": "r", "measures": {}, "available": sensor}}
    if charge_events:
        doc["charge_events"] = list(charge_events)
    return json.dumps(doc).encode()


def patrol(interrupt: str, goal: str = "robot_at r a;", plan: str = "move r to b; move r to c; move r to a;",
           version: str = "2.11", extra: str = "") -> str:
    clause = f"    interrupt when {STOP} {{ {interrupt} }}\n" if interrupt else ""
    return (f"robolang {version};\n\ntask t(robot r, robot q, location a, location b, location c) {{\n"
            f"    goal {{ {goal} }}\n{clause}{extra}    plan {{ {plan} }}\n}}\n")


def simulate(text: str, bindings=None, **world):
    document = compile_source(text)
    task = document.ir.tasks[0]
    wd = load_world(world_data(**world), "w.json", task, {**BIND, "q": "q", **(bindings or {})})
    result = run(task, wd)
    return result, task, wd


def end(result) -> tuple[str, str | None, int]:
    code = None if result.failure is None else result.failure.code
    return result.state, code, int(result.end_t_ms / 1000)


def trail(result) -> list[tuple[int, str, int, int]]:
    """Every attempt, in order: (step number, status, start s, end s)."""
    return [(a.index, a.status, int(a.t_start_ms / 1000), int(a.t_end_ms / 1000)) for a in result.attempts]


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
    r"\A// RoboLang v2\.11 fixture: (?P<set>valid|invalid)\n"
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
        "robolang.task-ir", "1.18", "2.11")
    assert read_ir(actual.encode()) == compile_source(path.read_text(encoding="utf-8")).ir


@pytest.mark.parametrize("path", INVALID, ids=lambda p: p.stem)
def test_invalid_fixture_is_rejected_with_the_stated_code_and_line_and_makes_no_ir(path):
    stated = header(path)
    assert path.name.startswith(stated["code"].lower()) and stated["code"][1] == STAGE_DIGIT[stated["stage"]]
    with pytest.raises(RoboLangError) as caught:
        compile_source(path.read_text(encoding="utf-8"), str(path))
    assert (caught.value.code, str(caught.value.line)) == (stated["code"], stated["line"])


def test_fixture_sets_are_counted():
    assert len(VALID) == 6 and len(INVALID) == 6
    assert len(list(SNAPSHOTS.glob("*.json"))) == 6


# -------- the language: position, not reserved, older files, the limits --------

def test_interrupt_and_resume_are_no_new_words_and_older_files_keep_their_errors():
    assert since("2.11") == ("2.11", "2.12", "2.13")
    assert RESERVED_BY_VERSION["2.11"] == RESERVED_BY_VERSION["2.10"]
    assert "interrupt" not in RESERVED_BY_VERSION["2.11"] and "resume" not in RESERVED_BY_VERSION["2.11"]
    for version in ("1.3", "2.4", "2.10"):
        assert code_of(patrol('fail "x";', version=version)) == "E201"
    legal = ("robolang 2.11;\ntask t(robot r, location interrupt, location resume) {\n"
             "    goal { robot_at r interrupt; }\n    plan { move r to resume; move r to interrupt; }\n}\n")
    assert compile_source(legal).ir.language_version == "2.11"


def test_an_interrupt_has_at_most_four_and_stands_after_the_goal_and_before_the_plan():
    assert MAX_INTERRUPTS == 4
    four = "".join(f'    interrupt when {STOP} {{ fail "{n}"; }}\n' for n in "abcd")
    assert len(compile_source(patrol("", extra=four)).ir.tasks[0].interrupts) == 4
    assert code_of(patrol("", extra=four + f'    interrupt when {STOP} {{ fail "e"; }}\n')) == "E340"
    after = patrol("").replace("}\n}\n", f'}}\n    interrupt when {STOP} {{ fail "x"; }}\n}}\n')
    assert code_of(after) == "E208"


def test_resume_is_only_the_last_step_of_an_interrupt():
    assert code_of(patrol("move r to a;", plan="move r to b; resume;")) == "E340"
    assert code_of(patrol("resume; move r to a;")) == "E340"
    assert code_of(patrol('if robot_at r a { resume; } else { fail "x"; }')) == "E340"
    assert compile_source(patrol("wait for 1 s; resume;")).ir.tasks[0].interrupts[0].steps[-1].KIND == "resume"


def test_the_condition_is_what_a_wait_can_wait_on_and_binds_no_name():
    ok = ('person_distance r using s < 2 m', 'robot_charge r < 20 %', 'message_received "lead"',
          'robot_at r a', 'clock_time >= 8:00')
    for condition in ok[:3]:
        text = patrol("fail \"x\";").replace(STOP, condition).replace("robot r,", "robot r, sensor s,")
        assert uses_interrupt(compile_source(text).ir.tasks[0])
    assert code_of(patrol("fail \"x\";").replace(STOP, 'message_received "lead" as m')) == "E335"


def test_an_interrupts_steps_are_checked_like_a_handlers():
    assert code_of(patrol("move r to nowhere;")) == "E303"
    assert code_of(patrol('wait until robot_at r a timeout 5 s;')) == "E316"


# -------- Task IR 1.18 and the reader --------

def test_the_ir_has_the_interrupts_and_the_reader_checks_them():
    document = json.loads(to_json(compile_source(patrol("wait for 1 s; resume;")).ir))
    assert (document["ir_schema_version"], document["language_version"]) == ("1.18", "2.11")
    interrupts = document["tasks"][0]["interrupts"]
    assert [s["kind"] for s in interrupts[0]["steps"]] == ["wait_for", "resume"]
    assert "interrupts" not in json.loads(to_json(compile_source(patrol("", version="2.11")).ir))["tasks"][0]
    task = compile_source(patrol("wait for 1 s; resume;")).ir.tasks[0]
    assert uses_interrupt(task) and not uses_interrupt(compile_source(patrol("")).ir.tasks[0])
    for bad, code in ((lambda t: t.pop("interrupts"), None), (lambda t: t.update(interrupts=[]), "I240"),
                      (lambda t: t.update(interrupts=t["interrupts"] * 5), "I240"),
                      (lambda t: t["interrupts"][0]["steps"].insert(0, {"kind": "resume"}), "I240")):
        broken = json.loads(to_json(compile_source(patrol("wait for 1 s; resume;")).ir))
        bad(broken["tasks"][0])
        if code is None:
            assert read_ir(json.dumps(broken).encode())
            continue
        from robolang.ir_reader import IRError
        with pytest.raises(IRError) as caught:
            read_ir(json.dumps(broken).encode())
        assert caught.value.code == code
    older = json.loads(to_json(compile_source(patrol("fail \"x\";")).ir))
    older.update(ir_schema_version="1.17", language_version="2.10")
    from robolang.ir_reader import IRError
    with pytest.raises(IRError):
        read_ir(json.dumps(older).encode())


# -------- the world file 1.12 --------

def test_world_1_12_has_durations_and_older_worlds_do_not():
    task = compile_source(patrol("")).ir.tasks[0]
    wd = load_world(world_data(), "w.json", task, {**BIND, "q": "q"})
    assert dict(wd.robots)["r"].step_ms("move", "a", "b") == 40000 and dict(wd.robots)["r"].step_ms("grasp") == 5000
    with pytest.raises(WorldError):
        load_world(world_data(version="1.11").replace(b'"gripper": true', b'"durations": {}, "gripper": true', 1),
                   "w.json", task, {**BIND, "q": "q"})
    doc = json.loads(world_data())
    doc["robots"]["r"]["durations"] = {"travel": [{"from": "a", "to": "nowhere", "time": seconds(3)}]}
    with pytest.raises(WorldError) as caught:
        load_world(json.dumps(doc).encode(), "w.json", task, {**BIND, "q": "q"})
    assert caught.value.code == "E505"
    doc["robots"]["r"]["durations"] = {"travel": [{"from": "a", "to": "b", "time": seconds(3)},
                                                 {"from": "a", "to": "b", "time": seconds(4)}]}
    with pytest.raises(WorldError) as caught:
        load_world(json.dumps(doc).encode(), "w.json", task, {**BIND, "q": "q"})
    assert caught.value.code == "E504"


def test_a_travel_time_beats_the_move_time_and_none_means_no_time():
    doc = json.loads(world_data())
    doc["robots"]["r"]["durations"]["travel"] = [{"from": "a", "to": "b", "time": seconds(10)}]
    task = compile_source(patrol("")).ir.tasks[0]
    wd = load_world(json.dumps(doc).encode(), "w.json", task, {**BIND, "q": "q"})
    assert end(run(task, wd)) == ("SUCCEEDED", None, 90)  # 10 + 40 + 40
    doc["robots"]["r"].pop("durations")
    wd = load_world(json.dumps(doc).encode(), "w.json", task, {**BIND, "q": "q"})
    assert end(run(task, wd)) == ("SUCCEEDED", None, 0)


# -------- the simulation: when an interrupt fires, and what it cuts --------

@pytest.mark.parametrize("stop,expected,attempts", [
    (None, ("SUCCEEDED", None, 120), [(1, "succeeded", 0, 40), (2, "succeeded", 40, 80), (3, "succeeded", 80, 120)]),
    (60, ("FAILED", "S262", 60), [(1, "succeeded", 0, 40), (2, "cut", 40, 60), (4, "failed", 60, 60)]),
    (80, ("FAILED", "S262", 80), [(1, "succeeded", 0, 40), (2, "succeeded", 40, 80), (4, "failed", 80, 80)]),
    (0, ("FAILED", "S262", 0), [(4, "failed", 0, 0)]),
    (120, ("SUCCEEDED", None, 120), [(1, "succeeded", 0, 40), (2, "succeeded", 40, 80), (3, "succeeded", 80, 120)]),
    (170, ("SUCCEEDED", None, 120), [(1, "succeeded", 0, 40), (2, "succeeded", 40, 80), (3, "succeeded", 80, 120)]),
])
def test_a_stop_at_each_instant_a_step_occupies_start_to_end_not_including_the_end(stop, expected, attempts):
    messages = [] if stop is None else [(stop, "STOP")]
    result, _, _ = simulate(patrol('fail "stop";'), messages=messages)
    assert end(result) == expected and trail(result) == attempts


def test_a_cut_move_changes_nothing_and_leaves_the_robot_between_places():
    result, task, wd = simulate(patrol('fail "stop";'), messages=[(60, "STOP")])
    assert dict(result.final_world.robots)["r"].location is None
    assert [i.where for i in result.interruptions] == ["inside"] and result.interruptions[0].cut == (2,)
    record = to_record(result, task=task, run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.11", world_clock=wd.clock)
    assert record["run_record_schema_version"] == "1.18"
    assert record["final_world"]["robots"]["r"]["location"] is None
    assert record["interruptions"] == [
        {"interrupt": 1, "t_ms": "60000", "where": "inside", "cut": [2], "ending": "fail"}]
    assert [a["status"] for a in record["attempts"]] == ["succeeded", "cut", "failed"]
    assert [s["status"] for s in record["steps"]][:2] == ["succeeded", "cut"]


def test_an_interrupt_at_the_start_fires_before_any_step_and_only_a_message_from_the_start_counts():
    result, _, _ = simulate(patrol('fail "stop";'), messages=[(0, "STOP")])
    assert result.interruptions[0].where == "start" and end(result) == ("FAILED", "S262", 0)


def test_resume_runs_the_whole_cut_step_again():
    result, _, _ = simulate(patrol("wait for 10 s; resume;"), messages=[(60, "STOP")])
    assert end(result) == ("SUCCEEDED", None, 150)
    assert trail(result) == [(1, "succeeded", 0, 40), (2, "cut", 40, 60), (4, "succeeded", 60, 70),
                             (5, "succeeded", 70, 70), (2, "succeeded", 70, 110), (3, "succeeded", 110, 150)]
    assert result.interruptions[0].ending == "resume"
    # with nothing cut (the edge falls between two steps), resume carries on with the next step
    result, _, _ = simulate(patrol("wait for 10 s; resume;"), messages=[(80, "STOP")])
    assert end(result) == ("SUCCEEDED", None, 130) and result.interruptions[0].where == "between"


def test_an_interrupt_that_reaches_its_end_is_decided_by_the_goal_else_s276():
    result, _, _ = simulate(patrol("move r to a;"), messages=[(60, "STOP")])
    assert end(result) == ("SUCCEEDED", None, 100) and result.interruptions[0].ending == "end"
    result, _, _ = simulate(patrol("wait for 5 s;"), messages=[(60, "STOP")])
    assert end(result) == ("FAILED", "S276", 65)


def test_interrupts_are_masked_while_one_runs_and_the_first_written_wins_at_one_instant():
    two = f'    interrupt when {STOP} {{ fail "second"; }}\n'
    result, _, _ = simulate(patrol('fail "first";', extra=two), messages=[(60, "STOP")])
    assert [i.interrupt for i in result.interruptions] == [1] and result.failure.reason == "first"
    go = '    interrupt when message_received "lead" with "GO" { fail "go"; }\n'
    result, _, _ = simulate(patrol("wait for 30 s; resume;", extra=go), messages=[(60, "STOP"), (70, "GO")])
    assert [i.interrupt for i in result.interruptions] == [1] and end(result) == ("SUCCEEDED", None, 170)


def test_a_cut_stops_every_branch_of_a_together():
    both = "together { move r to b; } and { move q to b; }"
    text = patrol('fail "stop";', goal="robot_at r b; robot_at q b;", plan=both)
    result, _, _ = simulate(text, messages=[(60, "STOP")])
    assert end(result) == ("FAILED", "S262", 60)
    robots = dict(result.final_world.robots)
    assert (robots["r"].location, robots["q"].location) == ("b", None)  # r had finished at 40 s, q was cut
    assert result.interruptions[0].where == "inside" and 3 in result.interruptions[0].cut


def test_a_charge_interrupt_fires_on_the_edge_and_at_once_when_already_true():
    text = patrol('move r to a;').replace(STOP, "robot_charge r < 20 %")
    event = {"at": seconds(50), "robot": "r", "charge": {"value": "15", "unit": "%", "uncertainty": "0"}}
    result, _, _ = simulate(text, charge=80, charge_events=[event])
    assert result.interruptions[0].t_ms == 50000 and result.interruptions[0].where == "inside"
    result, _, _ = simulate(text, charge=10)
    assert result.interruptions[0].where == "start" and end(result)[:2] == ("SUCCEEDED", None)


def test_an_interrupt_on_a_fact_that_can_never_be_known_is_refused_before_the_run():
    channel = patrol('fail "x";').replace('"lead"', '"nowhere"')
    result, _, _ = simulate(channel)
    assert end(result)[:2] == ("FAILED", "S011") and result.attempts == ()
    charge = patrol('fail "x";').replace(STOP, "robot_charge r < 20 %")
    result, _, _ = simulate(charge)  # robot r declares no charge here
    assert end(result)[:2] == ("FAILED", "S012") and result.attempts == ()
    person = patrol('fail "x";').replace(STOP, "person_distance r using s < 2 m")
    person = person.replace("robot r,", "robot r, sensor s,")
    result, _, _ = simulate(person, bindings={"s": "s"}, sensor=False)
    assert end(result)[:2] == ("FAILED", "S232") and result.attempts == ()


def test_the_world_check_names_the_interrupt_that_cannot_fire(tmp_path):
    rob, world = tmp_path / "t.rob", tmp_path / "w.json"
    rob.write_text(patrol('fail "x";').replace('"lead"', '"nowhere"'), encoding="utf-8")
    doc = json.loads(world_data())
    doc["tasks"]["t"] = {"bindings": {**BIND, "q": "q"}}
    world.write_bytes(json.dumps(doc).encode())
    code, _, err = cli("validate", str(rob), "--world", str(world))
    assert code != 0 and "S011" in err and f"{rob}:5" in err


def test_inspect_shows_the_interrupts_and_resume(tmp_path):
    rob = tmp_path / "t.rob"
    rob.write_text(patrol("wait for 1 s; resume;"), encoding="utf-8")
    code, out, _ = cli("inspect", str(rob))
    assert code == 0 and "interrupt 1 when message_received" in out and "resume" in out


# -------- missions: every run re-arms --------

MISSION = """robolang 2.11;

task seat(robot r, location a, location b) {
    goal { robot_at r a; }
    interrupt when message_received "lead" with "STOP" { move r to a; }
    plan { move r to b; move r to a; }
}

mission rounds(robot r, location a, location b) {
    repeat at most 2 runs {
        run seat(r, a, b);
    };
}
"""


def test_a_mission_re_arms_its_interrupts_for_every_run_and_a_message_counts_from_the_start_of_each_run():
    document = compile_source(MISSION).ir
    mission = document.mission("rounds")
    bindings = {"r": "r", "a": "a", "b": "b"}
    wd = load_world(world_data(messages=[(50, "STOP")]), "w.json", mission_task(mission), bindings)
    result = run_mission(document, mission, wd)
    assert len(result.runs) == 2
    first, second = result.runs[0].result, result.runs[1].result
    assert [i.where for i in first.interruptions] == ["inside"] and end(first)[:2] == ("SUCCEEDED", None)
    # the message at 50 s is before the start of the second run: only a message at or after the start counts
    assert second.interruptions == () and end(second)[:2] == ("SUCCEEDED", None)
    assert json.loads(to_json(document))["ir_schema_version"] == "1.11"


# -------- delegate, export-goal, the backends --------

@pytest.fixture
def files(tmp_path):
    rob = tmp_path / "t.rob"
    rob.write_text(patrol('fail "x";'), encoding="utf-8")
    world = tmp_path / "w.json"
    doc = json.loads(world_data())
    doc["tasks"]["t"] = {"bindings": {**BIND, "q": "q"}}
    world.write_bytes(json.dumps(doc).encode())
    return str(rob), str(world)


def test_export_goal_and_delegate_refuse_interrupts_with_x613(files):
    for command in (["export-goal", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:r"],
                    ["delegate", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:r"]):
        code, out, err = cli(*command)
        assert (code, out) == (6, "") and "error[X613]" in err


def test_a_library_task_with_an_interrupt_is_interrupt_unsupported_first_of_all():
    from robolang import delegate
    task = compile_source(patrol('fail "x";')).ir.tasks[0]
    assert delegate._consider(None, task, b"", "w.json", "r", (), "0.1") == ("interrupt_unsupported", None)
    plain = compile_source(patrol("")).ir.tasks[0]
    assert delegate._consider(None, plain, b"", "w.json", "r", (), "0.1")[0] != "interrupt_unsupported"


def test_the_ros2_backend_refuses_interrupts_with_s521_before_any_motion():
    pytest.importorskip("jsonschema")
    sys.path.insert(0, str(ROOT / "backends" / "ros2"))
    from robolang_ros2.executor import execute
    from test_ros2_executor import FakeOps, fixture
    _, bindings, site = fixture()
    text = ("robolang 2.11;\ntask transfer(robot r, object o, location dst) {\n  goal { robot_at r dst; }\n"
            '  interrupt when message_received "lead" { fail "stop"; }\n  plan { move r to dst; }\n}\n')
    ops = FakeOps()
    record = execute(compile_source(text).ir.tasks[0], dict(bindings), site, ops)
    assert record["failure"]["code"] == "S521" and ops.calls == [("guard", "ur")]


# -------- the spec and the economy --------

def test_the_version_names_2_11_and_its_schemas():
    from robolang import cli as cli_module
    text = cli_module.version_text()
    assert "2.10, 2.11, 2.12 and 2.13" in text and "1.17, 1.18, 1.19 and 1.20" in text
    assert cli_module._FAILURE_MEANING["S276"] and "S277" not in cli_module._FAILURE_MEANING  # erratum I11


def test_the_spec_lists_the_new_codes_and_the_hazard():
    for code in ("E340", "I240", "S276", "S521", "X613", "interrupt_unsupported", "H36"):
        assert code in SPEC, code
    assert "## 29. RoboLang 2.11" in SIM_SPEC
    for name in ("grammar-v2.11.ebnf", "ir-schema-v1.18.md"):
        assert (ROOT / "spec" / name).exists() and name in SPEC
    safety = (ROOT / "docs" / "safety-case-draft.md").read_text(encoding="utf-8")
    assert "| H36 |" in safety and "S521" in safety and "X613" in safety


def test_the_economy_one_clause_one_statement_no_reserved_word_one_world_field():
    from robolang import tokens
    from robolang.sim import world as world_module
    assert (tokens.INTERRUPT_WORD, tokens.RESUME_WORD) == ("interrupt", "resume")
    assert tokens.STATEMENTS_V1_8 == ("move", "grasp", "place", "inspect", "wait", "communicate", "measure", "do")
    assert tokens.RESERVED_V2_0 == RESERVED_BY_VERSION["2.11"]
    assert world_module.WORLD_SCHEMA_VERSIONS[-1] == "1.14"
    assert world_module._DURATIONS == ("1.12", "1.13", "1.14")
