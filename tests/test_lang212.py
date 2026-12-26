"""
RoboLang 2.12: charge forecasts (spec/robolang-v2.12.md, decision 0058 P1-P13, open points 1-4, set 21 clarifications).

Front end, Task IR 1.19 and the reader, world file 1.13, the simulation (spec/simulation-v1.0.md section 30), the
run and mission records 1.19 and 1.12, the refusals of `delegate`, `export-goal` and the backends, and the economy
of the language. No test here needs a model or a network. The independent model of the set 21 paths is
tests/forecast_model.py (tests/test_bench_forecast.py compares the two).

To regenerate the IR snapshots after an intended change:

    ROBOLANG_UPDATE_SNAPSHOTS=1 python -m pytest tests/test_lang212.py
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
from robolang.ir import compile_source, to_json, uses_forecast
from robolang.ir_reader import IRError, read_ir
from robolang.sim import WorldError, load_world, mission_task, run, run_mission, to_record
from robolang.tokens import FORECAST_KINDS, RESERVED_BY_VERSION, VIA_WORD, since

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = ROOT / "tests" / "fixtures" / "v2.12"
SNAPSHOTS = ROOT / "tests" / "snapshots" / "ir-v2.12"
UPDATE = os.environ.get("ROBOLANG_UPDATE_SNAPSHOTS") == "1"
SPEC = (ROOT / "spec" / "robolang-v2.12.md").read_text(encoding="utf-8")
SIM_SPEC = (ROOT / "spec" / "simulation-v1.0.md").read_text(encoding="utf-8")

# -------- helpers --------

BIND = {"r": "r", "g": "g", "a": "a", "b": "b"}
ROUND = {"from": "g", "to": "g", "via": ["a", "b"], "value": "40", "unit": "%", "uncertainty": "2"}


def world_data(version="1.13", forecast=None, charge=64, q_forecast=None, events=()) -> bytes:
    """Robots `r` (charge `charge`, forecast `forecast`) and `q` (no forecast) at g; places g, a, b; channel `lead`."""
    r = {"ready": True, "location": "g", "gripper": True}
    if charge is not None:
        r["charge"] = {"value": str(charge), "unit": "%", "uncertainty": "1"}
    if forecast is not None:
        r["forecast"] = forecast
    q = {"ready": True, "location": "g", "gripper": True, "charge": {"value": "80", "unit": "%", "uncertainty": "1"}}
    if q_forecast is not None:
        q["forecast"] = q_forecast
    doc = {"world_schema": "robolang.sim.world", "world_schema_version": version,
           "locations": ["g", "a", "b"], "robots": {"r": r, "q": q}, "objects": {},
           "channels": {"lead": {"from": ["rl:agent:lead"]}}, "tasks": {}}
    if events:
        doc["charge_events"] = list(events)
    return json.dumps(doc).encode()


def table(*entries, left=None) -> dict:
    found = {"charge_needed": list(entries)}
    if left is not None:
        found["runtime_left"] = {"value": str(left), "unit": "min", "uncertainty": "5"}
    return found


def program(plan: str, version: str = "2.12", goal: str = "goal { robot_at r g; }") -> str:
    return (f"robolang {version};\n\ntask t(robot r, robot q, location g, location a, location b) {{\n"
            f"    {goal}\n    plan {{ {plan} }}\n}}\n")


ROUND_PLAN = ("measure r charge as now; measure r charge_needed to g via a, b as need; "
              'if now >= need { move r to a; move r to b; move r to g; } '
              'else { communicate r to "lead" with "no"; }')


def simulate(text: str, **world):
    document = compile_source(text)
    task = document.ir.tasks[0]
    wd = load_world(world_data(**world), "w.json", task, {**BIND, "q": "q"})
    return run(task, wd), task, wd


def sent(result) -> list:
    """What the run sent, in order: the words of a message, or the value as the world reports it."""
    return [m.message if m.message is not None else f"{m.value.value} {m.value.unit}"
            for m in (st.message for st in result.steps if st.status == "succeeded") if m is not None]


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


# -------- fixtures and snapshots --------

HEADER = re.compile(
    r"\A// RoboLang v2\.12 fixture: (?P<set>valid|invalid)\n"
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
        "robolang.task-ir", "1.19", "2.12")
    assert read_ir(actual.encode()) == compile_source(path.read_text(encoding="utf-8")).ir


@pytest.mark.parametrize("path", INVALID, ids=lambda p: p.stem)
def test_invalid_fixture_is_rejected_with_the_stated_code_and_line_and_makes_no_ir(path):
    stated = header(path)
    assert path.name.startswith(stated["code"].lower()) and stated["code"][1] == STAGE_DIGIT[stated["stage"]]
    with pytest.raises(RoboLangError) as caught:
        compile_source(path.read_text(encoding="utf-8"), str(path))
    assert (caught.value.code, str(caught.value.line)) == (stated["code"], stated["line"])


def test_fixture_sets_are_counted():
    assert len(VALID) == 5 and len(INVALID) == 6
    assert len(list(SNAPSHOTS.glob("*.json"))) == 5


# -------- the language: position, not reserved, older files, the shapes --------

def test_the_three_words_are_no_new_words_and_older_files_keep_their_errors():
    assert since("2.12") == ("2.12", "2.13")
    assert RESERVED_BY_VERSION["2.12"] == RESERVED_BY_VERSION["2.11"]
    assert FORECAST_KINDS == ("charge_needed", "runtime_left") and VIA_WORD == "via"
    assert not {"charge_needed", "runtime_left", "via"} & set(RESERVED_BY_VERSION["2.12"])
    for version in ("2.4", "2.10", "2.11"):
        assert code_of(program("measure r charge_needed to g as n;", version=version)) == "E217"
        assert code_of(program("measure r runtime_left as n;", version=version)) == "E217"


def test_the_shapes_a_forecast_may_take():
    ok = ("measure r charge_needed to g as n;", "measure r charge_needed to g via a as n;",
          "measure r charge_needed to g via a, b as n;", "measure r runtime_left as n;",
          "measure q charge_needed to g via a as n else { fail \"x\"; }",
          "measure r runtime_left as n else { move r to a; }")
    for plan in ok:
        assert uses_forecast(compile_source(program(plan)).ir.tasks[0]), plan
    assert not uses_forecast(compile_source(program("move r to a;")).ir.tasks[0])
    for plan, code in (("measure r charge_needed as n;", "E201"), ("measure r charge_needed to g via as n;", "E212"),
                       ("measure r runtime_left to g as n;", "E201"), ("measure r runtime_left of a as n;", "E201"),
                       ("measure r charge_needed to g using s as n;", "E201"),
                       ("measure r charge_needed to q as n;", "E304"),
                       ("measure r charge_needed to g via q as n;", "E304"),
                       ("measure g charge_needed to g as n;", "E304"), ("measure r runtime_left as r;", "E318"),
                       ("measure r charge as n; measure r runtime_left as n;", "E318")):
        assert code_of(program(plan)) == code, plan


def test_a_forecast_is_a_charge_and_a_time_so_it_compares_and_adds_as_those_do():
    assert uses_forecast(compile_source(program(ROUND_PLAN)).ir.tasks[0])
    assert compile_source(program("measure r charge as c; measure r charge_needed to g as n; let s = c - n; "
                                  "if s >= 10 % { move r to g; } else { fail \"x\"; }")).ir
    assert compile_source(program('measure r runtime_left as t; if t >= 30 min { move r to g; } '
                                  'else { fail "x"; }')).ir
    assert compile_source(program('measure r runtime_left as t; communicate r to "lead" with t;')).ir
    assert code_of(program("measure r charge_needed to g as n; if n == 5 % { move r to g; }")) == "E320"
    assert code_of(program("measure r charge_needed to g as n; if n >= 30 min { move r to g; }")) == "E319"
    assert code_of(program("measure r runtime_left as t; if t >= 5 % { move r to g; }")) == "E319"
    assert code_of(program("measure r charge_needed to g as n; if n >= 5 { move r to g; }")) == "E206"


def test_there_is_no_live_form_a_forecast_is_never_watched():
    for condition in ("charge_needed r < 5 %", "runtime_left r < 5 min"):
        assert code_of(program(f'wait until {condition} timeout 5 s else {{ fail "x"; }}')) == "E204"
    text = ('robolang 2.12;\n\ntask t(robot r, location g) {\n    goal { robot_at r g; }\n'
            '    interrupt when charge_needed r < 5 % { fail "x"; }\n    plan { move r to g; }\n}\n')
    assert code_of(text) == "E204"


# -------- Task IR 1.19 and the reader --------

def test_the_ir_has_the_step_and_the_reader_checks_it():
    document = json.loads(to_json(compile_source(program(ROUND_PLAN)).ir))
    assert (document["ir_schema_version"], document["language_version"]) == ("1.19", "2.12")
    step = document["tasks"][0]["steps"][1]
    assert step == {"kind": "read_forecast", "robot": "r", "reading": "charge_needed", "to": "g",
                    "via": ["a", "b"], "binding": "need"}
    assert list(step) == ["kind", "robot", "reading", "to", "via", "binding"]
    minutes = json.loads(to_json(compile_source(program("measure r runtime_left as t;")).ir))["tasks"][0]["steps"][0]
    assert minutes == {"kind": "read_forecast", "robot": "r", "reading": "runtime_left", "binding": "t"}
    direct = compile_source(program("measure r charge_needed to g as n;")).ir
    assert json.loads(to_json(direct))["tasks"][0]["steps"][0]["via"] == []
    assert read_ir(to_json(compile_source(program(ROUND_PLAN)).ir).encode()) == compile_source(program(ROUND_PLAN)).ir
    older = json.loads(to_json(compile_source(program("move r to a;", version="2.11")).ir))
    assert (older["ir_schema_version"], older["language_version"]) == ("1.18", "2.11")


@pytest.mark.parametrize("edit,code", [
    (lambda s: s.update(reading="drain"), "I125"),
    (lambda s: s.pop("to"), "I111"),
    (lambda s: s.pop("via"), "I111"),
    (lambda s: s.update(to=3), "I110"),
    (lambda s: s.update(via=["a", 4]), "I110"),
    (lambda s: s.update(to="nowhere"), "I203"),
    (lambda s: s.update(via=["q"]), "I204"),
    (lambda s: s.update(robot="g"), "I204"),
])
def test_the_reader_refuses_a_broken_charge_needed(edit, code):
    document = json.loads(to_json(compile_source(program(ROUND_PLAN)).ir))
    edit(document["tasks"][0]["steps"][1])
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(document).encode())
    assert caught.value.code == code, caught.value


def test_the_reader_refuses_a_runtime_left_with_a_route_and_the_step_in_an_older_schema():
    document = json.loads(to_json(compile_source(program("measure r runtime_left as t;")).ir))
    document["tasks"][0]["steps"][0]["to"] = "g"
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(document).encode())
    assert caught.value.code == "I112"
    older = json.loads(to_json(compile_source(program("measure r runtime_left as t;")).ir))
    older.update(ir_schema_version="1.18", language_version="2.11")
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(older).encode())
    assert caught.value.code == "I115"


# -------- the world file 1.13 --------

def test_world_1_13_has_a_forecast_and_older_worlds_do_not():
    task = compile_source(program(ROUND_PLAN)).ir.tasks[0]
    wd = load_world(world_data(forecast=table(ROUND, left=95)), "w.json", task, {**BIND, "q": "q"})
    forecast = dict(wd.robots)["r"].forecast
    assert forecast.route("g", "g", ("a", "b")).value == 40 and forecast.route("g", "g", ("b", "a")) is None
    assert forecast.route("g", "g", ()) is None and forecast.runtime_left.value == 95
    assert dict(wd.robots)["q"].forecast is None
    with pytest.raises(WorldError):
        load_world(world_data(version="1.12", forecast=table(ROUND)), "w.json", task, {**BIND, "q": "q"})
    for bad, code in ((table({**ROUND, "to": "nowhere"}), "E505"), (table({**ROUND, "via": ["a", "nowhere"]}), "E505"),
                      (table(ROUND, ROUND), "E504"), (table({**ROUND, "uncertainty": "-1"}), "E504"),
                      ({"charge_needed": {}}, "E504")):
        with pytest.raises(WorldError) as caught:
            load_world(world_data(forecast=bad), "w.json", task, {**BIND, "q": "q"})
        assert caught.value.code == code, bad


# -------- the simulation: reads, comparisons, what cannot be given --------

def test_the_round_is_driven_when_the_charge_lasts_and_not_when_it_does_not():
    result, _, _ = simulate(program(ROUND_PLAN), forecast=table(ROUND))
    assert end(result) == ("SUCCEEDED", None) and [s.status for s in result.steps][2:5] == ["succeeded"] * 3
    assert dict(result.final_world.robots)["r"].location == "g" and not sent(result)
    result, _, _ = simulate(program(ROUND_PLAN), forecast=table({**ROUND, "value": "70"}))
    assert end(result) == ("SUCCEEDED", None) and sent(result) == ["no"]
    # no drain: nothing a step does changes the charge, so the same forecast reads the same again
    second = (ROUND_PLAN.replace(" as now", " as now2").replace("as need", "as need2")
              .replace("now >=", "now2 >=").replace(">= need", ">= need2"))
    again, _, _ = simulate(program(ROUND_PLAN + " " + second), forecast=table(ROUND))
    assert end(again) == ("SUCCEEDED", None) and sent(again) == []


def test_a_comparison_the_intervals_cannot_decide_fails_closed_s261_and_nothing_moves():
    result, _, _ = simulate(program(ROUND_PLAN), forecast=table({**ROUND, "value": "64"}))
    assert end(result) == ("FAILED", "S261") and not sent(result)
    assert dict(result.final_world.robots)["r"].location == "g"


def test_the_time_left_is_an_elapsed_time_sent_as_the_world_reports_it():
    plan = 'measure r runtime_left as t; communicate r to "lead" with t;'
    result, _, _ = simulate(program(plan), forecast=table(left=95))
    assert end(result) == ("SUCCEEDED", None)
    assert sent(result) == ["95 min"]
    plan = 'measure r runtime_left as t; if t >= 30 min { move r to g; } else { communicate r to "lead" with "short"; }'
    assert end(simulate(program(plan), forecast=table(left=95))[0]) == ("SUCCEEDED", None)
    short, _, _ = simulate(program(plan), forecast=table(left=12))
    assert sent(short) == ["short"]
    assert end(simulate(program(plan), forecast=table(left=31))[0]) == ("FAILED", "S261")  # 31 +- 5 against 30


def test_a_margin_is_two_charges_subtracted():
    plan = ("measure r charge as now; measure r charge_needed to g via a, b as need; let spare = now - need; "
            "if spare >= 10 % { move r to a; } else { communicate r to \"lead\" with \"no\"; }")
    assert sent(simulate(program(plan), forecast=table(ROUND))[0]) == []  # 64 - 40 = 24
    assert sent(simulate(program(plan), forecast=table({**ROUND, "value": "58"}))[0]) == ["no"]


def test_a_robot_with_no_forecast_and_a_route_it_does_not_cover_give_no_reading_s239():
    plan = "measure r charge_needed to g via a, b as need; move r to a;"
    cases = (dict(forecast=None), dict(forecast=table({**ROUND, "via": ["b", "a"]})),
             dict(forecast=table({**ROUND, "from": "a"})), dict(forecast=table(ROUND, left=None)))
    for world in cases[:3]:
        result, _, _ = simulate(program(plan, goal="goal { robot_at r a; }"), **world)
        assert end(result) == ("FAILED", "S012"), world  # refused before anything moves: no handler, no fallback
    handled = "measure r charge_needed to g via a, b as need else { move r to b; } move r to a;"
    for world in cases[:3]:
        result, _, _ = simulate(program(handled, goal="goal { robot_at r a; }"), **world)
        assert end(result) == ("SUCCEEDED", None)
    # a move at the top of the plan: no place the robot may be at has an entry, so it is refused before the run (S012)
    plan = "move r to a; measure r charge_needed to g via a, b as need; move r to g;"
    assert end(simulate(program(plan), forecast=table(ROUND))[0]) == ("FAILED", "S012")
    # a move in a branch may or may not happen: the read is not refused, and where r is at the read the table is silent
    plan = "if robot_at r g { move r to a; } measure r charge_needed to g via a, b as need; move r to g;"
    result, _, _ = simulate(program(plan), forecast=table(ROUND))
    assert end(result) == ("FAILED", "S239") and dict(result.final_world.robots)["r"].location == "a"
    plan = "measure q runtime_left as t;"
    assert end(simulate(program(plan), forecast=table(left=5))[0]) == ("FAILED", "S012")
    plan = 'measure r runtime_left as t; communicate r to "lead" with t;'
    assert end(simulate(program(plan), forecast=table(ROUND))[0]) == ("FAILED", "S012")  # no runtime_left


def test_a_world_older_than_1_13_gives_no_forecast_whatever_the_program():
    plan = "measure r runtime_left as t;"
    task = compile_source(program(plan)).ir.tasks[0]
    wd = load_world(world_data(version="1.12"), "w.json", task, {**BIND, "q": "q"})
    assert end(run(task, wd)) == ("FAILED", "S012")


def test_a_mission_reads_the_forecast_again_in_every_run():
    text = ('robolang 2.12;\n\ntask round(robot r, location g, location a, location b) {\n    goal { robot_at r g; }\n'
            '    plan { measure r charge as now; measure r charge_needed to g via a, b as need; '
            'if now >= need { move r to a; move r to b; move r to g; } else { fail "no"; } }\n}\n\n'
            'mission m(robot r, location g, location a, location b) {\n    repeat at most 3 runs {\n'
            '        run round(r, g, a, b);\n    };\n}\n')
    document = compile_source(text)
    mission = document.ir.mission("m")
    world = load_world(world_data(forecast=table(ROUND)), "w.json", mission_task(mission), {**BIND})
    result = run_mission(document.ir, mission, world)
    assert len(result.runs) == 3 and all(r.result.state == "SUCCEEDED" for r in result.runs)
    assert json.loads(to_json(document.ir))["ir_schema_version"] == "1.12"


def test_the_records_are_1_19_and_1_12_and_the_older_ones_do_not_change():
    result, task, wd = simulate(program(ROUND_PLAN), forecast=table(ROUND))
    record = to_record(result, task=task, run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.12", world_clock=wd.clock)
    assert record["run_record_schema_version"] == "1.19"
    assert [s["status"] for s in record["steps"]][:2] == ["succeeded", "succeeded"]
    assert record["steps"][1]["result"]["unit"] == "%" if "result" in record["steps"][1] else True
    result, task, wd = simulate(program("move r to a;", version="2.11", goal="goal { robot_at r a; }"))
    record = to_record(result, task=task, run_id="s", source_sha256="0", world_sha256="0", seed="0",
                       language_version="2.11", world_clock=wd.clock)
    assert record["run_record_schema_version"] == "1.18"


# -------- delegate, export-goal, the backends --------

@pytest.fixture
def files(tmp_path):
    rob = tmp_path / "t.rob"
    rob.write_text(program(ROUND_PLAN), encoding="utf-8")
    world = tmp_path / "w.json"
    doc = json.loads(world_data(forecast=table(ROUND)))
    doc["tasks"]["t"] = {"bindings": {**BIND, "q": "q"}}
    world.write_bytes(json.dumps(doc).encode())
    return str(rob), str(world)


def test_export_goal_and_delegate_refuse_forecasts_with_x614(files):
    for command in (["export-goal", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:r"],
                    ["delegate", files[0], "--world", files[1], "--from", "rl:agent:planner", "--to", "rl:robot:r"]):
        code, out, err = cli(*command)
        assert (code, out) == (6, "") and "error[X614]" in err


def test_a_forecast_is_refused_before_an_interrupt_and_a_library_task_is_forecast_unsupported_first_of_all():
    from robolang import delegate
    task = compile_source(program(ROUND_PLAN)).ir.tasks[0]
    assert delegate._consider(None, task, b"", "w.json", "r", (), "0.1") == ("forecast_unsupported", None)
    plain = compile_source(program("move r to a;", goal="goal { robot_at r a; }")).ir.tasks[0]
    assert delegate._consider(None, plain, b"", "w.json", "r", (), "0.1")[0] != "forecast_unsupported"
    both = ('robolang 2.12;\ntask t(robot r, location g) {\n  goal { robot_at r g; }\n'
            '  interrupt when message_received "lead" { fail "stop"; }\n'
            '  plan { measure r runtime_left as t; move r to g; }\n}\n')
    task = compile_source(both).ir.tasks[0]
    assert delegate._consider(None, task, b"", "w.json", "r", (), "0.1") == ("forecast_unsupported", None)


def test_the_ros2_backend_refuses_forecasts_with_s522_before_any_motion():
    pytest.importorskip("jsonschema")
    sys.path.insert(0, str(ROOT / "backends" / "ros2"))
    from robolang_ros2.executor import execute
    from test_ros2_executor import FakeOps, fixture
    _, bindings, site = fixture()
    text = ("robolang 2.12;\ntask transfer(robot r, object o, location dst) {\n  goal { robot_at r dst; }\n"
            '  interrupt when message_received "lead" { fail "stop"; }\n'
            "  plan { measure r runtime_left as t; move r to dst; }\n}\n")
    ops = FakeOps()
    record = execute(compile_source(text).ir.tasks[0], dict(bindings), site, ops)
    assert record["failure"]["code"] == "S522" and ops.calls == [("guard", "ur")]


# -------- the spec and the economy --------

def test_the_version_names_2_12_and_its_schemas():
    from robolang import cli as cli_module
    text = cli_module.version_text()
    assert "2.11, 2.12 and 2.13" in text and "1.18, 1.19 and 1.20" in text
    assert "forecast" in cli_module._FAILURE_MEANING["S239"] and "forecast" in cli_module._FAILURE_MEANING["S012"]


def test_the_spec_lists_the_new_codes_and_the_hazard():
    for code in ("S522", "X614", "forecast_unsupported", "H37", "S239", "S012", "S261"):
        assert code in SPEC, code
    assert "## 30. RoboLang 2.12" in SIM_SPEC
    for name in ("grammar-v2.12.ebnf", "ir-schema-v1.19.md"):
        assert (ROOT / "spec" / name).exists() and name in SPEC
    safety = (ROOT / "docs" / "safety-case-draft.md").read_text(encoding="utf-8")
    assert "| H37 |" in safety and "S522" in safety and "X614" in safety and "never a guarantee" in safety


def test_the_economy_two_reads_no_statement_no_reserved_word_one_world_field_two_codes():
    from robolang import tokens
    from robolang.sim import world as world_module
    assert tokens.STATEMENTS_V1_8 == ("move", "grasp", "place", "inspect", "wait", "communicate", "measure", "do")
    assert tokens.RESERVED_V2_0 == RESERVED_BY_VERSION["2.12"]
    assert world_module.WORLD_SCHEMA_VERSIONS[-1] == "1.14" and world_module._FORECASTS == ("1.13", "1.14")
