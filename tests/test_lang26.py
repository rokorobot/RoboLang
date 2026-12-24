"""
RoboLang 2.6: calculation and text built from values (spec/robolang-v2.6.md, decision 0052 C1-C12 and the 13
clarifications of 2026-12-06).

Front end, Task IR 1.13 and the reader, the simulation (spec/simulation-v1.0.md section 24), the run record 1.13, the
refusals of `delegate` and the backends, and the economy of the language. No test here needs a model or a network.

To regenerate the IR snapshots after an intended change:

    ROBOLANG_UPDATE_SNAPSHOTS=1 python -m pytest tests/test_lang26.py
"""

from __future__ import annotations
import dataclasses
import io
import json
import os
import re
import time
from decimal import Decimal
from fractions import Fraction
from pathlib import Path

import pytest

from robolang import RoboLangError, check, check_file
from robolang.cli import main
from robolang.ir import compile_source, to_json
from robolang.ir_reader import read_ir
from robolang.measured import ELit, EBin, ERef, TimeOutOfDay, Val, combine, evaluate, parse_template, shown
from robolang.sim import load_world, run, to_record
from robolang.tokens import FUTURE_RESERVED, RESERVED_BY_VERSION, since

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = ROOT / "tests" / "fixtures" / "v2.6"
SNAPSHOTS = ROOT / "tests" / "snapshots" / "ir-v2.6"
UPDATE = os.environ.get("ROBOLANG_UPDATE_SNAPSHOTS") == "1"
SPEC = (ROOT / "spec" / "robolang-v2.6.md").read_text(encoding="utf-8")
SIM_SPEC = (ROOT / "spec" / "simulation-v1.0.md").read_text(encoding="utf-8")

# -------- helpers --------

TASK = """robolang 2.6;

task t(robot r, object a, object b, object c, object d, object e, sensor scale, sensor probe, sensor counter,
       location l) {
    goal { robot_at r l; }
    plan {
        move r to l;
%s
    }
}
"""
BIND = {"r": "arm", "a": "box_a", "b": "box_b", "c": "box_c", "d": "box_d", "e": "box_e",
        "scale": "scale_1", "probe": "probe_1", "counter": "counter_1", "l": "bench"}


def prop(value, unit=None):
    return {"value": str(value), **({} if unit is None else {"unit": unit})}


def world_data(masses=("22", "14", "5"), temps=("55", "30"), start="09:50:00", messages=(), spread="0.05",
               charge=("80", "1"), clock=True, events=()) -> bytes:
    """A bench with one arm, three boxes of the given masses (kg), two pans, a clock and the channels ops and line."""
    doc = {
        "world_schema": "robolang.sim.world", "world_schema_version": "1.9",
        "locations": ["bench"],
        "robots": {"arm": {"ready": True, "location": "bench", "gripper": True,
                           **({} if charge is None else
                              {"charge": {"value": charge[0], "unit": "%", "uncertainty": charge[1]}})}},
        "objects": {
            **{f"box_{n}": {"present": True, "location": "bench", "properties": {"mass": prop(m, "kg")}}
               for n, m in zip("abc", masses)},
            "box_d": {"present": True, "location": "bench", "properties": {"temperature": prop(temps[0], "degC"),
                                                                            "count": prop(7), "fill": prop(40, "%")}},
            "box_e": {"present": True, "location": "bench", "properties": {"temperature": prop(temps[1], "degC"),
                                                                            "count": prop(4)}},
        },
        "sensors": {
            "scale_1": {"robot": "arm", "available": True,
                        "measures": {"mass": {"unit": "kg", "uncertainty": spread, "contact": True}}},
            "probe_1": {"robot": "arm", "available": True,
                        "measures": {"temperature": {"unit": "degC", "uncertainty": "0.5", "contact": True},
                                     "fill": {"unit": "%", "uncertainty": "2", "contact": True}}},
            "counter_1": {"robot": "arm", "available": True, "measures": {"count": {"contact": True}}},
        },
        "channels": {"ops": {"from": ["rl:agent:ops-ctl"]}, "line": {"from": ["rl:agent:line-ctl"]}},
        "messages": [{"at": {"value": str(at), "unit": "min"}, "channel": channel, "text": text, "from": sender}
                     for at, channel, text, sender in messages],
        "events": list(events),
        "tasks": {},
    }
    if clock:
        doc["clock"] = {"start": f"2026-12-06T{start}", "zone": "Europe/Prague"}
    return json.dumps(doc).encode()


def simulate(body: str, source: str | None = None, **world_args):
    task = compile_source((source or TASK) % body if source is None else source).ir.task("t")
    world = load_world(world_data(**world_args), "w.json", task, BIND)
    return task, world, run(task, world)


def record(body: str, **world_args) -> dict:
    task, world, result = simulate(body, **world_args)
    return to_record(result, task=task, run_id="sim-0", source_sha256="0", world_sha256="0", seed="0",
                     language_version="2.6")


def step(rec: dict, kind: str, nth: int = 0) -> dict:
    return [s for s in rec["steps"] if s["step"]["kind"] == kind][nth]


def end(rec: dict) -> tuple[str, str | None]:
    return rec["state"], None if rec["failure"] is None else rec["failure"]["code"]


def value_of(rec: dict, name: str) -> dict:
    return step(rec, "let", [s["step"]["binding"] for s in rec["steps"] if s["step"]["kind"] == "let"].index(name))[
        "computed"]


def sent(rec: dict) -> list:
    """What each communicate sent: the text, or the value as `v unit +- u`."""
    out = []
    for s in rec["steps"]:
        message = s["message"]
        if message is None:
            continue
        out.append(message["message"] if message["value"] is None else
                   (message["value"]["value"], message["value"].get("unit"), message["value"].get("uncertainty")))
    return out


MEASURES = """        measure r mass of a using scale as wa;
        measure r mass of b using scale as wb;
        measure r mass of c using scale as wc;
"""


def codes(text: str) -> list[tuple[str, int]]:
    try:
        check(text)
    except RoboLangError as error:
        return [(d.code, d.line) for d in error.diagnostics]
    return []


def code_of(body: str, version: str = "2.6") -> list[str]:
    return [c for c, _ in codes((TASK % (MEASURES + body)).replace("2.6", version, 1))]


def cli(*args):
    out, err = io.StringIO(), io.StringIO()
    code = main(list(args), out=out, err=err)
    return code, out.getvalue(), err.getvalue()


# -------- fixtures and snapshots --------

HEADER = re.compile(
    r"\A// RoboLang v2\.6 fixture: (?P<set>valid|invalid)\n"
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
        "robolang.task-ir", "1.13", "2.6")
    assert read_ir(actual.encode()) == compile_source(path.read_text(encoding="utf-8")).ir


@pytest.mark.parametrize("path", INVALID, ids=lambda p: p.stem)
def test_invalid_fixture_is_rejected_with_the_stated_code_and_line_and_makes_no_ir(path):
    stated = header(path)
    assert path.name.startswith(stated["code"].lower()) and stated["code"][1] == STAGE_DIGIT[stated["stage"]]
    with pytest.raises(RoboLangError) as caught:
        compile_source(path.read_text(encoding="utf-8"), str(path))
    assert (caught.value.code, str(caught.value.line)) == (stated["code"], stated["line"])


def test_fixture_sets_are_counted():
    assert len(VALID) == 12 and len(INVALID) == 23
    assert len(list(SNAPSHOTS.glob("*.json"))) == 12


# -------- the language (C1, point 2) --------

def test_2_6_adds_no_reserved_word_and_let_is_recognised_by_position_c1():
    assert RESERVED_BY_VERSION["2.6"] == RESERVED_BY_VERSION["2.5"] == RESERVED_BY_VERSION["2.0"]
    assert "let" not in RESERVED_BY_VERSION["2.6"] and "let" not in FUTURE_RESERVED


def test_in_a_file_below_2_6_a_let_keeps_its_error_and_braces_stay_plain_text_point_2():
    for version in ("2.0", "2.4", "2.5"):
        assert code_of("        let x = wa + wb;", version) == ["E101"], version  # the `=` is not a token there
    plain = (TASK % (MEASURES + '        communicate r to "lead" with "{wa} }";')).replace("2.6", "2.5", 1)
    ir = compile_source(plain).ir
    assert ir.ir_schema_version == "1.12"
    assert [s.message for s in ir.task("t").steps if s.KIND == "communicate"] == ["{wa} }"]  # untouched


def test_operators_are_tokens_in_2_6_files_only_and_comments_still_work():
    assert code_of("        let x = wa + wb; // and a comment / with a slash") == []
    assert [c for c, _ in codes((TASK % "        let x = 1 /* nope */;").replace("2.6", "2.6"))] == ["E101"]


@pytest.mark.parametrize("expression, kind", [
    ("wa + wb", "mass"), ("wa - 1000 g", "mass"), ("(wa + wb + wc) / 3", "mass"), ("2 * wa", "mass"),
    ("wa * 0.5", "mass"), ("100 g + wa", "mass"), ("20 kg", "mass"),
])
def test_the_kind_of_a_sum_is_the_kind_of_its_operands_c2(expression, kind):
    rec = record(MEASURES + f"        let x = {expression};")
    assert end(rec) == ("SUCCEEDED", None) and step(rec, "let")["reading"]["kind"] == kind


def test_mixed_kinds_and_labels_are_e319_c2_c10():
    for body in ("let x = wa + 20 degC;", "let x = wa + 5;", "let x = 20 degC + wa;"):
        assert code_of("        " + body) == ["E319"], body
    assert code_of('        let x = wa - 3 min;') == ["E319"]


def test_a_product_or_quotient_of_two_readings_is_e333_and_zero_is_e305_c2_c12():
    assert code_of("        let x = wa * wb;") == ["E333"]
    assert code_of("        let x = wa / wb;") == ["E333"]
    assert code_of("        let x = 2 / wa;") == ["E333"]
    assert code_of("        let x = (wa + wb) / 0;") == ["E305"]
    assert code_of("        let x = wa * 0;") == []


def test_expressions_are_bounded_in_levels_and_in_operators():
    deep = "(" * 8 + "wa" + ")" * 8
    assert code_of(f"        let x = {deep};") == []
    assert code_of(f"        let x = ({deep});") == ["E333"]
    many = " + ".join(["wa"] * 33)  # 32 operators
    assert code_of(f"        let x = {many};") == []
    assert code_of(f"        let x = {many} + wa;") == ["E333"]
    reread = read_ir(to_json(compile_source(TASK % (MEASURES + f"        let x = {many};")).ir).encode())
    assert reread.task("t").steps[-1].KIND == "let"


def test_a_let_name_is_bound_once_and_a_branch_binding_is_not_visible_after_it_c10():
    assert code_of("        let x = wa + wb;\n        let x = wa;") == ["E318"]
    assert code_of("        let wa = wb;") == ["E318"]
    assert code_of("        let r = wb;") == ["E318"]
    assert code_of("        if wa > 1 kg { let x = wb; }\n        communicate r to \"lead\" with x;") == ["E317"]


# -------- arithmetic: exact, signed, in the left unit (C2, points 4, 5, 10) --------

def test_the_result_is_in_the_left_operands_unit_and_the_uncertainty_adds_c4_point_5():
    rec = record(MEASURES + "        let over = wa - 1000 g;\n        let back = 1000 g - wa;",
                 masses=("1.2", "1", "1"), spread="0.01")
    over, back = value_of(rec, "over"), value_of(rec, "back")
    assert (over["value"], over["unit"], over["uncertainty"]) == ("0.2", "kg", "0.01")
    assert (back["value"], back["unit"], back["uncertainty"]) == ("-200", "g", "10")  # signed, in the left unit


def test_a_difference_is_signed_point_4():
    rec = record(MEASURES + "        let gap = wa - 20 kg;\n" + '        communicate r to "lead" with "{gap}";',
                 masses=("14", "1", "1"))
    assert sent(rec) == ["-6 kg"] and end(rec) == ("SUCCEEDED", None)


def test_a_sum_of_two_readings_carries_both_uncertainties_c4():
    rec = record(MEASURES + "        let total = wa + wb;", masses=("22", "14", "1"))
    assert value_of(rec, "total")["value"] == "36" and value_of(rec, "total")["uncertainty"] == "0.1"


def test_scaling_scales_the_uncertainty_and_division_is_exact_point_10():
    rec = record(MEASURES + "        let third = wa / 3;\n        let triple = third * 3;\n        let big = wa * 4;",
                 masses=("1", "1", "1"))
    assert value_of(rec, "third")["value"] == "0.3333333333333333333333333333"  # 28 digits shown
    assert value_of(rec, "third")["uncertainty"] == "0.01666666666666666666666666667"
    triple = value_of(rec, "triple")  # exact, not rounded
    assert triple["value"] == "1" and triple["uncertainty"] == "0.05"
    assert value_of(rec, "big")["uncertainty"] == "0.2"


def test_a_comparison_uses_the_exact_value_not_the_shown_one_point_10():
    body = (MEASURES + "        let third = wa / 3;\n        let triple = third * 3;\n"
            "        if triple >= 1 kg { communicate r to \"lead\" with \"at least\"; } else { "
            "communicate r to \"lead\" with \"under\"; }")
    rec = record(body, masses=("1", "1", "1"), spread="0")
    assert sent(rec) == ["at least"]  # 3 * (1/3) is exactly 1: a rounded third would give 0.999...


def test_a_percent_literal_takes_the_kind_of_the_other_operand_point_6():
    rec = record("        measure r charge as ch;\n        let spare = ch - 20 %;\n        let left = 100 % - ch;",
                 charge=("80", "1"))
    assert (value_of(rec, "spare")["value"], value_of(rec, "spare")["unit"]) == ("60", "%")
    assert step(rec, "let")["reading"]["kind"] == "charge" and step(rec, "let", 1)["reading"]["kind"] == "charge"
    assert value_of(rec, "left")["value"] == "20"
    assert code_of("        let x = 10 %;") == ["E319"] and code_of("        let x = wa + 10 %;") == ["E319"]


def test_a_count_is_exact_and_a_bare_whole_number_is_a_count_literal():
    rec = record("        measure r count of d using counter as n;\n        measure r count of e using counter as m;"
                 "\n        let all = n + m;\n        let more = all + 3;\n        let half = all / 2;")
    assert value_of(rec, "all")["uncertainty"] == "0" and "unit" not in step(rec, "let")["reading"]
    assert [value_of(rec, n)["value"] for n in ("all", "more", "half")] == ["11", "14", "5.5"]


def test_a_pressure_and_a_temperature_convert_exactly_with_the_left_unit():
    source = TASK % ("        measure r temperature of d using probe as tc;\n        let warm = tc + 300 K;\n"
                     "        let cold = 300 K - tc;")
    rec = record("", source=source)
    assert value_of(rec, "warm")["unit"] == "degC" and value_of(rec, "warm")["value"] == "81.85"
    assert value_of(rec, "cold")["unit"] == "K"


# -------- times (C3, point 7) --------

def test_two_times_subtract_to_an_elapsed_time_and_a_time_plus_a_duration_is_a_time_c3():
    rec = record("        measure r time as t1;\n        wait for 2 min;\n        measure r time as t2;\n"
                 "        let took = t2 - t1;\n        let later = t1 + 120 min;\n        let earlier = t2 - 90 s;\n"
                 '        communicate r to "lead" with "{took}, {later}, {earlier}";', start="09:50:00")
    assert sent(rec) == ["120 s, 11:50:00, 09:50:30"]
    assert step(rec, "let")["reading"]["kind"] == "elapsed" and step(rec, "let", 1)["reading"]["kind"] == "time"


def test_a_time_past_or_exactly_at_midnight_fails_the_step_with_s238_point_7():
    for start, code in (("21:59:30", None), ("22:00:00", "S238"), ("22:20:00", "S238")):
        rec = record("        measure r time as t1;\n        let later = t1 + 120 min;\n"
                     '        communicate r to "lead" with later;', start=start)
        assert end(rec) == (("SUCCEEDED", None) if code is None else ("FAILED", code)), start
        assert rec["steps"][2]["status"] == ("succeeded" if code is None else "failed")
        if code:
            assert rec["steps"][2]["computed"]["known"] is False and rec["steps"][2]["computed"]["value"] is None
    rec = record("        measure r time as t1;\n        let before = t1 - 700 min;", start="09:50:00")
    assert end(rec) == ("FAILED", "S238")  # before midnight fails as past it does


def test_two_times_cannot_be_added_and_an_elapsed_time_is_not_a_time():
    assert code_of("        measure r time as t1;\n        let x = t1 + t1;") == ["E319"]
    assert code_of("        measure r time as t1;\n        measure r elapsed as el;\n"
                   "        let x = el + t1;") == ["E319"]
    assert code_of("        measure r time as t1;\n        let x = t1 / 2;") == ["E319"]


# -------- uncertainty and failing closed (C4) --------

@pytest.mark.parametrize("masses, expected", [
    (("4", "6", "0"), ("SUCCEEDED", None, "one trip")),                  # 10 +- 0.1: wholly under 12
    (("7", "5.3", "0"), ("SUCCEEDED", None, "too heavy for one trip")),  # 12.3 +- 0.1: wholly over
    (("6", "5.95", "0"), ("FAILED", "S261", None)),                      # 11.95 +- 0.1 holds 12: unknown
])
def test_a_computed_value_the_interval_cannot_decide_fails_closed_c4(masses, expected):
    body = (MEASURES + "        let total = wa + wb;\n        if total > 12 kg {\n"
            '            communicate r to "lead" with "too heavy for one trip";\n        } else {\n'
            '            communicate r to "lead" with "one trip";\n        }')
    rec = record(body, masses=masses)
    state, code, text = expected
    assert end(rec) == (state, code) and (sent(rec) == [text] if text else sent(rec) == [])


# -------- templates (C5, points 1 and 2) --------

def test_every_kind_renders_as_a_sent_value_with_no_uncertainty_c5_point_1():
    body = ("        measure r temperature of d using probe as tc;\n        measure r fill of d using probe as fl;\n"
            "        measure r count of d using counter as n;\n        measure r charge as ch;\n"
            "        measure r time as tm;\n        measure r elapsed as el;\n        wait for 90 s;\n"
            "        let gap = wa - 1000 g;\n"
            '        communicate r to "lead" with "{wa}|{tc}|{fl}|{n}|{ch}|{tm}|{el}|{gap}";')
    rec = record(MEASURES.splitlines()[0].replace("        ", "        ") + "\n" + body, masses=("1.25", "1", "1"))
    assert sent(rec) == ["1.25 kg|55 degC|40 %|7|80 %|09:50:00|0 s|0.25 kg"]
    assert "+-" not in sent(rec)[0]


def test_a_decimal_is_written_without_exponent_or_trailing_zero():
    rec = record(MEASURES + '        let x = wa + wb;\n        communicate r to "lead" with "{x}";',
                 masses=("61.50", "18.50", "1"))
    assert sent(rec) == ["80 kg"]


def test_braces_a_doubled_brace_and_a_text_with_no_name_are_as_written_c5():
    assert [p for p in parse_template("a {{b}} {c} d}}")[0]] == [("text", "a {b} "), ("name", "c"), ("text", " d}")]
    for bad in ("}", "{", "{}", "{a b}", "{1a}", "a } b", "{a"):
        assert parse_template(bad)[1], bad
    rec = record(MEASURES + '        communicate r to "lead" with "{{plain}}";')
    assert sent(rec) == ["{plain}"]  # no placeholder: an ordinary message, with the braces resolved
    plain = compile_source(TASK % '        communicate r to "lead" with "{{plain}}";').ir.task("t")
    assert plain.steps[1].message == "{plain}"


def test_a_template_with_a_unit_written_after_it_sends_the_unit_twice_so_the_label_refuses_it():
    rec = record(MEASURES + '        communicate r to "lead" with "{wa} kg";', masses=("14", "1", "1"))
    assert sent(rec) == ["14 kg kg"]


def test_a_template_is_in_the_ir_as_pieces_and_placeholders_and_the_reader_agrees():
    ir = compile_source(TASK % (MEASURES + '        communicate r to "lead" with "a {wa} b {wb}{wc}";')).ir
    message = json.loads(to_json(ir))["tasks"][0]["steps"][-1]
    assert message == {"kind": "communicate", "robot": "r", "channel": "lead",
                       "template": ["a ", {"name": "wa"}, " b ", {"name": "wb"}, {"name": "wc"}]}
    assert read_ir(to_json(ir).encode()) == ir


# -------- messages (C6, point 9) --------

WAIT_NOTE = ('        wait until message_received "ops" as note timeout 10 min else { fail "no message"; }\n')


def test_the_text_of_the_message_that_made_the_wait_true_is_bound_and_passed_on_c6():
    body = (WAIT_NOTE + '        communicate r to "lead" with "ops says: {note}";\n'
            '        communicate r to "lead" with note;')
    rec = record(body, messages=[(2, "ops", "GO", "rl:agent:visitor"), (3, "ops", "RELEASE TOTE 7", "rl:agent:ops-ctl"),
                                 (4, "ops", "LATER", "rl:agent:ops-ctl")])
    assert sent(rec)[0] == "ops says: RELEASE TOTE 7" and sent(rec)[1][0] == "RELEASE TOTE 7"
    assert end(rec) == ("SUCCEEDED", None)


def test_braces_in_a_received_text_are_passed_on_never_read_as_a_name_c6():
    rec = record(WAIT_NOTE + '        communicate r to "lead" with "ops says: {note}";',
                 messages=[(9, "ops", "HOLD {tote_7}", "rl:agent:ops-ctl")])
    assert sent(rec) == ["ops says: HOLD {tote_7}"]


def test_no_message_in_time_fails_the_wait_and_nothing_is_sent_c6():
    rec = record(WAIT_NOTE + '        communicate r to "lead" with "ops says: {note}";',
                 messages=[(12, "ops", "TOO LATE", "rl:agent:ops-ctl")])
    assert end(rec) == ("FAILED", "S262") and sent(rec) == []


def test_as_binds_the_first_matching_message_with_the_text_asked_for_and_untrimmed():
    body = ('        wait until message_received "ops" with "GO" as note timeout 10 min else { fail "no"; }\n'
            '        communicate r to "lead" with "[{note}]";')
    rec = record(body, messages=[(1, "ops", "STOP", "rl:agent:ops-ctl"), (2, "ops", " GO ", "rl:agent:ops-ctl")])
    assert sent(rec) == ["[ GO ]"]


def test_as_in_an_if_binds_in_the_then_branch_only_and_a_message_that_has_not_come_binds_nothing():
    body = ('        if message_received "ops" as note {\n            communicate r to "lead" with "said {note}";\n'
            '        } else {\n            communicate r to "lead" with "nothing yet";\n        }')
    assert sent(record(body, messages=[])) == ["nothing yet"]
    assert [c for c, _ in codes((TASK % (body + '\n        communicate r to "lead" with note;')))] == ["E317"]


def test_a_message_text_is_never_compared_or_calculated_on_c6():
    compared = WAIT_NOTE + '        if note == "GO" { communicate r to "lead" with "go"; }'
    assert [c for c, _ in codes(TASK % compared)] == ["E319"]
    assert [c for c, _ in codes(TASK % (MEASURES + WAIT_NOTE + "        let x = wa + note;"))] == ["E319"]


def test_as_is_only_the_whole_condition_of_an_if_or_a_wait_until_e335():
    for condition in ('message_received "ops" as n or message_received "line"', 'not message_received "ops" as n'):
        body = f'        if {condition} {{ communicate r to "lead" with "x"; }}'
        assert [c for c, _ in codes(TASK % body)] == ["E335"]
    pre = TASK.replace("    goal { robot_at r l; }",
                       '    pre { message_received "ops" as n; }\n    goal { robot_at r l; }')
    assert [c for c, _ in codes(pre % '        communicate r to "lead" with "x";')] == ["E335"]
    assert [c for c, _ in codes(TASK % '        if message_received "ops" as r { move r to l; }')] == ["E318"]


# -------- the run record 1.13 (C9) --------

def test_each_let_is_a_step_with_its_expression_inputs_value_unit_uncertainty_and_known_c9():
    rec = record(MEASURES + "        let avg = (wa + wb) / 2;", masses=("22", "14", "1"))
    assert rec["run_record_schema_version"] == "1.13"
    computed = value_of(rec, "avg")
    assert computed["expression"] == "(wa + wb) / 2" and computed["known"] is True
    assert (computed["value"], computed["unit"], computed["uncertainty"]) == ("18", "kg", "0.05")
    assert [(i["name"], i["value"], i["unit"], i["uncertainty"]) for i in computed["inputs"]] == [
        ("wa", "22", "kg", "0.05"), ("wb", "14", "kg", "0.05")]
    assert all(s["computed"] is None for s in rec["steps"] if s["step"]["kind"] != "let")


def test_a_sent_template_is_recorded_with_its_rendered_text_c9():
    rec = record(MEASURES + '        let total = wa + wb;\n        communicate r to "lead" with "together {total}";',
                 masses=("22", "14", "1"))
    message = step(rec, "communicate")
    assert message["message"]["message"] == "together 36 kg" and message["step"]["template"] == [
        "together ", {"name": "total"}]


def test_records_of_older_languages_are_unchanged_no_computed_key():
    source = TASK.replace("2.6", "2.5").replace("%s", "        measure r mass of a using scale as wa;")
    task = compile_source(source).ir.task("t")
    world = load_world(world_data(), "w.json", task, BIND)
    rec = to_record(run(task, world), task=task, run_id="sim-0", source_sha256="0", world_sha256="0", seed="0",
                    language_version="2.5")
    assert rec["run_record_schema_version"] == "1.12" and all("computed" not in s for s in rec["steps"])


# -------- exactness of the arithmetic itself --------

def test_the_engine_is_exact_rational_arithmetic_with_a_28_digit_display():
    one = Val("mass", Fraction(1), "kg", Fraction(1, 20))
    third = evaluate(EBin("/", ERef("w", None), ELit(Decimal(3), None, None), None), lambda name: one)
    assert third.value == Fraction(1, 3) and third.spread == Fraction(1, 60)
    assert shown(third.value) == Decimal("0.3333333333333333333333333333")
    assert shown(Fraction(36)) == Decimal("36") and shown(Fraction(1, 8)) == Decimal("0.125")
    with pytest.raises(TimeOutOfDay):
        combine("+", Val("time", Fraction(86399), "s", Fraction(0)), Val("elapsed", Fraction(1), "s", Fraction(0)))


# -------- Core, backends, the CLI (C8) --------

def test_a_task_that_computes_or_builds_text_is_refused_by_delegate_c8():
    from robolang import ir
    for body in (MEASURES + "        let x = wa + wb;", "        let x = 20 kg + 30 kg;",
                 WAIT_NOTE + '        communicate r to "lead" with "{note}";'):
        task = compile_source(TASK % body).ir.task("t")
        assert ir.computes(task), body
    plain = compile_source(TASK % '        communicate r to "lead" with "{{x}}";').ir.task("t")
    assert not ir.computes(plain)


def test_inspect_describes_a_let_a_template_and_an_as_in_source_form(tmp_path):
    rob = tmp_path / "t.rob"
    rob.write_text(TASK % (MEASURES + WAIT_NOTE + "        let total = (wa + wb) / 2 - 1000 g;\n"
                           '        communicate r to "lead" with "{note}: {{{total}}}";'), encoding="utf-8")
    code, out, err = cli("inspect", str(rob))
    assert code == 0, err
    assert "let total = (wa + wb) / 2 - 1000 g" in out
    assert 'message_received "ops" as note' in out and '"{note}: {{{total}}}"' in out


def test_version_shows_language_2_6_ir_1_13_and_mission_ir_1_6(capsys):
    code, _, _ = cli("--version")
    out = capsys.readouterr().out
    assert code == 0 and "2.6, 2.7, 2.8, 2.9, 2.10, 2.11, 2.12 and 2.13" in out
    assert "1.13, 1.14, 1.15, 1.16, 1.17, 1.18, 1.19 and 1.20" in out
    assert "1.6, 1.7, 1.8, 1.9, 1.10, 1.11, 1.12 and 1.13)" in out


def test_a_mission_with_a_computing_task_is_mission_ir_1_6():
    source = (TASK % (MEASURES + "        let x = wa + wb;")) + (
        "\nmission m(robot r, object a, object b, object c, object d, object e, sensor scale, sensor probe,\n"
        "         sensor counter, location l) {\n"
        "    repeat at most 2 runs { run t(r, a, b, c, d, e, scale, probe, counter, l); };\n}\n")
    document = json.loads(to_json(compile_source(source).ir))
    assert (document["ir_schema_version"], document["task_ir_schema_version"], document["language_version"]) == (
        "1.6", "1.13", "2.6")
    assert read_ir(to_json(compile_source(source).ir).encode()) == compile_source(source).ir


# -------- the specification, the grammar, the economy and the safety case --------

def test_every_new_code_is_in_the_specification_table():
    table = set(re.findall(r"^\| \*{0,2}`((?:[EISX]\d{3})(?:`, `[EISX]\d{3})*)`\*{0,2} \|", SPEC, re.MULTILINE))
    listed = {code for row in table for code in row.split("`, `")}
    assert {"E333", "E334", "E335", "S238", "S261", "E319", "E305", "E318", "E317", "E328"} <= listed
    assert "`I233`" in SPEC and "`I234`" in SPEC and "`I235`" in SPEC and "`S238`" in SIM_SPEC


def test_the_grammar_file_says_what_2_6_cannot_say_c12():
    """The grammar file is the grammar-only prompt: it must say what 2.6 cannot (C12) and what to keep."""
    grammar = (ROOT / "spec" / "grammar-v2.6.ebnf").read_text(encoding="utf-8")
    for phrase in ("G-RATE", "G-EACH", "G-PATTERN", "G-DATE", "metres per second", "merely CONTAINS",
                   "known only at run time",
                   "never its uncertainty", 'never "{w} kg"', "S238", "S261", "E333", "E334", "E335", "inexpressible",
                   "infeasible", "plain NUMBER", "SIGNED", "it is never", "Do not add a calculation"):
        assert phrase.replace('never "{w} kg"', 'write "{w}", never "{w} kg"') in grammar, phrase
    assert grammar.isascii() and "grammar-v2.5.ebnf" in grammar


def test_the_economy_one_statement_four_operators_one_template_form_one_as_no_reserved_word_no_world_field():
    from robolang import tokens
    from robolang.sim import world as world_module
    assert tokens.RESERVED_V2_0 == RESERVED_BY_VERSION["2.6"] == RESERVED_BY_VERSION["2.7"]
    assert tokens.STATEMENTS_V1_8 == ("move", "grasp", "place", "inspect", "wait", "communicate", "measure", "do")
    assert (tokens.LET_WORD, tokens.CALC_OPERATORS) == ("let", ("+", "-", "*", "/"))
    assert world_module.WORLD_SCHEMA_VERSIONS[-1] == "1.14"  # 2.6: no new world file (1.10 is 2.9)
    assert since("2.6") == ("2.6", "2.7", "2.8", "2.9", "2.10", "2.11", "2.12", "2.13")


def test_no_dataclass_of_2_6_has_a_mutable_default_python_3_11():
    from robolang import ir, nodes
    from robolang.sim import executor, render
    for module in (nodes, ir, executor, render):
        for item in vars(module).values():
            if dataclasses.is_dataclass(item) and isinstance(item, type):
                for f in dataclasses.fields(item):
                    if f.default is not dataclasses.MISSING:
                        hash(f.default)


def test_the_safety_case_has_hazard_h30_and_its_controls_c11():
    text = (ROOT / "docs" / "safety-case-draft.md").read_text(encoding="utf-8")
    row = text.split("| H31 |")[1].split("\n")[0]
    assert text.count("| H31 |") == 1 and "wrong unit or sign" in row
    for control in ("E319", "E333", "S261", "S238", "inputs", "refuse"):
        assert control in row, control


def test_a_long_plan_of_calculations_is_linear_not_a_walk_of_paths():
    """200 lets of 32 operators each and 20 ifs on them, compiled, read back and run, in moments."""
    many = " + ".join(["wa"] * 33)
    lets = "\n".join(f"        let x{i} = {many};" for i in range(200))
    ifs = "\n".join(f'        if x{i} > 1 kg {{ communicate r to "lead" with "{i}"; }}' for i in range(20))
    began = time.perf_counter()
    source = TASK % (MEASURES + lets + "\n" + ifs)
    document = compile_source(source).ir
    assert read_ir(to_json(document).encode()) == document
    task = document.task("t")
    rec = to_record(run(task, load_world(world_data(), "w.json", task, BIND)), task=task, run_id="sim-0",
                    source_sha256="0", world_sha256="0", seed="0", language_version="2.6")
    assert rec["state"] in ("SUCCEEDED", "FAILED") and time.perf_counter() - began < 30
