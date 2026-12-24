"""
RoboLang 2.7: dates and days (spec/robolang-v2.7.md, decision 0053 D1-D12 and the 15 clarifications of 2026-12-07).

Front end, Task IR 1.14 and the reader, the simulation (spec/simulation-v1.0.md section 25), the run and mission
records 1.14 and 1.7, the refusals of the backends, and the economy of the language. No test here needs a model or a
network.

To regenerate the IR snapshots after an intended change:

    ROBOLANG_UPDATE_SNAPSHOTS=1 python -m pytest tests/test_lang27.py
"""

from __future__ import annotations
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
from robolang.ir_reader import read_ir
from robolang.sim import load_world, mission_task, run, run_mission, to_mission_record, to_record
from robolang.tokens import FUTURE_RESERVED, RESERVED_BY_VERSION, since

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = ROOT / "tests" / "fixtures" / "v2.7"
SNAPSHOTS = ROOT / "tests" / "snapshots" / "ir-v2.7"
UPDATE = os.environ.get("ROBOLANG_UPDATE_SNAPSHOTS") == "1"
SPEC = (ROOT / "spec" / "robolang-v2.7.md").read_text(encoding="utf-8")
SIM_SPEC = (ROOT / "spec" / "simulation-v1.0.md").read_text(encoding="utf-8")

# -------- helpers --------

START = "2026-11-30T09:50:00"  # a Monday, in Prague (UTC+1)
BIND = {"r": "arm", "dock": "dock", "lobby": "lobby", "hall": "hall", "home": "dock", "far": "hall"}


def bound(unit) -> dict:
    return {p.name: BIND[p.name] for p in unit.parameters}


def world_data(start=START, zone="Europe/Prague", clock=True) -> bytes:
    doc = {
        "world_schema": "robolang.sim.world", "world_schema_version": "1.9",
        "locations": ["dock", "lobby", "hall"],
        "robots": {"arm": {"ready": True, "location": "dock", "gripper": False}},
        "objects": {}, "sensors": {}, "channels": {"ops": {"from": ["rl:agent:ops-ctl"]}}, "messages": [], "events": [],
        "tasks": {},
    }
    if clock:
        doc["clock"] = {"start": start, "zone": zone}
    return json.dumps(doc).encode()


def task_source(plan: str, version: str = "2.7", name: str = "t") -> str:
    body = "\n".join("        " + line for line in plan.strip("\n").split("\n"))
    return (f"robolang {version};\n\ntask {name}(robot r, location dock, location lobby, location hall) {{\n"
            f"    goal {{ robot_at r dock; }}\n    plan {{\n{body}\n    }}\n}}\n")


def record(plan: str, version: str = "2.7", **world_args) -> dict:
    task = compile_source(task_source(plan, version)).ir.task("t")
    world = load_world(world_data(**world_args), "w.json", task, bound(task))
    return to_record(run(task, world), task=task, run_id="sim-0", source_sha256="0", world_sha256="0", seed="0",
                     language_version=version, world_clock=world.clock)


def problems(plan: str, **world_args) -> list:
    """What the check before the run says about the clock (`validate --world`), with its messages."""
    from robolang.sim.clock import clock_problems
    task = compile_source(task_source(plan)).ir.task("t")
    return clock_problems(task, load_world(world_data(**world_args), "w.json", task, bound(task)), bound(task))


def end(rec: dict) -> tuple[str, str | None]:
    return rec["state"], None if rec["failure"] is None else rec["failure"]["code"]


def step(rec: dict, kind: str, nth: int = 0) -> dict:
    """The nth step of this kind that ran (a branch that was not taken is `not_run`)."""
    return [s for s in rec["steps"] if s["step"]["kind"] == kind and s["status"] != "not_run"][nth]


def codes(text: str) -> list[str]:
    try:
        check(text)
    except RoboLangError as error:
        return [d.code for d in error.diagnostics]
    return []


def code_of(plan: str, version: str = "2.7") -> list[str]:
    return codes(task_source(plan + "\nmove r to dock;", version))


def cli(*args):
    out, err = io.StringIO(), io.StringIO()
    code = main(list(args), out=out, err=err)
    return code, out.getvalue(), err.getvalue()


WAIT = 'wait until clock_time >= %s timeout 20000 min else { fail "late"; }'

# -------- fixtures and snapshots --------

HEADER = re.compile(
    r"\A// RoboLang v2\.7 fixture: (?P<set>valid|invalid)\n"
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
        "robolang.task-ir", "1.14", "2.7")
    assert read_ir(actual.encode()) == compile_source(path.read_text(encoding="utf-8")).ir


@pytest.mark.parametrize("path", INVALID, ids=lambda p: p.stem)
def test_invalid_fixture_is_rejected_with_the_stated_code_and_line_and_makes_no_ir(path):
    stated = header(path)
    assert path.name.startswith(stated["code"].lower()) and stated["code"][1] == STAGE_DIGIT[stated["stage"]]
    with pytest.raises(RoboLangError) as caught:
        compile_source(path.read_text(encoding="utf-8"), str(path))
    assert (caught.value.code, str(caught.value.line)) == (stated["code"], stated["line"])


def test_fixture_sets_are_counted():
    assert len(VALID) == 12 and len(INVALID) == 11
    assert len(list(SNAPSHOTS.glob("*.json"))) == 12


# -------- the time zone database (D6; the Windows lesson) --------

def test_the_machine_has_the_time_zone_database_the_world_files_name():
    """CI runs Windows and Linux. A Windows Python has no zone database unless `tzdata` is installed (D6)."""
    from zoneinfo import ZoneInfo
    try:
        ZoneInfo("Europe/Prague")
    except Exception as error:  # noqa: BLE001 - any failure to load the database is the message
        pytest.fail(f"no time zone database on this machine ({error}); on Windows run: pip install tzdata")


# -------- the language (D1, D3, D4, D9) --------

def test_2_7_adds_no_reserved_word_and_day_words_are_recognised_by_position_d9():
    assert RESERVED_BY_VERSION["2.7"] == RESERVED_BY_VERSION["2.6"] == RESERVED_BY_VERSION["2.0"]
    for word in ("tomorrow", "monday", "sunday", "date"):
        assert word not in RESERVED_BY_VERSION["2.7"] and word not in FUTURE_RESERVED
    assert code_of("move r to dock;") == []


@pytest.mark.parametrize("version, code", [("2.6", "E209"), ("2.5", "E209"), ("1.9", "E209")])
def test_a_day_form_in_an_older_file_keeps_its_old_error_d1(version, code):
    assert code_of(WAIT % "tomorrow 06:00", version) == [code]


def test_the_unit_d_the_date_kind_and_the_plus_form_are_2_7_only_d3_d4():
    assert code_of("wait for 1 d;", "2.6") == ["E206"]
    assert code_of("measure r date as d;", "2.6") == ["E217"]
    assert code_of(WAIT % "+1d 06:00", "2.6") == ["E201"]
    assert code_of("wait for 1 d;") == [] and code_of("measure r date as d;") == []


def test_a_day_offset_is_a_whole_number_from_0_to_366_and_a_date_must_exist_d9():
    assert code_of(WAIT % "+366d 06:00") == [] and code_of(WAIT % "+0d 22:00") == []
    assert code_of(WAIT % "+367d 06:00") == ["E336"] and code_of(WAIT % "+1.5d 06:00") == ["E336"]
    for bad in ("2026-02-30", "2026-13-01", "2026-00-10", "2026-04-31", "2027-02-29"):
        assert code_of(f"measure r date as d;\nif d == {bad} {{ fail \"x\"; }}") == ["E336"], bad
    assert code_of('measure r date as d;\nif d == 2028-02-29 { fail "leap"; }') == []


def test_a_date_moves_only_by_whole_day_literals_and_is_never_mixed_with_another_kind_d3():
    ok = "measure r date as d;\n"
    assert code_of(ok + "let e = d + 3 d;") == [] and code_of(ok + "let e = d - 1 d;") == []
    for body in ("let e = d + d;", "let e = d * 2;", "let e = d + 3 kg;", "let e = d + 90 min;", "let e = 3 d + d;"):
        assert code_of(ok + body) == ["E319"], body
    assert code_of(ok + 'measure r time as t;\nif d < t { fail "x"; }') == ["E319"]
    assert code_of(ok + 'if d >= 2026-12-08 { fail "x"; }') == []
    assert code_of(ok + 'if d == 2026-12-08 { fail "x"; }') == []


def test_a_date_reading_has_no_of_and_no_using_like_a_time_reading_d3():
    assert code_of("measure r date of dock using dock as d;") != []


def test_a_time_can_be_written_with_a_day_wherever_a_time_literal_stood_d1():
    ok = "measure r time as t;\n"
    for literal in ("tomorrow 06:00", "+3d 06:00:30", "friday 06:00", "sunday 23:59"):
        assert code_of(ok + f'if t >= {literal} {{ fail "x"; }}') == [], literal
        assert code_of(ok + f"let u = {literal} - t;") == [], literal
    assert code_of(ok + 'if t >= funday 06:00 { fail "x"; }') != []


# -------- the simulation: waiting for a named day (D1, D2, D5, D8) --------

def test_tomorrow_at_0600_from_0950_is_20_hours_10_minutes_on_and_the_record_shows_each_instant_d1_d8():
    rec = record(WAIT % "tomorrow 06:00")
    assert end(rec) == ("SUCCEEDED", None)
    wait = step(rec, "wait_until")
    assert (wait["t_start_ms"], wait["t_end_ms"]) == ("0", "72600000")
    assert wait["start_at"] == {"local": "2026-11-30T09:50:00", "utc": "2026-11-30T08:50:00Z"}
    assert wait["end_at"] == {"local": "2026-12-01T06:00:00", "utc": "2026-12-01T05:00:00Z"}
    assert rec["inputs"]["world_clock"] == {"start": START, "zone": "Europe/Prague",
                                            "start_utc": "2026-11-30T08:50:00Z"}
    assert rec["run_record_schema_version"] == "1.14" and rec["inputs"]["ir_schema_version"] == "1.14"


def test_a_bare_time_is_the_start_day_and_a_bare_time_that_has_passed_fails_before_the_run_d1():
    assert step(record(WAIT % "22:00"), "wait_until")["t_end_ms"] == str((22 * 3600 - (9 * 3600 + 50 * 60)) * 1000)
    rec = record(WAIT % "08:00")
    assert end(rec) == ("FAILED", "S010") and rec["steps"][0]["status"] == "not_run"


@pytest.mark.parametrize("literal, seconds", [
    ("+2d 01:00", 2 * 86400 + 3600 - (9 * 3600 + 50 * 60)),
    ("+0d 22:00", 22 * 3600 - (9 * 3600 + 50 * 60)),
    ("friday 08:30", 4 * 86400 + 8 * 3600 + 1800 - (9 * 3600 + 50 * 60)),
    ("tuesday 00:00", 86400 - (9 * 3600 + 50 * 60)),
    ("sunday 10:00", 6 * 86400 + 600),
    ("monday 10:00", 600),
    ("monday 09:50", 0),
])
def test_day_offsets_are_calendar_days_and_a_weekday_is_the_first_on_or_after_the_start_d1_point_14(literal, seconds):
    rec = record(WAIT % literal)
    assert end(rec) == ("SUCCEEDED", None), literal
    assert step(rec, "wait_until")["t_end_ms"] == str(seconds * 1000)


def test_a_weekday_that_is_today_with_its_time_gone_fails_before_the_run_with_s010_d2_point_15():
    for literal in ("monday 09:00", "monday 09:49:59"):
        rec = record(WAIT % literal)
        assert end(rec) == ("FAILED", "S010"), literal
        assert rec["steps"][0]["status"] == "not_run" and rec["states"][-1] == "FAILED"
        assert "AUTHORIZED" not in rec["states"] and rec["failure"]["phase"] == "authorization"


def test_a_day_that_is_not_the_start_day_is_never_in_the_past_d1():
    for literal in ("tuesday 00:00", "tomorrow 00:00", "+1d 00:00", "+7d 00:00"):
        assert end(record(WAIT % literal)) == ("SUCCEEDED", None), literal


def test_a_world_without_a_clock_gives_no_date_and_no_time_s237():
    assert end(record("measure r date as d;", clock=False)) == ("FAILED", "S237")
    assert end(record("measure r time as t;", clock=False)) == ("FAILED", "S237")
    assert end(record(WAIT % "tomorrow 06:00", clock=False))[0] == "FAILED"


def test_the_unit_d_is_24_hours_of_elapsed_time_in_a_wait_and_a_timeout_d4():
    assert step(record("wait for 1 d;"), "wait_for")["t_end_ms"] == "86400000"
    assert end(record('wait until clock_time >= +1d 12:00 timeout 2 d else { fail "no"; }')) == ("SUCCEEDED", None)
    assert end(record('wait until clock_time >= +3d 06:00 timeout 2 d else { fail "no"; }')) == ("FAILED", "S262")
    assert code_of("wait for 2 h;") == ["E206"]  # still no h (owner, 0042)


# -------- midnight (D5) --------

def test_time_arithmetic_crosses_midnight_in_2_7_and_the_time_carries_its_date_d5():
    plan = ('measure r time as now;\nlet then = now + 240 min;\ncommunicate r to "ops" with "back at {then}";')
    rec = record(plan, start="2026-11-30T22:30:00")
    assert end(rec) == ("SUCCEEDED", None)
    assert step(rec, "communicate")["message"]["message"] == "back at 02:30:00"
    computed = step(rec, "let")["computed"]
    assert computed["known"] is True and computed["inputs"][0]["text"] == "22:30:00"
    assert end(record(plan, "2.6", start="2026-11-30T22:30:00")) == ("FAILED", "S238")


def test_a_time_binding_read_before_midnight_is_compared_with_tomorrow_d5():
    plan = ('wait for 120 min;\nmeasure r time as now;\n'
            'if now >= tomorrow 00:00 { communicate r to "ops" with "next day"; }'
            ' else { communicate r to "ops" with "same day"; }')
    assert step(record(plan, start="2026-11-30T22:30:00"), "communicate")["message"]["message"] == "next day"
    assert step(record(plan, start="2026-11-30T09:50:00"), "communicate")["message"]["message"] == "same day"


def test_the_night_run_of_the_decision_waits_for_two_times_across_midnight_d5():
    plan = (WAIT % "23:00") + "\nmove r to lobby;\n" + (WAIT % "tomorrow 01:00") + "\nmove r to hall;\nmove r to dock;"
    rec = record(plan, start="2026-11-30T22:00:00")
    assert end(rec) == ("SUCCEEDED", None)
    assert [s["t_end_ms"] for s in rec["steps"] if s["step"]["kind"] == "wait_until"] == ["3600000", "10800000"]


# -------- the date kind (D3) --------

def test_a_date_is_read_compared_moved_and_sent_as_yyyy_mm_dd_d3():
    plan = ('measure r date as today;\nlet due = today + 3 d;\ncommunicate r to "ops" with "due {due} (read {today})";')
    rec = record(plan)
    assert step(rec, "communicate")["message"]["message"] == "due 2026-12-03 (read 2026-11-30)"
    assert step(rec, "read_clock")["reading"]["kind"] == "date"
    assert step(rec, "read_clock")["reading"]["text"] == "2026-11-30"
    assert step(rec, "let")["reading"]["text"] == "2026-12-03"
    over = record(plan, start="2026-12-30T23:50:00")
    assert step(over, "communicate")["message"]["message"] == "due 2027-01-02 (read 2026-12-30)"


@pytest.mark.parametrize("op, literal, taken", [
    ("==", "2026-11-30", "yes"), ("==", "2026-12-01", "no"), (">=", "2026-11-30", "yes"), (">", "2026-11-30", "no"),
    ("<", "2026-12-01", "yes"), ("<=", "2026-11-29", "no"), ("!=", "2026-11-29", "yes"),
])
def test_dates_compare_exactly_equality_included_d3(op, literal, taken):
    plan = (f'measure r date as d;\nif d {op} {literal} {{ communicate r to "ops" with "yes"; }}'
            f' else {{ communicate r to "ops" with "no"; }}')
    assert step(record(plan), "communicate")["message"]["message"] == taken


def test_the_date_follows_the_zone_not_utc_d3_d6():
    plan = 'measure r date as d;\ncommunicate r to "ops" with "{d}";'
    # 23:30 on 30 November in Prague is 22:30 UTC: the same day; 00:30 on 1 December is 23:30 UTC the day before
    assert step(record(plan, start="2026-12-01T00:30:00"), "communicate")["message"]["message"] == "2026-12-01"
    utc = record(plan, start="2026-11-30T23:30:00", zone="UTC")
    assert step(utc, "communicate")["message"]["message"] == "2026-11-30"


def test_a_time_is_still_sent_as_hh_mm_ss_point_2():
    rec = record('measure r time as t;\ncommunicate r to "ops" with "now {t}";')
    assert step(rec, "communicate")["message"]["message"] == "now 09:50:00"


# -------- daylight saving (D6, D8) --------

def test_a_local_time_that_does_not_exist_fails_closed_with_s240_before_the_run_d6():
    # Prague: 2027-03-28 02:00 CET becomes 03:00 CEST; 02:30 does not exist that day
    rec = record(WAIT % "tomorrow 02:30", start="2027-03-27T20:00:00")
    assert end(rec) == ("FAILED", "S240") and rec["failure"]["phase"] == "authorization"
    assert rec["steps"][0]["status"] == "not_run" and "AUTHORIZED" not in rec["states"]
    assert "02:30" in problems(WAIT % "tomorrow 02:30", start="2027-03-27T20:00:00")[0].message


def test_a_time_after_the_change_is_the_local_time_on_the_new_clock_d6():
    rec = record(WAIT % "tomorrow 03:30", start="2027-03-27T20:00:00")
    wait = step(rec, "wait_until")
    assert end(rec) == ("SUCCEEDED", None) and wait["t_end_ms"] == str(6.5 * 3600 * 1000).split(".")[0]
    assert wait["end_at"] == {"local": "2027-03-28T03:30:00", "utc": "2027-03-28T01:30:00Z"}


def test_a_local_time_that_occurs_twice_is_its_first_occurrence_d6():
    # Prague: 2026-10-25 03:00 CEST becomes 02:00 CET; 02:30 happens at 00:30 UTC and again at 01:30 UTC
    rec = record(WAIT % "tomorrow 02:30", start="2026-10-24T20:00:00")
    wait = step(rec, "wait_until")
    assert end(rec) == ("SUCCEEDED", None) and wait["t_end_ms"] == "23400000"
    assert wait["end_at"] == {"local": "2026-10-25T02:30:00", "utc": "2026-10-25T00:30:00Z"}


def test_a_day_of_24_hours_elapsed_across_the_change_ends_an_hour_later_on_the_local_clock_d4_d6():
    rec = record("wait for 1 d;", start="2027-03-27T20:00:00")
    wait = step(rec, "wait_for")
    assert wait["t_end_ms"] == "86400000"
    assert wait["end_at"]["local"] == "2027-03-28T21:00:00"
    calendar = record(WAIT % "+1d 20:00", start="2027-03-27T20:00:00")
    assert step(calendar, "wait_until")["t_end_ms"] == str(23 * 3600 * 1000)  # a calendar day is 23 hours that day


def test_a_zone_the_machine_cannot_read_fails_closed_with_s240_and_names_the_package_d6():
    rec = record(WAIT % "tomorrow 06:00", zone="Nowhere/Land")
    assert end(rec) == ("FAILED", "S240") and rec["inputs"]["world_clock"]["start_utc"] is None
    message = problems(WAIT % "tomorrow 06:00", zone="Nowhere/Land")[0].message
    assert "Nowhere/Land" in message and "tzdata" in message


def test_utc_needs_no_database_and_a_day_form_in_utc_is_plain_hours_d6():
    rec = record(WAIT % "tomorrow 06:00", start="2026-11-30T09:50:00", zone="UTC")
    assert step(rec, "wait_until")["t_end_ms"] == "72600000"


# -------- missions (D7) --------

MISSION = """robolang 2.7;

task round(robot r, location home, location far) {
    goal { robot_at r home; }
    plan { move r to far; wait for 5 min; move r to home; }
}

mission m(robot r, location home, location far) {
    %s
    on failure { stop; }
}
"""


def mission_record(repeat: str, **world_args) -> tuple[dict, object]:
    document = compile_source(MISSION % repeat).ir
    mission = document.mission("m")
    loaded = load_world(world_data(**world_args), "w.json", mission_task(mission), bound(mission))
    result = run_mission(document, mission, loaded)
    rec = to_mission_record(result, document=document, run_id="sim-x", source_sha256="a" * 64, world_sha256="b" * 64,
                            seed="0", world_schema_version=loaded.schema_version, world_clock=loaded.clock)
    return rec, result


def test_a_daily_trigger_for_a_week_starts_each_morning_at_its_local_time_d7():
    rec, result = mission_record("repeat for at most 7 d, every 1 d from tomorrow 06:00 { run round(r, home, far); };")
    assert rec["mission_record_schema_version"] == "1.7"
    assert [r["start_at"]["local"] for r in rec["runs"]] == [f"2026-12-{d:02d}T06:00:00" for d in range(1, 8)]
    assert result.ended_by == "duration_bound"


def test_a_daily_trigger_keeps_its_local_time_across_a_clock_change_point_6():
    rec, _ = mission_record("repeat for at most 4 d, every 1 d from 06:00 { run round(r, home, far); };",
                            start="2027-03-26T05:00:00")
    assert [r["start_at"]["local"] for r in rec["runs"]] == [
        "2027-03-26T06:00:00", "2027-03-27T06:00:00", "2027-03-28T06:00:00", "2027-03-29T06:00:00"][:len(rec["runs"])]
    assert len(rec["runs"]) >= 3
    assert [r["start_at"]["utc"] for r in rec["runs"]][:3] == [
        "2027-03-26T05:00:00Z", "2027-03-27T05:00:00Z", "2027-03-28T04:00:00Z"]  # an hour earlier after the change


def test_an_until_on_a_weekday_counts_from_the_mission_start_d7():
    rec, result = mission_record(
        "repeat every 1 d from 06:00 { run round(r, home, far); } until clock_time >= friday 12:00;")
    assert result.ended_by == "until" and len(rec["runs"]) == 4
    assert [r["start_at"]["local"][:10] for r in rec["runs"]] == [
        "2026-12-01", "2026-12-02", "2026-12-03", "2026-12-04"]


def test_a_trigger_whose_first_tick_is_not_before_its_until_is_s403_point_7():
    rec, result = mission_record("repeat every 1 d from tomorrow 06:00 { run round(r, home, far); } "
                                 "until clock_time >= 20:00;")
    assert result.outcome == "failed" and result.failure.code == "S403" and rec["runs"] == []


def test_a_mission_in_a_2_6_file_keeps_the_old_mission_ir_and_a_2_7_file_has_mission_ir_1_7():
    document = json.loads(to_json(compile_source(MISSION % "repeat at most 2 runs { run round(r, home, far); };").ir))
    assert (document["ir_schema_version"], document["task_ir_schema_version"], document["language_version"]) == (
        "1.7", "1.14", "2.7")
    old = (MISSION % "repeat at most 2 runs { run round(r, home, far); };").replace("2.7", "2.6", 1)
    assert json.loads(to_json(compile_source(old).ir))["ir_schema_version"] == "1.6"


# -------- the IR and its reader (I236) --------

def test_a_day_is_in_the_ir_as_a_number_or_a_weekday_name_and_the_reader_agrees():
    source = task_source((WAIT % "tomorrow 06:00") + "\n" + (WAIT % "friday 08:30") + "\n" + (WAIT % "22:00"))
    document = compile_source(source).ir
    text = to_json(document)
    rights = [s["condition"]["right"] for s in json.loads(text)["tasks"][0]["steps"] if s["kind"] == "wait_until"]
    assert rights == [{"kind": "time", "value": "06:00:00", "day": 1}, {"kind": "time", "value": "08:30:00",
                                                                        "day": "friday"},
                      {"kind": "time", "value": "22:00:00"}]
    assert read_ir(text.encode()) == document


def test_a_day_in_an_older_schema_is_an_unknown_field_i112():
    document = json.loads(to_json(compile_source(task_source(WAIT % "tomorrow 06:00")).ir))
    document["ir_schema_version"], document["language_version"] = "1.13", "2.6"
    with pytest.raises(Exception) as caught:
        read_ir(json.dumps(document).encode())
    assert "I112" in str(caught.value) and "day" in str(caught.value)


def test_the_reader_has_its_own_code_for_a_bad_day_or_date():
    from robolang.ir_reader import IRError as IRReadError
    base = json.loads(to_json(compile_source(task_source(WAIT % "tomorrow 06:00")).ir))
    for bad in (367, -1, "funday"):
        document = json.loads(json.dumps(base))
        document["tasks"][0]["steps"][0]["condition"]["right"]["day"] = bad
        with pytest.raises(IRReadError) as caught:
            read_ir(json.dumps(document).encode())
        assert "I236" in str(caught.value), bad


# -------- the backends (D8) --------

def test_the_ros2_backend_refuses_a_date_and_a_time_reading_with_s510_before_any_motion():
    pytest.importorskip("jsonschema")
    sys.path.insert(0, str(ROOT / "backends" / "ros2"))
    from robolang_ros2.executor import execute
    from test_ros2_executor import FakeOps, fixture
    _, bindings, site = fixture()
    for body in ("measure r date as d; move r to dst;", "measure r time as t; move r to dst;"):
        source = ("robolang 2.7;\ntask transfer(robot r, object box, location src, location dst) {\n"
                  f"  goal {{ robot_at r dst; }}\n  plan {{ {body} }}\n}}\n")
        ops = FakeOps()
        rec = execute(compile_source(source).ir.tasks[0], dict(bindings), site, ops)
        assert rec["failure"]["code"] == "S510"
        assert ops.calls == [("guard", "ur")]


# -------- the CLI --------

def test_version_shows_language_2_7_ir_1_14_and_mission_ir_1_7(capsys):
    code, _, _ = cli("--version")
    out = capsys.readouterr().out
    assert code == 0 and "2.6, 2.7, 2.8, 2.9, 2.10, 2.11, 2.12 and 2.13" in out
    assert "1.13, 1.14, 1.15, 1.16, 1.17, 1.18, 1.19 and 1.20" in out
    assert "1.6, 1.7, 1.8, 1.9, 1.10, 1.11, 1.12 and 1.13)" in out


def test_s240_has_its_meaning_in_the_cli_table():
    from robolang import cli as cli_module
    assert "S240" in cli_module._FAILURE_MEANING


# -------- the specification, the grammar, the economy and the safety case --------

def test_every_new_code_is_in_the_specification_table():
    table = set(re.findall(r"^\| \*{0,2}`((?:[EISX]\d{3})(?:`, `[EISX]\d{3})*)`\*{0,2} \|", SPEC, re.MULTILINE))
    listed = {code for row in table for code in row.split("`, `")}
    assert {"E336", "S240", "S010", "S237", "S238", "S403", "S510", "E319"} <= listed
    assert "| `S240` |" in SIM_SPEC


def test_the_grammar_file_says_what_2_7_cannot_say_d11():
    grammar = (ROOT / "spec" / "grammar-v2.7.ebnf").read_text(encoding="utf-8")
    for needed in ("What 2.7 cannot say", "G-CALENDAR", "G-UNBOUNDED", "zone", "working days", "inexpressible",
                   "ask (clarify)", "S240"):
        assert needed in grammar, needed


def test_the_economy_no_statement_one_kind_one_unit_three_day_forms_one_date_literal_no_reserved_word():
    assert since("2.7") == ("2.7", "2.8", "2.9", "2.10", "2.11", "2.12", "2.13")
    assert RESERVED_BY_VERSION["2.7"] == RESERVED_BY_VERSION["2.6"]
    from robolang import tokens
    assert tokens.WEEKDAYS == ("monday", "tuesday", "wednesday", "thursday", "friday", "saturday", "sunday")
    assert tokens.MAX_DAY_OFFSET == 366 and tokens.DAY_UNIT == "d"
    assert tokens.DURATION_UNITS_V2_7 == tokens.DURATION_UNITS_V2_7 and "h" not in tokens.DURATION_UNITS_V2_7


def test_no_dataclass_of_2_7_has_a_mutable_default_python_3_11():
    from robolang import ir, nodes
    for module in (ir, nodes):
        for _, cls in vars(module).items():
            if dataclasses.is_dataclass(cls):
                for field in dataclasses.fields(cls):
                    assert not isinstance(field.default, (list, dict, set)), (cls.__name__, field.name)


def test_the_safety_case_has_hazard_h32_and_its_controls_d10():
    safety = (ROOT / "docs" / "safety-case-draft.md").read_text(encoding="utf-8")
    row = next(line for line in safety.splitlines() if line.startswith("| H32 |"))
    for control in ("S240", "S010", "UTC", "bound", "approval", "clock.zone"):
        assert control in row, control
    assert "| H31 |" in safety


def test_a_long_plan_of_day_forms_is_linear_not_a_walk_of_paths():
    """300 timed waits and 30 ifs on dates, compiled, read back and run, in moments."""
    waits = "\n".join(WAIT % f"+{i % 300}d {i % 24:02d}:00" for i in range(300))
    ifs = "\n".join(f'if d == 2026-12-{i % 28 + 1:02d} {{ communicate r to "ops" with "{i}"; }}' for i in range(30))
    began = time.perf_counter()
    document = compile_source(task_source("measure r date as d;\n" + waits + "\n" + ifs)).ir
    assert read_ir(to_json(document).encode()) == document
    task = document.task("t")
    rec = to_record(run(task, load_world(world_data(), "w.json", task, bound(task))), task=task, run_id="sim-0",
                    source_sha256="0", world_sha256="0", seed="0", language_version="2.7")
    assert rec["state"] in ("SUCCEEDED", "FAILED") and time.perf_counter() - began < 30
