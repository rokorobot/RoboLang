"""
RoboLang 2.5: mission triggers (spec/robolang-v2.5.md, decision 0049 T1-T12 and the clarifications of 2026-11-29).

Front end, Mission IR 1.5 and the reader, the simulation (spec/simulation-v1.0.md section 23), the mission record 1.5,
the refusals of `delegate` and `export-goal`, and the economy of the language. No test here needs a model or a network.

To regenerate the IR snapshots after an intended change:

    ROBOLANG_UPDATE_SNAPSHOTS=1 python -m pytest tests/test_lang25.py
"""

from __future__ import annotations
import copy
import dataclasses
import io
import json
import os
import re
from decimal import Decimal
from pathlib import Path

import pytest

from robolang import RoboLangError, check, check_file
from robolang.cli import main
from robolang.ir import compile_source, to_json
from robolang.ir_reader import IRError, read_ir
from robolang.sim import load_world, mission_task, run_mission, to_mission_record
from robolang.tokens import FUTURE_RESERVED, RESERVED_BY_VERSION

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = ROOT / "tests" / "fixtures" / "v2.5"
SNAPSHOTS = ROOT / "tests" / "snapshots" / "ir-v2.5"
UPDATE = os.environ.get("ROBOLANG_UPDATE_SNAPSHOTS") == "1"
SPEC = (ROOT / "spec" / "robolang-v2.5.md").read_text(encoding="utf-8")
SIM_SPEC = (ROOT / "spec" / "simulation-v1.0.md").read_text(encoding="utf-8")

# -------- helpers --------

TASK = """robolang 2.5;

task round(robot r, location base, location ward) {
    goal { robot_at r base; }
    plan { move r to ward; wait for %s; move r to base; }
}

"""
BIND = {"r": "spot1", "base": "stop_a", "ward": "stop_b", "lane": "lane"}
MIN = 60000


def source(repeat: str, tail: str = ";", name: str = "m", minutes: int = 5, version: str = "2.5",
           extra: str = "") -> str:
    return (TASK % (f"{minutes} min" if minutes else "1 s")).replace("2.5", version) + (
        f"mission {name}(robot r, location base, location ward{extra}) {{\n    {repeat} {{\n"
        f"        run round(r, base, ward);\n    }}{tail}\n}}\n")


def world(start: str = "09:50:00", messages=(), events=(), clock=True, channels=True, region=True) -> bytes:
    """A hall with one robot, a clock, channels `ops` and `line`; messages are (minutes, channel, text, sender)."""
    doc = {
        "world_schema": "robolang.sim.world", "world_schema_version": "1.9",
        "locations": ["stop_a", "stop_b"],
        "robots": {"spot1": {"ready": True, "location": "stop_a", "gripper": False}},
        "tasks": {},
    }
    if clock:
        doc["clock"] = {"start": f"2026-11-30T{start}", "zone": "Europe/Prague"}
    if channels:
        doc["channels"] = {"ops": {"from": ["rl:agent:ops-ctl"]}, "line": {"from": ["rl:agent:line-ctl"]}}
        doc["messages"] = [{"at": {"value": str(at), "unit": "min"}, "channel": channel, "text": text, "from": sender}
                           for at, channel, text, sender in messages]
    if region:
        doc["regions"] = {"lane": {"clear": True}}
    return json.dumps(doc).encode()


def bound(mission) -> dict:
    return {p.name: BIND[p.name] for p in mission.parameters}


def hhmm(ms, start_s=9 * 3600 + 50 * 60) -> str:
    seconds = int(start_s + Decimal(ms) / 1000)
    return f"{seconds // 3600:02d}:{seconds // 60 % 60:02d}"


def simulate(src: str, name: str = "m", **world_args):
    document = compile_source(src).ir
    mission = document.mission(name)
    loaded = load_world(world(**world_args), "w.json", mission_task(mission), bound(mission))
    return document, mission, loaded, run_mission(document, mission, loaded)


def starts(result, start_s=9 * 3600 + 50 * 60) -> list[str]:
    return [hhmm(r.t_start_ms, start_s) for r in result.runs]


def codes(text: str) -> list[tuple[str, int]]:
    try:
        check(text)
    except RoboLangError as error:
        return [(d.code, d.line) for d in error.diagnostics]
    return []


def cli(*args):
    out, err = io.StringIO(), io.StringIO()
    code = main(list(args), out=out, err=err)
    return code, out.getvalue(), err.getvalue()


# -------- fixtures and snapshots --------

HEADER = re.compile(
    r"\A// RoboLang v2\.5 fixture: (?P<set>valid|invalid)\n"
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
def test_valid_fixture_passes_and_matches_its_mission_ir_snapshot(path):
    assert header(path)["ok"] and not check_file(path).warnings
    actual = to_json(compile_source(path.read_text(encoding="utf-8"), str(path)).ir)
    snapshot = SNAPSHOTS / f"{path.stem}.json"
    if UPDATE:
        snapshot.parent.mkdir(exist_ok=True)
        snapshot.write_text(actual, encoding="utf-8")
    assert actual == snapshot.read_text(encoding="utf-8").replace("\r\n", "\n")
    document = json.loads(actual)
    assert (document["ir_schema"], document["ir_schema_version"], document["task_ir_schema_version"],
            document["language_version"]) == ("robolang.mission-ir", "1.5", "1.12", "2.5")
    assert read_ir(actual.encode()) == compile_source(path.read_text(encoding="utf-8")).ir


@pytest.mark.parametrize("path", INVALID, ids=lambda p: p.stem)
def test_invalid_fixture_is_rejected_with_the_stated_code_and_line_and_makes_no_ir(path):
    stated = header(path)
    assert path.name.startswith(stated["code"].lower()) and stated["code"][1] == STAGE_DIGIT[stated["stage"]]
    with pytest.raises(RoboLangError) as caught:
        compile_source(path.read_text(encoding="utf-8"), str(path))
    assert (caught.value.code, str(caught.value.line)) == (stated["code"], stated["line"])


def test_fixture_sets_are_counted():
    assert len(VALID) == 9 and len(INVALID) == 13
    assert len(list(SNAPSHOTS.glob("*.json"))) == 9


# -------- the language (T1, T2, T4, T8) --------

def test_2_5_adds_no_reserved_word_and_the_trigger_words_are_recognised_by_position_t1():
    assert RESERVED_BY_VERSION["2.5"] == RESERVED_BY_VERSION["2.4"] == RESERVED_BY_VERSION["2.0"]
    for word in ("every", "on", "from"):
        assert word not in RESERVED_BY_VERSION["2.5"] and word not in FUTURE_RESERVED, word


def test_in_a_file_below_2_5_a_trigger_keeps_its_error_e201():
    for version in ("2.0", "2.3", "2.4"):
        for repeat in ("repeat at most 3 runs, every 60 min", "repeat every 60 min",
                       'repeat for at most 60 min, on message_received "ops"'):
            found = codes(source(repeat, version=version))
            assert [c for c, _ in found] == ["E201"], (version, repeat, found)


def test_the_trigger_is_taken_in_the_order_of_its_clause_t1():
    mission = check(source("repeat at most 3 runs, for at most 2 min, every 90 s from 09:30")).program.missions[0]
    trigger = mission.repeat.trigger
    assert (mission.repeat.max_runs.value, trigger.period.value, trigger.period.unit.value) == (3, 90, "s")
    assert trigger.start.seconds == 9 * 3600 + 30 * 60
    mission = check(source('repeat at most 2 runs, on message_received "ops" with "GO"')).program.missions[0]
    assert (mission.repeat.trigger.channel.value, mission.repeat.trigger.text.value) == ("ops", "GO")
    assert codes(source("repeat for at most 60 min, every 60 min from 10:00:30")) == []


def test_a_period_is_in_seconds_or_minutes_and_at_least_a_second_t2():
    assert codes(source("repeat at most 3 runs, every 1 s")) == []
    assert codes(source("repeat at most 3 runs, every 1.5 min")) == []
    assert codes(source("repeat at most 3 runs, every 2 h"))[0][0] == "E206"
    assert codes(source("repeat at most 3 runs, every 100 ms"))[0][0] == "E206"
    assert codes(source("repeat at most 3 runs, every 0 s"))[0][0] == "E305"
    assert codes(source("repeat at most 3 runs, every 0.999 s"))[0][0] == "E305"


def test_from_is_a_time_of_day_of_1_9_t2():
    assert codes(source("repeat at most 3 runs, every 60 min from 25:00"))[0][0] == "E105"
    assert codes(source("repeat at most 3 runs, every 60 min from 9"))[0][0] == "E201"


def test_one_trigger_and_it_comes_last_e332_t8():
    assert [c for c, _ in codes(source('repeat at most 3 runs, every 60 min, on message_received "ops"'))] == ["E332"]
    assert [c for c, _ in codes(source('repeat on message_received "ops", every 60 min'))] == ["E332"]
    assert [c for c, _ in codes(source("repeat every 60 min, at most 3 runs"))] == ["E332"]
    assert [c for c, _ in codes(source("repeat every 60 min, every 30 min"))] == ["E332"]


def test_a_trigger_is_never_a_bound_e325_t5():
    assert codes(source("repeat every 60 min from 09:00"))[0][0] == "E325"
    assert codes(source('repeat on message_received "ops"'))[0][0] == "E325"
    assert "never a bound" in str(pytest.raises(RoboLangError, check, source("repeat every 60 min")).value)
    assert codes(source("repeat every 60 min from 09:00", " until clock_time >= 13:00;")) == []
    assert codes(source("repeat every 60 min", " until region_clear lane;", extra=", region lane"))[0][0] == "E325"


def test_a_trigger_with_only_a_run_count_is_accepted_t8():
    assert codes(source('repeat at most 3 runs, on message_received "ops" with "GO"')) == []


def test_an_empty_channel_or_text_is_e307():
    assert codes(source('repeat at most 3 runs, on message_received ""'))[0][0] == "E307"
    assert codes(source('repeat at most 3 runs, on message_received "ops" with "   "'))[0][0] == "E307"


def test_a_trigger_is_only_in_a_missions_repeat_never_in_a_task():
    text = (TASK % "5 min").replace("plan {", "plan { every 60 min { move r to ward; } ") + \
        "mission m(robot r, location base, location ward) { repeat at most 2 runs { run round(r, base, ward); }; }\n"
    assert codes(text)[0][0] in ("E201", "E203")


def test_a_mission_without_a_trigger_is_unchanged_and_so_is_its_ir_keys():
    document = json.loads(to_json(compile_source(source("repeat at most 3 runs")).ir))
    assert "trigger" not in document["missions"][0]["repeat"]
    assert document["ir_schema_version"] == "1.5"


# -------- Mission IR 1.5 and the reader --------

def ir_of(repeat: str, tail: str = ";"):
    return json.loads(to_json(compile_source(source(repeat, tail)).ir))


def test_the_ir_trigger_sits_between_the_duration_and_the_until_in_source_order():
    document = ir_of("repeat for at most 120 min, every 20 min from 09:30", " until clock_time >= 13:00;")
    repeat = document["missions"][0]["repeat"]
    assert list(repeat) == ["max_duration", "trigger", "until"]
    assert repeat["trigger"] == {"kind": "every", "period": {"value": "20", "unit": "min"}, "from": "09:30:00"}
    repeat = ir_of('repeat at most 3 runs, on message_received "ops" with "GO"')["missions"][0]["repeat"]
    assert repeat["trigger"] == {"kind": "message", "channel": "ops", "text": "GO"}
    repeat = ir_of('repeat at most 3 runs, on message_received "ops"')["missions"][0]["repeat"]
    assert repeat["trigger"] == {"kind": "message", "channel": "ops"}
    assert "from" not in ir_of("repeat at most 3 runs, every 20 min")["missions"][0]["repeat"]["trigger"]


def problems(document) -> list[tuple[str, str]]:
    with pytest.raises(IRError) as caught:
        read_ir(json.dumps(document).encode())
    return [(d.code, d.pointer) for d in caught.value.diagnostics]


def test_the_reader_reads_a_trigger_back_exactly():
    for repeat in ("repeat at most 3 runs, every 90 s", "repeat for at most 60 min, every 5 min from 10:00",
                   'repeat at most 2 runs, on message_received "ops" with "GO"'):
        text = to_json(compile_source(source(repeat)).ir)
        assert to_json(read_ir(text.encode())) == text


def test_the_reader_checks_a_trigger_i114_i115_i117_i126_i205_i207_i226():
    base = ir_of("repeat at most 3 runs, every 20 min from 09:30")
    path = "/missions/0/repeat/trigger"

    def broken(change, document=base):
        document = copy.deepcopy(document)
        change(document["missions"][0]["repeat"]["trigger"])
        return problems(document)

    assert broken(lambda t: t.update(kind="at")) == [("I114", f"{path}/kind")]
    assert broken(lambda t: t["period"].update(unit="ms")) == [("I117", f"{path}/period/unit")]
    assert broken(lambda t: t["period"].update(unit="h")) == [("I117", f"{path}/period/unit")]
    assert broken(lambda t: t["period"].update(value="0")) == [("I205", f"{path}/period/value")]
    assert broken(lambda t: t["period"].update(value="0.5", unit="s")) == [("I205", f"{path}/period/value")]
    assert broken(lambda t: t.update({"from": "9:30"})) == [("I126", f"{path}/from")]
    assert broken(lambda t: t.update(channel="ops")) == [("I112", f"{path}/channel")]
    message = ir_of('repeat at most 3 runs, on message_received "ops" with "GO"')
    assert broken(lambda t: t.update(channel=""), message) == [("I207", f"{path}/channel")]
    assert broken(lambda t: t.update(text=" "), message) == [("I207", f"{path}/text")]
    assert broken(lambda t: t.pop("channel"), message) == [("I111", path)]
    unbounded = copy.deepcopy(base)
    del unbounded["missions"][0]["repeat"]["max_runs"]
    assert problems(unbounded) == [("I226", "/missions/0/repeat")]  # a trigger is not a bound


def test_a_trigger_in_an_older_mission_ir_is_i115():
    document = ir_of("repeat at most 3 runs, every 20 min")
    document["ir_schema_version"], document["language_version"] = "1.4", "2.4"
    assert problems(document) == [("I115", "/missions/0/repeat/trigger")]


# -------- the simulation (T2 to T7 and the approved points) --------

def test_every_hour_on_the_hour_until_one_t2_t6():
    src = source("repeat every 60 min from 10:00", " until clock_time >= 13:00;")
    _, _, _, result = simulate(src)
    assert (result.outcome, result.ended_by, starts(result), result.missed) == (
        "completed", "until", ["10:00", "11:00", "12:00"], ())
    assert [r.started_by.kind for r in result.runs] == ["tick"] * 3
    assert result.end_t_ms == Decimal(3 * 3600 * 1000 + 10 * MIN)  # the mission waits to 13:00 and ends there
    # starts at 12:58: the 13:00 tick finds the until true and starts nothing (T6)
    _, _, _, result = simulate(src, start="12:58:00")
    assert (result.outcome, len(result.runs)) == ("completed", 0)


def test_a_from_that_has_passed_takes_the_next_tick_never_a_run_now_t2():
    src = source("repeat every 30 min from 09:30", " until clock_time >= 11:30;")
    assert starts(simulate(src)[3]) == ["10:00", "10:30", "11:00"]
    assert starts(simulate(src, start="09:20:00")[3], 9 * 3600 + 20 * 60) == ["09:30", "10:00", "10:30", "11:00"]
    at_the_start = starts(simulate(src, start="09:30:00")[3], 9 * 3600 + 30 * 60)
    assert at_the_start == ["09:30", "10:00", "10:30", "11:00"]  # a tick at the start counts


def test_no_from_starts_the_first_run_with_the_mission_t2():
    _, _, _, result = simulate(source("repeat for at most 60 min, every 20 min"))
    assert (result.outcome, result.ended_by) == ("bounded", "duration_bound")
    assert starts(result) == ["09:50", "10:10", "10:30"]
    assert result.end_t_ms == 60 * MIN  # a tick at exactly the duration starts nothing (open point 7)


def test_a_run_still_going_at_the_next_tick_is_not_cut_the_tick_is_missed_t3():
    src = source("repeat every 30 min from 10:00", " until clock_time >= 12:00;", minutes=40)
    _, _, _, result = simulate(src)
    assert (result.outcome, starts(result), [hhmm(m.t_ms) for m in result.missed], [m.run for m in result.missed]) == (
        "completed", ["10:00", "11:00"], ["10:30", "11:30"], [1, 2])
    assert all(r.verified for r in result.runs)  # a started run is never cut
    _, _, _, result = simulate(src, start="10:47:00")
    start_s = 10 * 3600 + 47 * 60
    assert (starts(result, start_s), [hhmm(m.t_ms, start_s) for m in result.missed]) == (["11:00"], ["11:30"])


def test_a_tick_at_the_end_of_a_run_starts_the_next_and_one_at_its_start_is_its_own():
    _, _, _, result = simulate(source("repeat for at most 60 min, every 10 min", minutes=10))
    assert starts(result) == ["09:50", "10:00", "10:10", "10:20", "10:30", "10:40"]
    assert result.missed == ()


def test_no_tick_is_missed_after_the_bounds_would_stop_a_start_open_point_8():
    # the last run the count allows is long: its ticks are not missed; neither is one after the time of day of the until
    _, _, _, result = simulate(source("repeat at most 2 runs, every 10 min", minutes=25))
    assert (starts(result), [hhmm(m.t_ms) for m in result.missed]) == (["09:50", "10:20"], ["10:00", "10:10"])
    _, _, _, result = simulate(source("repeat every 10 min", " until clock_time >= 10:05;", minutes=25))
    assert ([hhmm(m.t_ms) for m in result.missed], result.outcome) == (["10:00"], "completed")


def test_a_message_starts_one_run_and_messages_during_a_run_are_queued_in_order_t4():
    src = source('repeat at most 3 runs, on message_received "ops" with "GO"', minutes=10)
    messages = [(5, "ops", "GO", "rl:agent:ops-ctl"), (8, "ops", "GO", "rl:agent:ops-ctl"),
                (40, "ops", "GO", "rl:agent:ops-ctl")]
    _, _, _, result = simulate(src, messages=messages)
    assert (result.outcome, result.ended_by, starts(result)) == ("bounded", "run_bound", ["09:55", "10:05", "10:30"])
    assert [r.started_by.t_ms for r in result.runs] == [5 * MIN, 8 * MIN, 40 * MIN]
    assert [r.started_by.sender for r in result.runs] == ["rl:agent:ops-ctl"] * 3
    assert [m.started_run for m in result.messages] == [1, 2, 3]
    # three messages back to back and a fourth after the count: three runs back to back
    _, _, _, result = simulate(src, messages=[(5, "ops", "GO", "rl:agent:ops-ctl")] * 3 + [
        (10, "ops", "GO", "rl:agent:ops-ctl")])
    assert starts(result) == ["09:55", "10:05", "10:15"] and result.messages[-1].started_run is None


def test_only_accepted_messages_start_a_run_text_sender_and_channel_t4():
    src = source('repeat for at most 60 min, on message_received "ops" with "GO"')
    messages = [(5, "ops", "WAIT", "rl:agent:ops-ctl"), (6, "ops", "go", "rl:agent:ops-ctl"),
                (7, "ops", "GO", "rl:agent:line-ctl"), (8, "line", "GO", "rl:agent:line-ctl"),
                (10, "ops", " GO ", "rl:agent:ops-ctl")]
    _, _, _, result = simulate(src, messages=messages)
    assert starts(result) == ["10:00"]  # only the last: the text is exact after trimming spaces
    assert [m.accepted for m in result.messages] == [True, True, False, True, True]  # the sender is checked per channel
    assert [m.started_run for m in result.messages] == [None, None, None, None, 1]


def test_no_text_means_any_message_on_the_channel_and_a_message_at_the_start_is_not_one():
    src = source('repeat at most 2 runs, on message_received "ops"', minutes=0)
    messages = [(0, "ops", "GO", "rl:agent:ops-ctl"), (5, "ops", "STOP", "rl:agent:ops-ctl"),
                (25, "ops", "x", "rl:agent:ops-ctl")]
    _, _, _, result = simulate(src, messages=messages)
    assert starts(result) == ["09:55", "10:15"]


def test_a_declared_channel_that_never_delivers_is_a_program_bounded_with_no_run_t7():
    src = source('repeat for at most 90 min, on message_received "line" with "TOTE READY"', minutes=2)
    for messages in ([], [(100, "line", "TOTE READY", "rl:agent:line-ctl")]):
        _, _, _, result = simulate(src, messages=messages)
        assert (result.outcome, result.ended_by, len(result.runs), result.end_t_ms) == (
            "bounded", "duration_bound", 0, 90 * MIN)
    _, _, _, result = simulate(src, messages=[(85, "line", "TOTE READY", "rl:agent:line-ctl")])
    assert (result.outcome, starts(result)) == ("bounded", ["11:15"])


def test_a_count_only_message_trigger_with_too_few_messages_ends_bounded_open_point_6():
    src = source('repeat at most 3 runs, on message_received "ops"')
    _, _, _, result = simulate(src, messages=[(5, "ops", "GO", "rl:agent:ops-ctl")])
    assert (result.outcome, result.ended_by, len(result.runs)) == ("bounded", "no_more_messages", 1)
    _, _, _, result = simulate(src)
    assert (result.outcome, result.ended_by, len(result.runs)) == ("bounded", "no_more_messages", 0)


def test_a_message_trigger_with_a_time_of_day_until_ends_completed_when_it_comes_open_point_3():
    src = source('repeat on message_received "ops"', " until clock_time >= 10:30;")
    _, _, _, result = simulate(src, messages=[(5, "ops", "GO", "rl:agent:ops-ctl")])
    assert (result.outcome, result.ended_by, len(result.runs), result.end_t_ms) == ("completed", "until", 1, 40 * MIN)


def test_the_until_is_checked_before_each_triggered_start_t6():
    src = source('repeat at most 5 runs, on message_received "ops"', " until region_clear lane;", extra=", region lane")
    document = compile_source(src).ir
    mission = document.mission("m")
    data = json.loads(world(messages=[(5, "ops", "GO", "rl:agent:ops-ctl"), (30, "ops", "GO", "rl:agent:ops-ctl")]))
    data["regions"]["lane"]["clear"] = False
    data["events"] = [{"at": {"value": "20", "unit": "min"}, "fact": "region_clear", "target": "lane", "value": True}]
    loaded = load_world(json.dumps(data).encode(), "w.json", mission_task(mission), bound(mission))
    result = run_mission(document, mission, loaded)
    assert (result.outcome, result.ended_by, len(result.runs)) == ("completed", "until", 1)  # cleared: no second


def test_a_failed_run_follows_the_policy_a_tick_inside_it_is_missed_open_point_11():
    src = source("repeat for at most 120 min, every 20 min", ";")
    document = compile_source(src).ir
    mission = document.mission("m")
    loaded = load_world(world(), "w.json", mission_task(mission), bound(mission))
    result = run_mission(document, mission, loaded, fail_runs={2})
    assert (result.outcome, result.ended_by, len(result.runs), result.failure.run) == ("failed", "run_failed", 2, 2)
    kept = source("repeat for at most 120 min, every 20 min", ";\n    on failure { continue; }")
    document = compile_source(kept).ir
    mission = document.mission("m")
    loaded = load_world(world(), "w.json", mission_task(mission), bound(mission))
    result = run_mission(document, mission, loaded, fail_runs={2})
    assert (result.outcome, len(result.runs)) == ("bounded", 6)
    assert [r.verified for r in result.runs][:3] == [True, False, True]


def test_a_retry_is_not_a_new_start_it_runs_again_at_once_reading_2():
    kept = source("repeat for at most 120 min, every 60 min", ";\n    on failure { retry 1; }")
    document = compile_source(kept).ir
    mission = document.mission("m")
    loaded = load_world(world(), "w.json", mission_task(mission), bound(mission))
    result = run_mission(document, mission, loaded, fail_runs={1})
    assert [r.started_by.kind for r in result.runs][:3] == ["tick", "retry", "tick"]
    assert [r.attempt for r in result.runs][:3] == [1, 2, 1]


def test_two_run_lines_take_turns_one_per_start_reading_1():
    src = (TASK % "5 min") + (
        "mission m(robot r, location base, location ward) {\n    repeat at most 4 runs, every 30 min {\n"
        "        run round(r, base, ward);\n        run round(r, base, ward);\n    };\n}\n")
    _, _, _, result = simulate(src)
    assert (starts(result), [r.line for r in result.runs]) == (["09:50", "10:20", "10:50", "11:20"], [1, 2, 1, 2])


def test_the_worlds_events_apply_while_the_mission_waits():
    src = source("repeat at most 2 runs, every 60 min", ";")
    document = compile_source(src).ir
    mission = document.mission("m")
    data = json.loads(world())
    data["events"] = [{"at": {"value": "30", "unit": "min"}, "fact": "robot_ready", "target": "spot1", "value": False}]
    loaded = load_world(json.dumps(data).encode(), "w.json", mission_task(mission), bound(mission))
    assert loaded.events and len(run_mission(document, mission, loaded).events_applied) == 1


# -------- what fails before any run (T8, point 5) --------

def failure(src: str, **world_args):
    _, _, _, result = simulate(src, **world_args)
    return result.outcome, result.ended_by, result.failure.code, len(result.runs)


def test_an_undeclared_channel_fails_before_any_run_s011_t8():
    src = source('repeat for at most 60 min, on message_received "dispatch" with "GO"')
    assert failure(src) == ("failed", "undeclared_channel", "S011", 0)
    assert failure(src, channels=False) == ("failed", "undeclared_channel", "S011", 0)  # no channels declares none


def test_a_time_trigger_in_a_world_with_no_clock_fails_before_any_run_s237():
    assert failure(source("repeat at most 3 runs, every 60 min"), clock=False) == ("failed", "no_clock", "S237", 0)


def test_a_from_that_is_not_before_the_until_fails_before_any_run_s403():
    for text in ("repeat every 30 min from 14:00", "repeat every 30 min from 12:00"):
        assert failure(source(text, " until clock_time >= 12:00;")) == ("failed", "cannot_start", "S403", 0), text
    ok = simulate(source("repeat every 30 min from 12:00", " until clock_time > 12:00;"), start="11:00:00")[3]
    assert (ok.outcome, len(ok.runs)) == ("completed", 1)  # `>` holds a millisecond after: the 12:00 tick starts
    or_ = source("repeat every 30 min from 14:00", " until region_clear lane or clock_time >= 12:00;",
                 extra=", region lane")
    assert failure(or_)[2] == "S403"
    assert simulate(source("repeat every 30 min from 11:00", " until clock_time >= 12:00;"))[3].outcome == "completed"
    # a `from` that is before the until but already past is not an error: the clock decides
    late = simulate(source("repeat every 60 min from 10:00", " until clock_time >= 13:00;"), start="12:58:00")[3]
    assert (late.outcome, len(late.runs)) == ("completed", 0)


def test_a_round_that_cannot_fit_the_duration_fails_s401_before_any_run():
    src = source("repeat for at most 20 min, every 10 min", minutes=30)
    assert failure(src) == ("failed", "cannot_fit", "S401", 0)


# -------- the record (T4, T10, reading 12) --------

def record_of(src: str, **world_args):
    document, mission, loaded, result = simulate(src, **world_args)
    return to_mission_record(result, document=document, run_id="sim-x", source_sha256="a" * 64,
                             world_sha256="b" * 64, seed="0", world_schema_version=loaded.schema_version,
                             world_clock=loaded.clock)


def test_the_mission_record_1_5_lists_each_start_its_cause_and_the_missed_ticks_t10():
    record = record_of(source("repeat every 30 min from 10:00", " until clock_time >= 12:00;", minutes=40))
    assert (record["mission_record_schema_version"], record["inputs"]["language_version"]) == ("1.5", "2.5")
    assert (record["inputs"]["ir_schema_version"], record["inputs"]["task_ir_schema_version"]) == ("1.5", "1.12")
    assert [r["t_start_ms"] for r in record["runs"]] == ["600000", "4200000"]
    assert [r["started_by"] for r in record["runs"]] == [{"kind": "tick", "t_ms": "600000"},
                                                          {"kind": "tick", "t_ms": "4200000"}]
    assert record["missed"] == [{"t_ms": "2400000", "during_run": 1}, {"t_ms": "6000000", "during_run": 2}]
    assert list(record["runs"][0])[:8] == ["index", "line", "attempt", "task_name", "run_id", "t_start_ms", "t_end_ms",
                                           "until"] and list(record["runs"][0])[8] == "started_by"
    assert record["mission"]["repeat"]["trigger"]["kind"] == "every"


def test_the_record_names_the_message_that_started_each_run_and_each_message_its_run_t4_t10():
    messages = [(5, "ops", "GO", "rl:agent:ops-ctl"), (6, "ops", "NO", "rl:agent:ops-ctl")]
    record = record_of(source('repeat at most 2 runs, on message_received "ops" with "GO"'), messages=messages)
    assert record["runs"][0]["started_by"] == {"kind": "message", "t_ms": "300000", "channel": "ops", "text": "GO",
                                               "from": "rl:agent:ops-ctl"}
    assert [(m["text"], m.get("started_run")) for m in record["messages"]] == [("GO", 1), ("NO", None)]
    assert "missed" not in record  # a message trigger has no ticks


def test_a_mission_without_a_trigger_writes_no_new_keys_apart_from_the_version():
    record = record_of(source("repeat at most 2 runs"))
    assert record["mission_record_schema_version"] == "1.5" and "missed" not in record
    assert all("started_by" not in r for r in record["runs"])


def test_the_run_of_a_mission_is_deterministic_and_the_record_is_ascii():
    one = json.dumps(record_of(source("repeat for at most 60 min, every 10 min")), sort_keys=True)
    assert one == json.dumps(record_of(source("repeat for at most 60 min, every 10 min")), sort_keys=True)
    assert one.isascii()


# -------- the command line --------

def test_cli_validate_inspect_and_simulate_a_trigger_mission(tmp_path):
    rob, world_file = tmp_path / "m.rob", tmp_path / "w.json"
    rob.write_text(source("repeat every 60 min from 10:00", " until clock_time >= 13:00;", name="hourly"),
                   encoding="utf-8")
    data = json.loads(world())
    data["tasks"] = {"hourly": {"bindings": {k: BIND[k] for k in ("r", "base", "ward")}}}
    world_file.write_text(json.dumps(data), encoding="utf-8")
    code, out, err = cli("validate", str(rob))
    assert code == 0 and "valid RoboLang 2.5" in out, err
    code, out, err = cli("inspect", str(rob))
    assert code == 0 and "trigger: every 60 min from 10:00:00" in out, err
    code, out, err = cli("simulate", str(rob), "--world", str(world_file), "--mission", "hourly")
    assert code == 0 and "completed (until; 3 task runs, 3 verified)" in err, err
    record = json.loads(out)
    assert [r["started_by"]["kind"] for r in record["runs"]] == ["tick"] * 3
    code, ir_text, _ = cli("inspect", str(rob), "--json")
    ir_path = tmp_path / "m.json"
    ir_path.write_text(ir_text, encoding="utf-8")
    code, out, err = cli("simulate", "--ir", str(ir_path), "--world", str(world_file), "--mission", "hourly")
    assert code == 0 and json.loads(out)["runs"][2]["started_by"]["t_ms"] == "7800000", err


def test_a_trigger_failure_is_explained_on_the_summary_line(tmp_path):
    rob, world_file = tmp_path / "m.rob", tmp_path / "w.json"
    rob.write_text(source("repeat every 30 min from 14:00", " until clock_time >= 12:00;", name="late"),
                   encoding="utf-8")
    data = json.loads(world())
    data["tasks"] = {"late": {"bindings": {k: BIND[k] for k in ("r", "base", "ward")}}}
    world_file.write_text(json.dumps(data), encoding="utf-8")
    code, out, err = cli("simulate", str(rob), "--world", str(world_file), "--mission", "late")
    assert code == 4 and "(S403)" in err and "no run can ever start" in err, err


def test_delegate_and_export_goal_still_refuse_a_mission_with_a_trigger_x607(tmp_path):
    rob, world_file = tmp_path / "m.rob", tmp_path / "w.json"
    rob.write_text(source("repeat at most 3 runs, every 20 min", name="hourly"), encoding="utf-8")
    world_file.write_bytes(world())
    code, out, err = cli("export-goal", str(rob), "--world", str(world_file), "--from", "rl:agent:p",
                         "--mission", "hourly")
    assert (code, out) == (6, "") and "error[X607]" in err
    code, out, err = cli("delegate", str(rob), "--world", str(world_file), "--from", "rl:agent:p",
                         "--to", "rl:robot:tug1", "--task", "hourly")
    assert (code, out) == (6, "") and "error[X607]" in err


def test_version_shows_language_2_5_and_mission_ir_1_5(capsys):
    code, _, _ = cli("--version")
    out = capsys.readouterr().out
    assert code == 0
    assert "2.5, 2.6, 2.7, 2.8, 2.9, 2.10, 2.11, 2.12 and 2.13" in out
    assert "1.12, 1.13, 1.14, 1.15, 1.16, 1.17, 1.18, 1.19 and 1.20" in out
    assert "1.6, 1.7, 1.8, 1.9, 1.10, 1.11, 1.12 and 1.13)" in out


# -------- the specification, the grammar, the economy and the safety case --------

def test_every_new_code_is_in_the_specification_tables():
    table = set(re.findall(r"^\| \*{0,2}`((?:[EISX]\d{3})(?:`, `[EISX]\d{3})*)`\*{0,2} \|", SPEC, re.MULTILINE))
    listed = {code for row in table for code in row.split("`, `")}
    assert {"E332", "S403", "E325", "S011", "S237", "S401", "S402", "E305", "E307", "E206"} <= listed
    assert "`S403`" in SIM_SPEC and "`E332`" in SPEC


def test_the_grammar_file_says_what_2_5_cannot_say_t11():
    """The grammar file is the grammar-only prompt: it must say what 2.5 cannot (T11) and what to keep."""
    grammar = (ROOT / "spec" / "grammar-v2.5.ebnf").read_text(encoding="utf-8")
    for phrase in ("interrupts", "G-INTERRUPT", "the moment", "even in the middle of a round", "self-state", "G-DETECT",
                   "schedules across days", "G-DATE", "no bound", "G-UNBOUNDED", "NEVER a bound", "inexpressible",
                   "wait 60 min between rounds", "is NOT a trigger", "missed", "queued", "infeasible", "S011", "S403"):
        assert phrase in grammar, phrase
    assert grammar.isascii() and "grammar-v2.4.ebnf" in grammar


def test_the_economy_no_statement_one_clause_two_forms_no_reserved_word_no_world_field():
    from robolang import tokens
    from robolang.sim import world as world_module
    assert tokens.RESERVED_V2_0 == RESERVED_BY_VERSION["2.5"]
    assert tokens.STATEMENTS_V1_8 == ("move", "grasp", "place", "inspect", "wait", "communicate", "measure", "do")
    assert (tokens.TRIGGER_EVERY, tokens.TRIGGER_ON, tokens.TRIGGER_PERIOD_UNITS) == ("every", "on", ("s", "min"))
    assert world_module.WORLD_SCHEMA_VERSIONS[-1] == "1.14"  # 2.5: no new world file, no new field (1.10 is 2.9)


def test_no_dataclass_of_the_triggers_has_a_mutable_default_python_3_11():
    from robolang import ir, nodes
    from robolang.sim import messages, mission, trigger
    for module in (trigger, mission, messages, nodes, ir):
        for item in vars(module).values():
            if dataclasses.is_dataclass(item) and isinstance(item, type):
                for f in dataclasses.fields(item):
                    if f.default is not dataclasses.MISSING:
                        hash(f.default)


def test_the_safety_case_has_hazard_h29_and_its_controls_t10():
    text = (ROOT / "docs" / "safety-case-draft.md").read_text(encoding="utf-8")
    assert "| H29 | A trigger starts a robot when nobody nearby expects it |" in text
    for control in ("started_by", "missed", "approval", "S011", "never cut"):
        assert control in text.split("| H29 |")[1].split("\n")[0], control
    assert text.count("| H29 |") == 1  # (later hazards may follow: H30, Isaac OS, decision 0051)


def test_a_long_run_of_ticks_is_linear_not_a_walk_of_paths():
    """One tick per second for the most the cap allows: 1000 runs, in a moment, with every missed tick listed."""
    import time
    began = time.perf_counter()
    _, _, _, result = simulate(source("repeat for at most 600 min, every 1 s", minutes=0))
    assert len(result.runs) == 1000 and time.perf_counter() - began < 20
    _, _, _, result = simulate(source("repeat for at most 600 min, every 1 s", minutes=3))
    assert len(result.runs) == 200 and len(result.missed) == 200 * 179  # 3-minute runs: 179 ticks inside each
