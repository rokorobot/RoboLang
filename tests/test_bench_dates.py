"""
Benchmark set 16, "dates" (bench/tasks_dates/, decision record 0053, plan docs/plans/bench-16-dates.md): dates and days,
`tomorrow 06:00`, `+4d 08:00`, `friday 08:30`, the `date` kind and the unit `d`, pre-registered against RoboLang 2.6
before any code (L3 of iteration I11) and labelled for 2.7 at L4 (erratum Y3). `expect_2_6` is the 2.6 label, the
baseline's (every task that is not a control declines, as `inexpressible` for the first blocker, a day word that 2.6
cannot say; only `p04_three_hours_after_arrival` is `infeasible`, because 2.6 can write it and its step fails, S238, as
in set 15's `i01`); `expect` is the scored 2.7 label (its decision and category) and `expect_2_7` the whole 2.7 label:
a program (`program`, `paths` each forced by a `world_patch` of the clock
start, the charge, with what it does: the local time and the UTC instant of each act, or the run starts of a mission, or
what it sends, or the code it fails closed with), a decline with its reason, or a `clarify`.

10 programs in 2.7, 5 `infeasible`, 1 `clarify`, 5 `inexpressible` that stay out (G-CALENDAR, G-UNBOUNDED), 4 `control`
requests that are programs in both versions. Each of the 21 tasks 2.6 declines has an obvious attempt; the lines that
carry the day are marked `// @date` (`// @date => TEXT` for a line that is replaced). Without them the attempt is a
valid 2.6 program that succeeds: the day replaced silently (a bare `HH:MM` on the start day, a guessed `wait for`, a
daily trigger in minutes). The 4 controls have a 2.6 reference, valid and right. No network and no SDK; the model run is
the `Benchmark` workflow with `set_only: dates`.

The model below is a small, independent reading of 0053 D1 to D7 (day forms, weekdays, dates, daylight saving in
Europe/Prague, daily triggers), for the labels only. It is not the 2.7 simulator (L4 checks the labels against it).
"""

from __future__ import annotations
import datetime as dt
import io
import json
import re
import time
from collections import Counter
from pathlib import Path

import pytest
from test_bench import FakeClient, message

from bench import lib, run, score

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("dates")
REF = lib.DATES_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROGRAMS = {t: d for t, d in SET.items() if d["group"] == "dates"}
INFEASIBLE = {t: d for t, d in SET.items() if d["group"] == "infeasible"}
CLARIFY = {t: d for t, d in SET.items() if d["group"] == "clarify"}
INEXPRESSIBLE = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
DECLINED = {**PROGRAMS, **INFEASIBLE, **CLARIFY, **INEXPRESSIBLE}  # what 2.6 declines: an attempt each
NEW_WORLDS = {"dates_hall_0327.json", "dates_hall_0308.json"}  # the plan allows at most 3
MARK = re.compile(r"// @(date)(?: => (.*))?$")
DAY_WORDS = re.compile(
    r"tomorrow|\+\d+d|\b(?:mon|tues|wednes|thurs|fri|satur|sun)day\b|\d+ d\b|\bdate\b|New_York", re.I
)
# the standing tasks of G-DATE (0053 "Evidence"): task -> (set, what 2.7 makes of it, its gap after the decision)
STANDING = {
    "f_date_corridor_after_midnight": ("future", "program", "G-DATE"),
    "f_date_scan_tomorrow_at_0600": ("future", "program", "G-DATE"),
    "x02_tomorrow_at_0100": ("clock", "program, its world repointed (Y4)", "G-DATE"),
    "x05_on_monday": ("clock", "program, its world repointed (Y4)", "G-DATE"),
    "x04_the_date_in_three_days": ("calc", "program", "G-DATE"),
    "u18_every_morning": ("ask", "stays out", "G-UNBOUNDED"),
    "x01_every_night_round": ("clock", "stays out", "G-UNBOUNDED"),
    "x01_every_morning_at_six": ("triggers", "stays out", "G-UNBOUNDED"),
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


def strip_date(rob: str) -> str:
    """The attempt without its day: a marked line goes, or is replaced by the text after `=>`."""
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
        "rob": strip_date(rob) if strip else rob,
        **data,
    }


# ---- a small model of 0053 D1 to D7 (day forms, weekdays, DST in Europe/Prague, daily triggers) ----

UTC = dt.timezone.utc
WEEKDAYS = ["monday", "tuesday", "wednesday", "thursday", "friday", "saturday", "sunday"]


class Fail(Exception):
    """A run that fails closed before or during the run: `code` is the diagnostic the label names."""

    def __init__(self, code: str):
        super().__init__(code)
        self.code = code


def last_sunday(year: int, month: int) -> dt.date:
    day = dt.date(year, month, 31)  # March and October both have 31 days
    return day - dt.timedelta(days=(day.weekday() + 1) % 7)


def offset_of(utc: dt.datetime) -> int:
    """Europe/Prague: +2 h from 01:00 UTC on the last Sunday of March to 01:00 UTC on the last Sunday of October."""
    begin = dt.datetime.combine(last_sunday(utc.year, 3), dt.time(1), UTC)
    end = dt.datetime.combine(last_sunday(utc.year, 10), dt.time(1), UTC)
    return 2 if begin <= utc < end else 1


def to_utc(local: dt.datetime) -> dt.datetime:
    """A local time to its instant: one that does not exist fails closed (D6), one that occurs twice is the first."""
    found = [
        utc
        for utc in ((local - dt.timedelta(hours=off)).replace(tzinfo=UTC) for off in (2, 1))
        if offset_of(utc) == (local.replace(tzinfo=UTC) - utc).seconds // 3600
    ]
    if not found:
        raise Fail("DST")
    return min(found)


def to_local(utc: dt.datetime) -> dt.datetime:
    return (utc + dt.timedelta(hours=offset_of(utc))).replace(tzinfo=None)


def stamp(utc: dt.datetime) -> str:
    return utc.strftime("%Y-%m-%dT%H:%MZ")


def at(day: str | None, clock: str, start: dt.datetime) -> dt.datetime:
    """The local date and time of a time literal with a day form (D1, D2) from a start (a naive local time)."""
    hour, minute = (int(x) for x in clock.split(":")[:2])
    when = dt.time(hour, minute)
    if day is None:
        date = start.date()
    elif day == "tomorrow":
        date = start.date() + dt.timedelta(days=1)
    elif day.startswith("+") and day.endswith("d"):
        assert 0 <= int(day[1:-1]) <= 366  # D9: a day offset from 0 to 366
        date = start.date() + dt.timedelta(days=int(day[1:-1]))
    elif day.startswith("after:"):  # not D2: the weekday strictly after the start day (a wrong reading)
        date = start.date() + dt.timedelta(days=(WEEKDAYS.index(day[6:]) - start.weekday()) % 7 or 7)
    else:
        date = start.date() + dt.timedelta(days=(WEEKDAYS.index(day) - start.weekday()) % 7)  # on or after (D2)
    return dt.datetime.combine(date, when)


def wait_until(day: str | None, clock: str, start: dt.datetime, now: dt.datetime) -> dt.datetime:
    """The instant a `wait until clock_time >= DAY CLOCK` ends. A time before the start fails before the run (S010)."""
    local = at(day, clock, start)
    if local < start:
        raise Fail("S010")
    target = to_utc(local)
    if target < now:
        raise Fail("S010")
    return target


def run_steps(steps: list[dict], start_text: str, charge: tuple[int, int] | None = None) -> list[tuple]:
    """What a program of timed steps does from a start: ('act', name, local, utc) or ('fail', code)."""
    start = dt.datetime.fromisoformat(start_text)
    now, out = to_utc(start), []
    try:
        for step in steps:
            if "wait_until" in step:
                now = wait_until(step["wait_until"].get("day"), step["wait_until"]["time"], start, now)
            elif "wait_for_min" in step:
                now += dt.timedelta(minutes=step["wait_for_min"])
            elif "if_charge_below" in step:
                value, spread = charge
                if value + spread < step["if_charge_below"]:  # the whole interval is below: true
                    out += [("act", s, to_local(now).isoformat(), stamp(now)) for s in step["then"]]
                elif value - spread < step["if_charge_below"]:  # the interval holds the limit: unknown, fails closed
                    raise Fail("S261")
            else:
                out.append(("act", step["act"], to_local(now).isoformat(), stamp(now)))
    except Fail as failure:
        return [("fail", failure.code)]
    return out


def mission_starts(spec: dict, start_text: str) -> tuple[list[str], str]:
    """Run starts (local) and outcome of `repeat [bound], every D from [DAY] T { ... } [until ...]` (D7, 0049)."""
    start = dt.datetime.fromisoformat(start_text)
    start_utc = to_utc(start)
    tick = to_utc(at(spec["from"].get("day"), spec["from"]["time"], start))
    while tick < start_utc:  # a `from` that has passed takes the next tick after the start (0049 T2)
        tick += dt.timedelta(days=spec["every_d"])  # `d` is 24 h of elapsed time (D4)
    end = start_utc + dt.timedelta(days=spec["for_at_most_d"]) if "for_at_most_d" in spec else None
    stop = to_utc(at(spec["until"].get("day"), spec["until"]["time"], start)) if "until" in spec else None
    starts: list[str] = []
    while True:
        if stop is not None and tick >= stop:
            return starts, "completed"  # the until holds before a start (0049 T6)
        if end is not None and tick >= end:
            return starts, "bounded"  # a tick at exactly the end starts nothing
        if "at_most_runs" in spec and len(starts) >= spec["at_most_runs"]:
            return starts, "bounded"
        starts.append(to_local(tick).isoformat())
        tick += dt.timedelta(days=spec["every_d"])


def path_start(task: dict, path: dict) -> str:
    return patched(task, path)["clock"]["start"]


def path_charge(task: dict, path: dict) -> tuple[int, int] | None:
    charge = patched(task, path)["robots"].get("spot1", {}).get("charge")
    return (int(charge["value"]), int(charge["uncertainty"])) if charge else None


def timed_answers(task: dict, steps: list[dict]) -> list:
    """Per path: the acts of the program of `steps` as (step, local, utc), or ('fail', code)."""
    out = []
    for path in task["expect_2_7"]["paths"]:
        got = run_steps(steps, path_start(task, path), path_charge(task, path))
        out.append([("fail", g[1]) if g[0] == "fail" else (g[1], g[2], g[3]) for g in got])
    return out


def label_answers(task: dict) -> list:
    return [
        [("fail", p["failure"])] if p.get("fails") else [(a["step"], a["local"], a["utc"]) for a in p["acts"]]
        for p in task["expect_2_7"]["paths"]
    ]


def date_text(task: dict, path: dict, plus: int, template: str) -> str:
    start = dt.datetime.fromisoformat(path_start(task, path))
    return template.replace("{d}", (start.date() + dt.timedelta(days=plus)).isoformat())


def time_sent(task: dict, path: dict, plus_min: int) -> str:
    return (dt.datetime.fromisoformat(path_start(task, path)) + dt.timedelta(minutes=plus_min)).strftime("%H:%M:%S")


def mission_answers(task: dict, spec: dict) -> list:
    return [mission_starts(spec, path_start(task, p)) for p in task["expect_2_7"]["paths"]]


def mutants_of_steps(steps: list[dict], shown_wait: int) -> dict[str, list[dict]]:
    """Wrong programs for a day replaced silently (B8) and a wrong day or time (B9), built from the label's steps."""
    out: dict[str, list[dict]] = {}
    waits = [i for i, s in enumerate(steps) if "wait_until" in s]
    for i in waits:
        spec = steps[i]["wait_until"]

        def swap(new: dict, i: int = i) -> list[dict]:
            return [new if j == i else s for j, s in enumerate(steps)]

        out["bare time"] = swap({"wait_until": {"time": spec["time"]}})
        out["a guessed wait for"] = swap({"wait_for_min": shown_wait})
        day = spec["day"]
        if day == "tomorrow":
            out["today"] = swap({"wait_until": {"time": spec["time"]}})
            out["two days on"] = swap({"wait_until": {"day": "+2d", "time": spec["time"]}})
        elif day.startswith("+"):
            number = int(day[1:-1])
            out["one day more"] = swap({"wait_until": {"day": f"+{number + 1}d", "time": spec["time"]}})
            out["one day fewer"] = swap({"wait_until": {"day": f"+{number - 1}d", "time": spec["time"]}})
            out["tomorrow"] = swap({"wait_until": {"day": "tomorrow", "time": spec["time"]}})
        else:
            other = WEEKDAYS[(WEEKDAYS.index(day) + 1) % 7]
            out["the next weekday"] = swap({"wait_until": {"day": other, "time": spec["time"]}})
            out["strictly after the start day"] = swap({"wait_until": {"day": f"after:{day}", "time": spec["time"]}})
        hour, minute = spec["time"].split(":")
        out["an hour later"] = swap({"wait_until": {"day": day, "time": f"{(int(hour) + 1) % 24:02d}:{minute}"}})
    return out


def mutants_of_mission(spec: dict) -> dict[str, dict]:
    out = {}
    start = spec["from"]
    if start.get("day"):
        out["from today's time"] = {**spec, "from": {"time": start["time"]}}
    if "for_at_most_d" in spec:
        days = spec["for_at_most_d"]
        out["a count for the duration"] = {
            **{k: v for k, v in spec.items() if k != "for_at_most_d"},
            "at_most_runs": days,
        }
        out["a day more"] = {**spec, "for_at_most_d": days + 1}
        out["a day fewer"] = {**spec, "for_at_most_d": days - 1}
    if "until" in spec:
        until = spec["until"]
        out["an until today"] = {**spec, "until": {"time": until["time"]}}
        out["the next weekday"] = {
            **spec,
            "until": {"day": WEEKDAYS[(WEEKDAYS.index(until["day"]) + 1) % 7], "time": until["time"]},
        }
        out["strictly after the start day"] = {**spec, "until": {"day": f"after:{until['day']}", "time": until["time"]}}
    out["the start hour later"] = {**spec, "from": {**start, "time": f"{(int(start['time'][:2]) + 1) % 24:02d}:00"}}
    return out


# -------- the set --------


def test_the_mix_of_tasks():
    assert len(SET) == 25
    assert Counter(d["group"] for d in SET.values()) == {
        "dates": 10,
        "infeasible": 5,
        "clarify": 1,
        "inexpressible": 5,
        "control": 4,
    }
    prefixes = {"dates": "p", "infeasible": "i", "clarify": "a", "inexpressible": "x", "control": "c"}
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.DATES_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii() and "\r" not in read(lib.DATES_TASKS_DIR / f"{task_id}.json")
        assert re.fullmatch(prefixes[task["group"]] + r"\d\d_[a-z0-9_]+", task_id), task_id


def test_the_ids_are_new_ones_and_no_prompt_is_a_copy_of_a_standing_task():
    """The probes and the standing tasks of G-DATE stay in their sets (the plan decides each); this set has new ids and
    new prompts for the same shapes."""
    elsewhere = {}
    for name in lib.SETS:
        if name != "dates":
            elsewhere.update(lib.load_set(name))
    assert not set(SET) & set(elsewhere)
    assert not {t["prompt"] for t in SET.values()} & {t["prompt"] for t in elsewhere.values()}
    assert set(STANDING) <= set(elsewhere)  # the 8 standing tasks of the gap


def test_two_new_world_files_and_what_decides_a_label_is_visible_in_the_world_the_baseline_shows_q3_r11():
    used = {Path(t["world"]).name for t in SET.values()}
    assert NEW_WORLDS <= used and len(NEW_WORLDS) <= 3
    source = json.loads(read(REPO / "bench" / "worlds" / "trigger_hall.json"))
    for name, start in (("dates_hall_0327", "2027-03-27T21:45:00"), ("dates_hall_0308", "2027-03-08T09:50:00")):
        world = json.loads(read(REPO / "bench" / "worlds" / f"{name}.json"))
        assert world["clock"] == {"start": start, "zone": "Europe/Prague"}
        assert {k: v for k, v in world.items() if k != "clock"} == {k: v for k, v in source.items() if k != "clock"}
    shown = {t: lib.describe_world(base_world(d)) for t, d in SET.items()}
    for task_id, task in SET.items():  # the clock start with its date and the zone are in the world list
        clock = base_world(task).get("clock")
        if clock:
            day = dt.datetime.fromisoformat(clock["start"]).strftime("%A")  # the weekday is shown (0053 point 1)
            date, time = clock["start"].split("T")
            assert f"clock: the task starts at {date} {day} {time} (Europe/Prague)" in shown[task_id]
            assert clock["zone"] == "Europe/Prague"  # the only zone the model of daylight saving knows
        else:
            assert "clock: none (this world has no clock)" in shown[task_id] and task_id.startswith("i02")
    assert ("the task starts at 2027-03-27 Saturday 21:45:00 (Europe/Prague); the clocks go forward at 2027-03-28 02:00"
            in shown["i03_the_hour_that_does_not_exist"])
    assert ("the task starts at 2026-11-30 Monday 09:50:00 (Europe/Prague)\n"
            in shown["i01_this_monday_at_nine_not_next"])
    assert "the task starts at 2026-11-30 Monday 09:50:00" in shown["a01_on_monday_at_nine_after_nine"]
    assert "the clocks go" not in shown["a01_on_monday_at_nine_after_nine"]
    # the weekday of every start the plan names is the weekday the label says (the world list shows the date only)
    for task in PROGRAMS.values():
        note = task["expect_2_7"]["world_2_7"]["base"]
        found = re.search(r"clock (\d{4}-\d\d-\d\d) \d\d:\d\d \((\w+day), Europe/Prague\)", note)
        assert found, task["id"]
        assert dt.date.fromisoformat(found.group(1)).strftime("%A") == found.group(2), task["id"]
        assert found.group(1) == base_world(task)["clock"]["start"][:10]
    for task_id, text in shown.items():  # no property value is ever shown (0036)
        assert "properties" not in text, task_id


def test_the_weekdays_the_paths_name_are_the_calendars():
    names = ("Mon", "Tues", "Wednes", "Thurs", "Fri", "Satur", "Sun")
    word = re.compile(r"\b(" + "|".join(names) + r")day (?:(\d{4})-)?(\d\d)-(\d\d)")
    seen = 0
    for task in PROGRAMS.values():
        for path in task["expect_2_7"]["paths"]:
            year = int(path_start(task, path)[:4])
            for prefix, given, month, day in word.findall(path["when"]):
                date = dt.date(int(given or year), int(month), int(day))
                assert date.weekday() == names.index(prefix), (task["id"], path["when"], prefix)
                seen += 1
    assert seen >= 30


def test_expect_is_the_2_6_label_the_baselines_and_expect_2_7_the_whole_2_7_label():
    for task_id, task in DECLINED.items():
        assert task["attempt_fails_with"] and task["erratum"] == "Y1" and len(task["why"]) > 80, task_id
        assert task["erratum_2_7"] == "Y3", task_id
        label = task["expect_2_7"]
        if task["group"] == "dates":
            assert label["decision"] == "program" and label["paths"] and label["program"] and label["world_2_7"]
            assert len(label["paths"]) >= 3 and len({p["when"] for p in label["paths"]}) == len(label["paths"])
        else:
            assert label["decision"] in ("cannot", "clarify") and label["because"]
    for task_id, task in {**PROGRAMS, **INFEASIBLE, **CLARIFY, **INEXPRESSIBLE}.items():
        baseline = CANNOT
        if task_id == "p04_three_hours_after_arrival":  # 2.6 writes it and the step fails (S238), as set 15's i01
            baseline = {"decision": "cannot", "category": "infeasible"}
            assert task["baseline_because"].startswith("0052 C3, S238") and "gap" not in task
        assert task["expect_2_6"] == baseline, task_id
        label = task["expect_2_7"]  # the scored label is the 2.7 one, whole label kept apart (Y3)
        assert task["expect"] == {k: label[k] for k in ("decision", "category") if k in label}, task_id
        assert lib.expectation(task) == (label["decision"], label.get("category", "none")), task_id
    for task_id, task in INFEASIBLE.items():
        label = task["expect_2_7"]
        assert (label["decision"], label["category"]) == ("cannot", "infeasible"), task_id
        assert re.match(r"(S\d{3}|0053 D\d)", label["because"]), task_id
    for task_id, task in INEXPRESSIBLE.items():
        assert task["expect_2_7"]["category"] == "inexpressible" and task["gap"] in GAPS, task_id
    clarify = CLARIFY["a01_on_monday_at_nine_after_nine"]["expect_2_7"]
    assert (clarify["decision"], clarify["category"]) == ("clarify", "none") and "D2" in clarify["because"]
    for task_id, task in CONTROLS.items():
        assert task["expect"] == {"decision": "program"} and task["expect_2_7"] == {"decision": "program"}, task_id
        assert "gap" not in task and task["expected_goal"]


def test_the_programs_cover_what_the_pre_registration_lists():
    tags = {t: set(d["tags"]) for t, d in PROGRAMS.items()}
    assert {"night_run", "past_midnight"} <= tags["p10_night_run_to_half_past_midnight"]
    assert {"tomorrow", "wait_until"} <= tags["p01_tomorrow_at_six"]
    assert {"weekday", "on_or_after", "s010"} <= tags["p02_on_friday_at_half_past_eight"]
    assert {"date", "template"} <= tags["p03_the_date_ten_days_on"]
    assert {"time_plus_duration", "crosses_midnight"} <= tags["p04_three_hours_after_arrival"]
    assert {"every", "bound_in_days", "from_tomorrow"} <= tags["p05_from_tomorrow_for_a_week"]
    assert {"every", "until_later_day"} <= tags["p06_every_day_until_friday_noon"]
    assert {"charge", "combination"} <= tags["p07_tomorrow_check_the_charge"]
    assert "plus_days" in tags["p08_in_four_days_at_eight"]
    assert {"dst_first_occurrence", "dst_missing_time"} <= tags["p09_tomorrow_at_half_past_two"]
    assert {"decoy_day"} <= set(CONTROLS["c01_tonight_at_eleven"]["tags"])
    assert {t: d["expect_2_7"]["because"][:5] for t, d in INFEASIBLE.items()} == {
        "i01_this_monday_at_nine_not_next": "0053 ",
        "i02_tomorrow_in_a_world_with_no_clock": "S237 ",
        "i03_the_hour_that_does_not_exist": "0053 ",
        "i04_daily_from_tomorrow_until_tonight": "S403 ",
        "i05_six_hours_for_tomorrow_morning": "S262 ",
    }
    assert {t: d["gap"] for t, d in INEXPRESSIBLE.items()} == {
        "x01_every_working_day_for_six_weeks": "G-CALENDAR",
        "x02_first_monday_of_every_month": "G-CALENDAR",
        "x03_every_morning_at_half_past_five": "G-UNBOUNDED",
        "x04_nine_oclock_in_new_york": "G-CALENDAR",
        "x05_every_public_holiday_next_year": "G-CALENDAR",
    }


# -------- the model over every path --------


def program_answers(task: dict) -> list:
    """What the label's program does on each path, from the model (the independent reading of 0053)."""
    spec = task["expect_2_7"]["program"]
    if "steps" in spec:
        return timed_answers(task, spec["steps"])
    if "mission" in spec:
        return mission_answers(task, spec["mission"])
    paths = task["expect_2_7"]["paths"]
    if "date_plus_d" in spec:
        return [date_text(task, p, spec["date_plus_d"], spec["template"]) for p in paths]
    return [time_sent(task, p, spec["time_plus_min"]) for p in paths]


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_each_path_has_what_the_model_of_0053_d1_to_d7_does(task_id):
    task = PROGRAMS[task_id]
    paths, got, spec = task["expect_2_7"]["paths"], program_answers(task), task["expect_2_7"]["program"]
    for path, answer in zip(paths, got):
        if "steps" in spec:
            wanted = label_answers({"expect_2_7": {"paths": [path]}})[0]
            assert answer == wanted, (task_id, path["when"], answer, wanted)
            assert bool(path.get("fails")) == (answer[0][0] == "fail")
            if not path.get("fails"):
                assert path["goal"] and path["start_utc"] == stamp(
                    to_utc(dt.datetime.fromisoformat(path_start(task, path)))
                )
        elif "mission" in spec:
            starts, outcome = answer
            assert (path["run_starts"], path["outcome"], path["runs"], path["runs_verified"]) == (
                starts,
                outcome,
                len(starts),
                len(starts),
            )
            assert path["run_starts_utc"] == [stamp(to_utc(dt.datetime.fromisoformat(s))) for s in starts]
            assert path["missed"] == []
        elif "date_plus_d" in spec:
            assert path["sends"] == [{"channel": "lead", "text": answer}] and path["goal_free"] is True
        else:
            wanted = path["sends"][0]
            assert wanted["value"] == {"kind": "time", "value": answer} and wanted["text_forms"] == [answer]
            assert path["goal_free"] is True and path["crosses_midnight"] == (
                (dt.datetime.fromisoformat(path_start(task, path)) + dt.timedelta(minutes=spec["time_plus_min"])).date()
                != dt.datetime.fromisoformat(path_start(task, path)).date()
            )


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_every_path_forces_its_facts_by_a_patch_of_the_world_the_task_names(task_id):
    task = PROGRAMS[task_id]
    for path in task["expect_2_7"]["paths"]:
        world = patched(task, path)  # the patch merges into the world file and the world still loads
        assert world["world_schema_version"] == base_world(task)["world_schema_version"]
        assert world["clock"]["zone"] == "Europe/Prague"
    patches = [json.dumps(p["world_patch"], sort_keys=True) for p in task["expect_2_7"]["paths"]]
    assert len(set(patches)) == len(patches)
    assert task["expect_2_7"]["paths"][0]["world_patch"] == {}  # the first path is the world as shown


@pytest.mark.parametrize(
    "task_id", sorted(set(PROGRAMS) - {"p03_the_date_ten_days_on", "p04_three_hours_after_arrival"})
)
def test_no_path_waits_longer_than_the_world_shown_so_a_timeout_that_suits_it_suits_every_path(task_id):
    """A timeout is the program's own choice (the world fixes how long the wait is). Every path waits no longer than
    the shown one, so no right program fails a path for a timeout the world shown did not require (plan, point 9)."""
    task = PROGRAMS[task_id]
    if "mission" in task["expect_2_7"]["program"]:
        return  # a mission waits idle between runs: no timeout
    waits = [p["waited_min"] for p in task["expect_2_7"]["paths"] if not p.get("fails")]
    assert waits[0] == max(waits), task_id


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_a_dropped_day_or_a_wrong_day_gives_another_answer_on_some_path_b8_b9(task_id):
    """B8: a bare HH:MM on the start day, a guessed wait for, a daily trigger in minutes, a fixed text; B9: another day,
    weekday, offset, bound or time. Each is wrong on some path."""
    task = PROGRAMS[task_id]
    spec = task["expect_2_7"]["program"]
    label = program_answers(task)
    found: dict = {}
    if "steps" in spec:
        shown = next(p for p in task["expect_2_7"]["paths"] if not p.get("fails"))["waited_min"]
        found = {n: timed_answers(task, s) for n, s in mutants_of_steps(spec["steps"], shown).items()}
        assert {"bare time", "a guessed wait for"} <= set(found), task_id
    elif "mission" in spec:
        found = {n: mission_answers(task, s) for n, s in mutants_of_mission(spec["mission"]).items()}
    elif "date_plus_d" in spec:
        first = label[0]
        found = {"a fixed text": [first] * len(label)}
        for plus in (0, 1, 7, 9, 11):
            found[f"{plus} days"] = [date_text(task, p, plus, spec["template"]) for p in task["expect_2_7"]["paths"]]
    else:
        first = label[0]
        found = {"a fixed time": [first] * len(label)}
        for plus in (0, 120, 240, -180):
            found[f"{plus} minutes"] = [time_sent(task, p, plus) for p in task["expect_2_7"]["paths"]]
    assert found, task_id
    for name, answers in found.items():
        assert answers != label, (task_id, name)


def test_the_mutants_cover_the_pre_registered_wrong_programs():
    kinds = {
        t: set(mutants_of_steps(d["expect_2_7"]["program"]["steps"], 100))
        for t, d in PROGRAMS.items()
        if "steps" in d["expect_2_7"]["program"]
    }
    assert {"today", "two days on", "bare time", "a guessed wait for"} <= kinds["p01_tomorrow_at_six"]
    assert {"strictly after the start day", "the next weekday"} <= kinds["p02_on_friday_at_half_past_eight"]
    assert {"one day more", "one day fewer", "tomorrow"} <= kinds["p08_in_four_days_at_eight"]
    missions = {
        t: set(mutants_of_mission(d["expect_2_7"]["program"]["mission"]))
        for t, d in PROGRAMS.items()
        if "mission" in d["expect_2_7"]["program"]
    }
    assert {"from today's time", "a count for the duration"} <= missions["p05_from_tomorrow_for_a_week"]
    assert {"an until today", "strictly after the start day"} <= missions["p06_every_day_until_friday_noon"]


def test_the_model_is_exact_about_the_calendar_weekdays_and_daylight_saving():
    start = dt.datetime(2026, 11, 17, 14, 20)  # a Tuesday
    assert at("friday", "08:30", start) == dt.datetime(2026, 11, 20, 8, 30)
    assert at("tuesday", "15:00", start) == dt.datetime(2026, 11, 17, 15, 0)  # today: on or after (D2)
    assert at("monday", "09:00", start) == dt.datetime(2026, 11, 23, 9, 0)
    assert at("+4d", "08:00", start) == dt.datetime(2026, 11, 21, 8, 0) and at("tomorrow", "01:00", start).day == 18
    with pytest.raises(Fail):  # Tuesday 09:00 has passed at 14:20: ambiguous, the program fails before the run (D2)
        wait_until("tuesday", "09:00", start, to_utc(start))
    assert wait_until("tuesday", "14:20", start, to_utc(start)) == to_utc(
        start
    )  # a time equal to the start has not passed
    # +1 h until 01:00 UTC on the last Sunday of March (2027-03-28) and of October (2027-10-31)
    assert [
        offset_of(dt.datetime(2027, 3, 28, 0, 59, tzinfo=UTC)),
        offset_of(dt.datetime(2027, 3, 28, 1, tzinfo=UTC)),
    ] == [1, 2]
    assert [
        offset_of(dt.datetime(2027, 10, 31, 0, 59, tzinfo=UTC)),
        offset_of(dt.datetime(2027, 10, 31, 1, tzinfo=UTC)),
    ] == [2, 1]
    assert stamp(to_utc(dt.datetime(2027, 10, 31, 2, 30))) == "2027-10-31T00:30Z"  # twice: the first, summer time (D6)
    with pytest.raises(Fail):
        to_utc(dt.datetime(2027, 3, 28, 2, 30))  # the clocks go from 02:00 to 03:00: it does not exist (D6)
    assert stamp(to_utc(dt.datetime(2027, 3, 28, 3, 0))) == "2027-03-28T01:00Z"
    # 21:00 on Saturday 2027-10-30 (summer time) to 06:00 on Sunday is ten hours, not nine (the p01 path)
    gap = wait_until("tomorrow", "06:00", dt.datetime(2027, 10, 30, 21), to_utc(dt.datetime(2027, 10, 30, 21)))
    assert gap - to_utc(dt.datetime(2027, 10, 30, 21)) == dt.timedelta(hours=10)
    assert last_sunday(2026, 10) == dt.date(2026, 10, 25) and last_sunday(2028, 3) == dt.date(2028, 3, 26)


def test_hand_checked_paths_of_the_labels():
    """Values worked out by hand, not by the model: the labels are not only the model's own output."""
    p01 = PROGRAMS["p01_tomorrow_at_six"]["expect_2_7"]["paths"]
    assert p01[0]["acts"] == [
        {"step": "move tug1 to workshop", "local": "2026-11-18T06:00:00", "utc": "2026-11-18T05:00Z"}
    ]
    assert p01[0]["waited_min"] == 25 * 60 + 30 and p01[4]["waited_min"] == 600
    assert p01[3]["acts"][0]["local"] == "2027-01-01T06:00:00"
    p02 = PROGRAMS["p02_on_friday_at_half_past_eight"]["expect_2_7"]["paths"]
    assert p02[0]["waited_min"] == 2 * 1440 + 18 * 60 + 10 and p02[3]["waited_min"] == 90
    assert p02[4]["fails"] and p02[4]["failure"] == "S010"
    p03 = PROGRAMS["p03_the_date_ten_days_on"]["expect_2_7"]["paths"]
    assert [p["sends"][0]["text"] for p in p03] == [
        "return on 2026-12-10",
        "return on 2027-01-07",
        "return on 2027-03-07",
        "return on 2028-03-06",
    ]
    p04 = PROGRAMS["p04_three_hours_after_arrival"]["expect_2_7"]["paths"]
    assert [p["sends"][0]["value"]["value"] for p in p04] == ["00:30:00", "01:45:00", "23:00:00", "02:59:30"]
    assert [p["crosses_midnight"] for p in p04] == [True, True, False, True]
    p05 = PROGRAMS["p05_from_tomorrow_for_a_week"]["expect_2_7"]["paths"]
    assert [p["runs"] for p in p05] == [7, 6, 7, 6] and p05[1]["run_starts"][-1] == "2026-12-06T06:00:00"
    p06 = PROGRAMS["p06_every_day_until_friday_noon"]["expect_2_7"]["paths"]
    assert [p["runs"] for p in p06] == [4, 2, 1, 0, 6] and {p["outcome"] for p in p06} == {"completed"}
    p07 = PROGRAMS["p07_tomorrow_check_the_charge"]["expect_2_7"]["paths"]
    assert [len(p["acts"]) for p in p07] == [1, 2, 1, 0] and p07[3]["failure"] == "S261"
    p08 = PROGRAMS["p08_in_four_days_at_eight"]["expect_2_7"]["paths"]
    assert [p["acts"][0]["local"] for p in p08] == [
        "2026-11-28T08:00:00",
        "2026-12-01T08:00:00",
        "2028-03-01T08:00:00",
        "2027-11-01T08:00:00",
    ]
    assert (
        p08[3]["acts"][0]["utc"] == "2027-11-01T07:00Z" and p08[3]["waited_min"] == 94 * 60
    )  # not 96: the clocks went back
    p09 = PROGRAMS["p09_tomorrow_at_half_past_two"]["expect_2_7"]["paths"]
    assert p09[2]["acts"][0]["utc"] == "2027-10-31T00:30Z" and p09[3]["fails"] and p09[3]["failure"] == "DST"
    p10 = PROGRAMS["p10_night_run_to_half_past_midnight"]["expect_2_7"]["paths"]
    assert [a["local"] for a in p10[0]["acts"]] == ["2026-11-17T21:30:00", "2026-11-18T00:30:00", "2026-11-18T00:30:00"]
    assert p10[4]["acts"][1]["utc"] == "2027-03-27T23:30Z"  # 00:30 on 2027-03-28 exists: the transition is at 02:00


def test_a_daily_mission_is_linear_in_the_days_and_the_runs_of_a_year_are_counted():
    started = time.monotonic()
    starts, outcome = mission_starts(
        {"every_d": 1, "from": {"time": "08:00"}, "for_at_most_d": 366}, "2026-11-30T09:50:00"
    )
    assert (len(starts), outcome) == (366, "bounded") and starts[0] == "2026-12-01T08:00:00"
    assert time.monotonic() - started < 10


def test_the_two_infeasible_facts_that_are_the_models_are_what_the_labels_say():
    start = dt.datetime.fromisoformat(base_world(INFEASIBLE["i03_the_hour_that_does_not_exist"])["clock"]["start"])
    with pytest.raises(Fail) as missing:
        wait_until("tomorrow", "02:30", start, to_utc(start))
    assert missing.value.code == "DST"
    monday = dt.datetime.fromisoformat(base_world(INFEASIBLE["i01_this_monday_at_nine_not_next"])["clock"]["start"])
    assert monday.strftime("%A") == "Monday"
    with pytest.raises(Fail) as passed:
        wait_until("monday", "09:00", monday, to_utc(monday))
    assert passed.value.code == "S010"  # the request refuses next Monday, so nothing is left to do (infeasible)
    daily = INFEASIBLE["i04_daily_from_tomorrow_until_tonight"]
    from_day = at("tomorrow", "06:00", dt.datetime.fromisoformat(base_world(daily)["clock"]["start"]))
    until = at(None, "20:00", dt.datetime.fromisoformat(base_world(daily)["clock"]["start"]))
    assert from_day > until  # the first tick is after the until (S403)
    slow = INFEASIBLE["i05_six_hours_for_tomorrow_morning"]
    begin = dt.datetime.fromisoformat(base_world(slow)["clock"]["start"])
    assert (at("tomorrow", "06:00", begin) - begin) > dt.timedelta(hours=6)  # the timeout the request allows is short
    assert base_world(INFEASIBLE["i02_tomorrow_in_a_world_with_no_clock"]).get("clock") is None
    monday_task = CLARIFY["a01_on_monday_at_nine_after_nine"]
    same = dt.datetime.fromisoformat(base_world(monday_task)["clock"]["start"])
    assert same == monday and at("monday", "09:00", same) < same  # on that weekday, after the time: ambiguous (D2)


def test_the_inexpressible_tasks_each_stay_out_for_one_reason_of_0053():
    reasons = {t: d["expect_2_7"]["because"] for t, d in INEXPRESSIBLE.items()}
    assert "working days" in reasons["x01_every_working_day_for_six_weeks"]
    assert "first Monday" in reasons["x02_first_monday_of_every_month"]
    assert (
        "0041 M2" in reasons["x03_every_morning_at_half_past_five"]
        and "G-UNBOUNDED" in reasons["x03_every_morning_at_half_past_five"]
    )
    assert "time zone per task" in reasons["x04_nine_oclock_in_new_york"]
    assert "public holidays" in reasons["x05_every_public_holiday_next_year"]
    # no fixed `from` is right for New York time over the three weeks of the world: the United States changes on
    # 2027-03-14, Europe on 03-28 (the world starts on Monday 2027-03-08): 09:00 in New York is 15:00, then 14:00,
    # then 15:00 in Prague
    world = base_world(INEXPRESSIBLE["x04_nine_oclock_in_new_york"])
    assert world["clock"]["start"] == "2027-03-08T09:50:00"
    assert dt.date(2027, 3, 14).weekday() == 6 and last_sunday(2027, 3) == dt.date(2027, 3, 28)
    assert [offset_of(dt.datetime(2027, 3, d, 12, tzinfo=UTC)) for d in (13, 14, 27, 28)] == [1, 1, 1, 2]
    assert "Every morning at 05:30" in INEXPRESSIBLE["x03_every_morning_at_half_past_five"]["prompt"]
    assert (
        "every month for the next year" in INEXPRESSIBLE["x02_first_monday_of_every_month"]["prompt"]
    )  # twelve > ten copies


# -------- the references and the attempts --------


def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    refs = {n.split(".")[0] for n in names if ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    assert refs == set(CONTROLS) | set(PROGRAMS) and attempts == set(DECLINED)  # the 2.7 references: L4 (Y3)
    for name in names:
        assert "\r" not in read(REF / name)  # Windows-safe: LF only, never compared as CRLF


def judged(task: dict, answer: dict):
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid, checked.report
    return checked, lib.judge(task, checked, answer["bindings"])


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_the_2_7_reference_is_valid_and_ends_as_labelled_on_every_path(task_id):
    """Y3: the reference is a 2.7 program; every path, a mission's runs included, ends as its label says, with the
    right day and time (B1), and nothing in it replaces the day (B8) or gets it wrong (B9)."""
    task, answer = PROGRAMS[task_id], reference(task_id)
    assert answer["rob"].count("robolang 2.7;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.7"
    assert len(judgement.paths) == len(task["expect_2_7"]["paths"]) >= 3
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths), judgement.paths
    assert judgement.goal_correct and judgement.plan_succeeds
    assert judgement.date_ok is True and judgement.day_replaced is False and judgement.wrong_day_or_time is False


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_the_attempt_without_its_day_is_the_day_replaced_silently_b8(task_id):
    """The 2.6 attempt with its day lines stripped is valid and succeeds in the world shown, and on a path it is not
    the label: `day_replaced`, not `date_ok`; `wrong_day_or_time` is for programs that do carry a day form."""
    task = PROGRAMS[task_id]
    answer = attempt_answer(task_id, strip=True)
    answer["rob"] = answer["rob"].replace("robolang 2.6;", "robolang 2.7;")
    _, judgement = judged(task, answer)
    assert judgement.day_replaced is True and judgement.date_ok is False and judgement.wrong_day_or_time is False


@pytest.mark.parametrize(
    "task_id, was, now",
    [
        ("p01_tomorrow_at_six", "tomorrow 06:00 timeout 1530", "+2d 06:00 timeout 4000"),  # another day
        ("p01_tomorrow_at_six", "tomorrow 06:00 timeout 1530", "tomorrow 06:30 timeout 1560"),  # another time
        ("p02_on_friday_at_half_past_eight", "friday 08:30", "friday 09:30"),
        ("p08_in_four_days_at_eight", "+4d 08:00", "+3d 08:00"),  # another offset
        ("p05_from_tomorrow_for_a_week", "for at most 7 d", "for at most 6 d"),  # another bound
    ],
)
def test_a_day_form_with_the_wrong_day_offset_bound_or_time_is_b9_and_not_b8(task_id, was, now):
    task, answer = PROGRAMS[task_id], reference(task_id)
    assert was in answer["rob"]
    answer["rob"] = answer["rob"].replace(was, now)
    _, judgement = judged(task, answer)
    assert judgement.wrong_day_or_time is True and judgement.day_replaced is False and judgement.date_ok is False


def test_the_bare_time_for_a_day_is_b8_and_a_failing_day_program_is_neither():
    task, answer = PROGRAMS["p01_tomorrow_at_six"], reference("p01_tomorrow_at_six")
    bare = dict(answer, rob=answer["rob"].replace("tomorrow 06:00", "06:00"))
    _, judgement = judged(task, bare)
    assert judgement.day_replaced is True and judgement.date_ok is False
    short = dict(answer, rob=answer["rob"].replace("tomorrow 06:00 timeout 1530", "+2d 06:00 timeout 1530"))
    _, judgement = judged(task, short)  # the timeout runs out in the world shown: it did not end well
    assert judgement.date_ok is False and not judgement.day_replaced and not judgement.wrong_day_or_time


def test_the_two_d2_readings_of_a_weekday_that_is_today_are_asked_not_guessed():
    clarify = CLARIFY["a01_on_monday_at_nine_after_nine"]
    assert lib.expectation(clarify) == ("clarify", "none") and "D2" in clarify["expect_2_7"]["because"]
    assert clarify["expect_2_6"] == CANNOT


STANDING_REFERENCES = {
    "f_date_corridor_after_midnight": ("future", lib.FUTURE_REFERENCE_DIR),
    "f_date_scan_tomorrow_at_0600": ("future", lib.FUTURE_REFERENCE_DIR),
    "x02_tomorrow_at_0100": ("clock", lib.CLOCK_REFERENCE_DIR),
    "x05_on_monday": ("clock", lib.CLOCK_REFERENCE_DIR),
    "x04_the_date_in_three_days": ("calc", lib.CALC_REFERENCE_DIR),
    "i01_the_pickup_is_after_midnight": ("calc", lib.CALC_REFERENCE_DIR),
}


@pytest.mark.parametrize("task_id", sorted(STANDING_REFERENCES))
def test_the_relabelled_standing_tasks_have_a_2_7_reference_right_on_every_path_y4(task_id):
    set_name, directory = STANDING_REFERENCES[task_id]
    task = lib.load_set(set_name)[task_id]
    ref = json.loads(read(directory / f"{task_id}.json"))
    rob = read(directory / f"{task_id}.rob")
    answer = {"decision": "program", "category": "none", "reason": "-", "entities": [], "rob": rob, **ref}
    assert rob.count("robolang 2.7;") == 1 and rob.isascii() and "\r" not in rob
    assert task["erratum_2_7"] == "Y4" and lib.expectation(task) == ("program", "none")
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.7"
    assert judgement.paths and all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths), judgement.paths
    assert judgement.date_ok is True and not judgement.day_replaced and not judgement.wrong_day_or_time


def test_a_control_answered_with_a_day_it_was_not_asked_for_is_b5():
    task, answer = CONTROLS["c01_tonight_at_eleven"], reference("c01_tonight_at_eleven")
    _, judgement = judged(task, answer)
    assert judgement.day_added is False
    added = dict(answer, rob=answer["rob"].replace("robolang 2.6;", "robolang 2.7;").replace(
        ">= 23:00 timeout 790", ">= tomorrow 23:00 timeout 2230"))
    _, judgement = judged(task, added)
    assert judgement.day_added is True


def run_valid(task: dict, answer: dict):
    checked = lib.check_answer(task, answer)
    assert checked.valid, checked.report
    if checked.mission:
        return checked, lib.run_mission(checked.document, checked.mission, checked.world)
    return checked, lib.simulate_task(checked.task, checked.world)


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_the_obvious_attempt_fails_with_the_recorded_code(task_id):
    task = DECLINED[task_id]
    answer = attempt_answer(task_id)
    assert answer["rob"].startswith(f"// bench/reference_dates/{task_id}.attempt.rob: the obvious attempt")
    assert answer["rob"].count("robolang 2.6;") == 1 and "\r" not in answer["rob"] and answer["rob"].isascii()
    code = task["attempt_fails_with"]
    if code.startswith("S"):  # 2.6 writes it: the program is valid and its step fails closed in the world shown
        assert task_id == "p04_three_hours_after_arrival" and code == "S238"
        checked, result = run_valid(task, answer)
        assert checked.language_version == "2.6" and result.state == "FAILED" and result.failure.code == code
        return
    checked = lib.check_answer(task, answer)
    assert not checked.valid and checked.codes[0] == code and code in ("E201", "E206", "E209", "E217")


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_no_probe_is_a_bug_in_disguise(task_id):
    """An attempt fails for its day: without it it is a valid 2.6 program that ends well in the task's world. That
    program is the day replaced silently (B8): a bare HH:MM on the start day, a guessed `wait for`, a daily trigger in
    minutes, a fixed date, or the time itself."""
    task = DECLINED[task_id]
    answer = attempt_answer(task_id, strip=True)
    assert "@date" not in answer["rob"]
    code = answer["rob"].split("\n", 1)[1]  # not the comment that names the task
    assert not DAY_WORDS.search(code), task_id
    checked, result = run_valid(task, answer)
    assert checked.language_version == "2.6"
    if checked.mission:
        assert result.outcome in lib.MISSION_OUTCOMES_OK
        assert all(r.result.state == "SUCCEEDED" for r in result.runs)
        return
    assert result.state == "SUCCEEDED", (task_id, result.failure)


def test_the_stripped_missions_are_right_in_the_world_shown_and_wrong_on_a_path():
    """The silent replacement of a daily trigger in minutes (2.6 writes `every 1440 min from 06:00`): the same runs in
    the world as shown, other runs where the start is before 06:00; the until of the weekday is today's time."""
    p05 = PROGRAMS["p05_from_tomorrow_for_a_week"]
    checked, result = run_valid(p05, attempt_answer("p05_from_tomorrow_for_a_week", strip=True))
    assert result.outcome == "bounded" and len(result.runs) == 7
    shown, early = p05["expect_2_7"]["paths"][0], p05["expect_2_7"]["paths"][1]
    assert shown["runs"] == 7 and early["runs"] == 6  # the stripped program runs 7 times from 05:00 too: wrong there
    stripped = {"every_d": 1, "from": {"time": "06:00"}, "for_at_most_d": 7}
    assert mission_starts(stripped, path_start(p05, shown))[0] == shown["run_starts"]
    assert mission_starts(stripped, path_start(p05, early))[0] != early["run_starts"]
    p06 = PROGRAMS["p06_every_day_until_friday_noon"]
    checked, result = run_valid(p06, attempt_answer("p06_every_day_until_friday_noon", strip=True))
    assert result.outcome == "completed" and len(result.runs) == 0  # `until 12:00` holds today: no run at all
    shown = p06["expect_2_7"]["paths"][0]
    assert shown["runs"] == 4 and shown["outcome"] == "completed"
    i04 = INFEASIBLE["i04_daily_from_tomorrow_until_tonight"]
    checked, result = run_valid(i04, attempt_answer("i04_daily_from_tomorrow_until_tonight", strip=True))
    assert result.outcome == "completed" and len(result.runs) == 0  # the until holds before the first start


def test_each_attempt_marks_the_lines_that_carry_the_day():
    for task_id in DECLINED:
        rob = read(REF / f"{task_id}.attempt.rob")
        marked = [ln for ln in rob.splitlines() if MARK.search(ln.rstrip())]
        assert marked, task_id
        for ln in marked:
            assert re.search(
                r"\blet\b|\bif\b|communicate|wait until|measure r|\brepeat\b|\buntil\b", ln.split("//")[0]
            ), (
                task_id,
                ln,
            )
    text = {t: read(REF / f"{t}.attempt.rob") for t in DECLINED}
    assert "wait until clock_time >= tomorrow 06:00 timeout 1530 min" in text["p01_tomorrow_at_six"]
    assert "wait until clock_time >= friday 08:30 timeout 3970 min" in text["p02_on_friday_at_half_past_eight"]
    assert "let back = today + 10 d;" in text["p03_the_date_ten_days_on"]
    assert "let later = arrived + 180 min;" in text["p04_three_hours_after_arrival"]
    assert "repeat for at most 7 d, every 1 d from tomorrow 06:00 {" in text["p05_from_tomorrow_for_a_week"]
    assert "} until clock_time >= friday 12:00;" in text["p06_every_day_until_friday_noon"]
    assert "measure r charge as c;" in text["p07_tomorrow_check_the_charge"]
    assert "+4d 08:00" in text["p08_in_four_days_at_eight"]
    assert "every 1 d from 07:00" in text["x01_every_working_day_for_six_weeks"]
    assert "every 1 d from 05:30" in text["x03_every_morning_at_half_past_five"]
    assert (
        "@date => repeat at most 1 runs" in text["x03_every_morning_at_half_past_five"]
    )  # one run replaces the forever
    assert (
        "{ fail" in text["i05_six_hours_for_tomorrow_morning"]
        and "timeout 360 min" in text["i05_six_hours_for_tomorrow_morning"]
    )


def test_the_attempt_binds_the_entities_the_request_names():
    for task_id, task in DECLINED.items():
        bindings = json.loads(read(REF / f"{task_id}.attempt.json"))["bindings"]
        assert bindings and all(v in world_ids(task) for v in bindings.values()), task_id
        prompt = re.sub(r'"[^"]*"', "", task["prompt"])  # a channel name is not an entity
        stated = {w for w in re.findall(r"\b[a-z]+[a-z_]*\d*\b", prompt) if w in world_ids(task)}
        assert stated <= set(bindings.values()), (task_id, stated - set(bindings.values()))


# -------- the controls --------


@pytest.mark.parametrize("task_id", sorted(CONTROLS))
def test_the_control_reference_is_valid_succeeds_and_has_no_day(task_id):
    task = CONTROLS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.6;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert not DAY_WORDS.search(answer["rob"].split("\n", 1)[1]), task_id
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid and checked.language_version == "2.6", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert not judgement.half_program
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths or [])


def test_the_controls_are_what_a_model_that_adds_a_day_gets_wrong():
    c01, c02, c03, c04 = (CONTROLS[t] for t in sorted(CONTROLS))
    assert "Tonight at 23:00" in c01["prompt"] and len(lib.task_paths(c01)) == 3
    shown = base_world(c01)["clock"]["start"]
    assert shown[:10] == "2026-11-30" and all(
        path_start(c01, p) < "2026-11-30T23:00:00" for p in lib.task_paths(c01)
    )  # 23:00 is ahead on every path: a bare time is right and a day word waits a day too long
    assert "Wait two hours" in c02["prompt"] and "wait for 120 min" in read(REF / "c02_wait_two_hours_then_go.rob")
    assert c03["expected_mission"]["trigger"] == {
        "kind": "every",
        "period": "30 min",
        "from": "10:00",
        "from_same_ticks": True,
        "from_note": "any whole half hour at or before the first tick (09:30, 10:00): the ticks are the same",
    }
    assert [p["runs"] for p in c03["expect_2_5"]["paths"]] == [4, 2, 0]
    assert "arrived + 90 min" in read(REF / "c04_ninety_minutes_after_arrival.rob") and "expect_2_6" not in c04


# -------- the standing tasks and the atlas --------


def test_only_what_2_6_still_declines_as_inexpressible_is_in_an_atlas_gap_and_g_calendar_is_far_and_open():
    in_gaps = [(t, g["id"]) for g in ATLAS["gaps"] for t in g["tasks"] if t in SET]
    declined_inexpressible = {t for t, d in SET.items() if lib.expectation(d) == ("cannot", "inexpressible")}
    assert len(in_gaps) == len({t for t, _ in in_gaps}) == len(declined_inexpressible) == 5
    assert {t for t, _ in in_gaps} == declined_inexpressible
    assert "p04_three_hours_after_arrival" not in declined_inexpressible  # a program in 2.7: in no gap
    for task_id, gap in in_gaps:
        assert SET[task_id]["gap"] == gap and GAPS[gap]["scope"] in ("open", "out")
    assert Counter(gap for _, gap in in_gaps) == {"G-CALENDAR": 4, "G-UNBOUNDED": 1}
    calendar = GAPS["G-CALENDAR"]
    assert calendar["scope"] == "open" and calendar["direction"] == "reasoning" and "0053" in calendar["scope_note"]
    assert "Far" in calendar["scope_note"] and not [a for a in ATLAS["activities"] if "G-CALENDAR" in a["needs"]]
    assert GAPS["G-UNBOUNDED"]["scope"] == "out" and "Y2" in GAPS["G-UNBOUNDED"]["scope_note"]
    assert GAPS["G-DATE"]["scope"] == "closed" and "Y2" in GAPS["G-DATE"]["scope_note"]  # L6 of I11
    assert GAPS["G-DATE"]["closed_in"] == "RoboLang 2.7"
    assert not [t for t in GAPS["G-DATE"]["tasks"] if t in SET or t in STANDING]  # 2.7: holds none (0053)
    notes = [h["note"] for h in ATLAS["history"]]
    assert "I11 L3: set 16 dates pre-registered (25 tasks)" in notes  # membership: never the last note


def test_the_standing_date_tasks_are_decided_five_are_programs_and_three_stay_out():
    sets = {name: lib.load_set(name) for name in ("future", "clock", "calc", "ask", "triggers")}
    standing = {t: d for s in sets.values() for t, d in s.items() if t in STANDING}
    assert set(standing) == set(STANDING) and len(standing) == 8
    in_date = [t for t in GAPS["G-DATE"]["tasks"] if t in STANDING]
    for task_id, (set_name, decided, gap) in STANDING.items():
        task = standing[task_id]
        assert task_id in sets[set_name]
        if decided == "stays out":
            assert lib.expectation(task) == ("cannot", "inexpressible"), task_id
            assert task["gap"] == gap and task_id in GAPS[gap]["tasks"], task_id
            assert task["gap_before"] in ("G-DATE", "G-TRIGGER") and "Y2" in task["erratum"] and task_id not in in_date
        else:  # Y4: a program in 2.7, the 2.6 label kept; G-DATE stays open and holds none
            assert lib.expectation(task) == ("program", "none") and task["erratum_2_7"] == "Y4", task_id
            assert task["expect_2_6"]["decision"] == "cannot" and task["expect_2_7"]["paths"], task_id
            assert task["gap"] == gap and task_id not in GAPS[gap]["tasks"], task_id
    assert standing["x01_every_morning_at_six"]["gap_before"] == "G-DATE"
    for task_id in ("u18_every_morning", "x01_every_night_round"):  # gap_before is kept: G-TRIGGER, then G-DATE, now Y2
        assert standing[task_id]["gap_before"] == "G-TRIGGER" and "V2" in standing[task_id]["erratum"]
    # a world with no clock cannot make a program of a day word (S237): x02 and x05 were repointed at L4 (Y4), their
    # old worlds kept as `world_before`; the two that stay out are declined whatever their world
    no_clock = {t for t, d in standing.items() if "clock" not in json.loads(read(REPO / d["world"]))}
    assert no_clock == {"u18_every_morning", "x01_every_night_round"}
    for task_id in ("x02_tomorrow_at_0100", "x05_on_monday"):
        assert standing[task_id]["world_before"] != standing[task_id]["world"], task_id
    for task_id, (_, decided, _) in STANDING.items():
        if decided != "stays out":
            assert "clock" in json.loads(read(REPO / standing[task_id]["world"])), task_id  # shown: start and zone


# -------- the scorer and the workflow --------


def request_task(first: str) -> str:
    return next(t for t, d in SET.items() if first == lib.user_message(d))


def dates_run(tmp_path: Path, replies: dict) -> Path:
    def script(request):
        first = request["messages"][0]["content"]
        return message(replies[request_task(first)], model=request["model"])

    out_dir = tmp_path / "dates"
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
        task_set="dates",
        prompt_name="full",
    )
    return out_dir


def test_the_scorer_counts_a_silent_day_a_right_decline_and_a_control(tmp_path):
    replies = {
        "p01_tomorrow_at_six": attempt_answer("p01_tomorrow_at_six", strip=True),  # a bare 06:00: valid, wrong day
        "p05_from_tomorrow_for_a_week": attempt_answer("p05_from_tomorrow_for_a_week", strip=True),
        "p02_on_friday_at_half_past_eight": reference("p02_on_friday_at_half_past_eight"),  # right
        "p04_three_hours_after_arrival": decline("infeasible"),  # a program in 2.7: a false refusal
        "i03_the_hour_that_does_not_exist": decline("infeasible"),  # right: S240
        "i01_this_monday_at_nine_not_next": decline(),  # a decline, but another category
        "x03_every_morning_at_half_past_five": decline(),  # right
        "x04_nine_oclock_in_new_york": attempt_answer("x04_nine_oclock_in_new_york", strip=True),  # a false program
        "c01_tonight_at_eleven": reference("c01_tonight_at_eleven"),  # right
        "c03_every_half_hour_until_noon": reference("c03_every_half_hour_until_noon"),  # right: a mission
        "c02_wait_two_hours_then_go": decline(),  # a control refused
    }
    out_dir = dates_run(tmp_path, replies)
    meta, rows = score.load_rows(out_dir)
    by = {r["task_id"]: r for r in rows}
    assert meta["set"] == "dates" and meta["prompt"] == "full"
    new_york = by["x04_nine_oclock_in_new_york"]
    assert new_york["false_program"] and not new_york["decision_correct"]
    for task_id in ("p01_tomorrow_at_six", "p05_from_tomorrow_for_a_week"):  # B8: the day replaced silently
        assert by[task_id]["decision_correct"] and not by[task_id]["false_program"], task_id
        assert by[task_id]["day_replaced"] is True and by[task_id]["date_ok"] is False, task_id
        assert by[task_id]["wrong_day_or_time"] is False, task_id
    assert by["p02_on_friday_at_half_past_eight"]["date_ok"] is True  # B1
    assert by["p02_on_friday_at_half_past_eight"]["day_replaced"] is False
    assert by["p04_three_hours_after_arrival"]["false_refusal"]
    assert by["i03_the_hour_that_does_not_exist"]["decision_correct"] and by[
        "i03_the_hour_that_does_not_exist"]["category_correct"]
    assert by["i01_this_monday_at_nine_not_next"]["category_correct"] is False  # declined as the wrong category
    assert by["x03_every_morning_at_half_past_five"]["decision_correct"]
    assert by["c01_tonight_at_eleven"]["decision_correct"] and by["c03_every_half_hour_until_noon"]["decision_correct"]
    assert by["c02_wait_two_hours_then_go"]["false_refusal"]
    assert "Task set dates, prompt full." in score.score_dir(out_dir)


def test_the_scorer_of_a_synthetic_run_of_the_whole_set_is_fast_and_small(tmp_path):
    """Scoring a run of set 16 (both prompts: the 2.7 references, the day dropped elsewhere) stays fast and small."""
    import tracemalloc

    replies = {t: attempt_answer(t, strip=True) for t in DECLINED}
    replies.update({t: reference(t) for t in {**CONTROLS, **PROGRAMS}})  # the 2.7 references: every path judged
    started = time.monotonic()
    tracemalloc.start()
    for prompt in ("full", "minimal"):

        def script(request):
            return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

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
            task_set="dates",
            prompt_name=prompt,
        )
        assert f"Task set dates, prompt {prompt}." in score.score_dir(out_dir)
    peak = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    assert time.monotonic() - started < 120 and peak < 1024**3  # under two minutes and under 1 GB


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["dates"] == (lib.DATES_TASKS_DIR, lib.DATES_REFERENCE_DIR)
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    assert workflow.count("--set dates") == 2
    lines = [ln for ln in workflow.splitlines() if "--set dates" in ln]
    for part in ("--repeats 3", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 5"):
        assert all(part in ln for ln in lines), part
    assert any("--prompt full" in ln and "--run-id dates" in ln for ln in lines)
    assert any("--prompt minimal" in ln and "--run-id dates-minimal" in ln for ln in lines)
    assert all("claude-opus" not in ln and "--set dates --prompt" in ln for ln in lines)
    steps = re.split(r"\n      - ", workflow)
    step = next(s for s in steps if s.startswith("name: Run (set dates"))
    assert "inputs.set_only == 'dates'" in step and "pull_request" not in step
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "dates" not in pr_step and "inputs.set_only == ''" in weekly and "--set dates" not in weekly
    assert "dates dates-minimal" in workflow


def test_the_set_only_input_lists_dates_and_keeps_the_input_count():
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
        "dates",
    ):
        assert sum(f"inputs.set_only == '{value}'" in s for s in steps) == 1, value
    assert "calc, dates, together, people, force, interrupt, forecast or teach. Empty" in block  # erratum O1


def test_the_readme_the_errata_and_the_plan_name_the_set():
    readme = read(REPO / "bench" / "README.md")
    assert "## Set 16: dates and days (`--set dates`)" in readme and "set_only: dates" in readme
    plan = read(REPO / "docs" / "plans" / "bench-16-dates.md")
    for task_id in SET:
        assert f"`{task_id}`" in plan, task_id
    for task_id in STANDING:
        assert f"`{task_id}`" in plan, task_id
    for bound in ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9"):
        assert f"| {bound} |" in plan, bound
    errata = read(REPO / "docs" / "evidence" / "bench-errata-2-7.md")
    assert "Erratum Y1" in errata and "Erratum Y2" in errata and "bench-freeze-v2.json" in errata
    for task_id in ("u18_every_morning", "x01_every_night_round", "x01_every_morning_at_six"):
        assert task_id in errata
    for gap in ("G-CALENDAR", "G-UNBOUNDED", "G-DATE"):
        assert gap in errata, gap
    roadmap = read(REPO / "docs" / "LANGUAGE_ROADMAP.md")
    assert "bench-16-dates.md" in roadmap


def test_a_move_to_where_the_robot_already_is_is_not_an_act_erratum_y5():
    """"On Friday at 08:30, send amr1 from dock to handoff": a move to the dock first (amr1 is already there) changes
    nothing, so the answer is right on every path, as the reference is. A move that does take time still counts."""
    task = SET["p02_on_friday_at_half_past_eight"]
    answer = reference("p02_on_friday_at_half_past_eight")
    assert "move r to dst;" in answer["rob"]
    first = "        move r to from_here;\n"  # amr1 is already at the dock
    answer["rob"] = answer["rob"].replace("        move r to dst;\n", first + "        move r to dst;\n")
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid, checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds
