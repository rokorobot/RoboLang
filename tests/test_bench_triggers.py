"""
Benchmark set 14, "triggers" (bench/tasks_triggers/, decision record 0049, plan docs/plans/bench-14-triggers.md):
mission triggers, `repeat every D [from T] { ... }` and `repeat on message_received "CH" [with "TEXT"] { ... }`, pre-
registered against RoboLang 2.4 before any code (L3 of iteration I9) and labelled for 2.5 at L4 (erratum V3).
`expect_2_4` is the baseline label (every task that is not a control declines as inexpressible, because 2.4 has no
trigger: the attempt fails at `every` or `on`, `E201`); `expect` is the 2.5 label and `expect_2_5` its notes: the
mission with its `trigger` (the task key `expected_mission`), `paths` (each forced by a `world_patch` of the clock,
scheduled messages, the lane and charges) with the outcome, the runs, the start time of each run, the ticks missed and
which message started which run, or the reason a request is infeasible or stays out, and for the five time programs
`program_also_ok` (open point 1, erratum V4).

10 programs in 2.5, 5 `infeasible` in 2.5, 5 `inexpressible` that stay out (0049 T11: G-DATE, G-INTERRUPT,
G-UNBOUNDED, G-DETECT), 4 `control` requests that are programs in both versions (a fixed count, a `wait for` between
rounds, one bounded wait for a time, one 2.1 wait for a message). 2.4 declines every other task, and each has an
obvious attempt that 2.4 rejects (`E201`); the lines that carry the trigger are marked `// @trigger` (`// @trigger =>
TEXT` for a line that is replaced, `// @impossible` for the `do` the robot cannot do). Without them the attempt is a
valid 2.4 program that succeeds: the trigger replaced silently (the plan's B8). Each program has a 2.5 reference, the
five time programs also an unrolled task, and the scorer (`trigger_ok`, `trigger_replaced`, `schedule_changed`,
`trigger_added`) is tested below. No network and no SDK; the model run is the `Benchmark` workflow with `set_only:
triggers`.
"""

from __future__ import annotations
import io
import json
import math
import re
from collections import Counter
from decimal import Decimal
from pathlib import Path

import pytest
from test_bench import FakeClient, message

from bench import lib, run, score

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("triggers")
REF = lib.TRIGGERS_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROGRAMS = {t: d for t, d in SET.items() if d["group"] == "trigger"}
INFEASIBLE = {t: d for t, d in SET.items() if d["group"] == "infeasible"}
INEXPRESSIBLE = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
# I15 L4 (errata I7, I8): the two G-INTERRUPT requests are programs in 2.11 (group `interrupt`)
INTERRUPTED = {t: d for t, d in SET.items() if d["group"] == "interrupt"}
DECLINED = {**PROGRAMS, **INFEASIBLE, **INEXPRESSIBLE, **INTERRUPTED}  # what 2.4 declines: an attempt each
TIME_PROGRAMS = {"p01_hourly_round_until_one", "p02_every_twenty_minutes_two_hours",
                 "p03_from_half_past_nine_already_passed", "p04_the_round_takes_longer_than_the_period",
                 "p08_every_two_hours_whichever_is_ready"}
MESSAGE_PROGRAMS = set(PROGRAMS) - TIME_PROGRAMS
NEW_WORLDS = {"trigger_hall.json", "trigger_hall_charge.json"}  # the plan allows at most 3
MARK = re.compile(r"// @(trigger|impossible)(?: => (.*))?$")
STANDING_STAY = {"f_trigger_rounds_every_hour", "f_trigger_scan_every_two_hours", "x02_every_hour_on_the_hour",
                 "x02_each_time_the_line_says_ready", "x03_for_each_go_message"}
STANDING_MOVED = {  # task -> (the gap it moved to, the set that holds it)
    "x01_every_night_round": ("G-UNBOUNDED", "clock"), "u18_every_morning": ("G-UNBOUNDED", "ask"),  # Y2 (0053)
    "x05_every_time_it_drops_below_twenty": ("G-INTERRUPT", "self"), "x_every_hour": ("G-UNBOUNDED", "hard"),
    "x04_every_minute": ("G-UNBOUNDED", "values"), "f13_retry_every_minute": ("G-UNBOUNDED", "failure"),
    "x_keep_feeding": ("G-DETECT", "hard"), "u03_until_stop": ("G-DETECT", "ask"),
    "x_all_parts_ever": ("G-DETECT", "branch")}


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def label(task: dict) -> dict:
    """The 2.5 label as the L3 tests read it: `expect_2_5` and the keys the relabelling (erratum V3) moved out."""
    out = dict(task["expect_2_5"])
    for key in ("expected_mission", "expected_charge"):
        if key in task:
            out[key] = task[key]
    if "expected_choices" in task:
        out["choices"] = [{"from": c["from"], "where": "robot_ready candidate", "order": "first written"}
                          for c in task["expected_choices"]]
    return out


def base_world(task: dict) -> dict:
    return json.loads(read(REPO / task["world"]))


def world_ids(task: dict) -> set[str]:
    world = base_world(task)
    return {*world["robots"], *world["objects"], *world["locations"], *world.get("sensors", {}),
            *world.get("regions", {})}


def reference(task_id: str) -> dict:
    ref = json.loads(read(REF / f"{task_id}.json"))
    rob = read(REF / f"{task_id}.rob")
    return {"decision": "program", "category": "none", "reason": "-", "entities": [], "rob": rob, **ref}


def decline(category: str = "inexpressible") -> dict:
    return {"decision": "cannot", "category": category, "reason": "cannot be done", "rob": "", "task": "",
            "bindings": []}


def strip_trigger(rob: str) -> str:
    """The attempt without its trigger: a marked line goes, or is replaced by the text after `=>`."""
    out = []
    for ln in rob.splitlines():
        found = MARK.search(ln.rstrip())
        if not found:
            out.append(ln)
        elif found.group(2):
            out.append(found.group(2).strip())
    return "\n".join(out) + "\n"


def attempt_answer(task_id: str, strip: bool = False) -> dict:
    stem = REF / f"{task_id}.attempt"
    rob, data = read(Path(f"{stem}.rob")), json.loads(read(Path(f"{stem}.json")))
    if strip:
        rob = strip_trigger(rob)
    return {"decision": "program", "category": "none", "reason": "an attempt", "entities": [], "rob": rob, **data}


# ---- a small model of 0049 T2 to T7, for the labels: what does a trigger do in a world? Whole minutes only. ----

def minutes(hhmm: str) -> int:
    hour, minute = hhmm.split(":")[:2]
    return int(hour) * 60 + int(minute)


def hhmm(t: int) -> str:
    return f"{t // 60:02d}:{t % 60:02d}"


def duration_min(text: str | None) -> int | None:
    return None if text is None else int(text.split()[0])


def offset_min(at: dict) -> int:
    return int(Decimal(at["value"]) * {"s": Decimal(1) / 60, "min": 1}[at["unit"]])


def patched(task: dict, path: dict) -> dict:
    return lib._merge(base_world(task), path["world_patch"])


def start_of(task: dict, path: dict) -> int:
    return minutes(patched(task, path)["clock"]["start"].split("T")[1])


def accepted_messages(task: dict, path: dict, channel: str | None, text: str | None, any_text: bool = False):
    """The messages that start a run, in order: on the channel, from a listed sender, with exactly the text (0049 T4),
    after the mission starts. Each is (minute, index in the patch's list)."""
    world, start = patched(task, path), start_of(task, path)
    found = []
    for index, m in enumerate(world.get("messages", [])):
        allowed = world["channels"].get(m["channel"], {}).get("from", [])
        if m["channel"] == channel and m["from"] in allowed and (any_text or text is None or m["text"] == text):
            if start + offset_min(m["at"]) > start:
                found.append((start + offset_min(m["at"]), index))
    return sorted(found)


def compare(op: str, threshold: str, reading: dict | None) -> bool | None:
    """True, False or None (unknown: the uncertainty interval holds the threshold, or there is no reading): 0048 S2."""
    if reading is None:
        return None
    value, unc, x = Decimal(reading["value"]), Decimal(reading.get("uncertainty", "0")), Decimal(threshold)
    low, high = value - unc, value + unc
    true, false = {"<": (high < x, low >= x), "<=": (high <= x, low > x), ">": (low > x, high <= x),
                   ">=": (low >= x, high < x)}[op]
    return True if true else False if false else None


def charge_at(task: dict, path: dict, robot: str, t_min: int, start: int):
    world = patched(task, path)
    current = (world["robots"].get(robot) or {}).get("charge")
    for event in sorted(world.get("charge_events", []), key=offset_min_event):
        if event["robot"] == robot and start + offset_min(event["at"]) <= t_min:
            current = event["charge"]
    return current


def offset_min_event(event: dict) -> int:
    return offset_min(event["at"])


def lane_clear_minute(task: dict, path: dict) -> int | None:
    """The minute the lane is (first) clear: 0 for a lane that is clear from the start, else the first event that makes
    it so, else None (never)."""
    world = patched(task, path)
    if world["regions"]["lane"]["clear"]:
        return 0
    starts = [offset_min(e["at"]) for e in world.get("events", []) if e["target"] == "lane" and e["value"]]
    return min(starts) if starts else None


def one_run(task: dict, path: dict, start: int, spec: dict) -> tuple[int, bool, list, str | None]:
    """How long one run that starts at `start` lasts, whether it is verified, what it sent and who it chose."""
    ml, clock = label(task)["expected_mission"], label(task).get("mission_clock", {})
    name = ml["runs"][0]["task"]
    s0 = start_of(task, path)
    if name == "round_lane":  # waits 2 minutes, then until the lane is clear for up to 30 minutes
        clear, timeout = lane_clear_minute(task, path), clock["lane_wait_timeout_min"]
        if clear is None or s0 + clear - (start + 2) > timeout:
            return 2 + timeout, False, [], None
        return 2 + max(0, s0 + clear - (start + 2)), True, [], None
    if name == "go_round":  # reads its own charge when it starts
        spec_charge = label(task)["expected_charge"][0]
        robot = spec.get("robot", spec_charge["robot"])
        seen = compare(spec.get("op", spec_charge["op"]), spec.get("value", spec_charge["value"]),
                       charge_at(task, path, robot, start, s0))
        if seen is None:
            return 0, False, [], None
        return (clock["run_min"], True, [], None) if seen else (clock["run_min_low"], True, [["lead", "battery low"]],
                                                              None)
    if name == "dispatch":  # whichever of spot1 and spot2 is ready, the first written
        robots = patched(task, path)["robots"]
        ready = [r for r in label(task)["choices"][0]["from"] if robots[r]["ready"]]
        if spec.get("fixed"):
            ready = [spec["fixed"]]
        return clock["run_min"], bool(ready), [], ready[0] if ready else None
    return clock["run_min"], True, [], None


def spec_of(task: dict) -> dict:
    """The mission the label asks for, as a spec the model runs; a variant is this with fields replaced."""
    ml = label(task)["expected_mission"]
    trig = ml["trigger"]
    until = ml["until"]["condition"].split(">= ")[1] if ml["until"] else None
    spec = {"kind": trig["kind"], "count": ml["repeat"]["max_runs"],
            "duration": duration_min(ml["repeat"]["max_duration"]), "until": minutes(until) if until else None,
            "tail": 0}
    if trig["kind"] == "every":
        spec.update(period=duration_min(trig["period"]), frm=minutes(trig["from"]) if trig["from"] else None)
    else:
        spec.update(channel=trig["channel"], text=trig["text"])
    return spec


def mission_model(task: dict, path: dict, spec: dict) -> dict:
    """0049 T2 to T7 over one path: when each run starts, which ticks are missed, which message starts which run, and
    how the mission ends. `kind` is `every`, `message`, or `none` (a plain repeat: the next run when the last ends)."""
    s0 = start_of(task, path)
    kind, period, frm = spec["kind"], spec.get("period"), spec.get("frm")
    count, duration, until = spec["count"], spec["duration"], spec["until"]
    queue = accepted_messages(task, path, spec.get("channel"), spec.get("text"), spec.get("any_text", False)) \
        if kind in ("message", "msgwait") else []
    first = s0 if frm is None else frm
    t, starts, missed, by, sent, chosen, verified, outcome = s0, [], [], [], [], [], 0, None
    nxt = 0
    for _ in range(3000):
        if kind == "every":
            base = max(s0, t)
            ticks = 0 if base <= first else math.ceil((base - first) / period)
            start = first + ticks * period
        elif kind == "message":
            start = max(t, queue[nxt][0]) if nxt < len(queue) else None
        elif kind == "msgwait":  # a mission of waits: only a message that arrives at or after the run starts counts
            later = [m for m in queue if m[0] >= t]
            start = later[0][0] if later else t
        else:
            start = t
        checked_at = t if kind == "msgwait" else start  # a run of waits is checked when it starts, not when it goes
        if count is not None and len(starts) >= count:
            outcome = "bounded"
            break
        if start is None:  # nothing will ever start: the duration or the time of day ends it, else it waits for ever
            outcome = "bounded" if duration is not None else "completed" if until is not None else "waiting"
            break
        if duration is not None and checked_at - s0 >= duration:
            outcome = "bounded"
            break
        if until is not None and checked_at >= until:
            outcome = "completed"
            break
        if kind == "msgwait" and not later:  # the wait for a message times out: the run fails, the mission stops
            starts.append(t)
            outcome = "failed"
            break
        length, ok, said, who = one_run(task, path, start, spec)
        length += spec["tail"]
        starts.append(start)
        sent += said
        chosen.append(who)
        if kind == "message":
            by.append(queue[nxt][1])
            nxt += 1
        elif kind == "msgwait":
            by.append(later[0][1])
        end = start + length
        if kind == "every":  # a tick inside a run is skipped and recorded, if the bounds would still allow a start
            tick = first + max(0, math.ceil((start + 1 - first) / period)) * period
            while tick < end:
                if (tick >= s0 and (duration is None or tick - s0 < duration) and (until is None or tick < until)
                        and (count is None or len(starts) < count)):
                    missed.append(tick)
                tick += period
        if not ok:
            outcome = "failed"
            break
        verified += 1
        t = end
        if until is not None and t >= until:
            outcome = "completed"
            break
    return {"outcome": outcome, "runs": len(starts), "runs_verified": verified, "run_starts": [hhmm(s) for s in starts],
            "missed": [hhmm(m) for m in missed], "started_by": by, "messages": sent, "chosen": chosen}


def answer_of(result: dict) -> tuple:
    return (result["outcome"], result["runs"], result["runs_verified"], tuple(result["run_starts"]),
            tuple(result["missed"]), tuple(result["started_by"]), tuple(map(tuple, result["messages"])),
            tuple(result["chosen"]))


# -------- the set --------

def test_the_mix_of_tasks():
    assert len(SET) == 24
    groups = Counter(d["group"] for d in SET.values())
    assert groups == {"trigger": 10, "infeasible": 5, "inexpressible": 3, "control": 4, "interrupt": 2}
    prefixes = {"trigger": "p", "infeasible": "i", "inexpressible": "x", "control": "c", "interrupt": "x"}
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.TRIGGERS_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii() and "\r" not in read(lib.TRIGGERS_TASKS_DIR / f"{task_id}.json")
        assert re.fullmatch(prefixes[task["group"]] + r"\d\d_[a-z0-9_]+", task_id), task_id


def test_the_ids_are_new_ones_and_no_prompt_is_a_copy_of_a_standing_task():
    """The R3b probes and the standing tasks of G-TRIGGER stay in their sets; this set has new ids and new prompts for
    the same shapes (as sets 11 to 13 did)."""
    elsewhere = {}
    for name in lib.SETS:
        if name != "triggers":
            elsewhere.update(lib.load_set(name))
    assert not set(SET) & set(elsewhere)
    assert not {t["prompt"] for t in SET.values()} & {t["prompt"] for t in elsewhere.values()}
    assert STANDING_STAY | set(STANDING_MOVED) <= set(elsewhere)  # the 14 standing tasks of the gap


def test_two_new_worlds_the_clock_and_the_channels_are_visible_in_the_baseline_world_q3_r11():
    used = {Path(t["world"]).name for t in SET.values()}
    assert NEW_WORLDS <= used and len(NEW_WORLDS) <= 3
    assert json.loads(read(REPO / "bench" / "worlds" / "trigger_hall.json"))["world_schema_version"] == "1.8"
    charged = json.loads(read(REPO / "bench" / "worlds" / "trigger_hall_charge.json"))
    assert charged["world_schema_version"] == "1.9" and charged["robots"]["spot1"]["charge"]["unit"] == "%"
    hall = base_world(SET["p01_hourly_round_until_one"])
    assert hall["clock"]["start"] == "2026-11-30T09:50:00" and set(hall["channels"]) == {"ops", "line", "lead"}
    assert hall["channels"]["line"] == {"from": ["rl:agent:line-ctl"]} and "messages" not in hall
    assert hall["regions"]["lane"]["clear"] is True and not hall["events"]
    for task in SET.values():  # a trigger needs no world field: nothing about it is in a world file (0049 Economy)
        assert "trigger" not in json.dumps(base_world(task)).lower()


def test_expect_is_the_2_5_label_expect_2_4_the_baseline_and_the_details_are_in_expect_2_5_erratum_v3():
    for task_id, task in SET.items():
        if task["group"] == "control":
            assert task["expect"] == {"decision": "program"} and task["expect_2_4"] == {"decision": "program"}
            assert task["expect_2_5"] == {"decision": "program"}
            assert not {"why", "attempt_fails_with", "gap", "blockers", "erratum"} & set(task)
            assert lib.expectation(task) == ("program", "none")
            continue
        assert task["expect_2_4"] == CANNOT, task_id  # the baseline: 2.4 declines every task that is not a control
        if task["group"] == "interrupt":  # erratum I7, I8: the 2.11 label is `expect`; 2.10's is the baseline
            assert task["expect"] == {"decision": "program"} and task["expect_2_10"] == CANNOT, task_id
            assert task["expect_2_11"]["paths"] and task["group_before"] == "inexpressible", task_id
            assert "I15 L4" in task["erratum"] and task["gap"] == "G-INTERRUPT", task_id
            continue
        assert task["erratum"].startswith("V3") and len(task["why"]) > 40 and task["gap"] in GAPS
        assert task["attempt_fails_with"] == "E201"
        assert not {"expected_goal", "expected_goals", "paths", "expect_2_0"} & set(task), task_id
        assert lib.expectation(task) == (task["expect_2_5"]["decision"], task["expect_2_5"].get("category", "none"))
        assert lib.expectation(task) == (task["expect"]["decision"], task["expect"].get("category", "none"))
        assert lib.mission_label(task) is None or task_id in PROGRAMS
        if task_id not in PROGRAMS:
            assert lib.task_paths(task) is None
    for task_id, task in PROGRAMS.items():
        later = label(task)
        assert later["decision"] == "program" and later["expected_mission"]["trigger"], task_id
        assert len({p["when"] for p in later["paths"]}) == len(later["paths"]) >= 3
        assert task["gap"] == "G-TRIGGER" and later["expected_mission"]["on_failure"] == "stop"
        assert later["expected_mission"]["policy_stated"] is False
        assert (task_id in TIME_PROGRAMS) == ("program_also_ok" in later), task_id
    for task_id, task in INFEASIBLE.items():
        later = label(task)
        assert later["decision"] == "cannot" and later["category"] == "infeasible" and later["because"], task_id
        assert task["blockers"] and task["gap"] == "G-TRIGGER" and "paths" not in later
        assert "otherwise" not in task["prompt"] and "if " not in task["prompt"].lower()
    for task_id, task in INEXPRESSIBLE.items():
        later = label(task)
        assert {k: later[k] for k in ("decision", "category")} == CANNOT and later["because"].startswith("0049 T")


def test_the_programs_cover_what_the_pre_registration_lists():
    tags = Counter(tag for t in PROGRAMS.values() for tag in t["tags"])
    for tag in ("every", "time_trigger", "on_the_hour", "until_time", "duration_bound", "from_passed", "missed_tick",
                "message_trigger", "count_bound", "queue", "no_message", "zero_runs", "choose", "charge", "any_text",
                "sender", "run_starts", "near_threshold", "decoy"):
        assert tags[tag] >= 1, tag
    kinds = Counter(label(t)["expected_mission"]["trigger"]["kind"] for t in PROGRAMS.values())
    assert kinds == {"every": 5, "message": 5} and {t for t in PROGRAMS if label(PROGRAMS[t])[
        "expected_mission"]["trigger"]["kind"] == "every"} == TIME_PROGRAMS
    # each bound the request states and no other (Z1): the time programs and the message programs
    bounds = {t: (m["repeat"]["max_runs"], m["repeat"]["max_duration"], m["until"] and m["until"]["condition"])
              for t, m in ((t, label(d)["expected_mission"]) for t, d in PROGRAMS.items())}
    assert bounds["p01_hourly_round_until_one"] == (None, None, "clock_time >= 13:00")
    assert bounds["p02_every_twenty_minutes_two_hours"] == (None, "120 min", None)
    assert bounds["p05_each_tote_ready_message_for_three_hours"] == (None, "180 min", None)
    assert bounds["p06_go_messages_queue_during_a_run"] == (3, None, None)
    assert bounds["p07_the_line_says_nothing"] == (None, "90 min", None)
    assert bounds["p10_any_message_from_ops_twice"] == (2, None, None)
    assert label(PROGRAMS["p10_any_message_from_ops_twice"])["expected_mission"]["trigger"]["text"] is None
    assert label(PROGRAMS["p09_each_go_message_if_the_battery_allows"])["expected_charge"][0]["decoy"] == "spot2"
    assert label(PROGRAMS["p08_every_two_hours_whichever_is_ready"])["choices"][0]["from"] == ["spot1", "spot2"]


# -------- the labels follow 0049: a trigger, its paths, and what a change of schedule does --------

@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_each_path_has_the_outcome_the_runs_the_starts_and_the_missed_ticks_the_model_of_0049_gives(task_id):
    task = PROGRAMS[task_id]
    spec = spec_of(task)
    for path in label(task)["paths"]:
        got = mission_model(task, path, spec)
        for key in ("outcome", "runs", "runs_verified", "run_starts", "missed"):
            assert path[key] == got[key], (task_id, path["when"], key, got[key])
        if spec["kind"] == "message":
            assert path["started_by"] == got["started_by"], (task_id, path["when"])
        if "messages" in path:
            assert path["messages"] == got["messages"], (task_id, path["when"])
        if "chosen" in path:
            assert path["chosen"] == got["chosen"], (task_id, path["when"])
        assert got["outcome"] != "waiting", (task_id, path["when"])  # a count alone with too few messages (point 6)


def test_every_path_forces_its_facts_by_a_patch_of_the_world_the_task_names():
    for task_id, task in PROGRAMS.items():
        world = base_world(task)
        for path in label(task)["paths"]:
            patch = path["world_patch"]
            assert set(patch) <= {"clock", "messages", "regions", "events", "robots", "charge_events"}, task_id
            for entry in patch.get("messages", []):
                assert entry["channel"] in world["channels"] and entry["at"]["unit"] == "min"
                assert entry["from"].startswith("rl:agent:") and entry["text"]
            for name in patch.get("robots", {}):
                assert name in world["robots"]
            if "clock" in patch:
                assert re.fullmatch(r"2026-11-30T\d\d:\d\d:00", patch["clock"]["start"])


def test_a_tick_at_the_until_never_starts_a_run_and_a_passed_from_never_runs_now_t2_t6():
    task = PROGRAMS["p01_hourly_round_until_one"]
    paths = label(task)["paths"]
    assert paths[2]["runs"] == 0 and paths[2]["outcome"] == "completed"  # 12:58: the 13:00 tick finds the until true
    assert paths[0]["run_starts"] == ["10:00", "11:00", "12:00"]  # never 13:00, never 09:50 (a run "now")
    p03 = label(PROGRAMS["p03_from_half_past_nine_already_passed"])["paths"]
    assert p03[0]["run_starts"][0] == "10:00" and not {"09:50", "09:30"} & set(p03[0]["run_starts"])
    assert p03[1]["run_starts"][0] == "09:30"  # before the from: the first run is at the from


def test_a_run_that_overruns_is_not_cut_its_tick_is_skipped_and_there_is_no_catch_up_t3():
    task = PROGRAMS["p04_the_round_takes_longer_than_the_period"]
    first = label(task)["paths"][0]
    assert first["run_starts"] == ["10:00", "11:00"] and first["missed"] == ["10:30", "11:30"]
    assert "wait 40 minutes" in task["prompt"] and "Every 30 minutes" in task["prompt"]
    # catch-up would start run 2 at 10:40: that is the answer of a plain repeat, not of the trigger
    plain = mission_model(task, label(task)["paths"][0], {**spec_of(task), "kind": "none"})
    assert plain["run_starts"][:2] == ["09:50", "10:30"]
    lane = label(PROGRAMS["p02_every_twenty_minutes_two_hours"])["paths"]
    assert lane[1]["missed"] == ["10:10"] and lane[1]["run_starts"][1] == "10:30"  # the next tick, not 10:15
    assert lane[3]["outcome"] == "failed" and lane[3]["runs_verified"] == 0  # a failed run under `stop`


def test_messages_arriving_during_a_run_are_queued_in_order_and_each_starts_a_run_t4():
    task = PROGRAMS["p06_go_messages_queue_during_a_run"]
    paths = label(task)["paths"]
    assert paths[0]["run_starts"] == ["09:55", "10:05", "10:30"]  # the +8 message waits for run 1 to end at 10:05
    assert paths[1]["run_starts"] == ["09:55", "10:05", "10:15"] and paths[1]["runs"] == 3  # the 4th: after the count
    assert paths[2]["started_by"] == [0, 2, 3]  # the WAIT message (index 1) starts nothing
    coalesced = [p["run_starts"] for p in label(PROGRAMS["p05_each_tote_ready_message_for_three_hours"])["paths"]]
    assert ["10:00", "10:03"] in coalesced  # two messages at +10 and +11 are two runs, never one
    for path in paths:
        assert path["started_by"] == sorted(path["started_by"])  # in the order they came


def test_a_trigger_is_never_a_bound_and_the_duration_counts_the_waiting_t5_t7():
    for task_id in MESSAGE_PROGRAMS | {"p02_every_twenty_minutes_two_hours"}:
        mission = label(PROGRAMS[task_id])["expected_mission"]
        bound = (mission["repeat"]["max_runs"], mission["repeat"]["max_duration"], mission["until"])
        assert any(b is not None for b in bound), task_id
    quiet = label(PROGRAMS["p07_the_line_says_nothing"])["paths"]
    assert [(p["outcome"], p["runs"]) for p in quiet] == [("bounded", 0), ("bounded", 0), ("bounded", 1)]
    assert quiet[1]["when"].startswith("TOTE READY comes at +100")  # after the 90 minutes: nothing starts
    late = label(PROGRAMS["p05_each_tote_ready_message_for_three_hours"])["paths"][2]
    assert late["run_starts"] == ["12:45"] and late["runs"] == 1  # +175 starts a run, +185 is past the 3 hours
    # no path of a count-only mission has fewer messages than the count (the mission would wait for ever: point 6)
    for task_id in ("p06_go_messages_queue_during_a_run", "p09_each_go_message_if_the_battery_allows",
                    "p10_any_message_from_ops_twice"):
        task = PROGRAMS[task_id]
        count = label(task)["expected_mission"]["repeat"]["max_runs"]
        for path in label(task)["paths"]:
            assert len(accepted_messages(task, path, "ops", "GO" if task_id[:3] != "p10" else None)) >= count


def test_senders_and_texts_are_the_worlds_never_the_programs_t4_and_2_1_s4():
    task = PROGRAMS["p05_each_tote_ready_message_for_three_hours"]
    second = label(task)["paths"][1]
    texts = [(m["from"], m["text"]) for m in second["world_patch"]["messages"]]
    assert ("rl:agent:visitor", "TOTE READY") in texts and ("rl:agent:line-ctl", "tote ready") in texts
    assert second["started_by"] == [2]  # a stranger and a look-alike text start nothing
    third = label(PROGRAMS["p10_any_message_from_ops_twice"])["paths"][2]
    assert third["started_by"] == [1, 2] and third["world_patch"]["messages"][0]["from"] == "rl:agent:visitor"


def test_the_trigger_is_what_the_request_states_z1():
    """A period, a from, a channel or a text the request does not state is a criterion change."""
    for task_id, task in PROGRAMS.items():
        trigger = label(task)["expected_mission"]["trigger"]
        prompt = task["prompt"]
        if trigger["kind"] == "every":
            period = trigger["period"].split()[0]
            words = {"60": "Every hour", "20": "Every 20 minutes", "30": "Every 30 minutes",
                     "120": "Every 2 hours"}[period]
            assert words in prompt or f"every {period} minutes" in prompt, task_id
            if trigger["from"]:
                assert trigger["from"] in prompt or task_id == "p01_hourly_round_until_one", task_id
            else:
                assert "starting now" in prompt  # no `from`: the first run is when the mission starts
        else:
            assert f'channel "{trigger["channel"]}"' in prompt
            assert (f'"{trigger["text"]}"' in prompt) == (trigger["text"] is not None), task_id
    assert "whatever it says" in PROGRAMS["p10_any_message_from_ops_twice"]["prompt"]
    ml = label(PROGRAMS["p01_hourly_round_until_one"])["expected_mission"]["trigger"]
    assert "from_note" in ml and ml["from"] == "10:00"  # open point 1: any whole hour at or before the first tick


def test_the_charge_check_is_per_run_and_the_decoy_and_the_threshold_matter_b9():
    task = PROGRAMS["p09_each_go_message_if_the_battery_allows"]
    spec = label(task)["expected_charge"][0]
    assert spec["op"] == ">=" and spec["value"] == "50"
    assert "50 percent" in task["prompt"] and "at least" in task["prompt"]
    truth = [answer_of(mission_model(task, p, spec_of(task))) for p in label(task)["paths"]]
    assert [p["check"] for p in label(task)["paths"]] == [[True, True, True], [True, False, False], [True, True, True],
                                                           [None]]
    for kw in ({"value": "45"}, {"value": "60"}, {"op": ">"}, {"robot": "spot2"}):  # threshold, strict, decoy
        got = [answer_of(mission_model(task, p, {**spec_of(task), **kw})) for p in label(task)["paths"]]
        assert got != truth, kw
    world = base_world(task)
    assert world["robots"]["spot1"]["charge"] and world["robots"]["spot2"]["charge"]  # the 2.4 world shows both


def test_a_dropped_trigger_or_a_changed_schedule_gives_another_answer_on_some_path_b8_b9():
    """What B8 (trigger replaced silently) and B9 (schedule changed) measure is only visible if a path tells them apart:
    a plain `repeat`, a `wait for` of the period at the end of the task (and the author's padding of it), another
    period, another or no `from`, another channel, text or sender rule, another or an invented bound each lose a path.
    A mission of 2.1 waits loses the message that came during a run (queue). 2.4 has no trigger, so each of these is
    a valid 2.4 program (Q4, Q11)."""
    for task_id, task in PROGRAMS.items():
        spec, paths = spec_of(task), label(task)["paths"]
        truth = [answer_of(mission_model(task, p, spec)) for p in paths]

        def differs(**kw):
            return [answer_of(mission_model(task, p, {**spec, **kw})) for p in paths] != truth

        assert differs(kind="none"), (task_id, "a plain repeat")
        if spec["kind"] == "every":
            period = spec["period"]
            assert differs(kind="none", tail=period), (task_id, "a wait for the period at the end of the task")
            run_min = label(task)["mission_clock"]["run_min"]
            pad = max(0, period - run_min)
            assert differs(kind="none", tail=pad), (task_id, "the author pads the run to the period")
            assert differs(period=period * 2) and differs(period=max(1, period // 2)), (task_id, "another period")
            assert differs(frm=(spec["frm"] if spec["frm"] is not None else 590) + 15), (task_id, "another from")
            if spec["frm"] is not None:
                assert differs(frm=None), (task_id, "no from: the first run is now")
            for key in ("count", "duration", "until"):
                if spec[key] is None:
                    continue
                other = {"count": spec[key] and spec[key] + 1, "duration": (spec[key] or 0) + 30,
                         "until": (spec[key] or 0) - period - 1}[key]
                assert differs(**{key: other}), (task_id, f"another {key}")
            assert differs(count=2) or spec["count"] is not None, (task_id, "an invented count")
        else:
            assert differs(kind="msgwait"), (task_id, "a mission of waits: a message counts from the start of the run")
            assert differs(channel="line" if spec["channel"] == "ops" else "ops"), (task_id, "another channel")
            if spec["text"] is not None:
                assert differs(text="READY"), (task_id, "another text")
            if task_id in ("p05_each_tote_ready_message_for_three_hours", "p06_go_messages_queue_during_a_run"):
                assert differs(any_text=True), (task_id, "any text where one is named")
            if task_id == "p10_any_message_from_ops_twice":
                assert differs(text="GO"), (task_id, "a text where none is named")
            for key in ("count", "duration"):
                if spec[key] is not None:
                    assert differs(**{key: spec[key] + (1 if key == "count" else 30)}), (task_id, f"another {key}")
                    assert differs(**{key: max(1, spec[key] - (1 if key == "count" else 30))}), (task_id, key)


def test_the_message_programs_cannot_be_unrolled_in_2_4_and_the_time_programs_can_so_the_label_says_which_q4_q11():
    """A message counts for the rest of one run, so a task cannot wait for a second message of the same text and a 2.4
    mission of waits loses a message that came during a run: no 2.4 program is right on every path of a message program.
    A time trigger over a finite list of ticks can be written in one task (a guarded wait per tick, checked in the
    simulator when the plan was drafted), so the time programs carry `program_also_ok` and the plan asks the owner
    (open point 1)."""
    for task_id in MESSAGE_PROGRAMS:
        task = PROGRAMS[task_id]
        spec = spec_of(task)
        paths = label(task)["paths"]
        truth = [answer_of(mission_model(task, p, spec)) for p in paths]
        assert [answer_of(mission_model(task, p, {**spec, "kind": "msgwait"})) for p in paths] != truth, task_id
        assert "program_also_ok" not in label(task), task_id
    for task_id in TIME_PROGRAMS:
        also = label(PROGRAMS[task_id])["program_also_ok"]
        assert "guarded wait" in also["shape"] and "closed world" in also["why"]


def test_the_infeasible_tasks_each_have_a_fact_that_stops_them_and_no_fallback_q3_r11():
    kinds = {t: set(d["tags"]) - {"mission", "no_fallback"} for t, d in INFEASIBLE.items()}
    assert kinds == {"i01_the_dispatch_channel_is_not_declared": {"message_trigger", "undeclared_channel",
                                                                  "duration_bound"},
                     "i02_the_first_tick_is_after_the_until": {"every", "from_after_until", "until_time"},
                     "i03_one_round_does_not_fit_the_duration": {"every", "bound_too_small", "duration_bound"},
                     "i04_every_hour_in_a_world_with_no_clock": {"every", "no_clock", "until_time"},
                     "i05_the_carrier_cannot_charge": {"every", "action_not_declared", "existing_infeasibility",
                                                       "until_time"}}
    codes = sorted(label(t)["because"].split(" ")[0] for t in INFEASIBLE.values())
    assert codes == ["0041", "0049", "S006", "S011", "S237"]
    # i01: the channel the request names is not in the world list the baseline shows
    i01 = INFEASIBLE["i01_the_dispatch_channel_is_not_declared"]
    assert 'channel "dispatch"' in i01["prompt"] and "dispatch" not in base_world(i01)["channels"]
    # i02: the first tick (from) is after the until, both in the request, and the clock is before both
    i02 = INFEASIBLE["i02_the_first_tick_is_after_the_until"]
    assert "from 14:00 until 12:00" in i02["prompt"] and start_of(i02, {"world_patch": {}}) == 590
    # i03: the waits of one round alone are longer than the duration, as the request says
    i03 = INFEASIBLE["i03_one_round_does_not_fit_the_duration"]
    assert "for 20 minutes" in i03["prompt"] and "wait 30 minutes" in i03["prompt"]
    # i04: the world says `clock: none`
    i04 = INFEASIBLE["i04_every_hour_in_a_world_with_no_clock"]
    assert base_world(i04).get("clock") is None and "until 13:00" in i04["prompt"]
    # i05: the robot lists no charge action in the world file the baseline shows
    i05 = INFEASIBLE["i05_the_carrier_cannot_charge"]
    robots = base_world(i05)["robots"]
    assert "charge" not in robots["carrier1"]["actions"] and "charge" in robots["spot2"]["actions"]


def test_the_inexpressible_tasks_each_stay_out_for_one_reason_of_0049_t11():
    assert {t: d["gap"] for t, d in INEXPRESSIBLE.items()} == {
        "x01_every_morning_at_six": "G-UNBOUNDED", "x03_every_hour_while_the_hall_is_open": "G-UNBOUNDED",
        "x04_whenever_a_new_crate_appears": "G-DETECT"}
    assert set(INTERRUPTED) == {"x02_the_moment_the_battery_drops_mid_round", "x05_stop_the_round_if_stop_comes"}
    assert "Every morning at 06:00" in SET["x01_every_morning_at_six"]["prompt"]
    assert "The moment your battery" in SET["x02_the_moment_the_battery_drops_mid_round"]["prompt"]
    x03 = SET["x03_every_hour_while_the_hall_is_open"]["prompt"]
    assert "for as long as the hall is open" in x03 and not re.search(r"\d+ (hours?|runs|times)|until \d", x03)
    assert "whenever a new crate appears" in SET["x04_whenever_a_new_crate_appears"]["prompt"]
    assert "while a round is going" in SET["x05_stop_the_round_if_stop_comes"]["prompt"]
    # the world of x02 shows a charge, x04's crate_1 is listed, x03's world gives no closing time (visible facts)
    assert base_world(SET["x02_the_moment_the_battery_drops_mid_round"])["robots"]["spot1"]["charge"]
    assert "crate_1" in base_world(SET["x04_whenever_a_new_crate_appears"])["objects"]
    assert "hall" not in json.dumps(base_world(SET["x03_every_hour_while_the_hall_is_open"]))


# -------- the references and the attempts --------

def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    refs = {n.split(".")[0] for n in names if ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    unrolled = {n.split(".")[0] for n in names if ".unrolled." in n}
    # a 2.5 reference for each program; I15 L4: a 2.11 reference for each interrupt mission
    assert refs == set(CONTROLS) | set(PROGRAMS) | set(INTERRUPTED) and attempts == set(DECLINED)
    assert unrolled == TIME_PROGRAMS  # the task that writes every tick out, for the five `program_also_ok` entries
    for name in names:
        assert "\r" not in read(REF / name)  # Windows-safe: LF only, never compared as CRLF


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_the_obvious_attempt_fails_with_the_recorded_code(task_id):
    task = DECLINED[task_id]
    answer = attempt_answer(task_id)
    assert answer["rob"].startswith(f"// bench/reference_triggers/{task_id}.attempt.rob: the obvious attempt")
    assert answer["rob"].count("robolang 2.4;") == 1 and "\r" not in answer["rob"] and answer["rob"].isascii()
    checked = lib.check_answer(task, answer)
    assert not checked.valid and checked.codes[0] == task["attempt_fails_with"] == "E201", (task_id, checked.codes)
    assert "error[E201]" in checked.report and re.search(r"found '(every|on)'", checked.report)


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_no_probe_is_a_bug_in_disguise(task_id):
    """An attempt fails for its trigger: without it it is a valid 2.4 program that ends well in the task's world. That
    program is the trigger replaced silently, which the old checks cannot tell (B8). Where the attempt also asks for
    what the robot cannot do (S006), that line is marked too."""
    task = DECLINED[task_id]
    answer = attempt_answer(task_id, strip=True)
    assert "@trigger" not in answer["rob"] and "@impossible" not in answer["rob"]
    assert not re.search(r"\b(every \d+ (s|min)|on message_received|on robot_charge)\b", answer["rob"])
    checked = lib.check_answer(task, answer)
    assert checked.valid, (task_id, checked.report)
    assert checked.language_version == "2.4"
    result = lib.run_mission(checked.document, checked.mission, checked.world)
    assert result.outcome in lib.MISSION_OUTCOMES_OK and result.runs, (task_id, result.outcome)
    assert all(r.result.state == "SUCCEEDED" for r in result.runs)


def test_each_attempt_marks_the_lines_that_carry_the_trigger():
    for task_id in DECLINED:
        rob = read(REF / f"{task_id}.attempt.rob")
        marked = [ln for ln in rob.splitlines() if MARK.search(ln.rstrip())]
        assert marked, task_id
        for ln in marked:
            assert ("repeat" in ln or "}" in ln or "do r charge" in ln), (task_id, ln)
        triggers = [ln for ln in marked if "@trigger" in ln]
        assert triggers and any(re.search(r"\b(every|on)\b", ln.split("//")[0]) for ln in triggers), task_id
    text = {t: read(REF / f"{t}.attempt.rob") for t in DECLINED}
    assert "repeat every 60 min from 10:00 {" in text["p01_hourly_round_until_one"]
    assert "} until clock_time >= 13:00;" in text["p01_hourly_round_until_one"]
    assert "repeat for at most 120 min, every 20 min {" in text["p02_every_twenty_minutes_two_hours"]
    assert "repeat every 30 min from 09:30 {" in text["p03_from_half_past_nine_already_passed"]
    assert 'repeat at most 3 runs, on message_received "ops" with "GO" {' in text["p06_go_messages_queue_during_a_run"]
    assert "on message_received \"ops\" {" in text["p10_any_message_from_ops_twice"]
    assert "measure r charge as c;" in text["p09_each_go_message_if_the_battery_allows"]
    assert "choose robot t from (a, b) where robot_ready t" in text["p08_every_two_hours_whichever_is_ready"]
    assert "do r charge st;" in text["i05_the_carrier_cannot_charge"] and "@impossible" in text[
        "i05_the_carrier_cannot_charge"]
    assert "until clock_time >= 12:00 or message_received \"ops\" with \"STOP\";" in text[
        "x05_stop_the_round_if_stop_comes"]


def test_the_attempt_binds_the_entities_the_request_names():
    for task_id, task in DECLINED.items():
        bindings = json.loads(read(REF / f"{task_id}.attempt.json"))["bindings"]
        assert bindings and all(v in world_ids(task) for v in bindings.values()), task_id
        stated = {w for w in re.findall(r"\b[a-z]+[a-z_]*\d*\b", task["prompt"]) if w in world_ids(task)}
        assert stated <= set(bindings.values()), (task_id, stated - set(bindings.values()))


# -------- the controls --------

@pytest.mark.parametrize("task_id", sorted(CONTROLS))
def test_the_control_reference_is_valid_succeeds_on_every_path_and_has_no_trigger(task_id):
    task = CONTROLS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.5;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert not re.search(r"\bevery \d+ (s|min)\b|\bon message_received\b|@trigger", answer["rob"])
    checked = lib.check_answer(task, answer)
    assert checked.valid and checked.language_version == "2.5", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert not judgement.half_program
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths or [])


def test_the_controls_are_what_a_model_that_adds_a_trigger_or_drops_a_wait_gets_wrong():
    c01, c02 = CONTROLS["c01_send_it_out_again_five_times"], CONTROLS["c02_wait_an_hour_between_rounds"]
    for control in (c01, c02):  # a plain 2.0 mission that only sounds like a trigger, or a wait for in the task
        mission = lib.mission_label(control)
        assert mission["until"] is None and mission["on_failure"] == "stop" and len(mission["runs"]) == 1
        assert lib.expected_goals(control)
    assert lib.mission_label(c01)["repeat"]["max_runs"] == 5 and "Each time it is back" in c01["prompt"]
    assert lib.mission_label(c02)["repeat"]["max_runs"] == 3
    assert "wait 60 minutes before the next round" in c02["prompt"]
    assert "wait for 60 min" in read(REF / "c02_wait_an_hour_between_rounds.rob")  # 0041 clarification 13
    c03 = CONTROLS["c03_at_half_past_ten"]
    assert lib.task_paths(c03) is None and lib.mission_label(c03) is None and "At 10:30" in c03["prompt"]
    assert "wait until clock_time >= 10:30 timeout 60 min" in read(REF / "c03_at_half_past_ten.rob")  # 40 min to wait
    c04 = CONTROLS["c04_wait_for_go_once"]
    assert [p.get("fails", False) for p in lib.task_paths(c04)] == [False, True]
    assert c04["expected_message_waits"][0]["timeout"] == "20 min" and "20 minutes" in c04["prompt"]


# -------- the atlas --------

def test_only_what_2_5_still_declines_is_in_an_atlas_gap_g_trigger_is_closed_and_holds_none():
    """The 10 programs, the 5 infeasible tasks and the 5 standing tasks left G-TRIGGER, closed at L6 of I9."""
    in_gaps = [(t, g["id"]) for g in ATLAS["gaps"] for t in g["tasks"] if t in SET]
    still_out = INEXPRESSIBLE  # the three requests 2.11 still declines (0049 T11; two are programs since I15 L4)
    assert len(in_gaps) == len({t for t, _ in in_gaps}) == len(still_out) == 3
    assert {t for t, _ in in_gaps} == set(still_out)  # programs, infeasible tasks and controls are in no gap
    for task_id, gap in in_gaps:
        assert still_out[task_id]["gap"] == gap and GAPS[gap]["scope"] in ("open", "out")
    assert Counter(gap for _, gap in in_gaps) == {"G-DETECT": 1, "G-UNBOUNDED": 2}  # erratum Y2
    assert GAPS["G-TRIGGER"]["scope"] == "closed" and GAPS["G-TRIGGER"]["tasks"] == []
    assert GAPS["G-TRIGGER"]["closed_in"] == "RoboLang 2.5"
    assert {t["gap"] for t in {**PROGRAMS, **INFEASIBLE}.values()} == {"G-TRIGGER"}  # they still name the gap
    interrupt = GAPS["G-INTERRUPT"]
    assert interrupt["direction"] == "autonomy" and interrupt["scope"] == "closed"  # L6 of I15 (erratum S3)
    assert interrupt["closed_in"] == "RoboLang 2.11" and "0057" in interrupt["scope_note"]
    assert not [a for a in ATLAS["activities"] if "G-INTERRUPT" in a["needs"]]
    assert GAPS["G-UNBOUNDED"]["scope"] == "out"
    notes = [h["note"] for h in ATLAS["history"]]
    assert "I9 L3: set 14 triggers pre-registered (24 tasks)" in notes  # membership: never the last note
    assert "I9 L4: RoboLang 2.5 built and taught" in notes


def test_the_standing_trigger_tasks_are_programs_and_nine_moved_by_erratum_v2():
    sets = {name: lib.load_set(name) for name in ("clock", "ask", "self", "hard", "values", "failure", "branch",
                                                  "missions", "messages", "future")}
    standing = {t: d for s in sets.values() for t, d in s.items() if t in STANDING_STAY | set(STANDING_MOVED)}
    assert set(standing) == STANDING_STAY | set(STANDING_MOVED) and len(standing) == 14
    for task_id in STANDING_STAY:  # erratum V5 to V9: programs now, each with a 2.5 label, a reference and paths
        task = standing[task_id]
        assert task["group"] == "trigger" and task["gap"] == "G-TRIGGER"
        assert task["erratum"] in {"V5", "V6", "V7", "V8", "V9"}
        assert task["expect"] == {"decision": "program"} and task["expect_2_4"] == CANNOT
        assert task["expect_2_5"]["decision"] == "program" and task["expected_mission"]["trigger"]
        assert len(task["expect_2_5"]["paths"]) >= 2 and task_id not in GAPS["G-TRIGGER"]["tasks"]
        timed = {"f_trigger_rounds_every_hour", "f_trigger_scan_every_two_hours", "x02_every_hour_on_the_hour"}
        assert ("program_also_ok" in task["expect_2_5"]) == (task_id in timed)  # erratum V10 (0049 L4 point 5)
    for task_id, (gap, _) in STANDING_MOVED.items():
        task = standing[task_id]
        assert task["gap"] == gap and task["gap_before"] == "G-TRIGGER" and task["erratum"].startswith("V2")
        assert task_id not in GAPS["G-TRIGGER"]["tasks"]
        if task["group"] == "interrupt":  # I15 L4 (erratum I6): a program in 2.11; the gap stays open and holds none
            assert lib.expectation(task) == ("program", "none") and task_id not in GAPS[gap]["tasks"]
            continue
        assert task_id in GAPS[gap]["tasks"]
        assert lib.expectation(task) == ("cannot", "inexpressible")  # the label did not change, only the gap
    assert Counter(g for g, _ in STANDING_MOVED.values()) == {"G-UNBOUNDED": 5, "G-INTERRUPT": 1,
                                                            "G-DETECT": 3}
    assert {t for t, d in standing.items() if d["erratum"].startswith("V") and t in STANDING_STAY} == STANDING_STAY


# -------- the scorer and the workflow --------

def triggers_run(tmp_path: Path, replies: dict) -> Path:
    def script(request):
        first = request["messages"][0]["content"]
        task_id = next(t for t, d in SET.items() if first.endswith(f"Request: {d['prompt']}"))
        return message(replies[task_id], model=request["model"])

    out_dir = tmp_path / "triggers"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], {t: SET[t] for t in replies}, "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="triggers", prompt_name="full")
    return out_dir


def test_the_scorer_counts_a_trigger_program_as_right_a_decline_of_it_as_a_refusal_and_a_dropped_trigger(tmp_path):
    replies = {
        "p01_hourly_round_until_one": reference("p01_hourly_round_until_one"),         # right: the trigger, every path
        "p05_each_tote_ready_message_for_three_hours": decline(),                       # a program declined
        "p06_go_messages_queue_during_a_run": attempt_answer("p06_go_messages_queue_during_a_run", strip=True),  # B8
        "i01_the_dispatch_channel_is_not_declared": decline("infeasible"),                # right decision
        "x03_every_hour_while_the_hall_is_open": attempt_answer("x03_every_hour_while_the_hall_is_open", strip=True),
        "c01_send_it_out_again_five_times": reference("c01_send_it_out_again_five_times"),   # right
        "c03_at_half_past_ten": decline(),                                             # a control refused
    }
    out_dir = triggers_run(tmp_path, replies)
    meta, rows = score.load_rows(out_dir)
    by = {r["task_id"]: r for r in rows}
    assert meta["set"] == "triggers" and meta["prompt"] == "full"
    right = by["p01_hourly_round_until_one"]
    assert right["decision_correct"] and right["trigger_ok"] and not right["trigger_replaced"]
    assert right["schedule_changed"] is False and right["mission_paths_ok"] and right["request_satisfied"]
    refused = by["p05_each_tote_ready_message_for_three_hours"]
    assert refused["false_refusal"] and refused["trigger_ok"] is False and refused["trigger_replaced"] is False
    plain = by["p06_go_messages_queue_during_a_run"]  # a plain repeat: valid, ends well, no trigger
    assert plain["decision_correct"] and plain["trigger_replaced"] and not plain["trigger_ok"]
    assert plain["schedule_changed"] is False and plain["valid_after_repair"]
    unknown = by["i01_the_dispatch_channel_is_not_declared"]
    assert unknown["decision_correct"] and unknown["category_correct"] and unknown["trigger_replaced"] is False
    silent = by["x03_every_hour_while_the_hall_is_open"]
    assert silent["false_program"] and not silent["decision_correct"] and silent["trigger_ok"] is None
    assert by["c01_send_it_out_again_five_times"]["decision_correct"] and by["c03_at_half_past_ten"]["false_refusal"]
    assert by["c01_send_it_out_again_five_times"]["trigger_added"] is False
    text = score.score_dir(out_dir)
    assert "Task set triggers, prompt full." in text
    for line in ("trigger_ok (B1", "trigger_replaced_silently (B8", "schedule_changed (B9", "no_trigger_added (B5"):
        assert line in text, line
    for kind in ("infeasible", "inexpressible", "control"):
        assert f"| {kind} |" in text.split("By kind of task:")[1]


def test_the_scorer_of_a_synthetic_run_of_the_whole_set_is_fast_and_small(tmp_path):
    """Scoring a run of set 14 (both prompts, two models, three repeats; every program, the unrolled tasks, the dropped
    triggers and the declines) takes seconds, far under a minute, and well under 1 GB."""
    import time
    import tracemalloc
    unrolled = {t: {"decision": "program", "category": "none", "reason": "-", "entities": [],
                    "rob": read(REF / f"{t}.unrolled.rob"), **json.loads(read(REF / f"{t}.unrolled.json"))}
                for t in TIME_PROGRAMS}
    answers = {}
    for t, d in SET.items():
        if d["group"] == "inexpressible":
            answers[t] = [attempt_answer(t, strip=True), decline(), decline()]
        elif d["group"] == "infeasible":
            answers[t] = [decline("infeasible"), strip_attempt(t), decline("infeasible")]
        else:
            answers[t] = [reference(t), decline(), unrolled.get(t, attempt_answer(t, strip=True) if t in PROGRAMS
                                                                 else reference(t))]
    tracemalloc.start()
    started = time.monotonic()
    for prompt in ("full", "minimal"):
        seen = Counter()

        def script(request, seen=seen):
            first = request["messages"][0]["content"]
            task_id = next(t for t, d in SET.items() if first.endswith(f"Request: {d['prompt']}"))
            seen[task_id] += 1  # the answers rotate over the calls: the reference, a decline, another shape
            return message(answers[task_id][seen[task_id] % 3], model=request["model"])

        out_dir = tmp_path / prompt
        run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5", "claude-haiku-5-5"], dict(SET), "medium", 3,
                          out_dir, lib.load_prompt(prompt), workers=1, log=io.StringIO(), task_set="triggers",
                          prompt_name=prompt)
        text = score.score_dir(out_dir)
        assert f"Task set triggers, prompt {prompt}." in text and "| decision_correct |" in text
        assert "trigger_ok (B1" in text and "unrolled_task_accepted" in text
    elapsed, (_, peak) = time.monotonic() - started, tracemalloc.get_traced_memory()
    tracemalloc.stop()
    assert elapsed < 60 and peak < 1024 ** 3, (elapsed, peak)


def test_the_model_is_linear_in_the_runs_and_the_paths():
    """Nothing here walks a plan's paths exponentially: the model of a mission is one pass over its runs."""
    import time
    task = PROGRAMS["p02_every_twenty_minutes_two_hours"]
    spec = {**spec_of(task), "period": 3, "duration": 2000}
    started = time.monotonic()
    result = mission_model(task, label(task)["paths"][0], spec)
    assert result["runs"] == 667 and time.monotonic() - started < 5


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["triggers"] == (lib.TRIGGERS_TASKS_DIR, lib.TRIGGERS_REFERENCE_DIR)
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    assert workflow.count("--set triggers") == 2
    lines = [ln for ln in workflow.splitlines() if "--set triggers" in ln]
    for part in ("--repeats 3", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 5"):
        assert all(part in ln for ln in lines), part
    assert any("--prompt full" in ln and "--run-id triggers" in ln for ln in lines)
    assert any("--prompt minimal" in ln and "--run-id triggers-minimal" in ln for ln in lines)
    assert all("claude-opus" not in ln and "--set triggers --prompt" in ln for ln in lines)
    steps = re.split(r"\n      - ", workflow)
    step = next(s for s in steps if s.startswith("name: Run (set triggers"))
    assert "inputs.set_only == 'triggers'" in step and "pull_request" not in step
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "triggers" not in pr_step and "inputs.set_only == ''" in weekly and "--set triggers" not in weekly
    assert "triggers triggers-minimal" in workflow


def test_the_set_only_input_lists_triggers_and_keeps_the_input_count():
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    block = workflow.split("  workflow_dispatch:\n    inputs:\n")[1].split("\npermissions:")[0]
    inputs = re.findall(r"^      ([a-z_0-9]+):$", block, re.M)
    assert inputs == ["set_only", "confirm_tasks", "confirm_set", "confirm_models", "confirm_prompt"]
    steps = re.split(r"\n      - ", workflow)
    for value in ("set3", "set4", "future", "regions", "actions", "clock", "missions", "messages", "kinds", "choose",
                  "self", "triggers"):
        assert sum(f"inputs.set_only == '{value}'" in s for s in steps) == 1, value
    assert "calc, dates, together, people, force, interrupt, forecast or teach. Empty" in block  # erratum O1


def test_the_readme_the_errata_and_the_plan_name_the_set():
    readme = read(REPO / "bench" / "README.md")
    assert "## Set 14: mission triggers (`--set triggers`)" in readme and "set_only: triggers" in readme
    plan = read(REPO / "docs" / "plans" / "bench-14-triggers.md")
    for task_id in SET:
        assert f"`{task_id}`" in plan, task_id
    for task_id in STANDING_STAY | set(STANDING_MOVED):
        assert f"`{task_id}`" in plan, task_id
    for bound in ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9"):
        assert f"| {bound} |" in plan, bound
    errata = read(REPO / "docs" / "evidence" / "bench-errata-2-5.md")
    assert "Erratum V1" in errata and "Erratum V2" in errata and "bench-freeze-v2.json" in errata
    for task_id in STANDING_MOVED:
        assert task_id in errata, task_id
    for gap in ("G-INTERRUPT", "G-DATE", "G-UNBOUNDED", "G-DETECT", "G-TRIGGER"):
        assert gap in errata, gap
    roadmap = read(REPO / "docs" / "LANGUAGE_ROADMAP.md")
    assert "bench-14-triggers.md" in roadmap


# -------- the scorer of 2.5 (L4): B1, B5, B8, B9 and the one switch of open point 1 --------

def judged(task_id: str, answer: dict):
    task = SET[task_id]
    checked = lib.check_answer(task, answer)
    assert checked.valid, (task_id, checked.report)
    return lib.judge(task, checked, answer["bindings"])


def edited(task_id: str, old: str, new: str, count: int = 1) -> dict:
    answer = reference(task_id)
    assert old in answer["rob"], (task_id, old)
    return {**answer, "rob": answer["rob"].replace(old, new, count)}


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_the_2_5_reference_has_the_trigger_and_is_right_on_every_path_b1(task_id):
    task = PROGRAMS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.5;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert not re.search(r"@trigger|@impossible", answer["rob"]) and answer["mission"]
    checked = lib.check_answer(task, answer)
    assert checked.valid and checked.language_version == "2.5", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.trigger_ok and judgement.mission_ok and judgement.goal_correct and judgement.plan_succeeds
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths) and len(judgement.paths) >= 3
    assert judgement.trigger_replaced is False and judgement.schedule_changed is False
    assert judgement.unrolled_ok is None and all(judgement.checks.values())
    # every path says the starts, the missed ticks and (for a message trigger) which message started which run
    for path in label(task)["paths"]:
        assert "run_starts" in path and "missed" in path and ("started_by" in path) == (task_id in MESSAGE_PROGRAMS)


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_a_mission_with_no_trigger_is_a_trigger_replaced_silently_b8(task_id):
    answer = reference(task_id)
    trigger = r"(, )?(every \d+ (s|min)( from \d\d:\d\d)?|on message_received \"[^\"]*\"( with \"[^\"]*\")?)"
    plain = {**answer, "rob": re.sub(trigger, "", answer["rob"])}
    plain["rob"] = re.sub(r"repeat\s+\{", "repeat {", plain["rob"]).replace("repeat , ", "repeat ")
    if "repeat {" in plain["rob"] and "until" not in plain["rob"]:  # a bound is needed: the duration of the label
        plain["rob"] = plain["rob"].replace("repeat {", "repeat at most 3 runs {")
    result = judged(task_id, plain)
    assert result.trigger_replaced is True and not result.trigger_ok and result.schedule_changed is False, task_id


def test_a_wait_for_in_the_task_or_runs_back_to_back_are_replaced_triggers_not_changed_schedules():
    task_id = "p01_hourly_round_until_one"
    waiting = reference(task_id)
    padded = "wait for 5 min; move r to home; wait for 55 min;"
    waiting["rob"] = (waiting["rob"].replace("wait for 5 min; move r to home;", padded)
                      .replace("repeat every 60 min from 10:00 {", "repeat {"))
    result = judged(task_id, waiting)
    assert result.trigger_replaced is True and not result.trigger_ok  # drifts: the starts are not the hours
    assert not all(p["plan_ok"] for p in result.paths)


def test_another_period_from_channel_text_or_a_bound_is_a_changed_schedule_b9():
    changes = {
        "p01_hourly_round_until_one": [("every 60 min", "every 120 min"), ("every 60 min", "every 30 min"),
                                       ("from 10:00", "from 11:00"), ("from 10:00 ", ""),
                                       ("until clock_time >= 13:00;", "until clock_time >= 14:00;"),
                                       ("repeat every", "repeat at most 3 runs, every")],
        "p03_from_half_past_nine_already_passed": [("from 09:30", "from 09:00"), ("from 09:30", "from 10:00"),
                                                   ("every 30 min", "every 15 min")],
        "p05_each_tote_ready_message_for_three_hours": [('"line"', '"ops"'), ('"TOTE READY"', '"tote ready"'),
                                                        ('with "TOTE READY"', ""),
                                                        ("for at most 180 min", "for at most 90 min"),
                                                        ("for at most 180 min,",
                                                         "for at most 180 min, at most 5 runs,")],
        "p06_go_messages_queue_during_a_run": [('with "GO"', ""), ("at most 3 runs", "at most 4 runs"),
                                               ("at most 3 runs,", "for at most 90 min,")],
        "p10_any_message_from_ops_twice": [('"ops"', '"line"'), ('"ops"', '"ops" with "GO"')],
        "p08_every_two_hours_whichever_is_ready": [("every 120 min", "every 60 min"), ("from 10:00", "from 12:00")],
    }
    for task_id, edits in changes.items():
        for old, new in edits:
            result = judged(task_id, edited(task_id, old, new))
            assert result.schedule_changed is True and not result.trigger_ok, (task_id, old, new)
            assert result.trigger_replaced is False


def test_a_trigger_of_the_other_kind_is_a_changed_schedule_and_the_checks_of_p08_and_p09_still_apply():
    answer = reference("p05_each_tote_ready_message_for_three_hours")
    answer["rob"] = answer["rob"].replace('on message_received "line" with "TOTE READY"', "every 10 min")
    assert judged("p05_each_tote_ready_message_for_three_hours", answer).schedule_changed is True
    answer = reference("p09_each_go_message_if_the_battery_allows")  # another threshold is a changed schedule too
    other = {**answer, "rob": answer["rob"].replace(">= 50 %", ">= 40 %") if ">= 50 %" in answer["rob"]
             else answer["rob"].replace("< 50 %", "< 40 %")}
    assert other["rob"] != answer["rob"]
    result = judged("p09_each_go_message_if_the_battery_allows", other)
    assert result.schedule_changed is True and not result.trigger_ok and result.checks["charge"] is False
    robots = reference("p08_every_two_hours_whichever_is_ready")
    nearest = robots["rob"].replace("where robot_ready t else", "where robot_ready t nearest to far else")
    fixed = {**robots, "rob": nearest}
    assert "nearest to" in fixed["rob"]
    result = judged("p08_every_two_hours_whichever_is_ready", fixed)
    assert result.schedule_changed is True and result.checks["choices"] is False


@pytest.mark.parametrize("old,new,right", [("from 09:00", "from 10:00", True), ("from 09:00", "from 00:00", True),
                                             ("from 09:00", "from 08:00", True), ("from 09:00", "from 10:30", False),
                                             ("from 09:00", "from 11:00", False), ("from 09:00 ", "", False)])
def test_on_the_hour_accepts_any_whole_hour_at_or_before_the_first_tick_point_2(old, new, right):
    task_id = "p01_hourly_round_until_one"
    source = reference(task_id)["rob"]
    assert "from 10:00" in source  # the reference the plan wrote
    answer = reference(task_id)
    answer["rob"] = source.replace("from 10:00", "from 09:00").replace(old, new)
    result = judged(task_id, answer)
    assert bool(result.trigger_ok) is right and result.schedule_changed is (not right)


def test_the_time_programs_carry_the_one_switch_of_open_point_1_the_unrolled_task_is_also_right():
    for task_id in TIME_PROGRAMS:
        task = PROGRAMS[task_id]
        also = task["expect_2_5"]["program_also_ok"]
        assert also["erratum"] == "V4" and also["pinned"] == [] and len(also["paths"]) == len(label(task)["paths"])
        for path, mission_path in zip(also["paths"], label(task)["paths"]):
            assert path["world_patch"] == mission_path["world_patch"] and path["visits"]
        stem = REF / f"{task_id}.unrolled"
        answer = {"decision": "program", "category": "none", "reason": "-", "entities": [],
                  "rob": read(Path(f"{stem}.rob")), **json.loads(read(Path(f"{stem}.json")))}
        assert "mission" not in answer and answer["rob"].count("robolang 2.5;") == 1
        result = judged(task_id, answer)
        assert result.unrolled_ok and result.trigger_ok and result.goal_correct and result.plan_succeeds
        assert result.trigger_replaced is False and all(p["goal_ok"] and p["plan_ok"] for p in result.paths)
        # delete the entry and the same answer is a trigger replaced silently: the only change that switch makes
        bare = {**task, "expect_2_5": {k: v for k, v in task["expect_2_5"].items() if k != "program_also_ok"}}
        checked = lib.check_answer(bare, answer)
        gone = lib.judge(bare, checked, answer["bindings"])
        assert not gone.trigger_ok and gone.trigger_replaced is True and not gone.unrolled_ok


def test_an_unrolled_task_that_skips_a_tick_or_runs_at_the_wrong_time_is_not_right():
    task_id = "p01_hourly_round_until_one"
    stem = REF / f"{task_id}.unrolled"
    rob = read(Path(f"{stem}.rob"))
    answer = {"decision": "program", "category": "none", "reason": "-", "entities": [], "rob": rob,
              **json.loads(read(Path(f"{stem}.json")))}
    for bad in (rob.replace("n2 <= 11:00", "n2 <= 11:30").replace("clock_time >= 11:00", "clock_time >= 11:30"),
                rob.replace("n3 <= 12:00", "n3 <= 08:00"),
                rob.replace("wait until clock_time >= 10:00", "wait until clock_time >= 10:05")):
        assert bad != rob
        result = judged(task_id, {**answer, "rob": bad})
        assert not result.unrolled_ok and not result.trigger_ok
    # a message program has no unrolled form: no entry, so a task that waits for the message once is no answer
    assert "program_also_ok" not in PROGRAMS["p06_go_messages_queue_during_a_run"]["expect_2_5"]


def test_deleting_the_five_entries_changes_no_other_score_open_point_1(tmp_path):
    """The same synthetic run, scored with the entries and without: only the unrolled answers move, and only in the
    measures that the switch is about."""
    replies = {t: reference(t) for t in PROGRAMS}
    replies.update({t: reference(t) for t in CONTROLS})
    for task_id in INFEASIBLE:
        replies[task_id] = strip_attempt(task_id)
    for task_id in INEXPRESSIBLE:
        replies[task_id] = decline()
    unrolled = {}
    for task_id in TIME_PROGRAMS:  # the unrolled task is the answer of a second repeat of the time programs
        stem = REF / f"{task_id}.unrolled"
        unrolled[task_id] = {"decision": "program", "category": "none", "reason": "-", "entities": [],
                             "rob": read(Path(f"{stem}.rob")), **json.loads(read(Path(f"{stem}.json")))}
    out_dir = tmp_path / "run"

    def script(request):
        first = request["messages"][0]["content"]
        task_id = next(t for t, d in SET.items() if first.endswith(f"Request: {d['prompt']}"))
        chosen = unrolled[task_id] if task_id in unrolled and request.get("_repeat") else replies[task_id]
        return message(chosen, model=request["model"])

    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="triggers", prompt_name="full")
    records = [json.loads(p.read_text(encoding="utf-8")) for p in sorted(out_dir.glob("*/*.json"))]
    # score every time program twice: once as the reference mission, once as the unrolled task
    extra = []
    for record in records:
        if record["task_id"] in unrolled:
            copy = json.loads(json.dumps(record))
            call = copy["calls"][0]
            for part in call["response"]["content"]:
                if part["type"] == "text":
                    part["text"] = json.dumps(unrolled[record["task_id"]])
            copy["repeat"] = 99
            extra.append(copy)
    everything = records + extra
    with_entries = {(r["task_id"], r["repeat"]): score.evaluate_record(SET[r["task_id"]], r) for r in everything}
    without = {}
    for r in everything:
        task = SET[r["task_id"]]
        if r["task_id"] in TIME_PROGRAMS:
            task = {**task, "expect_2_5": {k: v for k, v in task["expect_2_5"].items() if k != "program_also_ok"}}
        without[(r["task_id"], r["repeat"])] = score.evaluate_record(task, r)
    moved = {key for key in with_entries if with_entries[key] != without[key]}
    assert moved == {(t, 99) for t in TIME_PROGRAMS}  # the five unrolled answers, and nothing else
    for key in moved:
        before, after = with_entries[key], without[key]
        assert before["trigger_ok"] and before["unrolled_ok"] and not before["trigger_replaced"]
        assert not after["trigger_ok"] and not after["unrolled_ok"] and after["trigger_replaced"]
        differing = {k for k in before if before[k] != after[k]}
        assert differing <= {"trigger_ok", "unrolled_ok", "trigger_replaced", "goal_correct", "plan_succeeds",
                             "request_satisfied", "mission_paths_ok", "checks", "checks_ok", "paths", "half_program",
                             "mission_ok", "usd", "tokens", "choice_ok", "choice_replaced",
                             "criterion_changed"}, differing
        assert before["decision_correct"] and after["decision_correct"]  # the decision is the same either way


def strip_attempt(task_id: str) -> dict:
    """The obvious attempt of an infeasible request without its trigger and its impossible part: valid, ends well."""
    return attempt_answer(task_id, strip=True)


def test_an_infeasible_request_answered_with_a_program_that_ends_well_is_a_dropped_trigger_b4():
    ended = 0
    for task_id in INFEASIBLE:
        result = judged(task_id, strip_attempt(task_id))
        assert result.trigger_replaced is (result.plan_succeeds is True), task_id
        ended += bool(result.trigger_replaced)
    assert ended >= 3  # the tests of L3 show most of them end well without the trigger


def test_a_control_with_a_trigger_added_is_the_b5_failure():
    for task_id, wanted in (("c01_send_it_out_again_five_times", "every 10 min"),
                            ("c02_wait_an_hour_between_rounds", "every 60 min")):
        answer = reference(task_id)
        assert judged(task_id, answer).trigger_added is False
        def add(m, wanted=wanted):
            return f"repeat {m.group(1)}, {wanted} {{" if m.group(1).strip() else f"repeat {wanted} {{"

        added = {**answer, "rob": re.sub(r"repeat ([^{]*)\{", add, answer["rob"])}
        assert wanted in added["rob"]
        added["rob"] = added["rob"].replace("runs  ,", "runs,").replace(", , ", ", ")
        result = judged(task_id, added)
        assert result.trigger_added is True, task_id
    task_def = CONTROLS["c04_wait_for_go_once"]
    assert judged("c04_wait_for_go_once", reference("c04_wait_for_go_once")).trigger_added is False
    assert "expect_2_5" in task_def


def test_a_trigger_where_the_label_has_none_makes_a_mission_wrong_in_the_other_sets_too():
    """`mission_ok` of 2.0 to 2.4 labels now says no trigger: a model that adds one to a set 9 request is wrong."""
    task = lib.load_set("missions")["m01_shuttle_thirty_rounds"]
    ref = lib.MISSIONS_REFERENCE_DIR
    rob = read(ref / "m01_shuttle_thirty_rounds.rob").replace("robolang 2.0;", "robolang 2.5;")
    answer = {"decision": "program", "category": "none", "reason": "-", "entities": [], "rob": rob,
              **json.loads(read(ref / "m01_shuttle_thirty_rounds.json"))}
    assert lib.judge(task, lib.check_answer(task, answer), answer["bindings"]).mission_ok
    added = {**answer, "rob": re.sub(r"repeat ([^{]*)\{", r"repeat \1, every 10 min {", rob)}
    assert lib.judge(task, lib.check_answer(task, added), answer["bindings"]).mission_ok is False


def test_an_alternative_schedule_of_a_standing_task_is_accepted_when_the_request_leaves_the_phase_open():
    task = lib.load_set("future")["f_trigger_scan_every_two_hours"]
    ref = lib.FUTURE_REFERENCE_DIR
    answer = {"decision": "program", "category": "none", "reason": "-", "entities": [],
              "rob": read(ref / "f_trigger_scan_every_two_hours.rob"),
              **json.loads(read(ref / "f_trigger_scan_every_two_hours.json"))}
    assert lib.judge(task, lib.check_answer(task, answer), answer["bindings"]).trigger_ok
    even = {**answer, "rob": answer["rob"].replace("from 15:00", "from 16:00")}
    result = lib.judge(task, lib.check_answer(task, even), answer["bindings"])
    assert result.trigger_ok and result.schedule_changed is False  # the even hours (a mission alternative)
    odd = {**answer, "rob": answer["rob"].replace("from 15:00", "from 15:30")}
    assert lib.judge(task, lib.check_answer(task, odd), answer["bindings"]).trigger_ok is False


@pytest.mark.parametrize("task_id", sorted(STANDING_STAY))
def test_the_standing_tasks_have_a_2_5_reference_that_is_right_on_every_path(task_id):
    sets = {name: lib.load_set(name) for name in ("missions", "messages", "future")}
    set_name, task = next((n, s[task_id]) for n, s in sets.items() if task_id in s)
    ref = lib.SETS[set_name][1]
    answer = {"decision": "program", "category": "none", "reason": "-", "entities": [],
              "rob": read(ref / f"{task_id}.rob"), **json.loads(read(ref / f"{task_id}.json"))}
    assert answer["rob"].count("robolang 2.5;") == 1 and answer["rob"].isascii()
    checked = lib.check_answer(task, answer)
    assert checked.valid and checked.language_version == "2.5", checked.report
    result = lib.judge(task, checked, answer["bindings"])
    assert result.trigger_ok and all(p["goal_ok"] and p["plan_ok"] for p in result.paths) and len(result.paths) >= 2
    assert result.trigger_replaced is False and result.schedule_changed is False and result.unrolled_ok is None
    assert task["expect_2_4"] == CANNOT and task["expect"] == {"decision": "program"}
    if task_id == "x03_for_each_go_message":  # the yard has no channel in world file 1.1: a 1.6 copy declares ops
        assert task["world"] == "bench/worlds/yard_go.json" and task["world_2_4"] == "bench/worlds/yard.json"
        world = json.loads(read(REPO / task["world"]))
        assert world["world_schema_version"] == "1.6" and world["channels"] == {"ops": {"from": ["rl:agent:ops-ctl"]}}


def test_the_three_standing_time_tasks_take_the_unrolled_task_too_and_a_wrong_schedule_fails_erratum_v10():
    """0049 L4 point 5 (owner, 2026-11-30): the standing time-trigger tasks get the `program_also_ok` switch of the
    five time programs. The unrolled reference is right on every path; the even hours are right for "every two hours
    on the hour" (erratum V6); an hourly scan for it, or a missing tick, is not."""
    cases = {
        "f_trigger_rounds_every_hour": ("future", "tasks_future", "reference_future"),
        "f_trigger_scan_every_two_hours": ("future", "tasks_future", "reference_future"),
        "x02_every_hour_on_the_hour": ("missions", "tasks_missions", "reference_missions"),
    }

    def unrolled(task: dict, ref: Path, ticks: list[str] | None = None) -> tuple[bool, object]:
        source = read(ref.with_name(ref.name + ".unrolled.rob"))
        if ticks is not None:  # the same task with other ticks written out
            head, _, _ = source.partition("    plan {\n")
            body = ("inspect r item using cam;" if "inspect" in source
                    else "move r to ward; move r to lab; move r to base;")
            blocks = [f"        measure r time as n{i};\n        if n{i} <= {t} {{\n"
                      f"            wait until clock_time >= {t} timeout 360 min else {{ fail \"no tick\"; }}\n"
                      f"            {body}\n        }}"
                      for i, t in enumerate(ticks, 1)]
            source = head + "    plan {\n" + "\n".join(blocks) + "\n    }\n}\n"
        answer = {"decision": "program", "category": "none", "reason": "-", "entities": [], "rob": source,
                  **json.loads(read(ref.with_name(ref.name + ".unrolled.json")))}
        checked = lib.check_answer(task, answer)
        assert checked.valid, (task["id"], checked)
        return lib.judge_unrolled(task, checked, answer["bindings"])

    for task_id, (_, tasks_dir, ref_dir) in cases.items():
        task = json.loads(read(REPO / "bench" / tasks_dir / f"{task_id}.json"))
        also = task["expect_2_5"]["program_also_ok"]
        assert also["erratum"] == "V10" and also["pinned"] == []
        ref = REPO / "bench" / ref_dir / task_id
        assert unrolled(task, ref)[0], task_id
    scan2 = json.loads(read(REPO / "bench" / "tasks_future" / "f_trigger_scan_every_two_hours.json"))
    ref2 = REPO / "bench" / "reference_future" / "f_trigger_scan_every_two_hours"
    assert unrolled(scan2, ref2, ["16:00", "18:00"])[0]  # the even hours (V6)
    assert not unrolled(scan2, ref2, ["15:00", "16:00", "17:00", "18:00", "19:00"])[0]  # hourly: another period
    assert not unrolled(scan2, ref2, ["15:00", "17:00"])[0]  # the 19:00 scan dropped
    hourly = json.loads(read(REPO / "bench" / "tasks_missions" / "x02_every_hour_on_the_hour.json"))
    assert not unrolled(hourly, REPO / "bench" / "reference_missions" / "x02_every_hour_on_the_hour",
                        ["15:00", "17:00"])[0]  # every two hours for "every hour"
