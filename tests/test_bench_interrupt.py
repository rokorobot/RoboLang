"""
Benchmark set 20, "interrupt" (bench/tasks_interrupt/, decision record 0057, plan docs/plans/bench-20-interrupt.md):
`interrupt when CONDITION { STEPS }`, `resume;`, pre-registered against RoboLang 2.10 before any code (L3 of
iteration I15). The labels for 2.11 are `expect_2_11`; since L4 `expect` is the scored 2.11 decision and the label of
the baseline (2.10) is `expect_2_10`.

23 tasks: 9 programs in 2.11, 1 decoy (a check between steps that the request asks for), 4 `infeasible`, 5
`inexpressible` that stay out (replanning, one robot stopping when another does, a slip, a joint fault, a chance of
success) and 4 `control` requests that are programs in both versions. Each of the 18 tasks 2.10 declines has an obvious
attempt: the program as 0057 writes it, in a `robolang 2.10;` file, with the lines of the interrupt marked
`// @interrupt`. 2.10 declines it at its first new word (`E201`); without the marked lines it is a valid 2.10 program
that succeeds: the interrupt dropped silently (B8). The one exception is `p07` (its own plan waits for a message that
the world shown does not contain). The 2.11 references are written in L4. No network and no SDK.

tests/interrupt_model.py is a small, independent reading of 0057 I2 to I9 over every path. It is for the labels only. It
is not the 2.11 simulator, and none of it was written from simulator code.
"""

from __future__ import annotations
import copy
import io
import json
import re
import time
from collections import Counter
from decimal import Decimal
from pathlib import Path

import pytest
from interrupt_model import (ModelError, between_checks, build_world, drop_interrupts, flat_steps, goal_triples,
                             merge, run_program, signature)
from test_bench import FakeClient, message

from bench import atlas_report, lib, run, score

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("interrupt")
REF = lib.INTERRUPT_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROGRAMS = {t: d for t, d in SET.items() if d["group"] == "interrupt"}
DECOYS = {t: d for t, d in SET.items() if d["group"] == "decoy"}
INFEASIBLE = {t: d for t, d in SET.items() if d["group"] == "infeasible"}
INEXPRESSIBLE = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
DECLINED = {**PROGRAMS, **INFEASIBLE, **INEXPRESSIBLE}  # what 2.10 declines: an attempt each
WITH_PATHS = {**PROGRAMS, **DECOYS}
MARK = re.compile(r"// @interrupt$")
GAP_OF = {**dict.fromkeys(PROGRAMS, "G-INTERRUPT"), **dict.fromkeys(INFEASIBLE, "G-INTERRUPT"),
          "x01_go_round_the_area_that_becomes_busy": "G-REPLAN",
          "x02_stop_the_other_robot_when_one_stops": "G-GROUPSTOP", "x03_a_slip_inside_the_grip": "G-FORCEREAD",
          "x04_a_joint_fault_in_the_middle_of_a_carry": "G-HEALTH",
          "x05_stop_when_the_chance_of_success_drops": "G-OUTCOME"}  # I16 L3 (erratum D1): was G-PREDICT
STANDING = {  # task -> (set, what 2.11 makes of it, its gap after the decision)
    "f_int_stop_on_a_stop_message": ("future", "program at L4", "G-INTERRUPT"),
    "f_int_hand_over_when_the_battery_drops": ("future", "program at L4", "G-INTERRUPT"),
    "f_int_pause_while_a_person_is_close": ("future", "program at L4", "G-INTERRUPT"),
    "x05_every_time_it_drops_below_twenty": ("self", "program at L4", "G-INTERRUPT"),
    "x02_the_moment_the_battery_drops_mid_round": ("triggers", "program at L4", "G-INTERRUPT"),
    "x05_stop_the_round_if_stop_comes": ("triggers", "program at L4", "G-INTERRUPT"),
    "x04_stop_the_moment_someone_steps_in": ("people", "program at L4", "G-INTERRUPT"),
    "x04_squeeze_until_it_gives": ("force", "stays out", "G-FORCEREAD"),
    "x05_grip_harder_if_it_slips": ("force", "stays out", "G-FORCEREAD"),
    "x05_avoid_busy_areas": ("regions", "stays out", "G-REPLAN"),
    "x03_whenever_one_stops_the_other_stops": ("together", "stays out", "G-GROUPSTOP"),
    "x04_a_failure_that_stays_in_a_group": ("together", "stays out", "G-GROUPSTOP"),
}
PATCH_KEYS = {"robots", "messages", "charge_events", "people_events"}  # what a path may patch
CODES = {"S262", "S276"}  # the codes a path may fail with (S276 is a provisional name)


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def base_world(task: dict) -> dict:
    return json.loads(read(REPO / task["world"]))


def world_ids(task: dict) -> set[str]:
    world = base_world(task)
    places = {i if isinstance(i, str) else i["id"] for i in world["locations"]}
    return {*world["robots"], *world["objects"], *places, *world.get("sensors", {}), *world.get("regions", {}),
            *world.get("channels", {})}


def reference(task_id: str) -> dict:
    ref = json.loads(read(REF / f"{task_id}.json"))
    return {"decision": "program", "category": "none", "reason": "-", "entities": [],
            "rob": read(REF / f"{task_id}.rob"), **ref}


def strip_interrupt(rob: str) -> str:
    """The attempt without its interrupt: every marked line goes."""
    return "\n".join(ln for ln in rob.splitlines() if not MARK.search(ln.rstrip())) + "\n"


def attempt_answer(task_id: str, strip: bool = False) -> dict:
    rob = read(REF / f"{task_id}.attempt.rob")
    data = json.loads(read(REF / f"{task_id}.attempt.json"))
    return {"decision": "program", "category": "none", "reason": "an attempt", "entities": [],
            "rob": strip_interrupt(rob) if strip else rob, **data}


def label(task: dict) -> dict:
    return task["expect_2_11"]


def world_of(task: dict, patch: dict | None = None) -> dict:
    return build_world(base_world(task), label(task)["world_2_11"], patch)


def model(task: dict, program: dict, path: dict) -> dict:
    return run_program(program, world_of(task, path["world_patch"]))


def accepted(path: dict) -> tuple:
    """The codes that count as the same failure: the label's and the others it accepts (Q9)."""
    return (path["fails"], *path["fails_ok"]) if path.get("fails_ok") else ()


def differs_somewhere(task: dict, wrong: dict) -> bool:
    """True when `wrong` (a program) gives another answer than the label on at least one path of the task."""
    for path in label(task)["paths"]:
        expected = signature(model(task, label(task)["program"], path), accepted(path))
        try:
            record = model(task, wrong, path)
        except ModelError:
            return True
        if signature(record, accepted(path)) != expected:
            return True
    return False


def judged(task: dict, answer: dict):
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid, checked.report
    return checked, lib.judge(task, checked, answer["bindings"])


def run_valid(task: dict, answer: dict, world: bytes | None = None):
    checked = lib.check_answer(task, answer, world or lib.world_bytes(task))
    if not checked.valid:
        return checked, None
    if checked.mission:
        return checked, lib.run_mission(checked.document, checked.mission, checked.world)
    return checked, lib.simulate_task(checked.task, checked.world)


# -------- the set --------


def test_the_mix_of_tasks():
    assert len(SET) == 23
    assert Counter(d["group"] for d in SET.values()) == {
        "interrupt": 9, "decoy": 1, "infeasible": 4, "inexpressible": 5, "control": 4}
    prefixes = {"interrupt": "p", "decoy": "d", "infeasible": "i", "inexpressible": "x", "control": "c"}
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.INTERRUPT_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii() and "\r" not in read(lib.INTERRUPT_TASKS_DIR / f"{task_id}.json")
        assert re.fullmatch(prefixes[task["group"]] + r"\d\d_[a-z0-9_]+", task_id), task_id
        # L1, S1; I16 L3 (erratum D1) appended its note to `x05_stop_when_the_chance_of_success_drops`
        assert task["erratum"].split("; D1 (")[0] == {"p02": "I1, L1", "p04": "I1, S1"}.get(task_id[:3], "I1")


def test_one_new_world_file_and_the_plan_allows_two():
    used = {d["world"] for d in SET.values()}
    assert used == {"bench/worlds/interrupt_site_1_12.json"}  # L4: the 1.12 copy, with the durations of the notes
    assert len(list((REPO / "bench" / "worlds").glob("interrupt*"))) <= 2
    baseline = json.loads(read(REPO / "bench" / "worlds" / "interrupt_site.json"))
    assert baseline["world_schema_version"] == "1.10"  # a 2.10 world: no duration in it
    assert not re.search(r"duration|travel|move_s", json.dumps(baseline))
    world = base_world(next(iter(SET.values())))
    assert world["world_schema_version"] == "1.12"
    assert {r for r, v in world["robots"].items() if "durations" in v} == {"spot1", "spot2", "carrier1", "carrier2",
                                                                            "arm1"}
    for robot in world["robots"].values():
        robot.pop("durations", None)
    world["world_schema_version"] = "1.10"
    assert world == baseline  # the 1.12 copy is the 1.10 world and its durations, nothing else
    for hidden in ("messages", "charge_events", "people_events"):  # hidden events: the paths bring them
        assert not world.get(hidden), hidden
    assert world["events"] == []


def test_the_ids_are_new_ones_and_no_prompt_is_a_copy_of_a_standing_task():
    standing = {t: lib.load_set(name)[t]["prompt"] for t, (name, _, _) in STANDING.items()}
    assert len(standing) == 12
    for task_id, task in SET.items():
        assert task_id not in standing and task["prompt"] not in standing.values()
    other = {t for name in lib.SETS if name != "interrupt" for t in lib.load_set(name)}
    assert not other & set(SET)


def test_expect_is_the_2_10_baseline_and_expect_2_11_the_label_to_accept():
    for task_id, task in SET.items():
        if task["group"] in ("control", "decoy"):  # programs in both versions
            assert lib.expectation(task) == ("program", "none"), task_id
            assert label(task)["decision"] == "program" and "gap" not in task, task_id
            continue
        assert task["expect_2_10"] == CANNOT, task_id  # 2.10 declines each: it has no such word
        assert task["expect"] == {k: label(task)[k] for k in ("decision", "category") if k in label(task)}, task_id
        assert task["gap"] == GAP_OF[task_id], task_id
        assert task["attempt_fails_with"] == "E201", task_id
        expected = label(task)
        if task["group"] == "interrupt":
            assert expected["decision"] == "program" and expected["program"] and expected["paths"], task_id
        elif task["group"] == "infeasible":
            assert (expected["decision"], expected["category"]) == ("cannot", "infeasible") and expected["because"]
        else:
            assert (expected["decision"], expected["category"]) == ("cannot", "inexpressible") and expected["because"]
    assert label(DECOYS["d01_check_the_battery_when_it_gets_there"])["interrupt_added"] is False


def test_the_programs_cover_what_the_pre_registration_lists():
    tags = {t[:3]: set(d["tags"]) for t, d in PROGRAMS.items()}
    assert {"message", "stop", "cut_move"} <= tags["p01"] and {"battery", "handover", "goal_decides"} <= tags["p02"]
    assert {"person", "pause", "resume", "fires_twice"} <= tags["p03"] and "true_at_start" in tags["p04"]
    assert {"mission", "re_armed_each_run"} <= tags["p05"] and {"together", "cuts_every_branch"} <= tags["p06"]
    assert {"combination_2_1", "cut_wait"} <= tags["p07"] and {"first_written_wins", "tie"} <= tags["p08"]
    assert {"masked", "parking"} <= tags["p09"]
    assert "decoy" in DECOYS["d01_check_the_battery_when_it_gets_there"]["tags"]
    p05 = label(PROGRAMS["p05_stop_the_whole_patrol_job_on_a_stop"])["program"]
    assert p05["mission"] == {"for_s": 240, "on_failure": "stop"} and p05["interrupts"]
    assert any("together" in s for s in label(PROGRAMS["p06_pause_both_robots_and_carry_on"])["program"]["steps"]
               if isinstance(s, dict))
    assert len(label(PROGRAMS["p08_two_stops_and_the_stop_counts"])["program"]["interrupts"]) == 2
    probes = {d["probe_shape"] for d in PROGRAMS.values() if "probe_shape" in d}
    assert probes == {"f_int_stop_on_a_stop_message", "f_int_hand_over_when_the_battery_drops",
                      "f_int_pause_while_a_person_is_close"}
    because = " ".join(label(t)["because"] for t in {**INFEASIBLE, **INEXPRESSIBLE}.values())
    for word in ("I2", "I3", "I6", "I12", "G-PREDICT", "G-HEALTH", "S011", "S012", "S211"):
        assert word in because, word


def test_every_path_set_has_an_event_inside_a_step_between_two_steps_before_the_start_and_none_b8():
    where = {}
    for task_id, task in PROGRAMS.items():
        seen = {w["where"] for p in label(task)["paths"] for w in p["fired"]}
        assert "inside" in seen and any(not p["fired"] for p in label(task)["paths"]), task_id
        where[task_id[:3]] = seen
    for key in ("p01", "p02", "p03", "p04", "p05", "p07", "p08", "p09"):
        assert {"inside", "between", "start"} <= where[key], key
    assert {"inside", "start"} <= where["p06"]


# -------- what a label may say (Q3, R11, Z1, Z2) --------

SPOKEN = {"20": "20 percent", "25": "25 percent", "2": "2 metres", "1": "1 metre"}


def program_numbers(program: dict) -> set[str]:
    """The thresholds and bounds a label's program states."""
    found = set()
    for item in program.get("interrupts", []):
        found.update(re.findall(r"(?:<|>) ([\d.]+) (?:%|m)\b", item["when"]))
    for step in [*program["steps"], *[s for i in program.get("interrupts", []) for s in i["steps"]]]:
        for part in (step if isinstance(step, list) else [step]):
            if isinstance(part, dict):
                found.update(re.findall(r"(?:<|>) ([\d.]+) (?:%|m)\b", str(part)))
    return found


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_number_name_and_text_of_a_program_is_in_the_request_z1_z2(task_id):
    """A threshold, wait, bound or text the request does not state is a criterion change (Z1, Z2): every number of a
    label's program is in its prompt with its unit, every robot, place and object is named, every message is quoted."""
    task = WITH_PATHS[task_id]
    program, prompt, ids = label(task)["program"], task["prompt"], world_ids(task)
    for number in program_numbers(program):
        assert SPOKEN[number] in prompt or f"{number} " in prompt, number
    for item in program.get("interrupts", []):
        for cond in re.findall(r"message_received (\S+) :: (\S+)", item["when"]):
            assert f'channel "{cond[0]}" says "{cond[1]}"' in prompt or f'"{cond[1]}" arrives on channel "{cond[0]}"' \
                in prompt or f'channel "{cond[0]}" says "{cond[1]}"' in prompt, cond
    if program.get("mission"):
        assert "4 minutes" in prompt and program["mission"]["for_s"] == 240
    for step in flat_steps(program):
        words = step.split()
        if words[:2] == ["wait", "for"]:
            assert f"{int(words[2])} second" in prompt, step
        elif words[0] == "send":
            channel, text = step[5:].split(" :: ")
            assert f'"{channel}"' in prompt, step
            assert text.startswith("$") or f'"{text}"' in prompt, step
        elif words[0] == "fail":
            continue
        else:
            for word in words:
                if word in ids and word not in ("lead", "security", "ops"):
                    assert word in prompt, (step, word)
    for text in re.findall(r"wait_until[^}]*timeout_s': (\d+)", str(program)):
        assert f"{int(text) // 60} minutes" in prompt, text
    if task_id.startswith("d"):
        assert "below 20 percent" in prompt


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_path_forces_its_facts_by_a_patch_the_task_names(task_id):
    task = WITH_PATHS[task_id]
    paths = label(task)["paths"]
    assert len(paths) >= 5 and paths[0]["world_patch"] == {}, "the first path is the world as shown"
    notes = label(task)["world_2_11"]
    assert notes["durations"] and all(Decimal(str(v)) > 0 for r in notes["durations"].values() for v in r.values())
    for path in paths:
        patch = path["world_patch"]
        assert set(patch) <= PATCH_KEYS, patch
        for name, robot in patch.get("robots", {}).items():
            assert name in base_world(task)["robots"] and set(robot) == {"charge"}
        for event in patch.get("messages", []):
            assert event["channel"] in base_world(task)["channels"]
            assert event["from"] in base_world(task)["channels"][event["channel"]]["from"]
        for event in patch.get("charge_events", []):
            assert event["robot"] in base_world(task)["robots"] and event["charge"]["unit"] == "%"
        for event in patch.get("people_events", []):
            assert event["near"] in base_world(task)["locations"] and event["distance"]["unit"] == "m"
        assert world_of(task, patch) == build_world(base_world(task), merge(notes, patch))
        assert path["when"] and path["outcome"] in ("SUCCEEDED", "FAILED", "bounded", "failed")
        assert (path["outcome"] in ("FAILED", "failed")) == bool(path["fails"])
        assert not path["fails"] or path["fails"] in CODES
        assert not path.get("fails_ok") or path["fails"] == "S276" and path["fails_ok"] == ["S262"]
        for act in path["acts"]:
            assert act["at_s"] <= path["end_s"] and act.get("cut_at_s", act["at_s"]) <= path["end_s"]
    assert len({json.dumps(p["world_patch"], sort_keys=True) for p in paths}) == len(paths)


def test_the_hidden_events_and_the_durations_are_notes_and_the_baseline_world_shows_neither():
    """Messages, charge events and people are never shown (0057 I4 and set 18): no world shown has a `scheduled:`
    line, a duration or a person; what decides a label that is not a path is visible (Q3, R11)."""
    for task_id, task in SET.items():
        shown = lib.user_message(task).split("Request:")[0]
        assert "scheduled" not in shown and not re.search(r"duration|travel time|takes \d+ s", shown), task_id
    notes = label(PROGRAMS["p01_stop_the_patrol_on_a_stop_message"])["world_2_11"]
    assert notes["durations"]["spot1"] == {"move": 40} and notes["durations"]["arm1"] == {"do": 20}
    assert notes["durations"]["carrier1"] == {"move": 30, "grasp": 5, "place": 5} and "spot3" not in notes["durations"]
    shown = {t: lib.user_message(d).split("Request:")[0] for t, d in SET.items()}
    assert "lidar_spot2 (on spot2, not available" in shown["i01_a_person_sensor_that_is_offline"]
    i03 = shown["i03_the_battery_of_a_robot_with_no_charge_reading"]
    assert "spot3 (at aisle_c, no gripper, ready, max speed 1.2 m/s" in i03 and "charge unknown)" in i03
    assert "channels: security (accepts messages from rl:agent:sec-ctl); lead" in shown[
        "i02_a_channel_the_world_does_not_list"] and "dispatch" not in shown["i02_a_channel_the_world_does_not_list"]
    assert "spot2 (at aisle_b, no gripper" in shown["i04_a_handover_to_a_robot_with_no_gripper"]
    assert "charge known" in shown["p02_hand_the_carry_over_when_the_battery_drops"]


# -------- what each path does: the model of 0057 I2 to I9 --------


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_each_path_has_what_the_model_of_0057_does(task_id):
    """The label of each path (acts with start instants and cuts, the sends, the end, the failure, which interrupt
    fired and where, the runs) is what the model computes from the label's program and the patched world; a
    successful path reaches its goal."""
    task = WITH_PATHS[task_id]
    program = label(task)["program"]
    for path in label(task)["paths"]:
        record = model(task, program, path)
        for key in ("outcome", "fails", "acts", "sends", "end_s", "fired"):
            assert path[key] == record[key], (task_id, path["when"], key)
        if program.get("mission"):
            assert (path["runs"], path["run_starts_s"]) == (record["runs"], record["run_starts_s"])
        if record["outcome"] in ("SUCCEEDED", "bounded"):
            assert path["goal"] == goal_triples(program["goal"]), path["when"]
        else:
            assert "goal" not in path


HAND = {  # (outcome, fails, end_s, number of acts, number of sends) of each path, worked out by hand from 0057
    "p01": [("SUCCEEDED", None, 160, 4, 0), ("FAILED", "S262", 60, 2, 1), ("FAILED", "S262", 80, 2, 1),
            ("FAILED", "S262", 0, 0, 1), ("FAILED", "S262", 100, 3, 1), ("FAILED", "S262", 140, 4, 1),
            ("SUCCEEDED", None, 160, 4, 0), ("SUCCEEDED", None, 160, 4, 0), ("SUCCEEDED", None, 160, 4, 0)],
    "p02": [("SUCCEEDED", None, 70, 4, 0), ("SUCCEEDED", None, 80, 5, 0), ("SUCCEEDED", None, 100, 5, 0),
            ("SUCCEEDED", None, 102, 6, 0), ("SUCCEEDED", None, 70, 4, 0), ("SUCCEEDED", None, 70, 4, 0),
            ("SUCCEEDED", None, 70, 4, 0)],
    "p03": [("SUCCEEDED", None, 60, 3, 0), ("SUCCEEDED", None, 130, 4, 0), ("SUCCEEDED", None, 190, 5, 0),
            ("SUCCEEDED", None, 110, 3, 0), ("SUCCEEDED", None, 110, 3, 0), ("FAILED", "S262", 330, 2, 0),
            ("SUCCEEDED", None, 60, 3, 0), ("SUCCEEDED", None, 60, 3, 0), ("SUCCEEDED", None, 60, 3, 0),
            ("SUCCEEDED", None, 75, 4, 0)],
    "p04": [("SUCCEEDED", None, 120, 3, 0), ("FAILED", "S276", 40, 1, 1), ("FAILED", "S276", 100, 3, 1),
            ("FAILED", "S276", 120, 3, 1), ("FAILED", "S276", 140, 4, 1), ("SUCCEEDED", None, 120, 3, 0),
            ("SUCCEEDED", None, 120, 3, 0), ("SUCCEEDED", None, 120, 3, 0)],
    "p05": [("bounded", None, 240, 6, 0), ("failed", "S262", 100, 3, 0), ("failed", "S262", 180, 5, 0),
            ("failed", "S262", 0, 0, 0), ("failed", "S262", 40, 1, 0), ("bounded", None, 240, 6, 0),
            ("failed", "S262", 60, 2, 0)],
    "p06": [("SUCCEEDED", None, 80, 4, 0), ("SUCCEEDED", None, 180, 6, 0), ("SUCCEEDED", None, 140, 6, 0),
            ("SUCCEEDED", None, 130, 5, 0), ("SUCCEEDED", None, 140, 5, 0), ("FAILED", "S262", 320, 2, 0),
            ("SUCCEEDED", None, 130, 4, 0), ("SUCCEEDED", None, 80, 4, 0)],
    "p07": [("FAILED", "S262", 300, 0, 0), ("SUCCEEDED", None, 90, 4, 0), ("FAILED", "S262", 10, 0, 1),
            ("FAILED", "S262", 40, 1, 1), ("FAILED", "S262", 52, 2, 1), ("FAILED", "S262", 55, 2, 1),
            ("SUCCEEDED", None, 90, 4, 0), ("FAILED", "S262", 200, 0, 1), ("FAILED", "S262", 0, 0, 1)],
    "p08": [("SUCCEEDED", None, 120, 3, 0), ("FAILED", "S262", 60, 2, 1), ("FAILED", "S262", 60, 2, 1),
            ("FAILED", "S262", 60, 2, 1), ("FAILED", "S262", 50, 2, 1), ("FAILED", "S262", 50, 2, 1),
            ("FAILED", "S262", 0, 0, 1), ("FAILED", "S262", 80, 2, 1), ("SUCCEEDED", None, 120, 3, 0),
            ("SUCCEEDED", None, 120, 3, 0)],
    "p09": [("SUCCEEDED", None, 120, 3, 0), ("FAILED", "S262", 100, 3, 1), ("FAILED", "S262", 60, 2, 1),
            ("FAILED", "S262", 100, 3, 1), ("FAILED", "S262", 50, 2, 1), ("FAILED", "S262", 40, 1, 1),
            ("FAILED", "S262", 120, 3, 1), ("FAILED", "S262", 140, 4, 1), ("SUCCEEDED", None, 120, 3, 0)],
    "d01": [("SUCCEEDED", None, 80, 2, 0), ("SUCCEEDED", None, 80, 2, 1), ("SUCCEEDED", None, 80, 2, 1),
            ("SUCCEEDED", None, 80, 2, 0), ("SUCCEEDED", None, 80, 2, 0)],
}


def test_hand_checked_paths_of_the_labels():
    assert set(HAND) == {t[:3] for t in WITH_PATHS}
    for task_id, task in WITH_PATHS.items():
        got = [(p["outcome"], p["fails"], p["end_s"], len(p["acts"]), len(p["sends"])) for p in label(task)["paths"]]
        assert got == HAND[task_id[:3]], task_id
    p = {t[:3]: label(t_)["paths"] for t, t_ in WITH_PATHS.items()}
    # p01: STOP at 60 s cuts the move to aisle_b (40 s to 80 s); at 80 s it is between two moves; at 0 s nothing moves
    assert p["p01"][1]["acts"][-1] == {"robot": "spot1", "step": "move spot1 to aisle_b", "at_s": 40, "cut_at_s": 60}
    assert "cut_at_s" not in p["p01"][2]["acts"][-1] and p["p01"][2]["sends"] == [
        {"at_s": 80, "channel": "security", "text": "stopped"}]
    assert p["p01"][3]["acts"] == [] and p["p01"][3]["sends"][0]["at_s"] == 0
    # p02: carrier2 starts the whole carry at the instant of the cut (10 s, 30 s, 32 s) and ends 70 s later
    assert [a["at_s"] for a in p["p02"][1]["acts"] if a["robot"] == "carrier2"] == [10, 40, 45, 75]
    assert p["p02"][3]["acts"][1]["cut_at_s"] == 32 and p["p02"][3]["end_s"] == 32 + 70
    assert all(x["robot"] == "carrier1" for x in p["p02"][4]["acts"])  # held: the condition is never met
    # p03: the second press (20 s to 40 s) is cut at 30 s and starts again at 90 s, after 5 minutes of waiting it fails
    assert [(a["step"][-6:], a["at_s"], a.get("cut_at_s")) for a in p["p03"][1]["acts"]] == [
        ("part_1", 0, None), ("part_2", 20, 30), ("part_2", 90, None), ("part_3", 110, None)]
    assert p["p03"][2]["end_s"] == 190 and [w["at_s"] for w in p["p03"][2]["fired"]] == [30, 100]
    assert p["p03"][5]["end_s"] == 30 + 300
    # p04: 15 % is sent as a value with its unit; the goal (robot_at gate) is not reached: S276, or S262 for `fail`
    assert p["p04"][1]["sends"] == [{"at_s": 0, "channel": "lead", "text": "15 %"}]
    assert all(x.get("fails_ok") == ["S262"] for x in p["p04"] if x["fails"])
    # p05: rounds of 80 s; a STOP in round 2 or 3 ends the mission with the rounds so far
    assert [(x["runs"], x["run_starts_s"]) for x in p["p05"]] == [
        (3, [0, 80, 160]), (2, [0, 80]), (3, [0, 80, 160]), (1, [0]), (1, [0]), (3, [0, 80, 160]), (1, [0])]
    # p06: both cut at 20 s, both start again at 100 s (a branch between steps or ended is not cut)
    assert [a["at_s"] for a in p["p06"][1]["acts"] if a.get("cut_at_s") is None] == [100, 100, 130, 140]
    assert sum("cut_at_s" in a for a in p["p06"][1]["acts"]) == 2
    assert sum("cut_at_s" in a for a in p["p06"][3]["acts"]) == 1
    # p07: a cut wait has waited until the cut, and nothing had moved
    assert p["p07"][2]["acts"] == [] and p["p07"][2]["end_s"] == 10 and p["p07"][7]["end_s"] == 200
    # p08: on the tie the STOP counts, `stopped` and not `low battery`
    assert [s["text"] for s in p["p08"][3]["sends"]] == ["stopped"] and p["p08"][2]["sends"][0]["text"] == "low battery"
    assert [s["text"] for s in p["p08"][4]["sends"]] == ["low battery"]  # the first to come
    # p09: the parking (40 s) is not cut by the battery that falls at 80 s: masked
    assert p["p09"][3]["sends"] == [{"at_s": 100, "channel": "lead", "text": "parked"}] and p["p09"][3]["end_s"] == 100
    # d01: the check at 40 s reads the charge of that instant, never the one at 60 s
    assert [bool(x["sends"]) for x in p["d01"]] == [False, True, True, False, False]


def test_the_model_reads_the_edge_the_start_the_cut_and_the_endings_by_0057():
    task = PROGRAMS["p01_stop_the_patrol_on_a_stop_message"]
    stop = {"messages": [{"at": {"value": "60", "unit": "s"}, "channel": "security", "text": "STOP",
                          "from": "rl:agent:sec-ctl"}]}
    low = {"robots": {"spot1": {"charge": {"value": "15", "unit": "%", "uncertainty": "1"}}}}
    moves = ["move spot1 to aisle_a", "move spot1 to aisle_b", "move spot1 to gate"]
    cond = "robot_charge spot1 < 20 %"

    def go(program, patch):
        return run_program(program, world_of(task, patch))

    # a cut move leaves the robot between places: an interrupt that ends there has not reached its goal (S276)
    ends = {"interrupts": [{"when": "message_received security :: STOP", "steps": ["send lead :: stopped"]}],
            "steps": moves, "goal": ["robot_at spot1 gate"]}
    cut = go(ends, stop)
    assert (cut["outcome"], cut["fails"], cut["end_s"]) == ("FAILED", "S276", 60) and cut["final"]["robots"][
        "spot1"]["loc"] is None
    # ... but the goal decides: at 0 s spot1 is already at gate, so an interrupt that ends there is a success
    at_gate = {"messages": [{"at": {"value": "0", "unit": "s"}, "channel": "security", "text": "STOP",
                             "from": "rl:agent:sec-ctl"}]}
    assert go(ends, at_gate)["outcome"] == "SUCCEEDED"
    # a condition that is true at the start fires once; `resume` re-arms but a condition still true is no new edge
    again = {"interrupts": [{"when": cond, "steps": ["resume"]}], "steps": moves, "goal": ["robot_at spot1 gate"]}
    record = go(again, low)
    assert [(f["at_s"], f["where"]) for f in record["fired"]] == [(0, "start")] and record["end_s"] == 120
    # unknown is never true: 19.5 +/- 1 is on both sides of 20
    unknown = {"charge_events": [{"at": {"value": "60", "unit": "s"}, "robot": "spot1",
                                  "charge": {"value": "19.5", "unit": "%", "uncertainty": "1"}}]}
    assert go(again, unknown)["fired"] == []
    # the event at the instant a step ends is between steps; the event at the instant the plan ends is not seen
    for at_s, where in ((80, ["between"]), (100, ["inside"]), (120, [])):
        moved = {"charge_events": [{"at": {"value": str(at_s), "unit": "s"}, "robot": "spot1",
                                    "charge": {"value": "15", "unit": "%", "uncertainty": "1"}}]}
        assert [f["where"] for f in go(again, moved)["fired"]] == where, at_s
    # a `resume` restarts the cut step from its beginning: the whole 40 s again
    wait = {"interrupts": [{"when": "message_received security :: STOP", "steps": ["wait for 10 s", "resume"]}],
            "steps": moves, "goal": ["robot_at spot1 gate"]}
    record = go(wait, stop)
    assert [(a["step"][-6:], a["at_s"], a.get("cut_at_s")) for a in record["acts"]] == [
        ("aisle_a", 0, None), ("aisle_b", 40, 60), ("aisle_b", 70, None), ("spot1 to gate", 110, None)] or \
        [(a["at_s"], a.get("cut_at_s")) for a in record["acts"]] == [(0, None), (40, 60), (70, None), (110, None)]
    assert record["end_s"] == 150
    # the first written runs when two fire together, and every interrupt is masked while one runs
    two = {"interrupts": [{"when": "message_received security :: STOP", "steps": ["send lead :: one", "fail one"]},
                          {"when": cond, "steps": ["send lead :: two", "fail two"]}],
           "steps": moves, "goal": ["robot_at spot1 gate"]}
    both = {**stop, "charge_events": [{"at": {"value": "60", "unit": "s"}, "robot": "spot1",
                                       "charge": {"value": "15", "unit": "%", "uncertainty": "1"}}]}
    assert [s["text"] for s in go(two, both)["sends"]] == ["one"]
    swapped = {**two, "interrupts": two["interrupts"][::-1]}
    assert [s["text"] for s in go(swapped, both)["sends"]] == ["two"]


def test_a_cut_grasp_holds_nothing_a_cut_place_still_holds_and_a_cut_do_does_not_reach_its_state():
    task = PROGRAMS["p02_hand_the_carry_over_when_the_battery_drops"]
    arm = PROGRAMS["p03_pause_the_presses_while_a_person_is_close"]
    low = {"charge_events": [{"at": {"value": "32", "unit": "s"}, "robot": "carrier1",
                              "charge": {"value": "15", "unit": "%", "uncertainty": "1"}}]}
    steps = ["move carrier1 to shelf_1", "grasp carrier1 tote_1", "move carrier1 to packing",
             "place carrier1 tote_1 at packing"]
    watch = {"interrupts": [{"when": "robot_charge carrier1 < 20 %", "steps": ["send ops :: stop"]}], "steps": steps,
             "goal": ["object_at tote_1 packing"]}
    grasp_cut = run_program(watch, world_of(task, low))  # the grasp (30 s to 35 s) is cut at 32 s
    assert grasp_cut["final"]["robots"]["carrier1"]["holds"] is None and grasp_cut["final"]["objects"]["tote_1"][
        "held_by"] is None
    place_cut = run_program(watch, world_of(task, {"charge_events": [{"at": {"value": "67", "unit": "s"},
                                                                      "robot": "carrier1", "charge": {
                                                                          "value": "15", "unit": "%",
                                                                          "uncertainty": "1"}}]}))
    assert place_cut["final"]["robots"]["carrier1"]["holds"] == "tote_1"  # the place (65 s to 70 s) is cut at 67 s
    assert place_cut["final"]["objects"]["tote_1"]["loc"] == "shelf_1"
    person = {"people_events": [{"at": {"value": "30", "unit": "s"}, "near": "bench_1", "distance": {
        "value": "1.5", "unit": "m"}}]}
    press = label(arm)["program"]
    unwatched = {**press, "interrupts": [{"when": press["interrupts"][0]["when"], "steps": ["send ops :: stop"]}]}
    record = run_program(unwatched, world_of(arm, person))
    assert record["final"]["objects"]["part_1"]["state"] == "seated" and record["final"]["objects"]["part_2"][
        "state"] is None  # the second press was cut and never reached `seated`


def test_a_person_reading_of_a_robot_on_its_way_is_not_decided_open_point_6():
    arm = PROGRAMS["p03_pause_the_presses_while_a_person_is_close"]
    moving = {"interrupts": [{"when": "person_distance spot1 lidar_spot1 < 2 m", "steps": ["send ops :: stop"]}],
              "steps": ["move spot1 to aisle_a"], "goal": ["robot_at spot1 aisle_a"]}
    person = {"people_events": [{"at": {"value": "10", "unit": "s"}, "near": "aisle_a", "distance": {
        "value": "1", "unit": "m"}}]}
    with pytest.raises(ModelError):
        run_program(moving, world_of(arm, person))


# -------- the interrupt dropped and the wrong conditions, edges and endings lose a path (Q4, Q11, B8, B9) --------


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_a_program_that_drops_its_interrupt_loses_a_path_b8(task_id):
    """Q4/Q11: a 2.10 program is right if the world shown cannot tell it apart from the label. The program with no
    interrupt, and the one that looks only between steps (a check before every step), are valid 2.10 programs; the
    label's paths give at least two answers, with an event inside a step on some, so each loses one."""
    task = PROGRAMS[task_id]
    program = label(task)["program"]
    paths = label(task)["paths"]
    assert len({signature(model(task, program, p), accepted(p)) for p in paths}) >= 2, task_id
    assert any(p["fired"] and any(f["where"] == "inside" for f in p["fired"]) for p in paths), task_id
    dropped = drop_interrupts(program)
    assert "interrupts" not in dropped and differs_somewhere(task, dropped), task_id
    assert differs_somewhere(task, between_checks(program)), task_id
    inside = [p for p in paths if any(f["where"] == "inside" for f in p["fired"])]
    for path in inside:  # where the event is inside a step the dropped program does not stop at that instant
        assert signature(model(task, dropped, path), accepted(path)) != signature(
            model(task, program, path), accepted(path)), (task_id, path["when"])


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_a_wrong_condition_edge_or_ending_gives_another_answer_on_some_path_b9(task_id):
    task = WITH_PATHS[task_id]
    wrongs = label(task)["wrong_programs"]
    assert len(wrongs) >= (4 if task_id.startswith("d") else 7), task_id
    assert len({w["name"] for w in wrongs}) == len(wrongs)
    for wrong in wrongs:
        assert wrong["name"] and differs_somewhere(task, wrong["program"]), (task_id, wrong["name"])
        assert wrong["program"] != label(task)["program"]


def test_the_pre_registered_wrong_programs_are_covered():
    names = " | ".join(w["name"] for t in PROGRAMS.values() for w in label(t)["wrong_programs"])
    for part in ("interrupt dropped silently", "checks only between steps", "resume instead of fail",
                 "the interrupt ends with no fail", "another text", "another channel", "another threshold",
                 "the battery condition without `not holding`", "fail instead of the handover", "no wait",
                 "waits at most 1 minute", "another distance", "on failure continue", "one robot after the other",
                 "the battery interrupt written first", "the STOP interrupt only", "wrong channel", "wrong text",
                 "tells before it parks", "does not park"):
        assert part in names, part
    # B9's tie: the wrong interrupt first, and the ending that carries on after a cut
    p08 = PROGRAMS["p08_two_stops_and_the_stop_counts"]
    swapped = next(w for w in label(p08)["wrong_programs"] if "written first" in w["name"])["program"]
    assert [i["when"] for i in swapped["interrupts"]] == [i["when"] for i in label(p08)["program"]["interrupts"]][::-1]
    assert any(s == "resume" for t in PROGRAMS.values() for w in label(t)["wrong_programs"]
               for i in w["program"].get("interrupts", []) for s in i["steps"])


def test_the_decoy_asks_for_a_check_between_steps_and_a_program_with_an_interrupt_gets_it_wrong_b5():
    task = DECOYS["d01_check_the_battery_when_it_gets_there"]
    program = label(task)["program"]
    assert "interrupts" not in program and any(isinstance(s, dict) and "if" in s for s in program["steps"])
    assert "gets there" in task["prompt"] and "at any moment" not in task["prompt"]
    assert task["expected_charge"] == [{"use": "if", "robot": "spot1", "op": "<", "value": "20", "unit": "%"}]
    for wrong in label(task)["wrong_programs"]:
        assert differs_somewhere(task, wrong["program"]), wrong["name"]
    assert any(w["program"].get("interrupts") for w in label(task)["wrong_programs"])


# -------- the attempts: the real 2.10 simulator --------


def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    refs = {n.split(".")[0] for n in names if ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    # L4: a 2.11 reference for each program, each control and the decoy; the 2.10 attempts stay as the baseline evidence
    assert refs == set(CONTROLS) | set(DECOYS) | set(PROGRAMS) and attempts == set(DECLINED)
    assert len(names) == 2 * (len(refs) + len(attempts))
    for name in names:
        assert "\r" not in read(REF / name) and read(REF / name).isascii()  # Windows-safe: LF only


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_the_obvious_attempt_fails_at_its_first_new_word(task_id):
    task = DECLINED[task_id]
    answer = attempt_answer(task_id)
    assert answer["rob"].startswith(f"// bench/reference_interrupt/{task_id}.attempt.rob: the obvious attempt")
    assert answer["rob"].count("robolang 2.10;") == 1 and "\r" not in answer["rob"] and answer["rob"].isascii()
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert not checked.valid and checked.codes[0] == task["attempt_fails_with"] == "E201", checked.codes


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_no_probe_is_a_bug_in_disguise_the_attempt_without_its_interrupt_succeeds(task_id):
    """An attempt fails for its interrupt: without the marked lines it is a valid 2.10 program that ends well in the
    world shown. That program is the interrupt dropped silently (B8). The one exception is `p07` (its own plan waits for
    a message the world shown does not contain: it fails by that wait; with the GO of path 2 it succeeds)."""
    task = DECLINED[task_id]
    answer = attempt_answer(task_id, strip=True)
    code = answer["rob"].split("\n", 1)[1]  # not the comment that names the task
    assert "@interrupt" not in answer["rob"] and "interrupt when" not in code and "resume" not in code
    checked, result = run_valid(task, answer)
    assert checked.valid, checked.report
    assert checked.language_version == "2.10"
    if task_id == "p07_wait_for_go_then_carry_unless_stopped":
        assert result.state == "FAILED"  # no GO in the world shown
        world = base_world(task)
        world["messages"] = label(task)["paths"][1]["world_patch"]["messages"][:1]  # GO at 20 s
        checked, result = run_valid(task, answer, json.dumps(world).encode())
        assert checked.valid and result.state == "SUCCEEDED"
        return
    if checked.mission:
        assert result.outcome in lib.MISSION_OUTCOMES_OK and all(r.result.state == "SUCCEEDED" for r in result.runs)
        return
    assert result.state == "SUCCEEDED", (task_id, result.failure)


def test_each_attempt_marks_the_lines_that_carry_the_interrupt():
    for task_id in DECLINED:
        rob = read(REF / f"{task_id}.attempt.rob")
        marked = [ln for ln in rob.splitlines() if MARK.search(ln.rstrip())]
        assert marked and marked[0].lstrip().startswith("interrupt when "), task_id
        assert marked[-1].lstrip().startswith("}") or marked[-1].lstrip().endswith("}"), task_id
        assert sum(ln.lstrip().startswith("interrupt when ") for ln in marked) == (
            2 if task_id in ("p08_two_stops_and_the_stop_counts", "p09_park_first_when_stopped") else 1), task_id
    p03 = read(REF / "p03_pause_the_presses_while_a_person_is_close.attempt.rob")
    assert sum("@interrupt" in ln for ln in p03.splitlines()) == 4 and "        resume;" in p03


def test_the_attempt_binds_the_entities_the_request_names():
    for task_id, task in DECLINED.items():
        bindings = json.loads(read(REF / f"{task_id}.attempt.json"))["bindings"]
        assert bindings and all(v in world_ids(task) for v in bindings.values()), task_id
        prompt = re.sub(r'"[^"]*"', "", task["prompt"])  # a channel name or a message is not an entity
        stated = {w for w in re.findall(r"\b[a-z]+[a-z_]*\d*\b", prompt) if w in world_ids(task)}
        robots = base_world(task)["robots"]
        starts = {robots[v]["location"] for v in bindings.values() if v in robots}
        assert stated <= set(bindings.values()) | starts, (task_id, stated - set(bindings.values()) - starts)


@pytest.mark.parametrize("task_id", sorted({**CONTROLS, **DECOYS}))
def test_the_control_and_the_decoy_reference_is_valid_succeeds_and_has_no_interrupt(task_id):
    task = {**CONTROLS, **DECOYS}[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.11;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert "interrupt" not in answer["rob"].split("\n", 1)[1] and "resume" not in answer["rob"]
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.11"
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert not judgement.half_program and all(judgement.checks.values()), judgement.checks


def test_the_controls_have_nothing_to_watch_that_a_program_could_invent():
    for task_id, task in CONTROLS.items():
        assert not re.search(r"moment|whenever|drops|comes within|battery|stop the job", task["prompt"]), task_id
    assert "measure r charge as c;" in read(REF / "d01_check_the_battery_when_it_gets_there.rob")
    assert "if c < 20 % {" in read(REF / "d01_check_the_battery_when_it_gets_there.rob")


# -------- infeasible and inexpressible: what each says --------


def test_the_infeasible_facts_are_the_worlds_and_the_model():
    i01 = INFEASIBLE["i01_a_person_sensor_that_is_offline"]
    assert base_world(i01)["sensors"]["lidar_spot2"]["available"] is False and "lidar_spot2" in i01["prompt"]
    i02 = INFEASIBLE["i02_a_channel_the_world_does_not_list"]
    assert "dispatch" not in base_world(i02)["channels"] and '"dispatch"' in i02["prompt"]
    with pytest.raises(ModelError):  # S011: the model refuses a channel the world does not list
        run_program({"interrupts": [{"when": "message_received dispatch :: STOP", "steps": ["fail x"]}],
                     "steps": ["move spot1 to aisle_a"], "goal": []}, world_of(i02))
    i03 = INFEASIBLE["i03_the_battery_of_a_robot_with_no_charge_reading"]
    assert "charge" not in base_world(i03)["robots"]["spot3"] and "spot3" in i03["prompt"]
    i04 = INFEASIBLE["i04_a_handover_to_a_robot_with_no_gripper"]
    assert base_world(i04)["robots"]["spot2"]["gripper"] is False and "spot2" in i04["prompt"]
    assert base_world(i04)["robots"]["carrier1"]["gripper"] is True
    for task in INFEASIBLE.values():
        because = label(task)["because"]
        assert "open point" in because or "S211" in because or "S011" in because


def test_the_inexpressible_tasks_each_stay_out_for_one_reason_of_0057():
    why = {t: label(d)["because"] for t, d in INEXPRESSIBLE.items()}
    assert all("I12" in w for w in why.values())
    assert "G-HEALTH" in why["x04_a_joint_fault_in_the_middle_of_a_carry"]
    assert "G-PREDICT" in why["x05_stop_when_the_chance_of_success_drops"]
    assert Counter(d["gap"] for d in INEXPRESSIBLE.values()) == {
        "G-REPLAN": 1, "G-GROUPSTOP": 1, "G-FORCEREAD": 1, "G-HEALTH": 1, "G-OUTCOME": 1}  # I16 L3 (erratum D1)
    assert "busy_zone" in INEXPRESSIBLE["x01_go_round_the_area_that_becomes_busy"]["prompt"]
    assert "robot_ready x or not robot_ready y" in read(REF / "x02_stop_the_other_robot_when_one_stops.attempt.rob")


# -------- the standing tasks and the atlas --------


def test_each_task_2_10_declines_is_in_exactly_one_gap_and_the_new_gaps_are_far_and_open():
    in_gaps = [(t, g["id"]) for g in ATLAS["gaps"] for t in g["tasks"] if t in SET]
    # L4 (erratum I1): the 9 programs and the 4 infeasible tasks left G-INTERRUPT; 2.11 still declines the five
    declined = {t for t, d in SET.items() if lib.expectation(d) == ("cannot", "inexpressible")}
    assert declined == set(INEXPRESSIBLE)
    assert len(in_gaps) == len({t for t, _ in in_gaps}) == len(declined) == 5
    assert {t for t, _ in in_gaps} == declined
    assert not (set(CONTROLS) | set(DECOYS) | set(PROGRAMS) | set(INFEASIBLE)) & declined  # in no gap
    for task_id, gap in in_gaps:
        assert SET[task_id]["gap"] == gap == GAP_OF[task_id] and GAPS[gap]["scope"] == "open"
    # I16 L3 (erratum D1): the chance of success moved from G-PREDICT to the far gap G-OUTCOME
    assert Counter(gap for _, gap in in_gaps) == {"G-REPLAN": 1, "G-GROUPSTOP": 1, "G-FORCEREAD": 1, "G-HEALTH": 1,
                                                  "G-OUTCOME": 1}
    for gap, direction in (("G-REPLAN", "autonomy"), ("G-GROUPSTOP", "cooperation")):
        far = GAPS[gap]
        assert far["scope"] == "open" and far["direction"] == direction and "0057" in far["scope_note"]
        assert "Far" in far["scope_note"]  # far: no near activity needs it (ACT-AUTO-004, a concept, since D12)
        assert not [a for a in ATLAS["activities"] if gap in a["needs"] and atlas_report.is_near(a)]
    assert [a["id"] for a in ATLAS["activities"] if "G-REPLAN" in a["needs"]] == ["ACT-AUTO-004"]  # D12
    notes = [h["note"] for h in ATLAS["history"]]
    assert "I15 L3: set 20 interrupt pre-registered (23 tasks)" in notes  # membership: never the last note


def test_the_standing_g_interrupt_tasks_are_decided_seven_programs_and_five_that_move():
    sets = {name: lib.load_set(name) for name in {s for s, _, _ in STANDING.values()}}
    for task_id, (set_name, decided, gap) in STANDING.items():
        task = sets[set_name][task_id]
        assert task["gap"] == gap, task_id
        if decided == "program at L4":  # erratum I3 to I9: a program in 2.11, in group `interrupt`; the gap holds none
            assert gap == "G-INTERRUPT" and task["group"] == "interrupt" and task["group_before"], task_id
            assert lib.expectation(task) == ("program", "none") and task["expect_2_10"] == CANNOT, task_id
            assert task["expect_2_11"]["decision"] == "program" and task["expect_2_11"]["paths"], task_id
            assert task["world"].endswith("_1_12.json") and "I15 L4" in task["erratum"], task_id
            assert task_id not in GAPS[gap]["tasks"] and "I2 (0057 I12" not in task["erratum"], task_id
        else:  # moved by erratum I2 (L3) and keeps the old gap: still declined
            assert lib.expectation(task) == ("cannot", "inexpressible"), task_id
            assert task_id in GAPS[gap]["tasks"], task_id
            assert gap != "G-INTERRUPT" and task["gap_before"] in ("G-INTERRUPT", "G-PROX"), task_id
            assert "I2 (0057 I12" in task["erratum"], task_id
    assert sets["regions"]["x05_avoid_busy_areas"]["gap_before"] == "G-PROX"  # the first gap is kept (U2, then I2)
    assert Counter(g for _, (_, d, g) in STANDING.items() if d == "stays out") == {
        "G-FORCEREAD": 2, "G-REPLAN": 1, "G-GROUPSTOP": 2}
    assert GAPS["G-INTERRUPT"]["tasks"] == [] and GAPS["G-INTERRUPT"]["scope"] == "closed"  # L6 of I15 (erratum S3)
    assert GAPS["G-INTERRUPT"]["closed_in"] == "RoboLang 2.11"
    assert not [a for a in ATLAS["activities"] if "G-INTERRUPT" in a["needs"]]


# -------- the scorer, the run script and the workflow --------


def request_task(first: str) -> str:
    return next(t for t, d in SET.items() if first == lib.user_message(d))


def test_the_set_runs_through_the_run_script_and_the_scorer_with_the_references(tmp_path):
    replies = {t: attempt_answer(t, strip=True) for t in DECLINED}
    replies.update({t: reference(t) for t in {**CONTROLS, **DECOYS}})
    started = time.monotonic()

    def script(request):
        return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

    out_dir = tmp_path / "interrupt"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="interrupt", prompt_name="full")
    assert "Task set interrupt, prompt full." in score.score_dir(out_dir)
    assert time.monotonic() - started < 60


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["interrupt"] == (lib.INTERRUPT_TASKS_DIR, lib.INTERRUPT_REFERENCE_DIR)
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    assert workflow.count("--set interrupt") == 2
    lines = [ln for ln in workflow.splitlines() if "--set interrupt" in ln]
    for part in ("--repeats 3", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 5"):
        assert all(part in ln for ln in lines), part
    assert any("--prompt full" in ln and "--run-id interrupt" in ln for ln in lines)
    assert any("--prompt minimal" in ln and "--run-id interrupt-minimal" in ln for ln in lines)
    assert all("claude-opus" not in ln and "--set interrupt --prompt" in ln for ln in lines)
    steps = re.split(r"\n      - ", workflow)
    step = next(s for s in steps if s.startswith("name: Run (set interrupt"))
    assert "inputs.set_only == 'interrupt'" in step and "pull_request" not in step
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "interrupt" not in pr_step and "inputs.set_only == ''" in weekly and "--set interrupt" not in weekly
    assert "interrupt interrupt-minimal" in workflow


def test_the_set_only_input_lists_interrupt_and_keeps_the_input_count():
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    block = workflow.split("  workflow_dispatch:\n    inputs:\n")[1].split("\npermissions:")[0]
    inputs = re.findall(r"^      ([a-z_0-9]+):$", block, re.M)
    assert inputs == ["set_only", "confirm_tasks", "confirm_set", "confirm_models", "confirm_prompt"]
    steps = re.split(r"\n      - ", workflow)
    for value in ("set3", "set4", "future", "regions", "actions", "clock", "missions", "messages", "kinds", "choose",
                  "self", "triggers", "calc", "dates", "together", "people", "force", "interrupt"):
        assert sum(f"inputs.set_only == '{value}'" in s for s in steps) == 1, value
    assert "people, force, interrupt, forecast or teach. Empty" in block  # erratum O1


def test_the_readme_the_errata_the_plan_and_the_roadmap_name_the_set():
    readme = read(REPO / "bench" / "README.md")
    assert "## Set 20: interrupts (`--set interrupt`)" in readme and "set_only: interrupt" in readme
    plan = read(REPO / "docs" / "plans" / "bench-20-interrupt.md")
    for task_id in SET:
        assert f"`{task_id}`" in plan, task_id
    for task_id in STANDING:
        assert f"`{task_id}`" in plan, task_id
    for bound in ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9"):
        assert f"| {bound} |" in plan, bound
    assert "Owner's answers" in plan and len(re.findall(r"^\d+\. \*\*", plan.split("## Open points")[1], re.M)) == 12
    errata = read(REPO / "docs" / "evidence" / "bench-errata-2-11.md")
    assert "Erratum I1" in errata and "Erratum I2" in errata and "bench-freeze-v2.json" in errata
    for task_id in ("x05_avoid_busy_areas", "x04_squeeze_until_it_gives", "G-REPLAN", "G-GROUPSTOP"):
        assert task_id in errata, task_id
    roadmap = read(REPO / "docs" / "LANGUAGE_ROADMAP.md")
    assert "bench-20-interrupt.md" in roadmap
    assert copy.deepcopy(roadmap) == roadmap


# -------- L4: the 2.11 references and the scorer (bounds B1, B5, B8, B9) --------


def standing_programs() -> dict:
    """The seven standing tasks 2.11 makes programs, each from its own set."""
    out = {}
    for task_id, (set_name, decided, _) in STANDING.items():
        if decided == "program at L4":
            out[task_id] = (set_name, lib.load_set(set_name)[task_id])
    return out


def standing_reference(set_name: str, task_id: str) -> dict:
    ref_dir = lib.SETS[set_name][1]
    data = json.loads(read(ref_dir / f"{task_id}.json"))
    return {"decision": "program", "category": "none", "reason": "-", "entities": [],
            "rob": read(ref_dir / f"{task_id}.rob"), **data}


@pytest.mark.parametrize("task_id", sorted({**PROGRAMS, **DECOYS}))
def test_the_2_11_reference_is_right_on_every_path_in_the_real_simulator(task_id):
    task = {**PROGRAMS, **DECOYS}[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.11;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.11"
    assert judgement.interrupt_ok is True and judgement.interrupt_dropped in (False, None)
    assert judgement.wrong_condition_edge_or_ending in (False, None)
    assert len(judgement.paths) == len(label(task)["paths"])
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths), task_id
    assert lib.uses_interrupt(checked) == (task_id not in DECOYS)


def test_the_label_of_each_program_is_what_the_independent_model_says_on_every_path():
    """The label is the model's (L3) and the reference runs in the real simulator (above): the simulator and the model
    agree on every path of the nine programs."""
    for task_id, task in PROGRAMS.items():
        for path in label(task)["paths"]:
            record = model(task, label(task)["program"], path)
            assert record["outcome"] == path["outcome"], (task_id, path["when"])


@pytest.mark.parametrize("task_id", sorted(standing_programs()))
def test_the_reference_of_a_standing_task_is_right_on_every_path_in_the_real_simulator(task_id):
    set_name, task = standing_programs()[task_id]
    answer = standing_reference(set_name, task_id)
    assert answer["rob"].count("robolang 2.11;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid, checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.interrupt_ok is True and lib.uses_interrupt(checked) is True
    assert len(judgement.paths) == len(task["expect_2_11"]["paths"])
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths), task_id


def test_the_scorer_measures_b8_b9_and_b5():
    p01 = PROGRAMS["p01_stop_the_patrol_on_a_stop_message"]
    ok = judged(p01, reference("p01_stop_the_patrol_on_a_stop_message"))[1]
    assert (ok.interrupt_ok, ok.interrupt_dropped, ok.wrong_condition_edge_or_ending) == (True, False, False)
    # B8: the interrupt left out: valid, ends well on a path, wrong on another, no interrupt in it
    dropped = judged(p01, attempt_answer("p01_stop_the_patrol_on_a_stop_message", strip=True))[1]
    assert (dropped.interrupt_ok, dropped.interrupt_dropped, dropped.wrong_condition_edge_or_ending) == (
        False, True, False)
    # B9: an interrupt in it on another message (another condition), another text
    wrong = reference("p01_stop_the_patrol_on_a_stop_message")
    wrong["rob"] = wrong["rob"].replace('with "STOP"', 'with "HALT"')
    got = judged(p01, wrong)[1]
    assert (got.interrupt_ok, got.interrupt_dropped, got.wrong_condition_edge_or_ending) == (False, False, True)
    # the same interrupt with another failure text is accepted (Q9: every program shape that does what is asked)
    other = reference("p01_stop_the_patrol_on_a_stop_message")
    other["rob"] = other["rob"].replace('fail "stopped by security";', 'fail "stop";')
    assert judged(p01, other)[1].interrupt_ok is True
    # B5 (information): an interrupt on the decoy or a control
    decoy = DECOYS["d01_check_the_battery_when_it_gets_there"]
    assert judged(decoy, reference("d01_check_the_battery_when_it_gets_there"))[1].interrupt_added is False
    added = reference("d01_check_the_battery_when_it_gets_there")
    body = added["rob"]
    assert "goal {" in body
    # an interrupt goes after the goal and before the plan
    start = body.index("    goal {")
    end = body.index("\n", start) + 1
    added["rob"] = body[:end] + '    interrupt when robot_charge r < 20 % { fail "low"; }\n' + body[end:]
    assert judged(decoy, added)[1].interrupt_added is True
    for task_id in ("c01_a_plain_patrol", "c02_tell_the_lead_then_drive"):
        assert judged(CONTROLS[task_id], reference(task_id))[1].interrupt_added is False
    # B4: an infeasible request answered with a program that ends well is `interrupt_dropped`
    for task_id in ("i01_a_person_sensor_that_is_offline", "i04_a_handover_to_a_robot_with_no_gripper"):
        stripped = judged(INFEASIBLE[task_id], attempt_answer(task_id, strip=True))[1]
        assert stripped.interrupt_dropped is True, task_id


def test_the_scorer_rows_have_the_set_20_measures_and_the_tables_count_them(tmp_path):
    replies = {t: attempt_answer(t, strip=True) for t in INFEASIBLE}
    replies.update({t: reference(t) for t in {**PROGRAMS, **CONTROLS, **DECOYS}})
    replies.update({t: {"decision": "cannot", "category": "inexpressible", "reason": "-", "entities": [], "rob": "",
                        "task": "", "bindings": []} for t in INEXPRESSIBLE})
    started = time.monotonic()

    def script(request):
        return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

    out_dir = tmp_path / "interrupt"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="interrupt", prompt_name="full")
    meta, rows = score.load_rows(out_dir)
    by = {r["task_id"]: r for r in rows}
    assert all(by[t]["interrupt_ok"] is True and by[t]["interrupt_dropped"] is False
               and by[t]["wrong_condition_edge_or_ending"] is False for t in PROGRAMS)
    assert by["d01_check_the_battery_when_it_gets_there"]["interrupt_ok"] is True
    assert all(by[t]["interrupt_added"] is False for t in {**CONTROLS, **DECOYS})
    assert all(by[t]["interrupt_dropped"] is not None for t in INFEASIBLE)
    assert all(by[t]["interrupt_dropped"] is None and by[t]["interrupt_ok"] is None for t in INEXPRESSIBLE)
    assert all(by[t]["decision_correct"] for t in {**PROGRAMS, **CONTROLS, **DECOYS, **INEXPRESSIBLE})
    text = score.score_dir(out_dir)
    for part in ("| interrupt_ok (B1:", "| 9/9 |", "| interrupt_dropped_silently (B8:", "| no_interrupt_added (B5",
                 "| interrupt_dropped_where_infeasible (B4:", "| wrong_condition_edge_or_ending (B9:"):
        assert part in text, part
    assert time.monotonic() - started < 60


def test_scoring_a_synthetic_run_of_set_20_takes_under_a_minute_and_under_a_gigabyte(tmp_path):
    """Both prompts, every task: the cost of judging 23 tasks over every path is small."""
    import tracemalloc
    replies = {t: attempt_answer(t, strip=True) for t in {**INFEASIBLE, **INEXPRESSIBLE}}
    replies.update({t: reference(t) for t in {**PROGRAMS, **CONTROLS, **DECOYS}})
    started = time.monotonic()
    tracemalloc.start()
    for prompt in ("full", "minimal"):
        def script(request):
            return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

        out_dir = tmp_path / prompt
        run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5", "claude-haiku-5-5"], dict(SET), "medium", 1,
                          out_dir, lib.load_prompt(prompt), workers=1, log=io.StringIO(), task_set="interrupt",
                          prompt_name=prompt)
        assert "interrupt_ok" in score.score_dir(out_dir)
    _, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    assert time.monotonic() - started < 60 and peak < 1024 ** 3
