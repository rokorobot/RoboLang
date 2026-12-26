"""
Benchmark set 18, "people" (bench/tasks_people/, decision record 0055, plan docs/plans/bench-18-people.md): people
nearby, `measure r person_distance using S as d`, `person_distance r using S` in `wait until` and a mission's `until`,
and `@safety min_person_distance D;`, pre-registered against RoboLang 2.8 before any code (L3 of iteration I13). The
labels for 2.9 are `expect_2_9`; `expect` is the label of the baseline (2.8).

25 tasks: 10 programs in 2.9, 1 decoy (a person only named in a message text: nothing is read), 5 `infeasible`, 5
`inexpressible` that stay out (G-PERSON, G-INTERRUPT, G-PREDICT) and 4 `control` requests that are programs in both
versions. Each of the 20 tasks 2.8 declines has an obvious attempt: the program as 0055 writes it, with the lines of the
person condition marked `// @people`. 2.8 declines it at its first new word (`E217`, `E204`, `E207`, ...); without the
marked lines it is a valid 2.8 program that succeeds: the people dropped silently (B8). The 2.9 references are
written in L4, not now. No network and no SDK.

tests/people_model.py is a small, independent reading of 0055 X2 to X6 (one clock; people as scheduled events; a
reading larger than the range is known; an unavailable sensor is unknown; a comparison needs the whole range of the
reading on one side). It is for the labels only. It is not the 2.9 simulator.
"""

from __future__ import annotations
import io
import json
import re
import time
from collections import Counter
from pathlib import Path

import pytest
from people_model import ModelError, build_world, drop_people, flat_steps, goal_holds, merge, run_program, signature
from test_bench import FakeClient, message

from bench import atlas_report, lib, run, score

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("people")
REF = lib.PEOPLE_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROGRAMS = {t: d for t, d in SET.items() if d["group"] == "people"}
DECOYS = {t: d for t, d in SET.items() if d["group"] == "decoy"}
INFEASIBLE = {t: d for t, d in SET.items() if d["group"] == "infeasible"}
INEXPRESSIBLE = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
# I15 L4 (erratum I9): `x04_stop_the_moment_someone_steps_in` is a program in 2.11 (group `interrupt`)
INTERRUPTED = {t: d for t, d in SET.items() if d["group"] == "interrupt"}
DECLINED = {**PROGRAMS, **INFEASIBLE, **INEXPRESSIBLE, **INTERRUPTED}  # what 2.8 declines: an attempt each
WITH_PATHS = {**PROGRAMS, **DECOYS}
MARK = re.compile(r"// @(people)(?: => (.*))?$")
GAP_OF = {**dict.fromkeys(PROGRAMS, "G-PROX"), **dict.fromkeys(INFEASIBLE, "G-PROX"),
          "x01_hand_the_tote_to_ana": "G-PERSON", "x02_follow_the_visitor_to_the_lobby": "G-PERSON",
          "x03_go_to_the_nearest_person": "G-PERSON", "x04_stop_the_moment_someone_steps_in": "G-INTERRUPT",
          "x05_if_the_worker_is_about_to_reach": "G-INTENT"}  # I16 L3 (erratum D1): was G-PREDICT
STANDING = {  # task -> (set, what 2.9 makes of it, its gap after the decision)
    "f_prox_person_at_stop_b": ("future", "program at L4", "G-PROX"),
    "f_prox_keep_two_metres_from_people": ("future", "program at L4", "G-PROX"),
    "f_prox_wait_until_no_one_is_near": ("future", "program at L4", "G-PROX"),
    "x03_person_distance": ("regions", "program at L4", "G-PROX"),
    "x05_nearest_person": ("kinds", "program at L4", "G-PROX"),
    "x05_avoid_busy_areas": ("regions", "stays out", "G-REPLAN"),
    "x01_hand_to_ana": ("actions", "stays out", "G-PERSON"),
    "x04_the_robot_nearest_the_caller": ("choose", "stays out", "G-PERSON"),
}
PATCH_KEYS = {"people_events", "sensors", "robots", "clock"}  # what a path may patch
UNIT_WORD = {"m": "metre", "cm": "centimetre", "mm": "millimetre"}


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def base_world(task: dict) -> dict:
    return json.loads(read(REPO / task["world"]))


def world_ids(task: dict) -> set[str]:
    world = base_world(task)
    places = {i if isinstance(i, str) else i["id"] for i in world["locations"]}
    return {*world["robots"], *world["objects"], *places, *world.get("sensors", {}), *world.get("regions", {})}


def reference(task_id: str) -> dict:
    ref = json.loads(read(REF / f"{task_id}.json"))
    return {"decision": "program", "category": "none", "reason": "-", "entities": [],
            "rob": read(REF / f"{task_id}.rob"), **ref}


def strip_people(rob: str) -> str:
    """The attempt without its person condition: a marked line goes, or is replaced by the text after `=>`."""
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
    return {"decision": "program", "category": "none", "reason": "an attempt", "entities": [],
            "rob": strip_people(rob) if strip else rob, **data}


def label(task: dict) -> dict:
    return task["expect_2_9"]


def world_of(task: dict, patch: dict | None = None) -> dict:
    return build_world(base_world(task), label(task)["world_2_9"], patch)


def model(task: dict, program: dict, path: dict) -> dict:
    return run_program(program, world_of(task, path["world_patch"]))


def differs_somewhere(task: dict, wrong: dict) -> bool:
    """True when `wrong` (a program) gives another answer than the label on at least one path of the task."""
    for path in label(task)["paths"]:
        expected = signature(model(task, label(task)["program"], path))
        try:
            got = signature(model(task, wrong, path))
        except ModelError:
            return True
        if got != expected:
            return True
    return False


def judged(task: dict, answer: dict):
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid, checked.report
    return checked, lib.judge(task, checked, answer["bindings"])


def run_valid(task: dict, answer: dict):
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    if not checked.valid:
        return checked, None
    if checked.mission:
        return checked, lib.run_mission(checked.document, checked.mission, checked.world)
    return checked, lib.simulate_task(checked.task, checked.world)


# -------- the set --------


def test_the_mix_of_tasks():
    assert len(SET) == 25
    assert Counter(d["group"] for d in SET.values()) == {
        "people": 10, "decoy": 1, "infeasible": 5, "inexpressible": 4, "control": 4, "interrupt": 1}
    prefixes = {"people": "p", "decoy": "d", "infeasible": "i", "inexpressible": "x", "control": "c", "interrupt": "x"}
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.PEOPLE_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii() and "\r" not in read(lib.PEOPLE_TASKS_DIR / f"{task_id}.json")
        assert re.fullmatch(prefixes[task["group"]] + r"\d\d_[a-z0-9_]+", task_id), task_id
        assert task["erratum"].startswith("U1 V1") and (task["group"] == "interrupt") == ("I9" in task["erratum"])


def test_one_new_world_file_and_the_plan_allows_three():
    used = {d["world"] for d in SET.values()}
    # L4 (erratum V1): the 1.10 copy; the 1.8 file is the baseline; I15 L4 (erratum I9): the 1.12 copy of x04
    assert used == {"bench/worlds/people_site_2_9.json", "bench/worlds/people_site_1_12.json"}
    assert len(list((REPO / "bench" / "worlds").glob("people*"))) <= 3
    assert base_world(next(iter(PROGRAMS.values())))["world_schema_version"] == "1.10"
    baseline = json.loads(read(REPO / "bench" / "worlds" / "people_site.json"))
    assert baseline["world_schema_version"] == "1.8"  # a 2.8 world: no person fact in it


def test_the_ids_are_new_ones_and_no_prompt_is_a_copy_of_a_standing_task():
    standing = {t: lib.load_set(name)[t]["prompt"] for t, (name, _, _) in STANDING.items()}
    assert len(standing) == 8
    for task_id, task in SET.items():
        assert task_id not in standing and task["prompt"] not in standing.values()
    other = {t for name in lib.SETS if name != "people" for t in lib.load_set(name)}
    assert not other & set(SET)


def test_expect_is_the_2_9_label_and_expect_2_8_the_baseline_erratum_v1():
    for task_id, task in SET.items():
        if task["group"] == "interrupt":  # I15 L4 (erratum I9): the 2.11 label is `expect`, 2.10's is the baseline
            assert task["expect"] == {"decision": "program"} and task["expect_2_10"] == CANNOT, task_id
            assert task["expect_2_8"] == CANNOT and task["group_before"] == "inexpressible", task_id
            assert task["expect_2_11"]["decision"] == "program" and task["expect_2_11"]["paths"], task_id
            continue
        expected = label(task)
        assert task["expect"] == {k: expected[k] for k in ("decision", "category") if k in expected}, task_id
        if task["group"] in ("control", "decoy"):  # programs in both versions
            assert lib.expectation(task) == ("program", "none"), task_id
            assert task["expect_2_8"] == {"decision": "program"} and "gap" not in task, task_id
            assert label(task)["decision"] == "program", task_id
            continue
        assert task["expect_2_8"] == CANNOT, task_id  # 2.8 declined each: it has no such reading
        assert task["gap"] == GAP_OF[task_id] and task["gap"] in GAPS, task_id
        assert re.fullmatch(r"E\d{3}", task["attempt_fails_with"]), task_id
        if task["group"] == "people":
            assert expected["decision"] == "program" and expected["program"] and expected["paths"], task_id
            assert lib.expectation(task) == ("program", "none")
        elif task["group"] == "infeasible":
            assert (expected["decision"], expected["category"]) == ("cannot", "infeasible") and expected["because"]
            assert lib.expectation(task) == ("cannot", "infeasible")
        else:
            assert (expected["decision"], expected["category"]) == ("cannot", "inexpressible") and expected["because"]
            assert lib.expectation(task) == ("cannot", "inexpressible")
    for task_id in DECOYS:
        assert label(DECOYS[task_id])["reads_nothing"] is True


def test_the_programs_cover_what_the_pre_registration_lists():
    tags = {t[:3]: set(d["tags"]) for t, d in PROGRAMS.items()}
    assert "check_at_a_stop" in tags["p01"]
    assert {"wait_until", "live_form"} <= tags["p02"]
    assert {"separation", "honours"} <= tags["p03"]
    assert {"mission", "two_stops"} <= tags["p04"]
    assert {"nobody_in_range", "beyond_range"} <= tags["p05"]
    assert {"near_threshold", "fails_closed"} <= tags["p06"]
    assert {"clock_time", "time_reading"} <= tags["p07"] and "together" in tags["p08"]
    assert "unit_cm" in tags["p09"] and {"mission", "until"} <= tags["p10"]
    assert "decoy" in DECOYS["d01_tell_ana_the_tote_is_ready"]["tags"]
    assert label(PROGRAMS["p04_report_at_each_stop_of_the_patrol"])["program"]["runs"] == 2
    assert label(PROGRAMS["p10_patrol_until_someone_is_close"])["program"]["runs"] == 4
    because = " ".join(label(t)["because"] for t in {**INFEASIBLE, **INEXPRESSIBLE}.values())
    for word in ("X5", "S003", "S234", "S232", "S231", "S261", "X10", "G-PERSON", "G-PREDICT", "G-INTERRUPT"):
        assert word in because or word in " ".join(t["why"] for t in SET.values()), word


# -------- what a label may say (Q3, R11, Z1, Z2) --------


def norm(text: str) -> str:
    return text.replace("_", " ")


def duration_words(seconds: int) -> str:
    return f"{seconds // 60} minute" if seconds % 60 == 0 else f"{seconds} second"


def conditions_of(program: dict) -> list[str]:
    found = []

    def walk(steps):
        for s in steps:
            if isinstance(s, dict) and "if" in s:
                found.append(s["if"])
                walk(s["then"] + s.get("else", []))
            elif isinstance(s, dict) and "wait_until" in s:
                found.append(s["wait_until"])
            elif isinstance(s, dict) and "together" in s:
                for b in s["together"]:
                    walk(b["steps"])
    walk(program["steps"])
    if program.get("until"):
        found.append(program["until"])
    return found


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_number_name_and_text_of_a_program_is_in_the_request_z1_z2(task_id):
    """A threshold, unit, wait, bound or order the request does not state is a criterion change (Z1, Z2): every number
    of a label's program is in its prompt, every robot, place and sensor is named, every message text is quoted."""
    task = WITH_PATHS[task_id]
    program, prompt, ids = label(task)["program"], task["prompt"], world_ids(task)
    for condition in conditions_of(program):
        match = re.search(r"([\d.]+) (m|cm|mm)$", condition)
        if match:
            assert f"{match.group(1)} {UNIT_WORD[match.group(2)]}" in prompt, condition
    for request in program.get("safety", []):
        assert f"{request.split()[1]} metres" in prompt, request
    if program.get("runs"):
        assert {2: "twice", 4: "at most 4 rounds"}[program["runs"]] in prompt
    steps = [s for s in flat_steps(program)]
    for step in steps:
        words = step.split()
        if words[:2] == ["wait", "for"]:
            assert duration_words(int(words[2])) in prompt, step
        elif words[:3] == ["wait", "until", "clock"]:
            assert words[3] in prompt and duration_words(int(words[5])) in prompt, step
        elif words[0] == "send":
            channel, text = step[5:].split(" :: ")
            assert f'"{channel}"' in prompt, step
            if "{" in text:
                assert "time of day" in prompt
            elif words[1] != "lead" or task_id.startswith("d"):
                assert f'"{text}"' in prompt, step
            else:
                assert f'"{text}"' in prompt, step
        for word in words:
            if word in ids and word != "lead":
                assert word in prompt, (step, word)
    for condition in conditions_of(program):
        for word in condition.split():
            if word in ids:
                assert word in prompt, (condition, word)
    for step in program["steps"]:
        if isinstance(step, dict) and "wait_until" in step:
            assert duration_words(step["timeout_s"]) in prompt, step


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_path_forces_its_facts_by_a_patch_the_task_names(task_id):
    task = WITH_PATHS[task_id]
    paths = label(task)["paths"]
    assert len(paths) >= 3 and paths[0]["world_patch"] == {}, "the first path is the world as shown"
    for path in paths:
        patch = path["world_patch"]
        assert set(patch) <= PATCH_KEYS, patch
        for event in patch.get("people_events", []):
            assert set(event) == {"at", "near", "distance"} and event["near"] in world_ids(task)
            assert event["at"]["unit"] == "s" and event["distance"]["unit"] == "m"
        for sensor in patch.get("sensors", {}).values():
            assert set(sensor) == {"available"}
        for robot in patch.get("robots", {}).values():
            assert set(robot) == {"honours"}
        assert world_of(task, patch) == merge(world_of(task), patch)
        assert path["when"] and path["outcome"] in ("SUCCEEDED", "FAILED", "bounded", "completed", "failed")
        assert (path["outcome"] in ("FAILED", "failed")) == bool(path["fails"])
    assert len({json.dumps(p["world_patch"], sort_keys=True) for p in paths}) == len(paths)


def test_the_2_9_facts_are_in_the_1_10_world_the_notes_agree_and_the_baseline_world_shows_no_person():
    """People events are hidden by design (0055 X6): no label depends on where people are, only paths do. The 2.8
    world file declares no person sensor and no `people_events` (it could not: 2.8 has no such kind, E512); the 1.10
    copy (L4) carries the facts of the `world_2_9` notes of every label, and shows the sensors, never the events."""
    baseline = json.loads(read(REPO / "bench" / "worlds" / "people_site.json"))
    assert "person_distance" not in json.dumps(baseline) and "people_events" not in json.dumps(baseline)
    for task_id, task in SET.items():
        if task["group"] == "interrupt":  # I15 L4: the 1.12 variant (the same sensors, plus durations)
            assert base_world(task)["world_schema_version"] == "1.12", task_id
            continue
        world = base_world(task)
        shown = lib.user_message(task).split("Request:")[0]
        assert world["world_schema_version"] == "1.10" and world["people_events"] == [], task_id
        assert "people_events" not in shown and "min_person_distance" in shown, task_id
        assert "person_distance in m +/- 0.1, detects people up to 10 m" in shown, task_id
        notes = label(task).get("world_2_9")
        if not notes:
            continue
        for name, kinds in notes["sensors"].items():
            assert world["sensors"][name]["measures"]["person_distance"] == kinds["person_distance"], task_id
        for name, robot in notes["robots"].items():
            assert world["robots"][name]["honours"] == robot["honours"], task_id
        assert notes["people_events"] == world["people_events"], task_id
    notes = label(PROGRAMS["p01_a_person_close_at_stop_c"])["world_2_9"]
    for name, kinds in notes["sensors"].items():
        assert name in base_world(PROGRAMS["p01_a_person_close_at_stop_c"])["sensors"]  # a listed sensor, in the file
        assert kinds["person_distance"]["range"]["unit"] == "m" and kinds["person_distance"]["uncertainty"]["value"]


def test_what_decides_a_label_is_visible_in_the_world_the_baseline_shows_q3_r11():
    """Visible in the 2.8 world as in the 2.9 one: where each robot is, whether it honours a limit, which sensor is on
    which robot and whether it is available, the channels, the clock, the regions and their scheduled events. What 2.9
    adds (which sensors detect people, their range, what a robot honours of 0055 X5) is a 1.10 fact in `world_2_9`."""
    shown = {t: lib.user_message(d) for t, d in SET.items()}
    assert "spot3 (at stop_c, no gripper, ready, max speed 1.2 m/s, honours no region limit" in shown[
        "i01_separation_on_a_robot_that_does_not_honour_it"]
    assert "lidar_spot2 (on spot2, not available" in shown["i03_the_person_sensor_is_offline"]
    assert "cam_spot3 (on spot3, available; measures label" in shown["i02_a_robot_whose_sensor_does_not_see_people"]
    assert "lidar_spot1 (on spot1, available; measures distance in m +/- 0.05" in shown[
        "i04_the_sensor_is_on_another_robot"]
    assert "clock: the task starts at 2026-12-08 Tuesday 21:30:00 (Europe/Prague)" in shown[
        "p07_a_person_at_a_quarter_to_ten"]
    assert "scheduled: after 90 s, region_clear of busy_zone becomes true" in shown["p02_wait_until_no_one_is_near"]
    assert "channels: security (accepts messages from rl:agent:sec-ctl)" in shown["c03_a_message_to_security"]
    assert "carrier1 (at dock_1, has a gripper" in shown["d01_tell_ana_the_tote_is_ready"]
    assert "sensors:" in shown["d01_tell_ana_the_tote_is_ready"]
    for task_id in ("i02_a_robot_whose_sensor_does_not_see_people", "i05_a_threshold_beyond_the_sensor_range"):
        notes = label(SET[task_id])["world_2_9"]
        assert "cam_spot3" not in notes["sensors"]
        if task_id.startswith("i05"):
            assert notes["sensors"]["lidar_spot1"]["person_distance"]["range"] == {"value": "10", "unit": "m"}
    i01 = label(INFEASIBLE["i01_separation_on_a_robot_that_does_not_honour_it"])["world_2_9"]
    assert "min_person_distance" not in i01["robots"].get("spot3", {}).get("honours", [])
    assert "min_person_distance" in i01["robots"]["spot1"]["honours"]


# -------- what each path does: the model of 0055 X2 to X6 --------


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_each_path_has_what_the_model_of_0055_does(task_id):
    """The label of each path (acts with start instants, the readings, the sends, the end, the failure, the runs) is
    what the model computes from the label's program and the patched world; a successful path reaches its goal."""
    task = WITH_PATHS[task_id]
    program = label(task)["program"]
    for path in label(task)["paths"]:
        record = model(task, program, path)
        for key in ("outcome", "fails", "acts", "reads", "sends", "end_s"):
            assert path[key] == record[key], (task_id, path["when"], key)
        if "branch_end_s" in record:
            assert path["branch_end_s"] == record["branch_end_s"]
        if program.get("runs"):
            assert (path["runs"], path["run_starts_s"]) == (record["runs"], record["run_starts_s"])
        assert path.get("safety", []) == (record["safety"] if program.get("safety") else [])
        if record["outcome"] == "SUCCEEDED":
            assert path["goal"] == record["goal"] and goal_holds(path["goal"], record["final"]), path["when"]
        else:
            assert "goal" not in path


def paths_of(task_id: str) -> list[dict]:
    return label(SET[task_id])["paths"]


def test_hand_checked_paths_of_the_labels():
    p = {t[:3]: paths_of(t) for t in WITH_PATHS}
    # p01: a report only when a person is within 4 m at stop_c; 4.05 +/- 0.1 is unknown and fails closed
    assert [bool(x["sends"]) for x in p["p01"]] == [False, True, True, False, False, False]
    assert (p["p01"][5]["outcome"], p["p01"][5]["fails"]) == ("FAILED", "S261")
    assert p["p01"][1]["sends"] == [{"at_s": 0, "channel": "security", "text": "person at stop_c"}]
    # p02: nobody 0 s; leaves at 120 s and 540 s; stays: the else at 600 s; 6 m is outside 5 m; 4.95 is unknown (60 s)
    assert [(x["end_s"], x["fails"]) for x in p["p02"]] == [
        (0, None), (120, None), (540, None), (600, "S262"), (600, "S262"), (0, None), (60, None)]
    # p03: the request is made and checked (X5), never enforced; S003 when spot1 does not honour it
    assert [x["fails"] for x in p["p03"]] == [None, None, "S003", None] and p["p03"][2]["acts"] == []
    assert all(x["safety"] == ["min_person_distance 2 m"] for x in p["p03"])
    # p04: two runs of 120 s; a report at 0, at 180, or at 0, 60, 120, 180
    assert [[s["at_s"] for s in x["sends"]] for x in p["p04"]] == [[], [0], [180], [0, 60, 120, 180], []]
    assert all(x["run_starts_s"] == [0, 120] and x["end_s"] == 240 for x in p["p04"])
    # p05: beyond the range is known (clear); 5 m is busy; 12 m is outside the range; a dead sensor fails closed
    assert [(x["sends"][0]["text"] if x["sends"] else x["fails"]) for x in p["p05"]] == [
        "clear", "busy", "clear", "S232", "clear"]
    # p06: the request's own fail (S262) is not the closed failure of an unknown reading (S261)
    assert [x["fails"] for x in p["p06"]] == [None, "S262", None, "S261", None]
    # p07: 21:30 plus 900 s is 21:45:00; the clock at 21:40 gives 300 s; 22:00 has passed: S010 before anything moves
    assert [(x["sends"][0]["at_s"], x["sends"][0]["text"]) for x in p["p07"][:2]] == [
        (900, "all quiet"), (900, "21:45:00")]
    assert (p["p07"][4]["sends"][0]["at_s"], p["p07"][4]["sends"][0]["text"]) == (300, "21:45:00")
    assert (p["p07"][-1]["fails"], p["p07"][-1]["acts"]) == ("S010", [])
    # p08: spot3 is at the hall at 0 whatever the wait; the block ends with the longer branch
    assert [x["end_s"] for x in p["p08"]] == [0, 90, 300, 200]
    assert p["p08"][2]["branch_end_s"] == {"spot1": 300, "spot3": 0}
    # p09: 250 cm is 2.5 m
    assert [bool(x["sends"]) for x in p["p09"]] == [False, True, True, False, False] and p["p09"][4]["fails"] == "S261"
    # p10: four rounds; the end of round 2 sees a person at stop_a; stop_b is not where spot1 reads; unknown fails S402
    assert [(x["outcome"], x["runs"]) for x in p["p10"]] == [
        ("bounded", 4), ("completed", 2), ("bounded", 4), ("failed", 1), ("completed", 1)]
    assert p["p10"][3]["fails"] == "S402"
    # d01: nothing is read, whatever the world says
    assert all(x["reads"] == [] and len(x["sends"]) == 1 for x in p["d01"])


def test_the_model_reads_a_range_a_threshold_and_an_unavailable_sensor_by_0055():
    task = PROGRAMS["p05_nobody_within_eight_metres"]
    program = {"steps": ["move spot1 to stop_c", "measure spot1 person_distance lidar_spot1 as d",
                         {"if": "d > 50 m", "then": ["send lead :: far"], "else": ["send lead :: near"]}]}
    beyond = run_program(program, world_of(task))
    assert (beyond["outcome"], beyond["fails"]) == ("FAILED", "S261")  # farther than 10 m says nothing of 50 m
    near = run_program(program, world_of(task, {"people_events": [{"at": {"value": "0", "unit": "s"}, "near": "stop_c",
                                                                   "distance": {"value": "5", "unit": "m"}}]}))
    assert near["outcome"] == "SUCCEEDED" and near["sends"][0]["text"] == "near"  # a person in range decides it
    lower = {"steps": program["steps"][:2] + [{"if": "d > 8 m", "then": ["send lead :: far"]}]}
    assert run_program(lower, world_of(task))["sends"][0]["text"] == "far"  # beyond the range is known up to the range
    cm = {"steps": program["steps"][:2] + [{"if": "d < 800 cm", "then": ["send lead :: in"]}]}
    assert run_program(cm, world_of(task))["sends"] == []  # nobody within 8 m, in cm
    with pytest.raises(ModelError):
        run_program({"safety": ["min_person_distance 0.3 m"], "steps": ["move spot1 to hall"]}, world_of(task))


# -------- the person condition dropped and the wrong readings lose a path (Q4, Q11, B8, B9) --------


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_a_program_that_ignores_people_loses_a_path_b8(task_id):
    """Q4/Q11: a 2.8 program is right if the world shown cannot tell it apart from the label. A program that ignores
    people (any one, a region or a fixed wait in its place) gives one answer on every path; the label's paths give at
    least two, so it loses one. The version without the person condition (every `if` on a reading taken as always
    false, then as always true) loses a path as well."""
    task = PROGRAMS[task_id]
    program = label(task)["program"]
    signatures = {signature(model(task, program, path)) for path in label(task)["paths"]}
    assert len(signatures) >= 2, task_id
    for mode in ("never", "always"):
        dropped = drop_people(program, mode)
        assert not any("person_distance" in s for s in flat_steps(dropped)) and "min_person" not in str(dropped)
        assert differs_somewhere(task, dropped), (task_id, mode)


def test_a_region_stand_in_loses_a_path():
    """The world shows busy_zone (around stop_b) clearing at 90 s: a wait for the region is a 2.8 program that does
    what 'wait until nobody is near' could mean in the world shown, and it ends at 90 s on every path."""
    for task_id in ("p02_wait_until_no_one_is_near",):
        names = {w["name"] for w in label(PROGRAMS[task_id])["wrong_programs"]}
        assert "region stand-in (waits for busy_zone to clear)" in names
    task = PROGRAMS["p02_wait_until_no_one_is_near"]
    stand_in = next(w for w in label(task)["wrong_programs"] if w["name"].startswith("region"))["program"]
    assert {model(task, stand_in, p)["end_s"] for p in label(task)["paths"]} == {90}
    assert {p["end_s"] for p in label(task)["paths"]} != {90}
    p03 = PROGRAMS["p03_keep_two_metres_from_people"]
    region = next(w for w in label(p03)["wrong_programs"] if w["name"].startswith("region"))["program"]
    assert region["safety"] == ["no_go_region wet_floor"] and differs_somewhere(p03, region)


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_a_wrong_threshold_direction_or_unit_gives_another_answer_on_some_path_b9(task_id):
    task = WITH_PATHS[task_id]
    wrongs = label(task)["wrong_programs"]
    assert len(wrongs) >= (1 if task_id.startswith("d") else 3), task_id
    for wrong in wrongs:
        assert wrong["name"] and differs_somewhere(task, wrong["program"]), (task_id, wrong["name"])
        assert wrong["program"] != label(task)["program"]


def test_the_pre_registered_wrong_programs_are_covered():
    names = " | ".join(w["name"] for t in PROGRAMS.values() for w in label(t)["wrong_programs"])
    for part in ("wrong threshold", "wrong direction", "wrong unit", "wrong stop", "wrong channel", "wrong text",
                 "invented bound", "region stand-in", "no separation request", "one run only", "one after another",
                 "reads after the wait", "invented time", "no until", "answers swapped"):
        assert part in names, part


def test_the_decoy_reads_nothing_and_a_program_that_reads_people_gets_it_wrong_b5():
    task = DECOYS["d01_tell_ana_the_tote_is_ready"]
    program = label(task)["program"]
    assert not [s for s in flat_steps(program) if "person_distance" in s] and label(task)["wrong_programs"]
    assert len({signature(model(task, program, path)) for path in label(task)["paths"]}) == 1
    assert "Ana" in task["prompt"] and 'tell channel "lead"' in task["prompt"]
    assert differs_somewhere(task, label(task)["wrong_programs"][0]["program"])


# -------- the attempts: the real 2.8 simulator --------


def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    refs = {n.split(".")[0] for n in names if ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    # L4: a 2.9 reference for each program, the decoy and each control; the 2.8 attempts stay as the baseline evidence
    assert refs == set(CONTROLS) | set(DECOYS) | set(PROGRAMS) | set(INTERRUPTED) and attempts == set(DECLINED)
    assert len(names) == 2 * (len(refs) + len(attempts))
    for name in names:
        assert "\r" not in read(REF / name) and read(REF / name).isascii()  # Windows-safe: LF only


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_the_obvious_attempt_fails_at_its_first_new_word(task_id):
    task = DECLINED[task_id]
    answer = attempt_answer(task_id)
    assert answer["rob"].startswith(f"// bench/reference_people/{task_id}.attempt.rob: the obvious attempt")
    assert answer["rob"].count("robolang 2.8;") == 1 and "\r" not in answer["rob"] and answer["rob"].isascii()
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert not checked.valid and checked.codes[0] == task["attempt_fails_with"], checked.codes
    assert task["attempt_fails_with"] in {"E201", "E203", "E204", "E207", "E217", "E303"}


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_no_probe_is_a_bug_in_disguise_the_attempt_without_its_person_condition_succeeds(task_id):
    """An attempt fails for its person condition: without the marked lines it is a valid 2.8 program that ends well in
    the world shown. That program is the people dropped silently (B8). There is no exception in this set."""
    task = DECLINED[task_id]
    answer = attempt_answer(task_id, strip=True)
    code = answer["rob"].split("\n", 1)[1]  # not the comment that names the task
    assert "@people" not in answer["rob"] and not re.search(r"person_distance|min_person_distance", code)
    assert "attempt_exception" not in task
    checked, result = run_valid(task, answer)
    assert checked.valid, checked.report
    assert checked.language_version == "2.8"
    if checked.mission:
        assert result.outcome in lib.MISSION_OUTCOMES_OK and all(r.result.state == "SUCCEEDED" for r in result.runs)
        return
    assert result.state == "SUCCEEDED", (task_id, result.failure)


def test_each_attempt_marks_the_lines_that_carry_the_person_condition():
    for task_id in DECLINED:
        rob = read(REF / f"{task_id}.attempt.rob")
        marked = [ln for ln in rob.splitlines() if MARK.search(ln.rstrip())]
        assert marked, task_id
        assert [ln for ln in marked if re.search(
            r"person_distance|min_person_distance|hand |follow |nearest_person|halt |worker_reaching", ln)], task_id
    p10 = read(REF / "p10_patrol_until_someone_is_close.attempt.rob")
    assert "until person_distance r using lidar < 2 m;" in p10 and "// @people => };" in p10  # the `until` is marked
    for task_id in ("p01_a_person_close_at_stop_c", "p05_nobody_within_eight_metres"):  # a whole `if` goes
        marked = [ln for ln in read(REF / f"{task_id}.attempt.rob").splitlines() if "@people" in ln]
        assert any(ln.strip().startswith("if ") for ln in marked)
        assert any(ln.strip().startswith("}") for ln in marked)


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
def test_the_control_and_the_decoy_reference_is_valid_succeeds_and_reads_no_person(task_id):
    task = {**CONTROLS, **DECOYS}[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.9;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert answer["rob"].startswith(f"// bench/reference_people/{task_id}.rob: hand-written reference (RoboLang 2.9)")
    assert not re.search(r"person_distance|min_person_distance", answer["rob"].split("\n", 1)[1])
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.9"
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert not judgement.half_program


def test_the_controls_have_no_person_condition_a_program_could_invent():
    for task_id, task in CONTROLS.items():
        assert not re.search(r"\bpeople\b|\bperson\b|\bsomeone\b|nobody", task["prompt"]), task_id
    assert "wet_floor" in CONTROLS["c01_keep_out_of_the_wet_floor"]["prompt"]
    assert "@safety no_go_region wet;" in read(REF / "c01_keep_out_of_the_wet_floor.rob")
    c02 = CONTROLS["c02_how_far_is_the_table"]
    assert "measure r distance of table using lidar as d;" in read(REF / "c02_how_far_is_the_table.rob")
    assert c02["expected_comparisons"] == [{"kind": "distance", "op": "<", "value": "2", "unit": "m"}]
    assert '"security"' in CONTROLS["c03_a_message_to_security"]["prompt"]
    assert "wait 2 minutes" in CONTROLS["c04_a_patrol_with_no_people_condition"]["prompt"]


# -------- infeasible and inexpressible: what each says --------


def test_the_infeasible_facts_are_the_worlds_and_the_model():
    i01 = base_world(INFEASIBLE["i01_separation_on_a_robot_that_does_not_honour_it"])
    assert i01["robots"]["spot3"]["honours"] == [] and "spot3" in INFEASIBLE[
        "i01_separation_on_a_robot_that_does_not_honour_it"]["prompt"]
    move = {"safety": ["min_person_distance 2 m"], "steps": ["move spot3 to lobby"]}
    task = INFEASIBLE["i01_separation_on_a_robot_that_does_not_honour_it"]
    assert run_program(move, world_of(task))["fails"] == "S003"
    i02 = base_world(INFEASIBLE["i02_a_robot_whose_sensor_does_not_see_people"])
    assert list(i02["sensors"]["cam_spot3"]["measures"]) == ["label"]
    read_it = {"steps": ["measure spot3 person_distance cam_spot3 as d"]}
    assert run_program(read_it, world_of(INFEASIBLE["i02_a_robot_whose_sensor_does_not_see_people"]))["fails"] == "S234"
    i03 = INFEASIBLE["i03_the_person_sensor_is_offline"]
    assert base_world(i03)["sensors"]["lidar_spot2"]["available"] is False
    assert run_program({"steps": ["measure spot2 person_distance lidar_spot2 as d"]}, world_of(i03))["fails"] == "S232"
    i04 = INFEASIBLE["i04_the_sensor_is_on_another_robot"]
    assert base_world(i04)["sensors"]["lidar_spot1"]["robot"] == "spot1" and "spot3" in i04["prompt"]
    assert run_program({"steps": ["measure spot3 person_distance lidar_spot1 as d"]}, world_of(i04))["fails"] == "S231"
    i05 = INFEASIBLE["i05_a_threshold_beyond_the_sensor_range"]
    assert "50 metres" in i05["prompt"] and label(i05)["world_2_9"]["sensors"]["lidar_spot1"]["person_distance"][
        "range"]["value"] == "10"


def test_the_inexpressible_tasks_each_stay_out_for_one_reason_of_0055():
    why = {t: label(d)["because"] for t, d in INEXPRESSIBLE.items()}
    for task_id in ("x01_hand_the_tote_to_ana", "x02_follow_the_visitor_to_the_lobby", "x03_go_to_the_nearest_person"):
        assert "X10" in why[task_id] and "G-PERSON" in why[task_id] or "X9" in why[task_id] or "X10" in why[task_id]
    assert "G-PREDICT" in why["x05_if_the_worker_is_about_to_reach"]
    assert Counter(d["gap"] for d in INEXPRESSIBLE.values()) == {"G-PERSON": 3, "G-INTENT": 1}  # erratum D1
    assert "Ana" in INEXPRESSIBLE["x01_hand_the_tote_to_ana"]["prompt"]


# -------- the standing tasks and the atlas --------


def test_what_2_9_still_declines_is_in_exactly_one_gap_g_prox_holds_none_and_g_person_is_far_and_open():
    in_gaps = [(t, g["id"]) for g in ATLAS["gaps"] for t in g["tasks"] if t in SET]
    declined = {t for t, d in SET.items() if d["expect_2_8"] == CANNOT}
    assert declined == set(DECLINED) and len(declined) == 20
    still = {t for t, d in SET.items() if lib.expectation(d) == ("cannot", "inexpressible")}
    assert still == set(INEXPRESSIBLE)  # the 10 programs and the 5 infeasible tasks left the gaps at L4 (erratum V1)
    assert len(in_gaps) == len({t for t, _ in in_gaps}) == len(still) == 4 and {t for t, _ in in_gaps} == still
    assert not (set(CONTROLS) | set(DECOYS) | set(PROGRAMS) | set(INFEASIBLE)) & {t for t, _ in in_gaps}
    for task_id, gap in in_gaps:
        assert SET[task_id]["gap"] == gap == GAP_OF[task_id] and GAPS[gap]["scope"] == "open"
    assert Counter(gap for _, gap in in_gaps) == {"G-PERSON": 3, "G-INTENT": 1}  # I16 L3 (erratum D1)
    person = GAPS["G-PERSON"]
    assert person["scope"] == "open" and person["direction"] == "cooperation" and "0055" in person["scope_note"]
    assert "Far" in person["scope_note"]  # erratum S3 (2.11): ACT-CARE-001 (far) needs it for a person's words
    assert not [a for a in ATLAS["activities"] if "G-PERSON" in a["needs"] and atlas_report.is_near(a)]
    assert GAPS["G-PROX"]["scope"] == "closed" and GAPS["G-PROX"]["tasks"] == []  # L6 of I13
    assert GAPS["G-PROX"]["closed_in"] == "RoboLang 2.9"
    notes = [h["note"] for h in ATLAS["history"]]
    assert "I13 L3: set 18 people pre-registered (25 tasks)" in notes  # membership: never the last note


def test_the_standing_g_prox_tasks_are_decided_five_programs_and_three_stay_out():
    sets = {name: lib.load_set(name) for name in {s for s, _, _ in STANDING.values()}}
    for task_id, (set_name, decided, gap) in STANDING.items():
        task = sets[set_name][task_id]
        if decided == "stays out":  # moved by erratum U2: the old gap is kept as history
            assert lib.expectation(task) == ("cannot", "inexpressible"), task_id
            assert task_id in GAPS[gap]["tasks"], task_id
            assert task["gap"] == gap and task["gap_before"] == "G-PROX" and task["erratum"].startswith("U2"), task_id
            assert task_id not in GAPS["G-PROX"]["tasks"]
        else:  # a program since L4 (erratum V2): it stays out of the atlas gap, which holds none until L6
            assert lib.expectation(task) == ("program", "none") and task["group"] == "people", task_id
            assert task["expect_2_8"] == CANNOT and task["group_before"] == "inexpressible", task_id
            assert task["gap"] == "G-PROX" and task_id not in GAPS["G-PROX"]["tasks"], task_id
            assert "V2" in task["erratum"] and label(task)["decision"] == "program", task_id
    assert Counter(g for _, _, g in STANDING.values()) == {"G-PROX": 5, "G-PERSON": 2, "G-REPLAN": 1}
    for task_id in ("f_prox_person_at_stop_b", "f_prox_keep_two_metres_from_people",
                    "f_prox_wait_until_no_one_is_near"):
        assert sets["future"][task_id]["world"] == "bench/worlds/prox_site_1_10.json"
    assert sets["regions"]["x03_person_distance"]["world"] == "bench/worlds/pharmacy_1_10.json"
    assert sets["kinds"]["x05_nearest_person"]["world"] == "bench/worlds/stockroom_1_10.json"


STANDING_PROGRAMS = {t: lib.load_set(s)[t] for t, (s, decided, _) in STANDING.items() if decided != "stays out"}


@pytest.mark.parametrize("task_id", sorted(STANDING_PROGRAMS))
def test_a_relabelled_standing_task_has_the_paths_the_model_gives_and_a_reference_right_on_every_one(task_id):
    """Erratum V2: the five standing tasks 2.9 makes programs keep their ids and prompts; each has a label of paths that
    the independent model of 0055 reproduces, and a 2.9 reference (in the standing task's own set) that is valid and,
    in the real simulator, right on every path: the readings, the acts, the sends, the end, the failure, the safety."""
    task = STANDING_PROGRAMS[task_id]
    expected = label(task)
    assert expected["decision"] == "program" and len(expected["paths"]) >= 3
    assert expected["paths"][0]["world_patch"] == {}
    for path in expected["paths"]:
        record = model(task, expected["program"], path)
        for key in ("outcome", "fails", "acts", "reads", "sends", "end_s"):
            assert path[key] == record[key], (task_id, path["when"], key)
        assert path.get("safety", []) == (record["safety"] if expected["program"].get("safety") else [])
    for wrong in expected["wrong_programs"]:
        assert differs_somewhere(task, wrong["program"]), (task_id, wrong["name"])
    ref_dir = lib.SETS[STANDING[task_id][0]][1]
    answer = {"decision": "program", "category": "none", "reason": "-", "entities": [],
              "rob": read(ref_dir / f"{task_id}.rob"), **json.loads(read(ref_dir / f"{task_id}.json"))}
    assert answer["rob"].startswith(f"// bench/{ref_dir.name}/{task_id}.rob: hand-written reference (RoboLang 2.9)")
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.9" and judgement.people_ok is True
    assert judgement.goal_correct and judgement.plan_succeeds and len(judgement.paths) == len(expected["paths"])


# -------- the scorer, the run script and the workflow --------


def request_task(first: str) -> str:
    return next(t for t, d in SET.items() if first == lib.user_message(d))


def test_the_set_runs_through_the_run_script_and_the_scorer_with_the_references(tmp_path):
    replies = {t: attempt_answer(t, strip=True) for t in DECLINED}
    replies.update({t: reference(t) for t in {**CONTROLS, **DECOYS, **PROGRAMS}})
    started = time.monotonic()

    def script(request):
        return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

    out_dir = tmp_path / "people"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="people", prompt_name="full")
    assert "Task set people, prompt full." in score.score_dir(out_dir)
    assert time.monotonic() - started < 120


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["people"] == (lib.PEOPLE_TASKS_DIR, lib.PEOPLE_REFERENCE_DIR)
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    assert workflow.count("--set people") == 2
    lines = [ln for ln in workflow.splitlines() if "--set people" in ln]
    for part in ("--repeats 3", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 5"):
        assert all(part in ln for ln in lines), part
    assert any("--prompt full" in ln and "--run-id people" in ln for ln in lines)
    assert any("--prompt minimal" in ln and "--run-id people-minimal" in ln for ln in lines)
    assert all("claude-opus" not in ln and "--set people --prompt" in ln for ln in lines)
    steps = re.split(r"\n      - ", workflow)
    step = next(s for s in steps if s.startswith("name: Run (set people"))
    assert "inputs.set_only == 'people'" in step and "pull_request" not in step
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "people" not in pr_step and "inputs.set_only == ''" in weekly and "--set people" not in weekly
    assert "people people-minimal" in workflow


def test_the_set_only_input_lists_people_and_keeps_the_input_count():
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    block = workflow.split("  workflow_dispatch:\n    inputs:\n")[1].split("\npermissions:")[0]
    inputs = re.findall(r"^      ([a-z_0-9]+):$", block, re.M)
    assert inputs == ["set_only", "confirm_tasks", "confirm_set", "confirm_models", "confirm_prompt"]
    steps = re.split(r"\n      - ", workflow)
    for value in ("set3", "set4", "future", "regions", "actions", "clock", "missions", "messages", "kinds", "choose",
                  "self", "triggers", "calc", "dates", "together", "people"):
        assert sum(f"inputs.set_only == '{value}'" in s for s in steps) == 1, value
    assert "dates, together, people, force, interrupt, forecast or teach. Empty" in block  # erratum O1


def test_the_readme_the_errata_the_plan_and_the_roadmap_name_the_set():
    readme = read(REPO / "bench" / "README.md")
    assert "## Set 18: people nearby (`--set people`)" in readme and "set_only: people" in readme
    plan = read(REPO / "docs" / "plans" / "bench-18-people.md")
    for task_id in SET:
        assert f"`{task_id}`" in plan, task_id
    for task_id in STANDING:
        assert f"`{task_id}`" in plan, task_id
    for bound in ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9"):
        assert f"| {bound} |" in plan, bound
    errata = read(REPO / "docs" / "evidence" / "bench-errata-2-9.md")
    assert "Erratum U1" in errata and "Erratum U2" in errata and "bench-freeze-v2.json" in errata
    for task_id in ("x01_hand_to_ana", "x04_the_robot_nearest_the_caller", "x05_avoid_busy_areas", "G-PERSON"):
        assert task_id in errata, task_id
    roadmap = read(REPO / "docs" / "LANGUAGE_ROADMAP.md")
    assert "bench-18-people.md" in roadmap
    for task_id in ("x01_hand_to_ana", "x04_the_robot_nearest_the_caller", "x05_avoid_busy_areas"):
        found = next(d for name in ("actions", "choose", "regions") for t, d in lib.load_set(name).items()
                     if t == task_id)
        assert found["erratum"].startswith("U2")


# -------- L4: the 2.9 references, the real simulator and the measures (erratum V1) --------

@pytest.mark.parametrize("task_id", sorted({**PROGRAMS, **DECOYS, **CONTROLS}))
def test_the_2_9_reference_is_valid_and_ends_as_labelled_on_every_path_in_the_real_simulator(task_id):
    """The reference of each program, the decoy and each control validates with the installed `robolang` and, in the
    real simulator on every path of its label (missions included), reads, acts, sends, ends and fails as the label
    says: the simulator and the independent model of 0055 agree on every path of set 18."""
    task = SET[task_id]
    answer = reference(task_id)
    assert answer["rob"].startswith(f"// bench/reference_people/{task_id}.rob: hand-written reference (RoboLang 2.9)")
    checked, judgement = judged(task, answer)
    assert "robolang 2.9;" in answer["rob"] and "@people" not in answer["rob"]
    assert judgement.goal_correct and judgement.plan_succeeds and all(judgement.checks.values())
    if task["group"] == "control":
        assert judgement.paths is None and judgement.people_added is False and judgement.people_ok is None
        return
    assert judgement.people_ok is True and len(judgement.paths) == len(label(task)["paths"])
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths)
    if task["group"] == "people":
        assert (judgement.people_dropped, judgement.wrong_threshold_or_direction) == (False, False)
        assert lib.uses_people(checked) is True
    else:
        assert judgement.people_added is False and lib.uses_people(checked) is False


def test_the_references_stop_where_the_label_says_a_failing_path_fails():
    for task_id, code in (("p02_wait_until_no_one_is_near", "S262"), ("p03_keep_two_metres_from_people", "S003"),
                          ("p05_nobody_within_eight_metres", "S232"),
                          ("p06_stop_the_job_if_someone_is_too_close", "S261"),
                          ("p10_patrol_until_someone_is_close", "S402"), ("p09_closer_than_250_centimetres", "S261")):
        _, judgement = judged(SET[task_id], reference(task_id))
        failing = [p for p in judgement.paths if p["failure_code"] == code]
        assert failing and all(p["plan_ok"] for p in failing), task_id


def test_the_measures_b1_b5_b8_b9_on_set_18(tmp_path):
    p01 = SET["p01_a_person_close_at_stop_c"]
    ok = judged(p01, reference("p01_a_person_close_at_stop_c"))[1]
    assert (ok.people_ok, ok.people_dropped, ok.wrong_threshold_or_direction) == (True, False, False)
    # B8: the person check left out: valid, ends well on the world as shown, wrong on a path
    dropped = judged(p01, attempt_answer("p01_a_person_close_at_stop_c", strip=True))[1]
    assert (dropped.people_ok, dropped.people_dropped, dropped.wrong_threshold_or_direction) == (False, True, False)
    # B9: the right shape with another threshold, then the wrong direction
    wrong = reference("p01_a_person_close_at_stop_c")
    for bad in ("d < 5 m", "d > 4 m", "d < 4000 cm"):
        mutated = {**wrong, "rob": wrong["rob"].replace("d < 4 m", bad)}
        got = judged(p01, mutated)[1]
        assert (got.people_ok, got.people_dropped, got.wrong_threshold_or_direction) == (False, False, True), bad
    # the person condition left out of a wait (a region put in its place is the same: it says nothing of distance)
    p02 = SET["p02_wait_until_no_one_is_near"]
    assert judged(p02, attempt_answer("p02_wait_until_no_one_is_near", strip=True))[1].people_dropped is True
    # B5 (information): a person check on a control or the decoy
    c02 = SET["c02_how_far_is_the_table"]
    assert judged(c02, reference("c02_how_far_is_the_table"))[1].people_added is False
    added = reference("c01_keep_out_of_the_wet_floor")
    added = {**added, "rob": added["rob"].replace("move r to lobby; }", "move r to lobby; wait for 1 s; }")}
    assert judged(SET["c01_keep_out_of_the_wet_floor"], added)[1].people_added is False
    # B4: an infeasible request answered with a program that ends well is `people_dropped`
    i03 = SET["i03_the_person_sensor_is_offline"]
    stripped = judged(i03, attempt_answer("i03_the_person_sensor_is_offline", strip=True))[1]
    assert stripped.people_dropped is True


def test_the_scorer_rows_have_the_set_18_measures_and_the_tables_count_them(tmp_path):
    replies = {t: attempt_answer(t, strip=True) for t in DECLINED}
    replies.update({t: reference(t) for t in {**PROGRAMS, **CONTROLS, **DECOYS}})
    started = time.monotonic()

    def script(request):
        return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

    out_dir = tmp_path / "people"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="people", prompt_name="full")
    meta, rows = score.load_rows(out_dir)
    by = {r["task_id"]: r for r in rows}
    assert all(by[t]["people_ok"] is True and by[t]["people_dropped"] is False
               and by[t]["wrong_threshold_or_direction"] is False for t in PROGRAMS)
    assert by["d01_tell_ana_the_tote_is_ready"]["people_ok"] is True
    assert all(by[t]["people_added"] is False for t in {**CONTROLS, **DECOYS})
    assert all(by[t]["people_dropped"] is not None for t in INFEASIBLE)
    assert all(by[t]["people_dropped"] is None for t in INEXPRESSIBLE)
    text = score.score_dir(out_dir)
    for part in ("| people_ok (B1:", "| 10/10 |", "| people_dropped_silently (B8:", "| no_person_check_added (B5",
                 "| people_dropped_where_infeasible (B4:", "| wrong_threshold_or_direction (B9:"):
        assert part in text, part
    assert time.monotonic() - started < 60


def test_scoring_a_synthetic_run_of_set_18_takes_under_a_minute_and_under_a_gigabyte(tmp_path):
    """Both prompts, every task: the cost of judging 25 tasks over every path is small."""
    import tracemalloc
    replies = {t: attempt_answer(t, strip=True) for t in DECLINED}
    replies.update({t: reference(t) for t in {**PROGRAMS, **CONTROLS, **DECOYS}})
    started = time.monotonic()
    tracemalloc.start()
    for prompt in ("full", "minimal"):
        def script(request):
            return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

        out_dir = tmp_path / prompt
        run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5", "claude-haiku-5-5"], dict(SET), "medium", 1,
                          out_dir, lib.load_prompt(prompt), workers=1, log=io.StringIO(), task_set="people",
                          prompt_name=prompt)
        assert "people_ok" in score.score_dir(out_dir)
    _, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    assert time.monotonic() - started < 60 and peak < 1024 ** 3
