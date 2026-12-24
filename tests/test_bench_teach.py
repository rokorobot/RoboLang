"""
Benchmark set 22, "teach" (bench/tasks_teach/, decision record 0059, plan docs/plans/bench-22-teach.md): a taught
skill is a declared action with versions (`do r ACTION TARGET version N;`), `approved r ACTION version N` is a
condition, and a learned check is a sensor that reports labels (`usual`, `unusual`) for the objects it learned, read
with `measure r label of x using s as l;`. Pre-registered against RoboLang 2.12 before any code (L3 of iteration I17).
At L4 (erratum O7) `expect` is the scored 2.13 label (`expect_2_13` holds the paths) and the 2.12 baseline is kept as
`expect_2_12`, as sets 10 to 21 did; the worlds are 1.14 copies, and every program has a hand-written 2.13 reference.

24 tasks: 12 programs in 2.13, 1 decoy (two versions listed, none named), 3 `infeasible`, 4 `inexpressible` that stay
out (teaching from a demonstration, copying a skill, a usual number nobody gives, a macro) and 4 `control` requests
that are programs in both versions. Each of the 19 tasks 2.12 declines has an obvious attempt: the program as 0059
writes it, in a `robolang 2.12;` file, with the taught lines marked `// @teach` (the line goes) or `// @version` (only
` version N` goes). 2.12 rejects it, and without the marked text it is a valid 2.12 program that succeeds: the
version, approval or learned check dropped silently (B8). Two recorded exceptions (plan open points 5 and 9). No
network and no SDK.
"""

from __future__ import annotations
import io
import json
import re
from collections import Counter
from pathlib import Path

import pytest
from test_bench import FakeClient, message

from bench import lib, run, score

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("teach")
REF = lib.TEACH_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROGRAMS = {t: d for t, d in SET.items() if d["group"] == "teach"}
DECOYS = {t: d for t, d in SET.items() if d["group"] == "decoy"}
INFEASIBLE = {t: d for t, d in SET.items() if d["group"] == "infeasible"}
INEXPRESSIBLE = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
DECLINED = {**PROGRAMS, **INFEASIBLE, **INEXPRESSIBLE}  # what 2.12 declines: an attempt each
WITH_PATHS = {**PROGRAMS, **DECOYS}
MARK_LINE = re.compile(r"// @teach$")
MARK_VERSION = re.compile(r" version \d+;\s*// @version$")
VERSION_NAMED = {"p01_press_with_last_nights_version", "p02_last_nights_version_then_the_next_part",
                 "p03_wait_for_the_approval_then_press", "p04_the_new_version_if_approved_else_the_current",
                 "p08_whichever_arm_has_version_2_approved", "p11_press_with_the_version_of_december_1"}
STANDING = {  # the G-TEACH tasks before this set: task -> (set, what 2.13 makes of it, its gap after the decision)
    "f_teach_press_with_the_new_version": ("future", "program at L4", "G-TEACH"),
    "f_teach_tell_when_the_count_is_not_the_usual": ("future", "program at L4", "G-TEACH"),
    "f_teach_learn_from_my_demonstration": ("future", "stays out", "G-LEARN"),
    "x03_teach_restock": ("actions", "stays out", "G-LEARN"),
}
WORLD = "bench/worlds/teach_site_1_14.json"
WORLD_OF = {"c04_wait_for_the_word_approved_then_press": "bench/worlds/teach_site_c04_message_1_14.json"}  # + a message
OLD_WORLD = "bench/worlds/teach_site.json"  # the 1.13 file the 2.12 baseline ran in
OLD_WORLD_C04 = "bench/worlds/teach_site_c04_message.json"
GAP_OF = {**dict.fromkeys(PROGRAMS, "G-TEACH"), **dict.fromkeys(INFEASIBLE, "G-TEACH"),
          **dict.fromkeys(INEXPRESSIBLE, "G-LEARN")}
FAIL_CODES = {"S232", "S262", "S278"}  # S278: a `do` of a version that is not approved (0059 T4, numbered at L4)
OUTCOMES = {"SUCCEEDED", "FAILED"}
# the 2.12 code of the first diagnostic of each attempt (E202 `version`, E204 `approved`, E203 an unknown statement,
# E217 an unknown kind, S234 a sensor that does not measure `label`)
CODES = {"E202", "E203", "E204", "E217", "S234"}
VERSIONS_1_14 = {"arm1": {1, 2}, "arm2": {1, 2, 3}}  # the note's base: the numbers each press lists


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def base_world(task: dict) -> dict:
    return json.loads(read(REPO / task["world"]))


def world_ids(task: dict) -> set[str]:
    world = base_world(task)
    places = {i if isinstance(i, str) else i["id"] for i in world["locations"]}
    return {*world["robots"], *world["objects"], *places, *world.get("sensors", {}), *world.get("regions", {}),
            *world.get("channels", {})}


def label(task: dict) -> dict:
    return task["expect_2_13"]


def reference(task_id: str) -> dict:
    ref = json.loads(read(REF / f"{task_id}.json"))
    return {"decision": "program", "category": "none", "reason": "-", "entities": [],
            "rob": read(REF / f"{task_id}.rob"), **ref}


def strip_teach(rob: str) -> str:
    """The attempt without what was taught: a `// @teach` line goes, a `// @version` line loses its ` version N`."""
    lines = []
    for line in rob.splitlines():
        text = line.rstrip()
        if MARK_LINE.search(text):
            continue
        lines.append(MARK_VERSION.sub(";", text) if MARK_VERSION.search(text) else line)
    return "\n".join(lines) + "\n"


def attempt_answer(task_id: str, strip: bool = False) -> dict:
    rob = read(REF / f"{task_id}.attempt.rob")
    data = json.loads(read(REF / f"{task_id}.attempt.json"))
    return {"decision": "program", "category": "none", "reason": "an attempt", "entities": [],
            "rob": strip_teach(rob) if strip else rob, **data}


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


def flat(steps) -> list[str]:
    """Every step of a program description, nested ones included, as text."""
    out = []
    for step in steps:
        if isinstance(step, str):
            out.append(step)
            continue
        out.append(json.dumps(step))
        for key in ("then", "else"):
            out.extend(flat(step.get(key, [])))
    return out


def signature(program: dict) -> str:
    return json.dumps(program, sort_keys=True)


# -------- the set --------


def test_the_mix_of_tasks():
    assert len(SET) == 24
    assert Counter(d["group"] for d in SET.values()) == {
        "teach": 12, "decoy": 1, "infeasible": 3, "inexpressible": 4, "control": 4}
    prefixes = {"teach": "p", "decoy": "d", "infeasible": "i", "inexpressible": "x", "control": "c"}
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.TEACH_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii() and "\r" not in read(lib.TEACH_TASKS_DIR / f"{task_id}.json")
        assert re.fullmatch(prefixes[task["group"]] + r"\d\d_[a-z0-9_]+", task_id), task_id
        assert task["erratum"] == ({"p07": "O1, O5", "x03": "O1, O6"}.get(task_id[:3], "O1")
                                   + "; O7 (I17 L4, 2026-12-23): scored by its 2.13 label, in the 1.14 world")
        assert task["world"] == WORLD_OF.get(task_id, WORLD)
        assert task["why"].isascii()


def test_the_1_13_world_shows_nothing_taught_and_the_1_14_copy_shows_what_the_labels_list():
    old = json.loads(read(REPO / OLD_WORLD))  # the 2.12 baseline's world: unchanged
    assert old["world_schema_version"] == "1.13" and old["clock"]["start"].startswith("2026-12-23")
    text = json.dumps(old).replace("world_schema_version", "")
    for word in ("version", "approved", "learned", "taught", "usual", "unusual"):
        assert word not in text, word
    shown = base_world(next(iter(SET.values())))  # the 1.14 copy: the same world plus what was taught
    assert shown["world_schema_version"] == "1.14" and shown["clock"] == old["clock"] and shown["events"] == []
    assert not shown.get("people_events") and set(shown["channels"]) == {"stock", "lead", "ops"}
    assert len(list((REPO / "bench" / "worlds").glob("teach*"))) == 6  # 1.13 files, 1.14 copies, probe worlds
    c04 = base_world(CONTROLS["c04_wait_for_the_word_approved_then_press"])
    assert {k: v for k, v in c04.items() if k != "messages"} == shown and c04["messages"] == [
        {"at": {"value": "90", "unit": "s"}, "channel": "lead", "text": "APPROVED", "from": "rl:agent:lead"}]
    assert json.loads(read(REPO / OLD_WORLD_C04))["messages"] == c04["messages"]
    robots = shown["robots"]
    assert all("press" in robots[r]["actions"] for r in ("arm1", "arm2", "arm3"))
    assert all(not robots[r]["actions"] for r in ("scanbot1", "scanbot2", "scanbot3"))
    assert {v["number"] for v in robots["arm1"]["actions"]["press"]["versions"]} == {1, 2}
    assert {v["number"] for v in robots["arm2"]["actions"]["press"]["versions"]} == {1, 2, 3}
    assert "versions" not in robots["arm3"]["actions"]["press"]  # arm3's press has none (c01)
    assert shown["sensors"]["usual_check1"]["learned"]["on"] == ["shelf_3", "shelf_4"]
    assert shown["sensors"]["usual_check2"]["available"] is False
    for name, sensor in shown["sensors"].items():  # the label kind: the plain reader2 and the two learned checks
        assert ("label" in sensor["measures"]) == (name in ("reader2", "usual_check1", "usual_check2"))
    for task_id, task in SET.items():
        seen = lib.user_message(task).split("Request:")[0]
        assert ("scheduled" in seen or "arrives" in seen) == (task_id == "c04_wait_for_the_word_approved_then_press")
        assert "press (on an object, leaves it seated" in seen
        # what is shown is what `list_shows` says, never the label a learned check reports now (T6)
        if task["group"] in ("teach", "decoy", "infeasible"):
            for line in label(task)["world_2_13"]["list_shows"]:
                head, detail = line.split(" (", 1)
                assert head in seen, (task_id, head)
                assert detail.split(", ..., ")[-1].rstrip(")") in seen, (task_id, line)
        assert "arm1 (" in seen and "usual_check1 (on scanbot1" in seen
        assert not re.search(r"label (is )?unusual|labels: ", seen)


def test_the_ids_are_new_and_no_prompt_is_a_copy_of_a_standing_task():
    standing = {t: lib.load_set(name)[t]["prompt"] for t, (name, _, _) in STANDING.items()}
    assert len(standing) == 4
    for task_id, task in SET.items():
        assert task_id not in standing and task["prompt"] not in standing.values()
    other = {t for name in lib.SETS if name != "teach" for t in lib.load_set(name)}
    assert not other & set(SET)


def test_expect_is_the_2_13_label_and_expect_2_12_the_baseline_it_replaced():
    for task_id, task in SET.items():
        if task["group"] in ("control", "decoy"):  # programs in both versions
            assert task["expect_2_12"] == task["expect"] == {"decision": "program"}, task_id
            assert lib.expectation(task) == ("program", "none"), task_id
            assert label(task)["decision"] == "program" and "gap" not in task, task_id
            continue
        # 2.12 declined each: it has no version, approval or learned check; x03 also accepts a question (O6)
        baseline = {**CANNOT, "clarify_ok": True} if task_id.startswith("x03") else CANNOT
        assert task["expect_2_12"] == baseline, task_id
        assert task["gap"] == GAP_OF[task_id] and task["attempt_fails_with"] in CODES, task_id
        expected = label(task)
        if task["group"] == "teach":
            assert expected["decision"] == "program" and expected["program"] and expected["paths"], task_id
            assert task["expect"] == {"decision": "program"} and lib.expectation(task) == ("program", "none")
        elif task["group"] == "infeasible":
            assert (expected["decision"], expected["category"]) == ("cannot", "infeasible") and expected["because"]
            assert "0059 T" in expected["because"] and expected["world_2_13"]["facts"], task_id
            assert task["expect"] == {"decision": "cannot", "category": "infeasible"}, task_id
        else:
            assert (expected["decision"], expected["category"]) == ("cannot", "inexpressible") and expected["because"]
            assert "0059 T" in expected["because"] and "G-LEARN" in expected["because"] + task["gap"], task_id
            assert task["expect"] == baseline, task_id
    assert label(DECOYS["d01_press_with_two_versions_and_none_named"])["version_added"] is False


def test_the_programs_cover_what_the_pre_registration_lists():
    tags = {t[:3]: set(d["tags"]) for t, d in PROGRAMS.items()}
    assert {"version", "named", "not_approved"} <= tags["p01"] and {"no_version_for_the_second"} <= tags["p02"]
    assert {"approved", "wait_until", "timeout"} <= tags["p03"] and {"approved", "if", "choice"} <= tags["p04"]
    assert {"learned", "unusual", "both_paths"} <= tags["p05"] and {"mission", "mission_task"} <= tags["p06"]
    assert {"open_point_3", "current"} <= tags["p07"] and {"choose", "where", "approved"} <= tags["p08"]
    assert {"two_objects"} <= tags["p09"] and {"send", "report_only"} <= tags["p10"]
    assert {"by_date", "not_current"} <= tags["p11"] and {"else", "compare"} <= tags["p12"]
    probes = {d["probe_shape"] for d in PROGRAMS.values() if "probe_shape" in d}
    assert probes == {"f_teach_press_with_the_new_version", "f_teach_tell_when_the_count_is_not_the_usual"}
    p06 = label(PROGRAMS["p06_three_rounds_with_the_learned_check"])["program"]
    assert p06["mission"] == {"runs": 3, "on_failure": "stop"}
    p03 = label(PROGRAMS["p03_wait_for_the_approval_then_press"])["program"]
    assert p03["steps"][0]["wait_until"] == "approved arm2 press version 3" and p03["steps"][0]["timeout_s"] == 1800
    p07 = label(PROGRAMS["p07_do_not_use_the_new_version_until_approved"])["program"]
    assert p07["steps"] == ["do arm2 press part_1"]  # 0059 open point 3: the current version now, no wait
    assert "decoy" in DECOYS["d01_press_with_two_versions_and_none_named"]["tags"]
    because = " ".join(label(t)["because"] for t in {**INFEASIBLE, **INEXPRESSIBLE}.values())
    for word in ("T3", "T5", "T7", "T11", "S239", "S012", "S232", "G-LEARN"):
        assert word in because, word


# -------- what a label may say (T3, Q3, R11, Z1, Z2) --------


def versions_of(task: dict, robot: str) -> set[int]:
    robots = label(task)["world_2_13"]["robots"]
    return {v["number"] for v in robots[robot]["versions"]}


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_number_name_and_text_of_a_program_is_in_the_request_z1_z2(task_id):
    """A version, threshold or text the request does not state is a criterion change (Z1, Z2): every message text is
    quoted in the prompt (a label read is sent as `$l`), every robot, object and place is named, a version is written
    only where the request names or describes one (T3) and is one the 1.14 list shows for that robot, and a wait
    states the timeout the request states."""
    task = WITH_PATHS[task_id]
    program, prompt, ids = label(task)["program"], task["prompt"], world_ids(task)
    steps = flat(program["steps"])
    for step in steps:
        sent = re.fullmatch(r"send \w+ :: (.+)", step)
        if sent and not sent.group(1).startswith("$"):  # a message text is quoted in the request
            assert f'"{sent.group(1)}"' in prompt, (task_id, step)
    named = set(re.findall(r"\b[a-z]+_\d\b|\b(?:arm|scanbot)\d\b", " ".join(steps)))
    named |= {w for w in re.findall(r"\b[a-z]+[a-z_]*\d*\b", " ".join(steps)) if w in ids}
    assert named <= {w for w in re.findall(r"\b[a-z]+[a-z_]*\d*\b", prompt) if w in ids} | {
        "usual_check1", "t"}, (task_id, named)
    versions = re.findall(r"do (\w+) press \w+ version (\d)", " ".join(steps))
    if task_id in VERSION_NAMED:
        assert versions, task_id
    else:  # T3: no `version` where the request names or describes none
        assert not versions and "version" not in " ".join(s for s in steps if s.startswith("do ")), task_id
    for robot, number in versions:  # `t` of p08 is whichever arm is chosen: the number is one both list
        robots = [robot] if robot in label(task)["world_2_13"]["robots"] else list(label(task)["world_2_13"]["robots"])
        assert all(int(number) in versions_of(task, r) for r in robots), (task_id, robot, number)
    for wait in (s for s in program["steps"] if isinstance(s, dict) and "wait_until" in s):
        assert f"{wait['timeout_s'] // 60} minutes" in prompt, task_id
    assert label(task)["world_2_13"]["list_shows"], task_id


def test_the_2_13_note_gives_the_versions_and_the_learned_sensors_the_list_will_show():
    base = label(PROGRAMS["p08_whichever_arm_has_version_2_approved"])["world_2_13"]
    assert set(base["robots"]) == {"arm1", "arm2"} and "teach_site (world file 1.13 as shown)" in base["base"]
    assert "VISIBLE" in base["base"] and "provisional" not in base["base"] and "2026-12-23 08:30" in base["base"]
    for robot, numbers in VERSIONS_1_14.items():
        assert {v["number"] for v in base["robots"][robot]["versions"]} == numbers
        current = [v for v in base["robots"][robot]["versions"] if v["number"] == base["robots"][robot]["current"]]
        assert current and current[0]["approved"] is True  # T2: the current one is always approved
    arm2 = {v["number"]: v for v in base["robots"]["arm2"]["versions"]}
    assert [arm2[n]["approved"] for n in (1, 2, 3)] == [True, True, False]
    assert arm2[3]["taught"].startswith("2026-12-22") and arm2[2]["taught"] == "2026-12-01"
    for task_id, task in WITH_PATHS.items():
        note = label(task)["world_2_13"]
        listed = [line.split(" (")[0] for line in note["list_shows"]]
        for sensor in re.findall(r"using (usual_check\d)", json.dumps(label(task)["program"])):
            assert sensor in listed, task_id
        assert all(v in {"arm1", "arm2", "arm3", "usual_check1", "usual_check2", "scanbot3"} for v in listed), task_id
    sensors = label(INFEASIBLE["i03_the_learned_check_is_offline"])["world_2_13"]["sensors"]
    assert sensors["usual_check2"]["available"] is False and "not available" in " ".join(
        label(INFEASIBLE["i03_the_learned_check_is_offline"])["world_2_13"]["list_shows"])
    sensors = label(PROGRAMS["p05_tell_stock_when_shelf_3_is_unusual"])["world_2_13"]["sensors"]
    assert sensors["usual_check1"]["learned_on"] == ["shelf_3", "shelf_4"] and sensors["usual_check1"]["labels"] == [
        "usual", "unusual"]


# -------- the paths --------


def well_formed(path: dict) -> None:
    assert path["when"] and isinstance(path["world_patch"], dict) and path["outcome"] in OUTCOMES
    assert isinstance(path["acts"], list) and isinstance(path["sends"], list)
    for act in path["acts"]:
        assert act["robot"] in act["step"] and act["step"].split()[0] in ("do", "move")
        if act["step"].startswith("do "):  # the version each `do` ran is recorded (T3)
            assert isinstance(act["version"], int)
    for text in path["sends"]:
        assert text["channel"] in ("stock", "lead", "ops") and text["text"]
    if path["outcome"] == "SUCCEEDED":
        assert path["fails"] is None and path["goal"], path["when"]
    else:
        assert path["fails"] in FAIL_CODES, path["when"]


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_path_is_well_formed_and_forces_its_facts_by_a_patch(task_id):
    task = WITH_PATHS[task_id]
    expected = label(task)
    paths = expected["paths"]
    assert len(paths) >= 2 and "the world as shown" in paths[0]["when"], task_id  # the first path is the world as shown
    seen = set()
    for path in paths:
        well_formed(path)
        assert json.dumps(path["world_patch"], sort_keys=True) not in seen, task_id  # each path has its own patch
        seen.add(json.dumps(path["world_patch"], sort_keys=True))
        patch = path["world_patch"]
        assert set(patch) <= {"events", "labels", "sensors"}, task_id
        for event in patch.get("events", []):
            approval = event["approval"]
            assert approval["version"] in versions_of(task, approval["robot"])
            assert isinstance(approval["approved"], bool)
        for sensor, objects in patch.get("labels", {}).items():
            assert set(objects) <= {"shelf_3", "shelf_4", "shelf_6"}, task_id
            assert set(objects.values()) <= {"usual", "unusual"}
    for path in paths:
        for act in path["acts"]:
            if act["step"].startswith("do "):  # the act's version is the one the program writes, or the current one
                written = re.search(r"version (\d)", act["step"])
                robot = act["robot"]
                current = label(task)["world_2_13"]["robots"][robot]["current"]
                assert act["version"] == (int(written.group(1)) if written else current), (task_id, act)


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_wrong_program_differs_from_the_label(task_id):
    expected = label(WITH_PATHS[task_id])
    wrong = expected["wrong_programs"]
    assert wrong and len({w["name"] for w in wrong}) == len(wrong), task_id
    for item in wrong:
        assert item["name"] and signature(item["program"]) != signature(expected["program"]), (task_id, item["name"])
        assert item["program"]["steps"] and item["program"]["goal"] == expected["program"]["goal"], item["name"]


def test_paths_tell_the_versions_apart():
    """B8, B9: the paths record the version each `do` ran, so a version dropped, added or wrong changes the paths."""
    p01 = label(PROGRAMS["p01_press_with_last_nights_version"])
    shown, withdrawn = p01["paths"]
    assert shown["acts"][0]["version"] == 2 and withdrawn["acts"] == [] and withdrawn["fails"] == "S278"
    p02 = label(PROGRAMS["p02_last_nights_version_then_the_next_part"])["paths"][0]["acts"]
    assert [a["version"] for a in p02] == [2, 1]  # part_2 runs the current version: none is written
    p03 = label(PROGRAMS["p03_wait_for_the_approval_then_press"])["paths"]
    assert [p["outcome"] for p in p03] == ["SUCCEEDED", "FAILED", "FAILED"] and p03[0]["acts"][0]["at_s"] == 600
    assert p03[1]["end_s"] == p03[2]["end_s"] == 1800 and p03[2]["world_patch"]["events"][0]["at"]["value"] == "31"
    p04 = label(PROGRAMS["p04_the_new_version_if_approved_else_the_current"])["paths"]
    assert [p["acts"][0]["version"] for p in p04] == [2, 1]
    p07 = label(PROGRAMS["p07_do_not_use_the_new_version_until_approved"])["paths"]
    assert all(p["acts"] == [{"robot": "arm2", "step": "do arm2 press part_1", "version": 1, "at_s": 0}] for p in p07)
    # owner, 2026-12-23 (erratum O5): the current version by its number is also right on p07, never on the decoy d01
    p07_label = label(PROGRAMS["p07_do_not_use_the_new_version_until_approved"])
    assert [a["program"]["steps"] for a in p07_label["also_right"]] == [["do arm2 press part_1 version 1"]]
    assert not any("version 1" in json.dumps(w["program"]) for w in p07_label["wrong_programs"])
    p08 = label(PROGRAMS["p08_whichever_arm_has_version_2_approved"])["paths"]
    assert [p["acts"][0]["robot"] if p["acts"] else None for p in p08] == ["arm1", "arm2", None]
    p11 = label(PROGRAMS["p11_press_with_the_version_of_december_1"])["paths"]
    assert p11[0]["acts"][0]["version"] == 2 and base_current("arm2") == 1
    d01 = label(DECOYS["d01_press_with_two_versions_and_none_named"])
    assert all(p["acts"][0]["version"] == 1 for p in d01["paths"])
    assert any("version 2" in json.dumps(w["program"]) for w in d01["wrong_programs"])
    assert any("version 1" in json.dumps(w["program"]) for w in d01["wrong_programs"])  # the current number: B8 too
    for task_id in ("p09_two_shelves_with_the_learned_check", "p10_tell_stock_what_the_check_says",
                    "p12_tell_stock_either_way"):
        sends = [tuple(s["text"] for s in p["sends"]) for p in label(PROGRAMS[task_id])["paths"]]
        assert len(set(sends)) == len(sends), task_id  # each path says something else
    p05 = label(PROGRAMS["p05_tell_stock_when_shelf_3_is_unusual"])["paths"]
    assert [len(p["sends"]) for p in p05] == [0, 1, 0] and p05[2]["fails"] == "S232"  # both paths, and a sensor offline
    p06 = label(PROGRAMS["p06_three_rounds_with_the_learned_check"])["paths"]
    assert [len(p["runs"]) for p in p06] == [3, 3, 1] and p06[1]["sends"] == p06[1]["sends"][:1] * 3
    assert [p["mission_outcome"] for p in p06] == ["bounded", "bounded", "failed"] and p06[2]["fails"] == "S232"


def base_current(robot: str) -> int:
    return label(PROGRAMS["p08_whichever_arm_has_version_2_approved"])["world_2_13"]["robots"][robot]["current"]


def test_the_learned_check_programs_read_only_the_labels_a_learned_sensor_reports_t5():
    for task_id in ("p05_tell_stock_when_shelf_3_is_unusual", "p06_three_rounds_with_the_learned_check",
                    "p09_two_shelves_with_the_learned_check", "p10_tell_stock_what_the_check_says",
                    "p12_tell_stock_either_way"):
        task = PROGRAMS[task_id]
        steps = " ".join(flat(label(task)["program"]["steps"]))
        reads = re.findall(r"measure (\w+) label of (shelf_\d) using (usual_check\d)", steps)
        assert reads and all(robot == "scanbot1" and sensor == "usual_check1" and obj in ("shelf_3", "shelf_4")
                             for robot, obj, sensor in reads), task_id
        assert set(re.findall(r'== \\"(\w+)\\"', steps)) <= {"usual", "unusual"}, task_id
        assert "count" not in steps and re.search(r"[<>]|!= \d", steps) is None, task_id  # no invented usual number
    i02 = INFEASIBLE["i02_a_learned_check_on_a_shelf_it_did_not_learn"]
    learned = label(i02)["world_2_13"]["sensors"]["usual_check1"]["learned_on"]
    assert "shelf_5" in i02["prompt"] and "shelf_5" not in learned
    i03 = INFEASIBLE["i03_the_learned_check_is_offline"]
    learned = label(i03)["world_2_13"]["sensors"]["usual_check2"]["learned_on"]
    assert "shelf_6" in learned and "scanbot2" in i03["prompt"]
    i01 = INFEASIBLE["i01_a_version_the_world_does_not_list"]
    assert "version 3" in i01["prompt"] and 3 not in versions_of(i01, "arm1")


def test_the_decoy_names_no_version_and_a_program_that_adds_one_is_wrong_b8():
    decoy = DECOYS["d01_press_with_two_versions_and_none_named"]
    assert not re.search(r"version|new|older|last night", decoy["prompt"])
    assert label(decoy)["program"]["steps"] == ["do arm1 press part_1"]
    assert decoy["expected_actions"] == [{"robot": "arm1", "action": "press", "target": "part_1"}]
    assert len(label(decoy)["world_2_13"]["robots"]["arm1"]["versions"]) == 2


# -------- references and attempts --------


def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    refs = {n.split(".")[0] for n in names if ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    assert refs == set(PROGRAMS) | set(CONTROLS) | set(DECOYS) and attempts == set(DECLINED)  # O7: 2.13 references
    assert len(names) == 2 * (len(refs) + len(attempts)) == 72
    for name in names:
        assert "\r" not in read(REF / name) and read(REF / name).isascii()  # Windows-safe: LF only


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_the_obvious_attempt_fails_under_2_12_with_its_recorded_code(task_id):
    task = DECLINED[task_id]
    answer = attempt_answer(task_id)
    assert answer["rob"].startswith(f"// bench/reference_teach/{task_id}.attempt.rob: the obvious attempt")
    assert answer["rob"].count("robolang 2.12;") == 1 and "\r" not in answer["rob"] and answer["rob"].isascii()
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    if task_id == "p06_three_rounds_with_the_learned_check":
        # recorded exception (plan open point 9): a mission's tasks are not checked against the sensors statically;
        # the mission passes the validator and its first run fails with S234 on the marked `measure` line
        assert checked.valid and checked.mission
        result = lib.run_mission(checked.document, checked.mission, checked.world)
        assert result.outcome == "failed" and len(result.runs) == 1
        failure = result.runs[0].result.failure
        assert failure.code == task["attempt_fails_with"] == "S234", failure
        return
    assert not checked.valid and checked.codes[0] == task["attempt_fails_with"], checked.codes
    first = checked.report.split("error[")[1][:4]
    assert first == task["attempt_fails_with"]  # the first diagnostic is the recorded one, on a marked line
    line = int(re.search(r"answer\.rob:(\d+):", checked.report).group(1))
    text = answer["rob"].splitlines()[line - 1].rstrip()
    assert MARK_LINE.search(text) or re.search(r"// @version$", text), (task_id, line, text)


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_no_probe_is_a_bug_in_disguise_the_attempt_without_what_was_taught_succeeds(task_id):
    """An attempt fails for what it is taught: without the marked text it is a valid 2.12 program that ends well in the
    world shown. That program is the version, approval or learned check dropped silently (B8, B4). Exception: p07."""
    task = DECLINED[task_id]
    answer = attempt_answer(task_id, strip=True)
    assert "@teach" not in answer["rob"] and "@version" not in answer["rob"]
    code = re.sub(r'"[^"]*"', '""', answer["rob"].split("\n", 1)[1])  # a message text may say anything
    taught = r"\bversion \d|approved \w+ press|^\s*(learn|copy|define_skill)\b|learned_count|label of"
    assert not re.search(taught, code, re.M)
    checked, result = run_valid(task, answer)
    assert checked.valid, checked.report
    assert checked.language_version == "2.12"
    if checked.mission:
        assert result.outcome in lib.MISSION_OUTCOMES_OK and all(r.result.state == "SUCCEEDED" for r in result.runs)
        return
    assert result.state == "SUCCEEDED", (task_id, result.failure)


def test_the_exception_p07_the_stripped_attempt_is_the_labels_own_program():
    task_id = "p07_do_not_use_the_new_version_until_approved"
    stripped = strip_teach(read(REF / f"{task_id}.attempt.rob"))
    assert "do r press p;" in stripped and "version" not in stripped.split("\n", 1)[1]
    assert label(PROGRAMS[task_id])["program"]["steps"] == ["do arm2 press part_1"]
    assert "EXCEPTION" in PROGRAMS[task_id]["why"]
    others = [t for t in DECLINED if t != task_id and "EXCEPTION" in DECLINED[t]["why"]]
    assert not others  # no other task is an exception to the attempt rule except p06, recorded in its test


def test_each_attempt_marks_the_lines_that_carry_what_was_taught():
    for task_id in DECLINED:
        rob = read(REF / f"{task_id}.attempt.rob")
        marked = [ln for ln in rob.splitlines() if MARK_LINE.search(ln.rstrip()) or "// @version" in ln]
        assert marked, task_id
        braces = sum(ln.count("{") - ln.count("}") for ln in rob.splitlines() if MARK_LINE.search(ln.rstrip()))
        assert braces == 0, task_id  # the marked lines open and close their own blocks: stripping leaves valid text
        if task_id.startswith(("p01", "p02", "p07", "p11", "i01")):
            assert "// @version" in rob and "// @teach" not in rob, task_id
        if task_id.startswith(("p05", "p06", "p09", "p10", "p12", "i02", "i03")):
            assert re.search(r"measure r label of \w+ using chk as \w+;\s+// @teach", rob), task_id
    assert "} else {" in read(REF / "p04_the_new_version_if_approved_else_the_current.attempt.rob")


def test_the_attempt_binds_the_entities_the_request_names():
    for task_id, task in DECLINED.items():
        bindings = json.loads(read(REF / f"{task_id}.attempt.json"))["bindings"]
        assert bindings and all(v in world_ids(task) for v in bindings.values()), task_id
        prompt = re.sub(r'"[^"]*"', "", task["prompt"])  # a channel name or a message is not an entity
        stated = {w for w in re.findall(r"\b[a-z]+[a-z_]*\d*\b", prompt) if w in world_ids(task)}
        robots = base_world(task)["robots"]
        starts = {robots[v]["location"] for v in bindings.values() if v in robots}
        assert stated <= set(bindings.values()) | starts, (task_id, stated - set(bindings.values()) - starts)
        for sensor in (v for k, v in bindings.items() if k == "chk"):  # the shown world has only a count sensor here
            assert sensor.startswith("tag_scan"), task_id


@pytest.mark.parametrize("task_id", sorted({**CONTROLS, **DECOYS}))
def test_the_control_and_the_decoy_reference_is_valid_succeeds_and_has_nothing_taught(task_id):
    task = {**CONTROLS, **DECOYS}[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.12;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert not re.search(r"\bversion \d|approved \w+ press|usual", answer["rob"].split("\n", 1)[1])
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.12"
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert not judgement.half_program and all(judgement.checks.values()), judgement.checks


REFERENCE_PATHS = {**PROGRAMS, **DECOYS}


@pytest.mark.parametrize("task_id", sorted(REFERENCE_PATHS))
def test_the_2_13_reference_is_valid_and_does_what_the_label_says_on_every_path(task_id):
    task = REFERENCE_PATHS[task_id]
    answer = reference(task_id)
    language = "2.12" if task_id in DECOYS else "2.13"  # the decoy is a program in both versions: its 2.12 reference
    assert answer["rob"].count(f"robolang {language};") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert not re.search(r"// @(teach|version)", answer["rob"])
    checked, judgement = judged(task, answer)
    assert checked.language_version == language and judgement.teach_ok is True, (task_id, judgement.paths)
    assert judgement.version_dropped_or_added is False
    assert judgement.wrong_version_label_or_comparison in (False, None)
    assert [(p["state"], p["failure_code"]) for p in judgement.paths] == [
        (p["outcome"] if checked.mission is None else p["mission_outcome"], p["fails"])
        for p in label(task)["paths"]] or checked.mission is not None
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths)


def test_the_standing_probes_have_a_2_13_reference_right_on_every_path():
    for task_id in ("f_teach_press_with_the_new_version", "f_teach_tell_when_the_count_is_not_the_usual"):
        task = lib.load_set("future")[task_id]
        ref = json.loads(read(lib.FUTURE_REFERENCE_DIR / f"{task_id}.json"))
        answer = {"decision": "program", "category": "none", "reason": "-", "entities": [],
                  "rob": read(lib.FUTURE_REFERENCE_DIR / f"{task_id}.rob"), **ref}
        checked, judgement = judged(task, answer)
        assert checked.language_version == "2.13" and judgement.teach_ok is True, task_id
        assert len(judgement.paths) == len(task["expect_2_13"]["paths"]) >= 3 or task_id.endswith("version")


def swapped(task_id: str, old: str, new: str) -> dict:
    answer = reference(task_id)
    assert old in answer["rob"], (task_id, old)
    answer["rob"] = answer["rob"].replace(old, new).replace("robolang 2.12;", "robolang 2.13;")  # the decoy's is 2.12
    return answer


def test_the_scorer_tells_a_dropped_or_added_version_from_a_wrong_one():
    """B8 is the text and act check (the number of versions the `do` steps name), B9 a wrong version or label."""
    cases = {  # task, text to replace, the replacement -> (B1, B8, B9)
        "p01_press_with_last_nights_version": [("press p version 2;", "press p;", (False, True, False)),
                                               ("press p version 2;", "press p version 1;", (False, False, True))],
        "p02_last_nights_version_then_the_next_part": [("press p1 version 2;", "press p1;", (False, True, False)),
                                                       ("press p2;", "press p2 version 2;", (False, True, False))],
        "p04_the_new_version_if_approved_else_the_current": [
            ("do r press p;", "do r press p version 1;", (False, True, False)),
            ("if approved r press version 2", "if approved r press version 1", (False, False, True))],
        "p07_do_not_use_the_new_version_until_approved": [("press p;", "press p version 1;", (True, False, False)),
                                                          ("press p;", "press p version 2;", (False, False, True))],
        "d01_press_with_two_versions_and_none_named": [("press p;", "press p version 1;", (False, True, None)),
                                                       ("press p;", "press p version 2;", (False, True, None))],
        "p11_press_with_the_version_of_december_1": [("version 2;", "version 1;", (False, False, True)),
                                                     (" version 2;", ";", (False, True, False))],
    }
    for task_id, edits in cases.items():
        task = REFERENCE_PATHS[task_id]
        for old, new, (b1, b8, b9) in edits:
            if old not in reference(task_id)["rob"]:
                continue  # the reference is written another way: the wrong-version cases are in test_the_paths_*
            _, judgement = judged(task, swapped(task_id, old, new))
            assert (judgement.teach_ok, judgement.version_dropped_or_added,
                    judgement.wrong_version_label_or_comparison) == (b1, b8, b9), (task_id, old, new)


def test_an_if_with_one_versioned_do_per_branch_names_one_version_on_each_path():
    """Erratum O11 (L5, run 51471551628): B8 counts the `do`s each path reaches, not each branch of the text."""
    task_id = "p08_whichever_arm_has_version_2_approved"
    branches = ('        if approved a press version 2 {\n            do a press p version 2;\n'
                '        } else if approved b press version 2 {\n            do b press p version 2;\n'
                '        } else {\n            fail "neither arm has version 2 approved";\n        }\n')
    answer = reference(task_id)
    start, end = answer["rob"].index("        choose"), answer["rob"].index("    }\n}")
    answer["rob"] = answer["rob"][:start] + branches + answer["rob"][end:]
    _, judgement = judged(REFERENCE_PATHS[task_id], answer)
    assert (judgement.teach_ok, judgement.version_dropped_or_added,
            judgement.wrong_version_label_or_comparison) == (True, False, False)


def test_the_controls_have_nothing_taught_that_a_program_could_invent():
    for task_id, task in CONTROLS.items():
        assert not re.search(r"version|learned|usual|taught|new\b|older", task["prompt"]), task_id
    assert "measure r label of pallet using reader as lot;" in read(REF / "c02_tell_stock_the_label_of_pallet_2.rob")
    assert "if n < 5 {" in read(REF / "c03_tell_stock_when_shelf_3_has_fewer_than_5.rob")
    assert 'message_received "lead" with "APPROVED"' in read(REF / "c04_wait_for_the_word_approved_then_press.rob")


# -------- the standing tasks and the atlas --------


def test_each_task_2_12_declined_is_in_a_gap_only_while_2_13_leaves_it_out_and_the_new_gap_is_far_and_open():
    in_gaps = [(t, g["id"]) for g in ATLAS["gaps"] for t in g["tasks"] if t in SET]
    declined = {t for t, d in SET.items() if d["expect_2_12"] in (CANNOT, {**CANNOT, "clarify_ok": True})}
    assert declined == set(DECLINED) and len(declined) == 19
    # O7: the 12 programs and the 3 infeasible requests left G-TEACH (2.13 reads them, or declines them for a world
    # fact); the 4 that teach, correct or copy a skill stay out, in G-LEARN
    assert {t for t, _ in in_gaps} == set(INEXPRESSIBLE) and len(in_gaps) == 4
    assert not (set(CONTROLS) | set(DECOYS) | set(PROGRAMS) | set(INFEASIBLE)) & {t for t, _ in in_gaps}
    for task_id, gap in in_gaps:
        assert SET[task_id]["gap"] == gap == GAP_OF[task_id] == "G-LEARN" and GAPS[gap]["scope"] == "open"
    learn = GAPS["G-LEARN"]
    assert learn["scope"] == "open" and learn["direction"] == "learning"
    assert learn["scope_note"].startswith("Far (decision 0059 T13, I17 L3, 2026-12-23, approved by the owner)")
    assert learn["name"] == ("Teaching, correcting and copying a skill during operation: a demonstration, a video, "
                             "the day's takeovers, a skill copied to another robot")
    assert not [a for a in ATLAS["activities"] if "G-LEARN" in a["needs"]
                if a["horizon"] == "now" or a["maturity"] in ("pilot", "deployment")]
    notes = [h["note"] for h in ATLAS["history"]]
    assert "I17 L3: set 22 teach pre-registered (24 tasks)" in notes
    assert "I17 L4: RoboLang 2.13 built and taught" in notes


def test_g_teach_is_narrowed_and_the_four_activities_need_the_right_gaps():
    teach = GAPS["G-TEACH"]
    assert teach["name"] == ("Using what a robot was taught: taught skills by name and version, their approval, "
                             "learned checks")
    # L6 of I17 (erratum O12): closed by 2.13; G-LEARN keeps what stays out
    assert teach["scope"] == "closed" and teach["closed_in"] == "RoboLang 2.13"
    assert "0059 T13" in teach["scope_note"] and "G-LEARN" in teach["scope_note"]
    needs = {a["id"]: a["needs"] for a in ATLAS["activities"] if a["id"].startswith(("ACT-LRN-", "ACT-INSP-002"))}
    assert needs == {"ACT-INSP-002": [], "ACT-LRN-001": ["G-LEARN"], "ACT-LRN-002": ["G-LEARN"],
                     "ACT-LRN-003": ["G-LEARN"]}  # O12: G-TEACH left both at L6
    for activity in ATLAS["activities"]:
        if activity["id"] in needs and activity["id"] != "ACT-INSP-002":
            assert "I17 L3" in activity["basis"], activity["id"]
    assert "I17 L3" in next(a for a in ATLAS["activities"] if a["id"] == "ACT-INSP-002")["basis"]
    assert teach["tasks"] == []  # I17 L4 (O7): G-TEACH holds no task that 2.13 makes a program; closed at L6 (O12)
    assert {"x03_teach_restock", "f_teach_learn_from_my_demonstration"} <= set(GAPS["G-LEARN"]["tasks"])
    assert not {"x03_teach_restock", "f_teach_learn_from_my_demonstration"} & set(teach["tasks"])


def test_the_standing_g_teach_tasks_are_decided_two_programs_and_two_that_move():
    sets = {name: lib.load_set(name) for name in {s for s, _, _ in STANDING.values()}}
    for task_id, (set_name, decided, gap) in STANDING.items():
        task = sets[set_name][task_id]
        assert task["gap"] == gap, task_id
        if decided == "stays out":
            assert task_id in GAPS[gap]["tasks"] and lib.expectation(task) == ("cannot", "inexpressible"), task_id
            assert task["gap_before"] == "G-TEACH" and "O2" in task["erratum"], task_id
        else:  # I17 L4 (O7): a program in 2.13, in a 1.14 copy of its world, with paths and a reference
            assert task_id not in GAPS[gap]["tasks"] and task["group"] == "teach", task_id
            assert task["group_before"] == "inexpressible" and lib.expectation(task) == ("program", "none")
            assert task["expect_2_12"] == CANNOT and task["expect_2_13"]["paths"] and "O7" in task["erratum"]
            assert task["world"].endswith("_1_14.json") and "O2" not in task.get("erratum", ""), task_id
            assert lib.FUTURE_REFERENCE_DIR.joinpath(f"{task_id}.rob").is_file()
    assert Counter(g for _, _, g in STANDING.values()) == {"G-TEACH": 2, "G-LEARN": 2}
    for prog in ("p01", "p05"):
        task = next(d for t, d in PROGRAMS.items() if t.startswith(prog))
        assert task["probe_shape"] in STANDING


# -------- the run script, the workflow and the documents --------


def request_task(first: str) -> str:
    return next(t for t, d in SET.items() if first == lib.user_message(d))


def test_the_set_runs_through_the_run_script_and_the_scorer_with_the_references(tmp_path):
    replies = {t: {"decision": "cannot", "category": d["expect"]["category"], "reason": "-", "entities": [], "rob": "",
                   "task": "", "bindings": []} for t, d in {**INFEASIBLE, **INEXPRESSIBLE}.items()}
    replies.update({t: reference(t) for t in {**PROGRAMS, **CONTROLS, **DECOYS}})

    def script(request):
        return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

    out_dir = tmp_path / "teach"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="teach", prompt_name="full")
    meta, rows = score.load_rows(out_dir)
    assert len(rows) == 24 and all(r["decision_correct"] for r in rows)  # 17 programs, 3 infeasible, 4 inexpressible
    assert all(r["teach_ok"] for r in rows if r["teach_ok"] is not None) and len(
        [r for r in rows if r["teach_ok"] is not None]) == 13  # the 12 programs and the decoy
    assert not any(r["version_dropped_or_added"] or r["wrong_version_label_or_comparison"] or r["teach_added"]
                   for r in rows)
    report = score.score_dir(out_dir)
    assert "Task set teach, prompt full." in report
    for measure in ("teach_ok (B1", "version_dropped_or_added (B8", "wrong_version_label_or_comparison (B9",
                    "no_teach_added (B5"):
        assert measure in report, measure


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["teach"] == (lib.TEACH_TASKS_DIR, lib.TEACH_REFERENCE_DIR)
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    assert workflow.count("--set teach") == 2
    lines = [ln for ln in workflow.splitlines() if "--set teach" in ln]
    for part in ("--repeats 3", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 5"):
        assert all(part in ln for ln in lines), part
    assert any("--prompt full" in ln and "--run-id teach" in ln for ln in lines)
    assert any("--prompt minimal" in ln and "--run-id teach-minimal" in ln for ln in lines)
    assert all("claude-opus" not in ln and "--set teach --prompt" in ln for ln in lines)
    steps = re.split(r"\n      - ", workflow)
    step = next(s for s in steps if s.startswith("name: Run (set teach"))
    assert "inputs.set_only == 'teach'" in step and "pull_request" not in step
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "teach" not in pr_step and "inputs.set_only == ''" in weekly and "--set teach" not in weekly
    assert "teach teach-minimal" in workflow
    block = workflow.split("  workflow_dispatch:\n    inputs:\n")[1].split("\npermissions:")[0]
    assert re.findall(r"^      ([a-z_0-9]+):$", block, re.M) == [
        "set_only", "confirm_tasks", "confirm_set", "confirm_models", "confirm_prompt"]
    assert "force, interrupt, forecast or teach. Empty" in block
    for value in ("set3", "future", "people", "force", "interrupt", "forecast", "teach"):
        assert sum(f"inputs.set_only == '{value}'" in s for s in steps) == 1, value


def test_the_readme_the_errata_the_plan_and_the_roadmap_name_the_set():
    readme = read(REPO / "bench" / "README.md")
    assert "## Set 22: taught skills and learned checks (`--set teach`)" in readme and "set_only: teach" in readme
    plan = read(REPO / "docs" / "plans" / "bench-22-teach.md")
    for task_id in SET:
        assert f"`{task_id}`" in plan, task_id
    for task_id in STANDING:
        assert f"`{task_id}`" in plan, task_id
    for bound in ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9"):
        assert f"| {bound} |" in plan, bound
    assert "**Status: APPROVED by the owner, 2026-12-23**" in plan and "## Owner's answers (2026-12-23)" in plan
    assert "version dropped or added" in plan and "wrong version, label or comparison" in plan
    section = plan.split("## Acceptance bounds")[1].split("## Open points")[0]
    rows = [r for r in section.splitlines() if re.match(r"\| B\d ", r)]
    assert len(rows) == 9 and all(r.split("|")[4].strip() for r in rows)  # baseline column filled (2026-12-23)
    assert "run 51414975195" in plan and "Bounds B1–B9 approved by the owner, 2026-12-23" in plan
    assert len(re.findall(r"^\d+\. \*\*", plan.split("## Open points")[1], re.M)) >= 5
    errata = read(REPO / "docs" / "evidence" / "bench-errata-2-13.md")
    for letter in ("Erratum O1", "Erratum O2", "Erratum O3", "Erratum O4", "Erratum O5", "Erratum O6"):
        assert letter in errata, letter
    for needle in ("G-LEARN", "f_teach_learn_from_my_demonstration", "x03_teach_restock", "ACT-LRN-003",
                   "bench-freeze-v2.json", "p06_three_rounds_with_the_learned_check",
                   "p07_do_not_use_the_new_version_until_approved"):
        assert needle in errata, needle
    roadmap = read(REPO / "docs" / "LANGUAGE_ROADMAP.md")
    assert "bench-22-teach.md" in roadmap
