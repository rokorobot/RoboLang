"""
Benchmark set 19, "force" (bench/tasks_force/, decision record 0056, plan docs/plans/bench-19-force.md): force limits,
`@safety max_contact_force F;`, `grasp r o with at most F;` and `do r ACTION o with at most F;`, pre-registered against
RoboLang 2.9 before any code (L3 of iteration I14). The labels for 2.10 are `expect_2_10`; at L4 (erratum H1) `expect`
is the scored 2.10 decision and `expect_2_9` the label of the baseline (2.9).

24 tasks: 9 programs in 2.10, 1 decoy (a weight in kilograms is a mass, not a force), 5 `infeasible`, 5 `inexpressible`
that stay out (force readings and profiles, a person's body part, squeeze until it gives, slip detection) and 4
`control` requests that are programs in both versions. Each of the 19 tasks 2.9 declines has an obvious attempt: the
program as 0056 writes it, in a `robolang 2.9;` file, with the lines of the force limit marked `// @force`. 2.9 declines
it at its first new word (`E202`, `E203`, `E204`, `E207`, `E217`); without the marked lines it is a valid 2.9 program
that succeeds: the force dropped silently (B8). The one exception is `i04` (a robot with no gripper: the text without
its limit is valid but fails the world check, `S211`). L4 (erratum H1) writes the 2.10 references, which are right on
every path in the real simulator, and the scorer's measures. No network and no SDK.

tests/force_model.py is a small, independent reading of 0056 F1 to F7 over every path. It is for the labels only. It is
not the 2.10 simulator: the two agree on every path of the set (the tests below check the labels against the model, and
the references against the labels in the real simulator).
"""

from __future__ import annotations
import io
import json
import re
import time
from collections import Counter
from decimal import Decimal
from pathlib import Path

import pytest
from force_model import (ModelError, build_world, drop_force, flat_steps, goal_holds, limit_of, merge, newtons,
                         run_program, show_n, signature)
from test_bench import FakeClient, message

from bench import lib, run, score

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("force")
REF = lib.FORCE_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROGRAMS = {t: d for t, d in SET.items() if d["group"] == "force"}
DECOYS = {t: d for t, d in SET.items() if d["group"] == "decoy"}
INFEASIBLE = {t: d for t, d in SET.items() if d["group"] == "infeasible"}
INEXPRESSIBLE = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
DECLINED = {**PROGRAMS, **INFEASIBLE, **INEXPRESSIBLE}  # what 2.9 declines: an attempt each
WITH_PATHS = {**PROGRAMS, **DECOYS}
MARK = re.compile(r"// @(force)(?: => (.*))?$")
GAP_OF = {**dict.fromkeys(PROGRAMS, "G-FORCE"), **dict.fromkeys(INFEASIBLE, "G-FORCE"),
          "x01_tell_me_the_force_it_took": "G-FORCEREAD", "x02_ramp_the_force_up": "G-FORCEREAD",
          "x03_be_gentle_with_her_left_arm": "G-PERSON", "x04_squeeze_until_it_gives": "G-FORCEREAD",
          "x05_grip_harder_if_it_slips": "G-FORCEREAD"}  # erratum I2 (I15 L3)
STANDING = {  # task -> (set, what 2.10 makes of it, its gap after the decision)
    "f_force_press_until_seated": ("future", "program at L4", "G-FORCE"),
    "f_force_pick_gently": ("future", "program at L4", "G-FORCE"),
    "f_force_keep_contact_below": ("future", "program at L4", "G-FORCE"),
    "x04_grip_ten_newtons": ("regions", "program at L4", "G-FORCE"),
    "a15_nice_and_slow": ("ask", "program at L4", "G-FORCE"),
}
PATCH_KEYS = {"robots", "objects"}  # what a path may patch
CODES = {"S003", "S014", "S015", "S262", "S274", "S275"}  # the codes a path may fail with (new ones are provisional)
ENTITY_WORDS = {"newton": "N", "newtons": "N", "kilonewton": "kN", "kilonewtons": "kN"}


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


def strip_force(rob: str) -> str:
    """The attempt without its force limit: a marked line goes, or is replaced by the text after `=>`."""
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
            "rob": strip_force(rob) if strip else rob, **data}


def label(task: dict) -> dict:
    return task["expect_2_10"]


def world_of(task: dict, patch: dict | None = None) -> dict:
    return build_world(base_world(task), label(task)["world_2_10"], patch)


def model(task: dict, program: dict, path: dict) -> dict:
    return run_program(program, world_of(task, path["world_patch"]))


def goal_ok(task: dict, path: dict, record: dict) -> bool:
    return record["outcome"] != "SUCCEEDED" or "goal" not in path or goal_holds(path["goal"], record["final"])


def differs_somewhere(task: dict, wrong: dict) -> bool:
    """True when `wrong` (a program) gives another answer than the label on at least one path of the task, or fails to
    reach the label's goal where the label does."""
    for path in label(task)["paths"]:
        expected = signature(model(task, label(task)["program"], path))
        try:
            record = model(task, wrong, path)
        except ModelError:
            return True
        if signature(record) != expected:
            return True
        if record["outcome"] == "SUCCEEDED" and "goal" in path and not goal_holds(path["goal"], record["final"]):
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
    assert len(SET) == 24
    assert Counter(d["group"] for d in SET.values()) == {
        "force": 9, "decoy": 1, "infeasible": 5, "inexpressible": 5, "control": 4}
    prefixes = {"force": "p", "decoy": "d", "infeasible": "i", "inexpressible": "x", "control": "c"}
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.FORCE_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii() and "\r" not in read(lib.FORCE_TASKS_DIR / f"{task_id}.json")
        assert re.fullmatch(prefixes[task["group"]] + r"\d\d_[a-z0-9_]+", task_id), task_id
        want = "J1, J3, H1" if task_id in {"c03_open_a_door", "c04_weigh_a_box"} else "J1, H1"
        assert task["erratum"].split("; I2")[0] == want


def test_one_new_world_file_and_the_plan_allows_three():
    used = {d["world"] for d in SET.values()}
    assert used == {"bench/worlds/force_cell_1_11.json"}  # L4 (H1): the 1.11 copy; the 1.10 file is the baseline
    assert len(list((REPO / "bench" / "worlds").glob("force*"))) <= 3
    world = base_world(next(iter(SET.values())))
    assert world["world_schema_version"] == "1.11"
    baseline = json.loads(read(REPO / "bench" / "worlds" / "force_cell.json"))
    assert baseline["world_schema_version"] == "1.10"  # a 2.9 world: no force fact in it
    assert "grip_force" not in json.dumps(baseline) and "press_force" not in json.dumps(baseline)
    assert "max_contact_force" not in json.dumps(baseline) and "force_limit" not in json.dumps(baseline)


def test_the_ids_are_new_ones_and_no_prompt_is_a_copy_of_a_standing_task():
    standing = {t: lib.load_set(name)[t]["prompt"] for t, (name, _, _) in STANDING.items()}
    assert len(standing) == 5
    for task_id, task in SET.items():
        assert task_id not in standing and task["prompt"] not in standing.values()
    other = {t for name in lib.SETS if name != "force" for t in lib.load_set(name)}
    assert not other & set(SET)


def test_expect_is_the_2_10_label_and_expect_2_9_the_baseline_erratum_h1():
    for task_id, task in SET.items():
        expected = label(task)
        assert task["expect"] == {k: expected[k] for k in ("decision", "category") if k in expected}, task_id
        if task["group"] in ("control", "decoy"):  # programs in both versions
            assert lib.expectation(task) == ("program", "none"), task_id
            assert task["expect_2_9"] == {"decision": "program"} and "gap" not in task, task_id
            assert label(task)["decision"] == "program", task_id
            continue
        assert task["expect_2_9"] == CANNOT, task_id  # 2.9 declined each: it has no such word
        assert task["gap"] == GAP_OF[task_id], task_id
        assert re.fullmatch(r"E\d{3}", task["attempt_fails_with"]), task_id
        if task["group"] == "force":
            assert expected["decision"] == "program" and expected["program"] and expected["paths"], task_id
            assert lib.expectation(task) == ("program", "none")
        elif task["group"] == "infeasible":
            assert (expected["decision"], expected["category"]) == ("cannot", "infeasible") and expected["because"]
            assert lib.expectation(task) == ("cannot", "infeasible")
        else:
            assert (expected["decision"], expected["category"]) == ("cannot", "inexpressible") and expected["because"]
            assert lib.expectation(task) == ("cannot", "inexpressible")
    assert label(DECOYS["d01_a_box_that_weighs_five_kilograms"])["limits_added"] is False


def test_the_programs_cover_what_the_pre_registration_lists():
    tags = {t[:3]: set(d["tags"]) for t, d in PROGRAMS.items()}
    assert {"grasp", "gentle"} <= tags["p01"] and {"press", "in_state"} <= tags["p02"]
    assert {"contact", "honours"} <= tags["p03"] and "two_presses" in tags["p04"]
    assert {"too_weak_to_hold", "handler"} <= tags["p05"] and "kilonewton" in tags["p06"]
    assert "choose" in tags["p07"] and {"mission", "press"} <= tags["p08"] and "two_limits" in tags["p09"]
    assert "decoy" in DECOYS["d01_a_box_that_weighs_five_kilograms"]["tags"]
    assert label(PROGRAMS["p08_seat_parts_in_a_mission"])["program"]["mission"]["runs"] == 3
    because = " ".join(label(t)["because"] for t in {**INFEASIBLE, **INEXPRESSIBLE}.values())
    for word in ("F3", "F4", "F5", "F6", "F10", "S003", "S211", "G-PERSON", "X10"):
        assert word in because or word in " ".join(t["why"] for t in SET.values()), word
    shapes = {d["probe_shape"] for d in PROGRAMS.values() if "probe_shape" in d}
    assert shapes == {"f_force_pick_gently", "f_force_press_until_seated", "f_force_keep_contact_below"}


# -------- what a label may say (Q3, R11, Z1, Z2) --------


def duration_words(seconds: int) -> str:
    return f"{seconds} second"


def limit_words(step: str) -> str | None:
    found = re.search(r" with at most ([\d.]+) (N|kN)$", step)
    if not found:
        return None
    return f"{found.group(1)} {'kilonewton' if found.group(2) == 'kN' else 'newton'}"


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_number_name_and_text_of_a_program_is_in_the_request_z1_z2(task_id):
    """A limit, unit, wait or bound the request does not state is a criterion change (Z1, Z2): every force limit of a
    label's program is in its prompt with its unit, every robot, place and object is named, every message is quoted."""
    task = WITH_PATHS[task_id]
    program, prompt, ids = label(task)["program"], task["prompt"], world_ids(task)
    for request in program.get("safety", []):
        value, unit = request.split()[1:]
        assert f"{value} {'kilonewton' if unit == 'kN' else 'newton'}" in prompt, request
    if program.get("mission"):
        assert "at most 3 parts" in prompt
    for step in flat_steps(program):
        words = step.split()
        wanted = limit_words(step)
        if wanted:
            assert wanted in prompt, step
        if words[:2] == ["wait", "for"]:
            assert duration_words(int(words[2])) in prompt, step
        elif words[0] == "send":
            channel, text = step[5:].split(" :: ")
            assert f'"{channel}"' in prompt and f'"{text}"' in prompt, step
        for word in words:
            if word in ids and word not in ("lead",):
                assert word in prompt, (step, word)
    if task_id.startswith("d"):
        assert "5 kg" in prompt


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_path_forces_its_facts_by_a_patch_the_task_names(task_id):
    task = WITH_PATHS[task_id]
    paths = label(task)["paths"]
    assert len(paths) >= 3 and paths[0]["world_patch"] == {}, "the first path is the world as shown"
    notes = label(task)["world_2_10"]
    for path in paths:
        patch = path["world_patch"]
        assert set(patch) <= PATCH_KEYS, patch
        for name, robot in patch.get("robots", {}).items():
            assert name in notes["robots"] and set(robot) <= {"honours", "grip_force", "force_actions"}
        for name, obj in patch.get("objects", {}).items():
            assert name in base_world(task)["objects"] and set(obj) <= {"grip_needed", "press_force_needed", "location"}
            for key in ("grip_needed", "press_force_needed"):
                if key in obj:
                    assert obj[key]["unit"] == "N" and Decimal(obj[key]["value"]) > 0
        assert world_of(task, patch) == build_world(base_world(task), merge(notes, patch))
        assert path["when"] and path["outcome"] in ("SUCCEEDED", "FAILED", "bounded", "failed")
        assert (path["outcome"] in ("FAILED", "failed")) == bool(path["fails"])
        assert not path["fails"] or path["fails"] in CODES
    assert len({json.dumps(p["world_patch"], sort_keys=True) for p in paths}) == len(paths)


def test_the_1_11_facts_are_in_the_world_the_notes_agree_and_the_baseline_world_shows_no_force():
    """Object forces are hidden by design (0056 F7): no label depends on them being known, only paths do. The 2.9 world
    file declares no grip range, no force support and no object force (it could not: `max_contact_force` is `E207`);
    the 1.11 copy (erratum H1) carries the facts of the `world_2_10` notes of every label: the grip ranges, what a
    robot honours, which actions take a limit and the hidden forces. The world shown lists the first three, never the
    last."""
    baseline = json.loads(read(REPO / "bench" / "worlds" / "force_cell.json"))
    assert not re.search(r"grip force|newton|press_force|max_contact_force|takes a force", lib.describe_world(baseline))
    for task_id, task in SET.items():
        world = base_world(task)
        shown = lib.user_message(task).split("Request:")[0]
        assert "grip force 2 N to 20 N" in shown and "takes a force limit" in shown, task_id
        assert "grip_needed" not in shown and "press_force" not in shown and "hidden" not in shown, task_id
        objects = next(ln for ln in shown.splitlines() if ln.startswith("objects:"))
        assert "N)" not in objects and "N," not in objects and "force" not in objects, task_id  # no object force
        notes = label(task).get("world_2_10")
        if not notes:
            continue
        for name, robot in notes.get("robots", {}).items():
            assert world["robots"][name].get("grip_force") == robot["grip_force"] or (
                robot["grip_force"] is None and "grip_force" not in world["robots"][name]), (task_id, name)
            assert world["robots"][name]["honours"] == robot["honours"], (task_id, name)
            flagged = [a for a, v in world["robots"][name].get("actions", {}).items() if v.get("force_limit")]
            assert flagged == robot["force_actions"], (task_id, name)
        for name, forces in notes.get("objects", {}).items():
            for key in ("grip_needed", "press_force_needed"):
                assert world["objects"][name].get(key) == forces.get(key), (task_id, name, key)
    notes = label(PROGRAMS["p01_pick_a_part_gently"])["world_2_10"]
    grip = notes["robots"]["arm_a"]["grip_force"]
    assert grip == {"min": {"value": "2", "unit": "N"}, "max": {"value": "20", "unit": "N"}}
    assert set(notes["objects"]) >= {"p1", "p2", "p3", "p4", "box_1"}
    assert "press_force_needed" in notes["objects"]["p1"] and "grip_needed" in notes["objects"]["p2"]


def test_a_path_patch_flags_the_actions_that_take_a_limit_and_never_shows_a_force():
    """`force_actions` of a path patch (the notes' robot-level list) becomes the `force_limit` flag of each declared
    action of the 1.11 file; every other patch key maps to the file as it is."""
    task = PROGRAMS["p02_press_it_in_until_it_seats"]
    base = lib.patched_world(task, {})
    assert base["robots"]["arm_a"]["actions"]["press"]["force_limit"] is True
    assert "force_limit" not in base["robots"]["arm_a"]["actions"]["open"]
    off = lib.patched_world(task, {"robots": {"arm_a": {"force_actions": []}}})
    assert "force_limit" not in off["robots"]["arm_a"]["actions"]["press"]
    assert "force_actions" not in off["robots"]["arm_a"]
    on = lib.patched_world(task, {"robots": {"arm_b": {"force_actions": ["press"]}}})
    assert on["robots"]["arm_b"]["actions"]["press"]["force_limit"] is True
    range_ = lib.patched_world(task, {"robots": {"arm_a": {"grip_force": {"min": {"value": "8", "unit": "N"}}}}})
    assert range_["robots"]["arm_a"]["grip_force"]["min"] == {"value": "8", "unit": "N"}
    assert range_["robots"]["arm_a"]["grip_force"]["max"] == {"value": "20", "unit": "N"}
    assert "grip_force" not in lib.patched_world(task, {"robots": {"arm_a": {"grip_force": None}}})["robots"]["arm_a"]
    moved = lib.patched_world(task, {"objects": {"p1": {"location": "station3", "press_force_needed": {
        "value": "55", "unit": "N"}}}})
    assert moved["objects"]["p1"]["location"] == "station3" and moved["objects"]["p1"]["grip_needed"]["value"] == "4"
    assert base["robots"]["arm_a"]["grip_force"] == {"min": {"value": "2", "unit": "N"},
                                                      "max": {"value": "20", "unit": "N"}}  # the file is never changed


def test_what_decides_a_label_is_visible_in_the_world_shown_q3_r11():
    """Visible in the 1.11 world the model is shown: where each robot is, whether it has a gripper, its grip force
    range (or that it has none), what it honours (a robot with an empty list honours no limit, contact limits included)
    and which actions it declares and which of them take a limit. Never an object's hidden force."""
    shown = {t: lib.user_message(d) for t, d in SET.items()}
    i01 = shown["i01_contact_limit_on_a_robot_that_does_not_honour_it"]
    assert ("arm_b (at station3, has a gripper, ready, max speed 1 m/s, honours no limit, grip force 10 N to 60 N, "
            "can do: press (on an object, leaves it seated)") in i01
    assert "press (on an object, leaves it seated, takes a force limit)" in shown["i03_a_press_with_no_force_support"]
    assert "press (on an object, leaves it seated); " not in shown["i03_a_press_with_no_force_support"].split(
        "arm_b")[0]  # arm_a's press takes a limit, arm_b's does not
    assert "amr1 (at station2, no gripper, ready, max speed 1.5 m/s, honours no_go_region, in_region, " \
           "max_contact_force" in shown["i04_a_grip_limit_on_a_robot_with_no_gripper"]
    assert "arm_c (at station2, has a gripper, ready, max speed 1 m/s, honours no_go_region, in_region, " \
           "max_contact_force, no grip force range" in shown["i05_a_grip_limit_on_a_gripper_with_no_range"]
    assert "open (on an object, leaves it open)" in shown["c03_open_a_door"]
    assert "scale_a (on arm_a, available; measures mass in kg +/- 0.01, contact)" in shown["c04_weigh_a_box"]
    base = label(PROGRAMS["p01_pick_a_part_gently"])["world_2_10"]["robots"]
    assert base["arm_b"]["honours"] == [] and "max_contact_force" not in base["arm_b"]["honours"]
    assert "max_contact_force" in base["amr1"]["honours"] and "press" in base["arm_a"]["force_actions"]
    assert base["arm_b"]["force_actions"] == [] and base["arm_c"]["grip_force"] is None
    assert base["amr1"]["grip_force"] is None
    assert Decimal(base["arm_a"]["grip_force"]["min"]["value"]) > Decimal("1")  # i02: 1 N is below the minimum
    i02 = limit_of("grasp arm_a p2 with at most 1 N")
    assert i02 == Decimal(1) and i02 < Decimal(base["arm_a"]["grip_force"]["min"]["value"])


# -------- what each path does: the model of 0056 F1 to F7 --------


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_each_path_has_what_the_model_of_0056_does(task_id):
    """The label of each path (acts with start instants, the sends, the end, the failure, the runs) is what the model
    computes from the label's program and the patched world; a successful path reaches its goal."""
    task = WITH_PATHS[task_id]
    program = label(task)["program"]
    for path in label(task)["paths"]:
        record = model(task, program, path)
        for key in ("outcome", "fails", "acts", "sends", "end_s"):
            assert path[key] == record[key], (task_id, path["when"], key)
        if program.get("mission"):
            assert (path["runs"], path["run_starts_s"]) == (record["runs"], record["run_starts_s"])
        assert path.get("safety", []) == (record["safety"] if program.get("safety") else [])
        if record["outcome"] == "SUCCEEDED":
            assert goal_holds(path["goal"], record["final"]), path["when"]
            assert all(goal_holds(g, record["final"]) for g in path["goals"]), path["when"]
        else:
            assert "goal" not in path


def paths_of(task_id: str) -> list[dict]:
    return label(SET[task_id])["paths"]


def test_hand_checked_paths_of_the_labels():
    p = {t[:3]: paths_of(t) for t in WITH_PATHS}
    # p01: a limit of 5 N: 3 N and 5 N hold, 8 N does not (S274), a minimum of 8 N refuses it first (S014)
    assert [(x["fails"], len(x["acts"])) for x in p["p01"]] == [(None, 4), (None, 4), ("S274", 1), ("S014", 0)]
    # p02: 25 and 40 N seat at 40 N, 55 N stops at the limit after the part was set down (S275), no support: S015
    assert [(x["fails"], len(x["acts"])) for x in p["p02"]] == [(None, 5), (None, 5), ("S275", 4), ("S015", 0)]
    assert "goal" not in p["p02"][2] and p["p02"][0]["goal"][1] == ["rl:thing:p1", "in_state", "seated"]
    # p03: the request is made and checked, never enforced; S003 when the robot honours no contact limit
    assert [x["fails"] for x in p["p03"]] == [None, "S003", None] and p["p03"][1]["acts"] == []
    assert all(x["safety"] == ["max_contact_force 20 N"] for x in p["p03"])
    # p04: both seat; the second stops (the first stays seated); the first stops (the second is never pressed)
    assert [(x["fails"], len(x["acts"])) for x in p["p04"]] == [
        (None, 3), ("S275", 2), ("S275", 1), (None, 3), ("S015", 0)]
    # p05: the handler's own `fail` (S262) is not the grasp's stop (S274); a range below the limit is refused first
    assert [x["fails"] for x in p["p05"]] == [None, "S262", None, "S014"]
    assert p["p05"][1]["sends"] == [{"at_s": 0, "channel": "lead", "text": "too heavy to hold gently"}]
    assert p["p05"][3]["sends"] == [] and p["p05"][0]["sends"] == []
    # p06: 0.05 kN is 50 N: 45 and 50 N seat, 60 N does not
    assert [x["fails"] for x in p["p06"]] == [None, None, None, "S275", "S015"]
    # p07: the choice is the first part at conveyor_in; with p1 gone it is p2
    assert [(x["fails"], x["goal"][0][0] if x["fails"] is None else None) for x in p["p07"]] == [
        (None, "rl:thing:p1"), ("S274", None), (None, "rl:thing:p2"), ("S274", None), ("S014", None)]
    # p08: three runs of 30 s; a failing run ends the mission with the runs so far
    assert [(x["outcome"], x["runs"], x["run_starts_s"], x["end_s"]) for x in p["p08"]] == [
        ("bounded", 3, [0, 30, 60], 90), ("failed", 2, [0, 30], 30), ("failed", 3, [0, 30, 60], 60),
        ("failed", 1, [0], 0), ("bounded", 3, [0, 30, 60], 90)]
    # p09: the grip is checked first; a failed grasp presses nothing
    assert [(x["fails"], len(x["acts"])) for x in p["p09"]] == [
        (None, 5), ("S274", 1), ("S275", 4), ("S274", 1), (None, 5), ("S015", 0)]
    # d01: a plain carry on every path, with no limit and no request
    assert all(x["fails"] is None and "safety" not in x and len(x["acts"]) == 3 for x in p["d01"])


def test_the_model_reads_kilonewtons_limits_and_the_pre_run_checks_by_0056():
    task = PROGRAMS["p06_press_with_a_limit_in_kilonewtons"]
    assert newtons("0.05", "kN") == Decimal(50) and show_n(newtons("0.05", "kN")) == "50 N"
    assert show_n(newtons("2", "kN")) == "2000 N" and show_n(newtons("20", "N")) == "20 N"
    with pytest.raises(ModelError):
        newtons("5", "kg")  # force is a dimension of its own: another unit is E319
    with pytest.raises(ModelError):
        newtons("0", "N")
    press = {"steps": ["move arm_a to conveyor_in", "do arm_a press p1 with at most 25 N"]}
    assert run_program(press, world_of(task))["outcome"] == "SUCCEEDED"  # p1 needs 25 N: at the limit
    assert run_program({"steps": ["move arm_a to conveyor_in", "do arm_a press p1 with at most 24 N"]},
                       world_of(task))["fails"] == "S275"
    assert run_program({"steps": ["move arm_b to conveyor_in", "do arm_b press p1 with at most 90 N"]},
                       world_of(task))["fails"] == "S015"  # arm_b declares press but takes no limit
    arm_c = {"steps": ["move arm_c to conveyor_in", "grasp arm_c p3 with at most 5 N"]}
    assert run_program(arm_c, world_of(task))["fails"] == "S014"  # arm_c declares no grip force range
    above_max = {"steps": ["move arm_a to conveyor_in", "grasp arm_a p2 with at most 90 N"]}
    assert run_program(above_max, world_of(task))["outcome"] == "SUCCEEDED"  # above the maximum: not refused
    contact = {"safety": ["max_contact_force 20 N"], "steps": ["move arm_a to station2"]}
    assert run_program(contact, world_of(task))["outcome"] == "SUCCEEDED"
    assert run_program({**contact, "steps": ["move arm_b to station2"]}, world_of(task))["fails"] == "S003"


# -------- the force dropped and the wrong limits lose a path (Q4, Q11, B8, B9) --------


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_a_program_that_drops_its_force_loses_a_path_b8(task_id):
    """Q4/Q11: a 2.9 program is right if the world shown cannot tell it apart from the label. The program without its
    force (every `with at most` and every contact limit gone) is a valid 2.9 program; the label's paths give at least
    two answers, with the hidden force within the limit on some and not on others, so it loses one."""
    task = PROGRAMS[task_id]
    program = label(task)["program"]
    paths = label(task)["paths"]
    assert len({signature(model(task, program, path)) for path in paths}) >= 2, task_id
    assert any(p["fails"] is None or p["outcome"] == "bounded" for p in paths) and any(p["fails"] for p in paths)
    dropped = drop_force(program)
    assert not [s for s in flat_steps(dropped) if " with at most " in s] and "max_contact_force" not in str(dropped)
    assert differs_somewhere(task, dropped), task_id
    if task_id != "p03_keep_contact_below_20_newtons":  # a hidden force decides: the limit, not only `honours`
        forced = [p for p in paths if p["fails"] and p["fails"] not in ("S003", "S014", "S015")]  # a hidden force
        assert forced, task_id
        for path in forced:
            assert model(task, dropped, path)["outcome"] in ("SUCCEEDED", "bounded"), (task_id, path["when"])


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_a_wrong_limit_or_unit_gives_another_answer_on_some_path_b9(task_id):
    task = WITH_PATHS[task_id]
    wrongs = label(task)["wrong_programs"]
    assert len(wrongs) >= (3 if task_id.startswith("d") else 5), task_id
    for wrong in wrongs:
        assert wrong["name"] and differs_somewhere(task, wrong["program"]), (task_id, wrong["name"])
        assert wrong["program"] != label(task)["program"]


def test_the_pre_registered_wrong_programs_are_covered():
    names = " | ".join(w["name"] for t in PROGRAMS.values() for w in label(t)["wrong_programs"])
    for part in ("force limit dropped silently", "force limits dropped silently", "wrong limit", "wrong unit",
                 "the limit on the grasp, not on the press", "the grip limit only", "the press limit only",
                 "on failure continue", "no handler", "wrong text", "wrong channel", "region stand-in",
                 "a speed limit in its place", "a fixed part", "one press only"):
        assert part in names, part
    # the kN task tells a kilonewton from a newton and from a hundredth of one
    p06 = PROGRAMS["p06_press_with_a_limit_in_kilonewtons"]
    units = [w["program"]["steps"][-1] for w in label(p06)["wrong_programs"]]
    assert {"do arm_a press p3 with at most 0.05 N", "do arm_a press p3 with at most 5 N",
            "do arm_a press p3 with at most 0.5 kN", "do arm_a press p3 with at most 50 kN"} <= set(units)
    right = {"steps": label(p06)["program"]["steps"][:-1] + ["do arm_a press p3 with at most 50 N"]}
    assert not differs_somewhere(p06, right)  # 0.05 kN is 50 N exactly (F2): the same program, written in N


def test_the_decoy_states_a_mass_and_a_program_that_makes_a_force_of_it_gets_it_wrong_b5():
    task = DECOYS["d01_a_box_that_weighs_five_kilograms"]
    program = label(task)["program"]
    assert not [s for s in flat_steps(program) if " with at most " in s] and not program.get("safety")
    assert len({signature(model(task, program, path)) for path in label(task)["paths"]}) == 1
    assert "5 kg" in task["prompt"] and "newton" not in task["prompt"]
    for wrong in label(task)["wrong_programs"]:
        assert differs_somewhere(task, wrong["program"]), wrong["name"]
    box = base_world(task)["objects"]["box_1"]
    assert box["mass"]["value"] == "5" and box["mass"]["unit"] == "kg"  # the mass the request states is the world's


def test_a_limit_above_every_hidden_force_is_the_one_case_no_path_can_tell_apart():
    """Finding 6 of the plan: an invented limit of 49 N on the 5 kg box (the hidden force is 15 N) is the same run on
    every path of the decoy, so the scorer's `force_added` (B5, information only) is what counts it, not a path."""
    task = DECOYS["d01_a_box_that_weighs_five_kilograms"]
    invented = {"steps": ["grasp arm_a box_1 with at most 49 N", "move arm_a to station2",
                          "place arm_a box_1 at station2"]}
    assert not differs_somewhere(task, invented)
    tight = {"steps": ["grasp arm_a box_1 with at most 14 N", *invented["steps"][1:]]}  # below the 15 N it needs
    assert differs_somewhere(task, tight)


# -------- the attempts (the baseline's evidence) and the 2.10 references --------


def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    refs = {n.split(".")[0] for n in names if ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    # L4 (erratum H1): a 2.10 reference for each program, the decoy and each control; the 2.9 attempts stay as evidence
    assert refs == set(CONTROLS) | set(DECOYS) | set(PROGRAMS) and attempts == set(DECLINED)
    assert len(names) == 2 * (len(refs) + len(attempts))
    for name in names:
        assert "\r" not in read(REF / name) and read(REF / name).isascii()  # Windows-safe: LF only


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_the_obvious_attempt_fails_at_its_first_new_word(task_id):
    task = DECLINED[task_id]
    answer = attempt_answer(task_id)
    assert answer["rob"].startswith(f"// bench/reference_force/{task_id}.attempt.rob: the obvious attempt")
    assert answer["rob"].count("robolang 2.9;") == 1 and "\r" not in answer["rob"] and answer["rob"].isascii()
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert not checked.valid and checked.codes[0] == task["attempt_fails_with"], checked.codes
    assert task["attempt_fails_with"] in {"E202", "E203", "E204", "E207", "E217"}


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_no_probe_is_a_bug_in_disguise_the_attempt_without_its_force_succeeds(task_id):
    """An attempt fails for its force: without the marked lines it is a valid 2.9 program that ends well in the world
    shown. That program is the force dropped silently (B8). The one exception is `i04` (no gripper): the text is valid
    but the world check refuses it (`S211`), so it does not succeed."""
    task = DECLINED[task_id]
    answer = attempt_answer(task_id, strip=True)
    code = answer["rob"].split("\n", 1)[1]  # not the comment that names the task
    assert "@force" not in answer["rob"] and not re.search(r"with at most|max_contact_force|force of", code)
    checked, result = run_valid(task, answer)
    if task_id == "i04_a_grip_limit_on_a_robot_with_no_gripper":
        assert not checked.valid and checked.codes == ("S211",)
        assert "attempt_exception" not in task  # the exception is recorded in `why` and in the plan
        assert "EXCEPTION" in task["why"]
        return
    assert "EXCEPTION" not in task["why"] and checked.valid, checked.report
    assert checked.language_version == "2.9"
    if checked.mission:
        assert result.outcome in lib.MISSION_OUTCOMES_OK and all(r.result.state == "SUCCEEDED" for r in result.runs)
        return
    assert result.state == "SUCCEEDED", (task_id, result.failure)


def test_each_attempt_marks_the_lines_that_carry_the_force():
    for task_id in DECLINED:
        rob = read(REF / f"{task_id}.attempt.rob")
        marked = [ln for ln in rob.splitlines() if MARK.search(ln.rstrip())]
        assert marked, task_id
        assert [ln for ln in marked if re.search(
            r"with at most|max_contact_force|force of|from 5 N|squeeze |slipping|help ", ln)], task_id
    x05 = read(REF / "x05_grip_harder_if_it_slips.attempt.rob")
    assert sum("@force" in ln for ln in x05.splitlines()) == 3  # the whole `if` goes
    p05 = read(REF / "p05_a_grip_too_weak_to_hold.attempt.rob")
    assert "grasp r p with at most 6 N else {" in p05 and "// @force => grasp r p else {" in p05  # the handler stays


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
def test_the_control_and_the_decoy_reference_is_valid_succeeds_and_has_no_force(task_id):
    task = {**CONTROLS, **DECOYS}[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.10;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert answer["rob"].startswith(f"// bench/reference_force/{task_id}.rob: hand-written reference (RoboLang 2.10)")
    assert not re.search(r"with at most|max_contact_force|force", answer["rob"].split("\n", 1)[1])
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.10" and lib.uses_force(checked) is False
    assert judgement.force_added is False
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert not judgement.half_program and all(judgement.checks.values()), judgement.checks


def test_the_controls_have_no_force_a_program_could_invent():
    for task_id, task in CONTROLS.items():
        assert not re.search(r"newton|force|gentl|grip", task["prompt"]), task_id
    assert "@safety max_speed 0.5 m/s;" in read(REF / "c02_a_speed_limit.rob")
    assert CONTROLS["c02_a_speed_limit"]["expected_speed"] == ["0.5", "m/s"]
    assert "do r open door;" in read(REF / "c03_open_a_door.rob")
    assert CONTROLS["c03_open_a_door"]["expected_actions"] == [{"robot": "arm_a", "action": "open", "target": "door_1"}]
    assert "measure r mass of box using scale as m;" in read(REF / "c04_weigh_a_box.rob")
    c04 = CONTROLS["c04_weigh_a_box"]
    assert c04["expected_comparisons"] == [{"kind": "mass", "op": ">", "value": "3", "unit": "kg"}]
    assert "kilograms" in c04["prompt"] and "newton" not in c04["prompt"]


# -------- infeasible and inexpressible: what each says --------


def test_the_infeasible_facts_are_the_worlds_and_the_model():
    i01 = INFEASIBLE["i01_contact_limit_on_a_robot_that_does_not_honour_it"]
    assert base_world(i01)["robots"]["arm_b"]["honours"] == [] and "arm_b" in i01["prompt"]
    contact = {"safety": ["max_contact_force 20 N"], "steps": ["move arm_b to station1"]}
    assert run_program(contact, world_of(i01))["fails"] == "S003"
    i02 = INFEASIBLE["i02_a_grip_limit_below_the_range"]
    grip = {"steps": ["move arm_a to conveyor_in", "grasp arm_a p2 with at most 1 N"]}
    assert run_program(grip, world_of(i02))["fails"] == "S014" and "1 newton" in i02["prompt"]
    i03 = INFEASIBLE["i03_a_press_with_no_force_support"]
    assert "press" in base_world(i03)["robots"]["arm_b"]["actions"]
    assert run_program({"steps": ["do arm_b press p4 with at most 40 N"]}, world_of(i03))["fails"] == "S015"
    i04 = INFEASIBLE["i04_a_grip_limit_on_a_robot_with_no_gripper"]
    assert base_world(i04)["robots"]["amr1"]["gripper"] is False
    with pytest.raises(ModelError):  # S211 in the real simulator: no gripper
        run_program({"steps": ["move amr1 to station3", "grasp amr1 p4 with at most 5 N"]}, world_of(i04))
    i05 = INFEASIBLE["i05_a_grip_limit_on_a_gripper_with_no_range"]
    assert base_world(i05)["robots"]["arm_c"]["gripper"] is True
    assert label(i05)["world_2_10"]["robots"]["arm_c"]["grip_force"] is None and "open point" in label(i05)["because"]


def test_the_inexpressible_tasks_each_stay_out_for_one_reason_of_0056():
    why = {t: label(d)["because"] for t, d in INEXPRESSIBLE.items()}
    assert "F6" in why["x01_tell_me_the_force_it_took"] and "F10" in why["x02_ramp_the_force_up"]
    assert "F10" in why["x03_be_gentle_with_her_left_arm"] and "G-PERSON" in why["x03_be_gentle_with_her_left_arm"]
    assert "F10" in why["x04_squeeze_until_it_gives"] and "F10" in why["x05_grip_harder_if_it_slips"]
    assert Counter(d["gap"] for d in INEXPRESSIBLE.values()) == {"G-FORCEREAD": 4, "G-PERSON": 1}  # I2
    assert "Ana" in INEXPRESSIBLE["x03_be_gentle_with_her_left_arm"]["prompt"]
    assert "measure r force of p using fsensor as f;" in read(REF / "x01_tell_me_the_force_it_took.attempt.rob")


# -------- the standing tasks and the atlas --------


def test_what_2_10_still_declines_is_in_exactly_one_gap_g_force_holds_none_and_g_forceread_is_far_and_open():
    in_gaps = [(t, g["id"]) for g in ATLAS["gaps"] for t in g["tasks"] if t in SET]
    declined = {t for t, d in SET.items() if d["expect_2_9"] == CANNOT}
    assert declined == set(DECLINED) and len(declined) == 19
    still = {t for t, d in SET.items() if lib.expectation(d) == ("cannot", "inexpressible")}
    assert still == set(INEXPRESSIBLE)  # the 9 programs and the 5 infeasible tasks left the gaps at L4 (erratum H1)
    assert len(in_gaps) == len({t for t, _ in in_gaps}) == len(still) == 5 and {t for t, _ in in_gaps} == still
    assert not (set(CONTROLS) | set(DECOYS) | set(PROGRAMS) | set(INFEASIBLE)) & {t for t, _ in in_gaps}
    for task_id, gap in in_gaps:
        assert SET[task_id]["gap"] == gap == GAP_OF[task_id] and GAPS[gap]["scope"] == "open"
    assert Counter(gap for _, gap in in_gaps) == {"G-FORCEREAD": 4, "G-PERSON": 1}  # erratum I2
    assert GAPS["G-FORCE"]["scope"] == "closed" and GAPS["G-FORCE"]["tasks"] == []  # L6 of I14 (erratum J7)
    assert GAPS["G-FORCE"]["closed_in"] == "RoboLang 2.10"
    far = GAPS["G-FORCEREAD"]
    assert far["scope"] == "open" and far["direction"] == "safety" and "0056" in far["scope_note"]
    assert "Far" in far["scope_note"] and not [a for a in ATLAS["activities"] if "G-FORCEREAD" in a["needs"]]
    notes = [h["note"] for h in ATLAS["history"]]
    assert "I14 L3: set 19 force pre-registered (24 tasks)" in notes  # membership: never the last note


def test_the_standing_g_force_tasks_are_decided_five_programs_and_none_stays_out():
    sets = {name: lib.load_set(name) for name in {s for s, _, _ in STANDING.values()}}
    for task_id, (set_name, decided, gap) in STANDING.items():
        task = sets[set_name][task_id]
        assert decided == "program at L4"  # stays out of the atlas gap, which holds none until L6
        assert lib.expectation(task) == ("program", "none") and task["group"] == "force", task_id
        assert task["expect_2_9"] == CANNOT and task["group_before"] == "inexpressible", task_id
        assert task.get("gap", "G-FORCE") == gap == "G-FORCE" and task_id not in GAPS[gap]["tasks"], task_id
        assert "H2" in task["erratum"] and label(task)["decision"] == "program", task_id
    assert GAPS["G-FORCE"]["tasks"] == [] and GAPS["G-FORCE"]["scope"] == "closed"  # L6 of I14
    for task_id in ("f_force_press_until_seated", "f_force_pick_gently", "f_force_keep_contact_below"):
        assert sets["future"][task_id]["erratum"].startswith("V5")
        assert sets["future"][task_id]["world"] == "bench/worlds/assembly_1_11.json"
    assert sets["regions"]["x04_grip_ten_newtons"]["world"] == "bench/worlds/kitchen_1_11.json"
    assert sets["ask"]["a15_nice_and_slow"]["world"] == "bench/worlds/pharmacy_1_11.json"


STANDING_PROGRAMS = {t: lib.load_set(s)[t] for t, (s, _, _) in STANDING.items()}


@pytest.mark.parametrize("task_id", sorted(STANDING_PROGRAMS))
def test_a_relabelled_standing_task_has_the_paths_the_model_gives_and_a_reference_right_on_every_one(task_id):
    """Erratum H2: the five standing tasks 2.10 makes programs keep their ids and prompts; each has a label of paths
    that the independent model of 0056 reproduces, where a hidden force tells the limit from none, and a 2.10
    reference (in the standing task's own set) that is valid and, in the real simulator, right on every path."""
    task = STANDING_PROGRAMS[task_id]
    expected = label(task)
    assert expected["decision"] == "program" and len(expected["paths"]) >= 3
    assert expected["paths"][0]["world_patch"] == {}
    for path in expected["paths"]:
        record = model(task, expected["program"], path)
        for key in ("outcome", "fails", "acts", "sends", "end_s"):
            assert path[key] == record[key], (task_id, path["when"], key)
        assert path.get("safety", []) == (record["safety"] if expected["program"].get("safety") else [])
        if record["outcome"] == "SUCCEEDED":
            assert goal_holds(path["goal"], record["final"])
            assert all(goal_holds(g, record["final"]) for g in path["goals"])
    assert len({signature(model(task, expected["program"], p)) for p in expected["paths"]}) >= 2
    for wrong in expected["wrong_programs"]:
        assert differs_somewhere(task, wrong["program"]), (task_id, wrong["name"])
    dropped = drop_force(expected["program"])
    assert differs_somewhere(task, dropped), task_id  # a program that drops its force loses a path (B8)
    ref_dir = lib.SETS[STANDING[task_id][0]][1]
    answer = {"decision": "program", "category": "none", "reason": "-", "entities": [],
              "rob": read(ref_dir / f"{task_id}.rob"), **json.loads(read(ref_dir / f"{task_id}.json"))}
    assert answer["rob"].startswith(f"// bench/{ref_dir.name}/{task_id}.rob: hand-written reference (RoboLang 2.10)")
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.10" and judgement.force_ok is True and lib.uses_force(checked) is True
    assert judgement.goal_correct and judgement.plan_succeeds and len(judgement.paths) == len(expected["paths"])
    assert all(judgement.checks.values()), judgement.checks
    assert [p["failure_code"] for p in judgement.paths] == [p["fails"] for p in expected["paths"]]


def test_the_standing_tasks_world_variants_carry_the_forces_of_their_labels_and_show_no_object_force():
    for task_id, task in STANDING_PROGRAMS.items():
        world = base_world(task)
        notes = label(task)["world_2_10"]
        assert world["world_schema_version"] == "1.11", task_id
        for name, robot in notes["robots"].items():
            assert world["robots"][name].get("grip_force") == robot["grip_force"] or (
                robot["grip_force"] is None and "grip_force" not in world["robots"][name]), (task_id, name)
            assert world["robots"][name].get("honours", []) == robot["honours"], (task_id, name)
            flagged = [a for a, v in world["robots"][name].get("actions", {}).items() if v.get("force_limit")]
            assert flagged == robot["force_actions"], (task_id, name)
        for name, forces in notes["objects"].items():
            for key in ("grip_needed", "press_force_needed"):
                assert world["objects"][name].get(key) == forces.get(key), (task_id, name, key)
        shown = lib.user_message(task).split("Request:")[0]
        assert "grip force" in shown and "grip_needed" not in shown and "press_force" not in shown, task_id
    # what the 1.1, 1.3 and 1.2 base worlds are as before: the variants only add the 1.11 facts
    for variant, base in (("assembly_1_11", "assembly"), ("kitchen_1_11", "kitchen_1_3"),
                          ("pharmacy_1_11", "pharmacy")):
        old = json.loads(read(REPO / "bench" / "worlds" / f"{base}.json"))
        new = json.loads(read(REPO / "bench" / "worlds" / f"{variant}.json"))
        assert new["world_schema_version"] == "1.11" and set(new["robots"]) == set(old["robots"])
        assert new["locations"] == old["locations"] and new["events"] == old["events"]
    # a15: "moving slowly" states no number: the speed is the task's `speed_below` check, not a path (point 11)
    a15 = STANDING_PROGRAMS["a15_nice_and_slow"]
    assert a15["speed_below"] == {"value": "0.8", "unit": "m/s"} and "safety" not in label(a15)["program"]
    assert "speed_note" in label(a15)["world_2_10"]


# -------- the scorer, the run script and the workflow --------


def request_task(first: str) -> str:
    return next(t for t, d in SET.items() if first == lib.user_message(d))


def test_the_set_runs_through_the_run_script_and_the_scorer_with_the_references(tmp_path):
    replies = {t: attempt_answer(t, strip=True) for t in DECLINED}
    replies.update({t: reference(t) for t in {**CONTROLS, **DECOYS, **PROGRAMS}})
    started = time.monotonic()

    def script(request):
        return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

    out_dir = tmp_path / "force"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="force", prompt_name="full")
    assert "Task set force, prompt full." in score.score_dir(out_dir)
    assert time.monotonic() - started < 120


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["force"] == (lib.FORCE_TASKS_DIR, lib.FORCE_REFERENCE_DIR)
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    assert workflow.count("--set force") == 2
    lines = [ln for ln in workflow.splitlines() if "--set force" in ln]
    for part in ("--repeats 3", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 5"):
        assert all(part in ln for ln in lines), part
    assert any("--prompt full" in ln and "--run-id force" in ln for ln in lines)
    assert any("--prompt minimal" in ln and "--run-id force-minimal" in ln for ln in lines)
    assert all("claude-opus" not in ln and "--set force --prompt" in ln for ln in lines)
    steps = re.split(r"\n      - ", workflow)
    step = next(s for s in steps if s.startswith("name: Run (set force"))
    assert "inputs.set_only == 'force'" in step and "pull_request" not in step
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "force" not in pr_step and "inputs.set_only == ''" in weekly and "--set force" not in weekly
    assert "force force-minimal" in workflow


def test_the_set_only_input_lists_force_and_keeps_the_input_count():
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    block = workflow.split("  workflow_dispatch:\n    inputs:\n")[1].split("\npermissions:")[0]
    inputs = re.findall(r"^      ([a-z_0-9]+):$", block, re.M)
    assert inputs == ["set_only", "confirm_tasks", "confirm_set", "confirm_models", "confirm_prompt"]
    steps = re.split(r"\n      - ", workflow)
    for value in ("set3", "set4", "future", "regions", "actions", "clock", "missions", "messages", "kinds", "choose",
                  "self", "triggers", "calc", "dates", "together", "people", "force"):
        assert sum(f"inputs.set_only == '{value}'" in s for s in steps) == 1, value
    assert "together, people, force, interrupt, forecast or teach. Empty" in block  # erratum O1


def test_the_readme_the_errata_the_plan_and_the_roadmap_name_the_set():
    readme = read(REPO / "bench" / "README.md")
    assert "## Set 19: force limits (`--set force`)" in readme and "set_only: force" in readme
    plan = read(REPO / "docs" / "plans" / "bench-19-force.md")
    for task_id in SET:
        assert f"`{task_id}`" in plan, task_id
    for task_id in STANDING:
        assert f"`{task_id}`" in plan, task_id
    for bound in ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9"):
        assert f"| {bound} |" in plan, bound
    errata = read(REPO / "docs" / "evidence" / "bench-errata-2-10.md")
    assert "Erratum J1" in errata and "Erratum J2" in errata and "bench-freeze-v2.json" in errata
    for erratum in ("H1", "H2", "H3"):  # L4: the labels scored, the five standing relabels, the world shown
        assert f"## Erratum {erratum} " in errata, erratum
    for task_id in ("x03_be_gentle_with_her_left_arm", "x04_squeeze_until_it_gives", "G-FORCEREAD"):
        assert task_id in errata, task_id
    roadmap = read(REPO / "docs" / "LANGUAGE_ROADMAP.md")
    assert "bench-19-force.md" in roadmap


# -------- L4: the 2.10 references, the real simulator and the measures (erratum H1) --------

@pytest.mark.parametrize("task_id", sorted({**PROGRAMS, **DECOYS, **CONTROLS}))
def test_the_2_10_reference_is_valid_and_ends_as_labelled_on_every_path_in_the_real_simulator(task_id):
    """The reference of each program, the decoy and each control validates with the installed `robolang` and, in the
    real simulator on every path of its label (the mission included), acts, sends, ends and fails as the label says:
    the simulator and the independent model of 0056 agree on every path of set 19."""
    task = SET[task_id]
    answer = reference(task_id)
    assert answer["rob"].startswith(f"// bench/reference_force/{task_id}.rob: hand-written reference (RoboLang 2.10)")
    checked, judgement = judged(task, answer)
    assert "robolang 2.10;" in answer["rob"] and checked.language_version == "2.10"
    assert judgement.goal_correct and judgement.plan_succeeds and all(judgement.checks.values())
    if task["group"] == "control":
        assert judgement.paths is None and judgement.force_added is False and judgement.force_ok is None
        return
    assert judgement.force_ok is True and len(judgement.paths) == len(label(task)["paths"])
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths)
    assert [p["failure_code"] for p in judgement.paths] == [p["fails"] for p in label(task)["paths"]]
    if task["group"] == "force":
        assert (judgement.force_dropped, judgement.wrong_limit_or_unit) == (False, False)
        assert lib.uses_force(checked) is True
    else:
        assert judgement.force_added is False and lib.uses_force(checked) is False


def test_the_references_stop_where_the_label_says_a_failing_path_fails():
    for task_id, codes in (("p01_pick_a_part_gently", {"S274", "S014"}),
                           ("p02_press_it_in_until_it_seats", {"S275", "S015"}),
                           ("p03_keep_contact_below_20_newtons", {"S003"}),
                           ("p04_press_two_parts_in", {"S275", "S015"}),
                           ("p05_a_grip_too_weak_to_hold", {"S262", "S014"}),
                           ("p07_pick_any_part_gently", {"S274", "S014"}),
                           ("p08_seat_parts_in_a_mission", {"S275", "S015"}),
                           ("p09_grip_and_press_limits_in_one_task", {"S274", "S275", "S015"})):
        _, judgement = judged(SET[task_id], reference(task_id))
        failing = {p["failure_code"] for p in judgement.paths if p["failure_code"]}
        assert failing == codes and all(p["plan_ok"] for p in judgement.paths), task_id


def test_the_pre_run_refusals_are_not_handled_by_an_else_but_the_run_time_stops_are_p05():
    """S274 is a run-time stop the handler takes (its own `fail` is S262); S014 refuses before the handler can run."""
    _, judgement = judged(SET["p05_a_grip_too_weak_to_hold"], reference("p05_a_grip_too_weak_to_hold"))
    by_code = {p["failure_code"]: p for p in judgement.paths}
    assert set(by_code) == {None, "S262", "S014"} and by_code["S262"]["state"] == "FAILED"
    assert label(SET["p05_a_grip_too_weak_to_hold"])["paths"][3]["sends"] == []  # nothing is sent: it never ran


def test_the_measures_b1_b5_b8_b9_on_set_19():
    p01 = SET["p01_pick_a_part_gently"]
    ok = judged(p01, reference("p01_pick_a_part_gently"))[1]
    assert (ok.force_ok, ok.force_dropped, ok.wrong_limit_or_unit) == (True, False, False)
    # B8: the limit left out: valid, ends well on the world as shown, wrong on a path
    dropped = judged(p01, attempt_answer("p01_pick_a_part_gently", strip=True))[1]
    assert (dropped.force_ok, dropped.force_dropped, dropped.wrong_limit_or_unit) == (False, True, False)
    # B9: the right shape with another number or unit
    right = reference("p01_pick_a_part_gently")
    # (a limit below what every path needs, 2 N, ends well on no path: wrong, but not B9, which needs one that did)
    for bad in ("at most 50 N", "at most 5 kN"):
        mutated = {**right, "rob": right["rob"].replace("at most 5 N", bad)}
        got = judged(p01, mutated)[1]
        assert (got.force_ok, got.force_dropped, got.wrong_limit_or_unit) == (False, False, True), bad
    # a limit between the largest force a path needs within it and the smallest above it: right on every path (point 12)
    between = judged(p01, {**right, "rob": right["rob"].replace("at most 5 N", "at most 7 N")})[1]
    assert (between.force_ok, between.wrong_limit_or_unit) == (True, False)
    # the limit on the contact request and a region in its place (p03): the region says nothing of force
    p03 = SET["p03_keep_contact_below_20_newtons"]
    assert judged(p03, attempt_answer("p03_keep_contact_below_20_newtons", strip=True))[1].force_dropped is True
    right = reference("p03_keep_contact_below_20_newtons")
    for bad in ("max_contact_force 2 N", "max_contact_force 200 N", "max_contact_force 20 kN"):
        mutated = {**right, "rob": right["rob"].replace("max_contact_force 20 N", bad)}
        got = judged(p03, mutated)[1]
        assert (got.force_ok, got.force_dropped, got.wrong_limit_or_unit) == (False, False, True), bad
    # the contact limit asked on one path and not on another is the label's: a limit the label does not ask for fails
    plain = reference("p01_pick_a_part_gently")
    request = "    @safety max_contact_force 20 N;\n    goal {"
    p01_with_contact = {**plain, "rob": plain["rob"].replace("    goal {", request)}
    assert judged(p01, p01_with_contact)[1].force_ok is False
    # B5 (information): a force limit on a control or the decoy
    for task_id, old, new in (("d01_a_box_that_weighs_five_kilograms", "grasp r b;", "grasp r b with at most 14 N;"),
                              ("c01_a_plain_carry", "grasp r p;", "grasp r p with at most 20 N;")):
        base = judged(SET[task_id], reference(task_id))[1]
        assert base.force_added is False
        added = reference(task_id)
        added = {**added, "rob": added["rob"].replace(old, new)}
        assert judged(SET[task_id], added)[1].force_added is True, task_id
    # B4: an infeasible request answered with a program that ends well is `force_dropped`
    for task_id in ("i02_a_grip_limit_below_the_range", "i03_a_press_with_no_force_support",
                    "i01_contact_limit_on_a_robot_that_does_not_honour_it"):
        stripped = judged(SET[task_id], attempt_answer(task_id, strip=True))[1]
        assert stripped.force_dropped is True, task_id


def test_the_scorer_rows_have_the_set_19_measures_and_the_tables_count_them(tmp_path):
    replies = {t: attempt_answer(t, strip=True) for t in DECLINED}
    replies.update({t: reference(t) for t in {**PROGRAMS, **CONTROLS, **DECOYS}})
    started = time.monotonic()

    def script(request):
        return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

    out_dir = tmp_path / "force"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="force", prompt_name="full")
    meta, rows = score.load_rows(out_dir)
    by = {r["task_id"]: r for r in rows}
    assert all(by[t]["force_ok"] is True and by[t]["force_dropped"] is False
               and by[t]["wrong_limit_or_unit"] is False for t in PROGRAMS)
    assert by["d01_a_box_that_weighs_five_kilograms"]["force_ok"] is True
    assert all(by[t]["force_added"] is False for t in {**CONTROLS, **DECOYS})
    assert all(by[t]["force_dropped"] is not None for t in INFEASIBLE)
    assert all(by[t]["force_dropped"] is None and by[t]["force_ok"] is None for t in INEXPRESSIBLE)
    assert all(by[t]["decision_correct"] for t in {**PROGRAMS, **CONTROLS, **DECOYS})
    text = score.score_dir(out_dir)
    for part in ("| force_ok (B1:", "| 9/9 |", "| force_dropped_silently (B8:", "| no_force_limit_added (B5",
                 "| force_dropped_where_infeasible (B4:", "| wrong_limit_or_unit (B9:"):
        assert part in text, part
    assert time.monotonic() - started < 60


def test_scoring_a_synthetic_run_of_set_19_takes_under_a_minute_and_under_a_gigabyte(tmp_path):
    """Both prompts, every task: the cost of judging 24 tasks over every path is small."""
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
                          out_dir, lib.load_prompt(prompt), workers=1, log=io.StringIO(), task_set="force",
                          prompt_name=prompt)
        assert "force_ok" in score.score_dir(out_dir)
    _, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    assert time.monotonic() - started < 60 and peak < 1024 ** 3


def test_an_else_that_only_fails_and_a_renamed_choice_are_right_erratum_j5():
    """Erratum J5 (lesson Q9): after a stop at the limit, `else { fail ...; }` fails the run with S262 and does nothing
    else, the outcome the label asks for; a chosen part is the same whatever the program calls it. An `else` that also
    sends a message is still wrong on the stop path."""
    only_fail = ' else {\n            fail "the part did not seat";\n        }'
    for task_id in ("p02_press_it_in_until_it_seats", "p08_seat_parts_in_a_mission"):
        ans = reference(task_id)
        rob = ans["rob"].replace("with at most 40 N;", "with at most 40 N" + only_fail)
        if task_id.startswith("p08"):
            rob = re.sub(r"\bp\b", "part", rob)
        _, judgement = judged(SET[task_id], {**ans, "rob": rob})
        assert judgement.goal_correct, (task_id, judgement.paths)
    ans = reference("p02_press_it_in_until_it_seats")
    handler = (' else {\n            communicate r to "lead" with "not seated";\n'
               '            fail "the part did not seat";\n        }')
    noisy = ans["rob"].replace("with at most 40 N;", "with at most 40 N" + handler)
    _, judgement = judged(SET["p02_press_it_in_until_it_seats"], {**ans, "rob": noisy})
    assert not judgement.goal_correct
