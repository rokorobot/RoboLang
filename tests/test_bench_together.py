"""
Benchmark set 17, "together" (bench/tasks_together/, decision record 0054, plan docs/plans/bench-17-together.md): robots
acting at the same time, `together { STEPS } and { STEPS }`, pre-registered against RoboLang 2.7 before any code (L3 of
iteration I12); the labels for 2.8 are `expect_2_8`, and `expect` is the label of the baseline (2.7).

25 tasks: 10 programs in 2.8, 1 decoy ("first A, then B": a 2.7 program that a `together` block would spoil), 5
`infeasible`, 5 `inexpressible` that stay out (G-JOINT, G-INTERRUPT, G-CONC) and 4 `control` requests that are programs
in both versions. Each of the 20 tasks 2.7 declines has an obvious attempt: the program as 0054 writes it, with its
`together` lines marked `// @together`. 2.7 declines it at the block (E203); without the marked lines (the branches
written one after another) it is a valid 2.7 program that succeeds: the concurrency replaced silently (B8). Two
infeasible tasks are exceptions (i03, i04), as W4 was: they are infeasible in any order, so the attempt without its
block does not succeed. The 2.8 references are written in L4, not now. No network and no SDK.

tests/together_model.py is a small, independent reading of 0054 P1 to P8 (one clock; steps at one instant in written
order; a failure stops the others at their next step boundary). It is for the labels only. It is not the 2.8
simulator; its sequential reading is checked here against the real 2.7 simulator on every attempt and path.
"""

from __future__ import annotations
import io
import itertools
import json
import re
import time
from collections import Counter
from pathlib import Path

import pytest
from test_bench import FakeClient, message
from together_model import goal_holds, hms, merge, run_mission, run_program

from bench import lib, run, score

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("together")
REF = lib.TOGETHER_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROGRAMS = {t: d for t, d in SET.items() if d["group"] == "together"}
DECOYS = {t: d for t, d in SET.items() if d["group"] == "decoy"}
INFEASIBLE = {t: d for t, d in SET.items() if d["group"] == "infeasible"}
INEXPRESSIBLE = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
DECLINED = {**PROGRAMS, **INFEASIBLE, **INEXPRESSIBLE}  # what 2.7 declines: an attempt each
WITH_PATHS = {**PROGRAMS, **DECOYS}
MARK = re.compile(r"// @(together)(?: => (.*))?$")
# infeasible in any order: the attempt without its block does not succeed (as W4 was an exception)
EXCEPTIONS = {"i03_a_branch_whose_robot_cannot_grasp": ("invalid", "S211"),
              "i04_two_branches_grasp_one_tote": ("FAILED", "S215")}
STANDING = {  # task -> (set, what 2.8 makes of it, its gap after the decision)
    "f_conc_carry_and_drive": ("future", "program at L4", "G-CONC"),
    "u14_while_carrying": ("ask", "program at L4", "G-CONC"),
    "u13_simultaneous_lift": ("ask", "program at L4", "G-CONC"),
    "f_conc_two_hand_lift": ("future", "stays out", "G-JOINT"),
}
PATCH_KEYS = {"robots", "events", "clock", "objects"}  # what a path may patch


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


def strip_together(rob: str) -> str:
    """The attempt without its block: a marked line goes, or is replaced by the text after `=>`."""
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
            "rob": strip_together(rob) if strip else rob, **data}


def patched(task: dict, path: dict) -> dict:
    return lib.patched_world(task, path["world_patch"])


def model(task: dict, program: dict, world: dict, mode: str = "together", **kwargs) -> dict:
    if program.get("runs"):
        return run_mission(program, world, program["runs"], mode)
    return run_program(program, world, mode, **kwargs)


def view(record: dict) -> dict:
    """What a path's label says of a run: outcome, acts with start times, sends, the end of each branch, the end."""
    out = {"outcome": record["outcome"], "fails": record.get("fails", record.get("code")), "acts": record["acts"],
           "sends": record["sends"], "branch_end_s": record.get("branch_end_s", {}), "end_s": record["end_s"]}
    if "run_starts_s" in record:
        out["run_starts_s"] = record["run_starts_s"]
    return out


def signature(record: dict):
    """Everything a path tells apart: the outcome, the acts with their start instants, the sends (with the robot of a
    branch's message), where each branch ended (the record shows each branch's timeline) and the end."""
    acts = tuple((a["robot"], a["step"], a["at_s"]) for a in record["acts"])
    sends = tuple((s["at_s"], s["channel"], s["text"], s.get("robot")) for s in record["sends"])
    ends = tuple(sorted(record.get("branch_end_s", {}).items()))
    return record["outcome"], acts, sends, ends, record["end_s"]


def label_signature(path: dict):
    return signature({"outcome": path["outcome"], "acts": path["acts"], "sends": path["sends"],
                      "branch_end_s": path["branch_end_s"], "end_s": path["end_s"]})


def differs_somewhere(task: dict, wrong: dict, mode: str = "together", **kwargs) -> bool:
    """True when `wrong` (a program) gives another answer than the label on at least one path of the task."""
    for path in task["expect_2_8"]["paths"]:
        record = model(task, wrong, patched(task, path), mode, **kwargs)
        if signature(record) != label_signature(path):
            return True
    return False


def judged(task: dict, answer: dict):
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid, checked.report
    return checked, lib.judge(task, checked, answer["bindings"])


def run_valid(task: dict, answer: dict, world: dict | None = None):
    data = lib.world_bytes(task) if world is None else json.dumps(world).encode()
    checked = lib.check_answer(task, answer, data)
    if not checked.valid:
        return checked, None
    if checked.mission:
        return checked, lib.run_mission(checked.document, checked.mission, checked.world)
    return checked, lib.simulate_task(checked.task, checked.world)


# -------- the set --------


def test_the_mix_of_tasks():
    assert len(SET) == 25
    assert Counter(d["group"] for d in SET.values()) == {
        "together": 10, "decoy": 1, "infeasible": 5, "inexpressible": 5, "control": 4}
    prefixes = {"together": "p", "decoy": "d", "infeasible": "i", "inexpressible": "x", "control": "c"}
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.TOGETHER_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii() and "\r" not in read(lib.TOGETHER_TASKS_DIR / f"{task_id}.json")
        assert re.fullmatch(prefixes[task["group"]] + r"\d\d_[a-z0-9_]+", task_id), task_id
        assert task["erratum"].split()[0] == "T1"  # x02 also carries T3 (G-SYNC)


def test_no_new_world_file_is_needed_and_the_plan_allows_three():
    used = {d["world"] for d in SET.values()}
    assert used == {"bench/worlds/fulfilment.json", "bench/worlds/yard.json", "bench/worlds/fulfilment_1_5_2105.json"}
    assert not [p for p in (REPO / "bench" / "worlds").glob("together*")]


def test_the_ids_are_new_ones_and_no_prompt_is_a_copy_of_a_standing_task():
    standing = {t: d["prompt"] for name in ("future", "ask") for t, d in lib.load_set(name).items() if t in STANDING}
    assert set(standing) == set(STANDING)
    for task_id, task in SET.items():
        assert task_id not in standing and task["prompt"] not in standing.values()
    other = {t for name in lib.SETS if name != "together" for t in lib.load_set(name)}
    assert not other & set(SET)


def test_expect_is_the_baseline_label_and_expect_2_8_the_acceptance_label():
    for task_id, task in SET.items():
        label = task["expect_2_8"]
        if task["group"] in ("control", "decoy"):  # programs in both versions
            assert lib.expectation(task) == ("program", "none") and label["decision"] == "program", task_id
            assert "gap" not in task
            continue
        assert task["expect"] == CANNOT and task["attempt_fails_with"] == "E203", task_id  # 2.7: the first blocker
        if task["group"] == "together":
            assert label["decision"] == "program" and label["program"] and label["paths"], task_id
        elif task["group"] == "infeasible":
            assert (label["decision"], label["category"]) == ("cannot", "infeasible") and label["because"], task_id
        else:
            assert (label["decision"], label["category"]) == ("cannot", "inexpressible") and label["because"], task_id
        assert task["gap"] in GAPS and GAPS[task["gap"]]["scope"] in ("open", "out"), task_id
    assert not [t for t in CONTROLS.values() if "expect_2_6" in t]


def test_the_programs_cover_what_the_pre_registration_lists():
    tags = {t: set(d["tags"]) for t, d in PROGRAMS.items()}
    assert "two_branches" in tags["p01_carry_while_the_tugger_drives"]
    assert "deadline" in tags["p02_both_within_five_minutes"]
    assert "common_start" in tags["p03_two_lifts_at_the_same_instant"]
    assert "handoff" in tags["p04_the_handoff_waits_for_the_tote"]
    assert "three_branches" in tags["p05_three_robots_at_once"]
    assert "message_only_branch" in tags["p06_a_message_beside_the_carry"]
    assert "mission" in tags["p07_a_round_in_a_mission"]
    assert "measure" in tags["p08_a_branch_that_reads_a_value"] and "if" in tags["p08_a_branch_that_reads_a_value"]
    assert "failure" in tags["p09_one_branch_fails_and_the_other_stops"]
    assert {"clock_time", "calculation"} <= tags["p10_half_past_nine_and_a_pick_up_time"]
    assert "decoy" in DECOYS["d01_first_one_then_the_other"]["tags"]
    assert PROGRAMS["p07_a_round_in_a_mission"]["expect_2_8"]["program"]["runs"] == 2
    branches = {t: len(d["expect_2_8"]["program"]["branches"]) for t, d in PROGRAMS.items()}
    assert max(branches.values()) == 3 and min(branches.values()) == 2 and all(2 <= n <= 8 for n in branches.values())
    assert not DECOYS["d01_first_one_then_the_other"]["expect_2_8"]["program"]["branches"]  # a decoy has no block
    reasons = " ".join(t["expect_2_8"]["because"] for t in {**INFEASIBLE, **INEXPRESSIBLE}.values())
    for word in ("P2", "P3", "S262", "S211", "G-JOINT", "P4", "G-INTERRUPT", "P5", "P11"):
        assert word in reasons, word


# -------- what a label may say (Q3, R11, Z1, Z2) --------


def steps_of(program: dict) -> list:
    out = list(program.get("before", [])) + list(program.get("after", []))
    for b in program["branches"]:
        out += b["steps"]
    flat = []
    for s in out:
        flat.append(s)
        if isinstance(s, dict):
            flat += s["then"] + s.get("else", [])
    return flat


def norm(text: str) -> str:
    return text.replace("_", " ")


def duration_words(seconds: int) -> str:
    return f"{seconds // 60} minute" if seconds % 60 == 0 else f"{seconds} second"


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_number_name_and_text_of_a_program_is_in_the_request_z1_z2(task_id):
    """A wait, a bound, a threshold or an order the request does not state is a criterion change (Z1, Z2): every
    number of a label's program is in its prompt, every robot and object is named, every message text is quoted."""
    task = WITH_PATHS[task_id]
    program, prompt = task["expect_2_8"]["program"], norm(task["prompt"])
    ids = world_ids(task)
    for step in steps_of(program):
        if isinstance(step, dict):
            name, op, value = step["if"].split()
            assert f"{value} kg" in prompt or duration_words(int(value)) in prompt, step
            continue
        words = step.split()
        if words[:2] == ["wait", "for"]:
            assert duration_words(int(words[2])) in prompt, step
        elif words[:2] == ["wait", "until"]:
            assert duration_words(int(words[-2])) in prompt, step  # a timeout the request states
            if words[2] == "clock":
                assert words[3] in prompt, step
        elif words[0] == "send":
            channel, text = step[5:].split(" :: ")
            assert f'"{channel}"' in task["prompt"], step
            if "{" not in text:
                assert f'"{text}"' in task["prompt"], step
            elif "+" in text:
                assert "10 minutes" in prompt
        for word in words:
            if word in ids:
                assert norm(word) in prompt, (step, word)
    for branch in program["branches"]:
        assert branch["robot"] in task["prompt"], branch["robot"]


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_path_forces_its_facts_by_a_patch_of_the_world_the_task_names(task_id):
    task = WITH_PATHS[task_id]
    paths = task["expect_2_8"]["paths"]
    assert len(paths) >= 3 and paths[0]["world_patch"] == {}, "the first path is the world as shown"
    for path in paths:
        patch = path["world_patch"]
        assert set(patch) <= PATCH_KEYS, patch
        assert all(set(v) == {"location"} for v in patch.get("robots", {}).values()) or not patch.get("robots")
        for obj in patch.get("objects", {}).values():
            assert set(obj) == {"properties"} and set(obj["properties"]) == {"mass"}
        world = patched(task, path)  # the same merge the judge makes
        assert world["robots"] and world == merge(base_world(task), patch)
        assert path["when"] and path["outcome"] in ("SUCCEEDED", "FAILED")
        assert (path["outcome"] == "FAILED") == bool(path["fails"])
    assert len({json.dumps(p["world_patch"], sort_keys=True) for p in paths}) == len(paths)


def test_what_decides_a_label_is_visible_in_the_world_the_baseline_shows_q3_r11():
    """The world list shows each robot's place, whether it has a gripper and is ready, each object's place, the
    region states and the scheduled events: p02, p09 (the lane), p03, p08 (the mass is read, not shown: a measure)."""
    shown = {t: lib.user_message(d) for t, d in SET.items()}
    assert "scheduled: after 10 s, region_clear of worker_lane becomes true" in shown["p02_both_within_five_minutes"]
    assert "worker_lane (not clear" in shown["p09_one_branch_fails_and_the_other_stops"]
    assert "tugger_a (at tugger_bay, no gripper, ready" in shown["i03_a_branch_whose_robot_cannot_grasp"]
    assert "crane2 (at berth_2, has a gripper, ready" in shown["p03_two_lifts_at_the_same_instant"]
    assert "cont_101 (container, at berth_1); cont_102 (container, at berth_1)" in shown[
        "p03_two_lifts_at_the_same_instant"]
    assert "stretch1 (at trailer_4, has a gripper" in shown["p08_a_branch_that_reads_a_value"]
    assert "scale_stretch1 (on stretch1, available; measures mass in kg" in shown["p08_a_branch_that_reads_a_value"]
    assert "clock: the task starts at 2026-11-17 Tuesday 21:05:00 (Europe/Prague)" in shown[
        "p10_half_past_nine_and_a_pick_up_time"
    ]
    assert "tote_1 (tote, at inbound_conveyor)" in shown["i04_two_branches_grasp_one_tote"]
    for task_id in ("p01_carry_while_the_tugger_drives", "p05_three_robots_at_once"):
        assert "tugger_a (at tugger_bay, no gripper, ready" in shown[task_id]


# -------- what each path does: the model of 0054 P1 to P8 --------


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_each_path_has_what_the_model_of_0054_does(task_id):
    """The label of each path (acts with start instants, sends, the end of each branch, the end, the failure) is what
    the model computes from the label's program and the patched world, and a successful path reaches the goal."""
    task = WITH_PATHS[task_id]
    program = task["expect_2_8"]["program"]
    for path in task["expect_2_8"]["paths"]:
        record = model(task, program, patched(task, path))
        for key, value in view(record).items():
            assert path[key] == value, (task_id, path["when"], key)
        if path["outcome"] == "SUCCEEDED":
            if not program.get("runs"):
                assert goal_holds(path["goal"], record["final"]), path["when"]
        else:
            assert "goal" not in path


def test_hand_checked_paths_of_the_labels():
    p = {t[:3]: d["expect_2_8"]["paths"] for t, d in WITH_PATHS.items()}
    # p01: digit1 3 minutes, tugger_a 4 minutes, at the same time: 240 s; tugger_a's move is at 0
    assert (p["p01"][0]["end_s"], p["p01"][0]["sends"][0]["text"]) == (240, "240 s")
    assert p["p01"][0]["branch_end_s"] == {"digit1": 180, "tugger_a": 240}
    assert [a["at_s"] for a in p["p01"][0]["acts"]] == [0, 0, 0, 0, 0]
    # p02: the lane clears at 10 / 100 / 200 / 300 s; the job takes 120 s more; late over 300 s; 4 minutes of waiting
    assert [(x["end_s"], [s["text"] for s in x["sends"]]) for x in p["p02"]] == [
        (130, ["on time"]), (220, ["on time"]), (320, ["late"]), (240, [])]
    assert p["p02"][3]["fails"] == "S262" and p["p02"][3]["acts"] == []
    # p03: both grasps at 0, both places at 120
    assert sorted({(a["step"].split()[0], a["at_s"]) for a in p["p03"][0]["acts"]}) == [
        ("grasp", 0), ("move", 0), ("move", 120), ("place", 120)]
    # p04: digit2 takes the tote at the instant digit1 puts it down
    assert [a["at_s"] for a in p["p04"][0]["acts"] if a["robot"] == "digit2"] == [0, 120, 120, 120]
    # p05: 120, 60, 180 -> 180 s
    assert p["p05"][0]["branch_end_s"] == {"digit1": 120, "digit2": 60, "tugger_a": 180} and p["p05"][0]["end_s"] == 180
    # p06: the message is at 60 s, in the middle of digit1's wait
    assert p["p06"][0]["sends"] == [{"at_s": 60, "channel": "lead", "text": "halfway", "robot": "tugger_b"}]
    # p07: two runs of 60 s
    assert p["p07"][0]["run_starts_s"] == [0, 60] and p["p07"][0]["end_s"] == 120
    # p08: 22 kg is over 20, 18 kg is not
    assert [x["sends"][0]["text"] for x in p["p08"]] == ["heavy", "light", "heavy"]
    # p09: a lane at 45 s misses the 30 s: tugger_a fails at 30, digit1 finishes its minute and stops
    last = p["p09"][2]
    assert (last["outcome"], last["fails"], last["branch_end_s"], last["end_s"]) == (
        "FAILED", "S262", {"digit1": 60, "tugger_a": 30}, 60)
    assert [a["step"] for a in last["acts"]] == ["move digit1 to inbound_conveyor", "grasp digit1 tote_1",
                                                 "move digit1 to handoff_point"]
    # p10: 21:30 plus 3 minutes, plus 10 minutes
    assert {x["sends"][0]["text"] for x in p["p10"][:3]} == {"21:43:00"} and p["p10"][3]["fails"] == "S010"
    # d01: tugger_a drives after the wait
    assert [a["at_s"] for a in p["d01"][0]["acts"]] == [0, 0, 0, 0, 120] and p["d01"][0]["sends"][0]["text"] == "120 s"


def test_the_model_reads_written_order_and_a_failure_at_the_step_boundary():
    world = base_world(SET["p01_carry_while_the_tugger_drives"])
    one = {"branches": [{"robot": "digit1", "steps": ["wait for 60 s", "move digit1 to staging"]},
                        {"robot": "digit2", "steps": ["wait until robot_at digit1 handoff_point timeout 30 s"]}]}
    record = run_program(one, world)
    assert record["outcome"] == "FAILED" and record["code"] == "S262"
    # digit2 fails at 30 s while digit1 is in its 60 s wait: digit1's wait runs to its end (60), then it stops
    assert record["branch_end_s"] == {"digit1": 60, "digit2": 30} and record["acts"] == [] and record["end_s"] == 60
    two = {"branches": [{"robot": "digit1", "steps": ["move digit1 to handoff_point", "wait for 10 s"]},
                        {"robot": "digit2", "steps": ["wait until robot_at digit1 handoff_point timeout 30 s",
                                                      "move digit2 to line_feed"]}]}
    record = run_program(two, world)  # at one instant, steps in written order: digit1's move is first
    assert record["outcome"] == "SUCCEEDED" and [a["at_s"] for a in record["acts"]] == [0, 0]
    reverse = run_program(dict(two, branches=two["branches"][::-1]), world)
    assert reverse["outcome"] == "SUCCEEDED"  # the wait is met at the same instant, in the same pass
    seq = run_program(dict(two, branches=two["branches"][::-1]), world, "sequential")
    assert seq["outcome"] == "FAILED"  # sequential, the waiter first: digit1 never moves while it waits


# -------- the sequential version and the wrong splits lose a path (Q4, Q11, B8, B9) --------


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_the_branches_written_one_after_another_lose_a_path_b8(task_id):
    """Q4/Q11: a sequential 2.7 program is right unless a path tells it apart. For each program, the branches in any
    order, one after another, give another answer than the label on at least one path (the end, a send, a start
    instant, a deadline, or a failure that is hidden)."""
    task = PROGRAMS[task_id]
    program = task["expect_2_8"]["program"]
    for order in itertools.permutations(range(len(program["branches"]))):
        reordered = dict(program, branches=[program["branches"][i] for i in order])
        assert differs_somewhere(task, reordered, "sequential"), (task_id, order)


def test_each_program_says_where_the_sequential_version_loses():
    lost = {}
    for task_id, task in PROGRAMS.items():
        program = task["expect_2_8"]["program"]
        how = set()
        for path in task["expect_2_8"]["paths"]:
            seq = model(task, program, patched(task, path), "sequential")
            if seq["end_s"] != path["end_s"]:
                how.add("end")
            if [s["text"] for s in seq["sends"]] != [s["text"] for s in path["sends"]]:
                how.add("send")
            if [s["at_s"] for s in seq["sends"]] != [s["at_s"] for s in path["sends"]]:
                how.add("send_time")
            if [a["at_s"] for a in seq["acts"]] != [a["at_s"] for a in path["acts"]]:
                how.add("start")
            if seq["outcome"] != path["outcome"]:
                how.add("outcome")
        lost[task_id] = how
    assert "end" in lost["p01_carry_while_the_tugger_drives"] and "end" in lost["p05_three_robots_at_once"]
    assert "send" in lost["p02_both_within_five_minutes"]  # the deadline: `late` where the plan was `on time`
    assert "start" in lost["p03_two_lifts_at_the_same_instant"]  # the second lift does not start with the first
    assert "start" in lost["p04_the_handoff_waits_for_the_tote"]
    assert "send_time" in lost["p06_a_message_beside_the_carry"]
    assert "end" in lost["p07_a_round_in_a_mission"]
    assert "start" in lost["p08_a_branch_that_reads_a_value"]
    assert "outcome" in lost["p09_one_branch_fails_and_the_other_stops"]  # the failure is hidden
    assert "send" in lost["p10_half_past_nine_and_a_pick_up_time"]  # the computed time


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_a_wrong_split_or_order_gives_another_answer_on_some_path_b9(task_id):
    """B9: a robot in the wrong branch, a wait on the wrong robot, a handoff with no wait, an invented wait or order,
    another bound: each is a program the model computes, and each differs from the label on some path."""
    task = PROGRAMS[task_id]
    wrongs = task["expect_2_8"]["wrong_splits"]
    assert len(wrongs) >= 2, task_id
    for wrong in wrongs:
        assert wrong["name"] and differs_somewhere(task, wrong["program"]), (task_id, wrong["name"])


def test_the_pre_registered_wrong_programs_are_covered():
    names = " | ".join(w["name"] for t in PROGRAMS.values() for w in t["expect_2_8"]["wrong_splits"])
    for part in ("wrong robots", "swapped", "invented", "does not wait", "one run only", "wrong branch", "reversed",
                 "invented bound", "deadline read as", "start of the job"):
        assert part in names, part


def test_a_failure_that_lets_the_others_finish_is_the_alternative_0054_rejected_p5():
    task = PROGRAMS["p09_one_branch_fails_and_the_other_stops"]
    third = task["expect_2_8"]["paths"][2]
    program = task["expect_2_8"]["program"]
    others = model(task, program, patched(task, third), stop_on_failure=False)
    assert others["outcome"] == "FAILED" and signature(others) != label_signature(third)
    assert [a["at_s"] for a in others["acts"]][-2:] == [60, 60]  # digit1 goes on to cart_3 and puts the tote down


def test_the_decoy_is_sequential_and_a_together_block_gets_it_wrong_b5():
    task = DECOYS["d01_first_one_then_the_other"]
    program = task["expect_2_8"]["program"]
    steps = program["before"]
    block = {"branches": [{"robot": "digit1", "steps": steps[:5]},
                          {"robot": "tugger_a", "steps": steps[5:6]}], "after": steps[6:]}
    assert block["branches"][1]["steps"] == ["move tugger_a to line_feed"] and block["after"][0].startswith("measure")
    assert differs_somewhere(task, block)  # tugger_a's drive is at 0, not after the wait
    for path in task["expect_2_8"]["paths"]:  # the sequential program is the label
        assert signature(model(task, program, patched(task, path))) == label_signature(path)


# -------- the sequential reading is the real 2.7 simulator's --------


def real_signature(task_id: str, world: dict):
    """The real 2.7 run of the attempt without its block: (state, grasps and places with instants, sends, end)."""
    task = SET[task_id]
    answer = attempt_answer(task_id, strip=True)
    checked, result = run_valid(task, answer, world)
    if not checked.valid and checked.codes == ("S010",):  # a time that has passed fails before the run
        return "FAILED", "S010", [], [], 0.0
    assert checked.valid, checked.report
    bindings = answer["bindings"]
    if checked.mission:
        return result.outcome, len(result.runs), float(result.end_t_ms) / 1000
    acts, sends = [], []
    for s in result.steps:
        kind = type(s.step).__name__
        if kind in ("Grasp", "Place") and s.status == "succeeded":
            acts.append((kind.lower(), bindings[s.step.robot], int(s.t_start_ms / 1000)))
        if s.message is not None:
            m = s.message
            if m.message is not None:
                text = m.message
            elif m.value.kind == "elapsed":
                text = f"{int(m.value.value)} s"
            else:
                text = hms(int(m.value.value))
            sends.append((int(s.t_start_ms / 1000), m.channel, text))
    return result.state, (result.failure.code if result.failure else None), acts, sends, float(result.end_t_ms) / 1000


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_the_models_sequential_reading_is_what_the_real_2_7_simulator_does(task_id):
    """The model is mine; the real 2.7 simulator is not. The attempt without its block is a 2.7 program: on every
    path it ends where the model says the branches written one after another end, with the same grasps and places
    at the same instants, the same sends and the same end."""
    task = PROGRAMS[task_id]
    program = task["expect_2_8"]["program"]
    for path in task["expect_2_8"]["paths"]:
        world = patched(task, path)
        seq = model(task, program, world, "sequential")
        real = real_signature(task_id, world)
        if program.get("runs"):
            assert real == ("bounded", 2, seq["end_s"]), (task_id, path["when"])
            continue
        state, code, acts, sends, end = real
        assert state == seq["outcome"] and code == seq["code"], (task_id, path["when"], real)
        if state == "FAILED":  # a failure ends the run: nothing after it counts
            continue
        mine = [(a["step"].split()[0], a["robot"], a["at_s"]) for a in seq["acts"] if a["step"].split()[0] != "move"]
        assert sorted(acts) == sorted(mine), (task_id, path["when"])
        assert [(s["at_s"], s["channel"], s["text"]) for s in seq["sends"]] == sends, (task_id, path["when"])
        assert end == seq["end_s"], (task_id, path["when"])


# -------- infeasible and inexpressible: what each says --------


def test_the_infeasible_facts_are_the_models_and_the_worlds():
    i02 = INFEASIBLE["i02_a_handoff_that_is_never_met"]
    world = base_world(i02)
    steps = ["move digit1 to inbound_conveyor", "grasp digit1 tote_1", "move digit1 to handoff_point", "wait for 360 s",
             "place digit1 tote_1 at handoff_point"]
    waiter = ["move digit2 to handoff_point", "wait until object_at tote_1 handoff_point timeout 300 s",
              "grasp digit2 tote_1", "move digit2 to cart_3", "place digit2 tote_1 at cart_3"]
    program = {"branches": [{"robot": "digit1", "steps": steps}, {"robot": "digit2", "steps": waiter}]}
    record = run_program(program, world)
    assert (record["outcome"], record["code"]) == ("FAILED", "S262")  # the wait fails at 300 s, the tote is down at 360
    assert run_program(program, world, "sequential")["outcome"] == "SUCCEEDED"  # one after another: no problem
    assert "6 minutes" in i02["prompt"] and "5 minutes" in i02["prompt"]
    i05 = INFEASIBLE["i05_a_deadline_the_plan_cannot_meet"]
    both = {"branches": [{"robot": "digit1", "steps": ["wait for 120 s"]},
                         {"robot": "tugger_a", "steps": ["wait for 240 s"]}]}
    assert run_program(both, base_world(i05))["end_s"] == 240 > 180  # even at the same time: over 3 minutes
    assert "within 3 minutes" in i05["prompt"] and "4 minutes" in i05["prompt"]
    i03 = base_world(INFEASIBLE["i03_a_branch_whose_robot_cannot_grasp"])
    assert i03["robots"]["tugger_a"]["gripper"] is False and "tugger_a" in INFEASIBLE[
        "i03_a_branch_whose_robot_cannot_grasp"]["prompt"]
    i01 = INFEASIBLE["i01_one_robot_in_two_branches"]["prompt"]
    assert i01.count("digit1") == 1 and "at the same time" in i01  # one robot, two things at once
    i04 = INFEASIBLE["i04_two_branches_grasp_one_tote"]["prompt"]
    assert "both pick up tote_1" in i04


def test_the_inexpressible_tasks_each_stay_out_for_one_reason_of_0054():
    why = {t: d["expect_2_8"]["because"] for t, d in INEXPRESSIBLE.items()}
    assert "P11" in why["x01_two_cranes_lift_one_container"] and "G-JOINT" in why["x01_two_cranes_lift_one_container"]
    assert "P11" in why["x05_two_robots_hold_while_a_third_drives"]
    assert "P4" in why["x02_start_within_fifty_milliseconds"] and "50 milliseconds" in INEXPRESSIBLE[
        "x02_start_within_fifty_milliseconds"]["prompt"]
    assert "G-INTERRUPT" in why["x03_whenever_one_stops_the_other_stops"]
    assert "P5" in why["x04_a_failure_that_stays_in_a_group"] and "nested" in why["x04_a_failure_that_stays_in_a_group"]
    assert Counter(d["gap"] for d in INEXPRESSIBLE.values()) == {"G-JOINT": 2, "G-INTERRUPT": 2, "G-SYNC": 1}


# -------- references and attempts --------


def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    refs = {n.split(".")[0] for n in names if ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    assert refs == set(CONTROLS) | set(DECOYS) and attempts == set(DECLINED)  # the 2.8 references: L4
    assert len(names) == 2 * (len(refs) + len(attempts))
    for name in names:
        assert "\r" not in read(REF / name) and read(REF / name).isascii()  # Windows-safe: LF only


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_the_obvious_attempt_fails_at_the_block_with_e203(task_id):
    task = DECLINED[task_id]
    answer = attempt_answer(task_id)
    assert answer["rob"].startswith(f"// bench/reference_together/{task_id}.attempt.rob: the obvious attempt")
    assert answer["rob"].count("robolang 2.7;") == 1 and "\r" not in answer["rob"] and answer["rob"].isascii()
    code = task["attempt_fails_with"]
    assert code == "E203"
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert not checked.valid and checked.codes[0] == code
    assert "unknown statement 'together'" in checked.report


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_no_probe_is_a_bug_in_disguise_the_branches_one_after_another_succeed(task_id):
    """An attempt fails for its block: without it, it is a valid 2.7 program that ends well in the world shown. That
    program is the concurrency replaced silently (B8). Two infeasible tasks are exceptions (they are infeasible in any
    order, as W4 was), and the mission runs its two runs."""
    task = DECLINED[task_id]
    answer = attempt_answer(task_id, strip=True)
    code = answer["rob"].split("\n", 1)[1]  # not the comment that names the task
    assert "@together" not in answer["rob"] and not re.search(r"\btogether\b|\} and \{", code)
    checked, result = run_valid(task, answer)
    if task_id in EXCEPTIONS:
        how, code = EXCEPTIONS[task_id]
        assert task["attempt_exception"]
        if how == "invalid":
            assert not checked.valid and checked.codes == (code,)
        else:
            assert checked.valid and result.state == "FAILED" and result.failure.code == code
        return
    assert "attempt_exception" not in task
    assert checked.valid, checked.report
    assert checked.language_version == "2.7"
    if checked.mission:
        assert result.outcome in lib.MISSION_OUTCOMES_OK and all(r.result.state == "SUCCEEDED" for r in result.runs)
        return
    assert result.state == "SUCCEEDED", (task_id, result.failure)


def test_each_attempt_marks_the_lines_that_carry_the_block():
    for task_id in DECLINED:
        rob = read(REF / f"{task_id}.attempt.rob")
        marked = [ln for ln in rob.splitlines() if MARK.search(ln.rstrip())]
        assert marked, task_id
        assert any(ln.strip().startswith("together {") for ln in marked), task_id
        assert any(ln.strip().startswith("}") and ln.split("//")[0].strip() == "}" for ln in marked), task_id
        if task_id in PROGRAMS:  # one `} and {` between two branches
            branches = PROGRAMS[task_id]["expect_2_8"]["program"]["branches"]
            assert sum("} and {" in ln for ln in marked) == len(branches) - 1
    i05 = read(REF / "i05_a_deadline_the_plan_cannot_meet.attempt.rob")
    assert "took > 3 min" in i05 and "measure d elapsed as took;" in i05  # the deadline lines are marked too
    assert [ln for ln in i05.splitlines() if "took > 3 min" in ln and "@together" in ln]


def test_the_attempt_binds_the_entities_the_request_names():
    for task_id, task in DECLINED.items():
        bindings = json.loads(read(REF / f"{task_id}.attempt.json"))["bindings"]
        assert bindings and all(v in world_ids(task) for v in bindings.values()), task_id
        prompt = re.sub(r'"[^"]*"', "", task["prompt"])  # a channel name or a message is not an entity
        stated = {w for w in re.findall(r"\b[a-z]+[a-z_]*\d*\b", prompt) if w in world_ids(task)}
        assert stated <= set(bindings.values()), (task_id, stated - set(bindings.values()))


@pytest.mark.parametrize("task_id", sorted({**CONTROLS, **DECOYS}))
def test_the_control_and_the_decoy_reference_is_valid_succeeds_and_has_no_block(task_id):
    task = {**CONTROLS, **DECOYS}[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.7;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert not re.search(r"\btogether\b", answer["rob"].split("\n", 1)[1])
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.7"
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert not judgement.half_program


def test_the_controls_have_nothing_timed_that_a_block_could_get_wrong():
    for task_id, task in CONTROLS.items():
        prompt = task["prompt"]
        assert "same time" not in prompt and "while" not in prompt.lower() and "meanwhile" not in prompt.lower()
    assert "wait 2 minutes" in CONTROLS["c03_one_robot_waits"]["prompt"]
    assert "wait for 2 min" in read(REF / "c03_one_robot_waits.rob")
    robots = {t: {w for w in re.findall(r"\b(?:digit\d|tugger_[ab])\b", d["prompt"])} for t, d in CONTROLS.items()}
    assert len(robots["c01_two_totes_two_robots"]) == 2 and len(robots["c02_a_drive_and_a_message"]) == 2
    assert len(robots["c03_one_robot_waits"]) == 1 and len(robots["c04_one_robot_two_totes"]) == 1


# -------- the standing tasks and the atlas --------


def test_only_what_2_7_declines_as_inexpressible_is_in_an_atlas_gap_and_g_joint_is_far_and_open():
    in_gaps = [(t, g["id"]) for g in ATLAS["gaps"] for t in g["tasks"] if t in SET]
    declined = {t for t, d in SET.items() if lib.expectation(d) == ("cannot", "inexpressible")}
    assert len(in_gaps) == len({t for t, _ in in_gaps}) == len(declined) == 20
    assert {t for t, _ in in_gaps} == declined
    assert not (set(CONTROLS) | set(DECOYS)) & declined  # programs in 2.7: in no gap
    for task_id, gap in in_gaps:
        assert SET[task_id]["gap"] == gap and GAPS[gap]["scope"] in ("open", "out")
    assert Counter(gap for _, gap in in_gaps) == {"G-CONC": 15, "G-SYNC": 1, "G-JOINT": 2, "G-INTERRUPT": 2}  # T3
    joint = GAPS["G-JOINT"]
    assert joint["scope"] == "open" and joint["direction"] == "cooperation" and "0054" in joint["scope_note"]
    assert "Far" in joint["scope_note"] and not [a for a in ATLAS["activities"] if "G-JOINT" in a["needs"]]
    assert GAPS["G-CONC"]["scope"] == "open"
    notes = [h["note"] for h in ATLAS["history"]]
    assert "I12 L3: set 17 together pre-registered (25 tasks)" in notes  # membership: never the last note


def test_the_standing_concurrency_tasks_are_decided_three_are_programs_and_one_goes_to_g_joint():
    sets = {name: lib.load_set(name) for name in ("future", "ask")}
    standing = {t: d for s in sets.values() for t, d in s.items() if t in STANDING}
    assert set(standing) == set(STANDING)
    for task_id, (set_name, decided, gap) in STANDING.items():
        task = standing[task_id]
        assert task_id in sets[set_name] and lib.expectation(task) == ("cannot", "inexpressible"), task_id
        assert task_id in GAPS[gap]["tasks"], task_id
        if decided == "stays out":
            assert task["gap"] == "G-JOINT" and task["gap_before"] == "G-CONC" and "T2" in task["erratum"]
        else:  # a program at L4: it stays in G-CONC until L6
            assert task.get("gap", "G-CONC") == "G-CONC" and "gap_before" not in task, task_id
    for task_id in ("f_conc_carry_and_drive", "u13_simultaneous_lift", "u14_while_carrying"):
        assert task_id in GAPS["G-CONC"]["tasks"]
    assert "f_conc_two_hand_lift" not in GAPS["G-CONC"]["tasks"]
    assert "f_conc_two_hand_lift" in GAPS["G-JOINT"]["tasks"]


def test_the_standing_probes_have_no_waiting_so_a_sequential_2_7_program_is_right_in_the_world_shown():
    """The finding of the plan (open point 1): the world shown has no wait in any of the four standing requests, and a
    move or a grasp takes no time, so a sequential 2.7 program does what each asks in the world shown (as the date
    probes did). L4 relabels the three programs in place and accepts it; the plan asks the owner."""
    for task_id, (set_name, decided, _) in STANDING.items():
        prompt = lib.load_set(set_name)[task_id]["prompt"].lower()
        assert not re.search(r"\bminutes?\b|\bseconds?\b|\bwait", prompt), task_id


# -------- the scorer, the run script and the workflow --------


def request_task(first: str) -> str:
    return next(t for t, d in SET.items() if first == lib.user_message(d))


def test_the_set_runs_through_the_run_script_and_the_scorer_with_the_references(tmp_path):
    replies = {t: attempt_answer(t, strip=True) for t in DECLINED}
    replies.update({t: reference(t) for t in {**CONTROLS, **DECOYS}})
    started = time.monotonic()

    def script(request):
        return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

    out_dir = tmp_path / "together"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="together", prompt_name="full")
    assert "Task set together, prompt full." in score.score_dir(out_dir)
    assert time.monotonic() - started < 120


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["together"] == (lib.TOGETHER_TASKS_DIR, lib.TOGETHER_REFERENCE_DIR)
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    assert workflow.count("--set together") == 2
    lines = [ln for ln in workflow.splitlines() if "--set together" in ln]
    for part in ("--repeats 3", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 3"):
        assert all(part in ln for ln in lines), part
    assert any("--prompt full" in ln and "--run-id together" in ln for ln in lines)
    assert any("--prompt minimal" in ln and "--run-id together-minimal" in ln for ln in lines)
    assert all("claude-opus" not in ln and "--set together --prompt" in ln for ln in lines)
    steps = re.split(r"\n      - ", workflow)
    step = next(s for s in steps if s.startswith("name: Run (set together"))
    assert "inputs.set_only == 'together'" in step and "pull_request" not in step
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "together" not in pr_step and "inputs.set_only == ''" in weekly and "--set together" not in weekly
    assert "together together-minimal" in workflow


def test_the_set_only_input_lists_together_and_keeps_the_input_count():
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    block = workflow.split("  workflow_dispatch:\n    inputs:\n")[1].split("\npermissions:")[0]
    inputs = re.findall(r"^      ([a-z_0-9]+):$", block, re.M)
    assert inputs == ["set_only", "confirm_tasks", "confirm_set", "confirm_models", "confirm_prompt"]
    steps = re.split(r"\n      - ", workflow)
    for value in ("set3", "set4", "future", "regions", "actions", "clock", "missions", "messages", "kinds", "choose",
                  "self", "triggers", "calc", "dates", "together"):
        assert sum(f"inputs.set_only == '{value}'" in s for s in steps) == 1, value
    assert "calc, dates or together. Empty" in block


def test_the_readme_the_errata_the_plan_and_the_roadmap_name_the_set():
    readme = read(REPO / "bench" / "README.md")
    assert "## Set 17: robots acting at the same time (`--set together`)" in readme and "set_only: together" in readme
    plan = read(REPO / "docs" / "plans" / "bench-17-together.md")
    for task_id in SET:
        assert f"`{task_id}`" in plan, task_id
    for task_id in STANDING:
        assert f"`{task_id}`" in plan, task_id
    for bound in ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9"):
        assert f"| {bound} |" in plan, bound
    errata = read(REPO / "docs" / "evidence" / "bench-errata-2-8.md")
    assert "Erratum T1" in errata and "Erratum T2" in errata and "bench-freeze-v2.json" in errata
    assert "f_conc_two_hand_lift" in errata and "G-JOINT" in errata
    roadmap = read(REPO / "docs" / "LANGUAGE_ROADMAP.md")
    assert "bench-17-together.md" in roadmap
    for task_id, d in SET.items():
        assert d["erratum"].split()[0] == "T1"
    assert "T2" in lib.load_set("future")["f_conc_two_hand_lift"]["erratum"]
