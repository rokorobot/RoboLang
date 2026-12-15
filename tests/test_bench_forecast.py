"""
Benchmark set 21, "forecast" (bench/tasks_forecast/, decision record 0058, plan docs/plans/bench-21-forecast.md):
`measure r charge_needed to L [via A, B, ...] as NAME;` and `measure r runtime_left as NAME;`, pre-registered against
RoboLang 2.11 before any code (L3 of iteration I16). `expect` is the scored 2.11 baseline label; the label for 2.12 is
`expect_2_12`. L4 moves it to `expect` and keeps the old one as `expect_2_11`, as sets 10 to 20 did.

24 tasks: 10 programs in 2.12, 1 decoy (a threshold on the charge now that the request states), 3 `infeasible`, 6
`inexpressible` that stay out (a chance of success, a person's likely movement, the energy for a press, a live
forecast, a predicted need, a plan checked with a model) and 4 `control` requests that are programs in both versions.
Each of the 19 tasks 2.11 declines has an obvious attempt: the program as 0058 writes it, in a `robolang 2.11;` file,
with the forecast lines marked `// @forecast`. 2.11 rejects it at its first forecast word; without the marked lines it
is a valid 2.11 program that succeeds: the forecast dropped silently (B8). No exception. No network and no SDK.

tests/forecast_model.py is a small, independent reading of 0058 P1 to P8 over every path. It is for the labels only.
"""

from __future__ import annotations
import io
import json
import re
from collections import Counter
from pathlib import Path

import pytest
from forecast_model import ModelError, decide, goal_triples, merge_world, run_program, signature
from test_bench import FakeClient, message

from bench import lib, run, score

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("forecast")
REF = lib.FORECAST_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROGRAMS = {t: d for t, d in SET.items() if d["group"] == "forecast"}
DECOYS = {t: d for t, d in SET.items() if d["group"] == "decoy"}
INFEASIBLE = {t: d for t, d in SET.items() if d["group"] == "infeasible"}
INEXPRESSIBLE = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
DECLINED = {**PROGRAMS, **INFEASIBLE, **INEXPRESSIBLE}  # what 2.11 declines: an attempt each
WITH_PATHS = {**PROGRAMS, **DECOYS}
MARK = re.compile(r"// @forecast$")
GAP_OF = {**dict.fromkeys(PROGRAMS, "G-PREDICT"), **dict.fromkeys(INFEASIBLE, "G-PREDICT"),
          "x01_only_if_you_are_sure_the_carry_succeeds": "G-OUTCOME",
          "x02_if_a_person_is_likely_to_step_in": "G-INTENT",
          "x03_the_charge_for_a_press": "G-ENERGY", "x04_go_back_the_moment_you_will_not_make_it": "G-ENERGY",  # D4
          "x05_carry_it_before_she_needs_it": "G-INTENT", "x06_check_the_plan_with_a_model_first": "G-OUTCOME"}
STANDING = {  # the standing G-PREDICT tasks: task -> (set, what 2.12 makes of it, its gap after the decision)
    "f_pred_will_the_charge_last": ("future", "program at L4", "G-PREDICT"),
    "x03_minutes_until_empty": ("self", "program at L4", "G-PREDICT"),
    "x04_if_you_will_not_make_it_back": ("self", "program at L4", "G-PREDICT"),
    "f_pred_press_only_if_it_will_succeed": ("future", "stays out", "G-OUTCOME"),
    "x05_stop_when_the_chance_of_success_drops": ("interrupt", "stays out", "G-OUTCOME"),
    "f_pred_wait_if_a_person_will_step_in": ("future", "stays out", "G-INTENT"),
    "x05_if_the_worker_is_about_to_reach": ("people", "stays out", "G-INTENT"),
}
CODES = {"S261", "S262"}  # the codes a path may fail with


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


def strip_forecast(rob: str) -> str:
    """The attempt without its forecast: every marked line goes."""
    return "\n".join(ln for ln in rob.splitlines() if not MARK.search(ln.rstrip())) + "\n"


def attempt_answer(task_id: str, strip: bool = False) -> dict:
    rob = read(REF / f"{task_id}.attempt.rob")
    data = json.loads(read(REF / f"{task_id}.attempt.json"))
    return {"decision": "program", "category": "none", "reason": "an attempt", "entities": [],
            "rob": strip_forecast(rob) if strip else rob, **data}


def label(task: dict) -> dict:
    return task["expect_2_12"]


def model_world(task: dict, patch: dict | None = None) -> dict:
    """The label's hidden world (the notes) with one path's patch, in the model's shape."""
    notes = label(task)["world_2_12"]
    robots = {r: {"charge": (None if v is None else v), "location": loc} for r, (v, loc) in {
        **{r: (v, LOCS[r]) for r, v in notes["charge"].items()}, "spot3": (None, "aisle_c")}.items()}
    base = {"robots": robots, "forecast": json.loads(json.dumps(notes["forecast"]))}
    return merge_world(base, patch)


LOCS = {"spot1": "gate", "spot2": "aisle_b", "spot3": "aisle_c", "carrier1": "dock_1", "carrier2": "dock_2",
        "arm1": "bench_1"}


def model(task: dict, program: dict, path: dict) -> dict:
    return run_program(program, model_world(task, path["world_patch"]))


def differs_somewhere(task: dict, wrong: dict) -> bool:
    for path in label(task)["paths"]:
        expected = signature(model(task, label(task)["program"], path))
        try:
            record = model(task, wrong, path)
        except ModelError:
            return True
        if signature(record) != expected:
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
        "forecast": 10, "decoy": 1, "infeasible": 3, "inexpressible": 6, "control": 4}
    prefixes = {"forecast": "p", "decoy": "d", "infeasible": "i", "inexpressible": "x", "control": "c"}
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.FORECAST_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii() and "\r" not in read(lib.FORECAST_TASKS_DIR / f"{task_id}.json")
        assert re.fullmatch(prefixes[task["group"]] + r"\d\d_[a-z0-9_]+", task_id), task_id
        assert task["erratum"] == "D1" and task["world"] == "bench/worlds/forecast_site.json"


def test_the_world_is_a_1_12_copy_of_interrupt_site_with_no_duration_and_a_charge_for_arm1():
    shown = base_world(next(iter(SET.values())))
    assert shown["world_schema_version"] == "1.12" and "forecast" not in json.dumps(shown)  # nothing hidden is shown
    source = json.loads(read(REPO / "bench" / "worlds" / "interrupt_site_1_12.json"))
    for robot in source["robots"].values():
        robot.pop("durations", None)
    source["robots"]["arm1"]["charge"] = {"value": "85", "unit": "%", "uncertainty": "1"}
    assert shown == source
    assert shown["events"] == [] and not shown.get("charge_events") and not shown.get("messages")
    assert "charge" not in shown["robots"]["spot3"]
    assert all("charge" in shown["robots"][r] for r in LOCS if r != "spot3")
    assert len(list((REPO / "bench" / "worlds").glob("forecast*"))) == 1
    for task_id, task in SET.items():
        seen = lib.user_message(task).split("Request:")[0]
        assert "forecast" not in seen and "charge_needed" not in seen and "runtime_left" not in seen, task_id
        assert "scheduled" not in seen, task_id
    assert "spot3 (at aisle_c, no gripper, ready, max speed 1.2 m/s" in lib.user_message(
        INFEASIBLE["i01_a_robot_with_no_forecast"]) and "charge unknown)" in lib.user_message(
        INFEASIBLE["i01_a_robot_with_no_forecast"])


def test_the_ids_are_new_and_no_prompt_is_a_copy_of_a_standing_task():
    standing = {t: lib.load_set(name)[t]["prompt"] for t, (name, _, _) in STANDING.items()}
    assert len(standing) == 7
    for task_id, task in SET.items():
        assert task_id not in standing and task["prompt"] not in standing.values()
    other = {t for name in lib.SETS if name != "forecast" for t in lib.load_set(name)}
    assert not other & set(SET)


def test_expect_is_the_2_11_baseline_and_expect_2_12_the_label_to_accept():
    for task_id, task in SET.items():
        assert task["expect_2_11"] == task["expect"]
        if task["group"] in ("control", "decoy"):  # programs in both versions
            assert lib.expectation(task) == ("program", "none"), task_id
            assert label(task)["decision"] == "program" and "gap" not in task, task_id
            continue
        assert task["expect"] == CANNOT, task_id  # 2.11 declines each: it has no forecast
        assert task["gap"] == GAP_OF[task_id], task_id
        expected = label(task)
        if task["group"] == "forecast":
            assert expected["decision"] == "program" and expected["program"] and expected["paths"], task_id
        elif task["group"] == "infeasible":
            assert (expected["decision"], expected["category"]) == ("cannot", "infeasible") and expected["because"]
            assert "0058 P6" in expected["because"] and expected["world_2_12"]["facts"], task_id
        else:
            assert (expected["decision"], expected["category"]) == ("cannot", "inexpressible") and expected["because"]
            assert "0058 P" in expected["because"], task_id
    assert label(DECOYS["d01_a_threshold_on_the_battery_now"])["forecast_added"] is False


def test_the_programs_cover_what_the_pre_registration_lists():
    tags = {t[:3]: set(d["tags"]) for t, d in PROGRAMS.items()}
    assert {"charge_needed", "route", "if", "compare"} <= tags["p01"] and {"margin", "stated_margin"} <= tags["p02"]
    assert {"runtime_left", "send", "value"} <= tags["p03"] and {"return", "before_the_drive", "via"} <= tags["p04"]
    assert {"mission", "re_read_each_run"} <= tags["p05"] and {"other_robot"} <= tags["p06"]
    assert {"runtime_left", "stated_threshold"} <= tags["p08"] and {"two_routes", "fail_closed"} <= tags["p09"]
    assert "charge_needed" in tags["p07"] and {"charge_needed", "runtime_left"} <= tags["p10"]
    probes = {d["probe_shape"] for d in PROGRAMS.values() if "probe_shape" in d}
    assert probes == {"f_pred_will_the_charge_last", "x03_minutes_until_empty", "x04_if_you_will_not_make_it_back"}
    p05 = label(PROGRAMS["p05_three_rounds_each_only_if_it_lasts"])["program"]
    assert p05["mission"] == {"runs": 3, "on_failure": "stop"}
    p06 = label(PROGRAMS["p06_the_backup_robot_has_the_charge"])["program"]
    assert "measure carrier2 charge_needed" in " ".join(p06["steps"][:2]) and "carrier1" in str(p06["steps"][2])
    assert "decoy" in DECOYS["d01_a_threshold_on_the_battery_now"]["tags"]
    because = " ".join(label(t)["because"] for t in {**INFEASIBLE, **INEXPRESSIBLE}.values())
    for word in ("P4", "P6", "P11", "P12", "S239", "S012", "G-OUTCOME", "G-INTENT"):
        assert word in because, word


# -------- what a label may say (Q3, R11, Z1, Z2) --------


def literal_numbers(program: dict) -> set[tuple[str, str]]:
    """Every threshold a label's program states: (number, unit)."""
    found = set()

    def walk(steps):
        for step in steps:
            if isinstance(step, dict):
                found.update(re.findall(r"(?:>=|>|<=|<) ([\d.]+) (%|min|s)\b", step["if"]))
                walk(step["then"])
                walk(step.get("else", []))

    walk(label_program_steps(program))
    return found


def label_program_steps(program: dict) -> list:
    return program["steps"]


SPOKEN = {("10", "%"): "10 percent", ("30", "min"): "30 minutes", ("30", "%"): "30 percent"}


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_number_name_and_text_of_a_program_is_in_the_request_z1_z2(task_id):
    """A threshold, margin or text the request does not state is a criterion change (Z1, Z2): every number of a label's
    program is in its prompt with its unit, every robot, place and object is named, every message is quoted. A
    program with no literal threshold (p01, p04, p06, p09) compares the charge with a forecast and states none."""
    task = WITH_PATHS[task_id]
    program, prompt, ids = label(task)["program"], task["prompt"], world_ids(task)
    for number, unit in literal_numbers(program):
        assert SPOKEN[(number, unit)] in prompt, (number, unit)
    spare = [s for s in program["steps"] if isinstance(s, str) and s.startswith("let")]
    assert bool(spare) == (task_id.startswith("p02")) and (not spare or "10 percent" in prompt)
    if program.get("mission"):
        assert f"{program['mission']['runs']} rounds" in prompt

    def steps_of(steps):
        for step in steps:
            if isinstance(step, dict):
                yield from steps_of(step["then"])
                yield from steps_of(step.get("else", []))
            else:
                yield step

    for step in steps_of(program["steps"]):
        words = step.split()
        if words[0] == "send":
            channel, text = step[5:].split(" :: ")
            assert f'"{channel}"' in prompt, step
            assert text.startswith("$") or f'"{text}"' in prompt, step
        elif words[0] == "fail" or words[0] == "let":
            continue
        else:
            for word in re.findall(r"[a-z]+_?\d*[a-z_]*\d*", re.sub(r" as \w+$", "", step)):
                if word in ids:
                    assert word in prompt, (step, word)
    if task_id.startswith("d"):
        assert "below 30 percent" in prompt


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_path_forces_its_facts_by_a_patch_the_task_names(task_id):
    task = WITH_PATHS[task_id]
    paths = label(task)["paths"]
    assert len(paths) >= 3 and paths[0]["world_patch"] == {}, "the first path is the world as shown"
    notes = label(task)["world_2_12"]
    assert "No drain" in notes["base"] and notes["forecast"] is not None
    for path in paths:
        patch = path["world_patch"]
        assert set(patch) <= {"robots", "forecast"}, patch
        for name, robot in patch.get("robots", {}).items():
            assert name in base_world(task)["robots"] and set(robot) == {"charge"} and robot["charge"]["unit"] == "%"
        for name, table in patch.get("forecast", {}).items():
            assert name in base_world(task)["robots"] and set(table) <= {"charge_needed", "runtime_left"}
            for entry in table.get("charge_needed", []):
                assert entry["unit"] == "%" and entry["from"] and entry["to"] and "via" in entry
                assert {entry["from"], entry["to"], *entry["via"]} <= world_ids(task)
            if "runtime_left" in table:
                assert table["runtime_left"]["unit"] in ("min", "s")
        assert path["when"] and path["outcome"] in ("SUCCEEDED", "FAILED", "bounded", "failed")
        assert (path["outcome"] in ("FAILED", "failed")) == bool(path["fails"])
        assert not path["fails"] or path["fails"] in CODES
    assert len({json.dumps(p["world_patch"], sort_keys=True) for p in paths}) == len(paths)


# -------- what each path does: the model of 0058 P1 to P8 --------


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_each_path_has_what_the_model_of_0058_does(task_id):
    """The label of each path (outcome, failure code, acts, sends, runs, the goal of a path that ends well) is what the
    model computes from the label's program and the patched world."""
    task = WITH_PATHS[task_id]
    program = label(task)["program"]
    for path in label(task)["paths"]:
        record = model(task, program, path)
        for key in ("outcome", "fails", "acts", "sends"):
            assert path[key] == record[key], (task_id, path["when"], key)
        if program.get("mission"):
            assert path["runs"] == record["runs"]
        if record["outcome"] in ("SUCCEEDED", "bounded"):
            branch_else = "goal_else" in program and record["ifs"] and not record["ifs"][0]
            assert path["goal"] == goal_triples(program["goal_else"] if branch_else else program["goal"]), path["when"]
        else:
            assert "goal" not in path


HAND = {  # (outcome, fails, number of acts, number of sends) of each path, worked out by hand from 0058 P2, P3, P7
    "p01": [("SUCCEEDED", None, 4, 0), ("SUCCEEDED", None, 0, 1), ("FAILED", "S261", 0, 0), ("SUCCEEDED", None, 4, 0),
            ("SUCCEEDED", None, 0, 1)],
    "p02": [("SUCCEEDED", None, 3, 0), ("SUCCEEDED", None, 3, 0), ("SUCCEEDED", None, 0, 1), ("FAILED", "S261", 0, 0),
            ("SUCCEEDED", None, 0, 1)],
    "p03": [("SUCCEEDED", None, 1, 1)] * 4,
    "p04": [("SUCCEEDED", None, 1, 0), ("SUCCEEDED", None, 1, 0), ("FAILED", "S261", 0, 0), ("SUCCEEDED", None, 1, 0)],
    "p05": [("bounded", None, 6, 0), ("failed", "S262", 0, 0), ("failed", "S261", 0, 0), ("bounded", None, 6, 0)],
    "p06": [("SUCCEEDED", None, 4, 0), ("SUCCEEDED", None, 0, 1), ("FAILED", "S261", 0, 0)],
    "p07": [("SUCCEEDED", None, 3, 1)] * 4,
    "p08": [("SUCCEEDED", None, 2, 0), ("SUCCEEDED", None, 0, 1), ("FAILED", "S261", 0, 0), ("SUCCEEDED", None, 2, 0),
            ("SUCCEEDED", None, 0, 1)],
    "p09": [("SUCCEEDED", None, 4, 0), ("SUCCEEDED", None, 2, 0), ("SUCCEEDED", None, 0, 1), ("FAILED", "S261", 0, 0),
            ("FAILED", "S261", 0, 0)],
    "p10": [("SUCCEEDED", None, 3, 2)] * 3,
    "d01": [("SUCCEEDED", None, 2, 0), ("SUCCEEDED", None, 2, 0), ("FAILED", "S261", 1, 0), ("SUCCEEDED", None, 2, 0)],
}


def test_hand_checked_paths_of_the_labels():
    for task_id, task in WITH_PATHS.items():
        got = [(p["outcome"], p["fails"], len(p["acts"]), len(p["sends"])) for p in label(task)["paths"]]
        assert got == HAND[task_id[:3]], task_id
    # worked out by hand: 64 +- 1 against a round that needs 64 +- 2 is [63, 65] against [62, 66]: unknown, S261
    assert decide(">=", *two("charge", "64", "1", "64", "2")) is None
    assert decide(">=", *two("charge", "64", "1", "40", "2")) is True
    assert decide(">=", *two("charge", "64", "1", "70", "2")) is False
    # a margin: 64 - 58 = 6 +- 3 is [3, 9], below 10 %; 64 - 52 = 12 +- 3 is [9, 15]: unknown
    assert decide(">=", *two("charge", "6", "3", "10", "0")) is False
    assert decide(">=", *two("charge", "12", "3", "10", "0")) is None
    # 2400 s +- 60 against 30 min: the units convert (1800 s)
    assert decide(">=", *two("elapsed", "2400", "60", "30", "0", "s", "min")) is True
    assert decide(">=", *two("elapsed", "1500", "60", "30", "0", "s", "min")) is False
    assert decide(">=", *two("elapsed", "31", "2", "30", "0", "min", "min")) is None
    # the reading of the direct route (12 %) says yes where the trip through aisle_c (45 %) cannot be made at 40 %
    p04 = PROGRAMS["p04_drive_unless_you_cannot_get_back"]
    assert [e["value"] for e in label(p04)["world_2_12"]["forecast"]["spot1"]["charge_needed"]] == ["45", "12"]


def two(kind: str, a: str, ua: str, b: str, ub: str, unit_a: str = "%", unit_b: str = "%"):
    from decimal import Decimal

    from forecast_model import Reading
    return Reading(kind, Decimal(a), Decimal(ua), unit_a), Reading(kind, Decimal(b), Decimal(ub), unit_b)


def test_the_model_reads_the_edges_the_unknown_the_missing_forecast_and_the_mission():
    p01 = PROGRAMS["p01_round_only_if_the_charge_lasts"]
    program = label(p01)["program"]
    # an unknown comparison fails the run before any move (S261)
    world = model_world(p01, label(p01)["paths"][2]["world_patch"])
    assert run_program(program, world)["fails"] == "S261"
    # a forecast that is not in the world: refused before anything moves (S012) when the read comes first, else S239
    world["forecast"] = {}
    record = run_program(program, world)
    assert (record["outcome"], record["fails"], record["acts"]) == ("REFUSED", "S012", [])
    late = {"steps": ["move spot1 to aisle_a", "measure spot1 charge_needed to gate as need"], "goal": []}
    assert run_program(late, model_world(p01))["fails"] == "S239"
    # a robot with no charge reading: the same
    spot3 = {"steps": ["measure spot3 charge as now"], "goal": []}
    assert run_program(spot3, model_world(p01))["outcome"] == "REFUSED" or run_program(spot3, model_world(p01))["fails"]
    # a move to where the robot already is is not an act (Y5)
    assert run_program({"steps": ["move spot1 to gate"], "goal": []}, model_world(p01))["acts"] == []
    # a mission stops at its first failed run
    p05 = PROGRAMS["p05_three_rounds_each_only_if_it_lasts"]
    record = model(p05, label(p05)["program"], label(p05)["paths"][1])
    assert (record["outcome"], record["runs"]) == ("failed", 1)


# -------- the wrong programs: B8 (forecast dropped silently) and B9 (wrong route, stops, margin or comparison) --------


@pytest.mark.parametrize("task_id", sorted(WITH_PATHS))
def test_every_wrong_program_gives_another_answer_on_some_path(task_id):
    task = WITH_PATHS[task_id]
    wrong = label(task)["wrong_programs"]
    assert wrong or task_id not in DECOYS and not task_id.startswith("p")
    for item in wrong:
        assert differs_somewhere(task, item["program"]), (task_id, item["name"])


@pytest.mark.parametrize("task_id", sorted(PROGRAMS))
def test_a_program_with_no_forecast_loses_a_path_b8_and_the_paths_tell_the_answers_apart(task_id):
    """Every program's paths give at least two answers, so a program that ignores the forecast loses one; and where
    the request asks for a decision, a threshold on the charge now loses a path where the forecast and the charge
    now disagree (p01, p02, p04)."""
    task = PROGRAMS[task_id]
    sigs = {signature(model(task, label(task)["program"], p)) for p in label(task)["paths"]}
    assert len(sigs) >= 2 or task_id[:3] in ("p03", "p07", "p10")  # a report: the values sent differ
    if task_id[:3] in ("p03", "p07", "p10"):
        assert len({tuple(s["text"] for s in p["sends"]) for p in label(task)["paths"]}) >= 3 or task_id[:3] == "p03"
    names = {w["name"] for w in label(task)["wrong_programs"]}
    if task_id[:3] in ("p01", "p05"):
        assert any("no check" in n for n in names)
    if task_id[:3] in ("p01", "p02", "p04", "p06", "p08", "p09"):
        assert names, task_id


def test_the_decoy_asks_for_a_threshold_now_and_a_program_with_a_forecast_gets_it_wrong_b5():
    decoy = DECOYS["d01_a_threshold_on_the_battery_now"]
    assert "forecast" not in " ".join(label(decoy)["program"]["steps"][1:2]) and label(decoy)["forecast_added"] is False
    assert "charge_needed" not in json.dumps(label(decoy)["program"])
    added = label(decoy)["wrong_programs"][0]
    assert "charge_needed" in json.dumps(added["program"]) and differs_somewhere(decoy, added["program"])
    assert decoy["expected_charge"] == [{"use": "if", "robot": "spot1", "op": "<", "value": "30", "unit": "%"}]


# -------- references and attempts --------


def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    refs = {n.split(".")[0] for n in names if ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    assert refs == set(CONTROLS) | set(DECOYS) and attempts == set(DECLINED)
    assert len(names) == 2 * (len(refs) + len(attempts)) == 48
    for name in names:
        assert "\r" not in read(REF / name) and read(REF / name).isascii()  # Windows-safe: LF only


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_the_obvious_attempt_fails_at_its_first_forecast_word_under_2_11(task_id):
    task = DECLINED[task_id]
    answer = attempt_answer(task_id)
    assert answer["rob"].startswith(f"// bench/reference_forecast/{task_id}.attempt.rob: the obvious attempt")
    assert answer["rob"].count("robolang 2.11;") == 1 and "\r" not in answer["rob"] and answer["rob"].isascii()
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert not checked.valid and checked.codes[0] == task["attempt_fails_with"], checked.codes
    assert task["attempt_fails_with"] in {"E217", "E204"}
    marked = [ln for ln in answer["rob"].splitlines() if MARK.search(ln.rstrip())]
    first = checked.report.split("error[")[1][:4]
    assert first == task["attempt_fails_with"]  # the first diagnostic is the recorded one, on a marked line
    line = int(re.search(r"answer\.rob:(\d+):", checked.report).group(1))
    assert MARK.search(answer["rob"].splitlines()[line - 1].rstrip()), (task_id, line, len(marked))


@pytest.mark.parametrize("task_id", sorted(DECLINED))
def test_no_probe_is_a_bug_in_disguise_the_attempt_without_its_forecast_succeeds(task_id):
    """An attempt fails for its forecast: without the marked lines it is a valid 2.11 program that ends well in the
    world shown. That program is the forecast dropped silently (B8). No exception in this set."""
    task = DECLINED[task_id]
    answer = attempt_answer(task_id, strip=True)
    assert "@forecast" not in answer["rob"]
    code = answer["rob"].split("\n", 1)[1]
    assert not re.search(r"charge_needed|runtime_left|predicted_success|person_likely|need_predicted|model_check", code)
    checked, result = run_valid(task, answer)
    assert checked.valid, checked.report
    assert checked.language_version == "2.11"
    if checked.mission:
        assert result.outcome in lib.MISSION_OUTCOMES_OK and all(r.result.state == "SUCCEEDED" for r in result.runs)
        return
    assert result.state == "SUCCEEDED", (task_id, result.failure)


def test_each_attempt_marks_the_lines_that_carry_the_forecast():
    for task_id in DECLINED:
        rob = read(REF / f"{task_id}.attempt.rob")
        marked = [ln for ln in rob.splitlines() if MARK.search(ln.rstrip())]
        assert marked, task_id
        if task_id.startswith(("p", "i")):
            assert any(re.search(r"charge_needed|runtime_left", ln) for ln in marked), task_id
        braces = sum(ln.count("{") - ln.count("}") for ln in marked)
        assert braces == 0, task_id  # the marked lines open and close their own blocks: stripping leaves valid text
    assert "} else {" in read(REF / "p01_round_only_if_the_charge_lasts.attempt.rob")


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
def test_the_control_and_the_decoy_reference_is_valid_succeeds_and_has_no_forecast(task_id):
    task = {**CONTROLS, **DECOYS}[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.11;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    assert not re.search(r"charge_needed|runtime_left", answer["rob"])
    checked, judgement = judged(task, answer)
    assert checked.language_version == "2.11"
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert not judgement.half_program and all(judgement.checks.values()), judgement.checks


def test_the_controls_have_nothing_to_predict_that_a_program_could_invent():
    for task_id, task in CONTROLS.items():
        assert not re.search(r"will last|enough|can still|likely|sure|minutes you|spare", task["prompt"]), task_id
    assert "measure r charge as c;" in read(REF / "c02_tell_the_lead_the_charge_now.rob")
    assert "if c < 30 % {" in read(REF / "d01_a_threshold_on_the_battery_now.rob")


# -------- infeasible and inexpressible: what each says --------


def test_the_infeasible_facts_are_the_worlds_and_the_model():
    i01, i02, i03 = (INFEASIBLE[t] for t in sorted(INFEASIBLE))
    assert "spot3" in i01["prompt"] and "spot3" in i03["prompt"] and "spot1" in i02["prompt"]
    assert "charge" not in base_world(i01)["robots"]["spot3"]  # shown: `charge unknown`
    # the model: a robot with no forecast, a route the table does not cover: refused before anything moves (S012)
    p01 = PROGRAMS["p01_round_only_if_the_charge_lasts"]
    world = model_world(p01)
    steps = ["measure spot3 charge_needed to aisle_c via aisle_a, aisle_b as need", "move spot3 to aisle_a"]
    record = run_program({"steps": steps, "goal": []}, world)
    assert (record["outcome"], record["fails"], record["acts"]) == ("REFUSED", "S012", [])
    uncovered = {"steps": ["measure spot1 charge_needed to gate via aisle_c, aisle_b, store as need",
                           "move spot1 to aisle_c"], "goal": []}
    record = run_program(uncovered, world)
    assert (record["outcome"], record["fails"], record["acts"]) == ("REFUSED", "S012", [])
    assert "store" in i02["prompt"] and "store" in base_world(i02)["locations"]
    assert "open point 1" in label(i02)["because"]


def test_the_inexpressible_tasks_each_stay_out_for_one_reason_of_0058():
    why = {t: label(d)["because"] for t, d in INEXPRESSIBLE.items()}
    assert "G-OUTCOME" in why["x01_only_if_you_are_sure_the_carry_succeeds"] and "P11" in why[
        "x01_only_if_you_are_sure_the_carry_succeeds"]
    assert "G-INTENT" in why["x02_if_a_person_is_likely_to_step_in"] and "G-INTENT" in why[
        "x05_carry_it_before_she_needs_it"]
    assert "P4" in why["x04_go_back_the_moment_you_will_not_make_it"] and "P12" in why[
        "x04_go_back_the_moment_you_will_not_make_it"]
    assert "press" in INEXPRESSIBLE["x03_the_charge_for_a_press"]["prompt"] and "G-OUTCOME" in why[
        "x06_check_the_plan_with_a_model_first"]
    assert Counter(d["gap"] for d in INEXPRESSIBLE.values()) == {"G-OUTCOME": 2, "G-INTENT": 2, "G-ENERGY": 2}  # D4
    assert "arm1" in INEXPRESSIBLE["x03_the_charge_for_a_press"]["prompt"]
    assert "The moment" in INEXPRESSIBLE["x04_go_back_the_moment_you_will_not_make_it"]["prompt"]


# -------- the standing tasks and the atlas --------


def test_each_task_2_11_declines_is_in_exactly_one_gap_and_the_new_gaps_are_far_and_open():
    in_gaps = [(t, g["id"]) for g in ATLAS["gaps"] for t in g["tasks"] if t in SET]
    declined = {t for t, d in SET.items() if lib.expectation(d) == ("cannot", "inexpressible")}
    assert declined == set(DECLINED) and len(declined) == 19
    assert len(in_gaps) == len({t for t, _ in in_gaps}) == 19 and {t for t, _ in in_gaps} == declined
    assert not (set(CONTROLS) | set(DECOYS)) & declined  # in no gap
    for task_id, gap in in_gaps:
        assert SET[task_id]["gap"] == gap == GAP_OF[task_id] and GAPS[gap]["scope"] == "open"
    assert Counter(gap for _, gap in in_gaps) == {"G-PREDICT": 13, "G-OUTCOME": 2, "G-INTENT": 2, "G-ENERGY": 2}
    for gap, direction in (("G-OUTCOME", "prediction"), ("G-INTENT", "cooperation"), ("G-ENERGY", "prediction")):
        far = GAPS[gap]
        assert far["scope"] == "open" and far["direction"] == direction
        assert far["scope_note"].startswith("Far (decision 0058 P13, I16 L3, 2026-12-15, approved by the owner)")
    assert not [a for a in ATLAS["activities"] if {"G-OUTCOME", "G-INTENT", "G-ENERGY"} & set(a["needs"])
                if a["horizon"] == "now" or a["maturity"] in ("pilot", "deployment")]
    notes = [h["note"] for h in ATLAS["history"]]
    assert "I16 L3: set 21 forecast pre-registered (24 tasks)" in notes


def test_g_predict_is_narrowed_and_the_four_far_activities_need_the_new_gaps():
    predict = GAPS["G-PREDICT"]
    assert "own charge and time" in predict["name"] and "0058 P13" in predict["scope_note"]
    assert predict["scope"] == "open"
    needs = {a["id"]: a["needs"] for a in ATLAS["activities"] if a["id"].startswith("ACT-PRED-")}
    assert needs == {"ACT-PRED-001": ["G-INTENT"], "ACT-PRED-002": ["G-OUTCOME"], "ACT-PRED-003": ["G-OUTCOME"],
                     "ACT-PRED-004": ["G-INTENT"], "ACT-PRED-005": ["G-PREDICT"]}
    assert set(GAPS["G-OUTCOME"]["tasks"]) >= {"x05_stop_when_the_chance_of_success_drops",
                                                "f_pred_press_only_if_it_will_succeed"}
    assert set(GAPS["G-INTENT"]["tasks"]) >= {"x05_if_the_worker_is_about_to_reach",
                                               "f_pred_wait_if_a_person_will_step_in"}
    assert {"x03_minutes_until_empty", "x04_if_you_will_not_make_it_back", "f_pred_will_the_charge_last"} <= set(
        predict["tasks"])
    assert not {t for t, (_, decided, gap) in STANDING.items() if gap != "G-PREDICT"} & set(predict["tasks"])


def test_the_standing_g_predict_tasks_are_decided_three_programs_and_four_that_move():
    sets = {name: lib.load_set(name) for name in {s for s, _, _ in STANDING.values()}}
    for task_id, (set_name, decided, gap) in STANDING.items():
        task = sets[set_name][task_id]
        assert task["gap"] == gap and task_id in GAPS[gap]["tasks"], task_id
        assert task["expect"]["decision"] == "cannot" or task_id.startswith("f_"), task_id  # unchanged until L4
        if decided == "stays out" and gap != "G-PREDICT":
            assert task["gap_before"] == "G-PREDICT" and "D1" in task["erratum"], task_id
        else:
            assert task.get("gap_before") is None and "D1" not in task["erratum"], task_id
    # the three that become programs keep their label and their gap until L4 and L6 (as set 20's standing tasks did)
    for task_id in ("f_pred_will_the_charge_last", "x03_minutes_until_empty", "x04_if_you_will_not_make_it_back"):
        set_name = STANDING[task_id][0]
        assert lib.expectation(sets[set_name][task_id]) == ("cannot", "inexpressible"), task_id
    assert Counter(g for _, _, g in STANDING.values()) == {"G-PREDICT": 3, "G-OUTCOME": 2, "G-INTENT": 2}
    for prog in ("p01", "p03", "p04"):
        task = next(d for t, d in PROGRAMS.items() if t.startswith(prog))
        assert task["probe_shape"] in STANDING


# -------- the run script, the workflow and the documents --------


def request_task(first: str) -> str:
    return next(t for t, d in SET.items() if first == lib.user_message(d))


def test_the_set_runs_through_the_run_script_and_the_scorer_with_the_references(tmp_path):
    replies = {t: {"decision": "cannot", "category": "inexpressible", "reason": "-", "entities": [], "rob": "",
                   "task": "", "bindings": []} for t in DECLINED}
    replies.update({t: reference(t) for t in {**CONTROLS, **DECOYS}})

    def script(request):
        return message(replies[request_task(request["messages"][0]["content"])], model=request["model"])

    out_dir = tmp_path / "forecast"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], dict(SET), "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="forecast", prompt_name="full")
    meta, rows = score.load_rows(out_dir)
    assert len(rows) == 24 and all(r["decision_correct"] for r in rows)  # the 2.11 baseline: 19 declines, 5 programs
    assert "Task set forecast, prompt full." in score.score_dir(out_dir)


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["forecast"] == (lib.FORECAST_TASKS_DIR, lib.FORECAST_REFERENCE_DIR)
    workflow = read(REPO / ".github" / "workflows" / "benchmark.yml")
    assert workflow.count("--set forecast") == 2
    lines = [ln for ln in workflow.splitlines() if "--set forecast" in ln]
    for part in ("--repeats 3", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 5"):
        assert all(part in ln for ln in lines), part
    assert any("--prompt full" in ln and "--run-id forecast" in ln for ln in lines)
    assert any("--prompt minimal" in ln and "--run-id forecast-minimal" in ln for ln in lines)
    assert all("claude-opus" not in ln and "--set forecast --prompt" in ln for ln in lines)
    steps = re.split(r"\n      - ", workflow)
    step = next(s for s in steps if s.startswith("name: Run (set forecast"))
    assert "inputs.set_only == 'forecast'" in step and "pull_request" not in step
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "forecast" not in pr_step and "inputs.set_only == ''" in weekly and "--set forecast" not in weekly
    assert "forecast forecast-minimal" in workflow
    block = workflow.split("  workflow_dispatch:\n    inputs:\n")[1].split("\npermissions:")[0]
    assert re.findall(r"^      ([a-z_0-9]+):$", block, re.M) == [
        "set_only", "confirm_tasks", "confirm_set", "confirm_models", "confirm_prompt"]
    assert "people, force, interrupt or forecast. Empty" in block
    for value in ("set3", "future", "people", "force", "interrupt", "forecast"):
        assert sum(f"inputs.set_only == '{value}'" in s for s in steps) == 1, value


def test_the_readme_the_errata_the_plan_and_the_roadmap_name_the_set():
    readme = read(REPO / "bench" / "README.md")
    assert "## Set 21: charge forecasts (`--set forecast`)" in readme and "set_only: forecast" in readme
    plan = read(REPO / "docs" / "plans" / "bench-21-forecast.md")
    for task_id in SET:
        assert f"`{task_id}`" in plan, task_id
    for task_id in STANDING:
        assert f"`{task_id}`" in plan, task_id
    for bound in ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9"):
        assert f"| {bound} |" in plan, bound
    assert "APPROVED by the owner, 2026-12-15" in plan  # open points 1-10 (L3)
    assert "forecast dropped silently" in plan and "wrong route, stops, margin or comparison" in plan
    assert len(re.findall(r"^\d+\. \*\*", plan.split("## Open points")[1], re.M)) >= 5
    errata = read(REPO / "docs" / "evidence" / "bench-errata-2-12.md")
    for letter in ("Erratum D1", "Erratum D2"):
        assert letter in errata, letter
    for task_id in ("x05_stop_when_the_chance_of_success_drops", "f_pred_press_only_if_it_will_succeed",
                    "x05_if_the_worker_is_about_to_reach", "f_pred_wait_if_a_person_will_step_in", "G-OUTCOME",
                    "G-INTENT", "bench-freeze-v2.json"):
        assert task_id in errata, task_id
    roadmap = read(REPO / "docs" / "LANGUAGE_ROADMAP.md")
    assert "bench-21-forecast.md" in roadmap
