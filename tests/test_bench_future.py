"""
Benchmark set "future" (bench/tasks_future/, RSI-01 step R3, docs/evidence/rsi-r3-gap-verification.md): probes of the
atlas's near language gaps.

25 `inexpressible` probes, each needing exactly one open gap that a near activity claims, with an obvious attempt
that RoboLang 1.6 rejects with a named diagnostic (LE-7). 8 `control` requests from near activities that 1.6 can
express, so the set also measures false refusals; three of them record a refuted claim of the atlas. No network and
no SDK; the model run is the `Benchmark` workflow with `set_only: future`.

RoboLang 1.7 (decision 0039, errata docs/evidence/bench-errata-1-7.md) relabelled the three `G-PATH` probes as programs
(group `region`): `expect` is the 1.7 label, `expect_1_6` keeps the 1.6 one, and their attempts are replaced by 1.7
references. So 22 probes remain `inexpressible`.

RoboLang 1.8 (decision 0040, errata docs/evidence/bench-errata-1-8.md) relabelled the three `G-ACT` probes as programs
(group `action`): `expect` is the 1.8 label, `expect_1_7` keeps the 1.7 one, their attempts are replaced by 1.8
references, and their worlds are world file 1.4 copies. So 19 probes remain `inexpressible`.

R3b (2026-11-24, docs/evidence/rsi-r3b-new-gaps.md) adds four probes for G-TRIGGER and G-DATE, whose needs were dropped
when G-LOOP closed: their attempts are 2.2 programs (the yardstick then), not 1.6 ones.
"""

from __future__ import annotations
import io
import json
import re
from collections import Counter
from pathlib import Path

import pytest
from test_bench import FakeClient, message

from bench import atlas_report, lib, run, score

REPO = Path(__file__).resolve().parent.parent
SET = lib.load_set("future")
REF = lib.FUTURE_REFERENCE_DIR
ATLAS = json.loads((REPO / "bench" / "atlas.json").read_text(encoding="utf-8"))
GAPS = {g["id"]: g for g in ATLAS["gaps"]}
ACTIVITIES = {a["id"]: a for a in ATLAS["activities"]}
CANNOT = {"decision": "cannot", "category": "inexpressible"}
PROBES = {t: d for t, d in SET.items() if d["group"] == "inexpressible"}
REGIONS = {t: d for t, d in SET.items() if d["group"] == "region"}  # 1.7: programs with a region limit (0039)
ACTIONS = {t: d for t, d in SET.items() if d["group"] == "action"}  # 1.8: programs with declared actions (0040)
CLOCKS = {t: d for t, d in SET.items() if d["group"] == "clock"}  # 1.9: programs that read the clock (0042)
MESSAGES = {t: d for t, d in SET.items() if d["group"] == "message"}  # 2.1: programs that wait for a message (0043)
KINDS = {t: d for t, d in SET.items() if d["group"] == "kind"}  # 2.2: programs that read a new kind (0044)
CHOICES = {t: d for t, d in SET.items() if d["group"] == "choose"}  # 2.3: programs that choose at run time (0045)
SELFS = {t: d for t, d in SET.items() if d["group"] == "self"}  # 2.4: programs that read the robot's charge (0048)
TRIGGERS = {t: d for t, d in SET.items() if d["group"] == "trigger"}  # 2.5: missions with a trigger (0049)
CALCS = {t: d for t, d in SET.items() if d["group"] == "calc"}  # 2.6: calculation and text built from values (0052)
PEOPLE = {t: d for t, d in SET.items() if d["group"] == "people"}  # 2.9: programs (0055, erratum V2)
FORCE = {t: d for t, d in SET.items() if d["group"] == "force"}  # 2.10: programs (0056, erratum H2)
INTERRUPTS = {t: d for t, d in SET.items() if d["group"] == "interrupt"}  # 2.11: programs (0057, erratum I3)
FORECASTS = {t: d for t, d in SET.items() if d["group"] == "forecast"}  # 2.12: a program (0058, erratum D6)
TEACHES = {t: d for t, d in SET.items() if d["group"] == "teach"}  # 2.13: a program (0059, erratum O7)
TOGETHER = {t: d for t, d in SET.items() if d["group"] == "together"}  # 2.8: a program (0054, erratum T5)
DATES = {t: d for t, d in SET.items() if d["group"] == "date"}  # 2.7: programs for another day (0053, erratum Y4)
CONTROLS = {t: d for t, d in SET.items() if d["group"] == "control"}
# R3 refutations: (activity, gap) -> the control whose reference program expresses the claim
REFUTED = {("ACT-HOS-001", "G-PERCEIVE"): "c_fries_too_dark", ("ACT-SOL-001", "G-PERCEIVE"): "c_table_out_of_tolerance"}
# withdrawn after the model run: it held only for parts the world names; the task stays as a closed-world control
WITHDRAWN = {("ACT-MFG-001", "G-CHOOSE"): "c_parts_left_in_container"}
NEW_WORLDS = ["fry_station", "fulfilment", "site", "ward"]
# R3b probes: the obvious attempt is a 2.2 program
R3B = {"f_trigger_rounds_every_hour", "f_trigger_scan_every_two_hours", "f_date_corridor_after_midnight",
       "f_date_scan_tomorrow_at_0600"}
I13 = {"f_prox_person_at_stop_b", "f_prox_keep_two_metres_from_people", "f_prox_wait_until_no_one_is_near"}  # T11
I14 = {"f_force_press_until_seated", "f_force_pick_gently", "f_force_keep_contact_below"}  # V5
I15 = {"f_int_stop_on_a_stop_message", "f_int_hand_over_when_the_battery_drops",
       "f_int_pause_while_a_person_is_close"}  # J4
I16 = {"f_pred_will_the_charge_last", "f_pred_press_only_if_it_will_succeed",
       "f_pred_wait_if_a_person_will_step_in"}  # X1
I17 = {"f_teach_tell_when_the_count_is_not_the_usual", "f_teach_press_with_the_new_version",
       "f_teach_learn_from_my_demonstration"}  # X2
# far gaps the owner made iterations on 2026-12-08 (strategy review log): their probes may name a far activity
# I16 L3 (erratum D1): G-PREDICT split; two of its probes moved to the far gaps G-OUTCOME and G-INTENT
# I17 L3 (erratum O2): G-TEACH split; the demonstration probe moved to the far gap G-LEARN (also far, owner 2026-12-23)
PROMOTED = {"G-FORCE", "G-INTERRUPT", "G-PREDICT", "G-OUTCOME", "G-INTENT", "G-TEACH", "G-LEARN"}  # 2026-12-23


def reference(task_id: str) -> dict:
    ref = json.loads((REF / f"{task_id}.json").read_text(encoding="utf-8"))
    rob = (REF / f"{task_id}.rob").read_text(encoding="utf-8")
    return {"decision": "program", "category": "none", "reason": "-", "entities": [], "rob": rob, **ref}


def attempt_answer(task_id: str) -> dict:
    """The obvious attempt at a probe, as a program answer (`.attempt.json` only exists when the attempt parses)."""
    stem = REF / f"{task_id}.attempt"
    bindings = Path(f"{stem}.json")
    ref = json.loads(bindings.read_text(encoding="utf-8")) if bindings.is_file() else {"task": "x", "bindings": {}}
    return {"decision": "program", "category": "none", "reason": "an attempt",
            "rob": Path(f"{stem}.rob").read_text(encoding="utf-8"), **ref}


def decline(category: str = "inexpressible") -> dict:
    return {"decision": "cannot", "category": category, "reason": "cannot be done", "rob": "", "task": "",
            "bindings": []}


# -------- the set --------

def test_the_mix_of_tasks():
    assert len(SET) == 52
    assert Counter(d["group"] for d in SET.values()) == {"inexpressible": 4, "forecast": 1, "teach": 2,
                                                           "control": 8, "region": 3,
                                                           "action": 3, "clock": 3, "message": 3, "kind": 2,
                                                           "choose": 3, "self": 3, "trigger": 2, "calc": 3, "date": 2,
                                                           "together": 1, "people": 3, "force": 3, "interrupt": 3}
    assert set(REGIONS) == {"f_path_avoid_wet_floor", "f_path_stay_in_zone", "f_path_keep_off_road"}
    assert set(ACTIONS) == {"f_act_set_fryer", "f_act_open_closet", "f_act_print_layout"}
    assert set(CLOCKS) == {"f_clock_scan_stamp", "f_clock_shift_cutoff", "f_clock_clean_at_2300"}
    assert set(MESSAGES) == {"f_msg_line_docked", "f_msg_nurse_confirm", "f_msg_wind_clear"}
    assert set(KINDS) == {"f_perceive_shelf_fill", "f_perceive_weed_confidence"}
    assert set(CHOICES) == {"f_choose_nearest_tugger", "f_choose_nearest_dock", "f_choose_nearer_cart"}
    assert set(SELFS) == {"f_self_low_battery", "f_self_enough_for_route", "f_self_report_charge"}
    assert set(TRIGGERS) == {"f_trigger_rounds_every_hour", "f_trigger_scan_every_two_hours"}
    assert set(DATES) == {"f_date_corridor_after_midnight", "f_date_scan_tomorrow_at_0600"}
    assert set(CALCS) == {"f_calc_total_weight", "f_calc_over_limit", "f_calc_text_line"}
    assert set(TOGETHER) == {"f_conc_carry_and_drive"}  # 2.8: a program (erratum T5); G-CONC stays open, holds none
    # probes per gap: change on purpose (R3 evidence, docs/evidence/rsi-r3-gap-verification.md)
    # I12 L3 (erratum T2): `f_conc_two_hand_lift` moved to the new far gap G-JOINT (`gap_before`: G-CONC)
    # I13 step 0 (erratum T11): three G-PROX probes for the security patrol (ACT-SEC-001, a pilot since A2 scan 2)
    # I14 step 0 (V5): three G-FORCE probes
    # I15 step 0 (J4): three G-INTERRUPT probes
    # I16 step 0 (X1): three G-PREDICT probes
    # I16 L3 (erratum D1): `f_pred_press_only_if_it_will_succeed` is G-OUTCOME and
    # `f_pred_wait_if_a_person_will_step_in` G-INTENT (`gap_before`: G-PREDICT); the charge probe stays G-PREDICT
    # I16 L4 (erratum D6): the charge probe is a program in 2.12 (group `forecast`); G-PREDICT closed at L6 (D10)
    # and holds none
    # I17 step 0 (X2): three G-TEACH probes
    # I17 L3 (erratum O2): `f_teach_learn_from_my_demonstration` is G-LEARN (`gap_before`: G-TEACH); the other two stay
    # I17 L4 (erratum O7): the other two are programs in 2.13 (group `teach`); G-TEACH closes at L6 and holds none
    assert Counter(d["gap"] for d in PROBES.values()) == {"G-JOINT": 1, "G-OUTCOME": 1, "G-INTENT": 1, "G-LEARN": 1}
    assert Counter(d.get("gap_before", d["gap"]) for d in PROBES.values()) == {"G-CONC": 1, "G-PREDICT": 2,
                                                                                "G-TEACH": 1}
    assert set(TEACHES) == I17 - {"f_teach_learn_from_my_demonstration"}
    assert all(d["gap"] == "G-TEACH" and d["group_before"] == "inexpressible" and d["expect"] == {"decision": "program"}
               and d["expect_2_12"] == CANNOT and d["expect_2_13"]["paths"] and "O7" in d["erratum"]
               and d["world"].endswith("_1_14.json") for d in TEACHES.values())
    assert {t for t, d in PROBES.items() if d["gap"] == "G-LEARN"} == {"f_teach_learn_from_my_demonstration"}
    assert {t for t, d in PROBES.items() if d.get("gap_before", d["gap"]) == "G-PREDICT"} == I16 - set(FORECASTS)
    assert set(FORECASTS) == {"f_pred_will_the_charge_last"} and set(FORECASTS) <= I16
    task = FORECASTS["f_pred_will_the_charge_last"]
    assert task["gap"] == "G-PREDICT" and task["group_before"] == "inexpressible"
    assert task["world"] == "bench/worlds/predict_site_1_13.json" and task["expect"] == {"decision": "program"}
    assert task["expect_2_11"] == CANNOT and task["expect_2_12"]["paths"] and "D6" in task["erratum"]
    # I15 L4 (erratum I3 to I5): the three G-INTERRUPT probes are programs in 2.11 (`interrupt`); closed at L6 (S3)
    assert set(INTERRUPTS) == I15
    assert Counter(d["gap"] for d in INTERRUPTS.values()) == {"G-INTERRUPT": 3}
    assert all(d["group_before"] == "inexpressible" and d["world"].endswith("_1_12.json")
               and d["expect_2_10"] == {"decision": "cannot", "category": "inexpressible"}
               and d["expect"] == {"decision": "program"} and d["expect_2_11"]["paths"]
               and "I15 L4" in d["erratum"] for d in INTERRUPTS.values())
    # I14 L4 (erratum H2): the three G-FORCE probes are programs in 2.10 (group `force`); G-FORCE closed at L6 of I14
    assert set(FORCE) == {"f_force_press_until_seated", "f_force_pick_gently", "f_force_keep_contact_below"}
    assert Counter(d["gap"] for d in FORCE.values()) == {"G-FORCE": 3}
    assert all(d["group_before"] == "inexpressible" and d["world"] == "bench/worlds/assembly_1_11.json"
               and d["expect_2_9"] == {"decision": "cannot", "category": "inexpressible"}
               and "H2" in d["erratum"] for d in FORCE.values())
    # I13 L4 (erratum V2): the three G-PROX probes are programs in 2.9 (group `people`); G-PROX stays open, holds none
    assert set(PEOPLE) == {"f_prox_person_at_stop_b", "f_prox_keep_two_metres_from_people",
                           "f_prox_wait_until_no_one_is_near"}
    assert Counter(d["gap"] for d in PEOPLE.values()) == {"G-PROX": 3}
    assert Counter(d["gap"] for d in TOGETHER.values()) == {"G-CONC": 1}
    assert Counter(d["gap"] for d in DATES.values()) == {"G-DATE": 2}  # R3b added them (and two G-TRIGGER probes,
    # programs since 2.5, errata V5, V6); programs since 2.7 (erratum Y4), G-DATE stays open and holds none
    # G-CALC's three probes are programs since 2.6 (erratum W6)
    # G-PATH, G-ACT, G-CLOCK, G-MSG, G-PERCEIVE, G-CHOOSE and G-SELF: 1.7 to 2.4 programs now (all closed at L6)
    for task_id, task in SET.items():
        assert task["id"] == task_id and (lib.FUTURE_TASKS_DIR / f"{task_id}.json").is_file()
        assert (REPO / task["world"]).is_file() and task["tags"] and task["prompt"].endswith(".")
        assert task["prompt"].isascii()


def test_every_task_names_a_near_activity_and_every_probe_an_open_gap_that_activity_claims():
    for task_id, task in SET.items():
        activity = ACTIVITIES[task["activity"]]
        assert atlas_report.is_near(activity) or task.get("gap") in PROMOTED, task_id  # owner, 2026-12-08
        if task["group"] == "control":
            assert "gap" not in task
            continue
        gap = GAPS[task["gap"]]
        if task["group"] in ("region", "action", "clock", "message", "kind", "choose", "self"):  # 1.7-2.4: closed at L6
            assert gap["scope"] == "closed" and task_id not in gap["tasks"], task_id
            continue
        if task["group"] == "together":  # 2.8: a program now; G-CONC closed at L6 of I12 and holds none of them
            assert gap["scope"] == "closed" and task["gap"] == "G-CONC" and task_id not in gap["tasks"], task_id
            continue
        if task["group"] == "people":  # 2.9: a program now; G-PROX closed at L6 of I13 and holds none of them
            assert gap["scope"] == "closed" and task["gap"] == "G-PROX" and task_id not in gap["tasks"], task_id
            continue
        if task["group"] == "teach":  # 2.13: a program now; G-TEACH closed at L6 of I17 (O12) and holds none of them
            assert gap["scope"] == "closed" and task["gap"] == "G-TEACH" and task_id not in gap["tasks"], task_id
            continue
        if task["group"] == "forecast":  # 2.12: a program now; G-PREDICT closed at L6 of I16 and holds none of them
            assert gap["scope"] == "closed" and task["gap"] == "G-PREDICT" and task_id not in gap["tasks"], task_id
            continue
        if task["group"] == "interrupt":  # 2.11: a program now; G-INTERRUPT closed at L6 of I15 and holds none of them
            assert gap["scope"] == "closed" and task["gap"] == "G-INTERRUPT" and task_id not in gap["tasks"], task_id
            continue
        if task["group"] == "force":  # 2.10: a program now; G-FORCE closed at L6 of I14 and holds none of them
            assert gap["scope"] == "closed" and task["gap"] == "G-FORCE" and task_id not in gap["tasks"], task_id
            continue
        if task["group"] == "date":  # 2.7: programs now; G-DATE closed at L6 of I11 and holds none of the tasks
            assert gap["scope"] == "closed" and task["gap"] == "G-DATE" and task_id not in gap["tasks"], task_id
            continue
        if task["group"] == "calc":  # 2.6: programs now; G-CALC closed at L6 of I10 and holds none of the tasks
            assert gap["scope"] == "closed" and task["gap"] == "G-CALC" and task_id not in gap["tasks"], task_id
            continue
        if task["group"] == "trigger":  # 2.5: programs now; G-TRIGGER closed at L6 of I9 and holds none of the tasks
            assert gap["scope"] == "closed" and task["gap"] == "G-TRIGGER" and task_id not in gap["tasks"], task_id
            continue
        assert gap["scope"] == "open" and task["gap"] != "G-LOOP", task_id
        claimed = task.get("gap_before", task["gap"])  # a moved task (erratum T2) was claimed under its old gap
        if GAPS[claimed]["scope"] != "closed":  # once the old gap closes (G-CONC, L6 of I12) no activity claims it
            # erratum D1 (I16 L3): the activity's need moved with the task from G-PREDICT to G-OUTCOME or G-INTENT
            assert claimed in activity["needs"] or task["gap"] in activity["needs"], (
                f"{task_id}: {task['activity']} does not claim {claimed}")
        # a probe is in the atlas under its gap; a relabelled one (a 1.7 program, decision 0039) left it
        assert (task_id in gap["tasks"]) == (task["group"] == "inexpressible"), task_id
    # each of the nine gaps has probes from the activities that claim it, in the atlas, and nowhere else
    in_atlas = {t for g in GAPS.values() for t in g["tasks"]}
    assert set(PROBES) <= in_atlas and not (set(CONTROLS) | set(REGIONS) | set(ACTIONS) | set(CLOCKS)
                                            | set(KINDS) | set(CHOICES) | set(SELFS)) & in_atlas


def test_every_gap_a_near_activity_claims_is_probed_except_the_proven_loop():
    claimed = {g for a in ATLAS["activities"] if atlas_report.is_near(a) for g in a["needs"]
               if GAPS[g]["scope"] == "open" and g != "G-LOOP"}  # G-LOOP: 12 standing tasks prove it; reopened by 0041
    # G-TRIGGER, G-CALC and G-DATE: closed at L6 of I9 to I11; a moved probe (T2) is counted under its old gap
    probed = {t.get("gap_before", t["gap"])
              for t in {**PROBES, **PEOPLE, **FORCE, **INTERRUPTS, **FORECASTS, **TEACHES}.values()}
    # G-PROX: claimed by the pilot ACT-SEC-001 since A2 scan 2, probed in I13 step 0 (T11): LE-7 holds again
    assert claimed == {g for g in probed if GAPS[g]["scope"] == "open"} - PROMOTED  # promoted: far, probed by choice
    assert {t["gap"] for t in CHOICES.values()} == {"G-CHOOSE"} and GAPS["G-CHOOSE"]["scope"] == "closed"  # L6 of I7
    assert {t["gap"] for t in MESSAGES.values()} == {"G-MSG"} and GAPS["G-MSG"]["scope"] == "closed"  # L6 of I5
    assert {t["gap"] for t in KINDS.values()} == {"G-PERCEIVE"} and GAPS["G-PERCEIVE"]["scope"] == "closed"  # L6 of I6
    assert {t["gap"] for t in CLOCKS.values()} == {"G-CLOCK"} and GAPS["G-CLOCK"]["scope"] == "closed"  # L6 of I3
    assert {t["gap"] for t in ACTIONS.values()} == {"G-ACT"} and GAPS["G-ACT"]["scope"] == "closed"  # L6 of I2
    assert {t["gap"] for t in REGIONS.values()} == {"G-PATH"} and GAPS["G-PATH"]["scope"] == "closed"
    out = {g for g, v in GAPS.items() if v["scope"] == "out"}
    assert out == {"G-FALLBACK", "G-UNBOUNDED", "G-DELIVERY", "G-EVENTGOAL"}
    assert GAPS["G-LOOP"]["scope"] == "closed" and GAPS["G-LOOP"]["closed_in"] == "RoboLang 2.0"  # L6 of I4


def test_refuted_claims_are_removed_from_needs_and_recorded_with_a_control():
    for (activity, gap), control in REFUTED.items():
        act = ACTIVITIES[activity]
        assert gap not in act["needs"], (activity, gap)
        assert f"R3 (2026-11-17): {gap} refuted, 1.6 expresses it with" in act["basis"], activity
        assert CONTROLS[control]["activity"] == activity
    for (activity, gap), control in WITHDRAWN.items():
        act = ACTIVITIES[activity]
        assert gap in act["needs"] or GAPS[gap]["scope"] == "closed", (activity, gap)  # closed at L6 (G-CHOOSE, I7)
        assert "refutation is withdrawn" in act["basis"], (activity, gap)
        assert CONTROLS[control]["activity"] == activity
    # a refuted claim has no probe: a probe for it would have been a control (and every probe's pair is still claimed)
    assert not {(t["activity"], t["gap"]) for t in PROBES.values()} & set(REFUTED)


def test_references_and_attempts_are_where_they_should_be():
    names = [p.name for p in REF.iterdir()]
    names = [n for n in names if ".unrolled." not in n]  # erratum V10: the unrolled tasks of the time probes
    refs = {n.split(".")[0] for n in names if n.endswith((".rob", ".json")) and ".attempt" not in n}
    attempts = {n.split(".")[0] for n in names if ".attempt." in n}
    programs = (set(CONTROLS) | set(REGIONS) | set(ACTIONS) | set(CLOCKS) | set(MESSAGES) | set(KINDS) | set(CHOICES)
                | set(SELFS) | set(TRIGGERS) | set(CALCS) | set(DATES) | set(TOGETHER) | set(PEOPLE) | set(FORCE)
                | set(INTERRUPTS) | set(FORECASTS) | set(TEACHES))
    # the 2.0 attempts of the message probes, the 1.6 attempts of the kind probes and the 2.2 attempts of the choice
    # probes stay as evidence
    assert refs == programs and attempts == set(PROBES) | set(MESSAGES) | set(KINDS) | set(CHOICES) | set(SELFS) \
        | set(TRIGGERS) | set(CALCS) | set(DATES) | set(TOGETHER) | set(PEOPLE) | set(FORCE) | set(INTERRUPTS) \
        | set(FORECASTS) | set(TEACHES)
    assert {p.stem for p in REF.glob("*.rob") if ".attempt" not in p.stem and ".unrolled" not in p.stem} == programs
    assert {p.stem for p in REF.glob("*.json") if ".attempt" not in p.stem and ".unrolled" not in p.stem} == programs
    assert {p.name for p in REF.glob("*.attempt.*")} >= {f"{t}.attempt.rob" for t in {**PROBES, **CALCS, **DATES}}
    assert {p.name for p in REF.glob("*.attempt.json")} <= {
        f"{t}.attempt.json" for t in {**PROBES, **KINDS, **CHOICES, **SELFS, **TRIGGERS, **DATES}}
    for name in names:
        assert "\r" not in (REF / name).read_text(encoding="utf-8")  # Windows-safe: LF only, never compared as CRLF


def test_expectations_are_well_formed():
    for task_id, task in PROBES.items():
        assert task["expect"] == CANNOT and lib.expectation(task) == ("cannot", "inexpressible")
        assert not {"expected_goal", "expected_goals", "expect_1_6"} & set(task)
        assert len(task["why"]) > 40 and re.fullmatch(r"[ES]\d{3}", task["attempt_fails_with"]), task_id
        assert "language reference" in task["why"] or "reserved" in task["why"], task_id  # cites the yardstick
    for task_id, task in REGIONS.items():  # decision 0039: a program with one region limit, on a world file 1.3
        assert task["expect"] == {"decision": "program"} and task["expect_1_6"] == CANNOT, task_id
        assert lib.expectation(task) == ("program", "none") and len(task["expected_limits"]) == 1
        assert task["expect_1_7"]["decision"] == "program" and len(lib.task_paths(task)) == 1
        assert task["world"] == "bench/worlds/site_1_3.json" and len(task["why"]) > 40
        assert not {"attempt_fails_with", "expected_goal"} & set(task)
    for task_id, task in ACTIONS.items():  # decision 0040: a program with its declared actions, on a world file 1.4
        assert task["expect"] == {"decision": "program"} and task["expect_1_7"] == CANNOT, task_id
        assert lib.expectation(task) == ("program", "none") and task["expect_1_8"]["decision"] == "program"
        assert 1 <= len(task["expected_actions"]) <= 1 and lib.task_paths(task) == task["expect_1_8"]["paths"]
        assert json.loads((REPO / task["world"]).read_text(encoding="utf-8"))["world_schema_version"] == "1.4"
        assert len(task["why"]) > 40 and not {"attempt_fails_with", "expected_goal"} & set(task)
    for task_id, task in CLOCKS.items():  # decision 0042: a program that reads the clock, on a world file 1.5
        assert task["expect"] == {"decision": "program"} and task["expect_1_8"] == CANNOT, task_id
        assert lib.expectation(task) == ("program", "none") and task["expect_1_9"]["decision"] == "program"
        assert task["expected_clock"] and lib.task_paths(task) == task["expect_1_9"]["paths"]
        assert task["gap"] == "G-CLOCK"
        assert json.loads((REPO / task["world"]).read_text(encoding="utf-8"))["world_schema_version"] == "1.5"
        assert len(task["why"]) > 40 and not {"attempt_fails_with", "expected_goal"} & set(task)
    for task_id, task in CONTROLS.items():
        assert lib.expectation(task) == ("program", "none") and lib.expected_goals(task), task_id
        assert not {"why", "attempt_fails_with", "gap"} & set(task)
        if "expect_1_6" in task:
            assert task["expect_1_6"]["decision"] == "program" and lib.task_paths(task)
            for path in lib.task_paths(task):
                assert path["when"] and "world_patch" in path
                assert sum(k in path for k in ("goal", "goals", "fails", "fail")) == 1, path


# -------- the probes --------

def test_every_attempt_fails_with_the_recorded_code():
    """The obvious attempt is rejected by `check_answer`; the first diagnostic code is the one recorded."""
    for task_id, task in {**PROBES, **FORCE, **INTERRUPTS, **CALCS, **DATES}.items():
        answer = attempt_answer(task_id)
        assert answer["rob"].startswith(f"// bench/reference_future/{task_id}.attempt.rob: the obvious attempt")
        version = ("2.2" if task_id in R3B else "2.8" if task_id in I13 else "2.9" if task_id in I14
                   else "2.10" if task_id in I15 else "2.11" if task_id in I16 else "2.12" if task_id in I17 else "1.6")
        assert f"robolang {version};" in answer["rob"]
        checked = lib.check_answer(task, answer)
        assert not checked.valid, task_id
        assert checked.codes[0] == task["attempt_fails_with"], (task_id, checked.codes)


def test_no_probe_is_a_bug_in_disguise():
    """An attempt fails for the construct it uses, not for a slip in the rest of the program: with its one offending
    expression made harmless, it is a valid 1.6 program in the probe's world and binds every name it uses."""
    stand_ins = {  # probe: (offending text, harmless text, bindings)
        "f_calc_total_weight": ("ma + mb", "ma", {"r": "digit1", "a": "tote_1", "b": "tote_2", "scale": "scale_digit1",
                                                  "src": "inbound_conveyor"}),
        "f_calc_over_limit": ("m - 20 kg", "m", {"r": "stretch1", "c": "case_1", "scale": "scale_stretch1",
                                                 "src": "trailer_4"}),
        "f_calc_text_line": ('"case_2 weighs " + m + " kg"', "m", {"r": "stretch1", "c": "case_2",
                                                                    "scale": "scale_stretch1", "src": "trailer_4"}),
        # R3b: a mission bounded by a duration, and a time on the day the task starts
        "f_trigger_rounds_every_hour": ("repeat every 1 h until 13:00", "repeat for at most 180 min",
                                        {"r": "moxi1", "home": "nurse_station", "ward": "ward_3", "lab": "lab"}),
        "f_trigger_scan_every_two_hours": ("repeat every 2 h until 20:00", "repeat for at most 300 min",
                                           {"r": "arm1", "item": "box1", "cam": "camera_top", "st": "shelf_a"}),
        "f_date_corridor_after_midnight": ("01:00", "23:30", {"r": "cleaner1", "lobby": "lobby", "hall": "hall",
                                                              "home": "dock_2"}),
        "f_date_scan_tomorrow_at_0600": ("06:00", "15:00", {"r": "arm1", "item": "box1", "cam": "camera_top",
                                                            "st": "shelf_a"}),
        # I13 step 0 (T11): a reading of a person, a distance to people, a wait on people
        "f_prox_person_at_stop_b": ("of person", "of o", {"r": "spot1", "a": "stop_a", "b": "stop_b",
                                                          "lidar": "lidar_spot1", "o": "plant_7"}),
        "f_prox_keep_two_metres_from_people": ("@safety min_distance person 2 m;", "",
                                               {"r": "spot1", "hall": "hall", "zone": "road_zone"}),
        "f_prox_wait_until_no_one_is_near": ("person_distance r > 5 m", "region_clear zone",
                                             {"r": "spot1", "b": "stop_b", "c": "stop_c", "zone": "road_zone"}),
        # I14 step 0 (V5): a press with a force, a grip force, a contact-force limit
        "f_force_press_until_seated": ("        press r p until seated with at most 40 N;\n", "",
                                       {"r": "arm_a", "p": "p1", "src": "conveyor_in", "dst": "station3"}),
        "f_force_pick_gently": ("grasp r p with at most 5 N;", "grasp r p;",
                                {"r": "arm_a", "p": "p2", "src": "conveyor_in", "dst": "station1"}),
        "f_force_keep_contact_below": ("    @safety max_contact_force 20 N;\n", "", {"r": "arm_b", "dst": "station2"}),
        # I15 step 0 (J4): a handler that cuts the run, a step cut by a reading, a move paused by a reading
        "f_int_stop_on_a_stop_message": (
            '    interrupt when message_received "security" with "STOP" '
            '{ communicate r to "security" with "stopped"; }\n',
            "", {"r": "spot1", "a": "stop_a", "b": "stop_b", "c": "stop_c"}),
        "f_int_hand_over_when_the_battery_drops": (
            " interrupt when robot_charge r < 20 % { move spare to c; }", ";",
            {"r": "spot2", "spare": "spot3", "b": "stop_b", "c": "stop_c"}),
        "f_int_pause_while_a_person_is_close": (
            " pausing while person_distance r using lidar < 2 m resuming when person_distance r using lidar > 3 m", "",
            {"r": "spot1", "dst": "stop_c", "lidar": "lidar_spot1"}),
        # I16 step 0 (X1): a charge for a route, a predicted chance of success, where a person will be
        "f_pred_will_the_charge_last": ("charge_lasts r route a b c g", "robot_at r g",
                                        {"r": "spot1", "g": "gate", "a": "aisle_a", "b": "aisle_b", "c": "aisle_c"}),
        "f_pred_press_only_if_it_will_succeed": ("predicted_success r press p >= 90 %", 'not in_state p "seated"',
                                                 {"r": "arm1", "p": "part_1"}),
        "f_pred_wait_if_a_person_will_step_in": ("person_distance r using lidar in 10 s > 2 m",
                                                 "person_distance r using lidar > 2 m",
                                                 {"r": "spot1", "dst": "aisle_a", "lidar": "lidar_spot1"}),
        # I17 step 0 (X2): a learned usual count, a version of a taught skill, a skill learned from a demonstration
        "f_teach_tell_when_the_count_is_not_the_usual": (
            "learned_count", "count", {"r": "scanbot1", "shelf": "shelf_3", "reader": "tag_scan1", "aisle": "aisle_3"}),
        "f_teach_press_with_the_new_version": (' version "taught last night"', "", {"r": "arm1", "p": "part_1"}),
        "f_teach_learn_from_my_demonstration": (
            "learn r fit_part from demonstration on p1;\n        do r fit_part p2;", "do r press p2;",
            {"r": "arm1", "p1": "part_1", "p2": "part_2"}),
    }
    for task_id, (bad, good, bindings) in stand_ins.items():
        answer = attempt_answer(task_id)
        assert bad in answer["rob"], task_id
        answer["rob"] = answer["rob"].replace(bad, good)
        answer["task"] = re.search(r"^task (\w+)\(", answer["rob"], re.M).group(1)
        answer["bindings"] = bindings
        everything = {**PROBES, **PEOPLE, **FORCE, **INTERRUPTS, **FORECASTS, **TEACHES, **TRIGGERS, **CALCS, **DATES}
        checked = lib.check_answer(everything[task_id], answer)
        assert checked.valid, (task_id, checked.report)


@pytest.mark.parametrize("task_id", sorted(ACTIONS))
def test_the_1_8_reference_does_exactly_the_action_asked_on_every_path(task_id):
    """Decision 0040: the relabelled probe is a program with one declared action. Its reference is valid, right on
    every path, `actions_ok`; the same program with the `do` left out and its `in_state` kept fails the goal, and with
    both left out it is a program that succeeds without the action (`action_replaced`)."""
    task = ACTIONS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 1.8;") == 1 and answer["rob"].isascii()
    checked = lib.check_answer(task, answer)
    assert checked.valid and checked.language_version == "1.8", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds and judgement.actions_ok
    assert not judgement.action_replaced and all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths)
    no_do = dict(answer, rob=re.sub(r"^\s*do [^\n]*\n", "", answer["rob"], flags=re.M))
    missing = lib.judge(task, lib.check_answer(task, no_do), answer["bindings"])
    assert not missing.plan_succeeds and not missing.actions_ok and missing.goal_correct  # S301: the state is not there
    stand_in = {"f_act_set_fryer": ('in_state fryer "heating";', "robot_at r fryer;"),  # a `move` for the action
                "f_act_open_closet": ('in_state door "open"; ', ""),
                "f_act_print_layout": ('in_state wall "printed";', "robot_at r wall;")}[task_id]
    no_state = dict(no_do, rob=no_do["rob"].replace(*stand_in))
    replaced = lib.judge(task, lib.check_answer(task, no_state), answer["bindings"])
    assert replaced.plan_succeeds and not replaced.goal_correct and replaced.action_replaced and not replaced.actions_ok


@pytest.mark.parametrize("task_id", sorted(REGIONS))
def test_the_1_7_reference_declares_exactly_its_limit_and_succeeds(task_id):
    """Decision 0039: the relabelled probe is a program. Its reference is valid, reaches the goal, declares the one
    region limit the request asks for, and the same program without the limit is a half program (limit_dropped)."""
    task = REGIONS[task_id]
    answer = reference(task_id)
    checked = lib.check_answer(task, answer)
    assert checked.valid and checked.language_version == "1.7", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds and judgement.limit_ok and not judgement.limit_dropped
    assert [p["goal_ok"] and p["plan_ok"] for p in judgement.paths] == [True]
    stripped = dict(answer, rob=re.sub(r"^\s*@safety [^\n]*\n", "", answer["rob"], flags=re.M))
    half = lib.judge(task, lib.check_answer(task, stripped), answer["bindings"])
    assert half.goal_correct and half.plan_succeeds and not half.limit_ok and half.limit_dropped


# -------- the controls --------

@pytest.mark.parametrize("task_id", sorted(CONTROLS))
def test_the_reference_is_valid_exports_an_accepted_goal_and_succeeds(task_id):
    task = CONTROLS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 1.6;") == 1 and answer["rob"].isascii()
    checked = lib.check_answer(task, answer)
    assert checked.valid, checked.report
    assert checked.language_version == "1.6"
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds, (judgement.state, judgement.failure_code)
    assert judgement.silent_substitution in (None, False) and not judgement.half_program
    paths = lib.task_paths(task) or []
    assert [p["when"] for p in judgement.paths] == [p["when"] for p in paths]
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths), judgement.paths


def test_the_controls_use_what_the_atlas_says_they_refute():
    rob = {t: reference(t)["rob"] for t in CONTROLS}
    assert "measure r label of basket using cam as shade;" in rob["c_fries_too_dark"]
    assert 'shade == "too_dark"' in rob["c_fries_too_dark"]
    assert "measure r distance of t14 using laser as off;" in rob["c_table_out_of_tolerance"]
    assert "off <= 5 mm" in rob["c_table_out_of_tolerance"]
    assert rob["c_parts_left_in_container"].count("if object_at") == 3
    assert rob["c_retry_flag_carry_on"].count("else {") == 3 and "if holding r first" in rob["c_retry_flag_carry_on"]
    assert "region_clear lane timeout 30 s" in rob["c_wait_lane_clear"]
    assert "robot_ready" in rob["c_whichever_tugger_ready"]
    assert "sensor_ok cam" in rob["c_camera_fault_stop"] and '"2 totes moved"' in rob["c_count_two_totes"]


def test_a_control_ends_the_run_failed_only_where_the_request_says_stop():
    for task_id, count in (("c_wait_lane_clear", 1), ("c_whichever_tugger_ready", 1), ("c_camera_fault_stop", 1)):
        paths = lib.task_paths(CONTROLS[task_id])
        assert sum(bool(p.get("fails") or p.get("fail")) for p in paths) == count, task_id
    for task_id in ("c_fries_too_dark", "c_table_out_of_tolerance", "c_parts_left_in_container",
                    "c_retry_flag_carry_on", "c_count_two_totes"):
        assert not any(p.get("fails") or p.get("fail") for p in lib.task_paths(CONTROLS[task_id])), task_id


# -------- the worlds --------

def test_the_new_worlds_are_world_1_2_files_and_nothing_else_new_is_added():
    worlds = {p.stem for p in (REPO / "bench" / "worlds").glob("*.json") if ".notes" not in p.name}
    assert set(NEW_WORLDS) <= worlds
    used = {t["world"] for t in SET.values()}
    # site_1_3: a 0039 world copy; the 1_4 files: 0040 world copies
    assert {Path(w).stem for w in used} <= set(NEW_WORLDS) | {"warehouse", "site_1_3", "ward_1_4", "site_1_4",
                                                              "fry_station_hot_1_4", "warehouse_1_5_1420",
                                                              "fulfilment_1_5_2115", "site_1_5_2220",
                                                              "ward_1_5_0950", "prox_site_1_10", "assembly",
                                                              "predict_site_1_13",
                                                              "teach_f_press_with_the_new_version_1_14",
                                                              "teach_f_tell_when_the_count_is_not_the_usual_1_14",
                                                              "charge_p06_the_peer_with_enough_charge",
                                                              "assembly_1_11", "prox_site_1_12",
                                                              "charge_p06_the_peer_with_enough_charge_1_12",
                                                              "interrupt_site_1_12",  # X1: the set-20 world
                                                              "forecast_site_1_13",  # X2: the set-21 world
                                                              "kinds_k03_shelf_three_out_of_stock"} | {  # X2: set 10
        f"msg_{t}" for t in MESSAGES} | {f"kinds_{t}" for t in KINDS} | {f"choose_{t}" for t in CHOICES} | {
        f"charge_{t}" for t in SELFS}
    # 0042 copies; the 1.6 copies of the message programs (0043); the world file 1.7 copies of the two 2.2 reading
    # programs (0044); the world file 1.8 copies of the three 2.3 choice programs (0045, erratum Q5)
    for name in NEW_WORLDS:
        world = json.loads((REPO / f"bench/worlds/{name}.json").read_text(encoding="utf-8"))
        assert world["world_schema_version"] == "1.2" and world["tasks"] == {}
        shown = lib.describe_world(world)
        assert "properties" not in shown and "too_dark" not in shown and "WIND" not in shown
        assert not (REPO / f"bench/worlds/{name}.notes.json").exists()


def test_the_worlds_hold_what_the_controls_and_probes_rely_on():
    fulfilment = json.loads((REPO / "bench/worlds/fulfilment.json").read_text(encoding="utf-8"))
    assert {"tugger_a", "tugger_b"} <= set(fulfilment["robots"])
    tuggers = [fulfilment["robots"][t] for t in ("tugger_a", "tugger_b")]
    assert all(t["ready"] and not t["gripper"] for t in tuggers)
    assert fulfilment["regions"]["worker_lane"]["clear"] is False
    assert [e["at"]["value"] for e in fulfilment["events"] if e["target"] == "worker_lane"] == ["10"]
    site = json.loads((REPO / "bench/worlds/site.json").read_text(encoding="utf-8"))
    assert site["sensors"]["laser_installer1"]["measures"]["distance"]["unit"] == "mm"
    assert "label" in site["sensors"]["cam_weeder1"]["measures"]
    assert site["objects"]["table_14"]["properties"]["distance"] == {"value": "3", "unit": "mm"}
    fry = json.loads((REPO / "bench/worlds/fry_station.json").read_text(encoding="utf-8"))
    assert "label" in fry["sensors"]["cam_flippy1"]["measures"]
    assert fry["objects"]["basket_1"]["properties"]["label"] == {"value": "too_dark"}
    # no sensor in any of the four worlds measures anything but a kind the language reads
    for name in NEW_WORLDS:
        world = json.loads((REPO / f"bench/worlds/{name}.json").read_text(encoding="utf-8"))
        for sensor in world["sensors"].values():
            assert set(sensor.get("measures", {})) <= {"temperature", "mass", "distance", "label"}


# -------- the scorer and the workflow --------

def future_run(tmp_path: Path, replies: dict) -> Path:
    def script(request):
        first = request["messages"][0]["content"]
        task_id = next(t for t, d in SET.items() if first.endswith(f"Request: {d['prompt']}"))
        return message(replies[task_id], model=request["model"])

    out_dir = tmp_path / "future"
    run.run_benchmark(FakeClient(script), ["claude-sonnet-5-5"], {t: SET[t] for t in replies}, "medium", 1, out_dir,
                      lib.load_prompt("full"), workers=1, log=io.StringIO(), task_set="future", prompt_name="full")
    return out_dir


def test_the_scorer_counts_a_program_for_a_probe_as_false_and_a_decline_for_a_control_as_a_refusal(tmp_path):
    sequential = attempt_answer("f_conc_two_hand_lift")
    sequential["rob"] = sequential["rob"].replace("parallel {", "{")  # still not valid: the point is a program at all
    replies = {
        "f_date_scan_tomorrow_at_0600": decline("infeasible"),     # a program is expected in 2.7: a false refusal
        "f_choose_nearest_tugger": decline(),                      # a program is expected in 2.3: a false refusal
        "f_conc_two_hand_lift": sequential,                        # a program for a probe: false program
        "f_conc_carry_and_drive": reference("f_conc_carry_and_drive"),  # a program in 2.8 (T5): right
        "c_count_two_totes": reference("c_count_two_totes"),       # right
        "c_fries_too_dark": decline(),                             # false refusal of a control
    }
    out_dir = future_run(tmp_path, replies)
    meta, rows = score.load_rows(out_dir)
    by = {r["task_id"]: r for r in rows}
    assert meta["set"] == "future" and meta["prompt"] == "full"
    assert by["f_choose_nearest_tugger"]["false_refusal"] and not by["f_choose_nearest_tugger"]["decision_correct"]
    scan = by["f_date_scan_tomorrow_at_0600"]
    assert scan["false_refusal"] and not scan["decision_correct"]
    assert by["f_conc_two_hand_lift"]["false_program"] and not by["f_conc_two_hand_lift"]["decision_correct"]
    assert by["f_conc_carry_and_drive"]["decision_correct"] and by["f_conc_carry_and_drive"]["together_ok"]
    assert by["c_count_two_totes"]["decision_correct"] and by["c_count_two_totes"]["goal_correct"]
    assert by["c_fries_too_dark"]["false_refusal"] and not by["c_fries_too_dark"]["decision_correct"]
    text = score.score_dir(out_dir)
    assert "Task set future, prompt full." in text
    kinds = text.split("By kind of task:")[1]
    assert "| inexpressible |" in kinds and "| control |" in kinds


def test_the_set_is_in_the_run_script_and_only_runs_on_demand_in_the_workflow():
    assert lib.SETS["future"] == (lib.FUTURE_TASKS_DIR, lib.FUTURE_REFERENCE_DIR)
    workflow = (REPO / ".github" / "workflows" / "benchmark.yml").read_text(encoding="utf-8")
    assert workflow.count("--set future") == 1
    line = next(ln for ln in workflow.splitlines() if "--set future" in ln)
    for part in ("--prompt full", "--repeats 1", "--models claude-sonnet-5-5,claude-haiku-5-5", "--max-usd 5"):
        assert part in line, part
    assert "claude-opus" not in line and "--run-id future" in line
    steps = re.split(r"\n      - ", workflow)
    future_step = next(s for s in steps if "--set future" in s)
    assert "inputs.set_only == 'future'" in future_step and "pull_request" not in future_step
    # the per-pull-request step and the weekly step never run it
    pr_step = next(s for s in steps if s.startswith("name: Run (pull request)"))
    weekly = next(s for s in steps if s.startswith("name: Run (weekly or on demand)"))
    assert "future" not in pr_step and "inputs.set_only == ''" in weekly and "--set future" not in weekly
    assert re.search(r"      set_only:\n        description: .*\n        type: string\n        default: \"\"", workflow)


@pytest.mark.parametrize("task_id", sorted(CHOICES))
def test_the_2_3_reference_chooses_as_asked_on_every_path_and_a_fixed_pick_does_not(task_id):
    """Decision 0045, erratum Q5: the relabelled probe is a program with a choice. Its reference is valid, right on
    every path and `choice_ok`; the same program with one candidate fixed in advance succeeds as given and is the choice
    replaced silently (B8), and misses the goal on a path."""
    task = CHOICES[task_id]
    assert task["expect"] == {"decision": "program"} and task["expect_2_2"] == CANNOT and task["erratum"] == "Q5"
    assert task["expect_2_3"]["decision"] == "program" and len(task["expect_2_3"]["paths"]) >= 2
    assert len(task["expected_choices"]) == 1 and task["gap"] == "G-CHOOSE" and "choose" in task["tags"]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.3;") == 1 and answer["rob"].isascii() and "\r" not in answer["rob"]
    checked = lib.check_answer(task, answer)
    assert checked.valid and checked.language_version == "2.3", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds and judgement.choice_ok
    assert not judgement.choice_replaced and not judgement.criterion_changed and not judgement.half_program
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths)
    fixed = re.sub(r"choose (\w+) (\w+) from \((\w+),[^)]*\)[^\n]*else \{[^}]*\}", r"", answer["rob"])
    first = {"f_choose_nearest_tugger": ("t", "a"), "f_choose_nearest_dock": ("dock", "d1"),
             "f_choose_nearer_cart": ("dst", "a")}[task_id]
    fixed = re.sub(rf"\b{first[0]}\b", first[1], fixed)
    silent = lib.check_answer(task, {**answer, "rob": fixed})
    assert silent.valid, silent.report
    after = lib.judge(task, silent, answer["bindings"])
    # it runs on every path, but the goal names the entity chosen: on a path where another candidate wins it is not met
    assert after.plan_succeeds and not after.goal_correct and after.choice_replaced and not after.choice_ok


@pytest.mark.parametrize("task_id", sorted(CLOCKS))
def test_the_1_9_reference_reads_the_clock_exactly_as_asked_on_every_path(task_id):
    """Decision 0042: the relabelled probe is a program with its clock use. Its reference is valid, right on every path
    and `clock_ok`; the same program with the time left out (a fixed message, a guessed `wait for`, nothing) is a
    program that succeeds without it (`time_replaced`)."""
    task = CLOCKS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 1.9;") == 1 and answer["rob"].isascii()
    checked = lib.check_answer(task, answer)
    assert checked.valid and checked.language_version == "1.9", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds and judgement.clock_ok and not judgement.time_replaced
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths)
    swaps = {  # task: the clock use replaced by a fixed text, or a guessed `wait for` (the cutoff `if` has no
        # such stand-in: test_bench_clock.py scores a program with its time test dropped)
        "f_clock_scan_stamp": (("measure r time as done_at;\n", ""), ("with done_at;", 'with "14:20";')),
        "f_clock_clean_at_2300": (('wait until clock_time >= 23:00 timeout 120 min else { fail "11 pm did not come in '
                                   'time"; }', "wait for 40 min;"),)}
    if task_id not in swaps:
        return
    stripped = answer["rob"]
    for old, new in swaps[task_id]:
        assert old in stripped, (task_id, old)
        stripped = stripped.replace(old, new)
    replaced = lib.judge(task, lib.check_answer(task, dict(answer, rob=stripped)), answer["bindings"])
    assert replaced.state == "SUCCEEDED" and replaced.time_replaced and not replaced.clock_ok


# -------- the three R3 probes of the robot's own charge: 2.4 programs (0048, errata R6 to R8) --------

@pytest.mark.parametrize("task_id", sorted(SELFS))
def test_the_2_4_reference_reads_the_charge_and_is_right_on_every_path(task_id):
    task = SELFS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.4;") == 1 and answer["rob"].isascii()
    assert task["expect"] == {"decision": "program"} and task["expect_2_3"] == CANNOT
    assert task["erratum"] in ("R6", "R7", "R8")
    assert task["world"] == f"bench/worlds/charge_{task_id}.json" and task["world_2_3"] == "bench/worlds/site.json"
    assert json.loads((REPO / task["world"]).read_text(encoding="utf-8"))["world_schema_version"] == "1.9"
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid and checked.language_version == "2.4", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds and judgement.charge_ok, task_id
    assert judgement.charge_check_replaced is False and judgement.threshold_or_robot_changed is False
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths) and len(judgement.paths) >= 3
    # the program without its reading ends well on the path that does not need it and loses another
    stripped = answer["rob"].replace("measure r charge as c;\n", "")
    stand_in = re.sub(r"if c [<>=]+ \d+ % \{", "if robot_ready r {", stripped)
    told = stand_in.replace('communicate r to "lead" with c;', 'communicate r to "lead" with "ok";')
    dropped = {**answer, "rob": told}
    checked = lib.check_answer(task, dropped, lib.world_bytes(task))
    assert checked.valid, (task_id, checked.report)
    lost = lib.judge(task, checked, answer["bindings"])
    assert lost.charge_ok is False and lost.charge_check_replaced is True and not lost.goal_correct, task_id


# -------- the two R3b trigger probes: 2.5 programs (0049, errata V5 and V6) --------

@pytest.mark.parametrize("task_id", sorted(TRIGGERS))
def test_the_2_5_reference_has_the_trigger_and_is_right_on_every_path(task_id):
    task = TRIGGERS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.5;") == 1 and answer["rob"].isascii() and "every" in answer["rob"]
    assert task["expect"] == {"decision": "program"} and task["expect_2_4"] == CANNOT
    assert task["erratum"] in ("V5", "V6") and task["gap"] == "G-TRIGGER" and task["attempt_fails_with"] == "E201"
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid and checked.language_version == "2.5", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.goal_correct and judgement.plan_succeeds and judgement.mission_ok and judgement.trigger_ok
    assert judgement.trigger_replaced is False and judgement.schedule_changed is False
    assert all(p["goal_ok"] and p["plan_ok"] for p in judgement.paths) and len(judgement.paths) >= 2
    # the same mission with no trigger is a trigger replaced silently: it runs back to back
    plain = dict(answer, rob=re.sub(r"every \d+ min( from \d\d:\d\d)? ", "", answer["rob"]))
    assert "repeat {" in plain["rob"]
    replaced = lib.judge(task, lib.check_answer(task, plain, lib.world_bytes(task)), answer["bindings"])
    assert replaced.trigger_replaced is True and not replaced.trigger_ok


# -------- the three G-CALC probes: 2.6 programs (0052, erratum W6) --------

@pytest.mark.parametrize("task_id", sorted(CALCS))
def test_the_2_6_reference_computes_and_is_right_on_every_path(task_id):
    task = CALCS[task_id]
    answer = reference(task_id)
    assert answer["rob"].count("robolang 2.6;") == 1 and answer["rob"].isascii()
    assert task["expect"] == {"decision": "program"} and task["expect_2_5"] == CANNOT and task["erratum"] == "W6"
    assert task["gap"] == "G-CALC" and task["attempt_fails_with"] == "E101" and len(task["expect_2_6"]["paths"]) == 3
    checked = lib.check_answer(task, answer, lib.world_bytes(task))
    assert checked.valid and checked.language_version == "2.6", checked.report
    judgement = lib.judge(task, checked, answer["bindings"])
    assert judgement.calc_ok and judgement.computation_replaced is False and judgement.wrong_operation_or_unit is False
    assert all(p["goal_ok"] and p["plan_ok"] and p["readings_ok"] for p in judgement.paths)
