"""
Core 0.3 producers (spec/core-v0.3.md, spec/delegate-core-0.3.md, decision 0063 R1-R10, PR B):
`export-goal --core 0.3`, `simulate --core 0.3`, `delegate --core 0.3` (including `in_state` matching,
normative constraint honouring, stricter-limit merging, and rejection codes), and end-to-end benchmark-family
tests across sets 6 (`regions`), 7 (`actions`), 18 (`people`), and 19 (`force`).
Core 0.1 and Core 0.2 outputs remain unchanged.
"""

from __future__ import annotations
import io
import json
import os
from copy import deepcopy
from pathlib import Path

import pytest

from robolang import delegate as delegate_mod
from robolang.cli import main
from robolang.core import Context, check_message, sign_sim, time_ms
from robolang.delegate import DelegateError, Plan, delegate
from robolang.export_goal import ExportError, export_goal, simulation_key
from robolang.ir import compile_source
from robolang.sim import load_world
from robolang.sim.outcome import SIM_KEY, SIM_KEY_REF

ROOT = Path(__file__).resolve().parent.parent
SENDER = "rl:agent:planner-1"
V03 = frozenset({"0.3"})
V012 = frozenset({"0.1", "0.2"})
ALL_V = frozenset({"0.1", "0.2", "0.3"})


def invoke(*argv: str):
    out, err = io.StringIO(), io.StringIO()
    previous = Path.cwd()
    os.chdir(ROOT)
    try:
        code = main(list(argv), out=out, err=err)
    finally:
        os.chdir(previous)
    return code, out.getvalue(), err.getvalue()


def check_v03(message: dict, versions: frozenset[str] = V03):
    key_ref = message["signature"]["key"]
    ctx = Context(receiver=message["recipient"], now_ms=time_ms(message["sent_at"]), clock_tolerance_ms=500,
                  max_message_lifetime_ms=60_000, keys={key_ref: simulation_key(key_ref)}, versions=versions)
    return check_message(json.dumps(message).encode("utf-8"), ctx)


def accepted_v03(message: dict):
    receipt = check_v03(message, V03)
    assert receipt.accepted, receipt
    return receipt


def write_world(tmp_path: Path, name: str, doc: dict) -> Path:
    path = tmp_path / name
    path.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    return path


def base_world(*, honours: list[str] | None = None, door_state: str | None = "closed",
               charger_state: str | None = "free", max_speed: str = "1.0",
               tasks: dict | None = None) -> dict:
    obj_door = {
        "present": True,
        "location": "closet",
        "class": "door",
        "mass": {"value": "15", "unit": "kg", "uncertainty": "0.5"},
    }
    if door_state is not None:
        obj_door["state"] = door_state
    doc = {
        "world_schema": "robolang.sim.world",
        "world_schema_version": "1.11",
        "locations": ["home", "closet", "ward", "charger", "wet_bay"],
        "regions": {
            "wet_floor": {"clear": False, "contains": ["wet_bay"]},
            "safe_zone": {"clear": True, "contains": ["home", "closet", "ward", "charger"]},
        },
        "robots": {
            "bot1": {
                "ready": True,
                "location": "home",
                "gripper": True,
                "max_speed": [{"value": max_speed, "unit": "m/s"}],
                "honours": ["no_go_region", "in_region", "min_person_distance", "max_contact_force"]
                if honours is None else honours,
                "actions": {
                    "open": {"target": "object", "result": "open"},
                    "charge": {"target": "location", "result": "charging"},
                },
                "grip_force": {"min": {"value": "2", "unit": "N"}, "max": {"value": "30", "unit": "N"}},
            },
        },
        "objects": {
            "door_1": obj_door,
            "kit_1": {
                "present": True,
                "location": "closet",
                "class": "kit",
                "mass": {"value": "1.2", "unit": "kg", "uncertainty": "0.1"},
            },
        },
        "sensors": {
            "lidar1": {
                "robot": "bot1",
                "available": True,
                "measures": {
                    "person_distance": {
                        "range": {"value": "10", "unit": "m"},
                        "uncertainty": {"value": "0.1", "unit": "m"},
                    },
                },
            },
        },
        "events": [],
        "tasks": tasks or {},
    }
    if charger_state is not None:
        doc["location_states"] = {"charger": charger_state}
    return doc


# -------- export-goal --core 0.3 --------

def test_default_stays_01_and_02_stays_unchanged():
    cmd = ["export-goal", "examples/handover.rob", "--world", "examples/world.json",
           "--from", SENDER, "--to", "rl:robot:arm1"]
    _, default_out, _ = invoke(*cmd)
    _, out_01, _ = invoke(*cmd, "--core", "0.1")
    _, out_02, _ = invoke(*cmd, "--core", "0.2")
    assert default_out == out_01
    assert json.loads(out_01)["schema_version"] == "0.1"
    assert json.loads(out_02)["schema_version"] == "0.2"


def test_export_in_state_object_and_location_and_mixed(tmp_path):
    source = """robolang 1.8;
task open_and_fetch(robot r, object door, object kit, location closet, location dst, location charger) {
    goal {
        in_state door "open";
        object_at kit dst;
        in_state charger "charging";
    }
    plan {
        move r to closet;
        do r open door;
        grasp r kit;
        move r to dst;
        place r kit at dst;
        move r to charger;
        do r charge charger;
    }
}
"""
    rob = tmp_path / "t.rob"
    rob.write_text(source, encoding="utf-8")
    world = write_world(tmp_path, "w.json", base_world(tasks={
        "open_and_fetch": {"bindings": {
            "r": "bot1", "door": "door_1", "kit": "kit_1", "closet": "closet", "dst": "ward", "charger": "charger",
        }},
    }))
    # Core 0.1 and 0.2 still refuse with X606 and point to --core 0.3
    for old in ("0.1", "0.2"):
        code, out, err = invoke("export-goal", str(rob), "--world", str(world), "--from", SENDER, "--core", old)
        assert code == 6 and not out and "error[X606]" in err and "--core 0.3" in err

    # Core 0.3 exports cleanly and validates under Core 0.3 only
    code, out, err = invoke("export-goal", str(rob), "--world", str(world), "--from", SENDER, "--core", "0.3")
    assert code == 0, err
    msg = json.loads(out)
    assert msg["schema_version"] == "0.3"
    alt = msg["payload"]["goal"]["alternatives"][0]
    assert alt["desired_state"] == [
        {"subject": "rl:thing:door_1", "property": "in_state", "value": "open"},
        {"subject": "rl:thing:kit_1", "property": "located_in", "value": "rl:place:ward"},
        {"subject": "rl:place:charger", "property": "in_state", "value": "charging"},
    ]
    assert [c["property"] for c in alt["success_criteria"]] == ["in_state", "located_in", "in_state"]
    accepted_v03(msg)
    old_receipt = check_v03(msg, V012)
    assert not old_receipt.accepted and old_receipt.code == "C102"


def test_export_safety_constraints_si_normalization(tmp_path):
    source = """robolang 2.10;
task safe_move(robot r, location dst, region wet, region safe) {
    @safety max_speed 0.5 m/s;
    @safety no_go_region wet;
    @safety in_region safe;
    @safety min_person_distance 250 cm;
    @safety max_contact_force 0.025 kN;
    goal { robot_at r dst; }
    plan { move r to dst; }
}
"""
    rob = tmp_path / "safe.rob"
    rob.write_text(source, encoding="utf-8")
    world = write_world(tmp_path, "w.json", base_world(tasks={
        "safe_move": {"bindings": {"r": "bot1", "dst": "ward", "wet": "wet_floor", "safe": "safe_zone"}},
    }))
    code, out, err = invoke("export-goal", str(rob), "--world", str(world), "--from", SENDER, "--core", "0.3")
    assert code == 0, err
    msg = json.loads(out)
    assert msg["payload"]["goal"]["constraints"] == [
        {"kind": "max_speed", "limit": {"value": "0.5", "unit": "m/s"}},
        {"kind": "no_go_region", "region": "rl:region:wet_floor"},
        {"kind": "in_region", "region": "rl:region:safe_zone"},
        {"kind": "min_person_distance", "limit": {"value": "2.5", "unit": "m"}},
        {"kind": "max_contact_force", "limit": {"value": "25", "unit": "N"}},
    ]
    accepted_v03(msg)


def test_export_mm_distance_exact_si_and_contradictory_region_refused(tmp_path):
    mm_source = """robolang 2.9;
task sep_mm(robot r, location dst) {
    @safety min_person_distance 750 mm;
    goal { robot_at r dst; }
    plan { move r to dst; }
}
"""
    rob = tmp_path / "mm.rob"
    rob.write_text(mm_source, encoding="utf-8")
    world = write_world(tmp_path, "w.json", base_world(tasks={"sep_mm": {"bindings": {"r": "bot1", "dst": "ward"}}}))
    code, out, err = invoke("export-goal", str(rob), "--world", str(world), "--from", SENDER, "--core", "0.3")
    assert code == 0, err
    msg = json.loads(out)
    assert msg["payload"]["goal"]["constraints"] == [
        {"kind": "min_person_distance", "limit": {"value": "0.75", "unit": "m"}},
    ]
    accepted_v03(msg)

    # Two distinct parameters bound to the SAME world region with opposite kinds -> X605 (never emits C104)
    conflict = """robolang 1.7;
task conflict(robot r, location dst, region a, region b) {
    @safety no_go_region a;
    @safety in_region b;
    goal { robot_at r dst; }
    plan { move r to dst; }
}
"""
    rob_c = tmp_path / "c.rob"
    rob_c.write_text(conflict, encoding="utf-8")
    world_c = write_world(tmp_path, "wc.json", base_world(tasks={
        "conflict": {"bindings": {"r": "bot1", "dst": "ward", "a": "wet_floor", "b": "wet_floor"}},
    }))
    code, out, err = invoke("export-goal", str(rob_c), "--world", str(world_c), "--from", SENDER, "--core", "0.3")
    assert code == 6 and not out and "error[X605]" in err


def test_export_03_keeps_out_of_scope_refusals(tmp_path):
    world = write_world(tmp_path, "w.json", base_world())
    cases = [
        ("X612", """robolang 2.10;
task step_force(robot r, object k, location c, location d) {
    goal { object_at k d; }
    plan { move r to c; grasp r k with at most 10 N; move r to d; place r k at d; }
}""", ["--bind", "r=bot1", "k=kit_1", "c=closet", "d=ward"]),
        ("X611", """robolang 2.9;
task live_people(robot r, location d, sensor s) {
    goal { robot_at r d; }
    plan { measure r person_distance using s as p; move r to d; }
}""", ["--bind", "r=bot1", "d=ward", "s=lidar1"]),
        ("X613", """robolang 2.11;
task with_int(robot r, location d, region wet) {
    goal { robot_at r d; }
    interrupt when not region_clear wet { fail "stopped"; }
    plan { move r to d; }
}""", ["--bind", "r=bot1", "d=ward", "wet=wet_floor"]),
        ("X614", """robolang 2.12;
task with_fc(robot r, location d) {
    goal { robot_at r d; }
    plan { measure r runtime_left as left; move r to d; }
}""", ["--bind", "r=bot1", "d=ward"]),
        ("X615", """robolang 2.13;
task with_ver(robot r, object door, location c) {
    goal { in_state door "open"; }
    plan { move r to c; do r open door version 1; }
}""", ["--bind", "r=bot1", "door=door_1", "c=closet"]),
        ("X601", """robolang 1.8;
task neg_state(robot r, object door, location c) {
    goal { not in_state door "closed"; }
    plan { move r to c; do r open door; }
}""", ["--bind", "r=bot1", "door=door_1", "c=closet"]),
    ]
    for expected_code, source, bind in cases:
        rob = tmp_path / f"{expected_code}.rob"
        rob.write_text(source, encoding="utf-8")
        code, out, err = invoke("export-goal", str(rob), "--world", str(world), *bind,
                                "--from", SENDER, "--core", "0.3")
        assert code == 6 and not out and f"error[{expected_code}]" in err, (expected_code, err)


def test_export_03_refuses_invalid_state_label(tmp_path):
    long_label = "a" * 129
    source = f"""robolang 1.8;
task long_lbl(robot r, object door, location c) {{
    goal {{ in_state door "{long_label}"; }}
    plan {{ move r to c; do r open door; }}
}}
"""
    task = compile_source(source, "long.rob").ir.tasks[0]
    w_bytes = json.dumps(base_world(tasks={
        "long_lbl": {"bindings": {"r": "bot1", "door": "door_1", "c": "closet"}},
    })).encode("utf-8")
    world = load_world(w_bytes, "w.json", task)
    with pytest.raises(ExportError) as exc:
        export_goal(task, world, sender=SENDER, core="0.3")
    assert exc.value.code == "X606"


# -------- simulate --core 0.3 --------

def test_simulate_03_emits_in_state_observations_and_fails_closed_on_unknown(tmp_path):
    source = """robolang 1.8;
task open_door(robot r, object door, location c) {
    goal { in_state door "open"; }
    plan { move r to c; do r open door; }
}
"""
    rob = tmp_path / "open.rob"
    rob.write_text(source, encoding="utf-8")
    world_ok = write_world(tmp_path, "ok.json", base_world(tasks={
        "open_door": {"bindings": {"r": "bot1", "door": "door_1", "c": "closet"}},
    }))

    # 0.2 still returns null core_outcome for in_state
    code, out02, err = invoke("simulate", str(rob), "--world", str(world_ok), "--core", "0.2")
    assert code == 0, err
    assert json.loads(out02)["core_outcome"] is None

    # 0.3 emits valid signed in_state observation
    code, out03, err = invoke("simulate", str(rob), "--world", str(world_ok), "--core", "0.3")
    assert code == 0, err
    rec = json.loads(out03)
    co = rec["core_outcome"]
    assert co["outcome"]["status"] == "succeeded"
    assert co["outcome"]["verification"]["met_alternative"] == 0
    assert co["outcome"]["verification"]["criteria_results"] == [
        {"alternative": 0, "criterion": 0, "met": True, "evidence": [co["evidence"][0]["id"]]},
    ]
    obs = co["evidence"][0]
    assert (obs["subject"], obs["property"], obs["value"]) == ("rl:thing:door_1", "in_state", "open")

    # Unknown final state fails closed (S302 -> status unknown, evidence_missing, no observation)
    noop = """robolang 1.8;
task check_door(robot r, object door, location c) {
    goal { in_state door "open"; }
    plan { move r to c; }
}
"""
    rob_unk = tmp_path / "unk.rob"
    rob_unk.write_text(noop, encoding="utf-8")
    world_unk = write_world(tmp_path, "unk.json", base_world(door_state=None, tasks={
        "check_door": {"bindings": {"r": "bot1", "door": "door_1", "c": "closet"}},
    }))
    code, out_unk, _ = invoke("simulate", str(rob_unk), "--world", str(world_unk), "--core", "0.3")
    assert code == 4
    rec_unk = json.loads(out_unk)
    assert rec_unk["failure"]["code"] == "S302"
    co_unk = rec_unk["core_outcome"]
    assert co_unk["outcome"]["status"] == "unknown"
    assert co_unk["outcome"]["reasons"] == [{"code": "evidence_missing"}]
    assert co_unk["outcome"]["verification"] is None
    assert co_unk["evidence"] == []


# -------- delegate --core 0.3 --------

def test_delegate_03_in_state_reindexing_and_tamper_detection(tmp_path):
    planner_src = """robolang 1.8;
task planner_goal(robot r, object door, object kit, location closet, location dst) {
    goal {
        in_state door "open";
        object_at kit dst;
    }
    plan {
        move r to closet;
        do r open door;
        grasp r kit;
        move r to dst;
        place r kit at dst;
    }
}
"""
    # Library task lists the goal triples in reverse order!
    library_src = """robolang 1.8;
task local_fetch(robot r, object door, object kit, location closet, location dst) {
    goal {
        object_at kit dst;
        in_state door "open";
    }
    plan {
        move r to closet;
        do r open door;
        grasp r kit;
        move r to dst;
        place r kit at dst;
    }
}
"""
    p_rob = tmp_path / "planner.rob"
    l_rob = tmp_path / "library.rob"
    p_rob.write_text(planner_src, encoding="utf-8")
    l_rob.write_text(library_src, encoding="utf-8")
    bindings = {"r": "bot1", "door": "door_1", "kit": "kit_1", "closet": "closet", "dst": "ward"}
    w = write_world(tmp_path, "w.json", base_world(tasks={
        "planner_goal": {"bindings": bindings},
        "local_fetch": {"bindings": bindings},
    }))

    code, out, err = invoke("delegate", str(p_rob), "--world", str(w), "--plans", str(l_rob),
                            "--from", SENDER, "--to", "rl:robot:bot1", "--core", "0.3")
    assert code == 0, err
    rec = json.loads(out)
    assert all(m["document"]["schema_version"] == "0.3" and m["receipt"]["status"] == "accepted"
               for m in rec["messages"])
    assert rec["planner_verdict"]["status"] == "succeeded"
    assert rec["planner_verdict"]["met_alternative"] == 0
    assert rec["planner_verdict"]["reasons"] == []
    # Re-indexed to proposal order: criterion 0 is in_state door "open", criterion 1 is object_at kit dst
    outcome_msg = next(m["document"] for m in rec["messages"] if m["document"]["type"] == "outcome")
    assert [r["criterion"] for r in outcome_msg["payload"]["outcome"]["verification"]["criteria_results"]] == [0, 1]

    # Tamper in_state observation value ("open" -> "closed") and re-sign as SIM -> planner catches claim_not_supported
    task = compile_source(planner_src, "p.rob").ir.tasks[0]
    lib_ir = compile_source(library_src, "l.rob").ir
    plan = Plan("l.rob", library_src.encode("utf-8"), lib_ir.tasks, lib_ir.language_version)
    w_bytes = w.read_bytes()
    world = load_world(w_bytes, "w.json", task)

    def tamper_in_state(message: dict) -> dict:
        if message["type"] != "outcome":
            return message
        copy = deepcopy(message)
        for idx, obs in enumerate(copy["payload"]["evidence"]):
            if obs["property"] == "in_state":
                tampered = dict(obs, value="closed")
                tampered.pop("signature", None)
                copy["payload"]["evidence"][idx] = sign_sim(tampered, SIM_KEY_REF, SIM_KEY)
        copy.pop("signature", None)
        ref = "rl:robot:bot1#k1"
        return sign_sim(copy, ref, simulation_key(ref))

    deleg = delegate(task, world, sender=SENDER, recipient="rl:robot:bot1", library=[plan],
                     robot_world=w_bytes, intercept=tamper_in_state, core="0.3")
    assert deleg.status == "unknown" and not deleg.verified
    assert any(r["code"] == "claim_not_supported" and r["criterion"] == 0
               for r in deleg.record["planner_verdict"]["reasons"])


def test_delegate_03_inherits_and_tightens_safety_constraints(tmp_path):
    # Planner proposes max_speed 0.5, no_go_region wet_floor, in_region safe_zone,
    # min_person_distance 250 cm (2.5 m), max_contact_force 20 N.
    planner_src = """robolang 2.10;
task safe_delivery(robot r, location dst, region wet, region safe) {
    @safety max_speed 0.5 m/s;
    @safety no_go_region wet;
    @safety in_region safe;
    @safety min_person_distance 250 cm;
    @safety max_contact_force 20 N;
    goal { robot_at r dst; }
    plan { move r to dst; }
}
"""
    # Reusable library plan has NO region parameters and declares looser speed (0.8 m/s),
    # stricter contact force (15 N), and looser separation (1.5 m).
    library_src = """robolang 2.10;
task generic_move(robot r, location dst) {
    @safety max_speed 0.8 m/s;
    @safety min_person_distance 1.5 m;
    @safety max_contact_force 15 N;
    goal { robot_at r dst; }
    plan { move r to dst; }
}
"""
    p_rob = tmp_path / "p.rob"
    l_rob = tmp_path / "l.rob"
    p_rob.write_text(planner_src, encoding="utf-8")
    l_rob.write_text(library_src, encoding="utf-8")
    w = write_world(tmp_path, "w.json", base_world(tasks={
        "safe_delivery": {"bindings": {"r": "bot1", "dst": "ward", "wet": "wet_floor", "safe": "safe_zone"}},
        "generic_move": {"bindings": {"r": "bot1", "dst": "ward"}},
    }))

    code, out, err = invoke("delegate", str(p_rob), "--world", str(w), "--plans", str(l_rob),
                            "--from", SENDER, "--to", "rl:robot:bot1", "--core", "0.3")
    assert code == 0, err
    rec = json.loads(out)
    assert rec["planner_verdict"]["status"] == "succeeded"
    limits = {entry["limit"]["kind"]: entry for entry in rec["robot_run"]["safety_limits"]}
    # Stricter limit wins for every scalar constraint:
    assert limits["max_speed"]["limit"]["limit"] == {"value": "0.5", "unit": "m/s"}
    assert limits["min_person_distance"]["limit"]["limit"] == {"value": "2.5", "unit": "m"}
    assert limits["max_contact_force"]["limit"]["limit"] == {"value": "15", "unit": "N"}
    # Inherited region limits were added and checked against the world (never enforced)
    assert limits["no_go_region"]["status"] == "checked_against_world_not_enforced"
    assert limits["in_region"]["status"] == "checked_against_world_not_enforced"
    assert rec["robot_run"]["bindings"][limits["no_go_region"]["limit"]["region"]] == "wet_floor"
    assert rec["robot_run"]["bindings"][limits["in_region"]["limit"]["region"]] == "safe_zone"


@pytest.mark.parametrize("honours,source,bindings,expected_reason", [
    # Unhonoured no_go_region -> capability_unsupported
    (["in_region", "min_person_distance", "max_contact_force"], """robolang 1.7;
task t(robot r, location dst, region wet) {
    @safety no_go_region wet;
    goal { robot_at r dst; }
    plan { move r to dst; }
}""", {"r": "bot1", "dst": "ward", "wet": "wet_floor"}, "capability_unsupported"),
    # Unhonoured min_person_distance -> capability_unsupported
    (["no_go_region", "in_region", "max_contact_force"], """robolang 2.9;
task t(robot r, location dst) {
    @safety min_person_distance 2 m;
    goal { robot_at r dst; }
    plan { move r to dst; }
}""", {"r": "bot1", "dst": "ward"}, "capability_unsupported"),
    # Unhonoured max_contact_force -> capability_unsupported
    (["no_go_region", "in_region", "min_person_distance"], """robolang 2.10;
task t(robot r, location dst) {
    @safety max_contact_force 20 N;
    goal { robot_at r dst; }
    plan { move r to dst; }
}""", {"r": "bot1", "dst": "ward"}, "capability_unsupported"),
    # Speed above robot's 1.0 m/s max -> capability_insufficient
    (None, """robolang 1.3;
task t(robot r, location dst) {
    @safety max_speed 2.0 m/s;
    goal { robot_at r dst; }
    plan { move r to dst; }
}""", {"r": "bot1", "dst": "ward"}, "capability_insufficient"),
    # Target wet_bay lies inside no_go_region wet_floor -> capability_insufficient
    (None, """robolang 1.7;
task t(robot r, location dst, region wet) {
    @safety no_go_region wet;
    goal { robot_at r dst; }
    plan { move r to dst; }
}""", {"r": "bot1", "dst": "wet_bay", "wet": "wet_floor"}, "capability_insufficient"),
    # Target wet_bay lies outside in_region safe_zone -> capability_insufficient
    (None, """robolang 1.7;
task t(robot r, location dst, region safe) {
    @safety in_region safe;
    goal { robot_at r dst; }
    plan { move r to dst; }
}""", {"r": "bot1", "dst": "wet_bay", "safe": "safe_zone"}, "capability_insufficient"),
])
def test_delegate_03_constraint_rejections(tmp_path, honours, source, bindings, expected_reason):
    rob = tmp_path / "t.rob"
    rob.write_text(source, encoding="utf-8")
    lib_src = """robolang 1.3;
task lib_move(robot r, location dst) {
    goal { robot_at r dst; }
    plan { move r to dst; }
}
"""
    lib_rob = tmp_path / "lib.rob"
    lib_rob.write_text(lib_src, encoding="utf-8")
    w = write_world(tmp_path, "w.json", base_world(honours=honours, tasks={
        "t": {"bindings": bindings},
        "lib_move": {"bindings": {"r": "bot1", "dst": bindings["dst"]}},
    }))
    code, out, err = invoke("delegate", str(rob), "--world", str(w), "--plans", str(lib_rob),
                            "--from", SENDER, "--to", "rl:robot:bot1", "--core", "0.3")
    assert code == 7, err
    rec = json.loads(out)
    assert rec["robot_run"] is None
    assert rec["planner_verdict"]["status"] == "rejected"
    assert rec["planner_verdict"]["reasons"] == [{"code": expected_reason}]


def test_delegate_03_rejects_unknown_region_and_unhonoured_constraint_kind(tmp_path):
    source = """robolang 1.3;
task go(robot r, location dst) {
    goal { robot_at r dst; }
    plan { move r to dst; }
}
"""
    task = compile_source(source, "go.rob").ir.tasks[0]
    w_bytes = json.dumps(base_world(tasks={"go": {"bindings": {"r": "bot1", "dst": "ward"}}})).encode("utf-8")
    world = load_world(w_bytes, "w.json", task)
    plan = Plan("go.rob", source.encode("utf-8"), (task,), "1.3")

    def inject_constraint(constraint: dict):
        def hook(message: dict) -> dict:
            if message["type"] != "propose_goal":
                return message
            copy = deepcopy(message)
            copy["payload"]["goal"]["constraints"].append(constraint)
            copy.pop("signature", None)
            ref = f"{SENDER}#k1"
            return sign_sim(copy, ref, simulation_key(ref))
        return hook

    for extra in (
        {"kind": "no_go_region", "region": "rl:region:ghost_zone"},
        {"kind": "avoid_place", "place": "rl:place:wet_bay"},
    ):
        deleg = delegate(task, world, sender=SENDER, recipient="rl:robot:bot1", library=[plan],
                         robot_world=w_bytes, intercept=inject_constraint(extra), core="0.3")
        assert deleg.rejected and deleg.status == "rejected"
        assert deleg.record["robot_run"] is None
        assert deleg.record["planner_verdict"]["reasons"] == [{"code": "capability_unsupported"}]


def test_delegate_03_still_refuses_physical_mode(tmp_path):
    source = """robolang 1.8;
task open_door(robot r, object door, location c) {
    goal { in_state door "open"; }
    plan { move r to c; do r open door; }
}
"""
    task = compile_source(source, "o.rob").ir.tasks[0]
    w_bytes = json.dumps(base_world(tasks={
        "open_door": {"bindings": {"r": "bot1", "door": "door_1", "c": "closet"}},
    })).encode("utf-8")
    world = load_world(w_bytes, "w.json", task)
    plan = Plan("o.rob", source.encode("utf-8"), (task,), "1.8")
    with pytest.raises(DelegateError) as exc:
        delegate(task, world, sender=SENDER, recipient="rl:robot:bot1", library=[plan],
                 robot_world=w_bytes, mode="physical", core="0.3")
    assert exc.value.code == "D701"


# -------- Benchmark-family end-to-end tests (0063 section 5 criterion 2) --------

def _bench_world_with_bindings(world_rel: str, task_name: str, bindings: dict[str, str],
                               *, add_masses: bool = False, patch_honours: tuple[str, list[str]] | None = None) -> dict:
    doc = json.loads((ROOT / world_rel).read_text(encoding="utf-8"))
    if add_masses:
        for obj in doc.get("objects", {}).values():
            obj.setdefault("mass", {"value": "1", "unit": "kg", "uncertainty": "0.1"})
    if patch_honours is not None:
        robot_id, honours = patch_honours
        doc["robots"][robot_id]["honours"] = honours
    doc["tasks"][task_name] = {"bindings": bindings}
    return doc


def test_bench_set6_regions_r01_and_r02(tmp_path):
    # Set 6: r01_runner_keep_off_hot (`no_go_region`) + r02_tug_stay_in_lane (`in_region`)
    for ref_rob, ref_meta, world_rel, robot_id, expected_constraint in (
        ("bench/reference_regions/r01_runner_keep_off_hot.rob",
         "bench/reference_regions/r01_runner_keep_off_hot.json",
         "bench/worlds/kitchen_1_3.json", "runner",
         {"kind": "no_go_region", "region": "rl:region:hot_zone"}),
        ("bench/reference_regions/r02_tug_stay_in_lane.rob",
         "bench/reference_regions/r02_tug_stay_in_lane.json",
         "bench/worlds/yard_1_3.json", "tug1",
         {"kind": "in_region", "region": "rl:region:lane_1"}),
    ):
        meta = json.loads((ROOT / ref_meta).read_text(encoding="utf-8"))
        w = write_world(tmp_path, f"{meta['task']}.json",
                        _bench_world_with_bindings(world_rel, meta["task"], meta["bindings"]))
        code, out, err = invoke("export-goal", ref_rob, "--world", str(w), "--from", SENDER, "--core", "0.3")
        assert code == 0, err
        msg = json.loads(out)
        assert expected_constraint in msg["payload"]["goal"]["constraints"]
        accepted_v03(msg)

        code, out, err = invoke("delegate", ref_rob, "--world", str(w),
                                "--from", SENDER, "--to", f"rl:robot:{robot_id}", "--core", "0.3")
        assert code == 0, err
        rec = json.loads(out)
        assert rec["planner_verdict"]["status"] == "succeeded" and rec["planner_verdict"]["reasons"] == []

        # Strip honours -> robot rejects with capability_unsupported (exit 7)
        w_no = write_world(tmp_path, f"{meta['task']}_no.json",
                           _bench_world_with_bindings(world_rel, meta["task"], meta["bindings"],
                                                      patch_honours=(robot_id, [])))
        code, out, err = invoke("delegate", ref_rob, "--world", str(w), "--robot-world", str(w_no),
                                "--from", SENDER, "--to", f"rl:robot:{robot_id}", "--core", "0.3")
        assert code == 7, err
        assert json.loads(out)["planner_verdict"]["reasons"] == [{"code": "capability_unsupported"}]


def test_bench_set7_actions_a01_and_a08(tmp_path):
    # a01_open_then_fetch: object `in_state` + `object_at`
    meta1 = json.loads((ROOT / "bench/reference_actions/a01_open_then_fetch.json").read_text(encoding="utf-8"))
    w1 = write_world(tmp_path, "ward.json", _bench_world_with_bindings(
        "bench/worlds/ward_1_4.json", meta1["task"], meta1["bindings"], add_masses=True,
    ))
    code, out, err = invoke("delegate", "bench/reference_actions/a01_open_then_fetch.rob", "--world", str(w1),
                            "--from", SENDER, "--to", "rl:robot:moxi1", "--core", "0.3")
    assert code == 0, err
    rec1 = json.loads(out)
    assert rec1["planner_verdict"]["status"] == "succeeded" and rec1["planner_verdict"]["reasons"] == []

    # a08_charge_cart: location `in_state`
    meta8 = json.loads((ROOT / "bench/reference_actions/a08_charge_cart.json").read_text(encoding="utf-8"))
    w8 = write_world(tmp_path, "pharm.json", _bench_world_with_bindings(
        "bench/worlds/pharmacy_1_4.json", meta8["task"], meta8["bindings"],
    ))
    code, out, err = invoke("delegate", "bench/reference_actions/a08_charge_cart.rob", "--world", str(w8),
                            "--from", SENDER, "--to", "rl:robot:cart2", "--core", "0.3")
    assert code == 0, err
    rec8 = json.loads(out)
    assert rec8["planner_verdict"]["status"] == "succeeded" and rec8["planner_verdict"]["reasons"] == []
    outcome = next(m["document"] for m in rec8["messages"] if m["document"]["type"] == "outcome")
    assert outcome["payload"]["evidence"][0]["subject"] == "rl:place:charger"
    assert outcome["payload"]["evidence"][0]["property"] == "in_state"
    assert outcome["payload"]["evidence"][0]["value"] == "charging"


def test_bench_set18_people_safety_exports_while_live_reading_stays_refused(tmp_path):
    p03_meta = ROOT / "bench/reference_people/p03_keep_two_metres_from_people.json"
    meta = json.loads(p03_meta.read_text(encoding="utf-8"))
    w = write_world(tmp_path, "people.json", _bench_world_with_bindings(
        "bench/worlds/people_site_2_9.json", meta["task"], meta["bindings"],
    ))
    code, out, err = invoke("delegate", "bench/reference_people/p03_keep_two_metres_from_people.rob",
                            "--world", str(w), "--from", SENDER, "--to", "rl:robot:spot1", "--core", "0.3")
    assert code == 0, err
    rec = json.loads(out)
    assert rec["planner_verdict"]["status"] == "succeeded"
    proposal = rec["messages"][0]["document"]
    assert proposal["payload"]["goal"]["constraints"] == [
        {"kind": "min_person_distance", "limit": {"value": "2", "unit": "m"}},
    ]

    # Live person_distance reading (p01) stays refused with X611 even under --core 0.3
    p01_meta = ROOT / "bench/reference_people/p01_a_person_close_at_stop_c.json"
    meta1 = json.loads(p01_meta.read_text(encoding="utf-8"))
    w1 = write_world(tmp_path, "people1.json", _bench_world_with_bindings(
        "bench/worlds/people_site_2_9.json", meta1["task"], meta1["bindings"],
    ))
    code, out, err = invoke("export-goal", "bench/reference_people/p01_a_person_close_at_stop_c.rob",
                            "--world", str(w1), "--from", SENDER, "--core", "0.3")
    assert code == 6 and not out and "error[X611]" in err


def test_bench_set19_force_safety_exports_while_step_limit_stays_refused(tmp_path):
    p03_meta = ROOT / "bench/reference_force/p03_keep_contact_below_20_newtons.json"
    meta = json.loads(p03_meta.read_text(encoding="utf-8"))
    w = write_world(tmp_path, "force.json", _bench_world_with_bindings(
        "bench/worlds/force_cell_1_11.json", meta["task"], meta["bindings"],
    ))
    code, out, err = invoke("delegate", "bench/reference_force/p03_keep_contact_below_20_newtons.rob",
                            "--world", str(w), "--from", SENDER, "--to", "rl:robot:amr1", "--core", "0.3")
    assert code == 0, err
    rec = json.loads(out)
    assert rec["planner_verdict"]["status"] == "succeeded"
    proposal = rec["messages"][0]["document"]
    assert proposal["payload"]["goal"]["constraints"] == [
        {"kind": "max_contact_force", "limit": {"value": "20", "unit": "N"}},
    ]

    # Step-level `grasp ... with at most` (p01) stays refused with X612 even under --core 0.3
    p01_meta = ROOT / "bench/reference_force/p01_pick_a_part_gently.json"
    meta1 = json.loads(p01_meta.read_text(encoding="utf-8"))
    w1 = write_world(tmp_path, "force1.json", _bench_world_with_bindings(
        "bench/worlds/force_cell_1_11.json", meta1["task"], meta1["bindings"], add_masses=True,
    ))
    code, out, err = invoke("export-goal", "bench/reference_force/p01_pick_a_part_gently.rob",
                            "--world", str(w1), "--from", SENDER, "--core", "0.3")
    assert code == 6 and not out and "error[X612]" in err


def test_delegate_03_branching_in_state_alternatives_and_library_refusals(tmp_path):
    branching = """robolang 1.8;
task open_or_park(robot r, object door, location closet, location home, region safe) {
    plan {
        if region_clear safe {
            goal { in_state door "open"; }
            move r to closet;
            do r open door;
        } else {
            goal { robot_at r home; }
            move r to home;
        }
    }
}
"""
    rob = tmp_path / "b.rob"
    rob.write_text(branching, encoding="utf-8")
    w = write_world(tmp_path, "wb.json", base_world(tasks={
        "open_or_park": {"bindings": {"r": "bot1", "door": "door_1", "closet": "closet", "home": "home",
                                      "safe": "safe_zone"}},
    }))
    code, out, err = invoke("delegate", str(rob), "--world", str(w),
                            "--from", SENDER, "--to", "rl:robot:bot1", "--core", "0.3")
    assert code == 0, err
    rec = json.loads(out)
    assert rec["planner_verdict"]["status"] == "succeeded"
    assert rec["planner_verdict"]["met_alternative"] == 0

    # `_consider` under 0.3 still skips step-level force and live person readings
    step_force = compile_source("""robolang 2.10;
task sf(robot r, object k, location c, location d) {
    goal { object_at k d; }
    plan { move r to c; grasp r k with at most 10 N; move r to d; place r k at d; }
}""", "sf.rob").ir.tasks[0]
    live_person = compile_source("""robolang 2.9;
task lp(robot r, location d, sensor s) {
    goal { robot_at r d; }
    plan { measure r person_distance using s as p; move r to d; }
}""", "lp.rob").ir.tasks[0]
    assert delegate_mod._consider(None, step_force, b"", "w.json", "bot1", (), "0.3") == ("force_unsupported", None)
    assert delegate_mod._consider(None, live_person, b"", "w.json", "bot1", (), "0.3") == ("people_unsupported", None)
