"""RL-DATA-01 pilot (research/egoverse): EgoVerse annotation spans -> candidate RoboLang, offline."""
import json

import pytest

from research.egoverse.extract import extract
from research.egoverse.run_pilot import FIXTURE, OUT, build, evaluate
from robolang.ir import compile_source
from robolang.sim import load_world
from robolang.sim import run as simulate

FIX = json.loads(FIXTURE.read_text())


def _episode(*texts, task="t", desc="t"):
    spans, t = [], 0
    for text in texts:
        spans.append({"text": text, "start_idx": t, "end_idx": t + 10})
        t += 10
    return {"episode_hash": "00000000-test", "license": "apache-2.0", "task": task, "task_description": desc,
            "source": {}, "annotations": spans, "num_frames": t}


def _simulate(source, world):
    task = compile_source(source).ir.tasks[0]
    return simulate(task, load_world(json.dumps(world).encode(), "world.json", task))


@pytest.fixture(scope="module")
def built():
    return build()


def test_fixture_is_apache_and_annotated():
    assert len(FIX["episodes"]) == 60
    assert {e["license"] for e in FIX["episodes"]} == {"apache-2.0"}
    assert all(e["annotations"] for e in FIX["episodes"])


def test_every_candidate_compiles_and_reaches_its_goal(built):
    _, summary = built
    assert summary["episodes"] == summary["compiled"] == summary["verified"] == 60


def test_committed_outputs_are_current(built):
    files, _ = built
    for path, text in files.items():
        assert (OUT / path).read_text() == text, f"stale: run python -m research.egoverse.run_pilot ({path})"
    assert {str(p.relative_to(OUT)) for p in OUT.rglob("*.rob")} == {p for p in files if p.endswith(".rob")}


@pytest.mark.parametrize("episode", FIX["episodes"], ids=lambda e: e["episode_hash"][:8])
def test_every_span_and_statement_is_accounted_for(episode):
    cand = extract(episode)
    allowed = {"observed", "inferred", "specified", "excluded", "unsupported"}
    assert {e.classification for e in cand.evidence} <= allowed
    # No span is dropped silently: each one yields a statement, or an excluded/unsupported record.
    assert {e.span for e in cand.evidence if e.span is not None} == set(range(len(episode["annotations"])))
    # Every plan line carries its evidence tag.
    plan = cand.source.split("plan {")[1]
    stmts = [ln for ln in plan.splitlines() if ln.strip().endswith("]")]
    assert len(stmts) == sum(e.kind == "stmt" for e in cand.evidence)


def test_negative_controls_fail_in_simulation():
    """The check is not vacuous: a dropped grasp or a wrong goal makes a verified candidate fail."""
    ep = next(e for e in FIX["episodes"] if e["task"].startswith("Sort LEGOs"))
    cand = extract(ep)
    assert _simulate(cand.source, cand.world).state == "SUCCEEDED"
    lines = cand.source.splitlines()
    first_grasp = next(i for i, ln in enumerate(lines) if ln.strip().startswith("grasp "))
    dropped = "\n".join(lines[:first_grasp] + lines[first_grasp + 1:])
    assert _simulate(dropped, cand.world).state == "FAILED"
    goal = next(ln for ln in lines if ln.strip().startswith("object_at") and "[observed]" in ln and "in_" in ln)
    wrong = cand.source.replace(goal, goal.replace(goal.split()[2].rstrip(";"), "start"), 1)
    wrong_world = json.loads(json.dumps(cand.world))
    for task in wrong_world["tasks"].values():
        task["bindings"]["start"] = "start"
    wrong = wrong.replace("(robot r,", "(robot r, location start,", 1)
    assert _simulate(wrong, wrong_world).state == "FAILED"


def test_rules():
    cand = extract(_episode("Pick up the lego from the center of the table.", "Place the lego in the container.",
                            "Pick up the lego from the center of the table.", "Place the lego in the container.",
                            "Mistake", "Pass the lego.", "Wave at the camera.",
                            task="Sort LEGOs", desc="Sort LEGOs into containers by color"))
    by_class = {}
    for e in cand.evidence:
        by_class.setdefault(e.classification, []).append(e.text)
    assert cand.objects == ["lego", "lego_2"]  # a second pick-up after a deposit is a new instance
    assert "place r lego_2 at in_container;" in by_class["observed"]
    assert by_class["excluded"] == ["Mistake"]
    assert by_class["unsupported"] == ["Pass the lego.", "Wave at the camera."]
    assert any("by color" in f for f in cand.flags)
    r, _ = evaluate(_episode("Pick up the lego from the center of the table.", "Place the lego in the container."))
    assert r["verified"]


def test_part_action_acts_on_its_owner():
    cand = extract(_episode("Pick up the pen from the center of the board.", "Close the pen cap on the pen.",
                            "Place the pen in the storage box."))
    assert "do r close_pen_cap pen;" in cand.source
    assert 'in_state pen "pen_cap_closed";' in cand.source
    actions = cand.world["robots"]["yam1"]["actions"]
    assert actions == {"close_pen_cap": {"target": "object", "result": "pen_cap_closed"}}
    assert _simulate(cand.source, cand.world).state == "SUCCEEDED"


def test_insert_is_an_inferred_placement():
    cand = extract(_episode("Pick up the credit card from the storage box.",
                            "Insert the credit card into the card holder."))
    place = next(e for e in cand.evidence if e.text.startswith("place "))
    assert (place.text, place.classification) == ("place r credit_card at in_card_holder;", "inferred")
