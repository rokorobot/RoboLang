"""Every program in examples/ validates and runs to SUCCEEDED against examples/world.json."""

from __future__ import annotations
import io
import json
from pathlib import Path

import pytest

from robolang.cli import main

REPO_ROOT = Path(__file__).resolve().parent.parent
EXAMPLES = sorted((REPO_ROOT / "examples").glob("*.rob")) + sorted((REPO_ROOT / "examples" / "plans").glob("*.rob"))
WORLD = REPO_ROOT / "examples" / "world.json"


def test_examples_exist():
    assert {p.name for p in EXAMPLES} >= {
        "pick_and_place.rob", "inspect_object.rob", "handover.rob", "relocate_box.rob", "park_robot.rob"}


@pytest.mark.parametrize("path", EXAMPLES, ids=lambda p: p.name)
def test_example_simulates_to_succeeded(path):
    out, err = io.StringIO(), io.StringIO()
    status = main(["simulate", str(path), "--world", str(WORLD)], out=out, err=err)
    assert status == 0, err.getvalue()
    record = json.loads(out.getvalue())
    assert record["state"] == "SUCCEEDED"
    assert all(step["status"] == "succeeded" for step in record["steps"])


def test_core_v03_example_delegates_and_refuses_pre_motion():
    base = REPO_ROOT / "examples" / "core_v03"
    rob = str(base / "compliant_place.rob")
    world_ok = str(base / "world.json")
    world_no = str(base / "world_no_force.json")

    out, err = io.StringIO(), io.StringIO()
    status = main(["delegate", rob, "--world", world_ok, "--from", "rl:agent:planner-1",
                   "--to", "rl:robot:yam", "--core", "0.3"], out=out, err=err)
    assert status == 0, err.getvalue()
    assert json.loads(out.getvalue())["planner_verdict"]["status"] == "succeeded"

    out, err = io.StringIO(), io.StringIO()
    status = main(["delegate", rob, "--world", world_ok, "--robot-world", world_no,
                   "--from", "rl:agent:planner-1", "--to", "rl:robot:yam", "--core", "0.3"], out=out, err=err)
    assert status == 7, err.getvalue()
    record = json.loads(out.getvalue())
    assert record["robot_run"] is None
    assert record["planner_verdict"]["reasons"] == [{"code": "capability_unsupported"}]
