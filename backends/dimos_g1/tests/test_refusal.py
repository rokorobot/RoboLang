"""Offline tests for pre-motion Task IR refusal checks (decision 0061 Y3, Y4)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from robolang_dimos import (
    S507_SITE_OR_BINDING,
    S508_UNSUPPORTED_STEP,
    S509_UNSUPPORTED_MEASURE,
    S522_UNSUPPORTED_FORECAST,
    S523_UNSUPPORTED_TAUGHT_VERSION,
)
from robolang_dimos.refusal import RefusalError, check_task

REPO_ROOT = Path(__file__).resolve().parents[3]
REF_DIR = REPO_ROOT / "bench" / "reference"


def _load_ref(name: str):
    rob = (REF_DIR / f"{name}.rob").read_text()
    meta = json.loads((REF_DIR / f"{name}.json").read_text())
    return rob, meta["task"], meta["bindings"]


def test_accepts_unmodified_walking_reference_tasks():
    rob, task, bindings = _load_ref("e_park_amr")
    checked = check_task(rob, filename="e_park_amr.rob", task_name=task, bindings=bindings, known_locations={"home"})
    assert checked.task["name"] == "park"
    assert [s["kind"] for s in checked.task["steps"]] == ["move"]

    rob2, task2, bindings2 = _load_ref("e_pause_home")
    checked2 = check_task(
        rob2,
        filename="e_pause_home.rob",
        task_name=task2,
        bindings=bindings2,
        known_locations={"table", "home"},
    )
    assert [s["kind"] for s in checked2.task["steps"]] == ["move", "wait_for", "move"]


@pytest.mark.parametrize("ref_name", ["e_pick_place", "w_ready_mobile", "e_wait_zone"])
def test_refuses_grasping_and_wait_until_reference_tasks(ref_name):
    rob, task, bindings = _load_ref(ref_name)
    with pytest.raises(RefusalError) as exc:
        check_task(rob, filename=f"{ref_name}.rob", task_name=task, bindings=bindings)
    assert exc.value.code == S508_UNSUPPORTED_STEP


def test_refuses_measure_forecast_and_taught_version():
    measure_rob = """
    robolang 1.6;
    task check_temp(robot r, object tray, sensor probe, location pass) {
        goal { robot_at r pass; }
        plan {
            measure r temperature of tray using probe as t;
            if t > 50 degC { move r to pass; } else { move r to pass; }
        }
    }
    """
    with pytest.raises(RefusalError) as exc:
        check_task(measure_rob, bindings={"r": "g1", "tray": "t1", "probe": "ir1", "pass": "home"})
    assert exc.value.code == S509_UNSUPPORTED_MEASURE

    forecast_rob = """
    robolang 2.12;
    task check_charge(robot r, location home) {
        goal { robot_at r home; }
        plan {
            measure r charge_needed to home as need;
            measure r charge as now;
            if now >= need { move r to home; } else { fail "low"; }
        }
    }
    """
    with pytest.raises(RefusalError) as exc2:
        check_task(forecast_rob, bindings={"r": "g1", "home": "home"})
    assert exc2.value.code == S522_UNSUPPORTED_FORECAST

    taught_rob = """
    robolang 2.13;
    task press_new(robot r, object p, location home) {
        goal { robot_at r home; }
        plan {
            do r press p version 2;
            move r to home;
        }
    }
    """
    with pytest.raises(RefusalError) as exc3:
        check_task(taught_rob, bindings={"r": "g1", "p": "part1", "home": "home"})
    assert exc3.value.code == S523_UNSUPPORTED_TAUGHT_VERSION


def test_refuses_missing_or_unknown_location_binding():
    rob, task, _ = _load_ref("e_park_amr")
    with pytest.raises(RefusalError) as exc:
        check_task(rob, task_name=task, bindings={"r": "amr1"}, known_locations={"home"})
    assert exc.value.code == S507_SITE_OR_BINDING

    with pytest.raises(RefusalError) as exc2:
        check_task(rob, task_name=task, bindings={"r": "amr1", "home": "bay9"}, known_locations={"home"})
    assert exc2.value.code == S507_SITE_OR_BINDING
