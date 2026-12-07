"""The command line's refusals that need no stand-in (usage errors: exit 2)."""
from pathlib import Path

from conftest import G1_SITES

from robolang_isaac import cli

REFERENCE = Path(__file__).resolve().parents[3] / "bench" / "reference"
SITE = str(G1_SITES / "pick_place.json")


def run(tmp_path, *args):
    return cli.main([str(REFERENCE / "e_pick_place.rob"), "--site", SITE, "--out", str(tmp_path / "r.json"), *args])


def test_unknown_task_and_bad_binding_are_usage_errors(tmp_path, capsys):
    assert run(tmp_path, "--task", "nope") == cli.EXIT_USAGE
    assert "S507" in capsys.readouterr().err
    assert run(tmp_path, "--task", "pick_place", "--bind", "r") == cli.EXIT_USAGE
    assert run(tmp_path, "--task", "pick_place", "--bind", "r=a", "--bind", "r=b") == cli.EXIT_USAGE
    assert not (tmp_path / "r.json").exists()


def test_a_bad_deadline_is_a_usage_error(tmp_path):
    assert run(tmp_path, "--task", "pick_place", "--deadline-s", "0") == cli.EXIT_USAGE
