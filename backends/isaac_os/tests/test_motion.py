"""The WBC's motion model (scripts/exp_wbc_response.py) replaces the G1 policy's gains and burst tables."""
import json

from robolang_g1 import ops as g1_ops
from robolang_g1.response import RESPONSE, expected, plan_correction
from robolang_isaac.ops import load_motion_model


def test_no_model_file_is_none(tmp_path):
    assert load_motion_model(tmp_path / "missing.json") is None


def test_a_model_file_gives_gains_and_one_table_for_both_hands(tmp_path):
    key = [[0.4, 0.0, 0.0, 0.4]]
    path = tmp_path / "wbc_motion.json"
    path.write_text(json.dumps({"walk_gains": [1.1, 1.0, 0.9], "response": [[key, [0.2, 0.0, 0.01]]]}))
    model = load_motion_model(path)
    assert model["walk_gains"] == (1.1, 1.0, 0.9)
    empty, carry = model["tables"]
    assert empty is carry and empty[((0.4, 0.0, 0.0, 0.4),)] == (0.2, 0.0, 0.01) and empty[()] == (0.0, 0.0, 0.0)
    assert expected(((0.4, 0.0, 0.0, 0.4),), tables=model["tables"]) == (0.2, 0.0, 0.01)
    correction, _ = plan_correction((0.2, 0.0, 0.0), 0.03, 0.05, 0.0, tables=model["tables"])
    assert correction == ((0.4, 0.0, 0.0, 0.4),)


def test_the_g1_defaults_are_unchanged():
    assert g1_ops.G1Operations.walk_gains == (g1_ops.WALK_GAIN, g1_ops.BACK_GAIN, g1_ops.SIDE_GAIN)
    assert g1_ops.G1Operations.response_tables is None
    assert expected(((0.4, 0.0, 0.0, 0.4),)) == RESPONSE[((0.4, 0.0, 0.0, 0.4),)]
