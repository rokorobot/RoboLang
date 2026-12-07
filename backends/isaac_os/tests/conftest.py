"""Make `robolang_isaac` importable from a checkout, and skip what needs the G1 assets (fetch_assets.sh)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
G1_SITES = Path(__file__).resolve().parents[2] / "unitree_g1" / "robolang_g1" / "sites"
SITE = G1_SITES / "phase1.json"


def _assets_missing() -> bool:
    from robolang_g1 import assets

    try:
        assets.asset(*assets.POLICY_DIR)
        assets.asset(*assets.HAND_MODEL)
    except FileNotFoundError:
        return True
    return False


needs_assets = pytest.mark.skipif(_assets_missing(), reason="run backends/unitree_g1/scripts/fetch_assets.sh first")
