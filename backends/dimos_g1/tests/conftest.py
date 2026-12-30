"""Ensure repo `src` and `backends/dimos_g1` are importable without requiring dimOS installed."""

from __future__ import annotations

from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[3]
for path in (REPO_ROOT / "src", REPO_ROOT / "backends" / "dimos_g1"):
    text = str(path)
    if text not in sys.path:
        sys.path.insert(0, text)
