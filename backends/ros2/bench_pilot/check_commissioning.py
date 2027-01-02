"""Commissioning checker for Decision 0047 step 3 (safety case H03 / G5).

Validates an OpenManipulator-X bench site file (E3 speed, E5 workspace, disjoint regions,
camera ArUco pixel resolution) and checks that the section 7 acceptance tasks compile and
pass pre-motion B10 checks against the site without touching any hardware.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
ROS2_ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))
if str(ROS2_ROOT) not in sys.path:
    sys.path.insert(0, str(ROS2_ROOT))

from robolang import ir  # noqa: E402
from robolang_ros2 import observe  # noqa: E402
from robolang_ros2.executor import BackendFailure, _check_bench_speed  # noqa: E402
from robolang_ros2.site import read_site  # noqa: E402

MIN_MARKER_PX = 18.0  # minimum ArUco width in pixels at workspace center for reliable solvePnP


def check_commissioning(site_path: Path, tasks: list[tuple[Path, str, dict[str, str]]] | None = None) -> dict:
    """Run all offline commissioning checks (G5) and return a JSON-serializable report."""
    raw = site_path.read_bytes()
    site_sha256 = hashlib.sha256(raw).hexdigest()
    site = read_site(site_path)
    errors: list[str] = []

    if not site.profile.bench_eligible:
        errors.append(f"robot_profile {site.robot_profile!r} is not bench-eligible (expected open_manipulator_x)")
    if site.bench_limits is None:
        errors.append("bench_limits is required for bench commissioning (0047 B10)")

    # Regions must be pairwise disjoint so one marker never matches two locations.
    reg_items = sorted(site.regions.items())
    for i, (name_a, a) in enumerate(reg_items):
        for name_b, b in reg_items[i + 1:]:
            separated = any(a["max"][k] < b["min"][k] or b["max"][k] < a["min"][k] for k in range(3))
            if not separated:
                errors.append(f"regions {name_a!r} and {name_b!r} overlap")

    # Camera ArUco resolution check against workspace center.
    camera_checks = []
    ws = site.bench_limits.workspace if site.bench_limits else None
    ws_center = (
        tuple((lo + hi) / 2.0 for lo, hi in zip(ws["min"], ws["max"]))
        if ws
        else (0.2, 0.0, 0.1)
    )
    for cam in site.cameras:
        focal, _, _ = observe.intrinsics(cam)
        dist = max(0.05, math.dist(cam["position"], ws_center))
        marker_px = focal * cam["marker_length"] / dist
        ok = marker_px >= MIN_MARKER_PX
        if not ok:
            errors.append(
                f"camera {cam['name']!r} sees marker at {marker_px:.1f} px (< {MIN_MARKER_PX:.0f} px minimum)"
            )
        camera_checks.append(
            {"name": cam["name"], "distance_m": round(dist, 3), "marker_px": round(marker_px, 1), "ok": ok}
        )

    # Verify supplied section 7 tasks compile and pass B10 speed/binding checks.
    task_checks = []
    for rob_path, task_name, bindings in tasks or []:
        compiled = ir.compile_source(rob_path.read_text(encoding="utf-8"), str(rob_path)).ir
        task = compiled.task(task_name)
        if task is None:
            errors.append(f"{rob_path.name}: task {task_name!r} not found")
            continue
        scale = 1.0
        if task.safety and site.bench_limits is not None:
            try:
                scale = _check_bench_speed(task.safety, site.bench_limits)
            except BackendFailure as exc:
                errors.append(f"{rob_path.name}: {exc.code} {exc.message}")
        for param in task.parameters:
            val = bindings.get(param.name)
            if not val:
                errors.append(f"{rob_path.name}: missing binding for {param.name!r}")
            elif param.type == "robot" and val != site.robot:
                errors.append(f"{rob_path.name}: robot binding {val!r} != site robot {site.robot!r}")
            elif param.type == "location" and val not in site.poses:
                errors.append(f"{rob_path.name}: location {val!r} missing from site poses")
            elif param.type == "object" and val not in site.object_models:
                errors.append(f"{rob_path.name}: object {val!r} missing from site objects")
        task_checks.append({"file": rob_path.name, "task": task_name, "velocity_scale": round(scale, 4)})

    return {
        "ok": not errors,
        "site": str(site_path),
        "site_sha256": site_sha256,
        "robot_profile": site.robot_profile,
        "max_speed_mps": None if site.bench_limits is None else site.bench_limits.max_speed_mps,
        "start_tolerance_rad": site.start_tolerance,
        "cameras": camera_checks,
        "tasks": task_checks,
        "errors": errors,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Offline commissioning checker for Decision 0047 bench sites (G5)")
    ap.add_argument("site", type=Path, help="Path to bench site JSON")
    args = ap.parse_args()
    pilot_dir = Path(__file__).resolve().parent
    default_tasks = [
        (pilot_dir / "move_to_pick.rob", "bench_move", {"r": "omx1", "dst": "pick_pad"}),
        (
            pilot_dir / "pick_place_foam_block.rob",
            "bench_pick_place",
            {"r": "omx1", "blk": "foam_block", "src": "pick_pad", "dst": "place_pad"},
        ),
    ]
    report = check_commissioning(args.site, default_tasks)
    print(json.dumps(report, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
