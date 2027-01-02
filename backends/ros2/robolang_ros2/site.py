"""Small, closed site file: mappings from validated task IDs to Gazebo and MoveIt targets."""
from __future__ import annotations

import json
import math
import re
from pathlib import Path

from .executor import BackendFailure, BenchLimits, Site
from .profiles import BENCH_MAX_REACH_M, BENCH_MAX_SPEED_MPS, PROFILES

_KEYS = {"gazebo_model", "robot", "objects", "poses", "grasps", "markers", "regions", "cameras", "obstacles",
         "approach_height"}
# safety case H07: start_tolerance (default 0.01 rad); decision 0047 B7/B10: robot_profile & bench_limits
_OPTIONAL = {"start_tolerance", "robot_profile", "bench_limits"}
START_TOLERANCE_DEFAULT, START_TOLERANCE_MAX = 0.01, 0.05
_BENCH_LIMIT_KEYS = {"max_speed_mps", "workspace"}
_CAMERA_KEYS = {"name", "topic", "frame", "position", "orientation", "horizontal_fov", "width", "height",
                "marker_length"}
_TOPIC = re.compile(r"(/[A-Za-z][A-Za-z0-9_]*)+\Z")
_NAME = re.compile(r"[A-Za-z][A-Za-z0-9_]*\Z")


def read_site(path: str | Path) -> Site:
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_unique_pairs)
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise BackendFailure("S507", f"cannot read site: {exc}") from exc
    if not isinstance(data, dict) or not _KEYS <= set(data) <= _KEYS | _OPTIONAL:
        raise BackendFailure("S507", "site must have exactly " + ", ".join(sorted(_KEYS)) +
                             ", and optionally " + ", ".join(sorted(_OPTIONAL)))
    if not all(isinstance(data[k], str) and _NAME.fullmatch(data[k]) for k in ("gazebo_model", "robot")):
        raise BackendFailure("S507", "site robot and model must be identifiers")
    objects, poses, grasps = data["objects"], data["poses"], data["grasps"]
    if not isinstance(objects, dict) or not isinstance(poses, dict) or not isinstance(grasps, dict):
        raise BackendFailure("S507", "site objects, poses and grasps must be mappings")
    for key, value in objects.items():
        if (not isinstance(key, str) or not _NAME.fullmatch(key) or
                not isinstance(value, str) or not _NAME.fullmatch(value)):
            raise BackendFailure("S507", "object IDs and model names must be identifiers")
    for key, pose in {**poses, **grasps}.items():
        if not isinstance(key, str) or not _NAME.fullmatch(key) or not isinstance(pose, dict):
            raise BackendFailure("S507", "pose entries must map location IDs to poses")
        if set(pose) != {"frame", "position", "orientation"}:
            raise BackendFailure("S507", f"pose {key} needs frame, position and orientation")
        if pose["frame"] != "base_link":
            raise BackendFailure("S507", f"pose {key} must use base_link frame")
        if not _vector(pose["position"], 3) or not _vector(pose["orientation"], 4):
            raise BackendFailure("S507", f"pose {key} has invalid coordinates")
        if abs(sum(x * x for x in pose["orientation"]) - 1) > 0.01:
            raise BackendFailure("S507", f"pose {key} orientation is not a unit quaternion")
    markers, regions, cameras = data["markers"], data["regions"], data["cameras"]
    if (not isinstance(markers, dict) or set(markers) - set(objects) or
            not all(isinstance(v, int) and not isinstance(v, bool) and 0 <= v < 50 for v in markers.values()) or
            len(set(markers.values())) != len(markers)):
        raise BackendFailure("S507", "markers must map site objects to distinct ArUco 4x4_50 IDs")
    if not isinstance(regions, dict):
        raise BackendFailure("S507", "regions must be a mapping")
    for key, region in regions.items():
        if not isinstance(key, str) or not _NAME.fullmatch(key) or not _box(region):
            raise BackendFailure("S507", f"region {key} needs a base_link frame and min below max")
    if not isinstance(cameras, list) or not cameras:
        raise BackendFailure("S507", "cameras must be a nonempty list")
    names = set()
    for camera in cameras:
        if (not isinstance(camera, dict) or set(camera) != _CAMERA_KEYS or
                not isinstance(camera["name"], str) or not _NAME.fullmatch(camera["name"]) or
                camera["name"] in names or not isinstance(camera["topic"], str) or
                not _TOPIC.fullmatch(camera["topic"]) or camera["frame"] != "base_link" or
                not _vector(camera["position"], 3) or not _vector(camera["orientation"], 4) or
                abs(sum(x * x for x in camera["orientation"]) - 1) > 0.01 or
                not _vector([camera["horizontal_fov"], camera["marker_length"]], 2) or
                not 0 < camera["horizontal_fov"] < math.pi or not 0 < camera["marker_length"] < 1 or
                not all(isinstance(camera[k], int) and not isinstance(camera[k], bool) and camera[k] > 0
                        for k in ("width", "height"))):
            raise BackendFailure("S507", "each camera needs a unique name, topic, base_link pose, field of view, "
                                         "image size and marker length")
        names.add(camera["name"])
    obstacles = data["obstacles"]
    if not isinstance(obstacles, list) or not all(_box(o) for o in obstacles):
        raise BackendFailure("S507", "obstacles must be base_link boxes with min below max")
    height = data["approach_height"]
    if not _vector([height], 1) or not 0 <= height < 0.5:
        raise BackendFailure("S507", "approach_height must be from 0 to 0.5 m")
    tolerance = data.get("start_tolerance", START_TOLERANCE_DEFAULT)
    if not _vector([tolerance], 1) or not 0 < tolerance <= START_TOLERANCE_MAX:
        raise BackendFailure("S507", f"start_tolerance must be above 0 and at most {START_TOLERANCE_MAX} rad")
    robot_profile = data.get("robot_profile", "ur5e")
    if not isinstance(robot_profile, str) or robot_profile not in PROFILES:
        raise BackendFailure("S507", f"robot_profile must be one of {', '.join(sorted(PROFILES))}")
    bench_limits = _read_bench_limits(data.get("bench_limits"), robot_profile, poses, grasps, regions, float(height))
    return Site(data["gazebo_model"], data["robot"], objects, poses, grasps, markers, regions, tuple(cameras),
                tuple(obstacles), float(height), float(tolerance), robot_profile, bench_limits)


def _read_bench_limits(raw, robot_profile: str, poses: dict, grasps: dict, regions: dict,
                       approach_height: float) -> BenchLimits | None:
    """Validate decision 0047 B10 bench envelope limits against E3/E5 ceilings and every site pose/region."""
    if raw is None:
        return None
    if not PROFILES[robot_profile].bench_eligible:
        raise BackendFailure("S507", f"bench_limits requires a bench-eligible robot_profile, not {robot_profile!r}")
    if not isinstance(raw, dict) or set(raw) != _BENCH_LIMIT_KEYS:
        raise BackendFailure("S507", "bench_limits must have exactly max_speed_mps and workspace")
    max_speed = raw["max_speed_mps"]
    if not _vector([max_speed], 1) or not 0 < max_speed <= BENCH_MAX_SPEED_MPS:
        raise BackendFailure(
            "S507",
            f"bench_limits.max_speed_mps must be above 0 and at most {BENCH_MAX_SPEED_MPS} m/s (0047 E3)",
        )
    workspace = raw["workspace"]
    if not _box(workspace):
        raise BackendFailure("S507", "bench_limits.workspace must be a valid base_link box with min below max")
    # E5: every corner of the declared bench workspace must stay within the horizontal reach ceiling
    for x in (workspace["min"][0], workspace["max"][0]):
        for y in (workspace["min"][1], workspace["max"][1]):
            if math.hypot(x, y) > BENCH_MAX_REACH_M + 1e-9:
                raise BackendFailure(
                    "S507",
                    f"bench_limits.workspace corner ({x}, {y}) exceeds {BENCH_MAX_REACH_M} m reach ceiling (0047 E5)",
                )
    for name, pose in poses.items():
        if not _point_in_box(pose["position"], workspace):
            raise BackendFailure("S507", f"site pose {name!r} lies outside bench_limits.workspace")
    for name, grasp in grasps.items():
        if not _point_in_box(grasp["position"], workspace):
            raise BackendFailure("S507", f"site grasp {name!r} lies outside bench_limits.workspace")
        if approach_height:
            raised = [grasp["position"][0], grasp["position"][1], grasp["position"][2] + approach_height]
            if not _point_in_box(raised, workspace):
                raise BackendFailure("S507", f"site grasp approach for {name!r} exceeds bench_limits.workspace")
    for name, region in regions.items():
        if not _box_in_box(region, workspace):
            raise BackendFailure("S507", f"site region {name!r} reaches outside bench_limits.workspace")
    return BenchLimits(float(max_speed), workspace)


def _point_in_box(point: list[float], box: dict) -> bool:
    return all(lo - 1e-9 <= x <= hi + 1e-9 for x, lo, hi in zip(point, box["min"], box["max"]))


def _box_in_box(inner: dict, outer: dict) -> bool:
    return (
        all(olo - 1e-9 <= ilo for ilo, olo in zip(inner["min"], outer["min"]))
        and all(ihi <= ohi + 1e-9 for ihi, ohi in zip(inner["max"], outer["max"]))
    )


def _unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise BackendFailure("S507", f"duplicate site key {key!r}")
        result[key] = value
    return result


def _box(value) -> bool:
    return (isinstance(value, dict) and set(value) == {"frame", "min", "max"} and value["frame"] == "base_link" and
            _vector(value["min"], 3) and _vector(value["max"], 3) and
            all(lo < hi for lo, hi in zip(value["min"], value["max"])))


def _vector(value, n: int) -> bool:
    return (isinstance(value, list) and len(value) == n and
            all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in value))
