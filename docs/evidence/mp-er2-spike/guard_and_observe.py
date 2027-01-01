"""Simulation guard, ground-truth sanitizer, and pure-observation verifier for Decision 0062 (K2-K4).

No simulator ground truth (body positions, mdp.check_contained, or obs['success']) is ever
read by verify_cube_in_bowl(). Only camera RGB frames, joint-derived gripper_norm, and
observation timestamps enter the verdict.
"""

from __future__ import annotations

from dataclasses import dataclass
import sys
from typing import Any

import cv2
import numpy as np

FORBIDDEN_HW_MODULES = ("i2rt", "rustypot", "serial", "can")


class GuardError(RuntimeError):
    """Raised when the simulation-only guard (S501) refuses to start."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(f"{code}: {message}")
        self.code = code
        self.message = message


def check_simulation_guard(
    *,
    mode: str,
    robot: str,
    allow_vlm_exec: bool = False,
    loaded_modules: set[str] | None = None,
) -> None:
    """Enforce Decision 0062 M3/M7: simulation-only, no hardware drivers, no VLM exec."""
    if mode != "sim":
        raise GuardError("S501", f"physical or non-sim mode refused: mode={mode!r}")
    if robot not in ("yam", "so101"):
        raise GuardError("S501", f"unsupported tabletop_v0 embodiment: robot={robot!r}")
    if allow_vlm_exec:
        raise GuardError("S501", "VLM Python exec() is forbidden inside RoboLang executor (H41)")
    mods = loaded_modules if loaded_modules is not None else set(sys.modules.keys())
    for hw in FORBIDDEN_HW_MODULES:
        if any(m == hw or m.startswith(f"{hw}.") for m in mods):
            raise GuardError("S501", f"hardware driver module loaded in sim process: {hw}")


def sanitize_agent_obs(payload: dict[str, Any]) -> dict[str, Any]:
    """Strip privileged simulator ground-truth fields before exposing obs.json to any arm."""
    clean = dict(payload)
    clean.pop("success", None)
    clean.pop("oracle", None)
    return clean


@dataclass(frozen=True)
class Verdict:
    status: str  # "SUCCEEDED" or "FAILED"
    code: str | None  # None, "S301" (contradicted), or "S302" (unverified)
    semantic: str  # "VERIFIED", "CONTRADICTED", "UNVERIFIED"
    object_at: str  # "true", "false", "unknown"
    holding: str  # "true", "false", "unknown"
    reason: str
    metrics: dict[str, Any]


def _detect_bowl(hsv: np.ndarray) -> tuple[np.ndarray | None, dict[str, Any]]:
    """Detect dark-red YCB bowl from overview HSV image (no privileged state)."""
    # Dark red bowl: H in [0..12] or [168..179], S >= 100, V in [25..185]
    red_dark = (
        ((hsv[:, :, 0] <= 12) | (hsv[:, :, 0] >= 168))
        & (hsv[:, :, 1] >= 100)
        & (hsv[:, :, 2] >= 25)
        & (hsv[:, :, 2] <= 185)
    ).astype(np.uint8)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    red_dark = cv2.morphologyEx(red_dark, cv2.MORPH_CLOSE, kernel)
    num, labels, stats, centroids = cv2.connectedComponentsWithStats(red_dark)
    best_id = None
    best_area = 0
    for i in range(1, num):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area > best_area:
            best_area = area
            best_id = i
    if best_id is None or best_area < 400:
        return None, {"bowl_area": best_area}

    comp_mask = (labels == best_id).astype(np.uint8)
    contours, _ = cv2.findContours(comp_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, {"bowl_area": best_area}
    hull = cv2.convexHull(np.vstack(contours))
    hull_mask = np.zeros_like(comp_mask)
    cv2.drawContours(hull_mask, [hull], -1, 1, thickness=-1)
    x, y, w, h = cv2.boundingRect(hull)
    return hull_mask, {
        "bowl_area": best_area,
        "bowl_hull_area": int(hull_mask.sum()),
        "bowl_centroid": [round(float(centroids[best_id][0]), 1), round(float(centroids[best_id][1]), 1)],
        "bowl_bbox": [int(x), int(y), int(w), int(h)],
    }


def _detect_green_cube(hsv: np.ndarray) -> tuple[np.ndarray | None, dict[str, Any]]:
    """Detect the target green cube from HSV image (no privileged state)."""
    green = (
        (hsv[:, :, 0] >= 42)
        & (hsv[:, :, 0] <= 88)
        & (hsv[:, :, 1] >= 100)
        & (hsv[:, :, 2] >= 65)
    ).astype(np.uint8)
    num, labels, stats, centroids = cv2.connectedComponentsWithStats(green)
    best_id = None
    best_area = 0
    for i in range(1, num):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area > best_area:
            best_area = area
            best_id = i
    if best_id is None or best_area < 35:
        return None, {"green_area": best_area}
    comp_mask = (labels == best_id).astype(np.uint8)
    x, y, w, h = cv2.boundingRect(comp_mask)
    return comp_mask, {
        "green_area": best_area,
        "green_centroid": [round(float(centroids[best_id][0]), 1), round(float(centroids[best_id][1]), 1)],
        "green_bbox": [int(x), int(y), int(w), int(h)],
    }


def _combine_robolang_goal(object_at: str, holding: str) -> tuple[str, str | None, str]:
    """Three-valued RoboLang goal semantics for `object_at green_cube bowl; not holding arm green_cube;`."""
    not_holding = {"true": "false", "false": "true", "unknown": "unknown"}[holding]
    atoms = (object_at, not_holding)
    if all(a == "true" for a in atoms):
        return "SUCCEEDED", None, "VERIFIED"
    if any(a == "false" for a in atoms):
        return "FAILED", "S301", "CONTRADICTED"
    return "FAILED", "S302", "UNVERIFIED"


def verify_cube_in_bowl(
    *,
    overview_rgb: np.ndarray | None,
    wrist_rgb: np.ndarray | None,
    gripper_norm: float | None,
    t_obs: float,
    t_action_end: float,
    t_now: float | None = None,
    max_age: float = 2.0,
    released_norm: float = 0.6,
) -> Verdict:
    """Decide RoboLang goal strictly from non-privileged camera frames, gripper state, and timestamps."""
    now = t_action_end if t_now is None else t_now
    metrics: dict[str, Any] = {
        "t_obs": round(float(t_obs), 3),
        "t_action_end": round(float(t_action_end), 3),
        "age_s": round(float(now - t_obs), 3),
        "max_age_s": float(max_age),
        "gripper_norm": None if gripper_norm is None else round(float(gripper_norm), 3),
    }

    # 1. Freshness gate (@verify max_age & observation must post-date final action)
    if t_obs < t_action_end - 1e-6 or (now - t_obs) > max_age:
        return Verdict(
            status="FAILED",
            code="S302",
            semantic="UNVERIFIED",
            object_at="unknown",
            holding="unknown",
            reason="observation is stale or predates final action",
            metrics=metrics,
        )

    # 2. Overview camera availability / occlusion check
    if overview_rgb is None or overview_rgb.size == 0:
        return Verdict(
            status="FAILED",
            code="S302",
            semantic="UNVERIFIED",
            object_at="unknown",
            holding="unknown",
            reason="overview camera frame unavailable",
            metrics=metrics,
        )

    mean_luma = float(overview_rgb.mean())
    std_luma = float(overview_rgb.std())
    metrics["overview_mean_luma"] = round(mean_luma, 2)
    metrics["overview_std_luma"] = round(std_luma, 2)
    if mean_luma < 12.0 or std_luma < 8.0:
        return Verdict(
            status="FAILED",
            code="S302",
            semantic="UNVERIFIED",
            object_at="unknown",
            holding="unknown",
            reason="overview camera occluded or dark",
            metrics=metrics,
        )

    hsv_ov = cv2.cvtColor(overview_rgb, cv2.COLOR_RGB2HSV)
    bowl_hull, bowl_info = _detect_bowl(hsv_ov)
    cube_mask, cube_info = _detect_green_cube(hsv_ov)
    metrics.update(bowl_info)
    metrics.update(cube_info)

    # 3. `holding arm green_cube` from gripper encoder + wrist camera
    if gripper_norm is None:
        holding = "unknown"
    elif gripper_norm >= released_norm:
        holding = "false"
    else:
        # Gripper is closed (< 0.6): confirm whether green cube is held in wrist view
        if wrist_rgb is not None and wrist_rgb.size > 0 and float(wrist_rgb.std()) >= 8.0:
            hsv_w = cv2.cvtColor(wrist_rgb, cv2.COLOR_RGB2HSV)
            w_green = (
                (hsv_w[:, :, 0] >= 42)
                & (hsv_w[:, :, 0] <= 88)
                & (hsv_w[:, :, 1] >= 100)
                & (hsv_w[:, :, 2] >= 65)
            )
            w_green_area = int(w_green.sum())
            metrics["wrist_green_area"] = w_green_area
            holding = "true" if w_green_area >= 120 else "unknown"
        else:
            holding = "unknown"

    # 4. `object_at green_cube bowl` from overview camera bowl hull + green cube mask
    if bowl_hull is None:
        object_at = "unknown"
        reason = "bowl not reliably visible in overview camera"
    elif cube_mask is None:
        object_at = "unknown"
        reason = "target green cube not visible in overview camera (possible occlusion)"
    else:
        cube_px = int(cube_mask.sum())
        inside_px = int((cube_mask & bowl_hull).sum())
        inside_ratio = inside_px / max(1, cube_px)
        metrics["inside_ratio"] = round(float(inside_ratio), 3)

        # Also reject if cube centroid sits clearly above bowl top rim (held in air over bowl)
        _, by, _, bh = bowl_info["bowl_bbox"]
        cy = cube_info["green_centroid"][1]
        above_rim = cy < (by - 4.0)
        metrics["above_bowl_rim"] = bool(above_rim)

        if holding == "true" or above_rim:
            object_at = "false"
            reason = "green cube is still held or above bowl rim"
        elif inside_ratio >= 0.55:
            object_at = "true"
            reason = "green cube visibly rests inside bowl and gripper is open"
        elif inside_ratio <= 0.15:
            object_at = "false"
            reason = "green cube visibly outside bowl"
        else:
            object_at = "unknown"
            reason = "green cube position on bowl rim is ambiguous"

    status, code, semantic = _combine_robolang_goal(object_at, holding)
    if holding == "true" and code == "S301":
        reason = "green cube is still held by closed gripper"
    return Verdict(
        status=status,
        code=code,
        semantic=semantic,
        object_at=object_at,
        holding=holding,
        reason=reason,
        metrics=metrics,
    )
