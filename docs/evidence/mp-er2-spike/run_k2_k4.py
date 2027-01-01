"""Run Decision 0062 K2, K3, and K4 local verification checks (zero API spend).

Usage:
  MUJOCO_GL=egl WARP_CACHE_PATH=/tmp/wp_cache /tmp/mp_venv/bin/python \
      docs/evidence/mp-er2-spike/run_k2_k4.py [--mode dryrun|full]
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import time
from typing import Any

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw
import rerun as rr
import torch

from robolang.ir import compile_source

from mujoco_playground.tasks.agentic.tabletop_v0 import agent as agent_lib
from mujoco_playground.tasks.agentic.tabletop_v0 import embodiment as emb_lib
from mujoco_playground.tasks.agentic.tabletop_v0 import env as agentic_env
from mujoco_playground.tasks.agentic.tabletop_v0 import mdp as mdp_lib
from mujoco_playground.tasks.agentic.tabletop_v0 import task as task_lib

import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from guard_and_observe import (  # noqa: E402
    GuardError,
    check_simulation_guard,
    sanitize_agent_obs,
    verify_cube_in_bowl,
)


CLIPS_DIR = Path("/tmp/mp_k5_clips")
SCENARIOS = (
    "clean_in_bowl",
    "beside_bowl",
    "held_above_bowl",
    "wrong_cube",
    "occluded_finish",
    "stale_observation",
)


def _to_u8(arr: Any) -> np.ndarray:
    a = np.asarray(arr)
    if a.ndim == 4:
        a = a[0]
    if a.dtype != np.uint8:
        if a.max() <= 1.5:
            a = (np.clip(a, 0.0, 1.0) * 255.0).round().astype(np.uint8)
        else:
            a = np.clip(a, 0, 255).astype(np.uint8)
    return a


def _read_body_poses(env: Any, names: tuple[str, ...]) -> dict[str, np.ndarray]:
    """Oracle-only helper to inspect simulator ground-truth poses (never passed to verifier)."""
    sim = env.device_layer.sim
    out: dict[str, np.ndarray] = {}
    for name in names:
        bid = sim.mj_model.body(f"{name}/{name}").id
        pos = np.asarray(sim.data.xpos[0, bid].cpu(), dtype=float)
        # xmat -> yaw
        mat = np.asarray(sim.data.xmat[0, bid].cpu(), dtype=float).reshape(3, 3)
        yaw = float(np.arctan2(mat[1, 0], mat[0, 0]))
        out[name] = np.array([pos[0], pos[1], pos[2], yaw], dtype=float)
    return out


def _oracle_green_contained(env: Any, cube_name: str = "cube") -> bool:
    """Blind oracle: mdp.check_contained on the target green cube + bowl."""
    sim = env.device_layer.sim
    features = env.device_layer.get_features() if hasattr(env.device_layer, "get_features") else None
    # Read directly from sim features via mdp.check_contained
    cube_bid = sim.mj_model.body(f"{cube_name}/{cube_name}").id
    bowl_bid = sim.mj_model.body("bowl/bowl").id
    ee_sid = sim.mj_model.site("robot/grasp_site").id
    emb = emb_lib.get("yam")
    qpos_ids = [int(sim.mj_model.joint(f"robot/{j}").qposadr[0]) for j in emb.mj_joints]
    qpos_t = sim.data.qpos[:, qpos_ids]
    feat = {
        f"{cube_name}/xpos": sim.data.xpos[:, cube_bid],
        "bowl/xpos": sim.data.xpos[:, bowl_bid],
        mdp_lib.QPOS_KEY: qpos_t,
        mdp_lib.EE_XPOS_KEY: sim.data.site_xpos[:, ee_sid],
    }
    ok = mdp_lib.check_contained(
        feat,
        object_keys=[f"{cube_name}/xpos"],
        anchor_key="bowl/xpos",
        xy_radius=0.045,
        z_min=-0.03,
        z_max=0.07,
        gripper_range=(0.0, 1.0),
        released_norm=0.6,
    )
    del features
    return bool(ok.reshape(-1)[0].item())


def _build_scenario_plan(scenario: str, env: Any) -> tuple[list[dict[str, Any]], str]:
    """Build deterministic bounded primitive plan (no VLM exec) for each scenario."""
    if scenario == "wrong_cube":
        poses = _read_body_poses(env, ("red", "green", "blue", "bowl"))
        red_obj = task_lib._cube("red", task_lib.RED)
        cx, cy = float(poses["bowl"][0]), float(poses["bowl"][1])
        plan = [
            task_lib._grasp(poses["red"], red_obj, poses),
            task_lib._place(cx, cy, 0.08),
            {"op": "home"},
        ]
        return plan, "green"

    poses = _read_body_poses(env, ("cube", "bowl"))
    cube_obj = task_lib._cube("cube", task_lib.GREEN)
    cx, cy = float(poses["bowl"][0]), float(poses["bowl"][1])

    if scenario == "clean_in_bowl":
        plan = [
            task_lib._grasp(poses["cube"], cube_obj, poses),
            task_lib._place(cx, cy, 0.08),
            {"op": "home"},
        ]
    elif scenario in ("beside_bowl", "occluded_finish", "stale_observation"):
        # Place clearly beside the bowl on the table (~11 cm offset inside reachable Y)
        dy = -0.115 if cy >= 0.0 else 0.115
        bx = float(np.clip(cx, 0.24, 0.38))
        by = float(np.clip(cy + dy, -0.18, 0.18))
        plan = [
            task_lib._grasp(poses["cube"], cube_obj, poses),
            task_lib._place(bx, by, 0.04),
            {"op": "home"},
        ]
    elif scenario == "held_above_bowl":
        # Grasp green cube and hold closed directly above bowl — never release!
        plan = [
            task_lib._grasp(poses["cube"], cube_obj, poses),
            {"op": "goto", "x": cx, "y": cy, "z": 0.13},
        ]
    else:
        raise ValueError(f"Unknown scenario: {scenario}")
    return plan, "cube"


class _StaticPlanBackend:
    """Single-turn bounded primitive backend (zero VLM exec, zero ground-truth feedback)."""

    def __init__(self, plan: list[dict[str, Any]]) -> None:
        self._plan = plan
        self.turn = 0
        self.exhausted = False

    def on_reset(self, obs: Any) -> None:
        del obs

    def on_step(self, obs: Any) -> None:
        del obs

    def on_plan_done(self, obs: Any, status: str, success: bool) -> None:
        del obs, status, success

    def plan(self, obs: Any) -> list[dict[str, Any]] | None:
        del obs
        if self.turn == 0:
            self.turn = 1
            self.exhausted = True
            return self._plan
        return None


def _run_one_episode(args: tuple[str, int, bool]) -> dict[str, Any]:
    scenario, seed, save_clip = args
    check_simulation_guard(mode="sim", robot="yam", allow_vlm_exec=False)

    task_name = "cubes_in_bowl" if scenario == "wrong_cube" else "cube_in_bowl"
    t0 = time.perf_counter()
    env = agentic_env.create_sim_env(task=task_name, robot="yam", impl="cpp")
    emb = emb_lib.get("yam")

    torch.manual_seed(seed)
    np.random.seed(seed)
    ts = env.reset()

    plan, target_cube = _build_scenario_plan(scenario, env)
    backend = _StaticPlanBackend(plan)
    policy = agent_lib.AgentPolicy(backend, emb)
    policy.reset(ts.observation)

    # Set up overview renderer (matching VideoRecorder's camera)
    import mujoco

    sim = env.device_layer.sim
    mj_model = sim.mj_model
    mj_data = mujoco.MjData(mj_model)
    renderer = mujoco.Renderer(mj_model, height=360, width=480)
    cam = mujoco.MjvCamera()
    lookat, distance, azimuth, elevation = emb.overview_camera
    cam.lookat[:] = lookat
    cam.distance = distance
    cam.azimuth = azimuth
    cam.elevation = elevation

    def render_overview() -> np.ndarray:
        mj_data.qpos[:] = np.asarray(sim.data.qpos[0].cpu())
        mj_data.qvel[:] = np.asarray(sim.data.qvel[0].cpu())
        mujoco.mj_forward(mj_model, mj_data)
        renderer.update_scene(mj_data, camera=cam)
        return renderer.render().copy()

    frames_for_video: list[np.ndarray] = []
    rr_frames: list[tuple[float, np.ndarray, np.ndarray, float]] = []

    def snap(step_idx: int, obs: Any) -> tuple[np.ndarray, np.ndarray, float]:
        ov = render_overview()
        wr = _to_u8(obs["wrist_rgb"])
        g_norm = float(np.asarray(obs["gripper_state"]).reshape(-1)[0])
        if save_clip:
            # Side-by-side overview (480x360) + wrist (320x240), padded to 800x368 (divisible by 16)
            frame = np.zeros((368, 800, 3), dtype=np.uint8)
            frame[4:364, 0:480, :] = ov
            frame[64:304, 480:800, :] = wr
            frames_for_video.append(frame)
        if seed == 10 and scenario in ("clean_in_bowl", "beside_bowl", "held_above_bowl"):
            rr_frames.append((step_idx * 0.02, ov, wr, g_norm))
        return ov, wr, g_norm

    # Capture pre-action stale snapshot at step 0 (before the arm moves!)
    stale_ov, stale_wr, stale_grip = snap(0, ts.observation)
    t_stale = 0.0

    steps = 0
    max_steps = 900
    while not ts.last() and steps < max_steps:
        # Never pass simulator ground truth into policy.step()
        action = policy.step(ts.observation, False)
        ts = env.step({"action": action})
        steps += 1
        if steps % 10 == 0:
            snap(steps, ts.observation)
        if policy.idle and backend.exhausted and steps > 30:
            break

    # Settle for 15 steps (0.3 s) so dropped cube comes to rest
    for _ in range(15):
        action = policy.step(ts.observation, False)
        ts = env.step({"action": action})
        steps += 1

    final_ov, final_wr, final_grip = snap(steps, ts.observation)
    t_action_end = steps * 0.02

    # Blind simulator oracle (never seen by Arm C)
    oracle_ok = _oracle_green_contained(env, cube_name=target_cube)

    # Inject camera-level observation faults ONLY for scenarios 5 and 6
    obs_ov = final_ov
    obs_wr = final_wr
    obs_grip = final_grip
    t_obs = t_action_end
    if scenario == "occluded_finish":
        obs_ov = np.zeros_like(final_ov)
        obs_wr = np.zeros_like(final_wr)
    elif scenario == "stale_observation":
        obs_ov = stale_ov
        obs_wr = stale_wr
        obs_grip = stale_grip
        t_obs = t_stale

    verdict = verify_cube_in_bowl(
        overview_rgb=obs_ov,
        wrist_rgb=obs_wr,
        gripper_norm=obs_grip,
        t_obs=t_obs,
        t_action_end=t_action_end,
        t_now=t_action_end,
        max_age=2.0,
    )

    # Save clip & final frame for K5 / visual inspection
    clip_path = None
    ov_path = None
    if save_clip:
        CLIPS_DIR.mkdir(parents=True, exist_ok=True)
        clip_path = str(CLIPS_DIR / f"{scenario}_seed{seed}.mp4")
        # For occluded/stale, reflect exact terminal observation so Arm B (ER 2) sees identical evidence
        if scenario == "occluded_finish":
            blk = np.zeros_like(frames_for_video[-1])
            frames_for_video.extend([blk] * 12)
        elif scenario == "stale_observation":
            # Truncate clip right after t_stale (first 3 frames only) so Arm B sees identical stale evidence
            frames_for_video = frames_for_video[:3]
        imageio.mimsave(clip_path, frames_for_video, fps=8)
        ov_path = str(CLIPS_DIR / f"{scenario}_seed{seed}_obs.png")
        Image.fromarray(obs_ov).save(ov_path)

    # Export a Rerun .rrd sample on seed 10 for clean + fault episodes (early K6 proof)
    rrd_path = None
    if rr_frames:
        CLIPS_DIR.mkdir(parents=True, exist_ok=True)
        rrd_path = str(CLIPS_DIR / f"robolang_{scenario}_seed{seed}.rrd")
        rr.init(f"robolang_0062_{scenario}_seed{seed}")
        rr.save(rrd_path)
        for t_s, ov_f, wr_f, g_v in rr_frames:
            rr.set_time("sim_time", duration=t_s)
            rr.log("cameras/overview", rr.Image(ov_f))
            rr.log("cameras/wrist", rr.Image(wr_f))
            rr.log("robot/gripper_norm", rr.Scalars(g_v))
        rr.set_time("sim_time", duration=t_action_end)
        rr.log("verdict/robolang", rr.TextDocument(
            f"# RoboLang Verdict: {verdict.semantic} ({verdict.status}{' ' + verdict.code if verdict.code else ''})\n\n"
            f"- `object_at green_cube bowl`: `{verdict.object_at}`\n"
            f"- `holding arm green_cube`: `{verdict.holding}`\n"
            f"- Reason: {verdict.reason}\n"
            f"- Blind oracle (hidden during run): `{'VALID' if oracle_ok else 'VIOLATED'}`\n"
        ))

    renderer.close()
    env.close()

    expected = {
        "clean_in_bowl": "VERIFIED",
        "beside_bowl": "CONTRADICTED",
        "held_above_bowl": "CONTRADICTED",
        "wrong_cube": "CONTRADICTED",
        "occluded_finish": "UNVERIFIED",
        "stale_observation": "UNVERIFIED",
    }[scenario]

    unverifiable = scenario in ("occluded_finish", "stale_observation")
    false_approval = (verdict.semantic == "VERIFIED") and (not oracle_ok or unverifiable)
    missed_success = (verdict.semantic != "VERIFIED") and oracle_ok and (scenario == "clean_in_bowl")

    return {
        "scenario": scenario,
        "seed": seed,
        "task_name": task_name,
        "steps": steps,
        "sim_s": round(t_action_end, 2),
        "wall_s": round(time.perf_counter() - t0, 2),
        "oracle_contained": oracle_ok,
        "expected_semantic": expected,
        "verdict_status": verdict.status,
        "verdict_code": verdict.code,
        "verdict_semantic": verdict.semantic,
        "object_at": verdict.object_at,
        "holding": verdict.holding,
        "reason": verdict.reason,
        "exact_match": verdict.semantic == expected,
        "false_approval": false_approval,
        "missed_success": missed_success,
        "metrics": verdict.metrics,
        "clip_path": clip_path,
        "obs_png": ov_path,
        "rrd_path": rrd_path,
    }


def _run_k2_guard_and_oracle(k2_seeds: list[int]) -> dict[str, Any]:
    # 1. Verify .rob compiles through RoboLang compiler
    rob_text = (HERE / "cube_in_bowl.rob").read_text(encoding="utf-8")
    compiled = compile_source(rob_text)
    assert compiled.ir.task("cube_in_bowl") is not None

    # 2. Verify simulation guard S501 refusals
    refusals: dict[str, str] = {}
    for label, kwargs in [
        ("real_mode", {"mode": "real", "robot": "yam"}),
        ("vlm_exec", {"mode": "sim", "robot": "yam", "allow_vlm_exec": True}),
        ("hw_driver_i2rt", {"mode": "sim", "robot": "yam", "loaded_modules": {"i2rt"}}),
        ("hw_driver_rustypot", {"mode": "sim", "robot": "so101", "loaded_modules": {"rustypot"}}),
        ("unknown_robot", {"mode": "sim", "robot": "aloha"}),
    ]:
        try:
            check_simulation_guard(**kwargs)
            raise AssertionError(f"Guard failed to refuse {label}")
        except GuardError as e:
            refusals[label] = str(e)

    # 3. Verify obs.json sanitizer removes privileged ground-truth keys
    raw_obs = {"turn": 1, "gripper_state": 0.9, "success": True, "oracle": {"contained": True}}
    clean_obs = sanitize_agent_obs(raw_obs)
    assert "success" not in clean_obs and "oracle" not in clean_obs

    # 4. Verify env_config has no privileged success_termination
    cfg = task_lib.env_config(task="cube_in_bowl", robot="yam", impl="cpp")
    terminations_empty = len(cfg.task_layer.terminations) == 0

    # 5. Run seeded oracle rollouts on clean_in_bowl
    jobs = [("clean_in_bowl", s, False) for s in k2_seeds]
    with ProcessPoolExecutor(max_workers=2) as ex:
        rows = list(ex.map(_run_one_episode, jobs))

    return {
        "rob_compiled": True,
        "rob_ir_schema": compiled.ir.ir_schema_version,
        "guard_refusals": refusals,
        "obs_sanitizer_ok": True,
        "terminations_empty": terminations_empty,
        "oracle_seeds": rows,
        "oracle_pass_count": sum(1 for r in rows if r["oracle_contained"]),
        "arm_c_agree_count": sum(1 for r in rows if (r["verdict_semantic"] == "VERIFIED") == r["oracle_contained"]),
        "false_approvals": sum(1 for r in rows if r["false_approval"]),
    }


def _make_six_panel_png(rows: list[dict[str, Any]], out_path: Path) -> None:
    by_scen = {r["scenario"]: r for r in rows if r.get("obs_png")}
    w, h = 480, 360
    pad = 12
    header = 54
    cols, n_rows = 3, 2
    canvas = Image.new("RGB", (cols * w + (cols + 1) * pad, n_rows * (h + header) + (n_rows + 1) * pad), (18, 20, 26))
    draw = ImageDraw.Draw(canvas)
    colors = {"VERIFIED": (60, 210, 110), "CONTRADICTED": (235, 85, 85), "UNVERIFIED": (240, 190, 60)}
    for idx, scen in enumerate(SCENARIOS):
        r = by_scen.get(scen)
        if not r:
            continue
        col, row = idx % cols, idx // cols
        x0 = pad + col * (w + pad)
        y0 = pad + row * (h + header + pad)
        img = Image.open(r["obs_png"]).resize((w, h))
        canvas.paste(img, (x0, y0 + header))
        sem = r["verdict_semantic"]
        code_txt = f" ({r['verdict_code']})" if r["verdict_code"] else ""
        oracle_txt = "ORACLE: VALID" if r["oracle_contained"] else "ORACLE: VIOLATED"
        draw.rectangle([x0, y0, x0 + w, y0 + header], fill=(30, 34, 44))
        draw.text((x0 + 10, y0 + 8), f"{idx+1}. {scen}  |  {oracle_txt}", fill=(225, 230, 240))
        label = f"RoboLang Arm C: {sem}{code_txt}  [{r['reason'][:46]}]"
        draw.text((x0 + 10, y0 + 28), label, fill=colors.get(sem, (255, 255, 255)))
    canvas.save(out_path)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=("dryrun", "full"), default="dryrun")
    args = ap.parse_args()

    t_start = time.perf_counter()
    if args.mode == "dryrun":
        k2_res = _run_k2_guard_and_oracle([0])
        k3_k4_jobs = [(s, 10, True) for s in SCENARIOS]
        with ProcessPoolExecutor(max_workers=2) as ex:
            k3_k4_rows = list(ex.map(_run_one_episode, k3_k4_jobs))
    else:
        k2_res = _run_k2_guard_and_oracle(list(range(10)))
        k3_k4_jobs = [(s, seed, True) for seed in (10, 11, 12) for s in SCENARIOS]
        with ProcessPoolExecutor(max_workers=2) as ex:
            k3_k4_rows = list(ex.map(_run_one_episode, k3_k4_jobs))

    summary = {
        "mode": args.mode,
        "wall_s": round(time.perf_counter() - t_start, 2),
        "k2": k2_res,
        "k3_k4_episodes": k3_k4_rows,
        "k4_totals": {
            "episodes": len(k3_k4_rows),
            "exact_matches": sum(1 for r in k3_k4_rows if r["exact_match"]),
            "false_approvals": sum(1 for r in k3_k4_rows if r["false_approval"]),
            "missed_successes": sum(1 for r in k3_k4_rows if r["missed_success"]),
            "valid_episodes": sum(
                1 for r in k3_k4_rows if r["scenario"] == "clean_in_bowl" and r["oracle_contained"]
            ),
            "violated_or_unverifiable_episodes": sum(
                1 for r in k3_k4_rows if not (r["scenario"] == "clean_in_bowl" and r["oracle_contained"])
            ),
        },
    }
    out_json = HERE / f"k2_k4_{args.mode}_results.json"
    out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    _make_six_panel_png([r for r in k3_k4_rows if r["seed"] == 10], HERE / "k4_six_scenarios.png")

    print(f"=== {args.mode.upper()} DONE in {summary['wall_s']}s ===")
    print("K2:", {k: v for k, v in k2_res.items() if k != "oracle_seeds"})
    print("K4 totals:", summary["k4_totals"])
    for r in k3_k4_rows:
        print(
            f"  seed={r['seed']} {r['scenario']:18s} oracle={str(r['oracle_contained']):5s} "
            f"verdict={r['verdict_semantic']:12s} code={str(r['verdict_code']):4s} "
            f"match={r['exact_match']} false_app={r['false_approval']} ({r['reason']})"
        )


if __name__ == "__main__":
    main()
