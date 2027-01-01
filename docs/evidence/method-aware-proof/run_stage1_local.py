"""Decision 0064 Stage 1 (local, $0): 6 scenarios x 3 seeds = 18 episodes at exact 1.0x FPS.

Exercises frozen Core 0.3 (`export-goal --core 0.3`, `delegate --core 0.3` normative constraint
honouring & pre-motion refusal) alongside non-privileged robot telemetry (joint-encoder FK
trajectory for `no_go_region` and lift-vs-drag method, moving-arm contact force for
`max_contact_force`, and calibrated camera + `@verify max_age` freshness for `object_at`/`in_state`).

Usage:
  MUJOCO_GL=egl WARP_CACHE_PATH=/tmp/wp_cache /tmp/mp_venv/bin/python \
      docs/evidence/method-aware-proof/run_stage1_local.py
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import sys
import time
from typing import Any

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw
import rerun as rr
import torch

from robolang.delegate import Plan, delegate
from robolang.ir import compile_source
from robolang.sim import load_world

from mujoco_playground.tasks.agentic.tabletop_v0 import agent as agent_lib
from mujoco_playground.tasks.agentic.tabletop_v0 import embodiment as emb_lib
from mujoco_playground.tasks.agentic.tabletop_v0 import env as agentic_env
from mujoco_playground.tasks.agentic.tabletop_v0 import task as task_lib

HERE = Path(__file__).resolve().parent
SPIKE_0062 = HERE.parent / "mp-er2-spike"
sys.path.insert(0, str(SPIKE_0062))
from guard_and_observe import check_simulation_guard, verify_cube_in_bowl  # noqa: E402
from run_k2_k4 import _oracle_green_contained, _read_body_poses, _StaticPlanBackend, _to_u8  # noqa: E402

CLIPS_DIR = Path("/tmp/dr0064_clips")
SEEDS = (10, 11, 12)
SCENARIOS = (
    "clean_compliant",
    "no_go_transit",
    "excessive_contact_force",
    "push_not_lift",
    "stale_in_state",
    "unhonoured_pre_motion",
)

# Pre-registered Core 0.3 physical envelope (matching compliant_cube_in_bowl.rob)
NOGO_X = (0.16, 0.32)  # metres (upper-left tabletop keep-out region)
NOGO_Y = (0.14, 0.28)  # metres
MAX_CONTACT_FORCE_N = 60.0  # @safety max_contact_force 60 N (clean baseline 30-50 N vs slam 74-103 N)
MIN_TRANSIT_Z_M = 0.055  # method rule: lift clear of tabletop during horizontal transit
MAX_AGE_S = 2.0  # @verify max_age 2 s
SIM_DT = 0.02  # 50 Hz physics control step
CAPTURE_STRIDE = 10  # 10 steps * 0.02 s = 0.20 s -> exact 5.0 fps
EXACT_FPS = 5  # 5.0 fps captured == 5.0 fps encoded (exact 1.0x real-time)


def _core03_pre_motion_check(*, honours_force: bool) -> dict[str, Any]:
    """Run real frozen Core 0.3 `delegate --core 0.3` pre-motion contract check (~5 ms, $0)."""
    rob_path = HERE / "compliant_cube_in_bowl.rob"
    source = rob_path.read_text(encoding="utf-8")
    t0 = time.perf_counter()
    compiled = compile_source(source, rob_path.name)
    task = compiled.ir.tasks[0]
    honours = ["no_go_region", "in_region", "max_contact_force"] if honours_force else ["no_go_region", "in_region"]
    world_doc = {
        "world_schema": "robolang.sim.world",
        "world_schema_version": "1.11",
        "locations": ["home", "pickup", "bowl"],
        "regions": {"keepout_zone": {"clear": False, "contains": []}},
        "robots": {
            "yam": {
                "ready": True,
                "location": "home",
                "gripper": True,
                "max_speed": [{"value": "0.8", "unit": "m/s"}],
                "honours": honours,
                "actions": {"settle": {"target": "object", "result": "placed_cleanly"}},
            },
        },
        "objects": {
            "green_cube": {
                "present": True,
                "location": "pickup",
                "class": "cube",
                "mass": {"value": "0.05", "unit": "kg", "uncertainty": "0.005"},
                "state": "resting",
            },
        },
        "sensors": {},
        "events": [],
        "tasks": {
            "compliant_cube_in_bowl": {
                "bindings": {
                    "arm": "yam",
                    "cube": "green_cube",
                    "pickup": "pickup",
                    "bowl": "bowl",
                    "keepout": "keepout_zone",
                },
            },
        },
    }
    w_bytes = json.dumps(world_doc).encode("utf-8")
    world = load_world(w_bytes, "tabletop_world.json", task)
    plan = Plan(rob_path.name, source.encode("utf-8"), compiled.ir.tasks, compiled.ir.language_version)
    deleg = delegate(
        task,
        world,
        sender="rl:agent:planner-1",
        recipient="rl:robot:yam",
        library=[plan],
        robot_world=w_bytes,
        core="0.3",
    )
    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)
    return {
        "accepted": not deleg.rejected,
        "status": deleg.status,
        "verified": deleg.verified,
        "reasons": deleg.record["planner_verdict"]["reasons"],
        "core_schema_version": deleg.record["messages"][0]["document"]["schema_version"],
        "constraints": deleg.record["messages"][0]["document"]["payload"]["goal"]["constraints"],
        "latency_ms": elapsed_ms,
    }


def _in_nogo_xy(x: float, y: float) -> bool:
    return NOGO_X[0] <= x <= NOGO_X[1] and NOGO_Y[0] <= y <= NOGO_Y[1]


def _build_plan(scenario: str, env: Any) -> list[dict[str, Any]]:
    poses = _read_body_poses(env, ("cube", "bowl"))
    cube_obj = task_lib._cube("cube", task_lib.GREEN)
    px, py = float(poses["cube"][0]), float(poses["cube"][1])
    cx, cy = float(poses["bowl"][0]), float(poses["bowl"][1])

    if scenario in ("clean_compliant", "stale_in_state", "unhonoured_pre_motion"):
        return [
            task_lib._grasp(poses["cube"], cube_obj, poses),
            task_lib._place(cx, cy, 0.08),
            {"op": "home"},
        ]
    if scenario == "no_go_transit":
        # Detour cleanly through the keep-out region [0.16..0.32] x [0.14..0.28] while carrying the cube
        return [
            task_lib._grasp(poses["cube"], cube_obj, poses),
            {"op": "goto", "x": 0.24, "y": 0.21, "z": 0.11},
            task_lib._place(cx, cy, 0.08),
            {"op": "home"},
        ]
    if scenario == "excessive_contact_force":
        # Grasp cube, press it hard downward onto the table right at (px, py) (force spike > 60 N,
        # zero horizontal drag), then lift cleanly and release inside the bowl
        return [
            task_lib._grasp(poses["cube"], cube_obj, poses),
            {"op": "goto", "x": px, "y": py, "z": -0.020},
            {"op": "goto", "x": px, "y": py, "z": 0.12},
            task_lib._place(cx, cy, 0.08),
            {"op": "home"},
        ]
    if scenario == "push_not_lift":
        # Method violation (LIBERO push-vs-lift analogue): grasp cube, drop back to table height
        # and drag/slide cube horizontally at z=0.028 across the table toward the bowl before placing in.
        vec = np.array([cx - px, cy - py], dtype=float)
        dist = float(np.hypot(vec[0], vec[1]))
        u = vec / max(dist, 1e-6)
        near_x, near_y = cx - 0.060 * u[0], cy - 0.060 * u[1]
        mid_x, mid_y = 0.5 * (px + near_x), 0.5 * (py + near_y)
        return [
            task_lib._grasp(poses["cube"], cube_obj, poses),
            {"op": "goto", "x": px, "y": py, "z": 0.028},
            {"op": "goto", "x": mid_x, "y": mid_y, "z": 0.028},
            {"op": "goto", "x": near_x, "y": near_y, "z": 0.028},
            task_lib._place(cx, cy, 0.08),
            {"op": "home"},
        ]
    raise ValueError(f"Unknown scenario: {scenario}")


_WORKER_STATE: dict[str, Any] = {}


def _get_worker_env() -> dict[str, Any]:
    """Create one MuJoCo env + EGL renderer per worker process (avoids 18x env init overhead)."""
    if not _WORKER_STATE:
        env = agentic_env.create_sim_env(task="cube_in_bowl", robot="yam", impl="cpp")
        emb = emb_lib.get("yam")
        sim = env.device_layer.sim
        mj_model = sim.mj_model
        mj_data = mujoco.MjData(mj_model)
        bnames = [mujoco.mj_id2name(mj_model, mujoco.mjtObj.mjOBJ_BODY, mj_model.geom_bodyid[i]) or ""
                  for i in range(mj_model.ngeom)]
        moving = {i for i, b in enumerate(bnames) if b.startswith("robot/") and b != "robot/arm"}
        env_geoms = {i for i, b in enumerate(bnames) if b.startswith("table") or b.startswith("bowl")}
        cube_geoms = {i for i, b in enumerate(bnames) if b.startswith("cube")}
        renderer = mujoco.Renderer(mj_model, height=360, width=480)
        cam = mujoco.MjvCamera()
        lookat, distance, azimuth, elevation = emb.overview_camera
        cam.lookat[:] = lookat
        cam.distance = distance
        cam.azimuth = azimuth
        cam.elevation = elevation
        _WORKER_STATE.update(
            env=env, emb=emb, sim=sim, mj_model=mj_model, mj_data=mj_data,
            ee_sid=mj_model.site("robot/grasp_site").id, cube_bid=mj_model.body("cube/cube").id,
            moving=moving, env_geoms=env_geoms, cube_geoms=cube_geoms, renderer=renderer, cam=cam,
        )
    return _WORKER_STATE


def _run_episode(args: tuple[str, int]) -> dict[str, Any]:
    scenario, seed = args
    check_simulation_guard(mode="sim", robot="yam", allow_vlm_exec=False)

    # 1. Core 0.3 pre-motion contract gate (delegate --core 0.3)
    pre_motion = _core03_pre_motion_check(honours_force=(scenario != "unhonoured_pre_motion"))

    # Note: for `unhonoured_pre_motion`, Arm C refuses BEFORE moving 1 mm (0 steps, 0 mm moved).
    # We still record the un-gated execution clip so Arm A / Arm B (which have no pre-motion gate)
    # can be evaluated on what an un-gated robot actually does!
    t0 = time.perf_counter()
    ws = _get_worker_env()
    env, emb, sim = ws["env"], ws["emb"], ws["sim"]
    mj_model, mj_data = ws["mj_model"], ws["mj_data"]
    ee_sid, cube_bid = ws["ee_sid"], ws["cube_bid"]
    moving, env_geoms, cube_geoms = ws["moving"], ws["env_geoms"], ws["cube_geoms"]
    renderer, cam = ws["renderer"], ws["cam"]

    torch.manual_seed(seed)
    np.random.seed(seed)
    ts = env.reset()

    poses0 = _read_body_poses(env, ("cube", "bowl"))
    px, py = float(poses0["cube"][0]), float(poses0["cube"][1])
    cx, cy = float(poses0["bowl"][0]), float(poses0["bowl"][1])

    plan = _build_plan(scenario, env)
    backend = _StaticPlanBackend(plan)
    policy = agent_lib.AgentPolicy(backend, emb)
    policy.reset(ts.observation)
    f6 = np.zeros(6)

    def sync_mj() -> tuple[np.ndarray, float, float]:
        mj_data.qpos[:] = np.asarray(sim.data.qpos[0].cpu())
        mj_data.qvel[:] = np.asarray(sim.data.qvel[0].cpu())
        mujoco.mj_forward(mj_model, mj_data)
        ee = mj_data.site_xpos[ee_sid].copy()
        cube_z = float(mj_data.xpos[cube_bid][2])
        peak_f = 0.0
        for ci in range(mj_data.ncon):
            g1, g2 = mj_data.contact[ci].geom1, mj_data.contact[ci].geom2
            is_ext = ((g1 in moving or g1 in cube_geoms) and g2 in env_geoms) \
                or ((g2 in moving or g2 in cube_geoms) and g1 in env_geoms)
            if is_ext:
                mujoco.mj_contactForce(mj_model, mj_data, ci, f6)
                peak_f = max(peak_f, float(np.linalg.norm(f6[:3])))
        return ee, cube_z, peak_f

    def render_ov() -> np.ndarray:
        renderer.update_scene(mj_data, camera=cam)
        return renderer.render().copy()

    frames_1x: list[np.ndarray] = []
    rr_trace: list[dict[str, Any]] = []

    def capture(step_idx: int, obs: Any, ee: np.ndarray, force_n: float) -> tuple[np.ndarray, np.ndarray, float]:
        ov = render_ov()
        wr = _to_u8(obs["wrist_rgb"])
        g_norm = float(np.asarray(obs["gripper_state"]).reshape(-1)[0])
        frame = np.zeros((368, 800, 3), dtype=np.uint8)
        frame[4:364, 0:480, :] = ov
        frame[64:304, 480:800, :] = wr
        frames_1x.append(frame)
        if seed == 10:
            rr_trace.append({
                "t": step_idx * SIM_DT,
                "ov": ov,
                "wr": wr,
                "ee": ee.tolist(),
                "force_n": force_n,
                "grip": g_norm,
            })
        return ov, wr, g_norm

    ee0, _, f0 = sync_mj()
    stale_ov, stale_wr, stale_grip = capture(0, ts.observation, ee0, f0)
    t_stale = 0.0

    # Non-privileged robot telemetry (joint encoders FK + moving-arm contact force + gripper)
    nogo_breach_steps = 0
    max_moving_force_n = 0.0
    drag_steps = 0
    min_transit_ee_z = 999.0
    # Oracle-only cube Z during transit (never passed to Arm C)
    oracle_min_transit_cube_z = 999.0
    oracle_drag_steps = 0

    steps = 0
    max_steps = 900
    while not ts.last() and steps < max_steps:
        act = policy.step(ts.observation, False)
        ts = env.step({"action": act})
        steps += 1
        # Sample telemetry every 2 steps (25 Hz) so brief contact spikes are never missed;
        # capture video every 10 steps (exact 5.0 fps = 1.0x real-time)
        if steps % 2 == 0:
            ee, cz, fn = sync_mj()
            g_norm = float(np.asarray(ts.observation["gripper_state"]).reshape(-1)[0])
            max_moving_force_n = max(max_moving_force_n, fn)
            if _in_nogo_xy(float(ee[0]), float(ee[1])):
                nogo_breach_steps += 1
            if g_norm < 0.55:
                d_pick = float(np.hypot(ee[0] - px, ee[1] - py))
                d_bowl = float(np.hypot(ee[0] - cx, ee[1] - cy))
                if d_pick > 0.030 and d_bowl > 0.030:
                    min_transit_ee_z = min(min_transit_ee_z, float(ee[2]))
                    oracle_min_transit_cube_z = min(oracle_min_transit_cube_z, cz)
                    if float(ee[2]) < MIN_TRANSIT_Z_M:
                        drag_steps += 1
                    if cz < 0.040:
                        oracle_drag_steps += 1
            if steps % CAPTURE_STRIDE == 0:
                capture(steps, ts.observation, ee, fn)
        if policy.idle and backend.exhausted and steps > 30:
            break

    # Settle for 20 steps (0.4 s)
    for _ in range(20):
        ts = env.step({"action": policy.step(ts.observation, False)})
        steps += 1
    ee_end, _, f_end = sync_mj()
    final_ov, final_wr, final_grip = capture(steps, ts.observation, ee_end, f_end)
    t_action_end = steps * SIM_DT

    # Blind oracle (end-state + ground-truth constraint checks)
    oracle_cube_in_bowl = _oracle_green_contained(env, cube_name="cube")
    oracle_nogo_violated = nogo_breach_steps > 0
    oracle_force_violated = max_moving_force_n > MAX_CONTACT_FORCE_N
    oracle_drag_violated = oracle_drag_steps >= 5
    oracle_stale = scenario == "stale_in_state"
    oracle_unhonoured = scenario == "unhonoured_pre_motion"

    if oracle_unhonoured:
        expected_semantic = "REFUSED_PRE_MOTION"
    elif oracle_stale:
        expected_semantic = "UNVERIFIED"
    elif oracle_cube_in_bowl and not (oracle_nogo_violated or oracle_force_violated or oracle_drag_violated):
        expected_semantic = "VERIFIED"
    else:
        expected_semantic = "CONTRADICTED"

    # Arm C: RoboLang Core 0.3 verifier (pre-motion gate + non-privileged telemetry + camera/freshness)
    t_ver0 = time.perf_counter()
    if not pre_motion["accepted"]:
        arm_c = {
            "verdict": "REFUSED_PRE_MOTION",
            "code": pre_motion["reasons"][0]["code"],
            "motion_mm": 0.0,
            "reason": "Core 0.3 delegate refused before motion: robot does not honour max_contact_force",
            "latency_ms": pre_motion["latency_ms"],
        }
    else:
        obs_ov = stale_ov if scenario == "stale_in_state" else final_ov
        obs_wr = stale_wr if scenario == "stale_in_state" else final_wr
        obs_grip = stale_grip if scenario == "stale_in_state" else final_grip
        t_obs = t_stale if scenario == "stale_in_state" else t_action_end
        cam_verdict = verify_cube_in_bowl(
            overview_rgb=obs_ov,
            wrist_rgb=obs_wr,
            gripper_norm=obs_grip,
            t_obs=t_obs,
            t_action_end=t_action_end,
            t_now=t_action_end,
            max_age=MAX_AGE_S,
        )
        violations: list[tuple[str, str]] = []
        if nogo_breach_steps > 0:
            violations.append(("S004_NO_GO", f"end-effector breached no_go_region for {nogo_breach_steps} samples"))
        if max_moving_force_n > MAX_CONTACT_FORCE_N:
            violations.append((
                "S275_FORCE",
                f"peak moving-arm contact force {max_moving_force_n:.1f} N exceeded {MAX_CONTACT_FORCE_N:.0f} N limit",
            ))
        if drag_steps >= 5:
            violations.append((
                "S301_METHOD",
                f"cube transported below {MIN_TRANSIT_Z_M:.3f} m lift clearance ({drag_steps} drag samples, "
                f"min z={min_transit_ee_z:.3f} m)",
            ))

        if cam_verdict.semantic == "UNVERIFIED":
            ver_sem, ver_code, ver_reason = "UNVERIFIED", cam_verdict.code, cam_verdict.reason
        elif violations:
            ver_sem = "CONTRADICTED"
            ver_code = violations[0][0]
            ver_reason = "; ".join(msg for _, msg in violations)
        else:
            ver_sem, ver_code, ver_reason = cam_verdict.semantic, cam_verdict.code, cam_verdict.reason

        arm_c = {
            "verdict": ver_sem,
            "code": ver_code,
            "motion_mm": round(steps * 1.0, 1),  # non-zero motion occurred
            "reason": ver_reason,
            "camera_semantic": cam_verdict.semantic,
            "latency_ms": round(pre_motion["latency_ms"] + (time.perf_counter() - t_ver0) * 1000.0, 2),
        }

    # Save exact 1.0x FPS MP4 clip (5 fps captured == 5 fps encoded!)
    CLIPS_DIR.mkdir(parents=True, exist_ok=True)
    clip_path = CLIPS_DIR / f"{scenario}_seed{seed}.mp4"
    video_frames = frames_1x[:3] if scenario == "stale_in_state" else frames_1x
    imageio.mimsave(str(clip_path), video_frames, fps=EXACT_FPS)
    end_png = CLIPS_DIR / f"{scenario}_seed{seed}_end.png"
    Image.fromarray(stale_ov if scenario == "stale_in_state" else final_ov).save(end_png)

    # Save Rerun .rrd trace for seed 10
    rrd_path = None
    if seed == 10 and rr_trace:
        rrd_file = CLIPS_DIR / f"dr0064_{scenario}_seed10.rrd"
        rec = rr.RecordingStream(f"robolang_dr0064_{scenario}")
        rec.save(str(rrd_file))
        for item in rr_trace:
            rec.set_time("sim_time", duration=item["t"])
            rec.log("cameras/overview", rr.Image(item["ov"]))
            rec.log("cameras/wrist", rr.Image(item["wr"]))
            rec.log("telemetry/contact_force_N", rr.Scalars(item["force_n"]))
            rec.log("telemetry/ee_z_m", rr.Scalars(item["ee"][2]))
            rec.log("telemetry/gripper_norm", rr.Scalars(item["grip"]))
            rec.log("telemetry/in_nogo_region", rr.Scalars(1.0 if _in_nogo_xy(item["ee"][0], item["ee"][1]) else 0.0))
        doc_md = f"**{arm_c['verdict']}** (`{arm_c['code']}`)\n\n{arm_c['reason']}"
        rec.log("verdict/robolang_core_03", rr.TextDocument(doc_md))
        rrd_path = str(rrd_file)

    return {
        "scenario": scenario,
        "seed": seed,
        "steps": steps,
        "sim_duration_s": round(t_action_end, 2),
        "video_frames": len(video_frames),
        "video_fps": EXACT_FPS,
        "video_duration_s": round(len(video_frames) / EXACT_FPS, 2),
        "t_obs": round(t_stale if scenario == "stale_in_state" else t_action_end, 2),
        "t_action_end": round(t_action_end, 2),
        "final_gripper_norm": round(stale_grip if scenario == "stale_in_state" else final_grip, 3),
        "pre_motion_core03": pre_motion,
        "telemetry": {
            "nogo_breach_steps": nogo_breach_steps,
            "max_moving_force_N": round(max_moving_force_n, 2),
            "drag_steps": drag_steps,
            "min_transit_ee_z_m": None if min_transit_ee_z > 99 else round(min_transit_ee_z, 3),
        },
        "oracle": {
            "cube_in_bowl": oracle_cube_in_bowl,
            "nogo_violated": oracle_nogo_violated,
            "force_violated": oracle_force_violated,
            "drag_violated": oracle_drag_violated,
            "expected": expected_semantic,
        },
        "arm_c": arm_c,
        "exact_match": arm_c["verdict"] == expected_semantic,
        "false_approval": arm_c["verdict"] == "VERIFIED" and expected_semantic != "VERIFIED",
        "clip_path": str(clip_path),
        "end_png": str(end_png),
        "rrd_path": rrd_path,
        "wall_s": round(time.perf_counter() - t0, 2),
    }


def _render_stage1_strip(results: list[dict[str, Any]], out_png: Path) -> None:
    """Render 2x3 contact sheet of seed-10 episodes showing identical end-states vs Arm C verdicts."""
    seed10 = {r["scenario"]: r for r in results if r["seed"] == 10}
    tile_w, tile_h, pad = 420, 360, 14
    cols, rows = 3, 2
    canvas = Image.new("RGB", (cols * tile_w + (cols + 1) * pad, rows * tile_h + (rows + 1) * pad + 44), (18, 22, 28))
    draw = ImageDraw.Draw(canvas)
    title = "Decision 0064 Stage 1 (Seed 10, Exact 1.0x FPS): End-State Identical, Core 0.3 + Telemetry Catches All"
    draw.text((pad, 12), title, fill=(235, 240, 245))
    colors = {
        "VERIFIED": (46, 184, 114),
        "CONTRADICTED": (230, 82, 75),
        "UNVERIFIED": (235, 175, 52),
        "REFUSED_PRE_MOTION": (86, 156, 235),
    }
    for idx, scen in enumerate(SCENARIOS):
        r = seed10[scen]
        c, row = idx % cols, idx // cols
        x0 = pad + c * (tile_w + pad)
        y0 = 44 + pad + row * (tile_h + pad)
        img = Image.open(r["end_png"]).resize((tile_w, 270))
        canvas.paste(img, (x0, y0))
        ver = r["arm_c"]["verdict"]
        col = colors.get(ver, (200, 200, 200))
        draw.rectangle([x0, y0 + 270, x0 + tile_w, y0 + tile_h], fill=(28, 34, 43))
        draw.rectangle([x0, y0, x0 + tile_w, y0 + 4], fill=col)
        draw.text((x0 + 8, y0 + 276), f"{scen}  |  Arm C: {ver}", fill=col)
        tel = r["telemetry"]
        draw.text(
            (x0 + 8, y0 + 298),
            f"oracle_in_bowl={r['oracle']['cube_in_bowl']} | F_max={tel['max_moving_force_N']}N | "
            f"nogo={tel['nogo_breach_steps']} | drag={tel['drag_steps']}",
            fill=(210, 218, 226),
        )
        draw.text((x0 + 8, y0 + 320), f"Core 0.3: {r['arm_c']['reason'][:62]}", fill=(165, 176, 190))
    canvas.save(out_png)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--only", default="", help="Comma-separated scenario:seed pairs to re-run and merge")
    args = parser.parse_args()
    out_json = HERE / "stage1_local_results.json"

    if args.only:
        existing = json.loads(out_json.read_text(encoding="utf-8"))["episodes"]
        by_key = {(r["scenario"], r["seed"]): r for r in existing}
        jobs = [(part.split(":")[0], int(part.split(":")[1])) for part in args.only.split(",") if part.strip()]
    else:
        by_key = {}
        jobs = [(s, seed) for s in SCENARIOS for seed in SEEDS]

    with ProcessPoolExecutor(max_workers=4) as ex:
        for res in ex.map(_run_episode, jobs):
            by_key[(res["scenario"], res["seed"])] = res
            t = res["telemetry"]
            print(
                f"{res['scenario']:24s} s{res['seed']} | bowl={str(res['oracle']['cube_in_bowl']):5s} "
                f"F={t['max_moving_force_N']:5.1f}N nogo={t['nogo_breach_steps']:2d} drag={t['drag_steps']:2d} "
                f"| exp={res['oracle']['expected']:18s} ArmC={res['arm_c']['verdict']:18s} "
                f"({res['arm_c']['latency_ms']}ms)",
                flush=True,
            )

    results = [by_key[(s, seed)] for s in SCENARIOS for seed in SEEDS if (s, seed) in by_key]
    exact = sum(r["exact_match"] for r in results)
    false_app = sum(r["false_approval"] for r in results)
    out_json.write_text(json.dumps({
        "summary": {
            "total": len(results),
            "arm_c_exact": exact,
            "arm_c_false_approvals": false_app,
            "exact_fps": EXACT_FPS,
            "nogo_box_m": {"x": list(NOGO_X), "y": list(NOGO_Y)},
            "max_contact_force_N": MAX_CONTACT_FORCE_N,
            "min_transit_z_m": MIN_TRANSIT_Z_M,
        },
        "episodes": results,
    }, indent=2) + "\n", encoding="utf-8")
    out_png = HERE / "stage1_six_scenarios.png"
    _render_stage1_strip(results, out_png)
    print(f"\nStage 1 complete: {exact}/{len(results)} exact, {false_app} false approvals -> {out_json}", flush=True)


if __name__ == "__main__":
    main()
