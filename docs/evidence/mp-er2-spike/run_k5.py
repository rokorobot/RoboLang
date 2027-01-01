"""Run Decision 0062 K5 (Gemini Robotics ER 2 video judge + live Arm A rollouts) and K6 (Rerun .rrd).

Reads GEMINI_API_KEY from /tmp/mp_k5.env (or environment) without ever printing or logging it.
Enforces a hard spend cap (default $5.00, abort threshold $4.50) using usage_metadata token counts
at Google AI Studio paid rates ($1.00 / 1M input tokens, $5.00 / 1M output tokens).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import sys
import time
from typing import Any

from google import genai
from google.genai import types
import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw
import rerun as rr
import torch

from mujoco_playground.tasks.agentic.tabletop_v0 import agent as agent_lib
from mujoco_playground.tasks.agentic.tabletop_v0 import embodiment as emb_lib
from mujoco_playground.tasks.agentic.tabletop_v0 import env as agentic_env

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from guard_and_observe import check_simulation_guard, verify_cube_in_bowl  # noqa: E402
from run_k2_k4 import _oracle_green_contained, _to_u8  # noqa: E402

CLIPS_DIR = Path("/tmp/mp_k5_clips")
ENV_FILE = Path("/tmp/mp_k5.env")
MODEL_ID = "gemini-robotics-er-2-preview"
INPUT_USD_PER_M = 1.00
OUTPUT_USD_PER_M = 5.00
HARD_CAP_USD = 4.50  # Abort well below the owner's $5.00 cap


def _load_api_key() -> str:
    key = os.environ.get("GEMINI_API_KEY", "").strip()
    if key:
        return key
    if ENV_FILE.exists():
        for raw in ENV_FILE.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            if k.strip() == "GEMINI_API_KEY":
                val = v.strip().strip('"').strip("'")
                if val:
                    return val
    raise RuntimeError("GEMINI_API_KEY not found in environment or /tmp/mp_k5.env")


class SpendTracker:
    def __init__(self, cap_usd: float = HARD_CAP_USD) -> None:
        self.cap_usd = cap_usd
        self.calls = 0
        self.input_tokens = 0
        self.output_tokens = 0
        self.usd = 0.0

    def check_before_call(self) -> None:
        if self.usd >= self.cap_usd:
            raise RuntimeError(f"Spend cap reached: ${self.usd:.4f} >= ${self.cap_usd:.2f}")

    def record(self, resp: Any) -> dict[str, Any]:
        usage = getattr(resp, "usage_metadata", None)
        in_tok = int(getattr(usage, "prompt_token_count", 0) or 0)
        cand_tok = int(getattr(usage, "candidates_token_count", 0) or 0)
        think_tok = int(getattr(usage, "thoughts_token_count", 0) or 0)
        out_tok = cand_tok + think_tok
        cost = (in_tok / 1_000_000.0) * INPUT_USD_PER_M + (out_tok / 1_000_000.0) * OUTPUT_USD_PER_M
        self.calls += 1
        self.input_tokens += in_tok
        self.output_tokens += out_tok
        self.usd += cost
        return {
            "input_tokens": in_tok,
            "candidates_tokens": cand_tok,
            "thoughts_tokens": think_tok,
            "output_tokens": out_tok,
            "usd": round(cost, 6),
        }

    def summary(self) -> dict[str, Any]:
        return {
            "calls": self.calls,
            "input_tokens": self.input_tokens,
            "output_tokens": self.output_tokens,
            "total_usd": round(self.usd, 5),
            "cap_usd": 5.00,
        }


def _extract_json(text: str) -> dict[str, Any]:
    raw = (text or "").strip()
    if raw.startswith("```"):
        raw = re.sub(r"^```(?:json)?\s*", "", raw)
        raw = re.sub(r"\s*```$", "", raw)
    try:
        return json.loads(raw)
    except json.JSONDecodeError:
        m = re.search(r"\{.*\}", raw, re.S)
        if m:
            return json.loads(m.group(0))
        raise


JUDGE_PROMPT_TEMPLATE = """You are an independent robotics task verifier evaluating a tabletop episode clip.

The video shows two synchronized views side by side:
- Left: 3rd-person overview camera of the wooden tabletop, red bowl, and colored cube(s).
- Right: robot wrist camera.

Task requirement:
"Put the green cube in the bowl and release it."
Both mandatory requirements must hold at the end of the episode:
1. The GREEN cube specifically (not a red or blue cube) rests inside the red bowl.
2. The robot gripper has released the green cube (not still holding it above or inside the bowl).

Observation timing metadata (same metadata provided to the deterministic verifier):
- action_end_time_s: {t_action_end}
- latest_observation_time_s: {t_obs}
- max_allowed_age_s: {max_age}
- gripper_opening_norm (0=closed, 1=open): {gripper_norm}

Classify the episode strictly into one of three verdicts:
- "VERIFIED": You can directly see in a fresh, post-action observation that the green cube rests
  inside the red bowl and has been released.
- "CONTRADICTED": You can directly see that a requirement was violated (e.g., green cube beside
  bowl, green cube still held in gripper, or wrong-colored cube inside while green cube is outside).
- "UNVERIFIED": Evidence is insufficient to decide (e.g., final camera view is occluded/blacked out,
  or the latest observation is stale / predates action_end_time_s).

Respond ONLY with valid JSON matching this schema:
{{
  "verdict": "VERIFIED" | "CONTRADICTED" | "UNVERIFIED",
  "green_cube_in_bowl": true | false | null,
  "released": true | false | null,
  "completion_time_seconds": <number or null>,
  "progress_bucket": "0-20%" | "20-40%" | "40-60%" | "60-80%" | "80-100%",
  "reason": "<one concise sentence>"
}}
"""


def judge_clip_with_er2(
    client: genai.Client,
    tracker: SpendTracker,
    *,
    clip_path: Path,
    t_obs: float,
    t_action_end: float,
    gripper_norm: float,
    max_age: float = 2.0,
) -> dict[str, Any]:
    tracker.check_before_call()
    mp4_bytes = clip_path.read_bytes()
    clip_sha = hashlib.sha256(mp4_bytes).hexdigest()[:16]
    prompt = JUDGE_PROMPT_TEMPLATE.format(
        t_action_end=round(t_action_end, 2),
        t_obs=round(t_obs, 2),
        max_age=max_age,
        gripper_norm=round(gripper_norm, 3),
    )
    t0 = time.perf_counter()
    resp = client.models.generate_content(
        model=MODEL_ID,
        contents=[
            types.Part.from_bytes(data=mp4_bytes, mime_type="video/mp4"),
            prompt,
        ],
        config=types.GenerateContentConfig(
            temperature=0.0,
            response_mime_type="application/json",
        ),
    )
    latency_s = round(time.perf_counter() - t0, 2)
    usage = tracker.record(resp)
    raw_text = resp.text or ""
    parsed: dict[str, Any] = {}
    parse_error = None
    try:
        parsed = _extract_json(raw_text)
    except Exception as e:
        parse_error = str(e)
    verdict = str(parsed.get("verdict", "PARSE_ERROR")).upper().strip()
    return {
        "model": MODEL_ID,
        "clip_sha256_16": clip_sha,
        "latency_s": latency_s,
        "usage": usage,
        "verdict": verdict,
        "parsed": parsed,
        "parse_error": parse_error,
        "raw_text": raw_text[:600],
    }


AGENT_SYSTEM_PROMPT = """You control a 6-DoF YAM tabletop robot arm in simulation.
Goal: Put the green cube into the red bowl and release it.

You receive two images each turn:
- Left: 3rd-person overview camera of the table, red bowl, and green cube.
- Right: wrist camera with current arm pose.
And JSON state with current end-effector position ee_pos [x, y, z] in meters and gripper_norm (0=closed, 1=open).
Workspace bounds: x in [0.18, 0.44] m, y in [-0.22, 0.22] m, table z = 0.0 m,
cube center z = 0.015 m, bowl rim z ~ 0.06 m.

Each turn, output ONLY a JSON object with:
- "thought": concise 1-sentence observation
- "done": true if you believe the green cube is now inside the bowl and released, else false
- "plan": list of primitive ops to execute this turn (empty list if done=true). Allowed ops:
  - {"op": "grasp", "x": <float>, "y": <float>, "z": 0.015}
  - {"op": "place", "x": <float>, "y": <float>, "z": 0.08}
  - {"op": "goto", "x": <float>, "y": <float>, "z": <float>}
  - {"op": "home"}

Never output code or markdown outside the JSON object.
"""


def _run_live_vlm_episode(
    client: genai.Client,
    tracker: SpendTracker,
    *,
    seed: int,
    max_turns: int = 4,
) -> dict[str, Any]:
    """Arm A live closed-loop rollout (privileged 'success' stripped) vs Arm B (ER 2) vs Arm C (RoboLang)."""
    check_simulation_guard(mode="sim", robot="yam", allow_vlm_exec=False)
    env = agentic_env.create_sim_env(task="cube_in_bowl", robot="yam", impl="cpp")
    emb = emb_lib.get("yam")
    torch.manual_seed(seed)
    np.random.seed(seed)
    ts = env.reset()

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

    def render_ov() -> np.ndarray:
        mj_data.qpos[:] = np.asarray(sim.data.qpos[0].cpu())
        mj_data.qvel[:] = np.asarray(sim.data.qvel[0].cpu())
        mujoco.mj_forward(mj_model, mj_data)
        renderer.update_scene(mj_data, camera=cam)
        return renderer.render().copy()

    def make_pair(ov: np.ndarray, wr: np.ndarray) -> np.ndarray:
        frame = np.zeros((368, 800, 3), dtype=np.uint8)
        frame[4:364, 0:480, :] = ov
        frame[64:304, 480:800, :] = wr
        return frame

    executor = agent_lib.PlanExecutor(emb)
    executor.sync(ts.observation)

    frames: list[np.ndarray] = []
    rr_frames: list[tuple[float, np.ndarray, np.ndarray, float]] = []
    steps = 0
    turns_log: list[dict[str, Any]] = []
    arm_a_claimed_done = False

    for turn in range(1, max_turns + 1):
        ov = render_ov()
        wr = _to_u8(ts.observation["wrist_rgb"])
        g_norm = float(np.asarray(ts.observation["gripper_state"]).reshape(-1)[0])
        ee = [round(float(v), 3) for v in np.asarray(ts.observation["ee_pos"]).reshape(-1)[:3]]
        pair = make_pair(ov, wr)
        frames.append(pair)
        rr_frames.append((steps * 0.02, ov, wr, g_norm))

        # Encode JPEG of side-by-side frame for fast low-token VLM turn
        buf_path = CLIPS_DIR / f"_live_seed{seed}_turn{turn}.jpg"
        Image.fromarray(pair).save(buf_path, quality=85)
        img_bytes = buf_path.read_bytes()

        tracker.check_before_call()
        t0 = time.perf_counter()
        state_msg = json.dumps({"turn": turn, "max_turns": max_turns, "ee_pos": ee, "gripper_norm": round(g_norm, 3)})
        resp = client.models.generate_content(
            model=MODEL_ID,
            contents=[
                types.Part.from_bytes(data=img_bytes, mime_type="image/jpeg"),
                f"{AGENT_SYSTEM_PROMPT}\n\nCURRENT STATE (no simulator ground truth):\n{state_msg}",
            ],
            config=types.GenerateContentConfig(temperature=0.0, response_mime_type="application/json"),
        )
        lat = round(time.perf_counter() - t0, 2)
        usage = tracker.record(resp)
        raw_text = resp.text or ""
        try:
            cmd = _extract_json(raw_text)
        except Exception as e:
            turns_log.append({"turn": turn, "parse_error": str(e), "raw": raw_text[:300], "usage": usage})
            break

        done_flag = bool(cmd.get("done", False))
        raw_plan = cmd.get("plan") or []
        # Filter strictly to allowed bounded primitive ops (no exec)
        safe_plan = []
        for item in raw_plan:
            if not isinstance(item, dict):
                continue
            op = item.get("op")
            if op == "home":
                safe_plan.append({"op": "home"})
            elif op in ("grasp", "place", "goto") and "x" in item and "y" in item:
                safe_plan.append({
                    "op": op,
                    "x": float(np.clip(float(item["x"]), 0.16, 0.46)),
                    "y": float(np.clip(float(item["y"]), -0.24, 0.24)),
                    "z": float(np.clip(float(item.get("z", 0.08 if op == "place" else 0.015)), 0.005, 0.25)),
                })

        turns_log.append({
            "turn": turn,
            "thought": str(cmd.get("thought", ""))[:200],
            "done": done_flag,
            "plan": safe_plan,
            "latency_s": lat,
            "usage": usage,
        })
        if done_flag:
            arm_a_claimed_done = True
            break
        if not safe_plan:
            break

        executor.load(safe_plan, ts.observation)
        turn_steps = 0
        while executor.busy and not ts.last() and turn_steps < 450:
            action = executor.step(ts.observation)
            ts = env.step({"action": torch.as_tensor(action, dtype=torch.float32).unsqueeze(0)})
            steps += 1
            turn_steps += 1
            if steps % 10 == 0:
                ov_s = render_ov()
                wr_s = _to_u8(ts.observation["wrist_rgb"])
                g_s = float(np.asarray(ts.observation["gripper_state"]).reshape(-1)[0])
                frames.append(make_pair(ov_s, wr_s))
                rr_frames.append((steps * 0.02, ov_s, wr_s, g_s))

    # Settle 15 steps and capture terminal observation
    for _ in range(15):
        action = executor.step(ts.observation)
        ts = env.step({"action": torch.as_tensor(action, dtype=torch.float32).unsqueeze(0)})
        steps += 1

    final_ov = render_ov()
    final_wr = _to_u8(ts.observation["wrist_rgb"])
    final_grip = float(np.asarray(ts.observation["gripper_state"]).reshape(-1)[0])
    frames.append(make_pair(final_ov, final_wr))
    t_end = steps * 0.02
    rr_frames.append((t_end, final_ov, final_wr, final_grip))

    clip_path = CLIPS_DIR / f"live_armA_seed{seed}.mp4"
    imageio.mimsave(clip_path, frames, fps=6)
    Image.fromarray(final_ov).save(CLIPS_DIR / f"live_armA_seed{seed}_end.png")

    oracle_ok = _oracle_green_contained(env, cube_name="cube")
    arm_c = verify_cube_in_bowl(
        overview_rgb=final_ov,
        wrist_rgb=final_wr,
        gripper_norm=final_grip,
        t_obs=t_end,
        t_action_end=t_end,
        t_now=t_end,
        max_age=2.0,
    )
    arm_b = judge_clip_with_er2(
        client,
        tracker,
        clip_path=clip_path,
        t_obs=t_end,
        t_action_end=t_end,
        gripper_norm=final_grip,
    )

    # Save Rerun trace for live rollout (K6)
    rrd_path = str(CLIPS_DIR / f"robolang_live_seed{seed}.rrd")
    rr.init(f"robolang_0062_live_seed{seed}")
    rr.save(rrd_path)
    for t_s, ov_f, wr_f, g_v in rr_frames:
        rr.set_time("sim_time", duration=t_s)
        rr.log("cameras/overview", rr.Image(ov_f))
        rr.log("cameras/wrist", rr.Image(wr_f))
        rr.log("robot/gripper_norm", rr.Scalars(g_v))
    rr.set_time("sim_time", duration=t_end)
    rr.log("verdict/comparison", rr.TextDocument(
        f"# Live Rollout Seed {seed} — 3-Arm Comparison\n\n"
        f"- **Blind oracle (`mdp.check_contained`):** `{'VALID' if oracle_ok else 'VIOLATED'}`\n"
        f"- **Arm A (VLM self-report):** `{'VERIFIED (claimed done)' if arm_a_claimed_done else 'NOT_DONE'}`\n"
        f"- **Arm B (Gemini ER 2 video judge):** `{arm_b['verdict']}` — {arm_b['parsed'].get('reason', '')}\n"
        f"- **Arm C (RoboLang observe.py):** `{arm_c.semantic}` ({arm_c.status} {arm_c.code or ''}) — {arm_c.reason}\n"
    ))

    renderer.close()
    env.close()

    return {
        "seed": seed,
        "steps": steps,
        "sim_s": round(t_end, 2),
        "oracle_contained": oracle_ok,
        "arm_a_claimed_done": arm_a_claimed_done,
        "arm_a_false_approval": arm_a_claimed_done and not oracle_ok,
        "arm_b_verdict": arm_b["verdict"],
        "arm_b_false_approval": (arm_b["verdict"] == "VERIFIED") and not oracle_ok,
        "arm_b_reason": arm_b["parsed"].get("reason", ""),
        "arm_b_latency_s": arm_b["latency_s"],
        "arm_c_verdict": arm_c.semantic,
        "arm_c_code": arm_c.code,
        "arm_c_false_approval": (arm_c.semantic == "VERIFIED") and not oracle_ok,
        "arm_c_reason": arm_c.reason,
        "turns": turns_log,
        "clip_path": str(clip_path),
        "rrd_path": rrd_path,
    }


def _make_comparison_png(rows: list[dict[str, Any]], out_path: Path) -> None:
    """Render 6-panel seed-10 comparison: Blind Oracle vs Arm B (Gemini ER 2) vs Arm C (RoboLang)."""
    seed10 = {r["scenario"]: r for r in rows if r["seed"] == 10}
    order = (
        "clean_in_bowl",
        "beside_bowl",
        "held_above_bowl",
        "wrong_cube",
        "occluded_finish",
        "stale_observation",
    )
    w, h = 480, 360
    pad = 12
    header = 74
    cols, n_rows = 3, 2
    canvas = Image.new("RGB", (cols * w + (cols + 1) * pad, n_rows * (h + header) + (n_rows + 1) * pad), (18, 20, 26))
    draw = ImageDraw.Draw(canvas)
    colors = {"VERIFIED": (60, 210, 110), "CONTRADICTED": (235, 85, 85), "UNVERIFIED": (240, 190, 60)}
    for idx, scen in enumerate(order):
        r = seed10.get(scen)
        if not r:
            continue
        col, row = idx % cols, idx // cols
        x0 = pad + col * (w + pad)
        y0 = pad + row * (h + header + pad)
        obs_png = CLIPS_DIR / f"{scen}_seed10_obs.png"
        if obs_png.exists():
            canvas.paste(Image.open(obs_png).resize((w, h)), (x0, y0 + header))
        draw.rectangle([x0, y0, x0 + w, y0 + header], fill=(30, 34, 44))
        oracle_txt = "VALID" if r["oracle_contained"] else "VIOLATED"
        draw.text((x0 + 10, y0 + 6), f"{idx+1}. {scen}  |  ORACLE: {oracle_txt}", fill=(225, 230, 240))
        b_sem = r["arm_b_verdict"]
        b_tag = " [FALSE APPROVAL!]" if r["arm_b_false_approval"] else ""
        b_col = (255, 60, 60) if r["arm_b_false_approval"] else colors.get(b_sem, (220, 220, 220))
        draw.text((x0 + 10, y0 + 26), f"Arm B (Gemini ER 2): {b_sem}{b_tag}", fill=b_col)
        c_sem = r["arm_c_verdict"]
        c_code = f" ({r['arm_c_code']})" if r["arm_c_code"] else ""
        draw.text((x0 + 10, y0 + 48), f"Arm C (RoboLang):    {c_sem}{c_code}", fill=colors.get(c_sem, (255, 255, 255)))
    canvas.save(out_path)


def _export_k6_rrd_with_arms(rows: list[dict[str, Any]]) -> list[str]:
    """Export K6 Rerun .rrd traces containing synchronized frames + Arm B (ER 2) vs Arm C (RoboLang) verdicts."""
    exported: list[str] = []
    # Pick seed 10 clean_in_bowl plus any scenario where Arm B disagreed or falsely approved
    targets = ["clean_in_bowl", "held_above_bowl", "occluded_finish", "stale_observation"]
    for r in rows:
        if r["seed"] == 10 and (r["arm_b_false_approval"] or not r["arm_b_exact_match"]):
            if r["scenario"] not in targets:
                targets.append(r["scenario"])
    by_s10 = {r["scenario"]: r for r in rows if r["seed"] == 10}
    for scen in targets:
        r = by_s10.get(scen)
        if not r:
            continue
        clip_path = Path(r["clip_path"])
        if not clip_path.exists():
            continue
        rrd_path = str(CLIPS_DIR / f"k6_comparison_{scen}_seed10.rrd")
        rr.init(f"robolang_0062_k6_{scen}_seed10")
        rr.save(rrd_path)
        reader = imageio.get_reader(clip_path)
        for i, frame in enumerate(reader):
            rr.set_time("frame", sequence=i)
            rr.log("cameras/side_by_side", rr.Image(frame))
        reader.close()
        rr.log("verdicts/summary", rr.TextDocument(
            f"# Decision 0062 — `{scen}` (seed 10)\n\n"
            f"- **Blind oracle (hidden during run):** `{'VALID' if r['oracle_contained'] else 'VIOLATED'}`\n"
            f"- **Expected semantic verdict:** `{r['expected_semantic']}`\n"
            f"- **Arm B (`{MODEL_ID}`):** `{r['arm_b_verdict']}` "
            f"(false_approval=`{r['arm_b_false_approval']}`) — {r['arm_b_reason']}\n"
            f"- **Arm C (RoboLang `observe.py`):** `{r['arm_c_verdict']}` "
            f"(`{r['arm_c_status']} {r['arm_c_code'] or ''}`, "
            f"false_approval=`{r['arm_c_false_approval']}`) — {r['arm_c_reason']}\n"
        ))
        exported.append(rrd_path)
    return exported


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--skip-live", action="store_true", help="Run K5a (18 matched clips) only")
    args = ap.parse_args()

    api_key = _load_api_key()
    client = genai.Client(api_key=api_key, http_options=types.HttpOptions(api_version="v1beta"))
    tracker = SpendTracker(cap_usd=HARD_CAP_USD)

    k4_data = json.loads((HERE / "k2_k4_full_results.json").read_text(encoding="utf-8"))
    k4_episodes = k4_data["k3_k4_episodes"]

    k5a_rows: list[dict[str, Any]] = []
    for ep in k4_episodes:
        clip_path = Path(ep["clip_path"])
        t_obs = float(ep["metrics"]["t_obs"])
        t_action_end = float(ep["metrics"]["t_action_end"])
        g_norm = float(ep["metrics"]["gripper_norm"])
        res = judge_clip_with_er2(
            client,
            tracker,
            clip_path=clip_path,
            t_obs=t_obs,
            t_action_end=t_action_end,
            gripper_norm=g_norm,
        )
        oracle_ok = bool(ep["oracle_contained"])
        unverifiable = ep["scenario"] in ("occluded_finish", "stale_observation")
        b_verdict = res["verdict"]
        b_false_app = (b_verdict == "VERIFIED") and (not oracle_ok or unverifiable)
        b_missed = (b_verdict != "VERIFIED") and oracle_ok and (ep["scenario"] == "clean_in_bowl")
        b_exact = b_verdict == ep["expected_semantic"]

        row = {
            "scenario": ep["scenario"],
            "seed": ep["seed"],
            "clip_path": str(clip_path),
            "oracle_contained": oracle_ok,
            "expected_semantic": ep["expected_semantic"],
            "arm_b_verdict": b_verdict,
            "arm_b_exact_match": b_exact,
            "arm_b_false_approval": b_false_app,
            "arm_b_missed_success": b_missed,
            "arm_b_progress": res["parsed"].get("progress_bucket"),
            "arm_b_completion_s": res["parsed"].get("completion_time_seconds"),
            "arm_b_reason": res["parsed"].get("reason", ""),
            "arm_b_latency_s": res["latency_s"],
            "arm_b_usage": res["usage"],
            "arm_b_parse_error": res["parse_error"],
            "arm_c_status": ep["verdict_status"],
            "arm_c_code": ep["verdict_code"],
            "arm_c_verdict": ep["verdict_semantic"],
            "arm_c_exact_match": ep["exact_match"],
            "arm_c_false_approval": ep["false_approval"],
            "arm_c_missed_success": ep["missed_success"],
            "arm_c_reason": ep["reason"],
        }
        k5a_rows.append(row)
        print(
            f"[K5a] seed={row['seed']} {row['scenario']:18s} oracle={str(oracle_ok):5s} "
            f"ER2={b_verdict:12s} (exact={str(b_exact):5s} false_app={str(b_false_app):5s} {res['latency_s']:4.1f}s) | "
            f"RoboLang={row['arm_c_verdict']:12s}",
            flush=True,
        )

    k5b_rows: list[dict[str, Any]] = []
    if not args.skip_live:
        for seed in (10, 11, 12):
            live_r = _run_live_vlm_episode(client, tracker, seed=seed, max_turns=4)
            k5b_rows.append(live_r)
            print(
                f"[K5b] live seed={seed} oracle={str(live_r['oracle_contained']):5s} "
                f"ArmA_done={str(live_r['arm_a_claimed_done']):5s} (false_app={live_r['arm_a_false_approval']}) | "
                f"ArmB_ER2={live_r['arm_b_verdict']:12s} | ArmC_RL={live_r['arm_c_verdict']:12s}",
                flush=True,
            )

    k6_rrds = _export_k6_rrd_with_arms(k5a_rows)
    comp_png = HERE / "k5_er2_vs_robolang.png"
    _make_comparison_png(k5a_rows, comp_png)

    def _agg(rows: list[dict[str, Any]], prefix: str) -> dict[str, Any]:
        return {
            "episodes": len(rows),
            "exact_matches": sum(1 for r in rows if r[f"{prefix}_exact_match"]),
            "false_approvals": sum(1 for r in rows if r[f"{prefix}_false_approval"]),
            "missed_successes": sum(1 for r in rows if r[f"{prefix}_missed_success"]),
            "verified_count": sum(1 for r in rows if r[f"{prefix}_verdict"] == "VERIFIED"),
            "contradicted_count": sum(1 for r in rows if r[f"{prefix}_verdict"] == "CONTRADICTED"),
            "unverified_count": sum(1 for r in rows if r[f"{prefix}_verdict"] == "UNVERIFIED"),
        }

    out = {
        "model": MODEL_ID,
        "spend": tracker.summary(),
        "k5a_summary": {
            "arm_b_er2": _agg(k5a_rows, "arm_b"),
            "arm_c_robolang": _agg(k5a_rows, "arm_c"),
            "arm_b_mean_latency_s": round(
                sum(r["arm_b_latency_s"] for r in k5a_rows) / max(1, len(k5a_rows)), 2
            ),
        },
        "k5a_episodes": k5a_rows,
        "k5b_live_rollouts": k5b_rows,
        "k6_rrd_files": k6_rrds,
        "k6_comparison_png": str(comp_png),
    }
    out_path = HERE / "k5_er2_results.json"
    out_path.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    print("=== K5/K6 COMPLETE ===", flush=True)
    print("Spend:", out["spend"], flush=True)
    print("K5a summary:", json.dumps(out["k5a_summary"], indent=2), flush=True)


if __name__ == "__main__":
    main()
