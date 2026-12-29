"""0060 spike trials on Dream's YAM sim. One trial per run of the loop below; results appended to a JSONL (resumable).
The oracle (tasks.judge, body positions) only scores trials; it never steers them. Usage:
  trial.py OUT.jsonl K TASK MAX_CALLS SEED [SEED...]     (K = k4 or k5)
"""
import json, sys, time
from collections import deque
from pathlib import Path
EX = "/tmp/dream-env/lib/python3.12/site-packages/dream_examples/yam_mujoco"
sys.path.insert(0, EX)
import numpy as np
from PIL import Image
import dream_control as dc
import tasks
from yam_env import YamEnv

out, k, task, max_calls, seeds = Path(sys.argv[1]), sys.argv[2], sys.argv[3], int(sys.argv[4]), [int(s) for s in sys.argv[5:]]
done = {(r["k"], r["seed"]) for r in map(json.loads, out.read_text().splitlines())} if out.exists() else set()
cfg = dc.settings(); key = cfg["DREAM_API_KEY"]; gateway = cfg.get("DREAM_GATEWAY_URL", "https://api.dreamlabs.ai")
model = dc.BETA_MODEL; station = model in dc.POSE_MODELS
frames_dir = out.parent / "frames"; frames_dir.mkdir(exist_ok=True)

def apple_state(env, z0):
    lift = float(env.data.body("apple").xpos[2] - z0)
    return {"lift_cm": round(lift * 100, 1), "in_gripper": bool(tasks._touching_fingers(env, "apple"))}

for seed in seeds:
    if (k, seed) in done: continue
    env = YamEnv(); env.reset(seed=seed); z0 = float(env.data.body("apple").xpos[2])
    windows = {n: deque(maxlen=dc.FRAMES) for n in dc.VIDEO_ROLES}; steps = 0
    while any(len(w) < dc.FRAMES for w in windows.values()):
        s = env.state(); env.step(s["left"], s["right"]); dc.capture(env, windows, keep=steps % dc.FRAME_EVERY_STEPS == 0); steps += 1
    Image.fromarray(env.images()["top"]).save(frames_dir / f"{k}-s{seed}-start.png")
    policy = dc.open_policy(dc.policy_config(model, gateway, station), key)
    dc.feed(policy, env, windows, task, model, steps, every=0, station=station)
    calls, rtts, rows, per_call, first_success, max_lift, error = 0, [], 0, [], None, -1.0, None
    t0 = time.monotonic()
    try:
        while calls < max_calls:
            t = time.monotonic()
            try:
                reply = policy.get_action()
            except Exception as e:
                if type(e).__name__ == "DreamSessionExpired":
                    calls += 1; continue
                raise
            calls += 1; rtts.append(time.monotonic() - t); replied = time.monotonic()
            left, right = dc.validate_chunk(env, reply, 48, verbose=False, adjustments=[])
            moved = 0.0; before = env.state()
            for l, r in zip(left, right):
                if time.monotonic() - replied > dc.ASK_AGAIN_AFTER_S: break
                env.step(l, r); rows += 1
                kept = steps % dc.FRAME_EVERY_STEPS == 0
                if kept:
                    dc.capture(env, windows); dc.feed(policy, env, windows, task, model, steps, station=station)
                steps += 1
            after = env.state()
            moved = float(max(np.abs(after[s][:6] - before[s][:6]).max() for s in ("left", "right")))
            a = apple_state(env, z0); max_lift = max(max_lift, a["lift_cm"])
            j = tasks.judge(env, task) if k == "k4" else {"result": None}
            if j["result"] == "success" and first_success is None: first_success = calls
            per_call.append({"call": calls, "rtt_s": round(rtts[-1], 2), "joint_move_rad": round(moved, 3), **a, "judge": j["result"]})
            print(k, seed, per_call[-1], flush=True)
    except Exception as e:
        error = f"{type(e).__name__}: {e}"[:300]; print("ERROR", error, flush=True)
    finally:
        try: policy.close()
        except Exception: pass
    for _ in range(20):  # let it settle (arms hold their last target), then score
        s = env.state(); env.step(s["left"], s["right"])
    Image.fromarray(env.images()["top"]).save(frames_dir / f"{k}-s{seed}-end.png")
    final = tasks.judge(env, task) if k == "k4" else None
    rec = {"k": k, "seed": seed, "task": task, "model": model, "max_calls": max_calls, "calls": calls, "rows": rows,
           "sim_s": round(rows * 0.05, 1), "wall_s": round(time.monotonic() - t0, 1),
           "rtt_mean_s": round(float(np.mean(rtts)), 2) if rtts else None, "end": apple_state(env, z0),
           "max_lift_cm": max_lift, "judge_end": final, "first_success_call": first_success, "error": error,
           "per_call": per_call}
    with out.open("a") as f: f.write(json.dumps(rec) + "\n")
    print("TRIAL", json.dumps({x: rec[x] for x in ("k", "seed", "calls", "end", "max_lift_cm", "judge_end", "first_success_call", "error")}), flush=True)
    env.close()
