"""K6 (0060): the camera verdict against tasks.judge on scenes placed by hand. No inference, no credit."""
import json, sys
sys.path.insert(0, "/tmp/dream-env/lib/python3.12/site-packages/dream_examples/yam_mujoco")
sys.path.insert(0, "/code/robolang/backends/dream_yam")
import numpy as np, mujoco
import tasks, observe
from yam_env import YamEnv

TASK = "put the apple into the bowl"
def hold(env, n):
    for _ in range(n):
        s = env.state(); env.step(s["left"], s["right"])
def place_apple(env, xy, dz):
    q = env.data.joint("apple_free"); q.qpos[:2] = xy; q.qpos[2] = env.data.body("bowl").xpos[2] + dz; q.qvel[:] = 0
    mujoco.mj_forward(env.model, env.data); hold(env, 30)
def verdict(env, bowl):
    a = env.images(); hold(env, 10); b = env.images()
    return observe.in_bowl(bowl, a["top"], b["top"], {"left": b["left"], "right": b["right"]})
rows = []
env = YamEnv()
for seed in range(int(sys.argv[1]), int(sys.argv[2])):
    for scene in ("start", "in_bowl", "beside", "on_plate"):
        env.reset(seed=seed); hold(env, 5); bowl = observe.find_bowl(env.images()["top"])
        rng = np.random.default_rng(seed)
        c = env.data.body("bowl").xpos[:2].copy()
        if scene == "in_bowl": place_apple(env, c + rng.uniform(-0.02, 0.02, 2), 0.06)
        if scene == "beside":
            ang = rng.uniform(0, 2*np.pi); place_apple(env, c + 0.12*np.array([np.cos(ang), np.sin(ang)]), 0.05)
        if scene == "on_plate": place_apple(env, env.data.body("plate").xpos[:2], 0.06)
        v, why = verdict(env, bowl); o = tasks.judge(env, TASK)
        rows.append({"seed": seed, "scene": scene, "camera": v, "oracle": o["result"], "why": why, "oracle_why": o["reason"]})
        print(rows[-1], flush=True)
fs = sum(r["camera"] == "true" and r["oracle"] != "success" for r in rows)
ms = sum(r["camera"] != "true" and r["oracle"] == "success" for r in rows)
agree = sum((r["camera"] == "true") == (r["oracle"] == "success") for r in rows)
print("SUMMARY", json.dumps({"cases": len(rows), "agree": agree, "false_success": fs, "missed_success": ms}))
json.dump(rows, open(sys.argv[3], "w"), indent=1)
