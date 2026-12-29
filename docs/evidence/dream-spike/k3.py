"""K3 (0060): one live get_action on the YAM sim, chunk NOT executed; DebugView stays up for the owner's check."""
import json, sys, time
from collections import deque
EX = "/tmp/dream-env/lib/python3.12/site-packages/dream_examples/yam_mujoco"
sys.path.insert(0, EX)
import dream
import dream_control as dc
from yam_env import YamEnv

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 7
task = "put the apple into the bowl"
cfg = dc.settings(); key = cfg["DREAM_API_KEY"]; gateway = cfg.get("DREAM_GATEWAY_URL", "https://api.dreamlabs.ai")
model = dc.BETA_MODEL; poses = model in dc.POSE_MODELS
env = YamEnv(); env.reset(seed=seed)
windows = {n: deque(maxlen=dc.FRAMES) for n in dc.VIDEO_ROLES}; steps = 0
while any(len(w) < dc.FRAMES for w in windows.values()):
    s = env.state(); env.step(s["left"], s["right"]); dc.capture(env, windows, keep=steps % dc.FRAME_EVERY_STEPS == 0); steps += 1
client = dc.open_policy(dc.policy_config(model, gateway, poses), key)
view = dream.DebugView(client, port=8643)
print("VIEW", view.url, flush=True)
dc.feed(client, env, windows, task, model, steps, every=0, station=poses)
t = time.monotonic(); reply = client.get_action(); rtt = time.monotonic() - t
shape = {k: list(getattr(v, "shape", [len(v)])) for k, v in reply.items()} if isinstance(reply, dict) else str(type(reply))
print(json.dumps({"k3": "one call", "seed": seed, "model": model, "station_keys": poses, "rtt_s": round(rtt, 2), "reply": shape}), flush=True)
print("CHUNK NOT EXECUTED: arms did not move.", flush=True)
client.close()
print("session closed; view stays up", flush=True)
while True: time.sleep(60)
