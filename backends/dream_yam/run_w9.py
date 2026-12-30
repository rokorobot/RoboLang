"""0060 W9: run a .rob task on Dream's YAM sim with Dream-1 as the action provider. Simulation only.

    MUJOCO_GL=egl python run_w9.py TASK.rob OUT.jsonl SEED [SEED ...]

The task comes from `robolang inspect --json` (the Task IR). Only `do r put_in_bowl fruit`, with `else` handlers, and
the goal `in_state fruit "in_bowl"` are run; anything else is refused before the sim starts. Each `do` is one Dream-1
episode with the prompt "put the apple into the bowl", bounded by STEP_CALLS calls; a chunk the sim refuses ends the
step. The step's result and the goal are decided from the cameras (observe.py). `tasks.judge`, the sim's ground
truth, is read only after a decision, into the record's `oracle` fields, to score the run: it never steers it.
"""

import json
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

EXAMPLE = "/tmp/dream-env/lib/python3.12/site-packages/dream_examples/yam_mujoco"
sys.path.insert(0, EXAMPLE)
sys.path.insert(0, str(Path(__file__).parent))
import dream_control as dc  # noqa: E402
import tasks  # noqa: E402  (the oracle: scoring only)
import observe  # noqa: E402
from yam_env import YamEnv  # noqa: E402

STEP_CALLS = 40  # get_action calls per `do` (48 rows each: 96 s simulated)
RUN_CAP = 1250  # calls across every trial of one invocation, a hard stop under the $10 cap
PROMPT = {"put_in_bowl": "put the {target} into the bowl"}
BINDINGS = {"r": "yam", "fruit": "apple"}
ORACLE_TASK = "put the apple into the bowl"


def load_task(path):
    """The one task of the file, as Task IR, refused unless every step is a `do put_in_bowl` this backend can run."""
    inspect = subprocess.run(["robolang", "inspect", path, "--json"], check=True, capture_output=True, text=True)
    ir = json.loads(inspect.stdout)
    (task,) = ir["tasks"]

    def check(steps):
        for s in steps:
            if s["kind"] != "do" or s["action"] not in PROMPT or s.get("version") is not None:
                raise SystemExit(f"refused: step {s['kind']} {s.get('action')} is not run by this backend")
            check(s.get("else", []))

    check(task["steps"])
    if task["goal"] != [{"kind": "in_state", "target": "fruit", "label": "in_bowl"}] or task["preconditions"]:
        raise SystemExit("refused: only the goal in_state fruit \"in_bowl\" is decided by this backend")
    return task


def guard():
    """Refuse to run beside anything that drives a real arm (W7)."""
    found = subprocess.run(["pgrep", "-f", "dreamcli robot"], capture_output=True, text=True).stdout.strip()
    if found:
        raise SystemExit("refused: a dreamcli robot station is running on this computer")


class Run:
    def __init__(self, seed, key, gateway):
        self.env = YamEnv()
        self.env.reset(seed=seed)
        self.key, self.gateway = key, gateway
        self.model = dc.BETA_MODEL
        self.station = self.model in dc.POSE_MODELS
        self.windows = {n: deque(maxlen=dc.FRAMES) for n in dc.VIDEO_ROLES}
        self.steps = 0
        self.calls = 0
        while any(len(w) < dc.FRAMES for w in self.windows.values()):
            self.hold(1, capture=True)
        self.bowl = observe.find_bowl(self.env.images()["top"])  # before anything moves

    def hold(self, n, capture=False):
        for _ in range(n):
            s = self.env.state()
            self.env.step(s["left"], s["right"])
            if capture:
                dc.capture(self.env, self.windows, keep=self.steps % dc.FRAME_EVERY_STEPS == 0)
            self.steps += 1

    def observe(self):
        """`in_state apple "in_bowl"` from the cameras, the arms holding their last targets."""
        self.hold(20)
        a = self.env.images()
        self.hold(10)
        b = self.env.images()
        return observe.in_bowl(self.bowl, a["top"], b["top"], {"left": b["left"], "right": b["right"]})

    def do(self, step, budget_left):
        prompt = PROMPT[step["action"]].format(target=BINDINGS[step["target"]])
        policy = dc.open_policy(dc.policy_config(self.model, self.gateway, self.station), self.key)
        dc.feed(policy, self.env, self.windows, prompt, self.model, self.steps, every=0, station=self.station)
        calls, rows, ended = 0, 0, "budget"
        try:
            while calls < min(STEP_CALLS, budget_left):
                try:
                    reply = policy.get_action()
                except Exception as e:  # the serve restarted the episode: ask again, counted
                    if type(e).__name__ != "DreamSessionExpired":
                        raise
                    calls += 1
                    continue
                calls += 1
                replied = time.monotonic()
                try:
                    left, right = dc.validate_chunk(self.env, reply, 48, verbose=False, adjustments=[])
                except ValueError as e:
                    ended = f"chunk refused by the sim: {str(e)[:160]}"
                    break
                for row_l, row_r in zip(left, right):
                    if time.monotonic() - replied > dc.ASK_AGAIN_AFTER_S:
                        break
                    self.env.step(row_l, row_r)
                    rows += 1
                    if self.steps % dc.FRAME_EVERY_STEPS == 0:
                        dc.capture(self.env, self.windows)
                        dc.feed(policy, self.env, self.windows, prompt, self.model, self.steps, station=self.station)
                    self.steps += 1
            if calls >= budget_left and ended == "budget":
                ended = "run cap"
        finally:
            try:
                policy.close()
            except Exception:
                pass
        self.calls += calls
        verdict, why = self.observe()
        oracle = tasks.judge(self.env, ORACLE_TASK)  # scoring only, after the decision
        return verdict == "true", {"prompt": prompt, "calls": calls, "rows": rows, "ended": ended, "verdict": verdict,
                                   "why": why, "oracle": oracle["result"], "oracle_why": oracle["reason"]}

    def steps_run(self, steps, attempts, budget):
        """Runs a plan block; a failed step runs its handler. @return True when every step succeeded."""
        for s in steps:
            ok, rec = self.do(s, budget - self.calls)
            attempts.append(rec)
            if not ok:
                if "else" in s and self.calls < budget:
                    if not self.steps_run(s["else"], attempts, budget):
                        return False
                else:
                    return False
        return True


def main():
    path, out, seeds = sys.argv[1], Path(sys.argv[2]), [int(s) for s in sys.argv[3:]]
    task = load_task(path)
    guard()
    cfg = dc.settings()
    old = [json.loads(line) for line in out.read_text().splitlines()] if out.exists() else []
    done, spent = {r["seed"] for r in old}, sum(r["calls"] for r in old)
    for seed in seeds:
        if seed in done:
            continue
        if spent >= RUN_CAP:
            print("run cap reached")
            break
        run = Run(seed, cfg["DREAM_API_KEY"], cfg.get("DREAM_GATEWAY_URL", "https://api.dreamlabs.ai"))
        t0 = time.monotonic()
        attempts = []
        plan_ok = run.steps_run(task["steps"], attempts, RUN_CAP - spent)
        goal, goal_why = run.observe() if plan_ok else ("not checked", "a step failed")
        outcome = "SUCCEEDED" if plan_ok and goal == "true" else "FAILED"
        oracle = tasks.judge(run.env, ORACLE_TASK)  # scoring only
        rec = {"task": task["name"], "seed": seed, "outcome": outcome, "goal": goal, "goal_why": goal_why,
               "oracle_end": oracle["result"], "oracle_end_why": oracle["reason"],
               "false_success": outcome == "SUCCEEDED" and oracle["result"] != "success",
               "calls": run.calls, "wall_s": round(time.monotonic() - t0, 1), "attempts": attempts}
        spent += run.calls
        with out.open("a") as f:
            f.write(json.dumps(rec) + "\n")
        print("TRIAL", json.dumps({k: rec[k] for k in ("task", "seed", "outcome", "oracle_end", "calls")}), flush=True)
        run.env.close()


if __name__ == "__main__":
    main()
