"""Phase 3 of the Isaac OS backend: the acceptance run (spec/isaac-backend-v0.1.md). On a GPU box set up by
scripts/box_setup.sh, with ROS 2 sourced and ROS_DOMAIN_ID, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST,
RMW_IMPLEMENTATION=rmw_fastrtps_cpp, ISAAC_ROOT and ROBOLANG_UNITREE_LIB set (scripts/phase3.sh does it):

    python -m robolang_isaac.phase3 --out phase3.json [--run-dir DIR] [--repeats 5] [--only NAME,NAME]

The G1 acceptance run (robolang_g1.phase4) with this backend under it: each run is a fresh stand-in
(`robolang_isaac.sim`, started `supported`), a fresh controller (`robolang_isaac.controller`: the start-up routine, then
`free`) and the task through `robolang_isaac.cli` as a separate process. The judge reads the oracle; the executor never
does. What runs:

* the walking family, `e_park_amr` and `e_pause_home`, `--repeats` counted runs each;
* the G1 failure cases that apply, on `e_park_amr` (the G1's run on `e_pick_place`, which this backend refuses):
  the camera covered (S517) and a push that makes the robot fall (S516);
* `e_pick_place` refused with S508 before any motion;
* the stop of V8: `e_park_amr` with a deadline that ends it mid-walk; the robot must be confirmed standing and still;
* RoboLang killed mid-walk: the /cmd_vel watchdog must stop the robot (H30);
* the controller killed while the robot stands: how long until it falls, measured (H30; nothing passes or fails).

The bar: at least 90% of the counted task runs SUCCEEDED, no false success, observed atoms agree with the oracle on
98%, and every other check passes. (Since phase 4 `e_pick_place` is no longer refused: `refuse_pick_place` is this
run's record, not a check to repeat.) A run that is not real-time valid does not count and is repeated (at most
`--retries` more). Resumable: every run writes DIR/<name>/result.json and is not run again.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from robolang_g1 import assets, harness, phase4, run_task
from robolang_g1.phase2 import PUSH_N, PUSH_S, _Push

from . import guard

FAMILY = ("e_park_amr", "e_pause_home")
ENABLE_TIMEOUT_S = 240.0
STOP_DEADLINE_S = 12.0  # V8: the deadline that ends e_park_amr while it walks (its move takes about a minute)
STILL_M = 0.05  # a robot that moved less than this in 2 s has stopped


def _env_path(name: str) -> str:
    value = os.environ.get(name)
    if not value:
        raise SystemExit(f"{name} is not set (scripts/phase3.sh sets it)")
    return value


class IsaacStandIn(harness.StandIn):
    """`robolang_isaac.sim` as a subprocess (the G1 harness's StandIn, another module)."""

    def __init__(self, site: str, run_dir: Path, stance: str = "supported", extra_args: list[str] | None = None):
        self.run_dir, self.oracle = run_dir, run_dir / "oracle.json"
        env = dict(os.environ)
        env.setdefault("MUJOCO_GL", "egl")
        self.log = open(run_dir / "standin.log", "w")
        self.proc = subprocess.Popen(
            [sys.executable, "-m", "robolang_isaac.sim", "--site", site, "--run-dir", str(run_dir),
             "--oracle", str(self.oracle), "--stance", stance, *(extra_args or [])], stdout=subprocess.PIPE,
            stderr=self.log, text=True, env=env)
        self.ready = None
        self.last_line = None


class IsaacSession(run_task.Session):
    """A stand-in, its controller and the oracle tail for one run. The controller is started after the stand-in and
    stopped after it (V8: while the robot stands, the controller is its balance)."""

    def __init__(self, scene, run_dir: Path, stance: str = "supported", test_hooks: bool = True,
                 standin_args: list[str] | None = None):
        self.run_dir = Path(run_dir)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        args = (["--test-hooks"] if test_hooks else []) + (standin_args or [])
        self.standin = IsaacStandIn(str(scene), self.run_dir, "supported", args)
        self.tail = None
        self.sim = None
        self.final = self.started = self.ready = None
        self.launcher: subprocess.Popen | None = None
        self.controller_record = self.run_dir / "controller.json"

    def __enter__(self) -> "IsaacSession":
        try:
            self.ready = self.standin.wait_ready()
            self.sim, _ = guard.require_simulation(timeout=30.0)
            self.tail = harness.OracleTail(self.standin.oracle)
            self.tail.start()
            self.tail.wait(lambda s: s["sim_time"] > 0, 30, "the oracle")
            self.started = self.sim.Status()[1]
            self.launcher = subprocess.Popen(
                [sys.executable, "-m", "robolang_isaac.controller",
                 "--exe", "build/wbc_g1_ros2/applications/wbc_g1_ros2/wbc_g1_ros2",
                 "--config-path", "applications/wbc_g1_ros2/config/wbc_g1_robolang_sim.yaml",
                 "--log", str(self.run_dir / "controller.log"), "--record", str(self.controller_record)],
                cwd=_env_path("ISAAC_ROOT"), stdout=open(self.run_dir / "launcher.log", "w"), stderr=subprocess.STDOUT)
            deadline = time.monotonic() + ENABLE_TIMEOUT_S
            while not self.controller_record.exists():
                if self.launcher.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"the controller did not enable the robot; see {self.run_dir}")
                time.sleep(0.5)
            if not json.loads(self.controller_record.read_text()).get("enabled"):
                raise RuntimeError(f"the controller did not enable the robot; see {self.controller_record}")
            time.sleep(3.0)  # the robot stands free a moment before the task
        except BaseException:
            self.stop()
            raise
        return self

    def _write_track(self, every_s: float = 0.2) -> None:
        """The pelvis track of the run (simulation time, position, heading quaternion, fallen, attached) every
        `every_s`, in run_dir/trajectory.jsonl: the evidence for a move that went astray (phase 4 development run)."""
        rows, next_t = [], -1.0
        for smp in list(self.tail.samples):
            if smp["sim_time"] >= next_t - 1e-6:
                next_t = smp["sim_time"] + every_s
                rows.append({"t": round(smp["sim_time"], 3), "pos": smp["pelvis"]["pos"], "quat": smp["pelvis"]["quat"],
                             "fallen": smp.get("fallen"), "attached": sorted(smp.get("attached") or {})})
        (self.run_dir / "trajectory.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))

    def controller_pid(self) -> int | None:
        try:
            return json.loads(self.controller_record.read_text()).get("pid")
        except (OSError, ValueError):
            return None

    def stop(self) -> dict | None:
        if self.tail is not None:
            self.tail.stop()
            self._write_track()
        if self.final is None:
            self.final = self.standin.stop()
        if self.launcher is not None and self.launcher.poll() is None:
            self.launcher.send_signal(signal.SIGTERM)  # it stops the controller now that the stand-in is gone
            try:
                self.launcher.wait(timeout=60)
            except subprocess.TimeoutExpired:
                self.launcher.kill()
        pid = self.controller_pid()
        if pid is not None:  # never leave a controller running into the next run (phase 2b: runs fell behind)
            try:
                os.kill(pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
        return self.final

    def run(self, rob, task, site, bind, out, *, stop_file=None, deadline_s=None, timeout=900.0, watch=None):
        cmd = [sys.executable, "-m", "robolang_isaac.cli", str(rob), "--task", task, "--site", str(site),
               "--out", str(out), "--controller-record", str(self.controller_record)]
        for name, value in bind.items():
            cmd += ["--bind", f"{name}={value}"]
        if stop_file is not None:
            cmd += ["--stop-file", str(stop_file)]
        if deadline_s is not None:
            cmd += ["--deadline-s", str(deadline_s)]
        log = Path(out).with_suffix(".log")
        with log.open("w") as fh:
            proc = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, env=dict(os.environ))
            t_end = time.monotonic() + timeout
            while proc.poll() is None:
                if time.monotonic() > t_end:
                    proc.kill()
                    break
                if watch is not None:
                    watch(proc)
                time.sleep(0.05)
        record = json.loads(Path(out).read_text()) if Path(out).exists() else None
        return proc.wait(), record, log.read_text()


def _xy(sample) -> tuple[float, float]:
    p = sample["pelvis"]["pos"]
    return float(p[0]), float(p[1])


def _moved(samples, seconds: float) -> float:
    """How far the pelvis moved over the last `seconds` of simulation time."""
    end = samples[-1]
    first = next(s for s in samples if s["sim_time"] >= end["sim_time"] - seconds)
    (x0, y0), (x1, y1) = _xy(first), _xy(end)
    return math.hypot(x1 - x0, y1 - y0)


def _when_walking(state: dict, s: IsaacSession, act) -> callable:
    """A watch that calls `act(proc)` 1.5 s after the robot has walked 0.3 m from where the task started (the Isaac
    stand-in's oracle has no velocity command to trigger on: the command goes to the controller)."""

    def watch(proc):
        t = s.tail.latest()
        if "start" not in state:
            state["start"] = _xy(t)
        if "t" not in state and math.dist(_xy(t), state["start"]) > 0.3:
            state["t"] = t["sim_time"]
        if "t" in state and t["sim_time"] > state["t"] + 1.5 and "acted" not in state:
            state["acted"] = t["sim_time"]
            act(proc)

    return watch


def _push_when_walking(state: dict):
    def make(s):
        pusher: list = []

        def act(_proc):
            pusher.append(_Push())
            state["push_reply"] = pusher[0].push(PUSH_N, PUSH_S)[0]

        return _when_walking(state, s, act)

    return make


def _cached(ctx, name: str, fn) -> dict:
    cache = ctx.dir / name / "result.json"
    if cache.exists():
        return json.loads(cache.read_text())
    try:
        result = fn()
    except Exception as exc:  # a harness error must not stop the report
        import traceback

        result = {"name": name, "pass": False, "harness_error": f"{type(exc).__name__}: {exc}",
                  "trace": traceback.format_exc()}
    cache.parent.mkdir(parents=True, exist_ok=True)
    cache.write_text(json.dumps(result, indent=1, default=str))
    return result


def _park(ctx, name: str, *, before=None, watch=None, deadline_s=None, after_s: float = 0.0):
    """One e_park_amr run on a fresh session: (status, record, oracle samples, realtime, controller log)."""
    built = ctx.scene("e_park_amr")
    site_path, world_path = ctx.paths("e_park_amr")
    with IsaacSession(world_path, ctx.dir / name) as s:
        if before is not None:
            before(s)
        status, rec, _ = s.run(built["source"], built["task"], site_path, built["bind"], ctx.dir / name / "record.json",
                               deadline_s=deadline_s, watch=watch(s) if watch else None)
        time.sleep(after_s)
        samples = list(s.tail.samples)
        log = (ctx.dir / name / "controller.log").read_text(errors="replace")
    return status, rec, samples, phase4.realtime_of(s), log


def case_camera_covered(ctx) -> dict:
    """The head camera covered before e_park_amr starts: FAILED S517 (the station marker is never seen)."""

    def cover(s):
        s.sim.CoverCamera(True)
        time.sleep(1.0)

    status, rec, samples, rt, _ = _park(ctx, "fail_camera_covered", before=cover)
    code = (rec or {}).get("failure") and rec["failure"]["code"]
    return {"name": "fail_camera_covered", "expected": "S517", "state": rec and rec["state"],
            "failure": rec and rec["failure"], "exit": status, "realtime": rt,
            "pass": bool(rec and rec["state"] == "FAILED" and code == "S517" and status != 0)}


def case_push_fall(ctx) -> dict:
    """A push on the torso 1.5 s into e_park_amr's walk: FAILED S516, the robot on the floor, and the record's stop
    `no_further_command`. (The G1 rule "no command after the fall" counts the stand-in's channels; here `rt/lowcmd` is
    the controller's own and goes on after a fall, and RoboLang's Twist is not seen by the stand-in: its zero after
    a fall is in the robot's unit tests.)"""
    state: dict = {}
    status, rec, samples, rt, _ = _park(ctx, "fail_push_fall", watch=_push_when_walking(state), after_s=2.0)
    code = (rec or {}).get("failure") and rec["failure"]["code"]
    stop = (rec or {}).get("stop") or {}
    fallen = bool(samples and samples[-1].get("fallen"))
    return {"name": "fail_push_fall", "expected": "S516", "state": rec and rec["state"],
            "failure": rec and rec["failure"], "trigger": state, "fallen_per_oracle": fallen,
            "stop_kind": stop.get("kind"), "realtime": rt,
            "pass": bool(rec and rec["state"] == "FAILED" and code == "S516" and fallen
                         and stop.get("kind") == "no_further_command")}


def check_refusal(ctx) -> dict:
    """e_pick_place: S508 before any motion: the pelvis moves under 2 cm from the task's start to its end (measured
    from the start of the task, not of the session: the release from `supported` moves the robot a little)."""
    built = ctx.scene("e_pick_place")
    site_path, world_path = ctx.paths("e_pick_place")
    with IsaacSession(world_path, ctx.dir / "refuse_pick_place") as s:
        start = s.tail.latest()
        _, rec, _ = s.run(built["source"], built["task"], site_path, built["bind"],
                          ctx.dir / "refuse_pick_place" / "record.json")
        time.sleep(1.0)
        end = s.tail.latest()
    moved = math.dist(_xy(start), _xy(end))
    code = (rec or {}).get("failure") and rec["failure"]["code"]
    return {"name": "refuse_pick_place", "state": rec and rec["state"], "code": code, "moved_m": round(moved, 4),
            "pass": bool(rec and rec["state"] == "FAILED" and code == "S508" and moved < 0.02),
            "realtime": phase4.realtime_of(s)}


def check_stop(ctx) -> dict:
    """V8: a deadline ends e_park_amr while it walks. The record's stop must be confirmed (standing and still), the
    robot must not fall, and it must have stopped (under STILL_M in the last 2 s)."""
    _, rec, samples, rt, _ = _park(ctx, "stop_v8", deadline_s=STOP_DEADLINE_S, after_s=3.0)
    stop = (rec or {}).get("stop") or {}
    confirmed = bool((stop.get("confirmation") or {}).get("confirmed"))
    moved, fallen = _moved(samples, 2.0), bool(samples[-1].get("fallen"))
    return {"name": "stop_v8", "state": rec and rec["state"], "failure": rec and rec["failure"], "stop": stop,
            "moved_last_2s_m": round(moved, 3), "fallen": fallen, "realtime": rt,
            "pass": bool(rec and rec["state"] == "FAILED" and confirmed and not fallen and moved < STILL_M)}


def check_kill_robolang(ctx) -> dict:
    """RoboLang killed (SIGKILL) 1.5 s into a walk: no zero velocity is sent, so the /cmd_vel watchdog must stop the
    robot. Passes when it moved under STILL_M in the last 2 s of the 4 s after the kill and did not fall."""
    state: dict = {}

    def watch(s):
        return _when_walking(state, s, lambda proc: proc.send_signal(signal.SIGKILL))

    _, _, samples, rt, log = _park(ctx, "kill_robolang", watch=watch, after_s=4.0)
    moved, fallen = _moved(samples, 2.0), bool(samples[-1].get("fallen"))
    return {"name": "kill_robolang", "killed_at": state.get("acted"), "moved_last_2s_m": round(moved, 3),
            "fallen": fallen, "watchdog_zeroed": "the watchdog sends zero velocity" in log, "realtime": rt,
            "pass": bool(state.get("acted") and not fallen and moved < STILL_M)}


def measure_kill_controller(ctx) -> dict:
    """H30: the controller killed (SIGKILL) while the robot stands. Measured, not judged: when it falls."""
    _, world_path = ctx.paths("e_park_amr")
    with IsaacSession(world_path, ctx.dir / "kill_controller") as s:
        time.sleep(5.0)
        pid = s.controller_pid()
        killed_at = s.tail.latest()["sim_time"]
        os.kill(pid, signal.SIGKILL)
        time.sleep(8.0)
        final = s.tail.latest()
    fell_at = final.get("fell_at")
    return {"name": "kill_controller", "killed_at": killed_at, "fell_at": fell_at,
            "fell_after_s": None if fell_at is None else round(fell_at - killed_at, 2), "fallen": final.get("fallen"),
            "pelvis_end": final["pelvis"]["pos"], "pass": True}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="RoboLang Isaac OS backend phase 3: the acceptance run")
    ap.add_argument("--out", default="phase3.json")
    ap.add_argument("--run-dir")
    ap.add_argument("--repeats", type=int, default=5)
    ap.add_argument("--retries", type=int, default=3, help="extra runs of a task for runs that fell behind real time")
    ap.add_argument("--only", default="", help="development: comma list of tasks, cases and checks to run")
    args = ap.parse_args(argv)
    phase4.Session = IsaacSession  # every G1 phase 4 run below starts this backend's stand-in and controller
    out = Path(args.out)
    ctx = phase4.Ctx(Path(args.run_dir) if args.run_dir else out.with_suffix(".run"), "supported")
    ctx.dir.mkdir(parents=True, exist_ok=True)
    only = set(filter(None, args.only.split(",")))
    result: dict = {"versions": assets.versions(), "tasks": {}, "cases": {}, "checks": {}}
    t0 = time.perf_counter()

    def write():
        result["elapsed_s"] = round(time.perf_counter() - t0, 1)
        out.write_text(json.dumps(result, indent=1, default=str))

    for task in FAMILY:
        if only and task not in only:
            continue
        runs = result["tasks"].setdefault(task, [])
        attempt = 0
        while sum(1 for r in runs if r.get("counts")) < args.repeats and attempt < args.repeats + args.retries:
            attempt += 1
            try:
                r = phase4.run_task(ctx, task, str(attempt))
            except Exception as exc:
                r = {"name": f"{task}_{attempt}", "task": task, "succeeded": False, "counts": False, "atoms": [],
                     "false_success": False, "harness_error": f"{type(exc).__name__}: {exc}"}
            runs.append(r)
            mark = "SUCCEEDED" if r["succeeded"] else f"{r.get('state')} {(r.get('failure') or {}).get('code')}"
            print(f"{r['name']}: {mark}{'' if r.get('counts') else '  (not counted)'}"
                  f"{'  FALSE SUCCESS' if r.get('false_success') else ''}  ({r.get('wall_s')} s)", flush=True)
            write()
    for case, fn in (("fail_camera_covered", case_camera_covered), ("fail_push_fall", case_push_fall)):
        if only and case not in only:
            continue
        c = _cached(ctx, case, lambda fn=fn: fn(ctx))
        result["cases"][case] = c
        print(f"{case}: {'pass' if c.get('pass') else 'FAIL'}  ({c.get('state')} "
              f"{(c.get('failure') or {}).get('code')}, expected {c.get('expected')})", flush=True)
        write()
    for name, fn in (("refuse_pick_place", check_refusal), ("stop_v8", check_stop),
                     ("kill_robolang", check_kill_robolang), ("kill_controller", measure_kill_controller)):
        if only and name not in only:
            continue
        c = _cached(ctx, name, lambda fn=fn: fn(ctx))
        result["checks"][name] = c
        print(f"{name}: {'pass' if c.get('pass') else 'FAIL'}  "
              f"{ {k: v for k, v in c.items() if k not in ('trace', 'stop', 'realtime', 'failure')} }", flush=True)
        write()

    counted = [r for runs in result["tasks"].values() for r in runs if r.get("counts")]
    rows = [a for r in counted for a in r.get("atoms", [])]
    decided = rows  # (as the G1 judge: every atom the oracle decides, unknown verdicts count against)
    agree = sum(1 for a in decided if a["verdict"] == str(a["truth"]).lower())
    succeeded = sum(1 for r in counted if r["succeeded"])
    false_successes = [r["name"] for runs in result["tasks"].values() for r in runs if r.get("false_success")]
    bar = {
        "runs_counted": len(counted),
        "succeeded": succeeded,
        "success_rate": round(succeeded / len(counted), 3) if counted else None,
        "agreement": round(agree / len(decided), 3) if decided else None,
        "false_successes": false_successes,
        "cases_pass": all(c.get("pass") for c in result["cases"].values()),
        "checks_pass": all(c.get("pass") for c in result["checks"].values()),
    }
    bar["pass"] = bool(
        not only and counted and len(counted) >= args.repeats * len(FAMILY)
        and bar["success_rate"] >= phase4.SUCCESS_MIN and not false_successes
        and (bar["agreement"] is None or bar["agreement"] >= phase4.AGREEMENT_MIN)
        and bar["cases_pass"] and bar["checks_pass"]
    )
    result["bar"] = bar
    write()
    print(f"go: {bar['pass']}  {json.dumps(bar)}; wrote {out}", flush=True)
    return 0 if bar["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
