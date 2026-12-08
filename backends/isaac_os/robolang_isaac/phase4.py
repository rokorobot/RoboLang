"""Phase 4 of the Isaac OS backend: `grasp` and `place` (spec/isaac-backend-v0.1.md, "Phase 4"). On a GPU box set up by
scripts/box_setup.sh, in the environment scripts/phase4.sh sets:

    python -m robolang_isaac.phase4 --out phase4.json [--run-dir DIR] [--repeats 3] [--only NAME,NAME]

The G1 backend's acceptance run (robolang_g1.phase4: its 14 tasks, its failure cases and its bar) with this backend
under it, as phase 3 did for walking: every run is a fresh stand-in and controller (`IsaacSession`), the task through
`robolang_isaac.cli`. What runs:

* the G1 family, `--repeats` counted runs of each task (a run that is not real-time valid does not count and is
  repeated, at most `--retries` more);
* the G1 failure cases on `e_pick_place` (the object absent or moved: S506; the place out of reach: S502; the camera
  covered: S517), judged by the G1 rules: an arm command is an `rt/lowcmd` carrying RoboLang's arm targets (the
  stand-in counts it, `robolang_isaac.sim`); the push that makes the robot fall (S516) is phase 3's case;
* the V8 stop mid-walk and RoboLang killed mid-walk (phase 3's checks), and RoboLang killed while it carries the box:
  the watchdog stops the walk, the graph holds the arm (V8), and the box stays in the hand.

The bar is the G1 bar (`robolang_g1.phase4.judge`: 90% of the counted runs SUCCEEDED, 98% of the atoms agree with the
oracle, no false success, every failure case FAILED with its code) and every check passes. Development (`--only`,
`--repeats 1`) never passes the bar. Resumable: every run writes DIR/<name>/result.json and is not run again.
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

from robolang_g1 import assets, phase4, scenes

from .phase3 import (
    STILL_M,
    IsaacSession,
    _cached,
    _moved,
    _xy,
    case_push_fall,
    check_kill_robolang,
    check_stop,
)

# Tasks that leave this backend's family, and why (the owner's decision, 2026-12-08: "b, as recommended").
LEFT_OUT = {
    "w_pick_from_table": "its place needs the waist lean (S502 without it), and the waist is the WBC's: blending the "
                         "waist pitch would move the centre of mass under the WBC's policy (docs/evidence/"
                         "isaac-backend-phase4-dev.md)",
}
G1_CASES = ("fail_object_absent", "fail_object_moved", "fail_out_of_reach", "fail_camera_covered")


def _when_carrying(state: dict, s: IsaacSession, act) -> callable:
    """A watch that calls `act(proc)` 1.5 s after the robot, holding an object, has walked 0.3 m from where it held it
    first (the oracle's `attached`: the stand-in welds a grasped object to the hand)."""

    def watch(proc):
        t = s.tail.latest()
        if "start" not in state and t.get("attached"):
            state["start"], state["object"] = _xy(t), sorted(t["attached"])[0]
        if "start" in state and "t" not in state and math.dist(_xy(t), state["start"]) > 0.3:
            state["t"] = t["sim_time"]
        if "t" in state and t["sim_time"] > state["t"] + 1.5 and "acted" not in state:
            state["acted"] = t["sim_time"]
            act(proc)

    return watch


def check_kill_robolang_carrying(ctx) -> dict:
    """RoboLang killed (SIGKILL) while e_pick_place carries the box to its destination: the /cmd_vel watchdog stops
    the walk, the graph keeps the last arm targets (V8: arms held), so the robot stands still, upright, the box in its
    hand. Passes when it moved under STILL_M in the last 2 s of the 5 s after the kill, did not fall, and the box is
    still attached."""
    state: dict = {}
    built = ctx.scene("e_pick_place")
    site_path, world_path = ctx.paths("e_pick_place")
    name = "kill_robolang_carrying"
    with IsaacSession(world_path, ctx.dir / name) as s:
        watch = _when_carrying(state, s, lambda proc: proc.send_signal(signal.SIGKILL))
        s.run(built["source"], built["task"], site_path, built["bind"], ctx.dir / name / "record.json", watch=watch)
        time.sleep(5.0)
        samples = list(s.tail.samples)
    realtime = phase4.realtime_of(s)  # (after the session: the stand-in's final status)
    final = samples[-1]
    held = state.get("object") in (final.get("attached") or {})
    moved, fallen = _moved(samples, 2.0), bool(final.get("fallen"))
    return {"name": name, "killed_at": state.get("acted"), "object": state.get("object"), "still_held": held,
            "moved_last_2s_m": round(moved, 3), "fallen": fallen, "realtime": realtime,
            "pass": bool(state.get("acted") and held and not fallen and moved < STILL_M)}


CHECKS = (("stop_v8", check_stop), ("kill_robolang", check_kill_robolang),
          ("kill_robolang_carrying", check_kill_robolang_carrying))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="RoboLang Isaac OS backend phase 4: grasp and place")
    ap.add_argument("--out", default="phase4.json")
    ap.add_argument("--run-dir")
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--retries", type=int, default=2, help="extra runs of a task for runs that fell behind real time")
    ap.add_argument("--only", default="", help="development: comma list of tasks, cases and checks to run")
    args = ap.parse_args(argv)
    phase4.Session = IsaacSession  # every G1 run below starts this backend's stand-in and controller
    out = Path(args.out)
    ctx = phase4.Ctx(Path(args.run_dir) if args.run_dir else out.with_suffix(".run"), "supported")
    ctx.dir.mkdir(parents=True, exist_ok=True)
    only = set(filter(None, args.only.split(",")))
    family = [t for t in scenes.TASKS if t not in LEFT_OUT]
    result: dict = {"versions": assets.versions(), "left_out": LEFT_OUT, "visibility": {}, "tasks": {}, "cases": {},
                    "checks": {}}
    t0 = time.perf_counter()

    def write():
        result["bar"] = bar(result, family, args.repeats, only)
        result["elapsed_s"] = round(time.perf_counter() - t0, 1)
        out.write_text(json.dumps(result, indent=1, default=str))

    for task in family:
        if only and task not in only:
            continue
        problems = scenes.check_visibility(ctx.scene(task))
        result["visibility"][task] = problems or "holds"
        if problems:
            print(f"{task}: the visibility rule does not hold: {problems}", flush=True)
            continue
        runs = result["tasks"].setdefault(task, [])
        attempt = 0
        while sum(1 for r in runs if r.get("counts")) < args.repeats and attempt < args.repeats + args.retries:
            attempt += 1
            try:
                r = phase4.run_task(ctx, task, str(attempt))
            except Exception as exc:  # a harness error must not stop the report
                r = {"name": f"{task}_{attempt}", "task": task, "succeeded": False, "counts": False, "atoms": [],
                     "false_success": False, "state": None, "failure": None,
                     "harness_error": f"{type(exc).__name__}: {exc}"}
            runs.append(r)
            mark = "SUCCEEDED" if r["succeeded"] else f"{r.get('state')} {(r.get('failure') or {}).get('code')}"
            print(f"{r['name']}: {mark}{'' if r.get('counts') else '  (not counted)'}"
                  f"{'  FALSE SUCCESS' if r.get('false_success') else ''}  ({r.get('wall_s')} s)", flush=True)
            write()
    cases = [(c, lambda c=c: phase4.run_case(ctx, c)) for c in G1_CASES]
    cases.append(("fail_push_fall", lambda: case_push_fall(ctx)))
    for case, fn in cases:
        if only and case not in only:
            continue
        c = _cached(ctx, case, fn)
        c.setdefault("succeeded", c.get("state") == "SUCCEEDED")
        result["cases"][case] = c
        print(f"{case}: {'pass' if c.get('pass') else 'FAIL'}  ({c.get('state')} "
              f"{(c.get('failure') or {}).get('code')}, expected {c.get('expected')})", flush=True)
        write()
    for name, fn in CHECKS:
        if only and name not in only:
            continue
        c = _cached(ctx, name, lambda fn=fn: fn(ctx))
        result["checks"][name] = c
        print(f"{name}: {'pass' if c.get('pass') else 'FAIL'}  "
              f"{ {k: v for k, v in c.items() if k not in ('trace', 'stop', 'realtime', 'failure')} }", flush=True)
        write()
    write()
    b = result["bar"]
    print(f"go: {b['pass']}  {json.dumps({k: b[k] for k in ('runs_counted', 'succeeded', 'success_rate', 'agreement', 'false_successes', 'failure_cases_pass', 'checks_pass')})}; wrote {out}", flush=True)  # noqa: E501
    return 0 if b["pass"] else 1


def bar(result: dict, family: list[str], repeats: int, only: set[str]) -> dict:
    """The G1 bar over the tasks and cases, and every check passing. Development runs (`only`) never pass."""
    b = phase4.judge(result["tasks"], result["cases"], family, repeats)
    b["checks_pass"] = len(result["checks"]) == len(CHECKS) and all(c.get("pass") for c in result["checks"].values())
    b["pass"] = bool(b["pass"] and b["checks_pass"] and not only)
    return b


if __name__ == "__main__":
    sys.exit(main())
