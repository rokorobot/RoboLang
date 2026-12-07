"""Run one validated task on the G1 under the Isaac OS controller, against a stand-in and a controller that are running.

    python -m robolang_isaac.cli FILE.rob --task NAME --site SITE.json --bind P=ID ... --out record.json
        [--stop-file F] [--deadline-s S] [--head-dir DIR] [--controller-record FILE]

As `robolang_g1.cli` (same arguments, exit codes and record), with this backend's robot and refusals: `grasp` and
`place` are refused with S508 before any motion. The environment must confine ROS 2 (`ROS_DOMAIN_ID` set and not 0,
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) and the guard checks it before any ROS 2 node exists (S501).
`--controller-record` is the launcher's record (`robolang_isaac.controller`), kept in the run record as readiness.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from robolang import ir
from robolang.diagnostics import RoboLangError
from robolang_g1 import site as site_mod
from robolang_g1.cli import EXIT_FAILED, EXIT_SUCCEEDED, EXIT_UNKNOWN, EXIT_USAGE, _json_default, refusal_record
from robolang_g1.executor import BackendFailure, Stop

from .executor import execute, mark


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("source", help="validated .rob source")
    ap.add_argument("--task", required=True)
    ap.add_argument("--site", required=True)
    ap.add_argument("--bind", action="append", default=[], metavar="NAME=ID")
    ap.add_argument("--out", required=True)
    ap.add_argument("--deadline-s", type=float, metavar="S",
                    help="stop the run S seconds of simulation time after the guard passes (S512, decision 0038 P7)")
    ap.add_argument("--stop-file", metavar="PATH",
                    help="stop the run when PATH holds 'cancel' (S511) or 'revoke' (S513), even during a motion")
    ap.add_argument("--head-dir", help="the head camera's frame directory, if the stand-in does not report it")
    ap.add_argument("--controller-record", metavar="FILE", help="the launcher's record, kept as readiness")
    args = ap.parse_args(argv)
    try:
        compiled = ir.compile_source(Path(args.source).read_text(encoding="utf-8"), args.source).ir
        bindings: dict[str, str] = {}
        for item in args.bind:
            name, _, value = item.partition("=")
            if not name or not value or name in bindings:
                raise BackendFailure("S507", "--bind must be NAME=ID, with unique names")
            bindings[name] = value
        readiness = None
        if args.controller_record:
            readiness = json.loads(Path(args.controller_record).read_text(encoding="utf-8"))
        if compiled.mission(args.task) is not None:
            record = mark(refusal_record(
                args.task, bindings,
                BackendFailure("S514", f"{args.task!r} is a mission: a mission runs on the planner's side and this "
                                       "backend is sent tasks only, one task run at a time (RoboLang 2.0, decision "
                                       "0041 M8)")), readiness)
        else:
            task = compiled.task(args.task)
            if task is None:
                raise BackendFailure("S507", f"unknown task {args.task!r}")
            if args.deadline_s is not None and args.deadline_s <= 0:
                raise BackendFailure("S507", "--deadline-s must be greater than zero")
            try:
                site = site_mod.load_site(args.site)
            except (OSError, ValueError) as exc:
                raise BackendFailure("S507", f"cannot read the site: {exc}") from exc
            after = None if args.deadline_s is None else int(args.deadline_s * 1000)
            stop = Stop(stop_file=args.stop_file, after_ms=after) if after is not None or args.stop_file else None
            from .ops import IsaacOperations  # DDS and the SDK are imported only for a valid task and site

            ops = IsaacOperations(site, stop, args.head_dir)
            record = execute(task, bindings, site, ops, stop, readiness)
    except RoboLangError as exc:
        for diagnostic in exc.diagnostics:
            print(diagnostic.format(), file=sys.stderr)
        return EXIT_USAGE
    except (OSError, ValueError) as exc:
        print(f"S507: file error: {exc}", file=sys.stderr)
        return EXIT_USAGE
    except BackendFailure as exc:
        print(f"{exc.code}: {exc.message}", file=sys.stderr)
        return EXIT_USAGE
    Path(args.out).write_text(json.dumps(record, indent=2, default=_json_default) + "\n", encoding="utf-8")
    if record["state"] == "SUCCEEDED":
        return EXIT_SUCCEEDED
    failure = record["failure"]
    print(f"{failure['code']}: {failure['message']}", file=sys.stderr)
    if failure["code"] == "S302":
        return EXIT_UNKNOWN
    confirmation = (record.get("stop") or {}).get("confirmation")
    if confirmation is not None and not confirmation.get("confirmed") and failure["code"] != "S516":
        print("warning: the robot was not confirmed standing and still after the stop; check the cell", file=sys.stderr)
    return EXIT_FAILED


if __name__ == "__main__":
    sys.exit(main())
