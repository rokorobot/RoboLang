"""Command-line runner for the dimOS Unitree G1 simulation backend."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

from .executor import execute_task
from .scenes import SCENES


def _parse_bindings(bindings_file: Path | None, pairs: list[str]) -> tuple[str | None, dict[str, str]]:
    task_name: str | None = None
    bindings: dict[str, str] = {}
    if bindings_file is not None:
        raw = json.loads(bindings_file.read_text())
        task_name = raw.get("task")
        bindings.update(raw.get("bindings", {}))
    for item in pairs:
        if "=" not in item:
            raise SystemExit(f"invalid --bind {item!r}; expected PARAM=ENTITY")
        k, v = item.split("=", 1)
        bindings[k.strip()] = v.strip()
    return task_name, bindings


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run a RoboLang .rob task on the dimOS Unitree G1 MuJoCo backend.")
    parser.add_argument("task_file", type=Path, help="Path to the .rob file")
    parser.add_argument("--bindings", type=Path, default=None, help="JSON file with task and parameter bindings")
    parser.add_argument("--bind", action="append", default=[], help="Override binding PARAM=ENTITY")
    parser.add_argument("--task", default=None, help="Task name (overrides bindings JSON)")
    parser.add_argument("--scene", choices=sorted(SCENES), default="e_park_amr")
    parser.add_argument("--lcm-url", default="udpm://239.255.76.67:7672?ttl=0")
    parser.add_argument("--domain-id", default="robolang_dimos")
    parser.add_argument("--work-dir", type=Path, default=Path("/tmp/robolang-dimos-run"))
    parser.add_argument(
        "--naive-odom-approach",
        action="store_true",
        help="Fault test: walk by /odom instead of camera",
    )
    parser.add_argument("--save-image", type=Path, default=None)
    parser.add_argument("--out", type=Path, default=None, help="Write JSON run record to path")
    args = parser.parse_args(argv)

    file_task, bindings = _parse_bindings(args.bindings, args.bind)
    record = execute_task(
        args.task_file.read_text(),
        filename=str(args.task_file),
        bindings=bindings,
        scene_name=args.scene,
        task_name=args.task or file_task,
        naive_odom_approach=args.naive_odom_approach,
        save_image=args.save_image,
        work_dir=args.work_dir,
        lcm_url=args.lcm_url,
        domain_id=args.domain_id,
    )
    rendered = json.dumps(record, indent=2) + "\n"
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(rendered)
    sys.stdout.write(rendered)
    return 0 if record["verdict"] == "SUCCEEDED" else 1


if __name__ == "__main__":
    raise SystemExit(main())
