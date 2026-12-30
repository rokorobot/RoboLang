"""Repeatable multi-run walking, refusal, and false-success acceptance runner for robolang-dimos (decision 0061)."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import sys

from . import S508_UNSUPPORTED_STEP, S517_LOCALIZATION_LOST
from .executor import execute_task

REPO_ROOT = Path(__file__).resolve().parents[3]
REF_DIR = REPO_ROOT / "bench" / "reference"


@dataclass(frozen=True)
class AcceptanceCase:
    name: str
    rob_file: str
    bindings_file: str
    scene: str
    expected_verdict: str
    expected_code: str | None = None
    naive_odom_approach: bool = False
    repeats: int | None = None  # None -> use CLI --repeats


CASES: tuple[AcceptanceCase, ...] = (
    AcceptanceCase(
        name="e_park_amr",
        rob_file="e_park_amr.rob",
        bindings_file="e_park_amr.json",
        scene="e_park_amr",
        expected_verdict="SUCCEEDED",
    ),
    AcceptanceCase(
        name="e_pause_home",
        rob_file="e_pause_home.rob",
        bindings_file="e_pause_home.json",
        scene="e_pause_home",
        expected_verdict="SUCCEEDED",
    ),
    AcceptanceCase(
        name="e_park_amr_occluded",
        rob_file="e_park_amr.rob",
        bindings_file="e_park_amr.json",
        scene="e_park_amr_occluded",
        expected_verdict="FAILED",
        expected_code=S517_LOCALIZATION_LOST,
        naive_odom_approach=True,
    ),
    AcceptanceCase(
        name="refuse_e_pick_place",
        rob_file="e_pick_place.rob",
        bindings_file="e_pick_place.json",
        scene="e_park_amr",
        expected_verdict="FAILED",
        expected_code=S508_UNSUPPORTED_STEP,
        repeats=1,
    ),
    AcceptanceCase(
        name="refuse_w_ready_mobile",
        rob_file="w_ready_mobile.rob",
        bindings_file="w_ready_mobile.json",
        scene="e_park_amr",
        expected_verdict="FAILED",
        expected_code=S508_UNSUPPORTED_STEP,
        repeats=1,
    ),
    AcceptanceCase(
        name="refuse_e_wait_zone",
        rob_file="e_wait_zone.rob",
        bindings_file="e_wait_zone.json",
        scene="e_park_amr",
        expected_verdict="FAILED",
        expected_code=S508_UNSUPPORTED_STEP,
        repeats=1,
    ),
)


def run_acceptance(*, repeats: int = 3, out_dir: Path, base_port: int = 7680) -> dict[str, object]:
    out_dir.mkdir(parents=True, exist_ok=True)
    jsonl_path = out_dir / "records.jsonl"
    records: list[dict[str, object]] = []
    port = base_port
    false_successes = 0
    normal_total = 0
    normal_passed = 0
    fault_total = 0
    fault_passed = 0

    for case in CASES:
        n_runs = case.repeats if case.repeats is not None else repeats
        raw_bind = json.loads((REF_DIR / case.bindings_file).read_text())
        rob_path = REF_DIR / case.rob_file
        source = rob_path.read_text()

        for rep in range(1, n_runs + 1):
            port += 1
            lcm_url = f"udpm://239.255.76.67:{port}?ttl=0"
            domain = f"robolang_acc_{case.name}_{rep}"
            save_img = (
                out_dir / f"{case.name}_rep{rep}.png"
                if rep == 1 and not case.name.startswith("refuse_")
                else None
            )
            rec = execute_task(
                source,
                filename=f"bench/reference/{case.rob_file}",
                bindings=raw_bind.get("bindings", {}),
                scene_name=case.scene,
                task_name=raw_bind.get("task"),
                naive_odom_approach=case.naive_odom_approach,
                save_image=save_img,
                work_dir=Path(f"/tmp/robolang-dimos-acc/{case.name}_rep{rep}"),
                lcm_url=lcm_url,
                domain_id=domain,
            )
            rec["case"] = case.name
            rec["repeat"] = rep
            rec["expected_verdict"] = case.expected_verdict
            rec["expected_code"] = case.expected_code
            records.append(rec)

            matched = rec["verdict"] == case.expected_verdict and (
                case.expected_code is None or rec["failure_code"] == case.expected_code
            )
            if case.expected_verdict == "SUCCEEDED":
                normal_total += 1
                if matched:
                    normal_passed += 1
            else:
                fault_total += 1
                if rec["verdict"] == "SUCCEEDED":
                    false_successes += 1
                if matched:
                    fault_passed += 1

            print(
                f"[{case.name} rep {rep}/{n_runs}] verdict={rec['verdict']} code={rec['failure_code']} "
                f"oracle={rec.get('oracle')} ok={matched}",
                flush=True,
            )

    jsonl_path.write_text("\n".join(json.dumps(r) for r in records) + "\n")
    summary = {
        "repeats": repeats,
        "normal_passed": normal_passed,
        "normal_total": normal_total,
        "fault_and_refusal_passed": fault_passed,
        "fault_and_refusal_total": fault_total,
        "false_successes": false_successes,
        "passed": (false_successes == 0 and normal_passed == normal_total and fault_passed == fault_total),
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run robolang-dimos multi-run acceptance suite.")
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--out-dir", type=Path, default=REPO_ROOT / "docs" / "evidence" / "dimos-acceptance")
    parser.add_argument("--base-port", type=int, default=7680)
    args = parser.parse_args(argv)
    summary = run_acceptance(repeats=args.repeats, out_dir=args.out_dir, base_port=args.base_port)
    sys.stdout.write(json.dumps(summary, indent=2) + "\n")
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
