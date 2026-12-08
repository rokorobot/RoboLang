"""
RL-DATA-01 pilot runner: fixture -> candidate .rob -> compile_source -> symbolic simulation -> report.

    PYTHONPATH=src python -m research.egoverse.run_pilot            # writes research/egoverse/outputs/
    PYTHONPATH=src python -m research.egoverse.run_pilot --check    # fails if outputs are stale

Offline and deterministic. Verification levels per episode:

  compiled   the candidate passed lex, parse and static validation (`compile_source`)
  verified   it also ran SUCCEEDED in the symbolic simulation against a world built from the
             demonstration's own initial state (the goal held; not a physical test)
"""
from __future__ import annotations

import argparse
import collections
import dataclasses
import json
import sys
from pathlib import Path

from robolang.diagnostics import RoboLangError
from robolang.ir import compile_source
from robolang.sim import WorldError, load_world
from robolang.sim import run as simulate

from .extract import extract

HERE = Path(__file__).resolve().parent
FIXTURE = HERE / "fixtures" / "abc_pilot.json"
OUT = HERE / "outputs"


def evaluate(episode: dict) -> dict:
    cand = extract(episode)
    result = {
        "episode_hash": episode["episode_hash"], "task": episode["task"], "license": episode["license"],
        "source": episode["source"], "task_name": cand.task_name, "spans": len(episode["annotations"]),
        "objects": cand.objects, "locations": cand.locations, "actions": cand.actions,
        "compiled": False, "verified": False, "diagnostics": [], "sim_state": None, "sim_failure": None,
        "flags": cand.flags, "evidence": [dataclasses.asdict(e) for e in cand.evidence],
    }
    if not cand.emitted:
        return result | {"diagnostics": ["no program emitted"]}, cand
    try:
        compiled = compile_source(cand.source, f"{cand.task_name}.rob")
    except RoboLangError as err:
        return result | {"diagnostics": [str(d) for d in err.diagnostics]}, cand
    result["compiled"] = True
    task = compiled.ir.tasks[0]
    try:
        world = load_world(json.dumps(cand.world).encode(), "world.json", task)
    except WorldError as err:
        return result | {"diagnostics": [f"world: {err}"]}, cand
    run = simulate(task, world)
    result["sim_state"] = run.state
    if run.failure:
        f = run.failure
        result["sim_failure"] = f"{f.code}: {f.phase} step={f.step} pre={f.precondition}"
    result["verified"] = run.state == "SUCCEEDED"
    return result, cand


def generalize(results: list[dict], fixture: dict) -> dict:
    """Cross-demonstration summary per task: what is common, what varies."""
    by_task = collections.defaultdict(list)
    eps = {e["episode_hash"]: e for e in fixture["episodes"]}
    for r in results:
        by_task[r["task"]].append(r)
    out = {}
    for task, rs in by_task.items():
        cls = collections.Counter(e["classification"] for r in rs for e in r["evidence"] if e["kind"] != "goal")
        ops = collections.Counter(e["text"].split()[0] for r in rs for e in r["evidence"] if e["kind"] == "stmt")
        skeletons = collections.Counter()
        for r in rs:
            seq = [e["text"].split()[0] for e in r["evidence"]
                   if e["kind"] == "stmt" and not e["text"].startswith("move ")]
            collapsed = [op for k, op in enumerate(seq) if k == 0 or op != seq[k - 1]]
            skeletons[" ".join(collapsed)] += 1
        objs = collections.Counter(o.rstrip("_0123456789") for r in rs for o in r["objects"])
        out[task] = {
            "episodes": len(rs),
            "compiled": sum(r["compiled"] for r in rs),
            "verified": sum(r["verified"] for r in rs),
            "spans": sum(r["spans"] for r in rs),
            "spans_unsupported": cls["unsupported"],
            "spans_excluded": cls["excluded"],
            "statements": sum(ops.values()),
            "statements_observed": sum(1 for r in rs for e in r["evidence"]
                                       if e["kind"] == "stmt" and e["classification"] == "observed"),
            "statements_inferred": sum(1 for r in rs for e in r["evidence"]
                                       if e["kind"] == "stmt" and e["classification"] == "inferred"),
            "operations": dict(ops.most_common()),
            "object_classes": dict(objs.most_common()),
            "instances_per_episode": sorted(len(r["objects"]) for r in rs),
            "distinct_skeletons": len(skeletons),
            "frames_total": sum(eps[r["episode_hash"]]["num_frames"] for r in rs),
            "failures": dict(collections.Counter((r["sim_failure"] or r["diagnostics"][0] if r["diagnostics"] else
                                                  r["sim_failure"] or "").split(":")[0]
                                                 for r in rs if not r["verified"])),
        }
    return out


def build(fixture_path: Path = FIXTURE) -> tuple[dict[str, str], dict]:
    fixture = json.loads(fixture_path.read_text())
    files: dict[str, str] = {}
    results = []
    for ep in fixture["episodes"]:
        result, cand = evaluate(ep)
        results.append(result)
        if cand.emitted:
            files[f"rob/{cand.task_name}.rob"] = cand.source
    summary = {"fixture": fixture_path.name, "episodes": len(results),
               "compiled": sum(r["compiled"] for r in results), "verified": sum(r["verified"] for r in results),
               "by_task": generalize(results, fixture)}
    # One episode per line: diffable per episode, a third of the size of an indented file.
    files["results.json"] = (json.dumps({"summary": summary}, indent=1)[:-2] + ',\n "episodes": [\n'
                             + ",\n".join(json.dumps(r, separators=(",", ":")) for r in results) + "\n ]\n}\n")
    return files, summary


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="fail if committed outputs differ")
    args = ap.parse_args()
    files, summary = build()
    stale = [p for p, text in files.items() if not (OUT / p).exists() or (OUT / p).read_text() != text]
    extra = [str(p.relative_to(OUT)) for p in OUT.rglob("*.rob") if str(p.relative_to(OUT)) not in files] \
        if OUT.exists() else []
    if args.check:
        if stale or extra:
            print("stale outputs:", stale + extra, file=sys.stderr)
            return 1
    else:
        for p in extra:
            (OUT / p).unlink()
        for p, text in files.items():
            (OUT / p).parent.mkdir(parents=True, exist_ok=True)
            (OUT / p).write_text(text)
    print(json.dumps({k: v for k, v in summary.items() if k != "by_task"}))
    for task, s in summary["by_task"].items():
        print(f"  {task}: compiled {s['compiled']}/{s['episodes']}, verified {s['verified']}/{s['episodes']}, "
              f"failures {s['failures']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
