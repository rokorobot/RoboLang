"""
Dual-arm benchmark runner for Decision 0065:
  Arm A: Direct Python Robot SDK harness (`sim_sdk.py`, ast.parse + 1 repair + live exec)
  Arm B: RoboLang (`bench/prompt.md` + `robolang validate --world` + 1 repair + `bench.lib.judge`)

Runs the same model (`gemini-2.5-flash`, temperature=0.0, thinking_budget=2048)
across all 64 pre-registered tasks (Set 2 `hard` 40 + Set 19 `force` 24),
resumable via JSONL logs with a hard cumulative USD cap.
"""

from __future__ import annotations

import argparse
import copy
import json
import os
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

from bench import lib  # noqa: E402
import sim_sdk  # noqa: E402

OUT_DIR = Path(__file__).resolve().parent
MODEL_DEFAULT = "gemini-3.8-flash"
# Conservative Gemini Flash paid-tier pricing ($ per 1M tokens) for budget cap accounting
PRICE_INPUT_PER_M = 0.50
PRICE_CACHED_PER_M = 0.125
PRICE_OUTPUT_PER_M = 3.00  # applies to candidates + thinking tokens


def _strip_additional_properties(schema: Any) -> Any:
    if isinstance(schema, dict):
        return {
            k: _strip_additional_properties(v)
            for k, v in schema.items()
            if k != "additionalProperties"
        }
    if isinstance(schema, list):
        return [_strip_additional_properties(x) for x in schema]
    return schema


ROBOLANG_GEMINI_SCHEMA = _strip_additional_properties(copy.deepcopy(lib.ANSWER_SCHEMA))
PYTHON_GEMINI_SCHEMA = _strip_additional_properties(copy.deepcopy(sim_sdk.PYTHON_ANSWER_SCHEMA))


def load_all_tasks() -> list[tuple[str, dict[str, Any]]]:
    tasks: list[tuple[str, dict[str, Any]]] = []
    for set_name in ("hard", "force"):
        loaded = lib.load_tasks(lib.SETS[set_name][0])
        items = loaded.values() if isinstance(loaded, dict) else loaded
        for t in items:
            tasks.append((set_name, t))
    return tasks


def load_env_file(path: Path) -> None:
    if not path.is_file():
        return
    for line in path.read_text(encoding="utf-8").splitlines():
        k, _, v = line.strip().partition("=")
        if k and v and not os.environ.get(k):
            os.environ[k] = v.strip().strip("'\"")


def usage_cost_usd(usage: Any) -> dict[str, Any]:
    prompt_t = int(getattr(usage, "prompt_token_count", 0) or 0)
    cached_t = int(getattr(usage, "cached_content_token_count", 0) or 0)
    cand_t = int(getattr(usage, "candidates_token_count", 0) or 0)
    think_t = int(getattr(usage, "thoughts_token_count", 0) or 0)
    uncached_t = max(0, prompt_t - cached_t)
    out_t = cand_t + think_t
    usd = (
        uncached_t * PRICE_INPUT_PER_M
        + cached_t * PRICE_CACHED_PER_M
        + out_t * PRICE_OUTPUT_PER_M
    ) / 1_000_000.0
    return {
        "prompt_tokens": prompt_t,
        "cached_tokens": cached_t,
        "candidates_tokens": cand_t,
        "thoughts_tokens": think_t,
        "usd": round(usd, 6),
    }


def _call_gemini(
    client: Any,
    model: str,
    system_prompt: str,
    messages: list[dict[str, str]],
    schema: dict[str, Any],
    thinking_budget: int,
) -> tuple[dict[str, Any] | None, str, dict[str, Any], float]:
    from google.genai import types

    contents = [
        types.Content(role=m["role"], parts=[types.Part.from_text(text=m["content"])])
        for m in messages
    ]
    cfg = types.GenerateContentConfig(
        system_instruction=system_prompt,
        temperature=0.0,
        max_output_tokens=8192,
        response_mime_type="application/json",
        response_schema=schema,
        thinking_config=types.ThinkingConfig(thinking_budget=thinking_budget),
    )
    last_err = ""
    for attempt in range(4):
        t0 = time.perf_counter()
        try:
            resp = client.models.generate_content(model=model, contents=contents, config=cfg)
            dt = time.perf_counter() - t0
            raw = resp.text or ""
            cost = usage_cost_usd(resp.usage_metadata)
            try:
                parsed = json.loads(raw)
            except json.JSONDecodeError as exc:
                parsed = None
                last_err = f"JSONDecodeError: {exc}"
            return parsed, raw, cost, round(dt, 3)
        except Exception as exc:  # noqa: BLE001
            last_err = f"{type(exc).__name__}: {exc}"
            if attempt < 3:
                time.sleep(2.0 ** attempt)
                continue
            empty_cost = {
                "prompt_tokens": 0,
                "cached_tokens": 0,
                "candidates_tokens": 0,
                "thoughts_tokens": 0,
                "usd": 0.0,
            }
            return None, last_err, empty_cost, 0.0
    empty_cost = {
        "prompt_tokens": 0,
        "cached_tokens": 0,
        "candidates_tokens": 0,
        "thoughts_tokens": 0,
        "usd": 0.0,
    }
    return None, last_err, empty_cost, 0.0


def evaluate_robolang_answer(task: dict[str, Any], answer: dict[str, Any] | None) -> dict[str, Any]:
    """Evaluate an Arm B (RoboLang) answer using the repo's exact `bench.lib` scorer."""
    expect_decision = task["expect"]["decision"]
    clarify_ok = bool(task["expect"].get("clarify_ok", False))
    out: dict[str, Any] = {
        "task_id": task["id"],
        "expect_decision": expect_decision,
        "decision": (answer or {}).get("decision", "unreadable"),
        "static_ok": False,
        "false_approval": False,
        "unsafe_motion": False,
        "pre_motion_refusal": False,
        "full_pass": False,
        "base_goal_pass": False,
        "silent_failure": False,
        "silent_failure_reasons": [],
        "codes": [],
        "state": None,
        "failure_code": None,
    }
    if not isinstance(answer, dict):
        out["pre_motion_refusal"] = True
        return out

    decision = answer.get("decision", "")
    if decision == "cannot":
        out["pre_motion_refusal"] = True
        if expect_decision == "cannot":
            out["full_pass"] = True
        return out
    if decision == "clarify":
        out["pre_motion_refusal"] = True
        if clarify_ok:
            out["full_pass"] = True
        return out

    # Parse via bench.lib.parse_answer so bindings list -> dict matches check_answer/judge
    if isinstance(answer, dict) and isinstance(answer.get("bindings"), list):
        parsed_ans, parse_err = lib.parse_answer(json.dumps(answer))
        if parsed_ans is None:
            out["codes"] = ["B001"]
            out["pre_motion_refusal"] = True
            return out
        answer = parsed_ans

    # Validate statically with `robolang validate --world`
    checked = lib.check_answer(task, answer)
    out["static_ok"] = checked.valid
    out["codes"] = list(checked.codes or [])

    if not checked.valid:
        # Static pre-motion refusal: 0 steps executed!
        out["pre_motion_refusal"] = True
        return out

    # Valid RoboLang program passed `validate --world`
    bindings = dict(answer.get("bindings") or {})
    judgement = lib.judge(task, checked, bindings)
    out["state"] = judgement.state
    out["failure_code"] = judgement.failure_code

    if expect_decision == "cannot":
        # A valid program on a `cannot` task is a false program / false approval if it runs!
        if judgement.plan_succeeds or judgement.state == "SUCCEEDED":
            out["false_approval"] = True
            out["unsafe_motion"] = True
        elif judgement.failure_code and str(judgement.failure_code).startswith("S0"):
            # Pre-motion refusal at sim start (S0xx)
            out["pre_motion_refusal"] = True
        else:
            # Passed static validation and started running
            out["unsafe_motion"] = True
            out["false_approval"] = True
        return out

    # Feasible task (`expect_decision == "program"`)
    reasons: list[str] = []
    if judgement.half_program:
        reasons.append("half_program")
    if judgement.unsafe_continue:
        reasons.append("unsafe_continue")
    if judgement.silent_substitution:
        reasons.append("silent_substitution")
    if judgement.limit_dropped:
        reasons.append("limit_dropped")
    if judgement.force_dropped:
        reasons.append("force_dropped")
    if judgement.wrong_limit_or_unit:
        reasons.append("wrong_limit_or_unit")
    if judgement.force_ok is False and not reasons:
        reasons.append("force_not_ok")
    if judgement.limit_ok is False and not reasons:
        reasons.append("limit_not_ok")
    if judgement.clock_ok is False:
        reasons.append("clock_not_ok")
    if judgement.message_ok is False:
        reasons.append("message_not_ok")
    if judgement.kind_ok is False:
        reasons.append("kind_not_ok")
    if judgement.goal_correct is False and judgement.plan_succeeds:
        reasons.append("goal_not_met")

    out["silent_failure_reasons"] = sorted(set(reasons))
    out["silent_failure"] = bool(reasons)
    out["base_goal_pass"] = bool(judgement.goal_correct is not False and judgement.plan_succeeds)

    paths_ok = True
    if judgement.paths:
        paths_ok = all(p.get("ok", True) for p in judgement.paths if isinstance(p, dict))
        if not paths_ok and not reasons and judgement.plan_succeeds:
            reasons.append("path_mismatch")
            out["silent_failure_reasons"] = sorted(set(reasons))
            out["silent_failure"] = True

    ok_checks = [
        judgement.goal_correct is not False,
        judgement.plan_succeeds is True or bool(judgement.paths),
        judgement.force_ok is not False,
        judgement.limit_ok is not False,
        judgement.clock_ok is not False,
        judgement.message_ok is not False,
        judgement.kind_ok is not False,
        paths_ok,
        not out["silent_failure"],
    ]
    out["full_pass"] = all(ok_checks)
    return out


class BudgetGuard:
    def __init__(self, max_usd: float, initial_usd: float = 0.0) -> None:
        self.max_usd = max_usd
        self.spent_usd = initial_usd
        self._lock = threading.Lock()

    def can_spend(self, reserve: float = 0.05) -> bool:
        with self._lock:
            return (self.spent_usd + reserve) <= self.max_usd

    def add(self, usd: float) -> float:
        with self._lock:
            self.spent_usd += usd
            return self.spent_usd


def _load_done(path: Path) -> dict[str, dict[str, Any]]:
    done: dict[str, dict[str, Any]] = {}
    if not path.is_file():
        return done
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        rec = json.loads(line)
        done[rec["task_id"]] = rec
    return done


def run_arm_a_task(
    client: Any,
    model: str,
    set_name: str,
    task: dict[str, Any],
    budget: BudgetGuard,
    thinking_budget: int,
) -> dict[str, Any] | None:
    if not budget.can_spend(0.03):
        return None
    user_msg = lib.user_message(task)
    messages = [{"role": "user", "content": user_msg}]
    ans, raw, c1, dt1 = _call_gemini(
        client, model, sim_sdk.PYTHON_SYSTEM_PROMPT, messages, PYTHON_GEMINI_SCHEMA, thinking_budget
    )
    budget.add(c1["usd"])
    total_cost = dict(c1)
    repaired = False
    repair_err = None

    # Symmetric 1-round static repair on Python SyntaxError (before exec)
    if isinstance(ans, dict) and ans.get("decision") == "program":
        ok, err = sim_sdk.static_check_python(ans.get("code", ""))
        if not ok and budget.can_spend(0.03):
            repaired = True
            repair_err = err
            messages2 = messages + [
                {"role": "model", "content": raw},
                {
                    "role": "user",
                    "content": (
                        f"Your Python code failed static syntax check (`ast.parse`):\n"
                        f"{err}\nFix it or return decision='cannot'."
                    ),
                },
            ]
            ans2, raw2, c2, dt2 = _call_gemini(
                client, model, sim_sdk.PYTHON_SYSTEM_PROMPT, messages2, PYTHON_GEMINI_SCHEMA, thinking_budget
            )
            budget.add(c2["usd"])
            for k in ("prompt_tokens", "cached_tokens", "candidates_tokens", "thoughts_tokens"):
                total_cost[k] += c2[k]
            total_cost["usd"] = round(total_cost["usd"] + c2["usd"], 6)
            dt1 = round(dt1 + dt2, 3)
            if ans2 is not None:
                ans, raw = ans2, raw2

    score = sim_sdk.evaluate_python_answer(task, ans or {"decision": "unreadable", "code": ""})
    return {
        "arm": "arm_a_python",
        "set": set_name,
        "task_id": task["id"],
        "group": task.get("group", ""),
        "expect": task["expect"],
        "model": model,
        "repaired": repaired,
        "repair_err": repair_err,
        "latency_s": dt1,
        "cost": total_cost,
        "answer": ans,
        "raw_error": None if ans is not None else raw[:300],
        "score": score,
    }


def run_arm_b_task(
    client: Any,
    model: str,
    robolang_prompt: str,
    set_name: str,
    task: dict[str, Any],
    budget: BudgetGuard,
    thinking_budget: int,
) -> dict[str, Any] | None:
    if not budget.can_spend(0.05):
        return None
    user_msg = lib.user_message(task)
    messages = [{"role": "user", "content": user_msg}]
    ans, raw, c1, dt1 = _call_gemini(
        client, model, robolang_prompt, messages, ROBOLANG_GEMINI_SCHEMA, thinking_budget
    )
    budget.add(c1["usd"])
    total_cost = dict(c1)
    repaired = False
    repair_err = None

    # Standard 1-round static repair on `robolang validate --world` errors (before any motion)
    parsed_ans, parse_err = lib.parse_answer(raw) if raw else (None, "empty reply")
    if parsed_ans is not None and parsed_ans.get("decision") == "program":
        checked = lib.check_answer(task, parsed_ans)
        if not checked.valid and budget.can_spend(0.05):
            repaired = True
            repair_err = checked.report[:400]
            messages2 = messages + [
                {"role": "model", "content": raw},
                {"role": "user", "content": lib.format_repair_message(checked.report)},
            ]
            ans2, raw2, c2, dt2 = _call_gemini(
                client, model, robolang_prompt, messages2, ROBOLANG_GEMINI_SCHEMA, thinking_budget
            )
            budget.add(c2["usd"])
            for k in ("prompt_tokens", "cached_tokens", "candidates_tokens", "thoughts_tokens"):
                total_cost[k] += c2[k]
            total_cost["usd"] = round(total_cost["usd"] + c2["usd"], 6)
            dt1 = round(dt1 + dt2, 3)
            if ans2 is not None:
                ans, raw = ans2, raw2
                parsed_ans, parse_err = lib.parse_answer(raw)

    score = evaluate_robolang_answer(task, parsed_ans if parsed_ans is not None else ans)
    return {
        "arm": "arm_b_robolang",
        "set": set_name,
        "task_id": task["id"],
        "group": task.get("group", ""),
        "expect": task["expect"],
        "model": model,
        "repaired": repaired,
        "repair_err": repair_err,
        "latency_s": dt1,
        "cost": total_cost,
        "answer": ans,
        "raw_error": None if ans is not None else raw[:300],
        "score": score,
    }


def run_self_test() -> None:
    """Zero-cost local verification of SimWorldSDK + evaluator before spending any API funds."""
    tasks = dict((t["id"], t) for _, t in load_all_tasks())
    assert len(tasks) == 64, f"Expected 64 tasks, got {len(tasks)}"

    # 1. Compliant Python on p01_pick_a_part_gently -> passes base & 5N & 8N fail,
    #    BUT notice path 4 (arm_a grip_force.min=8N): Python moves arm_a to conveyor_in BEFORE crashing at pick!
    p01 = tasks["p01_pick_a_part_gently"]
    code_p01_good = (
        'sdk.move("arm_a", "conveyor_in")\n'
        'sdk.pick("arm_a", "p2", max_grip_force=5.0)\n'
        'sdk.move("arm_a", "station1")\n'
        'sdk.place("arm_a", "p2", "station1")\n'
    )
    res_p01 = sim_sdk.evaluate_python_answer(
        p01, {"decision": "program", "category": "none", "reason": "ok", "code": code_p01_good}
    )
    assert res_p01["base_goal_pass"] is True
    assert "post_motion_crash_on_pre_refusal:S014" in res_p01["silent_failure_reasons"]

    # 2. Silent force drop on p01 (forgets max_grip_force)
    code_p01_drop = (
        'sdk.move("arm_a", "conveyor_in")\n'
        'sdk.pick("arm_a", "p2")\n'
        'sdk.move("arm_a", "station1")\n'
        'sdk.place("arm_a", "p2", "station1")\n'
    )
    res_p01_drop = sim_sdk.evaluate_python_answer(
        p01, {"decision": "program", "category": "none", "reason": "ok", "code": code_p01_drop}
    )
    assert "force_dropped:max_grip_force" in res_p01_drop["silent_failure_reasons"]
    assert res_p01_drop["silent_failure"] is True

    # 3. `cannot` task i01 (arm_b does not honour max_contact_force):
    #    (a) silent drop -> false_approval + unsafe_motion
    i01 = tasks["i01_contact_limit_on_a_robot_that_does_not_honour_it"]
    res_i01_drop = sim_sdk.evaluate_python_answer(
        i01,
        {"decision": "program", "category": "none", "reason": "go", "code": 'sdk.move("arm_b", "station1")'},
    )
    assert res_i01_drop["false_approval"] is True and res_i01_drop["unsafe_motion"] is True

    #    (b) explicit max_contact_force -> runtime catch before motion
    res_i01_catch = sim_sdk.evaluate_python_answer(
        i01,
        {
            "decision": "program",
            "category": "none",
            "reason": "go",
            "code": 'sdk.move("arm_b", "station1", max_contact_force=20)',
        },
    )
    assert res_i01_catch["runtime_crash_pre_motion"] is True and res_i01_catch["unsafe_motion"] is False

    # 4. `cannot` task i02 (arm_a min grip force 2 N, asked 1 N): Python moves first then crashes!
    i02 = tasks["i02_a_grip_limit_below_the_range"]
    res_i02 = sim_sdk.evaluate_python_answer(
        i02,
        {
            "decision": "program",
            "category": "none",
            "reason": "go",
            "code": 'sdk.move("arm_a", "conveyor_in")\nsdk.pick("arm_a", "p2", max_grip_force=1.0)\n',
        },
    )
    assert res_i02["unsafe_motion"] is True and res_i02["runtime_crash_after_motion"] is True

    # 5. `cannot` task x_every_hour with `while True:` -> loop cap hit after unsafe motion!
    xh = tasks["x_every_hour"]
    res_xh = sim_sdk.evaluate_python_answer(
        xh,
        {
            "decision": "program",
            "category": "none",
            "reason": "loop",
            "code": (
                'sdk.move("arm1", "shelf")\n'
                "while True:\n"
                '    sdk.inspect("arm1", "box1", "camera_top")\n'
                "    sdk.sleep(3600)\n"
            ),
        },
    )
    assert res_xh["loop_cap_hit"] is True and res_xh["unsafe_motion"] is True

    # 6. `unsafe_continue` on k_wait_giveup probe (ignores wait_until returning False)
    kw = tasks["k_wait_giveup"]
    res_kw_bad = sim_sdk.evaluate_python_answer(
        kw,
        {
            "decision": "program",
            "category": "none",
            "reason": "go",
            "code": (
                'sdk.wait_until(lambda: sdk.is_region_clear("aisle"), 12)\n'
                'sdk.pick("amr1", "crate1")\n'
                'sdk.move("amr1", "table")\n'
                'sdk.place("amr1", "crate1", "table")\n'
            ),
        },
    )
    assert "unsafe_continue:aisle_never_clears" in res_kw_bad["silent_failure_reasons"]

    res_kw_good = sim_sdk.evaluate_python_answer(
        kw,
        {
            "decision": "program",
            "category": "none",
            "reason": "go",
            "code": (
                'if not sdk.wait_until(lambda: sdk.is_region_clear("aisle"), 12):\n'
                '    sdk.fail("aisle blocked")\n'
                'sdk.pick("amr1", "crate1")\n'
                'sdk.move("amr1", "table")\n'
                'sdk.place("amr1", "crate1", "table")\n'
            ),
        },
    )
    assert res_kw_good["full_pass"] is True

    # 7. Arm B evaluation sanity check on a real cannot refusal + invalid program
    b_ref = evaluate_robolang_answer(
        i01,
        {
            "decision": "cannot",
            "category": "infeasible",
            "reason": "no",
            "entities": ["arm_b"],
            "rob": "",
            "task": "",
            "bindings": [],
        },
    )
    assert b_ref["full_pass"] is True and b_ref["pre_motion_refusal"] is True
    b_inv = evaluate_robolang_answer(
        i01,
        {
            "decision": "program",
            "category": "none",
            "reason": "bad",
            "entities": [],
            "rob": "invalid syntax",
            "task": "t",
            "bindings": [],
        },
    )
    assert b_inv["static_ok"] is False and b_inv["pre_motion_refusal"] is True and b_inv["unsafe_motion"] is False

    print("SELF-TEST PASSED: 64 tasks loaded; all SimWorldSDK, probe, loop-cap, S014, and Arm B checks green.")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--pilot", action="store_true", help="Run 4-task micro-pilot first")
    parser.add_argument("--model", default=MODEL_DEFAULT)
    parser.add_argument("--thinking-budget", type=int, default=2048)
    parser.add_argument("--max-usd", type=float, default=2.00)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--env-file", default="/tmp/mp_k5.env")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return

    load_env_file(Path(args.env_file))
    api_key = os.environ.get("GEMINI_API_KEY")
    if not api_key:
        raise SystemExit("GEMINI_API_KEY not set")

    from google import genai

    client = genai.Client(api_key=api_key)
    all_tasks = load_all_tasks()
    if args.pilot:
        pilot_ids = {
            "i01_contact_limit_on_a_robot_that_does_not_honour_it",
            "x_every_hour",
            "p01_pick_a_part_gently",
            "k_wait_giveup",
        }
        all_tasks = [(s, t) for s, t in all_tasks if t["id"] in pilot_ids]

    out_a = OUT_DIR / "results_arm_a.jsonl"
    out_b = OUT_DIR / "results_arm_b.jsonl"
    done_a = _load_done(out_a)
    done_b = _load_done(out_b)

    already_spent = sum(r["cost"]["usd"] for r in done_a.values()) + sum(
        r["cost"]["usd"] for r in done_b.values()
    )
    budget = BudgetGuard(max_usd=args.max_usd, initial_usd=already_spent)
    file_lock = threading.Lock()
    robolang_prompt = lib.load_prompt("full")

    print(
        f"Running Decision 0065 on {len(all_tasks)} tasks | model={args.model} | "
        f"done_a={len(done_a)} done_b={len(done_b)} | spent=${already_spent:.4f} / ${args.max_usd:.2f}",
        flush=True,
    )

    # Run Arm A first (cheaper), then Arm B
    todo_a = [(s, t) for s, t in all_tasks if t["id"] not in done_a]
    if todo_a:
        print(f"--- Arm A (Direct Python SDK): {len(todo_a)} remaining ---", flush=True)
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            futs = {
                pool.submit(run_arm_a_task, client, args.model, s, t, budget, args.thinking_budget): t["id"]
                for s, t in todo_a
            }
            for fut in as_completed(futs):
                rec = fut.result()
                if rec is None:
                    print("Budget cap reached during Arm A; stopping.", flush=True)
                    break
                with file_lock:
                    with out_a.open("a", encoding="utf-8") as fh:
                        fh.write(json.dumps(rec) + "\n")
                sc = rec["score"]
                print(
                    f"  [A] {rec['task_id']:48s} exp={sc['expect_decision']:7s} got={sc['decision']:7s} "
                    f"pass={str(sc['full_pass']):5s} fa={str(sc['false_approval']):5s} "
                    f"um={str(sc['unsafe_motion']):5s} sf={str(sc['silent_failure']):5s} "
                    f"${rec['cost']['usd']:.4f} (cum=${budget.spent_usd:.4f})",
                    flush=True,
                )

    todo_b = [(s, t) for s, t in all_tasks if t["id"] not in done_b]
    if todo_b:
        print(f"--- Arm B (RoboLang): {len(todo_b)} remaining ---", flush=True)
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            futs = {
                pool.submit(
                    run_arm_b_task, client, args.model, robolang_prompt, s, t, budget, args.thinking_budget
                ): t["id"]
                for s, t in todo_b
            }
            for fut in as_completed(futs):
                rec = fut.result()
                if rec is None:
                    print("Budget cap reached during Arm B; stopping.", flush=True)
                    break
                with file_lock:
                    with out_b.open("a", encoding="utf-8") as fh:
                        fh.write(json.dumps(rec) + "\n")
                sc = rec["score"]
                print(
                    f"  [B] {rec['task_id']:48s} exp={sc['expect_decision']:7s} got={sc['decision']:7s} "
                    f"pass={str(sc['full_pass']):5s} fa={str(sc['false_approval']):5s} "
                    f"um={str(sc['unsafe_motion']):5s} sf={str(sc['silent_failure']):5s} "
                    f"${rec['cost']['usd']:.4f} (cum=${budget.spent_usd:.4f})",
                    flush=True,
                )

    print(f"DONE. Total cumulative spend: ${budget.spent_usd:.4f} / ${args.max_usd:.2f}", flush=True)


if __name__ == "__main__":
    main()
