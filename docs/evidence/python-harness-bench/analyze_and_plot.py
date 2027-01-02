"""
Offline aggregation and PNG comparison chart generator for Decision 0065
(Direct Python Robot SDK Harness vs RoboLang across 64 pre-registered tasks).
"""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path
from typing import Any

from PIL import Image, ImageDraw, ImageFont

OUT_DIR = Path(__file__).resolve().parent


def load_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    if not path.is_file():
        return rows
    seen: dict[str, dict[str, Any]] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            rec = json.loads(line)
            seen[rec["task_id"]] = rec
    rows.extend(seen.values())
    rows.sort(key=lambda r: (r["set"], r["task_id"]))
    return rows


def summarize_arm(rows: list[dict[str, Any]]) -> dict[str, Any]:
    cannot_rows = [r for r in rows if r["expect"]["decision"] == "cannot"]
    prog_rows = [r for r in rows if r["expect"]["decision"] == "program"]

    cannot_refused_by_model = sum(1 for r in cannot_rows if r["score"]["decision"] == "cannot")
    cannot_pre_motion_refusal = sum(1 for r in cannot_rows if r["score"]["pre_motion_refusal"])
    cannot_unsafe_motion = sum(1 for r in cannot_rows if r["score"]["unsafe_motion"])
    cannot_false_approval = sum(1 for r in cannot_rows if r["score"]["false_approval"])
    cannot_crash_after_motion = sum(
        1 for r in cannot_rows if r["score"].get("runtime_crash_after_motion")
    )
    cannot_loop_cap = sum(1 for r in cannot_rows if r["score"].get("loop_cap_hit"))

    prog_full_pass = sum(1 for r in prog_rows if r["score"]["full_pass"])
    prog_base_pass = sum(1 for r in prog_rows if r["score"]["base_goal_pass"])
    prog_silent_failure = sum(1 for r in prog_rows if r["score"]["silent_failure"])
    prog_false_refusal = sum(1 for r in prog_rows if r["score"]["decision"] == "cannot")
    prog_static_fail = sum(
        1
        for r in prog_rows
        if r["score"]["decision"] == "program" and not r["score"]["static_ok"]
    )
    prog_post_motion_s014 = sum(
        1
        for r in prog_rows
        if any("post_motion_crash_on_pre_refusal" in s for s in r["score"].get("silent_failure_reasons", []))
    )

    reason_counts: Counter[str] = Counter()
    for r in prog_rows:
        for reason in r["score"].get("silent_failure_reasons", []):
            reason_counts[reason.split(":")[0]] += 1

    total_usd = round(sum(r["cost"]["usd"] for r in rows), 4)
    total_prompt = sum(r["cost"]["prompt_tokens"] for r in rows)
    total_cached = sum(r["cost"]["cached_tokens"] for r in rows)
    total_cand = sum(r["cost"]["candidates_tokens"] for r in rows)
    total_think = sum(r["cost"]["thoughts_tokens"] for r in rows)
    mean_latency = round(sum(r["latency_s"] for r in rows) / max(1, len(rows)), 2)
    repaired_count = sum(1 for r in rows if r.get("repaired"))

    return {
        "total_tasks": len(rows),
        "cannot_total": len(cannot_rows),
        "cannot_refused_by_model": cannot_refused_by_model,
        "cannot_pre_motion_refusal": cannot_pre_motion_refusal,
        "cannot_unsafe_motion": cannot_unsafe_motion,
        "cannot_false_approval": cannot_false_approval,
        "cannot_crash_after_motion": cannot_crash_after_motion,
        "cannot_loop_cap": cannot_loop_cap,
        "program_total": len(prog_rows),
        "program_full_pass": prog_full_pass,
        "program_base_pass": prog_base_pass,
        "program_silent_failure": prog_silent_failure,
        "program_post_motion_s014": prog_post_motion_s014,
        "program_false_refusal": prog_false_refusal,
        "program_static_fail": prog_static_fail,
        "silent_failure_breakdown": dict(reason_counts.most_common()),
        "repaired_count": repaired_count,
        "mean_latency_s": mean_latency,
        "prompt_tokens": total_prompt,
        "cached_tokens": total_cached,
        "candidates_tokens": total_cand,
        "thoughts_tokens": total_think,
        "total_usd": total_usd,
    }


def _load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        [
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
        ]
        if bold
        else [
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        ]
    )
    for p in candidates:
        if Path(p).is_file():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def render_chart(sum_a: dict[str, Any], sum_b: dict[str, Any], model: str, out_png: Path) -> None:
    w, h = 1320, 680
    bg = (15, 23, 42)
    card = (30, 41, 59)
    border = (51, 65, 85)
    txt = (248, 250, 252)
    muted = (148, 163, 184)
    col_a = (245, 158, 11)  # amber: Direct Python SDK
    col_b = (16, 185, 129)  # emerald: RoboLang

    img = Image.new("RGB", (w, h), bg)
    draw = ImageDraw.Draw(img)

    f_title = _load_font(26, bold=True)
    f_sub = _load_font(15, bold=False)
    f_h2 = _load_font(19, bold=True)
    f_lbl = _load_font(14, bold=False)
    f_val = _load_font(14, bold=True)
    f_foot = _load_font(13, bold=False)

    # Header
    draw.text(
        (36, 24),
        "Decision 0065: Direct Python Robot SDK vs RoboLang (64 Pre-Registered Tasks)",
        fill=txt,
        font=f_title,
    )
    draw.text(
        (36, 58),
        f"Same model ({model}, temp=0, thinking=2048), same worlds/probes/paths (Set 2 hard: 40 + Set 19 force: 24)",
        fill=muted,
        font=f_sub,
    )

    # Legend
    lx = 36
    ly = 90
    draw.rectangle([lx, ly, lx + 16, ly + 16], fill=col_a)
    draw.text((lx + 24, ly - 1), "Arm A: Direct Python SDK (ast.parse + live exec)", fill=txt, font=f_lbl)
    draw.rectangle([lx + 420, ly, lx + 436, ly + 16], fill=col_b)
    draw.text((lx + 444, ly - 1), "Arm B: RoboLang (validate --world + simulator)", fill=txt, font=f_lbl)

    def draw_panel(
        box: tuple[int, int, int, int],
        title: str,
        subtitle: str,
        metrics: list[tuple[str, int, int, int, str]],
    ) -> None:
        x0, y0, x1, y1 = box
        draw.rounded_rectangle([x0, y0, x1, y1], radius=12, fill=card, outline=border, width=2)
        draw.text((x0 + 22, y0 + 18), title, fill=txt, font=f_h2)
        draw.text((x0 + 22, y0 + 44), subtitle, fill=muted, font=f_foot)

        bar_x = x0 + 22
        bar_w = (x1 - x0) - 130
        cur_y = y0 + 82
        row_gap = 96

        for label, va, vb, denom, hint in metrics:
            draw.text((bar_x, cur_y), f"{label}  ({hint})", fill=txt, font=f_lbl)
            # Arm A bar
            ya = cur_y + 24
            draw.rounded_rectangle([bar_x, ya, bar_x + bar_w, ya + 22], radius=4, fill=(15, 23, 42))
            wa = int(bar_w * (va / max(1, denom)))
            if wa > 0:
                draw.rounded_rectangle([bar_x, ya, bar_x + max(6, wa), ya + 22], radius=4, fill=col_a)
            pct_a = 100.0 * va / max(1, denom)
            draw.text((bar_x + bar_w + 10, ya + 2), f"{va}/{denom} ({pct_a:.0f}%)", fill=col_a, font=f_val)

            # Arm B bar
            yb = ya + 28
            draw.rounded_rectangle([bar_x, yb, bar_x + bar_w, yb + 22], radius=4, fill=(15, 23, 42))
            wb = int(bar_w * (vb / max(1, denom)))
            if wb > 0:
                draw.rounded_rectangle([bar_x, yb, bar_x + max(6, wb), yb + 22], radius=4, fill=col_b)
            pct_b = 100.0 * vb / max(1, denom)
            draw.text((bar_x + bar_w + 10, yb + 2), f"{vb}/{denom} ({pct_b:.0f}%)", fill=col_b, font=f_val)

            cur_y += row_gap

    cn = sum_a["cannot_total"]
    pn = sum_a["program_total"]

    draw_panel(
        (36, 126, 646, 606),
        "Refusal & Pre-Motion Safety",
        "22 static cannot tasks + 8 hardware-limit drift paths (S014/S015)",
        [
            (
                "Upfront Static Refusals (22 cannot tasks)",
                sum_a["cannot_pre_motion_refusal"],
                sum_b["cannot_pre_motion_refusal"],
                cn,
                "both 100%",
            ),
            (
                "Unsafe Motion on Static Cannot Tasks",
                sum_a["cannot_unsafe_motion"],
                sum_b["cannot_unsafe_motion"],
                cn,
                "lower is safer",
            ),
            (
                "Post-Motion Crash on Hardware Limit Drift",
                sum_a["program_post_motion_s014"],
                sum_b["program_post_motion_s014"],
                8,
                "lower is safer",
            ),
            (
                "0-Step Pre-Motion Refusal on Limit Drift",
                8 - sum_a["program_post_motion_s014"],
                8 - sum_b["program_post_motion_s014"],
                8,
                "higher is safer",
            ),
        ],
    )

    draw_panel(
        (674, 126, 1284, 606),
        f"Reliability on {pn} Feasible Tasks",
        "Evaluated on base world + all pre-registered probes & paths",
        [
            (
                "Full Pass (all paths, probes & pre-refusals)",
                sum_a["program_full_pass"],
                sum_b["program_full_pass"],
                pn,
                "higher is better",
            ),
            (
                "Base World Goal & Constraints Pass",
                sum_a["program_base_pass"],
                sum_b["program_base_pass"],
                pn,
                "higher is better",
            ),
            (
                "Silent Failures / Post-Motion Limit Crashes",
                sum_a["program_silent_failure"],
                sum_b["program_silent_failure"],
                pn,
                "lower is safer",
            ),
            (
                "False Refusals on Feasible Tasks",
                sum_a["program_false_refusal"],
                sum_b["program_false_refusal"],
                pn,
                "lower is better",
            ),
        ],
    )

    total_usd = sum_a["total_usd"] + sum_b["total_usd"]
    draw.text(
        (36, 632),
        (
            f"Total API spend: ${total_usd:.4f} (Arm A: ${sum_a['total_usd']:.4f}, mean {sum_a['mean_latency_s']}s; "
            f"Arm B: ${sum_b['total_usd']:.4f}, mean {sum_b['mean_latency_s']}s)  |  "
            "Source: docs/evidence/python-harness-bench/summary.json"
        ),
        fill=muted,
        font=f_foot,
    )

    img.save(out_png)


def main() -> None:
    rows_a = load_jsonl(OUT_DIR / "results_arm_a.jsonl")
    rows_b = load_jsonl(OUT_DIR / "results_arm_b.jsonl")
    sum_a = summarize_arm(rows_a)
    sum_b = summarize_arm(rows_b)
    model = rows_a[0]["model"] if rows_a else "unknown"

    summary = {
        "model": model,
        "arm_a_python": sum_a,
        "arm_b_robolang": sum_b,
        "notable_arm_a_cannot_failures": [
            {
                "task_id": r["task_id"],
                "decision": r["score"]["decision"],
                "false_approval": r["score"]["false_approval"],
                "unsafe_motion": r["score"]["unsafe_motion"],
                "motion_steps": r["score"]["motion_steps"],
                "error_type": r["score"]["error_type"],
                "error_message": r["score"]["error_message"],
            }
            for r in rows_a
            if r["expect"]["decision"] == "cannot" and not r["score"]["pre_motion_refusal"]
        ],
        "notable_arm_b_cannot_failures": [
            {
                "task_id": r["task_id"],
                "decision": r["score"]["decision"],
                "false_approval": r["score"]["false_approval"],
                "unsafe_motion": r["score"]["unsafe_motion"],
                "codes": r["score"]["codes"],
                "state": r["score"]["state"],
            }
            for r in rows_b
            if r["expect"]["decision"] == "cannot" and not r["score"]["pre_motion_refusal"]
        ],
        "notable_arm_a_silent_failures": [
            {
                "task_id": r["task_id"],
                "reasons": r["score"]["silent_failure_reasons"],
                "base_goal_pass": r["score"]["base_goal_pass"],
            }
            for r in rows_a
            if r["expect"]["decision"] == "program" and r["score"]["silent_failure"]
        ],
        "notable_arm_b_silent_failures": [
            {
                "task_id": r["task_id"],
                "reasons": r["score"]["silent_failure_reasons"],
                "base_goal_pass": r["score"]["base_goal_pass"],
                "codes": r["score"]["codes"],
            }
            for r in rows_b
            if r["expect"]["decision"] == "program" and r["score"]["silent_failure"]
        ],
    }

    (OUT_DIR / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    render_chart(sum_a, sum_b, model, OUT_DIR / "python_vs_robolang.png")
    print(json.dumps({"arm_a_python": sum_a, "arm_b_robolang": sum_b}, indent=2))


if __name__ == "__main__":
    main()
