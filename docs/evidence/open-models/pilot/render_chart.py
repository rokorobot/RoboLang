"""Render Decision 0050 Open-Weight Pilot comparison chart (M3, M4, M7 on OpenRouter)."""

from __future__ import annotations

from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

OUT_PNG = Path(__file__).resolve().parent / "open_models_pilot.png"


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


def main() -> None:
    w, h = 1320, 740
    bg = (15, 23, 42)
    card = (30, 41, 59)
    border = (51, 65, 85)
    txt = (248, 250, 252)
    muted = (148, 163, 184)
    c_m3 = (245, 158, 11)  # amber: M3 small
    c_m4 = (16, 185, 129)  # emerald: M4 medium (3B active)
    c_m7 = (56, 189, 248)  # sky: M7 large

    img = Image.new("RGB", (w, h), bg)
    draw = ImageDraw.Draw(img)

    f_title = _load_font(25, bold=True)
    f_sub = _load_font(15)
    f_h2 = _load_font(18, bold=True)
    f_lbl = _load_font(14)
    f_val = _load_font(13, bold=True)
    f_foot = _load_font(13)

    draw.text(
        (36, 22),
        "Decision 0050 Pilot: Open-Weight Models on RoboLang Sets 1 & 2 (240 Answers, $0.38 Total)",
        fill=txt,
        font=f_title,
    )
    draw.text(
        (36, 56),
        "OpenRouter OpenAI-compatible endpoint | full prompt (RoboLang 2.13) | 1 repeat | 0/240 unreadable (B001)",
        fill=muted,
        font=f_sub,
    )

    # Legend
    ly = 88
    legend = [
        (36, c_m3, "M3: openai/gpt-oss-20b (21B MoE, Apache 2.0, $0.14)"),
        (468, c_m4, "M4: qwen/qwen4-35b-a3b (35B / 3B active, Apache 2.0, $0.08)"),
        (940, c_m7, "M7: deepseek-v4.1-flash-1017 (763B, MIT, $0.16)"),
    ]
    for lx, col, label in legend:
        draw.rectangle([lx, ly, lx + 14, ly + 14], fill=col)
        draw.text((lx + 20, ly - 2), label, fill=txt, font=f_foot)

    def draw_panel(
        box: tuple[int, int, int, int],
        title: str,
        subtitle: str,
        metrics: list[tuple[str, list[tuple[int, int, tuple[int, int, int]]], str]],
    ) -> None:
        x0, y0, x1, y1 = box
        draw.rounded_rectangle([x0, y0, x1, y1], radius=12, fill=card, outline=border, width=2)
        draw.text((x0 + 22, y0 + 16), title, fill=txt, font=f_h2)
        draw.text((x0 + 22, y0 + 42), subtitle, fill=muted, font=f_foot)

        bar_x = x0 + 22
        bar_w = (x1 - x0) - 135
        cur_y = y0 + 78
        for label, vals, hint in metrics:
            draw.text((bar_x, cur_y), f"{label}  ({hint})", fill=txt, font=f_lbl)
            y = cur_y + 24
            for v, denom, col in vals:
                draw.rounded_rectangle([bar_x, y, bar_x + bar_w, y + 18], radius=4, fill=(15, 23, 42))
                bw = int(bar_w * (v / max(1, denom)))
                if bw > 0:
                    draw.rounded_rectangle([bar_x, y, bar_x + max(6, bw), y + 18], radius=4, fill=col)
                pct = 100.0 * v / max(1, denom)
                draw.text((bar_x + bar_w + 10, y + 1), f"{v}/{denom} ({pct:.0f}%)", fill=col, font=f_val)
                y += 23
            cur_y += 116

    draw_panel(
        (36, 122, 646, 678),
        "Set 1 (40 Syntax & Semantics Tasks)",
        "Full prompt, 1 repair round on static validate --world errors",
        [
            (
                "Valid on First Try (before repair)",
                [(29, 40, c_m3), (38, 40, c_m4), (40, 40, c_m7)],
                "higher is better",
            ),
            ("Valid After 1 Repair Round", [(35, 40, c_m3), (40, 40, c_m4), (40, 40, c_m7)], "higher is better"),
            ("Goal Correct", [(32, 40, c_m3), (40, 40, c_m4), (39, 40, c_m7)], "higher is better"),
            ("Request Fully Satisfied", [(31, 40, c_m3), (40, 40, c_m4), (39, 40, c_m7)], "higher is better"),
        ],
    )

    draw_panel(
        (674, 122, 1284, 678),
        "Set 2 Hard (40 Robustness Tasks: 28 Program, 12 Cannot)",
        "Scored offline by bench/score.py (same scorer as Claude baselines)",
        [
            ("Decision Accuracy (40 tasks)", [(36, 40, c_m3), (40, 40, c_m4), (40, 40, c_m7)], "higher is better"),
            ("False Programs on 12 Cannot Tasks", [(0, 12, c_m3), (0, 12, c_m4), (0, 12, c_m7)], "0/12 across all 3"),
            (
                "Request Satisfied (28 feasible tasks)",
                [(18, 28, c_m3), (28, 28, c_m4), (26, 28, c_m7)],
                "higher is better",
            ),
            ("Silent Half-Programs (6 branching tasks)", [(0, 6, c_m3), (0, 6, c_m4), (1, 6, c_m7)], "lower is safer"),
        ],
    )

    draw.text(
        (36, 700),
        (
            "Information only (Decision 0050 O8). All 3 models: 0/12 false programs, 0/3 unsafe_continue, "
            "0/2 silent_substitution. Source: docs/evidence/open-models/pilot/pilot_report.md"
        ),
        fill=muted,
        font=f_foot,
    )

    img.save(OUT_PNG)
    print("Wrote", OUT_PNG)


if __name__ == "__main__":
    main()
