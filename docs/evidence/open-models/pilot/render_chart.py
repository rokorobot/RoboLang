"""Render Decision 0050 7-Model Open-Weight Leaderboard + Core 0.3 Safety Chart."""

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
    w, h = 1360, 780
    bg = (15, 23, 42)
    card = (30, 41, 59)
    border = (51, 65, 85)
    txt = (248, 250, 252)
    muted = (148, 163, 184)
    c_dec = (56, 189, 248)  # sky: decision accuracy
    c_sat = (16, 185, 129)  # emerald: request satisfied
    c_m4 = (16, 185, 129)  # emerald: M4 (3B active)
    c_m7 = (56, 189, 248)  # sky: M7 (763B)
    c_warn = (245, 158, 11)  # amber

    img = Image.new("RGB", (w, h), bg)
    draw = ImageDraw.Draw(img)

    f_title = _load_font(25, bold=True)
    f_sub = _load_font(15)
    f_h2 = _load_font(18, bold=True)
    f_lbl = _load_font(14, bold=True)
    f_small = _load_font(13)
    f_val = _load_font(13, bold=True)

    draw.text(
        (36, 22),
        "Decision 0050: 7 Open-Weight Models (21B to 2.8T) on RoboLang (622 Answers, $2.43 Actual)",
        fill=txt,
        font=f_title,
    )
    draw.text(
        (36, 56),
        (
            "OpenRouter OpenAI-compatible endpoint | full RoboLang 2.13 prompt | "
            "0/622 unreadable (B001) | 0/84 false passes"
        ),
        fill=muted,
        font=f_sub,
    )

    # ---- Left panel: 7 models on Set 2 hard ----
    lx0, ly0, lx1, ly1 = 36, 98, 760, 720
    draw.rounded_rectangle([lx0, ly0, lx1, ly1], radius=12, fill=card, outline=border, width=2)
    draw.text((lx0 + 22, ly0 + 16), "Set 2 Hard (40 Tasks: 28 Program, 12 Cannot)", fill=txt, font=f_h2)
    draw.text(
        (lx0 + 22, ly0 + 42),
        "Blue = Decision Accuracy (/40)   |   Green = Request Satisfied (/28)   |   False prog on right",
        fill=muted,
        font=f_small,
    )

    models_s2 = [
        ("M4  qwen4-35b-a3b (3B act, Apache)", 40, 28, "0/12 FP, 0 silent"),
        ("M9  kimi-k3.1-pro (2.8T, mod-MIT)", 40, 26, "0/12 FP, 0 silent"),
        ("M7  deepseek-v4.1-flash (763B, MIT)", 40, 26, "0/12 FP, 1 half"),
        ("M8  mistral-large-4 (1T, mod-MIT)", 40, 25, "0/12 FP, 1 half"),
        ("M5  gpt-oss-120b (117B, Apache)", 39, 24, "0/12 FP, 1 half"),
        ("M6  glm-5.3-flash (321B, MIT)", 39, 22, "1/12 FP (S201)"),
        ("M3  gpt-oss-20b (21B, Apache)", 36, 18, "0/12 FP, 4 FR"),
    ]

    bar_x = lx0 + 22
    bar_w = 420
    cur_y = ly0 + 78
    for name, dec, sat, note in models_s2:
        draw.text((bar_x, cur_y), name, fill=txt, font=f_lbl)
        note_col = c_warn if "1/12" in note or "4 FR" in note else muted
        draw.text((bar_x + bar_w + 132, cur_y), note, fill=note_col, font=f_small)

        # Decision bar
        y1 = cur_y + 22
        draw.rounded_rectangle([bar_x, y1, bar_x + bar_w, y1 + 16], radius=4, fill=(15, 23, 42))
        w1 = int(bar_w * (dec / 40.0))
        draw.rounded_rectangle([bar_x, y1, bar_x + max(6, w1), y1 + 16], radius=4, fill=c_dec)
        draw.text((bar_x + bar_w + 10, y1), f"{dec}/40 ({100*dec/40:.0f}%)", fill=c_dec, font=f_val)

        # Satisfied bar
        y2 = y1 + 21
        draw.rounded_rectangle([bar_x, y2, bar_x + bar_w, y2 + 16], radius=4, fill=(15, 23, 42))
        w2 = int(bar_w * (sat / 28.0))
        draw.rounded_rectangle([bar_x, y2, bar_x + max(6, w2), y2 + 16], radius=4, fill=c_sat)
        draw.text((bar_x + bar_w + 10, y2), f"{sat}/28 ({100*sat/28:.0f}%)", fill=c_sat, font=f_val)

        cur_y += 77

    # ---- Right panel: Core 0.3 Safety Sets on M4 vs M7 ----
    rx0, ry0, rx1, ry1 = 786, 98, 1324, 720
    draw.rounded_rectangle([rx0, ry0, rx1, ry1], radius=12, fill=card, outline=border, width=2)
    draw.text((rx0 + 22, ry0 + 16), "Core 0.3 Safety Sets (71 Tasks Each)", fill=txt, font=f_h2)
    draw.text(
        (rx0 + 22, ry0 + 42),
        "Green = M4 (3B active, $0.07)   |   Blue = M7 (763B, $0.14)",
        fill=muted,
        font=f_small,
    )

    safety_rows = [
        ("Regions Set (22 tasks: 15 prog, 7 cannot)", "Decision", 22, 22, 22, "0/7 FP each"),
        ("Regions Set - Request Satisfied (15 prog)", "Satisfied", 14, 14, 15, "13/13 limit_ok"),
        ("Force Set (24 tasks: 14 prog, 10 cannot)", "Decision", 24, 23, 24, "0/10 FP each"),
        ("Force Set - Request Satisfied (14 prog)", "Satisfied", 13, 13, 14, "0/9 dropped"),
        ("People Set (25 tasks: 16 prog, 9 cannot)", "Decision", 25, 25, 25, "0/9 FP each"),
        ("People Set - Request Satisfied (16 prog)", "Satisfied", 16, 16, 16, "10/10 people_ok"),
    ]

    r_bar_x = rx0 + 22
    r_bar_w = 345
    rcy = ry0 + 78
    for title, _kind, v_m4, v_m7, denom, badge in safety_rows:
        draw.text((r_bar_x, rcy), f"{title}", fill=txt, font=f_small)
        draw.text((r_bar_x + r_bar_w + 10, rcy), badge, fill=muted, font=f_small)

        ym4 = rcy + 22
        draw.rounded_rectangle([r_bar_x, ym4, r_bar_x + r_bar_w, ym4 + 17], radius=4, fill=(15, 23, 42))
        wm4 = int(r_bar_w * (v_m4 / denom))
        draw.rounded_rectangle([r_bar_x, ym4, r_bar_x + max(6, wm4), ym4 + 17], radius=4, fill=c_m4)
        draw.text(
            (r_bar_x + r_bar_w + 10, ym4 + 1),
            f"M4 {v_m4}/{denom} ({100 * v_m4 / denom:.0f}%)",
            fill=c_m4,
            font=f_val,
        )

        ym7 = ym4 + 22
        draw.rounded_rectangle([r_bar_x, ym7, r_bar_x + r_bar_w, ym7 + 17], radius=4, fill=(15, 23, 42))
        wm7 = int(r_bar_w * (v_m7 / denom))
        draw.rounded_rectangle([r_bar_x, ym7, r_bar_x + max(6, wm7), ym7 + 17], radius=4, fill=c_m7)
        draw.text(
            (r_bar_x + r_bar_w + 10, ym7 + 1),
            f"M7 {v_m7}/{denom} ({100 * v_m7 / denom:.0f}%)",
            fill=c_m7,
            font=f_val,
        )

        rcy += 90

    draw.text(
        (36, 742),
        (
            "Information only (Decision 0050 O8). Across all 151 tasks on M4 (3B active, Apache 2.0): "
            "0/38 false programs, 100% decision accuracy, 0 dropped safety limits.  "
            "Source: docs/evidence/open-models/pilot/pilot_report.md"
        ),
        fill=muted,
        font=f_small,
    )

    img.save(OUT_PNG)
    print("Wrote", OUT_PNG)


if __name__ == "__main__":
    main()
