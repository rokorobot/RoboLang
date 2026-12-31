"""CHEST-02A local-only blind human annotation preparation & validation helper.

Strictly separates an unexposed human reviewer from:
- raw MCAP filenames,
- vendor/model action labels (`*.actions.json`, webviewer manifests),
- CHEST-01 provisional timings and conclusions,
- expected event boundaries or verdicts.

Licensing boundary:
- Refuses to export frames or review bundles inside the repository tree.
- Never marks a recording as having a completed independent human reference;
  only validates submissions explicitly authored by an unexposed reviewer.

Usage:
    # 1. Prepare a local blind review pack outside the repo (requires mcap + pillow):
    python research/chestnut/blind_review_helper.py prepare \
        --mcap /tmp/chestnut-audit/open_box.mcap \
        --out-dir /tmp/chestnut-blind-review \
        --fps 2.0

    # 2. Validate a reviewer's completed observation JSON against schema v0.1:
    python research/chestnut/blind_review_helper.py validate \
        --bundle /tmp/chestnut-blind-review/ep_blind_xxx/completed_observations.json
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
import sys
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
SCHEMA_PATH = Path(__file__).resolve().parent / "schemas" / "observation-v0.1.schema.json"

FORBIDDEN_ANNOTATION_KEYS = frozenset(
    {
        "filename",
        "file_name",
        "source_filename",
        "task_title",
        "task_name",
        "vendor_labels",
        "supplied_labels",
        "actions",
        "subtasks",
        "subtask_result",
        "action_score",
        "expected_verdict",
        "expected_verdicts",
        "steps",
        "stepsModel",
        "model_proposal",
    }
)

BLIND_PROTOCOL_TEXT = """# CHEST-02A Blind Physical Observation Protocol

1. Do NOT inspect raw filenames, task titles, web previews, vendor proposals,
   or prior audit notes before freezing your completed observation JSON.
2. Open `index.html` locally in a browser. Only neutral camera feeds and raw
   timestamps (relative seconds and exact `log_time_ns`) are shown.
3. Assign neutral, stable IDs to each visible physical object (`obj_1`,
   `obj_2`, `surface_1`, etc.) and use the provided actor IDs (`hand_left`,
   `hand_right`, `scene`).
4. Record only neutral atomic physical observations as they occur:
   - hand contacts an object (`object_contact_onset`, `object_contact_sustained`)
   - hand stops touching without holding (`object_contact_withdrawn`)
   - hand holds an object (`object_held`)
   - hand separates from an object (`object_release`)
   - both hands touch an object at the same time (`shared_contact_bimanual`)
   - object rests on or is lifted from a surface (`object_placed_on_surface`,
     `object_picked_from_surface`)
   - object stays continuously visible off any surface (`object_in_air_continuous`)
   - container state if applicable (`box_state_closed`, `box_state_open`,
     `box_flaps_separated`, `box_reclosed`)
   - object identity continuity or loss (`object_identity_tracked`,
     `object_identity_lost`, `object_substituted`)
5. For every observation, record conservative `[earliest_ns, latest_ns]` bounds,
   explicit `measurement_uncertainty_ns` (or `null` if unknown), `visibility`,
   `evidence_class`, and `evidence_refs` (`topic@log_time_ns`).
6. Record occluded, ambiguous, or missing spans in `coverage.missing_observations`
   rather than guessing.
7. Set `review_status` to `"independent_human_reference"` and populate
   `provenance.origin_id` only after completing the blind pass without exposure
   to external labels.
8. Validate and hash your JSON using `blind_review_helper.py validate`.
"""

VIEWER_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>CHEST-02A Blind Review Viewer</title>
<style>
  body { font-family: system-ui, sans-serif; background: #111; color: #eee; margin: 16px; }
  .bar { display: flex; gap: 12px; align-items: center; flex-wrap: wrap; margin-bottom: 12px; }
  img { width: 100%; max-width: 1200px; border: 1px solid #333; background: #000; display: block; }
  input[type=range] { width: 420px; }
  code { background: #222; padding: 2px 6px; border-radius: 4px; }
  button { padding: 6px 10px; cursor: pointer; }
</style>
</head>
<body>
<h2>Blind Observation Review — <code id="ep"></code></h2>
<div class="bar">
  <button onclick="step(-1)">Prev</button>
  <button onclick="step(1)">Next</button>
  <input id="slider" type="range" min="0" max="0" value="0" oninput="show(+this.value)">
  <span id="meta"></span>
</div>
<img id="frame" alt="blind review frame">
<script src="frames_manifest.js"></script>
<script>
  const frames = window.BLIND_FRAMES || [];
  document.getElementById("ep").textContent = window.BLIND_EPISODE_ID || "unknown";
  const slider = document.getElementById("slider");
  slider.max = Math.max(0, frames.length - 1);
  let idx = 0;
  function show(i) {
    if (!frames.length) return;
    idx = Math.max(0, Math.min(frames.length - 1, i));
    slider.value = idx;
    const f = frames[idx];
    document.getElementById("frame").src = f.file;
    document.getElementById("meta").textContent =
      `frame ${idx + 1}/${frames.length} | rel_s=${f.rel_s.toFixed(3)} | log_time_ns=${f.log_time_ns}`;
  }
  function step(d) { show(idx + d); }
  document.addEventListener("keydown", (e) => {
    if (e.key === "ArrowLeft") step(-1);
    if (e.key === "ArrowRight") step(1);
  });
  show(0);
</script>
</body>
</html>
"""


def _ensure_outside_repo(out_dir: Path) -> None:
    resolved_out = out_dir.resolve()
    resolved_repo = REPO_ROOT.resolve()
    if resolved_out == resolved_repo or resolved_repo in resolved_out.parents:
        raise ValueError(
            f"Refusing to write blind review bundle inside repository ({resolved_out}). "
            "Export outside the repository to respect recording licensing boundaries."
        )


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def _find_forbidden_keys(obj: Any, prefix: str = "") -> list[str]:
    found: list[str] = []
    if isinstance(obj, dict):
        for k, v in obj.items():
            path = f"{prefix}.{k}" if prefix else k
            if k in FORBIDDEN_ANNOTATION_KEYS:
                found.append(path)
            found.extend(_find_forbidden_keys(v, path))
    elif isinstance(obj, list):
        for i, item in enumerate(obj):
            found.extend(_find_forbidden_keys(item, f"{prefix}[{i}]"))
    return found


def build_empty_template(
    episode_id: str,
    origin_ns: int,
    episode_start_ns: int,
    episode_end_ns: int,
    clock_domain: str,
    alignment_uncertainty_ns: int | None,
    hardware_capture_timestamps_present: bool,
    streams: list[dict[str, Any]],
) -> dict[str, Any]:
    """Create an unfilled, non-leading observation-v0.1 template with zero task hints."""
    return {
        "schema_version": "0.1",
        "review_status": "template_unfilled",
        "episode_id": episode_id,
        "clock": {
            "clock_domain": clock_domain,
            "origin_ns": origin_ns,
            "episode_start_ns": episode_start_ns,
            "episode_end_ns": episode_end_ns,
            "required_end_ns": episode_end_ns,
            "alignment_uncertainty_ns": alignment_uncertainty_ns,
            "hardware_capture_timestamps_present": hardware_capture_timestamps_present,
        },
        "streams": streams,
        "objects": [],
        "actors": [
            {"actor_id": "hand_left", "hand_side": "left"},
            {"actor_id": "hand_right", "hand_side": "right"},
            {"actor_id": "hand_both", "hand_side": "both"},
            {"actor_id": "scene", "hand_side": "none"},
        ],
        "coverage": {
            "complete_spans": [],
            "missing_observations": [],
        },
        "observations": [],
    }


def prepare_blind_pack(mcap_path: Path, out_dir: Path, fps: float) -> Path:
    """Export an anonymized local-only blind review pack outside the repository."""
    _ensure_outside_repo(out_dir)
    if fps <= 0:
        raise ValueError("fps must be positive")

    from mcap.reader import make_reader
    from mcap_protobuf.decoder import DecoderFactory
    from PIL import Image, ImageDraw

    digest = _sha256_file(mcap_path)
    episode_id = f"ep_blind_{digest[:12]}"
    bundle_dir = out_dir.resolve() / episode_id
    frames_dir = bundle_dir / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)

    cam_topics = [
        ("/left/wrist_camera_upright", "LEFT_WRIST", "rgb_wrist"),
        ("/ego_camera", "HEAD", "rgb_ego"),
        ("/right/wrist_camera_upright", "RIGHT_WRIST", "rgb_wrist"),
    ]

    with mcap_path.open("rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        summary = reader.get_summary()
        stats = summary.statistics
        t0 = stats.message_start_time
        t1 = stats.message_end_time
        duration_s = (t1 - t0) / 1e9
        available = {ch.topic for ch in summary.channels.values()}
        selected = [(t, lbl, mod) for t, lbl, mod in cam_topics if t in available]
        if not selected:
            raise ValueError("No supported raw camera topics found for blind frame export.")

        n_steps = max(1, int(duration_s * fps) + 1)
        sample_ns = [min(t1, t0 + int(round(i * 1e9 / fps))) for i in range(n_steps)]
        if sample_ns[-1] < t1:
            sample_ns.append(t1)

        best: dict[str, list[tuple[int, int, bytes | None]]] = {
            t: [(10**18, 0, None) for _ in sample_ns] for t, _, _ in selected
        }
        has_hw_ts = False
        for _, ch, msg, dec in reader.iter_decoded_messages(topics=[t for t, _, _ in selected]):
            lt = msg.log_time
            if hasattr(dec, "HasField") and "timestamp" in [fd.name for fd in dec.DESCRIPTOR.fields]:
                if dec.HasField("timestamp"):
                    has_hw_ts = True
            for i, tgt in enumerate(sample_ns):
                err = abs(lt - tgt)
                if err < best[ch.topic][i][0]:
                    best[ch.topic][i] = (err, lt, bytes(dec.data))

    w, h = 380, 214
    manifest: list[dict[str, Any]] = []
    for i, tgt in enumerate(sample_ns):
        canvas = Image.new("RGB", (w * len(selected) + 10 * (len(selected) - 1), h + 24), (16, 16, 16))
        draw = ImageDraw.Draw(canvas)
        rep_ts = tgt
        for c_idx, (topic, label, _) in enumerate(selected):
            _, lt, raw = best[topic][i]
            if raw is None:
                continue
            if c_idx == 1 or len(selected) == 1:
                rep_ts = lt
            im = Image.open(io.BytesIO(raw)).resize((w, h), Image.Resampling.BILINEAR)
            x0 = c_idx * (w + 10)
            canvas.paste(im, (x0, 20))
            draw.text((x0 + 4, 3), f"{label}  t={(lt - t0) / 1e9:6.3f}s", fill=(230, 230, 120))
        rel_file = f"frames/f_{i:04d}.jpg"
        canvas.save(bundle_dir / rel_file, quality=85)
        manifest.append({"index": i, "file": rel_file, "rel_s": round((rep_ts - t0) / 1e9, 4), "log_time_ns": rep_ts})

    streams = [
        {
            "stream_id": topic,
            "modality": modality,
            "sampling_period_ns": 16_680_000,
            "capture_timestamp_present": has_hw_ts,
            "calibration_present": topic == "/ego_camera",
            # When hardware capture timestamps are absent, alignment uncertainty is unknown (None), never 0.
            "alignment_uncertainty_ns": 1_000_000 if has_hw_ts else None,
        }
        for topic, _, modality in selected
    ]
    template = build_empty_template(
        episode_id=episode_id,
        origin_ns=t0,
        episode_start_ns=t0,
        episode_end_ns=t1,
        clock_domain="hardware_sync_clock" if has_hw_ts else "mcap_log_time",
        alignment_uncertainty_ns=1_000_000 if has_hw_ts else None,
        hardware_capture_timestamps_present=has_hw_ts,
        streams=streams,
    )

    (bundle_dir / "template_observation_v0.1.json").write_text(json.dumps(template, indent=2) + "\n", encoding="utf-8")
    (bundle_dir / "BLIND_PROTOCOL.md").write_text(BLIND_PROTOCOL_TEXT, encoding="utf-8")
    (bundle_dir / "index.html").write_text(VIEWER_HTML, encoding="utf-8")
    (bundle_dir / "frames_manifest.js").write_text(
        f"window.BLIND_EPISODE_ID = {json.dumps(episode_id)};\n"
        f"window.BLIND_FRAMES = {json.dumps(manifest, indent=2)};\n",
        encoding="utf-8",
    )
    return bundle_dir


def validate_submission(bundle_path: Path) -> dict[str, Any]:
    """Validate an observation JSON bundle and report whether it qualifies as a blind human reference."""
    data = json.loads(bundle_path.read_text(encoding="utf-8"))
    errors: list[str] = []

    forbidden = _find_forbidden_keys(data)
    if forbidden:
        errors.append(f"Forbidden annotation/leakage keys present: {forbidden}")

    try:
        import jsonschema

        schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
        validator = jsonschema.Draft202012Validator(schema)
        for err in sorted(validator.iter_errors(data), key=lambda e: list(e.path)):
            loc = ".".join(str(p) for p in err.path) or "<root>"
            errors.append(f"Schema error at {loc}: {err.message}")
    except ImportError:
        if data.get("schema_version") != "0.1":
            errors.append("schema_version must be '0.1'")

    ep_id = data.get("episode_id", "")
    for idx, obs in enumerate(data.get("observations", [])):
        if obs.get("earliest_ns", 0) > obs.get("latest_ns", -1):
            errors.append(f"observations[{idx}]: earliest_ns > latest_ns")
        if obs.get("episode_id") != ep_id:
            errors.append(f"observations[{idx}]: episode_id mismatch")

    clock = data.get("clock", {})
    if clock.get("episode_start_ns", 0) > clock.get("episode_end_ns", -1):
        errors.append("clock.episode_start_ns > clock.episode_end_ns")

    is_complete_human_ref = (
        not errors
        and data.get("review_status") == "independent_human_reference"
        and len(data.get("observations", [])) > 0
        and all(o.get("provenance", {}).get("blind_pass") is True for o in data.get("observations", []))
    )
    return {
        "valid_schema": len(errors) == 0,
        "independent_human_reference_complete": is_complete_human_ref,
        "review_status": data.get("review_status"),
        "observation_count": len(data.get("observations", [])),
        "errors": errors,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="CHEST-02A local-only blind human review helper")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_prep = sub.add_parser("prepare", help="Export an anonymized blind review bundle outside the repo")
    p_prep.add_argument("--mcap", required=True, type=Path)
    p_prep.add_argument("--out-dir", required=True, type=Path)
    p_prep.add_argument("--fps", type=float, default=2.0)

    p_val = sub.add_parser("validate", help="Validate a reviewer observation JSON bundle")
    p_val.add_argument("--bundle", required=True, type=Path)

    args = parser.parse_args()
    if args.cmd == "prepare":
        out = prepare_blind_pack(args.mcap, args.out_dir, args.fps)
        print(json.dumps({"status": "prepared_pending_independent_human_review", "bundle_dir": str(out)}, indent=2))
    else:
        res = validate_submission(args.bundle)
        print(json.dumps(res, indent=2))
        if not res["valid_schema"]:
            sys.exit(1)


if __name__ == "__main__":
    main()
