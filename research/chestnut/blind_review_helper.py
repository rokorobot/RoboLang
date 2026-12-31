"""CHEST-02A local-only blind human annotation preparation & validation helper.

Strictly separates an unexposed human reviewer from:
- raw MCAP filenames,
- vendor/model action labels (`*.actions.json`, webviewer manifests),
- CHEST-01 provisional timings and conclusions,
- expected event boundaries or verdicts.

CHEST-05C hardening:
- Defaults to NATIVE camera frame export (`--fps 0`) so short contact overlaps
  (e.g., 200-400 ms) are never lost between downsampled frames; optional
  `--start-s` / `--end-s` / `--fps` flags support focused native-rate review.
- Preserves exact per-camera `log_time_ns`, `rel_s`, and `frame_index` in every
  frame manifest entry and supports frame-by-frame & slow-motion playback.
- Never fabricates synchronization guarantees: `alignment_uncertainty_ns` is
  always `None` (unknown) unless an externally verified bound is supplied.
- Rejects synthetic provenance (`synthetic_fixture`, `syn://`, `syn_*`,
  `synthetic_clock`, synthetic origin IDs) from ever certifying
  `independent_human_reference_complete`.
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
import re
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

_SYNTHETIC_ORIGIN_RE = re.compile(
    r"(synthetic|fixture|control_suite|dummy|mock|auto|model|llm|bot)", re.IGNORECASE
)
_SYNTHETIC_EPISODE_RE = re.compile(r"(^syn_|synthetic|ctrl)", re.IGNORECASE)
_STREAM_NS_REF_RE = re.compile(r"^([^@\s]+)@(-?\d+)$")

BLIND_PROTOCOL_TEXT = """# CHEST-02A Blind Physical Observation Protocol

1. Do NOT inspect raw filenames, task titles, web previews, vendor proposals,
   or prior audit notes before freezing your completed observation JSON.
2. Open `index.html` locally in a browser. Only neutral camera feeds and exact
   per-camera raw timestamps (`rel_s`, `log_time_ns`, `frame_index`) are shown.
   Use single-frame stepping (ArrowLeft / ArrowRight) or slow playback (0.1x,
   0.25x, 0.5x) when marking contact and separation boundaries.
3. Assign neutral, stable IDs to each visible physical object (`obj_1`,
   `obj_2`, `surface_1`, etc.) and use the provided actor IDs (`hand_left`,
   `hand_right`, `hand_both`, `scene`).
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
5. For every observation, set `evidence_source` to `"blind_human_review"`,
   `evidence_class` to `"visual_evidence"`, record conservative `[earliest_ns,
   latest_ns]` bounds, explicit `measurement_uncertainty_ns` (or `null` if
   unknown), `visibility`, primary `sample_ref` (`topic@log_time_ns` on the
   declared stream within the observation interval), and `evidence_refs`
   (including the primary frame plus any supplementary camera views or
   transition bracketing frames).
6. Record occluded, ambiguous, or missing spans in `coverage.missing_observations`
   rather than guessing.
7. Set `review_status` to `"independent_human_reference"` and populate your
   human `provenance.origin_id` only after completing the blind pass without
   exposure to external labels.
8. Validate drafts with `blind_review_helper.py validate --bundle ...` and
   freeze finalized references with `blind_review_helper.py freeze --bundle ...
   --manifest ...` (recording submission and manifest SHA-256 hashes).
"""

VIEWER_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>CHEST-02A Blind Review Viewer</title>
<style>
  body { font-family: system-ui, sans-serif; background: #111; color: #eee; margin: 16px; }
  .bar { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; margin-bottom: 10px; }
  img { width: 100%; max-width: 1200px; border: 1px solid #333; background: #000; display: block; }
  input[type=range] { width: 380px; }
  code { background: #222; padding: 2px 6px; border-radius: 4px; }
  pre { background: #1a1a1a; padding: 8px; border: 1px solid #333; max-width: 1184px; overflow-x: auto; }
  button, select { padding: 5px 10px; cursor: pointer; }
</style>
</head>
<body>
<h2>Blind Observation Review — <code id="ep"></code></h2>
<div class="bar">
  <button onclick="step(-10)">-10</button>
  <button onclick="step(-1)">Prev (-1)</button>
  <button id="playBtn" onclick="togglePlay()">Play</button>
  <button onclick="step(1)">Next (+1)</button>
  <button onclick="step(10)">+10</button>
  <label>Speed:
    <select id="speed" onchange="restartIfPlaying()">
      <option value="0.1">0.1x</option>
      <option value="0.25" selected>0.25x</option>
      <option value="0.5">0.5x</option>
      <option value="1.0">1.0x</option>
    </select>
  </label>
  <input id="slider" type="range" min="0" max="0" value="0" oninput="show(+this.value)">
  <span id="meta"></span>
</div>
<img id="frame" alt="blind review frame">
<pre id="camMeta"></pre>
<script src="frames_manifest.js"></script>
<script>
  const frames = window.BLIND_FRAMES || [];
  const nominalFps = window.BLIND_NOMINAL_FPS || 60;
  document.getElementById("ep").textContent = window.BLIND_EPISODE_ID || "unknown";
  const slider = document.getElementById("slider");
  slider.max = Math.max(0, frames.length - 1);
  let idx = 0;
  let timer = null;
  function show(i) {
    if (!frames.length) return;
    idx = Math.max(0, Math.min(frames.length - 1, i));
    slider.value = idx;
    const f = frames[idx];
    document.getElementById("frame").src = f.file;
    document.getElementById("meta").textContent =
      `frame ${idx + 1}/${frames.length} | ref_rel_s=${f.ref_rel_s.toFixed(4)} | ref_log_time_ns=${f.ref_log_time_ns}`;
    const lines = Object.entries(f.cameras || {}).map(([name, c]) =>
      `${name.padEnd(12)} topic=${c.topic} idx=${c.frame_index} ` +
      `rel_s=${c.rel_s.toFixed(4)} log_time_ns=${c.log_time_ns}`
    );
    document.getElementById("camMeta").textContent = lines.join("\\n");
  }
  function step(d) { show(idx + d); }
  function stopPlay() {
    if (timer) { clearInterval(timer); timer = null; }
    document.getElementById("playBtn").textContent = "Play";
  }
  function startPlay() {
    stopPlay();
    const rate = parseFloat(document.getElementById("speed").value) || 0.25;
    const intervalMs = Math.max(16, Math.round(1000 / (nominalFps * rate)));
    document.getElementById("playBtn").textContent = "Pause";
    timer = setInterval(() => {
      if (idx >= frames.length - 1) { stopPlay(); return; }
      show(idx + 1);
    }, intervalMs);
  }
  function togglePlay() { if (timer) stopPlay(); else startPlay(); }
  function restartIfPlaying() { if (timer) startPlay(); }
  document.addEventListener("keydown", (e) => {
    if (e.key === "ArrowLeft" || e.key === ",") { stopPlay(); step(-1); }
    else if (e.key === "ArrowRight" || e.key === ".") { stopPlay(); step(1); }
    else if (e.key === " ") { e.preventDefault(); togglePlay(); }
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


def _nearest_frame(frames_list: list[tuple[int, int, bytes]], target_ns: int) -> tuple[int, int, bytes]:
    """Binary search for frame `(frame_index, log_time_ns, data)` nearest to `target_ns`."""
    lo, hi = 0, len(frames_list) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if frames_list[mid][1] < target_ns:
            lo = mid + 1
        else:
            hi = mid
    if lo > 0 and abs(frames_list[lo - 1][1] - target_ns) <= abs(frames_list[lo][1] - target_ns):
        return frames_list[lo - 1]
    return frames_list[lo]


def prepare_blind_pack(
    mcap_path: Path,
    out_dir: Path,
    *,
    fps: float = 0.0,
    start_s: float | None = None,
    end_s: float | None = None,
    alignment_uncertainty_ns: int | None = None,
) -> Path:
    """Export an anonymized local-only blind review pack outside the repository.

    - `fps == 0.0` (default): native frame rate (every frame of the reference camera).
    - `fps > 0.0`: uniform sampling at `fps` Hz (always preserving exact per-camera timestamps).
    - `alignment_uncertainty_ns`: remains `None` (unknown) unless an externally verified
      bound is explicitly provided. Populated timestamps alone never assert 1 ms sync.
    """
    _ensure_outside_repo(out_dir)
    if fps < 0:
        raise ValueError("fps must be >= 0 (0 means native frame rate)")
    if alignment_uncertainty_ns is not None and alignment_uncertainty_ns < 0:
        raise ValueError("alignment_uncertainty_ns must be >= 0 or None")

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
        available = {ch.topic for ch in summary.channels.values()}
        selected = [(t, lbl, mod) for t, lbl, mod in cam_topics if t in available]
        if not selected:
            raise ValueError("No supported raw camera topics found for blind frame export.")

        win_start_ns = t0 if start_s is None else t0 + int(round(start_s * 1e9))
        win_end_ns = t1 if end_s is None else t0 + int(round(end_s * 1e9))

        per_cam: dict[str, list[tuple[int, int, bytes]]] = {t: [] for t, _, _ in selected}
        cam_hw_ts: dict[str, bool] = {t: False for t, _, _ in selected}
        cam_counts: dict[str, int] = {t: 0 for t, _, _ in selected}

        for _, ch, msg, dec in reader.iter_decoded_messages(topics=[t for t, _, _ in selected]):
            topic = ch.topic
            idx_in_cam = cam_counts[topic]
            cam_counts[topic] += 1
            lt = msg.log_time
            if hasattr(dec, "HasField") and "timestamp" in [fd.name for fd in dec.DESCRIPTOR.fields]:
                if dec.HasField("timestamp"):
                    cam_hw_ts[topic] = True
            # Keep small 100 ms margin around window for nearest-neighbor pairing across cameras
            if (win_start_ns - 100_000_000) <= lt <= (win_end_ns + 100_000_000):
                per_cam[topic].append((idx_in_cam, lt, bytes(dec.data)))

    # Choose HEAD (/ego_camera) as reference clock when present, else first selected camera
    ref_topic = "/ego_camera" if "/ego_camera" in per_cam and per_cam["/ego_camera"] else selected[0][0]
    ref_frames = [fr for fr in per_cam[ref_topic] if win_start_ns <= fr[1] <= win_end_ns]
    if not ref_frames:
        raise ValueError("No frames found inside the requested export window.")

    if fps == 0.0:
        target_times = [fr[1] for fr in ref_frames]
        nominal_fps = (
            round((len(ref_frames) - 1) / ((ref_frames[-1][1] - ref_frames[0][1]) / 1e9), 2)
            if len(ref_frames) > 1
            else 60.0
        )
    else:
        span_s = (ref_frames[-1][1] - ref_frames[0][1]) / 1e9
        n_steps = max(1, int(span_s * fps) + 1)
        target_times = [min(ref_frames[-1][1], ref_frames[0][1] + int(round(i * 1e9 / fps))) for i in range(n_steps)]
        if target_times[-1] < ref_frames[-1][1]:
            target_times.append(ref_frames[-1][1])
        nominal_fps = fps

    w, h = 380, 214
    manifest: list[dict[str, Any]] = []
    for i, tgt_ns in enumerate(target_times):
        canvas = Image.new("RGB", (w * len(selected) + 10 * (len(selected) - 1), h + 24), (16, 16, 16))
        draw = ImageDraw.Draw(canvas)
        cam_entries: dict[str, dict[str, Any]] = {}
        ref_lt = tgt_ns
        for c_idx, (topic, label, _) in enumerate(selected):
            if not per_cam[topic]:
                continue
            f_idx, lt, raw = _nearest_frame(per_cam[topic], tgt_ns)
            if topic == ref_topic:
                ref_lt = lt
            im = Image.open(io.BytesIO(raw)).resize((w, h), Image.Resampling.BILINEAR)
            x0 = c_idx * (w + 10)
            canvas.paste(im, (x0, 20))
            rel_s = (lt - t0) / 1e9
            draw.text((x0 + 4, 3), f"{label} #{f_idx} t={rel_s:6.3f}s", fill=(230, 230, 120))
            cam_entries[label] = {
                "topic": topic,
                "frame_index": f_idx,
                # Exact decimal string so 64-bit nanosecond keys survive JS binary64 Number parsing
                "log_time_ns": str(lt),
                "rel_s": round(rel_s, 6),
            }
        rel_file = f"frames/f_{i:04d}.jpg"
        canvas.save(bundle_dir / rel_file, quality=85)
        manifest.append(
            {
                "index": i,
                "file": rel_file,
                "ref_rel_s": round((ref_lt - t0) / 1e9, 6),
                "ref_log_time_ns": str(ref_lt),
                "cameras": cam_entries,
            }
        )

    any_hw_ts = any(cam_hw_ts.values())
    streams = []
    for topic, _, modality in selected:
        c_frames = per_cam[topic]
        if len(c_frames) > 1:
            diffs = [c_frames[k + 1][1] - c_frames[k][1] for k in range(len(c_frames) - 1)]
            diffs.sort()
            period_ns: int | None = int(diffs[len(diffs) // 2])
        else:
            period_ns = None
        streams.append(
            {
                "stream_id": topic,
                "modality": modality,
                "sampling_period_ns": period_ns,
                "capture_timestamp_present": cam_hw_ts[topic],
                "calibration_present": topic == "/ego_camera",
                # Never fabricate 1 ms sync from timestamp presence alone; stays None unless verified
                "alignment_uncertainty_ns": alignment_uncertainty_ns,
            }
        )

    template = build_empty_template(
        episode_id=episode_id,
        origin_ns=t0,
        episode_start_ns=t0,
        episode_end_ns=t1,
        clock_domain="hardware_sync_clock" if any_hw_ts else "mcap_log_time",
        alignment_uncertainty_ns=alignment_uncertainty_ns,
        hardware_capture_timestamps_present=any_hw_ts,
        streams=streams,
    )

    (bundle_dir / "template_observation_v0.1.json").write_text(json.dumps(template, indent=2) + "\n", encoding="utf-8")
    (bundle_dir / "BLIND_PROTOCOL.md").write_text(BLIND_PROTOCOL_TEXT, encoding="utf-8")
    (bundle_dir / "index.html").write_text(VIEWER_HTML, encoding="utf-8")
    (bundle_dir / "frames_manifest.js").write_text(
        f"window.BLIND_EPISODE_ID = {json.dumps(episode_id)};\n"
        f"window.BLIND_NOMINAL_FPS = {json.dumps(nominal_fps)};\n"
        f"window.BLIND_FRAMES = {json.dumps(manifest, indent=2)};\n",
        encoding="utf-8",
    )
    return bundle_dir


def _resolve_manifest_file(manifest_path: Path) -> Path:
    return manifest_path / "frames_manifest.js" if manifest_path.is_dir() else manifest_path


def _load_export_manifest(manifest_path: Path) -> tuple[str, set[tuple[str, str]]]:
    """Load required non-empty episode_id and exact `(topic, log_time_ns)` pairs from `frames_manifest.js`."""
    target = _resolve_manifest_file(manifest_path)
    text = target.read_text(encoding="utf-8")

    m_ep = re.search(r"window\.BLIND_EPISODE_ID\s*=\s*(\".*?\");", text)
    if not m_ep:
        raise ValueError(f"Export manifest missing required window.BLIND_EPISODE_ID: {target}")
    ep_id = json.loads(m_ep.group(1))
    if not isinstance(ep_id, str) or not ep_id.strip():
        raise ValueError(f"Export manifest has empty window.BLIND_EPISODE_ID: {target}")

    if "window.BLIND_FRAMES = " not in text:
        raise ValueError(f"Export manifest missing window.BLIND_FRAMES: {target}")
    raw_frames = text.split("window.BLIND_FRAMES = ", 1)[1].strip().rstrip(";")
    frames = json.loads(raw_frames)
    if not isinstance(frames, list):
        raise ValueError(f"window.BLIND_FRAMES is not a list in {target}")

    valid_refs: set[tuple[str, str]] = set()
    for entry in frames:
        cameras = entry.get("cameras", {})
        if not isinstance(cameras, dict):
            continue
        for cam_info in cameras.values():
            topic = cam_info.get("topic")
            ts_ns = cam_info.get("log_time_ns")
            if topic is not None and ts_ns is not None:
                valid_refs.add((str(topic), str(ts_ns)))
    return ep_id, valid_refs


def validate_submission(bundle_path: Path, manifest_path: Path | None = None) -> dict[str, Any]:
    """Validate an observation JSON bundle, separating structural eligibility from human attestation.

    Fails closed if `jsonschema` is unavailable: never reports `valid_schema: True` or
    `independent_human_reference_complete: True` without running full Draft 2020-12
    JSON Schema validation AND shared evaluator semantic checks (actor/object declarations,
    hand consistency, stream/modality constraints, and episode-bounded camera references).

    When `manifest_path` (either `frames_manifest.js` or an export bundle directory) is supplied,
    every cited `<topic>@<log_time_ns>` reference is also verified verbatim against the local
    export manifest so nonexistent in-range timestamps are rejected at freeze time.
    """
    data = json.loads(bundle_path.read_text(encoding="utf-8"))
    errors: list[str] = []
    human_blockers: list[str] = []
    schema_validated = False
    manifest_verified: bool | None = None

    forbidden = _find_forbidden_keys(data)
    if forbidden:
        errors.append(f"Forbidden annotation/leakage keys present: {forbidden}")

    try:
        import jsonschema

        schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
        validator = jsonschema.Draft202012Validator(schema)
        schema_validated = True
        for err in sorted(validator.iter_errors(data), key=lambda e: list(e.path)):
            loc = ".".join(str(p) for p in err.path) or "<root>"
            errors.append(f"Schema error at {loc}: {err.message}")
    except ImportError:
        errors.append(
            "Required dependency 'jsonschema' is missing; JSON Schema validation did not run (fail closed)."
        )

    ep_id = str(data.get("episode_id", ""))
    clock = data.get("clock", {})
    ep_start = clock.get("episode_start_ns", 0)
    ep_end = clock.get("episode_end_ns", -1)
    if ep_start > ep_end:
        errors.append("clock.episode_start_ns > clock.episode_end_ns")

    observations = data.get("observations", [])
    for idx, obs in enumerate(observations):
        if obs.get("earliest_ns", 0) > obs.get("latest_ns", -1):
            errors.append(f"observations[{idx}]: earliest_ns > latest_ns")
        if obs.get("earliest_ns", 0) < ep_start or obs.get("latest_ns", 0) > ep_end:
            errors.append(f"observations[{idx}]: interval outside episode bounds")
        if obs.get("episode_id") != ep_id:
            errors.append(f"observations[{idx}]: episode_id mismatch")

    # Enforce evaluator physical modality, declared entity, stream, and timestamp-ref invariants
    try:
        from research.chestnut.evaluator import (
            AnnotationLeakageError,
            BundleValidationError,
            validate_bundle,
        )
    except ImportError:
        sys.path.insert(0, str(REPO_ROOT))
        from research.chestnut.evaluator import (
            AnnotationLeakageError,
            BundleValidationError,
            validate_bundle,
        )

    try:
        validate_bundle(data)
    except (AnnotationLeakageError, BundleValidationError) as exc:
        errors.append(f"Evaluator validation error: {exc}")

    # Verify exact camera topic + timestamp membership against local export manifest when provided
    manifest_refs: set[tuple[str, str]] | None = None
    if manifest_path is not None:
        manifest_verified = True
        try:
            m_ep_id, manifest_refs = _load_export_manifest(manifest_path)
            if not m_ep_id or ep_id != m_ep_id:
                errors.append(f"episode_id {ep_id!r} does not match export manifest episode_id {m_ep_id!r}")
                manifest_verified = False
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            errors.append(f"Failed to load export manifest {manifest_path}: {exc}")
            manifest_verified = False

    # Human attestation of independence (kept distinct from structural eligibility)
    is_human_claim = data.get("review_status") == "independent_human_reference"
    if not is_human_claim:
        human_blockers.append(f"review_status is {data.get('review_status')!r}, not 'independent_human_reference'")
    if not observations:
        human_blockers.append("observations list is empty")
    if clock.get("clock_domain") == "synthetic_clock":
        human_blockers.append("clock_domain is 'synthetic_clock'")
    if _SYNTHETIC_EPISODE_RE.search(ep_id):
        human_blockers.append(f"episode_id {ep_id!r} indicates a synthetic fixture")

    declared_stream_ids = {
        s.get("stream_id") for s in data.get("streams", []) if isinstance(s, dict) and s.get("stream_id")
    }
    for idx, obs in enumerate(observations):
        prov = obs.get("provenance", {})
        origin_id = str(prov.get("origin_id", ""))
        if prov.get("blind_pass") is not True:
            human_blockers.append(f"observations[{idx}]: provenance.blind_pass is not true")
        if obs.get("evidence_source") != "blind_human_review":
            human_blockers.append(
                f"observations[{idx}]: evidence_source is {obs.get('evidence_source')!r}, "
                "expected 'blind_human_review'"
            )
        if not origin_id or _SYNTHETIC_ORIGIN_RE.search(origin_id):
            human_blockers.append(f"observations[{idx}]: provenance.origin_id {origin_id!r} is synthetic/non-human")
        refs = obs.get("evidence_refs", [])
        if any(str(r).startswith("syn://") or "synthetic" in str(r).lower() for r in refs):
            human_blockers.append(f"observations[{idx}]: evidence_refs reference synthetic source")

        # Require exact `<stream_id>@<timestamp_ns>` refs for blind human submissions, check manifest
        # existence when supplied, AND require temporally relevant primary evidence on declared stream.
        obs_sid = obs.get("stream_id")
        obs_u = obs.get("measurement_uncertainty_ns")
        obs_tol = int(obs_u) if isinstance(obs_u, int) and not isinstance(obs_u, bool) and obs_u >= 0 else 0
        obs_lo = int(obs.get("earliest_ns", 0)) - obs_tol
        obs_hi = int(obs.get("latest_ns", -1)) + obs_tol
        parsed_ev_refs: list[tuple[str, int]] = []

        check_fields: list[tuple[str, str]] = [(f"evidence_refs[{r_i}]", str(r)) for r_i, r in enumerate(refs)]
        if obs.get("sample_ref") is not None:
            check_fields.append(("sample_ref", str(obs["sample_ref"])))
        for field_name, ref_str in check_fields:
            m_ref = _STREAM_NS_REF_RE.match(ref_str)
            if field_name.startswith("evidence_refs") and obs.get("evidence_source") == "blind_human_review":
                if not m_ref:
                    errors.append(
                        f"observations[{idx}].{field_name}: blind human evidence_ref {ref_str!r} "
                        "must use '<stream_id>@<log_time_ns>' format"
                    )
                    if manifest_path is not None:
                        manifest_verified = False
                    continue
            if m_ref:
                ref_stream, ref_ts_str = m_ref.group(1), m_ref.group(2)
                ref_ts = int(ref_ts_str)
                if ref_stream not in declared_stream_ids:
                    errors.append(f"observations[{idx}].{field_name}: undeclared stream {ref_stream!r}")
                    if manifest_path is not None:
                        manifest_verified = False
                elif manifest_refs is not None and (ref_stream, ref_ts_str) not in manifest_refs:
                    errors.append(
                        f"observations[{idx}].{field_name}: reference {ref_str!r} not found in export manifest"
                    )
                    manifest_verified = False
                if field_name == "sample_ref":
                    if ref_stream != obs_sid or not (obs_lo <= ref_ts <= obs_hi):
                        errors.append(
                            f"observations[{idx}].sample_ref: primary frame {ref_str!r} is not on declared "
                            f"stream {obs_sid!r} within [{obs_lo}, {obs_hi}]"
                        )
                        if manifest_path is not None:
                            manifest_verified = False
                else:
                    parsed_ev_refs.append((ref_stream, ref_ts))

        if parsed_ev_refs and obs.get("observation_mode") == "direct_observation":
            has_primary = any(
                r_stream == obs_sid and obs_lo <= r_ts <= obs_hi for r_stream, r_ts in parsed_ev_refs
            )
            if not has_primary:
                errors.append(
                    f"observations[{idx}].evidence_refs: no temporally relevant primary frame on declared "
                    f"stream {obs_sid!r} within [{obs_lo}, {obs_hi}]"
                )
                if manifest_path is not None:
                    manifest_verified = False

    structural_eligible = schema_validated and len(errors) == 0
    if manifest_path is not None and not structural_eligible:
        manifest_verified = False
    human_independence_attested = len(human_blockers) == 0
    is_complete_human_ref = structural_eligible and human_independence_attested
    return {
        "schema_validated": schema_validated,
        "valid_schema": structural_eligible,
        "structural_eligible": structural_eligible,
        "manifest_verified": manifest_verified,
        "human_independence_attested": human_independence_attested,
        "independent_human_reference_complete": is_complete_human_ref,
        "review_status": data.get("review_status"),
        "observation_count": len(observations),
        "errors": errors,
        "human_reference_blockers": human_blockers[:20],
    }


def freeze_reference(
    bundle_path: Path,
    manifest_path: Path | None,
    *,
    output_path: Path | None = None,
) -> dict[str, Any]:
    """Strict reference-freezing operation separated from draft validation.

    Requires ALL FOUR gates before freezing:
    1. Present, parseable local export manifest with matching non-empty episode_id.
    2. Full JSON Schema + evaluator + temporal-relevance structural eligibility.
    3. Exact `(topic, log_time_ns)` manifest verification for every cited frame.
    4. Human attestation fields (provenance & blind_pass; independence itself
       remains a human declaration that software cannot independently prove).

    Records SHA-256 hashes of both the accepted submission and its export manifest.
    """
    freeze_blockers: list[str] = []
    if manifest_path is None:
        freeze_blockers.append("Export manifest (--manifest) is required to freeze a human reference.")
        return {
            "frozen": False,
            "episode_id": None,
            "submission_sha256": _sha256_file(bundle_path) if bundle_path.exists() else None,
            "manifest_sha256": None,
            "freeze_blockers": freeze_blockers,
            "validation": None,
            "independence_note": "Human independence is a human declaration; software verifies structural fields only.",
        }

    manifest_file = _resolve_manifest_file(manifest_path)
    if not manifest_file.exists():
        freeze_blockers.append(f"Export manifest file does not exist: {manifest_file}")
        return {
            "frozen": False,
            "episode_id": None,
            "submission_sha256": _sha256_file(bundle_path) if bundle_path.exists() else None,
            "manifest_sha256": None,
            "freeze_blockers": freeze_blockers,
            "validation": None,
            "independence_note": "Human independence is a human declaration; software verifies structural fields only.",
        }

    val = validate_submission(bundle_path, manifest_path=manifest_file)
    if not val["schema_validated"]:
        freeze_blockers.append("JSON Schema validation did not execute.")
    if not val["structural_eligible"]:
        freeze_blockers.append("Submission failed structural/temporal-relevance validation.")
    if val["manifest_verified"] is not True:
        freeze_blockers.append("Submission failed export manifest verification.")
    if not val["human_independence_attested"]:
        freeze_blockers.append("Human independence attestation fields are incomplete.")

    frozen = len(freeze_blockers) == 0
    raw_data = json.loads(bundle_path.read_text(encoding="utf-8"))
    record: dict[str, Any] = {
        "frozen": frozen,
        "episode_id": raw_data.get("episode_id"),
        "observation_count": val["observation_count"],
        "submission_sha256": _sha256_file(bundle_path),
        "manifest_sha256": _sha256_file(manifest_file),
        "freeze_blockers": freeze_blockers,
        "validation": val,
        "independence_note": "Human independence is a human declaration; software verifies structural fields only.",
    }
    if output_path is not None and frozen:
        _ensure_outside_repo(output_path)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    return record


def main() -> None:
    parser = argparse.ArgumentParser(description="CHEST-02A local-only blind human review helper")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_prep = sub.add_parser("prepare", help="Export an anonymized blind review bundle outside the repo")
    p_prep.add_argument("--mcap", required=True, type=Path)
    p_prep.add_argument("--out-dir", required=True, type=Path)
    p_prep.add_argument("--fps", type=float, default=0.0, help="0 = native frame rate (default)")
    p_prep.add_argument("--start-s", type=float, default=None, help="Optional relative start time (s)")
    p_prep.add_argument("--end-s", type=float, default=None, help="Optional relative end time (s)")
    p_prep.add_argument(
        "--alignment-uncertainty-ns",
        type=int,
        default=None,
        help="Externally verified cross-stream alignment bound in ns (default: None / unknown)",
    )

    p_val = sub.add_parser("validate", help="Validate a reviewer draft observation JSON bundle")
    p_val.add_argument("--bundle", required=True, type=Path)
    p_val.add_argument(
        "--manifest",
        type=Path,
        default=None,
        help="Optional path to local export frames_manifest.js or bundle directory for exact frame-ref check",
    )

    p_frz = sub.add_parser("freeze", help="Strictly freeze an independent human reference with manifest & hashes")
    p_frz.add_argument("--bundle", required=True, type=Path)
    p_frz.add_argument("--manifest", type=Path, default=None, help="Required local export frames_manifest.js or dir")
    p_frz.add_argument("--out", type=Path, default=None, help="Optional outside-repo path to write freeze receipt")

    args = parser.parse_args()
    if args.cmd == "prepare":
        out = prepare_blind_pack(
            args.mcap,
            args.out_dir,
            fps=args.fps,
            start_s=args.start_s,
            end_s=args.end_s,
            alignment_uncertainty_ns=args.alignment_uncertainty_ns,
        )
        print(json.dumps({"status": "prepared_pending_independent_human_review", "bundle_dir": str(out)}, indent=2))
    elif args.cmd == "validate":
        res = validate_submission(args.bundle, manifest_path=args.manifest)
        print(json.dumps(res, indent=2))
        if not res["valid_schema"]:
            sys.exit(1)
    else:
        res = freeze_reference(args.bundle, args.manifest, output_path=args.out)
        print(json.dumps(res, indent=2))
        if not res["frozen"]:
            sys.exit(1)


if __name__ == "__main__":
    main()
