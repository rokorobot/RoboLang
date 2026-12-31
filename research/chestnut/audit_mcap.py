"""Annotation-blind MCAP stream, clock, calibration, and sensor audit for CHEST-01.

Standalone script outside the `robolang` package. Requires optional third-party
packages in an isolated environment: `mcap`, `mcap-protobuf-support`, `numpy`, `pillow`.

Usage:
    python research/chestnut/audit_mcap.py --mcap /path/to/open_box.mcap
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np
from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory
from PIL import Image


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def analyze_times(arr_ns: list[int] | np.ndarray) -> dict[str, Any]:
    arr = np.asarray(arr_ns, dtype=np.int64)
    n = len(arr)
    if n == 0:
        return {}
    if n == 1:
        return {"n": 1, "first_ns": int(arr[0]), "last_ns": int(arr[0])}
    diffs = np.diff(arr)
    span_s = (arr[-1] - arr[0]) / 1e9
    max_gap_idx = int(np.argmax(diffs))
    return {
        "n": n,
        "first_ns": int(arr[0]),
        "last_ns": int(arr[0] if n == 1 else arr[-1]),
        "span_s": round(span_s, 6),
        "mean_hz": round((n - 1) / span_s, 3) if span_s > 0 else None,
        "median_dt_ms": round(float(np.median(diffs)) / 1e6, 4),
        "min_dt_ms": round(float(np.min(diffs)) / 1e6, 4),
        "p99_dt_ms": round(float(np.percentile(diffs, 99)) / 1e6, 4),
        "max_gap_ms": round(float(diffs[max_gap_idx]) / 1e6, 4),
        "max_gap_at_rel_s": round((arr[max_gap_idx] - arr[0]) / 1e9, 4),
        "duplicates": int(np.sum(diffs == 0)),
        "backwards": int(np.sum(diffs < 0)),
    }


def audit_mcap(path: Path) -> dict[str, Any]:
    with path.open("rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        summary = reader.get_summary()
        stats = summary.statistics
        t0 = stats.message_start_time
        t1 = stats.message_end_time

        attachments = [
            {"name": a.name, "media_type": a.media_type, "length": len(a.data)}
            for a in reader.iter_attachments()
        ]
        metadata = [
            {"name": m.name, "metadata": dict(m.metadata)}
            for m in reader.iter_metadata()
        ]

        channel_meta: dict[str, dict[str, Any]] = {}
        for cid, ch in summary.channels.items():
            schema = summary.schemas.get(ch.schema_id)
            channel_meta[ch.topic] = {
                "channel_id": cid,
                "schema": schema.name if schema else None,
                "schema_encoding": schema.encoding if schema else None,
                "message_encoding": ch.message_encoding,
                "metadata": dict(ch.metadata),
                "summary_count": stats.channel_message_counts.get(cid, 0),
            }

        log_times: dict[str, list[int]] = defaultdict(list)
        pub_times: dict[str, list[int]] = defaultdict(list)
        ts_field_set: dict[str, bool | None] = {}
        frame_ids: dict[str, set[str]] = defaultdict(set)

        joint_info: dict[str, dict[str, Any]] = {}
        pose_stats: dict[str, dict[str, Any]] = defaultdict(
            lambda: {"pos": [], "quat_norms": [], "nan_count": 0, "zero_pos": 0}
        )
        calibs: dict[str, list[dict[str, Any]]] = defaultdict(list)
        img_stats: dict[str, dict[str, Any]] = defaultdict(
            lambda: {
                "formats": set(),
                "dims": set(),
                "encodings": set(),
                "sizes": [],
                "prev_hash": None,
                "consec_dups": 0,
                "unique_hashes": set(),
            }
        )

        for schema, channel, message, decoded in reader.iter_decoded_messages():
            topic = channel.topic
            log_times[topic].append(message.log_time)
            pub_times[topic].append(message.publish_time)
            if topic not in ts_field_set:
                if hasattr(decoded, "HasField") and "timestamp" in [
                    fd.name for fd in decoded.DESCRIPTOR.fields
                ]:
                    ts_field_set[topic] = decoded.HasField("timestamp")
                else:
                    ts_field_set[topic] = None
            fid = getattr(decoded, "frame_id", None)
            if fid is not None:
                frame_ids[topic].add(fid)

            sname = schema.name if schema else ""
            if sname == "foxglove.JointStates":
                if topic not in joint_info:
                    names = [j.name for j in decoded.joints]
                    j0 = decoded.joints[0] if decoded.joints else None
                    fields = [fd.name for fd in j0.DESCRIPTOR.fields] if j0 else []
                    joint_info[topic] = {
                        "joint_names": names,
                        "joint_count": len(names),
                        "proto_fields": fields,
                        "pos_min": np.full(len(names), np.inf),
                        "pos_max": np.full(len(names), -np.inf),
                        "pos_nan": 0,
                        "all_zero_msgs": 0,
                        "vel_present": 0,
                        "eff_present": 0,
                    }
                ji = joint_info[topic]
                pos = np.array([j.position for j in decoded.joints], dtype=float)
                if np.isnan(pos).any():
                    ji["pos_nan"] += 1
                else:
                    ji["pos_min"] = np.minimum(ji["pos_min"], pos)
                    ji["pos_max"] = np.maximum(ji["pos_max"], pos)
                if np.all(pos == 0):
                    ji["all_zero_msgs"] += 1
                if "velocity" in ji["proto_fields"] and any(
                    j.HasField("velocity") for j in decoded.joints
                ):
                    ji["vel_present"] += 1
                if "effort" in ji["proto_fields"] and any(
                    j.HasField("effort") for j in decoded.joints
                ):
                    ji["eff_present"] += 1

            elif sname == "foxglove.PoseInFrame":
                p = decoded.pose.position
                q = decoded.pose.orientation
                vals = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
                if any(math.isnan(v) or math.isinf(v) for v in vals):
                    pose_stats[topic]["nan_count"] += 1
                else:
                    pose_stats[topic]["pos"].append((p.x, p.y, p.z))
                    pose_stats[topic]["quat_norms"].append(
                        math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
                    )
                    if p.x == 0 and p.y == 0 and p.z == 0:
                        pose_stats[topic]["zero_pos"] += 1

            elif sname == "foxglove.CameraCalibration":
                calibs[topic].append(
                    {
                        "frame_id": decoded.frame_id,
                        "width": decoded.width,
                        "height": decoded.height,
                        "distortion_model": decoded.distortion_model,
                        "D": list(decoded.D),
                        "K": list(decoded.K),
                        "R": list(decoded.R),
                        "P": list(decoded.P),
                    }
                )

            elif sname == "foxglove.CompressedImage":
                st = img_stats[topic]
                st["formats"].add(decoded.format)
                if not st["dims"]:
                    im = Image.open(io.BytesIO(decoded.data))
                    st["dims"].add((im.width, im.height))
                st["sizes"].append(len(decoded.data))
                h = hashlib.sha256(decoded.data).hexdigest()[:16]
                if h == st["prev_hash"]:
                    st["consec_dups"] += 1
                st["prev_hash"] = h
                st["unique_hashes"].add(h)

            elif sname == "foxglove.RawImage":
                st = img_stats[topic]
                st["dims"].add((decoded.width, decoded.height, decoded.step))
                st["encodings"].add(decoded.encoding)
                st["sizes"].append(len(decoded.data))
                h = hashlib.sha256(decoded.data).hexdigest()[:16]
                if h == st["prev_hash"]:
                    st["consec_dups"] += 1
                st["prev_hash"] = h
                st["unique_hashes"].add(h)

    report: dict[str, Any] = {
        "file": {
            "byte_size": path.stat().st_size,
            "sha256": sha256_file(path),
            "message_count": stats.message_count,
            "start_ns": t0,
            "end_ns": t1,
            "duration_s": round((t1 - t0) / 1e9, 6),
            "attachment_count": len(attachments),
            "metadata_count": len(metadata),
        },
        "attachments": attachments,
        "metadata": metadata,
        "channels": {},
        "joints": {},
        "poses": {},
        "calibrations": {},
        "images": {},
    }

    for topic in sorted(channel_meta):
        lt = np.asarray(log_times[topic], dtype=np.int64)
        pt = np.asarray(pub_times[topic], dtype=np.int64)
        diff_lp = lt - pt
        report["channels"][topic] = {
            **channel_meta[topic],
            "frame_ids": sorted(frame_ids[topic]),
            "protobuf_timestamp_set": ts_field_set.get(topic),
            "log_time": analyze_times(lt),
            "start_offset_ms": round((lt[0] - t0) / 1e6, 3) if len(lt) else None,
            "end_offset_ms": round((t1 - lt[-1]) / 1e6, 3) if len(lt) else None,
            "log_minus_pub_ms": {
                "min": round(float(diff_lp.min()) / 1e6, 4),
                "max": round(float(diff_lp.max()) / 1e6, 4),
            }
            if len(lt)
            else None,
        }

    for topic, ji in joint_info.items():
        report["joints"][topic] = {
            "joint_count": ji["joint_count"],
            "joint_names": ji["joint_names"],
            "proto_fields": ji["proto_fields"],
            "pos_min": [round(float(x), 4) for x in ji["pos_min"]],
            "pos_max": [round(float(x), 4) for x in ji["pos_max"]],
            "pos_nan": ji["pos_nan"],
            "all_zero_msgs": ji["all_zero_msgs"],
            "vel_present": ji["vel_present"],
            "eff_present": ji["eff_present"],
        }

    for topic, ps in pose_stats.items():
        pos = np.array(ps["pos"], dtype=float)
        qn = np.array(ps["quat_norms"], dtype=float)
        step_dist = np.linalg.norm(np.diff(pos, axis=0), axis=1) if len(pos) > 1 else np.array([])
        report["poses"][topic] = {
            "count": len(pos),
            "nan_count": ps["nan_count"],
            "zero_pos": ps["zero_pos"],
            "pos_min": [round(float(x), 4) for x in pos.min(axis=0)],
            "pos_max": [round(float(x), 4) for x in pos.max(axis=0)],
            "quat_norm_min": round(float(qn.min()), 6),
            "quat_norm_max": round(float(qn.max()), 6),
            "max_step_m": round(float(step_dist.max()), 5) if len(step_dist) else None,
        }

    for topic, clist in calibs.items():
        unique = []
        for c in clist:
            if c not in unique:
                unique.append(c)
        report["calibrations"][topic] = {
            "total_msgs": len(clist),
            "unique_configs": len(unique),
            "first": unique[0] if unique else None,
        }

    for topic, st in img_stats.items():
        sizes = np.array(st["sizes"])
        report["images"][topic] = {
            "count": len(sizes),
            "formats": sorted(st["formats"]),
            "dims": [list(d) for d in sorted(st["dims"])],
            "encodings": sorted(st["encodings"]),
            "size_median_kb": round(float(np.median(sizes)) / 1024, 2),
            "unique_hashes": len(st["unique_hashes"]),
            "consec_dups": st["consec_dups"],
        }

    return report


def main() -> None:
    parser = argparse.ArgumentParser(description="CHEST-01 annotation-blind MCAP audit")
    parser.add_argument("--mcap", required=True, type=Path, help="Path to local read-only MCAP file")
    parser.add_argument("--out", type=Path, help="Optional path to write JSON audit report")
    args = parser.parse_args()

    result = audit_mcap(args.mcap)
    text = json.dumps(result, indent=2)
    if args.out:
        args.out.write_text(text + "\n", encoding="utf-8")
    else:
        print(text)


if __name__ == "__main__":
    main()
