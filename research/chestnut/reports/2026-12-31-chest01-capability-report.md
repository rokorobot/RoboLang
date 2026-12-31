# CHEST-01: Chestnut Aero `open_box.mcap` Feasibility & Capability Report

**Date:** 2026-12-31  
**Workstream:** CHEST-01 (bounded offline feasibility audit supporting H4 evidence verification)  
**Scope:** Single-file raw MCAP inspection of `open_box.mcap` outside the core RoboLang package,
grammar, runtime, backends, and benchmark sets.  
**Decision:** **CONDITIONAL GO** for CHEST-02A + CHEST-04/05 (visual+kinematic claims A–D and
honest `UNVERIFIED` gating on E–F); **NO-GO** for quantitative force or tactile-grounded load
transfer verification on this sample.

> **Provisional Status & Licensing Review Notice (2026-12-31):** All event timings in Sections 4–5
> are **provisional research observations** from an initial audit pass, **not** a frozen
> independent human reference (Owner Decision #6). Raw MCAP bytes, extracted frames, and verbatim
> third-party step strings are excluded from this repository pending explicit recording license
> confirmation from Chestnut Robotics. Step descriptions in Section 5 are paraphrased summaries
> for discrepancy documentation only.

---

## 1. Executive Summary

`open_box.mcap` is a structurally sound, clean 42.77 s pre-tactile bimanual recording from
**2026-08-11** — four months before Chestnut's Format 1.1 specification (`2026-12-22`). Five
findings govern every downstream decision:

1. **Incompatible with `aero-umi-data-sdk` v1.1.0.** The recording carries zero MCAP metadata
   records and zero attachments (`format_version` absent), so `examples/summary.py` fails
   immediately with `ValueError: format unknown`. Topic names, camera encoding (JPEG vs H.265),
   joint schemas (19 joints vs 15), and calibration layout all differ from Format 1.1. Generic
   `mcap` + `mcap-protobuf-support` decodes 100% of the 121,332 messages cleanly.
2. **Zero tactile and zero force instrumentation.** The file contains no tactile channels, no
   force channels, and no populated `JointStates.effort` or `velocity` fields (`0 / 85,363`
   messages). Wrist camera inspection confirms the demonstrator is wearing an earlier pre-tactile
   Aero UMI prototype with red fabric/rubber fingertip thimbles and HTC Vive trackers.
3. **Strong visual + kinematic streams, but missing wrist calibration and hardware capture
   timestamps.** All 3 cameras run at ~60 Hz with zero frozen or duplicate frames (`1280×720`
   upright wrists, `424×240` RGB-D head camera), poses run at 200 Hz, and 19 finger joints/hand
   run at ~998 Hz. However, protobuf internal `timestamp` fields are unset (`0 ns`) on all 11
   topics (only MCAP `log_time == publish_time` exists), wrist cameras have zero intrinsics or
   extrinsics, `/tf_static` is absent, and the world pose axes are non-REP-103 (`+x` downward,
   `+z` leftward).
4. **The ~32 s webviewer discrepancy is a real model-proposal error, not a global clock offset.**
   Early anchors align within ~0.0–0.2 s between `open_box.mcap` (`42.770 s`) and the webviewer
   (`42.700 s`, `stepsModel: "gemini-2.5-pro"`). The model mislabeled ~4.8 s of left-seam cutting
   (`27.4–32.2 s`) as still being "swap the knife", then mislabeled ~4.8 s of empty-handed box
   opening (`33.1–37.9 s`, with the red knife visibly resting on the mat) as "cut open the tape
   on the left side".
5. **High research value for RoboLang's verification layer.** Even without tactile data, this
   recording is an unusually rich benchmark for independent verification: it contains a real
   in-episode negative control for handover (`t = 3–10 s`, bilateral grasp & closer hands with no
   ownership transfer), a two-stage actual handover (`21.45–22.20 s` transfer + `22.7–27.4 s`
   bimanual reorientation), a set-down where four-finger flexion barely changes (`32.4–33.2 s`),
   a clear closed-to-open final state (`41.5–42.73 s`), and a clean boundary where mechanical load
   transfer (E) and force (F) must honestly return `UNVERIFIED` / missing modality.

---

## 2. Provenance, Integrity, Version, SDK Compatibility & Licensing

### Provenance & Integrity

- **Source folder:** Google Drive `1EDEYgVrXIeh9Maz7JV2nP-DefTTyUk4S` (6 `.mcap` files:
  `fold_towel.mcap`, `install_Screw.mcap`, `open_box.mcap`, `plug_usb.mcap`,
  `uninstall_Screw.mcap`, `wipe_table.mcap`; no README or LICENSE file present).
- **File ID:** `1KFmGKTGyA9exPIHnjfUky8p-IyZXgOJG` (`open_box.mcap`).
- **Retrieval date:** 2026-12-31.
- **Local storage:** Read-only (`chmod 444`) outside the repository at
  `/tmp/chestnut-audit/open_box.mcap`.
- **Byte size:** `1,255,011,661` bytes (1.1688 GiB / 1.255 GB).
- **SHA-256:** `340a9a5f634cd477efa66b06b6173d58960c9e81962ca85b36f76e87ba61b089`.
- **`mcap doctor` (mcap CLI v0.4.0 / `mcap-rust/0.25.1`):** Exit code `0` (no structural errors or
  warnings).
- **`mcap info`:** Exit code `0`; writer library `mcap-python/1.4.0`; `121,332` messages across
  `1,532` zstd-compressed chunks (`1.73 GB` uncompressed → `1.25 GB` compressed, 27.69% savings);
  `11` channels, `5` protobuf schemas, `0` attachments, `0` metadata records.
- **Recording span:** `2026-08-11T22:18:36.848406000Z` (`1786486716848406000 ns`) to
  `2026-08-11T22:19:19.618881000Z` (`1786486759618881000 ns`), total `42.770475 s`.

### SDK Compatibility Check (Unsuccessful Check Documented)

- **Tested SDK:** `https://github.com/Chestnut-Robotics/aero-umi-data-sdk` @ commit
  `8bd12ad977b5d45052c076fd470cd5d787852798` (`umi_data.__version__ == "1.1.0"`, supports
  `FORMATS = ("1.1",)`).
- **Command:** `python examples/summary.py /tmp/chestnut-audit/open_box.mcap`
- **Result:** Exit code `1`:
  `ValueError: /tmp/chestnut-audit/open_box.mcap: format unknown, but umi_data 1.1.0 reads format 1.1`
- **Root causes of incompatibility (not corruption):**
  - Missing `dataset` metadata record (`format_version`) and all four Format 1.1 attachments
    (`calibration.yaml`, `scene.json`, `tactile_layout.json`, `episode_000000.actions.json`).
  - Pre-1.1 topic topology (`/ego_camera`, `/ego_depth`, `/left/umi_pose`, `/left/joint_states`,
    `/left/wrist_camera_upright`, etc.) vs Format 1.1 (`/head/camera_{left,right}/image`,
    `/hand/{side}/base_link/pose`, `/hand/{side}/joint_states`, `/hand/{side}/tactile/...`,
    `/hand/{side}/force/...`, `/tf`, `/tf_static`).
  - Image encoding uses `foxglove.CompressedImage` (JPEG, ~60 Hz) + `foxglove.RawImage` (depth,
    `16UC1`) rather than `foxglove.CompressedVideo` (H.265, 30 Hz).
  - Joint messages carry 19 joints/hand (`{side}_{finger}_mcp_*` + 4 coupled `*_dip`) rather than
    Format 1.1's 15 joints/hand (`{finger}_cmc_*`).
- **Fallback reader:** Generic `mcap` + `mcap-protobuf-support` reads every channel and decodes all
  121,332 messages with zero errors.

### Licensing Terms

- **`aero-umi-data-sdk` source code:** Apache License 2.0.
- **`aero-umi-data-sdk/assets/` (Aero UMI / Aero Hand URDFs and meshes):** PolyForm Internal Use
  License 1.0.0 (internal use permitted; redistribution prohibited).
- **Recordings (`open_box.mcap`):** **Unspecified / unverified.** The SDK README refers users to
  "the terms of use in the README of the data folder", but the public Google Drive folder contains
  no README or LICENSE file, `chestnut-robotics.github.io/docs/data/sample-data/` is still a draft
  placeholder, and `open_box.mcap` has zero embedded metadata or attachments.
- **Policy applied:** Treat `open_box.mcap` and all extracted frames / raw payloads as restricted.
  Zero raw data, video frames, or verbatim third-party payloads are committed to this repository.
  Written permission / explicit terms from Chestnut (`support@chestnut.bot`) are required before
  redistributing any derived clips, frames, or public benchmark fixtures built from this file.

---

## 3. Sensor Stream, Clock, Synchronization & Calibration Inventory

All 11 channels use `protobuf` message encoding with empty channel metadata dicts (`{}`). Across
all 121,332 messages: **0 duplicate `log_time` values, 0 backwards timestamp jumps, 0 `log_time !=
publish_time` discrepancies, 0 NaN/Inf values, 0 all-zero poses or joint messages, and 0 frozen
or duplicate image frames.**

| Topic | Schema | Count | Actual Hz | Median dt (ms) | p99 dt (ms) | Max gap (ms) @ rel_s | Start / End skew (ms) | Frame ID |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `/right/joint_states` | `foxglove.JointStates` | 42,694 | 998.83 | 0.909 | 3.902 | 40.448 @ 21.20 s | 0.0 / 27.4 | *(none)* |
| `/left/joint_states` | `foxglove.JointStates` | 42,669 | 998.25 | 0.893 | 3.995 | 35.984 @ 32.80 s | 0.7 / 27.0 | *(none)* |
| `/ego_camera_pose` | `foxglove.PoseInFrame` | 8,546 | 199.92 | 5.005 | 6.130 | 15.938 @ 31.37 s | 0.2 / 28.5 | `world` |
| `/left/umi_pose` | `foxglove.PoseInFrame` | 8,549 | 200.00 | 5.006 | 6.082 | 8.962 @ 22.95 s | 1.0 / 29.4 | `world` |
| `/right/umi_pose` | `foxglove.PoseInFrame` | 8,548 | 199.97 | 5.005 | 6.068 | 10.260 @ 3.29 s | 1.6 / 28.2 | `world` |
| `/ego_camera` | `foxglove.CompressedImage` | 2,555 | 59.76 | 16.691 | 20.035 | 22.658 @ 42.69 s | 2.5 / 27.9 | `ego/camera` |
| `/ego_depth` | `foxglove.RawImage` | 2,555 | 59.76 | 16.688 | 20.172 | 22.660 @ 42.69 s | 3.1 / 27.7 | `ego/camera` |
| `/right/wrist_camera_upright` | `foxglove.CompressedImage` | 2,566 | 59.98 | 16.678 | 23.762 | 31.462 @ 42.73 s | 6.2 / 0.0 | `right/wrist_camera_upright` |
| `/left/wrist_camera_upright` | `foxglove.CompressedImage` | 2,562 | 59.95 | 16.690 | 23.433 | 33.276 @ 13.57 s | 27.8 / 21.7 | `left/wrist_camera_upright` |
| `/ego_color_info` | `foxglove.CameraCalibration` | 44 | 1.02 | 1003.9 | 1009.6 | 1010.1 @ 12.12 s | 2.0 / 528.7 | `ego/camera` |
| `/ego_depth_info` | `foxglove.CameraCalibration` | 44 | 1.02 | 1003.9 | 1009.6 | 1010.1 @ 12.12 s | 2.0 / 528.7 | `ego/camera` |

### Critical Clock, Calibration & Modality Findings

1. **No internal hardware capture timestamps:** Every protobuf message on all 11 topics leaves its
   internal `timestamp` field unset (`HasField("timestamp") == False`, reads `0 ns`). Only the MCAP
   container's `log_time` (identical to `publish_time` everywhere) is present. Cross-stream
   synchronization therefore reflects host logging time rather than verified `< 1 ms` hardware
   exposure alignment.
2. **Paired RGB-D head stream (low resolution, high depth dropout):**
   - `/ego_camera` is `424×240` RGB JPEG (median 37.3 KB, 2,555/2,555 unique hashes).
   - `/ego_depth` is `424×240` `16UC1` raw depth (198.75 KB/frame, 2,555/2,555 unique hashes),
     paired within `0.05–2.29 ms` (median `0.125 ms`) of `/ego_camera`. Values are consistent with
     millimeters (median valid depth `469–961 mm`). However, **36% to 60% of depth pixels are
     zero/invalid** (`nonzero_pct` drops to `45.95%` during transfer at `25.09 s` and `40.28%` near
     the end at `41.82 s`).
   - `/ego_color_info` and `/ego_depth_info` publish identical constant `plumb_bob` intrinsics
     (`fx=213.27, fy=212.98, cx=215.16, cy=120.17`, 5-term `D`, identity `R`).
3. **High-resolution wrist cameras lack all calibration:** `/left/wrist_camera_upright` and
   `/right/wrist_camera_upright` are sharp `1280×720` RGB JPEGs (~196–208 KB median, 100% unique,
   already oriented upright, only 1 single-frame ~31–33 ms drop each). Neither has a
   `CameraCalibration` topic or static hand-to-camera extrinsic transform in the file, so 3D world
   points cannot be projected into wrist images using the file alone.
4. **Joint states (19/hand, positions only):** Both hands publish 19 joints (15 measured + 4 DIP
   joints coupled linearly to PIP with Pearson `r = 0.9996–0.99999`, median `DIP/PIP ≈ 0.81–0.83`).
   `velocity` and `effort` are unset on all 85,363 messages. Noticeable transient gaps occur in
   joint logging right near key task events (`40.45 ms` on right joints at `t = 21.20 s`, `35.98 ms`
   on left joints at `t = 32.80 s`).
5. **World poses lack documented axes and extrinsics:** All three 200 Hz `PoseInFrame` streams have
   unit quaternions (`norm == 1.000000`) and smooth motion (`max_step <= 4.81 mm`). Empirically,
   `+x` increases toward the table (`ego ≈ 0.63 m`, table set-down `≈ 1.26 m`, flap lift `≈ 1.16 m`)
   and `+z` increases leftward (`left ≈ 2.2–2.3 m`, `right ≈ 1.8–1.9 m`), which is **not** ROS
   REP-103 Z-up. No `/tf` or `/tf_static` exists to relate tracker frames to optical or hand base
   frames.
6. **Absent modalities:** Zero tactile arrays, zero force vectors, zero joint efforts, zero object
   poses/masks/states, zero audio.

---

## 4. Independent Physical Observations (Annotation-Blind Pass)

Before consulting any external webviewer labels, representative frames from all three cameras and
synchronized 200 Hz wrist poses / 1000 Hz finger flexion were decoded across the start, transfer,
set-down, and end windows (all raw MCAP relative seconds from `t0 = 1786486716848406000 ns`):

- **Initial state (`0.00–1.50 s`):** A sealed brown cardboard carton (taped across the center seam
  and side edges) rests on a black desk mat. A red utility knife rests stationary on the mat to the
  front-right of the box. Both hands are empty.
- **Tool acquisition (`1.80–2.70 s`):** Right hand closes on the red utility knife (`~1.8–2.1 s`)
  and lifts it cleanly off the black mat (`~2.4–2.7 s`). Left hand has not contacted the tool.
- **Bimanual grip adjustment & blade extension (`2.97–10.20 s`) — real negative control for
  transfer:** Both hands bring the knife together and manipulate it extensively (`min` inter-hand
  wrist distance `0.159 m` at `9.68 s`, closer than during the later transfer!). At `9.80 s` left
  hand still contacts the blade slider; by `10.20 s` left hand separates with the silver blade
  visibly extended and **right hand still holding the tool**. No ownership transfer occurs.
- **Main & right-side seam cutting (`10.60–20.80 s`):** Right hand cuts the center tape seam
  (`~10.6–15.5 s`) and right side seam (`~16.0–20.6 s`) while left hand stabilizes the carton.
- **Two-stage hand-to-hand transfer (`21.20–27.40 s`):**
  - *Stage 1 — initial transfer (`21.45–22.20 s`):* At `21.20 s` right hand solely holds the knife
    (`L_flex = 0.515 rad`, `R_flex = 0.756 rad`, `dist = 0.296 m`). At `21.60–21.95 s`, left
    fingers visibly close onto the red handle while right fingers still hold it (`L_flex` ramps
    `0.526 → 0.691 rad`, `R_flex = 0.734–0.741 rad`, `dist` hits `0.197 m` at `21.80 s`). Between
    `22.00 s` and `22.20 s`, right fingers open and cleanly separate from the knife (`R_flex` drops
    `0.741 → 0.594 → 0.523 rad`; `R-WRIST` at `22.206 s` and `22.456 s` shows a clear air gap)
    while left hand holds the knife suspended in mid-air.
  - *Stage 2 — bimanual reorientation & final release (`22.70–27.40 s`):* Right hand re-contacts
    the knife at `~22.70 s` to help reorient it into a left-handed cutting grip (`23.0–27.2 s`).
    Final right release occurs cleanly between `27.20 s` (`R_flex = 0.779 rad`, fingers touching
    tip) and `27.40 s` (`R_flex = 0.665 rad`, `R-WRIST` clear, right hand moving onto the box).
  - Throughout `21.20–27.40 s`, the same red utility knife remains continuously visible in air with
    no table contact or drop.
- **Left-side seam cutting (`28.00–32.35 s`):** Left hand holds the red utility knife and cuts the
  left tape seam while right hand stabilizes the top of the box. At `32.10 s` and `32.35 s`, left
  fingers still firmly hold the red knife at the left edge of the carton.
- **Tool set-down (`32.60–33.10 s`):** Left hand lowers the red knife onto the black mat to the
  front-left of the box (`32.60 s`), releases it onto the mat (`32.85 s`), and pulls cleanly away
  (`33.10 s` `L-WRIST` and `EGO` show full separation). **Critical kinematic observation:** mean
  left four-finger flexion changes by only `~0.035 rad` (`0.750 → 0.713 rad`) across set-down
  (while thumb IP drops `1.052 → 0.862 rad`), proving flexion thresholds alone cannot reliably
  detect tool release.
- **Box opening & stable final state (`33.60–42.73 s`):** From `33.60 s` onward, the red knife
  remains untouched on the black mat while both empty hands lift the outer flaps (`34.0–38.0 s`,
  cavity partially visible by `36.5 s`) and open both inner flaps (`39.5–40.5 s`). Across the final
  `1.23 s` (`41.50 s`, `41.75 s`, `42.01 s`, `42.26 s`, `42.49 s`, and final frame `42.727 s`),
  all four flaps stay wide open, the empty box interior is clearly visible in fresh non-duplicate
  `EGO` frames, both hands have released the carton, and no reclosure occurs (passes `0.25 s`,
  `0.50 s`, and `1.00 s` end-stability windows).

---

## 5. Separate Annotation Comparison & Investigation of the ~32 s Discrepancy

After freezing Section 4, we retrieved the webviewer manifest
(`chestnut-robotics.github.io/chestnut-dataset-webviewer-v2/src/data/umi-dataset.js`). The
webviewer plays `EGO-UMI-Dataset/Open Box/stitched.mp4` (`42.700 s`, 1,281 frames @ 30 fps,
`Last-Modified: 2026-08-13T00:16:33Z`, `annotationDriftSec: 0.1 s`) with 8 steps generated by
**`gemini-2.5-pro`** (explicitly flagged in source comments as machine-generated model output, not
ground-truth labels).

### Anchor Correspondence & Discrepancy Table (Provisional Audit vs. Paraphrased Model Steps)

| Anchor / Paraphrased Model Step (`gemini-2.5-pro`) | Webviewer interval (s) | Provisional MCAP physical interval (s) | Residual / Error | Diagnosis |
|---|---:|---:|---:|---|
| 1. Pick up tool from table | 0.0 – 2.6 | ~1.8 – 2.6 (lift off mat) | ~0.0 – 0.2 s | Aligned |
| 2. Reorient tool in hand | 2.6 – 7.1 | ~2.9 – 7.1 (bimanual reorient) | ~0.0 – 0.2 s | Aligned |
| 3. Extend blade on tool | 7.1 – 10.0 | ~7.1 – 10.0 (left separates 9.8–10.2) | ~0.0 – 0.2 s | Aligned |
| 4. Cut main tape seam | 10.0 – 15.9 | ~10.6 – 15.8 (center seam) | ~0.0 – 0.2 s | Aligned |
| 5. Cut right side seam | 15.9 – 20.6 | ~15.9 – 20.6 (right seam) | ~0.0 – 0.2 s | Aligned |
| 6. Swap tool between hands | **20.6 – 32.2** | **21.45 – 22.20** (Stage 1 transfer) + **22.7 – 27.4** (Stage 2 re-grip & final disengagement) | **+4.8 s late end** | **Label error:** absorbs ~4.8 s of left-seam cutting (`27.4–32.2 s`) into swap |
| 7. Cut left side seam | **32.2 – 37.9** | **28.0 – 32.35** (cut), **32.6 – 33.1** (set-down) | **~4.8 s late shift** | **Label error:** tool rests untouched on mat from `33.1–37.9 s` (84% of labeled step) while both empty hands open flaps |
| 8. Open box | **37.9 – 42.6** | **33.6 – 40.5** (flaps open), **40.5 – 42.73** (open & idle) | **+4.3 s late start** | **Label error:** misses outer-flap opening (`33.6–37.9 s`) |

**Conclusion on the ~32 s discrepancy:** The preview and raw MCAP share the same clock within
`~0.1–0.2 s` (confirmed by five early anchors matching to ≤0.2 s and `42.70 s` vs `42.77 s` total
duration). The discrepancy around `32 s` is **not** a clock offset; it is a genuine localized
semantic/boundary error by `gemini-2.5-pro`. This validates RoboLang's rule never to use supplied
model-proposed labels as independent evidence.

---

## 6. Evidence Capability Matrix (Claims A–F)

| Claim | Classification | Available Evidence in `open_box.mcap` | Limits & Required Adjudication |
|---|---|---|---|
| **A. Final box-open state** | **Observable through inference** *(Requires human annotation for reference)* | Fresh non-duplicate `/ego_camera` frames (`424×240`) + `/ego_depth` over `41.50–42.73 s` showing all 4 flaps open, interior unobstructed, hands retracted, no reclosure across `0.25 / 0.5 / 1.0 s`. | No object-state channel; low-res `424×240` RGB + 60% depth dropout require CV/VLM or human check; box shifts toward lower frame edge at `42.73 s`. |
| **B. Closed-to-open transition** | **Observable through inference** *(Requires human annotation for reference)* | Continuous 60 Hz `/ego_camera` from sealed carton at `t = 0.0 s` through seam cutting and flap lifting (`33.6–40.5 s`) to open end (`42.73 s`), zero gaps >23 ms. | Requires persistent carton identity tracking across the full 42.77 s span (no object IDs in MCAP). |
| **C. Direct hand-to-hand tool transfer** | **Observable through inference** *(Requires human annotation for reference)* | Continuous 60 Hz multi-view RGB (`1280×720` wrists + `424×240` ego) + 200 Hz poses + 1000 Hz joints across `21.2–27.4 s` showing same red tool moving right → shared → left with zero drop/table contact. | Kinematics alone fail (`t = 3–10 s` has bilateral flexion and closer hands with no transfer). Requires visual tool tracking + policy ruling on 2-stage transfer (`21.7–22.2 s`) vs bimanual re-grip (`22.7–27.4 s`). |
| **D. Receiver contact before giver release** | **Observable through inference** *(Bounded visual+kinematic; Insufficient evidence for hardware-verified touch onset)* | Stage 1 (`21.6–22.2 s`): left fingers visibly close onto handle (`21.70–21.95 s`, `L_flex: 0.526→0.691 rad`) ~200–400 ms before right hand opens and separates (`22.0–22.2 s`, `R_flex: 0.741→0.594 rad`, clear visual gap at `22.206 s`). | No tactile contact signal; no protobuf capture timestamps (only host `log_time`); 16.7 ms camera quantization + 40.45 ms right-joint gap at `21.20 s`. Visual overlap is clear here (`~300 ms`), but any occluded or tight (<100 ms) pass must return `UNVERIFIED`. |
| **E. Continuous tool support during transfer** | **Insufficient evidence** *(Missing sensor modality for load transfer)* | Visual non-falling / continuous in-air tracking only. | Visual finger proximity cannot distinguish weight-bearing support from light non-supporting touch. Mechanical load transfer cannot be proven without tactile or force sensors → must return `UNVERIFIED`. |
| **F. Quantitative contact-force verification** | **Missing sensor modality** | None (0 tactile topics, 0 force topics, 0 joint effort values; visibly pre-tactile hardware). | Impossible on `open_box.mcap`. Requires Format 1.1+ tactile/force recordings with validated force calibration. |

---

## 7. Extraction Boundary: Deterministic vs. CV/Model vs. Human Adjudication

- **Deterministic (code-only, zero ML, immediate):**
  - MCAP integrity, channel/schema validation, monotonic clock checks, gap detection, freshness &
    stale-frame rejection (directly supports CHEST-05 Controls 03 & 11).
  - Inter-hand wrist distance windows, 1000 Hz finger flexion/velocity change-point candidates,
    depth non-zero coverage checks.
  - **The entire CHEST-04/05 evidence evaluator** operating over timestamped observation records
    with `[earliest_ns, latest_ns]` uncertainty intervals and provenance tags.
- **Requires computer vision or a learned vision model (CHEST-02B, deferred until reference exists):**
  - Persistent object identity tracking (target carton, red utility knife).
  - Visual grasp/contact classification (held by left/right/both vs resting on mat — essential
    because four-finger flexion barely changes at knife set-down).
  - Carton state classification (sealed vs flaps separated vs interior accessible vs reclosed).
- **Requires independent human adjudication (CHEST-02A, next work package):**
  - Blind human reference timeline over raw 3-camera views (hiding filename, task title, and
    `umi-dataset.js` labels), capturing `[earliest_ns, latest_ns]`, actor, object, event, visibility,
    and rationale.
  - Explicit adjudication rule for multi-stage transfers (`21.7–22.2 s` transfer followed by
    `22.7–27.4 s` bimanual reorientation) and negative-control bimanual tool configuration
    (`3.0–10.0 s`).
  - Independent scoring of any future CHEST-02B CV extractor against the frozen human reference.

---

## 8. Recommendation: GO / CONDITIONAL GO / NO-GO

### CHEST-02A (Independent human reference) & CHEST-04/05 (Evidence evaluator + 12 controls)
**Verdict: CONDITIONAL GO**

- **Why GO:** `open_box.mcap` has clean, continuous, non-frozen 60 Hz multi-view RGB + 200 Hz poses
  + 1000 Hz joints, a proven ~4.8 s model-label error to contrast against independent evidence, an
  in-episode negative handover control (`3–10 s`), a subtle set-down failure mode for naive
  kinematics (`32.6–33.1 s`), and crisp physical boundaries between what is verifiable (A–D with
  bounded visual/kinematic uncertainty) and what must honestly return `UNVERIFIED` (E–F). That
  makes it an ideal testbed for RoboLang's primary research question (*does available evidence prove
  the requested task was accomplished?*).
- **Conditions (must hold before advancing):**
  1. **Explicit scope cap on this sample:** Evaluate A–C (and visual-overlap D with explicit
     uncertainty bounds) as positive/verifiable targets; require E (mechanical load support) and F
     (quantitative force) to return `UNVERIFIED` / missing-modality rather than guessing.
  2. **License containment:** Keep `open_box.mcap` and extracted video frames strictly outside the
     repository until Chestnut confirms recording usage/redistribution terms in writing. Only commit
     clean-room code, schemas, synthetic control fixtures, and non-redistributive audit reports.
  3. **Custom pre-1.1 adapter:** Do not depend on `aero-umi-data-sdk` v1.1.0 for this file; read
     via generic `mcap` + `mcap-protobuf-support` (leaving Format 1.1 adapter support for when
     Chestnut releases tactile Format 1.1 samples).
- **Engineering scope & dependencies:**
  - *CHEST-02A:* Small offline viewer/export helper (outside repo) for blind human annotation +
    JSON observation schema matching the pilot's minimal observation record (`episode_id`,
    `stream_id`, `sample_ref`, `earliest_ns`, `latest_ns`, `actor`, `object`, `event`, `source`,
    `quality`, `reason`, `evidence_refs`). Depends on one fresh human reviewer (not previously
    exposed to preview labels).
  - *CHEST-04 + CHEST-05:* Isolated Python evaluator under `research/chestnut/` implementing
    3-state verdicts (`VERIFIED`, `CONTRADICTED`, `UNVERIFIED`), conjunction logic, interval
    precedence (`latest_receiver_contact_ns < earliest_giver_release_ns`), endpoint freshness
    windows (`0.25 / 0.5 / 1.0 s`), plus deterministic pytest suite for all 12 controls (0 false
    successes, deterministic normalized outputs). Zero new core RoboLang dependencies.

### CHEST-02B (Automated physical event extraction)
**Verdict: CONDITIONAL GO (deferred until after CHEST-02A + CHEST-04/05)**

- **Dependencies:** Frozen CHEST-02A human reference + passing CHEST-05 controls; pretrained vision
  tracker / VLM (and GPU or API budget if running heavy video models). Wrist-to-world 3D fusion is
  blocked on this sample by missing wrist camera intrinsics and static extrinsics.

### Tactile / Force Verification (Claims E-load & F) on `open_box.mcap`
**Verdict: NO-GO on this file**

- Blocked by missing hardware instrumentation (`open_box.mcap` predates tactile Aero UMI). Re-open
  only when Chestnut provides a Format 1.1+ recording with populated `/hand/{side}/tactile/...` and
  `/hand/{side}/force/...` streams and documented force calibration + license terms.

---

## 9. Unresolved Questions for Chestnut (`support@chestnut.bot`)

1. **Recording license & redistribution:** What license governs the 6 `.mcap` files in Google Drive
   folder `1EDEYgVrXIeh9Maz7JV2nP-DefTTyUk4S` (research use, publishing derived annotations,
   publishing benchmark results, and showing short frame excerpts)?
2. **Format 1.1 tactile samples:** When will Format 1.1 recordings with per-hand tactile/force
   channels, `calibration.yaml`, and hardware capture timestamps be available for `open_box` (and
   paired failed/interrupted episodes)?
3. **Pre-1.1 metadata:** What exact world coordinate convention and wrist camera intrinsics /
   extrinsics apply to the August 2026 `.mcap` samples, and what is the expected logging latency
   between camera exposure and MCAP `log_time`?
