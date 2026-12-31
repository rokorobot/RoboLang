# CHEST-01 Gap Ledger (`open_box.mcap`)

**Date:** 2026-12-31  
**Precedent:** Follows the structure of [`research/egoverse/outputs/gaps.md`](../../egoverse/outputs/gaps.md),
expanded with `instrumentation` and `verification` owners as required by CHEST-01.  
**Scope:** Single pre-1.1 recording (`open_box.mcap`, SHA-256 `340a9a5f…1b089`, 42.770 s,
121,332 messages).

Owner definitions:
- **data**: missing, ambiguous, mislabeled, or unlicensed information in the recording package.
- **instrumentation**: missing hardware sensors, calibration, or hardware clock metadata.
- **extraction**: limitations of deterministic or kinematic-only event reconstruction.
- **verification**: open formalization/semantics questions for the independent evaluator.
- **language**: RoboLang grammar/IR gaps surfaced by the demonstration (documented only; no grammar
  changes in CHEST-01).

---

## Summary Ledger

| Gap ID | Owner | Severity | Evidence in `open_box.mcap` | Impact on Claims A–F |
|---|---|---|---|---|
| `missing_recording_license` | `data` | Blocker (redistribution) | Drive folder `1EDEYgVr…` has 6 `.mcap` files and no README/LICENSE; 0 MCAP metadata/attachments; docs `sample-data/` is Draft. | Keeps raw file & frames outside repo; blocks public fixture sharing. |
| `pre_1_1_format_mismatch` | `data` | High | `aero-umi-data-sdk` v1.1.0 exits 1 (`ValueError: format unknown`); 0 attachments; pre-1.1 topics, JPEG images, 19 joints. | Requires generic `mcap` reader instead of official SDK. |
| `model_label_boundary_drift` | `data` | High (expected) | `gemini-2.5-pro` step 6 ends +4.8 s late (`32.2 s` vs `27.4 s`); step 7 labels empty-handed box opening (`33.1–37.9 s`) as left-seam cutting while knife sits on mat. | Proves supplied labels cannot be used as evidence (supports Control 02). |
| `single_positive_episode` | `data` | Medium | Only `N=1` successful human recording (`open_box.mcap`); no paired failed attempts, drops, or occlusions. | Proves capability/gaps only; cannot estimate robot or extractor accuracy. |
| `missing_tactile_and_force` | `instrumentation` | Blocker (E-load, F) | 0 tactile topics, 0 force topics, `effort` unset on all 85,363 joint messages; wrist cameras show pre-tactile red thimbles. | Blocks F completely; withholds mechanical load-transfer proof in E (`UNVERIFIED`). |
| `unset_protobuf_timestamps` | `instrumentation` | High | `HasField("timestamp") == False` (`0 ns`) on all 11 topics; only MCAP `log_time == publish_time` exists. | Prevents verifying true hardware capture alignment (<1 ms); widens uncertainty bounds on D and freshness checks. |
| `missing_wrist_calibration` | `instrumentation` | Medium | 0 `CameraCalibration` topics for `/left` and `/right/wrist_camera_upright`; 0 `/tf_static` or `calibration.yaml`. | Prevents projecting 3D wrist/head poses into `1280×720` wrist images. |
| `undocumented_world_axes` | `instrumentation` | Medium | Empirically `+x` points down toward table (`ego 0.63→table 1.26 m`) and `+z` points left (`left 2.2→right 1.8 m`); not Format 1.1 REP-103 Z-up. | Prevents gravity/table-height geometric priors without empirical axis calibration. |
| `low_res_ego_and_depth_holes` | `instrumentation` | Medium | `/ego_camera` is `424×240`; `/ego_depth` (`16UC1`) has 36%–60% zero/invalid pixels (`40.3%` valid near end). | Limits automated 3D object/flap reconstruction from head RGB-D alone. |
| `transient_joint_gaps` | `instrumentation` | Low | Max gaps `40.45 ms` on `/right/joint_states` at `t = 21.20 s` (start of transfer) and `35.98 ms` on `/left/joint_states` at `t = 32.80 s` (knife set-down). | Must be modeled as explicit missing-data uncertainty windows in event bounds. |
| `kinematics_insufficient_for_handover` | `extraction` | High | At `t = 3–10 s` (blade prep), inter-hand distance reaches `0.159 m` with bilateral flexion yet no transfer occurs; real transfer at `21.8 s` has `0.197 m`. | Proximity + flexion rules produce false-positive transfers; visual object ownership is mandatory. |
| `flexion_blind_to_gentle_release` | `extraction` | High | Across knife set-down (`32.4–33.2 s`), mean left four-finger flexion changes by only `0.035 rad` (`0.750→0.713 rad`) while knife is clearly released on mat (`32.85–33.10 s`). | Flexion-only release detectors miss gentle placements; visual or tactile separation is required. |
| `no_object_state_channels` | `extraction` | High | Zero object pose, mask, or state streams in MCAP (carton, red utility knife, mat, flaps). | Claims A, B, C, and D require human annotation (CHEST-02A) or CV/VLM extraction (CHEST-02B). |
| `multistage_handover_semantics` | `verification` | Medium | Observed handover has two phases: Stage 1 transfer (`21.45–22.20 s`, right fully releases) + Stage 2 bimanual re-grip (`22.7–27.4 s`, final right release). | Evaluator spec must define whether Claim D checks Stage 1 (initial ownership transfer) or all shared-contact releases. |
| `visual_contact_vs_load_support` | `verification` | High | Cameras + joints show ~200–400 ms overlap (`21.6–22.2 s`) and continuous air suspension, but cannot verify mechanical weight transfer. | Evaluator must separate visual contact ordering (D) from mechanical load support (E) so E fails closed (`UNVERIFIED`). |
| `arm_handover_and_bimanual` | `language` | Deferred | Same as EgoVerse (`arm_handover`, `arm_assignment`, `bimanual_hold`): RoboLang 2.13 addresses one robot holding one object, not two coordinated hands passing one tool. | Recorded for future evidence only; no grammar/IR changes in CHEST-01. |
| `method_and_temporal_constraints` | `language` | Deferred | RoboLang `goal` checks final/end states (`in_state`), not execution-history constraints like "direct transfer without table placement" (C) or "receiver contact before giver release" (D). | Core motivation for CHEST-04 external evaluator before proposing any language construct (`STRATEGY.md` rule 1). |
| `tool_state_and_continuous_action` | `language` | Deferred | Blade extension (`7–10 s`) and continuous seam-cutting trajectories (`10–32 s`) are sub-task state/process constraints not modeled as discrete `pick`/`place`. | Deferred; evaluate via `do` + `in_state` expressibility only in CHEST-03 if justified later. |
