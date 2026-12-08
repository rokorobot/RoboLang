# EgoVerse metadata survey (RL-DATA-01, step 2)

**Date:** 2026-12-08
**Scope:** read-only, metadata only. No video and no bulk download.
**Access path:** the public read-only route documented in the EgoVerse README
(GaTech-RL2/EgoVerse @ `9a4194b`, 2026-10-23). The published keys only read two
AWS Secrets Manager secrets: `rds/appdb/appuser-readonly` (Postgres) and
`r2/rldb/public/credentials` (R2 object store). Admin secrets were denied, as expected.
No credentials are stored in this repository.

## 1. Totals (`app.episodes`, `is_deleted = false`)

| Metric | Value |
|---|---|
| Episodes | 823,637 (831,931 including deleted) |
| Hours (num_frames / 30 fps) | 8,656 |
| Distinct `task` strings | 46,416 |

The paper says ~80k episodes / 1,362 h, and egoverse.ai says 4,003 h. The live
database matches the larger figures exactly. Note that the 46,416 "tasks" are raw,
unnormalised strings: `fold_clothes`, `fold clothes`, `folding_clothes`,
`flagship_folding_clothes` and so on are each counted separately.

## 2. By lab

| Lab | Episodes | Hours | Embodiment | Licence field |
|---|---|---|---|---|
| microagi | 514,239 | 4,013 | human | **none** |
| xdof | 112,002 | 1,039 | human | **none** |
| trace | 92,345 | 1,026 | human | **none** |
| mecka | 41,617 | 828 | human | 30,426 CC BY-SA 4.0, 11,191 none |
| abc | 36,882 | 1,352 | **yam_bimanual (robot teleop)** | 34,230 apache-2.0, 2,652 none |
| scale | 17,090 | 217 | human | **none** |
| rl2 | 8,194 | 125 | human / eva | 2,915 CC BY-SA 4.0, rest none |
| eth, song, wang | 971 | 52 | human | CC BY-SA 4.0 |
| yam | 182 | 1 | yam_bimanual | none |
| sharpa_dex | 115 | 2 | dexmate | cc-by-nc-4.0 |

Licence totals: **754,980 (92%) have no licence recorded**, 34,312 are CC BY-SA 4.0,
34,230 are apache-2.0 and 115 are CC BY-NC 4.0.

**All Apache-2.0 data is `abc`, which is robot teleoperation (a YAM bimanual arm,
sourced from `XDOF/ABC-130k`), not egocentric human video.**

## 3. Sub-step annotations (`annotation_v1`)

Sample: 5 episodes per lab, chosen deterministically (`order by md5(episode_hash)`).
Read from each episode's `annotations` Zarr array on R2.

| Lab | Spans per episode | Quality |
|---|---|---|
| abc | 7–26 (1 of 5 empty) | Clean, imperative, object-level: "Pick up the plate from the dish rack." |
| xdof | 1–24 | Clean, imperative: "Insert the zipper pull into the jacket zipper." |
| trace | 4–9 | Bimanual, per hand, joined with `AND` |
| mecka | 4–10 (1 of 5 empty) | Terse, comma-joined compound steps |
| microagi | 2–7 | Terse |
| sharpa_dex | 2–12 | Clean, per hand (non-commercial licence) |
| yam | 1 | Task-level only |
| rl2, eth, song, wang | **0** | No sub-step annotations |
| scale | n/a | `zarr_processed_path` returned NoSuchKey for 5 of 5 sampled episodes |

The SQL `segments` column (labelled spans with timestamps in seconds) is populated
only for mecka (23,289 episodes).

## 4. Flagship tasks

| Source lab | Flagship-task episodes |
|---|---|
| microagi | 9,194 |
| mecka | 7,016 |
| scale | 4,404 |
| rl2 | 2,547 |
| eth, song, wang | 907 |

The academic flagship data (rl2, eth, song, wang), which is CC BY-SA, had no sub-step
annotations in the sample.

## 5. Consequences for RL-DATA-01

1. **Licence is the gating issue.** About 92% of episodes have no licence recorded, and
   most of the rest is ShareAlike. Commercially clean data is the 34k Apache-2.0 `abc`
   robot-teleop episodes. Ask the consortium about the licence of the microagi, xdof,
   trace and scale data before using any of it.
2. **The best pilot corpus is `abc` (Apache 2.0).** It has dense, clean, imperative spans
   and simple pick/place/insert tasks (sort LEGO into containers, credit cards into a
   holder, sort stationery, keys on a keyring), which map onto RoboLang's existing
   `move` / `grasp` / `place` primitives. It is robot demonstrations, not human video,
   which if anything suits RoboLang better.
3. **The six flagship tasks are a poor first target.** Their commercially usable data has
   no sub-step annotations, and folding, scooping and bagging need primitives RoboLang
   does not have.
4. **Task names need normalising** before any cross-demonstration generalisation.
5. **Upstream bugs to report:**
   - the `sync_s3.py` presets filter on `embodiment == 'aria'` / `'mecka'`, which match
     1 and 0 rows after the July 2026 embodiment collapse;
   - scale episodes point to Zarr paths that do not exist;
   - the database holds several leftover backup and staging tables.

## 6. Recommended next step

Prototype on 60 `abc` Apache-2.0 episodes across 3 tasks: annotation spans → candidate
`.rob` source → `compile_source`. Do not emit IR directly: AI-generated IR is untrusted
under `spec/ir-schema-v1.0.md` §2. Text-only extraction costs cents per episode.
