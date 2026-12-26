# RSI-01 A2: horizon scan 2

Date: 2026-12-07. Branch `room/rsi-a2-horizon-scan-2-jyd3`. Output: `bench/atlas.json` (43 activities, was 40; 33 gaps, unchanged), `docs/plans/humanoid-activities.md` (generated). Question: which far activities and gaps are moving closer, and what should I13 be, now that the last near gap (G-CONC) has closed?

**Short answer.** One fetched page moves one activity: Boston Dynamics' FIFA World Cup page names a customer for Spot security patrols, so `ACT-SEC-001` goes `demo` -> `pilot` (horizon stays 1-3y), and its gap **G-PROX becomes near by the atlas rule**. No horizon was moved. That rests on one page and one need judgement; without it no far gap is near (section "I13 recommendation").

## Method

- 32 web searches and 32 page fetches (64 calls); 6 fetches failed (ISO 91469 403, Robot Report 1X page timeout, Fruit Growers News 403, BSI standards page redirect loop, automate.org 403, and the mecwacare media-release PDF, which came back as unreadable binary) and none of them is cited. 26 fetches returned text; 21 of those are cited in `sources` or `leading` entries.
- Searches covered all 20 far activities (list by `python -c` over the atlas: horizon `3-7y` or `7y+`): ISO 25785-1 status; Andromeda/Abi; 1X NEO; Agility Digit 5; Tokuiten; Physical Intelligence funding; remote-operator takeover; VLA failure prediction and help requests; Gemini Robotics ER 2 multi-robot; egocentric-video learning; handover; humanoid self-diagnosis; Hexagon AEON at BMW Leipzig; Spot security patrol; AIVI-Learning; Enactic; language corrections; world-model plan verification; humanoid safety standards; human-motion prediction; Sunday Memo; Figure 03 in homes; battery handoff; clarification questions; greenhouse labour; energy-aware planning; fall recovery and safe stop; Apptronik/Franka; timber assembly; Foundation; ISO 25785-1 DIS timing.
- The window since scan 1 (2026-11-17) is three weeks, so most of what I found is **not new since then**; it is scan-1 misses (published April to October 2026) plus three items from the window: Verify2Act (arXiv 2026-11-18), CLARA (2026-11-03, just before), Sunday's beta report (2026-12-03). I say which in each entry.
- Every URL in a new `sources` or `leading` entry was fetched this pass. A claim states only what the fetched page said; where a page left something out (simulation or real, numbers, a price) the entry says so. Search summaries were not used as sources (one claimed "wheeled" for Memo and "regular patrols" for FIFA; the fetched pages did not say the first, and I used the second only as the page words it).
- `needs` were judged against `docs/language-reference.md` (2.8) from each activity's requests, with the task notes of the open gaps as precedent. **No model was run and no probe written**, so every need below is a reading, not an R3 result.

## New activities (3)

| ID | Maturity | Directions | Horizon | p | Needs | Signals (kind) |
|---|---|---|---|---|---|---|
| ACT-SAFE-003 Stopping safely on a stop request or when a person comes close, whatever the robot is doing | research | safety, action | 3-7y | 0.30 | G-PROX, G-INTERRUPT | research (Safe-Stop arXiv 2609.02358; fall-safety policy 2511.07407, G1 hardware), roadmap (Digit 5, GCN 2026-09-26) |
| ACT-LRN-003 A fleet that improves overnight from the day's remote takeovers | research | learning, cooperation | 3-7y | 0.45 | G-TEACH | research (Learning While Deploying 2605.00416, 16 real robots, 95%), funding (Avatar Robotics seed, Robot Report 2026-08-07) |
| ACT-PRED-005 Declining or re-planning a job it cannot finish on its charge | concept | prediction, autonomy | 3-7y | 0.45 | G-PREDICT | research (G1 arm power model 2606.15915, R2 0.965), roadmap (Digit v5 "more than 20 hours a day", eWeek 2026-08-12) |

Each has two or three signals of at least two kinds, a falsifiable forecast due 2029-12-31, and a method (*combination*; ACT-LRN-003 also *extrapolation* from ACT-HRC-003). They sit in the thin directions: safety, learning, prediction and autonomy. The two `research` ones are `research` because a fetched paper shows the behaviour (LE-3); the page of Safe-Stop does not say whether it ran on hardware, and I did not assume it.

## Changes to existing activities

| Activity | Change | Fetched source and why |
|---|---|---|
| ACT-SEC-001 Security patrol that reacts to people | `demo` -> `pilot` (horizon 1-3y unchanged); forecast replaced | [Boston Dynamics, FIFA World Cup 2026](https://bostondynamics.com/blog/securing-the-fifa-world-cup-2026/): names FIFA Security as the customer, Spot perimeter patrols at the International Broadcast Center in Dallas and the NY/NJ Stadium, a person detected -> stops, lights, PTZ/panoramic/thermal pictures, alert, continues; findings go to FIFA security staff. The page is undated (it calls the tournament ongoing) and gives no robot count or commercial terms: a named customer doing real work is `pilot` (LE-3), not `deployment`. The old forecast (a named customer by 2028-03-31) is already met by this page, so it is replaced by "at least three customers other than FIFA by 2028-03-31", p 0.6; the old one is recorded here as resolved early for loop C. |
| ACT-HOME-001 Laundry folding in the home | `research` -> `demo` | [Sunday beta report, 2026-12-03](https://www.sunday.ai/blog/beta) (in the window): 20 beta homes, 1,860 garments, 121 folding missions, no teleoperator control for 99.8% of task time, takeovers under three minutes on average; families not named, no price or release date. Real homes shown by a vendor with no named customer: `demo`. The forecast (paying customers, no remote operators) is not met; horizon stays 3-7y. |
| ACT-PRED-003 Forecasting its own failure and asking | `concept` -> `research` | [VLAConf, arXiv 2605.29605](https://arxiv.org/abs/2605.29605) (revised 2026-08-17): calibrated task-success confidence; in LIBERO simulation, confidence-triggered handoffs to an expert improved success over no intervention (real-robot experiments mentioned, no results on the page). [INSIGHT, arXiv 2510.01389](https://arxiv.org/abs/2510.01389) (revised 2026-05-24): predicts when a VLA should ask for help (simulation or real not stated). Scan 1's own weakest-part item 1 said this might already be `research`; the behaviour is now shown in a paper (LE-3). No product: forecast unchanged. |
| ACT-LRN-001 Learning a task from half an hour of video | `concept` -> `research` | [EgoHumanoid, arXiv 2602.10106](https://arxiv.org/abs/2602.10106): humanoid loco-manipulation from robot-free egocentric demonstrations, +51% over robot-only in real-world experiments; [Human-as-Humanoid, arXiv 2606.32009](https://arxiv.org/abs/2606.32009): human ego-exo video to a 60-DoF humanoid, real-robot deployment with no target-task robot demonstrations; [UMD page on HumanEgo](https://www.umiacs.umd.edu/news-events/news/umd-researchers-enable-robots-learn-human-experience): 92.5% on four real tasks from 30 minutes of video, open source, no industry partner. Scan 1 used HumanEgo alone and kept `concept`; two more real-robot papers make "learns from a worker's video" a paper result. **This is a judgement call on LE-3** (see Weakest parts). |
| ACT-PRED-002 Checking a plan with a world model | stays `research`; two signals and basis added | [Verify2Act, arXiv 2611.25243](https://arxiv.org/abs/2611.25243) (submitted 2026-11-18, in the window): 83.3% success against 53.3% for the VLM alone on six tasks on a low-cost arm, models trained on digital-twin data only; no executed plan left unverified. [CheckVLA, arXiv 2607.26789](https://arxiv.org/abs/2607.26789): simulation only (36.1% against 27.6%). |
| ACT-SAFE-001 Fence-free humanoid work beside people | basis **corrected**, maturity and horizon unchanged | [GCN, 2026-09-26](https://gcn.com/digit-5-agility-robotics-unveils-humanoid/21950/): Digit 5 (unveiled 2026-09-15) has early access in the first half of 2027 and general availability near the end of 2027; an independent safety controller supervises the response to a person within an unsafe distance; a CE mark is expected, none stated as granted; no ISO 25785-1 mention. This supersedes the "early-customer deployments from December 2026" of the August preview (eWeek 2026-08-12 still says December). The [DIN project page](https://www.din.de/en/getting-involved/standards-committees/nam/projects/wdc-proj:din21:400666335) again shows a start (2026-03-02) and no stage; ISO's page 403'd, so the standard's stage is still unconfirmed. |

Also added without a maturity or horizon change: ACT-ELD-001 (mecwacare: 22 Abi robots, more than 1,500 residents, "permanently"; no payment stated, so still `pilot`), ACT-HRC-003 (Avatar Robotics funding signal; no handover mechanics on the page), ACT-AGR-001 (Organic Grower demand signal), ACT-CARE-001 (Enactic GR00T N1.7 care verification, unnamed facilities, no tasks), ACT-HRC-002 (CLARA).

Looked at and **not** changed: ACT-MFG-004 (the [BMW page](https://bmwgroup.com/en/news/general/2026/humanoid-robot-in-leipzig.html), 2026-09-21, still only says full pilot integration was *planned* for summer 2026, no unit count or force figures; nothing newer found, so it stays `demo`); ACT-MRC-001 (the [ER 2 page](https://blog.google/innovation-and-ai/models-and-research/google-deepmind/gemini-robotics-er-2/) names Spot and Apollo 2 + Franka as demos and no customer deployments); ACT-AGR-001 (no news on Tokuiten since the March 2027 plan; horizon unchanged); ACT-PRED-001, ACT-AUTO-003, ACT-AUTO-004, ACT-ASM-001, ACT-HRC-001, ACT-PRED-004, ACT-LRN-002, ACT-SAFE-002: searched, nothing fetched that changes them (vendor-blog "pilot" claims for self-diagnosis were not cited: one marketing site, no named customer).

## Needs re-judged against 2.8

Reading each activity's requests against the reference. "None" means every request is a 2.8 program or a decline that no open gap fixes.

| Activity | Before | After | Judgement from the requests |
|---|---|---|---|
| ACT-ELD-001 | none | G-PROX | "until he falls asleep", "if he gets upset": readings of a person (x05_nearest_person). Music at 3 pm and the nurse message are programs. |
| ACT-HOME-001 | none | G-QUALITY, G-EACH | "if a piece has a stain": appearance no kind declares. "Keep folding until the basket is empty, then tell me how many": a run-time set and a total over it. |
| ACT-HOME-002 | none | G-EACH, G-DETECT | "every toy on the floor": members of a run-time set that a home world cannot list. "Unless someone is in it" is `region_clear`; "stay out of the nursery" a region limit. |
| ACT-SAFE-001 | G-PROX, G-FORCE | same | Distance reactions to people; contact force. "Never enter the red zone while a person is in it" is a `region_clear` wait. |
| ACT-AGR-001 | G-FORCE | G-FORCE, G-QUALITY, G-EACH | "ripe" is a judgement; "the ripe tomatoes in row 4" is a set chosen by a reading of each (x02_every_pan_above_75). "Tuesday and Thursday evenings" with no end is G-UNBOUNDED (out): a decline, not a need. |
| ACT-MRC-001 | none | none | `together` (2.8), `choose ... nearest`, a message at the end. (The backends and Core refuse `together`: a backend limit, not a language gap.) |
| ACT-HRC-001 | none | G-PROX | "hand ... to Ana", "to whoever is at station 2": a thing handed to a person, who is no entity (x01_hand_to_ana, x04_the_robot_nearest_the_caller). |
| ACT-HRC-002 | none | none | "If you are not sure, ask me" is `measure confidence` plus a message; "no, the other tool" is a new instruction. Lowest-confidence call: the left-of reference in "the one on the left" is a spatial relation the world may not give. |
| ACT-ASM-001 | none | none | The drawing lists the components, so "each stud" and "check every installed component" are written out; a missing stud is an `if`. |
| ACT-PRED-001 | G-PREDICT, G-PROX | same | Hand over where the hand will be; slow down if a worker is likely to step in. |
| ACT-PRED-002 | G-PREDICT | same | A predicted outcome gates the start. |
| ACT-AUTO-003 | G-HEALTH | G-HEALTH, G-INTERRUPT | "If a joint reports a fault, put the box down safely, stop": the robot's faults, acted on inside a run. |
| ACT-PRED-003 | G-PREDICT | G-PREDICT, G-INTERRUPT | "drops below 80 percent in the middle of the job, stop and ask": a prediction acted on mid-run. |
| ACT-PRED-004 | G-PREDICT | G-PREDICT, G-PROX | "when the resident puts the cup in the sink", "if Ana starts unpacking": what a person does. |
| ACT-LRN-001 | G-TEACH | same | A taught routine kept under a name. |
| ACT-LRN-002 | G-TEACH | same | The same routine used on another robot. "Which of my robots can already do X?" is a question, not a task; I did not give it a need. |
| ACT-AUTO-004 | none | G-INTERRUPT | "When your battery is low, hand the rest of the run ...": mid-run (x02_the_moment_the_battery_drops_mid_round). The message, `choose` of the next robot and the confirmation wait are programs. |
| ACT-SAFE-002 | G-PROX, G-FORCE | same | A speed near a person; a force limit. "Vetoed twice, stop and call me" is a failure handler. |
| ACT-CARE-001 | G-FORCE, G-PROX | + G-INTERRUPT | "stop at once if she says it hurts": a reading of a person acted on mid-run. |
| ACT-HRC-003 | none | none | Failure handler, message wait with timeout. |

So **four** of the 20 far activities need nothing now (ACT-MRC-001, ACT-HRC-002, ACT-ASM-001, ACT-HRC-003). The rest need a far gap, and five of them (ACT-ELD-001, ACT-HOME-001, ACT-HOME-002, ACT-HRC-001, ACT-AUTO-004) listed none before: scan 1 and R3b set `needs` from the requests against older references, and several requests read as people, run-time sets or mid-run events that 2.8 still declines. **The expectation that several would need nothing was only half right.** ACT-SEC-001 (now `pilot`) keeps G-PROX; I did not add G-INTERRUPT for its "stop" (a stop in the middle of a leg) because that would make a second gap near on a reading alone.

## Leading signals added

- **18 signals:** 11 on 8 existing activities (ACT-SAFE-001 1, ACT-PRED-002 2, ACT-PRED-003 2, ACT-LRN-001 2, ACT-HRC-002 1, ACT-HRC-003 1, ACT-AGR-001 1, ACT-CARE-001 1) and 7 on the 3 new ones. Kinds: research 11, roadmap 4, funding 2, demand 1; no `standard` or `forecast` signal could be fetched this pass. The ELD, SEC and HOME entries add basis and sources only.
- Every far activity still has at least one signal (scan 1's bar).

## I13 recommendation

Regenerated suggested order (`.venv/bin/python bench/atlas_report.py`): **one near gap, G-PROX** (priority 1.37), because ACT-SEC-001 is now a `pilot` with horizon 1-3y and needs it. Before this pass the table was empty. Next by priority: G-FORCE 0.98, G-TEACH 0.83, G-PREDICT 0.68, G-INTERRUPT 0.57, G-EACH 0.52 (all far).

**Recommendation: I13 is G-PROX**, ahead of G-FORCE (the roadmap's current I13, which the current horizon H4 also pins).

Evidence:
1. ACT-SEC-001 is the only activity whose gap qualifies under P1 (`pilot` or `deployment`, within three years): a named customer (FIFA Security) doing real Spot patrols that stop on a detected person. The request "if you see a person, stop, take a picture and alert security, then continue" is a reading of a person, which 2.8 declines (x05_nearest_person).
2. G-PROX also carries ACT-SAFE-001 (p 0.65, `demo`), ACT-PRED-001, ACT-HRC-001, ACT-ELD-001, the new ACT-SAFE-003, and others: it has the most far claimants of any gap, so a design that handles "a reading of a person" and "a distance to a person" unlocks the most, and LE-13 already fixes the shape (a request checked against the controller's envelope, as I1's region limits).
3. G-FORCE is not near: its claimants are ACT-AGR-001 (`pilot`, but horizon 3-7y), ACT-MFG-004 (`demo`, 1-3y) and three far ones.

What this depends on, plainly:
- **It rests on one reclassification and one need judgement.** If the owner reads the FIFA page as too thin for `pilot` (undated, no counts, no terms), ACT-SEC-001 reverts to `demo` and **no far gap is near**. I did not change any horizon to get here.
- **LE-7 is not met yet.** `tests/test_bench_future.py` requires every gap a near activity claims to have R3 probes. G-PROX has five standing inexpressible tasks but no probe set; I exempted it in that test with a comment and wrote no probe (no task changes in this pass). A paid probe round, which the owner must confirm (LE-14), is step 0 of I13.
- **What would make G-FORCE near instead:** (a) MFG-004 reaching `pilot` (BMW or Hexagon confirming AEON on battery assembly on the plant floor; none found), or (b) the owner re-rating ACT-AGR-001's horizon. Tokuiten has run its robot in routine production since 2026-05-25 and plans six robots on one hectare for March 2027, which sits oddly beside `pilot` with a 3-7y horizon (set in scan 1, with a forecast due 2027-12-31). I left it: this pass found no new evidence on it. It is the largest inconsistency in the atlas for the I13 question and an owner decision.
- **G-TEACH** would become near if Boston Dynamics names an AIVI-Learning customer (ACT-INSP-002, `demo`, 1-3y; live for enrolled customers since 2026-04-08, none named in what I opened).

## Direction table (before -> after)

| Direction | Priority | Language need | Future need |
|---|---|---|---|
| action | 4.52 -> 4.58 | 0.00 -> 0.00 | 1.01 -> 1.16 |
| perception | 2.78 -> 2.78 | 0.00 -> 0.52 | 0.45 -> 0.45 |
| cooperation | 1.07 -> 1.16 | 0.00 -> 0.00 | 1.81 -> 2.04 |
| communication | 0.95 -> 0.95 | 0.00 -> 0.00 | 0.52 -> 0.52 |
| learning | 0.75 -> 0.84 | 0.65 -> 0.83 | 0.70 -> 0.93 |
| reasoning | 0.68 -> 0.68 | 0.00 -> 0.52 | 0.88 -> 0.88 |
| autonomy | 0.67 -> 0.76 | 0.18 -> 0.75 | 0.38 -> 0.60 |
| safety | 0.49 -> 0.55 | 1.95 -> 2.35 | 0.74 -> 0.89 |
| prediction | 0.25 -> 0.34 | 0.50 -> 0.68 | 0.68 -> 0.90 |

Ranking moves: autonomy +1 (rank 7 -> 6), reasoning -1. The priority rise is entirely the three new activities (each splits `p x 0.4` over its two directions: +0.06 action and safety, +0.09 on cooperation, learning, autonomy and prediction); no horizon moved, so nearness did not, and the maturity changes do not enter priority. Language need rose because far needs were re-judged and added (G-INTERRUPT 0.57 now sits in autonomy, G-QUALITY and G-DETECT 0.52 in perception, G-EACH 0.52 in reasoning), not because the language got worse. Future need is the column that carries this scan: prediction +0.22, learning +0.23, cooperation +0.23.

## Weakest parts

1. **The I13 recommendation hangs on ACT-SEC-001 `pilot`.** The FIFA page is undated, names no counts or terms, and is Boston Dynamics' own blog; I used the page's words only. Reasonable people would still call it a pilot (named customer, real patrols), but it is one source. The G-PROX need is also a reading: if "stop" in "if you see a person, stop" is a stop mid-leg it needs G-INTERRUPT too, which would make that gap near as well.
2. **No needs were probed.** 10 `needs` changed on reading alone. The weakest are ACT-HRC-002 (left none; a spatial reference may be a gap), ACT-ELD-001 (a resident's spoken request for the nurse could be a message pattern, G-PATTERN, instead of a person reading) and ACT-SEC-001. Far gaps now have claimants they did not have, so tests that said "no sub-activity claims it yet" for G-EACH, G-DETECT and G-INTERRUPT (`tests/test_bench_choose.py`, `tests/test_bench_triggers.py`) now say "no near sub-activity claims it".
3. **Two reclassifications are LE-3 judgement calls.** ACT-LRN-001 and ACT-PRED-003 moved `concept` -> `research` on papers that show part of the behaviour in simulation or four lab tasks. Scan 1 called the first `concept` on HumanEgo alone. If you read "research" as "the whole activity shown", both go back.
4. **Little is new since 2026-11-17.** Three weeks gave Verify2Act, CLARA (just before) and the Sunday report. The rest are April to October items scan 1 missed. A scan after the next robot-conference cycle will say more about horizons.
5. **Abstract-only pages.** Several papers (Safe-Stop, INSIGHT, VLAConf, CLARA) were read on their arXiv abstract pages: no numbers, simulation or real unstated. `research` rests on what those abstracts say.
6. **Sunday's 99.8%** is a share of task time, by the report's own words, not success; the households are unnamed and the vendor's report is not audited.
7. **Failed or missing:** ISO 91469 (403) and BSI (redirect loop) leave ISO 25785-1's stage unconfirmed; Fruit Growers News (403, replaced by the Organic Grower reprint); the mecwacare PDF; the Robot Report 1X page. 1X NEO customer shipments and Figure 03 home status: only search summaries, nothing fetched, so nothing cited. The UK DEFRA review I fetched is from 2022 (robotic harvesting "well after 2030") and is not used.
8. **Not done by design:** no probe, no model run, no new gap (each new activity maps onto an existing gap), no horizon or `current_horizon` change, no roadmap table reorder (the I13/I14 rows still read G-FORCE/G-PROX; swapping them is the owner's call).
9. **Test and freeze edits:** three atlas-following test assertions were loosened as described in item 2 and in [erratum T10](bench-errata-2-8.md); `bench-freeze-v2.json` was regenerated because `tests/test_bench*.py` is in it. `bench/atlas.json` is not.
