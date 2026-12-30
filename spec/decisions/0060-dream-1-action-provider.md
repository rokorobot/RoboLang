# Decision record 0060: Dream-1 as an action provider, in Dream Labs' YAM simulation (design only)

**Date:** 2026-12-29
**Status:** **APPROVED by the owner, 2026-12-29**: W1–W10 as recommended, and open points 1–5 as recommended, with a
spend cap of **$10** (the free credit) for the spike (section 7). Proposed the same day. **Nothing is built** (W10). **Spike run
2026-12-29: no-go for zero-shot** (see "Spike results"). The owner chose a fine-tune, then declined its price; no
paid fine-tune. An offline probe was run in a Cloudroom sandbox (K1–K2): no API key, no inference call, no
credit spent. Nothing here enables physical execution ([0038](0038-physical-mode-authorization-stop-approval.md)).
**Applies to:** a possible fourth optional backend package, `robolang-dream` in `backends/dream_yam/`; one new hazard
(H39) in the [safety case draft](../../docs/safety-case-draft.md); a spike that spends Dream Labs credits.
**Builds on:** [0051](0051-isaac-os-execution-backend.md) V6 ("a policy is a declared action": RoboLang starts it, bounds
it and decides success from its own observations) and [0059](0059-taught-skills.md) (taught skills with versions),
unchanged.
**Trigger:** an owner brief of 2026-12-29 on Dream Labs and its Getting started page. The brief was checked against
dreamlabs.ai, docs.dreamlabs.ai, PyPI and the installed wheels `dreamlabs` 1.0.85 and `dreamlabs-client` 1.1.35.

## 1. What Dream Labs is: the brief, checked

| Claim in the brief | Verdict | What the sources say |
|---|---|---|
| Came out of stealth in October 2026 with $90M seed | **Confirmed** | dreamlabs.ai/research, "Zero-Shot to New Robots: Introducing Dream-1", October 2026 |
| Public API, $10 free credit | **Confirmed** | dreamlabs.ai home page |
| Dream-1 $3/hour, Flash $2/hour | **Not found** | The Getting started page bills **per successful `get_action` call**, at a per-model price shown only on the logged-in Billing page; failed calls are free. The brief's "7,500 calls for $10" is derived from the hourly figure, so it is unverified too. K3 reads the real price |
| About 1.6 s of actions per call | **Not confirmed** | The YAM sim executes up to 48 rows at 20 Hz (2.4 s) per response by default |
| Three MuJoCo simulators ship with the library | **Confirmed** | `dreamcli example`: `yam-mujoco` (two YAM arms, three cameras), `droid-mujoco` (Franka, 7 DoF), `so101-mujoco` (SO-101, 5 DoF) |
| The YAM sim checks put tasks automatically | **Confirmed, and it is ground truth** | `tasks.py` reads MuJoCo body positions, speeds and contacts. Usable as the acceptance judge's oracle, never as the executor's evidence (W5) |
| Own control loop through `DreamClient` | **Confirmed** | `client.policy(config)`, `set_observation(frames, state, timestamp=)`, `get_action()`, `reset_episode()`, `close()` (`dream/facade.py`) |
| Open source | **Confirmed** | Both wheels Apache-2.0; YAM meshes MIT (I2RT Robotics) |
| A reliable benchmark environment | **Weaker than it sounds** | Dream's own README: "Live apple/orange-to-bowl trials succeeded once each; banana-to-plate is inconsistent. Scripted success is not a model reliability benchmark." The zero-shot success rate in this sim is unknown |

## 2. Three facts the brief missed, which shape the design

1. **Dream-1 takes a sentence and returns joint targets for about two seconds.** It has no notion of a goal, a
   precondition, a step that ended or a failure. It never says "done". That is RoboLang's job exactly: a step with a
   time bound and a verdict from observations around a policy that reports nothing (0051 V6).
2. **The library also drives real arms.** `dreamlabs` pulls in CAN, RealSense and LeRobot drivers, and `dreamcli robot`
   runs Dream's own loop on hardware. The backend must make that path unreachable, as the G1 guard does (W7).
3. **The docs carry binding instructions for agents.** "Agents: stop here" before the arms first move: a **person**
   confirms on the dry-run page that every camera is under its own key, upright, natural colours; joints in radians;
   grippers 0 closed to 1 open; the prompt is the task. An agent must never run `python -m dream.input_check`. These
   apply to the sim as written, and the plan keeps them (W7, K3).

## 3. Decisions (recommended; the alternatives are kept for the record)

| # | Question | Recommended | Alternatives |
|---|---|---|---|
| W1 | Role | **An action provider under RoboLang: one backend among four.** The core `robolang` wheel never depends on it (0029 X8). The same `.rob` runs unchanged | Build RoboLang on Dream's loop (`dreamcli robot`): Dream would own the task, the stop and the verdict |
| W2 | Robot and simulator | **Dream's YAM MuJoCo scene (`YamEnv`), in process, headless**, pinned to `dreamlabs==1.0.85` and `dreamlabs-client==1.1.35`. Droid and SO-101 later, for the cross-embodiment claim | SO-101 first: one arm, cheaper; but Dream's base model is trained on YAM |
| W3 | How a plan step runs | **Each primitive is one bounded Dream-1 episode with a fixed prompt from a template in the site file**: `grasp r apple` → "pick up the apple"; `place r apple at bowl` → "put the apple into the bowl"; `move r to table` is a reach check only (a fixed-base arm does not move). `bench/reference/e_pick_place.rob` runs as it is | **(a)** The whole task as one prompt: kept as baseline A of the benchmark (W9). **(b)** `do r put_in apple` (0051 V6): one target only, so "into the bowl" cannot be said. **(c)** Fuse `grasp` + `place` into one prompt: hides a step, rejected |
| W4 | Bounds | **Every step has a budget**: simulated seconds and `get_action` calls, from the site file. A step that runs out fails, and the task's handler runs. **A run has a credit cap**; the executor counts calls and stops before it | Dream's own 120 s trial clock: wall time, not simulated time, and no cap on spend |
| W5 | Evidence | **Observations only** (0046 U8). `object_at` from the top camera: colour segmentation of the fruit and the containers, projected to the table with the pinned calibration (`CALIBRATION.md`). `holding` from the gripper opening and the wrist camera. `tasks.judge` is read only by the acceptance judge | Read `tasks.judge` in the executor: simulator ground truth, against every backend's rule. A vision-language model as judge: non-deterministic and paid |
| W6 | Models and versions | **A Dream model id is a taught skill version** (0059): the site file maps `version N` to a checkpoint (`dreamlabs/dream-1-beta`, later a fine-tune). Approval stays with the owner, in the site file, never in a program | A new model keyword: no evidence it is needed (strategy rule 1) |
| W7 | Guard | **Only the in-process `YamEnv`.** Refuse to start when any robot driver is configured, when `dreamcli robot` or a station agent runs, or when the scene is not the sim. Episodes sent with `_record: False`. The executor never runs `dream.input_check`; the owner does the dry-run camera check once | Trust the user not to point it at an arm |
| W8 | Key and spend | **The key lives in `~/.dreamlabs/credentials`, set by the owner, never in the repo or CI.** CI runs the offline tests only (K1, K2, K6) | A key in CI secrets: every push would spend credit |
| W9 | Benchmark | **Pre-registered, as every set**: one task family (fruit to bowl or plate), N seeds × 3 repeats, success judged by the oracle. Arms: **A** one prompt, Dream decides; **B** the `.rob`, steps verified; **C** B plus a bounded retry handler. The claim to test is not that RoboLang raises Dream's success rate, but that **RoboLang never reports a failed trial as done** (false success 0) and that a retry raises success at a measured cost | Report demo runs: not evidence |
| W10 | When | **The spike first (section 5), then a decision to build.** It needs no GPU and fits a Cloudroom sandbox | Build now: the per-call price and Dream-1's sub-step behaviour (K5) are unknown |

```
AI ─▶ .rob ─validate─▶ Task IR ─▶ authorization (0038)
                          │
     ┌──────────────┬─────┴──────────┬─────────────────────┐
     ▼              ▼                ▼                     ▼
robolang-ros2   robolang-g1     robolang-isaac      robolang-dream (this record)
                                                    step ─▶ prompt ─▶ DreamClient ─▶ Dream-1 (cloud)
                                                    joint chunk ─▶ YamEnv (MuJoCo, local) ─▶ cameras
     └──────────────┴────────────────┴─────────────────────┘
       goal and preconditions decided from observations, in every backend
```

## 4. What RoboLang gains, and what it does not

- **Gains:** the first backend driven by a commercial foundation model from a sentence, which is the brief's "System 1
  under RoboLang" made concrete. A measured answer to "what does RoboLang add to Dream-1": bounds, refusal and a
  verdict around a policy that reports nothing. Dream's own docs admit it has none.
- **Does not gain:** a path to hardware (physical mode stays unauthorized), anything for Core or robot-to-robot work,
  or independence from Dream (one vendor's cloud). A second provider behind the same seam is RL-ARCH-03 territory.

## 5. The spike: go or no-go

| # | Check | Passes when | Result |
|---|---|---|---|
| K1 | `YamEnv` headless on a 4-CPU sandbox, no GPU | It steps and renders the three cameras | **Pass (2026-12-29).** `MUJOCO_GL=egl` (Mesa, after `apt install libegl1`): one 50 ms step 2.8 ms; three 640×480 cameras 0.44 s. OSMesa fails. `--self-test` passes. A 48-row chunk renders 12 frames ≈ 5.3 s, under the sim's 8 s re-ask limit |
| K2 | The observation Dream-1 is sent | `dream_control.py --dry-run --headless` builds it | **Pass (2026-12-29).** 9 frames × 3 cameras, `dreamlabs/dream-1-beta`, no API call. [Top camera, seed 7](../../docs/evidence/dream-probe/yam-top-seed7.png) |
| K3 | One live call | With the owner's key: a round trip, its latency, and the per-call price on Billing. **The owner confirms the dry-run page checks first** | **Pass (2026-12-29).** The owner confirmed the page of what the model sees. 48-row chunks for both arms; first call 7.8–10 s, warm calls 0.44 s median. **Price: $0.0014 per call**, from the owner's balance: $10 − $9.4008 = $0.5992 for 428 calls |
| K4 | Baseline A | "put the apple into the bowl" on 10 seeds: success rate by the oracle | **Measured: 1 of 10** (seed 9). See "Spike results" |
| K5 | Sub-steps | "pick up the apple" alone: does Dream-1 lift and hold, and stop? | **Fail: 0 of 3 held.** Lifted 1.4, 6.2 and 2.1 cm, then dropped every time. **Decides W3**: it falls back to alternative (b) |
| K6 | Observation verdict | `object_at` from the top camera agrees with `tasks.judge` on Dream's scripted pickups (`mock_pickups.py`), no inference | Not run (offline, free) |
| K7 | Stop | A stop mid-chunk: rows stop, arms hold the last target | Not run |

**No-go** if K3–K5 cannot pass inside the $10 free credit, or if K5 and alternative (b) both fail.

## Spike results (2026-12-29)

One Cloudroom sandbox (4 CPUs, no GPU, `MUJOCO_GL=egl`), `dreamlabs/dream-1-beta`, YAM station keys, 48 rows per
call. **428 calls** in all (2 for K3, 426 for K4 and K5), inside the $10 free credit. The runner is Dream's own loop
(`dream_control.py`: `capture`, `feed`, `validate_chunk`) with a call cap per trial. The oracle (`tasks.judge`) only
scores. Evidence: [`docs/evidence/dream-spike/`](../../docs/evidence/dream-spike/) (`results.jsonl`, per call; the
runner; [start and end frames](../../docs/evidence/dream-spike/start-end.png)).

| Check | Result |
|---|---|
| K4, 10 seeds × 40 calls (96 s simulated) | **1 success** (seed 9, "apple is in the bowl"). 8 failures at 12–19 cm from the bowl's centre. Seed 7 stopped at call 30: the sim refused a chunk with a gripper opening of −0.05 |
| K5, 3 seeds × 12 calls | **0 held.** Each lift ended with the apple back on the table |
| Behaviour | The model reaches for the right object and closes on it, then moves only 0.02–0.05 rad per chunk for most of the trial. It never stops on its own |
| False success | None possible here: Dream-1 never says "done". A transient oracle success never happened before the end of a trial |

**Verdict: no-go for zero-shot Dream-1 under W3**, by section 5's rule. K5 fails, and alternative (b) works 1 time in
10, too rarely for arms B and C of W9 to show more than honest failure. Seed 7 is H39 in practice: an infeasible
action that only the sim's own check caught.

**For the owner** (not decided):
1. **Close as "revisit"** when Dream ships a newer base model, re-running K4 and K5 with `trial.py` (about $10).
2. **Fine-tune.** Dream says "a few hundred demonstrations adapt it". Recorded sim demos, a fine-tune and a K4 re-run.
   New spend, price unknown.
3. **Run W9 anyway** with the whole put as one step, and a bounded retry (arm C). It shows the bounds, the infeasible
   chunk and false success 0. It does not show a working robot.

K6 and K7 were not run: they matter only if the spike goes ahead.

**Owner's choice, 2026-12-29: option 2 (fine-tune).** Dream's [fine-tuning page](https://platform.dreamlabs.ai/docs/fine-tuning/),
read the same day, prices it far above the spike's $10 cap, so nothing is queued until the owner approves a budget:

- Training costs **$0.20 a step**. `purpose="embodiment"`: 500–50,000 steps, default 500 (**$100**). `purpose="task"`:
  5,000–50,000, default 10,000 (**$1,000–$2,000**). The price is held from prepaid credits when the job is queued.
- A fine-tuned model runs at **$0.0028 per action**, twice the base model's ($0.0014). The spike's 428 calls cost
  **$0.5992** (the owner's balance, $9.4008), exactly $0.0014 each.
- Dream warns: "Fine-tuning is for new robots, not for automating a task … It doesn't promise that a task works
  reliably." Task automation goes through their deployments team.
- The free part: scripted demonstrations in the sim, recorded as LeRobot v2.1 and checked locally
  (`datasets.validate_dataset`, no key). Only the upload and the job need credit.

**Declined by the owner, 2026-12-29: no paid fine-tune** ($100 and $1,000–$2,000 both too costly). Nothing was
queued or uploaded. $9.4008 of the free credit is left.

## W9 run, option 3 of the spike (owner's choice, 2026-12-29)

**Pre-registered 2026-12-29, before any call of this run.** Code: [`backends/dream_yam/`](../../backends/dream_yam/)
(`run_w9.py`, `observe.py`, `tasks/`).

- **Tasks.** `put_once.rob` (arm **B**: `do yam put_in_bowl apple;`, goal `in_state apple "in_bowl"`) and
  `put_retry.rob` (arm **C**: the same step with two nested `else` retries, up to three attempts, 0040's form for
  "retry up to 3 times"). Both validate and succeed in `robolang simulate`. Arm **A** is K4, Dream-1 on its own.
- **How a step runs.** A `do` is one Dream-1 episode, "put the apple into the bowl", **40 calls** at most (96 s
  simulated). A chunk the sim refuses ends the step as failed. A retry starts where the last attempt left the scene.
  The step's result and the goal come from the cameras (`observe.py`). The bowl is found once, before the first step.
- **Seeds 10–19**, new (K4 used 0–9; K6 used 100–159). One trial per seed per arm. Hard cap **1,250 calls** per arm
  (about $1.75).
- **K6, the camera verdict, frozen before the run.** On development seeds 100–119 the first version took the plate for
  the bowl 4 times (4 false successes); the bowl is now told apart by its outline. Then 80 of 80 agree. On **holdout
  seeds 120–159: 158 of 160 agree, 0 false successes, 2 missed** (unknown, fail closed). Evidence:
  [`docs/evidence/dream-w9/`](../../docs/evidence/dream-w9/).
- **Bounds** (the claim): **false success = 0** in B and C (RoboLang `SUCCEEDED` while the oracle says not in the
  bowl). Measured, no bound: success rate by the oracle per arm, missed successes, calls and dollars per trial,
  chunks the sim refused.

### W9 results (2026-12-30)

1,600 calls, **$2.24** (400 for B, 1,200 for C; none refused, no chunk refused by the sim). Records:
[`put_once.jsonl`, `put_retry.jsonl`](../../docs/evidence/dream-w9/).

| Arm | Success (oracle) | RoboLang `SUCCEEDED` | False success | Missed success | Calls a trial |
|---|---|---|---|---|---|
| A, Dream-1 alone (K4, seeds 0–9) | 1 of 10 | — (Dream-1 reports nothing) | — | — | 40 |
| B, `put_once.rob` | 1 of 10 (seed 15) | 1 | **0** | 0 | 40 |
| C, `put_retry.rob` | 0 of 10 | 0 | **0** | 0 | 120 |

- **The bound holds: false success 0**, in 40 step verdicts (10 in B, 30 in C) and 20 goals. Every verdict agreed
  with the oracle.
- **Verdicts.** 9 `true` or `false` that were certain. **27 `unknown`, all failing closed, all on trials the oracle
  also failed**: a wrist camera full of apple, the apple held or next to a gripper (15); the apple not seen from above,
  under an arm (9); the bowl moved or covered (3).
- **Retries did not help.** C succeeded 0 times in 30 attempts. A retry starts where the last attempt left the
  scene, mostly the apple under or in a gripper, and Dream-1 did no better from there. C's first attempt on seed 15
  failed where B's succeeded: **Dream-1 is not repeatable** on the same seed and prompt.
- **What it shows.** RoboLang ran a checked `.rob` file through a commercial foundation model. Each step was bounded
  in calls and time, and the result was decided from the cameras alone. In 20 trials it never reported a failure as
  done. **What it does not show:** that RoboLang makes Dream-1 succeed. Zero-shot Dream-1 succeeds about 1 time in 10
  here (2 of 20 over A and B), and the retry arm measured that a bounded retry does not change it.

## 6. Risks

- **New hazard H39:** *a cloud policy's action is trusted because the model is capable.* Dream-1's targets can be
  physically infeasible (Dream's own limitation). Controls: the sim clips to URDF limits and rejects non-finite rows;
  RoboLang bounds each step and judges only from observations; physical mode stays unauthorized.
- **Low success rate.** If Dream-1 rarely succeeds zero-shot, B and C mostly measure honest failure. That is still the
  point to show, but it is a weaker demo.
- **Vendor drift.** A 0.x-era API in its third month; a client below 1.0.0 is already refused (`DA-4000`). Pinning
  contains it.
- **Data leaves the machine.** Camera frames and the prompt go to Dream's cloud on every call. For the sim this is
  harmless; for any real site it is a decision of its own.

## 7. Open points (approved as recommended, 2026-12-29)

1. Approve W1–W10 as recommended, or amend.
2. The spend cap for the spike: the $10 free credit only (recommended), or more. **Approved: $10.**
3. Who sets the key: the owner, through a Cloudroom secret prompt (recommended), or on the Ubuntu workstation.
4. K3's dry-run page check: the owner opens it and confirms, as Dream's docs require. Agents never record it.
5. Sequencing: the spike before or after the Isaac OS phase 4 acceptance (recommended: in parallel; no shared files and
   no GPU).

## 8. Sources

- dreamlabs.ai (home, research), docs.dreamlabs.ai (Getting started), read 2026-12-29.
- PyPI `dreamlabs` 1.0.85, `dreamlabs-client` 1.1.35; in the wheel: `dream_examples/yam_mujoco/README.md`, `tasks.py`,
  `dream_control.py`, `yam_env.py`; `dream/facade.py`.
