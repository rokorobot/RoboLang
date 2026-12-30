# robolang-dimos

The Unitree G1 in MuJoCo, balanced by Dimensional's `dimOS` GR00T whole-body controller (`unitree_g1_groot_wbc`).
**Simulation only, walking and station arrival only.** Decision: [0061](../../spec/decisions/0061-dimos-execution-backend.md).

`move` and `wait for` run; `grasp`, `place`, `do`, `measure`, `choose` and `wait until` are refused before any motion
(`S508`/`S509`/`S522`/`S523`). RoboLang bypasses `dimos-orchestration` completely (single mission owner, hazard H40)
and verifies every goal from head RGB camera, IMU and joint observations alone, never from `MujocoSimModule.odom`.

```
.rob ─validate─▶ Task IR ─▶ robolang_dimos.executor
                              ├─ publishes /cmd_vel (LCM, zero-velocity stop on exit)
                              ├─ reads /color_image (JpegLcm), /camera_info, /g1/imu, /g1/joints
                              └─ ignores /odom (oracle-only) and bypasses dimos-orchestration
                                     │
                                     ▼
                         dimOS unitree_g1_groot_wbc (headless CPU MuJoCo + ONNX WBC)
```

| Path | Role |
|---|---|
| `robolang_dimos/guard.py` | simulation-only guard (`S501`): loopback LCM (`ttl=0`), headless MuJoCo, `MujocoG1Connection`, no hardware DDS env, no `dimos-orchestration` |
| `robolang_dimos/refusal.py` | pre-motion Task IR checker: accepts `move` and `wait for` with `robot_at`/`robot_ready`; refuses everything else with `S508`/`S509`/`S522`/`S523` |
| `robolang_dimos/observe.py` | observation-only predicates (`robot_ready`, `robot_at` via ArUco `DICT_4X4_50` + `solvePnP`), IMU tilt fall check (`S516`), fail-closed `unknown` (`S302`/`S517`) |
| `robolang_dimos/scenes.py` | builds open-floor ArUco MuJoCo scenes from dimOS's cached `g1_gear_wbc.xml` (`e_park_amr`, `e_pause_home`, `e_park_amr_occluded`) |
| `robolang_dimos/sim_server.py` | launches headless dimOS `MujocoSimModule` (`head_color`, 640×480 at 2 fps, `shadows="off"`, `keep_realtime="on"`, `n_workers=3`) without `dimos-orchestration` |
| `robolang_dimos/executor.py` | closed-loop walking executor (IMU yaw hold + camera marker servo), zero-velocity biped stop (Y7), structured JSON run records |
| `robolang_dimos/cli.py` | CLI for single `.rob` task runs |
| `robolang_dimos/acceptance.py` | repeatable multi-run walking, refusal, and false-success acceptance runner |

## Offline unit tests (no dimOS, no MuJoCo, no GPU)

```sh
python -m pip install -e . -e "backends/dimos_g1[test]"
python -m pytest -q backends/dimos_g1/tests
```

## Live CPU simulation (inside dimOS's isolated Python 3.12 venv)

Requires `dimensionalOS/dimos` at commit `be0d0688` synced with `dimos-unitree[onnx]` and `dimos-manipulation`,
`libegl1`, `portaudio19-dev`, and loopback multicast (`sudo ip link set lo multicast on && sudo ip route replace 224.0.0.0/4 dev lo`).

```sh
PYTHONPATH=src:backends/dimos_g1 /path/to/dimos/.venv/bin/python -m robolang_dimos.cli \
    bench/reference/e_park_amr.rob --bindings bench/reference/e_park_amr.json \
    --scene e_park_amr --out record.json

PYTHONPATH=src:backends/dimos_g1 /path/to/dimos/.venv/bin/python -m robolang_dimos.acceptance \
    --repeats 3 --out-dir docs/evidence/dimos-acceptance
```
