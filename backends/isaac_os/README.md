# robolang-isaac

The Unitree G1 in MuJoCo, balanced by NVIDIA's Isaac OS whole-body controller. **Simulation only, walking only.**
Spec: [isaac-backend-v0.1.md](../../spec/isaac-backend-v0.1.md); decision [0051](../../spec/decisions/0051-isaac-os-execution-backend.md).
`move` and `wait_for` run; `grasp` and `place` are refused with S508 before any motion. It reuses `robolang-g1` (executor,
operations, perception, sites, scenes, stand-in) and adds only what differs.

```
robolang_isaac.cli ── G1 executor ── Twist on /cmd_vel (ROS 2) ──▶ wbc_g1_ros2 (graph/, C++) ── rt/lowcmd ──▶
                      reads rt/lowstate, rt/lowcmd, head camera                                              robolang_isaac.sim
```

| Path | |
|---|---|
| `robolang_isaac/sim.py` | the G1 stand-in with the controller outside it: PD of `rt/lowcmd` at every physics step, zero torque without one for 0.1 s; starts `supported`; identity `"controller": "external"` |
| `robolang_isaac/robot.py` | the G1 robot without `LocoClient`: 50 Hz Twist thread (duration in simulation time, zero by default), `fsm_id` from `rt/lowcmd` freshness, arm and hand calls raise S508 |
| `robolang_isaac/guard.py` | the G1 guard, plus `ROS_DOMAIN_ID` set and not 0, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, and `controller == "external"` |
| `robolang_isaac/controller.py` | launcher for `wbc_g1_ros2`: environment, log, waits for "the robot is enabled", then the stand-in's `free` stance; never stops it while the stand-in runs |
| `robolang_isaac/cli.py`, `ops.py`, `executor.py` | the G1 command line, operations and executor with this robot and refusals |
| `graph/`, `scripts/` | the C++ graph and its build on a GPU box (phase 2; not part of the Python package) |

## Test it (no GPU, no ROS 2)

```sh
python -m pip install -e .                                   # robolang (repo root)
bash backends/unitree_g1/scripts/fetch_assets.sh             # as for robolang-g1
python -m pip install -e "backends/unitree_g1[test]" -e "backends/isaac_os[test]"
python -m pytest -q backends/isaac_os/tests
```

## Run it (a GPU box with the graph built, phase 2)

```sh
export ROS_DOMAIN_ID=7 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST              # the guard refuses anything else
MUJOCO_GL=egl python -m robolang_isaac.sim --site SITE.json --run-dir DIR &   # starts supported
python -m robolang_isaac.controller --exe .../wbc_g1_ros2 --config-path backends/isaac_os/graph/config/wbc_g1_robolang_sim.yaml \
    --unitree-lib /path/to/unitree/cyclonedds/lib --log controller.log --record controller.json &   # about a minute, then free
python -m robolang_isaac.cli TASK.rob --task NAME --site SITE.json --bind r=robot_1 ... --out record.json \
    --controller-record controller.json
```

Stop the stand-in first, then the launcher (it waits for the stand-in to end before stopping the controller, and leaves
the controller running otherwise: the controller is the robot's balance). `rclpy` is needed only for the real `/cmd_vel`
publisher, from the ROS 2 installation that runs the graph.
