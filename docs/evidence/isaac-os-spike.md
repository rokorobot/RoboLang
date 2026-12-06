# Isaac OS spike (decision 0051, section 5), 2026-12-06

Box: one rented RTX 4090 (x86_64, 128 vCPU), driver 595.112.07, CUDA 13.2, TensorRT 10.16.0, image
`nvcr.io/nvidia/clara-holoscan/holoscan:v5.0.0-cuda13`, no Docker. Isaac OS from `rokorobot/isaac-os` at `a4ab23f`
(`v0.11.0`). Session time 26 minutes, 899 Cloud Credits. Logs, the configuration used and the scripts:
[`isaac-os-spike/spike-logs.tgz`](isaac-os-spike/spike-logs.tgz).

## K1: build

`./isaac_os build wbc_g1 mock --local` after installing what the Dockerfile installs for this application:
`python3-dev`, `ninja-build`, `libevdev-dev`, `liblz4-dev`, `nlohmann-json3-dev`, `libeigen3-dev`, `xvfb`; `mold`
2.40.4, CPM 0.42.1 and `sccache` v0.14.0-rapids.13 at the Dockerfile's checksums. The wrapper's `uv` environment could
not be created: `pypi.nvidia.com` is unreachable from the box (`holoscan-cli` 5.0.0 was installed from pypi.org; the
wrapper accepts it because the version matches its pin). The full build stopped only on the Isaac Sim targets (UCXX
headers missing, not in the image); `mock_wbc_g1` and `unitree_g1_wbc` were built as targets on their own.

## K2: mock

`mock_wbc_g1 --config-path=applications/wbc_g1/config/wbc_g1_config.yaml --message-count=4`: the TensorRT engine for
the Agile WBC policy was built for the RTX 4090 and cached, "WBC control loop is running", exit 0.

## K3: `unitree_sim` against Unitree MuJoCo

- **Simulator:** `unitree_mujoco` at `1eb6642` with `unitree_sdk2_python` at `814556d` and CycloneDDS 0.10, on DDS domain
  1 and `lo`. Its config ships with `ROBOT = "go2"` (a 20-motor LowState); set to `g1`, joystick off. A headless runner
  (`k3_sim.py`) replaces the viewer: MuJoCo at 2 ms, paced to real time, Unitree's bridge for `rt/lowstate`, and the
  PD law of the last `rt/lowcmd` applied at every physics step (the stock Python bridge applies it once per message,
  which at Isaac OS's 50 Hz is not what a motor driver does). An elastic band holds the torso, lowered from hanging to
  the feet on the floor between 10 and 40 s, and removed at 100 s.
- **Isaac OS configuration error:** `unitree_g1_wbc --domain-id=1` with `wbc_g1_sim_config.yaml` fails at start-up:
  "The startup joint pattern 'left_hand_.*' matches no joint". The 29-joint configuration leaves the hands out, the
  shared `operators/start_up/config/g1_start_up.yaml` still sets gains for them. With a copy of that file without its
  hand lines (`g1_start_up_nohands.yaml`), it runs.
- **Result:** commands at 50 Hz; the start-up routine runs its three waypoints and, after its 60 s hold, "the robot
  is enabled". On the band the WBC sways; at the release the band's pull throws the robot about 0.9 m, and it then
  **stands free from 101 to 190 s**: pelvis 0.729–0.732 m, tilt at most 1.4°, 14 cm of drift in 89 s (`k3_sim_run1.log`).

## K4: ROS 2 `Twist` through `ros2_bridge` (second box, 53 minutes, 1,813 Cloud Credits)

Same image and Isaac OS commit, a new RTX 4090 box. Source, scripts and logs:
[`isaac-os-spike/k4-files.tgz`](isaac-os-spike/k4-files.tgz).

- **ROS 2:** the box still reaches neither packages.ros.org nor NVIDIA's servers, so ROS 2 **Jazzy** was built from
  source (`ros_build.sh`: `rclcpp`, `rclpy`, the message packages, `ros2topic`, `rmw_fastrtps_cpp`; `colcon`, 4
  workers). Isaac OS's `ros2_bridge` compiles against it unchanged. Lyrical, the release NVIDIA names, was not tried.
- **The application** (`wbc_g1_ros2`): a copy of `applications/wbc_g1/real/main.cc` with the teleop input replaced by
  `Ros2Bridge::from_ros2<Twist>` on `/cmd_vel` into the WBC's velocity port, and the start-up's enable input left
  unconnected (it enables itself after its hold). The policy model had to be fetched by hand: the new target has no
  resource dependency on it (checksum checked).
- **Three things had to be fixed to make it run:**
  1. Two CycloneDDS libraries in one process (ROS's 0.10.5 and Unitree SDK2's) crash it with `free(): invalid pointer`.
     Fix: Unitree's library directory first on `LD_LIBRARY_PATH`, and ROS on Fast DDS (`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`).
  2. The WBC's velocity port refuses unstamped input (`TEMPORAL_CAPTURE_TIME_REQUIRED`): the bridge needs a
     `capture_time_clock`.
  3. That clock must count time since the epoch, like ROS. With the graph's own relative clock the bridge subscribed
     (one reliable subscription on `/cmd_vel`), the messages arrived, and the robot did not move: the WBC never took
     them as current. With `RealtimeClock{.use_time_since_epoch = true}` it walks.
- **Result, walking:** the K3 setup (MuJoCo, band released at 100 s). The robot stood still for 10 s at
  (1.15, 0.15) m; a Python `rclpy` node then published `vx = 0.5` for 5 s at 50 Hz. The robot walked from (1.15, 0.15)
  to (3.14, −0.19): **2.02 m in about 6 s**, pelvis 0.71–0.74 m, tilt at most 3.7°, and stood again within a second of
  the command returning to zero (`run_walk/`).
- **Result, joint states: fails.** Exporting the joint-state subscriber's output to `/joint_states` with
  `to_ros2<JointState>` stops the graph at its first cycle: `RUNTIME_OPERATOR_CALLBACK_FAILED` in
  `joint_state_subscriber`, cause `kInvalidArgument` (`run_export/`). Without the export the same graph runs. The cause
  was not found in the time left; one guess is the export's timestamp or name check, not verified.

**K4: half passed.** The robot walks 2 m from a ROS 2 node; joint states do not come back over ROS 2. **Accepted as is by the owner, 2026-12-06:** RoboLang reads joint states from `rt/lowstate` directly.

## K5: not tested

It was not attempted on this box.

## K6: the controller killed

The same run, the controller killed (SIGKILL) at about 145 s while the robot stood: `rt/lowcmd` stops; the simulator
keeps applying the last targets (a choice of this runner: how the real G1's drivers behave when commands stop is not
modelled). The robot stood about 3 s, began to tilt at 148 s and lay on the floor at 150 s: tilt 98°, pelvis 0.11 m, 1 m
from where it stood (`k6_sim.log`). This is hazard H30: under Isaac OS the balance is a user process.
