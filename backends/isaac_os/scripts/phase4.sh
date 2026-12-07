# Phase 4, grasp and place (spec/isaac-backend-v0.1.md, "Phase 4"), on a GPU box.
# From the repository root, as root:
#
#   bash backends/isaac_os/scripts/phase4.sh [--repeats 1 --only NAME,...] > /workspace/phase4.log 2>&1
#
# Set-up, then robolang_isaac.phase4 (resumable: rerun this script after an interruption; set SKIP_SETUP=1 once the
# box is set up). Results: /workspace/phase4.json and /workspace/phase4.run/.
set -uo pipefail
cd "$(dirname "$0")/../../.."
if [ -z "${SKIP_SETUP:-}" ]; then
  echo "== setup $(date -u +%T)"; bash backends/isaac_os/scripts/box_setup.sh > /workspace/setup.log 2>&1
  tail -3 /workspace/setup.log
fi
export ISAAC_ROOT="${ISAAC_ROOT:-/workspace/isaac-os}" G1_ASSETS="${G1_ASSETS:-/opt/g1-assets}"
export CYCLONEDDS_HOME="$G1_ASSETS/cyclonedds" MUJOCO_GL="${MUJOCO_GL:-egl}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROBOLANG_UNITREE_LIB=$(ls -d "$ISAAC_ROOT"/.cache/cpm/unitree_sdk2/*/thirdparty/lib/x86_64 | head -1)
set +u; source /opt/ros2_jazzy/install/setup.bash; set -u
# Nothing from an earlier run may still be running: a second stand-in or controller on the domain spoils every run
# after it (phase 2b: two runs at a quarter of real time).
for p in $(pgrep -f "[r]obolang_isaac[.]sim|[r]obolang_isaac[.]controller|[w]bc_g1_ros2/applications"); do
  kill -9 "$p" 2>/dev/null
done
echo "== phase 4 $(date -u +%T)  (load: $(cut -d' ' -f1-3 /proc/loadavg))"
python3 -m robolang_isaac.phase4 --out /workspace/phase4.json --run-dir /workspace/phase4.run "$@"
echo "== done $(date -u +%T) exit $?"
