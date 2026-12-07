# Set up a GPU box for the Isaac OS backend (spec/isaac-backend-v0.1.md, phases 2 and 3). Run as root from the
# repository root, on the Holoscan image nvcr.io/nvidia/clara-holoscan/holoscan:v5.0.0-cuda13:
#
#   bash backends/isaac_os/scripts/box_setup.sh > setup.log 2>&1
#
# ROS 2 from source and the G1 assets build side by side; the graph needs ROS 2, so it comes after.
set -euo pipefail
cd "$(dirname "$0")/../../.."
export DEBIAN_FRONTEND=noninteractive PIP_BREAK_SYSTEM_PACKAGES=1 G1_ASSETS="${G1_ASSETS:-/opt/g1-assets}" JOBS=32
apt-get update -qq
apt-get install -y -qq --no-install-recommends cmake git curl build-essential python3-dev python3-pip libegl1 \
  libgl1 libglib2.0-0 > /dev/null
bash backends/isaac_os/scripts/build_ros2.sh > /tmp/ros2.log 2>&1 &
ROS_PID=$!
bash backends/unitree_g1/scripts/fetch_assets.sh > /tmp/assets.json 2> /tmp/assets.log
python3 -m pip install -q -e . -e "backends/unitree_g1[test]" -e "backends/isaac_os[test]"
wait $ROS_PID
tail -1 /tmp/ros2.log
bash backends/isaac_os/scripts/build_graph.sh > /tmp/graph.log 2>&1
tail -1 /tmp/graph.log
echo BOX_SETUP_OK
