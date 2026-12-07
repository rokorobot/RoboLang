# Build the RoboLang Isaac OS graph (wbc_g1_ros2) on a GPU box with the Holoscan image
# nvcr.io/nvidia/clara-holoscan/holoscan:v5.0.0-cuda13 (spec/isaac-backend-v0.1.md, phase 2). Run as root:
#
#   bash backends/isaac_os/scripts/build_ros2.sh        # once: ROS 2 Jazzy from source into /opt/ros2_jazzy
#   ISAAC_ROOT=/workspace/isaac-os bash backends/isaac_os/scripts/build_graph.sh
#
# This is what the spike did for K1 and K4 (docs/evidence/isaac-os-spike.md): the Dockerfile's build tools at its
# checksums, the fork rokorobot/isaac-os at the pinned commit (unpatched), and our application copied into its tree.
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
ISAAC_ROOT="${ISAAC_ROOT:-/workspace/isaac-os}"
PIN=a4ab23f83266201fd117a4cf4205fb28c936b257  # upstream v0.11.0 (decision 0051 V3)
MODEL_URL=https://github.com/nvidia-isaac/WBC-AGILE/raw/v1.2/agile/data/policy/velocity_g1/unitree_g1_velocity_e2e.onnx
MODEL_SHA=8995f2462ba2d0d83afe08905148f6373990d50018610663a539225d268ef33b
export DEBIAN_FRONTEND=noninteractive

apt-get update -qq
apt-get install -y -qq --no-install-recommends python3-dev python3-pip ninja-build git curl libevdev-dev liblz4-dev \
  nlohmann-json3-dev libeigen3-dev > /dev/null
curl -fsSL -o /tmp/mold.tar.gz https://github.com/rui314/mold/releases/download/v2.40.4/mold-2.40.4-x86_64-linux.tar.gz
echo "4c999e19ffa31afa5aa429c679b665d5e2ca5a6b6832ad4b79668e8dcf3d8ec1  /tmp/mold.tar.gz" | sha256sum --check --strict -
tar -xzf /tmp/mold.tar.gz -C /usr/local --strip-components=1 --no-same-owner --no-same-permissions
export CPM_CMAKE_FILE=/usr/local/share/cmake/Modules/CPM.cmake
mkdir -p "$(dirname "$CPM_CMAKE_FILE")"
curl -fsSL -o "$CPM_CMAKE_FILE" https://github.com/cpm-cmake/CPM.cmake/releases/download/v0.42.1/CPM.cmake
echo "f3a6dcc6a04ce9e7f51a127307fa4f699fb2bade357a8eb4c5b45df76e1dc6a5  $CPM_CMAKE_FILE" | sha256sum --check --strict -
V=v0.14.0-rapids.13
curl -fsSL -o /tmp/s.tgz "https://github.com/rapidsai/sccache/releases/download/$V/sccache-$V-x86_64-unknown-linux-musl.tar.gz"
echo "7e50574d0cd9e636b1c357490543a061fae2b088c75e1231e6645d75e53a1ce6  /tmp/s.tgz" | sha256sum --check --strict -
tar -xzf /tmp/s.tgz --strip-components=1 -C /usr/local/bin "sccache-$V-x86_64-unknown-linux-musl/sccache"
# pypi.nvidia.com was unreachable from the spike's box; the wrapper accepts pypi.org's build of the pinned version.
pip install -q --break-system-packages holoscan-cli==5.0.0

if [ ! -d "$ISAAC_ROOT/.git" ]; then
  git clone -q https://github.com/rokorobot/isaac-os.git "$ISAAC_ROOT"
fi
cd "$ISAAC_ROOT"
git checkout -q "$PIN"
rm -rf applications/wbc_g1_ros2
cp -r "$HERE/graph/wbc_g1_ros2" applications/
cp -r "$HERE/graph/config" applications/wbc_g1_ros2/config
if ! grep -q "add_isaac_application(wbc_g1_ros2" applications/CMakeLists.txt; then
  printf '\n# RoboLang Isaac OS backend (decision 0051), not part of Isaac OS\nadd_isaac_application(wbc_g1_ros2 DEPENDS\n  COMMON joint_cpu_messages geometry_cpu_messages ros2_bridge\n  OPERATORS agile_wbc g1_low_level start_up teleop\n)\n' \
    >> applications/CMakeLists.txt
fi
# The new target has no resource dependency on the policy model, so it is fetched here (at its checksum).
M=data/nvidia_wbc_agile_velocity_unitree_g1/unitree_g1_velocity_e2e.onnx
mkdir -p "$(dirname "$M")"
[ -f "$M" ] || curl -fsSL -o "$M" "$MODEL_URL"
echo "$MODEL_SHA  $M" | sha256sum --check --strict -

set +u; source /opt/ros2_jazzy/install/setup.bash; set -u
# The wrapper configures build/wbc_g1_ros2; in the spike it stopped on targets this application does not need, so the
# application's own target is then built directly.
./isaac_os build wbc_g1_ros2 --local || true
cmake --build build/wbc_g1_ros2 --target wbc_g1_ros2 -j "${JOBS:-8}"
test -x build/wbc_g1_ros2/applications/wbc_g1_ros2/wbc_g1_ros2
echo "BUILD_GRAPH_OK $ISAAC_ROOT/build/wbc_g1_ros2/applications/wbc_g1_ros2/wbc_g1_ros2"
