# ROS 2 Jazzy from source (the box reaches neither packages.ros.org nor the Isaac ROS repository): only what the
# Isaac OS ROS 2 bridge needs, plus rclpy and the ros2 CLI for the test node.
set -e
export DEBIAN_FRONTEND=noninteractive
apt-get install -y -qq --no-install-recommends python3-empy python3-catkin-pkg python3-lark python3-numpy python3-yaml \
  python3-setuptools libyaml-dev libspdlog-dev libtinyxml2-dev libasio-dev libacl1-dev libssl-dev wget > /dev/null
pip install -q --break-system-packages colcon-common-extensions vcstool rosdep 2>&1 | grep -v WARNING || true
mkdir -p /opt/ros2_jazzy/src && cd /opt/ros2_jazzy
curl -fsSL https://raw.githubusercontent.com/ros2/ros2/jazzy/ros2.repos -o ros2.repos
vcs import --shallow src < ros2.repos > /dev/null
rosdep init > /dev/null 2>&1 || true
rosdep update --rosdistro jazzy > /dev/null
rosdep install --from-paths src --ignore-src -y -r --rosdistro jazzy \
  --skip-keys "fastcdr rti-connext-dds-6.0.1 urdfdom_headers python3-vcstool" > /tmp/rosdep.log 2>&1 || true
# The box shows 128 CPUs but has 16 GB of memory: 64 workers ran the compiler out of memory (phase 2, fastrtps).
MAKEFLAGS=-j4 colcon build --merge-install --packages-up-to rclcpp rclpy sensor_msgs geometry_msgs nav_msgs ament_cmake ros2topic \
  rmw_fastrtps_cpp --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release --parallel-workers 2 > /tmp/colcon.log 2>&1
echo ROS_BUILD_OK
