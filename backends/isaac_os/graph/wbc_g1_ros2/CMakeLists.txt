# RoboLang Isaac OS backend (decision 0051, spec/isaac-backend-v0.1.md): wbc_g1's robot-facing graph with a ROS 2 bridge. Not part of Isaac OS.
include(isaac_deps/cli11)
include(isaac_deps/cuda)
include(isaac_deps/holoscan)

add_executable(wbc_g1_ros2 main.cc)
target_include_directories(wbc_g1_ros2 PRIVATE ${PROJECT_SOURCE_DIR})
target_link_libraries(wbc_g1_ros2
  PRIVATE
    CLI11::CLI11
    CUDA::cudart
    holoscan::config_io
    holoscan::core
    holoscan::params
    isaac::common::joint_cpu_messages
    isaac::common::ros2_bridge
    isaac::operators::agile_wbc
    isaac::operators::g1_low_level::joint_command_publisher
    isaac::operators::g1_low_level::joint_state_subscriber
    isaac::operators::start_up
    isaac::operators::teleop_twist_command
)
