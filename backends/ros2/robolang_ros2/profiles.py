"""Closed robot profiles for the optional ROS 2 / Gazebo backend (decision 0047 B7, B10).

`ur5e` is the default when a site file omits `robot_profile` (100% compatible with existing
H3 Gazebo scenes). `open_manipulator_x` adds ROBOTIS OpenManipulator-X (4-axis desktop arm)
for the low-energy bench pilot, first against its Gazebo model. Physical mode stays disabled
until decision 0047 step 4.
"""
from __future__ import annotations

from dataclasses import dataclass

# Decision 0047 section 3 low-energy hardware ceilings (checked by the owner against
# ISO/TS 15066 and ISO 10218-1 before signing the bench safety case).
BENCH_MAX_SPEED_MPS = 0.25  # E3: reduced speed ceiling (250 mm/s)
BENCH_MAX_REACH_M = 0.50  # E5: bench reach ceiling

# Dynamixel X-series hardware error status bitmask (Protocol 2.0, address 70).
DYNAMIXEL_ERROR_BITS: tuple[tuple[int, str], ...] = (
    (0x01, "input_voltage"),
    (0x04, "overheating"),
    (0x08, "motor_encoder"),
    (0x10, "electrical_shock"),
    (0x20, "overload"),
)


@dataclass(frozen=True)
class RobotProfile:
    """Static kinematics/controller bindings for one supported robot model."""

    name: str
    bench_eligible: bool
    arm_joints: tuple[str, ...]
    tool_link: str
    gripper_joint: str
    gripper_open: float
    gripper_closed: float
    gripper_tolerance: float
    under_xy_m: float
    under_z_m: tuple[float, float]
    planning_group: str
    moveit_robot_name: str
    moveit_config_package: str
    srdf_path: str
    arm_controller: str
    gripper_controller: str
    hold_topic: str
    version_packages: tuple[str, ...]

    @property
    def ready_controllers(self) -> tuple[str, ...]:
        return ("joint_state_broadcaster", self.arm_controller, self.gripper_controller)


UR5E = RobotProfile(
    name="ur5e",
    bench_eligible=False,
    arm_joints=(
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ),
    tool_link="tool0",
    gripper_joint="robotiq_85_left_knuckle_joint",
    gripper_open=0.0,
    gripper_closed=0.8,
    gripper_tolerance=0.05,
    under_xy_m=0.1,
    under_z_m=(0.05, 0.35),
    planning_group="ur_manipulator",
    moveit_robot_name="ur",
    moveit_config_package="ur_moveit_config",
    srdf_path="srdf/ur.srdf.xacro",
    arm_controller="joint_trajectory_controller",
    gripper_controller="gripper_trajectory_controller",
    hold_topic="/joint_trajectory_controller/joint_trajectory",
    version_packages=(
        "ros-lyrical-moveit",
        "ros-lyrical-gz-ros2-control",
        "ros-lyrical-ur-simulation-gz",
    ),
)

OPEN_MANIPULATOR_X = RobotProfile(
    name="open_manipulator_x",
    bench_eligible=True,
    arm_joints=("joint1", "joint2", "joint3", "joint4"),
    tool_link="end_effector_link",
    gripper_joint="gripper_left_joint",
    gripper_open=0.01,
    gripper_closed=-0.01,
    gripper_tolerance=0.004,
    under_xy_m=0.05,
    under_z_m=(0.0, 0.12),
    planning_group="arm",
    moveit_robot_name="open_manipulator_x",
    moveit_config_package="open_manipulator_x_moveit_config",
    srdf_path="config/open_manipulator_x.srdf",
    arm_controller="arm_controller",
    gripper_controller="gripper_controller",
    hold_topic="/arm_controller/joint_trajectory",
    version_packages=(
        "ros-lyrical-moveit",
        "ros-lyrical-gz-ros2-control",
        "ros-lyrical-open-manipulator-x-description",
    ),
)

PROFILES: dict[str, RobotProfile] = {
    UR5E.name: UR5E,
    OPEN_MANIPULATOR_X.name: OPEN_MANIPULATOR_X,
}


def profile_of(name: str) -> RobotProfile:
    if name not in PROFILES:
        raise KeyError(f"unknown robot profile {name!r}")
    return PROFILES[name]


def decode_dynamixel_errors(status_byte: int) -> tuple[str, ...]:
    """Decode Dynamixel Protocol 2.0 hardware error status bits into fault names."""
    if not isinstance(status_byte, int) or isinstance(status_byte, bool) or status_byte < 0:
        return ("invalid_status",)
    return tuple(label for bit, label in DYNAMIXEL_ERROR_BITS if status_byte & bit)
