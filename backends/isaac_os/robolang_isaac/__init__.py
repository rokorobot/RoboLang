"""RoboLang Isaac OS backend (simulation only): the G1 in MuJoCo, balanced by NVIDIA's whole-body controller
(spec/isaac-backend-v0.1.md, decision 0051). Walking only: `grasp` and `place` are refused (S508)."""

__version__ = "0.1.0"

# What the stand-in's identity says about who balances the robot (the G1 stand-in has no such key).
CONTROLLER = "external"
# The controller is alive while `rt/lowcmd` keeps arriving: the stand-in zeroes the torque after this long without one
# (simulation time).
LOWCMD_TIMEOUT_S = 0.1
# The robot's own check is looser: the WBC skips a tick when no new `rt/lowstate` sample arrived within its period, and
# gaps above 0.1 s happen while it balances well (phase 2b: a false S503 in the middle of a walk).
CONTROLLER_ALIVE_S = 0.5
CMD_VEL_TOPIC = "/cmd_vel"
# RoboLang's arm targets (K5): `sensor_msgs/JointState`, the 14 arm joints by name plus ARM_WEIGHT, which the graph's
# ArmBlendOp blends into the WBC's command as Unitree's rt/arm_sdk does on the real robot.
ARM_TOPIC = "/arm_targets"
ARM_JOINTS = tuple(f"{side}_{j}_joint" for side in ("left", "right") for j in (
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"))
ARM_FIRST = 15  # the SDK index of left_shoulder_pitch_joint: the arm joints are 15-28
ARM_WEIGHT = "arm_weight"
TWIST_HZ = 50.0
