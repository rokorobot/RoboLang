"""RoboLang Isaac OS backend (simulation only): the G1 in MuJoCo, balanced by NVIDIA's whole-body controller
(spec/isaac-backend-v0.1.md, decision 0051). Walking only: `grasp` and `place` are refused (S508)."""

__version__ = "0.1.0"

# What the stand-in's identity says about who balances the robot (the G1 stand-in has no such key).
CONTROLLER = "external"
# The controller is alive while `rt/lowcmd` keeps arriving: the stand-in zeroes the torque after this long without one
# (simulation time), and the robot reports `fsm_id` (1, None) after this long (wall time, as the robot sees it).
LOWCMD_TIMEOUT_S = 0.1
CMD_VEL_TOPIC = "/cmd_vel"
TWIST_HZ = 50.0
