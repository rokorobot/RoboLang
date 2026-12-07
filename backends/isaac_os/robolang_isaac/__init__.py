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
TWIST_HZ = 50.0
