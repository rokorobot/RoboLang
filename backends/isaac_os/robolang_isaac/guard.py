"""The guard of the Isaac OS backend (S501): the G1 guard, plus the ROS 2 network, checked before any ROS 2 node exists.

The G1 guard (`robolang_g1.guard`) refuses DDS domain 0 and any interface but `lo`, anything that does not answer as the
simulator, and a clock that does not advance. This adds, in this order and before it:

1. `ROS_DOMAIN_ID` set, a number, and not 0 (the real robot's ROS 2 domain is the default one);
2. `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (ROS 2 discovery stays on this machine).

and afterwards requires the stand-in's identity to say `"controller": "external"` (the G1 stand-in, with its own
policy, is refused here, and this stand-in is refused by the G1 backend). There is no way to skip a step.
"""
from __future__ import annotations

import os

from robolang_g1 import guard as g1_guard
from robolang_g1.guard import CODE, GuardError

from . import CONTROLLER


def check_ros_env(env=None) -> None:
    """Pure: creates no ROS 2 node. Raises GuardError unless the environment confines ROS 2 to this machine."""
    env = os.environ if env is None else env
    raw = env.get("ROS_DOMAIN_ID")
    if raw is None or raw.strip() == "":
        raise GuardError("ROS_DOMAIN_ID is not set: ROS 2 would use the default domain 0, the real robot's")
    try:
        domain = int(raw)
    except ValueError:
        raise GuardError(f"ROS_DOMAIN_ID {raw!r} is not a number") from None
    if domain == 0:
        raise GuardError("ROS_DOMAIN_ID 0 is the real robot's ROS 2 domain; the simulation backend never uses it")
    if domain < 0:
        raise GuardError(f"invalid ROS_DOMAIN_ID {domain}")
    if env.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise GuardError("ROS_AUTOMATIC_DISCOVERY_RANGE must be LOCALHOST: ROS 2 discovery must stay on this machine")


def require_simulation(**kwargs):
    """Run the ROS 2 checks, then the G1 guard asking for an external controller. Returns `(client, identity)`."""
    check_ros_env()
    return g1_guard.require_simulation(controller=CONTROLLER, **kwargs)


__all__ = ["CODE", "GuardError", "check_ros_env", "require_simulation"]
