"""The robot of the Isaac OS backend: the G1 robot of `robolang_g1.robot` with a ROS 2 walking command.

There is no `sport` service (no `LocoClient`): the walking controller is `wbc_g1_ros2`, which takes a
`geometry_msgs/Twist` on `/cmd_vel` and writes `rt/lowcmd`. This class sends the Twist and reads `rt/lowcmd` (read-only,
to tell whether the controller is alive). Everything else is the G1 robot's: `rt/lowstate`, the hand states, the camera.
RoboLang never writes `rt/lowcmd` (V8): the controller is the balance.

* `set_velocity` sets the command a 50 Hz thread publishes. The duration is simulation time (`LowState_.tick`); when it
  has passed the command is zero. The thread publishes zero whenever nothing else is commanded, so a stop is a zero
  velocity. After `silence()` (a fall) no command is accepted and the thread publishes only zero: under Isaac OS zero
  velocity is the stop (V8), and what the WBC does when its velocity input simply stops is not measured.
* `fsm_id` stands in for the walking service's state, from `rt/lowcmd`'s freshness.
* Arm and hand calls raise S508: arm targets need the joint-command combiner (K5), not tested.

The publisher is injected (a function `publish(vx, vy, wz)`), so tests need no ROS 2; `ros2_twist_publisher()` makes
the real one and imports `rclpy` only then.
"""
from __future__ import annotations

import threading
import time

from robolang_g1.executor import BackendFailure
from robolang_g1.robot import Robot

from . import CMD_VEL_TOPIC, CONTROLLER_ALIVE_S, TWIST_HZ

NO_ARMS = "this backend walks only: arm and hand targets are not supported (K5 was not tested)"
ERR_PARAMETER = -2  # `set_velocity` with a duration that is not a positive number


def ros2_twist_publisher():
    """The real publisher: a node `robolang_isaac` publishing `geometry_msgs/Twist` on `/cmd_vel`. `rclpy` comes from
    the ROS 2 installation (Fast DDS, `rmw_fastrtps_cpp`), and is imported here and nowhere else."""
    from .guard import check_ros_env

    check_ros_env()  # no node before the ROS 2 network is confined (the guard has already run; this cannot be skipped)
    import rclpy
    from geometry_msgs.msg import Twist

    if not rclpy.ok():
        rclpy.init(args=None)
    node = rclpy.create_node("robolang_isaac")
    pub = node.create_publisher(Twist, CMD_VEL_TOPIC, 10)

    def publish(vx: float, vy: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
        pub.publish(msg)

    return publish


class IsaacRobot(Robot):
    """Create it after the guard has run (the DDS channel factory must exist, and so must the ROS 2 checks)."""

    def __init__(self, publisher=None):
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_

        super().__init__()
        sub = ChannelSubscriber("rt/lowcmd", LowCmd_)  # read-only: the controller's own command
        sub.Init(self._on_lowcmd, 10)
        self._subs.append(sub)
        self._init_walking(publisher or ros2_twist_publisher())

    @staticmethod
    def _make_loco():
        return None  # no `sport` service

    def _init_walking(self, publisher) -> None:
        """The Twist thread and the controller's freshness (no DDS here: the tests build the robot from this)."""
        self.lowcmd_wall: float | None = None  # wall clock of the last `rt/lowcmd`
        self.lowcmd_tick: int | None = None  # the `rt/lowstate` tick (ms) when it arrived
        self._publish = publisher
        self._twist = (0.0, 0.0, 0.0)
        self._until_ms = 0  # simulation time at which `_twist` ends
        self._twist_lock = threading.Lock()
        self._twist_stop = threading.Event()
        self.twists_published = 0
        self._twist_thread = threading.Thread(target=self._twist_loop, name="cmd-vel", daemon=True)
        self._twist_thread.start()

    # ------------------------------------------------------------------------------------------ the controller

    def _on_lowcmd(self, msg) -> None:
        self.lowcmd_wall = time.monotonic()
        self.lowcmd_tick = self.low_tick

    def controller_alive(self) -> bool:
        """`rt/lowcmd` arrived within CONTROLLER_ALIVE_S of simulation time of the latest `rt/lowstate`. Measured against
        the robot's own clock, not the wall's: both arrive on this process's DDS threads, so a pause of this process
        (image processing holding the interpreter) delays both alike and is not taken for a stopped controller (phase
        2b: a wall-clock check gave a false S503)."""
        tick = self.lowcmd_tick
        return tick is not None and self.low_tick - tick <= CONTROLLER_ALIVE_S * 1000

    def fsm_id(self) -> tuple[int, int | None]:
        """(0, 500) while the controller's `rt/lowcmd` arrives, (1, None) when it does not (the balance is gone)."""
        return (0, 500) if self.controller_alive() else (1, None)

    # ------------------------------------------------------------------------------------------ walking

    def set_velocity(self, vx: float, vy: float, wz: float, duration: float) -> int:
        """Command a velocity for `duration` seconds of simulation time. Returns 0; nothing is sent once silenced."""
        if self.silenced:
            return -1
        if not duration > 0:
            return ERR_PARAMETER
        self.commands_sent["set_velocity"] += 1
        with self._twist_lock:
            self._twist = (float(vx), float(vy), float(wz))
            self._until_ms = self.low_tick + int(float(duration) * 1000)
        return 0

    def _twist_loop(self) -> None:
        period = 1.0 / TWIST_HZ
        next_at = time.monotonic()
        while not self._twist_stop.is_set():
            with self._twist_lock:
                live = not self.silenced and self.low_tick < self._until_ms
                twist = self._twist if live else (0.0, 0.0, 0.0)
            self._publish(*twist)
            self.twists_published += 1
            next_at += period
            delay = next_at - time.monotonic()
            if delay > 0:
                self._twist_stop.wait(delay)
            else:  # late: do not race to catch up
                next_at = time.monotonic()

    def close(self) -> None:
        self._twist_stop.set()
        self._twist_thread.join(timeout=2)

    def silence(self) -> None:
        super().silence()  # from here on only zero is published (the Twist thread keeps running)
        with self._twist_lock:
            self._twist = (0.0, 0.0, 0.0)

    # ------------------------------------------------------------------------------------------ no arms, no hands

    def start_arm_sdk(self):
        raise BackendFailure("S508", NO_ARMS)

    def set_arm(self, q, kp, kd, weight):
        raise BackendFailure("S508", NO_ARMS)

    def ramp_arm(self, *args, **kwargs):
        raise BackendFailure("S508", NO_ARMS)

    def hand_command(self, *args, **kwargs):
        raise BackendFailure("S508", NO_ARMS)
