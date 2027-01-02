"""ROS 2 / MoveIt / Gazebo operations. The graph is checked before constructing a planner or action client."""
from __future__ import annotations

import re
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

from . import observe
from .executor import STOP_CODES, STOP_MESSAGES, BackendFailure, Stop
from .profiles import UR5E, RobotProfile, decode_dynamixel_errors

PLAN_ATTEMPTS = 3
FRAMES = 10  # camera frames fused per observation (10 Hz camera: one simulated second)
SETTLE_MS = 500  # let a released object come to rest before the first fused frame
ARM_JOINTS = list(UR5E.arm_joints)
HOLD_TOPIC = UR5E.hold_topic
# Safety case H18: a stop counts as confirmed only when fresh joint states show no arm joint moving more than
# STILL_RAD over STILL_WINDOW_MS of simulation time, within CONFIRM_TIMEOUT_MS of the hold.
STILL_RAD, STILL_WINDOW_MS, CONFIRM_TIMEOUT_MS = 0.001, 500, 3000


class ROSOperations:
    def __init__(self, site, stop: Stop | None = None):
        import rclpy
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from rclpy.qos import DurabilityPolicy, QoSProfile

        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("robolang_ros2_guard", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.clock_values = []
        self.node.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.joints = {}
        self.joint_stamp_ms = None
        self.node.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self.node, spin_thread=False)
        self.frames = None
        self.description = None
        description_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, "/robot_description", self._on_description, description_qos)
        self.planner = None
        self.arm = None
        self.gripper = None
        self.model = None
        self.site = site
        self.profile: RobotProfile = site.profile
        self.velocity_scale: float = 1.0
        self.servo_fault: str | None = None
        self.stop = stop
        self.held = threading.Event()
        from trajectory_msgs.msg import JointTrajectory
        self._hold_message = JointTrajectory(joint_names=list(self.profile.arm_joints))
        if stop is not None:
            self._start_watchdog()

    def set_velocity_scale(self, scale: float) -> None:
        self.velocity_scale = max(0.01, min(1.0, float(scale)))

    def check_servos(self) -> str | None:
        return self.servo_fault

    def _start_watchdog(self) -> None:
        """A second node on its own thread: while the main thread waits inside MoveIt, it still sees the stop."""
        from rclpy.executors import SingleThreadedExecutor
        from rosgraph_msgs.msg import Clock
        from trajectory_msgs.msg import JointTrajectory

        node = self.rclpy.create_node("robolang_ros2_stop", parameter_overrides=[
            self.rclpy.parameter.Parameter("use_sim_time", value=True)])
        self._hold_publisher = node.create_publisher(JointTrajectory, self.profile.hold_topic, 10)
        clock = {"ms": 0}

        def on_clock(msg):
            clock["ms"] = max(clock["ms"], msg.clock.sec * 1000 + msg.clock.nanosec // 1_000_000)

        node.create_subscription(Clock, "/clock", on_clock, 10)
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        def watch():
            last = 0.0
            while self.rclpy.ok():
                executor.spin_once(timeout_sec=0.05)
                # Once stopped, keep holding: a trajectory sent after the first hold (planning was already under
                # way) is overridden within half a second.
                if self.stop.due(clock["ms"]) is not None and time.monotonic() - last >= 0.5:
                    self.hold()
                    last = time.monotonic()

        threading.Thread(target=watch, name="robolang-stop-watchdog", daemon=True).start()

    def hold(self) -> None:
        """Stop the arm where it is: an empty trajectory makes joint_trajectory_controller hold position.

        The gripper is not commanded. Repeated calls are harmless.
        """
        if getattr(self, "_hold_publisher", None) is None:
            from trajectory_msgs.msg import JointTrajectory
            self._hold_publisher = self.node.create_publisher(JointTrajectory, self.profile.hold_topic, 10)
        self._hold_publisher.publish(self._hold_message)
        self.held.set()

    def confirm_stopped(self) -> dict:
        """Watch fresh /joint_states after a hold until the arm is still (H18). Never commands anything."""
        samples, last_stamp = [], None
        arm_joints = self.profile.arm_joints
        wall_deadline = time.monotonic() + CONFIRM_TIMEOUT_MS / 1000 * 5 + 5  # a slow simulation still gets its time
        while time.monotonic() < wall_deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            stamp = self.joint_stamp_ms
            if stamp is not None and stamp != last_stamp and all(j in self.joints for j in arm_joints):
                samples.append((stamp, [self.joints[j] for j in arm_joints]))
                last_stamp = stamp
            result = arm_still(samples, STILL_WINDOW_MS, STILL_RAD)
            if result is not None or (samples and samples[-1][0] - samples[0][0] >= CONFIRM_TIMEOUT_MS):
                break
        return confirmation(samples, STILL_WINDOW_MS, STILL_RAD)

    def _stopped(self) -> BackendFailure | None:
        reason = self.stop.due(self.clock_values[-1] // 1_000_000) if self.stop and self.clock_values else None
        return BackendFailure(STOP_CODES[reason], STOP_MESSAGES[reason]) if reason else None

    def _on_clock(self, msg):
        value = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        if not self.clock_values or value > self.clock_values[-1]:
            self.clock_values.append(value)

    def _on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))
        self.joint_stamp_ms = (msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec) // 1_000_000

    def _on_image(self, name, msg):
        if self.frames is not None:
            self.frames[name].append(msg)

    def _on_description(self, msg):
        self.description = msg.data

    def _until(self, predicate, seconds: float):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
        return predicate()

    @staticmethod
    def _command(args: list[str], timeout: int = 20) -> str:
        try:
            done = subprocess.run(args, check=True, capture_output=True, text=True, timeout=timeout)
            return done.stdout
        except (subprocess.CalledProcessError, FileNotFoundError, subprocess.TimeoutExpired) as exc:
            raise BackendFailure("S501", f"simulation graph check failed: {args[0]}: {exc}") from exc

    def guard(self, model: str) -> None:
        if self.node.get_parameter("use_sim_time").value is not True:
            raise BackendFailure("S501", "executor is not using simulation time")
        if not self._until(lambda: len(self.clock_values) >= 5, 30):
            raise BackendFailure("S501", "no advancing Gazebo /clock")
        listing = self._command(["gz", "model", "--list"])
        if not re.search(rf"^\s*- {re.escape(model)}\s*$", listing, re.MULTILINE):
            raise BackendFailure("S501", f"declared Gazebo model {model!r} is absent")
        hardware = self._command(["ros2", "control", "list_hardware_components", "-c", "/controller_manager"])
        # Lyrical's ros2controlcli prints an empty plugin name even for active Gazebo systems.
        # Compare the actual component names with the graph's published URDF declarations instead.
        if not self._until(lambda: self.description is not None, 10):
            raise BackendFailure("S501", "no published robot description")
        if not _gazebo_hardware_matches(hardware, self.description, model):
            raise BackendFailure("S501", "controller hardware must match GazeboSimSystem declarations")
        objects = sorted(self.site.object_models.values())
        required_topics = {joint_topic(model, obj, suffix)
                           for obj in objects for suffix in ("attach", "detach", "state")}
        available_topics = set(self._command(["gz", "topic", "-l"]).splitlines())
        if not required_topics <= available_topics:
            raise BackendFailure("S501", "declared Gazebo detachable joint is unavailable")
        for obj in objects:
            try:
                force_detached(model, obj)
            except BackendFailure as exc:
                raise BackendFailure("S501", f"could not initialize detached joint of {obj}: {exc.message}") from exc
        self.model = model
        # MoveItPy can contact controllers while loading. Construct it only after every graph check passes.
        try:
            from control_msgs.action import FollowJointTrajectory
            from moveit.planning import MoveItPy
            from rclpy.action import ActionClient
            parameters = moveit_parameters(self.description, self.site.start_tolerance, self.profile,
                                           self.velocity_scale)
            self.planner = MoveItPy(node_name="robolang_moveit", config_dict=parameters)
            self.arm = self.planner.get_planning_component(self.profile.planning_group)
            self._add_obstacles()
            arm_server = ActionClient(self.node, FollowJointTrajectory,
                                      f"/{self.profile.arm_controller}/follow_joint_trajectory")
            if not self._until(arm_server.server_is_ready, 20):
                raise BackendFailure("S503", "arm trajectory controller unavailable")
            # MoveIt's own action client is created separately and does not wait for DDS discovery.
            # Give that client time to discover the already-active controller before first execution.
            time.sleep(2)
        except BackendFailure:
            raise
        except Exception as exc:
            raise BackendFailure("S502", f"MoveIt did not start: {exc}") from exc

    def _add_obstacles(self) -> None:
        """Site obstacles (the table and the objects on it) as MoveIt collision boxes."""
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive

        with self.planner.get_planning_scene_monitor().read_write() as scene:
            for index, box in enumerate(self.site.obstacles):
                item = CollisionObject()
                item.header.frame_id = box["frame"]
                item.id = f"site_obstacle_{index}"
                shape = SolidPrimitive()
                shape.type = SolidPrimitive.BOX
                shape.dimensions = [float(hi - lo) for lo, hi in zip(box["min"], box["max"])]
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = (
                    float(lo + hi) / 2 for lo, hi in zip(box["min"], box["max"]))
                pose.orientation.w = 1.0
                item.primitives = [shape]
                item.primitive_poses = [pose]
                item.operation = CollisionObject.ADD
                scene.apply_collision_object(item)
            scene.current_state.update()

    def now_ms(self) -> int:
        before = self.clock_values[-1]
        self._until(lambda: self.clock_values[-1] > before, 1)
        return self.clock_values[-1] // 1_000_000

    def move(self, pose: dict) -> None:
        from geometry_msgs.msg import PoseStamped

        target = PoseStamped()
        target.header.frame_id = pose["frame"]
        target.header.stamp = self.node.get_clock().now().to_msg()
        target.pose.position.x, target.pose.position.y, target.pose.position.z = map(float, pose["position"])
        (target.pose.orientation.x, target.pose.orientation.y,
         target.pose.orientation.z, target.pose.orientation.w) = map(float, pose["orientation"])
        # OMPL can return a path that MoveIt's finer validation rejects, and execution aborts when the arm has not
        # settled at the planned start. Both are transient: plan again from the current state, a bounded number
        # of times.
        failure = None
        for _ in range(PLAN_ATTEMPTS):
            stopped = self._stopped()
            if stopped is not None:
                raise stopped
            try:
                self.arm.set_start_state_to_current_state()
                if not self.arm.set_goal_state(pose_stamped_msg=target, pose_link=self.profile.tool_link):
                    raise BackendFailure("S502", "MoveIt rejected the pose goal")
                plan = self.arm.plan()
                if not plan:
                    failure = BackendFailure("S502", "MoveIt found no motion plan")
                    continue
                stopped = self._stopped()
                if stopped is not None:  # the stop came while planning: never send the plan
                    raise stopped
                status = self.planner.execute(plan.trajectory, controllers=[self.profile.arm_controller])
                if status.status == "SUCCEEDED":
                    return
                stopped = self._stopped()
                if stopped is not None:  # a stopped motion is never planned again
                    raise stopped
                code = "S504" if status.status == "TIMED_OUT" else "S503"
                failure = BackendFailure(code, f"MoveIt execution ended {status.status}")
                self._until(lambda: False, 0.5)  # let the joint states settle before planning again
            except BackendFailure:
                raise
            except Exception as exc:
                raise BackendFailure("S503", f"MoveIt motion failed: {exc}") from exc
        raise failure

    def grip(self, closed: bool) -> None:
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        from rclpy.duration import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint

        if self.gripper is None:
            self.gripper = ActionClient(self.node, FollowJointTrajectory,
                                        f"/{self.profile.gripper_controller}/follow_joint_trajectory")
        if not self._until(self.gripper.server_is_ready, 20):
            raise BackendFailure("S505", "gripper controller unavailable")
        target = self.profile.gripper_closed if closed else self.profile.gripper_open
        joint = self.profile.gripper_joint
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [joint]
        goal.trajectory.points = [JointTrajectoryPoint(positions=[target],
                                                       time_from_start=Duration(seconds=3).to_msg())]
        future = self.gripper.send_goal_async(goal)
        if not self._until(future.done, 10):
            raise BackendFailure("S504", "gripper goal timed out before acceptance")
        handle = future.result()
        if handle is None or not handle.accepted:
            raise BackendFailure("S505", "gripper goal rejected")
        result = handle.get_result_async()
        if not self._until(result.done, 20):
            handle.cancel_goal_async()
            raise BackendFailure("S504", "gripper trajectory timed out")
        if result.result().result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise BackendFailure("S505", "gripper trajectory failed")
        tol = self.profile.gripper_tolerance
        if not self._until(lambda: joint in self.joints and abs(self.joints[joint] - target) < tol, 3):
            raise BackendFailure("S505", "gripper joint state did not reach target")

    def attach(self, model: str) -> None:
        self._joint(model, "attach")

    def detach(self, model: str) -> None:
        self._joint(model, "detach")

    def _joint(self, obj: str, action: str) -> None:
        if obj not in self.site.object_models.values() or self.model is None:
            raise BackendFailure("S506", f"no declared detachable joint for {obj!r}")
        gazebo_joint_command(self.model, obj, action)

    def wait_ms(self, duration: int) -> None:
        target = self.now_ms() + duration
        if not self._until(lambda: self.now_ms() >= target, max(10, duration / 1000 * 3)):
            raise BackendFailure("S504", "simulation clock stopped during wait")

    def observe(self, marker_ids: list[int], ready: bool = False) -> observe.Snapshot:
        """Fuse FRAMES frames per camera, the latest tool0 transform and the gripper joint state."""
        from functools import partial

        from rclpy.qos import qos_profile_sensor_data
        from rclpy.time import Time
        from sensor_msgs.msg import Image

        cameras = self.site.cameras
        self.frames = {camera["name"]: [] for camera in cameras}
        start = self.now_ms()
        subscriptions = [self.node.create_subscription(Image, camera["topic"], partial(self._on_image, camera["name"]),
                                                       qos_profile_sensor_data) for camera in cameras]

        def settled(name):
            return [m for m in self.frames[name] if _stamp_ms(m) >= start + SETTLE_MS][:FRAMES]

        try:
            # A covered or broken camera may deliver nothing; its markers then stay unseen.
            self._until(lambda: all(len(settled(c["name"])) >= FRAMES for c in cameras), 60)
            frames = {c["name"]: settled(c["name"]) for c in cameras}
        finally:
            for subscription in subscriptions:
                self.node.destroy_subscription(subscription)
            self.frames = None
        markers = {}
        for camera in cameras:  # site order breaks confidence ties
            found = {i: ([], []) for i in marker_ids}
            for message in frames[camera["name"]]:
                for marker, point in detect_markers(message, camera).items():
                    if marker in found:
                        found[marker][0].append(observe.camera_to_base(point, camera))
                        found[marker][1].append(_stamp_ms(message))
            for marker, (positions, stamps) in found.items():
                reading = observe.fuse(positions, stamps, FRAMES, camera["name"], "aruco_fiducial")
                if reading is not None and (marker not in markers or reading.confidence > markers[marker].confidence):
                    markers[marker] = reading
        tool = None
        try:
            t = self.tf.lookup_transform("base_link", self.profile.tool_link, Time())
            tool = observe.Reading("tf", f"tf_{self.profile.tool_link}_from_joint_states",
                                   (t.transform.translation.x, t.transform.translation.y, t.transform.translation.z),
                                   (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
                                    t.transform.rotation.w), 1.0, _stamp_ms(t))
        except Exception:  # no transform yet: robot_at and holding stay unknown
            pass
        joint = self.profile.gripper_joint
        gripper = None
        if joint in self.joints and self.joint_stamp_ms is not None:
            gripper = observe.Reading("joint_states", "gripper_joint_state", (self.joints[joint],), None, 1.0,
                                      self.joint_stamp_ms)
        return observe.Snapshot(self.now_ms(), markers, tool, gripper, self._ready() if ready else None)

    def _ready(self) -> observe.Reading | None:
        """robot_ready (0031 R1) from the controller manager, stamped with the latest joint states; None if unknown."""
        try:
            hardware = subprocess.run(["ros2", "control", "list_hardware_components", "-c", "/controller_manager"],
                                      check=True, capture_output=True, text=True, timeout=20).stdout
            controllers = subprocess.run(["ros2", "control", "list_controllers", "-c", "/controller_manager"],
                                         check=True, capture_output=True, text=True, timeout=20).stdout
        except (subprocess.CalledProcessError, FileNotFoundError, subprocess.TimeoutExpired):
            return None
        self._until(lambda: False, 0.2)  # take the freshest joint state
        if self.joint_stamp_ms is None:
            return None
        value = robot_ready_from(hardware, controllers, self.description, self.model, self.profile.ready_controllers)
        if value is None:
            return None
        return observe.Reading("controller_manager", "ros2_control_state", (1.0 if value else 0.0,), None, 1.0,
                               self.joint_stamp_ms)

    def versions(self) -> dict[str, str]:
        packages = {"ros": "lyrical"}
        for package in self.profile.version_packages:
            try:
                result = subprocess.run(["dpkg-query", "-W", "-f=${Version}", package], capture_output=True,
                                        text=True, check=True, timeout=3)
                packages[package] = result.stdout.strip()
            except (subprocess.CalledProcessError, FileNotFoundError, subprocess.TimeoutExpired):
                packages[package] = "unknown"
        return packages


def detect_markers(message, camera: dict) -> dict[int, tuple[float, float, float]]:
    """ArUco 4x4_50 marker centres in the camera's optical frame, from one RGB frame."""
    import cv2
    import numpy as np

    if message.width != camera["width"] or message.height != camera["height"] or message.encoding != "rgb8":
        return {}
    image = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(message.height, message.width, 3)
    gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
    parameters = cv2.aruco.DetectorParameters()
    # Subpixel corners: the marker is about 40 px wide, so a one-pixel corner bias is a 5% depth error.
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), parameters)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return {}
    focal, cx, cy = observe.intrinsics(camera)
    matrix = np.array([[focal, 0, cx], [0, focal, cy], [0, 0, 1]], dtype=np.float64)
    half = camera["marker_length"] / 2
    square = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=np.float64)
    result = {}
    for marker, corner in zip(ids.flatten(), corners):
        ok, _, tvec = cv2.solvePnP(square, corner.reshape(4, 2).astype(np.float64), matrix, None,
                                   flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if ok and int(marker) not in result:
            result[int(marker)] = tuple(float(v) for v in tvec.flatten())
    return result


READY_CONTROLLERS = UR5E.ready_controllers


def servo_fault_from_status(servo_statuses: dict[str, int]) -> str | None:
    """Decision 0047 B10: report the first non-zero Dynamixel hardware error status across servos."""
    faults = []
    for joint, status_byte in sorted(servo_statuses.items()):
        names = decode_dynamixel_errors(status_byte)
        if names:
            faults.append(f"{joint}: {'+'.join(names)}")
    return "; ".join(faults) if faults else None


def robot_ready_from(hardware: str, controllers: str, description: str | None, model: str | None,
                     ready_controllers: tuple[str, ...] = READY_CONTROLLERS) -> bool | None:
    """0031 R1 from `ros2 control` output: every declared hardware component and the arm, gripper and state
    controllers active (True); one of them listed but not active (False); missing or unparsable output (None)."""
    if not description or not model:
        return None
    try:
        declared = {c.attrib["name"] for c in ET.fromstring(description).findall("ros2_control")}
    except (ET.ParseError, KeyError):
        return None
    blocks = re.findall(r"Hardware Component \d+\n(.*?)(?=Hardware Component \d+\n|\Z)", hardware, re.DOTALL)
    states = {}
    for block in blocks:
        name = re.search(r"^\s*name:\s*(\S+)", block, re.MULTILINE)
        if name:
            states[name.group(1)] = "label=active" in block
    listed = {}
    for line in controllers.splitlines():
        fields = line.split()
        if fields and fields[0] in ready_controllers:
            listed[fields[0]] = fields[-1] == "active"
    if not declared or set(states) != declared or set(listed) != set(ready_controllers):
        # A component or controller that is not listed at all: inactive if the output parsed, else unknown.
        return False if states or listed else None
    return all(states.values()) and all(listed.values())


def _stamp_ms(message) -> int:
    return (message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec) // 1_000_000


def joint_topic(model: str, obj: str, suffix: str) -> str:
    """Topics of the detachable joint between the robot model and one object model."""
    return f"/model/{model}/detachable_joint/{obj}/{suffix}"


SUBSCRIBE_TIMEOUT_S = 10


def _topic_info(topic: str) -> str:
    try:
        return subprocess.run(["gz", "topic", "-i", "-t", topic], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ""


def _subscriber_count(topic: str) -> int | None:
    """Subscribers Gazebo lists for a topic (`gz topic -i`), or None if the output is not recognised.

    Jetty prints a `Subscribers` section only when there is one, so a `Publishers` section alone means zero.
    """
    info = _topic_info(topic)
    lines = info.splitlines()
    start = next((i for i, line in enumerate(lines) if line.strip().startswith("Subscribers")), None)
    if start is None:
        return 0 if any(line.strip().startswith("Publishers") for line in lines) else None
    count = 0
    for line in lines[start + 1:]:
        if line.strip().endswith(":") or not line.strip():
            break
        count += "://" in line
    return count


def gazebo_joint_command(model: str, obj: str, action: str) -> None:
    """Publish until Gazebo confirms a state transition; transport discovery can lose one-shot sends."""
    if action not in ("attach", "detach"):
        raise ValueError(action)
    topic = joint_topic(model, obj, action)
    state_topic = joint_topic(model, obj, "state")
    expected = "attached" if action == "attach" else "detached"
    # The joint publishes its state once per change. A request is confirmed only if our subscriber is already
    # connected when Gazebo answers: wait until Gazebo lists it, so a first answer cannot be lost and leave every
    # retry asking for a state the joint is already in.
    before = _subscriber_count(state_topic)
    try:
        subscriber = subprocess.Popen(["gz", "topic", "-e", "-t", state_topic, "-n", "1"],
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    except OSError as exc:
        raise BackendFailure("S506", f"Gazebo state subscription failed: {exc}") from exc
    try:
        deadline = time.monotonic() + SUBSCRIBE_TIMEOUT_S
        while before is not None and time.monotonic() < deadline:
            count = _subscriber_count(state_topic)
            if count is None or count > before:
                break
            time.sleep(0.1)
        else:
            if before is not None:
                raise BackendFailure("S506", f"Gazebo did not list a subscriber to {state_topic}")
        if before is None:  # without a subscriber list, the earlier fixed wait
            print(f"gz topic -i lists no subscribers for {state_topic}; waiting 0.5 s instead. It printed: "
                  f"{_topic_info(state_topic)[:300]!r}", file=sys.stderr)
        time.sleep(0.5 if before is None else 0.1)
        for _ in range(5):
            subprocess.run(["gz", "topic", "-t", topic, "-m", "gz.msgs.Empty", "-p", ""],
                           check=True, capture_output=True, text=True, timeout=10)
            try:
                output, errors = subscriber.communicate(timeout=2)
            except subprocess.TimeoutExpired:
                continue
            if f'data: "{expected}"' in output:
                return
            raise BackendFailure("S506", f"Gazebo {action} reported an unexpected state: {output or errors}")
        raise BackendFailure("S506", f"Gazebo {action} did not confirm {expected} after five requests")
    except (subprocess.CalledProcessError, FileNotFoundError, subprocess.TimeoutExpired) as exc:
        raise BackendFailure("S506", f"Gazebo {action} command failed: {exc}") from exc
    finally:
        if subscriber.poll() is None:
            subscriber.terminate()
            try:
                subscriber.communicate(timeout=2)
            except subprocess.TimeoutExpired:
                subscriber.kill()
                subscriber.communicate()


def arm_still(samples: list[tuple[int, list[float]]], window_ms: int, tolerance_rad: float):
    """The first window of `window_ms` in which no joint moves more than `tolerance_rad` from its value at the
    window's start: (start offset in ms from the first sample, largest motion in it), or None.

    `samples` are (stamp in ms, joint positions) of distinct joint-state messages, in time order.
    """
    for i, (t0, p0) in enumerate(samples):
        motion = 0.0
        for t, p in samples[i + 1:]:
            motion = max(motion, *(abs(a - b) for a, b in zip(p, p0)))
            if motion > tolerance_rad:
                break
            if t - t0 >= window_ms:
                return t0 - samples[0][0], motion
    return None


def confirmation(samples, window_ms: int, tolerance_rad: float) -> dict:
    """The record's `stop.confirmation`."""
    still = arm_still(samples, window_ms, tolerance_rad)
    return {"confirmed": still is not None, "after_ms": None if still is None else still[0],
            "max_motion_rad": None if still is None else round(still[1], 6), "samples": len(samples),
            "window_ms": window_ms, "tolerance_rad": tolerance_rad}


def force_detached(model: str, obj: str, rounds: int = 3) -> None:
    """Leave the joint detached, confirmed, whatever state it starts in.

    The plugin may start attached or detached, and a one-shot publication can be lost. A detach of a joint that is
    already detached changes nothing, so Gazebo sends no state to confirm it. Each round therefore sends a few
    unconfirmed detaches, then an attach and a detach that must each be confirmed by a state change: from either
    starting state that ends detached, and a lost publication only costs a round.
    """
    detach = joint_topic(model, obj, "detach")
    failure = None
    for _ in range(rounds):
        for _ in range(3):
            subprocess.run(["gz", "topic", "-t", detach, "-m", "gz.msgs.Empty", "-p", ""],
                           capture_output=True, text=True, timeout=10)
            time.sleep(0.2)
        try:
            gazebo_joint_command(model, obj, "attach")
            gazebo_joint_command(model, obj, "detach")
            return
        except BackendFailure as exc:
            failure = exc
    raise failure


def moveit_parameters(description: str, start_tolerance: float = 0.01,
                      profile: RobotProfile = UR5E, velocity_scale: float = 1.0) -> dict:
    """Build MoveItPy parameters for `profile` using the live URDF."""
    from pathlib import Path
    from moveit_configs_utils import MoveItConfigsBuilder

    builder = MoveItConfigsBuilder(robot_name=profile.moveit_robot_name, package_name=profile.moveit_config_package)
    if profile.name == "ur5e":
        builder = builder.robot_description_semantic(Path(profile.srdf_path), {"name": profile.moveit_robot_name})
    else:
        builder = builder.robot_description_semantic(Path(profile.srdf_path))
    parameters = builder.to_moveit_configs().to_dict()
    parameters["robot_description"] = description
    if profile.name == "ur5e":
        semantic = ET.fromstring(parameters["robot_description_semantic"])
        links = sorted(link.attrib["name"] for link in ET.fromstring(description).findall("link")
                       if link.attrib["name"].startswith("robotiq_85_"))
        for index, first in enumerate(links):
            for second in links[index + 1:]:
                ET.SubElement(semantic, "disable_collisions", link1=first, link2=second, reason="Adjacent")
        parameters["robot_description_semantic"] = ET.tostring(semantic, encoding="unicode")
    parameters["planning_pipelines"] = {"pipeline_names": ["ompl"]}
    parameters["plan_request_params"] = {
        "planning_attempts": 4,
        "planning_pipeline": "ompl",
        "planning_time": 15.0,
        "max_velocity_scaling_factor": max(0.01, min(1.0, float(velocity_scale))),
    }
    parameters.setdefault("ompl", {}).setdefault(profile.planning_group, {})["longest_valid_segment_fraction"] = 0.005
    parameters.setdefault("trajectory_execution", {})["allowed_start_tolerance"] = start_tolerance
    parameters["use_sim_time"] = True
    return parameters


def _gazebo_hardware_matches(hardware: str, description: str, model: str) -> bool:
    """Require each active controller component to match a Gazebo system in the live URDF."""
    try:
        root = ET.fromstring(description)
        controls = root.findall("ros2_control")
        declared = {control.attrib["name"]: control.findtext("hardware/plugin") for control in controls}
    except (ET.ParseError, KeyError):
        return False
    blocks = re.findall(r"Hardware Component \d+\n(.*?)(?=Hardware Component \d+\n|\Z)",
                        hardware, re.DOTALL)
    names = [re.search(r"^\s*name:\s*(\S+)", block, re.MULTILINE) for block in blocks]
    observed = [match.group(1) for match in names if match]
    return (root.attrib.get("name") == model and len(controls) == len(declared) and
            len(observed) == len(blocks) and len(observed) == len(declared) and
            set(observed) == set(declared) and
            all("label=active" in block for block in blocks) and
            all(plugin == "gz_ros2_control/GazeboSimSystem" for plugin in declared.values()))
