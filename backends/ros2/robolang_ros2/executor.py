"""Validated IR to ROS operations; preconditions and the goal are decided from sensor observations."""
from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Protocol

from robolang import ir
from robolang.sim.messages import has_message

from . import observe


class BackendFailure(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


# Decision 0038 P7 and P8: RoboLang's own stop. The executor sends no further motion, the arm holds where it is
# (a controlled stop, power kept) and the gripper is never commanded again, so a held object is not dropped.
STOP_CODES = {"cancelled": "S511", "expired": "S512", "revoked": "S513"}
STOP_MESSAGES = {"cancelled": "the run was cancelled", "expired": "the run's deadline passed",
                 "revoked": "the run's authorization was revoked"}
SAFE_STATE = {"position": "hold", "gripper": "unchanged"}


class Stop:
    """When the run must stop: a deadline on the simulation clock, or a request written to a stop file.

    The stop file holds `cancel` or `revoke`. It is read from any thread, so a watchdog can stop a motion that
    is in progress while the executor waits for it.
    """

    def __init__(self, deadline_ms: int | None = None, stop_file: str | None = None, after_ms: int | None = None):
        """`deadline_ms` is absolute simulation time; `after_ms` counts from `start`, which the executor calls."""
        self.deadline_ms = deadline_ms
        self.after_ms = after_ms
        self.stop_file = Path(stop_file) if stop_file else None
        self._requested: str | None = None

    def start(self, now_ms: int) -> None:
        if self.after_ms is not None and self.deadline_ms is None:
            self.deadline_ms = now_ms + self.after_ms

    def request(self, reason: str) -> None:
        if reason not in STOP_CODES:
            raise ValueError(reason)
        self._requested = self._requested or reason

    def due(self, now_ms: int) -> str | None:
        """The reason to stop now, or None. A request wins over the deadline; the first reason sticks."""
        if self._requested is None and self.stop_file is not None:
            try:
                word = self.stop_file.read_text(encoding="utf-8").strip()
            except OSError:
                word = ""
            if word in ("cancel", "revoke"):
                self._requested = "cancelled" if word == "cancel" else "revoked"
        if self._requested is not None:
            return self._requested
        if self.deadline_ms is not None and now_ms >= self.deadline_ms:
            self._requested = "expired"
            return self._requested
        return None


class Operations(Protocol):
    def guard(self, model: str) -> None: ...
    def now_ms(self) -> int: ...
    def move(self, pose: dict) -> None: ...
    def grip(self, closed: bool) -> None: ...
    def attach(self, model: str) -> None: ...
    def detach(self, model: str) -> None: ...
    def wait_ms(self, duration: int) -> None: ...
    def versions(self) -> dict[str, str]: ...
    def observe(self, marker_ids: list[int], ready: bool = False) -> observe.Snapshot: ...
    def hold(self) -> None: ...  # stop the arm where it is (controlled stop); never touches the gripper
    def confirm_stopped(self) -> dict: ...  # watch joint states until the arm is still; `confirmed` says if it was


@dataclass(frozen=True)
class Site:
    model: str
    robot: str
    object_models: dict[str, str]
    poses: dict[str, dict]
    grasps: dict[str, dict]
    markers: dict[str, int] = field(default_factory=dict)  # object ID -> ArUco ID
    regions: dict[str, dict] = field(default_factory=dict)  # location ID -> {"min", "max"} box in base_link
    cameras: tuple[dict, ...] = ()
    obstacles: tuple[dict, ...] = ()  # {"min", "max"} boxes in base_link, added to MoveIt's planning scene
    approach_height: float = 0.0  # grasp and place come straight down from this far above their poses
    start_tolerance: float = 0.01  # rad, MoveIt's allowed start deviation (safety case H07); MoveIt's own default


class _Guarded:
    """Operations that check the stop before and after every command that can move something."""

    def __init__(self, ops: Operations, stop: Stop | None):
        self._ops, self._stop = ops, stop

    def check(self) -> None:
        if self._stop is not None:
            reason = self._stop.due(self._ops.now_ms())
            if reason is not None:
                raise BackendFailure(STOP_CODES[reason], STOP_MESSAGES[reason])

    def _guarded(self, name, *args):
        self.check()
        result = getattr(self._ops, name)(*args)
        self.check()
        return result

    def move(self, pose): return self._guarded("move", pose)
    def grip(self, closed): return self._guarded("grip", closed)
    def attach(self, model): return self._guarded("attach", model)
    def detach(self, model): return self._guarded("detach", model)
    def wait_ms(self, duration): return self._guarded("wait_ms", duration)

    def __getattr__(self, name):
        return getattr(self._ops, name)


def execute(task: ir.Task, bindings: dict[str, str], site: Site, ops: Operations, stop: Stop | None = None) -> dict:
    """Run a validated single-arm task. The goal is verified from sensor readings only, never from ground truth.

    `stop` ends the run early (cancel, deadline, revocation; decision 0038 P7). After any stop or failed step the
    arm is held where it is and nothing else is commanded: the record's `stop` says why and what was done.
    """
    policy = observe.Policy.of(task)
    raw_ops, ops = ops, _Guarded(ops, stop)
    record = {
        "run_record_schema": "robolang.ros2.run",
        "run_record_schema_version": "0.3",
        "mode": "simulation",
        "backend": {"kind": "ros2-gazebo", "versions": ops.versions(),
                    "grasp_model": "detachable_joint_after_gripper_close"},
        "task": ir.to_dict(task),
        "bindings": dict(sorted(bindings.items())),
        "verify": {"min_confidence": str(policy.min_confidence), "max_age_ms": policy.max_age_ms},
        "state": "FAILED",
        "failure": None,
        "preconditions": [{"index": index, "condition": ir.to_dict(condition), "result": "not_evaluated"}
                          for index, condition in enumerate(task.preconditions, 1)],
        "steps": [],
        "goal": [{"index": index, "condition": ir.to_dict(condition), "result": "not_evaluated"}
                 for index, condition in enumerate(task.goal, 1)],
        "observations": [],
        "stop": None,
        "core_outcome": None,
    }
    snap = None
    try:
        # The guard is the first operation that may inspect the graph. No controller is contacted before it.
        ops.guard(site.model)
        if stop is not None:
            stop.start(raw_ops.now_ms())
        if ir.uses_taught(task):  # first of all (RoboLang 2.13, decision 0059 T9)
            raise BackendFailure("S523", "a taught skill's version or its approval (RoboLang 2.13: 'version', "
                                         "'approved') is "
                                     "refused: no backend keeps versions of a skill, and approval is a person's "
                                     "decision that RoboLang reads and never makes (decision 0059 T9, T10)")
        if ir.uses_forecast(task):  # before everything (RoboLang 2.12, decision 0058 P9)
            raise BackendFailure("S522", "a charge forecast (RoboLang 2.12: 'charge_needed', 'runtime_left') is "
                                         "refused: no backend reports one, and a forecast is the controller's "
                                         "estimate, never a guarantee (decision 0058 P9, P10)")
        if ir.uses_interrupt(task):  # before everything (RoboLang 2.11, decision 0057 I10)
            raise BackendFailure("S521", "interrupt when (RoboLang 2.11) is refused: a stop that cuts a running step "
                                         "is the robot controller's, and no backend keeps one (decision 0057 I10)")
        if ir.uses_force(task):  # first of all, before every refusal that reads the bindings (RoboLang 2.10, 0056 F8)
            raise BackendFailure("S520", "max_contact_force and 'with at most' (RoboLang 2.10) are refused: no backend "
                                         "keeps a force, and a force limit is the robot controller's (decision 0056 "
                                         "F8)")
        if ir.reads_people(task):  # before every refusal that reads the bindings (RoboLang 2.9, decision 0055 X7)
            raise BackendFailure("S519", "person_distance and min_person_distance (RoboLang 2.9) are refused: no "
                                         "backend reports people yet, and a separation is the robot controller's "
                                         "(decision 0055 X7)")
        if {p.name for p in task.parameters} != bindings.keys():
            raise BackendFailure("S507", "bindings must name every task parameter exactly once")
        if any(isinstance(step, ir.Together) for _, step in ir.walk(task.steps)):
            raise BackendFailure("S518", "together (RoboLang 2.8) is refused: two robots acting at the same time are "
                                         "simulation only until Core has a start barrier (decision 0054 P9)")
        robot_params = [p.name for p in task.parameters if p.type == "robot"]
        if len(robot_params) != 1 or bindings[robot_params[0]] != site.robot:
            raise BackendFailure("S507", "this site supports exactly its declared robot")
        if any(isinstance(step, ir.Measure) for _, step in ir.walk(task.steps)):
            raise BackendFailure("S509", "measure reads values, and this backend has no value sensors")
        if ir.computes(task):  # RoboLang 2.6 (decision 0052 C8): a `let`, a template or `as` holds computed values
            raise BackendFailure("S509", "a calculation or a message built from values (RoboLang 2.6) is refused: "
                                         "this backend has no value sensors, as for measure")
        if ir.reads_charge(task):
            raise BackendFailure("S509", "the robot's own charge (RoboLang 2.4) is refused: no battery topic is "
                                         "defined in this backend's profile yet, and the robot's own low-battery "
                                         "protection decides (decision 0048 S8, S9)")
        if any(isinstance(step, ir.ReadClock) for _, step in ir.walk(task.steps)):
            raise BackendFailure("S510", "a clock reading (measure r time, measure r date, measure r elapsed) is "
                                         "refused: this backend has no wall clock, and `elapsed` from /clock needs "
                                         "value bindings it does not have (RoboLang 1.9, decision 0042 T9; 2.7, "
                                         "decision 0053 D8)")
        if has_message(task):
            raise BackendFailure("S515", "message_received is refused: this backend has no message service, and no "
                                         "channel or sender is declared for it (RoboLang 2.1, decision 0043 S8)")
        if any(isinstance(step, ir.Choose) for _, step in ir.walk(task.steps)):
            raise BackendFailure("S508", "choose (RoboLang 2.3) is refused: this backend has no world model to choose "
                                         "from and no positions, and a goal names the entity chosen only when the "
                                         "run reaches it (decision 0045 C8)")
        if any(isinstance(step, ir.Do) for _, step in ir.walk(task.steps)) or task.goal_states:
            raise BackendFailure("S508", "declared actions (do) and states (in_state) can be neither run nor observed "
                                         "by this backend")
        for condition in (*task.preconditions, *task.goal):
            kind = observe.unsupported(condition)
            if kind:
                raise BackendFailure("S508", f"{kind} has no observation in this backend")
            _check_observable(condition, bindings, site)
        if task.region_limits:
            raise BackendFailure("S508", "declared region limits (no_go_region, in_region) are not passed to a planner "
                                         "by this backend yet")
        if task.safety:
            raise BackendFailure("S508", "declared speed limits are not enforced by this backend yet")
        for step in task.steps:
            if not isinstance(step, (ir.Move, ir.Grasp, ir.Place, ir.WaitFor)):
                raise BackendFailure("S508", f"{step.KIND} is not supported by this backend yet")
            if ir.handler_of(step) is not None:
                raise BackendFailure("S508", "a failure handler is not supported by this backend yet")
            if isinstance(step, (ir.Move, ir.Grasp, ir.Place)) and bindings[step.robot] != site.robot:
                raise BackendFailure("S507", "step names a robot outside this site")
            if isinstance(step, (ir.Move, ir.Place)):
                _pose(site, bindings[step.target])
            if isinstance(step, (ir.Grasp, ir.Place)):
                _object(site, bindings[step.obj])
            if isinstance(step, ir.Grasp):
                _grasp_pose(site, bindings[step.obj])
        if task.preconditions:
            snap = _observe(task, bindings, site, ops, record, observe.uses_ready(task.preconditions))
            for entry, condition in zip(record["preconditions"], task.preconditions):
                entry["result"] = observe.evaluate(condition, bindings, site, snap, policy)
            results = [entry["result"] for entry in record["preconditions"]]
            if "false" in results:
                raise BackendFailure("S101", "a precondition is false")
            if "unknown" in results:
                raise BackendFailure("S102", "a precondition is unknown from the observations")
        held = None
        for index, step in enumerate(task.steps, 1):
            ops.check()
            start = ops.now_ms()
            entry = {"index": index, "kind": step.KIND, "status": "running", "t_start_ms": start}
            record["steps"].append(entry)
            try:
                if isinstance(step, ir.Move):
                    ops.move(_pose(site, bindings[step.target]))
                elif isinstance(step, ir.Grasp):
                    model = _object(site, bindings[step.obj])
                    grasp = _grasp_pose(site, bindings[step.obj])
                    _approach(ops, site, grasp)
                    ops.move(grasp)
                    # The detachable joint attaches whatever is declared; only attach what the cameras see.
                    seen = observe.object_under_tool(bindings[step.obj], site,
                                                     _observe(task, bindings, site, ops, record), policy)
                    if seen != "true":
                        raise BackendFailure("S506", f"object not observed under the gripper ({seen})")
                    ops.grip(True)
                    ops.attach(model)
                    held = model
                    _approach(ops, site, grasp)
                elif isinstance(step, ir.Place):
                    if held != _object(site, bindings[step.obj]):
                        raise BackendFailure("S506", "place requires a prior successful grasp of this object")
                    model = _object(site, bindings[step.obj])
                    pose = _pose(site, bindings[step.target])
                    ops.move(pose)
                    if site.approach_height:
                        ops.move(_lowered(pose, site.approach_height))
                    ops.grip(False)
                    ops.detach(model)
                    held = None
                    if site.approach_height:
                        ops.move(pose)
                elif isinstance(step, ir.WaitFor):
                    from robolang.sim.values import duration_ms_of
                    ops.wait_ms(int(duration_ms_of(step.duration)))
                else:
                    raise BackendFailure("S508", f"{step.KIND} is not supported by this backend yet")
            except BackendFailure:
                entry["status"] = "failed"
                entry["t_end_ms"] = ops.now_ms()
                raise
            entry["status"] = "succeeded"
            entry["t_end_ms"] = ops.now_ms()
        snap = _observe(task, bindings, site, ops, record, observe.uses_ready(task.goal))
        for entry, condition in zip(record["goal"], task.goal):
            entry["result"] = observe.evaluate(condition, bindings, site, snap, policy)
        results = [entry["result"] for entry in record["goal"]]
        if "false" in results:
            raise BackendFailure("S301", "a goal condition is false from the observations")
        if "unknown" in results:
            raise BackendFailure("S302", "a goal condition is unknown from the observations")
        record["state"] = "SUCCEEDED"
    except BackendFailure as exc:
        record["state"] = "FAILED"
        step = record["steps"][-1]["index"] if record["steps"] and exc.code not in ("S301", "S302") else None
        record["failure"] = {"code": exc.code, "message": exc.message, "step": step}
        if record["steps"] and exc.code not in ("S301", "S302"):
            record["stop"] = _hold(raw_ops, exc.code)
    goal_snap = snap if record["state"] == "SUCCEEDED" or (record["failure"] or {}).get("code") in (
        "S301", "S302") else None
    run_id = hashlib.sha256(json.dumps([record["task"], record["bindings"], record["steps"][:1]],
                                       sort_keys=True).encode()).hexdigest()[:16]
    record["core_outcome"] = observe.core_outcome(task, bindings, site, goal_snap, policy, record["state"],
                                                  (record["failure"] or {}).get("code"), run_id)
    return record


def _hold(ops: Operations, code: str) -> dict:
    """The safe state of 0038 P8 after a stop or a failed step: hold the arm, leave the gripper as it is."""
    reason = next((r for r, c in STOP_CODES.items() if c == code), "step_failed")
    entry = {"reason": reason, "code": code, "kind": "controlled_hold", "safe_state": dict(SAFE_STATE)}
    try:
        ops.hold()
        entry["hold"] = "sent"
    except Exception as exc:  # the record must still be written; the cell's own stops remain the safety function
        entry["hold"] = f"failed: {exc}"
        entry["confirmation"] = {"confirmed": False, "error": "no hold was sent"}
        return entry
    try:  # safety case H18: a hold that was sent is not yet a robot that stopped
        entry["confirmation"] = ops.confirm_stopped()
    except Exception as exc:
        entry["confirmation"] = {"confirmed": False, "error": str(exc)}
    return entry


def _observe(task: ir.Task, bindings: dict[str, str], site: Site, ops: Operations, record: dict,
             ready: bool = False):
    """One sensor snapshot, kept in the record so every verdict can be audited."""
    snap = ops.observe(sorted(set(site.markers.values())), ready)
    entry = {
        "t_ms": snap.t_ms,
        "markers": {str(k): _reading(v) for k, v in sorted(snap.markers.items())},
        "tool": _reading(snap.tool), "gripper": _reading(snap.gripper),
    }
    if ready:
        entry["ready"] = _reading(snap.ready)
    record["observations"].append(entry)
    return snap


def _reading(reading) -> dict | None:
    if reading is None:
        return None
    return {"sensor": reading.sensor, "method": reading.method,
            "position": [round(x, 4) for x in reading.position],
            "orientation": None if reading.orientation is None else [round(x, 4) for x in reading.orientation],
            "confidence": reading.confidence, "stamp_ms": reading.stamp_ms}


def _check_observable(condition, bindings: dict[str, str], site: Site) -> None:
    """Every atom must name a marked object, a location with a region or pose, and the site's robot."""
    if isinstance(condition, (ir.And, ir.Or)):
        for child in condition.conditions:
            _check_observable(child, bindings, site)
    elif isinstance(condition, ir.Not):
        _check_observable(condition.condition, bindings, site)
    elif isinstance(condition, (ir.ObjectAt, ir.Holding)):
        if bindings[condition.obj] not in site.markers:
            raise BackendFailure("S507", f"no marker for object {bindings[condition.obj]!r}")
        if isinstance(condition, ir.ObjectAt) and bindings[condition.location] not in site.regions:
            raise BackendFailure("S507", f"no region for location {bindings[condition.location]!r}")
        if isinstance(condition, ir.Holding) and bindings[condition.robot] != site.robot:
            raise BackendFailure("S507", "condition names a robot outside this site")
    elif isinstance(condition, ir.RobotReady):
        if bindings[condition.robot] != site.robot:
            raise BackendFailure("S507", "condition names a robot outside this site")
    elif isinstance(condition, ir.RobotAt):
        if bindings[condition.robot] != site.robot:
            raise BackendFailure("S507", "condition names a robot outside this site")
        _pose(site, bindings[condition.location])


def _lowered(pose: dict, height: float) -> dict:
    x, y, z = pose["position"]
    return {**pose, "position": [x, y, z - height]}


def _approach(ops: Operations, site: Site, pose: dict) -> None:
    if site.approach_height:
        ops.move(_lowered(pose, -site.approach_height))


def _pose(site: Site, location: str) -> dict:
    try:
        return site.poses[location]
    except KeyError:
        raise BackendFailure("S507", f"no pose for location {location!r}") from None


def _object(site: Site, obj: str) -> str:
    try:
        return site.object_models[obj]
    except KeyError:
        raise BackendFailure("S507", f"no Gazebo model for object {obj!r}") from None


def _grasp_pose(site: Site, obj: str) -> dict:
    try:
        return site.grasps[obj]
    except KeyError:
        raise BackendFailure("S507", f"no grasp pose for object {obj!r}") from None
