"""RoboLang executor for the dimOS Unitree G1 backend (decision 0061 Y1–Y8).

Executes validated walking/wait Task IR over a narrow transport interface (`RobotBus`):
- `move r to L`: IMU yaw heading hold + closed-loop head-camera servo on station marker `L` (never reads `/odom`);
- `wait for D`: holds zero velocity while checking for balance loss (`S516`);
- stop (Y7): commands zero velocity (`vx=vy=wz=0`) and leaves the balance controller running;
- goal verdict (Y5): decided solely from fresh post-stop head-camera frames, `/g1/imu`, and `/g1/joints`.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from typing import Any, Mapping, Protocol

import numpy as np

from . import (
    BACKEND_KIND,
    BACKEND_VERSION,
    DIMOS_PINNED_COMMIT,
    S302_GOAL_UNVERIFIED,
    S504_TIMEOUT,
    S516_ROBOT_FELL,
    S517_LOCALIZATION_LOST,
)
from .guard import GuardError, REQUIRED_CONNECTION, REQUIRED_SIMULATION, require_simulation
from .observe import (
    DEFAULT_FALL_TILT_DEG,
    DEFAULT_MAX_FRAME_AGE_S,
    DEFAULT_MAX_SENSOR_AGE_S,
    MarkerDetection,
    ReadyVerdict,
    StationSpec,
    StationVerdict,
    detect_aruco_marker,
    evaluate_robot_at,
    evaluate_robot_ready,
    quat_tilt_deg,
    quat_yaw_rad,
)
from .refusal import RefusalError, check_task
from .scenes import SceneDefinition, get_scene, materialize_scene


@dataclass(frozen=True)
class SensorSnapshot:
    """Latest onboard sensor state (strictly excludes simulator ground-truth `/odom`)."""

    now_s: float
    imu_age_s: float
    joints_age_s: float
    tilt_deg: float
    yaw_rad: float
    camera_matrix: np.ndarray | None
    frames: tuple[tuple[float, np.ndarray], ...]


class RobotBus(Protocol):
    """Minimal seam between the RoboLang executor and dimOS (or an offline test fake)."""

    def send_velocity(self, vx: float, vy: float, wz: float) -> None: ...

    def clear_frames(self) -> None: ...

    def snapshot(self) -> SensorSnapshot: ...

    def detect_marker(
        self, img: np.ndarray, camera_matrix: np.ndarray, target_id: int, age_s: float
    ) -> MarkerDetection | None: ...

    def oracle_odom(self) -> tuple[float, float, float] | None: ...

    def sleep(self, seconds: float) -> None: ...

    def close(self) -> None: ...


class DimosLcmBus:
    """Live LCM wire adapter to a running `sim_server` subprocess (no `dimos-orchestration`)."""

    def __init__(
        self,
        *,
        lcm_url: str,
        domain_id: str,
        proc: subprocess.Popen[Any],
        stop_file: Path,
        log_file: Any,
    ) -> None:
        self._proc = proc
        self._stop_file = stop_file
        self._log_file = log_file
        self._lock = threading.Lock()
        self._frames: list[tuple[float, np.ndarray]] = []
        self._K: np.ndarray | None = None
        self._imu_t: float = float("-inf")
        self._joints_t: float = float("-inf")
        self._tilt_deg: float = 999.0
        self._yaw_rad: float = 0.0
        self._oracle_odom: tuple[float, float, float] | None = None

        os.environ["LCM_DEFAULT_URL"] = lcm_url
        os.environ["PYTEST_VERSION"] = "1"
        from dimos.core.global_config import global_config
        from dimos.core.transport import JpegLcmTransport, LCMTransport
        from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
        from dimos.msgs.geometry_msgs.Twist import Twist
        from dimos.msgs.geometry_msgs.Vector3 import Vector3
        from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
        from dimos.msgs.sensor_msgs.Image import Image
        from dimos.msgs.sensor_msgs.Imu import Imu
        from dimos.msgs.sensor_msgs.JointState import JointState

        global_config.update(domain_id=domain_id, transport="lcm")
        self._Twist = Twist
        self._Vector3 = Vector3
        self._t_cmd = LCMTransport("/cmd_vel", Twist)
        self._t_img = JpegLcmTransport("/color_image", Image)
        self._t_info = LCMTransport("/camera_info", CameraInfo)
        self._t_imu = LCMTransport("/g1/imu", Imu)
        self._t_joints = LCMTransport("/g1/joints", JointState)
        self._t_odom = LCMTransport("/odom", PoseStamped)

        self._t_img.subscribe(self._on_img)
        self._t_info.subscribe(self._on_info)
        self._t_imu.subscribe(self._on_imu)
        self._t_joints.subscribe(self._on_joints)
        self._t_odom.subscribe(self._on_odom)

    def _on_img(self, msg: Any) -> None:
        with self._lock:
            self._frames.append((time.monotonic(), msg.as_numpy().copy()))
            if len(self._frames) > 12:
                self._frames = self._frames[-12:]

    def _on_info(self, msg: Any) -> None:
        with self._lock:
            self._K = np.array(msg.K, dtype=np.float64).reshape(3, 3)

    def _on_imu(self, msg: Any) -> None:
        q = msg.orientation
        with self._lock:
            self._imu_t = time.monotonic()
            self._tilt_deg = quat_tilt_deg(q.w, q.x, q.y, q.z)
            self._yaw_rad = quat_yaw_rad(q.w, q.x, q.y, q.z)

    def _on_joints(self, _msg: Any) -> None:
        with self._lock:
            self._joints_t = time.monotonic()

    def _on_odom(self, msg: Any) -> None:
        with self._lock:
            self._oracle_odom = (float(msg.position.x), float(msg.position.y), float(msg.position.z))

    def send_velocity(self, vx: float, vy: float, wz: float) -> None:
        self._t_cmd.broadcast(
            None,
            self._Twist(linear=self._Vector3(vx, vy, 0.0), angular=self._Vector3(0.0, 0.0, wz)),
        )

    def clear_frames(self) -> None:
        with self._lock:
            self._frames.clear()

    def snapshot(self) -> SensorSnapshot:
        now = time.monotonic()
        with self._lock:
            return SensorSnapshot(
                now_s=now,
                imu_age_s=now - self._imu_t if math.isfinite(self._imu_t) else float("inf"),
                joints_age_s=now - self._joints_t if math.isfinite(self._joints_t) else float("inf"),
                tilt_deg=self._tilt_deg,
                yaw_rad=self._yaw_rad,
                camera_matrix=None if self._K is None else self._K.copy(),
                frames=tuple(self._frames),
            )

    def detect_marker(
        self, img: np.ndarray, camera_matrix: np.ndarray, target_id: int, age_s: float
    ) -> MarkerDetection | None:
        det, _corners, _ids = detect_aruco_marker(img, camera_matrix, target_id=target_id, age_s=age_s)
        return det

    def oracle_odom(self) -> tuple[float, float, float] | None:
        with self._lock:
            return self._oracle_odom

    def sleep(self, seconds: float) -> None:
        time.sleep(seconds)

    def close(self) -> None:
        try:
            self.send_velocity(0.0, 0.0, 0.0)
        except Exception:
            pass
        self._stop_file.write_text("stop\n")
        try:
            self._proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            self._proc.terminate()
            self._proc.wait(timeout=5)
        for tr in (self._t_cmd, self._t_img, self._t_info, self._t_imu, self._t_joints, self._t_odom):
            tr.stop()
        self._log_file.close()


def launch_dimos_sim(
    scene_name: str,
    *,
    work_dir: Path,
    lcm_url: str,
    domain_id: str,
    startup_timeout_s: float = 35.0,
) -> DimosLcmBus:
    """Materialize the scene, enforce S501 guard, launch `sim_server`, and return a live `DimosLcmBus`."""
    os.environ["LCM_DEFAULT_URL"] = lcm_url
    require_simulation(
        simulation=REQUIRED_SIMULATION,
        connection_class=REQUIRED_CONNECTION,
        headless=True,
        orchestrator_active=False,
        domain_id=domain_id,
    )
    work_dir.mkdir(parents=True, exist_ok=True)
    scene_xml = materialize_scene(scene_name, work_dir / "scene")
    ready_file = work_dir / "ready"
    stop_file = work_dir / "stop"
    for f in (ready_file, stop_file):
        if f.exists():
            f.unlink()

    log_file = open(work_dir / "server.log", "w")
    env = dict(os.environ)
    env["LCM_DEFAULT_URL"] = lcm_url
    env["PYTEST_VERSION"] = "1"
    env["MUJOCO_GL"] = "egl"
    proc = subprocess.Popen(
        [
            sys.executable,
            "-m",
            "robolang_dimos.sim_server",
            "--scene-xml",
            str(scene_xml),
            "--ready-file",
            str(ready_file),
            "--stop-file",
            str(stop_file),
            "--lcm-url",
            lcm_url,
            "--domain-id",
            domain_id,
        ],
        stdout=log_file,
        stderr=subprocess.STDOUT,
        env=env,
    )
    bus = DimosLcmBus(lcm_url=lcm_url, domain_id=domain_id, proc=proc, stop_file=stop_file, log_file=log_file)
    t0 = time.monotonic()
    while not ready_file.exists():
        if proc.poll() is not None:
            bus.close()
            raise RuntimeError(
                f"dimOS sim_server exited early with rc={proc.returncode} (see {work_dir / 'server.log'})"
            )
        if time.monotonic() - t0 > startup_timeout_s:
            bus.close()
            raise TimeoutError(f"dimOS sim_server did not become ready within {startup_timeout_s}s")
        time.sleep(0.1)
    # Wait briefly for CameraInfo and first IMU/joint streams
    while time.monotonic() - t0 < startup_timeout_s + 5.0:
        snap = bus.snapshot()
        if snap.camera_matrix is not None and snap.imu_age_s < 0.5 and snap.joints_age_s < 0.5:
            break
        time.sleep(0.1)
    return bus


def _duration_to_seconds(quantity: dict[str, Any]) -> float:
    value = float(quantity["value"])
    unit = quantity.get("unit") or "s"
    if unit == "ms":
        return value / 1000.0
    if unit == "s":
        return value
    if unit == "min":
        return value * 60.0
    raise ValueError(f"unsupported wait duration unit {unit!r}")


def _hold_zero(bus: RobotBus, seconds: float, *, fall_tilt_deg: float = DEFAULT_FALL_TILT_DEG) -> str | None:
    """Biped safe stop (0061 Y7): hold zero velocity and check for balance loss."""
    steps = max(1, int(round(seconds / 0.05)))
    for _ in range(steps):
        bus.send_velocity(0.0, 0.0, 0.0)
        bus.sleep(0.05)
        snap = bus.snapshot()
        if snap.tilt_deg >= fall_tilt_deg:
            return S516_ROBOT_FELL
    return None


def _observe_station(
    bus: RobotBus,
    station: StationSpec,
    *,
    collect_frames: int = 4,
    collect_timeout_s: float = 3.0,
    save_image: Path | None = None,
) -> tuple[ReadyVerdict, StationVerdict]:
    """Collect fresh post-stop frames and evaluate `robot_ready` + `robot_at` strictly from observations."""
    bus.clear_frames()
    t0 = time.monotonic()
    while time.monotonic() - t0 < collect_timeout_s:
        bus.send_velocity(0.0, 0.0, 0.0)
        snap = bus.snapshot()
        if len(snap.frames) >= collect_frames:
            break
        bus.sleep(0.05)

    snap = bus.snapshot()
    ready = evaluate_robot_ready(
        imu_age_s=snap.imu_age_s,
        joints_age_s=snap.joints_age_s,
        tilt_deg=snap.tilt_deg,
        max_sensor_age_s=DEFAULT_MAX_SENSOR_AGE_S,
    )
    detections: list[MarkerDetection] = []
    if snap.camera_matrix is not None:
        for ft, img in snap.frames:
            age = max(0.0, snap.now_s - ft)
            det = bus.detect_marker(img, snap.camera_matrix, station.marker_id, age)
            if det is not None:
                detections.append(det)
        if save_image is not None and snap.frames:
            import cv2

            last_img = snap.frames[-1][1].copy()
            _, corners, ids = detect_aruco_marker(
                last_img, snap.camera_matrix, target_id=station.marker_id, age_s=0.0
            )
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(last_img, corners, ids)
            save_image.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(save_image), last_img)

    verdict = evaluate_robot_at(
        detections,
        frames_checked=len(snap.frames),
        station=station,
        ready=ready,
        max_frame_age_s=DEFAULT_MAX_FRAME_AGE_S,
    )
    return ready, verdict


def _run_move_step(
    bus: RobotBus,
    station: StationSpec,
    *,
    timeout_s: float = 16.0,
    naive_odom_approach: bool = False,
) -> tuple[str | None, str]:
    """Walk to `station` using IMU heading hold + camera marker servo (or naive `/odom` for fault tests)."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        snap = bus.snapshot()
        if snap.tilt_deg >= DEFAULT_FALL_TILT_DEG:
            bus.send_velocity(0.0, 0.0, 0.0)
            return S516_ROBOT_FELL, f"robot fell during move to {station.name!r} (tilt {snap.tilt_deg:.1f} deg)"

        if naive_odom_approach:
            pose = bus.oracle_odom()
            if pose is None:
                bus.send_velocity(0.0, 0.0, 0.0)
                bus.sleep(0.05)
                continue
            tx, ty = station.oracle_xy
            if pose[0] >= tx - 0.12:
                break
            vy = max(-0.20, min(0.20, -0.6 * (pose[1] - ty)))
            wz = max(-0.35, min(0.35, -1.2 * snap.yaw_rad))
            bus.send_velocity(0.40, vy, wz)
            bus.sleep(0.05)
            continue

        vx = 0.35
        vy = 0.0
        wz = max(-0.35, min(0.35, -1.2 * snap.yaw_rad))
        if snap.frames and snap.camera_matrix is not None:
            ft, latest = snap.frames[-1]
            det = bus.detect_marker(latest, snap.camera_matrix, station.marker_id, max(0.0, snap.now_s - ft))
            if det is not None:
                # x_cam_m > 0 means marker is to the robot's right (-Y in robot frame) -> sidestep right (vy < 0).
                vy = max(-0.20, min(0.20, -0.75 * det.x_cam_m))
                if det.range_m <= 1.56 and abs(det.x_cam_m) <= 0.18:
                    break
                if det.range_m <= 1.56:
                    vx = 0.0  # at target range; finish lateral centering
                elif det.range_m <= 1.85:
                    vx = 0.18
                else:
                    vx = 0.32

        bus.send_velocity(vx, vy, wz)
        bus.sleep(0.05)
    else:
        _hold_zero(bus, 1.0)
        return S504_TIMEOUT, f"move to {station.name!r} exceeded {timeout_s}s budget"

    fall = _hold_zero(bus, 2.0)
    if fall is not None:
        return fall, f"robot fell while stopping at {station.name!r}"
    return None, f"stopped at {station.name!r}"


def _evaluate_goal_atom(
    atom: dict[str, Any],
    *,
    bindings: Mapping[str, str],
    scene: SceneDefinition,
    bus: RobotBus,
    save_image: Path | None = None,
) -> tuple[bool, str | None, dict[str, Any]]:
    kind = atom["kind"]
    if kind == "robot_ready":
        snap = bus.snapshot()
        ready = evaluate_robot_ready(
            imu_age_s=snap.imu_age_s,
            joints_age_s=snap.joints_age_s,
            tilt_deg=snap.tilt_deg,
        )
        return (
            ready.value == "true",
            ready.failure_code,
            {
                "kind": "robot_ready",
                "value": ready.value,
                "tilt_deg": round(ready.tilt_deg, 2),
                "imu_age_s": round(ready.imu_age_s, 3),
                "joints_age_s": round(ready.joints_age_s, 3),
                "reason": ready.reason,
            },
        )
    if kind == "robot_at":
        loc_name = bindings[atom["location"]]
        station = scene.stations[loc_name]
        ready, verdict = _observe_station(bus, station, save_image=save_image)
        return (
            verdict.value == "true",
            verdict.failure_code,
            {
                "kind": "robot_at",
                "location": loc_name,
                "marker_id": station.marker_id,
                "value": verdict.value,
                "frames_checked": verdict.frames_checked,
                "agreeing_detections": verdict.agreeing_detections,
                "median_range_m": verdict.median_range_m,
                "median_lateral_m": verdict.median_lateral_m,
                "imu_tilt_deg": round(ready.tilt_deg, 2),
                "robot_ready": ready.value == "true",
                "reason": verdict.reason,
            },
        )
    return False, S302_GOAL_UNVERIFIED, {"kind": kind, "value": "unknown", "reason": "unsupported goal atom"}


def execute_task(
    source: str,
    *,
    filename: str,
    bindings: Mapping[str, str],
    scene_name: str,
    bus: RobotBus | None = None,
    task_name: str | None = None,
    naive_odom_approach: bool = False,
    save_image: Path | None = None,
    work_dir: Path | None = None,
    lcm_url: str = "udpm://239.255.76.67:7672?ttl=0",
    domain_id: str = "robolang_dimos",
) -> dict[str, Any]:
    """Compile, check refusals, execute against `bus` (or live dimOS), and return a structured run record."""
    scene = get_scene(scene_name)
    record: dict[str, Any] = {
        "backend": {
            "kind": BACKEND_KIND,
            "version": BACKEND_VERSION,
            "dimos_commit": DIMOS_PINNED_COMMIT,
            "orchestrator_bypassed": True,
            "stance_model": "free",
        },
        "source": filename,
        "scene": scene_name,
        "bindings": dict(bindings),
        "steps": [],
        "preconditions": [],
        "goal": [],
    }

    try:
        checked = check_task(
            source,
            filename=filename,
            task_name=task_name,
            bindings=bindings,
            known_locations=set(scene.stations.keys()),
        )
    except RefusalError as exc:
        record["verdict"] = "FAILED"
        record["failure_code"] = exc.code
        record["reason"] = exc.message
        record["motion_started"] = False
        return record

    record["task"] = checked.task["name"]
    record["ir_schema_version"] = checked.ir_schema_version
    record["language_version"] = checked.language_version

    owns_bus = bus is None
    active_bus: RobotBus | None = bus
    try:
        if active_bus is None:
            active_bus = launch_dimos_sim(
                scene_name,
                work_dir=work_dir or Path("/tmp/robolang-dimos-run"),
                lcm_url=lcm_url,
                domain_id=domain_id,
            )

        # Evaluate preconditions before any motion.
        for pre in checked.task.get("preconditions", ()):
            ok, fcode, detail = _evaluate_goal_atom(pre, bindings=checked.bindings, scene=scene, bus=active_bus)
            record["preconditions"].append(detail)
            if not ok:
                record["verdict"] = "FAILED"
                record["failure_code"] = fcode or S302_GOAL_UNVERIFIED
                record["reason"] = f"precondition failed: {detail['reason']}"
                record["motion_started"] = False
                return record

        record["motion_started"] = True
        for step in checked.task.get("steps", ()):
            skind = step["kind"]
            if skind == "move":
                loc_name = checked.bindings[step["target"]]
                station = scene.stations[loc_name]
                fcode, msg = _run_move_step(
                    active_bus,
                    station,
                    naive_odom_approach=naive_odom_approach,
                )
                record["steps"].append({"kind": "move", "target": loc_name, "failure_code": fcode, "note": msg})
                if fcode is not None:
                    record["verdict"] = "FAILED"
                    record["failure_code"] = fcode
                    record["reason"] = msg
                    return record
            elif skind == "wait_for":
                secs = _duration_to_seconds(step["duration"])
                fcode = _hold_zero(active_bus, secs)
                record["steps"].append({"kind": "wait_for", "seconds": secs, "failure_code": fcode})
                if fcode is not None:
                    record["verdict"] = "FAILED"
                    record["failure_code"] = fcode
                    record["reason"] = "robot fell during wait"
                    return record

        # Evaluate goal strictly from post-stop observations (never `/odom`).
        all_ok = True
        first_code: str | None = None
        first_reason = "goal verified from observations"
        for atom in checked.task.get("goal", ()):
            ok, fcode, detail = _evaluate_goal_atom(
                atom,
                bindings=checked.bindings,
                scene=scene,
                bus=active_bus,
                save_image=save_image,
            )
            record["goal"].append(detail)
            if not ok and all_ok:
                all_ok = False
                first_code = fcode or S517_LOCALIZATION_LOST
                first_reason = detail["reason"]

        # Record test-only `/odom` oracle separately for auditing (never read by verdict logic above).
        oracle_pose = active_bus.oracle_odom()
        if oracle_pose is not None:
            goal_locs = [
                checked.bindings[a["location"]]
                for a in checked.task.get("goal", ())
                if a.get("kind") == "robot_at"
            ]
            oracle_entry: dict[str, Any] = {"odom_xyz": [round(v, 3) for v in oracle_pose]}
            if goal_locs:
                target_xy = scene.stations[goal_locs[-1]].oracle_xy
                dist = math.hypot(oracle_pose[0] - target_xy[0], oracle_pose[1] - target_xy[1])
                oracle_entry["dist_to_target_m"] = round(dist, 3)
                oracle_entry["naive_odom_verdict"] = "ARRIVED" if dist <= 0.35 else "NOT_ARRIVED"
            record["oracle"] = oracle_entry

        record["verdict"] = "SUCCEEDED" if all_ok else "FAILED"
        record["failure_code"] = None if all_ok else first_code
        record["reason"] = first_reason
        return record
    except GuardError as exc:
        record["verdict"] = "FAILED"
        record["failure_code"] = exc.code
        record["reason"] = str(exc)
        record["motion_started"] = False
        return record
    finally:
        if active_bus is not None:
            try:
                active_bus.send_velocity(0.0, 0.0, 0.0)
            except Exception:
                pass
            if owns_bus:
                active_bus.close()


__all__ = ["DimosLcmBus", "RobotBus", "SensorSnapshot", "execute_task", "launch_dimos_sim"]
