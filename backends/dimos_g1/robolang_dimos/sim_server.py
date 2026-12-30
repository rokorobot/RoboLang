"""Headless CPU launcher for dimOS's Unitree G1 MuJoCo blueprint (no `dimos-orchestration`).

Runs as a separate process so the RoboLang executor communicates exclusively over the LCM wire seam
(`/cmd_vel`, `/color_image`, `/camera_info`, `/g1/imu`, `/g1/joints`; `/odom` is published by MuJoCo only
for the test-only oracle). Enforces `guard.require_simulation` before starting any module.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import time

from .guard import REQUIRED_CONNECTION, REQUIRED_SIMULATION, require_simulation


def run_server(
    *,
    scene_xml: Path,
    ready_file: Path,
    stop_file: Path,
    lcm_url: str,
    domain_id: str,
    camera_fps: int = 2,
) -> None:
    os.environ["MUJOCO_GL"] = "egl"
    os.environ["PYTEST_VERSION"] = "1"
    os.environ["LCM_DEFAULT_URL"] = lcm_url

    # Enforce S501 guard before importing or starting dimOS modules.
    require_simulation(
        simulation=REQUIRED_SIMULATION,
        connection_class=REQUIRED_CONNECTION,
        headless=True,
        orchestrator_active=False,
        domain_id=domain_id,
    )

    from dimos.core.coordination.blueprints import autoconnect
    from dimos.core.global_config import global_config
    from dimos.core.transport import JpegLcmTransport, LCMTransport
    from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
    from dimos.msgs.sensor_msgs.Image import Image

    # Must set simulation="mujoco" before importing unitree_g1_groot_wbc so `_g1_sim_spec` is defined.
    global_config.update(simulation="mujoco", viewer="none", domain_id=domain_id, transport="lcm")

    from dimos.robot.unitree.g1.blueprints.primitive.unitree_g1_groot_wbc import (
        _G1_NUM_MOTORS,
        _G1GrootCoordinator,
        _coordinator,
        _g1_declaration,
        _g1_sim_spec,
    )
    from dimos.simulation.engines.mujoco_g1_connection import MujocoG1Connection
    from dimos.simulation.engines.mujoco_sim_module import MujocoSimModule

    sim_bp = MujocoSimModule.blueprint(
        address=scene_xml,
        headless=True,
        dof=_G1_NUM_MOTORS,
        camera_name="head_color",
        width=640,
        height=480,
        fps=camera_fps,
        enable_color=True,
        enable_depth=False,
        enable_pointcloud=False,
        enable_mujoco_lidar=False,
        shadows="off",
        keep_realtime="on",
        robot_sim_spec=_g1_sim_spec,
    )
    conn_bp = MujocoG1Connection.blueprint(kp=_g1_declaration.kp, kd=_g1_declaration.kd)
    bp = (
        autoconnect(sim_bp, conn_bp, _coordinator)
        .remappings(
            [
                (MujocoG1Connection, "position_command", "g1_position_command"),
                (MujocoSimModule, "imu", "sim_imu"),
                (_G1GrootCoordinator, "twist_command", "cmd_vel"),
                (_G1GrootCoordinator, "g1_joint_state", "joint_state"),
                (_G1GrootCoordinator, "g1_imu", "imu"),
            ]
        )
        .transports(
            {
                ("color_image", Image): JpegLcmTransport("/color_image", Image),
                ("camera_info", CameraInfo): LCMTransport("/camera_info", CameraInfo),
            }
        )
        .global_config(robot_model="unitree_g1", n_workers=3)
    )

    coord = bp.build()
    from dimos.msgs.sensor_msgs.Imu import Imu
    from .observe import quat_tilt_deg

    last_tilt = [999.0]
    t_imu = LCMTransport("/g1/imu", Imu)
    t_imu.subscribe(
        lambda m: last_tilt.__setitem__(
            0, quat_tilt_deg(m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z)
        )
    )
    try:
        # Reset upright once G1GrootWBCTask is armed; retry if the policy's 6-step startup history dropped it.
        time.sleep(0.5)
        sim_ref = coord.get_instance(MujocoSimModule)
        for _attempt in range(4):
            if sim_ref is not None:
                sim_ref.reset()
            time.sleep(1.8)
            if last_tilt[0] < 10.0:
                break
        ready_file.write_text("ready\n")
        while not stop_file.exists():
            time.sleep(0.05)
    finally:
        t_imu.stop()
        coord.stop()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Headless dimOS Unitree G1 MuJoCo server (simulation only).")
    parser.add_argument("--scene-xml", type=Path, required=True)
    parser.add_argument("--ready-file", type=Path, required=True)
    parser.add_argument("--stop-file", type=Path, required=True)
    parser.add_argument("--lcm-url", required=True)
    parser.add_argument("--domain-id", required=True)
    parser.add_argument("--camera-fps", type=int, default=2)
    args = parser.parse_args(argv)
    run_server(
        scene_xml=args.scene_xml,
        ready_file=args.ready_file,
        stop_file=args.stop_file,
        lcm_url=args.lcm_url,
        domain_id=args.domain_id,
        camera_fps=args.camera_fps,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
