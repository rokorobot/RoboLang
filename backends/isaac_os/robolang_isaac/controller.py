"""Launch `wbc_g1_ros2`, the Isaac OS whole-body controller, for the stand-in (spec "Architecture" item 5).

    python -m robolang_isaac.controller --exe PATH --config-path YAML --unitree-lib DIR --log FILE --record FILE

The stand-in (`python -m robolang_isaac.sim`) must be running, on `supported`. This starts the controller with the
environment it needs, writes its output to the log file, waits for "the robot is enabled" (the end of Isaac OS's
start-up routine: it moves the held robot to its pose, holds it 60 s, then enables the controller), asks the stand-in
for the `free` stance, writes the record, and then waits. It stops the controller only after the stand-in is gone: the
controller is the robot's balance (V8, hazard H30), so a stop request while the stand-in still answers leaves it
running.

The record has what the log says (the graph compiled with how many diagnostics, when the robot was enabled): readiness
for the run record, not evidence of a task outcome (0051 V7).

The environment: ROS 2 on `rmw_fastrtps_cpp`, and Unitree's CycloneDDS library directory first on `LD_LIBRARY_PATH`
(two CycloneDDS libraries in one process crash it). The ROS 2 network is checked as the guard does, before the process
exists: `ROS_DOMAIN_ID` set and not 0, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Callable

from . import guard

ENABLED = "the robot is enabled"
COMPILED = re.compile(r"RoboLang: the graph compiled \(plan\.ok, (\d+) diagnostics?\)")
COMPILE_FAILED = "Unable to compile the Unitree G1 WBC graph"
RMW = "rmw_fastrtps_cpp"
UNITREE_LIB_ENV = "ROBOLANG_UNITREE_LIB"  # the default of --unitree-lib


class ControllerError(RuntimeError):
    pass


class Controller:
    def __init__(self, argv: list[str], log: str | Path, unitree_lib: str | Path | None = None,
                 env: dict | None = None):
        self.argv, self.log, self.unitree_lib = list(argv), Path(log), unitree_lib
        self.env = dict(os.environ if env is None else env)
        self.proc: subprocess.Popen | None = None
        self.compiled: bool | None = None  # None until the log says
        self.diagnostics: int | None = None
        self.enabled_after_s: float | None = None
        self.stance_free = False
        self._started = 0.0
        self._read = 0

    def environment(self) -> dict:
        env = dict(self.env)
        env["RMW_IMPLEMENTATION"] = RMW
        if self.unitree_lib is not None:
            env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, [str(self.unitree_lib), env.get("LD_LIBRARY_PATH")]))
        return env

    def start(self) -> None:
        guard.check_ros_env(self.env)  # before the process, and so before any ROS 2 node, exists
        env = self.environment()
        self.log.parent.mkdir(parents=True, exist_ok=True)
        with self.log.open("wb") as out:
            self.proc = subprocess.Popen(self.argv, stdout=out, stderr=subprocess.STDOUT, env=env,
                                         start_new_session=True)
        self._started = time.monotonic()

    def _scan_log(self) -> str:
        """The log text that arrived since the last scan; the readiness lines in it are noted."""
        with self.log.open("rb") as f:
            f.seek(self._read)
            new = f.read()
        self._read += len(new)
        text = new.decode("utf-8", "replace")
        if (m := COMPILED.search(text)) is not None:
            self.compiled, self.diagnostics = True, int(m.group(1))
        if COMPILE_FAILED in text:
            self.compiled = False
        return text

    def wait_enabled(self, timeout: float = 180.0, poll: float = 0.05) -> None:
        """Wait for "the robot is enabled" in the log. ControllerError if the process ends first or time runs out."""
        deadline = time.monotonic() + timeout
        while True:
            if ENABLED in self._scan_log():
                self.enabled_after_s = round(time.monotonic() - self._started, 2)
                return
            if self.proc.poll() is not None:
                self._scan_log()
                raise ControllerError(f"the controller exited ({self.proc.returncode}) before the robot was enabled; "
                                      f"see {self.log}")
            if time.monotonic() > deadline:
                raise ControllerError(f"the robot was not enabled within {timeout:.0f} s; see {self.log}")
            time.sleep(poll)

    def start_up(self, set_free: Callable[[], None], timeout: float = 180.0) -> dict:
        """Wait until the robot is enabled, then `set_free()` (the stand-in's `free` stance). Returns the record."""
        self.wait_enabled(timeout)
        set_free()
        self.stance_free = True
        return self.record()

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def stop(self, standin_alive: Callable[[], bool], grace: float = 15.0) -> int | None:
        """Stop the controller (SIGTERM: it ends its graph and exits). Refused while the stand-in still runs."""
        if standin_alive():
            raise ControllerError("the stand-in still runs: the controller is the robot's balance and stays up")
        if not self.alive():
            return self.proc.returncode if self.proc else None
        self.proc.send_signal(signal.SIGTERM)
        try:
            return self.proc.wait(timeout=grace)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            return self.proc.wait()

    def record(self) -> dict:
        self._scan_log()
        return {"executable": self.argv[0], "log": str(self.log), "pid": self.proc.pid if self.proc else None,
                "rmw": RMW, "graph_compiled": self.compiled, "compile_diagnostics": self.diagnostics,
                "enabled": self.enabled_after_s is not None, "enabled_after_s": self.enabled_after_s,
                "stance_free": self.stance_free}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--exe", required=True, help="the wbc_g1_ros2 executable")
    ap.add_argument("--config-path", required=True, help="the application YAML (graph/config/wbc_g1_robolang_sim.yaml)")
    ap.add_argument("--domain-id", type=int, default=1, help="Unitree DDS domain (the stand-in's: 1)")
    ap.add_argument("--unitree-lib", default=os.environ.get(UNITREE_LIB_ENV),
                    help=f"Unitree's CycloneDDS library directory (default: ${UNITREE_LIB_ENV})")
    ap.add_argument("--log", required=True)
    ap.add_argument("--record", required=True, help="where the launcher's record is written (JSON)")
    ap.add_argument("--timeout", type=float, default=180.0, help="seconds to wait for the robot to be enabled")
    ap.add_argument("--grace", type=float, default=60.0, help="seconds to wait for the stand-in to end before leaving "
                                                              "the controller running")
    args = ap.parse_args(argv)
    if not args.unitree_lib:
        print(f"S501: --unitree-lib (or ${UNITREE_LIB_ENV}) is needed: Unitree's CycloneDDS must come first",
              file=sys.stderr)
        return 2
    controller = Controller([args.exe, "--config-path", args.config_path, "--domain-id", str(args.domain_id)],
                            args.log, args.unitree_lib)
    try:
        guard.check_ros_env()
    except guard.GuardError as exc:
        print(exc, file=sys.stderr)
        return 1
    from robolang_g1.guard import check_network
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from robolang_g1 import DOMAIN, INTERFACE

    check_network(DOMAIN, INTERFACE)
    ChannelFactoryInitialize(DOMAIN, INTERFACE)
    from robolang_g1.guard import sim_client

    sim = sim_client()

    def standin_alive() -> bool:
        code, _ = sim.Identity()
        return code == 0

    def set_free() -> None:
        code, _ = sim.SetStance("free")
        if code != 0:
            raise ControllerError(f"the stand-in refused the free stance ({code})")

    stopping = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopping.append(sig))
    controller.start()
    try:
        record = controller.start_up(set_free, args.timeout)
    except ControllerError as exc:
        print(f"S503: {exc}", file=sys.stderr)
        Path(args.record).write_text(json.dumps(controller.record(), indent=2) + "\n", encoding="utf-8")
        return 1
    Path(args.record).write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"ready": True, **record}), flush=True)
    while not stopping and controller.alive():
        time.sleep(0.2)
    # Stop only after the stand-in: wait for it to end, up to the grace; otherwise leave the controller up.
    deadline = time.monotonic() + args.grace
    while standin_alive() and time.monotonic() < deadline:
        time.sleep(0.5)
    try:
        controller.stop(standin_alive)
    except ControllerError as exc:
        print(f"{exc}; the controller (pid {controller.proc.pid}) is left running", file=sys.stderr)
        return 3
    return 0


if __name__ == "__main__":
    sys.exit(main())
