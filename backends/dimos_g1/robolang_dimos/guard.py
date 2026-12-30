"""Simulation-only guard for the dimOS Unitree G1 backend (S501; decision 0061 Y2, Y6, H40).

Checked before any dimOS module starts or any velocity command is published. There is no flag to bypass it:

1. `LCM_DEFAULT_URL` must be set and confined to loopback (`ttl=0`).
2. No hardware DDS or robot network interface variable may be set (`UNITREE_NETWORK_INTERFACE`, `DIMOS_ROBOT_IP`).
3. Simulation mode must be `"mujoco"`, `headless` must be `True`, and the connection class must be
   `"MujocoG1Connection"` (never `"G1WholeBodyConnection"` or `"G1Connection"`).
4. `dimos-orchestration` must not be active in the session (single mission owner; hazard H40).
"""

from __future__ import annotations

from dataclasses import dataclass
import os
from typing import Mapping
from urllib.parse import parse_qs, urlparse

from . import S501_GUARD

CODE = S501_GUARD
FORBIDDEN_HARDWARE_ENV = ("UNITREE_NETWORK_INTERFACE", "DIMOS_ROBOT_IP", "CYCLONEDDS_URI")
REQUIRED_SIMULATION = "mujoco"
REQUIRED_CONNECTION = "MujocoG1Connection"
FORBIDDEN_CONNECTIONS = frozenset({"G1WholeBodyConnection", "G1Connection"})


class GuardError(RuntimeError):
    """Raised when the environment or runtime configuration violates simulation-only rules."""

    code = CODE


@dataclass(frozen=True)
class RuntimeIdentity:
    """Verified runtime properties of the dimOS simulation session."""

    simulation: str
    connection_class: str
    headless: bool
    orchestrator_active: bool
    lcm_url: str
    domain_id: str


def check_lcm_url(url: str | None) -> str:
    """Validate that LCM_DEFAULT_URL is explicitly set and restricted to loopback (ttl=0)."""
    if not url or not url.strip():
        raise GuardError("LCM_DEFAULT_URL is not set: LCM must be explicitly confined to loopback (ttl=0)")
    parsed = urlparse(url.strip())
    if parsed.scheme != "udpm":
        raise GuardError(f"LCM_DEFAULT_URL scheme {parsed.scheme!r} is unsupported; expected 'udpm'")
    query = parse_qs(parsed.query)
    ttl_values = query.get("ttl")
    if not ttl_values or ttl_values[0] != "0":
        raise GuardError(f"LCM_DEFAULT_URL {url!r} must set ttl=0 so traffic never leaves loopback")
    return url.strip()


def check_environment(env: Mapping[str, str] | None = None) -> str:
    """Pure environment check before importing or connecting to dimOS. Returns validated LCM URL."""
    environ = os.environ if env is None else env
    for key in FORBIDDEN_HARDWARE_ENV:
        val = environ.get(key)
        if val is not None and val.strip() != "":
            raise GuardError(f"hardware variable {key}={val!r} is set; dimOS backend is simulation-only")
    return check_lcm_url(environ.get("LCM_DEFAULT_URL"))


def require_simulation(
    *,
    simulation: str,
    connection_class: str,
    headless: bool,
    orchestrator_active: bool,
    domain_id: str,
    env: Mapping[str, str] | None = None,
) -> RuntimeIdentity:
    """Verify environment and dimOS session identity before motion. Raises GuardError (S501) on any mismatch."""
    lcm_url = check_environment(env)
    if simulation != REQUIRED_SIMULATION:
        raise GuardError(f"simulation mode must be {REQUIRED_SIMULATION!r}, got {simulation!r}")
    if connection_class in FORBIDDEN_CONNECTIONS or connection_class != REQUIRED_CONNECTION:
        raise GuardError(
            f"connection class must be {REQUIRED_CONNECTION!r}, got {connection_class!r}; "
            "hardware G1 connections are forbidden"
        )
    if not headless:
        raise GuardError("headless must be True for the simulation backend")
    if orchestrator_active:
        raise GuardError(
            "dimos-orchestration must not be active: RoboLang is the sole mission owner (0061 Y2, H40)"
        )
    if not domain_id or not domain_id.strip():
        raise GuardError("domain_id must be a non-empty pinned simulation domain")
    return RuntimeIdentity(
        simulation=simulation,
        connection_class=connection_class,
        headless=headless,
        orchestrator_active=orchestrator_active,
        lcm_url=lcm_url,
        domain_id=domain_id.strip(),
    )


__all__ = [
    "CODE",
    "FORBIDDEN_CONNECTIONS",
    "FORBIDDEN_HARDWARE_ENV",
    "GuardError",
    "REQUIRED_CONNECTION",
    "REQUIRED_SIMULATION",
    "RuntimeIdentity",
    "check_environment",
    "check_lcm_url",
    "require_simulation",
]
