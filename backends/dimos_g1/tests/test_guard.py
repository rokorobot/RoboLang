"""Offline tests for the simulation-only guard (S501; decision 0061 Y2, Y6, H40)."""

from __future__ import annotations

import pytest

from robolang_dimos.guard import (
    CODE,
    GuardError,
    REQUIRED_CONNECTION,
    REQUIRED_SIMULATION,
    check_environment,
    require_simulation,
)

VALID_ENV = {"LCM_DEFAULT_URL": "udpm://239.255.76.67:7672?ttl=0"}


def test_accepts_loopback_mujoco_without_orchestrator():
    ident = require_simulation(
        simulation=REQUIRED_SIMULATION,
        connection_class=REQUIRED_CONNECTION,
        headless=True,
        orchestrator_active=False,
        domain_id="robolang_dimos",
        env=VALID_ENV,
    )
    assert ident.simulation == "mujoco"
    assert ident.connection_class == "MujocoG1Connection"
    assert ident.orchestrator_active is False


@pytest.mark.parametrize(
    "bad_env",
    [
        {},
        {"LCM_DEFAULT_URL": ""},
        {"LCM_DEFAULT_URL": "udpm://239.255.76.67:7672?ttl=1"},
        {"LCM_DEFAULT_URL": "udpm://239.255.76.67:7672"},
        {"LCM_DEFAULT_URL": "file:///tmp/log.lcm"},
        {**VALID_ENV, "UNITREE_NETWORK_INTERFACE": "eth0"},
        {**VALID_ENV, "DIMOS_ROBOT_IP": "192.168.123.164"},
        {**VALID_ENV, "CYCLONEDDS_URI": "file:///etc/cyclonedds.xml"},
    ],
)
def test_refuses_unsafe_environment(bad_env):
    with pytest.raises(GuardError) as exc:
        check_environment(bad_env)
    assert exc.value.code == CODE


@pytest.mark.parametrize(
    "kwargs",
    [
        {"simulation": "real", "connection_class": REQUIRED_CONNECTION, "headless": True, "orchestrator_active": False},
        {
            "simulation": "mujoco",
            "connection_class": "G1WholeBodyConnection",
            "headless": True,
            "orchestrator_active": False,
        },
        {"simulation": "mujoco", "connection_class": "G1Connection", "headless": True, "orchestrator_active": False},
        {
            "simulation": "mujoco",
            "connection_class": REQUIRED_CONNECTION,
            "headless": False,
            "orchestrator_active": False,
        },
        {
            "simulation": "mujoco",
            "connection_class": REQUIRED_CONNECTION,
            "headless": True,
            "orchestrator_active": True,
        },
    ],
)
def test_refuses_hardware_or_competing_orchestrator(kwargs):
    with pytest.raises(GuardError) as exc:
        require_simulation(domain_id="robolang_dimos", env=VALID_ENV, **kwargs)
    assert exc.value.code == CODE
