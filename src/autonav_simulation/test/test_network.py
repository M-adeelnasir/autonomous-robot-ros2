"""Cover explicit configuration and failure paths in WSL host selection."""

import json
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from autonav_simulation.network import resolve_controller_host


def test_override_does_not_inspect_or_mutate_network() -> None:
    """An explicit endpoint must avoid automatic network inspection."""
    with patch("autonav_simulation.network.subprocess.run") as run:
        assert resolve_controller_host("192.168.144.1") == "192.168.144.1"
        run.assert_not_called()


@pytest.mark.parametrize("address", ["not-an-address", "999.1.2.3", "::1"])
def test_invalid_ipv4_override_is_rejected(address: str) -> None:
    """Reject endpoints that cannot form the supported IPv4 controller URL."""
    with pytest.raises(ValueError):
        resolve_controller_host(address)


def test_wsl_uses_gateway_instead_of_dns_tunnel() -> None:
    """Use the Windows gateway rather than a DNS tunneling resolver."""
    routes = SimpleNamespace(stdout=json.dumps([{"gateway": "192.168.144.1"}]))
    with (
        patch(
            "autonav_simulation.network.platform.release",
            return_value="microsoft-standard-WSL2",
        ),
        patch("autonav_simulation.network.subprocess.run", return_value=routes),
    ):
        assert resolve_controller_host("auto") == "192.168.144.1"


def test_wsl_without_gateway_reports_override() -> None:
    """A missing route must fail with an actionable explicit-host option."""
    with (
        patch(
            "autonav_simulation.network.platform.release",
            return_value="microsoft-standard-WSL2",
        ),
        patch(
            "autonav_simulation.network.subprocess.run",
            return_value=SimpleNamespace(stdout="[]"),
        ),
    ):
        with pytest.raises(RuntimeError, match="controller_host"):
            resolve_controller_host("auto")


def test_native_linux_uses_loopback() -> None:
    """Native Linux does not need a Windows host route."""
    with patch("autonav_simulation.network.platform.release", return_value="generic"):
        assert resolve_controller_host("auto") == "127.0.0.1"
