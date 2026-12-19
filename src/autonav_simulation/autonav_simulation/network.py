"""Resolve the controller endpoint without changing WSL DNS configuration."""

import ipaddress
import json
import platform
import subprocess


def resolve_controller_host(requested: str) -> str:
    """Return an IPv4 override, the WSL NAT gateway, or native loopback."""
    if requested != "auto":
        return str(ipaddress.IPv4Address(requested))
    if "microsoft" not in platform.release().lower():
        return "127.0.0.1"
    result = subprocess.run(
        ["ip", "-j", "-4", "route", "show", "default"],
        check=True,
        capture_output=True,
        text=True,
        timeout=5,
    )
    for route in json.loads(result.stdout):
        if route.get("gateway"):
            return str(ipaddress.IPv4Address(route["gateway"]))
    raise RuntimeError(
        "No WSL IPv4 default gateway; pass controller_host:=<Windows IPv4 address>."
    )
