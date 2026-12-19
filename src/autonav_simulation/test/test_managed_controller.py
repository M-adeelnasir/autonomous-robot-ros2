"""Exercise the actual orphan-descendant failure seen in the upstream wrapper."""

import os
from pathlib import Path
import signal
import subprocess
import sys

import pytest


@pytest.mark.skipif(os.name != "posix", reason="Controller containment targets Linux/WSL")
def test_cleanup_after_upstream_parent_exits(tmp_path: Path) -> None:
    """Stop a signal-resistant descendant after its upstream wrapper exits."""
    pid_file = tmp_path / "descendant.pid"
    program = """
import os
import signal
import sys
import time

if os.fork():
    while not os.path.exists(sys.argv[1]):
        time.sleep(0.01)
    sys.exit(0)
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
with open(sys.argv[1], "w") as stream:
    stream.write(str(os.getpid()))
while True:
    time.sleep(0.1)
"""
    try:
        result = subprocess.run(
            [
                sys.executable, "-m", "autonav_simulation.managed_controller",
                sys.executable, "-c", program, str(pid_file),
            ],
            capture_output=True,
            text=True,
            timeout=8,
        )
        assert result.returncode == 0, result.stderr
        descendant = Path("/proc") / pid_file.read_text().strip()
        if descendant.exists():
            state = (descendant / "status").read_text()
            assert "State:\tZ" in state, "Descendant is still executing"
    finally:
        if pid_file.exists():
            try:
                os.kill(int(pid_file.read_text()), signal.SIGKILL)
            except ProcessLookupError:
                pass
