"""Keep the upstream controller and its descendants inside an owned process group."""

import os
import signal
import subprocess
import sys
import threading
import time


def _cleanup_group(group: int) -> None:
    """Bound descendant cleanup even when the upstream wrapper exits first."""
    try:
        os.killpg(group, signal.SIGTERM)
    except ProcessLookupError:
        return
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        try:
            os.killpg(group, 0)
        except ProcessLookupError:
            return
        time.sleep(0.05)
    try:
        os.killpg(group, signal.SIGKILL)
        print(
            "AutoNav: forced cleanup of the owned upstream controller process group.",
            file=sys.stderr,
            flush=True,
        )
    except ProcessLookupError:
        pass


def main(args: list[str] | None = None) -> int:
    """Run an upstream command and contain its entire descendant lifecycle."""
    command = list(sys.argv[1:] if args is None else args)
    if not command:
        raise SystemExit("Usage: managed_controller <upstream-controller-command> ...")
    stop = threading.Event()

    def request_stop(signum: int, frame: object) -> None:
        stop.set()

    previous = {
        signum: signal.signal(signum, request_stop)
        for signum in (signal.SIGINT, signal.SIGTERM)
    }
    process = None
    try:
        process = subprocess.Popen(command, start_new_session=True)
        while process.poll() is None and not stop.wait(0.1):
            pass
        if stop.is_set() and process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                pass
        return 0 if stop.is_set() else process.returncode
    finally:
        if process is not None:
            _cleanup_group(process.pid)
            process.wait(timeout=5.0)
        for signum, handler in previous.items():
            signal.signal(signum, handler)


if __name__ == "__main__":
    raise SystemExit(main())
