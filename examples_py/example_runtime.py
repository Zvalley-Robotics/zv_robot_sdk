"""Runtime helpers shared by SDK examples."""

from pathlib import Path
import signal
import sys
import threading
import time


def load_sdk(*, prefer_bundled=False):
    """Use the packaged SDK as a fallback unless the example prefers it."""
    bundled = str(Path(__file__).resolve().parents[1] / "libs/python")
    if prefer_bundled:
        sys.path.insert(0, bundled)
    else:
        sys.path.append(bundled)
    import zv_robot_sdk_python

    return zv_robot_sdk_python


def stop_event():
    stopped = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.set())
    return stopped


def wait_for(ready, timeout, stopped, poll_interval=0.02):
    """Return true when ready, or false on timeout or a stop request."""
    deadline = time.monotonic() + timeout
    while not stopped.is_set():
        if ready():
            return True
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return False
        stopped.wait(min(remaining, poll_interval))
    return False
