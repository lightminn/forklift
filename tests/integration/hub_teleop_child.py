"""The console hub's teleop child for the hub HIL test (docs/plans/2026-12-10-console-hub.md, "each PR passes HIL through
the hub"): the real ``teleop_bridge.py`` CLI against the model MCU, its link swapped for the model's pty exactly as
test_teleop_bridge's CLI tests do. The hub starts it as it starts ``teleop_console_run.sh``: ``CONSOLE_HUB_PORT`` and
``CONSOLE_HUB_ARGS``. ``HUB_MCU_MODEL`` is the model's executable, ``HUB_RECORD`` the session record."""

from __future__ import annotations

import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / "tools"), str(REPO / "tests" / "integration")]

import model_board  # noqa: E402
import teleop_bridge as tb  # noqa: E402
from test_teleop_bridge import Model, PtyDevice  # noqa: E402


def hang_once(flag: Path, after_s: float) -> None:
    """The main loop stops for good ``after_s`` after its first cycle, waiting for a lock its own thread holds (the truck,
    2026-12-22 23:13) -- in the first child only: ``flag`` is written."""
    import threading
    import time

    if flag.exists():
        return
    cycle, first = tb.Bridge.cycle, []

    def stuck(self, now_ns):
        first.append(now_ns) if not first else None
        if now_ns - first[0] > after_s * 1e9:
            flag.write_text(str(time.time()))
            lock = threading.Lock()
            lock.acquire()
            lock.acquire()
        return cycle(self, now_ns)

    tb.Bridge.cycle = stuck


def main() -> int:
    if os.environ.get("HUB_HANG_FLAG"):
        hang_once(Path(os.environ["HUB_HANG_FLAG"]), 3.0)
    record = Path(os.environ["HUB_RECORD"])
    if record.exists():  # one a run, as teleop_console_run.sh names them
        record = record.with_name(f"{record.stem}_{os.getpid()}{record.suffix}")
    load = tb.load_config_once
    tb.load_config_once = lambda: model_board.config(load)
    model = Model(Path(os.environ["HUB_MCU_MODEL"]))
    try:
        dev = PtyDevice(model.master)
        tb.ReconnectingLink = lambda path, baud=None, clock=None, **kw: dev.use_clock(clock)
        return tb.main(["--device", "pty", "--port", os.environ["CONSOLE_HUB_PORT"], "--record", str(record),
                        *os.environ.get("CONSOLE_HUB_ARGS", "").split()])
    finally:
        model.close()


if __name__ == "__main__":
    sys.exit(main())
