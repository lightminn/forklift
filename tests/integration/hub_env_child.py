"""TEST ONLY: a console hub child from a fixed command line (console hub PR-3's three-mode HIL test): runs
``python <argv...> --port $CONSOLE_HUB_PORT $CONSOLE_HUB_ARGS`` in place of itself, as the start scripts pass the
hub's port and arguments. Used for the operating run's HIL path (``real_autonomy --run --hil``, the real CLI refuses a
pty) and the bench console's ``--model``."""

from __future__ import annotations

import os
import sys

if __name__ == "__main__":
    args = [sys.executable, *sys.argv[1:], "--port", os.environ["CONSOLE_HUB_PORT"],
            *os.environ.get("CONSOLE_HUB_ARGS", "").split()]
    os.execv(sys.executable, args)
