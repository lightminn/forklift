"""hub_teleop_child.py with the truck's board of 2026-12-21: the lift's sensor invalid, the open-loop press allowed (its
map from ``--lift-open``, ``HUB_LIFT_OPEN`` when it is given). ``HUB_LATE_IN_RAISE``: that many s into the first press the bridge's stop for a
late STATE holds for 60 ms, which ends the press."""

from __future__ import annotations

import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / "tools"), str(REPO / "tests" / "integration")]

import hub_teleop_child as child  # noqa: E402
import teleop_bridge as tb  # noqa: E402

_model, _init = child.Model, tb.Bridge.__init__


def _bridge(self, *a, **k):
    _init(self, *a, **k)
    self.core.lift_open_board = True
    after = os.environ.get("HUB_LATE_IN_RAISE")
    if after is None:
        return
    core, stopped, late = self.core, self.core._stopped_above, []

    def late_state():  # no LiDAR here, so no scan permit to say it: said where the core reads the permit's answer
        now = time.monotonic_ns()
        if not late and core._lower_active and now - core._press_from_ns > float(after) * 1e9:
            late.append(now + 60_000_000)
        return "state_delay_over_budget" if late and now < late[0] else stopped()

    core._stopped_above = late_state


if __name__ == "__main__":
    child.Model = lambda exe: _model(exe, "--kth-invalid-at-ms", "H:500", "--lift-open", os.environ.get("HUB_LIFT_OPEN", "0.02:0.02"),
                                     *os.environ.get("HUB_MODEL_ARGS", "").split())
    tb.open_press_board = lambda product: True
    tb.Bridge.__init__ = _bridge
    sys.exit(child.main())
