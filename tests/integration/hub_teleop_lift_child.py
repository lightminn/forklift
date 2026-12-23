"""hub_teleop_child.py with the truck's board of 2026-12-21: the lift's sensor invalid, the open-loop press allowed (its
map from ``--lift-open``, ``HUB_LIFT_OPEN`` when it is given). ``HUB_LATE``: "up|down,after s,for s,presses": in each of the first so many
presses that way, so long after its begin, the bridge's stop for a late STATE holds for so long, which ends the press."""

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
    if "HUB_LATE" not in os.environ:
        return
    way, after, for_s, presses = os.environ["HUB_LATE"].split(",")
    core, stopped, late = self.core, self.core._stopped_above, {}  # by the press's begin, until when

    def late_state():  # no LiDAR here, so no scan permit to say it: said where the core reads the permit's answer
        now = time.monotonic_ns()
        began = core._press_from_ns
        if (core._lower_active and core._press_dir == (1 if way == "up" else -1) and began not in late and len(late) < int(presses)
                and now - began > float(after) * 1e9):
            late[began] = now + float(for_s) * 1e9
        return "state_delay_over_budget" if now < max(late.values(), default=0) else stopped()

    core._stopped_above = late_state


if __name__ == "__main__":
    child.Model = lambda exe: _model(exe, "--kth-invalid-at-ms", "H:500", "--lift-open", os.environ.get("HUB_LIFT_OPEN", "0.02:0.02"),
                                     *os.environ.get("HUB_MODEL_ARGS", "").split())
    tb.open_press_board = lambda product: True
    tb.Bridge.__init__ = _bridge
    sys.exit(child.main())
