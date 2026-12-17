"""Real play PR-2b's other run (see test_real_run_hil_play.py): the same transport and the same play in the plant, with
the compensation absent. Its turns part the loop's pose from the wheel-side truth, which is what the compensated run is
held against; the bounds of the two files together imply the direct comparison. Synthetic, not truck values.
CPU: 4 or more, as test_real_run_hil.py."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

pytest.importorskip("websockets")

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_real_run_hil_play import (  # noqa: E402,F401
    GAP_M,
    GAP_YAW_RAD,
    judged_gap,
    mcu_model,
)


def test_without_the_compensation_the_turns_part_the_loop_from_the_truth(mcu_model, tmp_path):  # noqa: F811
    n, _ = judged_gap(mcu_model, tmp_path, "none")
    assert n["max_gap_yaw_rad"] > 2 * GAP_YAW_RAD and n["max_gap_m"] > GAP_M, n
