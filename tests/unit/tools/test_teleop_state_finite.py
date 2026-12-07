"""The teleop state reaches the console when a sensor reads NaN (Jetson 2026-12-07: every steering KTH frame failed
its CRC, steering_rad and lift_m were NaN, and console/wire.encode dropped every state message, so the page sat at
"welcome 뒤 상태가 오지 않음")."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import teleop_bridge as tb  # noqa: E402
from console import wire  # noqa: E402


def test_json_finite_turns_every_non_finite_number_into_null():
    msg = {"t": "state", "steering_rad": [math.nan], "lift_m": float("inf"), "ok": 1.5, "n": 3, "s": "x",
           "parts": {"duty": (0.1, -math.inf), "np": np.float64("nan"), "npi": np.int64(4), "b": True},
           "none": None}
    out = tb.json_finite(msg)
    assert wire.encode(msg) is None  # the wire would drop it
    text = wire.encode(out)
    assert text is not None
    assert out["steering_rad"] == [None] and out["lift_m"] is None and out["ok"] == 1.5 and out["n"] == 3
    assert out["parts"] == {"duty": [0.1, None], "np": None, "npi": 4, "b": True} and out["none"] is None


def test_the_cycle_puts_its_state_through_json_finite():
    src = (REPO / "tools" / "teleop_bridge.py").read_text(encoding="utf-8")
    assert "self.channels.put(None, json_finite(msg))" in src
    assert "self.channels.put(None, msg)" not in src
