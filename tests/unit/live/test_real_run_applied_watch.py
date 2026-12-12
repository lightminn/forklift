"""The applied value of a warned watch threshold (lead 2026-12-12): the run's own SafetyWatch config, not the YAML."""
from types import SimpleNamespace

from forklift_core.live.real_assembly import build_watches
from forklift_core.live.real_run import applied_value
from pathlib import Path

REAL = Path(__file__).resolve().parents[3] / "config" / "real"


def _prep():
    w = build_watches({"imu": "none"}, REAL / "safety_watch.yaml", (0.05, 0.05))
    return SimpleNamespace(watches=w, vehicle=None, lidar=None)


def test_the_current_threshold_names_the_limits_the_watch_runs_on():
    got = applied_value(_prep(), "watch", "current")
    assert got == {"limit_a": [3.8, 3.8, None, 3.8], "hold_s": 0.5}


def test_the_wheel_threshold_names_the_tolerance_the_watch_runs_on():
    got = applied_value(_prep(), "watch", "wheel")
    assert got == {"tol_mps": 0.05, "floor_mps": 0.03, "hold_s": 0.5}
