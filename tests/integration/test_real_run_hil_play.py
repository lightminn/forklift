"""Real play PR-2b (docs/plans/2026-12-12-real-play-compensation.md section 6): the closed loop once with a fixed
steering dead band in the model's plant and the LiDAR cast from the wheel-side truth -- S10-A with the compensation
absent against the same run with a matching ``play_compensation`` entry. The wheel starts 0.03 rad off the motor, so
without the compensation the loop's odometry (on the motor) and the truth part from the first metre; with it the
standing presteer finds the contact side and the odometry turns with the wheel estimate. The end row's
``hil_wheel_truth`` is the gap. Synthetic: the play, the start offset and the plant are not truck values.
CPU: 4 or more, as test_real_run_hil.py."""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

pytest.importorskip("websockets")

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "plant"))
import test_real_run_hil as base  # noqa: E402
from test_real_play import entry  # noqa: E402

PLAY = "0.04:0.03:0.03"  # the plant: half up 0.04, half down 0.03, the wheel starting 0.03 above the motor


@pytest.fixture(scope="module")
def mcu_model(tmp_path_factory) -> Path:
    if shutil.which("cmake") is None or (shutil.which("cc") is None and shutil.which("gcc") is None):
        pytest.skip("cmake or a C compiler missing")
    build = tmp_path_factory.mktemp("mcu_model_build")
    env = {**os.environ, "PYTHONPATH": str(REPO / "src")}
    for cmd in (["cmake", "-S", str(REPO / "firmware"), "-B", str(build), "-DFW_MCU_MODEL=ON",
                 f"-DFW_PYTHON={sys.executable}"], ["cmake", "--build", str(build), "--target", "mcu_model", "-j2"]):
        r = subprocess.run(cmd, capture_output=True, text=True, env=env)
        assert r.returncode == 0, r.stdout + r.stderr
    return build / "mcu_model"


def vehicle_with_entry(tmp: Path) -> Path:
    src = REPO / "config/real/vehicle.yaml"
    data = yaml.safe_load(src.read_text())
    data["chassis_model"] = str((src.parent / data["chassis_model"]).resolve())
    ev = {**entry()["evidence"], "e_up_rad": 0.005, "e_down_rad": 0.005}  # the plant's play is exact
    data["steering_control"]["play_compensation"] = entry(half_up_rad=0.04, half_down_rad=0.03, evidence=ev)
    out = tmp / "vehicle_play.yaml"
    out.write_text(yaml.safe_dump(data, sort_keys=False))
    return out


def s10_with_play(mcu_model, out: Path, extra=()):
    out.mkdir()
    run = base.Runner(mcu_model, out, duration_s=120, extra_args=["--hil-steer-play", PLAY, *extra])
    c = base.Console(run.port)
    try:
        base.start_s10(c)
        c.wait(lambda s: s["permit"]["state"] == "LATCHED", 90)
    finally:
        c.close()
        code = run.finish(signal.SIGTERM)
    rows = run.rows()
    end = base.complete(rows, code)
    axis = [line.split() for line in (out / "axis.log").read_text().splitlines()]
    return end, rows, axis


def test_the_compensation_keeps_the_loop_on_the_wheel_side_truth(mcu_model, tmp_path):
    none_end, _, none_axis = s10_with_play(mcu_model, tmp_path / "none")
    fixed_end, fixed_rows, fixed_axis = s10_with_play(mcu_model, tmp_path / "fixed",
                                                      extra=["--vehicle", str(vehicle_with_entry(tmp_path))])
    for end, axis in ((none_end, none_axis), (fixed_end, fixed_axis)):
        assert [e["reason"] for e in end["results"]] == ["s10_lifted"], end
        tr = end["hil_wheel_truth"]
        assert tr["steer_play"] == [0.04, 0.03, 0.03] and tr["states"] > 100
        # the mirror is the plant's wheel (the KTH's counts and the STATE rate apart)
        assert all(len(r) == 10 for r in axis)
        assert abs(tr["wheel_rad"] - float(axis[-1][9])) < 0.004, (tr["wheel_rad"], axis[-1])
    assert any(r.get("t") == "play_compensation" for r in fixed_rows)
    n, f = none_end["hil_wheel_truth"], fixed_end["hil_wheel_truth"]
    print(f"\nHIL play none: {n}\nHIL play fixed: {f}")
    assert f["max_gap_m"] < n["max_gap_m"] and f["final_gap_yaw_rad"] < n["final_gap_yaw_rad"], (n, f)
