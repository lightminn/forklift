"""Lift L2a-1 on the C firmware model with a measured lift (Codex L2a impl r4 P2-2): the default HIL fixtures build the
model from today's vehicle.yaml, whose lift is unmeasured (FW_LIFT_MULTITURN 0), so they never run the multi-turn
frame. Here the model is built from a copy with turns_per_m, count_sign, duty_sign and travel_m measured, and a lift
target several sensor turns up is followed through STATE.lift_m. Real time; skipped without cmake or a C compiler."""

import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

from forklift_core.mcu_link.messages import Mode
from forklift_core.plant.real_vehicle import load_real_vehicle, rear_drive_command

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
from test_mcu_host_pty import Bench, arm  # noqa: E402

TURNS_PER_M = 20.0  # one sensor turn = 50 mm, so 0.20 m is four turns
# the host's stalls under load (the other HIL tests' --lift-turns allowance): 12 counts/ms covers the model's lift rate
# (0.1 m/s x 20 turns/m x 4096 = 8.2 counts/ms) and 12 x 120 ms stays within the core's 1536-count step bound
LIFT_TURNS_ARGS = ("--lift-turns", "12:120000")


def _measured_yaml(tmp: Path) -> Path:
    src = REPO / "config" / "real" / "vehicle.yaml"
    data = yaml.safe_load(src.read_text(encoding="utf-8"))
    data["chassis_model"] = str((src.parent / data["chassis_model"]).resolve())
    for k in ("turns_per_m", "count_sign", "duty_sign", "travel_m"):
        data["lift"][k]["provenance"] = {"source": "test_mcu_model_lift_mt", "measured": True, "until": "none"}
    data["lift"]["turns_per_m"]["value"] = TURNS_PER_M
    out = tmp / "vehicle_lift_mt.yaml"
    out.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return out


@pytest.fixture(scope="module")
def mcu_model(tmp_path_factory):
    if shutil.which("cmake") is None or (shutil.which("cc") is None and shutil.which("gcc") is None):
        pytest.skip("cmake or a C compiler missing")
    tmp = tmp_path_factory.mktemp("mcu_model_lift_mt")
    cfg = _measured_yaml(tmp)
    build = tmp / "build"
    env = {**os.environ, "PYTHONPATH": str(REPO / "src")}
    for cmd in (["cmake", "-S", str(REPO / "firmware"), "-B", str(build), "-DFW_MCU_MODEL=ON",
                 f"-DFW_PYTHON={sys.executable}", f"-DFW_VEHICLE_YAML={cfg}"],
                ["cmake", "--build", str(build), "--target", "mcu_model", "-j2"]):
        r = subprocess.run(cmd, capture_output=True, text=True, env=env)
        assert r.returncode == 0, r.stdout + r.stderr
    header = (build / "generated" / "vehicle_config.h").read_text(encoding="utf-8")
    assert "#define FW_LIFT_MULTITURN 1" in header, "the measured copy did not build the multi-turn lift"
    return build / "mcu_model", load_real_vehicle(cfg)


def test_a_lift_target_four_sensor_turns_up_is_followed_continuously(mcu_model):
    exe, veh = mcu_model
    b = Bench(exe, *LIFT_TURNS_ARGS)
    try:
        # HOMED stays 0 on L2a (r3: the camera's backoff reads it); a valid (finite) lift_m is the power-on origin,
        # and the ARM needs it
        assert b.run_until(lambda: b.state() is not None and math.isfinite(float(b.state().lift_m)), timeout_s=3.0), \
            "no valid lift_m"
        arm(b)
        assert b.state().vehicle_calibration == int(veh.calibration_id[:8], 16)
        stand = rear_drive_command(0.0, 0.0, veh)
        target = 0.20
        seen = []

        def send(now):
            if b.host.ready:
                b.host.drive(stand, target, False, now + 60_000_000, now, movable=True)
            s = b.state()
            if not seen or s.mcu_time_us != seen[-1][0]:
                seen.append((s.mcu_time_us, float(s.lift_m)))

        b.run_until(lambda: abs(float(b.state().lift_m) - target) < 0.003 and len(seen) > 10, timeout_s=6.0,
                    every=send)
        s = b.state()
        assert s.mode == Mode.ARMED and s.reject_reason.name == "NONE"
        lifts = [z for _t, z in seen]
        assert all(math.isfinite(z) for z in lifts)
        assert abs(lifts[-1] - target) < 0.003, lifts[-5:]
        # continuous across every sensor turn: no step past a few millimetres between adjacent STATEs (0.1 m/s at
        # the model's lift rate is well under 2 mm per STATE; a lost or doubled turn would be 50 mm)
        steps = [abs(b2 - a) for a, b2 in zip(lifts, lifts[1:])]
        assert max(steps) < 0.005, max(steps)
        assert max(lifts) > 3 / TURNS_PER_M  # past three sensor turns, not inside one
    finally:
        b.close()
