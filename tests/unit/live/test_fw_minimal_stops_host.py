"""The host side of the firmware's five stops (docs/plans/2026-12-11-fw-minimal-stops.md section 2): the stop class,
the current watch on an invalid current sense, the odometry's cuts and the console's top line."""

from __future__ import annotations

import json
import math
import shutil
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live import stop_why
from forklift_core.live.odom_history import ENCODER_CUT, odometry_step
from forklift_core.mcu_link.messages import FW_STOP_FAULTS, FaultFlag, Mode
from forklift_core.safety import real_watch
from forklift_core.safety.real_watch import SafetyWatch, WatchConfig, current_skip

FIVE = {"ESTOP_INPUT", "COMMAND_TIMEOUT", "DRIVER_FAULT_L", "DRIVER_FAULT_R", "DRIVER_FAULT_M", "DRIVER_FAULT_H",
        "OVERCURRENT_L", "OVERCURRENT_R", "OVERCURRENT_M", "OVERCURRENT_H", "DRIVER_NOT_READY", "STEER_OUT_OF_RANGE",
        "CYCLE_OVERRUN"}


def test_the_stop_class_is_the_five_protections():
    assert {f.name for f in FaultFlag if f & FW_STOP_FAULTS} == FIVE


def test_the_watch_reads_the_current_sense_bit_by_its_wire_value():
    assert real_watch._CURRENT_SENSE_INVALID == int(FaultFlag.CURRENT_SENSE_INVALID)
    assert current_skip(None) == frozenset()
    assert current_skip(SimpleNamespace(fault_flags=int(FaultFlag.LIFT_SENSOR_INVALID))) == frozenset()
    assert current_skip(SimpleNamespace(fault_flags=int(FaultFlag.CURRENT_SENSE_INVALID))) == {"watch_current"}


def _watch():
    cfg = WatchConfig(current_limit_a=(1.0, 1.0, 1.0, 1.0), current_hold_s=0.1, wheel_tol_mps=1.0, wheel_floor_mps=0.0,
                      wheel_hold_s=1.0, tilt_limit_deg=30.0, tilt_hold_s=1.0, imu_max_age_s=1.0)
    return SafetyWatch(cfg, wheel_radius_m=(0.1, 0.1))


def test_a_stale_current_on_an_invalid_sense_never_trips_and_leaves_no_hold():
    w = _watch()
    over = (5.0, 0.0, 0.0, 0.0)
    invalid = SimpleNamespace(fault_flags=int(FaultFlag.CURRENT_SENSE_INVALID))
    # a valid overcurrent starts the hold (0.1 s) ...
    assert w.step(0.0, armed=True, fresh=True, new_state=True, currents_a=over).trip is None
    for i in range(1, 20):  # ... then the sense goes invalid: the board keeps the last value; never judged
        r = w.step(i * 0.02, armed=True, fresh=True, new_state=True, currents_a=over, skip=current_skip(invalid))
        assert r.trip is None
    # back valid and still over: the hold starts again from here (none carried over from before the invalid stretch)
    assert w.step(0.40, armed=True, fresh=True, new_state=True, currents_a=over).trip is None
    assert w.step(0.46, armed=True, fresh=True, new_state=True, currents_a=over).trip is None
    assert w.step(0.52, armed=True, fresh=True, new_state=True, currents_a=over).trip == "watch_current"


class _Odo:
    def __init__(self):
        self.calls = []

    def update(self, t, boot, l, r, q, *, encoder_cut):
        self.calls.append((q, encoder_cut))
        return SimpleNamespace(pose=(0.0, 0.0, 0.0), continuity_broken=False)


def _state(flags, q=0.1):
    return SimpleNamespace(mcu_time_us=1000, boot_id=7, wheel_count_left=1, wheel_count_right=2, steering_rad=q,
                           fault_flags=int(flags))


def test_a_wheel_open_loop_cuts_the_odometry_like_a_gap():
    for f in (FaultFlag.ENCODER_GAP, FaultFlag.ENCODER_JUMP_L, FaultFlag.ENCODER_STUCK_L, FaultFlag.ENCODER_STUCK_R,
              FaultFlag.ENCODER_POLARITY_L, FaultFlag.ENCODER_POLARITY_R):
        assert f & ENCODER_CUT
        o = _Odo()
        odometry_step(o, _state(f))
        assert o.calls[-1][1] is True
    o = _Odo()
    odometry_step(o, _state(FaultFlag.CURRENT_SENSE_INVALID))
    assert o.calls[-1] == (0.1, False)


def test_a_cut_steering_with_a_finite_angle_is_no_steering():
    o = _Odo()
    odometry_step(o, _state(FaultFlag.STEER_SENSOR_INVALID, q=0.2))
    assert math.isnan(o.calls[-1][0])


def _why(**kw):
    base = dict(mcu_mode=Mode.ARMED, fault_flags=0, mode="TELEOP", stop=None, arm_wait=None)
    return stop_why.why_view(**{**base, **kw})


def test_the_top_line_says_the_current_watch_is_off():
    cs = int(FaultFlag.CURRENT_SENSE_INVALID)
    assert _why() is None
    v = _why(fault_flags=cs)
    assert v["text"] == stop_why.CURRENT_WATCH_OFF == "전류 감시 꺼짐(칩 보호만)" and v["tone"] == "wait"
    # after whatever else the line shows
    v = _why(fault_flags=cs, mode="STOPPED", stop=("stop", 0))
    assert v["text"].startswith("정지: STOP 버튼") and v["text"].endswith(stop_why.CURRENT_WATCH_OFF)
    v = _why(fault_flags=cs, mcu_mode=Mode.DISARMED, arm_wait="not_standing")
    assert v["text"].endswith(stop_why.CURRENT_WATCH_OFF)
    # an older image's FAULT with the bit: the fault line as before, no extra words
    v = _why(fault_flags=cs, mcu_mode=Mode.FAULT)
    assert stop_why.CURRENT_WATCH_OFF not in v["text"] and v["clear"] is True
    assert _why(fault_flags=cs, mcu_mode=None) is None


def test_a_plain_armings_parts_are_on_the_top_line_and_a_degrade_ones_are_not():
    flags = int(FaultFlag.LIFT_SENSOR_INVALID | FaultFlag.ENCODER_STUCK_L)
    v = _why(fault_flags=flags)
    assert v["text"] == "승강 꺼짐(센서 무효) · 왼쪽 바퀴 개루프(엔코더 멈춤)"
    assert _why(fault_flags=flags, degrade=True) is None  # its parts panel says it
    assert _why(fault_flags=flags, mcu_mode=Mode.DISARMED) is None  # nothing is cut while disarmed
    v = _why(fault_flags=flags | int(FaultFlag.CURRENT_SENSE_INVALID), degrade=True)
    assert v["text"] == stop_why.CURRENT_WATCH_OFF


DRIVER = """
import * as P from "file://%s";
const st = {t: "real_status", preconditions: {passed: [], runtime: [],
  warned: [{precondition: "C1", file: "board", key: "vehicle_calibration",
            line: "precondition:C1:board:vehicle_calibration"}]}};
const out = {pre: P.preconditionRows(st), warn: P.runWarningRows({t: "real_status", warnings: [
  {kind: "precondition_unmeasured", precondition: "C1", file: "board", key: "vehicle_calibration"}]})};
console.log(JSON.stringify(out));
"""


@pytest.mark.skipif(shutil.which("node") is None, reason="needs Node to run console/web/js")
def test_the_autonomy_panel_names_the_calibration_mismatch(tmp_path):
    root = Path(__file__).resolve().parents[3]
    script = tmp_path / "d.mjs"
    script.write_text(DRIVER % (root / "console/web/js/realpanel.js"))
    out = json.loads(subprocess.run([shutil.which("node"), str(script)], capture_output=True, text=True,
                                    check=True).stdout)
    (row,) = out["pre"]
    assert row["cls"] == "warn" and "보정값 불일치: 승강 높이 신뢰 낮음" in row["text"] and "공칭값" not in row["text"]
    assert any("보정값 불일치" in r["text"] for r in out["warn"])
