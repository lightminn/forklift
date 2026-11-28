"""The KTH-invalid bypass on the commissioning tool's side (bench console plan 4.6 A2): the pairs, the shared verdict's
expected bits, the window's invalid samples, the send gate after a record failure and the final result's latch."""
import argparse
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import bringup  # noqa: E402
from forklift_core.mcu_link.messages import BenchRunFlag, FaultFlag  # noqa: E402
from forklift_core.plant import bench_limits as bl  # noqa: E402
from forklift_core.plant import bench_session as bs  # noqa: E402

NAN = float("nan")


def args(**kw):
    base = dict(cmd="commission", axis="M", duty=0.1, seconds=0.6, window=(-0.3, 0.3), observed=None, yes=True,
                power_switch_in_hand=True, count_sign=None, bench_bypass="kth_invalid")
    return argparse.Namespace(**{**base, **kw})


def refused(**kw) -> str:
    with pytest.raises(bringup.Refused) as e:
        bringup._check_commission_args(args(**kw))
    return str(e.value)


def test_kth_invalid_takes_a_source_none_duty_run_only():
    ask = bringup._bench_ask(args())
    assert ask.source == 0 and "kth_invalid" in ask.names
    assert bl.bench_refusal(ask) is None
    assert bringup._bench_ask(args(axis="H", window=(0.0, 0.2))).names == ("kth_invalid",)
    for kw in (dict(stop_kth_turns=0.25), dict(stop_turns=0.25), dict(stop_counts=100), dict(kth_measure=True),
               dict(measure=True), dict(hold="here", duty=0.15, seconds=2.0)):
        why = refused(**kw)
        assert "needs its KTH" in why and "a plain duty run" in why, (kw, why)  # what still works is said
    assert "M or H" in refused(axis="L", window=None)


def test_the_verdict_expects_the_bypassed_reports_only():
    inv = FaultFlag.STEER_SENSOR_INVALID
    assert bs.unexpected_faults(inv, 2, ()) == ("STEER_SENSOR_INVALID",)
    assert bs.unexpected_faults(inv, 2, ("kth_invalid",)) == ()
    # the range bit is not the invalid bit's
    assert bs.unexpected_faults(FaultFlag.STEER_OUT_OF_RANGE, 2, ("kth_invalid",)) == ("STEER_OUT_OF_RANGE",)
    # the stopping side stays counted
    assert "CURRENT_SENSE_INVALID" in bs.unexpected_faults(FaultFlag.CURRENT_SENSE_INVALID, 2, ("kth_invalid",))
    # the host bypass: only that wheel's own bit (bringup.ignored_bits picks it)
    stuck_l = bl.ignored_bits(("enc_stuck",), 0)
    assert bs.unexpected_faults(FaultFlag.ENCODER_STUCK_L, 0, (), host_ignore=stuck_l) == ()
    assert bs.unexpected_faults(FaultFlag.ENCODER_STUCK_R, 0, (), host_ignore=stuck_l) == ("ENCODER_STUCK_R",)
    assert bs.unexpected_faults(FaultFlag.ENCODER_POLARITY_L, 0, (), host_ignore=stuck_l) == ("ENCODER_POLARITY_L",)


def session(names=("kth_invalid",), axis=2, window=(-0.3, 0.3)):
    s = bringup.CommissionSession.__new__(bringup.CommissionSession)
    s.axis, s.window, s.sensorless, s.ignore = axis, window, False, FaultFlag(0)
    s.bench = bl.BenchAsk(axis, tuple(names), None, None)
    return s


def state(v):
    return SimpleNamespace(steering_rad=v, lift_m=v, fault_flags=FaultFlag(0))


def test_the_drive_time_window_skips_an_invalid_sample_under_the_bypass_only():
    on, off = session(), session(names=())
    assert on.early_stop(state(NAN), FaultFlag(0)) is None
    assert off.early_stop(state(NAN), FaultFlag(0)) == "window"
    assert on.early_stop(state(0.3), FaultFlag(0)) is None  # inclusive at drive time
    assert on.early_stop(state(0.31), FaultFlag(0)) == "window"  # a valid value outside still stops


def test_a_record_failure_closes_the_send_gate():
    rec = SimpleNamespace(record_errors=0)
    host = SimpleNamespace(auth_epoch=1)
    holder = {"host": host, "cancelled": False, "hold_until_ns": None, "bench": rec, "record_errors0": 0}
    wrote = []
    nonzero = SimpleNamespace(kind="COMMISSION", nonzero=True, generation=1, expires_ns=None)
    zero = SimpleNamespace(kind="COMMISSION", nonzero=False, generation=1, expires_ns=None)
    assert bringup._cli_gate(holder, nonzero, lambda: wrote.append("nz"))
    rec.record_errors = 1  # a row that could not be written, in the same cycle as a pending non-zero
    assert not bringup._cli_gate(holder, nonzero, lambda: wrote.append("nz2"))
    assert holder["cancelled"]
    assert bringup._cli_gate(holder, zero, lambda: wrote.append("z"))  # the zeros and the DISARM still go
    assert wrote == ["nz", "z"]


def test_the_final_result_reads_the_latch():
    s = SimpleNamespace(run_id=7)
    m = dict(valid=True, reason=None, measured_sign="pos", duty_e4=1000, duty_sign_in_build=1, measured_delta=0.095,
             value={"start": 0.0, "end": 0.095, "min": 0.0, "max": 0.095})
    seen = {"confirmed": True, "run_id": 7, "run_flags": int(BenchRunFlag.RES_KTH_INVALID_SEEN)}
    r = {"result": "ok", "metrics": dict(m)}
    bringup._kth_invalid_result(r, seen, s)
    assert r["kth_invalid_seen"] is True and r["result"] == "invalid_measurement"
    assert r["metrics"]["valid"] is False and r["metrics"]["measured_sign"] == "invalid"
    assert r["metrics"]["measured_delta"] is None and r["metrics"]["value"] is None  # no figure at all (impl r1 P2-2)
    r = {"result": "ok", "metrics": dict(m)}
    bringup._kth_invalid_result(r, {"confirmed": True, "run_id": 7, "run_flags": 0}, s)
    assert r["kth_invalid_seen"] is False and r["result"] == "ok"  # not seen in the window, not proven valid
    r = {"result": "ok", "metrics": dict(m)}
    bringup._kth_invalid_result(r, {"confirmed": False}, s)
    assert r["kth_invalid_seen"] is None  # the result pair lost: unconfirmed
    r = {"result": "ok", "metrics": dict(m)}
    bringup._kth_invalid_result(r, {"confirmed": True, "run_id": 6, "run_flags": 0x80}, s)
    assert r["kth_invalid_seen"] is None  # another run's result is not this one's
