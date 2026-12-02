"""The bench console's second bypasses (bench console plan 4.6 A2-2): the KTH-invalid bit on a steering or lift duty
run, the host's wheel encoder bypasses, one bypass list split into the two kinds, and the CLI's own pair rules."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import bench_console as bc  # noqa: E402
from forklift_core.mcu_link.messages import FaultFlag  # noqa: E402

M = {"axis": "M", "duty": 0.1, "seconds": 1.0, "power_switch_in_hand": True, "window": [-0.3, 0.3]}
L = {"axis": "L", "duty": 0.1, "seconds": 0.6, "power_switch_in_hand": True}


def ask(**kw):
    return bc.parse_run(kw)


def refused(**kw) -> str:
    with pytest.raises(bc.Refused) as exc:
        ask(**kw)
    return str(exc.value)


def test_kth_invalid_opens_a_steering_or_lift_duty_run():
    a = ask(**M, bypass=["kth_invalid"])
    assert a.kind == "duty" and "kth_invalid" in a.bench.names and a.host_bypass == ()
    assert "kth_invalid_bypassed" in a.advisories and "lift_load_holding_premise" not in a.advisories
    assert bc.BenchConsole._advice(a)  # plan 0.2: the motor-detach advice
    h = ask(**{**M, "axis": "H", "window": [0.0, 0.2]}, bypass=["kth_invalid"])
    assert {"kth_invalid_bypassed", "lift_load_holding_premise"} <= set(h.advisories)


@pytest.mark.parametrize("kw", [dict(stop={"turns": 0.25}, count_sign=1), dict(stop={"counts": 100}, count_sign=1),
                                dict(measure=True, count_sign=1, source="kth"),
                                dict(mode="hold", count_sign=1, hold={"target": "here"}, seconds=1.4)])
def test_kth_invalid_never_goes_with_a_kth_measured_run(kw):
    why = refused(**{**M, **kw}, bypass=["kth_invalid"])
    assert "needs its KTH" in why and "a plain duty run" in why  # what still works is said (lead 2026-11-29)


def test_kth_invalid_is_not_a_wheel_bit():
    assert "M or H" in refused(**L, bypass=["kth_invalid"])


def test_the_host_encoder_bypass_on_a_wheel():
    a = ask(**L, bypass=["enc_stuck"])
    assert a.host_bypass == ("enc_stuck",) and "enc_stuck" not in a.bench.names  # never a BENCH_SET bit
    assert FaultFlag(a.ignore) == FaultFlag.ENCODER_STUCK_L
    r = ask(**{**L, "axis": "R"}, bypass=["enc_stuck", "enc_polarity"])
    assert FaultFlag(r.ignore) == FaultFlag.ENCODER_STUCK_R | FaultFlag.ENCODER_POLARITY_R
    # an MT measuring run takes it (the MT loss still faults); an MT hold or distance takes the stuck one only
    assert ask(**L, bypass=["enc_stuck"], measure=True, count_sign=1, source="mt").kind == "measure"
    assert "polarity check" in refused(**L, bypass=["enc_polarity"], stop={"counts": 500}, count_sign=1)
    assert ask(**L, bypass=["enc_stuck"], stop={"counts": 500}, count_sign=1).host_bypass == ("enc_stuck",)
    assert "polarity check" in refused(**{**L, "seconds": 1.3, "duty": 0.15}, bypass=["enc_polarity"], mode="hold",
                                       count_sign=1,
                                       hold={"target": "here"})


def test_the_host_bypass_is_a_wheels_and_unknown_names_are_refused():
    assert "wheel" in refused(**M, bypass=["enc_stuck"])
    assert "unknown" in refused(**L, bypass=["overcurrent"])  # the stopping side has no name
