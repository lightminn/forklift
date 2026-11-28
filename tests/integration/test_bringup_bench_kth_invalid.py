"""The KTH-invalid bypass end to end on the fake board (``mcu_model --bench 1``, the bench9 image; bench console plan
4.6 A2): a steering or lift duty run that drives with its KTH gone, the result's latch, the advisories, the runs it
does not take, a declared-absent axis, and the host encoder bypass in verdict 1."""
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))

import bringup  # noqa: E402
from test_bringup_commission_tool import args, kinds_written, model  # noqa: E402,F401
from test_bringup_tool import mcu_model  # noqa: E402,F401

M = dict(axis="M", duty=0.1, seconds=1.0, window=(-0.3, 0.3), observed="none")


def rows(b):
    return [json.loads(x) for x in b.out.getvalue().splitlines()]


def nonzero_sent(b, axis):
    return [m for k, _t, m in b.written.values() if k == "COMMISSION" and m.axis == axis and m.duty_e4]


def test_an_m_duty_run_drives_with_its_kth_gone_from_the_start(model):  # noqa: F811
    b = model("--bench", "1", "--kth-invalid-at-ms", "M:0")
    res = bringup.execute(args(**M, bench_bypass="kth_invalid"), b)
    br = res["bench_result"]
    assert br["stop_reason"] == "end_zero" and br["result_bypass"] == ["kth_invalid"], res
    assert res["verdict1"]["ok"], res["verdict1"]
    # run and cleanup ok, no position measurement: two fields (plan 4.6 decision 5)
    assert res["kth_invalid_seen"] is True and res["result"] == "invalid_measurement", res
    assert nonzero_sent(b, 2)
    adv = [r["advisory"] for r in rows(b) if r["t"] == "bench_advisory"]
    assert "kth_invalid_bypassed" in adv and "lift_load_holding_premise" not in adv
    assert any(r["t"] == "window_skipped" for r in rows(b))  # the NaN at the preflight, recorded
    assert res["advisories"] == ["kth_invalid_bypassed"]  # on the result too (impl r1 P3)
    assert any(r["t"] == "bench_pair" and r["mcu_bypass"] == 4 for r in rows(b))  # its pairs recorded


def test_without_the_bit_the_same_run_never_drives(model):  # noqa: F811
    b = model("--bench", "1", "--kth-invalid-at-ms", "M:0")
    res = bringup.execute(args(**{**M, "seconds": 0.2}), b)  # no bench option: M keeps its 0.2 s
    assert res["result"] == "refused" and "window" in res["why"], res  # the NaN fails the preflight window
    assert not nonzero_sent(b, 2)


def test_lift_range_alone_arms_and_its_refused_zero_sends_no_drive(model):  # noqa: F811
    """H invalid from the start with only lift_range: no window is asked, the ARM is taken, H(0) is refused
    sensor_invalid -- the readiness rule ends the run with no non-zero (plan 4.6 decision 8)."""
    b = model("--bench", "1", "--kth-invalid-at-ms", "H:0")
    res = bringup.execute(args(axis="H", duty=0.1, seconds=1.0, window=None, observed="none",
                               bench_bypass="lift_range"), b)
    assert "BENCH_ARM" in kinds_written(b), res
    assert not nonzero_sent(b, 3), res
    assert "aborted:rejected_sensor_invalid" in res["verdict1"]["why"], res["verdict1"]  # its zero refused


def test_an_h_run_says_the_load_holding_premise(model):  # noqa: F811
    b = model("--bench", "1", "--kth-invalid-at-ms", "H:0")
    res = bringup.execute(args(axis="H", duty=0.1, seconds=1.0, window=(-0.01, 0.2), observed="none",
                               bench_bypass="kth_invalid"), b)
    assert res["bench_result"]["stop_reason"] == "end_zero", res
    adv = [r["advisory"] for r in rows(b) if r["t"] == "bench_advisory"]
    assert {"kth_invalid_bypassed", "lift_load_holding_premise"} <= set(adv)


def test_invalid_mid_run_is_latched_and_driven_through(model):  # noqa: F811
    b = model("--bench", "1", "--kth-invalid-armed", "M:600:150")
    res = bringup.execute(args(**M, bench_bypass="kth_invalid"), b)
    assert res["bench_result"]["stop_reason"] == "end_zero" and res["verdict1"]["ok"], res
    assert res["kth_invalid_seen"] is True, res


def test_a_valid_run_with_the_bit_sees_nothing(model):  # noqa: F811
    b = model("--bench", "1")
    res = bringup.execute(args(**M, bench_bypass="kth_invalid"), b)
    assert res["verdict1"]["ok"] and res["kth_invalid_seen"] is False, res  # not seen: not proven valid either


def test_a_declared_absent_axis_is_refused_on_the_bench_image(model):  # noqa: F811
    for kw in (dict(**M, bench_bypass="kth_invalid", absent=["steer"]),
               dict(axis="L", duty=0.1, seconds=0.6, observed="none", absent=["wheels"]),  # no bench option at all
               dict(axis="L", duty=0.1, seconds=0.6, observed="none", absent=["wheels"], bypass="enc_stuck")):
        b = model("--bench", "1")
        res = bringup.execute(args(**kw), b)
        assert res["result"] == "refused" and "absent" in res["why"], (kw, res)
        assert "BENCH_SET" not in kinds_written(b) and "BENCH_ARM" not in kinds_written(b)


def test_the_host_encoder_bypass_reaches_verdict_1(model):  # noqa: F811
    """A frozen L encoder latches ENCODER_STUCK_L; with --bypass enc_stuck the tool does not stop early and verdict 1
    does not count that bit (plan 4.6 decision 5, Codex A2 plan r1 P2-4)."""
    b = model("--bench", "1", "--encoder-frozen", "0", "--encoder-test-thresholds", "1")
    res = bringup.execute(args(axis="L", duty=0.1, seconds=0.8, observed="none", bypass="enc_stuck"), b)
    assert res["stop"] == "time", res
    assert res["verdict1"]["ok"], res["verdict1"]
    assert "ENCODER_STUCK_L" in res["faults_seen"]  # still reported
    b = model("--bench", "1", "--encoder-frozen", "0", "--encoder-test-thresholds", "1")
    res = bringup.execute(args(axis="L", duty=0.1, seconds=0.8, observed="none"), b)
    assert res["stop"] == "encoder_bit" and not res["verdict1"]["ok"], res  # without it: the early stop fails verdict 1


def test_duty_disarm_takes_the_readiness_rule_on_the_bench_image(model, monkeypatch):  # noqa: F811
    """Its own entry point (run_duty_disarm) waits for the selected axis's readiness zero too (plan 4.6 decision 8,
    Codex A2 plan r2 P2-3): R's readiness zero never goes out (its hold is skipped here), so only the arming's L(0)
    was accepted -- that zero is another axis's and is not taken for R's (impl r1 P3): no non-zero on R."""
    from test_bringup_commission_tool import _typed, dargs

    real = bringup.CommissionSession.hold_duty

    def no_ready_zero(self, duty_e4, seconds, *a, **k):
        if duty_e4 == 0 and self.b.phase == "pre_zero":
            self.b.run_until(lambda: False, seconds)  # the time passes, no R(0) is sent
            return None
        return real(self, duty_e4, seconds, *a, **k)

    monkeypatch.setattr(bringup.CommissionSession, "hold_duty", no_ready_zero)
    _typed(monkeypatch)
    b = model("--bench", "1")
    res = bringup.execute(dargs(axis="R", synthetic=False), b)
    assert res["result"] == "aborted", res
    assert not nonzero_sent(b, 1)
    assert any(r["t"] == "prep_zero_last" and r["seq"] is None and not r["accepted"] for r in rows(b))


class _FullDisk:
    """A record whose writes buffer fine and whose flush fails, as a full disk does (A2 plan r3 P2-2)."""

    def __init__(self):
        self.rows = []

    def write(self, s):
        self.rows.append(s)

    def flush(self):
        raise OSError(28, "No space left on device")

    def getvalue(self):
        return "".join(self.rows)


def test_a_bypassed_run_arms_only_with_its_record_on_disk(model):  # noqa: F811
    b = model("--bench", "1")
    b.out = _FullDisk()
    res = bringup.execute(args(**M, bench_bypass="kth_invalid"), b)
    assert res["result"] == "refused" and "record" in res["why"], res
    assert "BENCH_SET" not in kinds_written(b) and "BENCH_ARM" not in kinds_written(b)
