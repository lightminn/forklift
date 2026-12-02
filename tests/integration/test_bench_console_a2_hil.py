"""The bench console's second bypasses (plan 4.6 A2-2) against the firmware core as the bench9 image on the fake board
(``mcu_model --bench 1``, pty): a steering duty run that drives with its KTH gone, the result's latch, the host's
wheel encoder bypass in the early stop, the stream and verdict 1, and the runs these bypasses do not take."""

import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))
import bench_console  # noqa: E402,F401 -- the console under test (through the rig)
from test_bench_console_hil import Browser, Model, PtyDevice, record_rows, rig, written_kinds  # noqa: E402,F401
from test_bringup_tool import mcu_model  # noqa: E402,F401

M = dict(axis="M", duty=0.1, seconds=1.0, window=[-0.3, 0.3], power_switch_in_hand=True)
L = dict(axis="L", duty=0.1, seconds=0.8, power_switch_in_hand=True)
FROZEN_L = ("--encoder-frozen", "0", "--encoder-test-thresholds", "1")


def test_an_m_duty_run_drives_with_its_kth_gone(rig):  # noqa: F811
    c, b, run_until = rig("--kth-invalid-at-ms", "M:0")
    b.send("bench_run", **M, bypass=["kth_invalid"])
    assert run_until(lambda: b.results, 8.0), b.replies
    res = b.results[-1]
    assert res["kind"] == "duty" and res["stop_reason"] == "end_zero" and res["verdict"]["run_cleanup"]["ok"], res
    assert "kth_invalid" in res["bench_set"]["bypass"] and res["kth_invalid_seen"] is True, res
    assert "kth_invalid_bypassed" in res["advisories"]
    rows = record_rows(res)
    req = next(r for r in rows if r["t"] == "request")
    assert req["advice"], req  # plan 0.2: the motor-detach advice, recorded


def test_without_the_bit_the_invalid_axis_never_arms(rig):  # noqa: F811
    c, b, run_until = rig("--kth-invalid-at-ms", "M:0")
    b.send("bench_run", **M, checks_on=["kth_invalid"])  # kept on: the bench default turns it off (2026-11-30)
    assert run_until(lambda: b.results or any(r.get("t") == "reject" for r in b.replies.values()), 6.0), b.replies
    assert "BENCH_ARM" not in written_kinds(c)


def test_the_host_encoder_bypass_leaves_its_kind_out_of_the_early_stop(rig):  # noqa: F811
    c, b, run_until = rig(*FROZEN_L)
    b.send("bench_run", **L, bypass=["enc_stuck"])
    seen_host, samples, phases = [], [], []

    def watch():
        msg = c.state_message(time.monotonic_ns())
        if msg["run"] is not None and c.run is not None:
            # each sample against the run's own state: shown exactly while it drives with a non-zero written
            applied = msg["run"]["phase"] == "drive" and c.run.nonzero_written
            samples.append((tuple(msg["run"]["bypass_host"]), applied))
            phases.append((msg["run"]["phase"], c.run.nonzero_written))
            if msg["run"]["phase"] == "drive":
                seen_host.append(tuple(msg["run"]["bypass_host"]))
        return bool(b.results)

    assert run_until(watch, 8.0), b.replies
    res = b.results[-1]
    assert res["stop_reason"] == "end_zero" and res["verdict"]["run_cleanup"]["ok"], res
    assert res["bypass_host"] == ["enc_stuck"] and "enc_stuck" not in res["bypass_mcu"], res  # never a SET bit
    # shown once applied (from the first non-zero written, A2-2 r1 P3), empty before, never anything else
    assert ("enc_stuck",) in seen_host and set(seen_host) <= {(), ("enc_stuck",)}, seen_host
    first = seen_host.index(("enc_stuck",))
    assert all(h == () for h in seen_host[:first]), seen_host
    assert all(h == (("enc_stuck",) if applied else ()) for h, applied in samples), samples
    assert any(applied for _h, applied in samples), samples
    # a drive sample before the first non-zero was written: the case the stream once got wrong (A2-2 r1 P3)
    assert any(ph == "drive" and not nz for ph, nz in phases), phases


def test_without_it_the_frozen_wheel_stops_early_and_fails_verdict_1(rig):  # noqa: F811
    c, b, run_until = rig(*FROZEN_L)
    b.send("bench_run", **L, checks_on=["enc_stuck", "enc_polarity"])  # kept on (the bench default leaves them out)
    assert run_until(lambda: b.results, 8.0), b.replies
    res = b.results[-1]
    assert res["aborted"] == "encoder_bit" and not res["verdict"]["run_cleanup"]["ok"], res  # the early stop itself


def test_the_bypasses_never_go_with_a_feedback_run(rig):  # noqa: F811
    c, b, run_until = rig()
    # enc_stuck by hand on an MT feedback run is allowed since 5a624c86 (lead 2026-12-02); the board's bypasses stay out
    for kw in (dict(**M, bypass=["kth_invalid"], stop={"counts": 100}, count_sign=1),
               dict(**L, bypass=["kth_invalid"])):
        rid = b.send("bench_run", **kw)
        assert run_until(lambda: rid in b.replies, 2.0)
        assert b.replies[rid]["t"] == "reject", (kw, b.replies[rid])
    assert "BENCH_ARM" not in written_kinds(c) and not b.results
