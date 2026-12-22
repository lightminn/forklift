"""The bench console's MT runs (plan 4.5 A1c-3) against the firmware core as the bench8 image on the fake board
(``mcu_model --bench 1``, pty): a wheel's distance in counts and in motor shaft turns, its MT hold, a plain duty run
keeping its B1 meaning, a lost wheel refusing its MT arming, the units and the rest unchanged at 100 Hz. The model's
encoder is synthetic: real MT is not fitted, every result here is 'MT signal unverified'."""

import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))
import bench_console  # noqa: E402,F401 -- the console under test (through the rig)
from test_bench_console_hil import Browser, Model, PtyDevice, record_rows, rig, written_kinds  # noqa: E402,F401
from test_bringup_tool import mcu_model  # noqa: E402,F401

L = dict(axis="L", power_switch_in_hand=True)


def test_an_l_distance_in_counts_stops_at_its_counts_and_rests_unchanged(rig):  # noqa: F811
    c, b, run_until = rig()
    b.send("bench_run", **L, duty=0.1, seconds=1.0, stop={"counts": 2000}, count_sign=1, source="mt")
    assert run_until(lambda: b.results, 8.0), b.replies
    res = b.results[-1]
    assert res["kind"] == "distance" and res["stop_reason"] == "distance_reached", res
    assert res["distance"]["result"] == "reached" and res["distance"]["stop_counts"] == 2000, res
    assert res["verdict"]["run_cleanup"]["ok"], res
    assert res["bench_set"]["source"] == 2 and res["source"] == "mt", res
    # the wheel's units and whether they are measured are config/real/vehicle.yaml's own words for that side: measured
    # since 2026-12-21, when the user fixed the gear ratio at 100 (a taped run and the wheel's size). It says nothing of
    # the model's encoder, so the run is an unverified signal all the same
    left = yaml.safe_load((REPO / "config" / "real" / "vehicle.yaml").read_text())["wheel_counts"]["left"]
    assert left["provenance"] == {"source": "user_confirmed_2026-12-21", "measured": True, "until": "none"}
    assert (res["units"]["motor_cpr"], res["units"]["gear_ratio"], res["units"]["measured"]) == (
        left["motor_counts_per_rev"], left["gear_ratio"], left["provenance"]["measured"]), res
    assert "mt_signal_unverified" in res["advisories"] and res["range_mark"] == "not_applicable"
    assert res["rest"]["result"] == "unchanged_at_100hz", res["rest"]  # 1.0 s window; never "settled" for MT
    rows = record_rows(res)
    req = next(r for r in rows if r["t"] == "request")
    assert req["source_wire"] == "mt" and "mt_signal_unverified" in req["advisories"]


def test_an_r_distance_in_motor_shaft_turns_backwards(rig):  # noqa: F811
    c, b, run_until = rig()
    b.send("bench_run", axis="R", power_switch_in_hand=True, duty=-0.1, seconds=1.0, stop={"turns": 0.4},
           count_sign=1)  # the wheel's default source is MT
    assert run_until(lambda: b.results, 8.0), b.replies
    res = b.results[-1]
    # 0.4 motor shaft turn x 4096 = 1638 counts, signed by the duty
    assert res["bench_set"]["stop_counts"] == -1638 and res["axis"] == "R", res
    assert res["stop_reason"] == "distance_reached" and res["distance"]["result"] == "reached", res


def test_an_mt_hold_carries_its_source_and_cpr_and_a_still_wheel_is_held(rig):  # noqa: F811
    c, b, run_until = rig()
    b.send("bench_run", **L, mode="hold", seconds=1.3, count_sign=1, hold={"target": "here"})
    assert run_until(lambda: b.results, 8.0), b.replies
    res = b.results[-1]
    assert res["kind"] == "hold" and res["verdict"]["run_cleanup"]["ok"], res
    st = res["hold"]["settings"]
    assert (st["source"], st["cpr"], st["target"]) == (2, 4096, "here"), st
    assert "BENCH_HOLD" in written_kinds(c)
    v2 = res["hold"]["verdict"]
    # a still wheel under here: no qualified progress, no MT evidence -- held, with what was seen (decision 8)
    assert v2["result"] == "held" and v2["why"] == ["mt_evidence_age"] and "inside_s" in v2, v2


def test_a_moving_rel_hold_reports_its_evidence(rig):  # noqa: F811
    c, b, run_until = rig()
    b.send("bench_run", **L, mode="hold", seconds=1.45, count_sign=1, hold={"target": "rel:600"})
    assert run_until(lambda: b.results, 8.0), b.replies
    res = b.results[-1]
    v2 = res["hold"]["verdict"]
    assert res["hold"]["settings"]["target"] == "rel:600" and res["verdict"]["run_cleanup"]["ok"], res
    # moved, then still: held by the evidence age with the time inside, or met when the last progress is within 1 s
    assert v2["result"] in ("held", "met", "unmet"), v2
    if v2["result"] == "held":
        assert v2["why"] == ["mt_evidence_age"] and v2["inside_s"] > 0.3, v2


def test_a_plain_duty_run_on_a_wheel_keeps_its_b1_meaning(rig):  # noqa: F811
    c, b, run_until = rig()
    b.send("bench_run", **L, duty=0.1, seconds=0.6, source="mt")
    assert run_until(lambda: b.results, 6.0), b.replies
    res = b.results[-1]
    assert res["kind"] == "duty" and res["bench_set"]["source"] == 0 and "rest" not in res, res
    assert res["source"] == "none" and res["units"] is None and res["verdict"]["run_cleanup"]["ok"], res


def test_an_mt_request_on_steering_or_kth_on_a_wheel_arms_nothing(rig):  # noqa: F811
    c, b, run_until = rig()
    for kw in (dict(axis="M", bypass=["steer_range"], duty=0.2, seconds=1.0, stop={"counts": 100}, count_sign=1,
                    source="mt"),
               dict(axis="L", duty=0.1, seconds=1.0, stop={"counts": 100}, count_sign=1, source="kth"),
               dict(axis="L", mode="hold", seconds=1.3, count_sign=1, hold={"target": "zero"})):
        rid = b.send("bench_run", power_switch_in_hand=True, **kw)
        assert run_until(lambda: rid in b.replies, 2.0)
        assert b.replies[rid]["t"] == "reject", (kw, b.replies[rid])
    assert "BENCH_ARM" not in written_kinds(c) and not b.results


def test_a_wheel_lost_from_boot_refuses_its_mt_arming(rig):  # noqa: F811
    """The model's L reads fail from the start: past 20 ms the wheel is lost (reported only) and its MT arming is
    refused (plan 4.5 decision 4); L is never driven."""
    c, b, run_until = rig("--encoder-read-fail", "0:0:1000000")
    b.send("bench_run", **L, duty=0.1, seconds=1.0, measure=True, count_sign=1)
    assert run_until(lambda: b.results, 8.0), b.replies
    res = b.results[-1]
    assert not res["verdict"]["run_cleanup"]["ok"], res
    rows = record_rows(res)
    assert not [r for r in rows if r["t"] == "written" and r.get("kind") == "COMMISSION" and r.get("duty_e4")], res
    assert not [r for r in rows if r["t"] == "state" and r["duty_e4"][0]]  # L never driven
