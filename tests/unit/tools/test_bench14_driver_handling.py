"""bench14 (user and lead 2026-11-30): a run's driver handling -- TSD retry or latch, OCP latch or retry and the output
slew rate -- carried in BENCH_SET.drv_cfg, and the heat test's summary of a run."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import bench_console as bc  # noqa: E402
import bringup  # noqa: E402

from forklift_core.mcu_link.messages import BenchStop  # noqa: E402
from forklift_core.plant import bench_limits as bl  # noqa: E402

BASE = {"axis": "L", "seconds": 1.0, "power_switch_in_hand": True}


def ask(**kw):
    return bc.parse_run({**BASE, **kw})


def refused(**kw) -> str:
    with pytest.raises(bc.Refused) as exc:
        ask(**kw)
    return str(exc.value)


def test_drv_cfg_packs_tsd_ocp_and_the_slew():
    assert bl.BenchAsk(0, (), None, None).drv_cfg == 2 << 2  # TSD retry, OCP latch, 6.7 V/us
    assert bl.BenchAsk(0, (), None, None, tsd="latch", ocp="retry", slew=17.0).drv_cfg == 0x03
    assert bl.BenchAsk(0, (), None, None, slew=1.2).drv_cfg == 1 << 2
    assert bl.BenchAsk(0, (), None, None, tsd="latch", slew=11.4).drv_cfg == 0x01 | 3 << 2
    assert bl.SLEW_DEFAULT == 6.7 and set(bl.SLEW_CODES) == {1.2, 6.7, 11.4, 17.0}
    assert int(BenchStop.TSD_LATCHED) == 13 and int(BenchStop.OCP_LATCHED) == 14


def test_the_console_takes_the_three_choices_and_defaults_them():
    a = ask(duty=0.1)
    assert (a.bench.tsd, a.bench.ocp, a.bench.slew) == ("retry", "latch", 6.7)
    b = ask(duty=0.1, tsd="latch", ocp="retry", slew=1.2)
    assert (b.bench.tsd, b.bench.ocp, b.bench.slew) == ("latch", "retry", 1.2) and b.bench.drv_cfg == 0x03 | 1 << 2
    h = ask(axis="M", mode="hold", seconds=5.0, hold={"target": "here"}, tsd="latch", slew=17)
    assert h.kind == "hold" and h.bench.drv_cfg == 0x01  # a hold carries them too
    assert "tsd" in refused(duty=0.1, tsd="off")
    assert "ocp" in refused(duty=0.1, ocp=1)
    assert "slew" in refused(duty=0.1, slew=5.0)
    assert "slew" in refused(duty=0.1, slew="fast")


def test_the_cli_refuses_an_unknown_choice(capsys):
    for bad in (["--tsd", "off"], ["--ocp", "never"], ["--slew", "5"]):
        with pytest.raises(SystemExit) as exc:
            bringup.main(["commission", "--axis", "L", "--duty", "0.1", "--seconds", "1", *bad])
        assert exc.value.code == 2  # argparse's choices, before anything is opened
    assert "invalid choice" in capsys.readouterr().err


def _row(t_ms, mode, duty, ma, status, axis=2):
    duties, cur, st = [0, 0, 0, 0], [0, 0, 0, 0], [0xC0] * 4
    duties[axis], cur[axis], st[axis] = duty, ma, status
    return {"mode": mode, "mcu_time_us": t_ms * 1000, "duty_e4": duties, "current_ma": cur, "driver_status": st}


def test_the_heat_summary_times_the_first_fault_and_averages_before_it():
    rows = [_row(0, "DISARMED", 0, 0, 0xC0), _row(10, "ARMED", 0, 0, 0xC0)]
    rows += [_row(20 + 10 * i, "ARMED", 1500, 2000 + 100 * (i % 2), 0xC0) for i in range(10)]  # 20..110 ms
    rows += [_row(120 + 10 * i, "ARMED", 1500, 300, 0xE2) for i in range(5)]  # TSD from 120 ms
    rows += [_row(170, "STOPPING", 0, 0, 0xE2)]
    h = bl.heat_summary(rows, 2)
    assert h["first_fault_s"] == 0.1 and h["first_status"] == 0xE2  # 120 - 20 ms
    assert h["mean_ma"] == 2050 and h["max_ma"] == 2100
    assert h["tsd_share"] == round(6 / 16, 3) and h["driven_s"] == 0.14  # ARMED and STOPPING from the first drive
    calm = bl.heat_summary(rows[:12], 2)
    assert calm["first_fault_s"] is None and calm["tsd_share"] == 0.0 and calm["max_ma"] == 2100
    assert bl.heat_summary([_row(0, "ARMED", 0, 0, 0xC0)], 2) is None  # never driven


def test_a_latch_status_arriving_with_the_stopping_still_counts_as_the_first_fault():
    """Codex bench14 P2: the MCU stops the run in the tick the latched status arrives, so the 0xE2 is first seen on a
    STOPPING sample."""
    rows = [_row(10 * i, "ARMED", 1500, 2000, 0xC0) for i in range(1, 11)] + [_row(110, "STOPPING", 0, 50, 0xE2)]
    h = bl.heat_summary(rows, 2)
    assert h["first_fault_s"] == 0.1 and h["first_status"] == 0xE2 and h["mean_ma"] == 2000


def test_an_explicit_driver_choice_makes_a_bench_ask_and_the_defaults_fill_the_rest():
    """Codex bench14 P1: --tsd/--ocp/--slew alone are bench arguments (never silently dropped)."""
    import argparse
    ns = argparse.Namespace(tsd="latch", ocp=None, slew=None)
    assert bringup._bench_args_given(ns)
    assert bringup._drv_choices(ns) == {"tsd": "latch", "ocp": "latch", "slew": 6.7}
    assert not bringup._bench_args_given(argparse.Namespace(tsd=None, ocp=None, slew=None))
    assert bringup._drv_choices(argparse.Namespace(tsd=None, ocp="retry", slew=17.0))["slew"] == 17.0


def test_the_bench_host_rides_through_a_short_pause_and_the_others_keep_theirs():
    """gui_1130y/hold_M_20261130_233558: a 67 ms pause of the Jetson's process ended a hold (60 ms validity, 50 ms
    stale). The bench host: 140 ms validity under the board's 150 ms timeout, 120 ms stale; the rest unchanged."""
    assert (bringup.BENCH_HOST_CFG.cap_ms, bringup.BENCH_HOST_CFG.state_max_age_s) == (140, 0.12)
    assert bringup.BENCH_HOST_CFG.cap_ms < 150 and bringup.BENCH_HOST_CFG.zero_valid_ms <= 150
    assert (bringup.COMMISSION_HOST_CFG.cap_ms, bringup.COMMISSION_HOST_CFG.state_max_age_s) == (60, 0.05)
    assert (bringup.HOST_CFG.cap_ms, bringup.HOST_CFG.state_max_age_s) == (150, 0.05)
