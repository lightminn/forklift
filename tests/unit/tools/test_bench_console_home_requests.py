"""The bench console's lift homing request (2026-12-03): H only, a KTH measuring duty run on the wire, the home's own
cap and current limit, every setting optional."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import bench_console as bc  # noqa: E402
from forklift_core.plant import bench_home as bh  # noqa: E402
from forklift_core.plant import bench_limits as bl  # noqa: E402

BASE = {"axis": "H", "mode": "home", "power_switch_in_hand": True}


def ask(**kw):
    return bc.parse_run({**BASE, **kw})


def refused(**kw) -> str:
    with pytest.raises(bc.Refused) as exc:
        ask(**kw)
    return str(exc.value)


def test_a_bare_homing_takes_every_default():
    a = ask()
    assert a.kind == "home" and a.source_wire == "kth" and a.bench.source == bl.KTH_SOURCE
    assert a.bench.stop_counts == 0 and a.ramp_s == 0.0
    assert a.run.seconds == bh.SECONDS_DEFAULT and a.run.duty == pytest.approx(-bh.CAP_DEFAULT)
    assert bl.run_ilim_a(a.bench) == pytest.approx(bh.ILIM_DEFAULT_A)
    assert a.home.record() == bh.HomeSettings().record()
    assert a.range_mark is None


def test_the_home_settings_are_read():
    a = ask(seconds=20, count_sign=-1, home={"down_sign": 1, "cap": 0.08, "ilim": 2.0, "rps": 1.5, "still_s": 0.5,
                                             "still_counts": 4, "backoff_turns": 1.0, "bottom_a": 0.6, "kp": 0.004,
                                             "ki": 0.03})
    h = a.home
    assert (h.down_sign, h.count_sign, h.cap, h.ilim_a, h.rps, h.still_s, h.still_counts, h.backoff_counts,
            h.bottom_a, h.kp, h.ki) == (1, -1, 0.08, 2.0, 1.5, 0.5, 4, 4096, 0.6, 0.004, 0.03)
    assert a.run.duty == pytest.approx(0.08) and a.run.seconds == 20
    assert bl.run_ilim_a(a.bench) == pytest.approx(2.0)


@pytest.mark.parametrize("kw, word", [
    ({"axis": "M"}, "lift"), ({"axis": "L"}, "lift"), ({"stop": {"turns": 1}}, "lift"), ({"measure": True}, "lift"),
    ({"speed": {"rps": 1}}, "lift"), ({"duty": 0.1}, "home.cap"), ({"run_ilim": 1.0}, "home.ilim"),
    ({"home": {"cap": 0.5}}, "cap"), ({"home": {"down_sign": 0}}, "down_sign"), ({"home": {"down_sign": True}}, "whole"),
    ({"home": {"ilim": "x"}}, "finite"), ({"home": {"bogus": 1}}, "unknown"), ({"home": []}, "object"),
    ({"count_sign": 2}, "count_sign"), ({"source": "none"}, "source"),
])
def test_what_a_homing_refuses(kw, word):
    assert word in refused(**kw)


def test_the_send_gate_reads_a_commissions_sign_from_its_bytes():
    from forklift_core.mcu_link.messages import Commission, encode
    from forklift_core.plant.mcu_host import Outgoing

    def out(e4):
        return Outgoing("COMMISSION", 7, encode(Commission(3, e4, 100, 1, 1, 0), 7), None, 0, e4 != 0)

    assert [bc.BenchConsole._duty_sign(out(e4)) for e4 in (1, -1, 600, 0)] == [1, -1, 1, 0]
