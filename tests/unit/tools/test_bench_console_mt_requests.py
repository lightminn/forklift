"""The bench console's MT requests (bench console plan 4.5 A1c-3, decision 11): a wheel's distance in counts or motor
shaft turns, its measuring run and its hold, the source pairs, the explicit sign, the B1 compatibility of a plain duty
request, the MT advisories and the units in the ask."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import bench_console as bc  # noqa: E402

BASE = {"axis": "L", "seconds": 1.0, "power_switch_in_hand": True}


def ask(**kw):
    return bc.parse_run({**BASE, **kw})


def refused(**kw) -> str:
    with pytest.raises(bc.Refused) as exc:
        ask(**kw)
    return str(exc.value)


def test_an_mt_distance_in_counts_and_in_motor_turns():
    a = ask(duty=0.1, stop={"counts": 2000}, count_sign=1, source="mt")
    assert a.kind == "distance" and a.source_wire == "mt" and a.bench.source == 2 and a.bench.stop_counts == 2000
    assert a.bench.units["motor_cpr"] == 4096 and a.range_mark == "not_applicable"  # no checked range for MT
    assert "mt_signal_unverified" in a.advisories
    b = ask(axis="R", duty=-0.1, stop={"turns": 0.5}, count_sign=1)  # the wheel's default source is MT
    assert b.bench.source == 2 and b.bench.stop_counts == -2048  # half a MOTOR shaft turn, signed by the duty


def test_an_mt_measuring_run_and_hold():
    m = ask(duty=0.1, measure=True, count_sign=-1, source="mt")
    assert m.kind == "measure" and m.bench.source == 2 and m.bench.count_sign == -1
    assert "count_sign_against_board_encoder_sign" in m.advisories
    h = ask(mode="hold", seconds=1.3, count_sign=1, hold={"target": "rel:200"})
    assert h.kind == "hold" and h.bench.source == 2 and (h.bench.hold.source, h.bench.hold.cpr) == (2, 4096)


def test_a_plain_duty_request_on_a_wheel_keeps_its_b1_meaning():
    """No stop, hold or measure: source mt is shown, the wire runs no source (plan 4.5 A1c decision 11)."""
    for source in ("mt", None):
        kw = {} if source is None else {"source": source}
        a = ask(duty=0.1, **kw)
        assert a.kind == "duty" and a.source_wire == "none" and a.bench.source == 0


@pytest.mark.parametrize(("kw", "why"), [
    (dict(duty=0.1, stop={"counts": 2000}, source="mt"), "count_sign"),  # never a default sign
    (dict(duty=0.1, stop={"counts": 2000}, count_sign=1, source="kth"), "source mt on axis L"),
    (dict(duty=0.1, measure=True, count_sign=1, source="none"), "measure: source mt"),
    (dict(mode="hold", seconds=1.3, count_sign=1, hold={"target": "zero"}), "relative"),
    (dict(mode="hold", seconds=1.3, count_sign=1, hold={"target": "abs:100"}), "relative"),
    (dict(duty=0.1, stop={"counts": 0}, count_sign=1), "1 .. 2^31-1"),
    (dict(duty=0.1, stop={"counts": 2000, "turns": 1}, count_sign=1), "stop:"),
])
def test_mt_refusals(kw, why):
    assert why in refused(**kw)


def test_the_welcome_carries_the_wheels_units_for_the_derived_wheel_turn(monkeypatch, tmp_path):
    w = bc.welcome(3, "p", bc.welcome_units())
    assert w["bench_units"]["L"]["motor_cpr"] == 4096 and w["bench_units"]["R"]["counts_per_wheel_rev"] == 327680
    monkeypatch.setattr(bc.bringup, "VEHICLE_YAML", tmp_path / "missing.yaml")
    assert bc.welcome_units() is None  # unreadable: no derived turn on the screen; each run reads its own units
    for text in ("", "wheel_counts: [", "wheel_counts: 3\n"):  # empty, a YAML error, a wrong shape (r1 P2-1)
        (tmp_path / "bad.yaml").write_text(text, encoding="utf-8")
        monkeypatch.setattr(bc.bringup, "VEHICLE_YAML", tmp_path / "bad.yaml")
        assert bc.welcome_units() is None, text
    assert bc.welcome(3, "p")["bench_units"] is None


def test_the_units_the_screen_showed_must_be_the_runs():
    """The page sends the units it derived its wheel turn from; a run whose own read differs is refused, never a stop
    the operator did not see (Codex A1c-3 r1 P2-2). Equal after JSON (80 for 80.0) is the same."""
    shown = bc.welcome_units()["L"]
    a = ask(duty=0.1, stop={"turns": 40}, count_sign=1, units_seen={**shown, "gear_ratio": 80})
    assert a.bench.stop_counts == 40 * 4096
    other = {**shown, "motor_cpr": 8192, "gear_ratio": 40}
    assert "units_changed" in refused(duty=0.1, stop={"turns": 40}, count_sign=1, units_seen=other)
    assert "units_changed" in refused(mode="hold", seconds=1.3, count_sign=1, hold={"target": "here"},
                                      units_seen=other)
    # a plain duty run and a KTH run measure no MT: the field does not matter there
    assert ask(duty=0.1, units_seen=other).kind == "duty"
    # the file changes between the comparison and the run's own read: the run's units are compared too (r3 P2)
    reads = iter([shown, other])
    real = bc.bringup._mt_units

    def flip(axis):
        u = real(axis)
        nxt = next(reads, other)
        return bc.bl.MtUnits(u.side, nxt["motor_cpr"], nxt["gear_ratio"], nxt["counts_per_wheel_rev"], u.measured, u.why)

    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(bc.bringup, "_mt_units", flip)
        assert "units_changed" in refused(duty=0.1, stop={"turns": 40}, count_sign=1, units_seen=shown)
    # a stop that the new CPR makes too small is still named as the units change (Codex A1c-3 r2 P3)
    assert "units_changed" in refused(duty=0.1, stop={"turns": 0.0001}, count_sign=1, units_seen=other)
