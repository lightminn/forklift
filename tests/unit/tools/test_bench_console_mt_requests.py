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
    assert w["bench_units"]["L"]["motor_cpr"] == 4096 and w["bench_units"]["R"]["counts_per_wheel_rev"] == 409600
    monkeypatch.setattr(bc.bringup, "VEHICLE_YAML", tmp_path / "missing.yaml")
    assert bc.welcome_units() is None  # unreadable: no derived turn on the screen; each run reads its own units
    for text in ("", "wheel_counts: [", "wheel_counts: 3\n"):  # empty, a YAML error, a wrong shape (r1 P2-1)
        (tmp_path / "bad.yaml").write_text(text, encoding="utf-8")
        monkeypatch.setattr(bc.bringup, "VEHICLE_YAML", tmp_path / "bad.yaml")
        assert bc.welcome_units() is None, text
    assert bc.welcome(3, "p")["bench_units"] is None


def test_units_the_screen_showed_that_differ_from_the_runs_are_recorded_never_refused():
    """The page sends the units it derived its wheel turn from; a run whose own read differs goes on its own units with
    the advisory units_changed (user 2026-11-30: no restart asked for). Equal after JSON (100 for 100.0) is the same."""
    shown = bc.welcome_units()["L"]
    a = ask(duty=0.1, stop={"turns": 40}, count_sign=1, units_seen={**shown, "gear_ratio": 100})
    assert a.bench.stop_counts == 40 * 4096
    assert "units_changed" not in a.advisories
    other = {**shown, "motor_cpr": 8192, "gear_ratio": 40}
    assert "units_changed" in ask(duty=0.1, stop={"turns": 40}, count_sign=1, units_seen=other).advisories
    assert "units_changed" in ask(mode="hold", seconds=1.3, count_sign=1, hold={"target": "here"},
                                  units_seen=other).advisories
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
        assert "units_changed" in ask(duty=0.1, stop={"turns": 40}, count_sign=1, units_seen=shown).advisories


def test_no_confirmation_stands_before_a_bench_run():
    """User 2026-11-30: no power-switch, wheels-lifted or VCC box, no retyped large run, no required sign, no required
    window -- only the board's own limits and the stopping side stay."""
    a = ask(duty=0.1, stop={"counts": 100})  # an MT distance without a sign: +1
    assert a.bench.count_sign == 1
    assert ask(duty=0.1, power_switch_in_hand=False).kind == "duty"
    big = ask(duty=0.6, seconds=5.0, power_switch_in_hand=False)  # a large run, nothing ticked, nothing retyped
    assert big.large
    m = ask(axis="M", source="kth", duty=0.12, seconds=1.0)  # steering without a window: ends by time
    assert m.window is None
    assert ask(axis="M", source="kth", duty=0.4, seconds=1.0, bench_duty_max=0.5).kind == "duty"  # above 0.3, no VCC box


def test_the_bench_defaults_turn_every_soft_check_off_and_fill_the_limits():
    """User 2026-11-30: axis, mode, duty or cap, time and target -- every soft check of the run axis is off unless kept
    on (checks_on), and the run axis's BENCH_SET limits follow the run."""
    m = ask(axis="M", source="none", duty=0.12, seconds=2.0)
    assert set(m.bench.names) == {"steer_range", "progress_watch", "kth_zero", "driver_fault", "kth_invalid"}
    assert (m.bench.duty_max, m.bench.time_max_s) == (0.12, 3.0)
    h = ask(axis="M", source="kth", mode="hold", seconds=20.0, hold={"target": "here"}, count_sign=1)
    assert set(h.bench.names) == {"steer_range", "progress_watch", "kth_zero", "driver_fault"}  # no kth_invalid
    assert (h.bench.duty_max, h.bench.time_max_s) == (0.15, 21.0)  # the hold's cap 0.15 by default (the tune)
    kept = ask(axis="M", source="none", duty=0.1, checks_on=["steer_range", "kth_invalid"], window=[-0.5, 0.5])
    assert set(kept.bench.names) == {"progress_watch", "kth_zero", "driver_fault"}
    w = ask(axis="L", duty=0.1, source="none")
    assert set(w.bench.names) == {"progress_watch", "driver_fault", "wheel_jump"}  # bench15
    assert set(w.host_bypass) == {"enc_stuck", "enc_polarity"}  # the host's encoder early stop off on a duty run
    big = ask(axis="L", duty=0.8, seconds=10.0, source="none")
    assert big.large and big.bench.duty_max == 0.8
    # the trapezoid: every duty run, never a hold; |duty|/0.5 s, at most half the run; 고급's time or 0
    assert m.ramp_s == 0.24 and h.ramp_s == 0.0 and w.ramp_s == 0.2
    assert big.ramp_s == 1.6
    assert ask(axis="M", source="none", duty=0.12, ramp_off=True).ramp_s == 0.0
    assert ask(axis="M", source="none", duty=0.12, ramp_s=0).ramp_s == 0.0
    assert ask(axis="L", duty=0.5, seconds=10.0, source="none", ramp_s=3).ramp_s == 3.0
    assert abs(ask(axis="M", source="none", duty=0.5, seconds=0.45).ramp_s - 0.2) < 1e-9  # a triangle
    assert "ramp_s" in refused(axis="M", source="none", duty=0.12, ramp_s=-1)  # never read as 0


def test_the_hold_output_slew_defaults_to_one_duty_a_second():
    # bench12 (user 2026-11-30): a step of the hold's output reset the Jetson; 1.0 duty/s unless set (0: no limit)
    h = ask(axis="M", source="kth", mode="hold", seconds=5.0, hold={"target": "here"}, count_sign=1)
    assert h.bench.hold.slew == 1.0 and h.bench.hold.slew_e4_per_s == 10000
    h2 = ask(axis="M", source="kth", mode="hold", seconds=5.0, hold={"target": "here", "slew": 0.5}, count_sign=1)
    assert h2.bench.hold.slew_e4_per_s == 5000
    assert "hold-slew" in refused(axis="M", source="kth", mode="hold", seconds=5.0,
                                  hold={"target": "here", "slew": 9.0}, count_sign=1)
    assert "hold-slew" in refused(axis="M", source="kth", mode="hold", seconds=5.0,
                                  hold={"target": "here", "slew": 0.00004}, count_sign=1)  # rounds to 0 on the wire


def test_a_feedback_run_leaves_only_the_stuck_watch_out_by_default():
    """lead 2026-12-02 (hold_L_20261202_221015: a hand-held hold ended as ENCODER_STUCK_L): an MT hold, distance or
    measuring run turns the host's stuck watch off by default and keeps the polarity watch; checks_on keeps it on."""
    h = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here"})
    assert h.host_bypass == ("enc_stuck",)
    dist = ask(duty=0.1, seconds=2.0, count_sign=1, stop={"counts": 500})
    assert dist.host_bypass == ("enc_stuck",)
    kept = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here"}, checks_on=["enc_stuck"])
    assert kept.host_bypass == ()
    # a board list given explicitly leaves the host's defaults as they are (Codex stuck r1 P2)
    board = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here"}, bypass=["progress_watch"])
    assert board.host_bypass == ("enc_stuck",)
    duty = ask(duty=0.1, bypass=["progress_watch"])
    assert set(duty.host_bypass) == {"enc_stuck", "enc_polarity"}


def test_hold_defaults_follow_the_axis_shaft():
    """2026-12-02: the motor-shaft axes (L/R MT, H KTH) get gains sized for a motor turn; M (output-shaft KTH) keeps
    its tuned ones -- the M gains ran the L motor into a +/-14,000-count cycle (hold_L_212527)."""
    lh = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here"}).bench.hold
    assert (lh.kp, lh.ki, lh.kd, lh.deadband, lh.min_duty, lh.slew) == (0.006, 0.05, 0.0, 250, 0.05, 6.0)
    mh = ask(axis="M", source="kth", mode="hold", seconds=5.0, hold={"target": "here"}).bench.hold
    assert (mh.kp, mh.deadband, mh.min_duty, mh.slew) == (0.5, 30, 0.12, 1.0)
    hh = ask(axis="H", source="kth", mode="hold", seconds=5.0, hold={"target": "here"}).bench.hold
    assert (hh.kp, hh.deadband, hh.min_duty, hh.slew) == (0.006, 250, 0.05, 6.0)
    typed = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here", "kp": 0.01, "deadband": 100}).bench.hold
    assert (typed.kp, typed.deadband, typed.min_duty) == (0.01, 100, 0.05)  # a typed gain wins, the rest the axis's


def test_a_hold_carries_its_current_limit_and_0_turns_it_off():
    """bench15 (user 2026-12-02): the board cuts a held shaft's output above the limit, 4 A unless typed."""
    h = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here"}).bench.hold
    assert (h.ilim, h.current_limit_ma) == (4.0, 4000)
    off = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here", "ilim": 0}).bench.hold
    assert off.current_limit_ma == 0
    typed = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here", "ilim": 2.5}).bench.hold
    assert typed.current_limit_ma == 2500
    assert "current-limit" in refused(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here", "ilim": 25})


def test_a_current_limit_that_rounds_to_0_ma_is_refused():
    """Codex bench15 r3 P2: 0.0004 A went out as 0 mA, which the board reads as no limit."""
    assert "rounds to 0 mA" in refused(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here", "ilim": 0.0004})
    assert ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here", "ilim": 0.001}).bench.hold.current_limit_ma == 1


def test_a_speed_run_is_an_mt_measuring_run_on_the_wire():
    """Codex bench15 r3 P1: the board checks the run wheel's count at ARM only on an MT run."""
    a = ask(mode="speed", speed={"rps": 5.0}, seconds=2.0)
    assert a.kind == "speed" and a.bench.source == 2 and a.source_wire == "mt"
    assert "enc_polarity" not in a.host_bypass  # a feedback run keeps the polarity watch
    assert "cap" in refused(mode="speed", speed={"rps": 5.0}, duty=0.00009, seconds=2.0)
    assert "speed.kp" in refused(mode="speed", speed={"rps": 5.0, "kp": 1e308}, seconds=2.0)


def test_a_speed_run_keeps_its_polarity_check_and_takes_no_negative_cap():
    """Codex bench15 r4: an explicit enc_polarity bypass and a negative cap are refused; wheel_jump is a known name."""
    assert "polarity" in refused(mode="speed", speed={"rps": 5.0}, seconds=2.0, bypass=["enc_polarity"])
    assert "magnitude" in refused(mode="speed", speed={"rps": 5.0}, duty=-0.1, seconds=2.0)
    assert "wheel_jump" in ask(mode="speed", speed={"rps": 5.0}, seconds=2.0, bypass=["wheel_jump"]).bench.names


def test_a_speed_run_carries_the_board_current_limit_and_a_duty_run_none_by_default():
    """bench16 (lead 2026-12-02: speed_L_231708 ended at OVERCURRENT_L): a speed run 4 A by default, a duty run none
    (the duty 1.0 measurement) unless typed; a hold keeps its own and refuses run_ilim."""
    s = ask(mode="speed", speed={"rps": 5.0}, seconds=2.0).bench
    assert (s.run_ilim, s.run_current_limit_ma) == (4.0, 4000)
    assert ask(mode="speed", speed={"rps": 5.0}, seconds=2.0, run_ilim=0).bench.run_current_limit_ma == 0
    d = ask(duty=1.0, seconds=2.0).bench
    assert d is None or d.run_current_limit_ma == 0
    assert ask(duty=0.3, seconds=2.0, run_ilim=3.0).bench.run_current_limit_ma == 3000
    assert "hold.ilim" in refused(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here"}, run_ilim=3.0)
    assert "rounds to 0 mA" in refused(duty=0.3, seconds=2.0, run_ilim=0.0004)
    assert "run-current-limit" in refused(duty=0.3, seconds=2.0, run_ilim=25)
    h = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here"}).bench
    assert h.run_current_limit_ma == 0 and h.hold.current_limit_ma == 4000


def test_the_speed_loop_stops_its_integral_and_follows_the_board_at_the_limit():
    """bench16: on the board's own flag (BENCH_STATE.drive bit 6, this run's) the PI's integral stops and its output
    follows the duty the board gave; a current near the limit without the flag leaves the loop alone (Codex bench16
    r1 P2), as does another run's flag."""
    from types import SimpleNamespace

    from forklift_core.plant import bench_speed as bsp

    a = ask(mode="speed", speed={"rps": 5.0}, seconds=2.0)
    r = SimpleNamespace(ask=a, run_id=7, arm_ident=(1, 2))
    c = bsp.SpeedController(5.0, 4096, kp=0.002, ki=0.02, cap=1.0)
    con = bc.BenchConsole.__new__(bc.BenchConsole)
    st = SimpleNamespace(boot_id=1, arm_gen=2, current_ma=[3900, 0, 0, 0], duty_e4=[-1330, 0, 0, 0])
    newer = SimpleNamespace(boot_id=1, arm_gen=2, current_ma=[3900, 0, 0, 0], duty_e4=[-1600, 0, 0, 0])
    # the duty is the flag's own pair's, never a newer STATE's (Codex bench16 r2 P2)
    con.host = SimpleNamespace(state=newer, bench_state_of=st,
                               bench_state=SimpleNamespace(run_id=7, current_limited=True))
    con._speed_limit(r, c)
    assert c.limited and abs(c.limit - 0.133) < 1e-9  # a magnitude whatever the wire sign
    con.host.bench_state = SimpleNamespace(run_id=7, current_limited=False)
    con._speed_limit(r, c)
    assert not c.limited and c.limit is None
    con.host.bench_state = SimpleNamespace(run_id=8, current_limited=True)
    con._speed_limit(r, c)
    assert not c.limited
    con.host.bench_state = SimpleNamespace(run_id=7, current_limited=True)
    con.host.bench_state_of = SimpleNamespace(boot_id=1, arm_gen=3, current_ma=[0] * 4, duty_e4=[0] * 4)
    con._speed_limit(r, c)
    assert not c.limited  # another arming's pair


def test_the_limited_time_is_one_rule_for_the_console_and_the_cli():
    """bench16 (Codex bench16 r1 P2): bl.limited_seconds on console rows (dicts) and CLI STATEs (objects)."""
    from types import SimpleNamespace

    from forklift_core.mcu_link.messages import Mode
    from forklift_core.plant import bench_limits as bl

    dicts = [{"mode": "ARMED", "mcu_time_us": t * 20_000, "current_ma": [3700 if 2 <= t < 7 else 1000, 0, 0, 0]}
             for t in range(10)]
    objs = [SimpleNamespace(mode=Mode.ARMED, mcu_time_us=x["mcu_time_us"], current_ma=x["current_ma"]) for x in dicts]
    assert bl.limited_seconds(dicts, 0, 4.0) == bl.limited_seconds(objs, 0, 4.0) == 0.1
    assert bl.limited_seconds(dicts, 0, 0.0) is None
    s = ask(mode="speed", speed={"rps": 5.0}, seconds=2.0).bench
    h = ask(mode="hold", seconds=5.0, count_sign=1, hold={"target": "here", "ilim": 2.5}).bench
    assert (bl.run_ilim_a(s), bl.run_ilim_a(h), bl.run_ilim_a(None)) == (4.0, 2.5, 0.0)


def test_the_cli_limited_time_counts_this_runs_arming_only():
    """bench16 (Codex bench16 r2 P2): an older arming's high-current STATE never counts in this run's time."""
    from types import SimpleNamespace

    import bringup

    from forklift_core.mcu_link.messages import Mode

    def st(gen, t, ma):
        return SimpleNamespace(state=SimpleNamespace(mode=Mode.ARMED, boot_id=1, arm_gen=gen, mcu_time_us=t,
                                                     current_ma=[ma, 0, 0, 0], duty_e4=[0] * 4,
                                                     driver_status=[0] * 4))

    samples = [st(4, 0, 4000), st(5, 1_000_000, 100), st(5, 1_020_000, 100)]
    session = SimpleNamespace(aborted=None, cleanup_confirmed=True, bench_image=True, run_ident=(1, 5),
                              bench=ask(duty=0.3, seconds=2.0, run_ilim=4.0).bench, b=SimpleNamespace(samples=samples))
    out = bringup._final({"result": "ok"}, session)
    assert out["current_limit_a"] == 4.0 and out["current_limited_s"] == 0.0
