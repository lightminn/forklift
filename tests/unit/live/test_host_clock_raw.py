"""The link's clock model on CLOCK_MONOTONIC_RAW (docs/plans/2026-12-08-host-clock-monotonic-raw.md, design v3):
the 2026-12-08 failure (timesyncd slewing CLOCK_MONOTONIC about 1 % after a cold boot latched RATE_OUT) reproduced
on synthetic clocks, and fixed when the delay bound reads each stamp's RAW twin."""

import math
from types import SimpleNamespace

import pytest

from forklift_core.hostclock import SLEW_MAX, PairClock, mcu_span_ms, mono_span_ns
from forklift_core.live.real_teleop import RATE_OUT, RATE_VERIFIED, DelayBound, RateGuard
from forklift_core.mcu_link.messages import valid_after_echo_ms
from forklift_core.plant.bringup import Sample

MS = 1_000_000
S = 1_000_000_000


class World:
    """True time T (ns). The MCU clock is ``mcu_rate`` x T; RAW is the Jetson crystal (``raw_ppm``); MONOTONIC is RAW
    plus the integral of a slew-rate profile ``slew(T)`` (MONOTONIC per RAW - 1)."""

    def __init__(self, *, slew, mcu_rate=1.0, raw_ppm=40.0, step_ns=MS):
        self.slew, self.mcu_rate, self.raw_k, self.step = slew, mcu_rate, 1.0 + raw_ppm * 1e-6, step_ns
        self._cum = [0.0]  # integrated slew (ns of MONOTONIC beyond RAW) at each step boundary

    def raw(self, t):
        return int(t * self.raw_k) + 10 * S

    def mono(self, t):
        i, frac = divmod(int(t), self.step)
        while len(self._cum) <= i + 1:
            k = len(self._cum) - 1
            self._cum.append(self._cum[-1] + self.slew(k * self.step) * self.step * self.raw_k)
        extra = self._cum[i] + (self._cum[i + 1] - self._cum[i]) * frac / self.step
        return self.raw(t) + int(extra)

    def mcu_us(self, t):
        return int(t * self.mcu_rate) // 1000 + 1_000_000


def run(world, *, seconds, raw_on, out_ms=2.0, back_ms=3.0, lead_ns=None, period_ms=20):
    """Writes every 100 ms (a session check pair first), STATEs measured every 20 ms and received ``back_ms`` later.
    Returns (verdicts, worst slack): slack = the true measurement time on MONOTONIC minus the bound's lower end
    (negative: the bound missed the truth)."""
    pairs = {}  # mono stamp -> raw stamp, as a PairClock would hold them

    def stamp(t):
        m = world.mono(t)
        pairs[m] = world.raw(t)
        return m

    db = DelayBound(raw_of=pairs.get if raw_on else None)
    guard = RateGuard()
    a, b = 1000, 1000 + 4000
    db.expect_step(a, b)
    writes = []  # (true handled time, seq)
    seq_next, t_write = a, (0 if lead_ns is None else 20 * MS - lead_ns)  # lead_ns: each write just before a STATE
    verdicts, slack, last_anchor = [], float("inf"), None
    for k in range(int(seconds * 1000 / period_ms)):
        t_meas = int(k * period_ms * MS)
        while t_write <= t_meas:
            seq = seq_next
            db.written(seq, stamp(t_write))
            writes.append((t_write + int(out_ms * MS), seq))
            seq_next = b if seq == a else seq + 1
            t_write += 100 * MS
        handled = [q for th, q in writes if th <= t_meas]
        last = handled[-1] if handled else 0
        state = SimpleNamespace(last_rx_seq=last, mcu_time_us=world.mcu_us(t_meas), boot_id=7)
        rx = stamp(t_meas + int(back_ms * MS))
        smp = Sample(rx, state)
        db.add(smp)
        if db.last_anchor is not None and db.last_anchor is not last_anchor:
            last_anchor = db.last_anchor
            guard.add(last_anchor)
            verdicts.append(guard.verdict)
        d = db.delay_s(smp)
        if d is not None:
            slack = min(slack, world.mono(t_meas) - (rx - d * 1e9))
    return verdicts, slack


def one_percent_for_60s(t):
    return 0.01 if t < 60 * S else 0.0


def reversal_12_08(t):
    """2026-12-08's shape after a timesyncd restart: about -1000 ppm decaying, then +246 ppm at the next poll."""
    if t < 32 * S:
        return -0.001 * (7 / 8) ** (t / S)
    return 0.000246 * (7 / 8) ** ((t - 32 * S) / S)


@pytest.mark.parametrize("slew", [one_percent_for_60s, reversal_12_08])
def test_a_slewed_monotonic_clock_stays_verified_on_raw(slew):
    verdicts, slack = run(World(slew=slew), seconds=90, raw_on=True)
    assert verdicts[-1] == RATE_VERIFIED and RATE_OUT not in verdicts
    assert slack >= 0  # every converted bound still holds the true measurement time on MONOTONIC


def test_the_same_slew_on_monotonic_alone_latches_out_of_range():
    """Today's failure: the delay bound and the rate guard on the slewed MONOTONIC stamps."""
    verdicts, _ = run(World(slew=one_percent_for_60s), seconds=90, raw_on=False)
    assert RATE_OUT in verdicts


def test_a_fast_mcu_is_still_out_of_range_on_raw():
    verdicts, _ = run(World(slew=lambda t: 0.0, mcu_rate=1.009), seconds=90, raw_on=True)
    assert verdicts[-1] == RATE_OUT


def test_the_bound_holds_through_the_worst_kernel_slew():
    """A 12.55 % slew (the kernel's worst phase chunk at constant 0 plus the frequency limit) for the whole run, with
    tight anchors (STATEs every millisecond, each write handled 0.1 ms before one, every STATE arriving 20 ms after
    it was measured): the RAW bound alone misses the MONOTONIC truth by about 1.5 ms, the widened one holds it."""
    _, slack = run(World(slew=lambda t: SLEW_MAX - 1e-4), seconds=10, raw_on=True, out_ms=0.05, back_ms=20.0,
                   lead_ns=100_000, period_ms=1)
    assert slack >= 0


def test_a_strict_bound_takes_no_stamp_without_its_raw_twin():
    pairs = {}
    db = DelayBound(raw_of=pairs.get)
    db.expect_step(1, 2000)
    db.written(1, 5 * S)  # no twin: not a round-trip start
    assert db._writes == {}
    state = SimpleNamespace(last_rx_seq=1, mcu_time_us=1_000_000, boot_id=7)
    db.add(Sample(6 * S, state))
    assert db.delay_s(Sample(6 * S, state)) is None


def test_the_strict_drift_allowance_is_the_rate_guards_bound():
    assert DelayBound(raw_of={}.get).drift_max == pytest.approx(1e-3)
    assert DelayBound().drift_max == pytest.approx(100e-6)  # stamps without twins (records, tests) as before


def test_pair_clock_hands_out_monotonic_and_remembers_raw():
    seq = iter(range(100, 200))
    pc = PairClock(keep=3, mono=lambda: next(seq), raw=lambda: 7)
    stamps = [pc() for _ in range(4)]
    assert stamps == [100, 101, 102, 103]
    assert pc.raw_of(103) == 7 and pc.raw_of(100) is None and pc.raw_of(None) is None and pc.raw_of(55) is None


def test_the_real_pair_clock_reads_raw_after_monotonic():
    pc = PairClock()
    m = pc()
    assert isinstance(pc.raw_of(m), int)


def test_spans_convert_conservatively():
    assert mono_span_ns(20 * MS) == pytest.approx(20 * MS * 1.1255, abs=1)
    assert mcu_span_ms(150 * MS) == 133  # 150 / 1.1255 x 0.999, rounded down


def test_drive_validity_leaves_room_for_a_slewed_host_clock_and_a_fast_mcu():
    assert valid_after_echo_ms(10 * S + 150 * MS, 10 * S) == 133
    with pytest.raises(ValueError):
        valid_after_echo_ms(10 * S + MS, 10 * S)  # under 1 MCU ms once converted


def test_a_lift_sample_widens_its_mcu_age_and_travel_on_the_raw_clock():
    from forklift_core.hostclock import ELAPSED_SCALE, mono_per_mcu
    from forklift_core.live.inside_free_gate import LiftSample, height_bands
    kw = dict(delay_s=0.02, boot_id=1, vehicle_calibration=1, count=0, origin=0, epoch=1, status=0, age_us=100_000)
    assert LiftSample(rx_s=10.0, **kw).interval() == pytest.approx((10.0 - 0.12, 10.0))
    lo, _ = LiftSample(rx_s=10.0, **kw, raw_link=True).interval()
    assert lo == pytest.approx(10.0 - 0.02 - 0.1 * mono_per_mcu())
    for raw in (False, True):
        a, b = LiftSample(rx_s=10.0, **kw, raw_link=raw), LiftSample(rx_s=10.1, **kw, raw_link=raw)
        span = b.interval()[1] - a.interval()[0]
        (_h, band), _ = height_bands([a, b], 1000.0, 0.001, 0.1)
        assert band == pytest.approx(0.001 + 0.1 * span * (ELAPSED_SCALE if raw else 1.0))


def test_the_encoder_reading_age_is_real_time_on_a_slewed_clock():
    from forklift_core.hostclock import ELAPSED_SCALE
    from forklift_core.live.real_teleop import encoder_speed
    st = SimpleNamespace(boot_id=1, mcu_time_us=1_000_000)
    smp = Sample(10 * S, st)
    p = SimpleNamespace(max_age_s=0.05)
    r = encoder_speed([smp], 10 * S + 40 * MS, p, lambda q: True, 0.0)
    assert r.age_s == pytest.approx(0.04)
    r = encoder_speed([smp], 10 * S + 40 * MS, p, lambda q: True, 0.005, elapsed_scale=ELAPSED_SCALE)
    assert r.age_s == pytest.approx(0.04 * ELAPSED_SCALE + 0.005)
    assert encoder_speed([smp], 10 * S + 44 * MS, p, lambda q: True, 0.0, elapsed_scale=ELAPSED_SCALE).reason \
        == "stale"  # 44 ms of MONOTONIC may be 50.3 ms of real time


def test_a_survey_record_from_the_raw_link_judges_its_bounds_on_the_widened_budget():
    from forklift_core.hostclock import NAME, mono_budget_s
    from forklift_core.live import survey_build as sb
    seen = []

    class Steps:
        def __init__(self, vehicle, params, state_delay_s):
            self.state_delay_s = state_delay_s
            seen.append(self)

    orig = sb.OdomSteps
    sb.OdomSteps = Steps
    try:
        for header, want in (({"t": "header", "link_clock": NAME}, mono_budget_s(sb.RUN_STATE_DELAY_S)),
                             ({"t": "header"}, sb.RUN_STATE_DELAY_S)):
            with pytest.raises(ValueError):
                sb.read_track(iter([header]), vehicle=None, params=None)
            assert seen[-1].state_delay_s == pytest.approx(want)
    finally:
        sb.OdomSteps = orig


def test_a_bound_at_exactly_the_budget_passes_the_widened_gate():
    from forklift_core.hostclock import mono_budget_s
    for b in (0.03, 0.05):
        assert mono_span_ns(round(b * 1e9)) / 1e9 <= mono_budget_s(b)


def test_board_windows_convert_to_monotonic_bounds_both_ways():
    from forklift_core.hostclock import mono_ceil_ns, mono_floor_ns
    assert mono_floor_ns(88) == math.floor(88e6 * (1 - SLEW_MAX) / 1.001)
    assert mono_ceil_ns(124) == pytest.approx(124 * 1e6 * 1.1255 / 0.999, abs=1)
    assert mono_floor_ns(100) < 100 * MS < mono_ceil_ns(100)


def test_the_4b_approval_reads_a_raw_observe_record_as_the_run_does():
    import sys
    from pathlib import Path
    from forklift_core.hostclock import NAME
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "hwday"))
    import inside_free_4b as t4b
    row = {"t": "state", "host_ns": 10 * S, "delay_bound_s": 0.02, "boot_id": 1, "vehicle_calibration": 1,
           "lift_count": 0, "lift_origin_count": 0, "lift_epoch": 1, "lift_status": 0, "lift_count_age_us": 1000,
           "mcu_time_us": 5}
    assert t4b.lift_samples([{"t": "header", "link_clock": NAME}, row])[0].raw_link is True
    assert t4b.lift_samples([{"t": "header"}, row])[0].raw_link is False
