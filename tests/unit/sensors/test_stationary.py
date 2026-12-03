"""The stationary calibration intake (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.4): no delay bound, but a
receive gap, a device clock going back or repeating, or the device lost throws the whole take away."""

import pytest

from forklift_core.sensors.stationary import StationaryCollector, StationaryRefused

MS = 1_000_000


def _feed(c, n, *, start_dev=1000.0, dev_step=5.0, host_step=5 * MS, host0=0):
    for i in range(n):
        c.add(start_dev + i * dev_step, host0 + i * host_step, ("a", i))


def test_n_samples_in_order():
    c = StationaryCollector(n=4, gap_s=0.1)
    _feed(c, 6)
    assert c.done
    assert [p[1] for p in c.result()] == [0, 1, 2, 3]


def test_not_enough_is_refused():
    c = StationaryCollector(n=4, gap_s=0.1)
    _feed(c, 3)
    assert not c.done
    with pytest.raises(StationaryRefused) as e:
        c.result()
    assert e.value.code == "too_few_samples"


def test_a_receive_gap_throws_the_take_away():
    c = StationaryCollector(n=4, gap_s=0.1)
    c.add(1000.0, 0, "x")
    c.add(1005.0, 150 * MS, "y")  # 150 ms between receipts
    _feed(c, 6, start_dev=1010.0, host0=155 * MS)
    with pytest.raises(StationaryRefused) as e:
        c.result()
    assert e.value.code == "receive_gap"


@pytest.mark.parametrize("second", [999.0, 1000.0])
def test_a_device_clock_going_back_or_repeating_throws_it_away(second):
    c = StationaryCollector(n=2, gap_s=0.1)
    c.add(1000.0, 0, "x")
    c.add(second, 5 * MS, "y")
    with pytest.raises(StationaryRefused) as e:
        c.result()
    assert e.value.code == "clock_anomaly"


def test_the_device_lost_throws_it_away_even_after_enough():
    c = StationaryCollector(n=2, gap_s=0.1)
    _feed(c, 3)
    c.lost("device_removed")
    with pytest.raises(StationaryRefused) as e:
        c.result()
    assert e.value.code == "device_lost"


def test_samples_after_n_are_not_judged():
    c = StationaryCollector(n=2, gap_s=0.1)
    _feed(c, 2)
    c.add(500.0, 6 * MS, "late")  # after the take was complete: ignored
    assert len(c.result()) == 2


def test_bad_arguments():
    with pytest.raises(ValueError):
        StationaryCollector(n=0, gap_s=0.1)
    with pytest.raises(ValueError):
        StationaryCollector(n=2, gap_s=0)
