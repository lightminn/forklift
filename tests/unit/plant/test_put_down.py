import pytest

from forklift_core.plant.lift_timed import load_lift_timed
from forklift_core.plant.put_down import FLOAT_M, ROOM_ABOVE_M, START_US, TOUCH_MA, UNDER_BLADES_M, Touch, on_platform, put_limit_m, raised_for_m, slack_m


@pytest.mark.parametrize("felt, driven, counted, sure", [
    (True, True, 0.11, True), (True, False, 0.05, True), (True, True, 0.19, False), (False, True, 0.10, False)])
def test_down_wherever_it_was_felt_or_driven_all_the_way(felt, driven, counted, sure):
    there = on_platform(felt=felt, driven=driven, counted_m=counted, platform_m=0.10, from_m=0.20)
    assert (there.felt, there.sure) == (felt, sure) and there.off_m == pytest.approx(counted - (0.10 - UNDER_BLADES_M))


def test_neither_felt_nor_driven_all_the_way_is_not_known():
    assert on_platform(felt=False, driven=False, counted_m=0.1, platform_m=0.1, from_m=0.2) is None


def test_the_values_fit_together():
    assert 0.0 < FLOAT_M < ROOM_ABOVE_M and slack_m(0.20) == pytest.approx(0.0653, abs=1e-4)


def test_as_high_as_it_must_or_all_the_way_up():
    t = load_lift_timed()
    assert raised_for_m(t, 0.12) == pytest.approx(0.15 / 0.85) and raised_for_m(t, 0.156) < t.raise_limit_m
    assert raised_for_m(t, 0.157) == raised_for_m(t, put_limit_m(t)) == t.top_m


def _rows(ma_at, seconds=2.5, lowering=lambda t: True):
    """When ``Touch`` tells of it (s), over rows of 10 ms."""
    touch = Touch(100_000)
    for i in range(int(seconds * 100)):
        if touch.row(i * 10_000, lowering(i / 100), ma_at(i / 100)):
            return i / 100
    return None


def _way(at, rise=16_000.0, most=5_400, free=600, start=3_700):
    """The lift's current as the truck's of 2026-12-29: its start, the way down, and from ``at`` on up by ``rise`` mA/s."""
    return lambda t: max(start if t < 0.12 else free, 0.0 if t < at else min(most, free + rise * (t - at)))


@pytest.mark.parametrize("rise", [4_000.0, 16_000.0])  # on a platform's edge, at the rail's end
@pytest.mark.parametrize("at", [0.15, 0.3, 0.9, 1.5])
def test_what_the_forks_stand_on_is_told_before_the_motor_pushes(rise, at):
    told = _rows(_way(at, rise))
    assert at < told <= at + (TOUCH_MA - 600) / rise + 0.06 and _way(at, rise)(told) < 2_000


def test_the_start_the_way_down_and_what_is_not_measured_are_none():
    assert _rows(_way(9.0)) is None and _rows(_way(9.0, free=910)) is None
    assert _rows(lambda t: 5_000 if 0.5 < t < 0.53 else 600) is None  # up for a moment
    assert _rows(lambda t: None) is None and _rows(_way(0.5), lowering=lambda t: False) is None
    assert _rows(lambda t: 3_000 if t < 0.17 else 600) is None  # a start longer than any seen


@pytest.mark.parametrize("least", [2_100, 1_300])  # truck 2026-12-29 22:14, and less
def test_a_press_begun_on_it_is_let_go_as_its_start_should_be_over(least):
    assert _rows(lambda t: max(least, 4_000 - 20_000 * t, 16_000 * (t - 0.1))) == pytest.approx(START_US / 1e6)


@pytest.mark.parametrize("last, cut", [([600, 600, 1300], False), ([1300, 600, 600], False), ([600, 1300, 1500], True), ([1300, 1500, 600], True)])
def test_a_press_that_ends_as_the_current_goes_up_is_told_apart_from_one_row_of_it(last, cut):
    touch = Touch(100_000)
    rows = [3_700] * 10 + [600] * 30 + last
    for i, ma in enumerate(rows):
        touch.row(i * 10_000, True, ma)
    assert not touch.held and touch.row(len(rows) * 10_000, False, 0) is False and touch.cut is cut
    touch.row((len(rows) + 1) * 10_000, True, 3_700)
    assert not touch.cut  # of the last press alone
