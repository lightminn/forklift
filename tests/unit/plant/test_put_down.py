import pytest

from forklift_core.plant.lift_timed import load_lift_timed
from forklift_core.plant.put_down import FLOAT_M, ROOM_ABOVE_M, on_platform, put_limit_m, raised_for_m, slack_m


@pytest.mark.parametrize("felt, driven, counted, sure", [
    (True, True, 0.11, True), (True, False, 0.05, True), (True, True, 0.19, False), (False, True, 0.10, False)])
def test_down_wherever_it_was_felt_or_driven_all_the_way(felt, driven, counted, sure):
    there = on_platform(felt=felt, driven=driven, counted_m=counted, platform_m=0.10, from_m=0.20)
    assert (there.felt, there.sure) == (felt, sure) and there.off_m == pytest.approx(counted - 0.10)


def test_neither_felt_nor_driven_all_the_way_is_not_known():
    assert on_platform(felt=False, driven=False, counted_m=0.1, platform_m=0.1, from_m=0.2) is None


def test_the_values_fit_together():
    assert 0.0 < FLOAT_M < ROOM_ABOVE_M and slack_m(0.20) == pytest.approx(0.0653, abs=1e-4)


def test_as_high_as_it_must_or_all_the_way_up():
    t = load_lift_timed()
    assert raised_for_m(t, 0.12) == pytest.approx(0.15 / 0.85) and raised_for_m(t, 0.156) < t.raise_limit_m
    assert raised_for_m(t, 0.157) == raised_for_m(t, put_limit_m(t)) == t.top_m
