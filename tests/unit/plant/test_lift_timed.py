"""The lift's height from its drive time (docs/plans/2026-12-17-lift-by-drive-time.md 3)."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from forklift_core.plant.lift_timed import (
    LiftPress, LiftTimedEstimator, LiftTimedTable, load_lift_timed, parse_lift_press, parse_lift_timed,
)

TABLE = LiftTimedTable(up_mps=0.02, down_mps=0.03, loaded_up_mps=0.01, loaded_down_mps=0.04, start_delay_s=0.1,
                       top_m=0.30, battery_v=12.0, sink_m_per_min=0.0)


class Board:
    """STATE reports at 100 Hz with the H duty given."""

    def __init__(self, est):
        self.est, self.t, self.boot, self.arm = est, 1_000_000, 7, 1

    def run(self, duty, seconds, *, volts=None, loaded=False, step_us=10_000):
        for _ in range(round(seconds * 1e6 / step_us)):
            self.t += step_us
            self.feed(duty, volts=volts, loaded=loaded)

    def feed(self, duty, *, volts=None, loaded=False):
        self.est.feed(SimpleNamespace(mcu_time_us=self.t, boot_id=self.boot, arm_gen=self.arm,
                                      duty_e4=(0, 0, 0, duty)), volts=volts, loaded=loaded)


def made(height=0.0, *, sign=1, table=TABLE):
    est = LiftTimedEstimator(table, duty_sign=sign)
    if height is not None:
        est.set_height(height)
    b = Board(est)
    b.feed(0)
    return est, b


def test_nothing_is_known_before_the_height_is_set():
    est, b = made(None)
    b.run(1500, 1.0)
    assert est.height_m is None


@pytest.mark.parametrize("sign", (1, -1))
def test_up_and_down_take_their_own_speed_after_the_start_delay(sign):
    est, b = made(sign=sign)
    b.run(1500 * sign, 3.1)
    b.run(0, 0.1)
    assert est.height_m == pytest.approx(0.02 * 3.0, abs=0.0005)
    b.run(-600 * sign, 1.1)
    assert est.height_m == pytest.approx(0.06 - 0.03 * 1.0, abs=0.0007)


def test_a_motor_wired_the_other_way_swaps_the_bits_and_the_reading():
    """The board's raise is this lift's down: no reflash, the host asks for the other one."""
    press = LiftPress(up_duty=0.2, down_duty=0.06)
    assert press.frame(1) == ("raise", 0.2)
    assert press.frame(-1) == ("lower", 0.0)  # the board's own duty, with its bottom stop
    assert LiftPress(up_duty=0.2, down_duty=0.1).frame(-1) == ("lower", 0.1)
    turned = LiftPress(up_duty=0.2, down_duty=0.06, reverse=True)
    assert turned.frame(1) == ("lower", 0.2) and turned.frame(-1) == ("raise", 0.06)
    est, b = made(table=LiftTimedTable(up_mps=0.02, down_mps=0.03, top_m=0.3, reverse=True))
    b.run(-1500, 1.0)  # what the board reports of its lowering
    assert est.height_m == pytest.approx(0.02, abs=0.0005)


def test_a_press_never_goes_on_into_the_next_arming():
    """Codex PR 2 r1 P2-5: the start delay is the new press's own, and what ran between is not known."""
    est, b = made(table=LiftTimedTable(up_mps=0.02, down_mps=0.03, top_m=0.3, start_delay_s=0.5))
    b.run(1500, 1.0)
    h = est.height_m
    b.arm = 2
    b.run(1500, 0.4)
    assert est.height_m == h and est.uncertain


def test_every_press_has_its_own_start_delay():
    est, b = made()
    for _ in range(3):
        b.run(1500, 1.1)
        b.run(0, 0.2)
    assert est.height_m == pytest.approx(0.06, abs=0.001)


def test_a_load_and_the_voltage_change_the_speed():
    est, b = made()
    b.run(1500, 2.1, loaded=True)
    assert est.height_m == pytest.approx(0.02, abs=0.0005)
    b.run(0, 0.1)
    b.run(1500, 2.1, loaded=True, volts=10.8)
    assert est.height_m == pytest.approx(0.02 + 0.018, abs=0.0007)


def test_a_table_without_loaded_speeds_takes_the_empty_ones():
    est, b = made(table=LiftTimedTable(up_mps=0.02, down_mps=0.03, top_m=0.3))
    b.run(1500, 1.0, loaded=True, volts=10.0)  # no voltage at the measurement: no correction
    assert est.height_m == pytest.approx(0.02, abs=0.0005)


def test_the_floor_and_the_top_hold_the_estimate():
    est, b = made(0.28)
    b.run(1500, 3.0)
    assert est.height_m == pytest.approx(0.30)
    b.run(0, 0.1)
    b.run(-600, 3.0)
    b.run(0, 0.1)
    b.run(-600, 3.0)
    b.run(0, 0.1)
    b.run(-600, 3.0)
    b.run(0, 0.1)
    b.run(-600, 3.0)
    assert est.height_m == 0.0


def test_a_hole_in_the_reports_and_another_boot_add_nothing_and_are_told():
    est, b = made(0.1)
    b.run(1500, 1.1)
    h = est.height_m
    b.t += 900_000
    b.feed(1500)
    assert est.height_m == h and est.uncertain
    est.set_height(0.1)
    assert not est.uncertain
    b.boot, b.t = 8, 5_000  # rebooted: its clock starts over
    b.feed(1500)
    assert est.height_m == pytest.approx(0.1) and est.uncertain


def test_a_rearm_with_the_lift_off_keeps_the_height():
    est, b = made(0.1)
    b.run(0, 0.1)
    b.arm = 2
    b.run(0, 0.1)
    assert est.height_m == pytest.approx(0.1) and not est.uncertain


def test_one_long_press_and_three_short_ones_to_the_same_height_agree():
    """The delay is taken off every press: three presses drive 0.2 s longer for the same rise."""
    one, b1 = made()
    b1.run(1500, 3.0)
    three, b3 = made()
    for _ in range(3):
        b3.run(1500, (3.0 + 0.2) / 3)
        b3.run(0, 0.2)
    assert three.height_m == pytest.approx(one.height_m, abs=0.0015)


def test_another_duty_than_the_measured_one_is_told():
    est, b = made(0.1)
    b.run(1500, 0.5)
    b.run(-600, 0.5)
    assert not est.duty_differs
    b.run(2500, 0.1)
    assert est.duty_differs
    est.set_height(0.0)
    assert not est.duty_differs


def test_the_error_grows_with_the_travel_and_goes_with_a_new_height():
    est, b = made()
    b.run(1500, 5.1)
    assert est.error_m == pytest.approx(0.015, abs=0.0005)
    est.set_height(0.0)
    assert est.error_m == 0.0


def test_the_drive_times_reach_the_target_and_the_floor_at_the_worst_error():
    t = TABLE.raise_s(0.20, loaded=True, volts=None)
    assert t == pytest.approx(0.1 + 20.0)
    down = TABLE.lower_s(0.20, loaded=True, volts=None)
    assert 0.20 * 1.15 <= (down - 0.1) * 0.04 * 0.85
    assert TABLE.raise_limit_m == pytest.approx(0.30 / 1.15)


def yaml_text(**over):
    data = {"schema": "lift_timed/1", "measured": True, "up_duty": 0.2, "down_duty": 0.06, "reverse": False,
            "empty": {"up_mps": 0.02, "down_mps": 0.03},
            "loaded": None, "start_delay_s": 0.1, "top_m": 0.3, "battery_v": None, "sink_m_per_min": None, **over}
    import yaml
    return yaml.safe_dump(data)


def test_the_file_gives_a_table_or_none_until_it_is_measured():
    table = parse_lift_timed(yaml_text())
    assert (table.up_mps, table.loaded_up_mps, table.battery_v) == (0.02, 0.02, None)
    assert table.up_duty == 0.2
    assert parse_lift_timed(yaml_text(measured=False)) is None
    assert parse_lift_press(yaml_text(measured=False)) == LiftPress(up_duty=0.2, down_duty=0.06)


@pytest.mark.parametrize("over", ({"schema": "x"}, {"empty": {"up_mps": 0.0, "down_mps": 0.03}}, {"top_m": None},
                                  {"start_delay_s": -1}, {"battery_v": 0}, {"measured": "yes"}, {"up_duty": 1.2}, {"reverse": 1}, {"extra": 1},
                                  {"empty": {"up_mps": True, "down_mps": 0.03}}, {"loaded": {"up_mps": 0.02}}))
def test_a_bad_file_is_an_error(over):
    with pytest.raises(ValueError):
        parse_lift_timed(yaml_text(**over))


def test_a_soft_start_is_the_tables_duty_and_a_press_that_never_gets_there_is_not():
    press = LiftPress(up_duty=0.8, down_duty=0.06)
    assert [press.frame(1, s)[1] for s in (0.0, 0.2, 0.45, 2.0)] == pytest.approx([0.35, 0.55, 0.8, 0.8])
    assert press.frame(1) == ("raise", 0.8) and press.frame(-1, 0.0) == ("lower", 0.0)
    assert LiftPress(up_duty=0.2).frame(1, 0.0) == ("raise", 0.2)
    est, b = made(0.0, table=replace(TABLE, up_duty=0.8))
    for i in range(100):
        b.run(min(8000, 3500 + 100 * i), 0.01)
    assert not est.duty_differs
    est, b = made(0.0, table=replace(TABLE, up_duty=0.8))
    b.run(5000, 1.0)
    assert est.duty_differs


FLOOR = replace(TABLE, floor_delay_s=0.3, battery_v=None)


def test_the_first_way_up_from_the_floor_loses_the_slack_once():
    """Truck 2026-12-21: pressed onto the floor the lift winds off slack, taken up again before the forks leave it."""
    est, b = made(table=FLOOR)
    b.run(1500, 0.2)  # 0.1 s start delay, 0.1 s of the slack
    b.run(0, 0.1)
    b.run(1500, 0.31)  # the rest of it: the next press goes on where the first ended
    assert est.height_m == pytest.approx(0.0, abs=0.0005) and est.moved_m == pytest.approx(0.0, abs=0.0005)
    b.run(1500, 1.0)
    b.run(0, 0.1)
    assert est.height_m == pytest.approx(0.02, abs=0.0005)
    b.run(1500, 1.11)  # off the floor: only the start delay
    b.run(0, 0.1)
    assert est.height_m == pytest.approx(0.04, abs=0.001)
    b.run(-600, 3.0)  # down onto the floor: there again
    b.run(0, 0.1)
    b.run(1500, 0.4)
    assert est.height_m == pytest.approx(0.0, abs=0.0005)


def test_a_height_set_above_the_floor_has_no_slack():
    est, b = made(0.05, table=FLOOR)
    b.run(1500, 1.11)
    assert est.height_m == pytest.approx(0.07, abs=0.0005)


def test_the_floor_delay_is_read_and_may_be_left_out():
    assert parse_lift_timed(yaml_text()).floor_delay_s == 0.0
    assert parse_lift_timed(yaml_text(floor_delay_s=0.32)).floor_delay_s == 0.32
    with pytest.raises(ValueError):
        parse_lift_timed(yaml_text(floor_delay_s=-0.1))
    assert FLOOR.drive_s(0.09, loaded=False) == pytest.approx(
        replace(FLOOR, floor_delay_s=0.0).drive_s(0.09, loaded=False) + 0.3)


def test_the_truck_s_own_values():
    """The tape of 2026-12-21 (bare forks, duty 0.6, record teleop_20261221_165611_6803), given back within 5 mm."""
    t = load_lift_timed()
    assert t is not None and t.reverse and t.top_m == 0.252
    est, b = made(table=replace(t, battery_v=None))
    for driven, way, cm in ((1.08, 1, 8.5), (2.06, 1, 21.3), (1.10, 1, 28.3), (1.05, -1, 20.5), (2.08, -1, 6.0)):
        b.run(-6000 * way, driven + 0.01)
        b.run(0, 0.2)
        assert est.height_m == pytest.approx((cm - 3.75) / 100, abs=0.006)
