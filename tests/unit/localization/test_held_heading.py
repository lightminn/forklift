"""docs/plans/2026-12-29-gyro-held-heading.md: over the hold before the pallet the odometry turns as the gyro says, by the bias of
the stand before it; without either it turns by the wheels as ever."""

import math
from pathlib import Path

import pytest

from forklift_core.localization.held_heading import HeldHeading
from forklift_core.localization.wheel_odometry import advance_arc
from forklift_core.plant.real_vehicle import RealOdometry, load_real_vehicle

VEHICLE = Path(__file__).resolve().parents[3] / "config" / "real" / "vehicle.yaml"
S, STATE, GYRO = 1_000_000_000, 10_000_000, 5_000_000
BIAS, D = math.radians(0.14), math.degrees(1.0)


class Truck:
    """STATEs at 100 Hz and the camera's samples at 200 Hz: it stands, then rolls straight by its encoders and its steering while
    it really turns at ``rate``."""

    def __init__(self, **kw):
        self.cfg = load_real_vehicle(VEHICLE)
        self.odo = RealOdometry(self.cfg, max_gap_s=0.2)
        self.held = HeldHeading(self.odo, sample_delay_s=0.0, **kw)
        self.now, self.count, self.true, self.shake = S, 0.0, 0.0, 0.001

    def go(self, seconds, *, v=0.0, rate=0.0, on=False, gyro=True, accel=True, boot=1):
        per_m = self.cfg.counts_per_wheel_rev[0] / (2 * math.pi * self.cfg.wheel_radius_m[0])
        for _ in range(round(seconds * S / STATE)):
            self.held.begin(on)
            for k in (1, 2):
                at = self.now + k * GYRO
                if gyro:
                    self.held.push_gyro(at, (0.0, -(rate + BIAS) - self.shake * (-1) ** k, 0.0))
                if accel and self.held.wants:  # as the loop does
                    self.held.push_accel(at, (0.0, -9.81, 0.0))
            self.now += STATE
            self.count += v * 0.01 * per_m
            self.true += rate * 0.01
            n = round(self.count)
            step = self.held.after(self.odo.update(self.now // 1000, boot, n, n, 0.0, **self.held.timing(
                rx_ns=self.now, drive_zero=v == 0.0, lift_m=0.0)))
        return step

    @property
    def yaw(self):
        return self.odo.pose[2]




def test_held_it_turns_as_the_gyro_says_less_the_bias_of_the_stand():
    t = Truck()
    t.go(5.0)
    t.go(10.0, v=0.07, rate=math.radians(0.17), on=True)
    t.go(0.5, on=True)
    assert t.yaw == pytest.approx(t.true, abs=math.radians(0.05)) and t.true > math.radians(1.6)


def test_the_place_goes_with_the_heading():
    t = Truck()
    t.go(5.0)
    t.go(10.0, v=0.07, rate=math.radians(0.17), on=True)
    x, y, _ = advance_arc(0.0, 0.0, 0.0, 0.7, t.true / 0.7)
    assert t.odo.pose[0] == pytest.approx(x, abs=0.003) and t.odo.pose[1] == pytest.approx(y, abs=0.001)


@pytest.mark.parametrize("lost", ["never_held", "no_gyro", "no_gravity", "no_stand"])
def test_without_it_the_wheels_turn_it_as_ever(lost):
    t, plain = Truck(), Truck()
    t.go(0.5 if lost == "no_stand" else 5.0, accel=lost != "no_gravity", gyro=lost != "no_gyro")
    plain.held = None
    t.go(10.0, v=0.07, rate=math.radians(0.17), on=lost != "never_held", gyro=lost != "no_gyro")
    odo = RealOdometry(plain.cfg, max_gap_s=0.2)
    per_m = plain.cfg.counts_per_wheel_rev[0] / (2 * math.pi * plain.cfg.wheel_radius_m[0])
    for k in range(1001):
        n = round(0.07 * 0.01 * k * per_m)
        odo.update(10_000 * (k + 1), 1, n, n, 0.0)
    assert t.odo.pose == pytest.approx(odo.pose, abs=1e-9)


def test_a_stand_too_long_ago_is_not_gone_by():
    t = Truck(bias_age_s=8.0)
    t.go(5.0)
    t.go(10.0, v=0.07, rate=0.0)  # 10 s on the way there
    before = t.yaw
    t.go(5.0, v=0.07, rate=math.radians(0.17), on=True)
    assert abs(t.yaw - before) < math.radians(0.05) and t.held.why == "bias_old"


def test_a_gyro_silent_on_the_way_leaves_that_part_to_the_wheels_and_goes_on_after():
    t = Truck()
    t.go(5.0)
    t.go(4.0, v=0.07, rate=math.radians(0.17), on=True)
    t.go(2.0, v=0.07, rate=0.0, on=True, gyro=False)
    t.go(4.0, v=0.07, rate=math.radians(0.17), on=True)
    t.go(0.5, on=True)
    assert t.yaw == pytest.approx(math.radians(0.17 * 8.0), abs=math.radians(0.08))


def test_where_the_wheels_turned_it_with_nothing_against_the_gyro_the_row_says_so():
    """The mock's rows of 2026-12-29 said nothing: ``why`` was empty and all of the hold was the wheels'."""
    t = Truck()
    t.go(5.0)
    t.held.take_row()
    t.go(4.0, v=0.07, on=True)
    assert t.held.take_row()["by_wheels"] == {}
    t.go(4.0, v=0.07, on=True, gyro=False)
    t.go(0.5, gyro=True, on=True)
    row = t.held.take_row()
    assert row["by_wheels"] == {"not_covered": pytest.approx(row["wheels_s"], abs=0.02)} and row["wheels_s"] > row["gyro_s"]


def test_a_stand_too_old_is_told_though_a_new_one_came_before_the_row():
    t = Truck(bias_age_s=6.0)
    t.go(5.0)
    t.go(8.0, v=0.07)
    t.held.take_row()
    t.go(4.0, v=0.07, on=True)
    t.go(3.0, on=True)
    row = t.held.take_row()
    assert row["why"] is None and row["by_wheels"] == {"bias_old": pytest.approx(row["wheels_s"], abs=0.02)} and row["wheels_s"] > 3.0


def test_a_long_stand_in_the_hold_turns_nothing():
    t = Truck()
    t.go(5.0)
    t.go(5.0, v=0.07, on=True)
    t.go(0.3, on=True)
    was = t.yaw
    t.go(60.0, rate=math.radians(0.03), on=True)
    assert t.yaw == was


def test_what_was_turned_stays_when_the_hold_ends_and_the_next_begins_from_there():
    t = Truck()
    t.go(5.0)
    t.go(5.0, v=0.07, rate=math.radians(0.17), on=True)
    t.go(3.0)
    held = t.yaw
    t.go(5.0, v=0.07, rate=math.radians(0.17))  # not held: the wheels'
    assert t.yaw == pytest.approx(held, abs=math.radians(0.03))
    t.go(3.0)
    t.go(5.0, v=0.07, rate=math.radians(0.17), on=True)
    t.go(0.3, on=True)
    assert t.yaw - held == pytest.approx(math.radians(0.17 * 5.0), abs=math.radians(0.05))


def test_a_new_boot_and_an_error_inside_leave_the_wheels_way(monkeypatch):
    t = Truck()
    t.go(5.0)
    t.go(1.0, v=0.07, on=True)
    t.go(1.0, v=0.07, on=True, boot=2)
    monkeypatch.setattr(t.held.gyro, "yaw", lambda *a, **k: 1 / 0)
    step = t.go(1.0, v=0.07, on=True, boot=2)
    assert step.pose == t.odo.pose and abs(t.yaw) < math.radians(0.05) and t.held.take_row()["errors"] > 0


def test_the_row_says_how_much_and_by_what():
    t = Truck()
    t.go(5.0)
    t.go(10.0, v=0.07, rate=math.radians(0.17), on=True)
    row = t.held.take_row()
    assert row["turned_deg"] == pytest.approx(1.7, abs=0.1) and row["gyro_s"] == pytest.approx(10.0, abs=0.3)
    assert row["wheels_s"] < 0.3 and row["bias_age_s"] == pytest.approx(10.0, abs=2.5) and row["why"] is None
    assert t.held.take_row()["gyro_s"] == 0.0


def test_a_gyro_that_says_one_value_on_and_on_is_not_gone_by():
    t = Truck()
    t.shake = 0.0
    t.go(5.0)
    t.go(10.0, v=0.07, rate=math.radians(0.17), on=True)
    assert t.held.why == "no_stand" and abs(t.yaw) < math.radians(0.05) and t.held.gyro.rejected_blocks["gyro_flat"] > 0


def test_a_long_stand_is_told_every_five_seconds_and_a_way_is_not():
    t, rows = Truck(), []
    for k in range(20):
        t.go(1.0)
        rows.append(t.held.stand_row(t.now))
    told = [r for r in rows if r]
    assert 3 <= len(told) <= 4 and all(abs(r["about_up_dps"] - math.degrees(BIAS)) < 0.05 for r in told), told
    before, left = len(t.held.gyro.blocks), t.now
    t.go(12.0, v=0.07, rate=0.0, on=True)
    last = t.held.stand_row(t.now)  # what the stand measured after its last row, told with its own time
    assert len(t.held.gyro.blocks) == before and (last is None or last["at_ns"] < left)
    t.go(12.0, v=0.07, rate=0.0, on=True)
    assert t.held.stand_row(t.now) is None


# --- Codex 2026-12-29 -------------------------------------------------------------------------------------------------


def test_a_hold_that_begins_in_a_turn_has_the_gyro_from_its_first_moment():
    """The samples just before it were let go, and its first 0.3 s were the wheels'."""
    t = Truck()
    t.go(5.0)
    t.go(3.0, v=0.07, rate=math.radians(0.17))
    t.held.take_row()
    t.go(2.0, v=0.07, rate=math.radians(0.17), on=True)
    row = t.held.take_row()
    assert row["wheels_s"] < 0.03 and row["turned_deg"] == pytest.approx(0.17 * 2.0, abs=0.04), row


def test_a_shake_of_the_stand_is_not_turned_as_it_rolls_again():
    """150 ms without samples, the mast shaken at 2 deg/s while it stood: 0.3 deg came at once as it went on."""
    t = Truck()
    t.go(5.0)
    t.go(2.0, v=0.07, on=True)
    t.go(0.15, on=True, gyro=False)
    t.go(0.15, rate=math.radians(2.0), on=True)
    was = t.yaw
    t.go(1.0, v=0.07, on=True)
    assert abs(t.yaw - was) < math.radians(0.05)


def test_what_comes_late_from_one_hold_is_not_the_next_one_s():
    t = Truck()
    t.go(5.0)
    t.go(2.0, v=0.07, on=True)
    t.go(0.2, v=0.07, rate=math.radians(3.0), on=True, gyro=False)  # nothing of it came
    t.go(0.01, v=0.07)
    was = t.yaw
    t.go(1.0, v=0.07, on=True)
    assert abs(t.yaw - was) < math.radians(0.05)


def test_a_gyro_that_froze_after_the_stand_leaves_it_to_the_wheels():
    """1.39 deg over 10 s straight on: the stand's bias was taken off a gyro that said 0 on and on."""
    t = Truck()
    t.go(5.0)
    t.shake, bias = 0.0, BIAS
    for _ in range(100):  # 10 s
        for k in range(20):
            t.held.push_gyro(t.now + (k + 1) * GYRO, (0.0, 0.0, 0.0))
        t.go(0.1, v=0.07, on=True, gyro=False)
    assert bias > 0 and abs(t.yaw) < math.radians(0.05) and t.held.why == "gyro_flat"


def test_the_way_nobody_listened_on_is_not_counted_against_the_axis():
    t = Truck()
    t.go(5.0)
    t.go(20.0, v=0.07)
    t.held.begin(True)
    t.held.push_accel(t.now + 1000, (0.3, -9.81, 0.0))  # it slows down
    t.held.push_gyro(t.now + 1000, (0.03, -BIAS, 0.0))
    t.go(5.0, v=0.07, rate=math.radians(0.17), on=True)
    assert t.held.why is None and t.held.gyro.axis_mix_rad < 0.001


def test_told_not_to_it_leaves_it_to_the_wheels():
    """The tilt watch off or bypassed: nobody watches the axis (the plan's day without the tilt sensor)."""
    t = Truck()
    t.go(5.0)
    t.held.refused = "imu_off"
    t.go(5.0, v=0.07, rate=math.radians(0.17), on=True)
    assert t.yaw == 0.0 and t.held.why == "imu_off" and t.held.take_row()["gyro_s"] == 0.0


def test_the_row_counts_only_what_was_turned():
    t = Truck(bias_age_s=8.0)
    t.go(5.0)
    t.go(10.0, v=0.07)
    t.go(3.0, v=0.07, rate=math.radians(0.17), on=True)
    t.go(2.0, on=True)
    row = t.held.take_row()
    assert row["gyro_s"] == 0.0 and row["wheels_s"] == pytest.approx(3.0, abs=0.3), row


def test_a_file_that_cannot_be_looked_for_is_not_there(tmp_path):
    class Shut:
        def exists(self):
            raise PermissionError

    assert Truck(off_file=Shut()).held.off() is False
