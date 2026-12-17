"""The autonomous loop's lift without its encoder (docs/plans/2026-12-17-lift-by-drive-time.md 4), against a small board
whose forks move at their own true speed: what matters is where the forks really are, not the estimate."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from forklift_core.live.timed_lift import TimedLift
from forklift_core.mcu_link.messages import FaultFlag, Mode
from forklift_core.plant.lift_timed import LiftTimedTable

TABLE = LiftTimedTable(up_mps=0.02, down_mps=0.03, top_m=0.28, start_delay_s=0.1)


class Board:
    """100 Hz STATEs; a press runs at most 3 s and starts again only after a frame without its bit."""

    def __init__(self, *, up=1.0, down=1.0, delay_s=0.1, cut_after_s=None, valid=False, height=0.0):
        self.us, self.gen, self.h, self.valid = 1_000_000, 1, height, valid
        self.up, self.down, self.delay_s, self.cut_after_s = 0.02 * up, 0.03 * down, delay_s, cut_after_s
        self.way, self.on_s, self.stopped, self.duty, self.presses = 0, 0.0, False, 0.0, 0

    def state(self):
        return SimpleNamespace(boot_id=7, arm_gen=self.gen, mode=Mode.ARMED, mcu_time_us=self.us,
                               fault_flags=FaultFlag(0) if self.valid else FaultFlag.LIFT_SENSOR_INVALID,
                               lift_m=self.h if self.valid else float("nan"),
                               duty_e4=(0, 0, 0, round(self.duty * 1e4)))

    def tick(self, frame, dt=0.01):
        mode, duty = frame or ("keep", 0.0)
        way = {"raise": 1, "lower": -1}.get(mode, 0)
        if way != self.way:
            self.way, self.on_s, self.stopped = way, 0.0, False
            self.presses += way != 0
        self.duty = 0.0
        if way and not self.stopped:
            self.duty = way * (duty or 0.06)
            if self.on_s >= self.delay_s:
                self.h = max(0.0, self.h + (self.up if way > 0 else -self.down) * dt)
            self.on_s += dt
            if self.on_s >= 3.0 or (way < 0 and self.cut_after_s is not None and self.on_s >= self.cut_after_s):
                self.stopped = True
        self.us += round(dt * 1e6)
        return self.state()


def lift(board, **kw):
    t = TimedLift(TABLE, **kw)
    t.observe(board.state(), loaded=False)
    t.floor()
    return t


def move(t, b, goal, *, loaded=False, ticks=4000, pause=range(0), every=2):
    """The loop asks every other STATE; the ticks in ``pause`` send a hold instead."""
    frame = None
    for i in range(ticks):
        if i % every == 0:
            frame = None if i in pause else t.step(goal, b.state())
        t.observe(b.tick(frame), loaded=loaded)
        if t.done(goal) and i not in pause:
            return i * 0.01
    raise AssertionError(f"never ended: {t.height_m} true {b.h}")


def test_one_press_and_three_presses_raise_the_same_height():
    """The start delay of every press comes off (lead, 2026-12-17)."""
    b = Board()
    t = lift(b)
    move(t, b, 0.05)
    assert b.presses == 1 and b.h == pytest.approx(0.05, abs=0.002) and t.height_m == pytest.approx(b.h, abs=0.002)
    b = Board()
    t = lift(b)
    move(t, b, 0.15)
    assert b.presses == 3 and b.h == pytest.approx(0.15, abs=0.003) and t.height_m == pytest.approx(b.h, abs=0.003)


@pytest.mark.parametrize("up, down", [(1.15, 0.85), (0.85, 1.15), (1.0, 1.0), (1.15, 1.0)])
def test_the_forks_are_on_the_floor_after_the_lowering_whatever_the_speed_error(up, down):
    b = Board(up=up, down=down)
    t = lift(b)
    move(t, b, 0.10)
    assert b.h > 0.08
    move(t, b, 0.0)
    assert b.h == 0.0 and not t.short


def test_a_pause_in_the_middle_only_makes_one_more_press():
    b = Board()
    t = lift(b)
    move(t, b, 0.05, pause=range(100, 180))
    assert b.presses == 2 and b.h == pytest.approx(0.05, abs=0.003)


def test_a_board_that_ends_every_lowering_early_ends_the_drive_and_says_so():
    b = Board(cut_after_s=0.3)
    t = lift(b)
    move(t, b, 0.10)
    took = move(t, b, 0.0)
    assert t.short and b.h > 0.012 and took < 20.0


def test_a_lift_that_does_not_move_at_all_ends_too():
    b = Board()
    t = lift(b)
    for i in range(6000):
        t.step(0.05, b.state())
        b.us += 10_000  # armed, the press asked for, the H duty never there
        t.observe(b.state(), loaded=False)
        if t.done(0.05):
            break
    assert t.done(0.05) and t.short and t.height_m == 0.0 and i < 3000


def test_the_height_of_an_old_state_is_the_one_it_had():
    """A current value for an older STATE reads a moving lift as standing."""
    b = Board()
    t = lift(b)
    old = b.state()
    move(t, b, 0.05)
    assert t.of(old) == 0.0 and t.of(b.state()) == pytest.approx(0.05, abs=0.002)
    assert t.source == "drive_time"


def test_the_encoder_is_used_while_it_reads_and_its_last_height_starts_the_estimate():
    b = Board(valid=True, height=0.07)
    t = TimedLift(TABLE)
    t.observe(b.state(), loaded=True)
    assert t.source == "encoder" and not t.active and t.of(b.state()) == 0.07 and t.step(0.1, b.state()) is None
    b.valid = False
    t.observe(b.tick(None), loaded=True)
    assert t.active and t.height_m == 0.07 and t.lost and t.of(b.state()) == 0.07
    b.valid = True  # back within the same arming: the board keeps the axis cut
    t.observe(b.tick(None), loaded=True)
    assert t.active
    b.gen = 2  # armed again with it reading: the encoder again
    t.observe(b.tick(None), loaded=True)
    assert not t.active and t.source == "encoder"


def test_without_a_measured_table_nothing_changes():
    b = Board()
    t = TimedLift(None)
    t.observe(b.state(), loaded=False)
    assert not t.active and t.of(b.state()) != t.of(b.state())  # NaN, as before


def test_a_goal_over_the_top_is_cut_below_it():
    b = Board(up=1.15)
    t = lift(b)
    move(t, b, 0.40)
    assert b.h <= TABLE.top_m + 0.002


def test_a_motor_whose_duty_is_negative_upward_is_counted_up():
    """``vehicle.yaml lift.duty_sign`` -1: the board turns the sign for the press, STATE reports the duty it wrote."""
    b = Board()
    plain = b.state
    b.state = lambda: SimpleNamespace(**{**vars(plain()), "duty_e4": (0, 0, 0, -plain().duty_e4[3])})
    t = lift(b, duty_sign=-1)
    move(t, b, 0.1)
    assert b.h == pytest.approx(0.1, abs=0.003) and t.height_m == pytest.approx(b.h, abs=0.003)
