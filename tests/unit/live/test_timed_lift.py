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
    frame, way = None, 1 if goal > t.height_m else -1
    for i in range(ticks):
        if i % every == 0:
            frame = None if i in pause else t.step(goal, b.state(), way)
        t.observe(b.tick(frame), loaded=loaded)
        if t.done(goal, way) and i not in pause:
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
        t.step(0.05, b.state(), 1)
        b.us += 10_000  # armed, the press asked for, the H duty never there
        t.observe(b.state(), loaded=False)
        if t.done(0.05, 1):
            break
    assert t.done(0.05, 1) and t.short and t.height_m == 0.0 and i < 3000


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
    assert t.source == "encoder" and not t.active and t.of(b.state()) == 0.07 and t.step(0.1, b.state(), 1) is None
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


def test_a_stage_never_turns_the_forks_the_other_way():
    """Codex PR 3 round 1 P1: the encoder lost at -4.9 mm while lowering raised the forks by 28 mm."""
    b = Board(valid=True)
    b.h = -0.0049
    t = TimedLift(TABLE)
    t.observe(b.state(), loaded=True)
    b.valid = False
    t.observe(b.tick(None), loaded=True)
    assert t.active and t.height_m == 0.0 and t.done(0.0, -1) and t.step(0.0, b.state(), -1) is None
    b = Board(height=0.06)
    t = TimedLift(TABLE)
    t.observe(b.state(), loaded=True)
    t.est.set_height(0.06)
    assert t.step(0.05, b.state(), 1) is None and t.done(0.05, 1)  # past the goal: not brought back down


@pytest.mark.parametrize("before,after", [(10.0, 9.0), (9.0, 10.0)])
def test_a_battery_that_changes_under_the_drive_does_not_end_it_off_the_goal(before, after):
    """Codex PR 3 round 1 P2: the way driven ends it, at each moment's battery, not the time reckoned at its start."""
    table = LiftTimedTable(up_mps=0.02, down_mps=0.03, top_m=0.28, start_delay_s=0.1, battery_v=10.0)
    b = Board(up=before / 10.0)
    t, frame = TimedLift(table), None
    t.observe(b.state(), loaded=False, volts=before)
    for i in range(4000):
        frame = t.step(0.2, b.state(), 1)
        volts = before if i < 50 else after
        b.up = 0.02 * volts / 10.0
        t.observe(b.tick(frame), loaded=False, volts=volts)
        if t.done(0.2, 1):
            break
    assert t.height_m == pytest.approx(0.2, abs=0.003) and b.h == pytest.approx(0.2, abs=0.004) and not t.short


def test_an_encoder_back_in_a_run_that_started_without_it_is_unproven_and_a_reboot_drops_the_drive():
    b = Board()
    t = lift(b)
    t.waived = True
    assert not t.unproven
    t.step(0.1, b.state(), 1)
    assert t._drive is not None  # noqa: SLF001
    b.valid, b.gen = True, 2
    t.observe(b.tick(None), loaded=False)
    assert not t.active and t.unproven
    b = Board()
    t = lift(b)
    t.step(0.1, b.state(), 1)
    plain = b.state
    b.state = lambda: SimpleNamespace(**{**vars(plain()), "boot_id": 8, "mcu_time_us": 5})
    t.observe(b.state(), loaded=False)
    assert t._drive is None  # noqa: SLF001


def test_a_waived_encoder_back_for_a_moment_leaves_no_height():
    """Codex PR 3 round 2 P1: 210 mm read for a moment became the estimate, and the origin check opened again."""
    b = Board()
    t = lift(b)
    t.waived = True
    b.valid, b.gen, b.h = True, 2, 0.21
    t.observe(b.tick(None), loaded=False)
    assert t.unproven
    b.valid = False
    t.observe(b.tick(None), loaded=False)
    assert t.active and t.height_m == 0.0 and not t.done(0.2, 1)


def test_the_floor_confirmed_drops_the_last_drive():
    """Codex PR 3 round 2 P1: the next mission's raise to the same height was taken as already made."""
    b = Board()
    t = lift(b)
    move(t, b, 0.1)
    assert t.done(0.1, 1)
    b.h = 0.0
    t.floor()
    assert not t.done(0.1, 1)
    move(t, b, 0.1)
    assert b.h == pytest.approx(0.1, abs=0.003)


def test_a_start_with_the_waived_encoder_back_still_drops_the_old_count():
    """Codex PR 3 round 4 P1: the count was left at 80 mm, and taken up when the encoder went again in the insert."""
    b = Board()
    t = lift(b)
    t.waived = True
    move(t, b, 0.08)
    b.h, b.valid, b.gen = 0.0, True, 2
    t.observe(b.tick(None), loaded=False)
    assert not t.active and t.floor() == 0.0  # what is given out is the encoder's: nothing to move
    b.valid = False
    t.observe(b.tick(None), loaded=False)
    assert t.active and t.height_m == 0.0 and not t.done(0.08, 1)


def test_the_height_confirmed_on_a_support_moves_the_ones_kept_too():
    b = Board()
    t = lift(b)
    move(t, b, 0.12)
    st = b.state()
    t.observe(st, loaded=False)
    was = t.of(st)
    off = t.stands_at(0.10)
    assert off == pytest.approx(was - 0.10) and t.height_m == 0.10 and t.of(st) == pytest.approx(0.10)
    assert t.done(0.10, -1) and not t.done(0.0, -1)


def test_a_large_duty_climbs_as_the_consoles_press_does_and_is_the_tables_duty():
    """Lead 2026-12-21: the speeds and the start delay are measured with the console's soft start (Codex r1 P2)."""
    b = Board()
    t = TimedLift(LiftTimedTable(up_mps=0.02, down_mps=0.03, top_m=0.28, start_delay_s=0.1, up_duty=0.8, down_duty=0.8))
    t.observe(b.state(), loaded=False)
    t.floor()
    for goal, way in ((0.10, 1), (0.0, -1)):
        seen, frame = [], None
        for i in range(2000):
            if i % 2 == 0:
                frame = t.step(goal, b.state(), way)
            t.observe(b.tick(frame), loaded=False)
            seen.append(abs(b.duty))
            if t.done(goal, way):
                break
        starts = [i for i in range(1, len(seen)) if seen[i] and not seen[i - 1]] or [0]
        assert b.presses >= 2 and all(seen[i] == pytest.approx(0.35, abs=0.03) for i in starts)
        assert max(seen) == pytest.approx(0.8) and seen[starts[0] + 20] == pytest.approx(0.55, abs=0.04)
    assert not t.est.duty_differs


def on_current(b, amps):
    """The board's STATE with its H current: ``amps(board)`` while driven."""
    plain = b.state

    def state():
        s = plain()
        s.current_ma = (0, 0, 0, round(1000 * amps(b)) if s.duty_e4[3] else 0)
        return s
    b.state = state
    return b


def test_a_lowering_ends_when_the_floor_holds_the_motor():
    """Truck 2026-12-21: 0.6 A lowering, 5.4 A pushing on the floor; the time's margin alone pushed 1.6 s on."""
    b = on_current(Board(), lambda b: 5.4 if b.way < 0 and b.h == 0.0 else 2.4 if b.on_s < 0.12 else 0.6)
    t = lift(b)
    move(t, b, 0.10)
    took = move(t, b, 0.0)
    assert b.h == 0.0 and not t.short and took < 0.10 / 0.03 + 0.1 + 0.6  # one gap, two presses, no push
    assert t.done(0.0, -1) and t.step(0.0, b.state(), -1) is None  # and no press again


def test_a_lowering_held_well_above_the_floor_is_told():
    b = on_current(Board(), lambda b: 5.4 if b.way < 0 and b.h < 0.12 else 0.6)
    t = lift(b)
    move(t, b, 0.20)
    move(t, b, 0.0)
    assert t.short and b.h > 0.10


def test_a_raise_draws_what_it_needs():
    b = on_current(Board(), lambda b: 5.0)
    t = lift(b)
    move(t, b, 0.05)
    assert b.h == pytest.approx(0.05, abs=0.002) and not t.short


@pytest.mark.parametrize("lost", ("sense", "gap"))
def test_a_current_not_measured_holds_nothing(lost):
    """Codex 2026-12-21 P2: the board repeats the last current while its sense is invalid, and a hole has none."""
    b = on_current(Board(height=0.2), lambda b: 5.4)
    t = TimedLift(TABLE)
    t.observe(b.state(), loaded=False)
    t.stands_at(0.2)
    for i in range(100):
        s = b.tick(t.step(0.0, b.state(), -1), dt=0.12 if lost == "gap" and i % 10 == 0 else 0.01)
        if lost == "sense" and i % 4 == 0:
            s.fault_flags |= FaultFlag.CURRENT_SENSE_INVALID
        t.observe(s, loaded=False)
    assert not t.done(0.0, -1) and b.h < 0.18


def written(t, b, frame):
    """The frame of the tick goes out whole, as the loop tells it."""
    t.wrote(frame is not None)
    return b.tick(frame)


def chop(t, b, goal, on, off, *, let_go=True, ticks=20000):
    """The loop holds ``off`` ticks after every ``on`` ticks of asking (a wait of its own)."""
    way, frame, i = 1 if goal > t.height_m else -1, None, 0
    while i < ticks:
        if i % (on + off) < on:
            frame = t.step(goal, b.state(), way)
        else:
            frame = None
            if let_go:
                t.let_go()
        t.observe(written(t, b, frame), loaded=False)
        i += 1
        if t.done(goal, way):
            return i * 0.01
    raise AssertionError(f"never ended: {t.height_m} true {b.h}")


def test_presses_the_loops_own_waits_cut_are_not_counted():
    """HIL 1166799: 20 late maps cut a lowering's presses, the 21 allowed were spent and the forks stood at 0.12 m."""
    b = Board()
    t = lift(b)
    move(t, b, 0.15)
    chop(t, b, 0.0, 50, 10)
    assert b.presses > 20 and b.h == 0.0 and not t.short


def test_a_long_wait_of_the_loop_takes_nothing_off_the_drives_time():
    b = Board()
    t = lift(b)
    move(t, b, 0.05)
    chop(t, b, 0.0, 60, 1500)
    assert b.h == 0.0 and not t.short


def test_presses_cut_too_short_to_move_the_forks_end_by_the_time_the_height_needs():
    b = Board()
    t = lift(b)
    b.h = 0.05
    t.stands_at(0.05)
    took = chop(t, b, 0.0, 8, 10)  # each under the start delay
    need_s = (0.05 * 1.4 + 0.5 * 0.03) / 0.03
    assert t.short and b.h == 0.05 and need_s < took < t.limit_s() * 18 / 8 + 1.0
    assert t.limit_s() < 6 * need_s


def test_a_press_refused_at_its_first_byte_is_asked_for_afresh_and_its_end_counted():
    """Codex 2026-12-23 r1 P1, r2 P2: every press refused once, sent the next time, then ended by the board."""
    b = Board(cut_after_s=0.3)
    t = lift(b)
    move(t, b, 0.10)
    before, last, refused, first = b.presses, None, False, []
    for _ in range(6000):
        frame = t.step(0.0, b.state(), -1)
        if frame and not last and not refused:  # its first byte is refused: a hold goes instead
            t.let_go()
            frame, refused = None, True
        elif frame:
            first += [] if last else [frame[1]]
            refused = False
        last = frame
        t.observe(written(t, b, frame), loaded=False)
        if t.done(0.0, -1):
            break
    assert t.short and b.presses - before == t._drive["max"]  # noqa: SLF001
    assert len(set(first)) == 1 and first[0] == t.press.frame(-1, 0.0)[1]  # the soft start too


@pytest.mark.parametrize("wait_s", (0.08, 0.10, 0.20))
def test_a_wait_whose_frame_never_went_out_excuses_no_end_of_the_boards(wait_s):
    """Codex 2026-12-23 r2 P1: EAGAIN at the hold, the motor ran on and the board ended the press 150 ms later."""
    b = Board(cut_after_s=0.25)
    t = lift(b)
    move(t, b, 0.10)
    before, on = b.presses, 0
    for _ in range(6000):
        frame = t.step(0.0, b.state(), -1)
        on = on + 1 if frame else 0
        if on == round(wait_s * 100):
            t.let_go()
            state = b.tick(frame)  # nothing written: the last frame is still good
        else:
            state = written(t, b, frame)
        t.observe(state, loaded=False)
        if t.done(0.0, -1):
            break
    assert t.short and b.presses - before == t._drive["max"]  # noqa: SLF001


def test_a_press_a_hold_overtook_begins_afresh_and_the_boards_end_is_counted():
    """Codex 2026-12-23 r3 P1: the first frame never turned the motor on, holds went on for 0.24 s, and the press
    resumed at full duty with its end excused."""
    b = Board(cut_after_s=0.1)
    t = TimedLift(LiftTimedTable(up_mps=0.02, down_mps=0.03, top_m=0.28, start_delay_s=0.1, up_duty=0.6, down_duty=0.6))
    t.observe(b.state(), loaded=False)
    t.floor()
    move(t, b, 0.10)
    before, holds, lose, last, starts = b.presses, 0, True, None, []
    for _ in range(20000):
        frame = t.step(0.0, b.state(), -1)
        if holds:
            holds, frame = holds - 1, None
            t.let_go()
        starts += [frame[1]] if frame and not last else []
        last = frame
        t.wrote(frame is not None)
        if frame and lose:
            lose, holds, frame = False, 24, None  # overtaken on its way by the holds that follow
        t.observe(b.tick(frame), loaded=False)
        lose = lose or b.stopped
        if t.done(0.0, -1):
            break
    assert t.short and b.presses - before == t._drive["max"]  # noqa: SLF001
    assert starts and max(starts) < 0.4


@pytest.mark.parametrize("wait", (2, 10))
def test_a_motor_that_never_turns_ends_by_the_time_whatever_the_waits(wait):
    """Codex 2026-12-23 r3 P2: 20 ms of wait every 400 ms and no H at all: 38 s asked for of the 10.7 allowed."""
    b = Board()
    t = lift(b)
    b.h = 0.10
    t.stands_at(0.10)
    for i in range(20000):
        frame = t.step(0.0, b.state(), -1)
        if i % 40 >= 40 - wait:
            t.let_go()
            frame = None
        t.wrote(frame is not None)
        t.observe(b.tick(None), loaded=False)
        if t.done(0.0, -1):
            break
    assert t.short and i * 0.01 < t.limit_s() * 40 / (40 - wait)


def test_a_press_already_out_when_the_wait_came_ends_at_the_goal_without_another():
    """Codex 2026-12-23 r2 P2: sent, held before a STATE showed the motor on, and the late motion reached the goal."""
    b = Board(delay_s=0.0)
    t = lift(b)
    goal, before = 0.02, b.presses
    frame = t.step(goal, b.state(), 1)
    t.wrote(True)
    t.let_go()
    for _ in range(150):  # the hold is late on its way: the motor runs meanwhile
        t.observe(b.tick(frame), loaded=False)
    assert b.h > goal
    for _ in range(100):
        t.observe(written(t, b, t.step(goal, b.state(), 1)), loaded=False)
    assert t.done(goal, 1) and b.presses - before == 1


def test_the_wait_before_going_on_takes_nothing_off_the_time_left():
    """Codex 2026-12-23 r1 P2: nine seconds between the early end and ``again`` spent the next try's time."""
    b = Board(cut_after_s=0.3)
    t = lift(b)
    move(t, b, 0.10)
    move(t, b, 0.0)
    assert t.short
    for _ in range(3000):
        t.observe(b.tick(None), loaded=False)
    b.cut_after_s, before = None, b.presses
    t.again()
    move(t, b, 0.0)
    assert b.presses > before and b.h == 0.0 and not t.short


def test_a_lowering_the_floor_held_has_landed_and_one_that_ended_by_its_time_has_not():
    held = on_current(Board(), lambda b: 5.4 if b.way < 0 and b.h == 0.0 else 0.6)
    t = lift(held)
    move(t, held, 0.10)
    assert t.landed_m is None
    move(t, held, 0.0)
    assert t.landed_m == pytest.approx(0.0, abs=0.02)
    plain = Board()
    t = lift(plain)
    move(t, plain, 0.10)
    move(t, plain, 0.0)
    assert t.landed_m is None and not t.short


def test_a_lowering_not_known_to_have_landed_goes_on_once_more_even_with_its_height_used_up():
    b = Board()
    t = lift(b)
    move(t, b, 0.10)
    move(t, b, 0.0)
    b.state = on_current(b, lambda b: 5.4 if b.way < 0 and b.h == 0.0 else 0.6).state  # the current is told again
    t.press_on()
    assert not t.done(0.0, -1)
    move(t, b, 0.0)
    assert t.landed_m is not None and b.h == 0.0


def test_the_floor_told_forgets_the_landing():
    b = on_current(Board(), lambda b: 5.4 if b.way < 0 and b.h == 0.0 else 0.6)
    t = lift(b)
    move(t, b, 0.10)
    move(t, b, 0.0)
    t.floor()
    assert t.landed_m is None


# ---------------------------------------------------------------- to the very top (docs/plans/2026-12-29-drop-height.md)
class Topped(Board):
    """Its forks stand at ``top`` m; the motor then draws what a held one does, ``held_ma``, else 1200."""

    def __init__(self, *, top=0.28, held_ma=5200, way_ma=1200, **kw):
        super().__init__(**kw)
        self.top, self.held_ma, self.way_ma, self.stood_s = top, held_ma, way_ma, 0.0

    def state(self):
        s = super().state()
        s.current_ma = (0, 0, 0, 0 if not self.duty else self.held_ma if self.duty > 0 and self.h >= self.top else self.way_ma if self.duty > 0 else 600)
        return s

    def tick(self, frame, dt=0.01):
        super().tick(frame, dt)
        self.h = min(self.h, self.top)
        self.stood_s += dt if self.duty > 0 and self.h >= self.top else 0.0
        return self.state()


@pytest.mark.parametrize("up", [0.85, 1.0, 1.15])
def test_the_way_to_the_top_ends_where_it_holds_the_motor_whatever_the_speed(up):
    b = Topped(up=up)
    t = lift(b)
    move(t, b, TABLE.top_m)
    assert b.h == 0.28 and b.stood_s <= 0.25 and not t.short
    assert t.height_m == TABLE.top_m and t.error_m == 0.0  # known, not reckoned
    move(t, b, 0.0)
    assert b.h == 0.0 and not t.short


@pytest.mark.parametrize("up", [0.85, 1.0, 1.15])
def test_a_top_that_is_not_felt_is_reached_all_the_same(up):
    b = Topped(up=up, held_ma=600)
    t = lift(b)
    move(t, b, TABLE.top_m)
    assert b.h == pytest.approx(0.28, abs=0.002) and not t.short and b.stood_s < 6.0


def test_a_current_up_well_below_the_top_is_not_the_top():
    b = Topped(top=0.10)
    t = lift(b)
    move(t, b, TABLE.top_m)
    assert b.presses > 2 and b.stood_s > 1.0  # pressed for its time, as any other raise


def test_any_other_goal_still_stays_below_the_top():
    b = Topped(up=1.15)
    t = lift(b)
    move(t, b, 0.27)
    assert b.stood_s <= 0.02  # as fast as the table allows for, it ends there: never pressed on


@pytest.mark.parametrize("up", [0.85, 1.0])
def test_a_load_that_draws_as_much_all_the_way_is_not_taken_for_the_top(up):
    """Codex: 3 A on the way up of a loaded lift would have ended it 4 to 8 cm below the height it was then said to have."""
    b = Topped(up=up, way_ma=3300, held_ma=5600)
    t = lift(b)
    move(t, b, TABLE.top_m)
    assert b.h == pytest.approx(0.28, abs=0.002) and t.height_m == TABLE.top_m and not t.short


def test_off_a_high_platform_the_forks_still_go_up_the_little_way():
    """Codex: a goal over the reckoned limit was cut below where they stood, and the blades were pulled out along the platform."""
    b = Topped()
    t = lift(b)
    move(t, b, TABLE.top_m)
    at = b.h = TABLE.top_m - 0.03
    t.stands_at(at)
    assert not t.done(at + 0.01, 1)
    move(t, b, at + 0.01)
    assert b.h == pytest.approx(at + 0.01, abs=0.002) and b.stood_s <= 0.25


@pytest.mark.parametrize("before_s", [0.02, 0.03])
def test_a_press_cut_as_the_forks_touched_is_not_made_again(before_s):
    """Codex 2026-12-29: cut 20 ms before the touch was told, the lowering onto a platform was pressed on from there."""
    b = on_current(Board(height=0.10), lambda b: 1600 / 1000 if b.way < 0 and b.h <= 0.05 else 0.6)
    t = TimedLift(TABLE)
    t.observe(b.state(), loaded=False)
    t.stands_at(0.10)
    n = cut = 0
    for _ in range(2000):
        frame = t.step(0.03, b.state(), -1)
        if b.way < 0 and b.h <= 0.05:
            n += 1
        if n and n >= round(before_s * 100) and not cut:
            cut, frame = 1, None
        s = b.tick(frame)
        t.observe(s, loaded=False)
        if t.done(0.03, -1):
            break
    assert t.done(0.03, -1) and t.landed_m is not None and b.presses == 1


def test_a_lowering_gone_on_with_after_such_a_cut_is_driven_not_taken_for_over():
    """Codex: the cut kept, ``press_on`` was over with the next STATE, nothing driven, 7 cm up."""
    b = on_current(Board(height=0.10), lambda b: 1.6 if b.way < 0 and 0.066 < b.h <= 0.07 else 0.6)
    t = TimedLift(TABLE)
    t.observe(b.state(), loaded=False)
    t.stands_at(0.10)
    move(t, b, 0.0)
    assert b.h > 0.05 and t.short
    b.state = on_current(b, lambda b: 0.6).state
    t.press_on()
    move(t, b, 0.0)
    assert b.h == 0.0


def onto(b, over=None):
    """Down from 0.20 to a platform at 0.10, the first look come."""
    t = lift(b)
    b.h = 0.20
    t.stands_at(0.20)
    t.eye, t.support_m = "support", 0.10
    frame = None
    for i in range(4000):
        if i % 2 == 0:
            frame = t.step(0.0, b.state(), -1)
        t.observe(b.tick(frame), loaded=False)
        if t.looking:
            return t
    raise AssertionError("no look")


def test_one_frame_without_the_platform_brings_the_forks_no_nearer():
    b = Board(down=1.15)
    t = onto(b)
    whole = t.limit_s()
    for _ in range(3):
        t.looked(None, None)
    assert t.looking and t.step(0.0, b.state(), -1) is None
    t.looked(b.h, b.h - 0.10)
    assert t.done(0.0, -1) and t.over_m == pytest.approx(b.h - 0.10)
    b = Board(down=1.15)
    t = onto(b)
    for _ in range(4):
        t.looked(None, None)
    assert not t.looking and t._drive["dir"] == -1  # not to be seen from here: a piece nearer
    t._to_the_end(t._drive)
    assert t.limit_s() >= whole - 8.0  # given up, the time its looks took is its own yet


def test_a_short_way_up_off_the_platform_taken_up_again_has_only_its_rest_to_go():
    b = Board()
    t = onto(b)
    t.looked(0.0995, -0.0005)
    d = t._drive
    assert d["dir"] == 1 and d["need_m"] < 0.01
    d["ended"] = True
    assert t.press_on() and t._drive["need_m"] < 0.01  # half a second of the lift more took the pallet up again


@pytest.mark.parametrize("up", [0.7, 1.0, 1.3])
@pytest.mark.parametrize("dead_s", [0.0, 0.1, 0.2])
def test_what_a_short_press_loses_is_learnt_from_the_camera(up, dead_s):
    """``dead_s``: before the forks move in truth; the table says 0.1 and :data:`TAP_DEAD_S` more. The mock's lift, with none, went 19 mm
    where 7.5 were asked and swung about the goal (2026-12-30)."""
    b = Board(up=up, delay_s=dead_s)
    t = lift(b)
    t.eye, frame, looks = "raise", None, 0
    for i in range(6000):
        if i % 2 == 0:
            frame = t.step(0.10, b.state(), 1)
        t.observe(b.tick(frame), loaded=False)
        if t.looking and i % 20 == 0:
            t.looked(b.h, None)
            looks += 1
        if t.done(0.10, 1):
            break
    assert b.h == pytest.approx(0.10, abs=0.005) and looks <= 4
    assert not t.looking  # over: the camera goes back to its own pace
