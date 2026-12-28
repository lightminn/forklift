"""The wait's axis watch with the measured play table (docs/plans/2026-12-22-operating-link-play.md 2a, Codex r1-r2 P2):
leaving a wait, straight may ask the motor over the play -- 2-3 deg for the same wheels, more than the watch's 0.02 rad on
the first DRIVE's STATE. What a DRIVE written since the hold asked of the motor is no move of its own; past it still is."""

from dataclasses import replace

import pytest
import real_loop_rig as rig
from test_real_loop_6a_gate import driving, holding, installing
from test_real_loop_cusp_presteer import moving
from test_real_loop_stop_replan import drives_since

from forklift_core.live import real_loop as rl
from forklift_core.live.output_book import Frame
from forklift_core.plant import steer_link
from forklift_core.plant.link_play import LinkPlay


def table(monkeypatch):
    play = LinkPlay(steer_link.load(use="loose"), rig.KIN.cfg.steering)
    monkeypatch.setattr(rig.KIN, "play", play)


class Watch:
    """The watch over frames really booked and STATEs naming them, in the loop's order (judge, book, end)."""

    def __init__(self, r):
        self.r, self.seq, self.loop = r, 100, r.loop
        self.loop.book.frames, self.loop.book.confirmed, self.loop._axis = [], None, None  # noqa: SLF001
        self.loop._axis_trip = self.loop._stand = None  # noqa: SLF001
        self.last = (0.0,)

    def write(self, kind, q, speed=0.0, asks=True):
        self.seq += 1
        st = self.r.mcu.state()
        f = Frame(self.seq, st.boot_id, st.arm_gen, 1 << 62, speed, 0.0, (q,), float(self.r.mcu.lift), True, kind,
                  written_ns=self.r.now, asks_steer=asks)
        self.loop.book.queued(f)
        if kind == "hold":
            self.loop._axis_start(f)  # noqa: SLF001
        else:
            self.loop._axis_drive(f, self.last)  # noqa: SLF001
        self.last = (q,)
        return self.seq

    def state(self, seq, q):
        """The trip after a STATE that names ``seq``; the watch may have ended."""
        st = replace(self.r.mcu.state(), steering_rad=q, last_rx_seq=seq)
        self.loop._axis_judge(st)  # noqa: SLF001
        self.loop.book.on_state(st, self.r.now + 1)
        self.loop._axis_end(st, self.r.now + 1)  # noqa: SLF001
        return self.loop._axis_trip  # noqa: SLF001


def watch(monkeypatch, with_table=True):
    if with_table:
        table(monkeypatch)
    return Watch(driving())


@pytest.mark.parametrize("speed", (0.1, 0.0))
def test_a_move_a_taken_drive_asked_is_no_move_of_its_own_and_past_it_is(monkeypatch, speed):
    """Held at 0 and again at +0.012, then +0.032 asked (driving, or a lift's zero wheels) and turned to."""
    for q, want in ((0.025, None), (0.051, None), (0.053, "steer"), (-0.021, "steer")):
        w = watch(monkeypatch)
        w.state(w.write("hold", 0.0), 0.0)
        w.state(w.write("hold", 0.012), 0.012)
        assert w.state(w.write("drive", 0.032, speed), q) == want, q
        monkeypatch.undo()


def test_a_drive_the_mcu_has_not_taken_excuses_nothing(monkeypatch):
    """Codex 2a r3 P1-1: written, but the STATE still names the hold; and with two written only the first taken."""
    w = watch(monkeypatch)
    hold = w.write("hold", 0.0)
    assert w.state(hold, 0.016) is None
    first = w.write("drive", 0.020, 0.1)
    assert w.state(hold, 0.025) == "steer"
    w = Watch(w.r)
    w.state(w.write("hold", 0.0), 0.0)
    first = w.write("drive", 0.020, 0.1)
    w.write("drive", 0.060, 0.1)
    assert w.state(first, 0.045) == "steer"


def test_a_wait_again_watches_from_its_own_hold_and_no_wider(monkeypatch):
    """Codex 2a r3 P1-2: a drive taken once, then a wait again before the watch ended: the hold's own angle is watched, and
    what the drive asked is no longer free once the motor came back."""
    w = watch(monkeypatch)
    w.state(w.write("hold", 0.0), 0.0)
    assert w.state(w.write("drive", 0.020, 0.1), 0.0) is None
    hold = w.write("hold", 0.0)
    assert w.loop._axis is not None and w.state(hold, 0.0) is None  # noqa: SLF001
    assert w.state(hold, 0.025) == "steer"


def test_a_wait_again_further_over_the_play_is_not_stopped(monkeypatch):
    """The motor on its way at the wait: held where it was read, still a little past it when the hold is taken."""
    w = watch(monkeypatch)
    w.state(w.write("hold", 0.0), 0.0)
    drive = w.write("drive", 0.040, 0.1)
    assert w.state(drive, 0.015) is None
    hold = w.write("hold", 0.015)
    assert w.state(hold, 0.038) is None and w.state(hold, 0.016) is None
    assert w.state(hold, 0.034) is None and w.state(hold, 0.037) == "steer"


def test_a_motor_still_turning_to_the_last_drive_as_the_wait_begins_is_not_stopped(monkeypatch):
    """The drive before the wait still acts until the hold is taken; from there the way back only."""
    w = watch(monkeypatch)
    drive = w.write("drive", 0.060, 0.1)
    w.state(drive, 0.0)
    hold = w.write("hold", 0.010)
    assert w.state(drive, 0.045) is None and w.state(hold, 0.048) is None and w.state(hold, 0.012) is None
    assert w.state(hold, 0.033) == "steer"


def test_a_first_state_that_already_names_the_hold_is_not_stopped(monkeypatch):
    """Codex 2a r5 P2: the STATEs between lost, the drive before the wait turned the motor on until the hold came."""
    w = watch(monkeypatch)
    w.state(w.write("drive", 0.400, 0.1), 0.180)
    hold = w.write("hold", 0.180)
    assert w.state(hold, 0.202) is None and w.state(hold, 0.190) is None and w.state(hold, 0.202) is None
    assert w.state(hold, 0.213) == "steer"


def test_a_drive_that_keeps_the_steering_takes_over_no_move_between_waits(monkeypatch):
    """Codex 2a r5 P1: a wait and a standing DRIVE that holds the steering in turn, the motor creeping by itself."""
    w = watch(monkeypatch)
    q, last, trip = 0.0, 0.0, None
    w.state(w.write("hold", 0.0), 0.0)
    for k in range(10):
        seq = w.write("drive", last, asks=False) if k % 2 == 0 else w.write("hold", q)
        last = q if k % 2 else last
        q += 0.004
        trip = w.state(seq, q)
        if trip:
            break
    assert trip == "steer" and 0.020 < q < 0.030


def test_the_hold_is_the_reference_again_after_a_state_that_names_the_drive_before(monkeypatch):
    """Codex 2a r7 P2: a hand-over at 0 confirmed, a new watch at +0.016, its first STATE still naming the hand-over."""
    w = watch(monkeypatch)
    hand = w.write("drive", 0.0, asks=False)
    w.state(hand, 0.016)
    hold = w.write("hold", 0.016)
    assert w.state(hand, 0.016) is None and w.state(hold, 0.016) is None
    assert w.state(hold, 0.0) is None and w.state(hold, -0.008) == "steer"


def test_the_hold_is_the_reference_too_when_a_drive_written_before_it_is_confirmed_after(monkeypatch):
    """Codex 2a r9 P2: no STATE lost, only the time between a write and the STATE that names it."""
    w = watch(monkeypatch)
    drive = w.write("drive", 0.032, 0.1)
    w.state(drive, 0.032)
    keep = w.write("drive", 0.032, asks=False)
    w.state(drive, 0.024)
    hold = w.write("hold", 0.024)
    assert w.state(keep, 0.024) is None and w.state(hold, 0.024) is None
    assert w.state(hold, 0.048) == "steer"


def test_a_drive_that_keeps_the_steering_ends_what_the_one_before_asked(monkeypatch):
    """Codex 2a r8 P2: two holds lost around it; the motor back at 0 then creeps under it, and a hold is written there."""
    w = watch(monkeypatch)
    w.state(w.write("hold", 0.0), 0.0)
    drive = w.write("drive", 0.020, 0.1)
    w.state(drive, 0.0)
    w.write("hold", 0.0)  # lost
    w.state(drive, 0.0)
    hand = w.write("drive", 0.0, asks=False)
    w.state(hand, 0.0)
    w.write("hold", 0.0)  # lost
    assert w.state(hand, 0.004) is None and w.state(hand, 0.008) is None
    hold = w.write("hold", 0.008)
    assert w.state(hold, 0.012) is None and w.state(hold, 0.024) == "steer"


def test_a_drive_the_mcu_had_not_confirmed_as_the_wait_began_excuses_nothing(monkeypatch):
    """Codex 2a r6 P2-1: written, lost on the way; the first STATE still names the one before it."""
    w = watch(monkeypatch)
    first = w.write("drive", 0.0, 0.1)
    w.state(first, 0.0)
    w.write("drive", 0.020, 0.1)
    w.write("hold", 0.0)
    assert w.state(first, 0.025) == "steer"


def test_a_target_that_leaves_the_motor_where_it_is_asks_nothing(monkeypatch):
    """Codex 2a r6 P2-2, P2-3: the table answers the reading itself where the wheels already are; and a DRIVE of zero
    wheels that steers does ask."""
    table(monkeypatch)
    r = driving()
    r.tick(3)
    now, core = r.now, r.core
    t, q = r.loop._t(now), float(r.mcu.state().steering_rad)  # noqa: SLF001

    def booked(seq, motor):
        core.steer_asked = {"t": t, "target_rad": 0.0, "motor_rad": motor, "moves": motor != q}
        r.loop._book(now, seq, 0.0, 0.0, (motor,), 0.0, True, "drive")  # noqa: SLF001
        return r.loop.book.frames[-1].asks_steer

    assert booked(901, q) is False and booked(902, q + 0.03) is True
    play = rig.KIN.play
    at = play.wheel(q)
    core._real_play_motor(t, play, (rig.KIN.cfg.steering.angle(rig.KIN.cfg.steering.curvature(at)),), q)  # noqa: SLF001
    assert core.steer_asked["moves"] is False
    core._real_play_motor(t, play, (0.3,), q)  # noqa: SLF001
    assert core.steer_asked["moves"] is True


def test_the_loops_drives_say_whether_they_steer(monkeypatch):
    """Through the loop's own ticks: turned to a curve, asked; straight with the wheels there already or held, not."""
    table(monkeypatch)
    r = driving()
    frame = lambda: next(f for f in (*r.loop.book.frames[::-1], r.loop.book.confirmed) if f and f.kind == "drive")  # noqa: E731
    r.tick(3)
    assert frame().speed_mps != 0.0 and not frame().asks_steer
    real = r.core._real_play_target  # noqa: SLF001
    monkeypatch.setattr(r.core, "_real_play_target", lambda t, p, _target, *a: real(t, p, (0.3,), *a))
    r.tick(1)
    assert frame().asks_steer
    monkeypatch.setattr(r.core, "_real_play_target", lambda t, p, target, *a: setattr(r.core, "steer_asked", None) or target)
    r.tick(3)
    assert not frame().asks_steer


def test_a_wait_again_does_not_take_over_a_move_the_other_way(monkeypatch):
    """Codex 2a r4 P1-1: the DRIVE asked down, the motor went up inside the tolerance; the next hold is written there."""
    w = watch(monkeypatch)
    w.state(w.write("hold", 0.0), 0.0)
    assert w.state(w.write("drive", -0.020, 0.1), 0.012) is None
    hold = w.write("hold", 0.012)
    assert w.state(hold, 0.015) is None and w.state(hold, 0.025) == "steer"


def test_an_earlier_drives_angle_is_not_kept_for_the_next_one(monkeypatch):
    """Codex 2a r4 P1-2: a hold lost between two DRIVEs taken, one asking up and one down."""
    w = watch(monkeypatch)
    w.state(w.write("hold", 0.0), 0.0)
    up = w.write("drive", 0.020, 0.1)
    assert w.state(up, 0.0) is None
    w.write("hold", 0.0)  # never taken
    assert w.state(up, 0.0) is None
    assert w.state(w.write("drive", -0.020, 0.1), 0.0) is None
    assert w.state(w.seq, 0.025) == "steer"


def test_a_motor_going_back_from_a_drives_angle_is_a_move_of_its_own(monkeypatch):
    w = watch(monkeypatch)
    w.state(w.write("hold", 0.0), 0.0)
    drive = w.write("drive", 0.060, 0.1)
    w.write("hold", 0.0)  # keeps the watch on, not taken yet
    assert w.state(drive, 0.030) is None and w.state(drive, 0.055) is None and w.state(drive, 0.030) == "steer"


def test_holds_alone_keep_the_first_angle(monkeypatch):
    w = watch(monkeypatch)
    for q in (0.0, 0.008, 0.016):
        assert w.state(w.write("hold", q), q) is None
    w.write("drive", 0.030, 0.1)  # never taken
    assert w.state(w.write("hold", 0.019), 0.021) == "steer"


def test_without_the_table_the_watch_is_as_it_was(monkeypatch):
    w = watch(monkeypatch, with_table=False)
    w.state(w.write("hold", 0.0), 0.0)
    assert w.state(w.write("drive", 0.032, 0.1), 0.021) == "steer"


@pytest.mark.parametrize("alternate", (False, True))
def test_a_wait_left_over_the_play_drives_on_and_is_not_stopped(monkeypatch, alternate):
    """The whole way: a real hold at 0, the motor drifted +0.012 in it, straight asked; and the same with a wait on every
    other tick (Codex r2 P2-1: a hand-over frame each time would never let it drive)."""
    table(monkeypatch)
    r = driving()
    r.mcu.q = 0.0
    holding(r)
    r.loop._axis["q0"] = 0.0  # noqa: SLF001
    r.mcu.q = 0.012
    k = len(r.transport.sent)
    r.loop.evidence = r._ev0  # noqa: SLF001 -- the snapshot installed: the wait ends
    for n in range(200):
        rec = r.tick()
        assert "wait_axis_moved" not in str(rec.reason), rec.reason
        if len(moving(drives_since(r, k))) >= 5:
            break
        if alternate:
            if n % 2 == 0:
                r._ev0 = installing(r)  # noqa: SLF001
            else:
                r.loop.evidence = r._ev0  # noqa: SLF001
    frames = moving(drives_since(r, k))
    assert len(frames) >= 5 and max(abs(m.steering_rad) for m in frames) > rl.WAIT_STEER_MOVE_RAD


# --- the whole stand (Codex 2a r6 P1 and the fix's r1), with and without the table ---------------------------------------
def standing_drive(w, q, with_table):
    """The backoff's hand-over: wheels 0 at the angle written last. Only the table's book tells it keeps the steering."""
    return w.write("drive", q, asks=not with_table)


@pytest.mark.parametrize("with_table", (True, False))
@pytest.mark.parametrize("way", (1, -1))
def test_a_creeping_motor_is_stopped_over_waits_and_standing_drives_in_turn(monkeypatch, with_table, way):
    """Two STATEs name each: every standing DRIVE ends the watch, and the next hold began it anew where the motor was."""
    w = watch(monkeypatch, with_table)
    q = 0.0
    trip = w.state(w.write("hold", 0.0), 0.0)
    for k in range(40):
        seq = standing_drive(w, w.last[0], with_table) if k % 2 == 0 else w.write("hold", q)
        for _ in range(2):
            q += 0.002 * way
            trip = trip or w.state(seq, q)
        if trip:
            break
    assert trip == "steer" and 0.020 < abs(q) < 0.030


@pytest.mark.parametrize("with_table", (True, False))
def test_a_motor_turning_away_from_what_standing_drives_ask_is_stopped(monkeypatch, with_table):
    """A lift's DRIVEs ask straight, the motor goes the other way: asking excuses the way asked, not the other."""
    w = watch(monkeypatch, with_table)
    q = -0.008
    trip = w.state(w.write("hold", q), q)
    for k in range(40):
        seq = w.write("drive", min(0.0, w.last[0] + 0.020)) if k % 2 == 0 else w.write("hold", q)
        for _ in range(2):
            q -= 0.002
            trip = trip or w.state(seq, q)
        if trip:
            break
    assert trip == "steer" and -0.038 < q < -0.028


@pytest.mark.parametrize("with_table", (True, False))
def test_a_motor_creeping_back_from_where_the_stand_steered_it_is_stopped(monkeypatch, with_table):
    w = watch(monkeypatch, with_table)
    w.state(w.write("hold", 0.0), 0.0)
    q = 0.0
    for _ in range(2):
        w.state(standing_drive(w, 0.0, with_table), 0.0)
    for k in range(1, 11):  # turned to 0.2 standing
        q = 0.020 * k
        assert w.state(w.write("drive", q), q) is None
    trip = None
    for k in range(40):
        seq = standing_drive(w, w.last[0], with_table) if k % 2 else w.write("hold", q)
        for _ in range(2):
            q -= 0.002
            trip = trip or w.state(seq, q)
        if trip:
            break
    assert trip == "steer" and 0.170 < q < 0.181


def test_a_motor_that_went_where_it_was_asked_is_not_stopped_at_the_next_wait(monkeypatch):
    """The drive before the wait still turns it over two holds, then it rests through the hand-over and a hold."""
    w = watch(monkeypatch)
    before = w.write("drive", 0.060, 0.1)
    w.state(before, 0.0)
    w.write("hold", 0.010)
    for q in (0.018, 0.026, 0.034):
        assert w.state(before, q) is None
    assert w.state(w.write("hold", 0.034), 0.034) is None
    hand = standing_drive(w, 0.034, True)
    assert w.state(hand, 0.034) is None and w.state(hand, 0.034) is None and w.loop._axis is None  # noqa: SLF001
    assert w.state(w.write("hold", 0.034), 0.034) is None


def test_the_way_the_drive_before_asked_stays_open_until_the_next_is_taken(monkeypatch):
    """The fix's r2 P2: going to 0.040 as the hold is written, a lift's DRIVE written before the hold is taken."""
    w = watch(monkeypatch)
    before = w.write("drive", 0.040, 0.1)
    w.state(before, 0.110)
    hold = w.write("hold", 0.100)
    for q in (0.090, 0.080):
        assert w.state(before, q) is None
    lift = w.write("drive", 0.080)
    assert [w.state(before, q) for q in (0.070, 0.061)] == [None, None]
    assert w.state(hold, 0.054) is None and w.state(lift, 0.070) is None and w.state(lift, 0.080) is None


@pytest.mark.parametrize("with_table", (True, False))
def test_what_the_drive_before_the_stand_asked_does_not_excuse_a_later_creep(monkeypatch, with_table):
    """The fix's r2 P2: 0.060 asked before, the motor at rest at 0.010 through the hold, then creeping that way."""
    w = watch(monkeypatch, with_table)
    before = w.write("drive", 0.060, 0.1)
    w.state(before, 0.010)
    hold = w.write("hold", 0.010)
    assert [w.state(hold, 0.010) for _ in range(5)] == [None] * 5
    q, trip = 0.010, None
    for k in range(40):
        seq = standing_drive(w, w.last[0], with_table) if k % 2 == 0 else w.write("hold", q)
        for _ in range(2):
            q += 0.002
            trip = trip or w.state(seq, q)
        if trip:
            break
    assert trip == "steer" and 0.030 < q < 0.040


@pytest.mark.parametrize("with_table", (True, False))
def test_a_turn_asked_twice_whose_first_no_state_names_is_a_turn(monkeypatch, with_table):
    """The fix's r3 P2: both taken between two STATEs; the second, at the first's angle, keeps no steering."""
    w = watch(monkeypatch, with_table)
    w.state(w.write("hold", 0.030), 0.030)
    assert w.state(w.write("hold", 0.016), 0.016) is None
    w.write("drive", 0.0)
    again = w.write("drive", 0.0)
    assert [w.state(again, q) for q in (0.016, 0.014)] == [None, None]
    assert w.state(w.write("drive", 0.0), 0.006) is None
    assert w.state(w.write("hold", 0.006), 0.006) is None


@pytest.mark.parametrize("with_table", (True, False))
def test_a_turn_asked_again_and_cut_by_a_wait_does_not_excuse_a_later_creep(monkeypatch, with_table):
    """The fix's r3 P2: straight asked standing, asked again, a wait at 0.060; the motor rests there, then creeps on."""
    w = watch(monkeypatch, with_table)
    w.state(w.write("hold", 0.080), 0.080)
    for _ in range(2):
        w.state(standing_drive(w, 0.080, with_table), 0.080)
    for q in (0.070, 0.060):
        assert w.state(w.write("drive", 0.0), q) is None
    hold = w.write("hold", 0.060)
    assert [w.state(hold, 0.060) for _ in range(5)] == [None] * 5
    q, trip = 0.060, None
    for k in range(40):
        seq = standing_drive(w, w.last[0], with_table) if k % 2 == 0 else w.write("hold", q)
        for _ in range(2):
            q -= 0.002
            trip = trip or w.state(seq, q)
        if trip:
            break
    assert trip == "steer" and 0.030 < q < 0.040


@pytest.mark.parametrize("with_table", (True, False))
def test_a_reverse_asked_after_the_settling_of_the_wait_is_not_stopped(monkeypatch, with_table):
    """0.030 settling to 0.016 in the wait, the hand-over, a hold in place of the first DRIVE, then straight asked."""
    w = watch(monkeypatch, with_table)
    w.state(w.write("hold", 0.030), 0.030)
    assert w.state(w.write("hold", 0.016), 0.016) is None
    hand = standing_drive(w, 0.016, with_table)
    assert w.state(hand, 0.016) is None and w.state(hand, 0.016) is None
    assert w.state(w.write("hold", 0.016), 0.016) is None
    assert w.state(w.write("drive", 0.0, -0.1), 0.008) is None


@pytest.mark.parametrize("with_table", (True, False))
def test_a_rolling_drive_begins_the_next_wait_anew(monkeypatch, with_table):
    """Written during the watch or after it."""
    for during in (True, False):
        w = watch(monkeypatch, with_table)
        w.state(w.write("hold", 0.0), 0.0)
        if not during:
            keep = standing_drive(w, 0.0, with_table)
            assert w.state(keep, 0.0) is None and w.state(keep, 0.0) is None and w.loop._axis is None  # noqa: SLF001
        drive = w.write("drive", 0.0, 0.1)
        assert w.state(drive, 0.015) is None and w.state(drive, 0.015) is None
        assert w.loop._axis is None and w.loop._stand is None  # noqa: SLF001
        assert w.state(w.write("hold", 0.030), 0.030) is None
        monkeypatch.undo()


def test_the_loop_itself_keeps_the_stand_until_the_truck_drives():
    r = holding(driving())
    assert r.loop._stand is not None  # noqa: SLF001
    r.loop.evidence = r._ev0  # noqa: SLF001
    for _ in range(40):
        r.tick(1)
        if r.loop._axis is None:  # noqa: SLF001
            break
    assert r.loop._axis is None and r.loop._stand is None  # noqa: SLF001


@pytest.mark.parametrize("drives", (1, 3))
def test_a_motor_that_backs_away_between_drives_and_waits_is_stopped_the_second_time(monkeypatch, drives):
    """Codex 3a impl r1-r2: a wait is held at the angle read, which may lie behind where the motor had come to; it may be
    sent back there, so the reading alone does not tell it from a creep. Once in a stand: the next wait is not taken."""
    w = watch(monkeypatch)
    w.state(w.write("hold", 0.0), 0.0)
    for q in (0.04, 0.08, 0.12):
        assert w.state(w.write("drive", q), q) is None
    ask = 0.12
    for k in range(drives):  # backing 0.03 under them
        ask += 0.02
        assert w.state(w.write("drive", ask), 0.12 - 0.03 * (k + 1) / drives) is None
    assert w.loop._axis is None and w.loop._stand is not None  # noqa: SLF001
    first = w.write("hold", 0.09)
    assert w.state(first, 0.09) is None and w.state(first, 0.075) is None
    for _ in range(3):
        ask += 0.02
        assert w.state(w.write("drive", ask), 0.075) is None
    assert w.loop._axis is None  # noqa: SLF001
    for k in range(drives):  # and again
        ask += 0.02
        assert w.state(w.write("drive", ask), 0.075 - 0.015 * (k + 1) / drives) is None
    assert w.state(w.write("hold", 0.06), 0.06) == "steer"


def test_a_motor_that_settles_back_in_the_play_as_the_truck_waits_ends_nothing(monkeypatch):
    """The truck, 2026-12-28 (op2): turned to -0.101 and let go in a 0.2 s wait, the motor came back by 0.028 with the wheels
    where they were, and the run ended for a person. Told once a stand."""
    table(monkeypatch)
    r = holding(driving())
    q0 = r.mcu.q
    for _ in range(2):
        r.mcu.q -= 0.025  # it had come up to here
        rec = r.tick()
        assert rec.branch != "emergency" and r.core.commands.status == "running", rec.reason
    slip, = r.loop.axis_slips
    assert slip["q_rad"] == pytest.approx(q0 - 0.025, abs=1e-6) and slip["q0_rad"] == pytest.approx(q0, abs=1e-6)


def test_what_a_stand_let_pass_is_no_move_as_the_truck_sets_off_again(monkeypatch):
    """The truck, 2026-12-28 18:58:25, 0.466 let go to 0.423 in the wait (Codex): the stand's account went with the DRIVE's
    write, and until the STATE that names it the watch was back to the wheels as the wait began, 0.0204 rad off."""
    monkeypatch.setattr(rl, "WAIT_WHEELS_TURN_RAD", 0.02)  # the truck's then
    w = watch(monkeypatch)
    q, hold = 0.466, w.write("hold", 0.466)
    w.state(hold, q)
    for _ in range(25):
        q -= 0.043 / 25
        w.state(hold, q)
        assert not w.loop._axis_turned, q  # noqa: SLF001
    w.write("drive", q, 0.1)
    w.state(hold, q)  # the hold still
    assert w.loop._stand is None and not w.loop._axis_turned  # noqa: SLF001


@pytest.mark.parametrize("way", (1, -1))
@pytest.mark.parametrize("step", (0.002, 0.02))
def test_a_motor_creeping_over_waits_and_standing_drives_in_turn_ends_the_run_once_the_wheels_turned(monkeypatch, way, step):
    """The trip that ends it, not the one of the motor alone: slow or fast, by twice the play and the bound."""
    w = watch(monkeypatch)
    q = 0.0
    w.state(w.write("hold", 0.0), 0.0)
    for k in range(200):
        seq = standing_drive(w, w.last[0], True) if k % 2 == 0 else w.write("hold", q)
        for _ in range(2):
            q += step * way
            w.state(seq, q)
            if w.loop._axis_turned:  # noqa: SLF001
                assert w.loop._axis_trip == "steer" and 0.05 < abs(q) <= 0.26  # noqa: SLF001
                return
    raise AssertionError(q)


def test_a_turned_steering_that_lets_go_as_the_truck_waits_ends_nothing_and_it_drives_on(monkeypatch):
    """The truck, 2026-12-28 18:58:25: a steering turned to 0.47 came back to 0.423 in 0.5 s of a wait, the wheels with it, and the
    run ended for a person. From 0.49 here: 0.02 rad of the wheels past the watch's own tolerance, what ended a run until then. In
    the day's 2751 stands before it the wheels came back by up to 0.042."""
    table(monkeypatch)
    r = holding(driving())
    r.mcu.q, r.loop._axis, r.loop._stand = 0.49, None, None  # noqa: SLF001 -- the wait begins there
    r.tick(2)
    assert r.loop._axis["q0"] == pytest.approx(0.49, abs=1e-6)  # noqa: SLF001
    play, k = rig.KIN.play, len(r.transport.sent)
    was = play.wheel(r.mcu.q)
    for _ in range(25):
        r.mcu.q -= 0.067 / 25
        rec = r.tick()
        assert rec.branch != "emergency" and r.core.commands.status == "running", rec.reason
    assert was - play.wheel(r.mcu.q) > rl.WAIT_STEER_MOVE_RAD and len(r.loop.axis_slips) == 1  # not the play alone
    r.loop.evidence = r._ev0  # noqa: SLF001 -- what it waited for is here
    for _ in range(200):
        r.tick()
        if len(moving(drives_since(r, k))) >= 5:
            return
    raise AssertionError("it did not drive on")


# on: the wheels go with it; back: through the play first. (0.05 and 0.10 while 0.02 rad of the wheels ended it)
@pytest.mark.parametrize("way,most", [(1, 0.20), (-1, 0.25)])
def test_a_motor_that_turns_the_wheels_as_the_truck_waits_is_still_stopped(monkeypatch, way, most):
    table(monkeypatch)
    r = holding(driving())
    q0 = r.mcu.q
    for _ in range(12):
        r.mcu.q += 0.025 * way
        rec = r.tick()
        if rec.branch == "emergency":
            break
    assert rec.reason == "wait_axis_moved:steer" and abs(r.mcu.q - q0) <= most + 1e-6


def test_the_forks_rising_as_the_motor_settles_back_are_still_stopped(monkeypatch):
    """The steering's own trip hid the lift's in the STATEs after it (Codex, P1)."""
    table(monkeypatch)
    w = Watch(holding(driving()))
    q = w.r.mcu.q
    hold = w.write("hold", q)
    assert w.state(hold, q) is None
    assert w.state(hold, q - 0.025) == "steer" and not w.loop._axis_turned  # noqa: SLF001
    w.r.mcu.lift += 0.006
    assert w.state(hold, q - 0.025) == "lift"
