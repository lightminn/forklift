"""What the motor stops short is added to the angle sent, with the measured play table (docs/plans/
2026-12-22-operating-link-play.md 3b): on the frame's angle alone, never past what the permit was asked with."""

import math
from types import SimpleNamespace

import pytest
from test_real_loop_axis_watch_table import table
from test_real_loop_cusp_presteer import cusp_rig, moving, statuses
from test_real_loop_stop_replan import ENDED, drives_since, run_until
from test_real_loop_table_stand import DEG, ends, motor, on_the_new_leg, straight, until_moving

from forklift_core.plant.steer_push import MOST_RAD


def short_by(deg):
    """A motor that stops this far before what it is sent to."""
    s = deg * DEG
    return lambda q, want: q if abs(want - q) <= s else want + math.copysign(s, q - want)


def rows(r, kind="frame_queued"):
    return [e for e in r.events if e.get("t") == kind]


def test_a_motor_four_degrees_short_comes_to_its_angle(monkeypatch):
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    motor(r, monkeypatch, short_by(4.0))
    until_moving(r)
    assert ends(r)[-1]["status"] == "steered", statuses(r)
    assert abs(r.mcu.q - straight(r.mcu.q)) <= 0.05
    assert max(abs(e.get("steer_push_rad", 0.0)) for e in rows(r)) > 1.0 * DEG
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert max(abs(e.get("steer_push_rad", 0.0)) for e in rows(r)) <= MOST_RAD + 1e-9


def test_the_wheels_keep_the_speeds_of_the_angle_without_the_push(monkeypatch):
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    motor(r, monkeypatch, short_by(4.0))
    finalize, plain = r.loop.kin.finalize, []
    monkeypatch.setattr(r.loop.kin, "finalize", lambda d, s: plain.append(finalize(d, s)) or plain[-1])
    seen = 0
    for _ in range(600):
        k = len(r.transport.sent)
        r.tick()
        for m in moving(drives_since(r, k)):
            e = rows(r)[-1]
            if abs(e.get("steer_push_rad", 0.0)) > 0.5 * DEG:
                seen += 1
                assert m.steering_rad == pytest.approx(float(plain[-1].steering_rad[0]) + e["steer_push_rad"], abs=1e-5)
                assert (m.left_wheel_rad_s, m.right_wheel_rad_s) == pytest.approx(
                    tuple(float(w) for w in plain[-1].wheel_rates_rad_s), abs=1e-5)
                assert float(r.loop.steering_command[0]) == pytest.approx(float(plain[-1].steering_rad[0]))  # noqa: SLF001
    assert seen > 5


def test_every_moving_frame_is_inside_what_its_permit_was_asked_with(monkeypatch):
    """Codex on 3a's design, P1-1: 4 deg of a standing addition are left on the first moving tick."""
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    motor(r, monkeypatch, short_by(4.0))
    permission, told, most = r.core.permission, [], r.loop.kin.play.q_max

    def asked(t, rear, kappa, *a, **kw):
        # the arc itself is the table's at the angle read, whatever is added to the command (lead 2026-12-22) ...
        assert kappa == pytest.approx(r.loop.kin.held_wheel_curvature((r.loop._measured_steering(),)))  # noqa: SLF001
        told.append(r.loop.steer_reach())
        with monkeypatch.context() as m:
            m.setattr(r.loop, "_push_step", lambda *_: 0.0)
            bare = [v for v in r.loop.steer_reach() if math.isfinite(v)]
        r.loop.steer_reach()  # (what the tick's frame is held to)
        full = [v for v in told[-1] if math.isfinite(v)]
        assert min(full) <= min(bare) and max(full) >= max(bare)  # ... and its width only grows by it
        return permission(t, rear, kappa, *a, **kw)

    monkeypatch.setattr(r.core, "permission", asked)
    pushed = 0
    for _ in range(1500):
        told.clear()
        k = len(r.transport.sent)
        r.tick()
        for m in moving(drives_since(r, k)):
            reach = [v for v in told[-1] if math.isfinite(v)]
            assert min(reach) - 1e-6 <= m.steering_rad <= max(reach) + 1e-6
            assert abs(m.steering_rad) <= most + 1e-6
            assert abs(rows(r)[-1].get("steer_push_rad", 0.0)) <= MOST_RAD + 1e-6
            pushed += abs(rows(r)[-1].get("steer_push_rad", 0.0)) > 1.0 * DEG
        if r.core.commands.status in ENDED:
            break
    assert pushed


def leg(monkeypatch):
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    until_moving(r)
    return r


def pushed(r, want, q, speed=0.0, *, dt_s=0.02, moves=True):
    """One frame's angle for the slewed ``want``, the motor read at ``q``."""
    r.now += int(dt_s * 1e9)
    t = r.loop._t(r.now)  # noqa: SLF001
    r.loop._measured_steering = lambda: q  # noqa: SLF001
    # a table that keeps the angle answers with the motor's own (``_real_play_motor``)
    goal = want if moves else q
    r.core.steer_asked = {"t": t, "target_rad": goal, "motor_rad": goal, "moves": goal != q}
    r.loop._steer_told = None  # noqa: SLF001
    return r.loop._steer_sent(r.now, want, speed)  # noqa: SLF001


def standing(r, want, q, seconds=2.0, **kw):
    out = want
    for _ in range(round(seconds / 0.02)):
        out = pushed(r, want, q, **kw)
    return out


def test_a_standing_motor_is_pushed_and_a_frame_that_keeps_the_steering_is_not(monkeypatch):
    r = leg(monkeypatch)
    assert standing(r, 0.10, 0.05) > 0.10 + 1.0 * DEG
    r.core.steer_asked = None
    assert r.loop._steer_sent(r.now, 0.10, 0.0) == 0.10  # noqa: SLF001


@pytest.mark.parametrize("speed", [0.0, 0.05])
def test_an_angle_the_table_keeps_is_sent_without_what_was_added_before(monkeypatch, speed):
    """Codex on 3b: 3.6 deg of a standing addition turned the motor away from an angle that was to be kept."""
    r = leg(monkeypatch)
    assert standing(r, 0.10, 0.05) > 0.10 + 1.0 * DEG
    assert pushed(r, 0.05, 0.05, speed, moves=False) == 0.05


def test_driving_off_the_other_way_leaves_the_standing_addition(monkeypatch):
    r = leg(monkeypatch)
    assert standing(r, -0.10, -0.05) < -0.10 - 1.0 * DEG
    assert pushed(r, 0.02, -0.05, 0.05) == pytest.approx(0.02, abs=0.05 * DEG)  # at once, not at 20 deg/s
    r = leg(monkeypatch)
    out = standing(r, -0.10, -0.05)
    assert out < pushed(r, -0.10, -0.05, 0.05) < -0.10 - 1.0 * DEG  # the same way: it goes back as before


def test_another_leg_begins_without_the_push_of_the_one_before(monkeypatch):
    r = leg(monkeypatch)
    assert standing(r, 0.10, 0.05) > 0.10
    r.core.trackers["transport"] = SimpleNamespace(leg_index=0)
    assert pushed(r, 0.10, 0.05) == 0.10


def test_no_standing_push_between_the_pockets_sides(monkeypatch):
    r = leg(monkeypatch)
    r.core.trackers["insert"] = r.core.trackers["transport"]
    monkeypatch.setattr(r.core.ms, "phase", "insert")
    assert standing(r, 0.10, 0.05) == 0.10
    assert standing(r, 0.10, 0.05, speed=0.05) > 0.10  # driven: a degree a second


def test_the_thirty_degrees_cut_the_push_and_not_an_angle_past_them(monkeypatch):
    r = leg(monkeypatch)
    most = r.loop.kin.play.q_max
    assert standing(r, most - 0.01, most - 0.08) == pytest.approx(most)
    r = leg(monkeypatch)
    assert standing(r, most + 0.03, most - 0.03) == pytest.approx(most + 0.03)


def test_the_push_is_cut_to_what_the_permit_was_told(monkeypatch):
    r = leg(monkeypatch)
    assert standing(r, 0.10, 0.05) > 0.11
    t = r.loop._t(r.now)  # noqa: SLF001
    r.core.steer_asked = {"t": t, "target_rad": 0.1, "motor_rad": 0.1, "moves": True}
    r.loop._steer_told = (0.05, 0.105)  # noqa: SLF001
    assert r.loop._steer_sent(r.now, 0.10, 0.05) == pytest.approx(0.105)  # noqa: SLF001


def test_without_the_table_nothing_is_added():
    r = cusp_rig()
    on_the_new_leg(r)
    until_moving(r)
    r.loop._measured_steering = lambda: 0.05  # noqa: SLF001
    for _ in range(100):
        r.now += int(2e7)
        assert r.loop._steer_sent(r.now, 0.10, 0.0) == 0.10  # noqa: SLF001
    assert not any("steer_push_rad" in e for e in rows(r))


def test_waits_in_between_do_not_make_the_push_a_move_of_the_axis_own(monkeypatch):
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    motor(r, monkeypatch, short_by(4.0))
    stage, n = r.loop._backoff_steer, [0]  # noqa: SLF001

    def between(t, v, held):
        out = stage(t, v, held)
        if out is not None and out[0] == "steer":
            n[0] += 1
            if n[0] % 3 == 0:
                return "stop", out[1]
        return out

    monkeypatch.setattr(r.loop, "_backoff_steer", between)
    until_moving(r)
    assert ends(r)[-1]["status"] == "steered"


@pytest.mark.parametrize("behind", [-0.05, 0.05])
def test_the_slew_goes_on_from_the_motor_when_its_old_angle_lies_the_other_way(monkeypatch, behind):
    """Codex on 3b, round 2: the slew went on from an old angle 2.8 deg behind the motor -- driving off, an angle to be
    kept was turned by a degree, and one to be turned up was first turned down."""
    r = leg(monkeypatch)
    sent, seen = r.loop._steer_sent, []  # noqa: SLF001

    def looked(now_ns, want, speed):
        asked, q = r.core.steer_asked, r.loop._measured_steering()  # noqa: SLF001
        if asked is not None and asked["t"] == r.loop._t(now_ns):  # noqa: SLF001
            told = r.loop._steer_told  # noqa: SLF001
            seen.append((asked["motor_rad"] - q, want - q, told is None or told[0] - 1e-9 <= want <= told[1] + 1e-9))
        return sent(now_ns, want, speed)

    monkeypatch.setattr(r.loop, "_steer_sent", looked)
    goal = [0.0]
    monkeypatch.setattr(r.loop.kin.play, "motor_target", lambda wheel, q: q + goal[0])
    for goal[0] in (0.0, -math.copysign(0.03, behind)):
        for _ in range(5):
            r.loop.steering_command = r.loop.steering_command * 0.0 + r.mcu.q + behind
            r.tick()
        assert len(seen) >= 5
        for want_way, sent_way, told in seen:
            assert told
            assert sent_way == pytest.approx(0.0, abs=1e-9) if goal[0] == 0.0 else want_way * sent_way > 0.0
        seen.clear()
