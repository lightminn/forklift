"""docs/plans/2026-12-29-leg-ends.md: a motion a little over the permission's limit, with nothing in the way, is slowed to the
limit; the truck of 2026-12-28 was cut to zero and begun again for a millimetre a second at the end of nearly every leg."""

import pytest
from test_real_path_end_hold import NearGoal, T, core_at_end, transport_core  # noqa: F401

from forklift_core.live.real_run import core_options
from forklift_core.safety.truth_access import SafetySpeed

POSE = (0.0, 0.0, 0.0)


def over(by, *occupied, phase="transport", left=0.06, room=0.01, what="command", **kw):
    """The core ``left`` m before its leg's end, its command (or its reading) ``by`` m/s over what the layer allows there."""
    c, layer, _ = transport_core(SafetySpeed(0.01, 0.02, (1,)), *occupied, phase=phase, left=left, **kw)
    a, _ = layer.limit(T, current_pose=POSE, curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=0.2)
    if what == "command":
        c.state["outstanding_motion"] = {1: a + by}
    else:
        b, _ = layer.limit(T, current_pose=POSE, curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=0.2,
                           path_end_slack_m=c.POCKET_END_SLACK_M, path_end_ahead_m=left)
        s = SafetySpeed(b + by - 0.01, b + by, (1,))
        c.safety_speed = lambda: s
    limit = layer.limit  # asked again later it answers as at T: the rig's sensors and map do not go on
    layer.limit = lambda t, **k: limit(T, **{q: v for q, v in k.items() if q != "evidence_s"})
    if room is not None:
        c.options.real_over_allowed_m = room
    return c


def ask(c, t=T, v=0.05):
    return c.permission(t, POSE, 0.0, v, False, None)


@pytest.mark.parametrize("phase", ["transport", "return_home"])
@pytest.mark.parametrize("what", ["command", "reading"])
def test_a_little_over_it_goes_on_at_the_limit(phase, what):
    out = ask(over(0.003, phase=phase, what=what, room=None))
    assert out.obstacle_hold and out.why.endswith("over_allowed") and out.requested_speed == 0.0  # before
    c = over(0.003, phase=phase, what=what)
    out = ask(c)
    assert not out.obstacle_hold and "motion_hold" not in c.state and 0.0 < out.requested_speed <= out.allowed, out


@pytest.mark.parametrize("what", ["command", "reading"])
def test_far_over_it_is_cut(what):
    """0.05 m/s over: 2 cm longer to stop."""
    out = ask(over(0.05, what=what))
    assert out.obstacle_hold and out.requested_speed == 0.0 and out.why.endswith("over_allowed"), out


def test_a_little_over_for_longer_than_the_truck_takes_to_answer_is_cut():
    """One tick, a while, just short of the stop model's own latency, and past it."""
    c = over(0.003)
    lat = c.obstacle["layer"].permission.config.stopping.latency_s
    said = {f: ask(c, T + f * lat).obstacle_hold for f in (0.0, 0.25, 0.5, 0.75, 0.98, 1.1)}
    assert list(said.values()) == [False] * 5 + [True], said


def test_back_under_it_the_count_begins_again():
    c = over(0.003)
    lat = c.obstacle["layer"].permission.config.stopping.latency_s
    a = c.state["outstanding_motion"]
    assert not ask(c, T + 0.2 * lat).obstacle_hold
    c.state["outstanding_motion"] = {}
    assert not ask(c, T + 0.5 * lat).obstacle_hold
    c.state["outstanding_motion"] = a
    assert not any(ask(c, T + f * lat).obstacle_hold for f in (0.8, 1.1, 1.4))


def test_something_in_the_way_is_not_a_little_over():
    """An obstacle just past the end: the limit is its, not the way's end's."""
    out = ask(over(0.003, (1.36, 0.0), left=0.04))
    assert out.obstacle_hold and out.requested_speed == 0.0, out


def test_the_insert_the_extract_and_the_withdraw_are_cut_as_before():
    c = over(0.003)
    for phase in ("insert", "extract", "withdraw", "transport"):
        c.ms.phase = phase
        free = lambda d, v, stop_arc_only: (v, "ok")  # noqa: E731
        assert c._little_over(T, free, 1, [(0.053, 0.05)]) is (phase == "transport")  # noqa: SLF001


def test_the_real_truck_has_both_and_one_word_takes_both_away():
    s = {"drive_acceleration_mps2": 0.3}
    on, off = core_options(s, 0.0, leg_ends=True), core_options(s, 0.0)
    assert {k: on[k] for k in on.keys() - off.keys()} == {"real_short_end_m": 0.02, "real_over_allowed_m": 0.01, "real_cusp_end_mps": 0.06}


def test_a_command_a_little_over_does_not_hide_a_reading_far_over():
    """Codex 2026-12-29 P1: the reading was not asked once the command was over."""
    c = over(0.003)
    c.safety_speed = lambda: SafetySpeed(0.13, 0.16, (1,))
    out = ask(c)
    assert out.obstacle_hold and out.requested_speed == 0.0, out


def test_what_stands_past_the_ways_end_keeps_the_whole_stop_free():
    """The way's end decides the limit ("ok") and something stands further on: over it only where the stop is free."""
    c = over(0.003)
    layer, asked = c.obstacle["layer"], []
    limit = layer.limit

    def answers(t, **k):
        if k.get("stop_arc_only"):
            asked.append(k["cap_mps"])
            return 0.9 * k["cap_mps"], "ok"
        return limit(t, **k)

    assert not ask(c).obstacle_hold
    layer.limit = answers
    out = ask(c)
    assert asked and out.obstacle_hold and out.requested_speed == 0.0, out


def test_over_it_on_and_on_stays_cut():
    """Codex 2026-12-29 P2-3: a cut tick began the count again, and it went and stopped by turns."""
    c = over(0.003)
    lat = c.obstacle["layer"].permission.config.stopping.latency_s
    said = [ask(c, T + 0.02 * k).obstacle_hold for k in range(int(3 * lat / 0.02))]
    assert said == sorted(said) and said[-1] and not said[0]


def test_a_motion_after_a_wait_is_another_one():
    c = over(0.003)
    lat = c.obstacle["layer"].permission.config.stopping.latency_s
    assert not ask(c).obstacle_hold and not ask(c, T + lat + 1.0).obstacle_hold


# The straight before the forks go in (C's approach): the depth check's own question comes after the permission's and cut the
# same millimetres a second to zero (the truck of 2026-12-29 21:20: 5.9 s and some twenty starts for its last 5 cm).
def last_piece(by, *occupied, phase="approach", left=0.034, what="command", room=0.01):
    c, layer, _ = core_at_end(SafetySpeed(0.01, 0.02, (1,)), *occupied, phase=phase, left=left)
    c.trackers[phase] = NearGoal((left, 0.0, 0.0))  # on the straight the depth check answers for
    a, _ = layer.limit(T, current_pose=POSE, curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=0.2)
    if what == "command":
        c.state["outstanding_motion"] = {1: a + by}
    else:
        b, _ = layer.limit(T, current_pose=POSE, curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=0.2,
                           path_end_slack_m=c.POCKET_END_SLACK_M, path_end_ahead_m=left)
        s = SafetySpeed(max(0.0, b + by - 0.01), b + by, (1,))
        c.safety_speed = lambda: s
    limit = layer.limit
    layer.limit = lambda t, **k: limit(T, **{q: v for q, v in k.items() if q != "evidence_s"})
    if room is not None:
        c.options.real_over_allowed_m = room
    c.end_limit = a
    return c


@pytest.mark.parametrize("what", ["command", "reading"])
def test_before_the_forks_go_in_a_little_over_goes_on_at_the_limit_too(what):
    out = ask(last_piece(0.004, what=what, room=None))
    assert out.obstacle_hold and out.why == "residual_over_allowed" and out.requested_speed == 0.0  # before
    c = last_piece(0.004, what=what)
    out = ask(c)
    assert not out.obstacle_hold and "motion_hold" not in c.state, out
    assert 0.0 < out.requested_speed <= out.allowed and (what == "reading" or out.allowed <= c.end_limit + 1e-9), out


def test_the_depth_checks_own_limit_stays_the_least():
    c = last_piece(0.004)
    c.pocket["check"].limit = lambda *a, **k: (c.end_limit + 0.005, "ok")  # over the motion, so it does not hold it
    assert ask(c).allowed <= c.end_limit + 1e-9
    c = last_piece(0.004, what="reading")
    most = c.safety_speed().bound_mps + 0.0005
    c.pocket["check"].limit = lambda *a, **k: (most, "ok")
    out = ask(c, v=0.2)
    assert 0.0 < out.requested_speed <= out.allowed <= most, out


@pytest.mark.parametrize("make", [last_piece, over])
def test_a_stop_asked_for_one_tick_does_not_begin_the_count_again(make):
    """Codex 2026-12-30 P2: the reading stayed over through it, and got the whole time once more."""
    c = make(0.004, what="reading")
    lat = c.obstacle["layer"].permission.config.stopping.latency_s
    assert not any(ask(c, T + f * lat).obstacle_hold for f in (0.0, 0.3, 0.6, 0.9))
    ask(c, T + 0.95 * lat, v=0.0)
    assert ask(c, T + 1.05 * lat).obstacle_hold


@pytest.mark.parametrize("what", ["command", "reading"])
def test_before_the_forks_go_in_it_is_cut_when_it_lasts(what):
    """The permission's own question is not over a reading's millimetres: it must not begin the count again."""
    c = last_piece(0.004, what=what)
    lat = c.obstacle["layer"].permission.config.stopping.latency_s
    said = [ask(c, T + f * lat).obstacle_hold for f in (0.0, 0.25, 0.5, 0.75, 0.98, 1.1, 1.3)]
    assert said == [False] * 5 + [True] * 2, said


@pytest.mark.parametrize("what", ["command", "reading"])
def test_before_the_forks_go_in_far_over_or_blocked_is_cut(what):
    assert ask(last_piece(0.05, what=what)).obstacle_hold
    out = ask(last_piece(0.004, (1.345, 0.0), what=what))
    assert out.obstacle_hold and out.requested_speed == 0.0, out


def test_before_the_forks_go_in_no_room_at_all_is_a_stand():
    """What the depth check itself does not allow stays zero, and so does a limit of zero."""
    c = last_piece(0.004)
    c.pocket["check"].limit = lambda *a, **k: (0.0, "pocket_blocked")
    out = ask(c)
    assert out.obstacle_hold and out.requested_speed == 0.0 and out.why == "pocket_blocked", out
    c = last_piece(0.004)
    limit = c.obstacle["layer"].limit
    c.obstacle["layer"].limit = lambda t, **k: (0.0, "ok") if not k.get("stop_arc_only") else limit(t, **k)
    out = ask(c)
    assert out.obstacle_hold and out.requested_speed == 0.0, out


def test_the_insert_itself_is_cut_as_before():
    out = ask(last_piece(0.004, phase="insert"))
    assert out.obstacle_hold and out.requested_speed == 0.0, out
