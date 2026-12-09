"""The tour's play warm-up (sim real defects plan 3.1, lead 2026-12-10): forward / back passes before the tour, the
steering flipped every half metre, so the play learner starts the tour with a value."""
import math

from tools import survey_tour as st


def drive(w, n=4000, dt=0.05, v_fwd=0.25, v_rev=0.12):
    x, y, yaw, t, cmds = 0.0, 0.0, 0.0, 0.0, []
    for _ in range(n):
        s = {"pose": {"x_m": x, "y_m": y, "yaw_rad": yaw}, "rear_axle_speed_mps": 0.0}
        c = w.step(t, s)
        if c is None:
            return cmds, (x, y, yaw)
        cmds.append(c)
        v = v_fwd * c[0] / 0.5 if c[0] >= 0 else v_rev * c[0] / 0.5
        x, y = x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw)
        yaw += v * dt * c[1] * 0.36
        t += dt
    raise AssertionError("never finished")


def test_passes_go_forward_then_back_and_flip_the_steering_each_half_metre():
    w = st.PlayWarmup(total_m=6.0, pass_m=1.5)
    cmds, end = drive(w)
    speeds = [c[0] for c in cmds]
    assert speeds[0] > 0 and min(speeds) < 0  # forward first, then back
    flips = sum(1 for a, b in zip(cmds, cmds[1:]) if a[1] * b[1] < 0)
    assert flips >= 8  # two inside each 1.5 m pass (a pass starts on the sign the last one ended on)
    assert all(abs(c[1]) <= 0.25 for c in cmds)  # near straight: the learner reads there
    assert math.hypot(end[0], end[1]) < 0.3 and abs(end[2]) < 0.1  # back near the start
    assert w.record()["driven_m"] >= 5.5


def test_zero_length_is_done_at_once():
    assert st.PlayWarmup(total_m=0.0).step(0.0, {"pose": {"x_m": 0, "y_m": 0, "yaw_rad": 0}}) is None


def test_no_pose_holds_still():
    w = st.PlayWarmup(total_m=6.0)
    assert w.step(0.0, {}) == (0.0, 0.0)


def test_an_odd_length_is_rounded_up_to_whole_round_trips_and_ends_at_the_start():
    """Codex fix round 9 P2: 4.5 m ended an odd pass 1.5 m from the start."""
    w = st.PlayWarmup(total_m=4.5, pass_m=1.5)
    cmds, end = drive(w)
    assert w.record()["passes"] % 2 == 0 and w.record()["passes"] == 4
    assert math.hypot(end[0], end[1]) < 0.3
    assert w.returned({"pose": {"x_m": end[0], "y_m": end[1], "yaw_rad": end[2]}})


def test_far_from_the_start_is_not_returned():
    w = st.PlayWarmup(total_m=3.0)
    w.step(0.0, {"pose": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0}})
    assert not w.returned({"pose": {"x_m": 1.0, "y_m": 0.0, "yaw_rad": 0.0}})
    assert not w.returned({"pose": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.5}})
    assert not w.returned({})


def test_the_warm_up_wall_limit_scales_with_its_length():
    """A 12 m warm-up takes about 205 s at 0.4 real time (6 m took 102 s): the limit grows with the length unless
    given."""
    from tools import live_console_probe as lcp

    assert lcp.warmup_wall_limit_s(6.0, None) == 240.0
    assert lcp.warmup_wall_limit_s(12.0, None) == 480.0
    assert lcp.warmup_wall_limit_s(12.0, 300.0) == 300.0
