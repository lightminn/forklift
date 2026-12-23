"""B's and C's stopping bounds with the measured play table (docs/plans/2026-12-22-operating-link-play.md 5): the wheels
at a motor angle are the table's, not the steering map's, so the turn the bounds allow is the table's."""

import dataclasses
import math
from types import SimpleNamespace

import pytest
import real_loop_rig as rig
from test_real_loop_b_mission import b_rig, b_submitted, run_until
from test_real_loop_b_mission import ended as b_ended
from test_real_loop_c_mission import c_open, c_rig, c_submitted  # noqa: F401
from test_real_loop_c_mission import ended as c_ended

from forklift_core.live.output_book import Frame
from forklift_core.live.real_loop import STEER_RESPONSE_NOMINAL_RAD
from forklift_core.mcu_link.messages import FaultFlag
from forklift_core.planning import b_approach as ba
from forklift_core.plant import steer_link
from forklift_core.plant.link_play import LinkPlay

V = 0.06


@pytest.fixture
def play(monkeypatch):
    p = LinkPlay(steer_link.load(use="loose"), rig.KIN.cfg.steering)
    monkeypatch.setattr(rig.KIN, "play", p)
    return p


def _at(loop, q, **kw):
    loop.host._state = dataclasses.replace(loop.host._state, steering_rad=q, **kw)  # noqa: SLF001


def _strongest(p, *qs):
    return max(abs(k) for k in p.curvature_band(*qs))


def _site(loop, gap):
    """The truck at the origin, the confirmed area's left edge ``gap`` beside its outline, nothing else near."""
    fp = loop.core.geometry.unloaded_footprint
    loop._rear_now = (0.0, 0.0, 0.0)  # noqa: SLF001
    side = max(abs(float(y)) for _, y in ba._corners((0.0, 0.0, 0.0), fp))  # noqa: SLF001
    left = side + gap
    loop.frozen = SimpleNamespace(b={"hull": [6.0, 0.0, 1.0, 1.0], "area": [0.0, left - 4.0, 8.0, 8.0]})  # x, y, sizes


def test_a_thing_beside_the_tables_turn_stops_b():
    """The table's strong side turns to 0.787 1/m at the motor's -30 deg; the map's AUTO range gave 0.589. A thing
    between the two reaches was let stand there without the table's turn, and is not with it. The rule's reach is wider than
    the truck's own way in every direction, so such a thing was still not touched: the rule's room had shrunk, not run
    out."""
    loop = b_rig().loop
    _at(loop, 0.0)
    fp, bare = loop.core.geometry.unloaded_footprint, loop._b_stop_model()  # noqa: SLF001
    table = LinkPlay(steer_link.load(use="loose"), rig.KIN.cfg.steering)
    turn = _strongest(table, -table.q_max, table.q_max)
    assert bare["kappa_max_inv_m"] == pytest.approx(0.589, abs=1e-3) and turn == pytest.approx(0.787, abs=1e-3)
    before = ba.sweep_reach(fp, speed_mps=V, **bare)
    after = ba.sweep_reach(fp, speed_mps=V, **{**bare, "kappa_max_inv_m": turn})
    assert after - before > 0.004
    _site(loop, (before + after) / 2.0)
    assert loop._b_sweep_at(V) is None  # noqa: SLF001 -- the map's play model
    with pytest.MonkeyPatch.context() as m:
        m.setattr(rig.KIN, "play", table)
        assert loop._b_sweep_at(V) == "b_sweep_bound"  # noqa: SLF001
        _site(loop, after + 0.002)
        assert loop._b_sweep_at(V) is None  # noqa: SLF001 -- room for the table's turn is enough


def test_b_turns_over_the_motors_whole_range_and_from_where_it_is(play):
    loop = b_rig().loop
    m = STEER_RESPONSE_NOMINAL_RAD
    for q in (0.0, play.q_max, math.radians(-40.0)):
        _at(loop, q)
        want = _strongest(play, min(q, -play.q_max) - m, max(q, play.q_max) + m)
        assert loop._b_stop_model()["kappa_max_inv_m"] == pytest.approx(want), q  # noqa: SLF001


def test_b_without_a_trusted_angle_keeps_the_whole_map(play):
    loop = b_rig().loop
    full = max(abs(k) for k in rig.KIN.cfg.steering.curvature_range)
    assert loop._b_stop_model(mechanical=True)["kappa_max_inv_m"] == pytest.approx(full)  # noqa: SLF001
    _at(loop, 1.0)  # past the map's end
    assert loop._b_stop_model()["kappa_max_inv_m"] == pytest.approx(full)  # noqa: SLF001
    _at(loop, 0.0, fault_flags=FaultFlag(int(loop.host._state.fault_flags) | FaultFlag.STEER_SENSOR_INVALID))  # noqa: SLF001
    assert loop._b_stop_model()["kappa_max_inv_m"] == pytest.approx(full)  # noqa: SLF001
    loop.host._state = None  # noqa: SLF001
    assert loop._b_stop_model()["kappa_max_inv_m"] == pytest.approx(full)  # noqa: SLF001


def _envelope(loop, q, sent, others=()):
    """C's envelope with the motor at ``q``, the piece's own motor angle ``sent`` and other frames still in force."""
    _at(loop, q)
    loop._steer_of[7] = (sent,)  # noqa: SLF001
    far = int(loop.clock()) + 10**9
    loop.book.frames = [SimpleNamespace(seq=20 + i, steering=(a,), expires_ns=far) for i, a in enumerate(others)]
    loop.book.confirmed = None
    return loop._c_envelope(SimpleNamespace(seq=7, speed_mps=0.05))  # noqa: SLF001


def test_cs_envelope_takes_the_tables_turn_over_the_sent_motor_angles(play):
    loop, m = b_rig().loop, STEER_RESPONSE_NOMINAL_RAD
    for q, sent, others in ((0.02, 0.05, ()), (-0.05, 0.05, ()), (0.0, 0.0, (-0.3,)), (-play.q_max, -play.q_max, ())):
        env = _envelope(loop, q, sent, others)
        qs = (q, sent, *others)
        assert env["kappa_basis"] == "steer_bound"
        assert env["steer_span_rad"] == pytest.approx([min(*qs, 0.0) - m, max(*qs, 0.0) + m])
        assert env["kappa_inv_m"] == pytest.approx(_strongest(play, *env["steer_span_rad"])), (q, sent, others)
        assert env["yaw_rad"] == pytest.approx(env["kappa_inv_m"] * env["travel_m"])


def _frame(loop, seq, angle):
    st = loop.host._state  # noqa: SLF001
    return Frame(seq, st.boot_id, st.arm_gen, int(loop.clock()) + 10**9, 0.05, 0.0, (angle,), 0.0, True, "drive")


@pytest.mark.parametrize("where", ["this piece", "confirmed"])
def test_cs_envelope_takes_the_angle_a_frame_carries_with_the_push(play, where):
    """``_steer_of`` keeps the slewed angle; what is added for a motor that stops short is in the frame alone (Codex)."""
    loop, m = b_rig().loop, STEER_RESPONSE_NOMINAL_RAD
    q, slewed, pushed = -0.10, -0.12, -0.16
    _at(loop, q)
    loop._steer_of[7] = (slewed,)  # noqa: SLF001
    piece = _frame(loop, 7, pushed if where == "this piece" else slewed)
    loop.book.frames, loop.book.confirmed = [piece], _frame(loop, 6, pushed) if where == "confirmed" else None
    env = loop._c_envelope(piece)  # noqa: SLF001
    assert env["steer_span_rad"] == pytest.approx([pushed - m, m])
    assert env["kappa_inv_m"] == pytest.approx(_strongest(play, pushed - m, m))


def test_cs_envelope_covers_both_sides_of_the_play_whatever_the_estimate(play):
    """The floor may push a standing wheel across the play: the estimate's own side narrows nothing."""
    loop = b_rig().loop
    play.measured(0.2)
    play.measured(0.0)
    one = _envelope(loop, 0.0, 0.0)["kappa_inv_m"]
    play.measured(-0.2)
    play.measured(0.0)
    assert _envelope(loop, 0.0, 0.0)["kappa_inv_m"] == pytest.approx(one)
    base = float(rig.KIN.cfg.steering.wheelbase_m)
    assert one >= max(abs(math.tan(play.link.branch(b, 0.0)) / base) for b in (0, 1))


def test_cs_record_says_the_curvature_the_wheels_hold(play):
    loop = b_rig().loop
    play.measured(0.2)
    env = _envelope(loop, 0.2, 0.2)
    assert env["kappa_measured_inv_m"] == pytest.approx(rig.KIN.held_wheel_curvature((0.2,)))
    assert env["kappa_command_inv_m"] == pytest.approx(rig.KIN.held_wheel_curvature((0.2,)))


def test_a_b_and_a_c_mission_are_driven_with_the_table(play, c_open):
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: b_ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or c_ended(r), limit=8000)
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    last = r.core.state["c_mission"]["insert_writes"]["last"]["envelope"]
    assert last["kappa_basis"] == "steer_bound"
    assert last["kappa_inv_m"] == pytest.approx(_strongest(play, *last["steer_span_rad"]))


def test_cs_envelope_covers_an_axis_let_go_that_turns_back_to_the_middle(play):
    """A disarm takes the motor's power: the truck's axis went from 36 to 20 deg and from 16 to 11 while it rolled out
    (docs/validation/2026-12-22-steer-short). Turned left, the middle's right side of the play is the stronger one."""
    loop, m = b_rig().loop, STEER_RESPONSE_NOMINAL_RAD
    q = math.radians(4.0)
    env = _envelope(loop, q, q)
    assert env["kappa_inv_m"] == pytest.approx(_strongest(play, -m, q + m)) and env["kappa_inv_m"] > _strongest(play, q - m, q + m)
