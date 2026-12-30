"""One cycle of the board came later than its encoders may be read apart (``ENCODER_GAP``) with the wheels turning: that cycle's
step is dropped, a few cm at the most. The truck stands, is placed by the LiDAR and goes on (docs/plans/2026-12-30-board-late-while-driving.md);
before, the mission ended."""
import dataclasses

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_loop as rl
from forklift_core.mcu_link.messages import FaultFlag
from test_real_loop_imu import tilted
from test_real_loop_operator_wait import at, run_until, seconds
from test_real_loop_rearm import STAGES, kept, rearms
from test_real_loop_silence import told

LOST = 5_000  # 1 cm of wheel, dropped by the board with the gap (409,600 counts a turn)


def rolling(phase):
    r = at(phase)
    was = r.loop.odom_travel
    run_until(r, lambda rec: r.loop.odom_travel > was + 0.02 and r.permit.state == ra.DRIVING, 1500)
    return r


def late(r, for_s=1.0):
    """The board's report, for the second it is repeated; the dropped step is one the counts never had."""
    r.mcu.faults |= FaultFlag.ENCODER_GAP
    seconds(r, for_s)
    r.mcu.faults &= ~FaultFlag.ENCODER_GAP


@pytest.mark.parametrize("phase", [p for p in STAGES if p not in ("lift", "lower")])
def test_a_late_cycle_on_the_way_stands_the_truck_and_it_goes_on(phase):
    r = rolling(phase)
    gen, n, before = r.loop.odom_gen, len(told(r, "board_let_go")), len(rearms(r))
    late(r)
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop._slow_hold is None, 600)  # noqa: SLF001
    assert told(r, "board_let_go")[n:] and told(r, "board_let_go")[-1]["why"] == "board_late"
    assert r.loop.odom_gen == gen and kept(r) is None and len(rearms(r)) == before + 1
    run_until(r, lambda rec: r.core.commands.status == "idle", 40000)
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


def test_it_stands_until_a_scan_and_a_pose_after_the_gap():
    r = rolling("transport")
    at_ns = r.now
    late(r)
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop._slow_hold is None, 600)  # noqa: SLF001
    assert r.loop._evidence_after(at_ns)  # noqa: SLF001
    assert len(told(r, "silence_carried")) == 1
    assert any(not e[3] for e in r.loop.odom_history), "no scan is placed across the gap"


@pytest.mark.parametrize("more", [FaultFlag.ENCODER_JUMP_L, FaultFlag.ENCODER_STUCK_R])
def test_with_another_encoder_fault_it_ends_as_before(more):
    r = rolling("transport")
    r.mcu.faults |= FaultFlag.ENCODER_GAP | more
    r.tick(5)
    assert r.core.commands.status != "running" and not rearms(r)


def test_before_the_arm_it_is_a_break_as_before():
    from real_loop_rig import Rig

    r = Rig()
    r.tick(20)
    gen = r.loop.odom_gen
    r.mcu.counts = [c + LOST for c in r.mcu.counts]
    r.mcu.faults |= FaultFlag.ENCODER_GAP
    r.tick(3)
    assert r.loop.odom_gen > gen and kept(r) is None


def test_a_tilt_that_held_long_enough_in_the_same_tick_is_not_hidden():
    """12 degrees for the watch's 0.3 s, which end in the very tick of the gap; level again before the truck arms anew."""
    r = at("transport", imu=True)
    run_until(r, lambda rec: r.loop.odom_travel > 0.1 and r.permit.state == ra.DRIVING, 1500)
    r.imu.accel = tilted(12)
    r.tick(15)
    assert r.permit.state == ra.DRIVING  # the next tick is the watch's
    r.mcu.faults |= FaultFlag.ENCODER_GAP
    r.tick(3)
    r.imu.accel = tilted(0)
    r.mcu.faults &= ~FaultFlag.ENCODER_GAP
    seconds(r, 3.0)
    assert "watch_tilt" in str(r.permit.reason) and r.permit.state == ra.LATCHED and not rearms(r)


@pytest.mark.parametrize("held, goes", [(False, True), (True, False)])
def test_a_long_gap_is_gone_on_from_only_where_a_scan_gives_the_step_back(monkeypatch, held, goes):
    """The correction held, as in the insertion: what more than ``LOST_HELD_M`` may be missing of stays in the depth."""
    r = rolling("transport")
    monkeypatch.setattr(type(r.loop), "_tracker", lambda self: type("T", (), {"mode": "holding" if held else "tracking"})())
    r.loop.speed = type(r.loop.speed)(**{**r.loop.speed.__dict__, "signed_mps": 0.25, "bound_mps": 0.25})
    last = r.loop.samples[-1].state
    state = dataclasses.replace(last, mcu_time_us=last.mcu_time_us + 150_000, fault_flags=FaultFlag.ENCODER_GAP,
                                wheel_count_left=last.wheel_count_left - 9000, wheel_count_right=last.wheel_count_right - 9000)
    got = r.loop._gap_while_standing(state, r.now)  # noqa: SLF001
    assert (not got.fault_flags & FaultFlag.ENCODER_GAP) == goes
    assert (r.loop._board_late is not None) == goes  # noqa: SLF001
    if goes:
        assert r.loop._board_late == pytest.approx(0.15)  # noqa: SLF001


def test_the_boards_own_longest_gap_on_the_truck_is_within_what_a_held_correction_may_lose():
    assert 0.25 * 0.054 < rl.LOST_HELD_M  # its watchdog starts it anew after that


def test_what_was_counted_over_the_gap_is_told():
    """A truck pushed meanwhile is told by its counts, as after a silence."""
    r = rolling("transport")
    r.mcu.faults |= FaultFlag.ENCODER_GAP
    r.mcu.counts = [c + 51_200 for c in r.mcu.counts]  # about 0.1 m
    r.tick(2)
    row = told(r, "silence_carried")[-1]
    assert row["moved_m"] == pytest.approx(0.1, abs=0.01) and row["moved_m"] > row["limit_m"]
    assert kept(r)["reason"] == "moved_in_silence"


def test_a_board_late_again_and_again_calls_nobody_once_it_is_over():
    r = rolling("transport")
    late(r, 14.0)
    assert r.permit.state == ra.REARMING and kept(r) is None
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop._slow_hold is None, 600)  # noqa: SLF001
    assert kept(r) is None and len(rearms(r)) == 1


def test_the_record_says_it_lost_a_step():
    import gate_replay

    r = rolling("transport")
    n = len(r.rows)
    late(r)
    states = [q for q in r.rows[n:] if q.get("t") == "state" and q["faults"] & int(FaultFlag.ENCODER_GAP)]
    assert not states[0].get("stood", 0) & int(FaultFlag.ENCODER_GAP) and all(q["stood"] for q in states[1:])
    assert len(gate_replay.odom_breaks([q for q in r.rows if q.get("t") == "state"])) == 1
