"""One cycle of the board came later than its encoders may be read apart (``ENCODER_GAP``) with the wheels turning: that cycle's
step is dropped, a few cm at the most. The truck stands, is placed by the LiDAR and goes on (docs/plans/2026-12-30-board-late-while-driving.md);
before, the mission ended."""
import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import FaultFlag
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
