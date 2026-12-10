"""The teleop bridge under the console hub (docs/plans/2026-12-10-console-hub.md 3): a hub-started session holds
every ARM -- the DEGRADE part-fault exception included -- and its automatic DISARM ping until its own connection saw
the truck stand; the close reports whether the board answered its DISARM."""

from __future__ import annotations

import dataclasses
import os
import sys
from pathlib import Path

from test_teleop_bridge_survey import NoDevice, _state

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import teleop_bridge as tb  # noqa: E402

from forklift_core.live import stop_why  # noqa: E402
from forklift_core.live.handover_gate import HandoverGate, read_close_verdict  # noqa: E402
from forklift_core.mcu_link.messages import FaultFlag, Mode  # noqa: E402
from forklift_core.plant.bringup import Sample  # noqa: E402

MS = 1_000_000


class Host:
    """What ``_ping`` and ``_arm_blocker`` read, and the DISARM they would queue."""

    def __init__(self, state):
        self.state, self.disarms, self._seq = state, [], 100
        self.authorized = self.arming = False

    def health(self, now_ns):
        return type("H", (), {"fresh": True})

    def request_disarm(self, now_ns):
        self.disarms.append(now_ns)

    def skip_seq(self, n):
        self._seq += n
        return self._seq


def gated(**kw):
    gate = HandoverGate()
    b = tb.Bridge(NoDevice(), safety_watch=False, handover=gate, **kw)
    return b, gate


def feed(b, mode, t0_ms, t1_ms, flags=FaultFlag(0)):
    for t in range(t0_ms, t1_ms + 1, 20):
        st = dataclasses.replace(_state(t * 1000), mode=mode, fault_flags=flags)
        b.core.handover.on_state(t * MS, st)
        b.host.state = st
    return t1_ms * MS


def test_no_ping_disarm_goes_while_the_board_still_says_stopping_or_armed():
    b, _ = gated()
    b.host = Host(None)
    b.core.host = b.host
    for mode in (Mode.STOPPING, Mode.ARMED):
        now = feed(b, mode, 0, 100)
        b.core.last_ping_ns = None
        b.core._ping(now, {})  # noqa: SLF001
        assert b.host.disarms == [], mode
    now = feed(b, Mode.FAULT, 120, 200)
    b.core._ping(now, {})  # noqa: SLF001
    assert b.host.disarms == [now]  # outputs off: the DISARM that clears the latch may go


def test_a_degrade_arm_from_a_part_fault_waits_for_the_stand_first():
    b, _ = gated(degrade=True)
    b.host = Host(None)
    b.core.host = b.host
    now = feed(b, Mode.STOPPING, 0, 100, FaultFlag.ENCODER_GAP)
    assert b.core._arm_blocker(now, None) == "handover:waiting_disarmed"  # noqa: SLF001
    now = feed(b, Mode.FAULT, 120, 400, FaultFlag.ENCODER_GAP)  # a part fault's FAULT: outputs off, a stand counts
    assert b.core._arm_blocker(now, None) == "handover:no_wheel_measurement"  # noqa: SLF001
    view = stop_why.why_view(mcu_mode=Mode.DISARMED, fault_flags=0, mode="IDLE", stop=None,
                             arm_wait="handover:no_wheel_measurement", handover=b.core.handover.view(now))
    assert "이전 모드 정지 확인 중" in view["text"] and "/3.0 s" in view["text"] and "ENCODER_GAP" in view["text"]
    now = feed(b, Mode.FAULT, 420, 3200, FaultFlag.ENCODER_GAP)
    assert b.core.handover.opened
    assert not str(b.core._arm_blocker(now, None)).startswith("handover:")  # noqa: SLF001 -- the bridge's own checks


def test_samples_reach_the_gate_through_add_sample_and_a_disconnect_restarts_it():
    b, gate = gated()
    for t in range(0, 400, 20):
        b.core.add_sample(Sample(t * MS, _state(t * 1000)))
    assert gate.view(400 * MS)["stand_s"] > 0.3
    b._slam_link_lost()  # noqa: SLF001 -- the host's disconnect
    assert gate.view(400 * MS)["stand_s"] == 0.0 and gate.last_restart == "disconnect"


def test_without_the_flag_nothing_changes():
    b = tb.Bridge(NoDevice(), safety_watch=False)
    assert b.core.handover is None


def test_the_close_verdict_line_is_written_for_the_hub():
    r, w = os.pipe()
    tb.write_close_verdict(w, mode="teleop", stop="unconfirmed", reason="board_stopping", detail={"released": True})
    os.close(w)
    with os.fdopen(r) as f:
        v = read_close_verdict(f.read())
    assert v["mode"] == "teleop" and v["stop"] == "unconfirmed" and v["reason"] == "board_stopping"


def test_the_cli_takes_the_hub_arguments():
    ap = tb.build_parser() if hasattr(tb, "build_parser") else None
    if ap is None:
        src = (REPO / "tools" / "teleop_bridge.py").read_text()
        assert '"--hub-fd"' in src and '"--handover-gate"' in src
    else:
        args = ap.parse_args(["--device", "/dev/null", "--hub-fd", "5", "--handover-gate"])
        assert args.hub_fd == 5 and args.handover_gate


class CloseDev:
    ever_connected = True

    def __init__(self):
        self.released = []

    def receive(self, host, now_ns):
        return []

    def transmit(self, host, now_ns):
        return []

    def close(self, why):
        self.released.append(why)
        return True


def test_a_never_armed_hub_session_closes_without_a_disarm_while_the_board_still_brakes():
    """Codex PR-1a r1 P1-2: the close's DISARM would cut the closed console's brake short."""
    b, _ = gated()
    b.host = Host(None)
    b.core.host = b.host
    b.dev = CloseDev()
    import time as _t

    now = _t.monotonic_ns()
    st = dataclasses.replace(_state(1000), mode=Mode.STOPPING)
    b.core.handover.on_state(now, st)
    b.host.state = st
    assert b.close(now) is True
    assert b.host.disarms == [] and b.close_stop == "handover:board_stopping" and b.dev.released == ["exit"]


def test_a_queued_disarm_is_dropped_not_written_while_the_board_brakes_before_the_handover_opened():
    """Codex PR-1a r3 P1: a keep-alive DISARM queued before the STOPPING arrived (or handed back by EAGAIN)."""
    b, gate = gated()
    b.host.request_disarm(0)
    assert any(o.kind == "DISARM" for o in b.host._outbox)  # noqa: SLF001
    for t in range(0, 101, 20):
        gate.on_state(t * MS, dataclasses.replace(_state(t * 1000), mode=Mode.STOPPING))
    b.cycle(100 * MS)
    assert not any(o.kind == "DISARM" for o in b.host._outbox)  # noqa: SLF001
