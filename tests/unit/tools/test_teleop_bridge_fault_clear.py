"""The teleop screen's top line and [결함 지우기] (lead 2026-12-08, user on the floor: the reason for a stop was never on
screen, and a FAULT could only be cleared by taking the bridge down)."""

from __future__ import annotations

import dataclasses
import sys
from pathlib import Path

from test_teleop_bridge_survey import Console, NoDevice, _state

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import teleop_bridge as tb  # noqa: E402

from forklift_core.live import real_teleop as rt  # noqa: E402
from forklift_core.live import stop_why  # noqa: E402
from forklift_core.mcu_link.messages import FaultFlag, Mode  # noqa: E402


class Host:
    """Only what the request handler reads: the STATE, the CLEAR it queues, and its refusal."""

    def __init__(self, state, blocked=None, fresh=True, queued=0, rx_ns=None):
        self.state, self.blocked, self.cleared, self.fresh = state, blocked, [], fresh
        self._outbox, self.cfg, self._state_rx_ns = [None] * queued, type("C", (), {"outbox_max": 16}), rx_ns
        self.last_queued_seq, self.last_dropped = None, {}

    def health(self, now_ns):
        return type("H", (), {"fresh": self.fresh})

    def request_clear_faults(self, now_ns):
        self.cleared.append(now_ns)
        if self.blocked is None:
            self.last_queued_seq = 40
        return self.blocked


class Blocked:  # noqa: D101
    def __init__(self, reason):
        self.reason = reason


def bridge(**kw):
    b = tb.Bridge(NoDevice(), safety_watch=False, **kw)
    return b, Console(b)


def faulted(flags=FaultFlag.OVERCURRENT_L | FaultFlag.LIFT_SENSOR_INVALID, mode=Mode.FAULT):
    return dataclasses.replace(_state(1_000_000), mode=mode, fault_flags=FaultFlag(flags))


def test_the_bridge_opens_fault_clear():
    b, _ = bridge(degrade=True)
    assert b.arbiter.config.fault_clear_requests and b.arbiter.fault_clear_request is not None
    b, _ = bridge()
    assert b.arbiter.config.fault_clear_requests  # not only in DEGRADE


def test_a_fault_is_cleared_after_the_cycle_behind_a_stop():
    b, _ = bridge(degrade=True)
    b.host = Host(faulted())
    assert b._fault_clear_request({}, 5.0) == (None, {})  # noqa: SLF001
    assert not b.host.cleared and b._clear_pending  # noqa: SLF001 -- sent after the core's cycle
    assert b.arbiter.mode == "STOPPED" and b._why_stop[0] == "fault_clear"  # noqa: SLF001 -- the boundary at once
    rec = {}
    b._clear_now(7_000_000_000, rec)  # noqa: SLF001
    assert b.host.cleared == [7_000_000_000] and b.core.last_ping_ns == 7_000_000_000
    assert rec["fault_clear"] == "queued"


def test_an_arm_taken_during_the_fault_does_not_run_after_the_clear():
    """Codex r1 P1: the arbiter accepts an ARM while the board is in FAULT; the core waits in IDLE. The clear's stop
    boundary ends that arming -- once the board is DISARMED again, nothing arms without a new ARM."""
    b, _ = bridge(degrade=True)
    b.host = Host(faulted())
    b.arbiter.mode, b.arbiter.armed = "TELEOP", True
    assert b.core._want()  # noqa: SLF001 -- an arming the core would carry out on a DISARMED board
    b._fault_clear_request({}, 5.0)  # noqa: SLF001
    # Codex r2 P1: ended inside the request, before this cycle's arm machine could send the old ARM
    assert not b.arbiter.armed and not b.core._want()  # noqa: SLF001
    b._clear_now(7_000_000_000, {})  # noqa: SLF001
    assert b.host.cleared and not b.core._want()  # noqa: SLF001


def test_a_clear_whose_board_left_the_fault_meanwhile_is_dropped():
    b, _ = bridge(degrade=True)
    b.host = Host(faulted())
    b._fault_clear_request({}, 5.0)  # noqa: SLF001
    b.host = Host(_state(1_000_000))  # DISARMED by the time the cycle ends
    rec = {}
    b._clear_now(7_000_000_000, rec)  # noqa: SLF001
    assert rec == {"fault_clear": "dropped"} and not b.host.cleared and not b._clear_pending  # noqa: SLF001


def _sent_clear(rx_ns):
    from forklift_core.mcu_link.messages import RejectReason
    b, _ = bridge(degrade=True)
    st = dataclasses.replace(faulted(), reject_reason=RejectReason.LATCHED, last_rx_seq=39)
    b.host = Host(st, rx_ns=rx_ns)
    b._fault_clear_request({}, 5.0)  # noqa: SLF001
    b._clear_now(7_000_000_000, {})  # noqa: SLF001 -- CLEAR_FAULTS seq 40
    return b, st


def test_the_answer_is_judged_only_on_a_state_read_after_the_clear():
    """Codex r2 P2: a STATE made before the board took the clear still shows the previous command's refusal."""
    from forklift_core.mcu_link.messages import RejectReason
    b, st = _sent_clear(7_050_000_000)
    assert b._clear_answer(st) is None  # noqa: SLF001 -- read 50 ms after: not yet
    b.host._state_rx_ns = 7_100_000_000
    assert b._clear_answer(st) == "LATCHED"  # noqa: SLF001 -- refused, seq 40 not reached
    st0 = dataclasses.replace(st, reject_reason=RejectReason.NONE)
    assert b._clear_answer(st0) == "UNANSWERED"  # noqa: SLF001 -- neither a refusal nor seq 40


def test_a_clear_the_board_took_and_faulted_again_is_not_shown_as_refused():
    """Codex r3 P2: accepted (last_rx_seq 40, no refusal: drive.c sets both), then DRIVER_NOT_READY at the
    re-initialisation -- the line says the board took it and faulted again, not that it refused."""
    from forklift_core.mcu_link.messages import RejectReason
    b, st = _sent_clear(7_100_000_000)
    again = dataclasses.replace(st, reject_reason=RejectReason.NONE, last_rx_seq=40,
                                fault_flags=FaultFlag.DRIVER_NOT_READY)
    assert b._clear_answer(again) == "TAKEN"  # noqa: SLF001
    b.host.state = again
    w = b.why_view()
    assert "받았지만 다시 고장" in w["text"] and "거부" not in w["text"]


def test_a_clear_dropped_from_the_queue_is_told_and_shown():
    """Codex r3 P2: queued, then a DISARM dropped it before the write (a write stalled on USB): the console gets
    fault_clear_not_sent once and the line says it did not go out -- not the previous refusal."""
    b, st = _sent_clear(7_000_000_000)
    b.host.last_dropped["CLEAR_FAULTS"] = 40
    b.channels.take_out()
    assert b._clear_answer(st) == "NOT_SENT"  # noqa: SLF001 -- at once, before the 100 ms
    b._note_why({})  # noqa: SLF001
    b._note_why({})  # noqa: SLF001
    told = [m for _c, m in b.channels.take_out() if m.get("kind") == "fault_clear_not_sent"]
    assert len(told) == 1 and told[0]["reason"] == "dropped_from_queue"
    assert "나가지 못함" in b.why_view()["text"]


def test_the_host_records_a_dropped_clear():
    from forklift_core.mcu_link.messages import ClearFaults
    from forklift_core.plant.mcu_host import HostConfig, McuLinkHost
    h = McuLinkHost(HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=100, outbox_max=8))
    h._enqueue("CLEAR_FAULTS", ClearFaults(1), 0)  # noqa: SLF001
    seq = h.last_queued_seq
    h.request_disarm(0)  # drops the queued CLEAR_FAULTS
    assert h.last_dropped == {"CLEAR_FAULTS": seq}
    assert [o.kind for o in h._outbox] == ["DISARM"]  # noqa: SLF001


def test_the_boards_refusal_of_the_clear_is_on_the_top_line():
    w = stop_why.why_view(mcu_mode=Mode.FAULT, fault_flags=int(FaultFlag.OVERCURRENT_L), mode="STOPPED", stop=None,
                          arm_wait=None, clear_answer="SENSOR_INVALID")
    assert "보드가 결함 지우기를 거부" in w["text"] and "SENSOR_INVALID" in w["text"] and w["clear"]


def test_refusals():
    b, _ = bridge(degrade=True)
    b.host = Host(None)
    assert b._fault_clear_request({}, 5.0)[0] == "no_state"  # noqa: SLF001
    b.host = Host(_state(1_000_000))  # DISARMED: nothing latched
    assert b._fault_clear_request({}, 5.0)[0] == "not_latched"  # noqa: SLF001
    b.host = Host(faulted())
    b.core.phase = rt.READY
    assert b._fault_clear_request({}, 5.0)[0] == "armed" and not b.host.cleared  # noqa: SLF001
    b.core.phase = rt.HELD
    b.host = Host(faulted(), fresh=False)  # a FAULT STATE kept past its freshness: refused, not answered ack
    assert b._fault_clear_request({}, 5.0)[0] == "no_state"  # noqa: SLF001
    b.host = Host(faulted(), queued=16)
    assert b._fault_clear_request({}, 5.0)[0] == "outbox_full" and not b._clear_pending  # noqa: SLF001
    b.host = Host(faulted(), Blocked("no_state"))  # refused after all at the send: the console is told
    b._fault_clear_request({}, 5.0)  # noqa: SLF001
    rec = {}
    b._clear_now(7_000_000_000, rec)  # noqa: SLF001
    assert rec["fault_clear"] == "blocked:no_state"
    assert any(m.get("kind") == "fault_clear_not_sent" for _c, m in b.channels.take_out())


def test_the_state_message_carries_why_and_the_guidance_below():
    b, c = bridge(degrade=True, duty_cap=0.3)
    now = 1_000_000_000
    for _ in range(10):
        c.pump()
        b.cycle(now)
        now += 20_000_000
    c.pump()
    st = c.states[-1]
    assert "why" in st
    assert rt.START_GUIDANCE_TEXT in st["guidance"] and any("개루프(DEGRADE)" in g for g in st["guidance"])
    assert not any(n in st["guidance"] for n in st.get("notes", ()))  # each line in one place only


def test_why_names_the_board_bits_and_offers_clear_only_on_a_fault():
    F = FaultFlag
    w = stop_why.why_view(mcu_mode=Mode.FAULT, fault_flags=int(F.OVERCURRENT_L | F.LIFT_SENSOR_INVALID),
                          mode="STOPPED", stop=None, arm_wait=None, degrade=True)
    assert w["clear"] and w["faults"] == ["OVERCURRENT_L"] and "왼쪽 바퀴 모터 과전류" in w["text"]
    assert "결함 지우기" in w["text"]
    w = stop_why.why_view(mcu_mode=Mode.DISARMED, fault_flags=int(F.COMMAND_TIMEOUT), mode="STOPPED",
                          stop=("mcu_stopping", int(F.COMMAND_TIMEOUT | F.LIFT_SENSOR_INVALID)), arm_wait=None,
                          degrade=True)
    assert not w["clear"] and w["faults"] == ["COMMAND_TIMEOUT"]
    assert w["text"].startswith("정지: 보드가 스스로 멈춤") and "COMMAND_TIMEOUT" in w["text"]
    w = stop_why.why_view(mcu_mode=Mode.DISARMED, fault_flags=0, mode="STOPPED", stop=("stop:console", 0),
                          arm_wait=None)
    assert w["text"].startswith("정지: STOP 버튼") and w["faults"] == []
    w = stop_why.why_view(mcu_mode=Mode.DISARMED, fault_flags=0, mode="TELEOP", stop=None,
                          arm_wait="clock_rate_unverified", clock_progress=(12.0, 20.0))
    assert w == {"tone": "wait", "text": "무장 대기: 보드 시계 확인 중 12/20 s", "faults": [], "clear": False}
    assert stop_why.why_view(mcu_mode=Mode.ARMED, fault_flags=0, mode="TELEOP", stop=None, arm_wait=None) is None
    # outside DEGRADE a KTH bit is shown as it is
    w = stop_why.why_view(mcu_mode=Mode.FAULT, fault_flags=int(F.STEER_SENSOR_INVALID), mode="STOPPED", stop=None,
                          arm_wait=None)
    assert w["faults"] == ["STEER_SENSOR_INVALID"]


def test_every_fault_bit_has_a_text():
    assert set(stop_why.FAULT_TEXT) == {f.name for f in FaultFlag}


def test_the_console_request_reaches_the_bridge_through_the_ledger():
    b, c = bridge()
    now = [1_000_000_000]

    def cycles(n):
        for _ in range(n):
            c.pump()
            b.cycle(now[0])
            now[0] += 20_000_000
        c.pump()
    cycles(2)
    c.request("lease_request")
    cycles(2)
    assert c.lease
    c.request("fault_clear")
    cycles(1)
    r = c.replies[-1]
    assert r["t"] == "reject" and r["reason"] == "no_state"  # no device: no STATE, refused by the bridge itself
