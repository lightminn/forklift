"""The console hub's hand-over gate (docs/plans/2026-12-10-console-hub.md 3): on a hub-started child, no motion
permission until the new connection has seen the truck stand -- a continuous window of fresh DISARMED STATEs of one
boot with the wheels still -- and no automatic start DISARM while the board still reports ARMED or STOPPING."""

import json
import os
from types import SimpleNamespace

from forklift_core.live.handover_gate import (NO_WHEEL_STAND_S, STAND_S, HandoverGate, read_close_verdict,
                                              read_end_reason, write_close_verdict, write_end_reason)
from forklift_core.mcu_link.messages import FaultFlag, Mode

MS = 1_000_000
S = 1_000_000_000


def st(t_ms, *, mode=Mode.DISARMED, boot=9, left=100, right=200, faults=FaultFlag(0)):
    return SimpleNamespace(mcu_time_us=int(t_ms * 1000), boot_id=boot, mode=mode, wheel_count_left=left,
                           wheel_count_right=right, fault_flags=faults)


def feed(g, t0_ms, t1_ms, every_ms=20, **kw):
    """STATEs from ``t0_ms`` to ``t1_ms`` (MCU ms), each received 3 ms after it on a host clock offset by 1 s."""
    t = t0_ms
    while t <= t1_ms:
        g.on_state(S + int(t * MS) + 3 * MS, st(t, **kw))
        t += every_ms
    return S + int((t - every_ms) * MS) + 3 * MS


def test_the_gate_opens_after_half_a_second_of_still_disarmed_states_and_stays_open():
    g = HandoverGate()
    now = feed(g, 0, 480)
    assert not g.opened and g.motion_hold(now).startswith("handover:standing")
    now = feed(g, 500, 520)
    assert g.opened and g.motion_hold(now) is None
    assert g.evidence["kind"] == "wheels_still" and g.evidence["stand_s"] >= STAND_S
    feed(g, 540, 600, mode=Mode.ARMED, left=500)  # what the new child itself does after it never closes the gate again
    assert g.opened


def test_no_state_yet_holds_both_the_disarm_and_motion():
    g = HandoverGate()
    assert g.disarm_hold(S) == "handover:no_state"
    assert g.motion_hold(S) == "handover:no_state"


def test_a_board_still_armed_or_stopping_holds_the_automatic_disarm_but_fault_and_disarmed_do_not():
    g = HandoverGate()
    now = feed(g, 0, 100, mode=Mode.STOPPING)
    assert g.disarm_hold(now) == "handover:board_stopping"
    assert g.motion_hold(now) == "handover:waiting_disarmed"
    now = feed(g, 120, 200, mode=Mode.ARMED)
    assert g.disarm_hold(now) == "handover:board_armed"
    now = feed(g, 220, 300, mode=Mode.FAULT)
    assert g.disarm_hold(now) is None  # outputs off; the new child's DISARM clears the latch and starts the window
    now = feed(g, 320, 400)
    assert g.disarm_hold(now) is None


def test_a_stale_newest_state_holds_the_disarm_again():
    g = HandoverGate()
    now = feed(g, 0, 100)
    assert g.disarm_hold(now) is None
    assert g.disarm_hold(now + 300 * MS) == "handover:no_state"


def test_wheel_motion_restarts_the_window():
    g = HandoverGate()
    feed(g, 0, 400)
    feed(g, 420, 420, left=110)  # ten counts: the truck rolls
    now = feed(g, 440, 800, left=110)
    assert not g.opened  # 380 ms since the restart
    feed(g, 820, 940, left=110)
    assert g.opened


def test_a_count_jitter_inside_the_tolerance_is_a_stand():
    g = HandoverGate()
    t = 0
    for k in range(30):
        g.on_state(S + t * MS, st(t, left=100 + (k % 2), right=200 - (k % 2)))
        t += 20
    assert g.opened


def test_a_gap_a_reboot_or_a_mode_change_restarts_the_window():
    for spoil in ({"gap": True}, {"boot": 10}, {"mode": Mode.STOPPING}, {"mode": Mode.ARMED}):
        g = HandoverGate()
        feed(g, 0, 400)
        if spoil.get("gap"):
            now = feed(g, 600, 900)  # 200 ms without a STATE
        else:
            feed(g, 420, 420, **{k: v for k, v in spoil.items()})
            now = feed(g, 440, 900, **({"boot": 10} if "boot" in spoil else {}))
        assert not g.opened, spoil
        assert g.motion_hold(now).startswith("handover:standing"), spoil


def test_a_link_loss_restarts_the_window():
    g = HandoverGate()
    feed(g, 0, 400)
    g.lost("link_down")
    feed(g, 420, 800)
    assert not g.opened


def test_no_readable_wheel_takes_the_longer_outputs_off_window_and_says_so():
    g = HandoverGate()
    now = feed(g, 0, 1000, faults=FaultFlag.ENCODER_GAP)  # the shared gap: neither wheel can be read
    assert not g.opened
    assert g.motion_hold(now).startswith("handover:no_wheel_measurement")
    feed(g, 1020, NO_WHEEL_STAND_S * 1000 + 20, faults=FaultFlag.ENCODER_GAP)
    assert g.opened and g.evidence["kind"] == "outputs_off_only" and "ENCODER_GAP" in g.evidence["wheel_faults"]


def test_one_faulted_wheel_leaves_the_other_one_checked():
    """Codex PR-1a r1 P1-1: a left-wheel fault must not hide the right wheel rolling."""
    g = HandoverGate()
    t, right = 0, 200
    while t <= 4000:
        g.on_state(S + t * MS, st(t, right=right, faults=FaultFlag.ENCODER_STUCK_L))
        t, right = t + 20, right + 3  # rolling: past the tolerance every step
    assert not g.opened and g.last_restart == "wheels_moved"
    feed(g, 4020, 4560, right=right, faults=FaultFlag.ENCODER_STUCK_L)
    assert g.opened and g.evidence["kind"] == "one_wheel_still" and g.evidence["wheels_read"] == [None, "right"]


def test_a_part_fault_latched_in_fault_mode_still_shows_the_stand():
    """Codex PR-1a r1 P2-1: a DISARM does not clear a part fault's FAULT, and a DEGRADE teleop may arm from it."""
    g = HandoverGate()
    feed(g, 0, 540, mode=Mode.FAULT, faults=FaultFlag.ENCODER_JUMP_L)
    assert g.opened and g.evidence["kind"] == "one_wheel_still"


def test_a_fault_appearing_mid_window_keeps_the_window_but_needs_the_longer_span():
    g = HandoverGate()
    feed(g, 0, 300)
    feed(g, 320, 700, faults=FaultFlag.ENCODER_GAP)
    assert not g.opened  # 0.7 s < 3 s once a sample without a valid wheel reading is in it


def test_view_reports_the_progress_for_the_console():
    g = HandoverGate()
    now = feed(g, 0, 200)
    v = g.view(now)
    assert v["opened"] is False and v["need_s"] == STAND_S and 0.19 <= v["stand_s"] <= 0.21
    assert v["reason"] == "handover:standing"


def test_close_verdict_round_trips_as_one_json_line_on_the_hub_fd():
    r, w = os.pipe()
    write_close_verdict(w, mode="teleop", stop="confirmed", reason=None, detail={"disarm_seq": 12})
    os.close(w)
    with os.fdopen(r) as f:
        text = f.read()
    assert text.count("\n") == 1
    v = read_close_verdict(text)
    assert v == {"t": "hub_close", "mode": "teleop", "stop": "confirmed", "reason": None, "detail": {"disarm_seq": 12}}
    assert read_close_verdict("") is None and read_close_verdict("not json\n") is None
    assert json.loads(text)["t"] == "hub_close"


def test_write_close_verdict_without_a_fd_does_nothing_and_a_closed_fd_does_not_raise():
    write_close_verdict(None, mode="bench", stop="unconfirmed", reason="x")
    r, w = os.pipe()
    os.close(r)
    os.close(w)
    write_close_verdict(w, mode="bench", stop="unconfirmed", reason="x")  # EBADF swallowed: the close goes on


def test_end_reason_rides_the_hub_fd_beside_the_close_verdict():
    """Console hub PR-3: the operating run's refusal list (or end reason) as a ``hub_end`` line; the close verdict on
    the same fd is still read as before, and nothing to say writes nothing."""
    r, w = os.pipe()
    write_end_reason(w, mode="operating", why=[])
    write_close_verdict(w, mode="operating", stop="confirmed", reason=None)
    write_end_reason(w, mode="operating", why=["current_site_stale:s10a", "device_busy:1234"])
    os.close(w)
    with os.fdopen(r) as f:
        text = f.read()
    assert len(text.splitlines()) == 2
    assert read_end_reason(text) == ["current_site_stale:s10a", "device_busy:1234"]
    assert read_close_verdict(text)["stop"] == "confirmed"
    assert read_end_reason('{"t":"hub_close"}\nnot json\n') is None
    write_end_reason(None, mode="operating", why=["x"])  # no fd: nothing, no error


def test_a_long_end_list_is_bounded_well_under_a_pipe_buffer():
    """Codex PR-3 r1 P2-4: the hub reads the line after the child ended, so it never fills the pipe."""
    from forklift_core.live.handover_gate import END_ITEMS_MAX

    r, w = os.pipe()
    write_end_reason(w, mode="operating", why=["x" * 5000] * 500)
    os.close(w)
    with os.fdopen(r) as f:
        text = f.read()
    why = read_end_reason(text)
    assert len(text.encode()) <= 3500 and why[-1].endswith("more") and why[0].startswith("xxx")
    r, w = os.pipe()
    write_end_reason(w, mode="operating", why=["거부" * 300] * 30)  # Korean: three bytes a character (r2 P2-4)
    write_end_reason(w, mode="operating", why=["가" * 5000])
    os.close(w)
    with os.fdopen(r, encoding="utf-8") as f:
        lines = f.read().splitlines()
    assert all(len(x.encode()) <= 3500 for x in lines) and len(lines) == 2
    assert read_end_reason(lines[0])[-1].endswith("more") and read_end_reason(lines[1])[0].startswith("가")
    assert END_ITEMS_MAX == 24


def test_a_long_close_verdict_is_bounded_too():
    """Codex PR-3 r3 P2-2: a long exception text in the closing verdict never fills the pipe."""
    r, w = os.pipe()
    write_close_verdict(w, mode="operating", stop="unconfirmed", reason="x" * 100000, detail={"e": "y" * 100000})
    os.close(w)
    with os.fdopen(r) as f:
        text = f.read()
    v = read_close_verdict(text)
    assert len(text) < 2000 and v["stop"] == "unconfirmed" and len(v["reason"]) == 300
    assert v["detail"] == {"truncated": True}
