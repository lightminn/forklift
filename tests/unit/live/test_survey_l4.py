"""The offline L4 start check's replay pieces (docs/plans/2026-12-03-real-survey-map.md 2.7-4): the recorded
datagrams handed out at their recorded receipt, and the record clock that runs from ``lo - 1 s``, holds at ``lo`` until
the bridge is ready for scans, then runs on."""

from __future__ import annotations

import pytest

from forklift_core.live.survey_l4 import RecordClock, RecordSocket

S = 1_000_000_000


def test_the_socket_gives_each_datagram_once_its_receipt_has_come():
    now = [100]
    sock = RecordSocket([(100, b"a"), (150, b"b"), (150, b"c"), (400, b"d")], clock=lambda: now[0])
    assert sock.recv(1 << 20) == b"a"
    with pytest.raises(BlockingIOError):
        sock.recv(1 << 20)
    now[0] = 160
    assert [sock.recv(1 << 20), sock.recv(1 << 20)] == [b"b", b"c"]
    with pytest.raises(BlockingIOError):
        sock.recv(1 << 20)
    now[0] = 10 * S
    assert sock.recv(1 << 20) == b"d"
    assert sock.exhausted
    with pytest.raises(BlockingIOError):  # the record ended: quiet from then on, as a still LiDAR link would be
        sock.recv(1 << 20)
    sock.close()


def test_the_record_clock_runs_from_lo_minus_one_second_and_holds_at_lo():
    host = [50 * S]
    clk = RecordClock(lo_ns=10 * S, host=lambda: host[0])
    assert clk() == 9 * S  # starts one second before lo
    host[0] += S // 2
    assert clk() == 9 * S + S // 2
    host[0] += 3 * S  # the bridge is still coming up: held at lo
    assert clk() == 10 * S and clk.held
    clk.release()
    assert clk() == 10 * S  # runs on from lo, not from where the host clock is
    host[0] += 250_000_000
    assert clk() == 10 * S + 250_000_000 and not clk.held
    assert clk.held_ns == 2 * S + S // 2  # how far the record clock fell behind the host's


def test_a_release_before_lo_lets_the_clock_run_through_without_holding():
    host = [0]
    clk = RecordClock(lo_ns=10 * S, host=lambda: host[0])
    clk.release()
    host[0] += 2 * S
    assert clk() == 11 * S and clk.held_ns == 0


def test_the_record_clock_stops_at_survey_end():
    """Codex C3 round 9 P2: the source's receipt clock and the last call's time are both the end point."""
    host = [0]
    clk = RecordClock(lo_ns=10 * S, end_ns=12 * S, host=lambda: host[0])
    clk.release()
    host[0] += 2 * S + 900_000_000
    assert clk() == 11 * S + 900_000_000 and not clk.ended
    host[0] += 360_000_000
    assert clk() == 12 * S and clk.ended
    host[0] += 5 * S
    assert clk() == 12 * S


def _track(xs, *, start_s, end_s=None, bound=0.004):
    """TEST ONLY: a Track with a STATE every 20 ms over [0, 30] s, x = xs(receipt)."""
    from forklift_core.live import survey_build as sb

    entries = [(k * 0.02 - bound, k * 0.02, (xs(k * 0.02), 0.0, 0.0), True, True, True, True) for k in range(1501)]
    return sb.Track(0, int(start_s * 1e9), None if end_s is None else int(end_s * 1e9), (), tuple(entries), (), ())


def test_the_scene_runs_from_the_start_still_to_the_first_motion():
    """Plan 2.7-4: the scene is the whole proven still after [survey start], not the start check's 2 s -- it ends at the
    last still STATE's earliest measurement before the truck moved."""
    from forklift_core.live.survey_l4 import scene_still

    still = scene_still(_track(lambda t: 0.0 if t <= 5.61 else 0.05 + 0.3 * (t - 5.6), start_s=0.5))
    assert still is not None
    # from the button itself (the mapping's start still reaches up to 1 s before it; the scene does not -- Codex C3
    # round 6 P2), to the last still STATE's earliest measurement
    assert still.lo_ns == int(0.5e9) and still.hi_ns == pytest.approx(5.6e9 - 0.004e9, abs=1e3)


def test_a_start_that_moved_within_two_seconds_has_no_scene():
    from forklift_core.live.survey_l4 import scene_still

    assert scene_still(_track(lambda t: 0.0 if t <= 1.5 else 0.3 * (t - 1.5), start_s=0.5)) is None


def test_the_scene_ends_at_survey_end_at_the_latest():
    from forklift_core.live.survey_l4 import scene_still

    still = scene_still(_track(lambda t: 0.0, start_s=0.5, end_s=4.0))
    assert still is not None and still.hi_ns <= int(4.0e9)


def test_only_the_datagrams_received_inside_the_input_window_are_replayed(tmp_path):
    """Plan 2.7-4 (Codex C3 round 7 P2): [lo - 1 s, survey_end] for the pre-check and the run alike -- older frames
    would pile up at the first tick, past the operating source's reads per tick."""
    import base64
    import json

    from forklift_core.live.survey_l4 import window_datagrams

    rows = [{"t": "state", "host_ns": 5 * S}]
    rows += [{"t": "survey_scan", "host_recv_ns": k * S // 10, "frame": base64.b64encode(bytes([k])).decode()}
             for k in range(0, 200)]
    rows.append({"t": "survey_scan", "frame": base64.b64encode(b"x").decode()})  # no receipt: never replayed
    path = tmp_path / "survey.jsonl"
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    got = window_datagrams(path, lo_ns=10 * S, end_ns=12 * S)
    assert [ns for ns, _ in got] == [k * S // 10 for k in range(90, 121)]
    assert got[0][1] == bytes([90]) and got[-1][1] == bytes([120])
