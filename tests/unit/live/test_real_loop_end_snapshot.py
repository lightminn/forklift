"""#23 C3 (docs/plans/2026-12-07-real-return-progress.md): the run's end snapshot, read where a clean deadline is found
(``RealRun.stop_reason``), and the permit's latch time that withholds the teleop handoff after any latch in the
mission."""

from types import SimpleNamespace

from test_real_loop_stop_replan import ON, return_cusp, run_until

from forklift_core.live.real_run import RealRun


def in_return():
    r = return_cusp(0.0)
    run_until(r, lambda rec: r.core.ms.phase == "return_home" and r.core.commands.status == "running")
    return r


def test_the_permit_records_its_first_latch_time_only():
    r = in_return()
    p = r.loop.permit
    assert p.last_latch_ns is None
    p.latch(r.now, "test_latch")
    first = p.last_latch_ns
    assert first == r.now
    p.latch(r.now + 5_000_000, "again")  # a latch while latched retries the DISARM: not a new latch
    assert p.last_latch_ns == first


def test_a_deadline_in_a_running_return_snapshots_it_once():
    r = in_return()
    mid = r.core.commands.mission_id
    r.loop.note_end("deadline", r.now)
    snap = dict(r.loop.end_snapshot)
    assert snap["cause"] == "deadline" and snap["mission_id"] == mid
    assert (snap["phase"], snap["status"], snap["withdrawn"]) == ("return_home", "running", True)
    assert snap["latched_in_mission"] is False and snap["emergency_queued"] is False
    assert snap["time_s"] == r.loop._t(r.now)  # noqa: SLF001
    r.loop.note_end("signal", r.now + 1)
    assert r.loop.end_snapshot == snap  # the first end only
    r.loop.permit.latch(r.now + 2, "closing")  # the normal closing's latch comes after the snapshot
    assert r.loop.end_snapshot == snap


def test_a_latch_inside_the_mission_marks_the_snapshot_and_one_before_its_submit_does_not():
    r = in_return()
    r.loop.permit.last_latch_ns = r.loop.start_ns  # before this mission's accepted submit (the real commands log)
    r.loop.note_end("deadline", r.now)
    assert r.loop.end_snapshot["latched_in_mission"] is False
    r = in_return()
    r.loop.permit.latch(r.now, "authorization_revoked")
    r.loop.note_end("deadline", r.now + 20_000_000)
    assert r.loop.end_snapshot["latched_in_mission"] is True


def test_a_stop_queued_at_the_deadline_is_recorded():
    r = in_return()
    r.loop.channels._stops[("c", 1)] = ("op", {"t": "stop"})  # noqa: SLF001 -- taken in, not processed yet
    r.loop.note_end("deadline", r.now)
    assert r.loop.end_snapshot["emergency_queued"] is True


def test_a_cancel_taken_in_the_return_is_seen_by_the_snapshot():
    r = in_return()
    r.say("mission_cancel", mission_id=r.core.commands.mission_id)
    r.tick()
    r.loop.note_end("deadline", r.now)
    assert r.loop.end_snapshot["status"] in ("cancelling", "cancelled")  # either way not a running return


def test_without_a_mission_the_snapshot_names_none():
    from real_loop_rig import Rig
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    r.start()
    r.loop.note_end("deadline", r.now)
    snap = r.loop.end_snapshot
    assert (snap["mission_id"], snap["phase"], snap["status"], snap["withdrawn"]) == (None, None, "idle", False)


def test_stop_reason_snapshots_the_deadline_and_the_signal_and_nothing_else():
    noted = []
    tr = SimpleNamespace(lost=None, revoked=None, ownership=None)

    def run_with(**loop_kw):
        return SimpleNamespace(finishing=lambda: False, sources=SimpleNamespace(transport=tr, replay=None),
                               loop=SimpleNamespace(fatal_source=None, session=SimpleNamespace(results=[]),
                                                    note_end=lambda cause, ns: noted.append((cause, ns)), **loop_kw),
                               prep=SimpleNamespace(paths=SimpleNamespace(full_transport=True)))
    assert RealRun.stop_reason(run_with(), 5, 10, None) is None and noted == []
    assert RealRun.stop_reason(run_with(), 10, 10, None) == "deadline" and noted == [("deadline", 10)]
    stop = SimpleNamespace(is_set=lambda: True)
    assert RealRun.stop_reason(run_with(), 3, 10, stop) == "signal" and noted[-1] == ("signal", 3)
    tr.lost = "gone"
    assert RealRun.stop_reason(run_with(), 11, 10, None) == "gone" and len(noted) == 2
