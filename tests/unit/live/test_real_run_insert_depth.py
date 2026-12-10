"""B3-2 (docs/plans/2026-12-11-real-insert-depth-observe.md): the insert-depth observer wired into the real run --
``RunPaths.insert_depth_check`` (a run argument, never a hashed file), the run's raw scans, each STATE's entry with the
loop's settled evidence, the IMU and the core's insert transitions into the observer; one row per insertion; the
commands and phases tick for tick the same as with the check off; an observer that raises never holds the tick."""

from __future__ import annotations

import dataclasses

import pytest

from forklift_core.live import insert_depth_real as idr
from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_run as rr
from forklift_core.live.real_assembly import AssemblyRefused

from test_insert_depth_real import Sync, SyncSaver
from test_real_run import HIL_YAML, START, InlineJobs, Run


@pytest.fixture
def base_prep():
    return rr.prepare_run(rr.RunPaths(s10a=HIL_YAML), clock=lambda: START, jobs_factory=InlineJobs, epoch=9)


@pytest.fixture
def in_thread(monkeypatch):
    """The spawn worker replaced by one that runs each job when polled; the saver synchronous."""
    made = []

    class W(Sync):
        def __init__(self, *a, **k):
            super().__init__()
            made.append(self)
    monkeypatch.setattr(idr, "MatchWorker", W)
    monkeypatch.setattr(idr, "Saver", SyncSaver)
    return made


def observe_prep(base, tmp_path):
    return dataclasses.replace(base, paths=dataclasses.replace(base.paths, insert_depth_check="observe",
                                                               insert_depth_dir=tmp_path))


def s10(r, after_ticks=200):
    """test_real_run's S10-A flow to the lift, then ``after_ticks`` more (the observer decides 1 s late)."""
    r.start()
    assert r.ask("check_bypass", check="d5_pocket", on=True)["t"] == "ack"
    r.tick()
    reply = r.ask("pallet_register", pallet_id="P-S10", pose=[2.6, 0.0, 0.0])
    rev = reply["targets_revision"]
    r.tick(30)
    assert r.ask("operator_start")["t"] == "ack"
    r.say("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=rev)
    r.until(lambda rec: r.loop.core.operator_open() is not None or r.loop.permit.state == ra.LATCHED, 12000)
    op = r.loop.core.operator_open()
    assert op is not None, (r.loop.core.commands.end_reason, r.loop.permit.reason)
    assert r.ask("operator_answer", kind=op["kind"], serial=op["serial"], verdict="confirm")["t"] == "ack"
    r.until(lambda rec: r.loop.permit.state == ra.LATCHED and r.loop.session.results, 4000)
    r.tick(after_ticks)
    return r


def rows(r):
    return [e for e in r.events if e.get("t") == "insert_depth_real"]


def test_an_unknown_mode_or_a_missing_folder_is_refused():
    with pytest.raises(AssemblyRefused) as err:
        rr.prepare_run(rr.RunPaths(s10a=HIL_YAML, insert_depth_check="redrive"), jobs_factory=InlineJobs)
    assert err.value.reasons == ["insert_depth_check_unknown:redrive"]
    with pytest.raises(AssemblyRefused) as err:
        rr.prepare_run(rr.RunPaths(s10a=HIL_YAML, insert_depth_check="observe"), jobs_factory=InlineJobs)
    assert err.value.reasons == ["insert_depth_dir_missing"]


def test_off_by_default_builds_no_observer(base_prep):
    r = Run(base_prep)
    assert r.loop.insert_depth is None
    assert rr.header_row(base_prep, synthetic=True)["insert_depth_check"] == "off"


def test_an_observed_s10_gives_one_final_row_for_its_insertion(base_prep, tmp_path, in_thread):
    r = s10(Run(observe_prep(base_prep, tmp_path)))
    got = rows(r)
    finals = [e for e in got if e.get("final")]
    assert len(finals) == 1, got
    row = finals[0]
    assert row["serial"] == 1 and row["end_reason"] in ("path_end", "insert_end_off_target")
    assert "exception" not in str(row.get("reason")), row
    assert not [e for e in got if str(e.get("reason", "")).startswith("exception")], got
    ob = r.loop.insert_depth
    assert ob.states and ob.scans  # the run's STATEs and raw scans reached it


def test_observe_changes_no_command_and_no_phase(base_prep, tmp_path, in_thread):
    """The same mission with the check off and observed: every frame written and every phase the same, tick for
    tick (the fake clock and the inline jobs make both runs deterministic)."""
    def trace(r):
        # the frames by kind, time and command (the session's seq numbers start at random per run)
        return ([(e["t"], e.get("kind"), e.get("written_ns"), e.get("purpose"), e.get("speed_mps"), e.get("lift_m"),
                  e.get("decided_ns")) for e in r.events if e.get("t") in ("frame_queued", "frame_written")],
                [(t["from"], t["to"], t["time_s"]) for t in r.loop.core.state["transitions"]])
    off = s10(Run(base_prep))
    on = s10(Run(observe_prep(base_prep, tmp_path)))
    assert trace(off) == trace(on)
    assert rows(on) and not rows(off)


def test_a_raising_observer_never_holds_the_mission(base_prep, tmp_path, in_thread):
    r = Run(observe_prep(base_prep, tmp_path))

    def boom(*a, **k):
        raise RuntimeError("observer down")
    r.loop.insert_depth.poll = boom
    s10(r)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"]
    assert any(str(e.get("reason", "")).startswith("exception:tick:RuntimeError") for e in rows(r))


def test_the_close_emits_the_last_rows_and_shuts_the_worker(base_prep, tmp_path, in_thread):
    r = s10(Run(observe_prep(base_prep, tmp_path)), after_ticks=0)  # the row still pending at the close
    r.run.close_workers()
    assert r.loop.insert_depth is None and in_thread[-1].closed
    assert len([e for e in rows(r) if e.get("final")]) == 1
