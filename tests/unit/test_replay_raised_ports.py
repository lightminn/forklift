"""A raised slam job's recorded ports in a format-2 record (A2b plan 2.3, 2.8; Codex A2b-2 r1 P2-3): the tilt window
is filled by the physics steps, which a replay does not run, so the capture reads it through the recorded port
``SimTruth.tilt_window`` and counts it outside the port; the overlap query (``SimTruth.support_overlap``) and the
load state (``SimTruth.fork_load_state``) hand back what the run read. A run and its replay reach the same state
and end with the same reason, on the normal path, a tilt over the limit and an obstructed drop; and the runner
wires these ports as described."""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim/isaac"))

import raised_job as RJ  # noqa: E402

LEVEL = 0.0
OVER = RJ.TILT_LIMIT_RAD * 1.5
FLOOR = {"path": "/World/Floor/SM_floor28", "rigid_body": "", "static": True, "top_z_m": 0.0, "rest_offset_m": 0.0}
CRATE = {"path": "/World/NewObstacle_0", "rigid_body": "", "static": True, "top_z_m": 0.20, "rest_offset_m": 0.0}


def _mission(state, step, tilt_port, overlap_port, load_port, require):
    """The runner's order: physics steps, a capture's tilt window (counted outside the port), the load state, then
    the drop check on the overlap answer. ``require`` ends the mission the runner's way."""
    for tick in range(4):
        step(tick)
    window = tilt_port()
    state["raised_tilt_captures"].append({"tick": window["tick"], "max_tilt_rad": window["max_tilt_rad"],
                                          "exceeded": window["exceeded"]})
    require(not window["exceeded"], "surface:support_unverified")
    state["load"] = load_port()
    blockers = RJ.overlap_blockers(overlap_port({"centre_m": [3.0, 0.0, 0.1]}), surface_is_floor=True)
    state["support_overlap"] = {"drop": {"blockers": blockers}}
    require(not blockers, "surface:drop_obstructed")


class Ended(Exception):
    pass


def _require(ok, reason):
    if not ok:
        raise Ended(reason)


def _record_and_replay(tmp_path, pitches, hits):
    from forklift_core.mission.boundary_record import BoundaryRecorder, DictWatch, RecordingGate, recorded_function
    from forklift_core.mission.replay import ReplayGate, ReplaySession

    def fresh():
        return {"raised_tilt": {"drive_frames": 0, "run_max_rad": 0.0}, "raised_tilt_captures": []}

    # the run: the steps push the tilt (outside the state) and count in the watched key
    rec = BoundaryRecorder(tmp_path, value_format=2)
    gate = RecordingGate(rec)
    state = fresh()
    window = RJ.TiltWindow()
    tick_now = {"tick": -1}
    watch = DictWatch(rec, {"state": state}, keys={"state": ["raised_tilt"]})

    def physics(tick):
        window.push(tick, 0.0, pitches[tick])
        tick_now["tick"] = tick
        state["raised_tilt"]["drive_frames"] += 1
        state["raised_tilt"]["run_max_rad"] = max(state["raised_tilt"]["run_max_rad"], abs(pitches[tick]))

    def tilt():
        w = window.window(tick_now["tick"])
        w["tick"] = tick_now["tick"]
        w["exceeded"] = RJ.tilt_exceeds(w)
        return w

    step = recorded_function(physics, "Vehicle", "step", gate, watch=watch)
    ports = (recorded_function(tilt, "SimTruth", "tilt_window", gate),
             recorded_function(lambda box: hits, "SimTruth", "support_overlap", gate),
             recorded_function(lambda: "loaded", "SimTruth", "fork_load_state", gate))
    rec.tick_begin(0, tick_t=0.0, work_t=0.0, commands=[], stop_kind="none")
    ended = None
    try:
        _mission(state, step, *ports, _require)
    except Ended as e:
        ended = str(e)
    rec.tick_end(outputs={}, branches=[])
    rec.close()

    # the replay: no physics, the window object stays empty; the ports hand back the record
    session = ReplaySession(tmp_path)
    rgate = ReplayGate(session)
    rstate = fresh()
    rwatch = DictWatch(None, {"state": rstate}, keys={"state": ["raised_tilt"]})

    def not_run(*a, **kw):
        raise AssertionError("a replayed physics step or port must not run")

    rstep = recorded_function(not_run, "Vehicle", "step", rgate, watch=rwatch)
    rports = tuple(recorded_function(not_run, "SimTruth", m, rgate)
                   for m in ("tilt_window", "support_overlap", "fork_load_state"))
    session.tick_begin(0, tick_t=0.0, work_t=0.0, commands=[], stop_kind="none")
    rended = None
    try:
        _mission(rstate, rstep, *rports, _require)
    except Ended as e:
        rended = str(e)
    session.tick_end(outputs={}, branches=[])
    session.finish()
    return state, ended, rstate, rended


@pytest.mark.parametrize("pitches, hits, reason", [
    ([LEVEL] * 4, [FLOOR], None),
    ([LEVEL, OVER, LEVEL, LEVEL], [FLOOR], "surface:support_unverified"),
    ([LEVEL] * 4, [FLOOR, CRATE], "surface:drop_obstructed"),
])
def test_a_raised_job_s_ports_replay_to_the_same_state_and_reason(tmp_path, pitches, hits, reason):
    state, ended, rstate, rended = _record_and_replay(tmp_path, pitches, hits)
    assert ended == reason and rended == reason
    assert rstate == state
    assert state["raised_tilt"]["drive_frames"] == 4 and len(state["raised_tilt_captures"]) == 1


def test_the_runner_wires_the_raised_ports_and_counts_outside_them():
    source = (ROOT / "sim/isaac/run_transport.py").read_text()
    assert 'raised_recorded_(raised_fork_load_state, "SimTruth", "fork_load_state", boundary)' in source
    assert 'raised_recorded_(raised_tilt_port, "SimTruth", "tilt_window", boundary)' in source
    assert 'overlap_recorded_(support_overlap_hits, "SimTruth", "support_overlap", boundary)' in source
    read = source[source.index("    def raised_tilt_read(kind_):"):]
    read = read[:read.index("\n\n")]
    assert "raised_tilt_port()" in read and 'state["raised_tilt_captures"].append' in read
    # the physics step's counts are the step watch's key; the captures are not
    assert '*(("raised_tilt",) if raised_tilt_ is not None else ())' in source
    # the pick check sits on drive()'s first recorded tick, before any drive command
    head = source[source.index('boundary.recorder.tick_begin(-1, tick_t=0.0'):].splitlines()[:60]
    assert any('require(not raised_overlap_("pick"), "surface_unsupported:footprint_obstructed")' in ln for ln in head)
    assert 'require(not raised_overlap_("drop"), "surface:drop_obstructed")' in source
