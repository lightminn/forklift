"""3b-1 (docs/design/2026-12-22-b-stop-replan-late-hold.md): a B approach off its path stands as one held stop, 5 s, and
is replanned from the measured pose to the same stand on the first request's inputs -- under the hold it started with,
inside the confirmed area alone; with the option off, an answer that moves the end or leaves the area, or before the
first DRIVE's proof it ends ``b_off_path`` as before."""

import numpy as np
from real_loop_rig import Path_
from test_real_loop_b_mission import b_rig as b_rig_
from test_real_loop_b_mission import b_submitted, ended, run_until
from test_real_loop_stop_replan import ON

B_ON = {**ON, "real_b_stop_replan": True}


def b_rig(options=B_ON):
    r = b_rig_(rig_kw={"core_options": options})
    r.events = []
    r.loop.events = r.events.append
    return r


def pushed_off(r, dy=0.15):
    """B under way, then its path moved ``dy`` beside the truck (as if the truck had slid off it)."""
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and "approach" in r.core.paths
              and r.loop._first_drive is not None and r.loop._first_drive["proven"])  # noqa: SLF001
    r.core.paths["approach"].poses[:, 1] += dy


def put_back(r, dy=0.15):
    r.core.paths["approach"].poses[:, 1] -= dy


def warned(r, kind):
    return [e for e in r.events if e.get("t") == "warning" and e.get("kind") == kind]


def test_b_off_its_path_stands_5_s_and_is_replanned_to_the_same_stand():
    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    tracker = r.core.trackers["approach"]
    put_back(r)  # the installed end where it was: the answer (the rig's straight to it) ends there
    assert r.core.slam["tracker"].mode == "holding"  # B holds from its start
    holds = len(r.core.slam["holds"])
    run_until(r, lambda: r.core.trackers.get("approach") is not tracker or ended(r))
    assert not ended(r)
    # asked and taken under the same hold (design 2.7): no release for it
    assert r.core.slam["tracker"].mode == "holding"
    assert not any(h.get("reason") == "stop_replan" for h in r.core.slam["holds"][holds:])
    assert [p for p, _, _ in r.stop_asked] == ["approach"]
    assert r.core.b_replanned
    rows = r.core.state["stop_replans"]
    assert [(x["phase"], x["reason"], x["status"]) for x in rows] == [("approach", "b_off_path", "success")]
    w = warned(r, "b_off_path")
    assert len(w) == 1 and w[0]["replan_asked"] is True
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")


def test_the_stop_waits_5_s_of_measured_stand_before_it_asks():
    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    t0 = r.now
    put_back(r)
    run_until(r, lambda: bool(r.stop_asked) or ended(r))
    assert (r.now - t0) / 1e9 >= r.loop.CUSP_STAND_S


def test_without_the_option_b_off_its_path_ends_at_once():
    r = b_rig(options=ON)
    pushed_off(r)
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "b_off_path")
    assert r.stop_asked == [] and r.loop._b_off_stop is None  # noqa: SLF001


def moved_end(pend):
    return Path_(float(pend.rear[0]), float(pend.rear[0]) + 0.5, 1)  # not the installed stand


def test_an_answer_that_moves_the_stand_is_not_taken_and_the_need_times_out():
    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    put_back(r)
    r.stop_answers = [moved_end] * 40
    run_until(r, lambda: ended(r))
    assert r.core.commands.status == "cancelled"
    assert "grid_wait_timeout:stop_replan" in r.core.commands.end_reason
    assert {a["status"] for a in r.loop.session.results[-1]["stop_replans"][0]["answers"]} == {"approach_end_moved"}
    assert not r.core.b_replanned


def test_an_answer_outside_the_confirmed_area_is_not_taken():
    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    put_back(r)

    def wide(pend):  # out 1.5 m to the side and back to the stand: the end kept, the way outside the area
        end = r.core.paths["approach"].poses[-1]
        x0 = float(pend.rear[0])
        xs = np.linspace(x0, float(end[0]), 60)
        p = Path_(x0, float(end[0]), 1)
        p.poses = np.column_stack((xs, 1.5 * np.sin(np.linspace(0, np.pi, 60)), np.zeros(60)))
        p.poses[-1] = end
        p.directions, p.curvatures_inv_m = np.ones(60, int), np.zeros(60)
        return p
    r.stop_answers = [wide] * 40
    run_until(r, lambda: ended(r))
    assert {a["status"] for a in r.loop.session.results[-1]["stop_replans"][0]["answers"]} == {"b_outside_area"}


def test_before_the_first_drives_proof_the_off_path_is_not_held():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    r.loop._first_drive.update(proven=False)  # noqa: SLF001
    r.core.paths["approach"].poses[:, 1] += 0.15
    r.tick(3)
    assert r.loop._b_off_stop is None  # noqa: SLF001


def test_a_replanned_b_sweeps_inside_the_confirmed_area_alone(monkeypatch):
    from types import SimpleNamespace

    from forklift_core.planning import b_approach as ba

    r = b_rig()
    pushed_off(r)
    run_until(r, lambda: r.loop._b_off_stop is not None)  # noqa: SLF001
    put_back(r)
    tracker = r.core.trackers["approach"]
    fz = r.loop.frozen
    area = list(fz.b["area"])
    # a preview's grown area far wider than the confirmed one (a B started on a confirmed preview)
    r.loop.frozen = type(fz)(**{**fz.__dict__, "b": {**fz.b, "preview_area": [area[0], area[1], 50.0, 50.0,
                                                                              area[4]]}})
    seen = []
    real = ba.b_sweep_refusal

    def spy(pose, fp, hull, area_, **kw):
        seen.append(float(area_.length_m))
        return real(pose, fp, hull, area_, **kw)
    monkeypatch.setattr(ba, "b_sweep_refusal", spy)
    booked = SimpleNamespace(speed_mps=0.0)
    r.loop._b_sweep_refusal(booked)  # noqa: SLF001
    run_until(r, lambda: r.core.trackers.get("approach") is not tracker or ended(r))
    assert r.core.b_replanned
    r.loop._b_sweep_refusal(booked)  # noqa: SLF001
    assert seen[0] == 50.0 and seen[-1] == float(area[2])


def test_the_gate_opens_for_b_only_with_the_option():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and "approach" in r.core.trackers)
    assert r.core.approach_replan_open() and r.core.b_replan_open()
    r.core.options.real_b_stop_replan = False
    assert not r.core.approach_replan_open()
