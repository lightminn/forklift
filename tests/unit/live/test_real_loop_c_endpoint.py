"""Refusal bundle 4 item 2 (docs/plans/2026-12-07-refusal-bundle-4.md): on the real truck a C mission's final leg end in
``approach`` or ``insert`` missed on heading -- not off the path, not a cusp -- is held at wheels 0, stands 1 s, warns
``endpoint_off_tolerance`` and arrives where it stands; the arrival hands that stand to C's own physical gates (the
transition check's measured fit, the insert end's settle and stand). A's approach end keeps its stop (no physical fork
judgement on A while the D5 runs by the bypass)."""

import dataclasses

import numpy as np
import pytest

from forklift_core.localization.slam_pose import compose
from forklift_core.perception.bundled_decision import pallet_centre

from test_real_loop_b_mission import ended, run_until, stages
from test_real_loop_c_mission import c_open, c_rig, c_submitted  # noqa: F401 -- c_open is a fixture

assert c_open


def miss_in(r, phase, monkeypatch, yaw_off=0.04, past_m=0.0, side_m=0.0, within_m=0.05):
    """The measured heading turns ``yaw_off`` in the last ``within_m`` of ``phase``'s path, the truck ``past_m`` further on and
    ``side_m`` to the left (and stays so in that phase)."""
    tick = r.core.hooks._base._tick  # noqa: SLF001
    orig = tick.slam_rear
    box = {"on": False}

    def slam_rear(t):
        rear = np.asarray(orig(t), dtype=float).copy()
        tr = r.core.trackers.get(phase)
        if r.core.ms.phase == phase and tr is not None and tr.remaining_to_goal_m() < within_m:
            box["on"] = True
        if box["on"] and r.core.ms.phase == phase:
            rear[2] += yaw_off
            rear[:2] += past_m * np.array([np.cos(rear[2]), np.sin(rear[2])]) + side_m * np.array([-np.sin(rear[2]), np.cos(rear[2])])
        return rear
    monkeypatch.setattr(tick, "slam_rear", slam_rear)


def warned(r, kind):
    return [w for w in r.loop.warnings if w["kind"] == kind]


def test_a_c_approach_end_off_heading_warns_and_goes_to_the_transition_check(c_open, monkeypatch):
    r = c_rig()
    miss_in(r, "approach", monkeypatch, yaw_off=0.03)
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase != "approach" or ended(r), limit=8000)
    rows = warned(r, "endpoint_off_tolerance")
    assert [row["phase"] for row in rows] == ["approach"], (r.core.commands.end_reason, stages(r))
    assert rows[0]["failure"] == "endpoint_heading" and abs(rows[0]["yaw_error_rad"]) > 0.02
    assert "transition" in r.core.state["c_mission"]  # the stand went to C's own check
    assert "Tracking failed" not in str(r.core.commands.end_reason)


def test_a_c_insert_end_off_heading_warns_and_lifts_from_that_stand(c_open, monkeypatch):
    r = c_rig()
    miss_in(r, "insert", monkeypatch, yaw_off=0.03)
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", (r.core.commands.end_reason, stages(r))
    assert [row["phase"] for row in warned(r, "endpoint_off_tolerance")] == ["insert"]
    assert "insert_end_off_target" in r.core.state["c_mission"].get("warnings", [])


def test_a_c_insert_rolled_a_little_past_its_end_lifts_from_there(c_open, monkeypatch):
    """ws1 33050: the wheels rolled on 11.5 mm past the insert's end, the tracker arrives within 8 mm only, no path was
    left to drive, and after 5 s without a permission the insert ended for a person to clear up."""
    r = c_rig()
    miss_in(r, "insert", monkeypatch, yaw_off=0.0, past_m=0.020, within_m=0.0085)
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", (r.core.commands.end_reason, stages(r))
    rows = warned(r, "endpoint_off_tolerance")
    assert [row["phase"] for row in rows] == ["insert"] and rows[0]["failure"] is None
    assert 0.008 < rows[0]["position_error_m"] < 0.021


@pytest.mark.parametrize("phase", ["approach", "insert"])
def test_a_c_end_missed_sideways_goes_on_from_the_stand(phase, c_open, monkeypatch):
    """A map job's rule since the insert follows the SLAM; a camera job drove at an end 12 mm beside it for its whole time."""
    r = c_rig()
    miss_in(r, phase, monkeypatch, yaw_off=0.0, side_m=0.012, within_m=0.02)
    c_submitted(r)
    nxt = {"approach": "insert", "insert": "lift"}[phase]
    run_until(r, lambda: r.core.ms.phase == nxt or ended(r), limit=8000)
    assert r.core.ms.phase == nxt, (r.core.commands.end_reason, stages(r))
    assert [row["phase"] for row in warned(r, "endpoint_off_tolerance")] == [phase]
    if phase == "approach":
        assert "transition" in r.core.state["c_mission"]  # the fit judged at that stand


def shifted(r, name, monkeypatch, lateral=0.08):
    """The loop's check ``name`` judges a stand ``lateral`` metres to the side of the measured one (a real stand
    error, not a patched answer): the odometry pose moved across the truck for that call only."""
    orig = getattr(r.loop, name)

    def call(t):
        x, y, yaw = r.loop.odom_pose
        saved = r.loop.odom_pose
        r.loop.odom_pose = (x - lateral * np.sin(yaw), y + lateral * np.cos(yaw), yaw)
        try:
            return orig(t)
        finally:
            r.loop.odom_pose = saved
    monkeypatch.setattr(r.loop, name, call)


def test_a_c_approach_end_whose_stand_does_not_fit_is_refused_before_the_insert(c_open, monkeypatch):
    r = c_rig()
    miss_in(r, "approach", monkeypatch, yaw_off=0.03)
    shifted(r, "c_transition_check", monkeypatch)
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase != "approach" or ended(r), limit=8000)
    assert ended(r) and "insert_start_misaligned" in str(r.core.commands.end_reason), stages(r)
    cm = r.loop.session.results[0]["c_mission"]  # the ended mission's result (the end resets the state)
    assert "insert" not in stages(r) and "exempt_opened_s" not in cm
    assert cm["transition"]["why"] == "insert_start_misaligned"
    assert [row["phase"] for row in warned(r, "endpoint_off_tolerance")] == ["approach"]


def test_a_c_insert_end_whose_stand_does_not_fit_warns_and_lifts(c_open, monkeypatch):
    """The forks are in: ended here they were a person's to back out (lead 2026-12-25)."""
    r = c_rig()
    miss_in(r, "insert", monkeypatch, yaw_off=0.03)
    shifted(r, "c_insert_end_check", monkeypatch)
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", (r.core.commands.end_reason, stages(r))
    cm = r.core.state["c_mission"]
    assert cm["insert_end_fit"]["why"] == "insert_fit_bound" and "insert_end_not_fitting" in cm["warnings"]
    (row,) = warned(r, "insert_end_not_fitting")
    assert row["why"] == "insert_fit_bound" and abs(row["offset_m"]) > 0.05


def test_forks_in_too_deep_still_end_it_where_the_fit_reads_outside_too(c_open, monkeypatch):
    r = c_rig()
    miss_in(r, "insert", monkeypatch, yaw_off=0.03)
    shifted(r, "c_insert_end_check", monkeypatch)
    c_submitted(r)
    s_ = r.loop.recognition.s
    s_.fork_fit = dataclasses.replace(s_.fork_fit, usable_depth_m=1.0)
    monkeypatch.setattr(r.loop, "_c_reach", lambda fit_, region, *, stop_m, yaw_rad: 9.0 if stop_m == 0.0 else None)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert ended(r) and r.core.commands.end_reason == "past_forward_limit", (r.core.commands.end_reason, stages(r))


def test_a_c_insert_end_that_fits_records_its_judgement(c_open, monkeypatch):
    r = c_rig()
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", (r.core.commands.end_reason, stages(r))
    fit_ = r.core.state["c_mission"]["insert_end_fit"]
    assert "why" not in fit_ and fit_["fit"]["why"] is None
    # where the load lies on the forks, for the record only (docs/plans/2026-12-23-c-load-pose.md)
    face = r.loop.recognition.registration.candidate.face_odom
    x, y, yaw = compose(r.loop.odom_pose, fit_["load_rel"])
    assert (x, y, yaw) == pytest.approx(tuple(pallet_centre(face, r.loop.recognition.s.spec.deck_depth_m)), abs=2e-3)
    assert warned(r, "endpoint_off_tolerance") == []  # no miss: the tracker's own arrival
