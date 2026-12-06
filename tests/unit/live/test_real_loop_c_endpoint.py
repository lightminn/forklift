"""Refusal bundle 4 item 2 (docs/plans/2026-12-07-refusal-bundle-4.md): on the real truck a C mission's final leg end in
``approach`` or ``insert`` missed on heading -- not off the path, not a cusp -- is held at wheels 0, stands 1 s, warns
``endpoint_off_tolerance`` and arrives where it stands; the arrival hands that stand to C's own physical gates (the
transition check's measured fit, the insert end's settle and stand). A's approach end keeps its stop (no physical fork
judgement on A while the D5 runs by the bypass)."""

import numpy as np

from test_real_loop_b_mission import ended, run_until, stages
from test_real_loop_c_mission import c_open, c_rig, c_submitted  # noqa: F401 -- c_open is a fixture

assert c_open


def miss_in(r, phase, monkeypatch, yaw_off=0.04):
    """The measured heading turns ``yaw_off`` in the last 5 cm of ``phase``'s path (and stays so in that phase)."""
    tick = r.core.hooks._base._tick  # noqa: SLF001
    orig = tick.slam_rear
    box = {"on": False}

    def slam_rear(t):
        rear = np.asarray(orig(t), dtype=float).copy()
        tr = r.core.trackers.get(phase)
        if r.core.ms.phase == phase and tr is not None and tr.remaining_to_goal_m() < 0.05:
            box["on"] = True
        if box["on"] and r.core.ms.phase == phase:
            rear[2] += yaw_off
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
