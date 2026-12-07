"""docs/plans/2026-12-07-a-endpoint-warn.md (user decision 2026-12-07 (b)): on the real truck an A mission's final
approach end missed on heading -- not off the path, not a cusp -- holds at wheels 0, stands 1 s, warns
``endpoint_off_tolerance`` and inserts from where it stands; its insert end off target warns ``insert_end_off_target``
and lifts. No fit judgement (that waits on the taped pocket walls)."""

from test_real_loop_b_mission import ended, stages
from test_real_loop_c_endpoint import miss_in, warned
from test_real_loop_s10 import run_until, s10_rig


def test_an_a_approach_end_off_heading_warns_and_inserts(monkeypatch):
    r = s10_rig()
    miss_in(r, "approach", monkeypatch, yaw_off=0.03)
    run_until(r, lambda rec: r.core.ms.phase not in ("idle", "approach") or ended(r), limit=8000)
    assert r.core.ms.phase == "insert", (r.core.commands.end_reason, stages(r))
    rows = warned(r, "endpoint_off_tolerance")
    assert [row["phase"] for row in rows] == ["approach"]
    assert rows[0]["failure"] == "endpoint_heading" and abs(rows[0]["yaw_error_rad"]) > 0.02


def test_an_a_insert_end_off_heading_warns_and_lifts(monkeypatch):
    r = s10_rig()
    miss_in(r, "insert", monkeypatch, yaw_off=0.03)
    run_until(r, lambda rec: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", (r.core.commands.end_reason, stages(r))
    assert [row["phase"] for row in warned(r, "endpoint_off_tolerance")] == ["insert"]
    am = r.core.state["a_mission"]
    assert am["warnings"] == ["insert_end_off_target"] and abs(am["insert_end_off_target"]["yaw_rad"]) > 0.02
    assert len(warned(r, "insert_end_off_target")) == 1  # one screen row


def test_an_a_mission_without_a_miss_warns_nothing_and_its_result_carries_no_a_record():
    r = s10_rig()
    run_until(r, lambda rec: rec.branch == "s10")
    assert r.core.commands.end_reason == "s10_lifted"
    assert warned(r, "endpoint_off_tolerance") == [] and warned(r, "insert_end_off_target") == []
    assert "a_mission" not in r.loop.session.results[0]


def test_the_session_result_carries_the_a_record(monkeypatch):
    r = s10_rig()
    miss_in(r, "insert", monkeypatch, yaw_off=0.03)
    run_until(r, lambda rec: rec.branch == "s10", limit=8000)
    res = r.loop.session.results[0]
    assert res["reason"] == "s10_lifted" and res["a_mission"]["warnings"] == ["insert_end_off_target"]


def test_a_latched_a_end_is_warned_whatever_the_stall_budget(monkeypatch):
    r = s10_rig()
    miss_in(r, "approach", monkeypatch, yaw_off=0.03)
    run_until(r, lambda rec: r.core.ms.phase == "approach", limit=8000)
    r.core.state["stall_replans"].extend([{"injected": 1}, {"injected": 2}])  # the budget spent (Codex A r1 P3)
    run_until(r, lambda rec: r.core.ms.phase != "approach" or ended(r), limit=8000)
    assert r.core.ms.phase == "insert", (r.core.commands.end_reason, stages(r))
    assert [row["phase"] for row in warned(r, "endpoint_off_tolerance")] == ["approach"]


def test_one_stand_is_one_record_while_the_insert_waits(monkeypatch):
    r = s10_rig()
    miss_in(r, "approach", monkeypatch, yaw_off=0.03)
    hold = {"n": 0}
    orig = r.core.transition

    def transition(to, t, *a, **k):  # the insert held back for 20 ticks, as a run_time_short wait would
        if to == "insert" and hold["n"] < 20:
            hold["n"] += 1
            return None
        return orig(to, t, *a, **k)
    monkeypatch.setattr(r.core, "transition", transition)
    run_until(r, lambda rec: r.core.ms.phase not in ("idle", "approach") or ended(r), limit=8000)
    assert hold["n"] == 20 and len(r.core.state["endpoint_off_tolerance"]) == 1
