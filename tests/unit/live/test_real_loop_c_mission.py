"""10b-3b-1 (docs/plans/2026-12-06-recognition-bc-open.md "3b slices and rules"): the C mission on the rig with the
closed switch lifted -- A's known-pallet mission on the registered C pose: the whole plan asked on the C geometry
with the frozen ``c_region`` as the approach's obstacle, the bypass-form check on that region registered at the
first-frame stand without the layer exemption, the exemption opened at the transition and cleared at the end, and
the operating stop at the lift (``recovery_required / s10_lifted``, the switch A uses)."""

import math

import pytest

from forklift_core.live import real_recognition as rreco
from forklift_core.planning.geometry import Rectangle

from real_loop_rig import Plan
from test_real_loop_b_mission import ended, run_until, stages
from test_real_loop_c_observe import c_registered
from test_real_loop_console import ask as console_ask
from test_real_loop_recognition import PID, REAR, ask, rig, submit_


@pytest.fixture
def c_open(monkeypatch):
    monkeypatch.setattr(rreco, "C_MISSION_OPEN", True)


FACE_AHEAD_M = 1.75  # the rig's pallet face ahead of base_link (test_real_loop_recognition.rig)


def c_rig(**kw):
    """The recognition rig whose canned plan ends the approach 0.30 m before the face (tips) and inserts 0.15 m."""
    r = rig(**kw)
    g = r.core.geometry
    face_rear_x = float(r.loop.odom_pose[0]) + REAR + FACE_AHEAD_M
    approach_to = face_rear_x - g.axle_to_fork_tip_m - 0.30
    r.plan = Plan(approach_to=approach_to, insert_to=approach_to + 0.45)
    return r


def c_submit(r):
    """A C registration, its confirmation (stage C, scope insert, the frozen region) and the submit by its serial:
    (registration reply, submit reply)."""
    _, _, reply = c_registered(r)
    assert reply["t"] == "ack", reply
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reply["targets_revision"],
                register_serial=reply["register_serial"], still_serial=still)
    assert ok["t"] == "ack" and ok["stage"] == "C", ok
    return reply, submit_(r, reply["targets_revision"], register_serial=reply["register_serial"])


def c_submitted(r):
    reply, sub = c_submit(r)
    assert sub["t"] == "ack", sub
    return reply


def test_closed_switch_refuses_the_c_submit():
    r = c_rig()
    _, sub = c_submit(r)
    assert (sub["t"], sub["reason"]) == ("reject", "c_mission_not_open")


def test_a_c_submit_plans_the_whole_mission_on_the_c_geometry(c_open):
    """The worker's ``plan_transport`` on the C geometry (spec deck 0.30 x 0.42, C's 0.50 m straight, the gap rule)
    with the frozen region as the approach's obstacle; the adopted mission is kind C from a recognition pose."""
    r = c_rig()
    reply = c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach", limit=200)
    plans = [p for name, p in r.jobs.submitted if name == "plan_transport"]
    assert plans, r.jobs.submitted
    kw = plans[-1]["kwargs"]
    fz = r.loop.frozen
    assert fz.kind == "C" and fz.c["register_serial"] == reply["register_serial"]
    g = kw["geometry"]
    assert (g.pallet_depth_m, g.pallet_width_m) == (pytest.approx(0.30), pytest.approx(0.42))
    assert g.alignment_straight_m == pytest.approx(0.50)
    assert g.approach_gap_m == pytest.approx(fz.c["approach_gap_m"]) and g.approach_gap_m >= 0.10
    gap = fz.c["gap"]
    assert fz.c["approach_gap_m"] == pytest.approx(max(gap["physical_m"], gap["grid_m"]))
    region = r.loop.recognition.registration.extra["c_region"]["rect"]
    assert kw["pickup_obstacle"] == Rectangle(*region) and fz.c["region"] == region
    assert r.core.mission_kind == "C" and r.core.state["planning_target_source"] == "recognition_c"
    assert "c_odom_terms_nominal" in fz.c["warnings"]


def test_a_c_mission_registers_its_region_check_opens_the_exemption_at_the_insert_and_stops_at_the_lift(c_open):
    """The check is the bypass form on the frozen region itself, registered at the first-frame stand with no layer
    exemption (the approach straight runs on the full grid); the exemption is that region from the transition on and
    cleared at the end; the operating stop at the lift ends ``recovery_required / s10_lifted``."""
    r = c_rig()
    c_submitted(r)
    region = tuple(r.loop.recognition.registration.extra["c_region"]["rect"])
    layer = r.core.obstacle["layer"]
    run_until(r, lambda: r.core.pocket.get("check") is not None or ended(r), limit=4000)
    assert not ended(r), r.core.commands.end_reason
    check = r.core.pocket["check"]
    assert tuple(check.region_control()) == pytest.approx(region)
    assert r.core.state["pocket_check"]["first_frame"]["source"] == "c_region"
    assert r.core.ms.phase == "approach" and getattr(layer, "exempt", None) is None  # not before the transition
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r))
    assert getattr(layer, "exempt", None) == pytest.approx(region)
    run_until(r, lambda: r.core.operator_open() is not None or ended(r))
    op = r.core.operator_open()
    assert op is not None and op["kind"] == "lifted", r.core.commands.end_reason
    reply, _ = console_ask(r, "operator_answer", kind=op["kind"], serial=op["serial"], verdict="confirm")
    assert reply["t"] == "ack", reply
    run_until(r, lambda: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"], (r.core.commands.end_reason, stages(r))
    assert r.core.field_recovery is not None  # the pallet on the forks: the field recovery, as A
    assert stages(r)[-2:] == ["insert", "lift"]
    assert getattr(layer, "exempt", None) is None
    cm = r.core.state["c_mission"]
    assert cm["check_registered_s"] < cm["exempt_opened_s"]


def test_on_the_real_layer_the_c_plan_takes_its_stage_grids_from_one_result(c_open):
    """Plan "Grids": with the real layer the C jobs return the raw snapshot, and the plan is asked with the raw
    raster for the approach (the region as its obstacle), the region cleared for the insert and the planning grid
    (the outline's returns suppressed) from the extract on -- all from the installed result."""
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" or ended(r), limit=600)
    assert not ended(r), r.core.commands.end_reason
    assert r.loop.real_layer.c_raw is True
    kw = [p for name, p in r.jobs.submitted if name == "plan_transport"][-1]["kwargs"]
    stage = kw["stage_occupancy"]
    assert set(stage) == {"insert", "extract", "later"} and stage["extract"] is stage["later"]
    assert kw["occupancy"] is not stage["insert"]
    assert "docking_occupancy" not in kw
    rect = r.loop.real_layer.planning_pallet[0]
    pr = r.loop.frozen.c["pose_rect"]
    assert rect == pytest.approx((pr[0], pr[1], pr[4], pr[2] / 2, pr[3] / 2))


def test_the_insert_ends_at_the_path_end_and_lifts_from_that_stand(c_open):
    """Pipeline request (2026-12-06): C's insert end is A's -- the insert tracker's path end, ``_real_insert_end``'s
    settle and stand -- and the lift starts from that standing pose."""
    r = c_rig()
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r))
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    goal = r.core.trackers["insert"].path_arrays()[0][-1]
    end = r.core.cargo.insert_end
    assert end is not None and abs(end[0] - goal[0]) <= r.core.trackers["insert"].config.position_tolerance_m + 0.02
    assert "insert_end_off_target" not in r.core.state["c_mission"].get("warnings", [])


def _to_check(r):
    run_until(r, lambda: r.core.pocket.get("check") is not None or ended(r), limit=6000)
    assert not ended(r), r.core.commands.end_reason


def test_on_the_real_layer_the_c_mission_reaches_the_lift(c_open):
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    _to_check(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", (r.core.commands.end_reason, stages(r))


def test_new_occupancy_in_the_region_after_the_check_and_before_the_insert_stops_the_truck(c_open):
    """Plan "When the exemption opens" (P1-1): the check registered, no exemption yet -- a box put inside c_region
    on the approach's last stretch is seen on the full grid and the truck does not reach the insert."""
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    _to_check(r)
    assert r.core.ms.phase == "approach" and r.core.obstacle["layer"].exempt is None
    cx, cy, length, _, yaw = r.loop.frozen.c["region"]
    near_x = cx - length / 2 * math.cos(yaw) + 0.03  # just inside the region's near edge, on the approach axis
    r.extra_boxes = ((near_x, cy, 0.02, 0.05),)
    for _ in range(1500):
        r.tick()
        if r.core.ms.phase != "approach" or ended(r):
            break
    assert r.core.ms.phase == "approach" and r.core.obstacle["layer"].exempt is None, (
        r.core.ms.phase, r.core.commands.end_reason)
