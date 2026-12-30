"""10b-3b-1 (docs/plans/2026-12-06-recognition-bc-open.md "3b slices and rules"): the C mission on the rig with the
closed switch lifted -- A's known-pallet mission on the registered C pose: the whole plan asked on the C geometry
with the frozen ``c_region`` as the approach's obstacle, the bypass-form check on that region registered at the
first-frame stand without the layer exemption, the exemption opened at the transition and cleared at the end, and
the operating stop at the lift (``recovery_required / s10_lifted``, the switch A uses)."""

import dataclasses
import math
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live import c_region as cr
from forklift_core.localization.slam_pose import compose, invert
from forklift_core.mission.core import MissionCore
from forklift_core.live import real_recognition as rreco
from forklift_core.live.real_assembly import RealHooks, RealRequireFailed
from forklift_core.live.wheel_start import WheelStart
from forklift_core.planning.geometry import Pose2D as PlanningPose, Rectangle
from forklift_core.perception.obstacle_grid import snapshot_to_occupancy
from forklift_core.planning.pallet_mission import plan_transport

from real_loop_rig import VEH, Plan
from test_real_loop_b_mission import ended, run_until, stages, waits_before_the_proof
from test_real_loop_c_observe import c_registered
from test_real_loop_console import ask as console_ask
from test_real_loop_recognition import PID, REAR, ask, rig, submit_


@pytest.fixture
def c_open(monkeypatch):
    """C open whatever the module's switch (10b-3b-2 opened it; the tests do not depend on that line)."""
    monkeypatch.setattr(rreco, "C_MISSION_OPEN", True)


FACE_AHEAD_M = 1.75  # the rig's pallet face ahead of base_link (test_real_loop_recognition.rig)


def c_rig(insert_m=0.45, **kw):
    """The recognition rig whose canned plan ends the approach 0.30 m before the face (tips) and inserts ``insert_m``
    (0.15 m into the pallet by default)."""
    r = rig(**kw)
    g = r.core.geometry
    face_rear_x = float(r.loop.odom_pose[0]) + REAR + FACE_AHEAD_M
    approach_to = face_rear_x - g.axle_to_fork_tip_m - 0.30
    r.plan = Plan(approach_to=approach_to, insert_to=approach_to + insert_m)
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


def test_the_shut_switch_refuses_the_c_submit(monkeypatch):
    """10b-3b-2 opened C; ``C_MISSION_OPEN`` stays the operating switch that closes it again."""
    monkeypatch.setattr(rreco, "C_MISSION_OPEN", False)
    r = c_rig()
    _, sub = c_submit(r)
    assert (sub["t"], sub["reason"]) == ("reject", "c_mission_not_open")


def test_a_c_submit_plans_the_whole_mission_on_the_c_geometry(c_open):
    """The worker's ``plan_transport`` on the C geometry (spec deck 0.30 x 0.42, C's 0.50 m straight, the gap rule)
    with the registered outline as the approach's obstacle; the adopted mission is kind C from a recognition pose."""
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
    frozen = r.loop.recognition.registration.extra["c_region"]
    # what the truck must not touch is the outline under the pose's error; the region is what the insert clears
    lens = FACE_AHEAD_M - r.loop.recognition.s.camera_xy[0]
    keep = cr.approach_rect(frozen["pose_rect"], lens, frozen["recognition"][1])
    assert kw["pickup_obstacle"] == Rectangle(*fz.c["approach_rect"]) and fz.c["approach_rect"] == pytest.approx(keep)
    assert keep[2] > frozen["pose_rect"][2] and fz.c["region"] == frozen["rect"]
    assert r.core.mission_kind == "C" and r.core.state["planning_target_source"] == "recognition_c"
    assert "c_odom_terms_nominal" in fz.c["warnings"]


def test_a_c_mission_registers_its_region_check_opens_the_exemption_at_the_insert_and_stops_at_the_lift(c_open):
    """The check is the bypass form on the frozen region itself, registered at the first-frame stand with no layer
    exemption (the approach straight runs on the full grid); the exemption is that region from the transition on and
    cleared at the end; the operating stop at the lift ends ``recovery_required / s10_lifted``."""
    r = c_rig()
    assembly = r.core.geometry
    c_submitted(r)
    region = tuple(r.loop.recognition.registration.extra["c_region"]["rect"])
    layer = r.core.obstacle["layer"]
    run_until(r, lambda: r.core.pocket.get("check") is not None or ended(r), limit=4000)
    assert not ended(r), r.core.commands.end_reason
    check = r.core.pocket["check"]
    assert tuple(check.region_control()) == pytest.approx(region)
    assert r.core.state["pocket_check"]["first_frame"]["source"] == "c_region"
    assert r.core.ms.phase == "approach" and getattr(layer, "exempt", None) is None  # not before the transition
    g = r.core.geometry  # one geometry for the whole C mission (Codex 3b-1 impl P2-2)
    assert (g.pallet_depth_m, g.alignment_straight_m) == (pytest.approx(0.30), pytest.approx(0.50))
    assert g.approach_gap_m == pytest.approx(r.loop.frozen.c["approach_gap_m"])
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r))
    assert getattr(layer, "exempt", None) == pytest.approx(region)
    run_until(r, lambda: r.core.operator_open() is not None or ended(r))
    op = r.core.operator_open()
    assert op is not None and op["kind"] == "lifted", r.core.commands.end_reason
    cm = dict(r.core.state["c_mission"])  # the mission's own record (the end resets it, Codex 3b-1 impl P3)
    reply, _ = console_ask(r, "operator_answer", kind=op["kind"], serial=op["serial"], verdict="confirm")
    assert reply["t"] == "ack", reply
    run_until(r, lambda: r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"], (r.core.commands.end_reason, stages(r))
    assert "depth_estimated" in r.loop.session.results[0]["c_mission"]["warnings"]  # in its result (r2 P3)
    assert r.core.field_recovery is not None  # the pallet on the forks: the field recovery, as A
    assert stages(r)[-2:] == ["insert", "lift"]
    assert getattr(layer, "exempt", None) is None
    assert "c_mission" not in r.core.state  # never into the next mission
    assert r.core.geometry is assembly  # the assembly's geometry back for the next mission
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
    assert r.loop.real_layer.loaded == r.core.geometry.loaded_footprint  # C's deck, not the assembly's


def test_a_neighbour_inside_the_region_but_off_the_outline_is_cleared_for_the_insert_alone(c_open):
    """Codex 3b-1 impl P3-3: an object inside ``c_region`` and outside ``pose_rect`` is in the approach's raw grid,
    cleared in the insert's (the region exempted) and back in the extract's (only the outline is suppressed)."""
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" or ended(r), limit=600)
    c = r.loop.frozen.c
    cx, cy, length, width, yaw = c["region"]
    off = width / 2 - 0.03
    assert off - 0.01 > c["pose_rect"][3] / 2 + 0.05  # outside the outline by more than a cell
    nx, ny = cx - off * math.sin(yaw), cy + off * math.cos(yaw)
    r.extra_boxes = ((nx, ny, 0.02, 0.02),)
    for _ in range(80):
        r.tick()
    g = r.loop.c_planning_grids(c)

    def occupied(grid):
        i, j = grid.cell_of(nx, ny)
        return bool(grid.occupied[i, j])

    stage = g["stage_occupancy"]
    assert (occupied(g["occupancy"]), occupied(stage["insert"]), occupied(stage["extract"])) == (True, False, True)


@pytest.mark.parametrize("real_layer", [False, True])
def test_the_real_planner_plans_the_submitted_c_mission(c_open, real_layer):
    """Codex 3b-1 impl P2-1: the worker's own ``plan_transport`` on the very arguments the C submit asked with
    succeeds -- the gap puts the tips the planner's clearance and the stop arc in front of the region's front edge."""
    r = c_rig(rig_kw={"real_layer": True}) if real_layer else c_rig()
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" or ended(r), limit=600)
    p = [p for name, p in r.jobs.submitted if name == "plan_transport"][-1]
    res = plan_transport(*p["args"], **p["kwargs"])
    assert res.success, res.status
    gap = r.loop.frozen.c["gap"]
    assert gap["grid_m"] == pytest.approx(gap["front_m"] + gap["clearance_m"] + gap["stop_arc_m"])
    assert gap["clearance_m"] == pytest.approx(r.core.options.planner_config.clearance_m)
    c = r.loop.frozen.c
    assert gap["front_m"] == pytest.approx(cr.region_front_offset_m(c["approach_rect"], r.loop.frozen.pose, 0.30))


# the tips before the face where the lens reads C: the nearest the truck itself has read one surely (lens 0.60-0.70 m,
# 2026-12-22), B's own stands, and the farthest C reads from (1.1 m)
TIPS_M = (0.28, 0.37, 0.52, 0.57, 0.72)


def _asked_from(r, tips_m, off=(0.0, 0.0), boxes=()):
    """The submitted C plan's own arguments, the truck standing with its tips ``tips_m`` before the registered face,
    ``off`` (m to the left, rad) off its axis; ``boxes``: (m before the face, m to the left, half side) occupied too."""
    p = [p for name, p in r.jobs.submitted if name == "plan_transport"][-1]
    x, y, yaw = r.loop.frozen.pose
    c, s = math.cos(yaw), math.sin(yaw)

    def at(before, left):
        u = -0.30 / 2 - before
        return x + u * c - left * s, y + u * s + left * c

    rear = at(tips_m + r.core.geometry.axle_to_fork_tip_m, off[0])
    grid = p["kwargs"]["occupancy"]
    cells = np.array(grid.occupied)
    for before, left, half in boxes:
        bx, by = at(before, left)
        (i0, j0), (i1, j1) = grid.cell_of(bx - half, by - half), grid.cell_of(bx + half, by + half)
        cells[i0:i1 + 1, j0:j1 + 1] = True
    return plan_transport(*p["args"], **{**p["kwargs"], "start_rear": PlanningPose(*rear, yaw + off[1]),
                                         "occupancy": dataclasses.replace(grid, occupied=cells)})


OPERATING_MARGIN_M = 0.594  # the grid's spread the operating run's own error table gives (HIL 2026-12-23); the rig's is 0.22


@pytest.fixture
def at_real_layer(c_open, monkeypatch):
    own = cr.raster_margin_m
    monkeypatch.setattr(cr, "raster_margin_m", lambda *a, **kw: {**own(*a, **kw), "margin_m": OPERATING_MARGIN_M})
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" or ended(r), limit=600)
    assert not ended(r), r.core.commands.end_reason
    return r


@pytest.mark.parametrize("tips_m", TIPS_M)
def test_a_c_plan_starts_from_where_c_is_read(at_real_layer, tips_m):
    """The region the insert clears reaches past these stands, so as the approach's obstacle it refused every one
    of them (``approach:invalid_start``, HIL 2026-12-23)."""
    r = at_real_layer
    c = r.loop.frozen.c
    assert cr.region_front_offset_m(c["region"], r.loop.frozen.pose, 0.30) > 0.52  # as the operating run's
    res = _asked_from(r, tips_m)
    assert res.success, res.status
    x, y, yaw = r.loop.frozen.pose
    end = res.approach.poses[-1]
    tips = x - 0.15 - (float(end[0]) + r.core.geometry.axle_to_fork_tip_m)
    assert tips == pytest.approx(c["approach_gap_m"], abs=0.01) and tips > c["gap"]["stop_arc_m"]


def _corrected(r, nearer_m, aside_m=0.0):
    """The SLAM's correction moved since the registration, so that the registered face stands ``nearer_m`` nearer."""
    reg = r.loop.recognition.registration
    x, y, yaw = reg.pose
    c, s = math.cos(yaw), math.sin(yaw)
    shift = (-nearer_m * c - aside_m * s, -nearer_m * s + aside_m * c, 0.0)
    r.core._applied_now = lambda: tuple(a + b for a, b in zip(reg.correction, shift))
    return reg


@pytest.mark.parametrize("nearer_m, more", [(0.0, 0.0), (0.005, 0.0), (-0.20, 0.0), (0.28, 0.28)])
def test_a_correction_moved_since_the_registration_keeps_the_approach_off_the_face_of_now(c_open, nearer_m, more):
    """Codex PR 1109 round 1 P1: the plan ends before the registered face in the map; under a later correction the
    pallet itself stood nearer than that, and the approach alone drove the forks into it."""
    r = c_rig()
    c_submitted(r)
    reg = r.loop.recognition.registration
    before = r.loop._c_inputs_for(PID, reg.register_serial)
    _corrected(r, nearer_m)
    now = r.loop._c_inputs_for(PID, reg.register_serial)
    allowed = max(float(reg.extra["c_region"]["drift"][1]), cr.DRIFT_FLOOR_M)  # what the outline holds already
    grown = max(0.0, more - allowed)
    assert now["approach_gap_m"] == pytest.approx(before["approach_gap_m"] + grown, abs=1e-6)
    assert now["approach_rect"][2] == pytest.approx(before["approach_rect"][2] + grown, abs=1e-6)


def test_a_face_turned_by_the_later_correction_is_as_near_as_its_near_corner(c_open):
    """Codex PR 1109 round 2: the face's middle kept its place, its corner came 40 mm nearer."""
    from forklift_core.live.recognition_worker import compose, inverse

    r = c_rig()
    c_submitted(r)
    reg = r.loop.recognition.registration
    before = r.loop._c_inputs_for(PID, reg.register_serial)
    face = compose(reg.correction, reg.candidate.face_odom)
    turn = math.radians(9.0)
    turned = compose((face[0], face[1], face[2] + turn), inverse(reg.candidate.face_odom))
    r.core._applied_now = lambda: turned
    now = r.loop._c_inputs_for(PID, reg.register_serial)
    corner = before["pose_rect"][3] / 2 * math.sin(turn) - cr.DRIFT_FLOOR_M
    assert now["approach_gap_m"] - before["approach_gap_m"] == pytest.approx(corner, abs=0.005) and corner > 0.02


@pytest.mark.parametrize("nearer_m, why", [(0.03, None), (0.28, "rec_write:c_face_nearer")])
def test_a_face_nearer_than_the_plan_left_room_for_stops_the_first_drive(c_open, nearer_m, why):
    r = c_rig()
    c_submitted(r)
    run_until(r, lambda: r.loop.frozen is not None and r.loop.frozen.c is not None, limit=600)
    _corrected(r, nearer_m)
    assert r.loop._c_face_nearer(r.loop.frozen) == why


@pytest.mark.parametrize("nearer_m, why", [(0.03, None), (0.12, "rec_write:c_face_nearer")])
def test_after_a_wait_before_its_proof_the_first_drive_is_asked_that_again(c_open, monkeypatch, nearer_m, why):
    """Codex 2026-12-26: the correction may have come during the wait."""
    r = c_rig()
    held, events = waits_before_the_proof(r, monkeypatch, ticks=4), []
    c_submitted(r)
    run_until(r, lambda: bool(held) and next(iter(held.values()))[1]["superseded"], limit=600)
    r.loop.events = events.append
    _corrected(r, nearer_m)
    run_until(r, lambda: r.permit.state == "LATCHED" or r.loop._first_drive is not None  # noqa: SLF001
              and r.loop._first_drive["proven"], limit=600)  # noqa: SLF001
    asked = {str(e.get("verdict")) for e in events if e.get("t") == "gate"}
    assert (why is not None) == (r.permit.state == "LATCHED") and (why is None or any(why in v for v in asked)), asked


@pytest.mark.parametrize("box, why", [
    ((0.35, 0.0, 0.03), "before the face, inside the region"),
    ((0.30, 0.25, 0.03), "beside the way in, inside the region"),
    ((-0.10, 0.30, 0.03), "beside the pallet"),
])
def test_a_thing_near_the_pallet_is_kept_clear_of_on_the_approach(at_real_layer, box, why):
    """The approach's grid is the raw one: nothing in it is taken for the pallet's, inside the region or not."""
    r = at_real_layer
    kw = [p for name, p in r.jobs.submitted if name == "plan_transport"][-1]["kwargs"]
    assert np.array_equal(np.asarray(kw["occupancy"].occupied), np.asarray(
        snapshot_to_occupancy(r.loop.real_layer.installed_c_raw()[2]).occupied))
    before, left, half = box
    res = _asked_from(r, 0.57, boxes=(box,))
    if box[:2] == (0.35, 0.0):
        assert not res.success  # the tips' own place at the approach's end is past it
    if not res.success:
        assert res.status.startswith("approach"), (res.status, why)
        return
    hull = r.core.geometry.unloaded_footprint
    x, y, yaw = r.loop.frozen.pose
    bx, by = x - 0.15 - before, y + left
    for px, py, pyaw in res.approach.poses:  # a way round it: the hull stays off it all along
        u = (bx - px) * math.cos(pyaw) + (by - py) * math.sin(pyaw)
        v = -(bx - px) * math.sin(pyaw) + (by - py) * math.cos(pyaw)
        assert not (-hull.rear_m - half < u < hull.front_m + half and abs(v) < hull.half_width_m + half), (why, px, py)


def _c_core(r):
    """A C submit's core and its frozen C inputs, the mission request recorded instead of asked."""
    c_submitted(r)
    asked = []
    r.core.c_mission_request = lambda t, rear, inputs, pickup, rev, c: asked.append(c)
    inputs = {"c": dict(r.loop.frozen.c), "known_pickup": [0.0, 0.0, 0.0]}
    return asked, inputs


def _prep(inputs):
    return SimpleNamespace(ctx={"kind": "C", "inputs": inputs, "targets_revision": 1}, rear=(0.0, 0.0, 0.0))


def _failed(status):
    return {"result": SimpleNamespace(success=False, status=status)}


def test_a_colliding_c_straight_is_moved_back_three_times_then_asked_with_the_measured_terms(c_open):
    """Plan "Grids" (Codex 3b-1 impl P2-1/P2-3): ``approach:straight_collision`` moves the gap back C_GAP_STEP_M at
    most C_GAP_PUSHES times; another approach failure is asked once with the measured terms' gap; then it ends."""
    r = c_rig()
    asked, inputs = _c_core(r)
    gap0 = inputs["c"]["approach_gap_m"]
    for k in range(r.core.C_GAP_PUSHES):
        assert r.core._c_replan(_prep(inputs), _failed("approach:straight_collision"), 1.0)
        inputs = {**inputs, "c": asked[-1]}
        assert asked[-1]["approach_gap_m"] == pytest.approx(gap0 + (k + 1) * r.core.C_GAP_STEP_M)
    assert [x["rule"] for x in asked[-1]["retries"]] == ["gap_pushed_back"] * 3
    # the raster dominates here: the measured terms give no smaller gap, so nothing undoes the pushes (r2 P3)
    assert not r.core._c_replan(_prep(inputs), _failed("approach:straight_collision"), 1.0)  # rules used up
    assert not r.core._c_replan(_prep(inputs), _failed("transport:no_path"), 1.0)  # not an approach failure


def test_a_nominal_e_along_that_decides_the_gap_is_dropped_once_and_the_raster_floor_stays(c_open, monkeypatch):
    """Plan 3b-1 item 1 (Codex 3b-1 impl r2 P3): with the nominal ``e_along`` deciding the submitted gap, an approach
    failure is asked once with the measured terms -- never below the raster's grid gap -- and a push already made is
    kept on top of it."""
    from forklift_core.live import c_region as cr

    monkeypatch.setattr(cr, "E_ALONG_NOMINAL_M", 0.40)
    r = c_rig()
    asked, inputs = _c_core(r)
    c = inputs["c"]
    gap = c["gap"]
    assert c["approach_gap_m"] == pytest.approx(gap["physical_m"]) and gap["physical_m"] > gap["grid_m"]
    assert c["approach_gap_measured_m"] == pytest.approx(max(gap["measured_m"], gap["grid_m"]))
    assert r.core._c_replan(_prep(inputs), _failed("approach:straight_collision"), 1.0)  # one push first
    inputs = {**inputs, "c": asked[-1]}
    assert r.core._c_replan(_prep(inputs), _failed("approach:no_path"), 1.0)
    got = asked[-1]
    assert got["approach_gap_m"] == pytest.approx(c["approach_gap_measured_m"] + r.core.C_GAP_STEP_M)
    assert got["approach_gap_m"] >= gap["grid_m"] and got["retries"][-1]["rule"] == "gap_measured_terms"
    inputs = {**inputs, "c": got}
    assert not r.core._c_replan(_prep(inputs), _failed("approach:no_path"), 1.0)  # once


def _plan(approach_m, insert_m, end_pose, directions=(1.0,)):
    approach = SimpleNamespace(length_m=approach_m, poses=np.array([end_pose]), directions=np.array(directions))
    return SimpleNamespace(success=True, status="success", approach=approach,
                           insert=SimpleNamespace(length_m=insert_m))


def test_a_plan_past_the_hold_limit_is_asked_once_with_the_shorter_straight(c_open):
    """Design 11판 5.3: approach + insert over the hold's travel limit asks once with C's straight at
    C_STRAIGHT_FLOOR_M; still over it, the adoption warns ``hold_budget`` instead of refusing."""
    r = c_rig()
    asked, inputs = _c_core(r)
    limit = inputs["c"]["hold_limit_m"]
    long_ = _plan(limit, 0.5, (-10.0, 0.0, 0.0))
    assert r.core._c_replan(_prep(inputs), {"result": long_}, 1.0)
    assert asked[-1]["alignment_straight_m"] == pytest.approx(r.core.C_STRAIGHT_FLOOR_M)
    inputs = {**inputs, "c": asked[-1]}
    assert not r.core._c_replan(_prep(inputs), {"result": long_}, 1.0)  # once
    c = {**inputs["c"], "judge": None}
    assert r.core._c_adoption_refusal(long_, {"c": c}) is None
    assert "hold_budget" in c["adoption"]["warnings"]
    assert not r.core._c_replan(_prep(dict(inputs)), {"result": _plan(0.2, 0.2, (-10.0, 0.0, 0.0))}, 1.0)


def test_a_shorter_straight_that_cannot_be_planned_asks_c_s_straight_again_on_the_grids_of_now(c_open):
    """Codex 3b-1 impl r2 P2-1 / r3 P2: the 0.30 m straight failing (here at the extract) asks the 0.50 m straight
    once more -- planned on the grids of now, never the earlier answer -- and its hold over the budget is warned at
    adoption; a second failure ends the preparation as any plan's."""
    r = c_rig()
    asked, inputs = _c_core(r)
    long_ = _plan(inputs["c"]["hold_limit_m"], 0.5, (-10.0, 0.0, 0.0))
    assert r.core._c_replan(_prep(inputs), {"result": long_}, 1.0)
    inputs = {**inputs, "c": asked[-1]}
    assert r.core._c_replan(_prep(inputs), _failed("extract:straight_collision"), 1.0)  # asked again
    c = asked[-1]
    assert c["alignment_straight_m"] == pytest.approx(r.core.C_ALIGNMENT_STRAIGHT_M)
    assert [x["rule"] for x in c["retries"]] == ["straight_floored", "straight_floor_failed"]
    inputs = {**inputs, "c": c}
    assert not r.core._c_replan(_prep(inputs), {"result": long_}, 1.0)  # planned: no third ask
    c = {**c, "judge": None}
    assert r.core._c_adoption_refusal(long_, {"c": c}) is None and "hold_budget" in c["adoption"]["warnings"]
    assert not r.core._c_replan(_prep(inputs), _failed("extract:straight_collision"), 1.0)  # failed again: ends


def test_the_adoption_refuses_only_physical_and_measured_faults_and_warns_the_rest(c_open):
    """R1-R5: a blade over the outline at the approach end refuses ``c_fork_clearance``; the judge's refusal stands;
    a reverse in the approach is the ``case_reverse_unapproved`` warning."""
    r = c_rig()
    _, inputs = _c_core(r)
    c = {**inputs["c"], "judge": None}
    pr = c["pose_rect"]
    tip = r.core.geometry.axle_to_fork_tip_m
    on_it = (pr[0] - tip * math.cos(pr[4]), pr[1] - tip * math.sin(pr[4]), pr[4])  # the tips at the outline centre
    assert r.core._c_adoption_refusal(_plan(1.0, 0.3, on_it), {"c": c}) == "c_fork_clearance"
    clear = (-10.0, 0.0, 0.0)
    assert r.core._c_adoption_refusal(_plan(1.0, 0.3, clear, (1.0, -1.0)), {"c": c}) is None
    assert "case_reverse_unapproved" in c["adoption"]["warnings"]
    c["judge"] = lambda plan, c_: ("past_forward_limit", ["depth_estimated"], {"target_m": 0.18})
    assert r.core._c_adoption_refusal(_plan(1.0, 0.3, clear), {"c": c}) == "past_forward_limit"
    assert c["adoption"]["target_m"] == 0.18 and "depth_estimated" in c["adoption"]["warnings"]


def test_the_judge_takes_the_spec_depth_as_an_estimate_and_refuses_only_past_a_measured_usable_depth(c_open):
    """Lead 2026-12-06: the spec's deck gives the depth rule's target with ``depth_estimated``; no depth at all is
    ``depth_unknown``; the nominal budget at the final gap is a warning; a measured trial's usable depth shorter than
    the reach refuses ``past_forward_limit``."""
    r = c_rig()
    c_submitted(r)
    rec_ = r.loop.recognition
    fz = rec_.registration.extra["c_region"]
    c = dict(r.loop.frozen.c)
    judge = r.loop._c_judge(fz, 0.0)
    why, warnings, record = judge(None, c)
    assert why is None and "depth_estimated" in warnings
    g = r.core._geometry_outside_c or r.core.geometry
    assert record["target_m"] == pytest.approx(min(0.30 * 0.6, g.carriage_limit_m - g.insertion_reserve_m))
    assert record["budget"]["approach_gap_m"] == pytest.approx(c["approach_gap_m"])  # the final gap's budget
    reach = record["reach_m"]
    assert reach >= record["target_m"]
    # the physical reach is the adoption's own: the approach gap does not move it (Codex 3b-1 impl r2 P2-2)
    assert judge(None, {**c, "approach_gap_m": c["approach_gap_m"] + 0.01})[2]["reach_m"] == pytest.approx(reach)
    rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, basis="trial", usable_depth_m=reach - 0.01)
    assert r.loop._c_judge(fz, 0.0)(None, c)[0] == "past_forward_limit"
    rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, usable_depth_m=reach + 0.01)
    assert r.loop._c_judge(fz, 0.0)(None, c)[0] is None
    # without blades the reach is still the target and the along errors: a target past the depth refuses
    rec_.s.fork_blades = None
    rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, usable_depth_m=record["target_m"] - 0.01)
    assert r.loop._c_judge(fz, 0.0)(None, c)[0] == "past_forward_limit"
    rec_.s.spec = SimpleNamespace(deck_depth_m=None, deck_width_m=0.42)
    assert r.loop._c_judge(fz, 0.0)(None, c)[0] == "depth_unknown"


def test_the_c_check_binds_the_confirmed_c_region_whatever_the_depth_source():
    """R9 (Codex 3b-1 impl P2-5): the C hook's own confirmed region wins over A's; a different rectangle refuses
    ``c_region_mismatch`` and none ``d5_confirmation_missing``."""
    region = (2.0, 0.5, 0.4, 0.6, 0.1)
    hooks = SimpleNamespace(_c_confirmed_region=lambda: region, _confirmed_region=lambda: (0, 0, 0, 0, 0))
    check = RealHooks.build_c_pocket_check(hooks, region)
    assert tuple(check.region_control()) == pytest.approx(region)
    hooks._c_confirmed_region = lambda: (2.0, 0.5, 0.4, 0.6, 0.2)
    with pytest.raises(RealRequireFailed, match="c_region_mismatch"):
        RealHooks.build_c_pocket_check(hooks, region)
    hooks._c_confirmed_region = lambda: None
    with pytest.raises(RealRequireFailed, match="d5_confirmation_missing"):
        RealHooks.build_c_pocket_check(hooks, region)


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
    run_until(r, lambda: r.core.ms.phase != "approach" or ended(r), limit=3000)
    assert r.core.ms.phase == "approach" and r.core.obstacle["layer"].exempt is None, (
        r.core.ms.phase, r.core.commands.end_reason)
    assert "pocket_stop in approach: occupied" in r.core.commands.end_reason  # stopped by the box, held 5 s



# --- 10b-3b-2: the check before the insert transition ----------------------------------------------------------------
def _spy_transition(r):
    """The loop's transition check wrapped: each call's verdict with the core's stand flag at that moment."""
    calls, orig = [], r.loop.c_transition_check

    def spy(t):
        stand = bool(r.core.slam.get("stop_now"))
        got = orig(t)
        calls.append((stand, got))
        return got

    r.loop.c_transition_check = spy
    return calls


def _ended_before_insert(r, reason):
    run_until(r, lambda: ended(r) or r.core.ms.phase != "approach", limit=6000)
    run_until(r, lambda: r.loop.session.results, limit=400)
    assert [(e["outcome"], e["reason"]) for e in r.loop.session.results] == [("cancelled", reason)], stages(r)
    assert "insert" not in stages(r) and r.core.field_recovery is None  # cargo free: no field recovery


def test_the_transition_is_judged_only_from_a_proven_stand_and_passes_a_true_c(c_open):
    """R2: the tracker's arrival does not prove the stand; the loop's check runs only once the stand is proved,
    and on the real layer it judges the region on the installed result and the measured fit."""
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    calls = _spy_transition(r)
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r), limit=8000)
    assert r.core.ms.phase == "insert", r.core.commands.end_reason
    assert calls and all(stand for stand, _ in calls)
    tr = r.core.state["c_mission"]["transition"]
    assert tr["region"]["why"] is None and tr["region"]["footprint"] and tr["fit"]["why"] is None
    assert tr["time_s"] <= r.core.state["c_mission"]["exempt_opened_s"]


def test_a_region_the_footprint_leaves_ends_cancelled_before_the_transition(c_open):
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    fz_rec = r.loop.recognition.registration.extra["c_region"]
    fz_rec["rect"] = list(fz_rec["pose_rect"])  # the outline alone: no room for the raster margin
    _ended_before_insert(r, "c_region_exceeded")
    assert r.loop.session.results[0]["c_mission"]["transition"]["region"]["detail"] == "outside"


def test_a_measured_misfit_at_the_stand_ends_cancelled_before_the_transition(c_open):
    r = c_rig()
    c_submitted(r)
    rec_ = r.loop.recognition
    rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, m_eff_m=-0.001)  # the blades 1 mm in the walls (4 mm short of them was the reads' error: warned)
    _ended_before_insert(r, "insert_start_misaligned")


def test_a_hold_past_its_limit_at_the_stand_ends_cancelled_and_asks_for_a_relocalization(c_open):
    """Plan "Hold expiry": judged before the transition, cargo free; the end's release asks for a relocalization."""
    r = c_rig()
    c_submitted(r)
    orig = r.loop.c_transition_check

    def expired_at_the_stand(t):  # the send path's own hold stop is R7's (3b-3); this is the stand's check
        r.loop.hold_limit_now = lambda: -1.0
        return orig(t)

    r.loop.c_transition_check = expired_at_the_stand
    _ended_before_insert(r, "hold_expired_before_insert")
    assert r.core.relocalize_generation() is not None



# --- 10b-3b-2: every insert write -------------------------------------------------------------------------------------
def _to_insert(r):
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r), limit=8000)
    assert r.core.ms.phase == "insert", r.core.commands.end_reason


def _ended_in_insert(r, reason):
    """An insert-phase end: recovery_required with the field recovery (cargo not free), the reason the write's."""
    run_until(r, lambda: r.loop.session.results, limit=4000)
    res = r.loop.session.results
    assert len(res) == 1 and res[0]["outcome"] == "recovery_required" and reason in res[0]["reason"], res
    assert r.core.field_recovery is not None and "lift" not in stages(r)


def test_every_moving_insert_piece_is_judged_and_the_mission_still_lifts(c_open):
    """Plan 3b-2 items 2, 3 and 8: the insert pieces are each judged (not only the first one), the envelope's
    curvature from the measured steering and the piece's command; R4's height is a warning."""
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    writes = r.core.state["c_mission"]["insert_writes"]
    assert writes["judged"] > 1 and writes["first_region"]["why"] is None
    assert writes["last"]["envelope"]["kappa_basis"] == "steer_bound"
    assert "pocket_height_estimated" in r.core.state["c_mission"]["warnings"]


def test_a_region_check_dearer_than_the_write_allows_does_not_hold_the_first_insert_piece(c_open, monkeypatch):
    """2026-12-28, the loaded HIL: ``c_region`` took 6.5 ms inside the write's 5 ms on every tick, and the insert timed out
    before its first piece."""
    r = c_rig(rig_kw={"real_layer": True})
    orig = cr.transition_check

    def slow(*a, **kw):
        r.now += 7_000_000
        return orig(*a, **kw)

    monkeypatch.setattr(cr, "transition_check", slow)
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    assert "write_late" not in {rec.reason for rec in r.loop.records}


def test_the_start_inside_the_insert_keeps_the_supervised_speed_and_the_mission_lifts(c_open):
    """Codex 2026-12-22 P1: one insert piece raised to the start's 0.09 m/s left the next one refused
    (``insert_yaw_bound``) with the forks in the pallet."""
    r = c_rig(rig_kw={"real_layer": True})
    r.loop.wheel_start = WheelStart(wheel_radius_m=VEH.wheel_radius_m, counts_per_rev=VEH.counts_per_wheel_rev)
    rows, events = [], r.loop.events
    r.loop.events = lambda e: (rows.append((r.core.ms.phase, e)), None if events is None else events(e))[1]
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    drives = [(p, e) for p, e in rows if e["t"] == "frame_queued" and e["purpose"] == "drive"]
    assert max(abs(e["speed_mps"]) for p, e in drives if p == "insert") <= 0.06 + 1e-9
    assert 0.06 < max(abs(e["speed_mps"]) for p, e in drives if p != "insert" and e.get("wheel_start")) <= 0.09 + 1e-9


def test_a_fit_lost_inside_the_insert_refuses_the_next_piece_and_ends_with_the_field_recovery(c_open):
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    rec_ = r.loop.recognition
    rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, m_eff_m=-0.001)  # 1 mm in the walls, after the transition
    _ended_in_insert(r, "insert_fit_bound")


def _over(r, when):
    """The stop from the speed of the moment does not fit while ``when(tips before the face m, the piece's speed)``."""
    loop, env = r.loop, r.loop._c_envelope  # noqa: SLF001

    def tips():
        from forklift_core.live import c_region as cr
        return cr.relative_pose(loop.odom_pose, loop.recognition.registration.candidate.face_odom)[0] \
            + r.core.geometry.axle_to_fork_tip_m

    def wide(booked, speed_mps=None):
        got = env(booked, speed_mps)
        return {**got, "yaw_rad": 0.5, "lateral_m": 0.05} if when(tips(), abs(float(
            booked.speed_mps if speed_mps is None else speed_mps)), speed_mps is None) else got

    loop._c_envelope = wide  # noqa: SLF001
    sent, events = [], loop.events
    loop.events = lambda e: (sent.append((r.core.ms.phase, tips(), e)), None if events is None else events(e))[1]
    return sent


def _drives(sent):
    return [(at, e["speed_mps"]) for p, at, e in sent if p == "insert" and e["t"] == "frame_queued" and e["purpose"] == "drive"]


def _over_speed(r):
    return r.core.state["c_mission"]["insert_writes"]["over_speed"]


def test_a_fit_lost_to_the_speed_of_a_moment_before_the_pallet_changes_nothing(c_open):
    """The slowed mock day of 2026-12-25: the push that starts the wheels showed 0.099 m/s for one reading with the tips
    24 cm before the pallet, and the insert ended (``insert_yaw_bound``) with 17 mm of room at a stand."""
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    sent = _over(r, lambda tips, v, had: tips < -0.2)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    got = _over_speed(r)
    assert got["outside"] > 0 and got["slowed"] == got["held"] == 0
    assert max(v for at, v in _drives(sent) if at < -0.2) > r.loop.INSERT_SLOW_MPS


def test_a_fit_lost_to_the_speed_inside_the_pallet_slows_the_truck_and_it_goes_on(c_open):
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    slow = r.loop.INSERT_SLOW_MPS
    sent = _over(r, lambda tips, v, had: 0.05 < tips < 0.10 and v > slow + 1e-9)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    inside = [v for at, v in _drives(sent) if 0.05 < at < 0.10]
    assert inside and max(inside) <= slow + 1e-9 and min(inside) > 0.0
    assert max(v for at, v in _drives(sent) if at > 0.10) > slow
    assert not [e for _, _, e in sent if e["t"] == "gate" and not e["verdict"].startswith("pass")
                and "insert_" in e["verdict"]]


def test_a_truck_the_slower_speed_does_not_slow_is_held_and_goes_on(c_open):
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    over = [80]  # ticks

    def when(tips, v, had):
        if tips < 0.05 or over[0] <= 0 or not had:
            return False
        over[0] -= 1
        return True

    sent = _over(r, when)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    got = _over_speed(r)
    assert got["slowed"] >= 1 and got["held"] >= 1
    assert [e for _, _, e in sent if e["t"] == "gate" and e["verdict"] == "wait:insert_speed:wait"]


def test_a_truck_whose_stop_does_not_fit_at_the_slower_speed_either_is_held_at_once(c_open):
    """Codex 2026-12-25: 1 mm of room and half a second at 0.03 m/s take the tips 2.6 mm aside."""
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    over = [40]

    def when(tips, v, had):
        if tips < 0.05 or over[0] <= 0:
            return False
        over[0] -= had
        return True

    _over(r, when)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    got = _over_speed(r)
    assert got["slowed"] == 0 and got["held"] >= 1


def test_slowing_down_is_judged_with_the_way_it_takes(c_open):
    loop = c_rig().loop
    m, slow = loop._b_stop_model(mechanical=True), loop.INSERT_SLOW_MPS  # noqa: SLF001

    def travel(v):
        return loop._stop_envelope(v, 0.1, m)["travel_m"]  # noqa: SLF001

    for v in (0.05, 0.09):
        got = loop._slowed_mps(v)  # noqa: SLF001
        assert slow < got < v
        assert travel(got) == pytest.approx(m["latency_s"] * slow + v ** 2 / (2 * m["decel_mps2"]))
    assert loop._slowed_mps(slow) == pytest.approx(slow)  # noqa: SLF001


def test_where_the_push_was_held_three_times_the_next_one_is_half(c_open):
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    loop, slow = r.loop, r.loop.INSERT_SLOW_MPS
    run_until(r, lambda: "last" in (r.core.state.get("c_mission", {}).get("insert_writes") or {}))
    reg = loop.recognition.registration
    tips = loop._c_fit_at_stop(SimpleNamespace(speed_mps=0.06, seq=None, steering=(0.0,)), reg)["tips_m"]  # noqa: SLF001
    loop._c_slow = {"mission_id": r.core.commands.mission_id, "since": 0, "last": 0, "held": 0, "held_from": 0,  # noqa: SLF001
                    "at": tips}
    over = r.core.state["c_mission"]["insert_writes"].setdefault("over_speed", {"here": 2})
    assert loop._c_insert_speed(0.06, (0.0,)) == 0.06  # noqa: SLF001
    over["here"] = loop.INSERT_HOLDS_PUSH
    assert loop._c_insert_speed(0.06, (0.0,)) == slow  # noqa: SLF001
    loop._c_slow["at"] = tips - 0.011  # noqa: SLF001 -- past the place
    assert loop._c_insert_speed(0.06, (0.0,)) == 0.06  # noqa: SLF001


def test_an_insert_held_again_and_again_in_one_place_says_why_and_ends(c_open):
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    _over(r, lambda tips, v, had: tips >= 0.05 and v > 0.0 and had)
    mission = r.core.state["c_mission"]
    _ended_in_insert(r, "insert_speed_bound")
    got = mission["insert_writes"]["over_speed"]
    assert got["held"] == r.loop.INSERT_HOLDS_END + 1 and got["here"] == got["held"]


def test_a_reach_past_a_measured_usable_depth_refuses_a_later_piece(c_open):
    """R3: the first pieces pass; once the tips plus the stop reach past the measured usable depth, the piece is not
    sent and the insert ends with the field recovery."""
    r = c_rig()
    c_submitted(r)
    rec_ = r.loop.recognition
    rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, basis="trial", usable_depth_m=0.03)
    _to_insert(r)
    _ended_in_insert(r, "past_forward_limit")
    assert r.loop.session.results[0]["c_mission"]["insert_writes"]["judged"] > 1  # not the first piece


def test_the_first_insert_piece_judges_the_region_again_on_the_exemption_snapshot(c_open):
    """Plan "The check": right before the first insert byte the region is judged again; a footprint now outside it
    ends ``recovery_required / c_region_exceeded`` (no zero-byte shortcut back to free cargo)."""
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    _to_insert(r)
    fz_rec = r.loop.recognition.registration.extra["c_region"]
    fz_rec["rect"] = list(fz_rec["pose_rect"])
    _ended_in_insert(r, "c_region_exceeded")



# --- 10b-3b-2: the cap, the start depth and the support before the lift ----------------------------------------------
def test_a_c_mission_is_at_the_low_cap_at_the_pallet_with_the_session_toggle_off(c_open):
    """Plan "The check": C is always the bypass form, so its sends at the pallet are capped at 0.06 m/s
    (``_b_speed_cap``) with no session bypass set: the approach's last 0.5 m, the insert, the extract and the withdraw.
    The carry and the way home are not (lead 2026-12-24)."""
    r = c_rig()
    assert r.loop.max_speed_mps > r.loop._b_speed_cap() and not r.loop._tick_bypass
    c_submitted(r)
    speeds = []
    orig = r.loop._c_insert_write_refusal

    def spy(booked):
        speeds.append(abs(float(booked.speed_mps)))
        return orig(booked)

    r.loop._c_insert_write_refusal = spy
    run_until(r, lambda: r.core.ms.phase == "approach" or ended(r), limit=600)
    assert r.loop._speed_cap() == pytest.approx(r.loop._b_speed_cap())
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert speeds and max(speeds) <= r.loop._b_speed_cap() + 1e-9
    low, full, was = r.loop._b_speed_cap(), r.loop.max_speed_mps, r.core.ms.phase
    try:
        for phase, cap in (("insert", low), ("extract", low), ("withdraw", low), ("transport", full),
                           ("return_home", full)):
            r.core.ms.phase = phase
            assert r.loop._speed_cap() == pytest.approx(cap), phase
        r.core.ms.phase, tracker = "approach", r.core.trackers.get("approach")
        for left, cap in ((3.0, full), (0.5, low), (0.1, low), (0.6, math.sqrt(low ** 2 + 2 * 0.1 * 0.1))):
            r.core.trackers["approach"] = SimpleNamespace(leg_remaining_m=lambda left=left: left)
            assert r.loop._speed_cap() == pytest.approx(min(cap, full)), left
        r.core.trackers["approach"] = SimpleNamespace(leg_remaining_m=lambda: 3.0)
        for name in ("slam", "f1"):  # the position itself is in doubt: every leg
            r.loop._tick_bypass = {name}
            assert r.loop._speed_cap() == pytest.approx(low), name
        r.loop._tick_bypass = set()
        r.core.trackers["approach"] = tracker
    finally:
        r.core.ms.phase = was


def test_the_insert_depth_starts_at_the_tips_measured_distance_to_the_face(c_open):
    """R6: a C insert's depth starts at the tips' along distance to the face at the transition pose, not -0.10 m."""
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    run_until(r, lambda: r.core.cargo.trace, limit=50)
    tip = r.core.state["c_mission"]["transition"]["tip_depth_m"]
    assert tip == pytest.approx(-0.30, abs=0.02)  # the rig's approach ends 0.30 m before the face
    assert r.core.cargo.trace[0][1] == pytest.approx(tip) and r.core.cargo.insert_start_depth is None


def test_a_short_support_before_the_lift_warns_and_the_lift_goes_on(c_open):
    """Plan 3b-2 item 4, lead 2026-12-06: below the deck depth / 2 at the settled stand is
    ``short_of_lift_minimum``, a warning; the mission lifts as A's does."""
    r = c_rig(insert_m=0.36)  # 0.06 m into the pallet, the floor 0.15 m
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    cm = r.core.state["c_mission"]
    assert cm["support"]["depth_m"] < cm["support"]["floor_m"] and "short_of_lift_minimum" in cm["warnings"]
    # the console shows them (10b-3b-2: never blocking)
    assert "short_of_lift_minimum" in r.loop.real_status(r.now)["c_mission_warnings"]



# --- 10b-3b-2: the operating run's start guards ----------------------------------------------------------------------
def test_on_the_operating_run_a_c_submit_is_judged_at_the_handoff_stand_not_the_tape_start(c_open):
    """Plan "Start guards": C's submit is judged at the B end's handoff against D5_STILL (the tape start and the
    placement are A's). Hardware-day review 18 (lead 2026-12-08): 3 cm off that stand is accepted with one
    ``start_off_mission`` warning (case C, where submit) instead of ``c:not_at_start``."""
    r = c_rig(operating=True)
    ref = r.loop._c_start_rear
    r.loop._c_start_rear = lambda: None if ref() is None else (ref()[0] + 0.03, ref()[1], ref()[2])
    _, sub = c_submit(r)
    assert sub["t"] == "ack", sub
    w = [x for x in r.loop.warnings if x["kind"] == "start_off_mission"]
    assert len(w) == 1 and w[0]["case"] == "C" and w[0]["where"] == "submit", w
    assert w[0]["start_m"] == pytest.approx(0.03, abs=1e-6) and w[0]["tol_m"] == 0.01
    # the preparation, the ARM write and the first moving DRIVE go on with the residual (each was not_at_start)
    answered_until(r, lambda: r.core.ms.phase in ("insert", "lift") or ended(r), limit=8000)
    assert r.core.ms.phase in ("insert", "lift"), r.core.commands.end_reason
    assert len([x for x in r.loop.warnings if x["kind"] == "start_off_mission"]) == 1  # once per mission


def test_on_the_operating_run_a_c_submit_without_the_handoff_stand_is_refused(c_open):
    """Review 18: no stand to measure from still refuses (``c:start_unknown``)."""
    r = c_rig(operating=True)
    r.loop._c_start_rear = lambda: None
    _, sub = c_submit(r)
    assert (sub["t"], sub.get("reason")) == ("reject", "c:start_unknown"), sub


def answered_until(r, cond, limit=30000):
    """Ticks with every operator request answered ``confirm`` through the console, as the operator does."""
    seen = []
    for _ in range(limit):
        r.tick()
        op = r.core.operator_open()
        if op is not None and (op["kind"], op["serial"]) not in seen:
            seen.append((op["kind"], op["serial"]))
            reply, _ = console_ask(r, "operator_answer", kind=op["kind"], serial=op["serial"], verdict="confirm")
            assert reply["t"] == "ack", reply
        if cond():
            return seen
    raise AssertionError(f"not reached: phase {r.core.ms.phase} end {r.core.commands.end_reason} {stages(r)}")


def test_on_the_operating_run_a_c_mission_ends_at_the_lift_as_a_s10_run(c_open):
    """Plan 3b-2 item 7: the operating C through the loop's own submit, preparation and send paths with the recognition
    fixture ends ``recovery_required / s10_lifted`` on the ``lifted`` answer -- the switch A uses; on the real layer
    (the C confirmation's region, the transition's installed result and the exemption snapshot)."""
    r = c_rig(operating=True, rig_kw={"real_layer": True})
    c_submitted(r)
    seen = answered_until(r, lambda: ended(r) or bool(r.loop.session.results))
    assert [k for k, _ in seen] == ["lifted"], seen
    assert (r.core.commands.status, r.core.commands.end_reason) == ("recovery_required", "s10_lifted")
    assert stages(r) == ["approach", "insert", "lift"]
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"]
    assert "d5_pocket" in r.loop.session.results[0]["bypassed"]  # R1: C's bypass recorded (Codex 3b-2 r1 P3)


def test_with_the_full_transport_the_same_c_goes_on_past_the_lift(c_open):
    """Plan 3b-2 item 7 (lead 2026-12-06, the switch agreed with the pipeline): no kind branch -- the same C with
    ``s10_stop_at_lift`` off (the HIL ``--full-transport``) goes on to the extract after the ``lifted`` answer."""
    r = c_rig(operating=True, rig_kw={"full_transport": True, "real_layer": True})
    c_submitted(r)
    answered_until(r, lambda: ended(r) or r.core.ms.phase == "extract")
    assert r.core.ms.phase == "extract" and r.core.commands.status == "running", r.core.commands.end_reason
    assert stages(r) == ["approach", "insert", "lift", "extract"] and r.core.mission_kind == "C"


@pytest.mark.parametrize("core", [True, False])  # without the real transport core nothing plans the withdraw again
def test_the_c_start_does_not_wait_for_the_carry_s_search(c_open, core):
    """docs/plans/2026-12-24-c-start-without-carry.md: 4 to 52 s of the wait before the start were the transport search."""
    r = c_rig(rig_kw={"core_options": {"real_transport_core": core}})
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach", limit=200)
    asked = [p for name, p in r.jobs.submitted if name == "plan_transport"]
    assert asked and all(p["kwargs"]["search_later_legs"] is not core for p in asked)


def test_the_operating_adoption_corridor_is_a_s_not_c_s():
    """Plan "Start guards": ``_case_a_started`` judges A's taped corridor; a C plan is the core's to judge."""
    from forklift_core.live import real_run as rr

    prep = SimpleNamespace(cfg=SimpleNamespace(start_rear=(0.0, 0.0, 0.0), check_pallet_pose=None),
                           geometry=SimpleNamespace(inserted_offset_m=1.0))
    rr._case_a_started(prep)(0.0, {"kind": "C"}, None, None)  # noqa: SLF001 -- no placement_unset for C
    with pytest.raises(RealRequireFailed, match="placement_unset"):
        rr._case_a_started(prep)(0.0, {}, None, None)  # noqa: SLF001



# --- Codex 3b-2 r1: the first byte, R3 at the transition, R4, the record wait ----------------------------------------
def test_a_zero_byte_first_piece_is_judged_again_and_a_region_now_exceeded_stops_it(c_open):
    """Codex 3b-2 r1 P2: the first piece's region approval holds only once a byte of it is out -- a zero-byte write
    (EAGAIN) leaves it to be judged again, and a region exceeded by then refuses it."""
    r = c_rig(rig_kw={"real_layer": True})
    c_submitted(r)
    _to_insert(r)
    r.transport.eagain = {"DRIVE"}
    run_until(r, lambda: r.loop._c_first_pend is not None or ended(r), limit=400)  # noqa: SLF001
    assert r.loop._c_first_write is None  # noqa: SLF001 -- judged, no byte out
    fz_rec = r.loop.recognition.registration.extra["c_region"]
    fz_rec["rect"] = list(fz_rec["pose_rect"])
    r.transport.eagain = set()
    _ended_in_insert(r, "c_region_exceeded")


def test_a_stand_already_past_a_measured_usable_depth_ends_cancelled_before_the_transition(c_open):
    """Codex 3b-2 r1 P2 (R3 at the transition): the reach at the proven stand past a measured trial's usable depth
    ends ``cancelled / past_forward_limit`` with cargo free."""
    r = c_rig()
    c_submitted(r)
    rec_ = r.loop.recognition
    rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, basis="trial", usable_depth_m=-1.0)
    _ended_before_insert(r, "past_forward_limit")


def test_the_pocket_height_is_noted_at_the_transition_and_an_unusable_lift_sample_warns(c_open):
    """Codex 3b-2 r1 P2 (R4): no measured entry or blade top -- the height never refuses; it is noted where the fit
    is judged (the transition included) with the newest lift sample, and no usable sample warns."""
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    cm = r.core.state["c_mission"]
    assert "pocket_height_estimated" in cm["warnings"] and cm["height"]["usable"] is True
    r.loop.samples.clear()
    r.loop._c_height_note(cm)  # noqa: SLF001
    assert cm["height"]["lift_m"] is None and "lift_sample_unusable" in cm["warnings"]


def test_the_c_insert_waits_for_its_durable_record_before_any_check_or_motion(c_open):
    """R5: with a claim, no C insert piece is judged or sent before the mission's record is durable."""
    from test_real_loop_recovery_core import FakeOwnership, ManualWriter, moving_in

    r = c_rig()
    w = ManualWriter()
    own = FakeOwnership()
    r.transport.ownership = own
    r.transport._guard_args = lambda f: ("autonomy", {"_kind": f.kind}) if f.kind in ("ARM", "DRIVE") else None
    r.loop.recovery_writer = w
    c_submitted(r)
    _to_insert(r)
    k = len(r.transport.sent)
    r.tick(5)
    assert r.loop.records[-1].reason == "wait:recovery_record" and not moving_in(r, k)
    assert r.core.state["c_mission"].get("insert_writes", {}).get("judged", 0) == 0
    w.run_all()
    run_until(r, lambda: len(moving_in(r, k)) > 0 or ended(r), limit=400)
    assert r.core.state["c_mission"]["insert_writes"]["judged"] > 0



# --- Codex 3b-2 r2: R4's acquisition age, R9 with a depth source, item 8 on an unfinished piece ------------------------
def test_a_lift_sample_whose_acquisition_is_too_old_is_unusable(c_open):
    """Codex 3b-2 r2 P2: R4 judges the STATE's acquisition age (receipt age plus its delay bound), as ``_hold_sample``."""
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    cm = r.core.state["c_mission"]
    st = r.loop.samples[-1].state
    r.loop.delay_bound = r.loop.delay_bound or object()
    r.loop._sample_delay[(int(st.boot_id), int(st.mcu_time_us))] = (None, 0.06)  # noqa: SLF001
    cm["warnings"] = [w for w in cm["warnings"] if w != "lift_sample_unusable"]
    r.loop._c_height_note(cm)  # noqa: SLF001
    assert cm["height"]["usable"] is False and cm["height"]["age_s"] >= 0.06
    assert "lift_sample_unusable" in cm["warnings"]


def test_on_the_operating_run_with_a_depth_source_the_c_check_binds_the_c_confirmation(c_open):
    """R9 (Codex 3b-2 r2 P2): the operating client wires the C confirmed region whatever the depth source -- with a
    depth source present the C mission still binds its C confirmation's region and reaches the lift."""
    r = c_rig(operating=True, rig_kw={"real_layer": True, "no_depth": False})
    seen = {}
    orig = r.loop.c_confirmed_region

    def spy():
        got = orig()
        seen.setdefault("region", got)
        return got

    r.loop.c_confirmed_region = spy
    c_submitted(r)
    answered_until(r, lambda: ended(r) or bool(r.loop.session.results))
    assert seen.get("region") is not None and [e["reason"] for e in r.loop.session.results] == ["s10_lifted"]


@pytest.mark.parametrize("lost", [True, False])
def test_an_unfinished_insert_piece_is_judged_again_before_its_continuation(c_open, lost):
    """Plan 3b-2 item 8 (Codex r2): a piece whose write stalled half-way is judged again by C's check before it goes
    on -- the fit lost in between refuses the continuation (``insert_fit_bound``): the half frame is abandoned and the
    link resynced (the send boundary's ``link_stuck``, as any refused continuation). The control: fit kept, the piece
    is written whole. New occupancy inside ``c_region`` is the accepted R1 exemption; outside it the layer stops as
    for A."""
    r = c_rig()
    c_submitted(r)
    _to_insert(r)
    run_until(r, lambda: r.core.state["c_mission"].get("insert_writes", {}).get("judged", 0) > 0, limit=400)
    rec_ = r.loop.recognition
    r.transport.stall = True
    r.tick()
    partial = r.transport.partial_frame
    assert partial is not None
    r.transport.stall = False
    seq = int(partial.seq) & 0xFFFF
    verdicts, orig = [], r.loop._c_insert_write_refusal  # noqa: SLF001

    def spy(booked):
        got = orig(booked)
        verdicts.append((int(booked.seq) & 0xFFFF, got))
        return got

    r.loop._c_insert_write_refusal = spy  # noqa: SLF001

    def shrink():  # right before the half-written piece goes on: 1 mm in the walls
        rec_.s.fork_fit = dataclasses.replace(rec_.s.fork_fit, m_eff_m=-0.001)

    r.transport.before_continue = shrink if lost else None
    k, resyncs = len(r.transport.sent), r.transport.resyncs
    r.tick()
    r.transport.before_continue = None
    written = [int(q) & 0xFFFF for _, kind, q, _ in r.transport.sent[k:] if kind == "DRIVE"]
    if lost:
        assert (seq, ("insert_fit_bound", "alarm")) in verdicts, verdicts
        assert seq not in written and r.transport.resyncs == resyncs + 1
    else:
        assert seq in written and r.transport.resyncs == resyncs


# --- straight in when lined up (docs/plans/2026-12-23-c-near-read.md 5) -----------------------------------------------
def near(*, tips_m=0.33, side_m=0.0, yaw_deg=0.0, full=False, relook=True, c_of=None):
    """A C registration of the rig and its plan asked from a stand with the tips ``tips_m`` before the face (on the
    truck's axis), the axle ``side_m`` left of the pallet's line and turned ``yaw_deg``: (rig, the stand, asked)."""
    r = c_rig(rig_kw={"full_transport": full, "core_options": {"real_c_relook": relook}})
    c_submitted(r)
    fz, g = r.loop.frozen, r.core.geometry_for_c()
    px, py, pyaw = fz.pose
    yaw = pyaw + math.radians(yaw_deg)
    fx, fy = px - 0.15 * math.cos(pyaw), py - 0.15 * math.sin(pyaw)
    along = (g.axle_to_fork_tip_m + tips_m) * math.cos(yaw - pyaw)
    rear = (fx - along * math.cos(pyaw) - side_m * math.sin(pyaw), fy - along * math.sin(pyaw) + side_m * math.cos(pyaw), yaw)
    asked = []
    r.core.known_pallet_refusal = lambda: None
    r.core.prepare_request = lambda t, rear, inputs, payload, **k: asked.append((inputs, payload["kwargs"]))
    inputs = {"known_pickup": list(fz.pose), "wait_pose": None, "pickup_bounds": None,
              "scenario": r.core.options.scenario, "c": {**fz.c, **(c_of or {})}}
    r.core.c_mission_request(1.0, rear, inputs, fz.pose, None, inputs["c"])
    return r, rear, asked


def test_lined_up_before_the_face_the_truck_goes_straight_in_from_where_it_stands(c_open):
    """The way is the truck's own line: the target on its axis, turned as it stands, the straight from the stand. What is
    registered stays where it is: the pallet's place and its outline."""
    r, (x, y, yaw), ((inputs, kw),) = near(side_m=-0.006, yaw_deg=0.4)
    g, target, said = kw["geometry"], kw["target_pickup"], inputs["c"]["straight_in"]
    assert said["why"] is None and said["gap_m"] >= 0.020 and said["side_m"] == pytest.approx(-0.006), said
    assert target.yaw_rad == pytest.approx(yaw)
    assert -math.sin(yaw) * (target.x_m - x) + math.cos(yaw) * (target.y_m - y) == pytest.approx(0.0, abs=1e-9)
    ahead = math.cos(yaw) * (target.x_m - x) + math.sin(yaw) * (target.y_m - y)
    assert ahead == pytest.approx(g.prealign_offset_m, abs=1e-9)  # the straight starts at the stand
    assert g.alignment_straight_m == pytest.approx(0.33 - g.approach_gap_m, abs=1e-6) and g.alignment_straight_m >= 0.02
    assert ahead - 0.15 - g.axle_to_fork_tip_m == pytest.approx(0.33, abs=1e-6)  # the pallet's own depth of way
    assert inputs["known_pickup"] == pytest.approx(list(r.loop.frozen.pose))
    assert kw["pickup_obstacle"] == Rectangle(*inputs["c"]["approach_rect"])
    assert r.core.c_geometry(inputs["c"]) == g  # what the adoption sets is what was planned


@pytest.mark.parametrize(("case", "why"), [
    ({"side_m": 0.035}, "gap"), ({"yaw_deg": 5.0}, "gap"), ({"tips_m": 0.15}, "too_near"), ({"tips_m": 1.2}, "far"),
    ({"relook": False}, "off")])
def test_not_lined_up_the_plan_is_todays(c_open, case, why):
    r, _, ((inputs, kw),) = near(**case)
    assert inputs["c"]["straight_in"]["why"] == why, inputs["c"]["straight_in"]
    assert kw["geometry"].alignment_straight_m == pytest.approx(0.50)
    assert [getattr(kw["target_pickup"], k) for k in ("x_m", "y_m", "yaw_rad")] == pytest.approx(list(r.loop.frozen.pose))


@pytest.mark.parametrize("case", [{"side_m": -0.006, "yaw_deg": 0.4}, {"side_m": 0.006, "yaw_deg": -0.4}, {}])
def test_a_run_that_carries_on_goes_straight_in_where_the_load_will_lie_on_its_seat(c_open, case):
    """docs/plans/2026-12-23-c-load-pose.md: within 20 mm and 0.02 rad of the nominal seat, as a load carried on after a
    cancel is delivered."""
    r, rear, ((inputs, kw),) = near(full=True, **case)
    said, g = inputs["c"]["straight_in"], kw["geometry"]
    assert said["why"] is None, said
    # the pallet as registered, seen from the axle where the planned insert ends
    end = compose(rear, (g.prealign_offset_m - g.inserted_offset_m, 0.0, 0.0))
    assert said["load_rel"] == pytest.approx(compose(invert(end), tuple(r.loop.frozen.pose)), abs=1e-9)
    assert g.alignment_straight_m < 0.50


@pytest.mark.parametrize("limit", [("C_SEAT_SIDE_M", 0.004), ("C_SEAT_RAD", 0.005)])
def test_a_load_that_would_lie_off_the_seat_is_taken_the_old_way_by_a_run_that_carries_on(c_open, monkeypatch, limit):
    """The bundled pallet's openings refuse a stand before the seat does (20 mm of room): the seat made narrower here. It
    is the plan as ever, never a refusal, and a run that ends at the lift does not ask."""
    monkeypatch.setattr(MissionCore, *limit)
    r, _, ((inputs, kw),) = near(full=True, side_m=-0.006, yaw_deg=0.4)
    assert inputs["c"]["straight_in"]["why"] == "load_off_seat", inputs["c"]["straight_in"]
    assert kw["geometry"].alignment_straight_m == pytest.approx(0.50)
    assert [getattr(kw["target_pickup"], k) for k in ("x_m", "y_m", "yaw_rad")] == pytest.approx(list(r.loop.frozen.pose))
    assert near(side_m=-0.006, yaw_deg=0.4)[2][0][0]["c"]["straight_in"]["why"] is None


def test_the_checks_the_insert_will_be_asked_are_asked_before_it_is_chosen(c_open, monkeypatch):
    """20 mm of room is not enough where the send check's envelope takes more: the plan as ever, not a truck stopped with
    its forks before the pallet."""
    from forklift_core.live.real_loop import RealLoop

    kept = RealLoop._stop_envelope
    monkeypatch.setattr(RealLoop, "_stop_envelope", staticmethod(
        lambda v, kappa, model: {**kept(v, kappa, model), "lateral_m": 0.05}))
    _, _, ((inputs, kw),) = near()
    assert inputs["c"]["straight_in"]["why"] == "lateral" and inputs["c"]["straight_in"]["gap_m"] > 0.020
    assert kw["geometry"].alignment_straight_m == pytest.approx(0.50)


def test_a_straight_way_in_that_cannot_be_planned_is_todays_plan(c_open):
    """Whatever keeps it from being planned, once: C's own straight and the registered target, its rules as ever."""
    r, rear, asked = near()
    inputs = asked[0][0]
    prep = SimpleNamespace(ctx={"kind": "C", "inputs": inputs, "targets_revision": None}, rear=rear)
    assert r.core._c_replan(prep, _failed("insert:straight_collision"), 1.0)
    again, kw = asked[1]
    assert kw["geometry"].alignment_straight_m == pytest.approx(0.50)
    assert again["c"]["straight_in"]["why"] == "not_planned"
    assert kw["target_pickup"].yaw_rad == pytest.approx(r.loop.frozen.pose[2]) and "gap_pushes" not in again["c"]
    assert [x["rule"] for x in again["c"]["retries"]] == ["straight_in_failed"]
    prep.ctx["inputs"] = again
    assert not r.core._c_replan(prep, _failed("insert:straight_collision"), 1.0)


def test_a_straight_way_in_the_adoption_refuses_for_something_low_is_todays_plan(c_open, monkeypatch):
    """Codex: found at the permission's clearance too now, it no longer fails in the plan, and the refusal ended the mission where
    C's own way had been asked for."""
    r, rear, asked = near()
    core, inputs = r.core, asked[0][0]
    why = ["blade_way_blocked"]
    monkeypatch.setattr(core, "_c_adoption_refusal", lambda plan, c: why[0])
    prep = SimpleNamespace(ctx={"kind": "C", "known": True, "inputs": inputs, "targets_revision": None}, rear=rear)
    found = {"result": SimpleNamespace(success=True, status="success"), "trace": []}
    ended = []
    monkeypatch.setattr(core.commands, "terminate", lambda outcome, t, reason, **k: ended.append(reason))
    core._prepare_answer(prep, None, True, found, 1.0)
    assert not ended and asked[1][0]["c"]["straight_in"]["status"] == "blade_way_blocked"
    prep.ctx["inputs"] = asked[1][0]
    core._prepare_answer(prep, None, True, found, 1.0)  # C's own way refused too: the person
    assert ended == ["blade_way_blocked"] and len(asked) == 2


def test_the_planner_makes_the_straight_way_in_one_drive_forward(c_open):
    """The worker's own ``plan_transport`` on what was asked: no reverse, the approach the short straight, the insert on
    from it on the truck's line to the depth."""
    r, rear, ((inputs, kw),) = near(side_m=-0.006, yaw_deg=0.4)
    scenario, config = r.core.hooks.grid_world(inputs["scenario"]), r.core.options.planner_config
    trace = []
    res = plan_transport(scenario, config, **{**kw, "trace": trace, "return_to": None, "pickup_bounds": None})
    said = {row["stage"]: row for row in trace}
    assert said["insert"]["status"] == "success", (res.status, trace)
    assert said["approach_search"]["length_m"] == pytest.approx(0.0, abs=1e-6)
    assert said["approach_straight"]["length_m"] == pytest.approx(kw["geometry"].alignment_straight_m, abs=1e-6)


def as_the_truck_inserts(monkeypatch):
    """The operating run's own stop and insert speed (its record of 2026-12-25: 0.0247 m/s stopping over 16.4 mm, the
    permission's margin 50 mm, 0.1025 1/m with the wheels asked straight)."""
    from forklift_core.live.real_loop import RealLoop

    model = {"latency_s": 0.62, "decel_mps2": 0.3, "kappa_max_inv_m": 0.1025, "margin_m": 0.05}
    monkeypatch.setattr(RealLoop, "_b_stop_model", lambda self, *, mechanical=False: dict(model))
    kept = RealLoop._c_line_up

    def at_insert_speed(self, reg):
        self.core.options.speeds["insert"] = 0.06
        return kept(self, reg)

    monkeypatch.setattr(RealLoop, "_c_line_up", at_insert_speed)


@pytest.mark.parametrize(("side_m", "yaw_deg"), [(-0.0011, -0.505), (0.0, 0.6), (0.020, 0.0)])
def test_in_line_but_for_the_starts_push_the_truck_goes_in(c_open, monkeypatch, side_m, yaw_deg):
    """The operating mock of 2026-12-25 (UBAI 1176741, the third pallet): 1 mm and 0.5 deg off with 28 mm beside the blades
    was refused three times over the stop from 0.09 m/s -- and the person called -- where the insert itself goes on at
    ``INSERT_SLOW_MPS`` when only the speed of the moment does not fit (``_c_over_speed``)."""
    as_the_truck_inserts(monkeypatch)
    _, _, ((inputs, _),) = near(side_m=side_m, yaw_deg=yaw_deg)
    said = inputs["c"]["straight_in"]
    assert said["why"] is None and said["gap_m"] >= 0.020, said


@pytest.mark.parametrize(("side_m", "yaw_deg", "why"), [(0.0, 1.25, "gap"), (0.034, 0.0, "gap"), (0.149, -2.6, "gap")])
def test_out_of_line_is_refused_at_the_slower_speed_too(c_open, monkeypatch, side_m, yaw_deg, why):
    as_the_truck_inserts(monkeypatch)
    _, _, ((inputs, _),) = near(side_m=side_m, yaw_deg=yaw_deg)
    assert inputs["c"]["straight_in"]["why"] == why, inputs["c"]["straight_in"]


def test_the_stop_judged_beforehand_is_the_one_the_insert_goes_on_with(c_open):
    """Codex csi round 1 P2-1: the send check takes the encoders' upper bound (0.088 m/s read at a commanded 0.06 in the
    HIL), and slows the insert down where only that speed's stop does not fit (``_c_fit_at_stop``): the same here."""
    r, _, _ = near()
    env = r.loop._c_straight_envelope()  # noqa: SLF001
    read = r.core.options.speeds["insert"] + 0.03
    assert env["speed_mps"] == pytest.approx(r.loop._slowed_mps(read))  # noqa: SLF001
    assert r.loop.INSERT_SLOW_MPS < env["speed_mps"] < read


def test_lined_up_is_judged_with_the_truck_and_the_pallet_under_one_correction(c_open, monkeypatch):
    """P2-2: the pallet by the registration's correction and the truck by the one of now were 27 mm apart, read as 18."""
    from forklift_core.live.recognition_worker import compose

    r = c_rig(rig_kw={"core_options": {"real_c_relook": True}})
    c_submitted(r)
    fz, g = r.loop.frozen, r.core.geometry_for_c()
    px, py, pyaw = fz.pose
    back = 0.15 + g.axle_to_fork_tip_m + 0.33
    stand = (px - back * math.cos(pyaw), py - back * math.sin(pyaw), pyaw)
    was = fz.c["line_up"](stand, float(fz.c["approach_gap_m"]))
    shift = (0.02, 0.03, 0.0)
    applied = tuple(r.core._applied_now())  # noqa: SLF001
    monkeypatch.setattr(r.core, "_applied_now", lambda: compose(shift, applied))
    now = fz.c["line_up"](tuple(float(v) for v in compose(shift, stand)), float(fz.c["approach_gap_m"]))
    for key in ("side_m", "yaw_deg", "gap_m", "tips_to_face_m"):
        assert now[key] == pytest.approx(was[key], abs=1e-9), (key, was, now)


def test_a_straight_way_that_failed_is_not_asked_again_when_the_map_moves_on(c_open):
    """P2-3: the answer of today's plan dropped for a newer map: the request made anew starts from the frozen inputs, which
    know nothing of the failure. A new mission may try it again."""
    r, rear, asked = near()
    prep = SimpleNamespace(ctx={"kind": "C", "inputs": asked[0][0], "targets_revision": None}, rear=rear)
    assert r.core._c_replan(prep, _failed("insert:straight_collision"), 1.0)
    fz = r.loop.frozen

    def again():
        inputs = {**asked[0][0], "c": dict(fz.c)}
        r.core.c_mission_request(2.0, rear, inputs, fz.pose, None, inputs["c"])
        return asked[-1][0]["c"]["straight_in"]["why"]

    assert again() == "not_planned"
    r.core.commands.mission_id = "another"
    assert again() is None


def test_a_c_plan_out_of_time_keeps_its_terms_and_is_asked_with_more_time(c_open):
    """Codex 2026-12-25 P2: C's rules (the gap, the straight) are for a way that is not there."""
    from forklift_core.planning.pallet_mission import MissionPlan

    r = c_rig()
    c_submitted(r)
    core, p = r.core, r.core.pending
    p.ctx["inputs"]["c"] = {**p.ctx["inputs"]["c"], "gap_pushes": 1, "approach_gap_m": 0.33}
    asked = []
    core.c_mission_request = lambda t, rear, inputs, pickup, rev, c: asked.append((pickup, rev, dict(c)))
    late = MissionPlan(False, "approach:straight_collision", out_of_time=True)
    core._prepare_answer(p, None, True, {"result": late}, 1.0)
    (pickup, _rev, c), = asked
    assert pickup == p.ctx["inputs"]["known_pickup"] and (c["gap_pushes"], c["approach_gap_m"]) == (1, 0.33)
    assert core.prepare_detour_s == 120.0 and core.commands.status == "preparing"


def test_the_raster_margin_is_reckoned_once_for_one_question(monkeypatch):
    from types import SimpleNamespace

    from forklift_core.live import c_region as cr
    from forklift_core.live.real_loop import RealLoop

    asked = []
    monkeypatch.setattr(cr, "raster_margin_m", lambda cfg, **kw: asked.append(kw) or {"margin_m": kw["rho_m"]})
    grid = SimpleNamespace(occupied_max_age_s=2.0)
    loop = SimpleNamespace(c_grid=(grid, 0.25), max_speed_mps=0.1, _raster_last=None)
    c = {"pose_rect": (1.0, 0.0, 0.3, 0.42, 0.0), "handoff_rear_map": (0.0, 0.0, 0.0)}
    first = RealLoop._c_raster(loop, c)
    first[0]["margin_m"] = -1.0  # the caller's own to change
    assert RealLoop._c_raster(loop, c)[0]["margin_m"] == first[1] and len(asked) == 1
    RealLoop._c_raster(loop, {**c, "handoff_rear_map": (0.01, 0.0, 0.0)})
    assert len(asked) == 2
    loop.c_grid = (SimpleNamespace(occupied_max_age_s=2.0), 0.25)  # another grid's settings
    RealLoop._c_raster(loop, {**c, "handoff_rear_map": (0.01, 0.0, 0.0)})
    assert len(asked) == 3
