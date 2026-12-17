"""The pallet moved by the side gaps taped before its pockets (docs/plans/2026-12-17-gap-correction.md)."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from forklift_core.live import real_case_a as rca
from forklift_core.live.fork_trial import NOMINAL_REAL_FORK
from forklift_core.live.real_placement import gap_pose
from forklift_core.planning import pallet_mission as pm
from forklift_core.planning.geometry import Bounds, Pose2D, Rectangle
from forklift_core.plant.real_vehicle import load_real_vehicle

from real_loop_rig import CuspPath, Path_, Plan
from test_real_loop_bundle2 import _started_of
from test_real_loop_console import ask
from test_real_loop_recognition import PID
from test_real_loop_u3b2 import bypass_d5, rig as op_rig
from test_real_placement import DROP, confirm_placed, place, placed, status
from test_real_register_on_forks import stood

SPACING = load_real_vehicle("config/real/vehicle.yaml").fork_spacing_m
TIP, DEPTH, WALL = 1.29, 0.295, 0.16875  # WALL: the pallet's middle to each pocket's outer wall
OUTER = SPACING / 2 + 0.0275  # the truck's middle to each fork's outer side


def taped(truck, pallet, depth=DEPTH) -> dict:
    """What a person tapes: each fork's outer side carried on to the face, there to the pocket's outer wall."""
    dx, dy = pallet[0] - truck[0], pallet[1] - truck[1]
    c, s = math.cos(truck[2]), math.sin(truck[2])
    px, py, d = dx * c + dy * s, -dx * s + dy * c, pallet[2] - truck[2]  # the pallet in the truck's frame

    def face(v):  # the face's point ``v`` to the pallet's left
        return px - depth / 2 * math.cos(d) - v * math.sin(d), py - depth / 2 * math.sin(d) + v * math.cos(d)

    def along(y):  # the face on the truck's line ``y``
        a, b = face(-1.0), face(1.0)
        return a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1])

    return {"left_m": face(WALL)[1] - OUTER, "right_m": -face(-WALL)[1] - OUTER,
            "face_left_m": along(SPACING / 2) - TIP, "face_right_m": along(-SPACING / 2) - TIP}


@pytest.mark.parametrize("heading", [0.0, 2.0])
def test_a_pallet_to_the_trucks_left_leaves_the_left_gap_wider_and_moves_there(heading):
    """The sign: the truck 12 mm right of the pallet's middle."""
    def at(x, y):
        return x * math.cos(heading) - y * math.sin(heading), x * math.sin(heading) + y * math.cos(heading), heading
    truck, old, true = at(0.0, 0.0), at(1.7, 0.0), at(1.7, 0.012)
    g = taped(truck, true)
    assert g["left_m"] - g["right_m"] == pytest.approx(0.024)
    pose, got = gap_pose(truck, old, {k: g[k] for k in ("left_m", "right_m")}, tip_m=TIP, depth_m=DEPTH, spacing_m=SPACING)
    assert pose == pytest.approx(true, abs=1e-9) and got["side_m"] == 0.012 == got["moved_m"]


def test_where_the_truck_was_off_its_line_is_not_the_registrations():
    """The truck 15 mm left of a line that is right: the gaps say 15 mm, the pallet stays."""
    true = (1.7, 0.0, 0.0)
    g = taped((0.0, 0.015, 0.0), true)
    pose, got = gap_pose((0.0, 0.015, 0.0), true, {k: g[k] for k in ("left_m", "right_m")}, tip_m=TIP, depth_m=DEPTH, spacing_m=SPACING)
    assert got["side_m"] == -0.015 and got["moved_m"] == 0.0 and pose == pytest.approx(true, abs=1e-9)


@pytest.mark.parametrize("yaw_deg", [0.0, 1.5, -5.0])
def test_with_the_tips_distances_the_whole_pose_comes_back(yaw_deg):
    truck, old = (0.2, -0.1, 0.3), None
    a = truck[2] + math.radians(yaw_deg)
    true = (truck[0] + 1.66 * math.cos(0.3) - 0.02 * math.sin(0.3), truck[1] + 1.66 * math.sin(0.3) + 0.02 * math.cos(0.3), a)
    old = (true[0] + 0.03, true[1] - 0.02, truck[2])
    pose, _ = gap_pose(truck, old, taped(truck, true), tip_m=TIP, depth_m=DEPTH, spacing_m=SPACING)
    assert pose == pytest.approx(true, abs=1e-9)


def test_the_spacing_is_the_bundled_pallets_not_the_simulated_epals():
    blades = NOMINAL_REAL_FORK["blades"]  # what the recognition's fit is judged with
    assert SPACING == pytest.approx(blades[0][0] - blades[1][0]) == pytest.approx(0.19)


def test_the_turn_is_taken_over_the_trucks_own_spacing_and_the_status_says_it():
    r = stood(placed(op_rig()))
    place(r, "pallet", [1.9, 0.0, 0.0])
    r.loop.placement.fork_spacing_m = 0.25
    assert status(r)["placement"]["fork_spacing_m"] == 0.25
    got = gaps(r, left=0.046, right=0.046, face_left_m=0.30, face_right_m=0.31)
    assert got["pose"][2] == pytest.approx(math.atan2(0.01, 0.25), abs=1e-3)


# --- in the loop ------------------------------------------------------------------------------------------------------
def started(r, back_m=0.0):
    tip = r.core.geometry.axle_to_fork_tip_m
    rear, face = r.loop.rear_in_map()[0], r.loop.placement.pallet["pose"][0] - 0.6 / 2
    r.plan = Plan(face - 0.1 - tip, face + 0.2 - tip)
    r.plan.approach = (CuspPath(rear, rear - back_m, face - 0.1 - tip, -1) if back_m
                       else Path_(rear, face - 0.1 - tip))
    bypass_d5(r)
    r.tick(30)
    assert confirm_placed(r)["t"] == "ack"
    reply, _ = ask(r, "mission_submit", pallet_id=PID, destination_id=DROP, targets_revision=r.core.targets.revision)
    assert reply["t"] == "ack", reply


def stopped_before(r):
    started(r)
    for _ in range(4000):
        r.tick()
        gap = r.loop.placement.pallet["pose"][0] - 0.3 - r.loop.rear_in_map()[0] - r.core.geometry.axle_to_fork_tip_m
        if gap < 0.25:
            break
    assert 0.15 < gap < 0.25 and r.core.ms.phase == "approach", (gap, r.core.commands.end_reason)
    r.say("stop")
    stood(r, 4.0)
    assert status(r)["mode"] == "STOPPED"
    return gap


def gaps(r, left=0.03, right=0.01, **more):
    return ask(r, "place", item="pallet", id=PID, gaps={"left_m": left, "right_m": right, **more})[0]


def test_measured_at_the_stop_it_goes_in_after_backing_off_by_itself():
    box: dict = {}
    r = placed(op_rig(started_of=_started_of(box)))  # the operating run's adoption check reads the path
    box["loop"] = r.loop
    stood(r)
    place(r, "pallet", [2.6, 0.0, 0.0])
    gap = stopped_before(r)
    got = gaps(r)  # still locked: the numbers are taken where the truck stands
    assert got["t"] == "ack", got
    assert got["pose"] == pytest.approx([2.6, 0.01, 0.0], abs=1e-3)
    assert got["gaps"]["tip_to_face_m"] == pytest.approx(gap, abs=0.02)
    assert not [w for w in r.loop.warnings if w["kind"] == "gap_correction_far"]
    assert ask(r, "rearm")[0]["t"] == "ack"
    started(r, back_m=0.87)  # the second plan's own way (below): back past the D5 lead and in again
    least = r.loop.rear_in_map()[0]
    for _ in range(8000):
        r.tick()
        least = min(least, r.loop.rear_in_map()[0])
        if r.core.cargo.pocket_entered or r.core.commands.status not in r.loop.MISSION_ACTIVE:
            break
    assert r.core.cargo.pocket_entered, (r.core.commands.status, r.core.commands.end_reason, r.core.ms.phase)
    assert 2.6 - 0.3 - r.core.geometry.axle_to_fork_tip_m - least > 1.05


def test_started_too_near_the_stop_names_the_refusal_the_page_reads():
    box: dict = {}
    r = placed(op_rig(started_of=_started_of(box)))
    box["loop"] = r.loop
    stood(r)
    place(r, "pallet", [1.9, 0.0, 0.0])
    started(r, back_m=0.3)
    r.tick(60)
    st = status(r)
    assert st["mode"] == "STOPPED" and st["permit"]["reason"].endswith("case_a:approach_reverse_in_d5_lead")


def test_a_far_one_is_taken_and_said():
    r = stood(placed(op_rig()))
    place(r, "pallet", [2.0, 0.0, 0.0])
    assert gaps(r, left=0.09, right=0.01)["gaps"]["moved_m"] == pytest.approx(0.04, abs=1e-3)
    assert [w["moved_m"] for w in r.loop.warnings if w["kind"] == "gap_correction_far"] == [pytest.approx(0.04, abs=1e-3)]


def test_the_numbers_kept_until_the_truck_was_pushed_back_are_not_taken():
    """Taped before the pockets, sent 1.2 m back (Codex): the registration would follow the truck."""
    r = stood(placed(op_rig()))
    place(r, "pallet", [3.0, 0.0, 0.0])
    before = r.loop.placement.pallet["pose"]
    for more in ({}, {"face_left_m": 0.2, "face_right_m": 0.2}):
        assert gaps(r, **more)["reason"] == "gaps_not_here"
    assert r.loop.placement.pallet["pose"] == before


def test_with_no_pallet_registered_or_no_long_stand_it_is_refused():
    r = placed(op_rig())
    place(r, "pallet", None)
    assert gaps(r)["reason"] == "pallet_not_registered"
    place(r, "pallet", [2.0, 0.0, 0.0])
    r.mcu.rate = [1.0, 1.0] if isinstance(r.mcu.rate, list) else (1.0, 1.0)
    r.loop.placement._stood.clear()  # noqa: SLF001
    assert gaps(r)["reason"] in ("stand_short", "not_still")


@pytest.mark.parametrize("gap, side, yaw_deg", [(0.15, 0.03, 1.0), (0.30, -0.03, -1.0), (0.15, 0.0, 0.0)])
def test_the_planner_backs_off_from_there_and_comes_in_straight(gap, side, yaw_deg):
    """The operating search itself, 15-30 cm before the pallet with 1.3 m free behind the truck, and the adoption check:
    refused with the last straight as it is, taken with the one the lead's retry plans with (1.01 m)."""
    base = pm.SyntheticMissionGeometry(pallet_depth_m=DEPTH, pallet_width_m=0.455)
    cfg = pm.make_transport_planner_config(curvature_limit_inv_m=0.3616)
    cfg = replace(cfg, clearance_m=min(cfg.clearance_m, base.approach_gap_m / 2))
    start = Pose2D(-DEPTH / 2 - gap - base.axle_to_fork_tip_m, side, math.radians(yaw_deg))
    lead, got = base.alignment_straight_m + 0.2, []
    for straight in (base.alignment_straight_m, lead + 0.01):
        g = replace(base, alignment_straight_m=straight)
        sites = pm.site_poses(pm.PalletSite(0.0, 0.0, 0.0), g)
        goal, end, inserted = sites["prealign"], sites["approach"], sites["inserted"]
        r = pm._search(start, goal, [Rectangle(0.0, 0.0, DEPTH, 0.455, 0.0)], g.unloaded_footprint,  # noqa: SLF001
                       Bounds(start.x_m - 0.17 - 1.3, 2.0, -1.5, 1.5), cfg)
        assert r.success and set(r.directions[1:]) == {-1} and r.length_m < 1.05
        xs = [goal.x_m + (end.x_m - goal.x_m) * k / 40 for k in range(1, 41)]
        path = SimpleNamespace(poses=[tuple(p) for p in r.poses] + [(x, 0.0, 0.0) for x in xs],
                               directions=[int(d) for d in r.directions] + [1] * 40)
        plan = SimpleNamespace(approach=path, insert=SimpleNamespace(
            poses=[(end.x_m, 0.0, 0.0), (inserted.x_m, 0.0, 0.0)], directions=[1, 1]))
        got.append(rca.path_check(plan, ((start.x_m, start.y_m), (inserted.x_m, 0.0)), d5_lead_m=lead).refusals)
    assert got == [["case_a:approach_reverse_in_d5_lead"], []]
