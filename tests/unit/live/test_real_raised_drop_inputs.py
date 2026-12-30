"""The height a pallet is put on and the supports it leaves on the site (docs/plans/2026-12-17-raised-drop.md 2, 3): what
is chosen, kept and planned for. A run refuses it while ``RAISED_DROP`` is off; here it is on."""

import math

import pytest

from forklift_core.live import real_lift_plan as rlp
from forklift_core.live import site_platforms
from forklift_core.live.real_placement import stands_on, support_pose
from forklift_core.live.site_placements import PlacementWriter, read_placements, write_placements
from forklift_core.planning.geometry import Footprint, Pose2D
from forklift_core.planning.other_pallets import OthersOnRoute, may_go_on
from forklift_core.safety.arbiter import _real_payload_ok

from real_loop_rig import PALLET
from test_real_loop_recognition import PID
from test_real_loop_u3b2 import rig as op_rig
from test_real_pick_height import inputs, now_m
from test_real_placement import DROP, ELSEWHERE, SPOT, confirm_placed, full_rig, place, placed, status

AT = [3.8, -1.0, math.pi / 2]


@pytest.fixture(autouse=True)
def opened(monkeypatch):
    monkeypatch.setattr(rlp, "RAISED_DROP", True)


def ask(r, item, pose, **kw):
    ids = {"pallet": PID, "drop": DROP}
    return r.loop.placement.request(r.loop, {"item": item, "id": ids.get(item, item), "pose": pose, **kw})


def carried_over(r):
    """The mission's end as ``note`` sees it: the pallet stands 2 cm off the drop."""
    pl = r.loop.placement
    x, y, yaw = pl.drop["pose"]
    pl._leave([x + 0.02, y, yaw])  # noqa: SLF001
    pl._putting = None  # noqa: SLF001
    pl._synced = None  # noqa: SLF001
    pl._sync_put(r.loop)  # noqa: SLF001
    return pl


def test_until_the_last_pr_nothing_of_it_is_taken(monkeypatch):
    monkeypatch.setattr(rlp, "RAISED_DROP", False)
    r = placed(op_rig(), lift_inputs=inputs())
    assert status(r)["placement"]["drop_height"]["max_m"] == 0.0
    for item, kw in (("drop", {"surface_m": 0.1}), ("drop", {"support_m": [0.5, 0.5]}), ("support", {})):
        assert ask(r, item, None if item == "support" else AT, **kw) == ("unsupported", {})
    with pytest.raises(rlp.RealLiftRefused, match="raised_drop_real_later"):
        inputs().lift_for(0.0, 0.1)


def test_the_drops_height_changes_all_that_hangs_on_it():
    r = placed(op_rig(), lift_inputs=inputs())
    r.loop.operator_load = {"lift_target_m": 0.08}
    rows = []
    r.loop.events = rows.append
    assert place(r, "pallet", SPOT)["t"] == "ack" and place(r, "drop", AT)["t"] == "ack" and confirm_placed(r)["t"] == "ack"
    serial, was = r.loop._register_region["register_serial"], int(r.core.targets.revision)  # noqa: SLF001
    assert place(r, "drop", AT, surface_m=0.1, support_m=[0.5, 0.6])["t"] == "ack"
    r.tick(2)
    plan = r.core._raised_plan()  # noqa: SLF001
    assert (plan.pick_m, plan.drop_m) == (0.0, 0.1) and r.loop.raised_lift.plan is plan
    assert r.loop.operator_load == {"lift_target_m": 0.08, "pick_surface_m": 0.0, "drop_surface_m": 0.1,
                                    "carry_m": plan.carry_command_m}
    assert int(r.core.targets.revision) > was and r.loop.operator_start.voided == "placed"
    assert r.loop._register_region["register_serial"] == serial  # noqa: SLF001 -- the pallet's own goes on
    assert r.loop.registration_revision() == int(r.core.targets.revision)
    (row,) = [e for e in rows if e.get("t") == "lift_plan"]
    assert row["pick_m"] == 0.0 and row["lift_plan"]["drop_m"] == 0.1
    (warned,) = [e for e in rows if e.get("kind") == "raised_surface_real"]
    assert warned["drop_m"] == 0.1 and "d5_floor_based" not in warned["unproven"]
    view = status(r)["placement"]
    assert view["drop_height"]["chosen_m"] == 0.1 and 0.1 < view["drop_height"]["max_m"] < 0.2
    assert view["support_size"]["drop"] == [0.5, 0.6] and view["supports"][1]["label"] == "받침 10 cm"
    assert place(r, "drop", AT, surface_m=0)["t"] == "ack"
    assert r.core._raised_plan() is None and r.loop.operator_load == {"lift_target_m": 0.08}  # noqa: SLF001


def test_a_height_the_lift_does_not_do_leaves_all_as_it_was():
    r = placed(op_rig(), lift_inputs=inputs())
    assert ask(r, "drop", AT)[0] is None
    rev = r.loop.placement.rev
    assert ask(r, "drop", SPOT, surface_m=0.24)[0].startswith("lift_plan:")
    assert (r.loop.placement.rev, r.loop.placement.drop_m, r.loop.placement.drop["pose"]) == (rev, 0.0, AT)


def test_the_plans_know_the_supports_of_the_job_and_the_ones_left():
    r = full_rig(lift_inputs=inputs())
    pl = r.loop.placement
    assert ask(r, "pallet", list(PALLET))[0] is None and pl.route_supports(r.loop) is None
    assert ask(r, "drop", AT, surface_m=0.1, support_m=[0.5, 0.6])[0] is None
    got = pl.route_supports(r.loop)
    (s,) = got.supports
    assert (s.name, s.role, s.height_m, s.depth_m, s.width_m) == ("drop_support", "drop", 0.1, 0.5, 0.6)
    assert [s.x_m, s.y_m, s.yaw_rad] == pytest.approx(support_pose(AT, pl.size[0], 0.5))
    assert got.drop_m == 0.1 and got.rides_m - s.height_m >= 0.065 - 1e-9
    pl = carried_over(r)  # put down: the support is on the site's list too, and still one, this job's
    assert [s.role for s in pl.route_supports(r.loop).supports] == ["drop"]
    assert ask(r, "drop", SPOT, surface_m=0)[0] is None
    left = pl.route_supports(r.loop)  # a floor job: what it left is in the way, and the load rides low
    assert [(s.name, s.role) for s in left.supports] == [(pl.stands[0]["id"], "left")]
    assert left.drop_m == 0.0 and left.rides_m == pytest.approx(inputs().rides_m())
    assert ask(r, "pallet", pl.put[0]["pose"])[0] is None
    (s,) = pl.route_supports(r.loop).supports  # picked off that very one, whatever the next pick's support is said to be
    assert (s.name, s.role, s.height_m, s.width_m) == ("pallet_support", "pick", 0.1, 0.6)
    face = AT[1] - pl.size[0] / 2  # it lies 2 cm to the side: the front edge is where it was
    assert s.y_m - s.depth_m / 2 == pytest.approx(face) and s.depth_m == pytest.approx(0.5)


def test_a_pallet_further_in_than_its_supports_edge_is_still_gone_for():
    r = full_rig(lift_inputs=inputs())
    pl = r.loop.placement
    stand = {"id": "support-1", "pose": [2.0, 1.0, 0.0], "surface_m": 0.1, "depth_m": 0.5, "width_m": 0.6}
    for further, cut in ((-0.02, 0.0), (0.03, 0.03), (0.09, 0.05)):
        at = [1.75 + further + pl.size[0] / 2, 1.0, 0.0]
        pl.stands, pl.put = [stand], [{"id": "P-S10-2", "pose": at, "surface_m": 0.1}]
        assert ask(r, "pallet", at)[0] is None
        got = pl.route_supports(r.loop)
        for leg, d in (("insert", 0.5 - cut), ("extract", 0.5 - cut), ("transport", 0.5), ("return", 0.5)):  # gone round whole
            (o,) = got.on(leg)
            assert (o.depth_m, o.x_m + o.depth_m / 2, o.width_m) == pytest.approx((d, 2.25, 0.6)), leg


def test_a_support_shorter_than_half_the_pallet_is_one_support():
    r = full_rig(lift_inputs=inputs())
    pl = r.loop.placement
    assert ask(r, "pallet", list(PALLET))[0] is None
    assert ask(r, "drop", AT, surface_m=0.1, support_m=[0.1, 0.4])[0] is None
    pl = carried_over(r)
    assert pl.put[0]["surface_m"] == 0.1 and ask(r, "drop", SPOT, surface_m=0)[0] is None
    assert ask(r, "pallet", pl.put[0]["pose"])[0] is None
    assert [(s.role, s.depth_m) for s in pl.route_supports(r.loop).supports] == [("pick", pytest.approx(0.1))]


def test_put_back_where_it_is_picked_off_is_one_support_for_both():
    r = full_rig(lift_inputs=inputs())
    assert ask(r, "pallet", AT, surface_m=0.1, support_m=[0.5, 0.6])[0] is None
    assert ask(r, "drop", AT, surface_m=0.1, support_m=[0.5, 0.6])[0] is None
    got = r.loop.placement.route_supports(r.loop)
    assert [s.role for s in got.supports] == ["pick+drop"]
    assert {leg: got.on(leg)[0].body_only for leg in ("approach", "insert", "extract", "delivery", "withdraw", "return")} == {
        "approach": False, "insert": True, "extract": True, "delivery": True, "withdraw": True, "return": False}
    assert OthersOnRoute((), (), supports=got).under_load() == ()


def test_the_pallet_put_up_there_is_picked_from_there_and_the_support_stays():
    r = full_rig(lift_inputs=inputs())
    assert ask(r, "pallet", list(PALLET))[0] is None
    assert ask(r, "drop", AT, surface_m=0.1, support_m=[0.5, 0.6])[0] is None
    pl = carried_over(r)
    (put,), (stand,) = pl.put, pl.stands
    assert put["surface_m"] == 0.1 and now_m(r) == 0.0
    assert (stand["surface_m"], stand["depth_m"], stand["width_m"]) == (0.1, 0.5, 0.6)
    assert stand["pose"] == support_pose(AT, pl.size[0], 0.5)  # where the operator put it, not where the truck let go
    # that one to the floor elsewhere: picked from the support, whatever is chosen for the others
    assert ask(r, "drop", SPOT, surface_m=0)[0] is None
    assert ask(r, "pallet", put["pose"])[0] is None and now_m(r) == 0.1
    assert status(r)["placement"]["pick_height"] == {"chosen_m": 0.0, "now_m": 0.1, "max_m": 0.162, "off": None}
    pl = carried_over(r)
    assert pl.stands == [stand] and "surface_m" not in pl.put[0] and len(pl.put) == 1  # empty now, and still in the way
    assert ask(r, "pallet", ELSEWHERE)[0] is None and now_m(r) == 0.0
    rev = pl.rev
    assert pl.request(r.loop, {"item": "support", "id": "none", "pose": None})[0] == "unknown_support"
    assert pl.request(r.loop, {"item": "support", "id": stand["id"], "pose": None})[0] is None
    assert pl.stands == [] and pl.rev == rev + 1


def test_a_support_taken_off_the_map_leaves_its_pallet_on_the_floor():
    """Codex #1004 round 3 P1: placed for the next pick already, and one only standing there."""
    r = full_rig(lift_inputs=inputs())
    assert ask(r, "pallet", list(PALLET))[0] is None and ask(r, "drop", AT, surface_m=0.1)[0] is None
    pl = carried_over(r)
    assert ask(r, "drop", SPOT, surface_m=0)[0] is None and ask(r, "pallet", pl.put[0]["pose"])[0] is None
    serial = pl.pallet["register_serial"]
    assert now_m(r) == 0.1
    assert pl.request(r.loop, {"item": "support", "id": pl.stands[0]["id"], "pose": None})[0] is None
    assert now_m(r) == 0.0 and "surface_m" not in pl.put[0] and pl.pallet["register_serial"] > serial  # confirmed anew
    assert r.loop.raised_lift.plan is None  # a floor job's


def test_a_raised_pick_leaves_its_own_support_and_a_floor_job_over_one_takes_it_off():
    r = full_rig(lift_inputs=inputs())
    assert ask(r, "pallet", list(PALLET), surface_m=0.12)[0] is None and ask(r, "drop", AT)[0] is None
    pl = carried_over(r)
    (stand,) = pl.stands
    assert stand["surface_m"] == 0.12 and stands_on(stand, PALLET, pl.size)
    assert ask(r, "pallet", list(PALLET), surface_m=0)[0] is None  # the support is gone: the operator says the floor
    pl.drop["pose"] = list(SPOT)
    assert carried_over(r).stands == []


def test_the_numbers_of_one_moved_off_its_support_say_the_floor_and_a_refused_one_changes_nothing(monkeypatch):
    """Codex #1004 round 1 P1."""
    r = full_rig(lift_inputs=inputs())
    assert ask(r, "pallet", list(PALLET))[0] is None and ask(r, "drop", AT, surface_m=0.1)[0] is None
    pl = carried_over(r)
    (put,) = pl.put
    was = dict(put)
    nudged = [put["pose"][0], put["pose"][1] + 0.05, put["pose"][2]]
    assert pl.register(r.loop, put["id"], nudged)[0] is None and now_m(r) == 0.1  # still over it
    put.update(was)
    with monkeypatch.context() as m:
        m.setattr(pl, "_height_why", lambda *pairs: "lift_plan:surface_too_high")
        assert pl.register(r.loop, put["id"], ELSEWHERE)[0] == "lift_plan:surface_too_high" and pl.put == [was]
    assert pl.register(r.loop, put["id"], ELSEWHERE)[0] is None and now_m(r) == 0.0 and "surface_m" not in pl.put[0]
    assert pl.register(r.loop, put["id"], was["pose"])[0] is None and now_m(r) == 0.1  # put back up there (round 2)


def test_a_pallet_taken_off_the_forks_by_hand_leaves_its_support_too():
    """Codex #1004 round 1 P2: a raised pick whose carry ended in the field recovery."""
    r = full_rig(lift_inputs=inputs())
    assert ask(r, "pallet", list(PALLET), surface_m=0.12)[0] is None and ask(r, "drop", AT, surface_m=0.1)[0] is None
    r.core.targets.carried(PID)
    r.core.targets.unlocate(PID)
    r.tick(2)
    pl = r.loop.placement
    assert pl.pallet is None and [p["surface_m"] for p in pl.stands] == [0.12] and stands_on(pl.stands[0], PALLET, pl.size)


def test_no_support_goes_without_the_operator_however_many(tmp_path):
    many = [{"id": f"support-{k}", "pose": [50.0 + 2 * k, 0.0, 0.0], "surface_m": 0.1, "depth_m": 0.6, "width_m": 0.8}
            for k in range(1, 61)]
    write_placements(tmp_path, "map-1", {"supports": many})
    r = full_rig(lift_inputs=inputs(), saved=read_placements(tmp_path, "map-1")[0])
    assert ask(r, "pallet", list(PALLET), surface_m=0.12)[0] is None
    assert len(carried_over(r).stands) == 61


def test_heights_supports_and_sizes_come_back_on_the_next_run(tmp_path):
    r = full_rig(lift_inputs=inputs(), writer=PlacementWriter(tmp_path, "map-1"))
    assert ask(r, "pallet", list(PALLET))[0] is None
    assert ask(r, "drop", AT, surface_m=0.1, support_m=[0.5, 0.6])[0] is None
    pl = carried_over(r)
    assert pl.close()
    kept, why = read_placements(tmp_path, "map-1")
    assert why is None and kept["drop_surface_m"] == 0.1 and kept["support_sizes"] == {"drop": [0.5, 0.6]}
    again = full_rig(lift_inputs=inputs(), saved=kept)
    again.loop.placement.restore(again.loop)
    pl2 = again.loop.placement
    assert (pl2.drop_m, pl2.stands, pl2.put, pl2.support_size) == (0.1, pl.stands, pl.put, pl.support_size)
    assert ask(again, "pallet", pl.put[0]["pose"])[0] is None and now_m(again) == 0.1


def test_a_drop_height_this_run_cannot_do_takes_its_spot_with_it(monkeypatch):
    monkeypatch.setattr(rlp, "RAISED_DROP", False)
    saved = {"drop": {"id": DROP, "support": "drop_support", "pose": AT}, "drop_surface_m": 0.1,
             "pallet": {"id": PID, "kind": "epal6", "support": "pallet_support", "pose": SPOT}}
    r = placed(op_rig(), lift_inputs=inputs(), saved=saved)
    r.loop.placement.restore(r.loop)
    r.tick(2)
    st = status(r)["placement"]
    assert st["drop"] is None and st["pallet"]["pose"] == SPOT and st["drop_height"]["chosen_m"] == 0.0
    assert "placements_height_unusable" in [w["kind"] for w in status(r)["warnings"]]


def test_the_supports_front_edge_is_in_line_with_the_face_the_forks_go_in_by():
    x, y, yaw = support_pose([1.0, 2.0, math.pi / 2], 0.3, 0.5)
    assert (x, y - 0.25) == pytest.approx((1.0, 2.0 - 0.15)) and yaw == math.pi / 2


@pytest.mark.parametrize("bad", [{"supports": [{"id": "support-1", "pose": AT, "surface_m": 0.0, "depth_m": 1.0, "width_m": 1.0}]},
                                 {"supports": [{"id": "support-1", "pose": AT, "surface_m": 0.1}]}, {"drop_surface_m": -1.0},
                                 {"support_sizes": {"drop": [0.5]}}])
def test_a_broken_record_is_not_written(tmp_path, bad):
    with pytest.raises(ValueError):
        write_placements(tmp_path, "map-1", bad)


@pytest.mark.parametrize("msg, ok", [
    ({"item": "drop", "surface_m": 0.1, "support_m": [0.5, 0.6]}, True), ({"item": "drop", "support_m": [0.5]}, False),
    ({"item": "drop", "support_m": [0.5, 9.0]}, False), ({"item": "drop", "support_m": None}, False),
    ({"item": "support", "pose": None}, True), ({"item": "support"}, False),
    ({"item": "support", "pose": None, "surface_m": 0.1}, False)])
def test_what_a_request_may_say(msg, ok):
    assert _real_payload_ok("place", {"id": "x", "pose": AT, **msg}) is ok


def test_how_far_a_pallet_put_down_there_sticks_out_over_its_support():
    r = placed(op_rig(), lift_inputs=inputs())
    assert place(r, "drop", AT)["t"] == "ack"
    pl = r.loop.placement
    assert pl.drop_overhang_m(AT) is None  # the floor
    depth, width = pl.size
    assert place(r, "drop", AT, surface_m=0.1, support_m=[depth, width + 0.1])["t"] == "ack"
    assert pl.drop_overhang_m(AT) == pytest.approx(0.0, abs=1e-9)
    assert pl.drop_overhang_m([AT[0] + 0.03, AT[1], AT[2]]) == pytest.approx(0.0, abs=1e-9)  # sideways, inside its width
    assert pl.drop_overhang_m([AT[0], AT[1] + 0.08, AT[2]]) == pytest.approx(0.08)


def test_a_job_raised_only_at_its_drop_starts_as_a_floor_one():
    r = placed(op_rig(), lift_inputs=inputs())
    assert place(r, "pallet", SPOT)["t"] == "ack" and place(r, "drop", AT, surface_m=0.1)["t"] == "ack"
    r.tick(2)
    assert r.core._raised_plan() is not None and r.loop._raised_pick() is False  # noqa: SLF001
    r.loop.depth_source = object()
    assert r.loop._raised_start() is False and r.loop._start_bypass() == []  # noqa: SLF001


def test_a_step_of_the_forks_goes_with_the_question_it_was_drawn_on():
    for verdict, ok in (("lift_down", True), ("lift_up", True), ("lift", False)):
        assert _real_payload_ok("operator_answer", {"kind": "settled", "serial": 3, "verdict": verdict}) is ok


@pytest.mark.parametrize("raised", [False, True])
def test_the_platforms_drawn_on_the_map_are_gone_round(tmp_path, monkeypatch, raised):
    """What the page draws counts from the next plan on, whether or not a pallet may be put on one."""
    monkeypatch.setattr(rlp, "RAISED_DROP", raised)
    r = full_rig(lift_inputs=inputs())
    pl = r.loop.placement
    pl.platforms = lambda: site_platforms.read_platforms(tmp_path, "m1")
    assert ask(r, "pallet", list(PALLET))[0] is None and pl.route_supports(r.loop) is None
    site_platforms.put(tmp_path, "m1", {"id": "platform-1", "pose": [2.0, 1.0, 0.3], "surface_m": 0.1, "depth_m": 0.5,
                                        "width_m": 0.6})
    (s,) = pl.route_supports(r.loop).supports
    assert (s.name, s.role, s.height_m, s.depth_m, s.width_m) == ("platform-1", "left", 0.1, 0.5, 0.6)
    assert (s.x_m, s.y_m, s.yaw_rad) == (2.0, 1.0, 0.3)
    assert not any(o.body_only for leg in ("approach", "transport", "return") for o in pl.route_supports(r.loop).on(leg))
    if raised:  # the job's own support stands where one was drawn: one thing, the job's
        assert ask(r, "drop", AT, surface_m=0.1, support_m=[0.5, 0.6])[0] is None
        site_platforms.put(tmp_path, "m1", {"id": "platform-1", "pose": support_pose(AT, pl.size[0], 0.5), "surface_m": 0.1,
                                            "depth_m": 0.5, "width_m": 0.6})
        assert [s.role for s in pl.route_supports(r.loop).supports] == ["drop"]
        assert ask(r, "drop", None)[0] is None
    site_platforms.remove(tmp_path, "m1", "platform-1")
    assert pl.route_supports(r.loop) is None


def test_platforms_that_cannot_be_read_are_told_once_and_nothing_stops():
    r = full_rig(lift_inputs=inputs())
    pl = r.loop.placement
    pl.platforms = lambda: ([], "platforms_unreadable:broken")
    assert ask(r, "pallet", list(PALLET))[0] is None
    r.tick(3)
    assert pl.route_supports(r.loop) is None
    assert [w["kind"] for w in status(r)["warnings"]].count("platforms_unreadable") == 1


def test_a_job_on_a_drawn_platform_goes_by_it_as_drawn(tmp_path, monkeypatch):
    """Codex 2026-12-25: the job's own support, no wider than its pallet, stood for a wider drawn one, and a way ran
    over what sticks out."""
    monkeypatch.setattr(rlp, "RAISED_DROP", True)
    r = full_rig(lift_inputs=inputs())
    pl = r.loop.placement
    pl.platforms = lambda: site_platforms.read_platforms(tmp_path, "m1")
    assert ask(r, "pallet", list(PALLET))[0] is None
    assert ask(r, "drop", AT, surface_m=0.1, support_m=[0.5, 0.6])[0] is None
    site_platforms.put(tmp_path, "m1", {"id": "wide", "pose": support_pose(AT, pl.size[0], 0.7), "surface_m": 0.1,
                                        "depth_m": 0.7, "width_m": 1.8})
    (s,) = pl.route_supports(r.loop).supports
    assert (s.role, s.depth_m, s.width_m, s.height_m) == ("drop", 0.7, 1.8, 0.1)
    assert [s.x_m, s.y_m, s.yaw_rad] == pytest.approx(support_pose(AT, pl.size[0], 0.7))


def test_the_drawn_platforms_file_is_looked_at_once_a_second_and_a_broken_one_keeps_the_last(tmp_path, monkeypatch):
    from forklift_core.live import real_placement

    reads, read, now = [], site_platforms.read_platforms, [0.0]
    monkeypatch.setattr(site_platforms, "read_platforms", lambda *a: reads.append(1) or read(*a))
    drawn = real_placement.DrawnPlatforms(tmp_path, "m1", clock=lambda: now[0])

    def later():
        now[0] += 1.0
        return drawn()
    assert drawn() == ([], None) and later() == ([], None)
    row = {"id": "a", "pose": [1.0, 0.0, 0.0], "surface_m": 0.1, "depth_m": 0.5, "width_m": 0.6}
    site_platforms.put(tmp_path, "m1", row)
    before = len(reads)
    assert drawn() == ([], None) and len(reads) == before  # not before the second is over
    assert later() == ([row], None) and later() == ([row], None) and len(reads) == before + 1
    path = site_platforms.platforms_path(tmp_path, "m1")
    good = path.read_bytes()
    path.write_bytes(b"{")
    got, why = later()
    assert got == [row] and why.startswith("platforms_unreadable")
    path.write_bytes(good)
    assert later() == ([row], None)
    site_platforms.put(tmp_path, "m1", {**row, "surface_m": 0.2})
    assert later()[0][0]["surface_m"] == 0.2


FAR_UNSEEN = {"id": "board", "pose": [2.0, 1.0, 0.0], "surface_m": 0.03, "depth_m": 0.8, "width_m": 0.8, "unseen": ["back"]}


def test_a_way_keeps_off_what_may_go_on_past_a_side_nobody_saw(tmp_path):
    """As a map drive does (goto_drive.map_for), by the same rule; what is touched is still the size measured."""
    r = full_rig(lift_inputs=inputs())
    pl = r.loop.placement
    pl.platforms = lambda: site_platforms.read_platforms(tmp_path, "m1")
    site_platforms.put(tmp_path, "m1", FAR_UNSEEN)
    assert ask(r, "pallet", list(PALLET))[0] is None
    got = pl.route_supports(r.loop)
    assert [got.on(leg)[0].unseen for leg in ("insert", "extract", "delivery", "withdraw")] == [()] * 4
    for leg in ("approach", "transport", "return"):
        (o,) = got.on(leg)
        assert (o.rectangle.x_m, o.rectangle.length_m, o.rectangle.width_m) == (2.0, 0.8, 0.8)
        room = may_go_on([o], Pose2D(-5.0, 0.0, 0.0), Footprint(0.4, 0.2, 0.25))["board"]
        assert (room.x_m, room.y_m, room.length_m, room.width_m) == pytest.approx((2.4, 1.0, 1.6, 0.8))
    r.tick(3)
    assert pl.route_supports(r.loop) == got  # the screen's check of the way begins anew with every other one
    site_platforms.put(tmp_path, "m1", {**FAR_UNSEEN, "kept_off": True})  # while a scan goes on its size holds it already
    (o,) = pl.route_supports(r.loop).on("approach")
    assert o.unseen == () and o.rectangle.length_m == 0.8


@pytest.mark.parametrize("turn, front, others", [(0.0, "front", {"back", "left", "right"}), (math.pi / 2, "right", {"front", "back", "left"}),
                                                 (math.pi, "back", {"front", "left", "right"}), (-math.pi / 2, "left", {"front", "back", "right"})])
def test_the_side_the_jobs_own_pallet_is_come_to_from_is_never_shut(tmp_path, turn, front, others):
    """The truck goes in there: that side stays where it was measured, seen or not, and the other three keep their room."""
    r = full_rig(lift_inputs=inputs())
    pl = r.loop.placement
    pl.platforms = lambda: site_platforms.read_platforms(tmp_path, "m1")
    site_platforms.put(tmp_path, "m1", {**FAR_UNSEEN, "pose": [*AT[:2], AT[2] - turn], "unseen": list(site_platforms.SIDES)})
    assert ask(r, "pallet", list(PALLET))[0] is None and ask(r, "drop", AT, surface_m=0.03)[0] is None
    (o,) = pl.route_supports(r.loop).on("approach")
    assert set(o.unseen) == others and front not in o.unseen


def test_put_down_on_the_very_one_it_is_picked_off_both_sides_stay_open(tmp_path):
    r = full_rig(lift_inputs=inputs())
    pl = r.loop.placement
    pl.platforms = lambda: site_platforms.read_platforms(tmp_path, "m1")
    site_platforms.put(tmp_path, "m1", {**FAR_UNSEEN, "pose": [*PALLET], "unseen": list(site_platforms.SIDES)})
    assert ask(r, "pallet", list(PALLET), surface_m=0.03)[0] is None
    assert ask(r, "drop", [*PALLET[:2], PALLET[2] + math.pi / 2], surface_m=0.03)[0] is None
    (o,) = pl.route_supports(r.loop).on("approach")
    assert set(o.unseen) == {"back", "left"}
