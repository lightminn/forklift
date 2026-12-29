"""The height the next pallet is picked from, chosen while the run goes on (docs/plans/2026-12-17-map-placement.md D9):
the chosen height, this pick's own (the floor for a pallet put down earlier), and all that hangs on it changed whole."""

from types import SimpleNamespace

import pytest

from forklift_core.live import real_lift_plan as rlp
from forklift_core.live import real_run as rr
from forklift_core.live.site_placements import PlacementWriter, read_placements, write_placements

from real_loop_rig import PALLET
from test_real_loop_recognition import PID
from test_real_loop_u3b2 import rig as op_rig
from test_real_loop_withdrawn_close import run_until
from test_real_placement import DROP, ELSEWHERE, SPOT, carry, confirm_placed, full_rig, place, placed, status

C11 = {"hold": [{"raised_cm": 24.5, "state_lift_m": 0.245}]}
PUT = {"id": "P-S10-2", "pose": [2.0, 1.0, 0.0]}
ON_PUT = [2.05, 1.0, 0.0]


def inputs(**kw):
    """The bundled chassis and pallet: blades 0.0275-0.0525, stroke 0.25, entry height 0.065."""
    return rlp.LiftInputs(**{"blades": (0.0275, 0.0525), "blades_xy": ((0.3, 0.7, 0.05, 0.1), (0.3, 0.7, -0.1, -0.05)),
                             "travel_max_m": 0.25, "entry_height_m": 0.065, "base_carry_m": 0.08, "lift_rate_mps": 0.02, **kw})


def request(r, pose, **kw):
    return r.loop.placement.request(r.loop, {"item": "pallet", "id": PID, "pose": pose, **kw})


def now_m(r):
    plan = r.core._raised_plan()  # noqa: SLF001
    return 0.0 if plan is None else plan.pick_m


# --- the choice -----------------------------------------------------------------------------------------------------
def test_a_height_chosen_with_the_spot_changes_all_that_hangs_on_it():
    r = placed(op_rig(), lift_inputs=inputs())
    r.loop.operator_load = {"lift_target_m": 0.08, "load_kg": 3.0}
    asked = []
    r.loop.mission_budget_of = lambda pallet, drop: asked.append(now_m(r)) or 100.0
    assert place(r, "pallet", SPOT)["t"] == "ack" and now_m(r) == 0.0
    serial = status(r)["placement"]["pallet"]["register_serial"]
    assert confirm_placed(r)["t"] == "ack"
    assert place(r, "pallet", SPOT, surface_m=0.12)["t"] == "ack"
    st = status(r)["placement"]
    assert (st["pick_height"]["chosen_m"], st["pick_height"]["now_m"], now_m(r)) == (0.12, 0.12, 0.12)
    assert st["supports"][0]["surface_m"] == 0.12 and st["supports"][0]["label"] == "받침 12 cm"
    assert r.loop.raised_lift.plan is r.core.options.lift_plan and len(r.loop.raised_lift.blades_xy) == 2
    assert r.loop.operator_load == {"lift_target_m": 0.08, "load_kg": 3.0, "pick_surface_m": 0.12,
                                    "carry_m": r.core.options.lift_plan.carry_command_m}
    assert st["pallet"]["register_serial"] > serial and r.loop.operator_start.voided == "placed" and asked[-1] == 0.12
    assert "d5_pocket" in st["start_bypass"]
    assert place(r, "pallet", SPOT, surface_m=0)["t"] == "ack"
    assert now_m(r) == 0.0 and r.loop.operator_load == {"lift_target_m": 0.08, "load_kg": 3.0} and asked[-1] == 0.0


def test_the_height_can_be_chosen_before_a_spot_and_stays_for_the_next():
    r = placed(op_rig(), lift_inputs=inputs())
    assert place(r, "pallet", None, surface_m=0.1)["t"] == "ack"
    assert status(r)["placement"]["pallet"] is None and status(r)["placement"]["pick_height"]["chosen_m"] == 0.1
    assert place(r, "pallet", SPOT)["t"] == "ack" and now_m(r) == 0.1


@pytest.mark.parametrize("given, height, why", [
    ({}, 0.20, "lift_plan:surface_too_high"), ({"check_c11": True}, 0.1, "precondition:C11:lift:carry_unproven")])
def test_a_height_that_cannot_be_had_leaves_all_as_it_was(given, height, why):
    r = placed(op_rig(), lift_inputs=inputs(**given))
    assert place(r, "pallet", SPOT)["t"] == "ack"
    before = status(r)["placement"]
    assert place(r, "pallet", list(PALLET), surface_m=height)["reason"] == why
    after = status(r)["placement"]
    assert (after["rev"], after["pallet"]) == (before["rev"], before["pallet"]) and now_m(r) == 0.0
    assert after["pick_height"] == before["pick_height"]


def test_the_highest_there_is_is_the_highest_taken():
    free, unproven, proven = inputs(), inputs(check_c11=True), inputs(check_c11=True, c11_lift=C11)
    assert free.max_pick_m() == 0.162 and unproven.max_pick_m() == 0.0 and proven.max_pick_m() == 0.162
    free.lift_for(0.162)
    with pytest.raises(rlp.RealLiftRefused):
        free.lift_for(0.163)
    low = inputs(check_c11=True, c11_lift={"hold": [{"raised_cm": 18.0, "state_lift_m": 0.18}]})
    top = low.max_pick_m()
    assert 0.0 < top < 0.162 and low.lift_for(top).plan.carry_command_m <= 0.18 + 1e-9


def test_a_run_without_the_inputs_says_so_and_goes_on_from_the_floor():
    r = placed(op_rig(), lift_off="KeyError:'lift'")
    assert status(r)["placement"]["pick_height"] == {"chosen_m": 0.0, "now_m": 0.0, "max_m": 0.0, "off": "KeyError:'lift'"}
    assert place(r, "pallet", SPOT, surface_m=0.1)["reason"] == "lift_height_off"
    assert place(r, "pallet", SPOT, surface_m=0.0)["t"] == "ack"


def test_the_drop_has_a_height_of_its_own_unless_raised_drops_are_off(monkeypatch):
    r = placed(op_rig(), lift_inputs=inputs())
    assert place(r, "drop", [3.8, -1.0, 0.0], surface_m=0.1)["t"] == "ack"
    assert status(r)["placement"]["drop_height"]["chosen_m"] == 0.1
    assert place(r, "drop", [3.8, -1.0, 0.0], surface_m=0)["t"] == "ack"
    monkeypatch.setattr(rlp, "RAISED_DROP", False)
    r = placed(op_rig(), lift_inputs=inputs())
    assert place(r, "drop", [3.8, -1.0, 0.0], surface_m=0.1)["reason"] == "unsupported"
    assert place(r, "drop", [3.8, -1.0, 0.0], surface_m=0)["t"] == "ack"


# --- one mission after another ----------------------------------------------------------------------------------------
def test_the_height_is_the_next_pallets_and_never_the_running_ones():
    r = full_rig(lift_inputs=inputs())
    assert request(r, list(PALLET))[0] is None
    r.tick(30)
    r.say("mission_submit", pallet_id=PID, destination_id=DROP, targets_revision=r.core.targets.revision)
    run_until(r, lambda rec: r.core.ms.phase == "lift")
    plan, lift = r.core._raised_plan(), r.loop.raised_lift  # noqa: SLF001
    assert request(r, ELSEWHERE, surface_m=0.12) == ("mission_active", {})
    assert r.core._raised_plan() is plan and r.loop.raised_lift is lift and r.loop.placement.chosen == 0.0
    run_until(r, lambda rec: len(r.loop.session.results) == 1)
    assert r.loop.session.results[0]["reason"] == "complete"
    r.tick(5)
    assert request(r, ELSEWHERE, surface_m=0.12)[0] is None and now_m(r) == 0.12


def test_one_put_down_earlier_is_picked_off_the_floor_whatever_is_chosen_with_it():
    """Codex PR-7 round 1 P1-1: on a run begun on the floor too, and in one request with the height."""
    r = full_rig(saved={"put_down": [dict(PUT)]}, lift_inputs=inputs())
    r.loop.operator_load = {"load_kg": 3.0}
    asked = []
    r.loop.mission_budget_of = lambda pallet, drop: asked.append(now_m(r)) or 100.0
    assert request(r, ON_PUT, surface_m=0.12)[0] is None
    r.tick(3)
    view = status(r)["placement"]
    assert now_m(r) == 0.0 and (view["pick_height"]["chosen_m"], view["pick_height"]["now_m"]) == (0.12, 0.0)
    assert asked[-1] == 0.0  # P2-4: the margin is this pick's
    assert request(r, ELSEWHERE)[0] is None and now_m(r) == 0.12 and asked[-1] == 0.12


def test_the_numbers_of_one_put_down_place_it_as_the_next_pick():
    """P1-2: registered under its own name it would have been picked by another pallet's raised plan."""
    r = full_rig(saved={"put_down": [dict(PUT)]}, lift_inputs=inputs())
    assert request(r, ELSEWHERE, surface_m=0.12)[0] is None and now_m(r) == 0.12
    r.tick(3)
    why, _ = r.loop._real_request("pallet_register", {"pallet_id": PUT["id"], "pose": ON_PUT}, r.now)  # noqa: SLF001
    assert why is None and now_m(r) == 0.0 and r.loop.placement.pallet["pose"] == ON_PUT
    assert r.loop.registration_stage(PID) == "A" and r.loop.registration_stage(PUT["id"]) is None


def test_the_numbers_of_one_put_down_say_where_it_stands_now():
    """Codex PR-7 round 2 P1-2 and P2-1: moved by hand past half its width it is that one still, and its name is known
    before the list has it."""
    r = full_rig(saved={"put_down": [dict(PUT)]}, lift_inputs=inputs())
    assert request(r, None, surface_m=0.12)[0] is None
    r.core.targets.pallets.pop(PUT["id"], None)  # as right after the delivery: the list says it under the run's own name
    moved = [2.0, 1.45, 0.0]
    why, _ = r.loop._real_request("pallet_register", {"pallet_id": PUT["id"], "pose": moved}, r.now)  # noqa: SLF001
    assert why is None and now_m(r) == 0.0
    assert r.loop.placement.put[0]["pose"] == moved and r.loop.placement.under == {PUT["id"]: "pallet"}


def test_taking_one_put_down_away_with_a_height_changes_nothing():
    r = full_rig(saved={"put_down": [dict(PUT)]}, lift_inputs=inputs())
    assert request(r, ON_PUT, surface_m=0.12)[0] is None
    why = r.loop.placement.request(r.loop, {"item": "pallet", "id": PUT["id"], "pose": None, "surface_m": 0.2})[0]
    assert why == "unsupported" and len(r.loop.placement.put) == 1 and now_m(r) == 0.0


def test_another_height_at_the_same_spot_is_another_revision_of_the_list():
    """Round 2 P2-3: a HIL start and submit name the list's revision only."""
    r = placed(op_rig(), lift_inputs=inputs())
    assert place(r, "pallet", SPOT)["t"] == "ack"
    was = int(r.core.targets.revision)
    ack = place(r, "pallet", SPOT, surface_m=0.12)
    assert ack["targets_revision"] > was and r.loop.registration_revision() == int(r.core.targets.revision)


def test_the_camera_does_not_make_the_placed_one_a_raised_one(monkeypatch):
    """Round 2 P2-4: placed on one put down earlier and seen a little off it, it is picked off the floor as placed."""
    r = full_rig(saved={"put_down": [dict(PUT)]}, lift_inputs=inputs())
    assert request(r, ON_PUT, surface_m=0.12)[0] is None and now_m(r) == 0.0
    monkeypatch.setattr(r.loop.placement, "_camera_pose", lambda loop: [2.0, 1.6, 0.0])
    r.loop.placement._synced = None  # noqa: SLF001
    r.loop.placement._sync_put(r.loop)  # noqa: SLF001
    assert r.loop.placement.under[PUT["id"]] == "gone" and now_m(r) == 0.0  # read where the two would overlap: it is that one


def test_taking_the_one_put_down_off_the_map_asks_for_the_start_again():
    """P2-3: the placed pallet was that one, on the floor; without it, it stands at the chosen height."""
    r = placed(op_rig(), lift_inputs=inputs(), saved={"put_down": [dict(PUT)]})
    assert place(r, "pallet", ON_PUT, surface_m=0.12)["t"] == "ack" and now_m(r) == 0.0
    assert confirm_placed(r)["t"] == "ack"
    serial = status(r)["placement"]["pallet"]["register_serial"]
    assert r.loop.placement.request(r.loop, {"item": "pallet", "id": PUT["id"], "pose": None})[0] is None
    assert now_m(r) == 0.12 and r.loop._register_region["register_serial"] > serial  # noqa: SLF001
    assert status(r)["placement"]["pallet"]["register_serial"] > serial and r.loop.operator_start.voided


def test_the_record_says_this_picks_height_not_the_chosen_one():
    r = placed(op_rig(), lift_inputs=inputs(), saved={"put_down": [dict(PUT)]})
    rows = []
    r.loop.events = rows.append
    assert place(r, "pallet", ON_PUT, surface_m=0.12)["t"] == "ack"
    r.tick(2)
    assert not [e for e in rows if e.get("t") == "lift_plan" or e.get("kind") == "raised_surface_real"]
    assert r.loop.placement.request(r.loop, {"item": "pallet", "id": PUT["id"], "pose": None})[0] is None
    r.tick(2)
    assert [e["pick_m"] for e in rows if e.get("t") == "lift_plan" or e.get("kind") == "raised_surface_real"] == [0.12, 0.12]


def test_each_height_has_its_warning_and_its_record_row():
    r = placed(op_rig(), lift_inputs=inputs())
    rows = []
    r.loop.events = rows.append
    for h in (0.12, 0.08, 0.0):
        assert place(r, "pallet", SPOT, surface_m=h)["t"] == "ack"
        r.tick(2)
    assert [e["pick_m"] for e in rows if e.get("t") == "lift_plan"] == [0.12, 0.08, 0.0]
    assert [e["pick_m"] for e in rows if e.get("kind") == "raised_surface_real"] == [0.12, 0.08]


# --- the next run -----------------------------------------------------------------------------------------------------
def test_the_height_comes_back_with_the_spot(tmp_path):
    r = placed(op_rig(), lift_inputs=inputs(), writer=PlacementWriter(tmp_path, "map-1"))
    assert place(r, "pallet", SPOT, surface_m=0.12)["t"] == "ack" and r.loop.placement.close()
    kept = read_placements(tmp_path, "map-1")[0]
    assert kept["pick_surface_m"] == 0.12
    again = placed(op_rig(), lift_inputs=inputs(), saved=kept)
    again.loop.placement.restore(again.loop)
    again.tick(2)
    assert now_m(again) == 0.12 and status(again)["placement"]["pallet"]["restored"]


def test_a_height_this_run_cannot_pick_from_takes_the_spot_with_it(tmp_path):
    """P2-5: the settings' own spot does not come back in its place, the file follows, and the rest stays."""
    saved = {"pallet": {"id": PID, "kind": "epal6", "support": "pallet_support", "pose": SPOT}, "pick_surface_m": 0.2,
             "drop": {"id": DROP, "support": "drop_support", "pose": [3.8, -1.0, 0.0]}, "put_down": [dict(PUT)]}
    write_placements(tmp_path, "map-1", saved)
    saved, why = read_placements(tmp_path, "map-1")
    assert why is None
    r = placed(op_rig(), lift_inputs=inputs(), saved=saved, site_pose=tuple(PALLET), writer=PlacementWriter(tmp_path, "map-1"))
    r.loop.placement.restore(r.loop)
    r.tick(2)
    st = status(r)["placement"]
    assert st["pallet"] is None and st["drop"]["pose"] == [3.8, -1.0, 0.0] and len(st["put_down"]) == 1 and now_m(r) == 0.0
    assert "placements_height_unusable" in [w["kind"] for w in status(r)["warnings"]]
    assert place(r, "drop", [3.7, -1.0, 0.0])["t"] == "ack" and r.loop.placement.close()
    kept = read_placements(tmp_path, "map-1")[0]
    assert kept["pallet"] is None and "pick_surface_m" not in kept and len(kept["put_down"]) == 1


def test_a_height_it_cannot_pick_from_leaves_no_spot_though_none_was_written():
    r = placed(op_rig(), lift_inputs=inputs(), saved={"pick_surface_m": 0.2}, site_pose=tuple(PALLET))
    r.loop.placement.restore(r.loop)
    assert r.loop.placement.pallet is None and r.loop.placement._kept["pallet"] is None  # noqa: SLF001


@pytest.mark.parametrize("height", [-0.1, True, float("nan"), "0.1", 1000.0])
def test_no_height_is_no_request(height):
    r = placed(op_rig(), lift_inputs=inputs())
    assert place(r, "pallet", SPOT, surface_m=height)["t"] != "ack" and now_m(r) == 0.0


# --- the assembly -----------------------------------------------------------------------------------------------------
def test_the_runs_inputs_make_the_same_plan_as_a_raised_job():
    from test_real_run_raised import SETTINGS, URDF, VEHICLE, cfg

    at_start = rr.raised_lift(cfg(0.13), URDF, VEHICLE, SETTINGS)
    chosen = rr.lift_inputs(URDF, VEHICLE, SETTINGS).lift_for(0.13)
    assert chosen == at_start and chosen.record["measurements_sha256"]
    import yaml

    raw = yaml.safe_load(VEHICLE.read_bytes())
    raw["lift"]["travel_m"]["value"][1] = 0.2  # the bytes the run is bound to, not the path as it is now
    assert rr.lift_inputs(URDF, VEHICLE, SETTINGS, vehicle_raw=yaml.safe_dump(raw).encode()).travel_max_m == 0.2
    prep = SimpleNamespace(lift=rlp.RealLift(), data={"lift_target_m": 0.20, "lift_rate_mps": 0.06})
    assert rr.raised_extra_s(prep) == 0.0
    assert rr.raised_extra_s(prep, chosen.plan) == pytest.approx((0.13 + 2 * 0.04) / rlp.BOARD_LIFT_RATE_MPS)
    assert rr.raised_extra_s(SimpleNamespace(lift=chosen, data={}), None) == 0.0
