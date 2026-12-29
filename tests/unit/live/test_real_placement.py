"""The operator's placement on the real loop (docs/plans/2026-12-17-map-placement.md D1-D3, D6): ``place`` is the
registration, the drop moves the planning destination, what was seen at the old spot goes in the same tick, and the file
brings it back on the next run."""

import math
from types import SimpleNamespace

import pytest

from forklift_core.live.real_placement import MapPlacement
from forklift_core.live.site_placements import PlacementWriter, read_placements, write_placements
from forklift_core.mission.targets import Pose

from real_loop_rig import PALLET, Rig
from test_real_loop_console import ask
from test_real_loop_recognition import PID, candidate, rig as rec_rig
from test_real_loop_u3b2 import bypass_d5, rig as op_rig, still
from test_real_loop_withdrawn_close import run_until

DROP = "D-S10"
SPOT = [PALLET[0] + 0.5, PALLET[1] + 0.4, 0.3]


def placed(r, **kw):
    site = kw.pop("site_pose", None)
    r.loop.placement = MapPlacement(pallet_id=PID, drop_id=DROP, kind="epal6", size=(0.6, 0.8), drop_surface_m=0.0,
                                    drop_pose=tuple(vars(r.core.targets.destinations[DROP]).values()), site_pose=site,
                                    **{"pick_surface_m": 0.0, **kw})
    return r


def place(r, item, pose, **fields):
    return ask(r, "place", item=item, id=PID if item == "pallet" else DROP, pose=pose, **fields)[0]


def status(r):
    return r.loop.real_status(r.now)


def confirm_placed(r):
    """The page's start press, its first half: what the status shows now."""
    st = status(r)
    return ask(r, "operator_start", pallet_id=PID, targets_revision=st["targets_revision"],
               register_serial=st["placement"]["pallet"]["register_serial"], still_serial=still(r))[0]


# --- the request ----------------------------------------------------------------------------------------------------
def test_a_run_without_a_placement_takes_none_and_shows_none():
    r = op_rig()
    assert place(r, "pallet", SPOT)["reason"] == "unsupported"
    assert status(r)["placement"] is None and status(r)["map"] is None


def test_placing_the_pallet_is_its_registration():
    r = placed(op_rig())
    assert status(r)["placement"]["pallet"] is None
    reply = place(r, "pallet", SPOT, kind="epal6", support="pallet_support")
    st = status(r)
    assert reply["t"] == "ack" and reply["placement_rev"] == st["placement"]["rev"] == 1
    assert st["placement"]["pallet"]["pose"] == pytest.approx(SPOT)
    assert st["placement"]["pallet"]["register_serial"] == reply["register_serial"] == st["register_region"]["register_serial"]
    assert r.core.targets.pallets[PID].pose == Pose(*SPOT) and r.core.targets.pallets[PID].basis == "operator_input"
    assert r.loop.check_pallet_pose == pytest.approx(tuple(SPOT))  # D6: the reference pose from now on
    r.tick(30)
    assert confirm_placed(r)["t"] == "ack"
    again = place(r, "pallet", SPOT)  # the very same spot: another pallet may stand there now
    assert again["register_serial"] > reply["register_serial"] and again["placement_rev"] == 2
    assert status(r)["operator_start_binding"] is None


def test_the_numbers_go_the_same_way_as_the_map():
    r = placed(op_rig())
    reply, _ = ask(r, "pallet_register", pallet_id=PID, pose=SPOT)
    assert reply["t"] == "ack" and status(r)["placement"]["pallet"]["pose"] == pytest.approx(SPOT)


def test_a_moved_drop_keeps_the_registration_and_ends_the_confirmation():
    r = placed(op_rig())
    place(r, "pallet", SPOT)
    r.tick(30)
    serial = status(r)["placement"]["pallet"]["register_serial"]
    assert confirm_placed(r)["t"] == "ack"
    assert place(r, "drop", [4.0, 1.0, 1.0])["t"] == "ack"
    st = status(r)
    assert r.core.targets.destinations[DROP] == Pose(4.0, 1.0, 1.0)
    assert st["operator_start_binding"] is None and st["register_region"]["register_serial"] == serial
    assert st["register_region"]["targets_revision"] == st["targets_revision"]
    assert confirm_placed(r)["t"] == "ack"  # the same registration, seen again


def test_a_mission_goes_for_what_was_placed():
    r = placed(op_rig())
    place(r, "drop", [4.0, 1.0, 1.0])
    place(r, "pallet", SPOT)
    bypass_d5(r)
    r.tick(30)
    assert status(r)["placement"]["start_bypass"] == []
    assert confirm_placed(r)["t"] == "ack"
    r.serial = status(r)["placement"]["pallet"]["register_serial"]
    reply, _ = ask(r, "mission_submit", pallet_id=PID, destination_id=DROP, targets_revision=r.core.targets.revision)
    assert reply["t"] == "ack", reply
    r.tick(3)
    assert r.loop.frozen is not None and r.loop.frozen.pose == pytest.approx(tuple(SPOT))
    assert r.loop.frozen.destination == pytest.approx((4.0, 1.0, 1.0))
    assert not [w for w in r.loop.warnings if w["kind"] == "case_a_placement"]  # the placed pose is the reference
    assert place(r, "pallet", None)["reason"] == "mission_active"


def test_a_start_without_the_camera_names_the_bypass_it_needs():
    r = placed(op_rig())
    place(r, "pallet", SPOT)
    assert status(r)["placement"]["start_bypass"] == ["d5_pocket"]
    seen = placed(op_rig(no_depth=False))
    place(seen, "pallet", SPOT)
    assert status(seen)["placement"]["start_bypass"] == []


def test_taken_off_the_map_neither_can_be_started():
    r = placed(op_rig())
    place(r, "pallet", SPOT)
    r.tick(30)
    old = {"pallet_id": PID, "targets_revision": r.core.targets.revision,
           "register_serial": status(r)["placement"]["pallet"]["register_serial"], "still_serial": still(r)}
    assert place(r, "pallet", None)["t"] == "ack"
    st = status(r)
    assert st["placement"]["pallet"] is None and st["register_region"] is None
    assert ask(r, "operator_start", **old)[0]["reason"] == "pallet_not_registered"
    assert r.core.targets.check_submit(PID, DROP, r.core.targets.revision) == "invalid"
    place(r, "pallet", SPOT)
    assert r.core.targets.check_submit(PID, DROP, r.core.targets.revision) is None
    place(r, "drop", None)
    assert status(r)["placement"]["drop"] is None
    assert r.core.targets.check_submit(PID, DROP, r.core.targets.revision) == "invalid"


@pytest.mark.parametrize("fields, why", [
    ({"item": "pallet", "id": "other", "pose": SPOT}, "unknown_pallet"),
    ({"item": "drop", "id": "other", "pose": SPOT}, "unknown_destination"),
    ({"item": "pallet", "id": PID, "pose": SPOT, "kind": "t11_06"}, "unsupported"),
    ({"item": "drop", "id": DROP, "pose": SPOT, "support": "pallet_support"}, "unsupported"),
])
def test_what_this_run_cannot_place_changes_nothing(fields, why):
    r = placed(op_rig())
    rev = r.core.targets.revision
    assert ask(r, "place", **fields)[0]["reason"] == why
    assert status(r)["placement"]["rev"] == 0 and r.core.targets.revision == rev


# --- the camera -----------------------------------------------------------------------------------------------------
class PlacedRanges:
    """The rig's fake range with the two calls a placement makes."""

    def __init__(self, ranges):
        self.inner, self.calls = ranges, []

    def recognition_range(self, pallet_id):
        return self.inner.recognition_range(pallet_id)

    def place(self, pallet_id, centre, *, source):
        rng, rev, rear = self.inner.rows[pallet_id]
        self.calls.append((source, tuple(centre)))
        self.inner.rows[pallet_id] = (rng, rev + 1, rear)

    def clear(self, pallet_id):
        self.calls.append(("clear", pallet_id))
        self.inner.rows.pop(pallet_id, None)


def camera_rig():
    r = placed(rec_rig(operating=True))
    r.loop.recognition.s.ranges = PlacedRanges(r.ranges)
    return r


def test_a_new_spot_takes_what_the_camera_saw_at_the_old_one_with_it():
    r = camera_rig()
    c = candidate(r)
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])[0]["t"] == "ack"
    r.core.b_preview = {"hash": "h", "pallet_id": PID}
    place(r, "pallet", SPOT)
    st = status(r)
    assert r.loop.recognition.s.ranges.calls == [("map", tuple(SPOT))]
    assert st["recognition"]["candidates"] == [] and st["recognition"]["registration"] is None
    assert r.core.b_preview is None and r.loop.registration_stage(PID) == "A"
    place(r, "pallet", None)
    assert r.loop.recognition.s.ranges.calls[-1] == ("clear", PID)
    assert ask(r, "recognize", stage="B", pallet_id=PID)[0]["reason"] == "no_recognition_range"


def test_a_moved_drop_leaves_the_cameras_registration_standing():
    r = camera_rig()
    c = candidate(r)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack", reply
    place(r, "drop", [4.0, 1.0, 1.0])
    reg = status(r)["recognition"]["registration"]
    assert reg["valid"] and reg["register_serial"] == reply["register_serial"]
    assert reg["targets_revision"] == r.core.targets.revision and r.loop.registration_stage(PID) == "B"


# --- after a mission ------------------------------------------------------------------------------------------------
def test_a_list_that_moved_on_after_a_mission_gets_the_placed_spots_back():
    r = placed(op_rig())
    place(r, "pallet", SPOT)
    place(r, "drop", [4.0, 1.0, 1.0])
    serial = status(r)["placement"]["pallet"]["register_serial"]
    tb = r.core.targets
    tb.update_destination(DROP, Pose(4.1, 1.0, 1.0))  # a docked destination
    tb.set_correction_version(tb.correction_version + 1)  # a SLAM release
    r.tick(1)
    assert tb.destinations[DROP] == Pose(4.0, 1.0, 1.0)
    st = status(r)
    assert st["register_region"]["targets_revision"] == st["targets_revision"]
    assert st["placement"]["pallet"]["register_serial"] > serial  # registered again: confirmed again
    rev = st["targets_revision"]
    r.tick(5)
    assert r.core.targets.revision == rev  # once


@pytest.mark.parametrize("leave", ["delivered", "unlocated"])
def test_a_pallet_that_left_its_spot_is_off_the_map(tmp_path, leave):
    writer = PlacementWriter(tmp_path, "map-1")
    r = placed(op_rig(), writer=writer)
    place(r, "pallet", SPOT)
    tb = r.core.targets
    tb.carried(PID)
    r.tick(2)
    assert status(r)["placement"]["pallet"] is not None  # on the forks: where it goes back to is not decided yet
    tb.put_down(PID, Pose(4.0, 1.0, 0.0)) if leave == "delivered" else tb.unlocate(PID)
    if leave == "delivered":
        tb.verify_at(PID, DROP)
    r.tick(1)
    assert status(r)["placement"]["pallet"] is None and status(r)["placement"]["drop"] is not None
    assert writer.flush() and read_placements(tmp_path, "map-1")[0]["pallet"] is None
    place(r, "pallet", SPOT)  # the next one, under the same name
    assert tb.check_submit(PID, DROP, tb.revision) is None
    assert r.loop.placement.close()


@pytest.mark.parametrize("end", ["complete", "next_tick", "same_tick"])
def test_a_pallet_put_down_by_the_mission_is_off_the_map_from_its_settled_answer(tmp_path, monkeypatch, end):
    """Codex PR-2 round 1 P1-2: the real loop's list does not follow the lift, so a finished transport left the pallet
    at its old spot -- and the next run brought it back there. Round 2: an end on the answering tick itself resets the
    answer before the status, and one while the withdraw is planned has the pallet on the forks in the list."""
    writer = PlacementWriter(tmp_path, "map-1")
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options={"real_transport_core": True})
    placed(r, writer=writer)
    r.start()
    r.loop.placement.request(r.loop, {"item": "pallet", "id": PID, "pose": list(PALLET)})
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "transport")
    assert r.loop.placement.pallet is not None
    at, place_at = [], type(r.core)._place_pallet

    def spy(core, t):
        place_at(core, t)
        at[:] = core.placed_pallet["pose"]
        if end == "same_tick":
            core.commands.terminate("cancelled", t, "test")
    monkeypatch.setattr(type(r.core), "_place_pallet", spy)
    run_until(r, lambda rec: bool(at))
    assert r.loop.placement.pallet is None and (r.core.commands.status in r.loop.MISSION_ACTIVE) == (end != "same_tick")
    assert writer.flush() and read_placements(tmp_path, "map-1")[0]["pallet"] is None
    if end == "next_tick":
        r.core.commands.terminate("cancelled", r.core.hooks.now_s(), "test")
    run_until(r, lambda rec: r.core.commands.status not in r.loop.MISSION_ACTIVE)
    r.tick(5)
    got = r.core.targets.pallets[PID]
    assert got.state == "delivered", got
    # where the truck lowered it (the rig's truck stops short of the drop)
    assert [got.pose.x_m, got.pose.y_m, got.pose.yaw_rad] == pytest.approx(at)
    assert r.loop.placement.pallet is None and r.loop.registration_stage(PID) is None
    assert r.loop.placement.close()
    (put,) = read_placements(tmp_path, "map-1")[0]["put_down"]  # still there for the next run (D8)
    assert put["pose"] == pytest.approx(at)


# --- one pallet after another (D8) ----------------------------------------------------------------------------------
def carry(r, n, at=PALLET):
    """The pallet placed at ``at`` and carried to the drop, to the mission's collected end."""
    assert r.loop.placement.request(r.loop, {"item": "pallet", "id": PID, "pose": list(at)})[0] is None
    r.tick(30)
    r.say("mission_submit", pallet_id=PID, destination_id=DROP, targets_revision=r.core.targets.revision)
    run_until(r, lambda rec: len(r.loop.session.results) == n)
    assert r.loop.session.results[-1]["reason"] == "complete", r.loop.session.results[-1]
    r.tick(5)


ELSEWHERE = [PALLET[0] + 0.5, PALLET[1] + 1.0, 0.0]  # the rig's truck puts a pallet down next to where it took it


def full_rig(**kw):
    r = placed(Rig(frames=True, operator="confirm_all", full_transport=True, core_options={"real_transport_core": True}), **kw)
    r.start()
    return r


def test_the_next_pallet_goes_in_the_same_run_and_the_one_put_down_stays_on_the_list():
    r = full_rig()
    carry(r, 1)
    book, pl = r.core.targets, r.loop.placement
    (first,) = pl.put
    permit = status(r)["permit"]
    assert (permit["state"], permit["start_rearms"]) == ("LATCHED", True)
    assert status(r)["placement"]["put_down"][0]["under"] is None
    assert first["id"] not in book.pallets  # the run's own name says it there until the next pick takes that name
    r.say("rearm")
    r.tick(3)
    assert r.permit.state == "OFF" and not status(r)["permit"]["start_rearms"]
    far = [first["pose"][0], first["pose"][1] - 1.5, 0.0]
    assert pl.request(r.loop, {"item": "drop", "id": DROP, "pose": far})[0] is None
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": ELSEWHERE})[0] is None
    other = book.pallets[first["id"]]
    assert other.state == "delivered" and other.pose == Pose(*first["pose"]) and (other.depth_m, other.width_m) == pl.size
    st = status(r)
    assert r.loop._register_region["targets_revision"] == book.revision and st["placement"]["put_down"][0]["under"] is None
    assert book.check_submit(PID, DROP, book.revision) is None
    # beside it, closer than the list's usual margin: no refusal; over it: the operator has taken it away
    beside = [first["pose"][0], first["pose"][1] + pl.size[1] + 0.02, 0.0]
    assert pl.request(r.loop, {"item": "drop", "id": DROP, "pose": beside})[0] is None
    assert book.pallets[first["id"]].pose is not None and book.check_submit(PID, DROP, book.revision) is None
    over = [first["pose"][0] + 0.1, first["pose"][1] + 0.1, 0.0]
    assert pl.request(r.loop, {"item": "drop", "id": DROP, "pose": over})[0] is None
    assert book.pallets[first["id"]].pose is None and status(r)["placement"]["put_down"][0]["under"] == "drop"
    assert book.check_submit(PID, DROP, book.revision) is None
    carry(r, 2)
    assert [p["id"] for p in pl.put] == ["P-S10-3"]  # what lay where this one was put is gone
    assert [e["reason"] for e in r.loop.session.results] == ["complete", "complete"]


def test_the_next_missions_plans_know_the_pallet_put_down_before_it():
    """PR-6 names it in the list, #965 plans round it, in one run. The rig's truck does not
    move, so the second one would go down where the first lies: that is stopped, by its name."""
    r = full_rig()
    seen, ask = [], r.loop.others_on_route

    def others():
        got = ask()
        seen.append((r.core.commands.mission_id, () if got is None else tuple(o.name for o in got.pallets)))
        return got

    r.loop.others_on_route = others
    carry(r, 1)
    first, pl = r.loop.placement.put[0], r.loop.placement
    one = len(seen)
    assert one and {n for _, n in seen} == {()}  # the mission's own pallet is never one of them
    r.say("rearm")
    r.tick(3)
    far = [first["pose"][0], first["pose"][1] - 1.5, 0.0]
    assert pl.request(r.loop, {"item": "drop", "id": DROP, "pose": far})[0] is None
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": ELSEWHERE})[0] is None
    r.tick(30)
    r.say("mission_submit", pallet_id=PID, destination_id=DROP, targets_revision=r.core.targets.revision)
    run_until(r, lambda rec: any(w["kind"] == "withdraw_plan_blocked" for w in r.loop.warnings))
    (told,) = [w for w in r.loop.warnings if w["kind"] == "withdraw_plan_blocked"]
    assert told["blocking_pallets"] == ["P-S10-2"] and r.core.ms.phase == "transport"
    later = seen[one:]
    assert later and {n for _, n in later} == {("P-S10-2",)}


def test_an_answer_counts_for_the_question_it_was_given_to_and_never_for_the_next_missions():
    """A question asked again (the stand broke off for a tick, seen on a HIL run) takes a second answer; neither is
    left for the next mission's questions."""
    r = full_rig()
    r.core.hooks.operator_check = r.loop.operator_check  # the console's answers, not the rig's own
    answered, r.events = [], []
    r.loop.events = r.events.append

    def submit(at):
        assert r.loop.placement.request(r.loop, {"item": "pallet", "id": PID, "pose": list(at)})[0] is None
        r.tick(30)
        r.say("mission_submit", pallet_id=PID, destination_id=DROP, targets_revision=r.core.targets.revision)

    def question(kind):
        run_until(r, lambda rec: (r.core.operator_open() or {}).get("kind") == kind)
        return r.core.operator_open()["serial"]

    def answer(kind, serial):
        return r.loop._real_request("operator_answer", {"kind": kind, "serial": serial, "verdict": "confirm"}, r.now)[0]

    submit(PALLET)
    for kind in ("lifted", "settled"):
        answered.append(question(kind))
        assert answer(kind, answered[-1]) is None
    first = question("withdrawn")
    stood, r.core.slam["stop_now"] = r.core.slam["stop_now"], False
    assert r.core.operator_watch(r.now / 1e9) and stood  # the stand broke: the question goes with its answer
    assert answer("withdrawn", first) in ("no_operator_request", "stale_operator_request")
    again = question("withdrawn")
    told = [e for e in r.events if e.get("t") == "operator_check" and e["kind"] == "withdrawn"]
    assert [(e["serial"], e["event"]) for e in told[:3]] == [(first, "requested"), (first, "dropped:precondition"),
                                                             (again, "requested")]
    assert {"not_still", "lift_m"} <= set(told[1])  # what it was taken back for is in the record
    assert again == first + 1 and answer("withdrawn", again) is None
    run_until(r, lambda rec: len(r.loop.session.results) == 1)
    assert r.loop.session.results[0]["reason"] == "complete" and len(r.loop.placement.put) == 1
    r.tick(5)
    r.say("rearm")
    r.tick(3)
    submit(ELSEWHERE)
    new = question("lifted")
    assert new == again + 1
    for kind, old in (("lifted", answered[0]), ("withdrawn", first), ("withdrawn", again)):
        assert answer(kind, old) == "stale_operator_request"
    r.tick(50)
    assert r.core.ms.phase == "lift" and r.core.operator_open()["serial"] == new  # still waiting for its own answer
    assert answer("lifted", new) is None
    run_until(r, lambda rec: r.core.ms.phase == "extract")


def test_a_pallet_put_down_and_placed_again_is_that_one_and_can_be_taken_off_the_map(tmp_path):
    writer = PlacementWriter(tmp_path, "map-1")
    r = full_rig(writer=writer)
    carry(r, 1)
    pl, book = r.loop.placement, r.core.targets
    (first,) = pl.put
    r.core.lift_plan_spent = {"time_s": 1.0, "mission_id": "m1"}  # as after a raised pick: that pallet is on the floor now
    place_ = lambda pose: pl.request(r.loop, {"item": "pallet", "id": PID, "pose": pose})  # noqa: E731
    assert place_(ELSEWHERE)[0] is None
    assert r.core.lift_plan_spent is None and book.pallets[first["id"]].pose is not None  # another one: the next job's own plan
    assert place_([first["pose"][0] + 0.05, first["pose"][1], 0.0])[0] is None
    assert book.pallets[first["id"]].pose is None
    assert status(r)["placement"]["put_down"][0]["under"] == "pallet"
    assert place_(ELSEWHERE)[0] is None
    rev = pl.rev
    serial = r.loop._register_region["register_serial"]
    why, fields = pl.request(r.loop, {"item": "pallet", "id": first["id"], "pose": None})
    assert why is None and fields["placement_rev"] == rev + 1 and pl.put == [] and book.pallets[first["id"]].pose is None
    assert r.loop._register_region["register_serial"] == serial  # the placed pallet's registration goes on
    assert r.loop._register_region["targets_revision"] == book.revision
    assert pl.close() and "put_down" not in read_placements(tmp_path, "map-1")[0]


def test_the_pallet_put_down_goes_back_to_where_it_came_from():
    """The page's two presses after a job (console/web/js/moves.js offered()): the pallet where it was put down, the old
    drop still there, then the drop where it was picked up."""
    r = full_rig()
    carry(r, 1)
    pl, book = r.loop.placement, r.core.targets
    (first,) = pl.put
    r.say("rearm")
    r.tick(3)
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": list(first["pose"])})[0] is None
    assert status(r)["placement"]["put_down"][0]["under"] == "pallet"
    assert pl.request(r.loop, {"item": "drop", "id": DROP, "pose": list(PALLET)})[0] is None
    assert book.pallets[PID].pose == Pose(*first["pose"]) and book.destinations[DROP] == Pose(*PALLET)
    assert book.check_submit(PID, DROP, book.revision) is None


def test_only_the_missions_own_end_lets_the_next_start_rearm(monkeypatch):
    """Codex PR-6 round 1 P1-1: a send that latched late in the mission's last tick is no clean end."""
    r = full_rig()
    ended = type(r.permit).mission_ended

    def late(permit, now_ns, reason):
        permit.latch(now_ns, "tick_late")
        ended(permit, now_ns, reason)
    monkeypatch.setattr(type(r.permit), "mission_ended", late)
    carry(r, 1)
    assert r.permit.reason == "tick_late" and not status(r)["permit"]["start_rearms"]


def test_what_the_mission_put_down_is_in_the_file_while_the_truck_goes_home(tmp_path):
    """Codex PR-6 round 1 P2-6 and P2-7: a signal on the way home ends the run without another tick; a correction that
    came before the return moves it as it moves the truck."""
    writer = PlacementWriter(tmp_path, "map-1")
    r = full_rig(writer=writer)
    assert r.loop.placement.request(r.loop, {"item": "pallet", "id": PID, "pose": list(PALLET)})[0] is None
    r.tick(30)
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "settle")
    at = r.core.placed_pallet["pose"]
    assert writer.flush()
    kept = read_placements(tmp_path, "map-1")[0]
    assert kept["pallet"] is None and [p["pose"] for p in kept["put_down"]] == [pytest.approx(at)]
    moved = tuple(r.core._applied_now() or (0.0, 0.0, 0.0))  # noqa: SLF001
    r.core._applied_now = lambda: (moved[0] + 0.2, moved[1], moved[2])  # noqa: SLF001
    r.loop.placement.note(r.loop)
    assert r.loop.placement.put[0]["pose"][:2] == pytest.approx([at[0] + 0.2, at[1]])
    assert r.loop.placement.close()  # the signal's end: the file has it where it is known to be now (round 2 P1-2)
    assert read_placements(tmp_path, "map-1")[0]["put_down"][0]["pose"][:2] == pytest.approx([at[0] + 0.2, at[1]])


def test_on_the_way_home_the_odometrys_drift_does_not_move_the_put_down_pallet():
    """Mock drive 29994: the corrections of the way home hold what the odometry drifted there, and applied to the pose
    kept in odometry they carried the pallet 0.21 m and 7 deg off; the next job plans around it and picks it there."""
    r = full_rig()
    assert r.loop.placement.request(r.loop, {"item": "pallet", "id": PID, "pose": list(PALLET)})[0] is None
    r.tick(30)
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "return_home")
    at = list(r.loop.placement.put[0]["pose"])
    moved = tuple(r.core._applied_now() or (0.0, 0.0, 0.0))  # noqa: SLF001
    r.core._applied_now = lambda: (moved[0] + 0.2, moved[1], moved[2] - 0.12)  # noqa: SLF001
    r.loop.placement.note(r.loop)
    assert r.loop.placement.put[0]["pose"] == pytest.approx(at)
    assert list(r.core.placed_pose_now()) == pytest.approx(at)  # what its return plans around too


def test_a_pallet_put_down_in_an_earlier_run_is_picked_off_the_floor(tmp_path):
    """Codex PR-6 round 1 P1-3: the raised plan is for what stands on the support; this one does not."""
    raised = SimpleNamespace(plan=SimpleNamespace(floor=False, pick_m=0.13, drop_m=0.0, carry_command_m=0.2), record={},
                             warnings=[], blades_xy=())
    r = full_rig(saved={"put_down": [{"id": "P-S10-2", "pose": [2.0, 1.0, 0.0]}]}, pick_surface_m=0.13)
    r.core.options.lift_plan, r.loop.raised_lift = raised.plan, raised  # the run's own, as it was started with
    pl = r.loop.placement
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": [2.05, 1.0, 0.0]})[0] is None
    assert r.core._raised_plan() is None and status(r)["placement"]["put_down"][0]["under"] == "pallet"  # noqa: SLF001
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": ELSEWHERE})[0] is None
    assert r.core._raised_plan() is raised.plan and r.loop.raised_lift is raised  # noqa: SLF001


def test_the_one_put_down_is_known_again_by_where_the_camera_saw_it(monkeypatch):
    """Codex PR-6 round 1 P2-7: tapped 35 cm off, registered by the camera where it stands -- one pallet, not two."""
    r = full_rig(saved={"put_down": [{"id": "P-S10-2", "pose": [2.0, 1.0, 0.0]}]})
    pl, book = r.loop.placement, r.core.targets
    r.tick(2)
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": [2.0, 1.35, 0.0]})[0] is None
    assert book.pallets["P-S10-2"].pose is not None
    from forklift_core.live.real_assembly import register_pallet

    monkeypatch.setattr(r.loop, "registration_stage", lambda pid: "B")
    register_pallet(r.core, PID, (2.0, 1.02, 0.0))
    r.tick(1)
    assert book.pallets["P-S10-2"].pose is None and pl.under["P-S10-2"] == "pallet"


@pytest.mark.parametrize("how, left", [("mission", False), ("never_began", False), ("placed_in_the_same_tick", False),
                                       ("operators_own", True), ("operators_before_the_start", True)])
def test_the_bypass_a_raised_pick_needed_goes_with_it(monkeypatch, how, left):
    """Codex PR-6 rounds 1 to 3: the next pick stands on the floor, with the camera's own check again -- after the
    mission, or when the submit was refused and another pallet is placed. One the operator turned on stays."""
    r = full_rig()
    loop, core, raised = r.loop, r.core, how != "placed_in_the_same_tick"
    loop.depth_source = object()
    monkeypatch.setattr(core, "_raised_plan", lambda: SimpleNamespace(pick_m=0.13) if raised else None)
    monkeypatch.setattr(loop, "_bypass_refusal", lambda lease, now: None)

    def head(*pending):
        loop._bypass_pending[:] = pending  # noqa: SLF001
        loop._apply_bypass(r.now)  # noqa: SLF001
        return "d5_pocket" in loop.bypass
    if left:
        assert head(("d5_pocket", True, "lease", False))
    if how != "operators_own":
        assert head(("d5_pocket", True, "lease", True)) == raised
    assert head() == raised
    if how in ("mission", "operators_before_the_start"):
        was, core.commands.status = core.commands.status, "running"
        assert head()
        core.commands.status = was
    else:
        raised = False
    assert head() == left


def test_of_two_put_down_side_by_side_only_the_one_the_camera_took_is_the_pick(monkeypatch):
    """Codex PR-6 round 2 P1-1: tapped on one, the other registered: the tapped one stays an obstacle."""
    from forklift_core.live.real_assembly import register_pallet

    side = full_rig().loop.placement.size[1] + 0.05  # as near as two can stand side by side
    r = full_rig(saved={"put_down": [{"id": "P-S10-2", "pose": [2.0, 1.0, 0.0]},
                                     {"id": "P-S10-3", "pose": [2.0, 1.0 + side, 0.0]}]})
    pl, book = r.loop.placement, r.core.targets
    r.tick(2)
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": [2.0, 1.0, 0.0]})[0] is None
    assert pl.under["P-S10-2"] == "pallet" and pl.under["P-S10-3"] != "pallet"
    monkeypatch.setattr(r.loop, "registration_stage", lambda pid: "B")
    register_pallet(r.core, PID, (2.0, 1.0 + side, 0.0))
    r.tick(1)
    assert pl.under["P-S10-3"] == "pallet" and pl.under["P-S10-2"] != "pallet"
    assert book.pallets["P-S10-3"].pose is None and book.pallets["P-S10-2"].pose is not None


def _read_at(r, monkeypatch, pose):
    """The camera has the placed pallet at ``pose``."""
    from forklift_core.live.real_assembly import register_pallet

    monkeypatch.setattr(r.loop, "registration_stage", lambda pid: "B")
    register_pallet(r.core, PID, pose)
    r.tick(1)


@pytest.mark.parametrize("read, over", [((2.4, 1.0, 0.0), True), ((2.0, 1.75, 0.0), True), ((2.65, 1.0, 0.0), False),
                                        ((2.58, 1.0, 0.0), False)])  # stood against it, read 2 cm off
def test_no_pallet_stands_where_the_camera_reads_another(monkeypatch, read, over):
    """The truck, 2026-12-29: the pallet of the day before was remembered 25 cm from where it stood, more than half its depth, and
    the insert ended twice for it: ``blocked_by_pallet:P-S10-2:insert:straight_collision``. (0.6 x 0.8 here.)"""
    r = full_rig(saved={"put_down": [{"id": "P-S10-2", "pose": [2.0, 1.0, 0.0]}]})
    pl, book = r.loop.placement, r.core.targets
    r.tick(2)
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": [2.0, 3.0, 0.0]})[0] is None
    assert book.pallets["P-S10-2"].pose is not None
    serial = r.loop._register_region["register_serial"]
    _read_at(r, monkeypatch, read)
    if not over:
        assert book.pallets["P-S10-2"].pose is not None and pl.under["P-S10-2"] is None
        return
    assert book.pallets["P-S10-2"].pose is None and pl.under["P-S10-2"] == "gone"
    assert r.loop._register_region["register_serial"] == serial  # the registration goes on
    told = [w for w in r.loop.warnings if w["kind"] == "put_down_gone"]
    assert [(w["id"], w["why"]) for w in told] == [("P-S10-2", "another_there")]


def test_a_tap_over_one_put_down_is_not_a_reading(monkeypatch):
    """A tap is 10-20 cm off: with two of them side by side it may lie over the wrong one (Codex)."""
    r = full_rig(saved={"put_down": [{"id": "P-S10-2", "pose": [2.0, 1.0, 0.0]}]})
    pl = r.loop.placement
    r.tick(2)
    monkeypatch.setattr(r.loop, "registration_stage", lambda pid: "B")  # as a place of the map is registered
    monkeypatch.setattr(r.loop, "recognition", SimpleNamespace(from_map=lambda pid=None: True))
    pl.pallet = pl._item("pallet", [2.4, 1.0, 0.0])
    monkeypatch.setattr(pl, "_camera_pose", lambda loop: [2.4, 1.0, 0.0])
    assert pl._sync_put(r.loop) is not None and pl.under["P-S10-2"] is None
    r.loop.recognition.from_map = lambda pid=None: False
    r.loop._register_serial += 1  # read on the very same place: no new revision of the list
    pl._sync_put(r.loop)
    assert pl.under["P-S10-2"] == "gone"


def test_the_pick_read_beside_where_it_was_put_is_not_one_more_of_the_sites(monkeypatch):
    """Of two, the newer moved by 40 cm: its old place is gone, the other stands there still (Codex)."""
    r = full_rig(saved={"put_down": [{"id": "P-S10-2", "pose": [2.0, 3.0, 0.0]}, {"id": "P-S10-3", "pose": [2.0, 1.0, 0.0]}]}, on_site=2)
    pl = r.loop.placement
    r.tick(2)
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": [2.4, 1.0, 0.0]})[0] is None
    _read_at(r, monkeypatch, (2.4, 1.0, 0.0))
    assert pl.under == {"P-S10-2": None, "P-S10-3": "gone"}


@pytest.mark.parametrize("on_site, left", [(None, ["P-S10-2", "P-S10-3"]), (3, ["P-S10-2", "P-S10-3"]), (2, ["P-S10-3"]), (1, [])])
def test_there_are_no_more_pallets_than_the_site_has(monkeypatch, on_site, left):
    """The site's only pallet is the one placed or read now, wherever it was remembered; of more, the newest are there."""
    r = full_rig(saved={"put_down": [{"id": "P-S10-2", "pose": [2.0, 1.0, 0.0]}, {"id": "P-S10-3", "pose": [2.0, 2.5, 0.0]}]},
                 on_site=on_site)
    pl, book = r.loop.placement, r.core.targets
    r.tick(2)
    there = lambda: [k for k in ("P-S10-2", "P-S10-3") if k in book.pallets and book.pallets[k].pose is not None]  # noqa: E731
    assert there() == ["P-S10-2", "P-S10-3"]  # none placed: all of them as they were left
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": [3.5, 0.0, 0.0]})[0] is None
    assert there() == left
    assert pl.request(r.loop, {"item": "pallet", "id": PID, "pose": None})[0] is None
    assert there() == ["P-S10-2", "P-S10-3"]  # a tap taken back


def test_what_was_not_there_any_more_leaves_the_file_with_the_pick(tmp_path):
    r = full_rig(saved={"put_down": [{"id": "P-S10-7", "pose": [2.0, 4.0, 0.0]}]}, writer=PlacementWriter(tmp_path, "map-1"), on_site=1)
    carry(r, 1)
    pl = r.loop.placement
    assert len(pl.put) == 1 and pl.put[0]["id"] != "P-S10-7" and pl.close()
    assert [p["id"] for p in read_placements(tmp_path, "map-1")[0]["put_down"]] == [pl.put[0]["id"]]


def test_what_was_put_down_is_there_on_the_next_run():
    put = [{"id": "P-S10-4", "pose": [1.5, 2.0, 0.1]}]
    r = placed(op_rig(), saved={"put_down": put}, site_pose=PALLET)
    r.loop.placement.restore(r.loop)
    assert r.core.targets.pallets["P-S10-4"].pose == Pose(1.5, 2.0, 0.1)
    assert status(r)["placement"]["put_down"] == [{**put[0], "under": None}]
    assert status(r)["register_region"]["targets_revision"] == status(r)["targets_revision"]


def test_a_stop_after_the_mission_ended_is_the_operators_own_to_release():
    r = full_rig()
    carry(r, 1)
    assert status(r)["permit"]["start_rearms"]
    r.say("stop")
    r.tick(3)
    assert status(r)["permit"] == {"state": "LATCHED", "reason": "mission_end:complete", "start_rearms": False}


# --- the file -------------------------------------------------------------------------------------------------------
def test_a_placement_comes_back_on_the_next_run(tmp_path):
    writer = PlacementWriter(tmp_path, "map-1")
    r = placed(op_rig(), writer=writer)
    place(r, "pallet", SPOT)
    place(r, "drop", [4.0, 1.0, 1.0])
    assert r.loop.placement.close()
    saved, warning = read_placements(tmp_path, "map-1")
    assert warning is None
    r2 = placed(op_rig(), saved=saved, site_pose=PALLET)
    r2.loop.placement.restore(r2.loop)
    st = status(r2)
    assert st["placement"]["pallet"]["pose"] == pytest.approx(SPOT) and st["placement"]["drop"]["pose"] == pytest.approx([4.0, 1.0, 1.0])
    assert st["register_region"]["register_serial"] == st["placement"]["pallet"]["register_serial"]
    assert st["register_region"]["targets_revision"] == st["targets_revision"]
    # told apart on the page: somebody may have moved it since -- and it is confirmed like any other before a start
    assert st["placement"]["pallet"]["restored"] and st["placement"]["drop"]["restored"] and st["operator_start_binding"] is None
    r2.tick(30)
    assert confirm_placed(r2)["t"] == "ack"
    place(r2, "pallet", SPOT)
    st = status(r2)
    assert "restored" not in st["placement"]["pallet"] and st["placement"]["drop"]["restored"]


def test_only_what_was_placed_is_kept(tmp_path):
    """Codex PR-2 round 1 P2-3: S10-A's own pallet written with a placed drop would come back as one set by hand (the
    wider camera range), and an S10-A drop would outlive a new registration of the same map."""
    r = placed(op_rig(), writer=PlacementWriter(tmp_path, "map-1"), site_pose=PALLET)
    r.loop.placement.restore(r.loop)
    place(r, "drop", [4.0, 1.0, 1.0])
    assert r.loop.placement.close() and set(read_placements(tmp_path, "map-1")[0]) == {"drop"}
    r2 = placed(op_rig(), writer=PlacementWriter(tmp_path, "map-2"), site_pose=PALLET)
    r2.loop.placement.restore(r2.loop)
    place(r2, "pallet", SPOT)
    assert r2.loop.placement.close() and set(read_placements(tmp_path, "map-2")[0]) == {"pallet"}


@pytest.mark.parametrize("saved, want", [({}, PALLET), ({"pallet": None}, None)])
def test_a_spot_never_placed_is_s10as_and_one_taken_off_stays_off(saved, want):
    r = placed(op_rig(), saved=saved, site_pose=PALLET)
    r.loop.placement.restore(r.loop)
    got = status(r)["placement"]["pallet"]
    assert got is None if want is None else got["pose"] == pytest.approx(list(want))


def test_a_file_that_cannot_be_written_is_a_warning_once(tmp_path):
    (tmp_path / "placements").write_text("a file where the folder goes")
    r = placed(op_rig(), writer=PlacementWriter(tmp_path, "map-1"))
    assert place(r, "pallet", SPOT)["t"] == "ack"
    r.loop.placement._writer.flush()  # noqa: SLF001
    r.tick(20)
    assert [w["kind"] for w in r.loop.warnings if w["kind"].startswith("placements")] == ["placements_not_saved"]
    r.loop.placement.close()


# --- the map --------------------------------------------------------------------------------------------------------
def test_what_is_placed_is_judged_where_the_truck_stands_and_a_failure_is_a_warning():
    r = placed(op_rig())
    seen = []
    judge = SimpleNamespace(check={"rev": 0, "state": "checking"}, failure=None, tick=lambda **kw: seen.append(kw),
                            close=lambda: seen.append("closed"))
    r.loop.placement.judge = judge
    place(r, "drop", [3.8, -1.0, 0.0])
    r.tick(1)
    got = seen[-1]
    assert got["first"] == "drop" and got["idle"] and got["rev"] == r.loop.placement.rev
    assert got["spots"]["drop"] == [3.8, -1.0, 0.0] and got["truck"] == r.loop.rear_in_map() is not None
    assert status(r)["placement"]["check"] == judge.check and got["put"] == []
    r.loop.placement.put = [{"id": "P-S10-2", "pose": [1.0, 1.0, 0.0]}, {"id": "P-S10-3", "pose": [3.8, -1.0, 0.0]}]
    place(r, "pallet", [2.6, 0.0, 0.0])
    place(r, "drop", [3.8, -1.0, 0.0])  # over the second one: the page asks about that one itself
    r.tick(1)
    assert seen[-1]["put"] == [("P-S10-2", [1.0, 1.0, 0.0])]
    judge.failure = (1, "died")
    r.tick(2)
    assert [w["kind"] for w in status(r)["warnings"]].count("placement_check_failed") == 1 and judge.failure is None
    assert r.loop.placement.close() and seen[-1] == "closed"


def test_the_run_time_margin_is_for_what_is_placed_now():
    r = placed(op_rig())
    asked = []
    r.loop.mission_budget_of = lambda pallet, drop: asked.append((pallet[0], drop[0])) or 100.0 * len(asked)
    place(r, "pallet", SPOT)
    place(r, "drop", [3.8, -1.0, 0.0])
    assert asked[-1] == (SPOT[0], 3.8) and r.loop.mission_time_budget_s == 100.0 * len(asked)
    n = len(asked)
    place(r, "drop", None)
    assert len(asked) == n


def test_the_truck_is_on_the_map_only_while_its_place_is_known():
    r = placed(op_rig())
    r.tick(2)
    at = status(r)["map"]["pose"]
    assert [at["x_m"], at["y_m"], at["yaw_rad"]] == pytest.approx(list(r.loop._rear_now))  # noqa: SLF001
    assert status(r)["mission"]["phase"] == r.core.ms.phase
    r.core.require_relocalization(1.0, "session_start")
    assert status(r)["map"]["pose"] is None


def test_the_two_heights_are_named_apart():
    p = MapPlacement(pallet_id="P", drop_id="D", kind="bundled", size=(0.4, 0.3), pick_surface_m=0.13, drop_surface_m=0.0,
                     drop_pose=None)
    v = p.view()
    assert [(s["item"], s["label"], s["surface_m"]) for s in v["supports"]] == [("pallet", "받침 13 cm", 0.13), ("drop", "바닥", 0.0)]
    assert v["kinds"][0]["support"] == v["supports"][0]["id"] and v["drop"] is None and math.isclose(v["kinds"][0]["depth_m"], 0.4)
