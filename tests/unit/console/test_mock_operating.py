"""The operating-mode fake vehicle (docs/plans/2026-12-17-map-placement.md 5, PR-1): place, judge, confirm and one
mission to its end. The page is developed against it; it is no evidence for the vehicle's own loop."""

from __future__ import annotations

import math

import pytest

from console.mock_vehicle.core import Config
from console.mock_vehicle.operating import OperatingVehicle, geometry_of


class Rig:
    def __init__(self, **kw):
        self.t, self.n = 0.0, 0
        self.v = OperatingVehicle(lambda: self.t, lambda: f"tok{self.n}", Config(request_tokens=True), session_epoch=7, **kw)
        self.token = self.v.connect("me", "c")["request_token"]
        self.lease = self.ask("lease_request")["lease_id"]
        self.run(1.0)

    def ask(self, t, **fields):
        self.n += 1
        return self.v.handle("me", {"t": t, "request_id": f"r{self.n}", "session_epoch": 7, "request_token": self.token,
                                    "request_seq": self.n, "lease_id": getattr(self, "lease", None),
                                    "control_gen": self.v.control_gen, **fields}, conn_id="c")

    def run(self, seconds, dt=0.05):
        for _ in range(round(seconds / dt)):
            self.t += dt
            if self.v.lease:
                self.v.lease["last_sent"] = self.t
            self.v.step(dt)

    def status(self):
        return self.v.real_status()

    def start(self):
        s = self.status()
        if s["permit"]["start_rearms"]:  # the page's one press (plan D8)
            assert self.ask("rearm")["control_gen"] == self.v.control_gen
        bound = {k: s[k] for k in ("targets_revision", "register_serial", "still_serial")}
        if s["b_confirm"]:
            bound["b_key"] = s["b_confirm"]["key"]
        assert self.ask("operator_start", pallet_id="P1", **bound)["t"] == "ack"
        reg = s["recognition"] and s["recognition"]["registration"]
        return self.ask("mission_submit", pallet_id="P1", destination_id="D1", targets_revision=s["targets_revision"],
                        **({"register_serial": reg["register_serial"]} if reg else {}))

    def look(self, stage):
        """Observe and take the suggested candidate."""
        assert self.ask("recognize", stage=stage, pallet_id="P1")["t"] == "ack"
        self.run(2.2)
        c = self.status()["recognition"]["candidates"][0]
        assert c["stage"] == stage
        return self.ask("pallet_register", pallet_id="P1", candidate_id=c["candidate_id"])

    def finish(self):
        """Every confirmation given; the kinds asked."""
        kinds = []
        for _ in range(400):
            self.run(1.0)
            s = self.status()
            if s["operator_request"]:
                kinds.append(s["operator_request"]["kind"])
                assert self.ask("operator_answer", verdict="confirm", **s["operator_request"])["t"] == "ack"
            if s["mission"]["status"] != "running":
                break
        return kinds


@pytest.fixture
def rig():
    return Rig()


def test_a_placed_pallet_is_registered_and_judged_at_once(rig):
    before = rig.status()
    got = rig.ask("place", item="pallet", id="P1", kind="bundled", support="floor", pose=[4.4, 3.0, 0.0])
    assert got["t"] == "ack" and got["register_serial"] == before["register_serial"] + 1
    assert got["targets_revision"] == before["targets_revision"] + 1
    rig.run(0.1)
    s = rig.status()
    assert s["placement"]["pallet"]["pose"] == [4.4, 3.0, 0.0] and s["placement"]["check"]["state"] == "ok"
    assert s["register_region"]["register_serial"] == got["register_serial"]


def test_a_bad_spot_is_kept_and_says_why_and_where_to(rig):
    rig.ask("place", item="pallet", id="P1", pose=[5.2, 5.2, 0.0])  # on the mock hall's box
    rig.run(0.1)
    p = rig.status()["placement"]
    assert p["pallet"]["pose"] == [5.2, 5.2, 0.0]
    assert (p["check"]["state"], p["check"]["reason"]) == ("bad", "on_wall") and p["check"]["move"]


def test_the_pallet_on_the_forks_goes_where_the_truck_stands(rig):
    rig.run(1.5)
    got = rig.ask("place", item="pallet", id="P1", forks={"depth_m": 0.177})
    assert got["t"] == "ack", got
    rig.run(0.1)
    p, at = rig.status()["placement"], rig.v.pose
    x, y, yaw = p["pallet"]["pose"]
    assert got["pose"] == p["pallet"]["pose"]  # as the truck answers: the page goes by it before the status comes
    assert math.hypot(x - at.x_m, y - at.y_m) == pytest.approx(geometry_of("bundled").axle_to_fork_tip_m - 0.177 + p["kinds"][0]["depth_m"] / 2, abs=0.01)
    assert yaw == pytest.approx(at.yaw_rad, abs=1e-3) and p["pallet"]["forks"] == {"depth_m": 0.177}
    assert p["check"]["reason"] == "on_truck"  # the page says to back out instead
    assert rig.ask("place", item="drop", id="D1", forks={"depth_m": 0.177})["reason"] == "invalid"


def test_the_taped_gaps_move_the_pallet_sideways(rig):
    rig.run(1.5)
    assert rig.ask("place", item="pallet", id="P1", gaps={"left_m": 0.03, "right_m": 0.01})["reason"] == "pallet_not_registered"
    at = rig.v.pose
    ahead = geometry_of("bundled").axle_to_fork_tip_m + 0.2 + 0.15
    rig.ask("place", item="pallet", id="P1", pose=[at.x_m + ahead * math.cos(at.yaw_rad), at.y_m + ahead * math.sin(at.yaw_rad), at.yaw_rad])
    assert rig.ask("place", item="pallet", id="P1", gaps={"left_m": 0.03, "right_m": 0.01})["t"] == "ack"
    rig.run(0.1)
    got = rig.status()["placement"]["pallet"]["gaps"]
    assert got["side_m"] == got["moved_m"] == pytest.approx(0.01, abs=2e-4)
    far = ahead + 1.8
    rig.ask("place", item="pallet", id="P1", pose=[at.x_m + far * math.cos(at.yaw_rad), at.y_m + far * math.sin(at.yaw_rad), at.yaw_rad])
    assert rig.ask("place", item="pallet", id="P1", gaps={"left_m": 0.03, "right_m": 0.01})["reason"] == "gaps_not_here"


def test_both_placed_shows_the_route_and_clearing_removes_it(rig):
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    rig.run(0.2)
    c = rig.status()["placement"]["check"]
    assert c["state"] == "ok" and len(c["path"]) > 20
    assert rig.ask("place", item="drop", id="D1", pose=None)["t"] == "ack"
    rig.run(0.1)
    p = rig.status()["placement"]
    assert p["drop"] is None and p["check"]["path"] == []


def test_a_camera_candidate_becomes_the_registered_pose_until_the_pallet_is_moved(rig):
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    assert rig.ask("recognize", stage="B", pallet_id="P1")["t"] == "ack"
    rig.run(2.2)
    rec = rig.status()["recognition"]
    assert [c["suggested"] for c in rec["candidates"]] == [False, False]  # two in view: the operator looks
    got = rig.ask("pallet_register", pallet_id="P1", candidate_id=rec["candidates"][0]["candidate_id"])
    assert got["stage"] == "B" and rig.status()["recognition"]["registration"]["register_serial"] == got["register_serial"]
    assert rig.v.make_targets()["pallets"][0]["pose"]["x_m"] == pytest.approx(4.44)
    rig.ask("place", item="pallet", id="P1", pose=[4.5, 3.0, 0.0])
    rec = rig.status()["recognition"]
    assert rec["registration"] is None and rec["candidates"] == []


def test_one_mission_runs_to_its_end_with_the_three_confirmations(rig):
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    rig.run(0.2)
    assert rig.start()["t"] == "ack"
    assert rig.ask("place", item="drop", id="D1", pose=None)["reason"] == "mission_active"
    kinds, s = rig.finish(), rig.status()
    assert kinds == ["lifted", "settled", "withdrawn"] and s["mission"]["status"] == "done"
    home = rig.v.world.home
    assert math.hypot(rig.v.pose.x_m - home.x_m, rig.v.pose.y_m - home.y_m) < 0.1
    assert s["placement"]["pallet"] is None and s["placement"]["drop"] is not None  # the next pallet is placed anew


def test_a_pallet_moved_after_the_confirmation_needs_it_again(rig):
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    s = rig.status()
    old = {k: s[k] for k in ("targets_revision", "register_serial", "still_serial")}
    rig.ask("place", item="pallet", id="P1", pose=[4.5, 3.0, 0.0])
    assert rig.ask("operator_start", pallet_id="P1", **old)["t"] == "reject"


def test_the_survey_map_picture_matches_its_declaration(rig):
    from tools.teleop_site_map import decode_png

    d = rig.status()["map"]["site_map"]
    assert decode_png(rig.v.site_map_png()).shape[:2] == (d["height"], d["width"])


def test_a_far_look_goes_to_the_front_only_and_the_near_look_carries_on(rig):
    """As the vehicle: B binds its drawn geometry and its registration and ends in front of the pallet; C loads."""
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    rig.look("B")
    s = rig.status()
    bound = {k: s[k] for k in ("targets_revision", "register_serial", "still_serial")}
    assert rig.ask("operator_start", pallet_id="P1", **bound)["reason"] == "b_geometry_changed"
    assert rig.start()["t"] == "ack"
    assert rig.finish() == []
    s = rig.status()
    assert (s["mission"]["status"], s["mission"]["end_reason"]) == ("done", "approach_only_done")
    assert s["recognition_handoff"] and s["placement"]["pallet"] and 1.4 < 4.44 - rig.v.pose.x_m < 1.7
    rig.look("C")
    assert rig.start()["t"] == "ack"
    assert rig.finish() == ["lifted", "settled", "withdrawn"]
    assert rig.status()["mission"]["end_reason"] == "complete" and rig.status()["placement"]["pallet"] is None


def test_a_pallet_put_down_is_not_shown_at_its_old_place_when_the_mission_then_fails(rig):
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    rig.start()
    while (ask := rig.status()["operator_request"]) is None or ask["kind"] != "withdrawn":
        if ask:
            rig.ask("operator_answer", verdict="confirm", **ask)
        rig.run(0.5)
    rig.ask("operator_answer", verdict="reject", **ask)
    s = rig.status()
    assert s["mission"]["status"] == "failed" and s["placement"]["pallet"] is None


def test_a_pallet_put_down_is_cleared_at_once_and_a_cancel_does_not_bring_it_back(rig):
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0], kind="t11_06")
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    rig.start()
    while rig.status()["mission"]["phase"] != "withdraw":
        if ask := rig.status()["operator_request"]:
            rig.ask("operator_answer", verdict="confirm", **ask)
        rig.run(0.5)
    p = rig.status()["placement"]
    assert p["pallet"] is None and p["default_kind"] == "t11_06"  # still the size of what lies in the drop
    assert rig.ask("mission_cancel", mission_id=rig.v.mission["mission_id"])["t"] == "ack"
    s = rig.status()
    assert s["mission"]["status"] == "cancelled" and s["placement"]["pallet"] is None and s["operator_request"] is None


def test_a_far_look_needs_only_the_way_to_the_pallet_and_is_used_once(rig):
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[5.2, 5.2, 0.0])  # on the box: no way to it
    rig.look("B")
    rig.start()
    rig.finish()
    assert rig.status()["mission"]["end_reason"] == "approach_only_done"
    s = rig.status()
    bound = {k: s[k] for k in ("targets_revision", "register_serial", "still_serial")}
    assert rig.ask("operator_start", pallet_id="P1", **bound)["reason"] == "b_inputs_unknown"


def test_a_run_without_the_camera_takes_a_start_under_its_bypass_only():
    rig = Rig(camera=False)
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    rig.run(0.2)
    assert rig.status()["recognition"] is None and rig.status()["placement"]["start_bypass"] == ["d5_pocket"]
    assert rig.ask("recognize", stage="B", pallet_id="P1")["reason"] == "recognition_off"
    assert rig.start()["reason"] == "d5_pocket:no_depth_source"
    assert rig.ask("check_bypass", check="d5_pocket", on=True)["t"] == "ack"
    assert rig.status()["placement"]["start_bypass"] == [] and rig.start()["t"] == "ack"


def test_the_suggested_move_starts_from_the_pose_that_was_judged(rig):
    rig.ask("place", item="pallet", id="P1", pose=[3.0, 4.8, 0.0])
    rig.ask("recognize", stage="B", pallet_id="P1")
    rig.run(2.2)
    second = rig.status()["recognition"]["candidates"][1]
    rig.ask("pallet_register", pallet_id="P1", candidate_id=second["candidate_id"])
    c = rig.status()["placement"]["check"]
    assert c["state"] == "bad" and c["pose"] == second["pose"] and c["move"]
    x, y, yaw = c["pose"]
    rig.ask("place", item="pallet", id="P1", pose=[x + c["move"][0], y + c["move"][1], yaw])
    assert rig.status()["placement"]["check"]["state"] == "ok"


def test_the_next_pallet_goes_at_one_press_and_the_one_put_down_stays_on_the_map(rig):
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    rig.run(0.2)
    rig.start()
    rig.finish()
    s = rig.status()
    assert s["mode"] == "STOPPED" and s["permit"] == {"state": "LATCHED", "reason": "mission_end:complete", "start_rearms": True}
    (put,) = s["placement"]["put_down"]
    assert put["pose"] == pytest.approx([4.6, 1.2, -math.pi / 2], abs=1e-3) and put["under"] is None
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    assert rig.status()["placement"]["put_down"][0]["under"] == "drop"  # the old drop again: the page says what lies there
    rig.ask("place", item="drop", id="D1", pose=[3.6, 1.2, -math.pi / 2])
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    assert rig.status()["placement"]["put_down"][0]["under"] is None
    rig.run(0.2)
    assert rig.start()["t"] == "ack"
    rig.finish()
    assert rig.status()["mission"]["end_reason"] == "complete"
    assert len(rig.status()["placement"]["put_down"]) == 2
    assert rig.ask("place", item="pallet", id=put["id"], pose=None)["t"] == "ack"
    assert [q["id"] for q in rig.status()["placement"]["put_down"]] != [put["id"]]
    rig.ask("stop")
    assert rig.status()["permit"]["start_rearms"] is False  # the operator's own stop is released by itself


def test_the_pick_height_is_chosen_and_the_floor_is_one_put_downs():
    rig = Rig()
    assert rig.ask("place", item="pallet", id="P1", pose=None, surface_m=0.12)["t"] == "ack"
    assert rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])["t"] == "ack"
    st = rig.v.real_status()["placement"]
    assert (st["pick_height"]["chosen_m"], st["pick_height"]["now_m"], st["start_bypass"]) == (0.12, 0.12, ["d5_pocket"])
    assert rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0], surface_m=0.2)["reason"] == "lift_plan:surface_too_high"
    assert rig.ask("place", item="drop", id="D1", pose=[4.4, 1.0, 0.0], surface_m=0.2)["reason"] == "lift_plan:surface_too_high"
    rig.v.put_down = [{"id": "P1-2", "pose": [4.4, 3.0, 0.0]}]
    assert rig.v.real_status()["placement"]["pick_height"]["now_m"] == 0.0
    assert rig.ask("pallet_register", pallet_id="P1-2", pose=[5.4, 3.0, 0.0], surface_m=0.2)["t"] == "ack"
    assert rig.v.real_status()["placement"]["pick_height"]["now_m"] == 0.0 and rig.v.put_down[0]["pose"][0] == 5.4
    rig.v.start_bound, serial = {"old": 1}, rig.v.register_serial
    assert rig.ask("place", item="pallet", id="P1-2", pose=None, surface_m=0.1)["reason"] == "unsupported"
    assert rig.ask("place", item="pallet", id="P1-2", pose=None)["t"] == "ack"  # raised now: confirmed again
    assert rig.v.start_bound is None and rig.v.register_serial > serial
    assert rig.ask("place", item="pallet", id="P1", pose=None, surface_m=False)["reason"] == "invalid"


def test_a_pallet_put_on_a_support_is_picked_from_it_and_the_support_stays(rig):
    """docs/plans/2026-12-17-raised-drop.md 2, 3, as the truck's own placement does."""
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    assert rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2], surface_m=0.1, support_m=[0.5, 0.6])["t"] == "ack"
    st = rig.status()["placement"]
    assert (st["drop_height"]["chosen_m"], st["support_size"]["drop"], st["stands"]) == (0.1, [0.5, 0.6], [])
    rig.run(0.2)
    rig.start()
    rig.finish()
    st = rig.status()["placement"]
    (put,), (stand,) = st["put_down"], st["stands"]
    assert put["surface_m"] == stand["surface_m"] == 0.1 and (stand["depth_m"], stand["width_m"]) == (0.5, 0.6)
    assert rig.ask("place", item="drop", id="D1", pose=[3.6, 1.2, -math.pi / 2], surface_m=0)["t"] == "ack"
    assert rig.ask("place", item="pallet", id="P1", pose=put["pose"])["t"] == "ack"
    assert rig.status()["placement"]["pick_height"]["now_m"] == 0.1 and rig.status()["placement"]["pick_height"]["chosen_m"] == 0.0
    assert rig.ask("place", item="support", id="none", pose=None)["reason"] == "unknown_support"
    assert rig.ask("place", item="support", id=stand["id"], pose=None)["t"] == "ack" and rig.status()["placement"]["stands"] == []
    assert rig.status()["placement"]["pick_height"]["now_m"] == 0.0  # it stands there without it: on the floor
    assert rig.ask("place", item="support", id=stand["id"])["reason"] == "invalid"


def _transporting(rig):
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    rig.run(0.2)
    assert rig.start()["t"] == "ack"
    for _ in range(400):
        rig.run(0.5)
        s = rig.status()
        if s["operator_request"]:
            rig.ask("operator_answer", verdict="confirm", **s["operator_request"])
        if s["mission"]["phase"] == "transport" and rig.v.applied_speed_mps:
            return s["mission"]["mission_id"]
    raise AssertionError(s["mission"])


def test_a_lost_operator_is_waited_for_and_one_press_goes_on(rig):
    """docs/plans/2026-12-17-operator-loss-pause.md: the control back alone moves nothing; [이어가기] does."""
    mid = _transporting(rig)
    rig.v.inject("lose_operator")
    rig.run(1.0)
    w, at = rig.status()["operator_wait"], rig.v.pose
    assert w["phase"] == "transport" and w["loaded"] is True and w["resume"] is False and 8.9 < w["left_s"] < 9.1
    rig.lease = rig.ask("lease_request")["lease_id"]
    rig.run(1.0)
    assert rig.v.pose == at and rig.status()["operator_wait"]["resume"] is False
    assert rig.ask("mission_resume", mission_id="another")["reason"] == "invalid"
    assert rig.ask("mission_resume", mission_id=mid)["t"] == "ack"
    assert rig.status()["operator_wait"]["resume"] is True
    rig.run(3.0)
    assert rig.status()["operator_wait"] is None and rig.v.pose != at and rig.status()["mission"]["phase"] == "transport"


def test_the_wait_ends_the_mission_ten_seconds_after_the_first_loss(rig):
    mid = _transporting(rig)
    rig.v.inject("lose_operator")
    first = rig.status()["operator_wait"]["id"]
    rig.run(4.0)
    rig.lease = rig.ask("lease_request")["lease_id"]
    assert rig.ask("mission_resume", mission_id=mid)["t"] == "ack"
    rig.v.inject("lose_operator")
    rig.run(1.0)
    w = rig.status()["operator_wait"]
    assert w["id"] == first and w["losses"] == 2 and w["resume"] is False and w["left_s"] < 5.1
    rig.run(5.5)
    s = rig.status()
    assert s["operator_wait"] is None and s["mission"]["end_reason"] == "real:operator_lost" and s["mission"]["phase"] == "transport"
    assert s["permit"] == {"state": "LATCHED", "reason": "operator_lost", "start_rearms": False}


@pytest.mark.parametrize("end", ["stop", "disarm", "lease_release"])
def test_a_stop_or_the_control_given_up_ends_the_wait(rig, end):
    mid = _transporting(rig)
    rig.v.inject("lose_operator")
    rig.lease = rig.ask("lease_request")["lease_id"]
    assert rig.ask("mission_resume", mission_id=mid)["t"] == "ack"
    assert rig.ask(end, source="console")["t"] == "ack"
    at = rig.v.pose
    rig.lease = rig.ask("lease_request").get("lease_id", rig.lease)
    rig.run(3.0)
    s = rig.status()
    assert s["operator_wait"] is None and s["mission"]["status"] == ("recovery_required" if end == "stop" else "failed") and rig.v.pose == at


@pytest.mark.parametrize("phase, status", [("approach", "cancelled"), ("insert", "recovery_required"), ("transport", "recovery_required")])
def test_a_stop_ends_the_mission_as_on_the_truck(rig, phase, status):
    """``RealLoop._end_now``: a mission kept alive after STOP left the page with nothing to press (2026-12-24)."""
    rig.ask("place", item="pallet", id="P1", pose=[4.4, 3.0, 0.0])
    rig.ask("place", item="drop", id="D1", pose=[4.6, 1.2, -math.pi / 2])
    rig.run(0.2)
    rig.start()
    for _ in range(4000):
        if rig.status()["mission"]["phase"] == phase:
            break
        rig.run(0.1)
        if ask := rig.status()["operator_request"]:
            assert rig.ask("operator_answer", verdict="confirm", **ask)["t"] == "ack"
    rig.ask("stop")
    rig.run(1.0)  # it stands
    s = rig.status()
    assert (s["mission"]["status"], s["mission"]["end_reason"], s["mode"]) == (status, "real:stop", "STOPPED")
    assert (s["field_recovery"] is None) == (status == "cancelled")
    if s["field_recovery"] is not None:
        assert rig.ask("recovery", recovery_id=s["field_recovery"], action="done")["t"] == "ack"
    assert rig.ask("rearm")["t"] == "ack" and rig.status()["mode"] == "PAUSED"


def test_a_truck_with_no_recovery_record_takes_no_mission_before_the_forks_are_seen_free():
    rig = Rig(camera=False, first_start=True)
    cid = rig.status()["field_recovery"]
    assert rig.ask("mission_submit", pallet_id="P1", destination_id="D1")["reason"] == "recovery_required"
    assert rig.ask("recovery", recovery_id=cid + 1, action="done")["reason"] == "stale_recovery"
    assert rig.ask("recovery", recovery_id=cid, action="done")["t"] == "ack"
    assert rig.status()["field_recovery"] is None
    assert Rig().status()["field_recovery"] is None
