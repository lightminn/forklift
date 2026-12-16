"""The operating-mode fake vehicle (docs/plans/2026-12-17-map-placement.md 5, PR-1): place, judge, confirm and one
mission to its end. The page is developed against it; it is no evidence for the vehicle's own loop."""

from __future__ import annotations

import math

import pytest

from console.mock_vehicle.core import Config
from console.mock_vehicle.operating import OperatingVehicle


class Rig:
    def __init__(self):
        self.t, self.n = 0.0, 0
        self.v = OperatingVehicle(lambda: self.t, lambda: f"tok{self.n}", Config(request_tokens=True), session_epoch=7)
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
        bound = {k: s[k] for k in ("targets_revision", "register_serial", "still_serial")}
        assert self.ask("operator_start", pallet_id="P1", **bound)["t"] == "ack"
        return self.ask("mission_submit", pallet_id="P1", destination_id="D1", targets_revision=s["targets_revision"])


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
    assert [c["suggested"] for c in rec["candidates"]] == [True, False]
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
    kinds = []
    for _ in range(400):
        rig.run(1.0)
        s = rig.status()
        if s["operator_request"]:
            kinds.append(s["operator_request"]["kind"])
            assert rig.ask("operator_answer", verdict="confirm", **s["operator_request"])["t"] == "ack"
        if s["mission"]["status"] == "done":
            break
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
