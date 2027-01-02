"""tools/goto_drive.py's own parts (drive-to-spot plan D1, D2, D7): the belief carried by the rear encoders and the
drive_map/1 file's checks. The client end to end is tests/integration/test_goto_drive_hil.py."""

from __future__ import annotations

import dataclasses
import json
import math
import time
import types
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import goto_drive as gd  # noqa: E402

sys.path.insert(0, str(REPO / "tests" / "unit" / "survey"))
import drive_map_fixture as fx  # noqa: E402


@pytest.fixture(autouse=True)
def one_search(monkeypatch):
    """One search a way: the tests here count them and answer them in turn. The second, for bend to spare, is test_goto.py's and the one's that asks for it."""
    monkeypatch.setattr(gd, "full_bend", lambda: True)


def _state(x, y, yaw, restarts=0, driven=0.0):
    return {"odom_wheel": {"x_m": x, "y_m": y, "yaw_rad": yaw, "stamp_s": 1.0, "restarts": restarts,
                           "driven_m": driven}}


def test_the_belief_carries_the_match_by_the_encoders_and_drops_on_a_restart():
    b = gd.Belief()
    s0 = _state(1.0, 0.0, math.pi / 2)
    assert b.pose(s0) is None
    assert b.set((5.0, 2.0, 0.0), s0)
    assert b.pose(s0) == pytest.approx((5.0, 2.0, 0.0))
    # the encoders moved 1 m along their own heading (+y in their frame): +x in the map
    s1 = _state(1.0, 1.0, math.pi / 2, driven=1.0)
    assert b.pose(s1) == pytest.approx((6.0, 2.0, 0.0))
    b.track(s0)
    b.track(s1)
    assert b.path_m == pytest.approx(1.0)
    # a restart (one encoder dropped): no belief until the next match; the path after it still counts from there
    s2 = _state(0.0, 0.0, 0.0, restarts=1, driven=0.0)
    assert b.pose(s2) is None and b.last == pytest.approx((6.0, 2.0, 0.0))
    b.track(s2)
    b.track(_state(0.3, 0.0, 0.0, restarts=1, driven=0.3))
    assert b.path_m == pytest.approx(1.3)


def _write(tmp_path, **over):
    meta = {**fx.bind({"format": "drive_map/1", "bundle": "b", "map_id": fx.MAP, "zone": [-1, 4, -1, 3],
                       "start_pose": [0.34, 0.0, 0.0]}, tmp_path), **over}
    p = tmp_path / "drive_map.json"
    p.write_text(json.dumps(meta))
    return p


def test_a_drive_map_resolves_its_bundle_beside_it_and_checks_its_fields(tmp_path):
    meta = gd.read_drive_map(_write(tmp_path))
    assert meta["bundle"] == str(tmp_path / "b") and meta["start_pose"] == (0.34, 0.0, 0.0)
    assert "end_pose" not in meta
    for bad in ({"format": "x"}, {"zone": [0, 0, 0, 1]}, {"zone": [0, 1, 2, 1]}, {"start_pose": [0, 0]},
                {"start_pose": [0, 0, float("nan")]},
                {"map_id": 3}, {"end_pose": "here"}):
        with pytest.raises(ValueError):
            gd.read_drive_map(_write(tmp_path, **bad))


def test_the_child_refuses_to_start_without_its_token(tmp_path, monkeypatch, capsys):
    monkeypatch.delenv(gd.TOKEN_ENV, raising=False)
    code = gd.main(["--port", "1", "--drive-map", str(_write(tmp_path)), "--report", str(tmp_path / "r.json")])
    assert code == 2 and gd.TOKEN_ENV in capsys.readouterr().err


def test_the_first_state_seen_counts_the_path_the_encoders_already_drove():
    """A truck nudged by hand before the client's first look (a DEGRADE session's first wheel turn): the start seed's
    budget counts that path too, so the look is not refused as out of bound."""
    b = gd.Belief()
    b.track(_state(0.2, 0.0, 0.0, driven=0.6))
    assert b.path_m == pytest.approx(0.6)
    b.track(_state(0.3, 0.0, 0.0, driven=0.7))
    assert b.path_m == pytest.approx(0.7)


def _client(state):
    from types import SimpleNamespace

    from forklift_core.plant import steer_link as sl
    from forklift_core.plant.real_vehicle import load_real_vehicle

    veh = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
    link = sl.load(use="loose")
    c = SimpleNamespace(belief=gd.Belief(), at_belief=None, kept_path=0.0, drove_path=None, seen_at=[], narrow_to=None, go_out=None, shown=None, not_here=[], vehicle=veh, q_sent=None, push=gd.SteerPush(), going=False,
                        steer=sl.ClientSteer(link, wheelbase_m=float(veh.steering.wheelbase_m),
                                             q_max_rad=math.radians(25.0)))
    c.state, c.platforms = lambda: state, lambda: []
    c.drop_best = lambda s: gd.GotoClient.drop_best(c, s)
    return c


def test_the_steering_is_settled_only_once_this_legs_angle_was_sent_and_reached():
    """Codex BC r1 P2-13 / r2 P2-5: nothing sent yet in the leg, or the motor short of the angle sent, is unsettled
    (the tour driver waits, steering)."""
    s = {**_state(0.0, 0.0, 0.0), "steering_rad": [math.radians(2.0)]}
    c = _client(s)
    assert gd.GotoClient.leg_state(c, s)["applied"]["curvature_inv_m"] == math.inf
    c.q_sent = math.radians(2.0) - gd.GOTO_SETTLE_RAD[0] - 0.01
    assert gd.GotoClient.leg_state(c, s)["applied"]["curvature_inv_m"] == math.inf
    c.q_sent = math.radians(2.5)
    assert math.isfinite(gd.GotoClient.leg_state(c, s)["applied"]["curvature_inv_m"])


def test_the_turn_speed_is_judged_on_the_wheel_as_the_bridge_judges_it():
    """Codex BC r2 P2-7: the bridge places scans on the wheel's angle through the link; the client's cap uses the
    same angle (a motor-angle bound would ask a speed under the truck's start duty)."""
    from forklift_core.survey.link_drive import TURN_SHARE

    turn = {"yaw_rate_max_rad_s": 0.5, "lag_mps": 0.0, "margin_rad": 0.0, "kappa_map_inv_m": 10.0}
    c = _client({"scan_turn": turn})
    c.steer.observe(math.radians(20.7))
    k_wheel = c.steer.curvature()
    cap = gd.GotoClient.turn_cap_mps(c, k_wheel)
    q_eq = c.vehicle.steering.angle(k_wheel)
    assert cap == pytest.approx(TURN_SHARE * 0.5 / c.vehicle.steering.curvature_bound([q_eq], 0.0))
    motor_k = c.vehicle.steering.curvature(math.radians(20.7))
    assert cap > TURN_SHARE * 0.5 / motor_k  # the motor angle would have asked less
    assert gd.GotoClient.turn_cap_mps(_client({}), k_wheel) is None


def test_a_turn_is_never_slowed_below_the_speed_the_truck_rolls_at_while_the_scans_allow_it():
    """Codex page r2 P2: at 0.3616 1/m the cap was 0.088 m/s, under the 0.09 below which the truck stuck."""
    from forklift_core.survey.link_drive import MIN_ROLL_MPS

    c = _client({"scan_turn": {"yaw_rate_max_rad_s": 0.0612, "lag_mps": 0.064, "margin_rad": 0.0, "kappa_map_inv_m": 0.3616}})
    assert 0.9 * 0.0612 / 0.3616 - 0.064 < MIN_ROLL_MPS < 0.0612 / 0.3616 - 0.064
    assert gd.GotoClient.turn_cap_mps(c, 0.3616) == pytest.approx(MIN_ROLL_MPS)
    c.state()["scan_turn"]["lag_mps"] = 0.12  # the scans' own bound is lower: that one
    assert gd.GotoClient.turn_cap_mps(c, 0.3616) == pytest.approx(0.0612 / 0.3616 - 0.12)


def test_the_seeds_are_carried_by_the_encoders_until_they_restart():
    """A truck nudged by hand before its first look (DEGRADE's first wheel turn) is looked for where the encoders say
    it went from the survey's start; after an encoder restart that path is lost and the seed is taken as it is."""
    from types import SimpleNamespace

    c = SimpleNamespace(seeds=[("start", (2.0, 1.0, math.pi / 2))])
    got = gd.GotoClient.seeds_now(c, _state(0.3, 0.0, 0.0, driven=0.5))
    assert got[0][0] == "start" and got[0][1] == pytest.approx((2.0, 1.3, math.pi / 2))
    assert got[1] == ("start_as_surveyed", (2.0, 1.0, math.pi / 2))  # the operator may have put it back (D8)
    assert gd.GotoClient.seeds_now(c, _state(0.3, 0.0, 0.0, restarts=1)) == [("start", (2.0, 1.0, math.pi / 2))]


def test_a_truck_held_short_inside_the_promise_has_arrived_with_a_warning():
    """ws1 job 30905: legs boxed in by the forks' unseen band, the truck 0.13 m off -- arrived short, not failed."""
    t = (3.6, -1.2, -0.785)
    assert gd.arrival((3.65, -1.22, -0.8), t, False, None) == ("arrived", None)
    assert gd.arrival((3.70, -1.28, -0.80), t, False, "look") is None  # a look leg: drive on
    assert gd.arrival((3.70, -1.28, -0.80), t, False, "stalled") == ("arrived", "short")
    assert gd.arrival((3.70, -1.28, -0.80), t, False, None) is None  # no leg yet: it is driven
    assert gd.arrival((3.80, -1.28, -0.80), t, False, "stalled") is None  # outside the promise: failed as before
    assert gd.arrival((3.70, -1.28, -0.785 + 0.2), t, True, "stalled") is None  # the heading asked: 11 deg off
    assert gd.arrival((3.70, -1.28, -0.785 + 0.1), t, True, "stalled") == ("arrived", "short")
    assert gd.arrival(None, t, False, "stalled") is None
    assert gd.arrival((3.70, -1.28, -0.80), t, False, "arrived") == ("arrived", "short")  # plan end, still off
    for end in ("steer_timeout", "feedback_missing", "disarmed", "stop_timeout", "left_teleop", "state_stale"):
        assert gd.arrival((3.70, -1.28, -0.80), t, False, end) is None, end  # a device or control loss is no arrival


def test_the_steering_settles_on_a_moving_command_and_again_after_a_direction_change():
    """Codex E r4 P2-3: the driver's standing command (a new leg's first, the old curvature) settles nothing; the
    first command that asks to move must see the motor within 1 deg, then 3 deg holds; a reverse settles again."""
    d = math.radians
    st = gd.SteerSettle()
    assert not st.allow(0.0, d(0.0))  # the standing first command reached: not settled
    assert not st.allow(0.05, d(2.92))  # the tracking target 2.9 deg away: no speed
    assert st.allow(0.05, d(0.8)) and st.allow(0.05, d(2.5))  # settled, then held within 3 deg
    assert st.allow(0.05, d(5.5)) and not st.allow(0.05, d(6.5))  # rolling it comes back; stopped beyond 6 deg
    assert not st.allow(0.05, d(4.0)) and st.allow(0.05, d(2.9))  # and then goes on within 3
    assert not st.allow(-0.05, d(2.0))  # reverse: settle again
    assert st.allow(-0.05, d(0.5))


def test_the_leg_fail_limit_arrives_short_only_on_a_fresh_accepted_look():
    """Codex E r4 P1-1: three legs that got nowhere end on a standing look -- arrived short only when it is accepted
    inside the promise; the encoders' dead reckoning alone is never an arrival."""
    import asyncio
    from types import SimpleNamespace

    t = (3.6, -1.2, 0.0)

    def client(look, pose, control=True, refused=0, rivals=()):
        async def look_(why):
            return look

        c = SimpleNamespace(look=look_, look_again=look_, state=lambda: {}, belief=SimpleNamespace(pose=lambda s: pose, path_m=0.0),
                            in_control=lambda s: control, refused_row=refused, _accepted_path=lambda: 0.0, rivals=rivals)
        c.lost = lambda st: gd.GotoClient.lost(c, st)
        return c

    end = lambda c, leg="stalled": asyncio.run(gd.GotoClient.fail_limit_end(c, t, False, leg))  # noqa: E731
    assert end(client("accepted", (3.7, -1.28, 0.0))) == ("arrived", None, "short")
    assert end(client("no_scans", (3.7, -1.28, 0.0))) == ("failed", "stalled", None)  # no fresh look: not arrived
    assert end(client("accepted", (3.8, -1.3, 0.0))) == ("failed", "stalled", None)  # outside the promise
    assert end(client("accepted", (3.7, -1.28, 0.0)), "steer_timeout") == ("failed", "steer_timeout", None)
    # a STOP during the look, and the third refusal in a row: the main loop's rules (Codex E r5 P2-3/4)
    assert end(client("accepted", (3.7, -1.28, 0.0), control=False)) == ("stopped", "left_teleop", None)
    assert end(client("refused", (3.7, -1.28, 0.0), refused=3)) == ("failed", "lost", None)
    assert end(client("accepted", (3.7, -1.28, 0.0), rivals=[1])) == ("failed", "place_ambiguous", None)
    # short of the goal too (Codex on #1111): not "stalled at" a place that may be the wrong one
    far = (1.0, -1.3, 0.0)
    assert end(client("accepted", far, rivals=[1])) == ("failed", "place_ambiguous", None)
    assert end(client("accepted", far, rivals=[1]), "at_goal") == ("failed", "place_ambiguous", None)
    assert end(client("accepted", far, rivals=[1]), "steer_timeout") == ("failed", "steer_timeout", None)
    assert end(client("no_scans", far, rivals=[1])) == ("failed", "stalled", None)  # no fresh look says so
    blocked = lambda pose: asyncio.run(gd.GotoClient.fail_limit_end(client("accepted", pose, rivals=[1]), t, False, "stalled", True))  # noqa: E731
    assert blocked(far) == ("failed", "way_blocked", None)  # what stands in the way is told
    assert blocked((3.7, -1.28, 0.0)) == ("failed", "place_ambiguous", None)


def test_a_leg_held_backing_into_unseen_cells_discourages_reverse_for_the_goal():
    """2026-12-22 HIL: the last correction planned in reverse, refused every time on the cells behind the truck the
    LiDAR never sees -- the next plans of the goal cost reverse at REVERSE_AVOID_PENALTY."""
    def ev(kind, d, why):
        return {"event": kind, "permit": {"direction": d, "blocked": why}}

    assert gd.backing_refused_unseen([{"event": "departed"}, ev("permit_blocked", -1, "unknown"),
                                      ev("stalled", -1, "unknown")])
    # the permit at the stall itself, not the first block (Codex E r5 P2-2)
    assert not gd.backing_refused_unseen([ev("permit_blocked", -1, "unknown"), ev("stalled", 1, "occupied")])
    assert gd.backing_refused_unseen([ev("permit_blocked", 1, "occupied"), ev("stalled", -1, "unknown")])
    assert not gd.backing_refused_unseen([ev("stalled", -1, "occupied")]) and not gd.backing_refused_unseen([])
    assert not gd.backing_refused_unseen([ev("permit_blocked", -1, "unknown")])  # no stall: nothing
    import dataclasses

    from forklift_core.planning.hybrid_astar import PlannerConfig

    cfg = dataclasses.replace(PlannerConfig(), reverse_penalty=gd.REVERSE_AVOID_PENALTY)
    assert cfg.reverse_penalty == gd.REVERSE_AVOID_PENALTY > PlannerConfig().reverse_penalty


def test_a_backing_block_on_survey_cells_reads_as_unseen():
    """Plan (a) 2.3 (Codex design r3 P2-1): a reverse held on cells the survey fallback made OCCUPIED is avoided as
    the never-seen ``unknown`` is; a real occupied block behind is not."""
    def ev(why, **f):
        return {"event": "stalled", "permit": {"direction": -1, "blocked": why, **f}}

    assert gd.backing_refused_unseen([ev("occupied", map_cells=3)])
    assert not gd.backing_refused_unseen([ev("occupied", map_cells=0)]) and not gd.backing_refused_unseen([ev("occupied")])


def _fix_client(replies):
    """A client whose status() answers from ``replies`` (the last one again and again), standing still."""
    from types import SimpleNamespace

    c = _client(_state(1.0, 0.5, 0.2, restarts=2, driven=3.5))
    sent, zeros = [], []

    async def status(gid, phase, timeout=5.0, **f):
        sent.append((gid, phase, f))
        return replies.pop(0) if len(replies) > 1 else replies[0]

    async def hold_zero():
        zeros.append(1)

    c.status, c.hold_zero, c.report = status, hold_zero, {"goto": {}}
    c.p = SimpleNamespace(closed_code=None)
    return c, sent, zeros


def test_each_look_sends_its_fix_until_the_bridge_has_it():
    """Plan (a) 2.4: the accepted look's corr / restarts / the encoders' own path at the look. A busy bridge or no
    answer keeps the older fix, so it is sent again, standing (Codex impl r1 P1-1)."""
    import asyncio

    c, sent, zeros = _fix_client([{"t": "reject", "reason": "busy"}, None, {"t": "ack"}])
    c.belief.set((4.0, 1.0, 0.5), c.state())
    c.last_fix = {"look_id": "k1", "status": "accepted", "corr": [float(v) for v in c.belief.corr],
                  "restarts": c.belief.restarts, "driven_m": float(c.belief.fix_driven), "stamp_s": 1.0}
    assert asyncio.run(gd.GotoClient.send_fix(c, "g1")) is True
    assert len(sent) == 3 and len(zeros) == 2 and c.report["goto"]["fix_unacked"] == 2
    assert all(f["fix"] is c.last_fix for _g, _p, f in sent)
    gid, phase, f = sent[-1]
    assert (gid, phase) == ("g1", "looking") and f["fix"]["driven_m"] == 3.5 and f["fix"]["restarts"] == 2
    assert f["pose"] == pytest.approx([4.0, 1.0, 0.5])


@pytest.mark.parametrize("reply, most", [({"t": "reject", "reason": "busy"}, 99), ({"t": "reject", "reason": "stale_lease"}, 1),
                                         ({"t": "reject", "reason": "invalid"}, 1)])
def test_a_fix_the_bridge_never_takes_ends_the_wait(monkeypatch, reply, most):
    import asyncio

    monkeypatch.setattr(gd, "FIX_ACK_S", 0.25)
    c, sent, _ = _fix_client([reply])
    c.last_fix = {"look_id": "k1", "status": "refused"}
    assert asyncio.run(gd.GotoClient.send_fix(c, "g1")) is False
    assert 1 <= len(sent) <= most


def test_an_ack_past_the_deadline_is_late(monkeypatch):
    """Codex impl r2 P2-2."""
    import asyncio

    monkeypatch.setattr(gd, "FIX_ACK_S", 0.01)
    c, sent, _ = _fix_client([{"t": "ack"}])
    waits = []

    async def slow(gid, phase, timeout=5.0, **f):
        waits.append(timeout)
        await asyncio.sleep(0.03)
        return {"t": "ack"}

    c.status, c.last_fix = slow, {"look_id": "k1", "status": "refused"}
    assert asyncio.run(gd.GotoClient.send_fix(c, "g1")) is False and waits[0] <= 0.05


def _two_bays():
    """Two alike rooms 4 m apart joined by a passage, a post behind the end's truck only (Codex impl r2 P1-1)."""
    from room_sim import Room

    half = [(2.2, 2.6, -1.4, -1.0), (1.0, 1.3, 0.9, 1.4)]
    boxes = half + [(x0, x1, y0 + 4.0, y1 + 4.0) for x0, x1, y0, y1 in half]
    return Room(-2.0, 4.0, -1.8, 5.8, boxes=boxes + [(-1.0, 4.0, 1.8, 2.2)])


def _bays_client():
    """GotoClient's looks and the operator's word on ``_two_bays``: ``look(truth, state, whole)`` stands the truck at ``truth``
    and answers the look's status."""
    import asyncio
    import types

    from room_sim import FOOTPRINT, MOUNT

    from forklift_core.survey import goto as G
    from forklift_core.survey.standing_match import StandingMatcher

    rm = _two_bays()
    dmap = G.DriveMap(np.where(rm.occ.T, 100, 0).astype(np.int8), (rm.x0, rm.y0, 0.0), rm.res, (-2, 4, -1.8, 5.8), "s")
    m = StandingMatcher(FOOTPRINT, MOUNT)
    m.preset(dmap.wall_points())
    at = _state(0.0, 0.0, 0.0)
    c = _client(at)
    c.G, c.matcher, c.rivals, c.localized, c.refused_row = G, m, [], False, 0
    c.doubt = None
    c.report, c._last_stamps = {"goto": {"looks": [], "warnings": []}}, None
    c.ensure_matcher = lambda: m
    c.seeds_now = lambda s: [("start", (0.0, 0.0, 0.0)), ("end", (0.0, 4.0, 0.0))]

    c.dmap, c.snapped, c.place_id, c.report["goto"]["looks"] = dmap, {}, None, []
    c.placed, c.disputed, c.drawn = (None, None), False, []
    c.p = types.SimpleNamespace(closed_code=None)
    for name in ("ruled_out", "take_place", "look_shown", "look_told", "as_told", "keep_best", "shown_pose", "last_look", "report_localize", "track", "look_map",
                 "corrected_m", "look_low", "keep_place", "drove_here", "saw", "goes_on", "_accepted_path"):
        setattr(c, name, types.MethodType(getattr(gd.GotoClient, name), c))
    c.sure, c.told, c.best, c.map_elsewhere = False, None, None, []
    c.live_path, c.found_here = 0.0, lambda *_: False  # as if not followed (``found`` has it)
    c.in_zone, c.args = lambda pose: True, types.SimpleNamespace(here=None)
    c.free_behind = lambda *_: None

    async def off_loop(fn):
        return fn()

    async def send(kind, **f):
        c.said = f

    c.off_loop, c.send = off_loop, send

    def look(truth, s=at, whole=False, everywhere=False):  # a stand's first tries; its last asks the whole map too
        async def stand():
            return [(*rm.scan(truth)[1:], (0.0, 0.0, 0.0))] * 3, s

        c.stand_scans, c.state = stand, lambda: s
        st = asyncio.run(gd.GotoClient.look(c, "start", whole, everywhere))
        asyncio.run(c.report_localize())
        return st

    return c, look


def test_a_look_that_holds_at_two_alike_places_says_so_until_one_is_left():
    """Codex impl r2 P1-1, a collision: the truck stands at the survey's end, the scans are accepted at its start too,
    and the start -- the first seed -- was taken for the truth with the survey's free cells of the wrong place."""
    c, look_ = _bays_client()
    m = c.matcher

    def look(truth):
        assert look_(truth) == "accepted"
        return c.last_fix

    fx = look((0.0, 4.0, 0.0))
    assert fx["ambiguous"] is True and len(c.rivals) == 1
    assert c.report["goto"]["looks"][0]["match_s"] >= 0 and "fit_s" not in c.report["goto"]["looks"][0]
    assert look((0.0, 4.0, 0.0))["ambiguous"] is True  # still both: still said
    # the other place no longer holds the scans: a wall there the truck does not see
    was = m.look

    def one_left(believed, scans, driven, commit=True, also=None, wide=True):
        res = was(believed, scans, driven, commit=commit, also=also, wide=wide)
        return res if believed[1] < 2.0 else type(res)("refused", "far", believed, (0, 0, 0))

    m.look = one_left
    assert look((0.0, 4.0, 0.0))["ambiguous"] is False and c.rivals == []


def test_the_operators_choice_between_two_places_holds_for_the_session():
    """D8: both places go to the page; the one pressed is the truck's, a later look -- the encoders restarted, the
    belief lost -- does not take the other one up again."""
    c, look = _bays_client()
    assert look((0.0, 4.0, 0.0)) == "accepted"
    assert [p[1] for p in c.said["candidates"]] == pytest.approx([0.0, 4.0], abs=0.05)
    from forklift_core.live.goto_session import GotoSession

    assert c.said["map_id"] == "s" and c.said["area_id"] == c.dmap.area_id  # what the bridge holds against its own
    bridge = GotoSession(map_id="s", zone=(-2, 4, -1.8, 5.8), child_token="t")
    assert bridge._localize(json.loads(json.dumps(c.said))) == (None, {})  # as it reads the client's report
    assert bridge.undecided() and bridge.view()["localize"]["look"]["status"] == "accepted"
    c.snapped["g1"] = {}
    c.take_place({"place_id": "p1", "pose": c.said["candidates"][1], "choose": True}, c.state())
    assert c.rivals == [] and c.snapped == {} and c.belief.pose(c.state())[1] == pytest.approx(4.0, abs=0.05)
    assert look((0.3, 4.0, 0.0), _state(0.3, 0.0, 0.0, driven=0.3)) == "accepted"
    assert "candidates" not in c.said and c.said["pose"][:2] == pytest.approx([0.3, 4.0], abs=0.05)
    assert c.said["taken"] == "p1"
    c.seeds_now = lambda s: [("start", (0.3, 0.0, 0.0))]
    # the whole map is asked after a restart: the other bay turned round fits too, ruled out here as well
    c.not_here.append(gd.compose((1.7, 0.0, math.pi), gd.invert(c.belief.last)))
    for localized in (True, False):  # a restart alone, then after a lost goal too: the survey's start is asked again
        c.localized = localized
        assert look((0.3, 4.0, 0.0), _state(0.0, 0.0, 0.0, restarts=1 + (not localized))) == "accepted"
        assert c.rivals == [] and c.belief.last[1] == pytest.approx(4.0, abs=0.05)
    # only the place ruled out holds: said so, not taken
    c.localized, was = False, c.matcher.look
    c.matcher.look = lambda b, *a, **k: (was(b, *a, **k) if b[1] < 2.0 else
                                         gd.dataclasses.replace(was(b, *a, **k), status="refused", reason="few_inliers"))
    assert look((0.3, 4.0, 0.0), _state(0.0, 0.0, 0.0, restarts=3)) == "refused"
    assert c.said["look"]["reason"] == "not_chosen" and c.said["status"] == "none"


def test_the_matches_on_the_way_are_held_against_the_place_chosen():
    """Codex page r2 P1: held against the first place's look, the first step took the truck back to it."""
    from forklift_core.survey.live_fix import LiveFix

    c, look = _bays_client()
    look((0.0, 0.0, 0.0))
    c.live, c.live_path = LiveFix(type("M", (), {"ready": True, "poll": lambda self: None})()), 1.0
    c.live.stood(c.belief.corr, c.belief.restarts, c.belief.fix_driven)
    _choose(c, 1)
    s = c.state()
    c.live.trail.add(0.0, gd.wheel_of(s))
    assert c.belief.pose(s)[1] == pytest.approx(4.0, abs=0.1) and c.live_path == 0.0
    assert c.live.step(0.0, c.belief.corr, c.belief.restarts, []) is None


def test_a_choice_keeps_the_place_the_belief_was_already_at():
    c, look = _bays_client()
    look((0.0, 0.0, 0.0))
    _choose(c, 0)
    assert c.belief.pose(c.state())[1] == pytest.approx(0.0, abs=0.05)
    assert c.ruled_out((0.0, 4.0, 0.0)) and not c.ruled_out((0.1, 0.0, 0.0)) and not c.ruled_out((3.0, 2.0, 0.0))


def test_a_place_the_operator_shows_is_looked_round_first():
    """2026-12-22: standing looks refused, and the truck had to go back to the survey's start by hand. The press is
    0.6 m and 15 deg off; the start's seed, which fits as well, does not overrule the operator."""
    c, look = _bays_client()
    c.seeds_now = lambda s: [("start", (0.0, 0.0, 0.0))]
    truth = (0.4, 4.2, 0.1)
    assert look(truth) == "refused" and c.said["status"] == "none" and c.said["look"]["place_id"] is None
    c.take_place({"place_id": "p1", "pose": [0.9, 3.9, 0.1 + math.radians(15.0)], "choose": False}, c.state())
    # driven 0.2 m on by hand since the press: the place goes along
    at = _state(0.2, 0.0, 0.0, driven=0.2)
    assert look((truth[0] + 0.2 * math.cos(0.1), truth[1] + 0.2 * math.sin(0.1), 0.1), at) == "accepted"
    lk = c.said["look"]
    assert lk["place_id"] == "p1" and lk["held_shown"] and 0.4 < lk["moved_m"] < 0.8
    assert c.said["pose"][:2] == pytest.approx([0.6, 4.22], abs=0.05) and c.rivals == [] and c.shown is None


def test_a_shown_place_that_does_not_fit_says_why_and_stays_the_first_asked():
    c, look = _bays_client()
    c.seeds_now = lambda s: []
    c.take_place({"place_id": "p1", "pose": [2.5, 2.5, 1.5], "choose": False}, c.state())
    assert look((0.0, 4.0, 0.0)) == "refused"
    lk = c.said["look"]
    assert lk["place_id"] == "p1" and lk["reason"] and not lk["held_shown"] and c.shown is not None
    c.seeds_now = lambda s: [("end", (0.0, 4.0, 0.0))]  # the ordinary seeds hold: taken, and said to be elsewhere
    assert look((0.0, 4.0, 0.0)) == "accepted"
    assert not c.said["look"]["held_shown"] and c.said["look"]["moved_m"] > 2.0 and c.shown is None


def test_a_place_shown_after_a_lost_goal_overrules_the_belief():
    c, look = _bays_client()
    c.seeds_now = lambda s: [("start", (0.0, 0.0, 0.0))]
    look((0.0, 0.0, 0.0))
    c.localized = False  # as drive() leaves it, the belief still carried
    c.take_place({"place_id": "p1", "pose": [0.2, 4.1, 0.0], "choose": False}, c.state())
    assert look((0.0, 4.0, 0.0)) == "accepted" and c.said["pose"][1] == pytest.approx(4.0, abs=0.05)


def test_a_place_the_operator_denied_is_not_taken_when_the_one_they_show_does_not_fit():
    """Neither of two drawn places is right, says the operator, and the place they show misses: the first of the two is
    not the truck's (review of 80c8206a4: it was accepted alone, 4 m from the truck, and [이동] was open)."""
    c, look = _bays_client()
    assert look((0.0, 4.0, 0.0)) == "accepted" and len(c.said["candidates"]) == 2
    c.take_place({"place_id": "p1", "pose": [2.5, 2.5, 1.5], "choose": False, "denies": True}, c.state())
    for _ in range(2):
        assert look((0.0, 4.0, 0.0)) == "refused" and c.said["status"] == "none"
        assert not c.said["look"]["held_shown"] and "candidates" not in c.said
        assert c.said["look"]["asks"]["share"] < 0.3  # hardly a wall fits there: asked once more
    # shown again, still off: taken on their word where a third of the walls fits, and what they denied before stays denied
    c.take_place({"place_id": "p2", "pose": [2.0, 1.8, -1.5], "choose": False, "denies": False}, c.state())
    assert look((0.0, 4.0, 0.0)) == "accepted" and c.said["look"]["told"]
    assert math.dist(c.said["pose"][:2], (2.0, 1.8)) < 0.6 and c.ruled_out((0.0, 4.0, 0.0))
    # shown beside one of the two after all: only that one fits there, so it is taken -- warned, and open to correction
    c.take_place({"place_id": "p3", "pose": [0.3, 3.8, 0.1], "choose": False, "denies": False}, c.state())
    assert look((0.0, 4.0, 0.0)) == "accepted" and c.said["pose"][1] == pytest.approx(4.0, abs=0.05)
    assert c.disputed and not c.said["look"]["held_shown"]
    assert c.rivals == [] and not c.ruled_out((0.0, 4.0, 0.0)) and c.ruled_out((0.0, 0.0, 0.0))


def test_a_press_near_the_truck_does_not_make_a_second_place_beside_it():
    """A seed that slid along the bay's wall and did not settle, 0.4 m off, was drawn as a second truck."""
    for shown in ([0.2, 4.1, 0.0], [0.6, 3.74, -0.35], [0.38, 4.38, 0.1]):
        c, look = _bays_client()
        c.take_place({"place_id": "p1", "pose": shown, "choose": False}, c.state())
        assert look((0.0, 4.0, 0.0)) == "accepted" and "candidates" not in c.said
        assert c.said["pose"][:2] == pytest.approx([0.0, 4.0], abs=0.05)


def test_only_a_denied_place_fitting_is_said_and_another_that_fits_is_taken():
    c, look = _bays_client()
    c.seeds_now = lambda s: [("start", (0.0, 0.0, 0.0))]
    assert look((0.0, 0.0, 0.0)) == "accepted"
    c.take_place({"place_id": "p1", "pose": [2.5, 2.5, 1.5], "choose": False, "denies": True}, c.state())
    assert look((0.0, 4.0, 0.0)) == "refused"
    assert c.report["goto"]["looks"][-1]["tried"][0][1] == "accepted"  # the start's seed fits, and is not taken
    c.seeds_now = lambda s: [("start", (0.0, 0.0, 0.0)), ("end", (0.0, 4.0, 0.0))]
    assert look((0.0, 4.0, 0.0)) == "accepted"  # the denied seed first in line does not hide the next one
    assert c.said["pose"][1] == pytest.approx(4.0, abs=0.05) and "candidates" not in c.said


def test_a_shown_place_that_misses_after_a_lost_goal_tries_the_belief_and_the_seeds():
    c, look = _bays_client()
    c.seeds_now = lambda s: [("start", (0.0, 0.0, 0.0))]
    look((0.0, 0.0, 0.0))
    c.localized = False  # as drive() leaves it
    c.seeds_now = lambda s: [("end", (0.0, 4.0, 0.0))]
    c.take_place({"place_id": "p1", "pose": [2.5, 2.5, 1.5], "choose": False, "denies": False}, c.state())
    assert look((0.0, 4.0, 0.0)) == "accepted"
    assert [n for n, *_ in c.report["goto"]["looks"][-1]["tried"]] == ["last", "end"]
    assert len(c.said["candidates"]) == 2  # the old belief fits as well: the operator says which


def test_a_place_found_where_the_operator_did_not_show_can_be_corrected_and_is_not_kept(tmp_path):
    c, look = _bays_client()
    c.args.here = tmp_path / "goto_here.json"
    c.seeds_now = lambda s: [("start", (0.0, 0.0, 0.0))]
    c.take_place({"place_id": "p1", "pose": [2.0, 2.5, 1.5], "choose": False, "denies": False}, c.state())
    assert look((0.0, 4.0, 0.0)) == "accepted" and c.said["pose"][1] == pytest.approx(0.0, abs=0.05)
    assert c.said["look"]["held_shown"] is False
    c.track(c.state())
    assert not c.args.here.exists()  # the operator says otherwise: no seed for the next session
    c.take_place({"place_id": "p2", "pose": [0.2, 4.1, 0.0], "choose": False, "denies": True}, c.state())
    assert look((0.0, 4.0, 0.0)) == "accepted" and c.said["look"]["held_shown"]
    c.track(c.state())
    assert gd.here_seed(c.args.here, "s")[0][1][1] == pytest.approx(4.0, abs=0.05)


def test_a_shown_place_goes_along_from_the_press_not_from_when_the_client_took_it():
    """The press comes while a look runs (seconds on the Jetson); the truck driven on by hand meanwhile."""
    from types import SimpleNamespace

    c = _client(None)
    place = {"place_id": "p1", "pose": [1.0, 2.0, 0.0], "choose": False, "denies": False}
    c.report, c.snapped, c.rivals, c.placed, c.place_id = {"goto": {}}, {}, [], (None, None), None
    c.p = SimpleNamespace(state={**_state(0.0, 0.0, 0.0), "goto": {"place": place}})
    c.still = lambda s: None
    gd.GotoClient.state(c)
    c.p.state = now = {**_state(0.5, 0.0, 0.0, driven=0.5), "goto": {"place": place}}
    assert gd.GotoClient.state(c) is now
    gd.GotoClient.take_place(c, place, now)
    assert gd.GotoClient.shown_pose(c, now) == pytest.approx((1.5, 2.0, 0.0))


def _choose(c, i, was=None):
    """The operator's press on the ``i``-th drawn place, as the page sends it: the pose it was drawn at."""
    c.take_place({"place_id": f"c{i}{was}", "pose": (was or c.said["candidates"])[i], "choose": True}, c.state())


def test_the_place_pressed_is_the_one_chosen_though_the_truck_moved_on_since_it_was_drawn():
    """Two places 0.4 m apart and the truck rolled 0.4 m since the report the page drew: by nearness alone the press
    on the front one would choose the other (Codex place r1)."""
    import asyncio

    c, look = _bays_client()
    look((0.0, 0.0, 0.0))
    b = gd.Belief()
    b.set((0.4, 0.0, 0.0), c.state())
    c.rivals = [b]
    asyncio.run(c.report_localize())
    drawn, on = c.said["candidates"], _state(0.4, 0.0, 0.0, driven=0.4)
    c.state = lambda: on
    asyncio.run(c.report_localize())
    _choose(c, 1, drawn)
    assert c.belief.pose(on)[0] == pytest.approx(0.8, abs=0.02) and c.rivals == []
    # a press on a place no longer among them chooses nothing: they are drawn again
    c.rivals = [b]
    c.take_place({"place_id": "p9", "pose": [5.0, 0.0, 0.0], "choose": True}, on)
    assert c.rivals == [b]
    # nor one where first the one and then the other was drawn: which was pressed is not known (Codex place r2)
    c.drawn = [([1.0, 0.0, 0.0], c.belief), ([1.0, 0.0, 0.0], b)]
    c.take_place({"place_id": "p10", "pose": [1.0, 0.0, 0.0], "choose": True}, on)
    assert c.rivals == [b]


def test_a_denied_place_beside_the_one_shown_stays_denied_once_that_is_found():
    """0.4 m apart, both fit: the one shown is taken, and the denied one is not forgotten with it (Codex place r2)."""
    c, look = _bays_client()
    c.seeds_now = lambda s: []
    c.take_place({"place_id": "p1", "pose": [0.0, 4.0, 0.0], "choose": False}, c.state())
    c.not_here = [(0.0, 0.4, 0.0)]
    assert look((0.0, 4.0, 0.0)) == "accepted" and not c.disputed
    assert c.ruled_out((0.0, 4.4, 0.0)) and not c.ruled_out((0.0, 4.05, 0.0))
    # both denied and only the first fits: it alone is given back (r3)
    c.take_place({"place_id": "p2", "pose": [0.3, 3.7, 0.1], "choose": False, "denies": True}, c.state())
    assert len(c.not_here) == 2 and look((0.0, 4.0, 0.0)) == "accepted" and c.disputed
    assert c.ruled_out((0.0, 4.4, 0.0)) and len(c.not_here) == 1


def test_what_was_ruled_out_before_stays_there_when_another_place_is_chosen():
    """The moves are told from the truck's place: chosen elsewhere, they are told from there (Codex place r1)."""
    import asyncio

    c, look = _bays_client()
    look((0.0, 0.0, 0.0))
    b = gd.Belief()
    b.set((1.5, 0.0, 0.3), c.state())
    c.rivals, c.not_here = [b], [gd.compose((3.0, 1.0, 0.0), gd.invert(c.belief.last))]
    asyncio.run(c.report_localize())
    _choose(c, 1)
    assert c.ruled_out((3.0, 1.0, 0.0)) and c.ruled_out((0.0, 0.0, 0.0)) and not c.ruled_out((1.5, 0.0, 0.3))
    assert gd.compose(c.not_here[0], c.belief.last) == pytest.approx((3.0, 1.0, 0.0))


def test_a_look_from_the_belief_does_not_slide_to_a_place_ruled_out():
    c, look = _bays_client()
    look((0.0, 0.0, 0.0))
    c.rivals, c.not_here = [], [(0.3, 0.0, 0.0)]
    was = c.matcher.look
    c.matcher.look = lambda b, *a, **k: gd.dataclasses.replace(was(b, *a, **k), rear=(0.29, 0.03, 0.0))
    assert look((0.0, 0.0, 0.0)) == "refused" and c.report["goto"]["looks"][-1]["reason"] == "not_chosen"
    assert c.belief.pose(c.state())[0] == pytest.approx(0.0, abs=0.05)
    c.not_here = []
    assert look((0.0, 0.0, 0.0)) == "accepted"


def test_a_look_its_belief_does_not_hold_for_finds_the_truck_on_the_whole_map():
    """2026-12-22 on the truck: the encoders 0.55 m and 9.5 deg out after 8 m, and every look from them refused for good."""
    c, look = _bays_client()
    assert look((0.0, 0.0, 0.0)) == "accepted"
    c.rivals, c.stood_at = [], None
    c.not_here = [gd.compose((0.0, 4.0, 0.0), gd.invert(c.belief.last))]  # chosen before: not in the other bay
    c.belief.corr, c.belief.path_m = (0.0, 1.4, 0.35), 0.5
    assert look((0.0, 0.0, 0.0)) == "refused" and "map" not in c.report["goto"]["looks"][-1]
    assert look((0.0, 0.0, 0.0), whole=True) == "accepted"
    q = c.report["goto"]["looks"][-1]
    assert q["seed"] == "map" and q["corrected_m"] == pytest.approx(1.4, abs=0.05) and q["map"] == "ok"
    assert [n for n, *_ in q["map_tried"]][0] == "scan" and all(len(t) == 5 for t in q["map_tried"])
    assert c.belief.pose(c.state()) == pytest.approx((0.0, 0.0, 0.0), abs=0.05) and c.rivals == []
    assert c.said["look"]["corrected_m"] == q["corrected_m"]


def test_a_truck_found_in_one_of_two_alike_bays_is_the_operators_to_say():
    """Put down in the other bay: both fit as well, and the page draws both; the one ruled out is not offered."""
    c, look = _bays_client()
    c.seeds_now = lambda s: []
    assert look((0.0, 4.0, 0.0)) == "refused"
    assert look((0.0, 4.0, 0.0), whole=True) == "accepted"
    assert sorted(p[1] for p in c.said["candidates"]) == pytest.approx([0.0, 4.0], abs=0.05)
    c.take_place({"place_id": "p1", "pose": max(c.said["candidates"], key=lambda q: q[1]), "choose": True}, c.state())
    c.localized, c.belief.corr = False, None
    c.belief.last = (1.0, 2.0, 1.0)
    c.not_here = [gd.compose((2.0, 0.0, math.pi), gd.invert(c.belief.last))]  # the other bay turned round fits best
    assert look((0.0, 4.0, 0.0), whole=True) == "accepted" and "candidates" not in c.said
    assert c.said["pose"][1] == pytest.approx(4.0, abs=0.05)


def test_a_belief_gone_far_from_the_encoders_is_asked_of_the_whole_map_at_once():
    """``live_fix.FAR``: a look at the belief alone would say yes to matches that pulled it aside. Here it was right."""
    from forklift_core.survey.live_fix import FAR

    c, look = _bays_client()
    assert look((0.0, 0.0, 0.0)) == "accepted"
    c.rivals, c.not_here = [], [gd.compose((0.0, 4.0, 0.0), gd.invert(c.belief.last))]
    c.doubt, c.stood_at = FAR, ((0.4, 0.3, 0.16), 0)
    assert look((0.0, 0.0, 0.0)) == "accepted" and c.doubt is None  # settled by it
    q = c.report["goto"]["looks"][-1]
    assert q["seed"] == "scan" and "corrected_m" not in q and {"scan", "wheels", "map"} <= {n for n, *_ in q["map_tried"]}


def test_a_map_that_offers_nothing_leaves_the_place_the_scans_hold_with_a_warning():
    """Lead rule 1: found nowhere on the whole map while the fine match holds where the truck is taken to be."""
    c, look = _bays_client()
    assert look((0.0, 0.0, 0.0)) == "accepted"
    c.rivals, c.doubt = [], "far_from_look"
    c.search = type("S", (), {"places": lambda self, points, cancel=None: ("no_candidate", [])})()
    assert look((0.0, 0.0, 0.0)) == "accepted" and c.report["goto"]["looks"][-1]["seed"] == "scan"
    assert [w["warning"] for w in c.report["goto"]["warnings"]] == ["map_search_none"]
    c.belief.corr = (0.0, 1.4, 0.35)
    c.doubt, c.stood_at = "far_from_look", None
    assert look((0.0, 0.0, 0.0)) == "refused"  # nor there: lost


def test_a_truck_carried_to_a_place_like_it_is_not_taken_for_standing_where_it_was():
    """Codex loc r1 P1-1: no wheel turned and the old place fits well enough (0.88): only the whole map says there is a
    better one. Asked before a goal is planned, and where others left the truck."""
    from forklift_core.survey.standing_match import StandingMatchConfig, StandingMatcher

    c, look = _bays_client()
    c.matcher = m = StandingMatcher(c.matcher.fp, c.matcher.mount, StandingMatchConfig(
        range_max_m=gd.LOOK_RANGE_M, agree_m=gd.LOOK_AGREE_M, max_iterations=80))
    m.preset(c.dmap.wall_points())
    c.ensure_matcher, c.seeds_now = lambda: m, lambda s: [("start", (0.0, 0.0, 0.0))]
    assert look((0.0, 0.0, 0.0)) == "accepted"
    c.rivals = []
    assert look((0.0, 4.0, 0.0)) == "accepted" and c.last_fix["ambiguous"] is False  # 4 m out, and sure of it
    assert look((0.0, 4.0, 0.0), everywhere=True) == "accepted"
    places = [c.belief.last, *(b.last for b in c.rivals)]
    assert min(math.dist(p[:2], (0.0, 4.0)) for p in places) < 0.05
    assert c.last_fix["ambiguous"] is True or c.belief.last[1] == pytest.approx(4.0, abs=0.05)


def test_the_truck_driven_out_and_back_during_the_match_did_not_stand():
    """Codex loc r1 P2-5: another program holds the lease; the ends alone say it stood."""
    w = (1.0, 0.0, 0.1, 0, 5.0)
    assert gd.stood_still(w, w) and gd.stood_still(w, (1.01, 0.0, 0.1, 0, 5.01))
    assert not gd.stood_still(w, (1.0, 0.0, 0.1, 0, 5.4)) and not gd.stood_still(w, (1.0, 0.0, 0.12, 0, 5.0))
    assert not gd.stood_still(w, (1.0, 0.0, 0.1, 1, 0.0)) and not gd.stood_still(w, None)


@pytest.mark.parametrize(("true_fits", "rivals"), [(0.96, 1), (0.70, 0)])
def test_the_trucks_own_place_refused_for_how_far_it_was_is_no_less_a_place(true_fits, rivals):
    """Codex loc r1 P1-2: the truck's place 4.01 deg from what the map offered was dropped, the wrong one left alone."""
    from types import SimpleNamespace

    from forklift_core.survey import goto as G
    from forklift_core.survey.standing_match import LookMatch

    asked = []

    def look(p, scans, driven, commit=False):
        asked.append(p)
        if p[1] < 2.0:
            return LookMatch("accepted", "ok", p, (0.0, 0.0, 0.0), {"inlier_fraction": 0.85})
        return LookMatch("refused", "bound", p, (0.0, 0.1, 0.07), {"inlier_fraction": true_fits})

    m = SimpleNamespace(look=look, rear_points=lambda scans: None, driven_at_accept=0.0)
    s = SimpleNamespace(places=lambda points, cancel=None: ("ok", [(0.0, 0.0, 0.0), (0.0, 4.0, 0.0)]))
    got, _ = G.localize_map(m, s, [], scans=[], driven_m=0.0)
    assert got.result.rear[1] == 0.0 and len(got.rivals) == rivals
    assert (0.0, 4.1, 0.07) in asked  # and asked once more from where it came to
    got, _ = G.localize_map(m, s, [], scans=[], driven_m=0.0, barred=lambda p: p[1] > 2.0)
    assert got.rivals == []


def test_a_goal_asks_the_whole_map_before_its_first_plan_alone(monkeypatch):
    c, _ = _drive_client(monkeypatch, [0.3, 0.0])
    asked, was = [], c.look

    async def look(where, whole=True, everywhere=False):
        asked.append(everywhere)
        return await was(where, whole)

    c.look = look
    _go(c, 1.0)
    assert len(asked) >= 2 and asked[0] is True and not any(asked[1:])


@pytest.fixture
def found(monkeypatch, tmp_path):
    """The truck found by the whole map at the bays' start, the other bay settled; ``go(truth, wheels, driven)``: a
    goal's first look with the truck at ``truth`` and the encoders at ``wheels``."""
    import asyncio
    import types

    monkeypatch.setattr(gd.Path, "home", lambda: tmp_path)
    monkeypatch.delenv("HWDAY_AS_BEFORE", raising=False)
    c, look = _bays_client()
    c.found = False
    assert look((0.0, 0.0, 0.0)) == "accepted" and c.found is False  # its seed alone
    c.rivals = []
    assert look((0.0, 0.0, 0.0), everywhere=True) == "accepted" and c.found is True
    c.rivals, c.live, c.in_control, c.stands = [], None, lambda s: True, []
    rm = _two_bays()

    def go(truth, wheels, driven, everywhere=True):
        s = _state(*wheels, driven=driven)

        async def stand():
            c.stands.append(1)
            return [(*rm.scan(truth)[1:], (0.0, 0.0, 0.0))] * 3, s

        c.stand_scans, c.state = stand, lambda: s
        c.belief.track(s)
        c.report["goto"]["looks"].clear()
        for name in ("look", "look_again", "found_here", "live_stood"):
            setattr(c, name, types.MethodType(getattr(gd.GotoClient, name), c))
        st = asyncio.run(c.look_again("goal", everywhere=everywhere))
        return st, c.report["goto"]["looks"]

    c.home = tmp_path
    return c, go


def test_a_goal_sets_out_from_the_place_found_before_when_the_scans_fit_there(found):
    """Lead 2026-12-25: 2-4 s of whole-map search stood before every goal though the truck had been found and followed."""
    c, go = found
    st, looks = go((0.6, 0.0, 0.0), (0.58, 0.01, 0.0), 0.6)  # the pallet's 0.6 m since, the wheels 2 cm out
    assert st == "accepted" and len(looks) == 1 and "map" not in looks[0] and looks[0]["quick"] == "ok"
    assert c.belief.pose(c.state())[:2] == pytest.approx((0.6, 0.0), abs=0.02) and c.last_fix["status"] == "accepted"
    assert c.found is True  # so on for the next


@pytest.mark.parametrize("since_m, out_m, off, quick", [(0.4, 0.05, False, True), (0.4, 0.05, True, False), (1.2, 0.05, False, False), (0.4, 0.20, False, False)])
def test_one_that_arrives_where_it_was_followed_to_is_not_searched_for_about_the_encoders_too(found, monkeypatch, since_m, out_m, off, quick):
    """The truck, 2026-12-29: 1.3 to 3.2 s of standing at the end of every way over the map, 85 starts about the encoders' place.
    Matched on the way up to ``since_m`` ago, the encoders ``out_m`` off the matches."""
    c, go = found
    if off:
        (c.home / "hwday_looks").mkdir()
        (c.home / "hwday_looks" / "long_stands").touch()
    asked, was = [], c.matcher.look
    monkeypatch.setattr(c.matcher, "look", lambda *a, **k: asked.append(k.get("also") is not None and k["wide"]) or was(*a, **k))
    c.live_path = c.belief.path_m + 1.4 - since_m
    c.stood_at = ((c.belief.corr[0] - out_m, *c.belief.corr[1:]), 0)
    st, looks = go((0.6, 0.0, 0.0), (0.58, 0.0, 0.0), 1.4, everywhere=False)
    assert st == "accepted" and (looks[0].get("quick") == "ok") is quick and "map" not in looks[0]
    assert c.belief.pose(c.state())[:2] == pytest.approx((0.6, 0.0), abs=0.02)
    assert len(asked) == 1 and asked[0] is not quick


def test_a_truck_carried_since_is_found_by_the_whole_map(found):
    """The wheels did not turn: the scans do not fit where it was, and the whole map is asked with the same ones."""
    c, go = found
    st, looks = go((0.0, 2.6, 0.5), (0.0, 0.0, 0.0), 0.0)
    assert len(looks) == len(c.stands) == 1 and looks[0]["quick"] == "few_inliers"
    assert looks[0]["map"] == "ok" and st == "accepted" and c.belief.pose(c.state())[:2] == pytest.approx((0.0, 2.6), abs=0.05)
    assert c.refused_row == 0


@pytest.mark.parametrize("why", ("rolled", "doubt", "rival", "not_found", "restarted", "far", "file", "env"))
def test_the_whole_map_is_asked_as_ever_when_the_place_is_not_known_that_well(found, monkeypatch, why):
    from forklift_core.survey.live_fix import FAR

    c, go = found
    at, driven = (0.3, 0.0, 0.0), 0.3
    if why == "rolled":
        driven = gd.ROLLED_M
    elif why == "doubt":
        c.doubt = FAR
    elif why == "rival":
        c.rivals = [gd.Belief()]
        c.rivals[0].set((0.0, 4.0, 0.0), _state(0.0, 0.0, 0.0))
        c.rivals[0].pose(_state(0.0, 0.0, 0.0))
    elif why == "not_found":
        c.found = False
    elif why == "restarted":
        c.belief.restarts = 7
    elif why == "far":
        c.stood_at = ((0.0, 0.3, 0.0), 0)
    elif why == "file":
        (c.home / "hwday_looks").mkdir()
        (c.home / "hwday_looks" / "as_before").touch()
    else:
        monkeypatch.setenv("HWDAY_AS_BEFORE", "1")
    _st, looks = go(at, at, driven)
    assert "quick" not in looks[0] and looks[0]["map"] == "ok"


def test_a_match_further_off_the_encoders_than_they_may_be_is_asked_of_the_whole_map(found):
    """Codex P2: the belief 0.14 m off them, the match 0.18 m further the same way, each within its own bound."""
    c, go = found
    c.stood_at = ((c.belief.corr[0] - 0.14, *c.belief.corr[1:]), 0)
    _st, looks = go((0.78, 0.0, 0.0), (0.6, 0.0, 0.0), 0.6)
    assert looks[0]["quick"] == "ok" and looks[0]["map"] == "ok"


def test_a_truck_lost_and_taken_at_a_seed_alone_is_not_found(found):
    """Codex P1: the encoders restarted and the goal ended lost; the survey's start then fits one like it."""
    import asyncio

    c, go = found
    c.localized, c.belief.restarts = False, 7
    s = c.state()
    assert asyncio.run(gd.GotoClient.look(c, "start", False)) == "accepted" and s is c.state()
    assert c.localized and c.found is False


def test_the_place_the_operator_shows_ends_what_was_found(found):
    c, _go_ = found
    c.take_place({"place_id": "p9", "pose": (0.0, 4.0, 0.0)}, c.state())
    assert c.found is False


def test_where_a_goals_time_went_is_one_line():
    marks = {"entered": 11.0, "placed": 11.6, "planned": 11.9, "rolled": 12.4, "stood": 30.4}
    assert gd.goal_times(10.0, marks, 33.0, asked=8.5) == {
        "asked": 1.5, "entered": 1.0, "placed": 0.6, "planned": 0.3, "rolled": 0.5, "stood": 18.0, "ended": 2.6}
    assert gd.goal_times(10.0, {"entered": 11.0}, 14.0) == {"entered": 1.0, "ended": 3.0}  # none planned
    assert set(gd.TIMES_SAID) >= set(gd.goal_times(10.0, marks, 33.0, asked=8.5))


def test_the_whole_map_is_asked_again_when_the_first_look_got_no_scans_or_the_encoders_restarted():
    """Codex loc r2 P1-1, P1-2: either way the old place alone was asked, 4 m from the truck, and sure."""
    import asyncio
    import types
    from types import SimpleNamespace

    c, look = _bays_client()
    assert look((0.0, 0.0, 0.0)) == "accepted"
    c.rivals = []
    assert look((0.0, 4.0, 0.0), _state(0.0, 0.0, 0.0, restarts=1), everywhere=True) == "accepted"
    q = c.report["goto"]["looks"][-1]
    assert q["map"] == "ok" and min(math.dist(p[:2], (0.0, 4.0)) for p in [c.belief.last, *(b.last for b in c.rivals)]) < 0.05
    asked = []

    async def says(where, whole=True, everywhere=False):
        asked.append(everywhere)
        return "no_scans" if len(asked) == 1 else "accepted"

    d = SimpleNamespace(refused_row=0, look=says, live_stood=lambda st: None, p=SimpleNamespace(closed_code=None),
                        in_control=lambda s: True, state=lambda: {})
    d.look_again = types.MethodType(gd.GotoClient.look_again, d)
    assert asyncio.run(d.look_again("goal", everywhere=True)) == "accepted" and asked == [True, True]


@pytest.mark.parametrize("missed", (1, gd.LOOK_TRIES, 40))
@pytest.mark.parametrize("why, word", [("scan_stale", "no_scans"), ("lidar_off", "lidar_off"), ("layer_worker_dead", "layer_dead")])
@pytest.mark.parametrize("stop", (False, True))
def test_a_look_no_scan_comes_to_waits_for_them_and_a_stop_ends_the_wait(missed, stop, why, word):
    """2026-12-24: the scans away for two minutes, and the goal ended "lost" though nothing spoke against the place."""
    import asyncio
    from types import SimpleNamespace

    told, n = [], [0]

    async def look(where, whole=True, everywhere=False):
        n[0] += 1
        st = "no_scans" if n[0] <= missed else "refused" if n[0] == missed + 1 else "accepted"
        d.blind = st == "no_scans"
        d.report["goto"]["looks"].append({"status": st})
        return st

    async def status(gid, phase, **f):
        told.append((gid, phase, f["warning"]))

    d = SimpleNamespace(refused_row=1, look=look, live_stood=lambda st: None, p=SimpleNamespace(closed_code=None), state=lambda: {"permit": {"reason": why}},
                        in_control=lambda s: not (stop and n[0] >= missed), belief=SimpleNamespace(pose=lambda s: (1.0, 2.0, 0.0)),
                        status=status, report={"goto": {"looks": [], "warnings": []}})
    st = asyncio.run(gd.GotoClient.look_again(d, "goal", gid="g1"))
    looks = [r["status"] for r in d.report["goto"]["looks"]]
    if stop:
        assert st == "no_scans" and n[0] == missed
    else:
        assert st == "accepted" and d.refused_row == 1 and looks == ["no_scans", "refused", "accepted"]
        assert told == [("g1", "looking", word)] * missed
        assert [w["warning"] for w in d.report["goto"]["warnings"]] == ["no_scans"]


def test_a_leg_that_stood_for_want_of_scans_is_told_from_one_held():
    from forklift_core.live.real_teleop import UNJUDGEABLE

    ev = lambda why: [{"event": "stalled", "permit": {"reason": why}}, {"event": "settled"}]  # noqa: E731
    assert all(gd.unseen_now(ev(w)) for w in ("scan_stale", "evidence_stale", "unjudgeable:scan_stale", "layer_pending"))
    assert not any(gd.unseen_now(e) for e in (ev("path_blocked"), ev("ok"), ev(None), [], None, [{"event": "stalled"}]))
    assert set(gd.NO_SIGHT) - {"evidence_stale", "layer_pending"} <= set(UNJUDGEABLE)


def _repeats(room):
    """(the map, the look's points, the truth's x): #1094's two repeated rooms, for ``_bays_client``."""
    from test_standing_match import _square_wave

    from forklift_core.survey import goto as G

    if room == "waves":  # walls of a 0.70 m period
        ref, true = np.vstack((_square_wave(1.5, 1, 0.70), _square_wave(-1.5, -1, 0.70))), 0.3
        live = ref[np.abs(ref[:, 0] - true) < 3.0] - [true, 0.0]
    else:  # posts 1.05 m apart, only the far ones seen
        ring, true = np.arange(0, 6.28, 0.1), 0.0
        ref = np.vstack([np.column_stack((k * 1.05 + 0.07 * np.cos(ring), y + 0.07 * np.sin(ring)))
                         for k in range(-10, 11) for y in (-1.5, 1.5)])
        live = ref[(np.abs(ref[:, 0]) < 8 * 1.05) & (np.abs(ref[:, 0]) > 4.5)]
    data = np.zeros((221, 1101), np.int8)
    data[((ref[:, 1] + 2.2) / 0.02).astype(int), ((ref[:, 0] + 11.0) / 0.02).astype(int)] = 100
    return G.DriveMap(data, (-11.0, -2.2, 0.0), 0.02, (-11.0, 11.0, -2.2, 2.2), "r"), ref, live, true


@pytest.mark.parametrize("room,wheels,belief", [
    ("waves", (0.50, 0.0, 0.0), (1.00, 0.0, 0.05)), ("waves", (0.53, 0.0, 0.0), (1.03, 0.0, 0.05)),
    ("waves", (0.53, 0.0, 0.0), (1.00, 0.0, 0.0)), ("posts", (0.5498, 0.0, 0.16), (1.05, 0.0, 0.025))])
def test_the_next_repeat_the_matches_went_to_is_not_taken_as_the_only_place(room, wheels, belief):
    """#1094 r1/r2 P1 on this client: under ``FAR_M`` from the encoders the look asked about the belief alone, and the
    next repeat, 0.7 or 1.05 m off, was the only place."""
    c, look, true = _repeated_client(room, wheels, belief)
    assert look((0.0, 0.0, 0.0), whole=False) == "refused"
    assert c.report["goto"]["looks"][-1]["reason"] == "ambiguous"
    assert look((0.0, 0.0, 0.0), whole=True) == "accepted" and c.last_fix["ambiguous"]
    assert "map" in c.report["goto"]["looks"][-1]  # with the rivals: ``drive`` ends the goal, the operator says which
    assert any(abs(b.last[0] - true) < 0.05 for b in c.rivals)


@pytest.mark.parametrize("wheels,belief,path,searched", [
    (0.83, 0.97, 4.5, True),  # Codex loc r5 P1-1: one place by ``same_place``, two to search about
    (0.53, 1.00, 4.5, False),  # P1-2: the search of the whole map ran out of time
    (0.53, 1.00, 4.5, None),  # ... on the look that asks it from the first
    (0.53, 1.00, 0.70, True)])  # P1-3: 0.47 m from the encoders after 0.70 m, the truth 1 cm past their bound
def test_no_way_through_a_look_leaves_the_wrong_repeat_alone(monkeypatch, wheels, belief, path, searched):
    c, look, true = _repeated_client("waves", (wheels, 0.0, 0.0), (belief, 0.0, 0.0), path)
    if not searched:
        monkeypatch.setattr("forklift_core.survey.goto.SEARCH_S", 0.0)
    assert look((0.0, 0.0, 0.0), whole=True, everywhere=searched is None) == "accepted"
    rec = c.report["goto"]["looks"][-1]
    assert rec["map"] == ("ok" if searched else "timeout")
    assert c.last_fix["ambiguous"] and any(abs(b.last[0] - true) < 0.05 for b in c.rivals), rec


def test_a_belief_a_centimetre_off_the_encoders_is_held_to_their_bound_too():
    """Codex loc r6 P1-1: 9 mm apart they were one place to search about, and the truth, 0.545 m from the encoders and
    0.554 m from the belief, was past the bound of 0.55."""
    c, look, true = _repeated_client("waves", (0.845, 0.0, 0.0), (0.854, 0.0, 0.0), 4.0)
    assert look((0.0, 0.0, 0.0), whole=False) == "refused"
    assert c.report["goto"]["looks"][-1]["reason"] == "ambiguous"


@pytest.mark.parametrize("room,wheels,belief,path", [
    ("waves", (0.845, 0.0, 0.0), (0.854, 0.0, 0.0), 4.0), ("waves", (0.80, 0.0, 0.0), (0.90, 0.0, 0.0), 4.0)])
def test_the_quick_look_on_arriving_does_not_take_the_next_repeat_either(room, wheels, belief, path):
    """Codex 2026-12-30 P1: the match of 0.4 m ago lets the quick look be asked, and it asked about the belief alone."""
    import types

    c, look, true = _repeated_client(room, wheels, belief, path)
    c.found, c.live_path = True, path - 0.4
    c.found_here = types.MethodType(gd.GotoClient.found_here, c)
    assert c.found_here() and look((0.0, 0.0, 0.0), whole=False) == "refused"
    rec = c.report["goto"]["looks"][-1]
    assert rec["quick"] == rec["reason"] == "ambiguous"
    assert not c.found_here(carried=True)  # 4 m since it stood: one that may have been carried off is looked for on the whole map


def test_a_belief_beside_the_encoders_is_searched_about_along_and_turned_at_once():
    """Codex loc r7 P1-2: far posts and their copy 0.50 m on and 9 deg round; belief and encoders 5 mm apart by the
    copy. No start along or turned alone found the truth."""
    from room_sim import FOOTPRINT, MOUNT
    from test_standing_match import _Points

    from forklift_core.survey.standing_match import StandingMatchConfig

    ring = np.arange(0, 6.28, 0.1)
    live = np.vstack([np.column_stack((x + 0.08 * np.cos(ring), y + 0.08 * np.sin(ring)))
                      for x in (-9, -7, -5, 5, 7, 9) for y in (-1.5, 1.5)])
    k, s = math.cos(math.radians(9)), math.sin(math.radians(9))
    m = _Points(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=gd.LOOK_RANGE_M, agree_m=gd.LOOK_AGREE_M,
                                                      max_iterations=80))
    m._add(np.vstack((live, live @ np.array([[k, s], [-s, k]]) + [0.5, 0.0])))
    m.live = live
    c, look = _bays_client()
    c.matcher, c.ensure_matcher, c.localized = m, lambda: m, True
    turn = math.radians(9)
    c.belief.corr, c.belief.restarts, c.belief.path_m, c.stood_at = (0.5, 0.0, turn), 0, 8.18, ((0.495, 0.0, turn), 0)
    assert look((0.0, 0.0, 0.0), whole=False) == "refused"
    assert c.report["goto"]["looks"][-1]["reason"] == "ambiguous"


@pytest.mark.parametrize("belief", [
    (1.00, 0.0, 0.0), (1.70, 0.0, 0.0),  # 1.70: two repeats off
    (1.00, 0.0, 0.8)])  # its own scans fit nothing there: that look sought no others
def test_a_wrong_repeat_the_map_search_finds_alone_is_not_the_only_place(belief):
    """Codex loc r6 P1-2: the map free about the next repeat alone, so the search offers no other; it was taken, with
    the truth 0.23 m from the encoders."""
    c, look, true = _repeated_client("waves", (0.53, 0.0, 0.0), belief, 4.5)
    d, x = np.array(c.dmap.data), np.arange(c.dmap.data.shape[1]) * 0.02 - 11.0
    d[(d != 100) & (np.abs(x - 1.0) > 0.2)[None, :]] = -1
    c.dmap = dataclasses.replace(c.dmap, data=d)
    assert look((0.0, 0.0, 0.0), whole=True, everywhere=True) == "accepted"
    rec = c.report["goto"]["looks"][-1]
    assert rec["map"] == "ok" and any(n == "map" and st == "accepted" for n, st, *_ in rec["map_tried"]), rec
    assert c.last_fix["ambiguous"] and any(abs(b.last[0] - true) < 0.05 for b in c.rivals), rec


def _repeated_client(room, wheels, belief, path=4.5):
    from room_sim import FOOTPRINT, MOUNT
    from test_standing_match import _Points

    from forklift_core.survey.standing_match import StandingMatchConfig

    c, look = _bays_client()
    c.dmap, ref, live, true = _repeats(room)
    m = _Points(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=gd.LOOK_RANGE_M, agree_m=gd.LOOK_AGREE_M,
                                                      max_iterations=80))
    m._add(ref)
    m.live = live
    c.matcher, c.ensure_matcher, c.localized, c.search = m, lambda: m, True, None
    c.belief.corr, c.belief.restarts, c.belief.path_m, c.stood_at = belief, 0, path, (wheels, 0)
    return c, look, true


def test_no_goal_sets_out_from_a_place_not_seen(monkeypatch):
    """Codex loc r3 P1-1: three looks with no scans, and it drove off from where it had been."""
    c, _ = _drive_client(monkeypatch, [0.0])

    async def none(where, whole=True, everywhere=False):
        return "no_scans"

    c.look = none
    rec = _go(c, 1.0)
    assert (rec["end"], rec["reason"], rec["legs"]) == ("failed", "lost", [])


def test_encoders_restarted_on_the_way_ask_the_whole_map_unasked():
    """Codex loc r3 P1-2: a leg ended by the restart; the look after it is no goal's first."""
    c, look = _bays_client()
    assert look((0.0, 0.0, 0.0)) == "accepted"
    c.rivals = []
    look((0.0, 4.0, 0.0), _state(0.0, 0.0, 0.0, restarts=1))
    q = c.report["goto"]["looks"][-1]
    assert q["map"] == "ok" and "last" in {n for n, *_ in q["map_tried"]}


def test_a_doubt_no_look_settles_ends_the_goal():
    """Codex loc r2 P1-3: the correction past the limit thrown away, the one before it is inside: driven on by it."""
    from types import SimpleNamespace

    from forklift_core.survey.live_fix import FAR

    c = SimpleNamespace(refused_row=1, doubt=FAR, belief=SimpleNamespace(path_m=3.0), _accepted_path=lambda: 3.0)
    assert gd.GotoClient.lost(c, "refused") and not gd.GotoClient.lost(c, "accepted")
    c.doubt = "matches_refused"
    assert not gd.GotoClient.lost(c, "refused")


def test_one_of_several_places_is_not_kept_for_the_next_session(tmp_path):
    c, look = _bays_client()
    c.args.here = tmp_path / "goto_here.json"
    look((0.0, 4.0, 0.0))
    c.track(c.state())
    assert not c.args.here.exists()
    c.take_place({"place_id": "p1", "pose": c.said["candidates"][1], "choose": True}, c.state())
    c.track(c.state())
    assert gd.here_seed(c.args.here, "s")[0][1][1] == pytest.approx(4.0, abs=0.05)


def _drive_client(monkeypatch, errors, motor=None):
    """``GotoClient.drive`` on a truck that does as it is told, 4 cm a command: planner and tour driver stand-ins, the
    legs' own loop, the belief and the arrival the real ones. ``errors``: how far ahead of the truth the belief runs
    from each look to the next (the last one again and again), found out by that next look.
    ``motor`` (start deg, short deg[, flicker deg]): the real tour driver, and a steering motor that stops this far short of what it
    is sent (a quarter of it on rolling wheels), the truck's of 2026-12-21."""
    import types
    from types import SimpleNamespace

    import survey_tour

    from forklift_core.planning import hybrid_astar
    from forklift_core.survey import goto as G

    at = {"x": 0.0, "driven": 0.0, "seq": 0, "starts": 0, "moving": False, "v": 0.0,
          "q": math.radians(motor[0]) if motor else 0.0}

    flicker = math.radians(motor[2]) if motor and len(motor) > 2 else 0.0

    def state():
        at["seq"] += 1
        return {**_state(at["x"], 0.0, 0.0, driven=at["driven"]), "state_seq": at["seq"], "mode": "TELEOP",
                "lease": {"holder": "c"}, "limits": {}, "steering_rad": [c.q_sent or 0.0 if motor is None else at["q"] + flicker * (-1) ** at["seq"]],
                "rear_axle_speed_mps": at["v"], "drive_allowed": True, "arm_generation": 1}

    class Driver:
        def __init__(self, *a, **k):
            self.steer_tolerance, self.steer_settle_rad = 0.05, 0.01
            self.best, self.events, self.rearm_request, self.arm_gen = 1.0, [], False, None

        def start(self, now):
            pass

        def step(self, now, s):
            return (0.5, 0.0), None

    def plan(start, goal, *a, **k):
        c.grids.append(k["occupancy"].occupied)
        c.pallets.append(getattr(k["occupancy"], "pallets", ()))
        c.outlines.append(a[1] if len(a) > 1 else None)
        x = np.linspace(start.x_m, goal.x_m + 0.5, 20)  # past the goal and on, as the HIL's
        return SimpleNamespace(success=True, status="ok", length_m=float(np.ptp(x)), directions=np.ones(20),
                               poses=np.stack([x, 0 * x, 0 * x], axis=1), curvatures_inv_m=0 * x)

    if motor is None:
        monkeypatch.setattr(survey_tour, "TourDriver", Driver)
    monkeypatch.setattr(hybrid_astar, "plan_hybrid_astar", plan)
    c = _client(None)
    c.state = state

    async def teleop(speed, curvature, deadman):
        if motor is not None:
            at["v"] = speed * 0.5
            e = c.vehicle.steering.angle(curvature) - at["q"]
            short = math.radians(motor[1]) * (0.25 if speed else 1.0)
            at["q"] += math.copysign(min(max(abs(e) - short, 0.0), math.radians(1.0)), e)
            at["x"], at["driven"] = at["x"] + at["v"] * 0.05, at["driven"] + at["v"] * 0.05
            return
        moving = speed != 0.0
        at["starts"] += moving and not at["moving"]
        at["moving"] = moving
        if moving:
            at["x"], at["driven"] = at["x"] + 0.04, at["driven"] + 0.04

    async def request(*a, **k):
        return {"t": "ack"}

    async def yes(*a, **k):
        return True

    async def none(*a, **k):
        return None

    async def off_loop(fn):
        return fn()

    looked = []

    async def look(where, whole=True, everywhere=False):
        off = errors[min(len(looked), len(errors) - 1)]
        looked.append(at["x"])
        at["moving"] = False  # it stands to look (hold_standing), whatever the leg's last command was
        c.belief.track(state())
        c.belief.set((at["x"] - c.lead_m, 0.0, 0.0), state())  # what the scans say: where it really is on the map
        true = c.belief.pose(state())
        c.lead_m += off
        c.truth.append(true[0])
        c.report["goto"]["looks"].append({"status": "accepted"})
        return "accepted"

    c.lead_m, c.truth, c.doubt = 0.0, [], None
    c.p = SimpleNamespace(closed_code=None, client_id="c", lease_id="l", teleop=teleop, request=request, arm_gen=1)
    c.args = SimpleNamespace(plan_s=5.0, cruise_mps=0.2, stall_s=30.0, look_m=9.0, look_deg=180.0)
    c.G, c.planner, c.track_k, c.footprint = G, SimpleNamespace(reverse_penalty=1.3), 0.45, None
    c.dmap, c.grids, c.pallets = G.DriveMap(np.zeros((40, 60), np.int8), (-1.0, -1.0, 0.0), 0.05, (-1.0, 2.0, -1.0, 1.0)), [], []
    c.bounds = c.dmap.bounds()  # the compiled search, left on by another test of the same process, reads them
    c.outlines = []
    c.report, c.refused_row, c.localized, c.status_task = {"goto": {"goals": [], "warnings": [], "looks": []}}, 0, True, None
    c.look, c.off_loop, c.enter, c.send_fix, c.status, c.hold_standing = look, off_loop, none, yes, none, yes
    c.behind_m = lambda: 1.25
    c.turn_cap_mps, c._accepted_path = lambda k: None, lambda: c.belief.path_m
    for name in ("track", "leg_state", "motor_ratio", "in_control", "fail_limit_end", "lost", "report_async", "map_for", "room_for", "nearer_for", "search_for", "look_again", "live_stood",
                 "corrected_m", "look_low", "keep_place", "drove_here", "saw", "goes_on"):
        if not hasattr(c, name) and hasattr(gd.GotoClient, name):
            setattr(c, name, types.MethodType(getattr(gd.GotoClient, name), c))
    c.rivals = []
    return c, at


def _go(c, x, **goal):
    import asyncio

    asyncio.run(gd.GotoClient.drive(c, {"goal_id": "g1", "goal": [x, 0.0], "yaw": None, **goal}, {"pose": [x, 0.0, 0.0]}))
    return c.report["goto"]["goals"][-1]


def test_a_stand_at_the_goal_the_look_puts_short_of_it_is_driven_on_from(monkeypatch):
    """Lead 2026-12-22: the nearest point passed, the truck stands, and the look says 0.25 m off, outside the promise:
    the rest of the way is driven, then it arrives -- two starts."""
    c, at = _drive_client(monkeypatch, [0.25, 0.0])
    rec = _go(c, 0.8)
    assert list(rec["times_s"]) == ["entered", "placed", "planned", "rolled", "stood", "ended"]
    assert min(rec["times_s"].values()) >= 0.0 and rec["times_s"]["stood"] > 0.0
    assert [leg["end"] for leg in rec["legs"]] == ["at_goal", "at_goal"] and rec["end"] == "arrived"
    assert at["starts"] == 2 and abs(c.truth[-1] - 0.8) <= gd.ARRIVE_BELIEF_M


def _bent_plan():
    """1 m ahead, 1 m back beside it, 1 m ahead again: a pose every 2 cm."""
    from forklift_core.planning import hybrid_astar as ha

    x = np.concatenate([np.linspace(0.0, 1.0, 51), np.linspace(0.98, 0.0, 50), np.linspace(0.02, 1.0, 50)])
    y = np.concatenate([np.zeros(51), np.linspace(0.006, 0.3, 50), np.full(50, 0.3)])
    gears = np.concatenate([np.ones(51), -np.ones(50), np.ones(50)])
    return ha.PlanResult(True, "success", np.column_stack([x, y, 0 * x]), gears.astype(np.int8), np.linspace(0.0, 0.3, 151), 3.05, 9)


def test_what_is_left_of_a_way_begins_where_the_truck_stands():
    plan = _bent_plan()
    got = gd.rest_of(plan, 0.50, (0.57, 0.02, 0.01))  # stood 7 cm on of what the drive had counted
    assert np.array_equal(got.poses, plan.poses[28:]) or np.array_equal(got.poses, plan.poses[29:])
    assert got.directions[0] == 1 and len(got.directions) == len(got.poses) == len(got.curvatures_inv_m)
    assert got.length_m == pytest.approx(3.03 - 0.57, abs=0.05) and got.poses[-1] == pytest.approx(plan.poses[-1])
    back = gd.rest_of(plan, 1.0, (1.0, 0.0, 0.0))  # at the cusp: on in the next gear
    assert back.directions[0] == -1 and len(back.poses) == 101
    again = gd.rest_of(dataclasses.replace(plan, poses=plan.poses * [1, 0, 1]), 0.90, (0.94, 0.0, 0.0))  # back by the line it came: on to the cusp first
    assert again.directions[0] == 1 and len(again.poses) == 104
    for q in (got, back):  # as the drive's tracker takes it
        assert q.directions[0] == q.directions[1] and q.curvatures_inv_m[0] == q.curvatures_inv_m[1]


@pytest.mark.parametrize("done, pose", [(0.5, (0.55, 0.07, 0.0)), (0.5, (0.55, 0.0, math.radians(4.0))), (0.5, (1.2, 0.0, 0.0)), (2.95, (0.95, 0.3, 0.0))],
                         ids=("beside", "turned", "far on", "hardly any left"))
def test_off_its_way_or_near_its_end_it_is_planned_anew(done, pose):
    assert gd.rest_of(_bent_plan(), done, pose) is None


@pytest.mark.parametrize("off, drawn, plans", [(0.0, False, 1), (0.12, False, 2), (0.0, True, 2)], ids=("as believed", "elsewhere", "a platform drawn meanwhile"))
def test_after_a_look_on_its_way_it_drives_on_along_the_same_way(monkeypatch, off, drawn, plans):
    """HIL 2027-01-02, aisle 404: a new way after each look, every other one back to where the last began, for 900 s."""
    import survey_tour

    from forklift_core.planning import hybrid_astar
    from forklift_core.planning.geometry import Footprint

    c, at = _drive_client(monkeypatch, [off, 0.0])
    c.args.look_m = 0.6
    fake = survey_tour.TourDriver

    class Counts(fake):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.from_ = at["driven"]
            del self.best
        best = property(lambda self: at["driven"] - self.from_, lambda self, v: None, lambda self: None)

    monkeypatch.setattr(survey_tour, "TourDriver", Counts)
    plan, asked = hybrid_astar.plan_hybrid_astar, []

    def planned(start, *a, **k):
        asked.append(start.x_m)
        q = plan(start, *a, **k)
        return hybrid_astar.PlanResult(True, "success", q.poses, q.directions, q.curvatures_inv_m, q.length_m, 1)

    monkeypatch.setattr(hybrid_astar, "plan_hybrid_astar", planned)
    if drawn:
        c.footprint, c.planner = Footprint(0.1, 0.1, 0.1), hybrid_astar.PlannerConfig(clearance_m=0.05)
        c.platforms = lambda: [[5.0, 5.0, 0.0, 0.5, 0.5, 0.2, [], True]] if asked else []
    rec = _go(c, 1.0)
    assert rec["end"] == "arrived" and [leg["end"] for leg in rec["legs"]][:2] == ["look", "at_goal"], rec["legs"]
    assert len(asked) == len(rec["searches"]) == plans and [leg["rest"] for leg in rec["legs"]][:2] == [False, plans == 1]


@pytest.mark.parametrize("way", [True, False])
def test_a_goal_too_long_without_the_map_goes_out_to_it_first_and_on_without_a_way_there(monkeypatch, way):
    """The leg out ends in a look, not in an arrival; the goal's own way follows it."""
    from forklift_core.planning import hybrid_astar

    c, at = _drive_client(monkeypatch, [0.0])
    plan, look, aims = hybrid_astar.plan_hybrid_astar, c.look, []

    def planned(start, goal, *a, **k):
        aims.append(goal.x_m)
        return plan(start, goal, *a, **k) if way or goal.x_m > 1.0 else SimpleNamespace(success=False, status="no_path")

    async def kept(*a, **k):
        c.go_out = (0.6, 0.0, 0.0) if at["x"] < 0.5 else None
        return await look(*a, **k)

    from types import SimpleNamespace
    monkeypatch.setattr(hybrid_astar, "plan_hybrid_astar", planned)
    c.look = kept
    rec = _go(c, 1.4)
    assert rec["end"] == "arrived" and abs(c.truth[-1] - 1.4) <= gd.ARRIVE_BELIEF_M
    assert [(leg["end"], leg["out"]) for leg in rec["legs"]] == [("look", (0.6, 0.0, 0.0))] * way + [("at_goal", None)]
    assert sorted(set(aims)) == [0.6, 1.4]


def test_the_first_plan_and_every_one_after_it_go_round_the_goals_boxes(monkeypatch):
    from forklift_core.planning.geometry import Footprint

    c, at = _drive_client(monkeypatch, [0.5, 0.0])
    c.footprint, c.planner.clearance_m = Footprint(0.1, 0.1, 0.1), 0.0
    rec = _go(c, 1.0, avoid=[[1.0, 0.6, 0.0, 0.3, 0.4]])
    assert len(c.grids) >= 2 and rec["avoid"] == [[1.0, 0.6, 0.0, 0.3, 0.4]]
    assert all(g[40, 32] and not g[10, 20] for g in c.grids)  # (1.0, 0.6) blocked, (-0.5, 0.0) free


def test_every_plan_goes_round_the_other_pallets_too(monkeypatch):
    from forklift_core.planning.geometry import Footprint

    c, at = _drive_client(monkeypatch, [0.5, 0.0])
    c.footprint, c.planner.clearance_m = Footprint(0.5, 0.1, 0.1), 0.0
    _go(c, 1.0, others=[[1.0, 0.9, 0.0, 0.3, 0.4]])
    assert len(c.pallets) >= 2 and all([(p.x_m, p.y_m) for p in on] == [(1.0, 0.9)] and on[0].width_m > 0.4 for on in c.pallets)


@pytest.mark.parametrize("more, truck_x, blocked_to", [
    ({}, 1.0, 5.0), ({"unseen": ["back"]}, 1.0, 5.8), ({"unseen": ["left"]}, 1.0, 5.0),
    ({"unseen": ["back"], "kept_off": True}, 1.0, 5.0),  # while a scan goes on its size holds it already
    ({"unseen": ["back"]}, 3.66, 5.8),  # its front 4 cm before the board says nothing of the far side
    ({"unseen": ["back"]}, 5.75, 5.4)])  # only up to where the truck itself stands (its rear 5.58), or it could not leave
def test_no_way_leads_over_what_may_go_on_past_a_side_nobody_saw(tmp_path, more, truck_x, blocked_to):
    """A board of 1.7 m shut in from behind was measured 1.02 m long (HIL 2026-12-30), and ways led over the rest."""
    from types import SimpleNamespace as N

    from forklift_core.live import site_platforms as sp
    from forklift_core.planning.geometry import Footprint
    from forklift_core.survey import goto as G

    fp = Footprint(0.3, 0.17, 0.36)
    c = N(dmap=G.DriveMap(np.zeros((100, 160), int), (0.0, 0.0, 0.0), 0.05, (0.0, 8.0, 0.0, 5.0), "m1"), G=G, footprint=fp, platforms_why=None,
          planner=N(clearance_m=0.06), args=N(drive_map=tmp_path / "drive_map.json"), report={"goto": {"warnings": []}})
    c.platforms = lambda: gd.GotoClient.platforms(c)
    sp.put(tmp_path, "m1", {"id": "a", "pose": [4.5, 2.5, 0.0], "surface_m": 0.03, "depth_m": 1.0, "width_m": 0.8, **more})
    row = gd.GotoClient.map_for(c, {}, (truck_x, 2.5, 0.0)).grid().occupied[:, 50]
    assert row[4 * 20 + 10] and abs((np.flatnonzero(row).max() + 1) * 0.05 - blocked_to) <= 0.11  # the pad and the cells
    assert c.platforms()[0][:6] == [4.5, 2.5, 0.0, 1.0, 0.8, 0.03]  # its own size, to stand on and to show
    sp.put(tmp_path, "m1", {"id": "b", "pose": [9.0, 9.0, 0.0], "surface_m": 0.03, "depth_m": 1.0, "width_m": 0.8, "measured": True})
    assert [p[7] for p in c.platforms()] == [False, True]


def test_a_platform_drawn_on_the_way_counts_from_the_next_plan_on(monkeypatch, tmp_path):
    """The file is read for every plan: drawn while the first leg drives, it is in the way of the second. One that does not
    read is said once, and the truck drives on."""
    from forklift_core.live import site_platforms as sp
    from forklift_core.planning.geometry import Footprint

    c, at = _drive_client(monkeypatch, [0.5, 0.0])
    c.args.drive_map, c.footprint, c.planner.clearance_m, c.platforms_why = tmp_path / "drive_map.json", Footprint(0.1, 0.1, 0.1), 0.0, None
    c.dmap = dataclasses.replace(c.dmap, map_id="m1")
    look, drawn = c.look, {"id": "p1", "pose": [1.0, 0.6, 0.0], "depth_m": 0.3, "width_m": 0.4, "surface_m": 0.12}

    def platforms():
        got = gd.GotoClient.platforms(c)
        sp.put(tmp_path, "m1", drawn)  # drawn after this plan read them
        return got

    c.platforms, c.look = platforms, look
    rec = _go(c, 1.0)
    assert rec["end"] == "arrived" and len(c.grids) >= 2
    assert not c.grids[0][40, 32] and all(g[40, 32] and not g[10, 20] for g in c.grids[1:])  # (1.0, 0.6); (-0.5, 0.0) free
    sp.platforms_path(tmp_path, "m1").write_text("{")
    assert gd.GotoClient.platforms(c) == [] == gd.GotoClient.platforms(c)
    assert [w["warning"] for w in c.report["goto"]["warnings"]].count("platforms_unreadable") == 1


def test_every_plan_is_for_the_outline_the_goal_gives(monkeypatch):
    from forklift_core.planning.geometry import Footprint

    c, at = _drive_client(monkeypatch, [0.5, 0.0])
    c.footprint = Footprint(1.29, 0.17, 0.36)
    c.planner.clearance_m = 0.10
    rec = _go(c, 1.0, outline=[1.35, 0.17, 0.36])
    assert len(c.outlines) >= 2 and set(c.outlines) == {Footprint(1.35, 0.17, 0.36)} and rec["outline"] == [1.35, 0.17, 0.36]


def test_an_aisle_without_a_way_is_searched_nearer_a_step_at_a_time(monkeypatch):
    """ws1 34206-34223, 2026-12-27: a map the truck made has its walls up to a cell nearer than they are, and a round in 1.98 m stood."""
    from types import SimpleNamespace as N

    from forklift_core.planning import spot_turn
    from forklift_core.planning.hybrid_astar import PlannerConfig

    asked, ways = [], set()
    monkeypatch.setattr(spot_turn, "search", lambda *a, deadline=None, occupancy=None, **kw: (
        asked.append((a[5].clearance_m, occupancy, deadline)), N(success=occupancy in ways, status=occupancy))[1])
    steps = [(0.06, "thin"), (0.04, "last")]
    look = lambda nearer=steps, **kw: gd.way_search({"narrow": 0.06}, nearer)(  # noqa: E731
        None, None, (), None, None, PlannerConfig(clearance_m=0.06), occupancy="usual", **kw)
    ways.add("usual")
    assert look().status == "usual" and len(asked) == 1
    asked.clear()
    ways = {"last"}
    end = time.monotonic() + 60
    assert look(deadline=end).status == "last" and [v[:2] for v in asked] == [(0.06, "usual"), *steps]
    assert asked[0][2] < asked[1][2] < asked[2][2] and end - 46 < asked[0][2] < end - 40 and asked[2][2] == pytest.approx(end)
    asked.clear()
    assert not look((), deadline=end).success and asked[0][2] == pytest.approx(end) and len(asked) == 1
    ways = set()
    assert look().status == "usual" and not look().success  # none anywhere: the first's own word


def test_an_aisles_usual_search_gets_more_time_after_the_quick_turns(monkeypatch):
    """The way home out of an aisle took it 4 to 5 s; of 60 s it was given 1.5, 1.8 and 2.7, and what comes after it used up the rest: "no answer",
    three times 120 s from the same place. Given it at once, an aisle with nothing but a turn took 16 s longer (mock, 2026-12-31)."""
    from forklift_core.planning import hybrid_astar as ha
    from forklift_core.planning import spot_turn

    order, steps, way = [], [(0.06, "thinned"), (0.04, "thinned, padded")], ha._failure("timeout")
    monkeypatch.setattr(ha, "plan_hybrid_astar", lambda *a, deadline=None, **k: order.append(int(deadline - time.monotonic() + 0.6)) or way)
    monkeypatch.setattr(spot_turn, "lined_up", lambda *a, shots=False, **k: order.append("lined" if shots else "lined, longer"))
    monkeypatch.setattr(spot_turn, "plan", lambda *a, shots=False, **k: order.append("turn" if shots else "turn, longer") or ha._failure("no_path"))
    at, there, look = ha.Pose2D(0.0, 0.0, 0.0), ha.Pose2D(3.0, 0.0, 0.0), gd.way_search({"narrow": 0.06}, steps)
    asked = lambda search, **k: search(at, there, (), None, None, ha.PlannerConfig(clearance_m=0.06), deadline=time.monotonic() + 60.0, **k)  # noqa: E731
    asked(look, occupancy="usual")
    longer = ["lined, longer", "turn, longer"]
    assert order == [2, "lined", "turn", 8, *longer, 15, 2, "lined", "turn", 10, *longer, 24, 6, "lined", "turn", 10, *longer, 60]
    order.clear()
    asked(spot_turn.search)
    assert order == [6, "lined", "turn", *longer, 60]  # a trailer's stretches and the operating mode's legs: as before
    said = iter(("no_path", "timeout", "no_path"))
    monkeypatch.setattr(spot_turn, "search", lambda *a, **k: ha._failure(next(said)))
    assert asked(look, occupancy="usual").status == "timeout"  # one of them ran out of time: not a no


def test_an_aisles_next_steps_keep_their_distance_from_the_pallet_and_thin_the_walls_alone():
    from types import SimpleNamespace as N

    from forklift_core.planning import hybrid_astar as ha
    from forklift_core.survey import goto as G

    data = np.zeros((80, 80), np.int8)
    data[10:12], data[:10] = 100, -1  # a wall two rows deep, seen from above
    c = N(dmap=G.DriveMap(data, (0.0, 0.0, 0.0), 0.05, (0.0, 4.0, 0.0, 4.0), "m"), G=G, platforms=lambda: (), planner=ha.PlannerConfig(clearance_m=0.10))
    c.map_for = lambda *a: gd.GotoClient.map_for(c, *a)
    goal = {"goal": [2.0, 1.0], "narrow": 0.06, "avoid": [[2.0, 3.0, 0.0, 0.3, 0.45]]}
    usual = c.map_for(goal, None).grid().occupied
    steps = gd.GotoClient.nearer_for(c, goal, None)
    assert [clear for clear, _ in steps] == [0.06, 0.04] and all(clear + pad >= 0.06 for clear, pad in gd.NARROW_LESS)
    for _, grid in steps:
        assert grid.occupied[:, 10].all() and not grid.occupied[:, 11].any() and usual[:, 11].all()
        assert 0 < grid.occupied[:, 40:].sum() < usual[:, 40:].sum() and not (grid.occupied & ~usual).any()
    assert gd.GotoClient.nearer_for(c, {**goal, "narrow": 0.02}, None) == ()


def test_an_aisle_whose_ways_may_not_begin_where_it_stands_says_so(monkeypatch):
    """The truck moves a little by that answer and looks again: 4.5 cm beside something after a look, the 6 cm way may not begin and the
    4 cm one has none (Codex q130)."""
    from types import SimpleNamespace as N

    from forklift_core.planning import hybrid_astar as ha
    from forklift_core.planning import spot_turn

    monkeypatch.setattr(spot_turn, "search", lambda *a, **k: N(success=False, status="invalid_start" if a[5].clearance_m > 0.05 else "no_path"))
    at = ha.Pose2D(0.0, 0.0, 0.0)
    look = gd.way_search({"narrow": 0.06}, ((0.04, None),))
    assert look(at, at, [], None, None, ha.PlannerConfig(clearance_m=0.06)).status == "invalid_start"


def test_a_goal_that_only_asks_for_turns_on_the_spot_keeps_as_far_off_things_as_every_goal(monkeypatch):
    """The way home with no room behind (HIL 2027-01-01, mixed round 54): no nearer to the walls or the pallet put down."""
    from types import SimpleNamespace as N

    from forklift_core.planning import hybrid_astar as ha
    from forklift_core.planning import spot_turn
    from forklift_core.survey import goto as G

    data = np.zeros((80, 80), np.int8)
    data[:10] = 100
    c = N(dmap=G.DriveMap(data, (0.0, 0.0, 0.0), 0.05, (0.0, 4.0, 0.0, 4.0), "m"), G=G, platforms=lambda: ())
    goal = {"goal": [2.0, 1.0], "avoid": [[2.0, 3.0, 0.0, 0.3, 0.45]]}
    grid = lambda **f: gd.GotoClient.map_for(c, {**goal, **f}).grid().occupied  # noqa: E731
    assert (grid(turns=True) == grid()).all() and grid(narrow=0.06).sum() < grid().sum()
    assert gd.GotoClient.nearer_for(c, {**goal, "turns": True}, None) == ()
    planner, asked = ha.PlannerConfig(clearance_m=0.10), []
    assert gd.planner_for(planner, {"turns": True}) is planner and gd.outline_for(G, ha.Footprint(1.29, 0.17, 0.36), {"turns": True}).half_width_m == 0.36
    at = ha.Pose2D(0.0, 0.0, 0.0)
    # the lidar's marks stand 20-25 cm before the wall, and the permission to drive holds a stroke that goes nearer: as far off as there is a
    # way, and no nearer than every way (HIL 2027-01-01: planned to 10 cm, 470 s on one spot with a wall 0.5 m behind)
    for stood, most, want, status in ((0.5, 0.5, [0.25], "ok"), (0.5, 0.16, [0.25, 0.20, 0.15], "ok"), (0.16, 0.16, [0.25, 0.20, 0.15], "ok"),
                                      (0.5, 0.0, [0.25, 0.20, 0.15, 0.10], "no_path"), (0.12, 0.0, [0.25, 0.20, 0.15, 0.10], "no_path"),
                                      (0.0, 0.0, [0.25, 0.20, 0.15, 0.10], "invalid_start")):
        def way(*a, stood=stood, most=most, **k):
            m = a[5].clearance_m
            asked.append(m)
            return N(success=m <= most, status="ok" if m <= most else "no_path" if m <= stood else "invalid_start")

        asked.clear()
        monkeypatch.setattr(spot_turn, "search", way)
        assert gd.way_search({"turns": True})(at, at, (), None, None, planner).status == status and asked == pytest.approx(want), (stood, most, asked)
    asked.clear()
    monkeypatch.setattr(ha, "plan_hybrid_astar", way)
    gd.way_search({})(at, at, (), None, None, planner)
    assert asked == [planner.clearance_m]  # the usual search, once, as far off as ever


def test_what_is_free_behind_is_told_with_where_the_wheels_were(monkeypatch):
    """By the map's walls where no beam comes back from there: 0.84 m before a wall the lidar said 9.9 (Codex q128)."""
    import asyncio

    c, look = _bays_client()
    at = {**c.state(), "odom_wheel": {"x_m": 1.0, "y_m": 2.0, "yaw_rad": 0.5, "restarts": 3}}
    c.state = lambda: at
    monkeypatch.setattr(gd, "wheel_of", lambda s: (1.0, 2.0, 0.5, 3))
    for told, want in (((0.84, 9.9), [0.84, 9.9, 1.0, 2.0, 0.5, 3.0]), (None, None)):
        c.free_behind = lambda *_, told=told: told
        asyncio.run(c.report_localize())
        assert c.said["behind"] == want


def _behind_client(monkeypatch):
    from types import SimpleNamespace as N

    from forklift_core.survey import goto as G

    data = np.zeros((80, 80), np.int8)
    data[40, 9] = 100  # one cell, x 0.45 to 0.5: a post
    now, told = [100.0], [(None, None)]
    monkeypatch.setattr(gd, "time", N(monotonic=lambda: now[0]))
    c = N(dmap=G.DriveMap(data, (0.0, 0.0, 0.0), 0.05, (0.0, 4.0, 0.0, 4.0), "m"), G=G, footprint=N(rear_m=0.17), seen_behind=lambda age: told[0])
    return c, now, told


@pytest.mark.parametrize(("seen", "pose", "want"), [
    (0.5, (1.0, 2.0, 0.0), (0.5, 0.33)), (9.9, (1.0, 2.0, 0.0), (9.9, 0.33)), (None, (1.0, 2.0, 0.0), (9.9, 0.33)),
    (9.9, (1.0, 2.0, math.pi), (9.9, 9.9)), (None, None, None), (3.0, None, (3.0, 9.9))])
def test_what_is_behind_is_told_by_the_lidar_and_by_the_map(monkeypatch, seen, pose, want):
    c, _, told = _behind_client(monkeypatch)
    told[0] = seen, 1.0
    assert gd.GotoClient.free_behind(c, pose, (0.0, 0.0, 0.0, 0, 0.0)) == (None if want is None else pytest.approx(want, abs=0.01))


def test_a_thing_seen_behind_and_then_not_stands_there_for_a_while_yet(monkeypatch):
    """Few beams come back from straight behind: one scan without them is not the thing gone (Codex q128, q129)."""
    c, now, told = _behind_client(monkeypatch)

    def lidar(seen, x=0.0, yaw=0.0, restarts=0):
        told[0] = seen, None
        got = gd.GotoClient.free_behind(c, None, (x, 0.0, yaw, restarts, 0.0))
        return None if got is None else got[0]

    assert lidar(0.5) == 0.5
    now[0] = 104.0
    assert lidar(9.9) == lidar(None) == 0.5 and lidar(9.9, x=-0.2) == pytest.approx(0.3)
    assert lidar(9.9, yaw=0.1) == 9.9 and lidar(9.9, restarts=1) == 9.9
    now[0] = 105.1
    assert lidar(9.9) == 9.9 and lidar(None) is None
    assert lidar(0.3) == 0.3 and lidar(2.0) == 2.0  # farther off now: that counts at once


def test_what_an_old_scan_saw_behind_is_nearer_by_the_way_backed_since(monkeypatch):
    c, _, told = _behind_client(monkeypatch)
    for stamp, x, seen, want in ((10.0, 0.0, 0.9, 0.9), (11.0, -0.2, 0.7, 0.62), (12.0, 0.0, 0.9, 0.9)):  # the scan 0.4 s older than the wheels
        told[0] = seen, stamp - 0.4
        assert gd.GotoClient.free_behind(c, None, (x, 0.0, 0.0, 0, 0.0), stamp)[0] == pytest.approx(want)


def test_a_narrow_goal_is_searched_nearer_the_walls_and_with_turns_on_the_spot(monkeypatch):
    """docs/plans/2026-12-27-scaled-aisle-trailer.md: the goal's own word, the next one without it as ever."""
    from forklift_core.planning import hybrid_astar, spot_turn
    from forklift_core.planning.geometry import Footprint
    from forklift_core.survey import goto as G
    from forklift_core.planning.hybrid_astar import PlannerConfig

    planner = PlannerConfig(clearance_m=0.10)
    with monkeypatch.context() as m:
        m.setattr(hybrid_astar, "plan_hybrid_astar", lambda *a, **k: hybrid_astar._failure("the usual"))
        assert gd.way_search({"narrow": 0.0})().status == "the usual"
    assert gd.planner_for(planner, {"narrow": 0.02}).clearance_m == 0.02 and gd.planner_for(planner, {}) is planner
    c, at = _drive_client(monkeypatch, [0.0])
    c.footprint = Footprint(0.1, 0.1, 0.1)
    c.planner, asked = planner, []
    straight = spot_turn.straight_on
    monkeypatch.setattr(spot_turn, "straight_on", lambda *a, **kw: None)
    monkeypatch.setattr(spot_turn, "search", lambda *a, **kw: (asked.append(a[5].clearance_m), hybrid_astar.plan_hybrid_astar(*a, **kw))[1])
    monkeypatch.setattr(spot_turn, "by_straights", lambda s, g, o, fps, b, cfgs, **kw: (
        widths.append([f.half_width_m for f in fps]), spot_turn.search(s, g, o, fps[1], b, cfgs[1], **kw))[1])
    widths = []
    assert _go(c, 0.8, narrow=0.02)["end"] == "arrived" and set(asked) == {G.NARROW_TURN_M}  # nearer on its straights alone
    assert widths[0] == pytest.approx([0.1 - G.BESIDE_HALF_M, 0.1, 0.1 - G.BESIDE_HALF_M - G.BESIDE_OWN_M])
    asked.clear()
    monkeypatch.setattr(spot_turn, "straight_on", straight)  # one curve on is taken before any search
    c, at = _drive_client(monkeypatch, [0.0])
    c.footprint = Footprint(0.1, 0.1, 0.1)
    c.planner = planner
    assert _go(c, 0.8, narrow=0.02)["end"] == "arrived" and not asked
    c, at = _drive_client(monkeypatch, [0.0])
    c.footprint = Footprint(0.1, 0.1, 0.1)
    assert _go(c, 0.8)["end"] == "arrived" and not asked


def test_stands_at_the_goal_that_every_look_denies_end_the_goal(monkeypatch):
    """Lead 2026-12-22: no endless standing and starting -- GOAL_STANDS_MAX stands, then the truck is given back with
    its reason and the distance left."""
    c, at = _drive_client(monkeypatch, [0.25])
    rec = _go(c, 0.8)
    assert [leg["end"] for leg in rec["legs"]] == ["at_goal"] * gd.GOAL_STANDS_MAX
    assert (rec["end"], rec["reason"]) == ("failed", "goal_missed") and at["starts"] == gd.GOAL_STANDS_MAX
    assert rec["belief_error_m"] > gd.PROMISE_M


def test_an_arrival_that_fits_another_place_too_is_not_said(monkeypatch):
    """Codex impl r3 P2-1: the truck 4 m from the goal, at the place that looks alike, was said to have arrived."""
    from types import SimpleNamespace

    c, at = _drive_client(monkeypatch, [0.0])
    c.rivals = [SimpleNamespace(pose=lambda s: None)]
    rec = _go(c, 0.8)
    assert (rec["end"], rec["reason"]) == ("failed", "place_ambiguous")


@pytest.mark.parametrize(("start", "short", "warned"), [(-5.3, 4.07, False), (-5.3, 5.36, False), (9.0, 2.2, False),
                                                        (-2.0, 60.0, True)])
def test_a_motor_that_stops_short_of_its_command_does_not_keep_the_truck_standing(monkeypatch, start, short, warned):
    """The truck's motor stood 1.1-5.4 deg off its command, 0 deg too (2026-12-21): the command goes past the angle by
    what is missing and the leg drives; one that moves no further is driven as it stands, with a warning."""
    c, at = _drive_client(monkeypatch, [0.0], motor=(start, short))
    g = _go(c, 0.5)
    assert g["end"] == "arrived", g
    assert at["x"] == pytest.approx(0.5, abs=0.15)
    said = [w for w in c.report["goto"]["warnings"] if w["warning"] == "steer_short"]
    assert bool(said) == warned and all(w["stood_deg"] == start for w in said)


def test_a_new_session_begins_where_the_last_one_left_the_truck(tmp_path):
    """Truck day 2026-12-22: every restart asked for the truck back at the survey's start."""
    from types import SimpleNamespace

    here = tmp_path / "goto_here.json"
    assert gd.here_seed(here, "m1") == []
    c = SimpleNamespace(args=SimpleNamespace(here=here), localized=False, dmap=SimpleNamespace(map_id="m1"),
                        belief=SimpleNamespace(pose=lambda s: (2.0, 1.0, 0.5)), report={"goto": {}})
    gd.keep_here(c, {})
    assert not here.exists()  # not localized: nothing to keep
    c.localized = True
    gd.keep_here(c, {})
    assert gd.here_seed(here, "m1") == [("here", (2.0, 1.0, 0.5))]
    assert gd.here_seed(here, "another map") == []
    here.write_text('{"rear": [1.0, 0.0, 0.1]}')  # by hand, for the map in use
    assert gd.here_seed(here, "m1") == [("here", (1.0, 0.0, 0.1))]
    here.write_text('{"rear": [1.0, null, 0.1]}')
    assert gd.here_seed(here, "m1") == []


def test_a_client_started_again_begins_where_the_one_before_it_left_the_truck(tmp_path):
    """Lead 2027-01-01: on the same console, by the wheels since; another console, or encoders begun anew: the seeds as ever."""
    from types import SimpleNamespace

    def client(epoch=7, map_id="m1"):
        return SimpleNamespace(args=SimpleNamespace(here=tmp_path / "goto_here.json"), localized=False, dmap=SimpleNamespace(map_id=map_id),
                               p=SimpleNamespace(epoch=epoch), belief=gd.Belief(), stood_at=None, lost_at=None, report={"goto": {}})

    first, was = client(), _state(4.0, 0.5, 0.2, driven=31.0)
    assert not gd.resume_here(first, was)  # nothing kept yet
    first.belief.set((2.0, 1.0, 1.0), was)
    first.localized = True
    gd.keep_here(first, was)
    now = _state(*gd.compose((4.0, 0.5, 0.2), (0.3, 0.0, 0.1)), driven=31.3)
    c = client()
    assert gd.resume_here(c, now) and not c.localized  # a look has to hold there first
    assert c.belief.pose(now) == pytest.approx(gd.compose((2.0, 1.0, 1.0), (0.3, 0.0, 0.1)), abs=1e-3)
    assert c.belief.path_m == pytest.approx(0.3) and c.stood_at == (c.belief.corr, 0) and c.report["goto"]["resumed"]["since_m"] == 0.3
    for other, s in ((client(epoch=8), now), (client(map_id="m2"), now), (client(), _state(0.3, 0.0, 0.1, restarts=1, driven=31.3)),
                     (client(epoch=None), now), (client(), {})):
        assert not gd.resume_here(other, s) and other.belief.corr is None
    first.low_from, first.matcher = (((0.1, 0.2, 0.3), 0), 30.0), SimpleNamespace()  # the last looks held with less on the walls
    first._here_next, first._here_was, first.belief.path_m = 0.0, None, 31.0
    gd.keep_here(first, was)
    c = client()
    assert gd.resume_here(c, now) and c.low_from == (((0.1, 0.2, 0.3), 0), -1.0)
    first.told, first._here_next, first._here_was = 30.98, 0.0, None  # on the operator's word, 2 cm ago: it stays their word
    gd.keep_here(first, was)
    c = client()
    assert gd.resume_here(c, now) and c.told == pytest.approx(-0.02)
    first.disputed = True  # the operator: it is not there -- the next client is not to begin there either
    gd.keep_here(first, was)
    assert not gd.resume_here(client(), now) and gd.here_seed(tmp_path / "goto_here.json", "m1")
    first.disputed, first._here_next = False, 0.0  # settled, the truck where it was
    gd.keep_here(first, was)
    assert gd.resume_here(client(), now)
    (tmp_path / "goto_here.json").write_text('{"rear": [1.0, 0.0, 0.1], "wall": 1}')  # an older one, or by hand
    assert not gd.resume_here(client(), now)


def test_a_goal_handed_over_keeps_the_spot_agreed_to_whatever_client_drives():
    snap = {"goal_id": "g1", "pose": [4.0, 0.0, 0.0], "moved_m": 0.8}
    s = {"goto": {"goal": {"goal_id": "g1", "handed": True}, "snap": snap}, "lease": {"holder": None, "handoff": None}}
    assert gd.agreed_spot(s) == snap
    s["goto"]["goal"]["handed"] = False
    assert gd.agreed_spot(s) is None  # nobody has agreed yet: looked for from here
    s["lease"]["handoff"] = "goto"
    assert gd.agreed_spot(s) == snap
    assert gd.agreed_spot({**s, "goto": {**s["goto"], "snap": {**snap, "pose": None}}}) is None and gd.agreed_spot({}) is None


def test_the_scans_connection_alone_closed_is_opened_again(monkeypatch):
    """Codex 2027-01-01: the client went on standing for a scan with the console's own connection up."""
    import asyncio
    from types import SimpleNamespace

    async def go():
        ended = asyncio.create_task(asyncio.sleep(0))
        p = SimpleNamespace(closed_code=None, _media_reader=ended, told=[], n=0)
        p.event = lambda name, **k: p.told.append(name)

        async def open_media():
            p.n += 1
            if p.n == 1:
                raise OSError("not yet")
            p._media_reader = asyncio.create_task(asyncio.sleep(60))

        p.open_media = open_media
        keep = asyncio.create_task(gd.keep_media(p, 0.01))
        await asyncio.sleep(0.2)
        p.closed_code = 1000
        await asyncio.wait_for(keep, 1.0)
        p._media_reader.cancel()
        return p

    p = asyncio.run(go())
    assert p.n == 2 and p.told == ["media_not_opened"]


def _look_client(answers, **kw):
    """A client whose looks answer in turn; ``refused_row`` counts as GotoClient.look counts it."""
    from types import SimpleNamespace

    c = SimpleNamespace(refused_row=0, p=SimpleNamespace(closed_code=None), state=lambda: {}, in_control=lambda s: True,
                        **kw)
    c.asked = 0

    async def look(where, whole=True, everywhere=False):
        st = answers[min(c.asked, len(answers) - 1)]
        c.asked += 1
        c.refused_row = 0 if st == "accepted" else c.refused_row + (st == "refused")  # as GotoClient.look
        return st

    c.look = look
    return c


@pytest.mark.parametrize(("answers", "said", "asked", "row"), [
    (["refused", "accepted"], "accepted", 2, 0),
    (["no_scans", "refused", "accepted"], "accepted", 3, 0),
    (["refused"], "refused", gd.LOOK_TRIES, 1),
    (["no_scans"], "no_scans", gd.LOOK_TRIES, 1),
])
def test_a_refused_look_is_taken_again_from_the_same_stand(answers, said, asked, row):
    """goto_run2, 2026-12-22: one refused look ended a goal. A stand looks up to LOOK_TRIES times and counts once."""
    import asyncio

    c, told = _look_client(answers), []
    c.live_stood = told.append
    assert asyncio.run(gd.GotoClient.look_again(c, "goal")) == said
    assert told == [answers[min(i, len(answers) - 1)] for i in range(asked)]  # each to the matching on the way
    assert (c.asked, c.refused_row) == (asked, row)


def test_the_goto_looks_as_far_as_the_room_and_fits_the_map_once(monkeypatch):
    from types import SimpleNamespace

    import numpy as np

    from forklift_core.planning.geometry import Footprint
    from forklift_core.survey.standing_match import StandingMatcher

    x = np.arange(0.0, 6.0, 0.05)
    walls = np.vstack((np.column_stack((x, 0 * x)), np.column_stack((0 * x, x))))
    made = []
    fit = StandingMatcher.fit
    monkeypatch.setattr(StandingMatcher, "fit", lambda self: made.append(1) or fit(self))
    c = SimpleNamespace(matcher=None, footprint=Footprint(1.29, 0.17, 0.36), mount=lambda: None,
                        dmap=SimpleNamespace(wall_points=lambda: walls), report={"goto": {"warnings": []}})
    m = gd.GotoClient.ensure_matcher(c)
    assert c.report["goto"]["search"] in ("numba", "tree") and not c.report["goto"]["warnings"]
    assert m.cfg.range_max_m == 14.0 and len(made) == 1  # before the first look
    assert m._fitted()[0] is m._fitted()[0]
    assert gd.GotoClient.ensure_matcher(c) is m and len(made) == 1


def test_a_flickering_angle_does_not_keep_a_leg_that_goes_as_it_stands(monkeypatch):
    """Codex r2 P2-2: +-0.35 deg from state to state is more than the tour driver's own settled steering."""
    c, at = _drive_client(monkeypatch, [0.0], motor=(-2.0, 60.0, 0.35))
    assert _go(c, 0.3)["end"] == "arrived"


def test_time_without_a_new_state_is_not_waited_for_the_steering(monkeypatch):
    """Codex r2 P2-1: 0.6 s without a state at 2.6 s of the standing wait: it starts again."""
    c, at = _drive_client(monkeypatch, [0.0], motor=(-2.0, 60.0))
    fresh, held, t0, went = c.state, {}, time.monotonic(), []

    def state():
        if 2.6 < time.monotonic() - t0 < 3.2 and held:
            return held["s"]
        held["s"] = fresh()
        return held["s"]

    send = c.p.teleop

    async def teleop(speed, curvature, deadman):
        if speed:
            went.append(time.monotonic() - t0)
        await send(speed, curvature, deadman)

    c.state, c.p.teleop = state, teleop
    assert _go(c, 0.3)["end"] == "arrived" and went[0] > 6.0


@pytest.mark.parametrize("yaw, asked_m, free_m, said, carried", [
    (0.0, 12.4, 4.6, 4.6, {}),   # the heading asked costs a detour: both lengths
    (0.0, 12.4, 12.2, None, {}),  # hardly shorter without it
    (0.0, 12.4, None, None, {}),  # none found without it in the time
    (0.0, 3.2, 1.0, None, {}),    # about straight there: not looked for
    (None, 12.4, 4.6, None, {}),  # a plain click asked for no heading
    (0.0, 12.4, 4.6, None, {"back_m": 0.75}),  # a pallet tool's goal: a press on the map would drop what it carries
])
def test_a_heading_that_costs_a_detour_is_told_with_the_way_without_it(yaw, asked_m, free_m, said, carried):
    """User's page note 2026-12-22: the card says how long the way is, and what it would be with no heading asked."""
    import asyncio
    from types import SimpleNamespace

    asked = []

    def snap_goal(dmap, fp, planner, pose, xy, heading, **k):
        asked.append(heading)
        length = asked_m if len(asked) == 1 else free_m
        plan = None if length is None else SimpleNamespace(length_m=length, poses=np.zeros((5, 3)))
        return SimpleNamespace(pose=None if plan is None else (*xy, 0.0), moved_m=0.0, reason=None, plan=plan)

    c = _client(_state(0.0, 0.0, 0.0))
    c.belief.set((0.0, 0.0, 0.0), c.state())
    c.dmap, c.footprint, c.planner = SimpleNamespace(avoiding=lambda boxes, pad: None), None, SimpleNamespace(clearance_m=0.1)
    c.G = SimpleNamespace(snap_goal=snap_goal, AVOID_PAD_M=0.25, grown=lambda fp, outline: fp)

    async def off_loop(fn):
        return fn()

    c.off_loop, c.map_for = off_loop, lambda goal, pose=None, pad_m=None: gd.GotoClient.map_for(c, goal, pose, pad_m)
    c.nearer_for, c.search_for = (lambda *a, _n=n, **k: getattr(gd.GotoClient, _n)(c, *a, **k) for n in ("nearer_for", "search_for"))
    snap = asyncio.run(gd.GotoClient.snap_for(c, {"goal_id": "g1", "goal": [3.0, 0.0], "yaw": yaw, **carried}))
    assert (snap["length_m"], snap["free_m"]) == (asked_m, said)
    assert asked == ([yaw, None] if yaw is not None and asked_m > 4.0 and not carried else [yaw])


@pytest.mark.parametrize("goal, off, turned", [({}, False, False), ({"beside": [0.43, 0.92]}, False, True), ({"beside": [0.43, 0.92]}, True, False),
                                               ({"beside": [0.43, 0.92], "outline": [1.42, 0.17, 0.36]}, False, False),
                                               ({"beside": [0.43, 0.92], "aside": 1}, False, True), ({"beside": [0.43, 0.92], "shut": 1}, False, True),
                                               ({"beside": [0.43, 0.92], "rooms": (0.10, 0.20)}, False, False), ({"beside": [0.43, 0.92], "rooms": (0.099, 0.20)}, False, True),
                                               ({"beside": [0.43, 0.92], "rooms": (0.06, 0.069)}, False, False), ({"beside": [0.43, 0.92], "rooms": (0.06, 0.071)}, False, True)])
def test_the_way_to_a_pallet_between_walls_ends_along_them(monkeypatch, tmp_path, goal, off, turned):
    """The mark 3 deg off: 2.8 m before it that line is 15 cm to the side, where the trailer's door leaves 7 (mock, 2026-12-31). Turned about the
    pallet's face; the forks go in by the camera as ever."""
    import asyncio
    from types import SimpleNamespace

    from forklift_core.survey import goto as G

    (tmp_path / "hwday_looks").mkdir()
    if off:
        (tmp_path / "hwday_looks" / "marked_angle").touch()
    monkeypatch.setattr(gd.Path, "home", lambda: tmp_path)
    asked, w = [], math.radians(-3.0)
    face = (5.48, 0.215)
    c = _client(_state(0.0, 0.0, 0.0))
    c.belief.set((0.0, 0.0, 0.0), c.state())
    c.footprint, c.planner, c.dmap = G.Footprint(1.29, 0.17, 0.36), G.PlannerConfig(curvature_limit_inv_m=0.3, clearance_m=0.1), "map"

    def along(dmap, at, yaw, beside):
        assert dmap == "map" and at == pytest.approx(face) and yaw == pytest.approx(w) and tuple(beside) == (0.43, 0.92)
        return 0.0

    def snap(dmap, fp, planner, pose, xy, yaw, **k):
        asked.append((*xy, yaw))
        shut = goal.get("shut") and yaw == 0.0
        return SimpleNamespace(pose=None if shut else (*xy, yaw), moved_m=0.0, reason="no_path" if shut else "as_clicked", plan=None)

    def room(dmap, footprint, pose, walls):  # of the way as marked, then as turned
        assert dmap == "map" and footprint is c.footprint and walls == (0.0, [0.43, 0.92])
        return goal.get("rooms", (0.03, 0.10))[pose[2] == 0.0]

    c.G = SimpleNamespace(snap_goal=snap, grown=G.grown, along_walls=along, room_beside=room, ALONG_ROOM_M=G.ALONG_ROOM_M,
                          said_walls=lambda face, heading, beside: (heading, beside))

    async def off_loop(fn):
        return fn()

    c.off_loop, c.map_for, c.search_for = off_loop, lambda *a: None, lambda goal, *a, **k: gd.way_search(goal)
    box = [face[0] + 0.1475 * math.cos(w), face[1] + 0.1475 * math.sin(w), w, 0.295, 0.455]
    ask = {"goal_id": "g1", "goal": [face[0] - 2.0 * math.cos(w), face[1] - 2.0 * math.sin(w)], "yaw": w, "narrow": 0.005, "avoid": [box], **goal}
    if goal.get("aside"):  # a spot not on the pallet's middle line keeps its own distance from it
        ask["goal"][1] += 0.2
        got = asyncio.run(gd.GotoClient.snap_for(c, ask))
        assert asked[0] == pytest.approx((face[0] - 2.0 - 0.2 * math.sin(math.radians(3.0)), face[1] + 0.2 * math.cos(math.radians(3.0)), 0.0), abs=1e-6)
        return
    got = asyncio.run(gd.GotoClient.snap_for(c, ask))
    if goal.get("shut"):  # no way to the turned place: the marked one is looked for too, as before
        assert asked == [pytest.approx((face[0] - 2.0, face[1], 0.0)), pytest.approx((*ask["goal"], w))]
        assert got["pose"] == pytest.approx([*ask["goal"], w]) and got["squared_deg"] is None
        return
    assert asked[0] == pytest.approx((face[0] - 2.0, face[1], 0.0) if turned else (*ask["goal"], w))
    assert got["squared_deg"] == (pytest.approx(3.0) if turned else None)


def test_a_goal_that_ends_with_the_place_lost_says_lost_before_it_gives_the_truck_back(monkeypatch):
    """The page must not read the last good place as 'found again' in the moment the goal ends."""
    import asyncio

    c, _ = _drive_client(monkeypatch, [0.0])
    order = []

    async def look(where, whole=True, everywhere=False):
        return "refused"

    async def report_localize(snap=None, timeout=5.0):
        order.append(("localize", c.localized))
        await asyncio.sleep(30.0)  # a send that hangs does not keep the lease

    async def request(what, *a, **k):
        order.append(what)
        return {"t": "ack"}

    c.look, c.report_localize, c.p.request = look, report_localize, request
    rec = _go(c, 0.8)
    assert rec["end"] == "failed" and not c.localized
    assert order.index(("localize", False)) < order.index("lease_release")


class _Live:
    """The matcher of the drive's corrections stood in for: answers as told, one second of path between them."""

    def __init__(self, answers, every_m=0.2):
        self.answers, self.every, self.next, self.off, self.rows = list(answers), every_m, 0.2, None, []
        self.trail, self.calls = type("T", (), {"add": staticmethod(lambda *a: None)}), []

    def stood(self, *a):
        self.calls.append("stood")

    def drop(self):
        self.calls.append("drop")

    matcher = type("M", (), {"ready": True})

    def step(self, now, corr, restarts, scans, every_s=1.0):
        if not self.answers or self.driven() < self.next:
            return None
        self.next += self.every
        return self.answers.pop(0)(corr, self.driven())


def _taken(corr, driven):
    return {"corr": corr, "rear": (driven - 0.04 + corr[0], corr[1], corr[2]), "driven_m": driven - 0.04, "stamp_s": 1.0,
            "stats": {"points": 300}}


def _live_client(monkeypatch, answers, look_m):
    import types

    c, at = _drive_client(monkeypatch, [0.0])
    c.live, c.live_told, c.live_n, c.live_path = _Live(answers), False, 0, 0.0
    c.live.driven = lambda: at["driven"]
    c.live_step = types.MethodType(gd.GotoClient.live_step, c)
    c.live_stood, c.fix_heard = types.MethodType(gd.GotoClient.live_stood, c), gd.GotoClient.fix_heard
    c.p.scans, c.args.look_m, told, c.deaf = [], look_m, [], 0

    async def status(gid, phase, **f):
        told.append(f.get("fix"))
        if f.get("fix") and c.deaf:
            c.deaf -= 1
            return {"t": "reject", "reason": "busy"} if c.deaf % 2 else None
        return {"t": "ack"}

    c.status = status
    return c, at, told


def test_a_drive_that_is_corrected_on_its_way_does_not_stop_to_look(monkeypatch):
    """The user, 2026-12-22: correct the place while driving, not standing. Without: a stand every --look-m."""
    c, at, told = _live_client(monkeypatch, [_taken] * 30, 0.5)
    rec = _go(c, 3.0)
    assert rec["end"] == "arrived" and at["starts"] == 1 and [leg["end"] for leg in rec["legs"]] == ["at_goal"]
    fixes = [f for f in told if f]
    assert len(fixes) >= 13 and all(f["moving"] and f["corr"] == [0.0, 0.0, 0.0] for f in fixes)
    assert len({f["look_id"] for f in fixes}) == len(fixes)
    c, at, _told = _live_client(monkeypatch, [], 0.5)
    rec = _go(c, 3.0)
    assert rec["end"] == "arrived" and at["starts"] >= 6


def test_a_drive_stands_again_once_no_match_is_taken_for_a_leg(monkeypatch):
    c, at, _told = _live_client(monkeypatch, [_taken] * 5, 0.5)
    rec = _go(c, 3.0)
    assert rec["end"] == "arrived" and rec["legs"][0]["end"] == "look"
    assert c.live.calls[0] == "stood" and c.live.calls.count("drop") >= len(rec["legs"])


def test_a_large_correction_ends_the_leg_with_a_look(monkeypatch):
    c, at, told = _live_client(monkeypatch, [lambda *a: {"look": "large_correction"}], 9.0)
    rec = _go(c, 1.0)
    assert [leg["end"] for leg in rec["legs"]] == ["look", "at_goal"] and rec["end"] == "arrived"


def test_no_correction_on_the_way_while_two_places_fit(monkeypatch):
    c, at, told = _live_client(monkeypatch, [_taken] * 30, 9.0)
    c.rivals = [object()]
    assert gd.GotoClient.live_step(c, c.state()) is None and len(c.live.answers) == 30


def test_a_correction_the_bridge_did_not_take_is_sent_until_it_has_it(monkeypatch):
    """Codex r2 P1-3: the client drove on 5 cm corrected and the map's walls stayed where they were."""
    c, at, told = _live_client(monkeypatch, [_taken], 9.0)
    c.deaf = 3
    assert _go(c, 3.0)["end"] == "arrived"
    ids = [f["look_id"] for f in told if f]
    assert ids == ["m1"] * 4


def test_a_correction_away_from_the_goal_is_no_way_driven_past_it(monkeypatch):
    """Codex r2 P2-5: 6 cm before the goal, 2 cm back on the map: the truck is not past it."""
    def back(corr, driven):
        return {**_taken(corr, driven), "corr": (corr[0] - 0.02, corr[1], corr[2])}

    c, at, told = _live_client(monkeypatch, [back], 9.0)
    c.live.next = 0.94
    rec = _go(c, 1.0)
    assert [leg["end"] for leg in rec["legs"]] == ["at_goal"] and at["x"] >= 1.0  # on to it, by the corrected place


def test_the_turn_since_a_correction_is_counted_from_its_scan(monkeypatch):
    """Codex r2 P2-6: from its answer, a turn driven meanwhile was not in the 35 deg."""
    c, at, told = _live_client(monkeypatch, [lambda corr, d: {**_taken(corr, d), "rear": (d, 0.0, math.radians(-20.0))}],
                               9.0)
    c.args.look_deg = 15.0  # the truck faces 0: 20 deg from where the scan was taken
    rec = _go(c, 1.0)
    assert rec["legs"][0]["end"] == "look"


def test_a_stand_counts_for_the_next_goal_with_the_switch_off_too(monkeypatch, tmp_path):
    c, at, told = _live_client(monkeypatch, [_taken] * 9, 9.0)
    c.args.here = tmp_path / "goto_here.json"
    c.belief.track(c.state())
    monkeypatch.setattr(gd, "keep_here", lambda *a: None)
    (tmp_path / gd.LIVE_OFF).touch()
    rec = _go(c, 1.0)
    assert rec["live_fix"] is False and not any(told) and "stood" in c.live.calls
    assert len(c.live.answers) == 9


def test_the_matching_begins_with_the_look_that_was_before_it(monkeypatch):
    """Codex r3 P2: the first look came before the process; with the goal's own look refused no match was asked for."""
    from types import SimpleNamespace

    from forklift_core.survey import live_fix

    made = SimpleNamespace(ready=True)
    monkeypatch.setattr(live_fix, "MatchApart", lambda *a: made)
    b = gd.Belief()
    b.set((1.0, 0.0, 0.0), _state(0.0, 0.0, 0.0, driven=0.3))
    c = SimpleNamespace(live=None, args=SimpleNamespace(live_fix=True), belief=b, report={"goto": {}},
                        matcher=SimpleNamespace(fp=None, mount=None, cfg=None, reference=None))
    c.live_stood = lambda st: gd.GotoClient.live_stood(c, st)
    gd.GotoClient.start_live(c)
    assert c.live._look == (b.corr, b.restarts, 0.3)


def test_a_place_gone_too_far_from_the_encoders_stands_for_a_look_and_is_kept_till_then(monkeypatch):
    """Truck day 2026-12-22: put back to the encoders' place, which was the wrong one, it was not found again."""
    def aside(corr, driven):
        return {**_taken(corr, driven), "corr": (0.0, 0.03, 0.0)}

    c, at, told = _live_client(monkeypatch, [aside, lambda corr, d: {"look": "far_from_look"}], 9.0)
    seen, look = [], c.look_again

    async def looked(where, whole=True, everywhere=False, gid=None):
        seen.append((c.belief.corr, c.doubt))
        c.doubt = None
        return await look(where)

    c.look_again = looked
    rec = _go(c, 3.0)
    assert [leg["end"] for leg in rec["legs"]] == ["look", "at_goal"] and rec["end"] == "arrived"
    assert seen[1] == ((0.0, 0.03, 0.0), "far_from_look")  # the matches' place, and why it is asked


# docs/plans/2026-12-22-goto-blocked-way.md: the permit kept 0.22 m from a corner the plan passed at 0.10 m, and three plans in a
# row drove at it (UBAI 1165627)
def _stall(direction, why="occupied", **f):
    return {"event": "stalled", "permit": {"limit_mps": 0.0, **f, "direction": direction, "blocked": why}}


def test_the_way_a_leg_was_blocked_is_read_from_its_own_stall():
    ahead, back = {"intent": 0.7, "sent": 0.45}, {"intent": -0.8, "sent": -0.48}
    assert gd.blocked_way([_stall(1)], {"intent": 0.7, "sent": 0.0}) is None  # told to stand: its steering settling
    assert gd.blocked_way([_stall(1)], ahead) == 1 and gd.blocked_way([_stall(-1)], back) == -1
    # the forward side's word on a leg that asked to back, or no word on the way: nothing was learnt of the way back
    assert gd.blocked_way([_stall(1)], back) is None and gd.blocked_way([_stall(None, "ok")], back) is None
    assert gd.blocked_way([_stall(-1, "unknown")], back) == -1 == gd.blocked_way([_stall(-1, map_cells=3)], back)  # no waiting opens those
    assert gd.blocked_way([_stall(1, "edge")], ahead) == 1 == gd.blocked_way([_stall(None, None, reason="limit")], ahead)
    assert gd.blocked_way([_stall(None, None, reason="scan_stale")], ahead) is None  # that one ends by itself
    assert gd.blocked_way([_stall(1, limit_mps=0.019)], ahead) == 1  # too slow to start the truck (0.39 m)
    assert gd.blocked_way([_stall(1, limit_mps=0.12)], ahead) is None  # it could have gone: held by something else
    assert gd.blocked_way([{"event": "permit_blocked", "permit": {"direction": 1, "blocked": "occupied"}}], ahead) is None
    assert gd.blocked_way([], ahead) is None and gd.blocked_way([_stall(1)], None) is None
    held = {"limit_mps": 0.0, "reason": "wheel_held", "blocked": "wheel_held", "direction": 1}  # wheels that would not turn (the bridge's)
    assert gd.held_way(held, ahead) == 1 and not gd.may_leave(held) and gd.blocked_way([{"event": "stalled", "permit": held}], ahead) == 1


def test_only_what_was_seen_there_may_walk_off():
    assert gd.may_leave({"blocked": "occupied"}) and not gd.may_leave({"blocked": "occupied", "map_cells": 3})
    assert not gd.may_leave({"blocked": "unknown"}) and not gd.may_leave({"reason": "limit"}) and not gd.may_leave(None)


@pytest.mark.parametrize("reason, word", [("scan_stale", "wait_scans"), ("sensor_silent:lidar", "wait_scans"), ("evidence_stale", "wait_scans"),
                                          ("odometry_invalid:gap", "wait_place"), ("state_delay_over_budget", "wait_state"),
                                          ("lidar_off", "lidar_off"), ("layer_worker_dead", "layer_dead")])
def test_what_a_leg_waits_for_is_told_with_its_seconds_and_a_moment_of_it_is_not(reason, word):
    cmd, pm, w = {"sent": 0.4}, {"limit_mps": 0.0, "reason": reason, "direction": None}, gd.Waiting()
    assert w.told(10.0, pm, cmd) == (None, None) and w.told(10.9, pm, cmd) == (None, None)
    assert w.told(13.0, pm, cmd) == (word, 3.0)
    assert w.told(13.1, {"limit_mps": 0.3, "reason": "ok"}, cmd) == (None, None)
    assert w.told(13.2, pm, cmd) == (None, None)  # another one
    assert gd.held_way(pm, cmd) is None and gd.held_kind(pm, {"sent": 0.0}) == (None, None)


def test_a_wall_behind_is_moved_off_at_once_and_not_waited_for(monkeypatch):
    """Lead 2026-12-25: no way round and nothing that leaves -- a short move the other way, planned anew from its end."""
    asked = []
    for cells in (None, 4):
        c = _blocked_client(monkeypatch, no_way_with_bars=True, stall=_stall(1, **({} if cells is None else {"map_cells": cells})))
        c.short_move = lambda pose, held, *a, **k: asked.append(k["away"])
        _go(c, 0.8)
        asked.append(None)
    seen, wall = asked[:asked.index(None)], asked[asked.index(None) + 1:-1]
    assert len(wall) == len(seen) + 1, asked  # asked for from the first time on
    assert all(wall) and not any(seen), asked  # and away from it first
    from types import SimpleNamespace

    gears = []
    c.G = SimpleNamespace(short_move=lambda pose, held, *a, **k: gears.append(held))
    for away in (False, True):
        gd.GotoClient.short_move(c, (0.0, 0.0, 0.0), (-1, 1), [], None, None, away=away)
    assert gears == [(-1, 1), (1, 1)]


def test_a_wall_seen_a_little_off_its_marks_is_that_wall():
    """Mock 2026-12-27: the tail 5 cm before the aisle's wall, seen 6 cm before its marks: "may walk off", 30 s, four times over."""
    walls = np.array([(x / 40, -0.96) for x in range(200, 280)])
    pm = {"blocked": "occupied", "pose": [6.0223, -0.4534, 1.2908], "cells_xy_m": [[6.288, -0.837], [6.312, -0.837]]}  # as recorded
    pose = (6.1261, -0.5197, 1.2687)  # the same on the map
    assert gd.seen_wall(pm, pose, walls) and gd.seen_wall({**pm, "cells_xy_m": None, "first_cell_xy_m": [6.288, -0.837]}, pose, walls)
    assert not gd.seen_wall({**pm, "cells_xy_m": [[6.288, -0.837], [6.3, -0.70]]}, pose, walls)  # something before it, too
    assert not gd.seen_wall(pm, None, walls) and not gd.seen_wall({"blocked": "occupied"}, pose, walls)
    from types import SimpleNamespace

    c = SimpleNamespace(dmap=SimpleNamespace(wall_points=lambda: walls))
    leaves = lambda goal, p=pm: gd.GotoClient.leaves(c, p, pose, goal)  # noqa: E731
    assert not leaves({"narrow": 0.06}) and leaves({}) and leaves({"narrow": 0.06}, {**pm, "cells_xy_m": [[6.3, -0.70]]})


def _box(x0, y0, x1, y1):
    xs, ys = np.arange(x0, x1 + 1e-6, 0.05), np.arange(y0, y1 + 1e-6, 0.05)
    return np.array([(x, y) for x in xs for y in (y0, y1)] + [(x, y) for y in ys for x in (x0, x1)])


OUTLINE = types.SimpleNamespace(front_m=1.29, rear_m=0.17, half_width_m=0.36)


def _at(pose, *uv):
    """(ahead, to the left) of ``pose`` -> x, y."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return [[pose[0] + u * c - v * s, pose[1] + u * s + v * c] for u, v in uv]


def test_what_held_the_way_is_the_maps_or_not_and_how_a_person_moves_the_truck_from_it():
    """Mixed round 35 (mock, 2027-01-02), as recorded: the left tip beside a box of the map, its cells painted 0.2 m out from it."""
    walls, pose, odo = _box(-1.2, 3.9, 0.8, 4.8), (-0.13, 2.83, 0.41), (1.0, 2.0, 1.2)
    told = []
    for at in (pose, odo):  # the wheels' frame is not the map's
        tip, = _at(at, (1.3, 0.40))
        pm = {"blocked": "occupied", "pose": list(at), "cells_xy_m": [tip], "region_xy_m": [[*tip, 0.05, 0.05]]}
        told.append(gd.by_hand(gd.held_thing(pm), pose, walls, OUTLINE, 2.0))
    assert told[0] == told[1] == {"known": True, "ahead_m": 1.3, "left_m": 0.4, "move": "back", "move_m": pytest.approx(0.2, abs=0.051)}
    # somebody beside the box reaches farther out from it than it is painted; a region cut short or none, and a bare floor: not known
    thing = gd.held_thing({**pm, "pose": list(pose), "cells_xy_m": _at(pose, (1.3, 0.4)), "region_xy_m": [[*_at(pose, (1.3, 0.4))[0], 0.05, 0.05],
                                                                                                     [*_at(pose, (1.3, 0.1))[0], 0.3, 0.3]]})
    assert gd.by_hand(thing, pose, walls, OUTLINE)["known"] is False
    assert gd.by_hand(gd.held_thing(pm), pose, np.zeros((0, 2)), OUTLINE)["known"] is False
    for rows in ([], pm["region_xy_m"] * 24):
        assert gd.by_hand(gd.held_thing({**pm, "region_xy_m": rows}), pose, walls, OUTLINE)["known"] is False
    for gone in (None, {**pm, "blocked": "unknown"}, {**pm, "cells_xy_m": None}):
        assert gd.held_thing(gone) is None


def test_somebody_beside_an_aisles_wall_is_no_wall():
    """Codex q134: between walls what is seen is painted no bigger than it is -- 0.30 m out from the wall was the map's."""
    walls = np.array([(x / 20, 0.70) for x in range(-40, 60)])
    seen = lambda y: gd.held_thing({"blocked": "occupied", "pose": [0.0, 0.0, 0.0], "cells_xy_m": [[1.1, y]], "region_xy_m": [[1.1, y, 0.4, 0.05]]})  # noqa: E731
    known = lambda y, narrow: gd.by_hand(seen(y), (0.0, 0.0, 0.0), walls, OUTLINE, narrow=narrow)["known"]  # noqa: E731
    assert not known(0.43, True) and known(0.63, True) and known(0.43, False)


def test_the_move_told_runs_into_nothing_seen():
    """Codex q134: looked at from a place put right since by 10 cm, "ahead" led into what stood 5 cm before the forks."""
    def told(u, v, behind, a=0.025, b=0.05, pose=(0.0, 0.0, 0.0)):
        return gd.by_hand(gd.held_thing({"blocked": "occupied", "pose": [5.0, 1.0, 0.0], "cells_xy_m": [[5.0 + u, 1.0 + v]],
                                         "region_xy_m": [[5.0 + u, 1.0 + v, a, b]]}), pose, np.zeros((0, 2)), OUTLINE, behind)
    for pose in ((0.0, 0.0, 0.0), (0.10, 0.0, 0.05)):
        assert told(1.34, 0.10, 0.09, pose=pose)["move"] is None
        back = told(1.34, 0.10, 2.0, pose=pose)
        assert back["move"] == "back" and 1.34 + back["move_m"] - 0.0125 > 1.29 + 0.05
    assert told(1.34, 0.0, 0.05, b=1.0)["move"] is None  # as wide as the truck: no move aside is told
    assert told(-0.20, 0.0, 0.05)["move"] == "ahead" and told(0.3, 0.40, 2.0)["move"] == "ahead" and told(0.6, 0.40, 2.0)["move"] is None


def test_a_wall_with_no_way_round_in_an_aisle_ends_the_goal_for_another_plan(monkeypatch):
    """The one that asked begins anew at once (pallet_round: five times). What may walk off is waited for as before."""
    from forklift_core.planning import hybrid_astar

    for wall, legs in ((True, 2), (False, gd.LEG_FAILS_MAX)):
        c = _blocked_client(monkeypatch, no_way_with_bars=True)
        monkeypatch.setattr(gd, "way_search", lambda *a: hybrid_astar.plan_hybrid_astar)
        monkeypatch.setattr(gd, "planner_for", lambda planner, goal: planner)
        c.leaves = lambda permit, pose, goal, wall=wall: not wall
        rec = _go(c, 0.8, narrow=0.06)
        assert (rec["end"], rec["reason"]) == ("failed", "way_blocked") and len(c.legs) == legs, (wall, c.legs)


def test_a_way_that_turns_on_the_spot_held_twice_with_no_way_round_ends_the_goal(monkeypatch):
    """The last resort on the way home: seven legs held at one place and the goal asked four times, 600 s (HIL 2027-01-01)."""
    from forklift_core.planning import hybrid_astar

    for leaves in (True, False):
        c = _blocked_client(monkeypatch, no_way_with_bars=True)
        monkeypatch.setattr(gd, "way_search", lambda *a: hybrid_astar.plan_hybrid_astar)
        c.leaves = lambda *a, leaves=leaves: leaves
        c.short_move = lambda *a, **k: pytest.fail("no short move to the same place again")
        rec = _go(c, 0.8, turns=True)
        assert (rec["end"], rec["reason"]) == ("failed", "way_blocked") and len(c.legs) == 2, (leaves, c.legs)


def test_a_leg_let_go_too_slowly_to_roll_is_told_as_slow_for_something_near():
    ahead, back = {"sent": 0.45}, {"sent": -0.48}
    pm = lambda d, lim, why="occupied", **f: {"direction": d, "limit_mps": lim, "blocked": why, **f}  # noqa: E731
    assert gd.slow_for(pm(1, 0.019), ahead) and gd.slow_for(pm(-1, 0.0, map_cells=3), back)
    assert not gd.slow_for(pm(1, 0.12), ahead) and not gd.slow_for(pm(1, 0.019), back) and not gd.slow_for(pm(1, 0.0, "unknown"), ahead)
    assert not gd.slow_for(pm(1, 0.0), {"sent": 0.0}) and not gd.slow_for(None, None)


def _blocked_client(monkeypatch, open_after=None, no_way_with_bars=False, creep=0.0, first=1, dear_fails=False, stall=None):
    """``_drive_client`` on a truck whose way ahead the permit holds (until the ``open_after``-th leg) after ``creep`` m;
    ``c.plans``: each search's bars, its way ahead unless a bar is there."""
    from types import SimpleNamespace

    import survey_tour

    from forklift_core.planning import hybrid_astar

    c, at = _drive_client(monkeypatch, [0.0])
    c.planner, c.plans, c.costs, c.legs = hybrid_astar.PlannerConfig(), [], [], []
    c.leaves = gd.GotoClient.leaves.__get__(c)
    c.short_move = lambda *a, **k: None  # none left, but for the tests of the short moves

    def plan(start, goal, obstacles, footprint, bounds, config, *, barred=(), **k):
        c.plans.append(barred), c.costs.append(config.reverse_penalty)
        if barred and no_way_with_bars or dear_fails and config.reverse_penalty == gd.REVERSE_AVOID_PENALTY:
            return SimpleNamespace(success=False, status="no_path")
        way = -first if barred else first
        x = np.linspace(start.x_m, goal.x_m, 20)
        return SimpleNamespace(success=True, status="ok", length_m=1.0, directions=np.full(20, way),
                               poses=np.stack([x, 0 * x, 0 * x], axis=1), curvatures_inv_m=0 * x)

    class Driver:
        def __init__(self, poses, directions, *a, **k):
            self.steer_tolerance, self.steer_settle_rad = 0.05, 0.01
            self.best, self.events, self.rearm_request, self.arm_gen = 0.0, [], False, None
            self.way, self.n = int(directions[0]), 0
            c.legs.append(self.way)
            self.shut = self.way == 1 and (open_after is None or len(c.legs) <= open_after)

        def start(self, now):
            pass

        def step(self, now, s):
            self.n += 1
            if self.shut and self.n > 3:
                self.best, at["x"] = creep, at["x"] + creep
                self.events.append(stall or _stall(1))
                return (0.0, 0.0), "stalled"
            return (0.5, 0.0), None

    async def teleop(speed, curvature, deadman):
        if speed and not c.shut_now():
            at["x"], at["driven"] = at["x"] + 0.04, at["driven"] + 0.04

    def move(d):
        at["x"], at["driven"] = at["x"] + d, at["driven"] + d

    c.move = move
    c.shut_now = lambda: bool(c.legs) and c.legs[-1] == 1 and (open_after is None or len(c.legs) <= open_after)
    c.p.teleop = teleop
    monkeypatch.setattr(hybrid_astar, "plan_hybrid_astar", plan)
    monkeypatch.setattr(survey_tour, "TourDriver", Driver)
    return c


def test_a_blocked_way_is_left_out_of_the_goals_next_plans(monkeypatch):
    c = _blocked_client(monkeypatch)
    said, status = [], c.status

    async def told(gid, phase, timeout=5.0, **f):
        said.append((phase, f.get("warning")))
        return await status(gid, phase, timeout, **f)

    c.status = told
    rec = _go(c, 0.8)
    assert c.legs == [1, -1] and rec["end"] == "arrived"
    assert said.count(("looking", "way_again")) == 1  # the page says that another way is looked for
    assert c.plans[0] == () and [b[3] for b in c.plans[1]] == [1]
    assert rec["legs"][0]["blocked_way"] == list(c.plans[1][0])


@pytest.mark.parametrize("all_of_it", [False, True])
def test_a_goals_ways_are_looked_for_with_bend_to_spare_but_with_the_switch(monkeypatch, all_of_it):
    from forklift_core.survey import goto as G

    asked = []
    monkeypatch.setattr(gd, "full_bend", lambda: all_of_it)
    monkeypatch.setattr(G, "bend_to_spare", lambda plan, same_room=None: asked.append((plan, same_room)) or plan)
    c = _blocked_client(monkeypatch)
    assert _go(c, 0.8)["end"] == "arrived"
    assert [None not in a for a in asked] == ([] if all_of_it else [True, True])


@pytest.mark.parametrize("narrow,near", [(None, ()), (0.06, gd.NARROW_BAR)])
def test_a_way_held_in_an_aisle_leaves_out_its_own_spot_alone(monkeypatch, narrow, near):
    from forklift_core.planning import hybrid_astar

    c = _blocked_client(monkeypatch)
    monkeypatch.setattr(gd, "way_search", lambda *a: hybrid_astar.plan_hybrid_astar)
    monkeypatch.setattr(gd, "planner_for", lambda planner, goal: planner)
    rec = _go(c, 0.8, **({} if narrow is None else {"narrow": narrow}))
    assert c.legs == [1, -1] and rec["end"] == "arrived"
    assert c.plans[1][0][4:] == near and rec["legs"][0]["blocked_way"] == list(c.plans[1][0][:4])


def test_with_no_way_left_the_blocks_are_forgotten_and_it_is_planned_once_more(monkeypatch):
    """Lead 2026-12-22: a person who walked on is no wall for the rest of the goal."""
    c = _blocked_client(monkeypatch, open_after=1, no_way_with_bars=True)
    rec = _go(c, 0.8)
    assert c.legs == [1, 1] and rec["end"] == "arrived"
    assert [len(b) for b in c.plans] == [0, 1, 0]


def test_a_way_blocked_again_and_again_ends_the_goal_with_its_own_reason(monkeypatch):
    """Each leg got 0.2 m on, so none counted as a leg without progress: the blocked legs have a limit of their own."""
    c, told = _blocked_client(monkeypatch, no_way_with_bars=True, creep=0.2), []

    async def status(gid, phase, **f):
        told.append((phase, f))
    c.status = status
    rec = _go(c, 9.0)
    assert c.legs == [1] * gd.BLOCKED_LEGS_MAX and (rec["end"], rec["reason"]) == ("failed", "way_blocked")
    assert told[-1][0] == "failed" and told[-1][1]["behind_m"] == 1.25 and not any("behind_m" in f for _, f in told[:-1])
    # forgotten for good each time, not left out of one search only (Codex impl r1 P2-4)
    assert [len(b) for b in c.plans] == [0] + [1, 0] * (gd.BLOCKED_LEGS_MAX - 1)
    assert all(leg["blocked_way"][3] == 1 for leg in rec["legs"])  # the last one's too


def test_three_blocked_legs_without_progress_say_the_way_is_blocked(monkeypatch):
    c = _blocked_client(monkeypatch, no_way_with_bars=True)
    rec = _go(c, 0.8)
    assert c.legs == [1] * gd.LEG_FAILS_MAX and (rec["end"], rec["reason"]) == ("failed", "way_blocked")


def test_the_bar_stands_where_the_next_look_puts_the_truck(monkeypatch):
    """Codex design r1 P2-3: the leg believed it stopped elsewhere, and a plan from the corrected pose was past the bar."""
    c = _blocked_client(monkeypatch)
    look, n = c.look, []

    async def moved(where, whole=True, everywhere=False):
        got = await look(where, whole)
        n.append(1)
        if len(n) == 2:
            c.lead_m = -0.12  # what this look finds out: 0.12 m further on
            c.belief.set((c.truth[-1] + 0.12, 0.0, 0.0), c.state())
        return got

    c.look = moved
    _go(c, 0.8)
    assert c.plans[1][0][0] == pytest.approx(0.12, abs=0.01)


def test_unseen_backing_and_a_blocked_way_keep_their_own_rules(monkeypatch):
    """Codex design r1 P2-2: a bar in the planner's settings had put out the rule for backing on unseen cells."""
    import survey_tour

    c = _blocked_client(monkeypatch)
    driver = survey_tour.TourDriver

    class Unseen(driver):
        def step(self, now, s):
            if self.way == -1 and len(c.legs) == 2:
                self.events.append(_stall(-1, "unknown"))
                return (0.0, 0.0), "stalled"
            return super().step(now, s)

    monkeypatch.setattr(survey_tour, "TourDriver", Unseen)
    rec = _go(c, 0.8)
    assert rec["end"] == "arrived" and [len(b) for b in c.plans] == [0, 1, 1]
    assert c.costs[1] < gd.REVERSE_AVOID_PENALTY == c.costs[2]


def _early_client(monkeypatch, no_way_with_bars=False, opens_s=None, permit=None, first=1, creep_mps=0.0):
    """``_blocked_client`` on the real tour driver, a leg's own 30 s run as 3 s and the early end as 0.5 s: the permit in
    the state holds the way ahead (until ``opens_s`` after the start)."""
    import survey_tour

    real = survey_tour.TourDriver
    c = _blocked_client(monkeypatch, no_way_with_bars=no_way_with_bars, first=first)
    t0, state, drive, at = time.monotonic(), c.state, c.p.teleop, {"t": None}
    c.stood, c.legs = [], []

    class Driver(real):
        def __init__(self, poses, directions, *a, **k):
            super().__init__(poses, directions, *a, **k)
            c.legs.append(int(directions[0]))
            c.stood.append(time.monotonic())

        def step(self, now, s):
            got = super().step(now, s)
            if got[1] is not None:
                c.stood[-1] = time.monotonic() - c.stood[-1]
            return got

    shut = lambda: opens_s is None or time.monotonic() - t0 < opens_s  # noqa: E731
    c.shut_now = lambda: bool(c.legs) and c.legs[-1] == first and shut()

    async def teleop(speed, curvature, deadman):
        now = time.monotonic()
        if speed and c.shut_now() and creep_mps and at["t"] is not None:
            c.move(creep_mps * (now - at["t"]))
        at["t"] = now
        await drive(speed, curvature, deadman)

    c.p.teleop = teleop
    c.state = lambda: {**state(), "permit": _stall(first, **(permit or {}))["permit"] if c.shut_now() else
                       {"limit_mps": 0.15, "direction": None, "blocked": None}}
    c.args.stall_s = 3.0
    monkeypatch.setattr(gd, "BLOCKED_STALL_S", 0.5)
    monkeypatch.setattr(survey_tour, "TourDriver", Driver)
    return c


def test_a_leg_held_by_something_in_its_way_is_planned_round_after_a_few_seconds(monkeypatch):
    """Lead 2026-12-22: 30 s of standing looks like a fault; who walks by is gone in 5 s."""
    c = _early_client(monkeypatch)
    rec = _go(c, 0.8)
    assert c.legs[:2] == [1, -1] and rec["legs"][0]["end"] == "stalled" and rec["legs"][0]["blocked_way"]
    assert 0.5 <= c.stood[0] <= 1.5  # the whole of BLOCKED_STALL_S, not a part of it


def test_with_no_way_round_a_leg_waits_as_long_as_before(monkeypatch):
    """Nothing is won by an early end there: a person in a corridor for 20 s must not use up the goal's tries."""
    c = _early_client(monkeypatch, no_way_with_bars=True)
    rec = _go(c, 0.8)
    assert c.legs == [1] * (1 + gd.LEG_FAILS_MAX) and (rec["end"], rec["reason"]) == ("failed", "way_blocked")
    assert c.stood[0] <= 1.5 and min(c.stood[1:]) >= 2.9


def test_a_leg_held_by_anything_else_waits_as_long_as_before(monkeypatch):
    c = _early_client(monkeypatch, permit={"limit_mps": 0.12})
    _go(c, 0.8)
    assert min(c.stood) >= 2.9


def test_a_way_that_opens_in_time_is_driven_on(monkeypatch):
    c = _early_client(monkeypatch, opens_s=0.3)
    rec = _go(c, 0.8)
    assert c.legs == [1] and rec["end"] == "arrived"


def test_a_backing_leg_held_by_something_in_its_way_is_planned_round_as_soon(monkeypatch):
    c = _early_client(monkeypatch, first=-1)
    rec = _go(c, 0.8)
    assert c.legs == [-1, 1] and rec["legs"][0]["blocked_way"][3] == -1 and rec["end"] == "arrived"
    assert 0.5 <= c.stood[0] <= 1.5  # the whole of BLOCKED_STALL_S, not a part of it


def test_a_leg_that_creeps_on_under_the_permit_is_not_standing(monkeypatch):
    """Codex impl r2 P2-1: 0.009 m/s under a 0.019 m/s permit was ended 4.6 cm on and backed off."""
    c = _early_client(monkeypatch, opens_s=1.5, creep_mps=0.04)
    rec = _go(c, 0.8)
    assert c.legs == [1] and rec["end"] == "arrived"


def test_the_held_stand_is_one_unbroken_stand_of_the_whole_time():
    held = gd.HeldStand(5.0)
    assert not any(held.over(t, True, 1.0) for t in (0.0, 2.5, 4.9)) and held.over(5.0, True, 1.0)
    held = gd.HeldStand(5.0)  # opened between: from the next hold on
    assert not any(held.over(t, t != 3.0, 1.0) for t in (0.0, 2.9, 3.0, 3.1, 8.0)) and held.over(8.2, True, 1.0)
    held = gd.HeldStand(5.0)  # moving, however slowly
    assert not any(held.over(0.1 * k, True, 0.0009 * k) for k in range(600))
    held = gd.HeldStand(5.0)  # an encoder's edge back and forth is no move
    assert [held.over(0.1 * k, True, 0.0015 * (k % 2)) for k in range(51)] == [False] * 50 + [True]


def test_a_leg_whose_own_time_ran_out_counts_as_a_try(monkeypatch):
    """Codex impl r2 P2-2: both limits met on one tick is no early end."""
    import survey_tour

    c = _early_client(monkeypatch, no_way_with_bars=True)
    real = survey_tour.TourDriver

    class Driver(real):
        def step(self, now, s):
            got = super().step(now, s)
            if got[1] == "stalled":
                self.drivable_idle = 3.1
            return got

    monkeypatch.setattr(survey_tour, "TourDriver", Driver)
    rec = _go(c, 0.8)
    assert c.legs == [1] * gd.LEG_FAILS_MAX and rec["reason"] == "way_blocked"


def _cornered_client(monkeypatch, opens, room=True):
    """``_early_client`` with no way round what holds the way ahead, on an open map; ``opens``: how far back from there it
    is held no more."""
    from types import SimpleNamespace

    from forklift_core.planning.geometry import Bounds, Footprint
    from forklift_core.planning.grid_collision import OccupancyGrid
    from forklift_core.survey import goto as G

    c = _early_client(monkeypatch, no_way_with_bars=True)
    c.G, c.footprint, c.bounds = SimpleNamespace(**{**vars(G), "grown": lambda f, o: f}), Footprint(1.29, 0.17, 0.36), Bounds(-9, 9, -9, 9)
    grid = OccupancyGrid(-9.0, -9.0, 0.05, np.full((360, 360), not room))
    c.map_for = lambda *a, **k: SimpleNamespace(grid=lambda: grid)
    c.short_move = gd.GotoClient.short_move.__get__(c)
    x = [0.0, 0.0]  # where it is, the farthest back it was

    async def teleop(speed, curvature, deadman):
        if speed and not c.shut_now():
            c.move(math.copysign(0.02, speed))
            x[0] += math.copysign(0.02, speed)
            x[1] = min(x)

    c.shut_now = lambda: bool(c.legs) and c.legs[-1] == 1 and x[1] > -opens
    c.p.teleop = teleop
    return c


def test_with_no_way_round_a_place_held_twice_a_short_move_is_made_and_it_is_planned_anew(monkeypatch):
    """HIL 2026-12-25: the same 6 m way back planned three times from where the permit held it, with room straight back
    and 0.4 m ahead, and the goal given up."""
    c = _cornered_client(monkeypatch, opens=0.15)
    rec = _go(c, 0.8)
    moves = [leg["short_move"] for leg in rec["legs"]]
    assert rec["end"] == "arrived", (rec["reason"], moves, rec["searches"])
    assert moves[:2] == [None, None] and moves[2] == [1, 0, 0.4]  # the way it was held in first, straight
    assert [m for m in moves if m][-1][0] == -1 and moves[-1] is None
    assert all(leg["blocked_way"] is None for leg in rec["legs"] if leg["short_move"])
    got = rec["searches"]
    assert got[1]["bars"] == 1 and got[1]["status"] == "no_path" and got[2]["bars"] == 0 and got[2]["status"] == "ok"


@pytest.mark.parametrize(("narrow", "behind"), [(None, None), (0.005, None), (0.005, 0.9)])
def test_the_way_back_to_where_it_was_held_is_no_way_got_on(monkeypatch, narrow, behind):
    """HIL 2027-01-01, a trailer's door: 0.4 m back, the same way 0.4 m on and held where it was, eleven times over -- those 0.4 m
    had the short moves begun again from the first. Between walls three of them do, and one farther back: the one that asked has another place to ask for. No room for that one: three more of the short."""
    from types import SimpleNamespace

    from forklift_core.planning import hybrid_astar
    from forklift_core.planning.grid_collision import OccupancyGrid

    c = _cornered_client(monkeypatch, opens=9.0)
    if behind is not None:
        grid = OccupancyGrid(-9.0, -9.0, 0.05, np.broadcast_to((-9.0 + 0.05 * (np.arange(360) + 0.5) < -behind)[:, None], (360, 360)).copy())
        c.map_for = lambda *a, **k: SimpleNamespace(grid=lambda: grid)
    c.leaves = lambda permit, pose, goal: False  # a wall
    x = [0.0]

    async def teleop(speed, curvature, deadman):
        if speed and not c.shut_now():
            c.move(math.copysign(0.02, speed))
            x[0] += math.copysign(0.02, speed)

    c.p.teleop = teleop
    c.shut_now = lambda: bool(c.legs) and c.legs[-1] == 1 and x[0] >= -0.021  # held at one place alone
    monkeypatch.setattr(gd, "way_search", lambda *a: hybrid_astar.plan_hybrid_astar)
    rec = _go(c, 0.8, **({} if narrow is None else {"narrow": narrow}))
    tried = [tuple(leg["short_move"]) for leg in rec["legs"] if leg["short_move"]]
    assert len(set(tried)) == len(tried), tried
    if behind is not None:
        assert len(tried) == 2 * gd.WALL_SHORTS and max(m[2] for m in tried) <= 0.4, tried
    elif narrow:  # then once as far back as the way can be driven anew over: 0.4 m is too little to come 6 cm aside in
        assert len(tried) == gd.WALL_SHORTS + 1 and tried[-1] == (-1, 0, 1.2) and max(m[2] for m in tried[:-1]) <= 0.4, tried
    else:
        assert len(tried) > gd.WALL_SHORTS and max(m[2] for m in tried) <= 0.4, tried
    assert rec["reason"] == "way_blocked"


def test_a_way_held_a_little_farther_each_time_is_held_at_one_place(monkeypatch):
    """HIL 2027-01-01, a trailer's door: held at 2.59, 2.53, 2.70, 2.64, 2.81 m, each time for want of the same 6 cm aside: twelve short
    moves and six minutes. The goal asked anew was driven in 92 s."""
    from forklift_core.planning import hybrid_astar

    c = _cornered_client(monkeypatch, opens=9.0)
    c.leaves = lambda permit, pose, goal: False  # a wall
    x, to = [0.0], lambda: 0.12 * sum(leg == -1 for leg in c.legs)

    async def teleop(speed, curvature, deadman):
        if speed and not c.shut_now():
            c.move(math.copysign(0.02, speed))
            x[0] += math.copysign(0.02, speed)

    c.p.teleop = teleop
    c.shut_now = lambda: bool(c.legs) and c.legs[-1] == 1 and x[0] >= to() - 0.021
    monkeypatch.setattr(gd, "way_search", lambda *a: hybrid_astar.plan_hybrid_astar)
    rec = _go(c, 3.0, narrow=0.005)
    tried = [tuple(leg["short_move"]) for leg in rec["legs"] if leg["short_move"]]
    assert rec["reason"] == "way_blocked" and len(tried) == gd.WALL_SHORTS + 1 and tried[-1][2] == 1.2, (rec["reason"], tried)


def test_what_held_the_way_is_told_by_where_it_is_from_the_truck():
    """The permit's pose and cell are of one frame, the wheels', not the map's."""
    pm = {"blocked": "occupied", "pose": [4.4568, 0.2771, -0.0285], "first_cell_xy_m": [4.237, 0.663]}  # HIL 2027-01-01
    assert gd.beside_at(pm) == pytest.approx((-0.231, 0.379), abs=0.002)
    assert gd.beside_at({**pm, "blocked": "unknown"}) is None and gd.beside_at(None) is None and gd.beside_at({"blocked": "occupied"}) is None


@pytest.mark.parametrize("narrow", [None, 0.005])
def test_the_short_moves_know_what_stands_beside_only_between_walls(monkeypatch, narrow):
    from forklift_core.planning import hybrid_astar

    c, got = _blocked_client(monkeypatch, no_way_with_bars=True, stall=_stall(1, pose=[0.0, 0.0, 0.0], first_cell_xy_m=[1.4, 0.38])), []
    c.leaves = lambda permit, pose, goal: False
    c.short_move = lambda *a, seen=None, **k: got.append(seen)
    monkeypatch.setattr(gd, "way_search", lambda *a: hybrid_astar.plan_hybrid_astar)
    monkeypatch.setattr(gd, "planner_for", lambda planner, goal: planner)
    monkeypatch.setattr(gd, "outline_for", lambda G, footprint, goal: None)
    _go(c, 0.8, **({} if narrow is None else {"narrow": narrow}))
    assert got and set(got) == ({None} if narrow is None else {(1.4, 0.38)})


def test_with_every_short_move_held_the_goal_ends_with_its_own_reason(monkeypatch):
    c = _cornered_client(monkeypatch, opens=9.0)
    c.shut_now = lambda: bool(c.legs)
    state = c.state
    c.state = lambda: {**state(), "permit": _stall(c.legs[-1])["permit"] if c.legs else {"limit_mps": 0.15, "direction": None, "blocked": None}}
    rec = _go(c, 0.8)
    tried = [tuple(leg["short_move"]) for leg in rec["legs"] if leg["short_move"]]
    assert len(tried) == len(set(tried)) == 12 and (rec["end"], rec["reason"]) == ("failed", "way_blocked")
    row = [leg["short_move"] is not None for leg in rec["legs"]]
    assert row[2:9] == [True, True, True, False, True, True, True]  # the way itself again after every third


def test_a_long_piece_in_the_way_is_looked_at_all_along():
    """Codex q135: nine points of a piece 0.5 m long lay by the wall's two ends, its middle 13 cm off any."""
    walls = np.array([(x, 0.47) for x in (*np.arange(0.8, 1.31, 0.025), *np.arange(1.55, 2.0, 0.025))])
    thing = gd.held_thing({"blocked": "occupied", "pose": [0.0, 0.0, 0.0], "cells_xy_m": [[1.3, 0.40]], "region_xy_m": [[1.55, 0.40, 0.5, 0.025]]})
    assert gd.by_hand(thing, (0.0, 0.0, 0.0), walls, OUTLINE, narrow=True)["known"] is False


@pytest.mark.parametrize("what", ["wall", "pallet", "platform"])
def test_no_move_is_told_into_what_else_the_map_has(what):
    """Codex q135: back by 0.40 m, the map's wall 0.30 m behind the truck and the lidar seeing nothing of it."""
    from forklift_core.planning.geometry import Bounds, Footprint
    from forklift_core.planning.grid_collision import OccupancyGrid

    cells, goal, drawn = np.zeros((120, 120), bool), {}, []
    if what == "wall":
        cells[50, 30:90] = True  # x = -0.5
    elif what == "pallet":
        goal = {"avoid": [[-0.5, 0.0, 0.0, 0.1, 1.0]]}
    else:
        drawn = [[-0.5, 0.0, 0.0, 0.1, 1.0, 0.03]]

    def map_for(g, pose):
        grid = cells.copy()
        if g.get("avoid"):
            grid[50, 50:70] = True
        return types.SimpleNamespace(grid=lambda: OccupancyGrid(-3.0, -3.0, 0.05, grid))

    c = types.SimpleNamespace(platforms=lambda: drawn, bounds=Bounds(-3, 3, -3, 3), map_for=map_for)
    thing = gd.held_thing({"blocked": "occupied", "pose": [0.0, 0.0, 0.0], "cells_xy_m": [[1.05, 0.40]], "region_xy_m": [[1.05, 0.40, 0.05, 0.05]]})
    told = lambda room: gd.by_hand(thing, (0.0, 0.0, 0.0), np.zeros((0, 2)), OUTLINE, 9.9, room=room)["move"]  # noqa: E731
    outline = Footprint(1.29, 0.17, 0.36)
    assert told(None) == "back" and told(gd.GotoClient.room_for(c, goal, (0.0, 0.0, 0.0), outline)) is None
    cells[:], drawn = False, []
    assert told(gd.GotoClient.room_for(c, {}, (0.0, 0.0, 0.0), outline)) == "back"


def test_what_held_a_short_move_is_what_is_told_from_then_on(monkeypatch):
    """Codex q134: a short move was held by somebody, and the box the leg before it was held by was told."""
    c, seen, told = _cornered_client(monkeypatch, opens=9.0), [], []
    c.shut_now = lambda: bool(c.legs)
    state, status = c.state, c.status
    ahead = lambda: 1.2 + 0.01 * len(c.legs)  # noqa: E731 -- another thing at each leg

    def permit():
        return _stall(c.legs[-1], pose=[0.0, 0.0, 0.0], cells_xy_m=[[ahead(), 0.4]], region_xy_m=[[ahead(), 0.4, 0.05, 0.05]])["permit"]

    async def said(gid, phase, timeout=5.0, **f):
        told.append((phase, f))
        if phase == "looking" and c.report["goto"]["goals"][-1]["legs"][-1]["short_move"]:
            seen.append((c.held["cells"][0][0], ahead()))
        return await status(gid, phase, timeout, **f)

    c.status = said
    c.state = lambda: {**state(), "permit": permit() if c.legs else {"limit_mps": 0.15, "direction": None, "blocked": None}}
    rec = _go(c, 0.8)
    assert (rec["end"], rec["reason"]) == ("failed", "way_blocked") and len(seen) > 3
    assert all(was == pytest.approx(now) for was, now in seen)
    assert told[-1][1]["held"]["ahead_m"] == pytest.approx(ahead(), abs=0.006) and told[-1][1]["held"]["known"] is False


@pytest.mark.parametrize("broken", ["words", "map"])
def test_words_for_a_person_end_no_goal(monkeypatch, broken):
    c, told = _blocked_client(monkeypatch, no_way_with_bars=True, creep=0.2, stall=_stall(1, pose=[0.0, 0.0, 0.0], cells_xy_m=[[1.3, 0.4]])), []
    monkeypatch.setattr(gd, "outline_for", lambda G, footprint, goal: OUTLINE)

    async def status(gid, phase, **f):
        told.append((phase, f))
    c.status = status
    if broken == "words":
        monkeypatch.setattr(gd, "by_hand", lambda *a: 1 / 0)
    else:
        monkeypatch.setattr("forklift_core.planning.grid_collision.make_checker", lambda *a: 1 / 0)
    rec = _go(c, 9.0)
    assert (rec["end"], rec["reason"]) == ("failed", "way_blocked")
    assert "held" not in told[-1][1] if broken == "words" else told[-1][1]["held"]["ahead_m"] == 1.3 and told[-1][1]["held"]["move"] is None
    assert c.report["goto"]["warnings"][-1]["warning"] == "held_unsaid"


def test_a_place_no_plan_can_begin_at_is_left_by_a_short_move(monkeypatch):
    """Codex on #1201: ``invalid_start`` ended the goal, with room to move."""
    from forklift_core.planning import hybrid_astar

    c = _cornered_client(monkeypatch, opens=0.0)
    plan, tight = hybrid_astar.plan_hybrid_astar, [False, True, False]
    monkeypatch.setattr(gd, "rest_of", lambda *a: None)  # the look found it off its way

    def near_a_wall(*a, **k):
        got = plan(*a, **k)
        if tight and tight.pop(0):
            got.success, got.status = False, "invalid_start"
        return got

    monkeypatch.setattr(hybrid_astar, "plan_hybrid_astar", near_a_wall)
    c.args.look_m = 0.3
    rec = _go(c, 0.8)
    assert rec["end"] == "arrived" and [leg["short_move"] for leg in rec["legs"]][:2] == [None, [1, 0, 0.4]], rec


def test_a_short_moves_own_end_is_not_the_goals(monkeypatch):
    """It ended ``arrived`` 0.13 m from the goal, and the goal read ``short`` with a way on left (Codex on #1201)."""
    from forklift_core.planning import hybrid_astar

    c = _cornered_client(monkeypatch, opens=0.0)
    plan, tight = hybrid_astar.plan_hybrid_astar, [True, False]
    monkeypatch.setattr(gd, "rest_of", lambda *a: None)  # the look found it off its way
    c.args.look_m = 9.0

    def at_first(*a, **k):
        got = plan(*a, **k)
        if len(c.legs) == 1 and tight.pop(0):
            got.success, got.status = False, "invalid_start"
        return got

    monkeypatch.setattr(hybrid_astar, "plan_hybrid_astar", at_first)
    c.args.look_m = 0.2
    rec = _go(c, 0.7)
    assert rec["legs"][1]["short_move"] and rec["legs"][1]["end"] != "arrived" and rec["warning"] is None and rec["end"] == "arrived"


def test_a_search_with_the_bars_out_of_time_is_made_once_more_with_twice_the_time(monkeypatch):
    from forklift_core.planning import hybrid_astar

    c, plan, said = _early_client(monkeypatch), hybrid_astar.plan_hybrid_astar, []

    def slow(*a, barred=(), **k):
        said.append(len(barred))
        got = plan(*a, barred=barred, **k)
        if barred and said.count(1) == 1:
            got.success, got.status = False, "timeout"
        return got

    monkeypatch.setattr(hybrid_astar, "plan_hybrid_astar", slow)
    rec = _go(c, 0.8)
    assert said[:3] == [0, 1, 1] and c.legs[:2] == [1, -1]
    assert [(q["status"], q["limit_s"]) for q in rec["searches"][1:3]] == [("timeout", c.args.plan_s), ("ok", 2 * c.args.plan_s)]


def test_every_search_with_the_bars_comes_before_one_without(monkeypatch):
    """Backing on unseen cells refused first, then the way ahead: dear reverse and usual reverse, each with the bar, then
    each without it."""
    import survey_tour

    c = _blocked_client(monkeypatch, no_way_with_bars=True, dear_fails=True)
    driver = survey_tour.TourDriver

    class Unseen(driver):
        def step(self, now, s):
            if len(c.legs) == 1:
                c.legs[0] = self.way = -1  # as if planned backing
                self.events.append(_stall(-1, "unknown"))
                return (0.0, 0.0), "stalled"
            return super().step(now, s)

    monkeypatch.setattr(survey_tour, "TourDriver", Unseen)
    _go(c, 0.8)
    dear, usual = gd.REVERSE_AVOID_PENALTY, c.planner.reverse_penalty
    assert list(zip(c.costs, map(len, c.plans)))[:7] == [
        (usual, 0), (dear, 0), (usual, 0), (dear, 1), (usual, 1), (dear, 0), (usual, 0)]
    assert len(c.legs) >= 3  # the last one drives


def test_a_stand_the_client_itself_kept_says_nothing_of_the_way(monkeypatch):
    """Codex impl r1 P2-1: zeros sent through a gap of states, the first state after it blocked ahead and the leg over:
    the permit answered for a truck told to stand, not for the leg's way."""
    import survey_tour

    c = _blocked_client(monkeypatch)
    state, gap = c.state, {}

    class Driver(survey_tour.TourDriver):
        def step(self, now, s):
            self.n += 1
            if self.n == 4 and not gap:
                gap["from"] = time.monotonic()
            if gap and time.monotonic() - gap["from"] >= 0.5 and len(c.legs) == 1:  # the first state after it
                self.events.append(_stall(1))
                return (0.0, 0.0), "stalled"
            return (0.5, 0.0), None

    def held_state():
        if gap and time.monotonic() - gap["from"] < 0.5:
            gap.setdefault("s", state())
            return gap["s"]
        return state()

    monkeypatch.setattr(gd, "STATE_LOST_S", 5.0)
    monkeypatch.setattr(survey_tour, "TourDriver", Driver)
    c.state, c.shut_now = held_state, lambda: False
    rec = _go(c, 0.8)
    assert rec["legs"][0]["end"] == "stalled" and rec["legs"][0]["blocked_way"] is None and c.plans[1] == ()


def test_the_first_looks_fit_is_not_counted_as_its_match(monkeypatch):
    """The map's fit (and a compiler's seconds, after a new source) come once; read as the match's own time they said
    the search was slow (review of test/jetson-runtime-env)."""
    import asyncio
    import time

    from forklift_core.survey import goto

    at = _state(0.0, 0.0, 0.0)
    c = _client(at)
    c.G, c.matcher, c.rivals, c.localized, c.refused_row = goto, None, [], True, 0
    c.report, c.mount = {"goto": {"looks": []}}, lambda: (0.0, 0.0, 0.0)
    c.keep_place, c.drove_here = lambda m, res, others, *a: (None, others), lambda path: False
    c.look_low = lambda *a: gd.GotoClient.look_low(c, *a)
    c.keep_best = lambda *a: None
    c.belief.set((0.0, 0.0, 0.0), at)
    clock = [100.0]
    monkeypatch.setattr(gd, "time", type("T", (), {"monotonic": staticmethod(lambda: clock[0]), "time": time.time}))

    def fit():
        clock[0] += 5.0
        c.matcher = type("M", (), {"look": lambda self, *a, **k: clock.__setitem__(0, clock[0] + 0.3)})()
        return c.matcher

    async def stand():
        return [([1.0], 0.0, 0.1, (0.0, 0.0, 0.0))], at

    async def off_loop(fn):
        return fn()

    c.ensure_matcher, c.stand_scans, c.off_loop = fit, stand, off_loop
    assert asyncio.run(gd.GotoClient.look(c, "start", whole=False)) == "refused"
    rec = c.report["goto"]["looks"][0]
    assert (rec["fit_s"], rec["match_s"]) == (5.0, 0.3)


def test_a_goto_on_the_plain_search_says_so(monkeypatch, capsys):
    """The Jetson of 2026-12-22 looked for half a minute and the report said nothing of why. It warns; it drives."""
    from types import SimpleNamespace

    import numpy as np

    from forklift_core.planning.geometry import Footprint
    from forklift_core.survey.standing_match import StandingMatcher

    monkeypatch.setattr(StandingMatcher, "search", property(lambda self: "brute"))
    c = SimpleNamespace(matcher=None, footprint=Footprint(1.29, 0.17, 0.36), mount=lambda: None,
                        dmap=SimpleNamespace(wall_points=lambda: np.zeros((0, 2))), report={"goto": {"warnings": []}})
    assert gd.GotoClient.ensure_matcher(c) is c.matcher
    assert c.report["goto"]["warnings"] == [{"warning": "slow_search"}] and "numba" in capsys.readouterr().err


def _moved_by_another(rolled, **live):
    """``GotoClient.run`` for 1.5 s with the lease another program's: ``rolled`` m gone by 0.5 s, standing from then on."""
    import asyncio
    import types
    from types import SimpleNamespace

    looks, hand, t0 = [], [], time.monotonic()

    async def nothing(*a, **k):
        return None

    async def look(where, whole=True, everywhere=False):
        looks.append((where, c.standing(), everywhere))
        c.belief.set((rolled, 0.0, 0.0), c.state())
        c.matcher.driven_at_accept = c.belief.path_m
        return "accepted"

    def state():
        go = min(1.0, (time.monotonic() - t0) / 0.5) * rolled
        c.p.closed_code = 1000 if time.monotonic() - t0 > 1.5 else None
        return {**_state(go, 0.0, 0.0, driven=go), "mode": "TELEOP", "lease": {"holder": "pallet_go"}, "goto": {"goal": None}}

    c = _client(None)
    c.p = SimpleNamespace(closed_code=None, open=nothing, open_media=nothing, until=nothing)
    c.state, c.standing = state, lambda s=None: time.monotonic() - t0 > 0.6
    c.belief.set((0.0, 0.0, 0.0), _state(0.0, 0.0, 0.0))
    c.report, c.place_id, c.snapped, c.localized, c.doubt, c.rivals = {}, None, {}, True, None, []
    c.matcher = SimpleNamespace(driven_at_accept=0.0)
    c.live, c.args = SimpleNamespace(off=None, misses=live.get("misses", 0)), SimpleNamespace(live_fix=True, look_m=9.0)
    c.look, c.report_localize, c.live_stood, c.track = look, nothing, lambda st: None, lambda s: c.belief.track(s)
    c.live_step = lambda s, every_s: hand.append((every_s, s["lease"]["holder"]))
    c.by_hand = types.MethodType(gd.GotoClient.by_hand, c)
    asyncio.run(gd.GotoClient.run(c))
    return looks, hand


@pytest.mark.parametrize(("rolled", "misses", "looks"), [(1.4, 0, 1), (0.4, 0, 0), (0.4, 3, 1)])
def test_a_truck_another_program_moves_is_followed_and_looked_for_where_it_stands(monkeypatch, rolled, misses, looks):
    """The pallet round holds the lease and rolls 4-14 m (lead 2026-12-23): matched on the way, and one look at the
    stand once it is over a metre from the last, or the matches were refused three times."""
    monkeypatch.setattr(gd, "DOUBT_S", 0.1)  # found: not asked again at the same stand (Codex loc r1 P2-4)
    seen, hand = _moved_by_another(rolled, misses=misses)
    assert len(seen) >= looks and (looks or not seen) and all(q == ("moved", True, True) for q in seen)
    assert misses or len(seen) == looks
    assert {e for e, _h in hand} == {gd.HAND_MOVING_S, gd.HAND_STANDING_S} and {h for _e, h in hand} == {"pallet_go"}


@pytest.mark.parametrize("known", [True, False])
def test_moved_again_and_again_while_it_is_looked_for_the_next_stand_is_looked_from_at_once(known):
    """Lead 2027-01-01: small moves, each before the search was done, must not keep the truck from ever being found."""
    import asyncio
    from types import SimpleNamespace

    looks, t0 = [], time.monotonic()
    MOVES, STANDS, UNTIL = 0.1, 0.25, 1.4  # s: 4 cm and a stand, over and over; from then on it stands

    def gone():
        t = min(time.monotonic() - t0, UNTIL)
        n, rest = divmod(t, MOVES + STANDS)
        return 1.2 + 0.04 * (n + min(1.0, rest / MOVES)), rest >= MOVES or t >= UNTIL

    async def nothing(*a, **k):
        return None

    async def look(where, whole=True, everywhere=False):
        began, at = time.monotonic() - t0, gone()[0]
        while time.monotonic() - t0 - began < 0.5:  # so long it searches
            await asyncio.sleep(0.02)
            if gone()[0] - at > 0.02:
                looks.append((began, "left"))
                return "left"
        looks.append((began, "accepted"))
        c.localized = True
        c.belief.set((at, 0.0, 0.0), c.state())
        c.matcher.driven_at_accept = c.belief.path_m
        return "accepted"

    def state():
        c.p.closed_code = 1000 if time.monotonic() - t0 > 2.6 else None
        return {**_state(gone()[0], 0.0, 0.0, driven=gone()[0]), "mode": "TELEOP", "lease": {"holder": "pallet_go"}, "goto": {"goal": None}}

    c = _client(None)
    c.p = SimpleNamespace(closed_code=None, open=nothing, open_media=nothing, until=nothing)
    c.state, c.standing = state, lambda s=None: gone()[1]
    c.belief.set((0.0, 0.0, 0.0), _state(0.0, 0.0, 0.0))
    c.report, c.place_id, c.snapped, c.localized, c.doubt, c.rivals = {}, None, {}, known, None, []
    c.matcher, c.kept_path = SimpleNamespace(driven_at_accept=0.0), 0.0
    c.live, c.args = SimpleNamespace(off=None, misses=0), SimpleNamespace(live_fix=True, look_m=9.0)
    c.look, c.report_localize, c.live_stood, c.track = look, nothing, lambda st: None, lambda s: c.belief.track(s)
    c.live_step, c.by_hand, c.start_live = (lambda *a, **k: None), (lambda s: None), (lambda: None)
    asyncio.run(gd.GotoClient.run(c))
    left = [t for t, st in looks if st == "left"]
    assert len(left) >= 3 and looks[len(left)][1] == "accepted", looks
    assert looks[len(left)][0] < UNTIL + 0.2, looks  # not after DOUBT_S


@pytest.mark.parametrize("wheel_s,least,most", [(0.0, 314.0, 316.0), (10.0, 314.0, 316.0), (400.0, 59.0, 61.0)],
                         ids=["the link lost", "a wheel back after 10 s", "a wheel gone for good"])
def test_the_wait_for_a_stand_is_short_where_a_wheel_is_what_is_missing(monkeypatch, wheel_s, least, most):
    """Disarmed, no speed: the link may come back for 300 s; a board that is heard and does not read a wheel has 45."""
    now = [100.0]
    monkeypatch.setattr(gd.time, "monotonic", lambda: now[0])
    by, n = gd.StandBy(15.0), 0
    while by.left({"mode": "TELEOP", "armed": False, "parts": {"mt": {"wheels": [
            {"state": "ok"}, {"state": "missing" if n * 0.05 < wheel_s else "ok"}]}}}):
        now[0], n = now[0] + 0.05, n + 1
    assert least < now[0] - 100.0 < most


def test_a_goal_that_waited_for_a_stand_in_vain_does_not_wait_again_before_it_says_so(monkeypatch):
    """315 s twice before the page heard of it (UBAI 1173400, 2026-12-24)."""
    c, at = _drive_client(monkeypatch, [0.5])
    waits = []

    async def hold(limit_s):
        waits.append(limit_s)
        return False

    c.hold_standing = hold
    rec = _go(c, 1.0)
    assert (rec["end"], rec["reason"]) == ("failed", "not_standing") and len(waits) == 1


def test_a_truck_no_wheel_of_which_has_turned_yet_stands(monkeypatch):
    """The program just started: no speed is told until a wheel has turned once, and nothing looked for the truck on the
    map before somebody drove it (2026-12-25)."""
    import types
    from types import SimpleNamespace

    t = [100.0]
    monkeypatch.setattr(gd.time, "monotonic", lambda: t[0])
    c = _client(None)
    c.p = SimpleNamespace(standing=lambda s: s.get("rear_axle_speed_mps") is not None and abs(s["rear_axle_speed_mps"]) < 0.01)
    c.standing = types.MethodType(gd.GotoClient.standing, c)

    def state(x=0.0, armed=False, waiver="speed_unmeasured", speed=None):
        return {**_state(x, 0.0, 0.0), "armed": armed, "stand_waiver": waiver, "rear_axle_speed_mps": speed}

    def after(s, *more, **k):
        t[0] += s
        return c.standing(state(*more, **k))

    assert not c.standing(state()) and not after(0.1) and after(0.3)
    assert not after(0.1, 0.02) and not after(0.1, 0.04) and after(0.4, 0.04)  # pushed by hand: once it has come to rest
    assert not after(0.4, 0.04, armed=True)  # the drive on: only a speed that is told says so
    assert not after(0.1, 0.04) and after(0.4, 0.04)
    assert not after(0.4, 0.04, waiver=None)  # no speed for another reason (a stale link, an encoder's fault)
    assert after(0.0, 0.04, waiver=None, speed=0.0) and not after(0.4, 0.04, waiver=None, speed=0.2)
    lost = {**state(), "odom_wheel": None}
    t[0] += 1.0
    assert not c.standing(lost)


def test_only_between_walls_the_way_is_looked_for_as_wide_as_the_permission_takes_the_truck():
    """HIL 2026-12-27: the straight way along a trailer's wall was refused by the map's cell at its door, 3 mm."""
    from forklift_core.planning.geometry import Footprint
    from forklift_core.survey import goto as G

    truck, loaded = Footprint(1.29, 0.17, 0.36), [1.42, 0.17, 0.36]
    assert gd.outline_for(G, truck, {"outline": loaded}) == G.grown(truck, loaded) == gd.outline_for(G, truck, {"outline": loaded, "narrow": G.NARROW_TURN_M})
    beside = gd.outline_for(G, truck, {"outline": loaded, "narrow": 0.005})
    assert beside.half_width_m == pytest.approx(0.345) and beside.front_m == 1.42 and beside.rear_m == 0.17


def _standing_client(monkeypatch, stood_s, now=100.0):
    """The client before a truck that stands since ``stood_s``, ten states and scans a second: ``c.move()`` rolls it on a little."""
    import types
    from types import SimpleNamespace

    clock = SimpleNamespace(t=now - stood_s, n=0, x=0.0, v=0.0)
    monkeypatch.setattr(gd, "time", SimpleNamespace(monotonic=lambda: clock.t, time=lambda: clock.t))
    c = SimpleNamespace(placed=(None, None), blind=False)
    c.p = SimpleNamespace(state=None, scans=[], closed_code=None, lease_id=None, standing=lambda s: s["v"] == 0.0)

    def step(dt=0.1):
        clock.t, clock.n, clock.x = clock.t + dt, clock.n + 1, clock.x + clock.v * dt
        c.p.state = {**_state(clock.x, 0.0, 0.0, driven=clock.x), "state_seq": clock.n, "v": clock.v, "rear_axle_speed_mps": clock.v}
        c.p.state["odom_wheel"]["stamp_s"] = clock.t
        c.p.scans.append((clock.t, {"scan_id": clock.n, "stamp_s": clock.t - 0.02}, clock.v))

    async def sleep(_s):
        step()

    monkeypatch.setattr(gd, "asyncio", SimpleNamespace(sleep=sleep))
    c.read_scan = lambda head, body: (head["stamp_s"], body)
    for name in ("state", "still", "standing", "stand_scans", "hold_zero"):
        setattr(c, name, types.MethodType(getattr(gd.GotoClient, name), c))
    c.clock, c.step = clock, step
    step()
    c.state()
    while clock.t < now - 1e-6:
        step()
        c.state()
    return c


@pytest.mark.parametrize("stood_s, off, takes_s", [(3.0, False, 0.0), (0.0, False, 0.6), (3.0, True, 0.7)])
def test_a_truck_that_stands_already_does_not_begin_to_stand_anew_for_a_look(monkeypatch, stood_s, off, takes_s):
    """The truck, 2026-12-29: 0.7 s before every goal, standing since long."""
    import asyncio

    c = _standing_client(monkeypatch, stood_s)
    monkeypatch.setattr(gd, "long_stands", lambda: off)
    began = c.clock.t
    scans, at = asyncio.run(c.stand_scans())
    assert c.clock.t - began == pytest.approx(takes_s, abs=0.11) and at is c.p.state
    stamps = [s[0] for s in scans]
    assert len(stamps) == 3 and stamps == sorted(stamps) and stamps[-1] > c.clock.t - 0.2  # the newest, in their order
    again, _ = asyncio.run(c.stand_scans())  # one more from the same stand: with others
    assert min(s[0] for s in again) > max(stamps)


@pytest.mark.parametrize("why", ["rolled", "not_seen", "crept", "link_stood", "lidar_away"])
def test_scans_from_before_the_stand_are_none_of_it(monkeypatch, why):
    import asyncio

    c = _standing_client(monkeypatch, 3.0)
    if why == "rolled":
        c.clock.v = 0.2
        for _ in range(5):
            c.step()
            c.state()
        c.clock.v = 0.0
        c.step()
    elif why == "crept":  # 12 mm between two states looked at (Codex 2026-12-30)
        c.clock.v = 0.12
        c.step()
        c.clock.v = 0.0
        c.step()
    elif why == "link_stood":  # asked for, and the same state each time
        for _ in range(8):
            c.clock.t += 0.1
            c.state()
    elif why == "lidar_away":  # it stood, and the scans are old
        for _ in range(20):
            c.step()
            c.p.scans.pop()
            c.state()
    else:
        for _ in range(8):  # nobody looked at the states for that long: what it did meanwhile is not known
            c.step()
    began = c.clock.t
    scans, _ = asyncio.run(c.stand_scans())
    assert min(s[0] for s in scans) >= began - 0.03 and all(s[1] == 0.0 for s in scans)


@pytest.mark.parametrize("goal, off, mps", [({}, False, 0.30), ({"outline": [1.5, 0.17, 0.36]}, False, 0.25), ({}, True, 0.20)])
def test_a_way_over_the_map_is_as_fast_as_what_is_carried_lets_it(monkeypatch, tmp_path, goal, off, mps):
    import survey_tour

    monkeypatch.setattr(gd.Path, "home", lambda: tmp_path)
    assert gd.cruise_mps({**goal, "narrow": 0.06}) == 0.20  # between walls near it: as before
    if off:
        (tmp_path / "hwday_looks").mkdir()
        (tmp_path / "hwday_looks" / "slow_map").touch()
    c, _ = _drive_client(monkeypatch, [0.0])
    c.args.cruise_mps, made, was = None, [], survey_tour.TourDriver
    c.footprint, c.planner.clearance_m = c.G.Footprint(1.29, 0.17, 0.36), 0.10
    monkeypatch.setattr(survey_tour, "TourDriver", lambda *a, **k: made.append(k["cruise_mps"]) or was(*a, **k))
    rec = _go(c, 0.5, **goal)
    assert rec["end"] == "arrived" and made and set(made) == {mps} and rec["cruise_mps"] == mps
