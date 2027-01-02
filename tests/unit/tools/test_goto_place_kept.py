"""Where the wheels carried the truck speaks when the scans alone leave it standing (lead 2026-12-23): the looks that ended
three of the pallet round's mock runs with nobody at the page (tests/fixtures/goto_place/README.md)."""

from __future__ import annotations

import asyncio
import math
import sys
import time
import types
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "tools"), str(REPO / "tests" / "unit" / "tools")]

import goto_drive as gd  # noqa: E402
from test_goto_drive import _client  # noqa: E402

sys.path.insert(0, str(REPO / "tests" / "unit" / "survey"))
from room_sim import Room  # noqa: E402

from forklift_core.planning.geometry import Footprint  # noqa: E402
from forklift_core.survey import goto as G  # noqa: E402
from forklift_core.survey.standing_match import StandingMatchConfig, StandingMatcher  # noqa: E402

ROUNDS = np.load(REPO / "tests" / "fixtures" / "goto_place" / "mock_rounds_2026_12_23.npz")
MOUNT = (0.21, 0.0, 0.0)


def _state(wheel, armed=True, **on):
    x, y, yaw, restarts, driven = (float(v) for v in wheel)
    return {"armed": armed, "odom_wheel": {"x_m": x, "y_m": y, "yaw_rad": yaw, "stamp_s": 1.0, "restarts": int(restarts),
                                           "driven_m": driven + on.get("more", 0.0)}}


def _seats():
    """A room no two places of which look alike, looked at from two stands 0.9 m apart."""
    rm = Room(-3.0, 8.0, -3.0, 4.0, boxes=[(5.0, 5.4, 1.5, 4.0), (1.5, 2.5, -3.0, -1.7), (-3.0, -2.2, 1.0, 2.2), (6.8, 8.0, -3.0, -2.0)])
    at = [(1.6, 0.6, 0.3), (2.46, 0.866, 0.3)]
    looks = [np.nan_to_num(np.stack([_beams(rm, p) for _ in range(3)]) * 1e3) for p in at]
    return {"grid": np.where(rm.occ.T, 100, 0).astype(np.int8), "origin": (rm.x0, rm.y0, 0.0), "res": rm.res, "pose": np.array(at),
            "scans": np.array(looks), "wheel": np.array([(*p, 0, d) for p, d in zip(at, (0.0, 0.9))])}


def _three_walls():
    """Codex q106 P1: a bare room of 6 x 6 m; at the second look, 0.9 m on, a screen stands before each of three walls."""
    bare, screens = Room(-3.0, 3.0, -3.0, 3.0), Room(-2.0, 2.78, -2.0, 3.0)
    at = [(-0.9, 0.0, 0.0), (0.0, 0.0, 0.0)]
    looks = [np.nan_to_num(np.stack([_beams(rm, p) for _ in range(3)]) * 1e3) for rm, p in zip((bare, screens), at)]
    return {"grid": np.where(bare.occ.T, 100, 0).astype(np.int8), "origin": (bare.x0, bare.y0, 0.0), "res": bare.res, "pose": np.array(at),
            "scans": np.array(looks), "wheel": np.array([(*p, 0, d) for p, d in zip(at, (0.0, 0.9))])}


def _hall():
    """A hall of 17 x 21 m, walls past 8 m on two sides, with things on the near side of it, looked at from two stands 0.9 m apart."""
    rm = Room(-6.5, 11.0, -10.0, 11.0, boxes=[(3.6, 4.4, -4.0, -2.0), (-3.6, -2.6, 2.4, 3.4), (4.2, 5.0, 1.6, 2.6)])
    at = [(0.0, 0.0, 0.3), (0.86, 0.266, 0.3)]
    looks = [np.nan_to_num(np.stack([_beams(rm, p) for _ in range(3)]) * 1e3) for p in at]
    return {"grid": np.where(rm.occ.T, 100, 0).astype(np.int8), "origin": (rm.x0, rm.y0, 0.0), "res": rm.res, "pose": np.array(at),
            "scans": np.array(looks), "wheel": np.array([(*p, 0, d) for p, d in zip(at, (0.0, 0.9))])}


def _turned(long: float, side: float = 0.0):
    """A bare hall that looks nearly alike turned about; a stack ``long`` along one wall when the map was made stands at the other now,
    just where turning the hall about puts it, and so one ``side`` along the end wall: the look fits whole at the turned place, and in part where the truck is."""
    was, now = (Room(-5.0, 5.0, -3.5, 3.5, boxes=b) for b in (
        [(4.6 - long, 4.6, 2.5, 3.5), (4.0, 5.0, -3.0, side - 3.0)], [(-4.6, long - 4.6, -3.5, -2.5), (-5.0, -4.0, 3.0 - side, 3.0)]))
    at = [(-1.6, 0.4, 0.3), (-0.55, 0.725, 0.3)]
    looks = [np.nan_to_num(np.stack([_beams(rm, p) for _ in range(3)]) * 1e3) for rm, p in zip((was, now), at)]
    return {"grid": np.where(was.occ.T, 100, 0).astype(np.int8), "origin": (was.x0, was.y0, 0.0), "res": was.res, "pose": np.array(at),
            "scans": np.array(looks), "wheel": np.array([(*p, 0, d) for p, d in zip(at, (0.0, 1.1))]), "zone": (-5.0, 5.0, -3.5, 3.5)}


MADE = {"turned": lambda: _turned(3.0), "turned_more": lambda: _turned(5.0, 4.0), "turned_most": lambda: _turned(6.0, 5.0),
        "changed_room": _seats, "three_walls": _three_walls, "hall": _hall}


def _beams(rm, pose):
    """A look of ``rm`` as the fixture's: 720 beams from -pi."""
    r, a0, da = rm.scan(pose, mount=MOUNT)[1:]
    a = np.remainder(-math.pi + math.radians(0.5) * np.arange(720) - a0, 2 * math.pi)
    return np.asarray(r, float)[np.minimum(np.rint(a / da).astype(int), len(r) - 1)]


def _round(case: str, settled: int | None = 0):
    """The client as it was after look ``settled`` of ``case`` (None: before any), and ``look(k)``: its k-th look, the way
    there driven armed (``hand``: that many metres of it pushed with the drive off)."""
    data = MADE[case]() if case in MADE else {k: ROUNDS[f"{case}_{k}"] for k in ("grid", "origin", "wheel", "pose", "scans")}
    c = _client(None)
    dmap = G.DriveMap(data["grid"], tuple(float(v) for v in data["origin"]), data.get("res", 0.05), data.get("zone", (-5.9, 11.5, -2.9, 4.9)), "s")
    m = StandingMatcher(Footprint(1.29, 0.17, 0.36), MOUNT, StandingMatchConfig(
        range_max_m=gd.LOOK_RANGE_M, agree_m=gd.LOOK_AGREE_M, max_iterations=80))
    m.preset(dmap.wall_points())
    c.G, c.dmap, c.matcher, c.ensure_matcher = G, dmap, m, lambda: m
    c.rivals, c.localized, c.refused_row, c.doubt, c.at_belief, c.kept_path, c.drove_path = [], False, 0, None, None, 0.0, None
    c.live_path, c.seen_at, c.narrow_to, c.go_out = 0.0, [], None, None
    c.sure, c.told, c.best, c.map_elsewhere, c.weak = False, None, None, [], []
    c.place_id, c.placed, c.disputed, c.drawn, c.snapped = None, (None, None), False, [], {}
    c.report, c._last_stamps = {"goto": {"looks": [], "warnings": []}}, None
    c.p, c.args = types.SimpleNamespace(closed_code=None), types.SimpleNamespace(here=None)
    c.free_behind = lambda *_: None
    c.in_zone = lambda pose: True
    # the survey's start at the rear axle, carried by the wheels and as surveyed
    c.seeds_now = lambda s: [("start", gd.wheel_of(s)[:3]), ("start_as_surveyed", (0.0, 0.0, 0.0))]
    for name in ("ruled_out", "take_place", "look_shown", "look_told", "as_told", "keep_best", "shown_pose", "last_look", "report_localize", "track",
                 "look_map", "look_low", "corrected_m", "drop_best", "keep_place", "drove_here", "found_here", "saw", "goes_on", "_accepted_path"):
        setattr(c, name, types.MethodType(getattr(gd.GotoClient, name), c))

    async def off_loop(fn):
        return fn()

    async def send(kind, **f):
        c.said = f

    c.off_loop, c.send = off_loop, send
    if settled is not None:
        s = _state(data["wheel"][settled])
        c.track(s)
        c.belief.set(tuple(data["pose"][settled]), s)
        c.belief.armed_m = 0.0
        c.stood_at, c.localized = (c.belief.corr, c.belief.restarts), True
        m.driven_at_accept = c.belief.path_m

    def look(k, hand=0.0, everywhere=True, whole=True, spoil=None):
        s = _state(data["wheel"][k])
        if hand:
            c.track(_state(data["wheel"][k], armed=False, more=hand - data["wheel"][k][4] + data["wheel"][settled][4]))
        c.track(s)
        scans = [(np.where(r > 0, r / 1e3, np.inf), -math.pi, math.radians(0.5), (0.0, 0.0, 0.0)) for r in data["scans"][k]]
        if spoil is not None:
            scans = [(spoil(r), *x) for r, *x in scans]

        async def stand():
            return scans, s

        c.stand_scans, c.state = stand, lambda: s
        st = asyncio.run(gd.GotoClient.look(c, "moved", whole, everywhere))
        asyncio.run(c.report_localize())
        return st

    return c, look, data


def test_a_place_the_wheels_cannot_have_come_to_is_not_asked_about():
    c, look, d = _round("another_place")
    for k, kept in ((1, "others_too_far"), (2, None)):  # the second was asked about for the first one's sake alone
        assert look(k) == "accepted" and c.rivals == [] and "candidates" not in c.said
        assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][k]), abs=0.02)
        assert c.said["look"]["kept"] == kept and c.last_fix["ambiguous"] is False
        assert look(k) == "accepted" and c.rivals == []  # nor when a goal has the same stand looked at again (Codex P1)
    told = c.report["goto"]["warnings"][0]
    assert told["why"] == "others_too_far" and math.dist(told["others"][0][:2], d["pose"][1][:2]) > 3.0


@pytest.mark.parametrize("why", ["pushed", "two_places_before", "shown"])
def test_it_is_asked_about_as_ever_unless_the_console_drove_there_from_one_place(why):
    c, look, d = _round("another_place")
    hand = 0.0
    if why == "pushed":
        hand = 0.3
    elif why == "two_places_before":
        b = gd.Belief()
        b.set((4.449, 1.657, 2.474), _state(d["wheel"][0]))
        c.rivals = [b]
    else:
        c.take_place({"place_id": "p1", "pose": [float(v) for v in d["pose"][1]], "choose": False}, _state(d["wheel"][1]))
        c.localized = False
    assert look(1, hand=hand) == "accepted" and c.said["look"]["kept"] is None
    if why != "shown":  # shown, only what is round the place they pressed is looked at
        assert c.rivals and len(c.said["candidates"]) >= 2


def test_a_place_the_scans_fit_with_too_little_in_view_is_kept():
    """0.998 of the look on the walls at the belief, and the truck stood there for two minutes refusing it."""
    c, look, d = _round("little_in_view")
    fixed = c.belief.fix_driven
    assert look(1) == "accepted" and c.refused_row == 0 and c.rivals == []
    assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][1]), abs=0.05)
    assert c.said["look"]["kept"] == "too_little_in_view" and c.said["status"] == "accepted"
    assert [w["why"] for w in c.report["goto"]["warnings"]] == ["too_little_in_view"]
    # no fresh place: the path since the last one goes on counting, for the permit and for LOST_M
    assert c.last_fix["status"] == "accepted" and c.last_fix["driven_m"] == fixed
    assert c.matcher.driven_at_accept == pytest.approx(d["wheel"][0][4]) and c.kept_path == c.belief.path_m


def test_such_a_place_is_kept_in_a_room_changed_since_its_map():
    """A mock round of 2027-01-02: 0.73 of the look on the walls where the truck was, and it stood there until a person was called."""
    c, look, d = _round("little_in_view")

    def stands_there_now(r):
        r = r.copy()
        r[540:684] -= 0.5  # a fifth of the turn, half a metre nearer
        return np.where(r > 0.3, r, np.nan)

    assert look(1, spoil=stands_there_now) == "accepted" and c.said["look"]["kept"] == "too_little_in_view"
    share = next(row[3] for row in c.report["goto"]["looks"][-1]["map_tried"] if row[0] == "scan")
    assert 0.7 <= share < 0.75
    assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][1]), abs=0.05)


@pytest.mark.parametrize("off, taken", [(0.2, True), (0.5, False)])
def test_of_two_places_weakly_held_the_one_clearly_better_is_kept(off, taken):
    """Codex q139 P1: 0.73 at the belief, 0.95 a hand's breadth on, both ``degenerate``: an arrival would be said at the worse. Farther than the
    encoders may be out it is none."""
    c, look, d = _round("little_in_view")
    asked = c.look_map

    async def look_map(*a):
        got = await asked(*a)
        true, (x, y, yaw) = c.at_belief, c.at_belief.correction
        c.at_belief = gd.dataclasses.replace(true, stats={**true.stats, "inlier_fraction": 0.73})
        c.weak = [gd.dataclasses.replace(true, correction=(x + off, y, yaw), stats={**true.stats, "inlier_fraction": 0.95})]
        return got

    c.look_map = look_map
    assert look(1) == "accepted" and c.said["look"]["kept"] == "too_little_in_view"
    x, y, yaw = (float(v) for v in d["pose"][1])
    assert c.belief.pose(c.state()) == pytest.approx((x + off if taken else x, y, yaw), abs=0.05)


@pytest.mark.parametrize("there, far, drawn", [(0.50, 0.38, "there"), (0.337, 0.342, "there"), (0.337, 0.60, "far")])
def test_the_place_drawn_for_a_person_is_the_best_of_all_asked_from(there, far, drawn):
    """A mock round of 2027-01-02: the wheels' place lost, half of the walls hidden. 0.50 of the look lay on the walls where the truck had last
    been seen, and a place 8 m off and turned round was drawn with 0.38; in another 0.337 there and 0.342 at one 5.7 m off."""
    c, look, d = _round("little_in_view")
    asked = c.G.localize_map

    def told(*a, **k):
        got, status = asked(*a, **k)
        r = gd.dataclasses.replace(next(r for n, r in got.tried if n == "last"), status="refused", reason="few_inliers")
        off = gd.dataclasses.replace(r, rear=(-3.8, 0.5, 3.14), correction=(0.0, 0.0, 0.0), stats={**r.stats, "inlier_fraction": far})
        return c.G.Localized(None, None, [("last", gd.dataclasses.replace(r, stats={**r.stats, "inlier_fraction": there})), ("map", off)]), status

    c.G = types.SimpleNamespace(**{**vars(G), "localize_map": told})
    c.belief.pose(_state(d["wheel"][0]))
    d["wheel"][1][3] += 1  # the wheels' place began anew
    assert look(1) == "refused"
    assert c.best["pose"] == pytest.approx(tuple(d["pose"][1]) if drawn == "there" else (-3.8, 0.5, 3.14), abs=0.05)


@pytest.mark.parametrize("found_by", ["wheels", "map"])
def test_a_better_place_speaks_whichever_search_came_to_it(found_by, monkeypatch):
    """Codex q140 P1: asked from the encoders' place alone it was let go beside the belief's."""
    c, look, d = _round("little_in_view")
    asked = gd.GotoClient.look_map

    async def look_map(self, m, named, scans, path, rec, come=None):
        localize = self.G.localize_map

        def told(*a, **k):
            got, status = localize(*a, **k)
            near = next(r for n, r in got.tried if n == "scan")
            x, y, yaw = near.correction
            got.tried[:] = [("scan", gd.dataclasses.replace(near, stats={**near.stats, "inlier_fraction": 0.73})),
                            (found_by, gd.dataclasses.replace(near, correction=(x + 0.2, y, yaw), stats={**near.stats, "inlier_fraction": 0.95}))]
            return got, status
        monkeypatch.setattr(self.G, "localize_map", told)
        return await asked(self, m, named, scans, path, rec, come)

    c.look_map = lambda *a: look_map(c, *a)
    assert look(1) == "accepted"
    assert c.belief.pose(c.state())[0] == pytest.approx(float(d["pose"][1][0]) + 0.2, abs=0.05)


def test_a_place_the_operator_ruled_out_is_not_kept():
    """Codex q140 P1: of two places 0.2 m apart they said which, and the next look settled badly at the other."""
    c, look, d = _round("little_in_view")
    c.ruled_out = lambda q: True
    assert look(1) == "refused" and c.said["look"]["kept"] is None


@pytest.mark.parametrize("reason, kept", [("wide_cycle", True), ("not_converged", True), ("not_unique", True), ("few_inliers", False)])
def test_it_is_kept_however_the_look_failed_to_settle_there(reason, kept):
    """A mock round of 2027-01-02: 0.76 of the look on the walls at the right place, the match going to and fro between two poses, and it was
    refused for five minutes."""
    c, look, d = _round("little_in_view")
    asked = c.look_map

    async def look_map(*a):
        got = await asked(*a)
        c.at_belief, c.weak = gd.dataclasses.replace(c.at_belief, reason=reason), []
        return got

    c.look_map = look_map
    c.belief.path_m += gd.DROVE_LITTLE_M
    assert (look(1) == "accepted") is kept
    if kept:
        assert c.said["look"]["kept"] == "too_little_in_view"
        assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][1]), abs=0.05)


def _answered(c, reason, share, off=0.0):
    """The look at the belief's place refused for ``reason``, ``share`` of it on the walls ``off`` metres on; nothing elsewhere."""
    asked = c.look_map

    async def look_map(*a):
        got = await asked(*a)
        r, (x, y, yaw) = c.at_belief, c.at_belief.correction
        c.at_belief = gd.dataclasses.replace(r, reason=reason, correction=(x + off, y, yaw), stats={**r.stats, "inlier_fraction": share})
        c.weak = []
        return got

    c.look_map = look_map


@pytest.mark.parametrize("reason, share", [("degenerate", 0.688), ("few_inliers", 0.597), ("large_residual", 0.886)])
def test_a_short_way_on_it_is_kept_with_less_where_the_wheels_came_to(reason, share):
    """Three mock runs of the company's scenarios, 2027-01-02: at the right place, 0.7 to 3 m on, and refused for five minutes."""
    c, look, d = _round("little_in_view")
    _answered(c, reason, share)
    assert look(1) == "accepted" and c.said["look"]["kept"] == "where_it_drove_to"
    assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][1]), abs=0.05)
    assert c.matcher.driven_at_accept == pytest.approx(d["wheel"][0][4])  # no new reference


def test_such_looks_one_after_the_other_do_not_walk_off():
    """Codex q142 P1: 8 cm on at each look, the truck standing still: an arrival 24 cm off."""
    c, look, d = _round("little_in_view")
    _answered(c, "degenerate", 0.63, 0.08)
    at = float(d["pose"][1][0])
    assert look(1) == "accepted" and c.belief.pose(c.state())[0] == pytest.approx(at + 0.08, abs=0.02)
    asked = c.look_map

    async def farther(*a):  # the next answer is 8 cm on from there
        got = await asked(*a)
        x, y, yaw = c.at_belief.correction
        c.at_belief = gd.dataclasses.replace(c.at_belief, correction=(at + 0.16 - c.at_belief.rear[0], y, yaw))
        return got

    c.look_map = farther
    assert look(1) == "refused" and c.belief.pose(c.state())[0] == pytest.approx(at + 0.08, abs=0.02)


def test_of_such_places_the_one_near_enough_is_taken():
    """Codex q142 P2: a little more on the walls 12 cm on, and both were let go."""
    c, look, d = _round("little_in_view")
    _answered(c, "degenerate", 0.63)
    asked = c.look_map

    async def both(*a):
        got = await asked(*a)
        x, y, yaw = c.at_belief.correction
        c.weak = [gd.dataclasses.replace(c.at_belief, correction=(x + 0.12, y, yaw), stats={**c.at_belief.stats, "inlier_fraction": 0.65})]
        return got

    c.look_map = both
    assert look(1) == "accepted" and c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][1]), abs=0.05)


@pytest.mark.parametrize("share, kept", [(0.85, "where_it_drove_to"), (0.97, None)])
def test_another_end_that_fits_half_again_as_well_is_gone_to_all_the_same(share, kept):
    """Codex q142 P1: accepted 3 m off with 0.93, and 0.60 where the truck was believed to be was taken before it."""
    c, look, _ = _round("turned_more")
    c.found = True
    asked = c.look_map

    async def look_map(*a):
        got = await asked(*a)
        r = got.result
        c.at_belief, c.weak = gd.dataclasses.replace(c.at_belief, reason="degenerate", stats={**r.stats, "inlier_fraction": 0.6}), []
        return gd.dataclasses.replace(got, result=gd.dataclasses.replace(r, stats={**r.stats, "inlier_fraction": share}))

    async def none(*a):
        return None

    c.look_map, c.look_low = look_map, none
    assert look(1, spoil=_moved_on(0.35)) == "accepted" and c.said["look"]["kept"] == kept


@pytest.mark.parametrize("why", ["far_on", "pushed", "off_the_count", "hardly_any", "ruled_out"])
def test_with_less_of_the_look_it_is_refused_where_the_wheels_do_not_vouch_for_it(why):
    c, look, _ = _round("little_in_view")
    _answered(c, "few_inliers", 0.5 if why == "hardly_any" else 0.6, 0.2 if why == "off_the_count" else 0.0)
    if why == "far_on":
        c.belief.path_m += gd.DROVE_LITTLE_M
    elif why == "ruled_out":
        c.ruled_out = lambda q: True
    assert look(1, hand=0.3 if why == "pushed" else 0.0) == "refused" and c.said["look"]["kept"] is None


@pytest.mark.parametrize("why", ["few_on_the_walls", "far_from_the_wheels", "map_not_asked"])
def test_it_is_refused_as_ever_where_the_place_does_not_hold(why, monkeypatch):
    c, look, _ = _round("little_in_view")
    if why == "few_on_the_walls":
        monkeypatch.setattr(gd, "KEPT_SHARE", 0.999)
        monkeypatch.setattr(gd, "LITTLE_SHARE", 0.999)
    elif why == "far_from_the_wheels":
        c.stood_at = (gd.compose((1.5, 0.0, 0.0), c.belief.corr), 0)
    st = look(1, everywhere=why != "map_not_asked", whole=why != "map_not_asked")
    assert st == "refused" and c.said["look"]["kept"] is None and c.refused_row == 1 and c.last_fix["status"] == "refused"


def test_the_place_kept_is_where_the_scans_fit_not_the_encoders_own():
    """Codex P2: the wheels 0.18 m out, and an arrival would be said there."""
    c, look, d = _round("little_in_view")
    c.belief.corr = gd.compose((0.18, 0.0, 0.0), c.belief.corr)
    assert look(1) == "accepted" and c.said["look"]["kept"] == "too_little_in_view"
    assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][1]), abs=0.05)


def _moved_on(share):
    """A room that changed since the map was made: over ``share`` of the turn the look meets something 0.9 m nearer (the truck's of
    2026-12-30: the raised seats to one side met 1 m nearer, 4 m farther)."""
    def spoil(r):
        r = r.copy()
        r[: int(len(r) * share)] -= 0.9
        return np.where(r > 0.3, r, np.nan)
    return spoil


def test_a_place_the_wheels_and_the_map_agree_on_is_taken_with_half_the_look_on_the_walls():
    """The truck of 2026-12-30 stood four minutes where it was believed to, within a centimetre, 0.45 to 0.59 of each look on the walls."""
    c, look, d = _round("changed_room")
    assert look(1, spoil=_moved_on(0.45)) == "accepted" and c.rivals == [] and c.refused_row == 0
    assert c.said["look"]["kept"] == "less_on_the_walls"
    assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][1]), abs=0.03)
    told = c.report["goto"]["warnings"][-1]
    assert told["warning"] == "place_kept" and told["why"] == "less_on_the_walls"
    assert gd.LOW_SHARE <= told["share"] < c.matcher.cfg.min_inlier_fraction
    assert c.matcher.driven_at_accept == c.belief.path_m  # the map held it: the path since counts anew


@pytest.mark.parametrize("case, hid, why", [("turned", 0.0, "others_too_far"), ("turned_more", 0.0, "others_too_far"),
                                            ("turned_more", 0.35, "less_on_the_walls")])
def test_a_truck_that_drove_a_metre_is_not_taken_to_the_halls_other_end(case, hid, why):
    """HIL 2027-01-02, company scenarios, 7 of 72: things moved since the map, and the hall turned about fitted the look better (0.83 against
    0.72): the truck was taken 3.6 m off, and no way led from there, or the platform was missed by 2.5 m."""
    c, look, d = _round(case)
    c.found = True
    assert look(1, spoil=_moved_on(hid)) == "accepted" and c.rivals == []
    assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][1]), abs=0.05)
    assert "corrected_m" not in c.report["goto"]["looks"][-1] and c.said["look"]["kept"] == why


@pytest.mark.parametrize("why", ["pushed", "not_found_yet", "hardly_holds_there"])
def test_one_pushed_or_never_found_on_the_map_or_hardly_holding_goes_where_its_look_fits_best(why):
    c, look, d = _round("turned_most" if why == "hardly_holds_there" else "turned")
    c.found = why != "not_found_yet"
    assert look(1, hand=0.5 if why == "pushed" else 0.0) == "accepted"
    assert math.dist(c.belief.pose(c.state())[:2], d["pose"][1][:2]) > 1.0


def test_where_the_near_walls_do_not_hold_it_the_place_is_not_moved_far_from_the_encoders():
    """Codex q106 P1: 0.45 of the look fits 22 cm off, one place alone, and a goal there was said reached with no leg driven."""
    c, look, d = _round("three_walls")
    st = look(1)
    assert st == "refused" or math.dist(c.belief.pose(c.state())[:2], d["pose"][1][:2]) <= gd.LOW_SHIFT_M


@pytest.mark.parametrize("off", [0.08, 0.16])
def test_where_the_near_walls_hold_it_the_encoders_may_be_out_by_as_much_as_ever(off):
    c, look, d = _round("hall")
    c.stood_at = (gd.compose((off, 0.0, 0.0), c.stood_at[0]), c.stood_at[1])
    assert look(1, spoil=_far_wall_gone) == "accepted" and c.said["look"]["kept"] == "less_on_the_walls"
    assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][1]), abs=0.03)


def _lost(share=0.45):
    """The truck of 2026-12-30 22:19 after its goal was given up: three looks from one stand, none holding, and no way to say where it is."""
    c, look, d = _round("changed_room")
    c.stood_at = (gd.compose((1.5, 0.0, 0.0), c.stood_at[0]), c.stood_at[1])  # the encoders' word is worth nothing either
    c.localized, c.lost_at = False, c.belief.path_m
    d["wheel"][1][4] = 0.9
    for _ in range(3):
        assert look(1, spoil=_moved_on(share)) == "refused"
    return c, look, d


def _tell(c, pose, pid="p1", **how):
    c.take_place({"place_id": pid, "pose": [float(v) for v in pose], "choose": False, **how}, c.state())


@pytest.mark.parametrize("off", [(0.3, 0.0, 10.0), (-0.2, 0.22, -10.0), (0.0, -0.3, 10.0), (0.0, 0.0, 0.0)])
def test_where_the_operator_says_it_is_is_put_right_and_taken_with_half_the_look_on_the_walls(off):
    c, look, d = _lost()
    here = tuple(d["pose"][1])
    assert "best" in c.said["look"] and c.said["look"]["best"]["pose"] == pytest.approx(here, abs=0.05)
    _tell(c, gd.compose(here, (off[0], off[1], math.radians(off[2]))))
    assert look(1, spoil=_moved_on(0.45)) == "accepted" and c.localized and not c.disputed
    assert c.said["pose"] == pytest.approx(here, abs=0.05)
    assert c.said["look"]["told"] and c.said["look"]["held_shown"] and c.said["look"]["best"] is None
    for everywhere in (True, True, False):  # a goal's first looks from the same stand take it no farther and do not give it up
        assert look(1, spoil=_moved_on(0.45), everywhere=everywhere) == "accepted" and c.refused_row == 0
        assert c.said["pose"] == pytest.approx(here, abs=0.05)
    assert look(1) == "accepted" and not c.said["look"]["told"]  # the room as it was surveyed: the scans hold it by themselves
    assert c.told is None


def test_where_hardly_a_wall_fits_the_operator_is_asked_once_and_taken_at_their_word():
    c, look, d = _lost(0.8)
    there = gd.compose(tuple(d["pose"][1]), (0.1, 0.0, 0.0))
    _tell(c, there)
    assert look(1, spoil=_moved_on(0.8)) == "refused" and not c.localized
    asks = c.said["look"]["asks"]
    assert asks["share"] < G.TOLD_SHARE and math.dist(asks["pose"][:2], there[:2]) <= G.TOLD_M + 0.1
    _tell(c, there, "p2", sure=True)
    assert look(1, spoil=_moved_on(0.8)) == "accepted" and c.said["pose"] == pytest.approx(there, abs=1e-3)
    assert look(1, spoil=_moved_on(0.8)) == "accepted" and c.said["pose"] == pytest.approx(there, abs=1e-3)


def test_the_operators_word_holds_where_they_said_it_and_not_from_one_short_way_to_the_next():
    c, look, d = _lost(0.55)
    _tell(c, d["pose"][1])
    d["wheel"] = [list(w) for w in d["wheel"]]
    for k in range(3):  # 4 cm between the looks (Codex 2027-01-01 P1)
        st = look(1, spoil=_moved_on(0.55))
        assert (st == "accepted" and c.said["look"]["told"]) is (k < 2), (k, st, c.said["look"])
        d["wheel"][1][4] += 0.04


def test_a_press_on_the_guess_is_late_once_a_look_has_held_in_full():
    c, look, d = _lost()
    assert look(1) == "accepted"  # the search that ran as they pressed found it
    _tell(c, gd.compose(tuple(d["pose"][1]), (2.0, 0.5, 0.3)), sure=True)
    assert c.localized and c.shown is None and c.place_id == "p1"  # answered: the console asks no more
    assert look(1) == "accepted" and c.said["pose"] == pytest.approx(tuple(d["pose"][1]), abs=0.05)


def test_with_nothing_to_go_by_the_last_place_is_drawn_for_them_to_put_right():
    """An encoder restart, and a search of the map that ran out of time: no place at all had been tried."""
    c, _look, _d = _lost()
    c.best = None
    c.keep_best([None], c.belief.path_m)
    assert c.best["pose"] == pytest.approx(c.belief.last, abs=1e-3) and c.best["share"] == 0.0


def test_a_search_of_the_map_ends_as_the_truck_moves_and_says_nothing_of_the_place():
    c, look, d = _round("changed_room")
    wheel, began = list(d["wheel"][1]), time.monotonic()

    async def nothing():
        return None

    here, c.hold_zero, c.off_loop = c.off_loop, nothing, types.MethodType(gd.GotoClient.off_loop, c)
    def moving():
        gone = 0.05 if time.monotonic() - began > 0.3 else 0.0  # a push of 5 cm
        return _state([wheel[0] + gone, *wheel[1:4], wheel[4] + gone])

    def places(points, cancel=None):
        end = time.monotonic() + 10.0
        while not cancel() and time.monotonic() < end:
            time.sleep(0.01)
        return "cancelled", []

    c.search = types.SimpleNamespace(places=places)
    stand = [(np.where(r > 0, r / 1e3, np.inf), -math.pi, math.radians(0.5), (0.0, 0.0, 0.0)) for r in d["scans"][1]]

    async def stands():
        return stand, moving()

    c.stand_scans, c.state = stands, moving
    c.track(moving())
    before = c.refused_row
    assert asyncio.run(gd.GotoClient.look(c, "moved", True, True)) == "left"
    assert time.monotonic() - began < 3.0 and c.refused_row == before and c.best is None
    assert c.report["goto"]["looks"][-1]["reason"] == "moved" and c.localized
    c.search, c.off_loop = None, here
    assert look(1) == "accepted"  # it stands again


def test_one_place_off_the_encoders_is_shown_at_the_first_look_for_a_person_to_take():
    """2026-12-30 22:19: the one place the scans held was 19 cm off where the encoders came to after 6 m, right to 6 cm, and refused."""
    c, look, d = _round("changed_room")
    c.stood_at = (gd.compose((0.19, 0.0, 0.0), c.stood_at[0]), c.stood_at[1])
    d["wheel"][1][4] = 6.2
    c.localized, c.lost_at = False, c.belief.path_m + 6.2
    assert look(1, spoil=_moved_on(0.45)) == "refused" and c.refused_row == 1
    best = c.said["look"]["best"]
    assert c.said["status"] == "none" and best["pose"] == pytest.approx(tuple(d["pose"][1]), abs=0.05)
    _tell(c, best["pose"], sure=True)
    assert look(1, spoil=_moved_on(0.45)) == "accepted" and c.said["pose"] == pytest.approx(tuple(d["pose"][1]), abs=0.05)


def test_a_place_drawn_for_the_operator_is_drawn_no_more_once_the_truck_has_moved():
    """Codex 2027-01-01 P1: taken after a push, it was tied to where the truck was by then, and on their word alone."""
    c, look, d = _lost(0.8)
    assert c.said["look"]["best"]
    at = list(d["wheel"][1])
    for w in ([at[0] + 0.01, *at[1:4], at[4] + 0.01], [*at[:2], at[2] + 0.005, *at[3:]]):  # it stands
        assert not c.drop_best(_state(w)) and c.last_look()["best"]
    gone = _state([at[0] + 0.05, *at[1:4], at[4] + 0.05])
    assert c.drop_best(gone) and c.last_look()["best"] is None and not c.drop_best(gone)
    _tell(c, d["pose"][1])
    assert look(1, spoil=_moved_on(0.8)) == "refused" and c.said["look"]["asks"]
    assert c.drop_best(gone) and c.last_look()["asks"] is None


@pytest.mark.parametrize("rival, shown", [(0.56, False), (0.1, True)])
def test_where_another_place_fits_as_well_none_is_shown_at_the_first_look(rival, shown):
    c, look, d = _round("changed_room")
    c.stood_at = (gd.compose((0.19, 0.0, 0.0), c.stood_at[0]), c.stood_at[1])
    d["wheel"][1][4] = 6.2
    real = c.look_map

    async def look_map(*a):
        got = await real(*a)
        c.map_elsewhere = [((3.0, 1.0, 1.0), rival)]
        return got

    c.look_map, c.drove_here = look_map, lambda path: False  # pushed there: it may be anywhere
    assert look(1, spoil=_moved_on(0.45)) == "refused" and (c.said["look"]["best"] is not None) == shown


def test_a_turn_that_goes_back_does_not_end_the_search():
    c, _look, d = _round("changed_room")
    at, n = list(d["wheel"][1]), []
    c.look_from, c.look_left = gd.wheel_of(_state(at)), False

    async def nothing():
        return None

    def state():
        n.append(1)
        return _state([*at[:2], at[2] + (0.014 if len(n) == 2 else 0.0), *at[3:]])

    c.hold_zero, c.state = nothing, state
    asyncio.run(gd.GotoClient.off_loop(c, lambda: time.sleep(0.25)))
    assert len(n) > 2 and not c.look_left


def test_a_push_during_the_looks_gives_the_next_stand_all_its_tries():
    c, _look, _d = _round("changed_room")
    told, looks = iter(["refused", "refused", "left", "no_scans", "accepted"]), []

    async def look(where, whole=True, everywhere=False):
        looks.append(next(told))
        return looks[-1]

    c.look, c.live_stood, c.in_control, c.state = look, lambda st: None, lambda s: True, lambda: {}
    assert asyncio.run(gd.GotoClient.look_again(c, "start", True)) == "accepted" and len(looks) == 5


def _far_wall_gone(r):
    """What is farther than 8 m meets something one or two metres nearer in three of four sectors, as the seats did."""
    return np.where(r > 8.0, r + np.array((0.0, -1.0, -1.9, -1.0))[np.arange(len(r)) // 25 % 4], r)


def _with_another(c, place, share):
    """The whole map's search also comes to ``place``, with ``share`` of the look on the walls."""
    real = c.look_map

    async def look_map(*a):
        got = await real(*a)
        c.map_elsewhere = [(place, share)]
        return got

    c.look_map = look_map


def test_a_place_the_encoders_cannot_have_come_to_does_not_speak_against_it():
    """30 looks of 2026-12-30: 0.44 here and 0.43 at a place 2 m off, 0.1 m driven since the last look."""
    c, look, _ = _round("changed_room")
    _with_another(c, (5.0, -1.0, 0.3), 0.6)
    assert look(1, spoil=_moved_on(0.45)) == "accepted"


def test_places_taken_with_half_the_look_one_after_the_other_do_not_walk_off():
    """Codex q105 P1: a screen moved on before each of three looks from one stand, and each was let 15 cm off the one before: 32 cm in all."""
    c, look, d = _round("changed_room")
    x, y, yaw = d["pose"][1]
    real, off = c.matcher.look, [0.0]

    def moved(believed, *a, floor=None, **k):  # the match with half the look: some way farther along each time
        if floor is None:
            return real(believed, *a, **k)
        res = real((x, y, yaw), *a, floor=floor, **k)
        return gd.dataclasses.replace(res, status="accepted", reason="ok", rear=(x + off[0], y, yaw))

    c.matcher.look, c.matcher.share_at = moved, lambda *a: 1.0
    _with_another(c, (x, y, yaw), 0.0)  # nothing on the map speaks against it
    got = []
    for off[0] in (0.08, 0.16, 0.22, 0.32, 0.40):
        got.append(look(1, spoil=_moved_on(0.45)))
    lim = c.matcher.cfg.bound_m + c.matcher.cfg.bound_per_m * 0.9
    assert got == ["accepted" if v <= lim else "refused" for v in (0.08, 0.16, 0.22, 0.32, 0.40)] and got[-1] == "refused"
    c.matcher.look = real
    assert look(1) == "accepted" and c.low_from is None  # seen well again: counted anew from there


def test_another_place_with_the_least_asked_of_the_look_speaks_against_it():
    """Codex q105 P1: the truck's own bay with 0.402 of the look on the walls was let go beside the next one's 0.560."""
    c, look, d = _round("changed_room")
    asked = []
    real = c.matcher._solve

    def solve(live, start, normals, nearest, floor=None):
        m = real(live, start, normals, nearest, floor)
        if floor is None or math.dist(start[:2], d["pose"][1][:2]) < 0.1:
            return m
        asked.append(start)  # what is asked about farther off: a place of its own there, with little more than the least
        x, y, yaw = d["pose"][1]
        return gd.dataclasses.replace(m, pose=(x + 0.2, y, yaw), accepted=True, reason="ok", inlier_fraction=gd.LOW_SHARE + 0.005)

    c.matcher._solve = solve
    c.stood_at = (gd.compose((0.18, 0.0, 0.0), c.belief.corr), 0)
    c.belief.path_m += gd.DROVE_LITTLE_M  # nearer, the encoders alone tell the two apart
    assert look(1, spoil=_moved_on(0.45)) == "refused" and asked


def _not_searched(c):
    """The whole map's search runs out of time."""
    real = c.look_map

    async def look_map(m, named, scans, path, rec, come=None):
        got = await real(m, named, scans, path, rec, come)
        rec["map"], c.map_elsewhere = "timeout", []
        return got

    c.look_map = look_map


@pytest.mark.parametrize("hand, st", [(0.0, "accepted"), (0.3, "refused")])
def test_a_map_not_searched_to_the_end_says_nothing_of_a_truck_pushed_by_hand(hand, st):
    c, look, _ = _round("changed_room")
    _not_searched(c)
    assert look(1, hand=hand, spoil=_moved_on(0.45)) == st


def test_a_place_the_operator_ruled_out_does_not_speak_against_it():
    c, look, d = _round("changed_room")
    far = (5.0, -1.0, 0.3)
    _with_another(c, far, 0.6)
    c.ruled_out = lambda q: math.dist(q[:2], far[:2]) < 0.1
    assert look(1, hand=0.3, spoil=_moved_on(0.45)) == "accepted"


@pytest.mark.parametrize("hand, st", [(0.0, "accepted"), (0.3, "refused")])
def test_given_up_as_lost_the_place_it_still_stands_at_is_taken_again(hand, st):
    """Codex q105 P2: three looks with too much hidden, then the view clears again and the truck has not moved."""
    c, look, d = _round("changed_room")
    assert look(1, spoil=_moved_on(0.75)) == "refused"
    c.localized, c.lost_at = False, c.belief.path_m
    if hand:
        c.lost_at -= hand
    assert look(1, spoil=_moved_on(0.45)) == st
    assert c.localized is (st == "accepted")


@pytest.mark.parametrize("why", ["too_few", "wheels_elsewhere", "restarted", "never_placed", "map_not_asked", "as_good_near", "pushed_and_as_good_far", "two_places"])
def test_with_half_the_look_on_the_walls_it_is_refused_as_ever(why):
    c, look, d = _round("changed_room")
    if why == "wheels_elsewhere":  # what the matches on the way made of it lies 1.5 m off the encoders' place
        c.stood_at = (gd.compose((1.5, 0.0, 0.0), c.belief.corr), 0)
    elif why == "restarted":
        c.stood_at = (c.belief.corr, 5)
    elif why == "never_placed":
        c.localized = False
    elif why == "two_places":
        b = gd.Belief()
        b.set((4.449, 1.657, 2.474), _state(d["wheel"][0]))
        c.rivals = [b]
    elif why == "as_good_near":
        x, y, yaw = d["pose"][1]
        _with_another(c, (x + 0.2, y, yaw), 0.6)
    elif why == "pushed_and_as_good_far":
        _with_another(c, (5.0, -1.0, 0.3), 0.6)
    st = look(1, hand=0.3 if why.startswith("pushed") else 0.0, spoil=_moved_on(0.75 if why == "too_few" else 0.45),
              everywhere=why != "map_not_asked", whole=why != "map_not_asked")
    assert st == "refused" and c.said["look"]["kept"] is None and c.refused_row == 1


def test_places_kept_one_after_the_other_drive_on_and_end():
    """Codex P1: past LOST_M since an accepted look, each leg ended in a look before it began, for good."""
    c, look, d = _round("little_in_view")
    accepted_path = types.MethodType(gd.GotoClient._accepted_path, c)
    c.live_path = 0.0
    c.belief.path_m += gd.LOST_M  # as after more way than one leg's budget
    assert look(1) == "accepted" and c.belief.path_m - accepted_path() == 0.0
    c.belief.path_m += c.matcher.cfg.lost_m
    assert look(1) == "refused" and c.refused_row == 1  # and refused three times, the goal ends


def test_a_seed_that_fits_far_worse_is_no_second_place_at_the_first_look():
    c, look, d = _round("first_look", settled=None)
    assert look(0, everywhere=False) == "accepted" and c.rivals == [] and "candidates" not in c.said
    assert c.belief.pose(c.state()) == pytest.approx(tuple(d["pose"][0]), abs=0.02)
    assert c.report["goto"]["looks"][0]["tried"][1][1:] == ("refused", "degenerate") and c.said["look"]["kept"] is None


def test_a_match_on_the_way_there_counts_as_one():
    """HIL 2026-12-27: driven 10.2 m since the last stand it was matched at, matched on the way until 3 m before."""
    c, look, d = _round("little_in_view")
    c.belief.path_m += c.matcher.cfg.lost_m + 0.2
    c.live_path = c.belief.path_m - 3.0
    assert look(1) == "accepted" and c.said["look"]["kept"] == "too_little_in_view"


@pytest.mark.parametrize("left_m, seen, out", [(0.8, True, False), (1.6, True, True), (1.6, False, None)])
def test_between_a_trailers_walls_the_place_is_kept_however_long_ago_the_map_was_seen(left_m, seen, out):
    """HIL 1180385, a row put in: 17 m to and fro among walls that hold the truck sideways alone, given up as lost 6 cm before the place.
    Near the end it drives on; farther it goes to where the map was last matched, and in again from there."""
    c, look, d = _round("little_in_view")
    x, y, yaw = (float(v) for v in d["pose"][1])
    on = lambda m: (x + m * math.cos(yaw), y + m * math.sin(yaw), yaw)
    c.belief.path_m += c.matcher.cfg.lost_m
    c.narrow_to = on(left_m)
    c.seen_at = [on(-3.0), on(-2.0), on(-0.1)] if seen else []  # the last one is where it stands: not matched there now
    assert look(1) == ("refused" if out is None else "accepted")
    assert c.go_out == (on(-2.0) if out else None)
    if out is not None:
        assert c.report["goto"]["warnings"][-1]["path_m"] >= c.matcher.cfg.lost_m


def test_only_a_scan_that_matched_the_map_counts_on_the_way_not_the_wheels_alone():
    """Lead 2026-12-27: what the wheels carried since is no match."""
    c, _, d = _round("little_in_view")
    c.live_step = types.MethodType(gd.GotoClient.live_step, c)
    c.live_told, c.live_n, c.p.scans, c.read_scan = True, 0, [], None
    before = c.belief.path_m
    c.belief.path_m += 4.0
    s = _state((*d["wheel"][0][:4], d["wheel"][0][4] + 4.0))
    answers = [None, {"why": "refused"}, {"corr": c.belief.corr, "driven_m": d["wheel"][0][4] + 3.0, "stamp_s": 1.0, "rear": (0.0, 0.0, 0.0), "stats": {}}]
    c.live = types.SimpleNamespace(off=None, trail=types.SimpleNamespace(add=lambda *a: None), step=lambda *a: answers.pop(0))
    c.live_step(s), c.live_step(s)  # no scan answered yet; one that did not fit
    assert c.live_path == 0.0
    assert "fix" in c.live_step(s) and c.live_path == pytest.approx(before + 3.0) and c.seen_at == [(0.0, 0.0, 0.0)]
