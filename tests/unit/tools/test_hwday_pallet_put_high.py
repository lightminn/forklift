"""tools/hwday/pallet_put.py onto a platform drawn on the map: where the truck stands before it, the forks up and straight in, down until
the platform is felt, and off it again; each part begun again where it broke off."""
import asyncio
import json
import math
import re
from types import SimpleNamespace

import numpy as np
import pytest
from test_hwday_pallet_put import (  # noqa: F401 -- rig is a fixture
    AT,
    REPO,
    SETUP,
    Console,
    Lift,
    lowered,
    pp,
    rig,
    there,
)

from forklift_core.plant.lift_timed import load_lift_timed

T = load_lift_timed(REPO / "config/real/lift_timed.yaml")
SH = pp.shape(SimpleNamespace(setup=SETUP))


def platform(at, lip, high, *, depth=0.6, width=0.8, turn=0.0, aside=0.0):
    """Drawn so that its edge is ``lip`` before the face ``at`` (x, y, deg)."""
    w = math.radians(at[2])
    u = depth / 2 - lip
    return [at[0] + u * math.cos(w) - aside * math.sin(w), at[1] + u * math.sin(w) + aside * math.cos(w), w + math.radians(turn), depth, width, high]


@pytest.mark.parametrize("deg", [90.0, -25.0])
@pytest.mark.parametrize("lip, deep", [(0.03, 0.03), (0.07, 0.07), (0.16, 0.07)])
def test_the_place_is_drawn_nearer_where_the_truck_would_meet_the_platform(deg, lip, deep):
    at = [4.0, 1.0, deg]
    put = pp.on_platform([platform(at, lip, 0.12)], at, SH)
    assert math.dist(put["at"][:2], at[:2]) == pytest.approx(lip - deep, abs=0.002) and put["on_m"] == 0.12
    off = math.dist(put["before"][:2], put["at"][:2])
    assert deep + SH.depth + pp.BEFORE_M <= off < deep + SH.depth + pp.BEFORE_M + 0.08
    assert pp.on_platform([], at, SH) is None and pp.on_platform([platform(at, 0.03, 0.12, aside=1.0)], at, SH) is None


@pytest.mark.parametrize("aside, out", [(0.0, 0.0), (0.10, 0.0), (0.25, 0.0775)])
def test_how_far_a_corner_is_outside(aside, out):
    assert pp.outside_m(platform(AT, 0.03, 0.12, aside=aside), AT, SH) == pytest.approx(out, abs=1e-6)


def test_it_stands_before_the_platform_and_keeps_how_far_is_left(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    c = Console()
    c.state["goto"]["localize"] = {**(c.state["goto"].get("localize") or {}), "platforms": [platform(AT, 0.05, 0.12)], "platforms_measured": [True]}
    a = there(c, looks=tmp_path)
    put, f = pp.pg.noted(a)["put"], next(f for k, f in c.asked if k == "goto_set")
    off = math.dist(put["before"][:2], AT[:2])
    assert f["goal"] == pytest.approx([4.0, 1.0 - 1.015 - off], abs=0.01) and off > 0.45
    assert -pp.pg.noted(a)["short"]["pose"][0] == pytest.approx(off, abs=0.01) and "플랫폼 앞에 도착" in capsys.readouterr().out


def test_only_the_way_to_a_platform_stays_on_its_line(tmp_path, monkeypatch):
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    for drawn, line in (([platform(AT, 0.05, 0.12)], pp.LINE_M), ([], None)):
        c = Console()
        c.state["goto"]["localize"] = {**(c.state["goto"].get("localize") or {}), "platforms": drawn, "platforms_measured": [True]}
        there(c, looks=tmp_path)
        f = next(f for k, f in c.asked if k == "goto_set")
        assert f.get("line_m") == line and f["back_m"] == (0.0 if drawn else pp.BACK_M)


@pytest.mark.parametrize("turn", [0.0, 8.0])
def test_the_spot_before_a_platform_is_not_moved_by_the_way_planned_itself(turn):
    """0.15 m before the edge was nearer than the planner stands to anything: every one was moved, some of them aside."""
    from forklift_core.planning.geometry import Footprint
    from forklift_core.planning.hybrid_astar import PlannerConfig
    from forklift_core.survey import goto

    at = [6.0, 0.0, 0.0]
    drawn = [platform(at, 0.05, 0.12, turn=turn)]
    x, y, w = pp.standing(pp.on_platform(drawn, at, SH)["before"], SH)
    n = 200
    dmap = goto.DriveMap(np.zeros((n, n), np.int8), (0.0, -5.0, 0.0), 0.05, (0.0, 10.0, -5.0, 5.0), "m")
    fp = goto.grown(Footprint(1.29, 0.17, 0.36), pp.outline(SH))
    planner = PlannerConfig(curvature_limit_inv_m=0.3, clearance_m=0.10, max_expansions=20000, primitive_length_m=0.5,
                            obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp")
    start = (x - 1.5, y, w)
    s = goto.snap_goal(dmap.round_platforms(drawn, start, fp, 0.10), fp, planner, start, (x, y), w, clearance_m=0.10, line_m=pp.LINE_M)
    assert s.reason == "as_clicked", s


@pytest.mark.parametrize("left_m, words", [(0.20, "왼쪽으로 20 cm"), (-0.10, "오른쪽으로 10 cm"), (0.04, None)])
def test_put_down_beside_the_mark_is_said(tmp_path, monkeypatch, capsys, left_m, words):
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    c = Console(at=(-left_m, 0.0, 0.0))  # AT looks along +y
    c.other = False  # it stands so after each of its drives there
    c.state["goto"]["localize"] = {**(c.state["goto"].get("localize") or {}), "platforms": [platform(AT, 0.05, 0.12, width=1.5)], "platforms_measured": [True]}
    there(c, looks=tmp_path)
    said = capsys.readouterr().out
    assert (words in said) if words else ("옆에 놓입니다" not in said)


def test_beside_is_said_of_where_the_straight_way_ends(tmp_path, monkeypatch, capsys):
    """Come to stand 3 deg off: the pallet ends as much farther to that side as the way in is long (Codex)."""
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    c = Console(at=(0.0, 0.0, math.radians(6.0)))
    c.other = False  # it stands so after each of its drives there
    c.state["goto"]["localize"] = {**(c.state["goto"].get("localize") or {}), "platforms": [platform(AT, 0.05, 0.12, width=1.5)], "platforms_measured": [True]}
    there(c, looks=tmp_path)
    assert re.search(r"왼쪽으로 (1[5-9]|2[0-5]) cm 옆에 놓입니다", capsys.readouterr().out)


def test_the_look_ahead_asks_the_room_the_way_there_asks():
    """In a small room the truck stood off a platform has no 0.75 m more behind it, and needs none (Codex)."""
    put = pp.on_platform([platform(AT, 0.05, 0.12)], AT, SH)
    assert pp.room_asked(put) == {"back_m": 0.0, "line_m": pp.LINE_M} and pp.room_asked(None) == {"back_m": pp.BACK_M}
    c = Console(localize={"status": "accepted", "pose": [0.0, 0.0, 0.0], "platforms": [platform(AT, 0.05, 0.12)]})

    async def until(*_):
        """The answer is there."""

    asyncio.run(pp.pg.drop_ahead(c, SimpleNamespace(setup=SETUP, repo=str(REPO), then=AT, lift_cm=0.0), until))
    f = next(f for k, f in c.asked if k == "goto_set")
    assert (f["back_m"], f["line_m"]) == (0.0, pp.LINE_M)


def test_an_arrival_that_does_not_say_where_goes_in_from_where_it_was_sent(tmp_path, monkeypatch):
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    c = Console(at=None)
    c.state["goto"]["localize"] = {**(c.state["goto"].get("localize") or {}), "platforms": [platform(AT, 0.05, 0.12)], "platforms_measured": [True]}
    a = there(c, looks=tmp_path)
    put = pp.pg.noted(a)["put"]
    assert a.placed_by == "planned" and -pp.pg.noted(a)["short"]["pose"][0] == pytest.approx(math.dist(put["before"][:2], put["at"][:2]), abs=0.01)


def test_the_pallet_goes_the_way_the_truck_goes():
    # 3 deg in the pockets: 1.5 m on is 7.9 cm to the side of where the pallet looks (Codex)
    skew, face = math.radians(3.0), [2.0, 1.0, 90.0]
    was = (-1.0, 0.02, skew)
    now = (was[0] + 1.5 * math.cos(skew), was[1] + 1.5 * math.sin(skew), skew)
    got = pp.along(face, was, now)
    assert got == pytest.approx([2.0 - 1.5 * math.sin(skew), 1.0 + 1.5 * math.cos(skew), 90.0], abs=0.002)
    assert got == pytest.approx(pp.straight_on(face, 1.5, turn=skew), abs=0.002)
    # and turned on the way: the face is as far from the axle as before, on the same side
    x, y, w = 0.4, 0.1, math.radians(12.0)
    face, was = [1.0, 0.0, 0.0], (-1.0, 0.0, 0.0)  # the axle at the map's own zero
    fx, fy, fw = pp.along(face, was, (x - 0.0, y, w))
    axle = (x + 1.0, y)
    assert math.dist((fx, fy), axle) == pytest.approx(1.0, abs=0.002) and fw == pytest.approx(12.0)


def test_a_platform_the_forks_do_not_reach_is_said_before_it_drives():
    c = Console()
    c.state["goto"]["localize"] = {**(c.state["goto"].get("localize") or {}), "platforms": [platform(AT, 0.05, 0.23)], "platforms_measured": [True]}
    with pytest.raises(pp.End, match="너무 가까워 못 놓음"):
        there(c)
    assert "goto_set" not in [k for k, _ in c.asked]


# ---------------------------------------------------------------- the whole
@pytest.fixture
def high(rig, monkeypatch):  # noqa: F811
    """``rig`` with the pallet before a platform 0.12 high, 0.5 m to go; ``pressed``: the presses (way, s), ``cut``: the next one ends so."""
    r, rig.pressed, rig.cut, rig.lowered = rig, [], None, []
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)

    async def run_lift(c, st, way, seconds):
        share, r.cut = r.cut or 1.0, None
        r.pressed.append((way, seconds * share))
        r.did.append(way)
        c.press, c.cut = (0, 0, seconds * share), None
        if share < 1.0:
            raise pp.End("STOP")

    async def lower(c, st, a, on_m=None, face=None):
        r.did.append("lower")
        r.lowered.append((on_m, a.lift_cm))
        pp.pg.note(a, down=True, height_m=on_m, left_s=None)

    async def tap(c, a, way, m, more_s=0.0):
        r.did.append(("tap", way, m))

    async def home(c, a, high_m):
        r.did.append(("home", high_m, r.go.pose))

    async def over_it(c, a, on_m, face):
        """The camera does not tell."""

    monkeypatch.setattr(pp.s, "run_lift", run_lift)
    monkeypatch.setattr(pp.pg, "lift_drove", lambda a, since, until, way="up", last=0: r.pressed[-1][1])
    monkeypatch.setattr(pp, "lower", lower)
    monkeypatch.setattr(pp.pg, "tap", tap)
    monkeypatch.setattr(pp, "forks_home", home)
    monkeypatch.setattr(pp, "over_it", over_it)
    face, at = [2.0, 1.0, 90.0], [2.0, 1.5, 90.0]
    async def quiet(*_, **__):
        pass

    async def neutral(s):
        r.did.append("let_go")

    r.c.check, r.c.teleop, r.c.hold, r.c.neutral = lambda: None, quiet, 0.0, neutral
    r.at, r.put = at, {"at": at, "before": face, "on_m": 0.12, "platform": platform(at, 0.05, 0.12)}
    pp.pg.note(r.a, pose=[-0.998, 0.0, 0.0], put=r.put, short=dict(pose=[-0.5, 0.0, 0.0], counts=[1000, 1000], boot=5, face=face))
    return r


def names(r):
    return [x if isinstance(x, str) else x[0] if x[0] != "roll" else ("back", "", "in")[x[2] + 1] for x in r.did]


def test_up_in_down_off_it_out_and_the_forks_to_the_floor(high):
    high.run()
    got = names(high)
    assert got == ["straight", *["up"] * got.count("up"), "in", "lower", "let_go", "tap", "back", "home"]
    up = min(T.raise_limit_m, (0.12 + pp.OVER_M) / pp.SLOW)
    assert sum(s for _, s in high.pressed) == pytest.approx((up - 0.06) / T.up_mps, abs=0.03)
    assert high.lowered == [(0.12, pytest.approx(up * 100.0))]
    assert high.a.placed == pytest.approx(high.at, abs=0.02)
    _, h, pose = high.did[-1]
    assert h == 0.12 and high.go.shape.tip(pose) > pp.DEEP_M + 0.05  # clear of the platform before they go down
    assert pp.pg.noted(high.a)["out"]


@pytest.mark.parametrize("on", [0.16, 0.20, 0.222])
def test_onto_a_high_one_the_forks_go_to_the_very_top(high, on):
    """What the count alone is not sure to clear: driven until they stand at the top, 15 % slow too (docs/plans/2026-12-29-drop-height.md)."""
    pp.pg.note(high.a, put={**high.put, "on_m": on})
    high.run()
    assert sum(s for _, s in high.pressed) == pytest.approx((T.top_m - 0.06) / 0.85 / T.up_mps + 0.5, abs=0.06)
    assert high.lowered == [(on, pytest.approx(T.top_m * 100.0))]


@pytest.mark.parametrize("share", [0.3, 0.8])
def test_a_stop_as_the_forks_go_up_is_gone_on_with(high, share):
    high.cut = share
    with pytest.raises(pp.End):
        high.run()
    high.run()
    up = min(T.raise_limit_m, (0.12 + pp.OVER_M) / pp.SLOW)
    assert sum(s for _, s in high.pressed) == pytest.approx((up - 0.06) / T.up_mps, abs=0.06) and names(high).count("lower") == 1


def test_a_way_in_broken_off_is_driven_to_its_end_by_the_wheels(high, monkeypatch):
    c, whole = high.c, pp.pg.Go.roll

    async def half(self, leg, cmd, way, arrived, **_):
        self.pose = (self.pose[0] + 0.2, *self.pose[1:])
        c.counts = lambda: [3000, 3000]
        raise pp.End("STOP")

    monkeypatch.setattr(pp.pg.Go, "roll", half)
    with pytest.raises(pp.End):
        high.run()
    assert "lower" not in high.did
    monkeypatch.setattr(pp.pg.Go, "roll", whole)
    high.a.placed = None  # another program
    high.did.clear()
    high.run()
    assert "up" not in high.did and high.did[1][3] == pytest.approx(0.3 + 0.05, abs=0.01)
    assert high.a.placed == pytest.approx(high.at, abs=0.02)


def test_killed_on_the_way_in_the_wheels_tell_where_the_pallet_is(high):
    """No note after the start: 49 of the 50 cm gone. Nothing is driven, and it is not taken for 49 cm outside."""
    pp.pg.note(high.a, put={**high.put, "up": 0.17, "begun": True})
    high.c.counts = lambda: [5900, 5900]
    high.run()
    assert "in" not in names(high) and high.lowered[0][0] == 0.12 and high.a.placed == pytest.approx([2.0, 1.49, 90.0], abs=0.002)


def test_a_boot_id_not_told_leaves_it_to_the_counts(high, monkeypatch):
    monkeypatch.setattr(pp.pg, "boot", lambda a: None)
    monkeypatch.setattr(pp, "TOLD_S", 0.0)
    pp.pg.note(high.a, put={**high.put, "up": 0.17, "begun": True})
    high.c.counts = lambda: [4500, 4500]
    high.run()
    assert high.did[1][3] == pytest.approx(0.15 + 0.05, abs=0.01) and high.lowered[0][0] == 0.12
    high.did.clear()
    pp.pg.note(high.a, pose=[-0.998, 0.0, 0.0], leaving=False, down=False, put={**high.put, "up": 0.17, "begun": True},
               short=dict(pose=[-0.5, 0.0, 0.0], counts=[90000, 90000], boot=5, face=[2.0, 1.0, 90.0]))
    high.c.counts = lambda: [30000, 30000]  # neither tells: part of the pallet may be over it, so not for the floor
    with pytest.raises(pp.s.Passing, match="얼마나 들어갔는지 모름"):
        high.run()  # no state of the board yet: begun again by itself, and nothing is taken as reached
    assert "lower" not in high.did and not pp.pg.noted(high.a)["put"].get("there")
    monkeypatch.setattr(pp.pg, "boot", lambda a: 6)
    high.c.counts = lambda: [2**30, 2**30]
    monkeypatch.setattr(pp.pg, "since", lambda *_: None)
    with pytest.raises(pp.End, match="얼마나 들어갔는지 모름") as e:
        high.run()
    assert not isinstance(e.value, pp.s.Passing) and "lower" not in high.did
    high.did.clear()
    high.lowered.clear()
    high.run()  # the person set it over its place and goes on: let down there
    assert "in" not in names(high) and high.lowered[0][0] == 0.12


def test_a_way_in_the_steering_keeps_ending_is_begun_again_not_taken_for_there(high, monkeypatch):
    whole = pp.pg.Go.roll

    async def little(self, leg, cmd, way, arrived, **_):
        self.pose = (self.pose[0] + 0.05, *self.pose[1:])
        return "steer"

    monkeypatch.setattr(pp.pg.Go, "roll", little)
    with pytest.raises(pp.d.Again, match="30 cm 남음"):
        high.run()
    assert "lower" not in high.did and not pp.pg.noted(high.a)["put"].get("there")
    monkeypatch.setattr(pp.pg.Go, "roll", whole)
    high.c.counts = lambda: [1000, 1000]
    high.did.clear()
    high.run()
    assert high.did[1][3] == pytest.approx(0.3 + 0.05, abs=0.01) and "lower" in high.did


@pytest.mark.parametrize("ahead, lip", [(0.99, 0.045), (1.015, 0.07), (1.04, 0.07)])
def test_forks_deeper_in_the_pallet_stand_farther_out(ahead, lip):
    put = pp.on_platform([platform(AT, 0.16, 0.12)], AT, SH, (-ahead, 0.0, 0.0))
    assert 0.16 - math.dist(put["at"][:2], AT[:2]) == pytest.approx(lip, abs=0.002)
    assert ahead - lip - (SH.axle_tip - pp.BLADE_M) >= pp.BODY_M - 0.002  # the truck behind the blades, off the platform


def test_far_outside_is_asked_once_before_the_lowering(high):
    put = {**high.put, "platform": platform(high.at, 0.05, 0.12, aside=0.27)}
    pp.pg.note(high.a, put=put)
    with pytest.raises(pp.End, match="플랫폼 밖으로 10 cm 나갑니다. 그대로 내릴까요"):
        high.run()
    assert "lower" not in high.did
    high.a.lift_cm = 17.6  # the round's: as the record says
    high.run()
    assert names(high)[-5:] == ["lower", "let_go", "tap", "back", "home"] and high.lowered[0][0] == 0.12


def test_nothing_telling_how_far_it_is_puts_it_on_the_floor_there(high, monkeypatch, capsys):
    monkeypatch.setattr(pp.pg, "boot", lambda a: None)
    monkeypatch.setattr(pp, "TOLD_S", 0.0)
    high.c.counts = lambda: [90000, 90000]
    high.run()
    assert "in" not in names(high) and high.lowered[0][0] is None and "home" not in names(high) and "지금 자리의 바닥" in capsys.readouterr().out


# ---------------------------------------------------------------- the lowering
@pytest.mark.parametrize("floor, on, said", [(0.12, 0.12, "플랫폼에 닿음"), (0.12, 0.05, "위에서 닿음"), (0.02, 0.12, "아래에서 닿음"), (-9.0, 0.12, "못 느낌")])
def test_wherever_the_platform_is_felt_the_pallet_is_down(tmp_path, monkeypatch, capsys, floor, on, said):
    lift = Lift(tmp_path, high=0.17, floor=floor)
    lowered(monkeypatch, lift, 17.0, on_m=on)
    assert said in capsys.readouterr().out and pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"]


@pytest.mark.parametrize("dip_s", [0.03, 0.10])
def test_a_current_up_for_a_moment_is_not_the_platform(tmp_path, monkeypatch, dip_s):
    """3 A passed 3 cm over the platform just as the press is cut: gone on with, and the platform felt."""
    lift = Lift(tmp_path, high=0.176, floor=0.12)
    row, at = lift.row, 0.024 / lift.mps
    lift.row = lambda duty, ma: row(duty, 5000 if duty and at <= lift.us / 1e6 < at + dip_s else ma)
    lift.cut, lift.cuts = at + dip_s, 1
    lowered(monkeypatch, lift, 17.6, on_m=0.12)
    assert lift.h == pytest.approx(0.12) and len(lift.presses) >= 2


def camera(off=0.0, near=0.017, blind=0):
    """What the camera says over a platform, seen from ``near`` over it down (truck 2026-12-29: under 17 mm for a 3 cm board)."""
    n = [0]

    def over(lift, on_m):
        n[0] += 1
        h = lift.h - on_m
        return None if n[0] <= blind or h > near else h + off
    return over


def tapped(monkeypatch, lift):
    async def tap(c, a, way, m, more_s=0.0):
        lift.taps.append((way, round(m, 4)))
        gone = max(0.0, m + (more_s - 0.08) * 0.0705)
        lift.h = max(lift.floor, lift.h - gone) if way == "down" else lift.h + gone

    lift.taps, lift.dead_s = [], 0.08
    monkeypatch.setattr(pp.pg, "tap", tap)


@pytest.mark.parametrize("on, high", [(0.03, 0.10), (0.03, 0.106), (0.12, 0.176), (0.20, 0.252)])
@pytest.mark.parametrize("mps", [0.062, 0.0705, 0.078])
@pytest.mark.parametrize("blind", [0, 1])
def test_by_the_camera_the_blades_never_press_on_the_platform(tmp_path, monkeypatch, capsys, on, high, mps, blind):
    """Truck 2026-12-29: pressed down on it with 5.4 A, the truck's front came up."""
    lift = Lift(tmp_path, high=high, floor=on - 0.004, mps=mps)
    tapped(monkeypatch, lift)
    monkeypatch.setattr(pp, "LET_GO_S", 0.0)
    lowered(monkeypatch, lift, high * 100, on_m=on, over=camera(near=0.012 + 0.15 * on + 0.001, blind=blind))
    assert pp.pg.OVER_GOES_M[0] <= lift.h - on <= pp.pg.OVER_GOES_M[1]  # the pallet stands, the blades between it and the platform
    assert "플랫폼에 놓음" in capsys.readouterr().out and lift.looks <= 6
    m = pp.pg.noted(SimpleNamespace(looks=tmp_path))
    assert m["down"] and m["height_m"] == pytest.approx(lift.h, abs=0.001)


@pytest.mark.parametrize("on, high", [(0.03, 0.10), (0.12, 0.176)])
def test_the_camera_telling_nothing_it_is_felt_and_not_pressed_on(tmp_path, monkeypatch, on, high):
    lift = Lift(tmp_path, high=high, floor=on - 0.004)
    tapped(monkeypatch, lift)
    lowered(monkeypatch, lift, high * 100, on_m=on)
    held = [json.loads(x) for x in lift.path.read_text().splitlines()]
    up = [r for r in held if r["duty_e4"][3] and r["current_ma"][3] == 5400]
    assert lift.h == pytest.approx(on - 0.004) and 0 < len(up) <= 24  # rows of 10 ms: a piece begun on it is not told from its start before 0.2 s


def test_felt_before_the_camera_was_asked_it_is_lifted_free_by_the_camera(tmp_path, monkeypatch):
    lift = Lift(tmp_path, high=0.10, floor=0.045)  # drawn 1.5 cm too low
    tapped(monkeypatch, lift)
    monkeypatch.setattr(pp, "LET_GO_S", 0.0)
    lowered(monkeypatch, lift, 10.0, on_m=0.03)
    assert lift.h == 0.045 and len(lift.presses) <= 2
    lift.floor = 0.0

    async def over_it(c, a, on_m, face):
        return lift.h - 0.045

    monkeypatch.setattr(pp, "over_it", over_it)
    asyncio.run(pp.afloat(lift, SimpleNamespace(repo=str(REPO), lift_cm=10.0, runs_dir=str(tmp_path), looks=tmp_path), 0.03))
    assert 0.001 <= lift.h - 0.045 <= 0.0115 and lift.teleop == Lift.teleop.__get__(lift)
    assert pp.pg.noted(SimpleNamespace(looks=tmp_path))["resting"] is False


@pytest.mark.parametrize("sees", [True, False])
def test_felt_far_over_it_by_a_count_that_is_wrong_the_camera_is_asked_before_any_other_press(tmp_path, monkeypatch, sees):
    """Lead 2026-12-29: the count was 5 cm off that day, and a press begun on the platform is let go only 0.2 s later."""
    lift = Lift(tmp_path, high=0.10, floor=0.026)  # said to be 15 cm up
    tapped(monkeypatch, lift)
    monkeypatch.setattr(pp, "LET_GO_S", 0.0)
    first = []

    def over(lift, on_m):
        first.append(len(lift.presses))
        return lift.h - on_m if sees and lift.h - on_m < 0.017 else None

    lowered(monkeypatch, lift, 15.0, on_m=0.03, over=over)
    on_it = [r for r in map(json.loads, lift.path.read_text().splitlines()) if r["duty_e4"][3] and r["current_ma"][3] == 5400]
    assert (0.031 <= lift.h <= 0.0415) if sees else lift.h == 0.026
    assert first and len(on_it) <= (6 if sees else 30)


def _asked(monkeypatch, tmp_path, answers):
    """``over_it`` itself on the camera's answers (over_m, step_m), one a look."""
    a, asked = SimpleNamespace(looks=tmp_path, on_seen=None), []

    async def ask(c, a, face, wait, on_m):
        asked.append(on_m)
        got = answers[len(asked) - 1]
        if got is None:
            raise pp.pg.NoLook("x")
        return {"over_m": got[0], "step_m": got[1]}

    monkeypatch.setattr(pp.pg, "ask", ask)
    c = SimpleNamespace(put=lambda *a, **k: None)
    return [asyncio.run(pp.over_it(c, a, 0.12, None)) for _ in answers], asked


def test_the_floor_alone_says_nothing_of_a_platform_not_seen_yet(tmp_path, monkeypatch):
    """Codex: drawn 12 cm, 9 in truth, the floor alone had the forks 6 mm over it: 36 mm, the pallet hanging."""
    got, asked = _asked(monkeypatch, tmp_path, [(0.006, None), None, (0.030, 0.090), (0.008, None)])
    assert got == [None, None, 0.030, 0.008] and asked == [0.12, 0.12, 0.12, 0.090]  # by the height seen from then on


@pytest.mark.parametrize("real", [0.09, 0.10])
def test_a_platform_lower_than_it_is_drawn_is_gone_down_to(tmp_path, monkeypatch, real):
    lift = Lift(tmp_path, high=0.176, floor=real - 0.004)
    tapped(monkeypatch, lift)
    monkeypatch.setattr(pp, "LET_GO_S", 0.0)
    seen = []

    async def ask(c, a, face, wait, on_m):
        over = lift.h - real
        both = over < 0.030
        seen.append(both)
        return {"over_m": over if both else lift.h - on_m if abs(lift.h - on_m) < 0.03 else None, "step_m": real if both else None}

    over_it = pp.over_it
    monkeypatch.setattr(pp.pg, "ask", ask)
    lowered(monkeypatch, lift, 17.6, on_m=0.12)
    monkeypatch.setattr(pp, "over_it", over_it)
    lift.h, lift.presses = 0.176, []
    asyncio.run(pp.lower(lift, None, SimpleNamespace(repo=str(REPO), runs_dir=str(tmp_path), looks=tmp_path, lift_cm=17.6), on_m=0.12))
    assert real - 0.0041 <= lift.h <= real + 0.0115 and any(seen)


def test_a_current_up_for_one_row_well_before_the_press_ends_is_no_touch(tmp_path, monkeypatch):
    """Codex: 1.3 A in one row 0.2 s before the first press ended had the pallet down, 1 cm in the air."""
    lift = Lift(tmp_path, high=0.10, floor=0.026)
    tapped(monkeypatch, lift)
    row = lift.row
    lift.row = lambda duty, ma: row(duty, 1300 if duty and lift.us == 610_000 else ma)
    lowered(monkeypatch, lift, 10.0, on_m=0.03)
    assert lift.h == pytest.approx(0.026)  # the camera telling nothing: down until it was felt


@pytest.mark.parametrize("resting", [True, False])
def test_a_program_begun_again_brings_the_blades_off_the_platform_before_it_backs_out(high, resting):
    pp.pg.note(high.a, down=True, resting=resting, height_m=0.116, put={**high.put, "there": True})
    high.a.kind = "out"
    high.run()
    assert ("tap" in names(high)) is resting and "lower" not in high.did and names(high).index("back") > (names(high).index("tap") if resting else -1)


@pytest.mark.parametrize("drove, taps", [(0.2, 0), (0.0, 1), (None, 1)])
def test_blades_brought_up_off_the_platform_before_a_cut_are_not_brought_up_twice(tmp_path, monkeypatch, drove, taps):
    """Codex 2026-12-30: 10 mm more, over the hole's room, lifts the pallet again and drags it out."""
    lift = Lift(tmp_path, high=0.036, floor=0.026)
    tapped(monkeypatch, lift)
    monkeypatch.setattr(pp, "LET_GO_S", 0.0)
    monkeypatch.setattr(pp.pg, "lift_drove", lambda *a, **k: drove)

    async def over_it(c, a, on_m, face):
        return None

    monkeypatch.setattr(pp, "over_it", over_it)
    a = SimpleNamespace(repo=str(REPO), lift_cm=10.0, runs_dir=str(tmp_path), looks=tmp_path)
    pp.pg.note(a, resting=True, floating=1)
    asyncio.run(pp.afloat(lift, a, 0.03))
    assert len(lift.taps) == taps and pp.pg.noted(a)["resting"] is False and pp.pg.noted(a)["floating"] is None


def test_a_record_that_stops_while_nothing_is_pressed_ends_nothing(tmp_path, monkeypatch):
    monkeypatch.setattr(pp, "LATE_S", 0.05)
    lift = Lift(tmp_path, high=0.10, floor=0.026)
    tapped(monkeypatch, lift)

    async def over_it(c, a, on_m, face):
        await asyncio.sleep(0.12)  # a look, the board's rows late meanwhile
        c.check()
        return lift.h - on_m if lift.h - on_m < 0.017 else None

    monkeypatch.setattr(pp.s, "run_lift", lift.run_lift)
    monkeypatch.setattr(pp, "over_it", over_it)
    asyncio.run(pp.lower(lift, None, SimpleNamespace(repo=str(REPO), runs_dir=str(tmp_path), looks=tmp_path, lift_cm=10.0), on_m=0.03))
    assert pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"]


def test_frames_that_saw_the_floor_alone_do_not_speak_with_those_that_saw_both():
    """Codex: drawn 10 cm, 9 in truth, two frames of eight saw its top: 16 mm over it was told as 6."""
    both, room = (pp.pl.LENS_DOWN_M + 0.016, True, True, pp.pl.LENS_DOWN_M + 0.106), (pp.pl.LENS_DOWN_M + 0.006, False, True, pp.pl.LENS_DOWN_M + 0.106)
    rows = [{"level": both}] * 2 + [{"level": room}] * 6
    assert pp.pl.over(rows) == pytest.approx(0.016 + pp.pl.BLADES_HANG_M) and pp.pl.step(rows) == pytest.approx(0.090)
    assert pp.pl.over(rows[1:]) == pytest.approx(0.006 + pp.pl.BLADES_HANG_M) and pp.pl.step(rows[1:]) is None


def test_standing_on_it_again_after_the_tap_up_they_go_up_once_more(tmp_path, monkeypatch):
    lift = Lift(tmp_path, high=0.026, floor=0.026)
    tapped(monkeypatch, lift)
    monkeypatch.setattr(pp, "LET_GO_S", 0.0)

    async def hang_free(c, a, on_m, face, floor):
        lift.h = lift.floor
        raise pp.Enough

    monkeypatch.setattr(pp, "hang_free", hang_free)
    a = SimpleNamespace(repo=str(REPO), lift_cm=10.0, runs_dir=str(tmp_path), looks=tmp_path)
    asyncio.run(pp.afloat(lift, a, 0.03))
    assert [w for w, _ in lift.taps] == ["up", "up"] and lift.h > 0.026 and pp.pg.noted(a)["resting"] is False


@pytest.mark.parametrize("mps", [0.062, 0.0705, 0.078])
@pytest.mark.parametrize("drawn, real", [(0.12, 0.09), (0.12, 0.08), (0.05, 0.03)])
def test_a_platform_drawn_too_high_is_come_down_to_until_the_camera_has_it(tmp_path, monkeypatch, mps, drawn, real):
    """HIL 2026-12-30: given up two pieces down, 25 to 35 mm over it and just out of sight, it ended by the current at 1.3 A."""
    high = pp.raised_for_m(T, drawn)
    lift = Lift(tmp_path, high=high, floor=real - 0.004, mps=mps)
    tapped(monkeypatch, lift)

    async def ask(c, a, face, wait, on_m):
        both = abs(lift.h - real) < 0.012 + 0.15 * on_m
        return {"over_m": lift.h - (real if both else on_m), "step_m": real if both else None}

    monkeypatch.setattr(pp.pg, "ask", ask)
    monkeypatch.setattr(pp.s, "run_lift", lift.run_lift)
    a = SimpleNamespace(repo=str(REPO), runs_dir=str(tmp_path), looks=tmp_path, lift_cm=high * 100)
    assert asyncio.run(pp.lower(lift, None, a, on_m=drawn)) is True
    assert 0.001 <= lift.h - real <= 0.0115 and not any(r["current_ma"][3] == 5400 for r in map(json.loads, lift.path.read_text().splitlines()))


def test_a_camera_that_does_not_answer_is_not_waited_for_piece_after_piece(tmp_path, monkeypatch):
    lift, asked = Lift(tmp_path, high=0.10, floor=0.026), []
    tapped(monkeypatch, lift)

    async def ask(*_):
        asked.append(1)
        raise pp.pg.NoLook("x")

    monkeypatch.setattr(pp.pg, "ask", ask)
    monkeypatch.setattr(pp.s, "run_lift", lift.run_lift)
    a = SimpleNamespace(repo=str(REPO), runs_dir=str(tmp_path), looks=tmp_path, lift_cm=10.0)
    assert asyncio.run(pp.lower(lift, None, a, on_m=0.03)) is False
    assert len(asked) == pp.UNANSWERED and lift.h == pytest.approx(0.026)


# ---------------------------------------------------------------- the platform looked at before the forks go up
def as_seen(here, platform_, heading, *, edges=("front", "left", "right"), width=None, aside=0.0):
    """pallet_look.platform's answer from the truck at ``here`` about ``platform_`` as it really is, gone into along ``heading``."""
    x, y, w, depth, across = platform_[:5]
    q = round((heading - w) / (math.pi / 2))
    w, along, across = w + q * math.pi / 2, *((across, depth) if q % 2 else (depth, across))
    fx, fy = x - along / 2 * math.cos(w) - aside * math.sin(w), y - along / 2 * math.sin(w) + aside * math.cos(w)
    c, s, dx, dy = math.cos(here[2]), math.sin(here[2]), fx - here[0], fy - here[1]
    return {"front": [dx * c + dy * s, dy * c - dx * s, w - here[2]], "width_m": width or across, "surface_m": 0.03, "edges": list(edges)}


@pytest.mark.parametrize("turn", [0.0, 90.0, 180.0, -90.0])
def test_the_drawn_platform_is_taken_to_where_it_was_seen(turn):
    here, head = (2.0, 1.0, math.radians(-23.0)), math.radians(-20.0)
    drawn = platform([4.0, 0.3, -20.0], 0.05, 0.03, turn=turn)
    by = (0.05, 0.20, math.radians(-3.5))  # about the map's origin, 4 m away
    real = [*pp.after(by, drawn), *drawn[3:]]
    got, why = pp.off_drawn(drawn, head, here, as_seen(here, real, head))
    assert why is None and pp.after(got, drawn) == pytest.approx(real[:3], abs=1e-9)
    # one side out of the picture: the front's middle seen is not its own
    across = drawn[3] if turn % 180 else drawn[4]
    for edges, aside in ((("front", "left"), 0.05), (("front", "right"), -0.05)):
        got, why = pp.off_drawn(drawn, head, here, as_seen(here, real, head, edges=edges, width=across - 0.10, aside=aside))
        assert why is None and pp.after(got, drawn) == pytest.approx(real[:3], abs=1e-9)


@pytest.mark.parametrize("by, edges, width, off, why", [
    ((0.65, 0.0, 0.0), ("front", "left", "right"), None, 0.0, "far"), ((0.0, 0.0, 27.0), ("front", "left", "right"), None, 0.0, "far"),
    ((0.0, 0.0, 0.0), ("left", "right"), None, 0.0, "edges"), ((0.0, 0.0, 0.0), ("front",), None, 0.0, "edges"),
    ((0.0, 0.0, 0.0), ("front", "left", "right"), 0.46, 0.0, "width"), ((0.0, 0.0, 0.0), ("front", "left", "right"), None, 30.0, "corner_on")])
def test_another_thing_is_not_taken_for_the_platform(by, edges, width, off, why):
    here, head = (2.0, 1.0, 0.0), math.radians(off)
    drawn = platform([4.0, 1.0, 0.0], 0.05, 0.03)
    real = [*pp.after((by[0], by[1], math.radians(by[2])), drawn), *drawn[3:]]
    assert pp.off_drawn(drawn, head, here, as_seen(here, real, head, edges=edges, width=width)) == (None, why)


@pytest.mark.parametrize("by", [(0.30, 0.30, 15.0), (-0.30, 0.30, -15.0), (0.30, -0.30, 0.0), (-0.30, 0.0, 15.0)])
def test_one_marked_as_far_off_as_a_person_may_is_taken_to_where_it_is(by):
    here, drawn = (2.0, 1.0, 0.0), platform([4.0, 1.0, 0.0], 0.05, 0.03)
    c, s = math.cos(math.radians(by[2])), math.sin(math.radians(by[2]))  # turned about its own middle
    real = [drawn[0] + by[0], drawn[1] + by[1], math.radians(by[2]), *drawn[3:]]
    got, why = pp.off_drawn(drawn, 0.0, here, as_seen(here, real, math.atan2(s, c)))
    assert why is None and pp.after(got, drawn) == pytest.approx(real[:3], abs=1e-9)
    near = [real[0] + 0.02, *real[1:]]  # another one is drawn there
    assert pp.off_drawn(drawn, 0.0, here, as_seen(here, real, math.atan2(s, c)), [near]) == (None, "another")


@pytest.mark.parametrize("edges, face, over", [
    (("front", "left", "right"), [3.80, 1.0, 0.0], True), (("front", "left", "right"), [3.40, 1.0, 0.0], False), (("front", "left", "right"), [3.80, 1.36, 0.0], False),
    (("front", "left", "right"), [4.15, 1.0, 0.0], False), (("front", "left"), [3.80, 0.60, 0.0], False), (("front", "left"), [3.80, 1.36, 0.0], False),
    (("left", "right"), [3.40, 1.0, 0.0], False), (("front",), [3.80, 1.0, 0.0], True), (("front",), [3.80, 1.36, 0.0], False)])  # no side seen: no farther than the picture
def test_the_pallets_middle_over_what_was_seen(edges, face, over):
    here, real = (2.0, 1.0, 0.0), [4.0, 1.0, 0.0, 0.60, 0.70, 0.12]
    assert pp.middle_over(as_seen(here, real, 0.0, edges=edges), here, face, 0.60, SH) is over


@pytest.mark.parametrize("deep, over", [(0.25, False), (0.45, True), (None, True)])  # None: its far end is not in the picture
def test_the_pallets_middle_over_what_was_seen_of_its_depth(deep, over):
    here, real = (2.0, 1.0, 0.0), [4.0, 1.0, 0.0, 0.60, 0.70, 0.12]
    seen = as_seen(here, real, 0.0)
    if deep is not None:
        seen["parts"] = [[seen["front"][0] + deep / 2, *seen["front"][1:], deep, 0.70]]
    assert pp.middle_over(seen, here, [3.90, 1.0, 0.0], 0.60, SH) is over


@pytest.mark.parametrize("turn", [0.0, 90.0])
def test_a_place_goes_along_with_its_platform_measured_anew(turn):
    was, at = [2.0, 1.0, 0.0, 0.80, 0.60, 0.03], [1.8, 1.0, 0.0]
    now = [2.3, 1.1, math.radians(10.0 + turn), *((0.60, 0.80) if turn else (0.80, 0.60)), 0.03]
    got = pp.went_along(was, [[6.0, 1.0, 0.0, 0.8, 0.6, 0.03], now], at)
    assert got == pytest.approx([2.3 - 0.2 * math.cos(math.radians(10.0)), 1.1 - 0.2 * math.sin(math.radians(10.0)), 10.0])
    assert pp.went_along(was, [[3.0, 1.0, 0.0, 0.8, 0.6, 0.03]], at) == at == pp.went_along(was, [], at)


def test_a_box_against_the_platform_does_not_move_it():
    """Its front would be read 21 cm nearer, with both sides and the width as drawn (Codex): only how badly it fits tells."""
    here, drawn = (2.0, 1.0, 0.0), platform([4.0, 1.0, 0.0], 0.05, 0.03)
    seen = as_seen(here, [drawn[0] - 0.21, *drawn[1:]], 0.0)
    assert pp.off_drawn(drawn, 0.0, here, {**seen, "misfit": 0.221}) == (None, "misfit")
    assert pp.off_drawn(drawn, 0.0, here, {**seen, "misfit": 0.066})[1] is None  # the worst of the truck's own looks


class Eyes(Console):
    """A console with the camera's program beside it: ``real`` is where the platform stands, None: it does not answer."""

    def __init__(self, looks, real, **f):
        super().__init__(**f)
        self.looks, self.real, self.kept, self.looked, self.other = looks, real, [], 0, False
        self.says, self.id = lambda n: self.real, None  # where it has it in the n-th look (from 1); "none": it sees none, "late": no answer
        self.put = lambda e, **k: self.kept.append((e, k))
        (looks / "live.jpg").write_text("x")

    def check(self):
        q = self.looks / "ask.json"
        if self.real is not None and q.exists():
            asked, here = json.loads(q.read_text()), self.state["goto"]["status"]["pose"]
            self.looked, self.id = self.looked + (asked["id"] != self.id), asked["id"]
            real = self.says(self.looked)
            if real == "late":
                return
            q.unlink()
            got = None if real == "none" else as_seen(here, real, here[2])
            (self.looks / "answer.json").write_text(json.dumps({"id": asked["id"], "ok": got is not None, "platform": got}))


def before(c, drawn, tmp_path, monkeypatch, by_camera=True):
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    c.state["goto"]["localize"] = {"platforms": drawn, **({} if by_camera is None else {"platforms_measured": [by_camera] * len(drawn)})}
    a = there(c, looks=tmp_path)
    return a, pp.pg.noted(a)["put"], dict(c.kept)["platform_look"]


def test_it_is_put_down_where_the_camera_has_the_platform(tmp_path, monkeypatch, capsys):
    drawn = platform(AT, 0.05, 0.12)
    by = (0.02, 0.09, math.radians(3.5))
    at = pp.after((0.0, 0.0, 0.0), (AT[0], AT[1], math.radians(AT[2])))
    c = Eyes(tmp_path, [*pp.after((drawn[0] + by[0] - drawn[0] * math.cos(by[2]) + drawn[1] * math.sin(by[2]),
                                   drawn[1] + by[1] - drawn[0] * math.sin(by[2]) - drawn[1] * math.cos(by[2]), by[2]), drawn), *drawn[3:]])
    a, put, look = before(c, [drawn], tmp_path, monkeypatch)
    assert put["platform"][:3] == pytest.approx(c.real[:3], abs=1e-6) and look["why"] is None and c.looked == 1
    assert math.dist(put["at"][:2], at[:2]) == pytest.approx(0.09, abs=0.03) and put["at"][2] == pytest.approx(AT[2] + 3.5)
    # as far on as the edge is really there, seen along the truck's own way in
    assert -pp.pg.noted(a)["short"]["pose"][0] == pytest.approx(put["at"][1] - (1.0 - math.dist(pp.on_platform([drawn], AT, SH)["before"][:2], AT[:2])), abs=0.03)
    assert "카메라로 본 플랫폼은 그린 자리에서" in capsys.readouterr().out
    assert len([1 for k, _ in c.asked if k == "goto_set"]) == 1


def goals_of(c):
    return [f["goal"] for k, f in c.asked if k == "goto_set"]


@pytest.mark.parametrize("real", ["none", None, "gone"])
def test_one_the_camera_measured_and_does_not_see_now_is_put_down_on_where_it_is_drawn(tmp_path, monkeypatch, real):
    monkeypatch.setattr(pp, "LOOK_S", 0.3)
    drawn = platform(AT, 0.05, 0.12)
    c = Eyes(tmp_path, None if real == "gone" else real)
    if real == "gone":
        (tmp_path / "live.jpg").unlink()
    a, put, look = before(c, [drawn], tmp_path, monkeypatch)
    assert put["platform"] == pytest.approx(drawn) and put["at"] == pytest.approx(pp.on_platform([drawn], AT, SH)["at"])
    assert look["moved"] is None and look["why"] == ("not_seen" if real == "none" else "no_answer") and not (tmp_path / "ask.json").exists()
    goals = goals_of(c)  # a camera that answers is asked again, from farther back too; one that does not is not
    assert len(goals) == (2 if real == "none" else 1) and c.looked == (2 * pp.LOOKS if real == "none" else 0)
    assert real != "none" or math.dist(*goals) == pytest.approx(pp.AGAIN_BACK_M)


@pytest.mark.parametrize("by_camera", [False, None])  # None: a console or a map from before says nothing
@pytest.mark.parametrize("real", ["none", "gone"])
def test_one_drawn_by_hand_and_not_seen_is_asked_about_once(tmp_path, monkeypatch, real, by_camera):
    drawn = platform(AT, 0.05, 0.12)
    c = Eyes(tmp_path, None if real == "gone" else real)
    if real == "gone":
        (tmp_path / "live.jpg").unlink()
    with pytest.raises(pp.End, match="손으로 그린 플랫폼이 카메라에 안 보임"):
        before(c, [drawn], tmp_path, monkeypatch, by_camera)
    assert "short" not in pp.pg.noted(SimpleNamespace(looks=tmp_path))  # nothing of the way in is told to the next step
    c = Eyes(tmp_path, None if real == "gone" else real)  # the person went on
    _, put, _ = before(c, [drawn], tmp_path, monkeypatch, by_camera)
    assert put["platform"] == pytest.approx(drawn) and len(goals_of(c)) == 1
    with pytest.raises(pp.End):  # the next pallet: asked anew
        before(Eyes(tmp_path, "none"), [drawn], tmp_path, monkeypatch, by_camera)


@pytest.mark.parametrize("by_camera", [True, False])
def test_something_else_seen_there_is_not_taken_for_it_and_the_pallet_not_let_down_beside_it(tmp_path, monkeypatch, by_camera):
    drawn = platform(AT, 0.05, 0.12)
    with pytest.raises(pp.End, match="카메라에 보이는 것이 지도의 플랫폼과 다름"):
        before(Eyes(tmp_path, platform([4.0, 1.9, 90.0], 0.05, 0.12)), [drawn], tmp_path, monkeypatch, by_camera)
    narrow = platform(AT, 0.05, 0.12, width=0.50)  # as wide as no platform is drawn, but under the pallet's middle
    _, put, look = before(Eyes(tmp_path, narrow), [drawn], tmp_path, monkeypatch, by_camera)
    assert look["why"] == "width" and put["platform"] == pytest.approx(drawn)


def test_a_look_that_shows_nothing_takes_nothing_back_of_what_was_seen(tmp_path, monkeypatch):
    """Seen not under the pallet's middle from the first stand, nothing from 30 cm farther back: judged by where the truck stood then."""
    drawn = platform(AT, 0.05, 0.12)
    c = Eyes(tmp_path, platform([4.0, 1.9, 90.0], 0.05, 0.12))
    c.says = lambda n: c.real if n <= pp.LOOKS else "none"
    with pytest.raises(pp.End, match="카메라에 보이는 것이 지도의 플랫폼과 다름"):
        before(c, [drawn], tmp_path, monkeypatch)
    assert c.looked == 2 * pp.LOOKS


def test_gone_on_with_after_it_was_lined_up_anew_and_then_not_made_out(tmp_path, monkeypatch):
    """Asked about the platform as it is on the map, not as it was seen that time: some mm apart the next time, the same question came again."""
    monkeypatch.setattr(pp, "RESTANDS", 1)
    drawn = platform(AT, 0.05, 0.12)
    for k, tells in enumerate(("other", "mm")):
        c = Eyes(tmp_path, [drawn[0] + 0.30 + 0.004 * k, *drawn[1:]])
        c.says = lambda n, c=c: c.real if n == 1 else platform([4.0, 1.9, 90.0], 0.05, 0.12)  # from the second stand on
        if tells == "other":
            with pytest.raises(pp.End):
                before(c, [drawn], tmp_path, monkeypatch, False)
        else:
            before(c, [drawn], tmp_path, monkeypatch, False)
        assert len(goals_of(c)) == 2


def test_gone_on_with_from_another_screen_after_the_platform_was_measured_anew(tmp_path, monkeypatch):
    """The page that measured it was closed: the place on it is told as it was, off the platform as it is on the map now, which is no floor (Codex)."""
    drawn = platform(AT, 0.05, 0.12)
    with pytest.raises(pp.End, match="손으로 그린 플랫폼이 카메라에 안 보임"):
        before(Eyes(tmp_path, "none"), [drawn], tmp_path, monkeypatch, False)
    now = [drawn[0], drawn[1] + 0.45, *drawn[2:]]
    assert pp.pg.stands_on([now], AT, SH) is None
    _, put, _ = before(Eyes(tmp_path, now), [now], tmp_path, monkeypatch)
    assert put["platform"] == pytest.approx(now) and put["at"][1] == pytest.approx(pp.on_platform([drawn], AT, SH)["at"][1] + 0.45, abs=1e-3)


@pytest.mark.parametrize("placed", [True, False])
def test_a_step_back_that_does_not_get_there_is_done_without(tmp_path, monkeypatch, placed):
    """It is for one more look: what it was for is told from where the truck stands; not where its place is lost."""
    drawn, real, tries = platform(AT, 0.05, 0.12), pp.pg.goto, []

    async def goto(c, a, *more):
        tries.append(pp.pg.WAY_S)
        if len(tries) == 2:
            c.state["goto"]["localize"].update(status="accepted" if placed else "lost", pose=c.state["goto"]["status"]["pose"])
            raise pp.pg.NotThere("이동이 도착으로 끝나지 않음")
        return await real(c, a, *more)

    monkeypatch.setattr(pp.pg, "goto", goto)
    way_s = pp.pg.WAY_S
    if placed:
        _, put, _ = before(Eyes(tmp_path, "none"), [drawn], tmp_path, monkeypatch)
        assert put["platform"] == pytest.approx(drawn)
    else:
        with pytest.raises(pp.pg.NotThere):
            before(Eyes(tmp_path, "none"), [drawn], tmp_path, monkeypatch)
    assert tries == [way_s, pp.BACK_TRY_S] and pp.pg.WAY_S == way_s


@pytest.mark.parametrize("late", [0.0, 0.09])
def test_a_step_back_given_up_part_way_is_reckoned_with_though_the_map_told_it_late(tmp_path, monkeypatch, late):
    """9 cm back and no farther, the map's place still of before it: taken as it was told, the way on fell 9 cm short and the pallet was let
    down over the edge (Codex 2027-01-01)."""
    drawn, real, tries = platform(AT, 0.05, 0.12), pp.pg.goto, []

    async def goto(c, a, *more):
        tries.append(1)
        if len(tries) == 2:
            x, y, w = c.state["goto"]["status"]["pose"]
            back = lambda m: [x - m * math.cos(w), y - m * math.sin(w), w]  # noqa: E731
            c.state["goto"]["localize"].update(status="accepted", pose=back(0.09 - late), wheel=[0.09 - late, 0.0, math.pi, 0.0])
            c.state["odom_wheel"] = {"x_m": 0.09, "y_m": 0.0, "yaw_rad": math.pi, "restarts": 0}  # its own frame: the other way round
            raise pp.pg.NotThere("이동이 도착으로 끝나지 않음")
        return await real(c, a, *more)

    monkeypatch.setattr(pp.pg, "goto", goto)
    c = Eyes(tmp_path, "none")
    c.state["odom_wheel"] = {}
    a, _, _ = before(c, [drawn], tmp_path, monkeypatch)
    first = next(k["pose"] for e, k in c.kept if e == "platform_look")
    last = next(k["pose"] for e, k in reversed(c.kept) if e == "place")
    assert math.dist(first[:2], last[:2]) == pytest.approx(0.09, abs=1e-6)


@pytest.mark.parametrize("gone", [1, 2])
def test_a_camera_that_does_not_answer_at_first_is_asked_again_before_a_hand_drawn_one_is_asked_about(tmp_path, monkeypatch, gone):
    monkeypatch.setattr(pp, "LOOK_S", 0.3)
    monkeypatch.setattr(pp, "CAMERA_AGAIN_S", 0.05)
    drawn = platform(AT, 0.05, 0.12)
    c = Eyes(tmp_path, [drawn[0] - 0.02, *drawn[1:]])
    c.says = lambda n: "late" if n <= gone else c.real
    _, put, _ = before(c, [drawn], tmp_path, monkeypatch, False)
    assert put["platform"][:3] == pytest.approx(c.real[:3], abs=1e-6) and len(goals_of(c)) == 1


@pytest.mark.parametrize("blind, drives", [(1, 1), (pp.LOOKS, 2)])
def test_one_not_seen_at_first_is_looked_at_again_and_then_from_farther_back(tmp_path, monkeypatch, blind, drives):
    drawn = platform(AT, 0.05, 0.12)
    c = Eyes(tmp_path, [drawn[0] - 0.02, *drawn[1:]])
    c.says = lambda n: "none" if n <= blind else c.real
    _, put, look = before(c, [drawn], tmp_path, monkeypatch, False)
    assert put["platform"][:3] == pytest.approx(c.real[:3], abs=1e-6) and c.looked == blind + 1 and len(goals_of(c)) == drives


@pytest.mark.parametrize("by", [(0.0, 0.0, -15.0), (-0.15, 0.15, -15.0), (0.30, 0.30, 15.0), (-0.30, -0.30, 15.0)])
def test_lined_up_anew_where_the_trucks_corner_would_stop_it_short(tmp_path, monkeypatch, by):
    """HIL 2027-01-01: 15 deg turned to it, the truck's corner comes to the edge with the pallet 5 to 10 cm over the other one; that was not
    reckoned with before, and a person was asked at the end of the way in."""
    drawn = platform(AT, 0.05, 0.12, width=0.70)
    c = Eyes(tmp_path, [*pp.after(drawn[:3], (by[0], by[1], math.radians(by[2]))), *drawn[3:]])
    a, put, _ = before(c, [drawn], tmp_path, monkeypatch)
    left = -pp.pg.noted(a)["short"]["pose"][0]
    assert put["platform"][:3] == pytest.approx(c.real[:3], abs=1e-6) and len(goals_of(c)) == 2
    assert pp.outside_m(c.real, pp.straight_on(a.placed, left), SH) <= pp.OUTSIDE_M


def test_it_stands_once_more_only_where_the_pallet_would_hang_over(tmp_path, monkeypatch):
    drawn = platform(AT, 0.05, 0.12, width=0.55)
    for aside, drives in ((0.05, 1), (0.20, 2)):
        c = Eyes(tmp_path, [drawn[0] - aside, *drawn[1:]])
        a, put, look = before(c, [drawn], tmp_path, monkeypatch)
        goals = [f for k, f in c.asked if k == "goto_set"]
        assert len(goals) == drives == c.looked and put["platform"][0] == pytest.approx(drawn[0] - aside, abs=1e-6)
        assert goals[-1]["goal"][0] == pytest.approx(4.0 - (aside if drives == 2 else 0.0), abs=1e-3)
        assert look["moved"][0] == pytest.approx(0.0 if drives == 2 else -aside, abs=1e-6)


class Crooked(Eyes):
    """Its second arrival, from farther back, is ``turn`` deg off and ``m`` beside; the ones after it are ``then``."""

    def __init__(self, *args, turn=-4.0, m=0.03, then=None, **f):
        super().__init__(*args, **f)
        self.second, self.then = (m, 0.0, math.radians(turn)), then

    async def must(self, kind, **f):
        if kind == "goto_set":
            n = len(goals_of(self)) + 1
            at = self.state["goto"]["status"]["pose"] if n > 1 else [0.0, 0.0, 0.0]
            self.state["goto"]["localize"].update(status="accepted", pose=list(at))  # where it stands is known all along
            self.at = self.second if n == 2 or n > 2 and self.then is None else (0.0, 0.0, 0.0)
        return await super().must(kind, **f)


def test_turned_by_the_look_from_farther_back_it_stands_before_the_platform_once_more(tmp_path, monkeypatch, capsys):
    """Mock 2027-01-01: 4 deg off after the 0.3 m back, and straight in from there the pallet lay 9 to 16 cm beside its place, 5 cm over the edge."""
    c = Crooked(tmp_path, "none", then="straight")
    a, put, look = before(c, [platform(AT, 0.05, 0.12)], tmp_path, monkeypatch)
    goals = goals_of(c)
    assert len(goals) == 3 and goals[2] == pytest.approx(goals[0], abs=1e-6) and math.dist(goals[1], goals[0]) == pytest.approx(pp.AGAIN_BACK_M, abs=1e-6)
    assert a.placed[0] == pytest.approx(AT[0], abs=0.002) and a.placed[2] == pytest.approx(AT[2], abs=0.1)
    assert "cm 옆에 놓여서" in capsys.readouterr().out and dict(c.kept)["platform_restand"]["over"] is False


def test_a_little_off_it_goes_straight_in(tmp_path, monkeypatch):
    c = Crooked(tmp_path, "none", turn=-1.5, m=0.01)
    before(c, [platform(AT, 0.05, 0.12)], tmp_path, monkeypatch)
    assert len(goals_of(c)) == 2


@pytest.mark.parametrize("turn, anew", [(-4.0, 1), (-7.0, pp.RESTANDS)])
def test_it_stands_anew_twice_at_most_and_not_where_it_would_not_move(tmp_path, monkeypatch, turn, anew):
    """Within 0.10 m and 6 deg of where it is sent the truck has arrived already (Codex q137)."""
    c = Crooked(tmp_path, "none", turn=turn)
    a, _, _ = before(c, [platform(AT, 0.05, 0.12)], tmp_path, monkeypatch)
    assert len(goals_of(c)) == 2 + anew and pp.pg.noted(a)["short"] is not None


def test_held_up_on_the_way_to_stand_anew_and_more_askew_than_before_it_stands_there_first(tmp_path, monkeypatch, capsys):
    """15 deg off half the way there: straight in from that the pallet hung 25 cm over the edge (Codex q137)."""
    monkeypatch.setattr(pp, "BACK_TRY_S", 0.0)

    class HeldUp(Crooked):
        async def must(self, kind, **f):
            r = await super().must(kind, **f)
            if kind == "lease_release" and self.state["goto"]["ended"]["end"] == "failed":
                x, y, w = pp.standing(AT, SH)
                self.state["goto"]["localize"].update(status="accepted", pose=[x, y - 0.15, w + math.radians(15.0)])
            return r

    c = HeldUp(tmp_path, "none", then="straight")
    c.ends = [("arrived", None), ("arrived", None), ("failed", "way_blocked"), ("failed", "way_blocked")]
    a, _, _ = before(c, [platform(AT, 0.05, 0.12)], tmp_path, monkeypatch)
    assert a.placed[2] == pytest.approx(AT[2], abs=0.1) and pp.pg.noted(a)["short"] is not None
    assert "그 자리에 다시 섭니다" in capsys.readouterr().out


def test_over_the_edge_of_a_platform_not_seen_it_goes_in_where_there_is_no_way_to_stand_anew(tmp_path, monkeypatch):
    """4 cm over, which nobody is asked about: until then it went straight in without trying to stand anew (Codex q137)."""
    monkeypatch.setattr(pp, "BACK_TRY_S", 0.0)
    drawn = platform(AT, 0.05, 0.12, width=0.60)
    c = Crooked(tmp_path, "none", turn=0.0, m=0.11)
    c.ends = [("arrived", None), ("arrived", None), *[("failed", "no_path")] * 20]
    a, _, _ = before(c, [drawn], tmp_path, monkeypatch)
    assert dict(c.kept)["platform_restand"]["over"] is True and pp.pg.noted(a)["short"] is not None


def test_what_the_camera_gave_holds_when_it_shows_nothing_the_next_time(tmp_path, monkeypatch, capsys):
    """A platform seen in part and taken for the drawn one: after standing anew an empty picture had a person asked about it (Codex q137)."""
    monkeypatch.setattr(pp, "middle_over", lambda *_: False)
    drawn = platform(AT, 0.05, 0.12)
    c = Crooked(tmp_path, [drawn[0] - 0.12, *drawn[1:]], then="straight")
    c.says = lambda n: c.real if n == 1 else "none"
    a, put, _ = before(c, [drawn], tmp_path, monkeypatch)
    assert len(goals_of(c)) == 2 and put["platform"][0] == pytest.approx(drawn[0] - 0.12, abs=1e-6)
    assert "앞서 카메라로 맞춘 자리에" in capsys.readouterr().out


@pytest.mark.parametrize("reason", ["no_path", "way_blocked", "no_progress"])
def test_a_way_to_stand_anew_that_ends_leaves_the_pallet_to_be_put_down_from_there(tmp_path, monkeypatch, capsys, reason):
    monkeypatch.setattr(pp, "BACK_TRY_S", 0.0)
    c = Crooked(tmp_path, "none")
    c.ends = [("arrived", None), ("arrived", None), *[("failed", reason)] * 20]
    a, _, _ = before(c, [platform(AT, 0.05, 0.12)], tmp_path, monkeypatch)
    assert pp.pg.noted(a)["short"] is not None and "선 자리에서 이어 갑니다" in capsys.readouterr().out


@pytest.mark.parametrize("snap", ["asks", "no_spot"])
def test_no_room_to_stand_once_more_goes_on_from_where_it_stands(tmp_path, monkeypatch, capsys, snap):
    drawn = platform(AT, 0.05, 0.12, width=0.55)

    class Full(Eyes):
        async def must(self, kind, **f):
            if kind == "goto_set" and self.looked:
                self.snap_by = (0.4, 0.1, 0.0) if snap == "asks" else None
            r = await super().must(kind, **f)
            if kind == "goto_set" and self.looked and snap == "no_spot":
                self.state["goto"]["snap"]["reason"] = "no_spot"
            return r

    c = Full(tmp_path, [drawn[0] - 0.20, *drawn[1:]])
    a, put, look = before(c, [drawn], tmp_path, monkeypatch)
    assert look["why"] is None and put["platform"][0] == pytest.approx(drawn[0] - 0.20, abs=1e-6) and c.looked == 1
    assert a.placed[0] == pytest.approx(AT[0], abs=0.002) and pp.pg.noted(a)["short"] is not None
    assert "선 자리에서 이어 갑니다" in capsys.readouterr().out and c.must.__func__ is Full.must


@pytest.mark.parametrize("high", [None, 0.12])
@pytest.mark.parametrize("kept", [(-1.0, 0.03, math.radians(4.0)), (-1.015, -0.02, math.radians(-3.0)), (-1.015, 0.0, 0.0)])
def test_the_truck_stands_so_that_a_pallet_turned_on_the_forks_goes_down_as_marked(tmp_path, monkeypatch, kept, high):
    """Aimed at from near, the forks go in 3 to 5 deg off (mock 2026-12-30): what the last look had is made up for as it is put down."""
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    pp.pg.note(SimpleNamespace(looks=tmp_path), pose=list(kept))
    c = Console()
    c.state["goto"]["localize"] = {**(c.state["goto"].get("localize") or {}), "platforms": [platform(AT, 0.05, high)] if high else [], "platforms_measured": [True]}
    there(c, looks=tmp_path)
    f = next(f for k, f in c.asked if k == "goto_set")
    put, w = pp.pg.noted(SimpleNamespace(looks=tmp_path))["put"], math.radians(AT[2])
    assert f["yaw"] == pytest.approx(w + kept[2])
    on = math.dist(put["before"][:2], put["at"][:2]) if high else 0.0  # straight on from there, along the truck's own heading
    truck = (f["goal"][0] + on * math.cos(f["yaw"]), f["goal"][1] + on * math.sin(f["yaw"]), f["yaw"])
    turn = truck[2] - kept[2]
    face = [truck[0] - kept[0] * math.cos(turn) + kept[1] * math.sin(turn), truck[1] - kept[0] * math.sin(turn) - kept[1] * math.cos(turn)]
    assert face == pytest.approx((put["at"] if high else AT)[:2], abs=1e-6) and turn == pytest.approx(w)


def test_a_truck_turned_to_the_platform_keeps_its_corner_off_it():
    ahead = SH.axle_tip - SH.insert
    drawn = [platform(AT, 0.16, 0.12)]
    deep = [0.16 - math.dist(pp.on_platform(drawn, AT, SH, (-ahead, 0.0, math.radians(deg)))["at"][:2], AT[:2]) for deg in (0.0, 4.0, -4.0)]
    assert deep[0] - deep[1] == pytest.approx(pp.HALF_M * math.sin(math.radians(4.0)), abs=0.002) and deep[1] == pytest.approx(deep[2])


@pytest.mark.parametrize("deg", [-5.0, 0.0, 5.0])
@pytest.mark.parametrize("off", [(0.0, 0.0, 0.0), (0.0, 0.05, math.radians(4.0))])
def test_the_truck_stops_with_its_corner_off_a_platform_seen_turned(tmp_path, monkeypatch, deg, off):
    """Codex 2026-12-30: the truck stands by the drawn platform, 4 deg turned to it with the pallet, and the camera has it 5 deg turned the other
    way: the corner would be 1 cm in it."""
    kept, at = (-1.015, -0.080, math.radians(4.0)), [0.04, 0.0, 0.0]
    drawn = [0.30, 0.0, 0.0, 0.60, 0.80, 0.12]
    w = math.radians(deg)
    real = [0.30 * math.cos(w), 0.30 * math.sin(w), w, *drawn[3:]]
    pp.pg.note(SimpleNamespace(looks=tmp_path), pose=list(kept))
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    c = Eyes(tmp_path, real, at=off)
    c.state["goto"]["localize"] = {"platforms": [drawn]}
    a = there(c, looks=tmp_path, at=at)
    here, left = dict(c.kept)["place"]["pose"], -pp.pg.noted(a)["short"]["pose"][0]
    end = pp.after(here, (left, 0.0, 0.0))
    front = [pp.after(end, (SH.axle_tip - pp.BLADE_M, y, 0.0)) for y in np.linspace(-pp.HALF_M, pp.HALF_M, 73)]
    off_m = min(-(p[0] * math.cos(w) + p[1] * math.sin(w)) for p in front if abs(p[1] * math.cos(w) - p[0] * math.sin(w)) < 0.40)
    assert pp.BODY_M - 0.002 < off_m < 0.06
    assert pp.outside_m(real, pp.straight_on(a.placed, left, turn=kept[2]), SH) <= pp.OUTSIDE_M


@pytest.mark.parametrize("why", ["no_spot", "asks"])
def test_where_a_turned_truck_has_no_room_it_stands_straight_as_before(tmp_path, monkeypatch, why):
    """Codex 2026-12-30: a way 1.20 m wide takes the loaded truck straight, asked before the pick, and not 4 deg turned."""
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    kept = (-1.015, 0.01, math.radians(4.0))
    pp.pg.note(SimpleNamespace(looks=tmp_path), pose=list(kept))

    class Narrow(Console):
        async def must(self, kind, **f):
            r = await super().must(kind, **f)
            if kind == "goto_set" and not f.get("confirm") and abs(f["yaw"] - math.radians(AT[2])) > 0.01:
                self.state["goto"]["snap"].update(dict(pose=None, reason="no_spot") if why == "no_spot" else dict(confirm=True))
            return r

    c = Narrow()
    a = there(c, looks=tmp_path)
    goals = [f for k, f in c.asked if k == "goto_set"]
    assert [round(math.degrees(f["yaw"])) for f in goals] == [94, 90] and goals[1]["goal"] == pytest.approx(pp.standing(AT, SH)[:2])
    assert a.placed[2] == pytest.approx(86.0) and pp.pg.on_forks(a) == pytest.approx(kept)  # where it truly comes to lie
