"""tools/hwday/pallet_go.py: a pallet on a platform drawn on the map: the forks up to it by the camera, and off it again."""
import asyncio
import contextlib
import json
import math
import time
from types import SimpleNamespace

import pytest

from forklift_core.plant.lift_timed import load_lift_timed
from test_hwday_pallet_go import REPO, Console, go, pg, there  # noqa: F401

T = load_lift_timed(REPO / "config/real/lift_timed.yaml")


@pytest.mark.parametrize("platform, high, lip", [
    ([0.2, 0.0, 0.0, 0.6, 0.8, 0.12], 0.12, 0.10), ([0.2, 0.0, math.pi / 2, 0.8, 0.6, 0.12], 0.12, 0.10), ([0.2, 0.0, math.pi, 0.4, 0.8, 0.05], 0.05, 0.0),
    ([1.0, 0.0, 0.0, 0.6, 0.8, 0.12], None, None), ([0.2, 0.0, 0.0, 0.6, 0.8, 0.0], None, None)])
@pytest.mark.parametrize("at", [(0.0, 0.0, 0.0), (3.0, -2.0, 130.0)])
def test_which_platform_a_pallet_stands_on(go, platform, high, lip, at):  # noqa: F811
    x, y, w = at[0], at[1], math.radians(at[2])
    p = [x + platform[0] * math.cos(w) - platform[1] * math.sin(w), y + platform[0] * math.sin(w) + platform[1] * math.cos(w), platform[2] + w, *platform[3:]]
    got = pg.stands_on([[50.0, 0.0, 0.0, 1.0, 1.0, 0.2], p], at, go.shape)
    assert (got is None) == (high is None) and (got is None or got[1:] == pytest.approx((high, lip), abs=1e-9))


@pytest.mark.parametrize("turn, want", [(0.0, 0.10 + 0.295), (20.0, None), (90.0, 0.2 + 0.4 + 0.295 / 2 - 0.05)])
def test_how_far_back_until_no_corner_is_over_the_platform(go, turn, want):  # noqa: F811
    """The platform 0.6 deep along the way in, its edge 0.1 before the face, 0.8 wide; ``turn``: the pallet's way against it."""
    platform, far = [0.2, 0.0, math.radians(turn), 0.6, 0.8, 0.12], pg.way_off([0.2, 0.0, math.radians(turn), 0.6, 0.8, 0.12], (0.0, 0.0, 0.0), go.shape)
    s = go.shape
    for deg in range(-8, 9):  # no corner over it any more, whichever way the pallet stands
        w = math.radians(deg)
        for u in (0.0, s.depth / 2, s.depth):
            for v in (-s.width / 2, 0.0, s.width / 2):
                x, y = (u - far) * math.cos(w) - v * math.sin(w), (u - far) * math.sin(w) + v * math.cos(w)
                dx, dy, c, q = x - platform[0], y, math.cos(platform[2]), math.sin(platform[2])
                assert abs(dx * c + dy * q) > 0.3 - 0.012 or abs(dy * c - dx * q) > 0.4 - 0.012, (deg, u, v)
    if turn == 0.0:
        assert want < far < want + 0.08
    assert far < 1.0


class Lift:
    """The forks' true height, moved by the presses ``fast`` times as fast as the table says; the looks as the camera's. The
    platform is ``off`` higher than drawn. ``cut``: the first press ends after that share of it, and the program with it.
    ``dead``: what goes by of a tap before the forks move. ``jam``: they go no higher than that, the motor held there at 5 A;
    ``back``: so far (m) behind where it stood the camera begins to see the platform."""

    def __init__(self, go, monkeypatch, on, *, high=0.0, fast=1.0, blind=0, unseen=False, off=0.0, cut=None, dead=0.08, jam=None, back=0.0):  # noqa: F811
        self.dead, self.jam, self.back, self.shifts = dead, jam, back, []
        self.high, self.on, self.fast, self.blind, self.unseen, self.cut = high, on + off, fast, blind, unseen, cut
        self.taps, self.looks, self.pressed = [], [], 0.0
        self.floor = None  # what the look for the platform tells of the forks' height over the room's floor
        go.on_m = on
        go.a.on_cm, go.a.lift_cm = on * 100.0, 10.0
        go.c.state = {"battery": {"v": None}}
        monkeypatch.setattr(pg, "tap", self.tap)
        monkeypatch.setattr(pg, "ask", self.ask)
        monkeypatch.setattr(pg.s, "run_lift", self.run_lift)
        monkeypatch.setattr(pg, "lift_ma", self.lift_ma)
        monkeypatch.setattr(go, "shift", self.shift)
        monkeypatch.setattr(pg, "boot", lambda a: 1)
        go.a.kind = "raise"
        self.go = go

    async def shift(self, m, k=0.0):
        self.shifts.append(m)
        return True

    async def lift_ma(self, c, a):
        return 1200 if self.jam is None or self.high < self.jam else self.held_ma

    held_ma = 5000

    def moved(self, way, s):
        if way == "up" and self.high <= 0.0:
            s -= T.floor_delay_s
        self.high = min(T.top_m, max(0.0, self.high + (s * T.up_mps if way == "up" else -s * T.down_mps) * self.fast))
        self.high = self.high if self.jam is None else min(self.jam, self.high)

    async def run_lift(self, c, st, way, seconds):
        share, self.cut = self.cut or 1.0, None
        self.pressed += seconds * share
        self.moved(way, seconds * share)
        c.press, c.cut = (0, 0, seconds * share), None
        if share < 1.0:
            raise pg.End("cut")

    async def tap(self, c, a, way, m, more_s=0.0):
        self.taps.append((way, m))
        self.moved(way, max(0.0, m / (T.up_mps if way == "up" else T.down_mps) + more_s - self.dead))

    async def ask(self, c, a, expect, wait, on_m=0.0, n=None, taken=None):
        self.looks.append(on_m)
        if self.blind:
            self.blind -= 1
            raise pg.NoLook("x")
        if not on_m:  # the floor's own reader finds it within 12 cm of where the camera hangs with the forks down
            return {"lens_m": pg.pl.LENS_DOWN_M + self.high if self.high < 0.12 else None}
        over = self.high - self.on
        seen = abs(over) < min(0.04, 0.012 + 0.15 * on_m) and abs(self.on - on_m) <= 0.025 and not self.unseen and -sum(self.shifts) >= self.back
        return {"over_m": over if seen else None, "step_m": self.on if seen else None, **({"floor_m": self.floor(self.high)} if self.floor else {})}


@pytest.mark.parametrize("on", [0.04, 0.10, 0.18])
@pytest.mark.parametrize("fast", [0.85, 1.0, 1.15])
@pytest.mark.parametrize("high, blind", [(0.0, 0), (0.0, 2), (0.05, 0)])
def test_the_forks_come_to_the_platform_by_time_and_then_by_the_camera(go, monkeypatch, on, fast, high, blind):  # noqa: F811
    lift = Lift(go, monkeypatch, on, high=high, fast=fast, blind=blind)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert pg.OVER_GOES_M[0] - 1e-9 <= lift.high - on <= pg.OVER_GOES_M[1] + 1e-9 and len(lift.taps) <= 2


@pytest.mark.parametrize("told, before", [(lambda high: high, 1), (lambda high: None, 2), (lambda high: 0.05, 2)])
def test_forks_told_to_be_down_by_the_look_for_the_platform_are_not_looked_at_again(go, monkeypatch, told, before):  # noqa: F811
    """That look tells it, not, or has them off the floor though nothing raised them: the last two are looked at again, as before."""
    lift = Lift(go, monkeypatch, 0.10)
    lift.floor, at, press = told, [], pg.s.run_lift

    async def pressed(*a):
        at.append(len(lift.looks))
        await press(*a)

    monkeypatch.setattr(pg.s, "run_lift", pressed)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert at[0] == before and lift.looks[:before] == [0.10, 0.0][:before]
    assert pg.OVER_GOES_M[0] - 1e-9 <= lift.high - 0.10 <= pg.OVER_GOES_M[1] + 1e-9


@pytest.mark.parametrize("lost", [False, True])
def test_forks_up_already_are_not_raised_again_by_one_look_that_has_them_down(go, monkeypatch, lost):  # noqa: F811
    """Tapped towards it, or the record of a raise lost, and then the platform's top taken for the floor by one look for it (Codex 2027-01-01)."""
    lift = Lift(go, monkeypatch, 0.10, high=0.102 if lost else 0.085)
    ask = lift.ask

    async def seen(c, a, expect, wait, on_m=0.0):
        g = await ask(c, a, expect, wait, on_m)
        return {"over_m": None, "floor_m": 0.006} if on_m and len([x for x in lift.looks if x]) == (1 if lost else 2) else g

    monkeypatch.setattr(pg, "ask", seen)
    if lost:
        pg.note(go.a, stage="raise", left_s=2.0, press=[1, 2])
        monkeypatch.setattr(pg, "lift_drove", lambda *a, **k: None)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert pg.OVER_GOES_M[0] - 1e-9 <= lift.high - 0.10 <= pg.OVER_GOES_M[1] + 1e-9 and lift.pressed < 0.5


@pytest.mark.parametrize("on", [0.03, 0.12])
@pytest.mark.parametrize("fast", [0.85, 1.0, 1.15])
@pytest.mark.parametrize("dead", [0.05, 0.06, 0.08, 0.10, 0.12])
@pytest.mark.parametrize("over", [-0.012, -0.004, 0.0002, 0.0014, 0.014])
def test_what_goes_by_of_a_tap_before_the_forks_move_is_learnt(go, monkeypatch, on, fast, dead, over):  # noqa: F811
    """Truck 2026-12-29: +0.2 -> 0.6 -> 1.5 -> 0.7 -> 2.4 mm by taps for 4 to 6 mm each. The most a tap may lose is made up for by
    the third."""
    lift = Lift(go, monkeypatch, on, high=on + over, fast=fast, dead=dead)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    least, most = pg.OVER_GOES_M
    assert least - 1e-9 <= lift.high - on <= most + 1e-9 and 1 <= len(lift.taps) <= 2


@pytest.mark.parametrize("over, taps", [(0.0020, 0), (0.0015, 1), (0.0101, 1), (0.0104, 1), (0.0118, 2), (0.0005, 2)])
def test_a_height_they_go_in_at_is_tapped_for_once_and_then_gone_in_with(go, monkeypatch, over, taps):  # noqa: F811
    """Truck 2026-12-29 22:15: +10.0 to +10.4 mm, eleven taps down of 0.06 s that moved nothing. Here none of them ever does."""
    lift = Lift(go, monkeypatch, 0.03, high=0.03 + over, dead=9.0)
    if taps < 2:
        asyncio.run(pg.raise_to(go.c, None, go.a, go))
        assert len(lift.taps) == taps
    else:  # neither do the blades go in there: tapped on, as before
        with contextlib.suppress(pg.End):
            asyncio.run(pg.raise_to(go.c, None, go.a, go))
        assert len(lift.taps) > 2


@pytest.mark.parametrize("dead", [0.06, 0.09, 0.12])
def test_a_camera_a_millimetre_off_either_way_does_not_keep_the_forks_going_up_and_down(go, monkeypatch, dead):  # noqa: F811
    import random

    for seed in range(40):
        lift, rng = Lift(go, monkeypatch, 0.03, high=0.0302, dead=dead), random.Random(seed)
        go.a.tap_dead, go.a.tapped, seen = {}, None, lift.ask

        async def ask(c, a, expect, wait, on_m=0.0, seen=seen, rng=rng):
            g = await seen(c, a, expect, wait, on_m)
            return {**g, "over_m": g["over_m"] + rng.uniform(-0.001, 0.001)} if g.get("over_m") is not None else g

        monkeypatch.setattr(pg, "ask", ask)
        asyncio.run(pg.raise_to(go.c, None, go.a, go))
        assert 0.0 < lift.high - 0.03 < 0.0125 and len(lift.taps) <= 2, (seed, lift.taps)


def test_what_one_way_loses_says_nothing_of_the_other_and_a_long_tap_nothing_at_all(go, monkeypatch):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.12, high=0.12, dead=0.12)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    lift.high = 0.12 - 0.0005  # one more look: what the tap before it lost is told there
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert go.a.tap_dead["up"] == pytest.approx(0.12, abs=0.012) and "down" not in go.a.tap_dead
    before, lift.dead, go.a.tapped = dict(go.a.tap_dead), 0.05, None
    lift.high = 0.12 - 0.012
    asyncio.run(pg.trim(go.c, go.a, -0.012))
    pg.learn(go.c, go.a, lift.high - 0.12)
    assert go.a.tap_dead == before


def test_a_long_tap_that_hardly_moved_them_does_teach(go, monkeypatch):  # noqa: F811
    Lift(go, monkeypatch, 0.12)
    go.a.tap_dead, go.a.tapped = {"down": 0.05}, ("down", 0.0103, 0.0163)
    pg.learn(go.c, go.a, 0.0162)
    assert go.a.tap_dead["down"] == pg.TAP_DEAD_BOUNDS_S[1]


def test_the_key_is_held_for_the_way_and_what_is_lost(go, monkeypatch):  # noqa: F811
    """The tap itself, not a stand-in: how long the lift is asked for on the link."""
    import time

    held, c = [], go.c
    c.state = {"battery": {"v": None}}

    async def teleop(cmd, *, live, lift=0, **f):
        held.append((time.monotonic(), lift))

    async def neutral(s):
        pass

    monkeypatch.setattr(c, "teleop", teleop, raising=False)
    monkeypatch.setattr(c, "neutral", neutral, raising=False)
    c.hold, c.closed = 0.0, False
    monkeypatch.setattr(c, "check", lambda: None, raising=False)
    go.a.lift_cm = 10.0
    for more in (0.0, 0.2):
        held.clear()
        asyncio.run(pg.tap(c, go.a, "up", 0.006, more))
        assert held[-1][1] == 0 and all(k == 1 for _, k in held[:-1])
        assert held[-1][0] - held[0][0] == pytest.approx(0.006 / T.up_mps + more, abs=0.03)


def test_forks_still_on_the_floor_before_a_low_platform_take_the_slack_off_in_the_same_press(go, monkeypatch):  # noqa: F811
    """The room's floor alone tells the camera how far under a 3 cm board they stand."""
    lift = Lift(go, monkeypatch, 0.03)
    seen = lift.ask

    async def ask(c, a, expect, wait, on_m=0.0):
        g = await seen(c, a, expect, wait, on_m)
        return {**g, "over_m": lift.high - lift.on} if on_m else g

    monkeypatch.setattr(pg, "ask", ask)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert abs(lift.high - 0.036) <= pg.OVER_OFF_M and len(lift.taps) == 1


@pytest.mark.parametrize("off", [-0.015, 0.015])
def test_a_platform_drawn_too_high_or_low_is_taken_as_the_camera_measures_it(go, monkeypatch, off):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.10, off=off)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert abs(lift.high - lift.on - pg.OVER_M) <= pg.OVER_OFF_M + 1e-9
    assert go.on_m == pytest.approx(0.10 + off) == json.loads((go.a.looks / "pallet.json").read_text())["on_m"]


@pytest.mark.parametrize("on, share", [(0.18, 0.8), (0.18, 0.3), (0.05, 0.5)])
@pytest.mark.parametrize("blind", [0, 1, 4])
def test_a_raise_broken_off_is_pressed_on_with_and_never_begun_from_the_floor_again(go, monkeypatch, on, share, blind):  # noqa: F811
    lift = Lift(go, monkeypatch, on, cut=share)
    with pytest.raises(pg.End, match="cut"):
        asyncio.run(pg.raise_to(go.c, None, go.a, go))
    lift.blind = blind
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert abs(lift.high - on - pg.OVER_M) <= pg.OVER_OFF_M + 1e-9
    assert lift.pressed <= T.floor_delay_s + (on + pg.OVER_M) / T.up_mps + 0.03


@pytest.mark.parametrize("on, share", [(0.18, 0.8), (0.18, 0.5), (0.05, 0.3)])
@pytest.mark.parametrize("floor", [True, False])
def test_a_raise_no_record_tells_of_goes_on_from_the_floor_seen_or_else_from_down_there(go, monkeypatch, on, share, floor):  # noqa: F811
    """The machine went off in the press: from where the camera has them over the platform or the room's floor; neither seen, down first with
    the current watched (Codex 2026-12-30: 4.9 s of pressing on the floor otherwise). Nobody is asked to."""
    import pallet_ready

    lift, downs, ask = Lift(go, monkeypatch, on, high=on * share), [], pg.ask

    async def lower(c, a):
        downs.append(a.high)
        lift.high = 0.0

    async def seen(c, a, expect, wait, on_m=0.0):
        return await ask(c, a, expect, wait, on_m) if on_m or floor or downs else {"lens_m": None}

    monkeypatch.setattr(pallet_ready, "lower", lower)
    monkeypatch.setattr(pg, "ask", seen)
    pg.note(go.a, stage="raise", left_s=2.0, press=[1, 2])
    monkeypatch.setattr(pg, "lift_drove", lambda *a, **k: None)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert abs(lift.high - on - pg.OVER_M) <= pg.OVER_OFF_M + 1e-9
    near = abs(on - on * share) < min(0.04, 0.012 + 0.15 * on)  # the camera tells from the platform
    assert downs == ([] if floor or near else [None])


@pytest.mark.parametrize("at_m", [0.225, 0.16, 0.10])
def test_a_way_down_beside_the_platform_cut_goes_on_by_the_camera(go, monkeypatch, at_m):  # noqa: F811
    """Codex 2026-12-30: no record of the press, and the 2.5 s of it were taken as driven: carried 12 cm higher than noted."""
    lift = Lift(go, monkeypatch, 0.12, high=at_m)

    async def forks_high(c, a, face):
        return lift.high

    monkeypatch.setattr(pg, "forks_high", forks_high)
    monkeypatch.setattr(pg, "since", lambda a, c, pa, m: tuple(m["pose"]))
    go.a.off_cm, at = 40.0, [-1.4, 0.0, 0.0]
    pg.note(go.a, pose=at, counts=[0, 0], boot=7, stage="clear", left_s=1.8, press=[1, 2], clear={"x0": -0.9, "pose": at, "counts": [0, 0], "boot": 7, "off": True})
    asyncio.run(pg.clear(go.c, None, go.a, go))
    assert lift.high == pytest.approx(min(at_m, pg.noted(go.a)["height_m"]), abs=0.005)


def test_forks_there_already_are_not_raised_again(go, monkeypatch):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.10, high=0.107)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert lift.taps == [] and lift.pressed == 0.0


def test_a_platform_the_camera_never_sees_leaves_the_height_to_the_time(go, monkeypatch, capsys):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.13, unseen=True)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert lift.taps == [] and lift.high == pytest.approx(0.136, abs=0.002) and "시간으로만" in capsys.readouterr().out


@pytest.mark.parametrize("on", [0.04, 0.05, 0.08, 0.12])
@pytest.mark.parametrize("unseen", [False, True])
def test_forks_with_no_slack_left_are_brought_down_to_the_platform(go, monkeypatch, on, unseen):  # noqa: F811
    """They hung a little off the floor, so what winds the slack off raises them 2 cm more: over what a low platform is looked for in."""
    lift = Lift(go, monkeypatch, on, high=0.014, unseen=unseen)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    if not unseen or on <= 0.08:  # the room's floor is found so far up
        assert -0.002 < lift.high - on < 0.0145


def test_forks_let_down_by_hand_since_go_up_again(go, monkeypatch):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.10)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    lift.high = 0.0
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert abs(lift.high - 0.106) <= pg.OVER_OFF_M


@pytest.mark.parametrize("on", [0.04, 0.12, 0.15])
@pytest.mark.parametrize("under", [0.010, 0.025, 0.06])
def test_forks_that_do_not_go_up_any_more_are_the_persons(go, monkeypatch, on, under):  # noqa: F811
    lift = Lift(go, monkeypatch, on, jam=max(0.0, on - under))
    with pytest.raises(pg.End, match="안 움직임.*5.0 A.*이어 가기"):
        asyncio.run(pg.raise_to(go.c, None, go.a, go))
    lift.jam = None  # what held them is gone: gone on with
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert pg.OVER_GOES_M[0] <= lift.high - on <= pg.OVER_GOES_M[1]


def test_forks_held_for_a_press_or_two_go_on(go, monkeypatch):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.12, jam=0.112)
    tap = lift.tap

    async def freed(c, a, way, m, more_s=0.0):
        if len(lift.taps) == 2:
            lift.jam = None
        await tap(c, a, way, m, more_s)

    monkeypatch.setattr(pg, "tap", freed)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert 0.001 <= lift.high - 0.12 <= 0.0115


@pytest.mark.parametrize("ma", [None, 1300])
def test_taps_that_move_nothing_with_no_motor_held_end_no_round(go, monkeypatch, ma, capsys):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.12, jam=0.112)
    lift.held_ma = ma
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert "이 높이로 넣어 봅니다" in capsys.readouterr().out and len(lift.taps) == pg.TRIMS
    again = pg.Go(go.c, None, go.a)  # the way in, a program of its own: not all tapped for once more at its looks
    assert go.left_off == again.left_off == pytest.approx(-0.008)
    asyncio.run(pg.Go.look(again))
    assert len(lift.taps) == pg.TRIMS
    lift.jam = None
    lift.high = 0.105
    asyncio.run(pg.Go.look(again))
    assert abs(lift.high - 0.126) < 0.0056


def test_a_look_two_mm_off_does_not_hide_forks_that_are_held(go, monkeypatch):  # noqa: F811
    lift, says = Lift(go, monkeypatch, 0.12, high=0.112, jam=0.112), iter([-0.007, -0.007, -0.007, -0.0091, -0.007, -0.007, -0.007])
    seen = lift.ask

    async def ask(c, a, expect, wait, on_m=0.0):
        return {**await seen(c, a, expect, wait, on_m), "over_m": next(says)}

    monkeypatch.setattr(pg, "ask", ask)
    with pytest.raises(pg.End, match="안 움직임"):
        asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert len(lift.taps) <= 5


def test_a_millimetre_and_a_half_nearer_each_time_is_nearer(go, monkeypatch):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.12, high=0.104)

    async def tap(c, a, way, m, more_s=0.0):
        lift.taps.append(way)
        lift.high += 0.0015

    monkeypatch.setattr(pg, "tap", tap)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert lift.high - 0.12 >= 0.001 and len(lift.taps) == 12


def test_a_first_raise_held_and_a_second_that_goes_is_no_end(go, monkeypatch):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.08, jam=0.0057)
    press = lift.run_lift

    async def run_lift(*a):
        if lift.pressed:
            lift.jam = None
        await press(*a)

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert 0.001 <= lift.high - 0.08 <= 0.0115


def test_the_platforms_top_alone_in_sight_raises_them_no_second_time(go, monkeypatch):  # noqa: F811
    """Codex 2026-12-30: 138 mm up over a platform of 120, its top taken for the floor: 108 mm more, to the lift's upper end."""
    lift = Lift(go, monkeypatch, 0.12, fast=1.1)

    async def ask(c, a, expect, wait, on_m=0.0):
        return {"over_m": None} if on_m else {"lens_m": pg.pl.LENS_DOWN_M + lift.high - (0.12 if lift.high > 0.12 else 0.0)}

    monkeypatch.setattr(pg, "ask", ask)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert lift.high < 0.145 and not lift.taps and lift.shifts == [-pg.LOOK_BACK_M]


def test_a_raise_gone_on_with_goes_back_no_second_time(go, monkeypatch):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.13, back=9.0)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert lift.shifts == [-pg.LOOK_BACK_M]


def test_a_press_never_begun_and_never_told_is_begun_again(go, monkeypatch):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.10)
    press, n = lift.run_lift, []

    async def run_lift(c, st, way, seconds):
        n.append(way)
        if len(n) == 1:
            raise pg.s.NotBegun("x")
        await press(c, st, way, seconds)

    async def told(*a, **k):
        return None, "x"

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    monkeypatch.setattr(pg, "press_told", told)
    monkeypatch.setattr(pg, "lift_drove", lambda *a, **k: None)
    go.c.press = None
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert 0.001 <= lift.high - 0.10 <= 0.0115


def test_the_forks_far_off_come_nearer_for_as_many_taps_as_it_takes(go, monkeypatch):  # noqa: F811
    """A lift a third as fast in short presses as its table says: more than twice off, and on."""
    lift = Lift(go, monkeypatch, 0.18, high=0.145, fast=0.3)
    pg.note(go.a, stage="raise", left_s=0.0, press=None)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert 0.001 <= lift.high - 0.18 <= 0.0115 and lift.pressed == 0.0 and len(lift.taps) > 3


@pytest.mark.parametrize("back, sees", [(0.10, True), (9.0, False)])
def test_a_platform_not_seen_is_looked_at_once_more_from_a_little_back(go, monkeypatch, back, sees, capsys):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.13, fast=0.9, back=back)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert lift.shifts == [-pg.LOOK_BACK_M] and ("시간으로만" in capsys.readouterr().out) is not sees
    assert (0.001 <= lift.high - 0.13 <= 0.0115) is sees and json.loads((go.a.looks / "where.json").read_text())["pose"]


@pytest.mark.parametrize("held_s, ma, told, want", [(0.4, 5000, True, 5000), (0.2, 5000, True, None), (0.4, 5000, False, None), (0.4, 1300, True, 1300)])
def test_the_current_at_a_presses_end_is_the_records(go, held_s, ma, told, want):  # noqa: F811
    d, t0 = go.a.looks / "run1", pg.time.monotonic_ns() - 2_000_000_000
    d.mkdir()
    rows = [{"t": "state", "host_ns": t0 + n * 10_000_000, "mcu_time_us": n * 10_000, "boot_id": 1, "state_slot": n, "duty_e4": [0, 0, 0, -6000 if 5 <= n < 5 + held_s * 100 + 1 else 0],
             "current_ma": [0, 0, 0, ma if n >= 5 else 0], "fault_flags": [] if told else ["CURRENT_SENSE_INVALID"]} for n in range(100)]
    (d / "teleop.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    go.a.pressed_at = t0
    assert asyncio.run(pg.lift_ma(go.c, go.a)) == want


def test_the_drive_to_it_says_on_which_platform_it_stands_and_a_too_high_one_is_not_driven_to(tmp_path):
    low = {"status": "accepted", "pose": [4.0, -2.0, math.pi / 2], "platforms": [[4.0, 1.2, math.pi / 2, 0.5, 0.8, 0.12]]}
    a = there(tmp_path, Console(localize=low))
    kept = json.loads((tmp_path / "pallet.json").read_text())
    assert kept["on_m"] == 0.12 and kept["off_m"] == pytest.approx(0.05 + 0.295, abs=0.06) and a.on_cm == pytest.approx(12.0)
    high = Console(localize={**low, "platforms": [[4.0, 1.2, math.pi / 2, 0.5, 0.8, 0.21]]})
    with pytest.raises(pg.End, match="너무 가까워"):
        there(tmp_path, high)
    assert not high.asked


@pytest.mark.parametrize("gap, high, near", [(0.30, 0.12, True), (0.50, 0.12, False), (0.30, 0.21, False)])
def test_one_marked_on_the_floor_by_a_platform_is_told_to_the_round_and_gone_to_as_on_it_when_asked(tmp_path, gap, high, near):
    by = {"status": "accepted", "pose": [4.0, -2.0, math.pi / 2], "platforms": [[4.0, 1.0 + 0.1475 + gap + 0.25, math.pi / 2, 0.5, 0.8, high]]}
    a = there(tmp_path, Console(localize=by))
    kept = json.loads((tmp_path / "pallet.json").read_text())
    assert (kept["on_m"], kept["beside_on"], a.on_cm) == (0.0, near, 0.0)
    if near:
        a = there(tmp_path, Console(localize=by), beside_on=True)
        kept = json.loads((tmp_path / "pallet.json").read_text())
        assert (kept["on_m"], kept["beside_on"], a.on_cm) == (0.12, False, pytest.approx(12.0))
        off = pg.way_off(by["platforms"][0], [4.0, 1.0, 90.0], SimpleNamespace(depth=0.295, width=0.23))
        assert off + gap <= kept["off_m"] < off + gap + 0.03  # by where it stands at least, not by its mark


def test_the_pallets_own_platform_is_no_obstacle_once_the_forks_are_over_it(go):  # noqa: F811
    go.pose = (-1.5, 0.0, 0.0)
    own, other = [1.7, 0.0, 0.0, 0.5, 0.8, 0.12], [1.7, 2.0, 0.0, 0.5, 0.8, 0.12]
    go.c.state = {"goto": {"localize": {"status": "accepted", "pose": [0.0, 0.0, 0.0], "platforms": [own, other]}}}
    assert len(go.platforms()) == 2
    go.on_m = 0.12
    (o,) = go.platforms()
    assert o.y_m == pytest.approx(2.0)


@pytest.mark.parametrize("on, cm", [(0.12, 6.0), (0.16, 10.0), (0.19, 2.0), (0.04, 10.0)])
@pytest.mark.parametrize("fast", [0.85, 1.15])
def test_off_the_platform_it_backs_past_the_edge_and_comes_down_to_the_height_it_is_carried_at(go, monkeypatch, on, cm, fast):  # noqa: F811
    lift, rolls, off = Lift(go, monkeypatch, on, high=on + pg.OVER_M, fast=fast), [], 0.40
    counts = [0]

    async def roll(leg, cmd, way, arrived, watch=None, speed=None):
        rolls.append(way)
        x0 = go.pose[0]
        while not arrived(go.pose, 0.0):
            go.pose = (go.pose[0] + 0.01 * way, *go.pose[1:])
            if len(rolls) == 1 and abs(go.pose[0] - x0) > 0.25:
                raise pg.End("cut")
        return "arrived"

    async def straight():
        return 0.0

    monkeypatch.setattr(pg, "Leg", lambda *a, **k: type("L", (), {})())
    monkeypatch.setattr(pg, "boot", lambda a: 7)
    monkeypatch.setattr(go, "counted", lambda: None)
    monkeypatch.setattr(pg, "since", lambda a, c, pa, m: tuple(m["pose"]))  # nothing has turned since the last note
    go.roll, go.straight, go.a.lift_cm, go.a.off_cm = roll, straight, cm, off * 100.0
    go.pose = at = (0.27 - go.shape.axle_tip, 0.0, 0.0)
    pg.note(go.a, pose=list(at), counts=counts, boot=7, left_s=None, down=False, stage="raise")
    asyncio.run(pg.raise_forks(go.c, None, go.a, go))
    assert on + pg.OVER_M + 0.01 < lift.high <= T.top_m
    with pytest.raises(pg.End, match="cut"):
        asyncio.run(pg.clear(go.c, None, go.a, go))
    assert lift.high > on + pg.OVER_M  # not let down over the edge
    go.pose = (9.0, 9.0, 0.0)  # another program: the note alone tells
    asyncio.run(pg.clear(go.c, None, go.a, go))
    assert rolls == [-1, -1] and at[0] - go.pose[0] == pytest.approx(off + pg.MARKED_M + pg.EDGE_M, abs=0.03)  # no place on the map here
    kept = pg.noted(go.a)["height_m"]
    assert lift.high > 0.008 and abs(lift.high - kept) < 0.05 and kept >= cm / 100.0 - 1e-9
    # begun again once it is all done: nothing is driven a second time
    was, high = lift.pressed, lift.high
    asyncio.run(pg.clear(go.c, None, go.a, go))
    assert lift.pressed == was and lift.high == high and rolls == [-1, -1]


@pytest.mark.parametrize(("goes", "rolled"), [(True, True), (False, True), (False, False)])
def test_off_the_platform_it_waits_for_what_stands_behind_and_goes_on_by_itself(go, monkeypatch, goes, rolled):  # noqa: F811
    """With the pallet half off it there is no other way: as far as there is room, and all the way once that has gone."""
    went, free = [], [0.60 if rolled else 0.10]

    async def roll(leg, cmd, way, arrived, watch=None, speed=None):
        x0 = go.pose[0]
        while not arrived(go.pose, 0.0):
            go.pose = (go.pose[0] - 0.01, *go.pose[1:])
        went.append(x0 - go.pose[0])
        free[0] -= went[-1]
        return "arrived"

    async def neutral(_s):
        await asyncio.sleep(0)
        if goes:
            free[0] = 9.0

    async def straight():
        return 0.0

    monkeypatch.setattr(pg, "behind", lambda c, mapped=True: free[0])
    monkeypatch.setattr(pg, "OFF_WAIT_S", 0.05)
    monkeypatch.setattr(pg, "Leg", lambda *a, **k: type("L", (), {})())
    monkeypatch.setattr(pg, "boot", lambda a: 7)
    monkeypatch.setattr(pg, "since", lambda a, c, pa, m: tuple(m["pose"]))
    monkeypatch.setattr(go, "counted", lambda: None)
    go.roll, go.straight, go.c.neutral, go.a.off_cm = roll, straight, neutral, 80.0
    at = [0.27 - go.shape.axle_tip, 0.0, 0.0]
    done = {"x0": at[0], "x1": at[0] - 0.9, "pose": at, "counts": [0, 0], "boot": 7, "off": False}
    pg.note(go.a, pose=at, counts=[0, 0], boot=7, left_s=None, stage="clear", clear=done)
    if goes:
        monkeypatch.setattr(pg, "lift_table", lambda a: (_ for _ in ()).throw(pg.End("all the way off")))
        with pytest.raises(pg.End, match="all the way off"):
            asyncio.run(pg.clear(go.c, None, go.a, go))
        assert sum(went) == pytest.approx(0.9, abs=0.03)
    else:
        with pytest.raises(pg.d.Again, match="다 물러나지 못함"):
            asyncio.run(pg.clear(go.c, None, go.a, go))
        assert sum(went) == pytest.approx(0.45 if rolled else 0.0, abs=0.02)
        assert pg.noted(go.a)["clear"]["pose"][0] == pytest.approx(at[0] - sum(went))  # the next goes on from here


def test_the_states_are_heard_while_the_record_is_read_before_backing_off_the_platform(go, monkeypatch):  # noqa: F811
    """Truck 2026-12-30: 0.3 s of reading the record held up the loop, and the run ended for want of states that had come."""
    beats, during = [0], []

    def read(m):
        was = beats[0]
        time.sleep(0.3)
        during.append(beats[0] - was)

    async def ends(*_, **__):
        raise pg.End("cut")

    async def beside():
        async def beat():
            while True:
                beats[0] += 1
                await asyncio.sleep(0.02)

        task = asyncio.create_task(beat())
        try:
            await pg.clear(go.c, None, go.a, go)
        finally:
            task.cancel()

    monkeypatch.setattr(pg, "since", lambda a, c, pa, m: tuple(m["pose"]))
    monkeypatch.setattr(go, "stands_straight", read)
    go.straight, go.a.off_cm = ends, 40.0
    pg.note(go.a, pose=[0.27 - go.shape.axle_tip, 0.0, 0.0], counts=[0, 0], boot=7, left_s=None, down=False, stage="clear")
    with pytest.raises(pg.End, match="cut"):
        asyncio.run(beside())
    assert len(during) == 1 and during[0] >= 5


def test_the_boards_boot_is_read_off_the_records_end(tmp_path, monkeypatch):
    """0.75 s on the Jetson for the 24 MB before it, right after the arming."""
    now, read = time.monotonic_ns(), []
    row = {"t": "state", "steering_rad": 0.0, "pad": "x" * 900}
    (tmp_path / "one").mkdir()
    (tmp_path / "one" / "teleop.jsonl").write_text("".join(
        json.dumps({**row, "boot_id": 6 if n < 5900 else 7, "host_ns": now - (6000 - n) * 5_000_000}) + "\n" for n in range(6000)))
    loads = json.loads
    monkeypatch.setattr(pg.s.json, "loads", lambda raw: read.append(1) or loads(raw))
    assert pg.boot(SimpleNamespace(runs_dir=str(tmp_path))) == 7
    assert 1000 < len(read) < 3000  # of 6000: the last 2 MB, more than the 5 s asked of
