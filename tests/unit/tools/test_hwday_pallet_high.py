"""tools/hwday/pallet_go.py: a pallet on a platform drawn on the map: the forks up to it by the camera, and off it again."""
import asyncio
import json
import math
import time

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


class Lift:
    """The forks' true height, moved by the presses ``fast`` times as fast as the table says; the looks as the camera's."""

    def __init__(self, go, monkeypatch, on, *, high=0.0, fast=1.0, blind=0, unseen=False):  # noqa: F811
        self.high, self.on, self.fast, self.blind, self.unseen, self.taps, self.looks = high, on, fast, blind, unseen, [], []
        go.on_m = on
        go.a.on_cm, go.a.lift_cm = on * 100.0, 10.0
        go.c.state = {"battery": {"v": None}}
        monkeypatch.setattr(pg, "tap", self.tap)
        monkeypatch.setattr(pg, "ask", self.ask)

    async def tap(self, c, a, way, m):
        self.taps.append((way, m))
        if way == "up" and self.high <= 0.0:
            m -= T.floor_delay_s * T.up_mps
        self.high = max(0.0, self.high + (m if way == "up" else -m) * self.fast)

    async def ask(self, c, a, expect, wait, on_m=0.0):
        self.looks.append(on_m)
        if self.blind:
            self.blind -= 1
            raise pg.NoLook("x")
        if not on_m:
            return {"lens_m": pg.pl.LENS_DOWN_M + self.high}
        over = self.high - self.on
        return {"over_m": over if abs(over) < min(0.04, 0.012 + 0.15 * on_m) and not self.unseen else None}


@pytest.mark.parametrize("on", [0.04, 0.10, 0.18])
@pytest.mark.parametrize("fast", [0.85, 1.0, 1.15])
@pytest.mark.parametrize("high, blind", [(0.0, 0), (0.0, 2), (0.05, 0)])
def test_the_forks_come_to_the_platform_by_time_and_then_by_the_camera(go, monkeypatch, on, fast, high, blind):  # noqa: F811
    lift = Lift(go, monkeypatch, on, high=high, fast=fast, blind=blind)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert abs(lift.high - on - pg.OVER_M) <= pg.OVER_OFF_M + 1e-9 and len(lift.taps) <= 4


def test_forks_there_already_are_not_raised_again(go, monkeypatch):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.10, high=0.107)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert lift.taps == []


def test_a_platform_the_camera_never_sees_leaves_the_height_to_the_time(go, monkeypatch, capsys):  # noqa: F811
    lift = Lift(go, monkeypatch, 0.10, unseen=True)
    asyncio.run(pg.raise_to(go.c, None, go.a, go))
    assert len(lift.taps) == 1 and lift.high == pytest.approx(0.106, abs=0.001) and "시간으로만" in capsys.readouterr().out


def test_the_drive_to_it_says_on_which_platform_it_stands_and_a_too_high_one_is_not_driven_to(tmp_path):
    low = {"status": "accepted", "pose": [4.0, -2.0, math.pi / 2], "platforms": [[4.0, 1.2, math.pi / 2, 0.5, 0.8, 0.12]]}
    a = there(tmp_path, Console(localize=low))
    kept = json.loads((tmp_path / "pallet.json").read_text())
    assert kept["on_m"] == 0.12 and kept["lip_m"] == pytest.approx(0.05) and a.on_cm == pytest.approx(12.0)
    high = Console(localize={**low, "platforms": [[4.0, 1.2, math.pi / 2, 0.5, 0.8, 0.21]]})
    with pytest.raises(pg.End, match="너무 가까워"):
        there(tmp_path, high)
    assert not high.asked


def test_the_pallets_own_platform_is_no_obstacle_once_the_forks_are_over_it(go):  # noqa: F811
    go.pose = (-1.5, 0.0, 0.0)
    own, other = [1.7, 0.0, 0.0, 0.5, 0.8, 0.12], [1.7, 2.0, 0.0, 0.5, 0.8, 0.12]
    go.c.state = {"goto": {"localize": {"status": "accepted", "pose": [0.0, 0.0, 0.0], "platforms": [own, other]}}}
    assert len(go.platforms()) == 2
    go.on_m = 0.12
    (o,) = go.platforms()
    assert o.y_m == pytest.approx(2.0)


@pytest.mark.parametrize("on, cm, up", [(0.12, 6.0, 0.06), (0.16, 10.0, T.raise_limit_m - 0.16)])
def test_off_the_platform_it_backs_past_the_edge_and_comes_down_to_the_height_it_is_carried_at(go, monkeypatch, on, cm, up):  # noqa: F811
    presses, rolls = [], []

    async def run_lift(c, st, way, seconds):
        presses.append((way, seconds))
        c.press, c.cut = (0, 0, seconds), None

    async def roll(leg, cmd, way, arrived, watch=None):
        rolls.append(way)
        while not arrived(go.pose, 0.0):
            go.pose = (go.pose[0] + 0.01 * way, *go.pose[1:])
        return "arrived"

    async def straight():
        return 0.0

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    monkeypatch.setattr(pg, "Leg", lambda *a, **k: None)
    monkeypatch.setattr(pg, "boot", lambda a: 7)
    go.roll, go.straight, go.on_m, go.a.lift_cm, go.a.lip_cm = roll, straight, on, cm, 5.0
    go.c.state = {"battery": {"v": None}}
    go.pose = at = (0.27 - go.shape.axle_tip, 0.0, 0.0)
    pg.note(go.a, pose=list(at), counts=go.c.counts(), boot=7, left_s=None, down=False)
    asyncio.run(pg.raise_forks(go.c, None, go.a, go))
    assert sum(x for _, x in presses) == pytest.approx(up / T.up_mps, abs=0.03)  # they hang free: nothing to wind up first
    presses.clear()
    asyncio.run(pg.clear(go.c, None, go.a, go))
    assert rolls == [-1] and go.shape.tip(go.pose) > 0.05 + go.shape.depth - go.shape.insert  # tips and pallet past the edge
    assert {w for w, _ in presses} == {"down"} and sum(x for _, x in presses) * T.down_mps == pytest.approx(on + up - cm / 100.0, abs=0.003)
    # begun again once it is all done: nothing is driven a second time
    went = go.pose
    presses.clear()
    monkeypatch.setattr(pg, "since", lambda *_: went)
    asyncio.run(pg.clear(go.c, None, go.a, go))
    assert presses == [] and rolls == [-1] and time.time() - pg.noted(go.a)["at"] < 60
