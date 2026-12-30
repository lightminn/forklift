"""tools/hwday/platform_scan.py with the drive and the camera stood in for: what it does when a stand is not reached."""
import asyncio
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
for q in ("tools/hwday", "tools", "tests/integration"):
    sys.path.insert(0, str(REPO / q))
import pallet_go as pg  # noqa: E402
import pallet_look as pl  # noqa: E402
import platform_scan as ts  # noqa: E402
from platform_looks import look  # noqa: E402

from forklift_core.perception.platform_outline import cells  # noqa: E402
from forklift_core.survey import platform_scan as ps  # noqa: E402

AT, LENS, HIGH = (2.4, 0.0, 0.0), 0.959, 0.33
BOARD = [(0.0, 0.0, 0.8, 0.8)]
BODY = (1.29, 0.17, 0.36)
KEPT = []  # the boxes each drive was told


def scanned(monkeypatch, drives, start=(0.0, 0.0, 0.0), boards=BOARD, mapped=True, unseen=()):
    """``drives``: what comes of each drive, by its number: a kind of End, and where the truck then stands; else it arrives. ``unseen``: the looks,
    by their number, the console is cut in. Cut (Passing), the scan is begun again as ``main`` does."""
    truck, went, told, looked = [start], [], [], []
    KEPT.clear()
    c = SimpleNamespace(state={}, lease=None, put=lambda e, **k: told.append((e, k)), check=lambda: None)

    async def drive(c, a, to, boxes=()):
        went.append(to)
        KEPT.append(boxes)
        if (said := drives.get(len(went))) is not None:
            truck[0] = said[1] or truck[0]
            raise said[0]("x")
        truck[0] = to
        return to

    async def see(c, a, surface_m, here):
        looked.append(here)
        if len(looked) in unseen:
            raise ts.s.Passing("x")
        dx, dy = AT[0] - here[0], AT[1] - here[1]
        near = dx * math.cos(here[2]) + dy * math.sin(here[2]), dy * math.cos(here[2]) - dx * math.sin(here[2])
        got, top, high = cells(look(here, boards, AT, lens=HIGH, lens_x=LENS), (LENS, 0.0, HIGH), surface_m=surface_m, near=near)
        return {"cells": (got * (1000, 1000, 10)).round().tolist(), "surface_m": top, "lens": [LENS, 0.0], "lens_m": high} if surface_m or top else {}

    async def shown(c, boxes):
        return mapped

    for k, v in {"drive": drive, "look": see, "shown": shown, "place_of": lambda c, gid=None: truck[0], "say": lambda *a, **k: None}.items():
        monkeypatch.setattr(ts, k, v)
    a = SimpleNamespace(at=[AT[0], AT[1]], setup=pl.setup(REPO), repo=str(REPO), kind="scan")
    for _ in range(1 + len(unseen) + sum(k[0] is ts.s.Passing for k in drives.values())):
        try:
            asyncio.run(ts.scan(c, a))
            break
        except ts.s.Passing:
            pass
    return a.parts, went, looked, told


def test_a_stand_not_reached_is_left_for_the_next_one(monkeypatch):
    parts, went, looked, told = scanned(monkeypatch, {1: (pg.NotThere, (0.4, 1.9, 1.0)), 2: (pg.NoWay, None)})
    assert len(parts) == 1 and not parts[0].unseen and len(went) >= 3
    assert (0.4, 1.9, 1.0) not in looked  # the platform is not before it there
    assert [e for e, _ in told if e.startswith("scan_no")] == ["scan_not_there", "scan_no_way"]


def test_where_a_drive_broke_off_with_the_platform_in_view_it_is_looked_at(monkeypatch):
    half_way = (AT[0] + 0.4, AT[1] - 2.2, math.pi / 2 + 0.15)
    _, _, looked, _ = scanned(monkeypatch, {1: (pg.NotThere, half_way)})
    assert half_way in looked


def test_another_end_of_the_drive_ends_the_scan(monkeypatch):
    with pytest.raises(pg.End):
        scanned(monkeypatch, {1: (pg.End, None)})


def test_a_side_there_was_no_way_to_is_tried_once_more_from_elsewhere(monkeypatch):
    long = [(0.0, 0.0, 1.7, 0.8)]
    parts, went, _, _ = scanned(monkeypatch, {1: (pg.NoWay, None), 2: (pg.NotThere, (0.4, 1.9, 1.0)), 3: (pg.NoWay, None)}, boards=long)
    ways = [round(math.degrees(q[2]) / 10) * 10 % 360 for q in went]
    assert ways == [270, 90, 180, 270] and not any(p.unseen for p in parts)
    went = scanned(monkeypatch, {k: (pg.NoWay, None) for k in range(1, 40)}, boards=long)[1]  # none anywhere, the truck where it was: no more tries
    assert len(went) <= 4


def test_one_before_the_one_touched_is_kept_off_and_not_taken_for_it(monkeypatch):
    two = [(-1.1, 0.0, 0.8, 0.8), (0.0, 0.0, 0.8, 0.8)]
    parts, went, looked, _ = scanned(monkeypatch, {}, start=(-0.8, 0.0, 0.0), boards=two, mapped=False)
    assert len(parts) == 1 and math.dist((parts[0].x, parts[0].y), AT[:2]) < 0.05 and not parts[0].unseen
    assert all(KEPT)  # not on the map yet: told with the drive itself
    for boxes, to in zip(KEPT, went, strict=True):
        for b in boxes:
            assert ps.apart(b, to, BODY) > 0.0


def test_what_was_seen_stays_when_a_later_look_spoils_it(monkeypatch):
    """One look that does not put the platform where it was touched ended the scan with nothing."""
    from forklift_core.perception.platform_map import PlatformMap
    asked, right = [], PlatformMap.is_there
    monkeypatch.setattr(PlatformMap, "is_there", lambda self, parts: (asked.append(1), right(self, parts) and len(asked) == 1)[1])
    parts, _, looked, _ = scanned(monkeypatch, {}, boards=[(0.0, 0.0, 1.7, 0.8)])
    assert len(looked) > 1 and len(parts) == 1


@pytest.mark.parametrize("moved, goes", [((0.0, 0.3, 0.0), True), ((-1.76, 1.92, 0.0), False), ((0.0, 0.0, 0.0), True)])
def test_a_stand_moved_to_where_the_platform_is_not_seen_is_not_driven_to(monkeypatch, tmp_path, moved, goes):
    """HIL 2026-12-30: the stand behind a platform between walls was moved by 2.6 m, and 217 s went on the drive there."""
    from test_hwday_pallet_go import Console

    c = Console(snap=moved)
    a = SimpleNamespace(repo=str(REPO), setup=pl.setup(REPO), looks=tmp_path, kind="scan", until="scan", aisle=None, beside=None)
    (tmp_path / "live.jpg").write_text("x")
    monkeypatch.setattr(ts, "place_of", lambda c, gid=None: (7.26, 0.2, math.pi))
    if goes:
        asyncio.run(ts.drive(c, a, (7.26, 0.2, math.pi), [(4.4, 0.2, 0.0, 2.0, 0.8)]))
    else:
        with pytest.raises(pg.NoWay):
            asyncio.run(ts.drive(c, a, (7.26, 0.2, math.pi), [(4.4, 0.2, 0.0, 2.0, 0.8)]))
    assert ({"handoff": "goto"} in [f for _, f in c.asked]) is goes
    assert next(f for k, f in c.asked if k == "goto_set")["avoid"] == [[4.4, 0.2, 0.0, 2.0, 0.8]] and pg.SERVES is None and pg.KEEP_OFF == ()


def test_a_scan_that_was_cut_goes_on_from_where_the_truck_stands(monkeypatch):
    """The console gone in a drive and in a look: the same stand is driven to again, nothing seen is lost or looked at twice."""
    long = [(0.0, 0.0, 1.7, 0.8)]
    far = (-3.0, 0.0, 0.0)
    whole = scanned(monkeypatch, {}, start=far, boards=long)
    assert len(whole[1]) >= 2
    parts, went, looked, _ = scanned(monkeypatch, {2: (ts.s.Passing, (0.9, 1.5, -0.6))}, unseen=(2,), start=far, boards=long)
    assert went[1] == went[2] and went[:2] + went[3:] == whole[1]
    assert looked[1] == looked[2] and looked[:2] + looked[3:] == whole[2]
    assert parts == whole[0]


@pytest.mark.parametrize("codes, ends, tries", [((4, 4, 0), 0, 3), ((4, 1), 1, 2), ((130,), 130, 1), ((4,) * 400, 4, None)])
def test_a_cut_is_gone_on_over_for_five_minutes_and_nothing_else_is(monkeypatch, codes, ends, tries):
    left, now, rolls = list(codes), [0.0], []

    async def main_async(a, log):
        return left.pop(0)

    async def nap(_a, for_s):
        now[0] += 2.0

    async def rolled(a):
        rolls.append(1)

    async def let_go(a, log):
        pass

    for k, v in {"back": nap, "rolled": rolled, "let_go": let_go}.items():
        monkeypatch.setattr(ts, k, v)
    monkeypatch.setattr(ts.d, "main_async", main_async)
    monkeypatch.setattr(ts, "clock", lambda: now[0])
    assert asyncio.run(ts.measured(SimpleNamespace(port=1), None)) == ends
    done = len(codes) - len(left)
    assert done == tries if tries else 300.0 <= now[0] < 310.0
    assert len(rolls) == done  # before each: a console started anew has not seen the wheels count


def test_the_wheels_are_asked_after_under_the_scans_own_name(monkeypatch, tmp_path):
    """Else its own drive, kept by the console over a cut, holds the lease against it for two minutes (HIL 2026-12-31)."""
    asked = {}

    async def run(*argv, env=None):
        async def wait():
            return 0
        asked.update(argv=argv, env=env)
        return SimpleNamespace(wait=wait)

    monkeypatch.setattr(asyncio, "create_subprocess_exec", run)
    asyncio.run(ts.rolled(SimpleNamespace(port=1, repo=tmp_path, looks=tmp_path, runs_dir=tmp_path, log_dir=tmp_path)))
    assert asked["env"]["HWDAY_ME"] == ts.s.ME and "PATH" in asked["env"] and "wheels" in asked["argv"]


@pytest.mark.parametrize("at", ["waiting", "wheels"])
def test_a_drive_kept_over_a_cut_is_taken_back_when_the_scan_is_stopped(monkeypatch, at):
    """Stopped while it waits for the console, or as it goes on; the console not back yet at the first try."""
    sent, tries, rolls = [], [], []

    async def main_async(a, log):
        if ts.d.before is not scan:
            tries.append(1)
            if len(tries) < 3:
                return 4
            async def request(t, **k):
                sent.append((t, k["source"]))
            goal = {"handed": True, "watcher": ts.s.ME}
            assert await ts.d.before(SimpleNamespace(state={"goto": {"goal": goal}}, request=request), a) == "done"
            return 0
        return 4

    async def rolled(a):
        rolls.append(1)
        if at == "wheels" and len(rolls) > 1:
            await asyncio.sleep(9.0)

    async def back(a, for_s):
        if at == "waiting":
            await asyncio.sleep(9.0)

    async def scan(c, a):
        pass

    for k, v in {"main_async": main_async, "before": scan}.items():
        monkeypatch.setattr(ts.d, k, v)
    for k, v in {"rolled": rolled, "back": back}.items():
        monkeypatch.setattr(ts, k, v)

    async def go():
        t = asyncio.create_task(ts.measured(SimpleNamespace(port=1), None))
        await asyncio.sleep(0.05)
        t.cancel()
        with pytest.raises(asyncio.CancelledError):
            await t

    asyncio.run(go())
    assert sent == [("stop", "goto_cancel")] and ts.d.before is scan


def test_a_place_that_may_be_one_of_several_is_none():
    c = SimpleNamespace(state={"goto": {"localize": {"status": "accepted", "pose": [1, 2, 0]}}})
    assert ts.place_of(c) == (1, 2, 0)
    c.state["goto"]["localize"]["candidates"] = [[1, 2, 0], [3, 2, 0]]
    assert ts.place_of(c) is None
    c.state["goto"]["status"] = {"goal_id": "g", "pose": [1, 2, 0]}  # nor by the drive that ended there
    assert ts.place_of(c, "g") is None


def test_what_the_scan_got_on_with_gives_it_its_five_minutes_again(monkeypatch):
    a, now, n = SimpleNamespace(port=1), [0.0], [0]

    async def main_async(a, log):
        n[0] += 1
        a.kept = SimpleNamespace(looks=n[0], tried=[])
        return 0 if n[0] == 5 else 4

    async def nap(_a, for_s):
        now[0] += 200.0

    async def rolled(a):
        pass

    for k, v in {"back": nap, "rolled": rolled, "clock": lambda: now[0]}.items():
        monkeypatch.setattr(ts, k, v)
    monkeypatch.setattr(ts.d, "main_async", main_async)
    assert asyncio.run(ts.measured(a, None)) == 0 and n[0] == 5
