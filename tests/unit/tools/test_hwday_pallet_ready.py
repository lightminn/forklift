"""tools/hwday/pallet_ready.py without a truck: the way down while the lift's current is not told all the time."""

import asyncio
import contextlib
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "hwday"))
sys.path.insert(0, str(REPO / "src"))
import pallet_ready as r  # noqa: E402


@pytest.fixture
def rig(monkeypatch, tmp_path):
    """``told``: per press (how long it lasted, how it ended: floor, blind or time); ``looks``: the lens over the down height."""
    told, looks, pressed = [], [], []

    class Floor:
        def __init__(self, *_):
            self.landed, self.blind, self.top_ma, self.rows = False, False, 0, 1

        def close(self):
            pass

    @contextlib.contextmanager
    def held(c, floor):
        c.floor = floor
        yield

    async def run_lift(c, _, way, seconds):
        s, how = told.pop(0) if told else (seconds, "time")
        c.press = (0, 0, s)
        pressed.append((way, s))
        c.floor.landed, c.floor.blind = how == "floor", how == "blind"
        if how != "time":
            raise r.pp.Enough

    async def height(c, a, wait):
        h = looks.pop(0)
        return None if h is None else (h, h + 0.334)

    async def quiet(*_, **__):
        pass

    monkeypatch.setattr(r.pp, "Floor", Floor)
    monkeypatch.setattr(r.pp, "held", held)
    monkeypatch.setattr(r.s, "run_lift", run_lift)
    monkeypatch.setattr(r, "height", height)
    c = SimpleNamespace(state={"battery": {"v": 12.05}}, put=lambda *_, **__: None, neutral=quiet, teleop=quiet, hold=0.0, press=None)
    return lambda high: asyncio.run(r.lower(c, SimpleNamespace(repo=REPO, runs_dir=tmp_path, high=high))), told, looks, pressed


@pytest.mark.parametrize("goal, stays", [({"handed": True, "watcher": r.s.ME}, True), ({"handed": True, "watcher": "somebody"}, False), (None, False)])
def test_a_drive_of_its_own_that_stands_for_its_watch_needs_no_lease_and_no_wheels(monkeypatch, goal, stays):
    """The page's connection gone in a drive over the map: the lease is the drive's until it is watched again."""
    judged = []

    async def seen(c, a, nothing):
        judged.append(1)

    async def free(_):
        pass

    monkeypatch.setattr(r, "judge", seen)
    monkeypatch.setattr(r.pg, "free", free)
    c = SimpleNamespace(state={"mode": "PAUSED", "goto": {"goal": goal}, "lease": {"holder": None}}, check=lambda: None)
    a = SimpleNamespace(what="wheels")
    assert (asyncio.run(r.before(c, a)) == "done") == stays  # else its own drive's lease ended the round (HIL 2026-12-31)
    assert (judged == []) == stays and (not stays or a.up is False and a.rolled)


def test_forks_raised_before_a_platform_are_let_down_whatever_the_camera_takes_for_the_floor(monkeypatch):
    async def height(c, a, wait):
        raise AssertionError("looked")

    monkeypatch.setattr(r, "height", height)
    monkeypatch.setattr(r.pg, "noted", lambda a: {"up": True})
    a = SimpleNamespace(what="all")
    asyncio.run(r.judge(SimpleNamespace(state={}), a, None))
    assert a.up is None and a.high is None


def test_a_current_not_told_for_a_moment_is_not_the_floor(rig):
    lower, told, looks, pressed = rig
    told[:], looks[:] = [(0.2, "blind"), (0.9, "floor")], [None]
    lower(0.05)
    assert len(pressed) == 2


def test_a_current_that_is_never_told_is_tried_again_and_nothing_drives_on_it(rig):
    lower, told, looks, _ = rig
    told[:] = [(0.05, "blind")] * 99
    with pytest.raises(r.s.Passing):
        lower(0.05)


def test_the_whole_time_pressed_is_taken_where_no_floor_is_seen(rig, capsys):
    lower, told, looks, pressed = rig
    looks[:] = [None]
    lower(None)
    assert sum(s for _, s in pressed) > 0.25 / 0.0705 and "바닥은 못 봄" in capsys.readouterr().out


def test_one_look_that_still_sees_them_up_is_not_the_last_word(rig):
    lower, told, looks, pressed = rig
    told[:], looks[:] = [(0.9, "floor"), (0.3, "floor")], [0.02, 0.003]
    lower(0.05)
    assert len(pressed) == 2
    told[:], looks[:] = [(0.9, "floor")] * 2, [0.05, 0.05]
    with pytest.raises(r.End, match="약 5 cm"):
        lower(0.05)


def test_a_look_asked_of_a_camera_that_was_started_again_is_asked_again(tmp_path):
    """pallet_cam.py begins by throwing an old question away: the asker would have waited two minutes for nothing."""
    import json
    import os

    async def go():
        beat, ask, turns = tmp_path / "live.jpg", tmp_path / "ask.json", []
        beat.write_text("x")

        async def camera():
            turns.append(1)
            n = len(turns)
            if n == 2:
                ask.unlink()  # taken, and the process dies
                os.utime(beat, (1.0, 1.0))
            if n == 4:
                beat.write_text("x")  # another one runs
                (tmp_path / "camera.json").write_text("another")
            if n > 5 and ask.exists():
                me = json.loads(ask.read_text())["id"]
                ask.unlink()
                (tmp_path / "latest.json").write_text(json.dumps({"id": me, "lens_m": 0.335}))
                (tmp_path / "answer.json").write_text(json.dumps({"id": me, "lines": []}))
            assert n < 40

        c = SimpleNamespace(check=lambda: None)
        return await r.pg.ask(c, SimpleNamespace(looks=tmp_path), None, camera)

    assert asyncio.run(go())["lens_m"] == 0.335


@pytest.mark.parametrize("counts_at, code", [(1, None), (2, None), (3, None), (9, "End")])
def test_wheels_that_do_not_count_are_rolled_the_other_way_and_farther(monkeypatch, counts_at, code):
    rolled = []
    c = SimpleNamespace(state={"parts": {"mt": {"measured": False}}}, put=lambda *_, **__: None)

    async def quiet(*_):
        pass

    async def run(c, st, a):
        rolled.append((a.kind, a.number))
        c.state["parts"]["mt"]["measured"] = len(rolled) == counts_at
        if len(rolled) != counts_at:
            raise r.d.Again("바퀴 카운트가 안 늘음")

    c.neutral = quiet
    monkeypatch.setitem(r.OWN, "run", run)
    go = lambda: asyncio.run(r.roll(c, None, SimpleNamespace(kind=None, number=None)))  # noqa: E731
    if code is None:
        go()
        assert rolled == list(r.ROLLS[:counts_at])
    else:
        with pytest.raises(r.End, match="3번 굴려") as e:
            go()
        assert not isinstance(e.value, r.d.Again)
