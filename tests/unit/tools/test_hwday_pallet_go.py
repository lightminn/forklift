"""tools/hwday/pallet_go.py's own decisions (the loop's are tests/unit/survey/test_pallet_align.py's; the whole drive is
tests/integration/test_pallet_go_hil.py): where --until ends it, what the look's own refusals do, the pose off the counts."""

import asyncio
import importlib.util
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("websockets")
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "hwday"))
_spec = importlib.util.spec_from_file_location("pallet_go", REPO / "tools" / "hwday" / "pallet_go.py")
pg = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pg)


@pytest.fixture
def go(tmp_path, monkeypatch):
    """A Go whose legs only say what they would do: each way in ends at its goal."""
    monkeypatch.setattr(pg.ir, "Amps", lambda runs: SimpleNamespace(top=0.0, rows=1, check=lambda: None))
    counts = [1000, 1000]
    c = SimpleNamespace(counts=lambda: list(counts), m_per_count=[1e-4, 1e-4], track=0.30, put=lambda *a, **k: None)
    a = SimpleNamespace(repo=str(REPO), setup=pg.pl.setup(REPO), wheelbase_m=0.66, runs_dir=str(tmp_path), looks=tmp_path, until="in")
    g = pg.Go(c, None, a)
    g.did, g.counts, g.seen = [], counts, {"stops": []}

    async def look():
        return True

    async def go_in(goal):
        g.did.append(goal)
        g.pose = (-(goal + g.shape.axle_tip), 0.0, 0.0)
        return "arrived"

    g.look, g.go_in, g.sure = look, go_in, True
    g.pose = (-(0.28 + g.shape.axle_tip), 0.0, 0.0)
    return g


@pytest.mark.parametrize("until,legs", [("stand", 0), ("near", 1), ("in", 2)])
def test_it_ends_where_it_is_told(go, until, legs):
    go.a.until = until
    assert asyncio.run(go.run()) == until and len(go.did) == legs


@pytest.mark.parametrize("stops,end", [(["blade_way"], "blade_way"), (["gap"], "in")])
def test_a_blocked_way_is_the_persons_and_the_looks_own_narrow_gap_is_not(go, stops, end):
    go.seen = {"stops": stops}  # the gap is judged by the loop, more strictly
    assert asyncio.run(go.run()) == end


def test_the_pose_goes_on_by_the_wheels_counts(go):
    go.pose = (-2.0, 0.0, 0.0)
    go.counts[:] = [1000 + 990, 1000 + 1010]
    go.see(0.0)
    assert go.pose[0] == pytest.approx(-1.9, abs=1e-4) and go.pose[2] == pytest.approx(0.002 / 0.30)
    go.see(0.0)
    assert go.pose[2] == pytest.approx(0.002 / 0.30)  # counted once


def test_the_shape_is_the_looks_own(go):
    assert go.shape.axle_tip == pytest.approx(1.29, abs=0.01) and go.shape.insert == pytest.approx(0.275, abs=0.001)
    assert go.rear_x == pytest.approx(-0.34, abs=0.01) and 0.2 < go.k <= 0.5 and not math.isnan(go.k)


@pytest.fixture
def leg(go):
    rolled = [0.0, 0.0]
    go.c.travel, go.c.q = lambda: list(rolled), lambda: 0.0
    one = pg.Leg(go, "x", 0.5)
    one.was, one.rolled = [0.0, 0.0], rolled
    return one


def test_forward_and_back_add_up_to_the_cap(leg):
    leg.rolled[:] = [-0.3, -0.3]
    leg.see(0.0)
    with pytest.raises(pg.End, match="거리 상한"):
        leg.rolled[:] = [0.0, 0.0]
        leg.see(0.0)


def test_nothing_is_driven_on_what_the_watch_refuses(leg, monkeypatch):
    """The very command it refuses at goes out as a stop, and the refusal stays once the blades are clear of it."""
    asked, says = [], [False, True, False, False]

    async def tick(self, want, deg, cmd_max=None):
        asked.append(want)

    monkeypatch.setattr(pg.ir.Drive, "tick", tick)
    leg.go.c.check = lambda: None
    leg.watch = SimpleNamespace(step=lambda p, m: says.pop(0))
    for _ in range(4):
        asyncio.run(leg.tick(0.1, 0.0))
    assert asked == [0.1, 0.0, 0.0, 0.0] and leg.closing


@pytest.mark.parametrize("left,ok", [(7.2, True), (3.2, False)])
def test_straight_needs_the_way_back_from_the_left_to_be_measured(go, monkeypatch, left, ok):
    """The motor stood short on the left (3.2 of 7.2 deg): the table alone would call the play out."""
    at = math.degrees(go.sl.inverse(go.link.down, 0.0))

    async def aimed(self, deg, **_):
        q = left if deg > at + 1.0 else at
        go.steer.observe(math.radians(q))
        return deg, q

    monkeypatch.setattr(pg.Leg, "aimed", aimed)
    assert (asyncio.run(go.straight()) is not None) is ok


def test_a_truck_that_moved_while_the_steering_was_set_looks_again(go, monkeypatch):
    async def straight():
        go.counts[0] += 60  # 6 mm at one wheel
        return 1.2

    monkeypatch.setattr(go, "straight", straight)
    assert asyncio.run(pg.Go.go_in(go, 0.13)) == "moved"


def test_a_look_that_failed_ends_it(go):
    """Not a pallet unread, which would move the truck on after two."""
    import json
    import threading
    import time

    async def teleop(*_, **__):
        pass

    go.c.check, go.c.q, go.c.teleop, go.c.hold = (lambda: None), (lambda: 0.0), teleop, 0.0
    looks = go.a.looks
    (looks / "live.jpg").write_text("x")

    def camera():
        while not (looks / "ask.json").exists():
            time.sleep(0.01)
        me = json.loads((looks / "ask.json").read_text())["id"]
        (looks / "answer.json").write_text(json.dumps({"id": me, "ok": False, "lines": ["판정 실패"]}))

    t = threading.Thread(target=camera, daemon=True)
    t.start()
    with pytest.raises(pg.End, match="판정 실패"):
        asyncio.run(pg.Go.look(go))
    t.join(5)
