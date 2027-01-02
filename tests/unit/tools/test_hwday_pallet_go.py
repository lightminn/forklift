"""tools/hwday/pallet_go.py's own decisions (the loop's are tests/unit/survey/test_pallet_align.py's; the whole drive is
tests/integration/test_pallet_go_hil.py): where --until ends it, what the look's own refusals do, the pose off the counts."""

import asyncio
import importlib.util
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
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
    c = SimpleNamespace(counts=lambda: list(counts), m_per_count=[1e-4, 1e-4], track=0.30, state={}, put=lambda *a, **k: None, neutral=lambda _s: asyncio.sleep(0.001), trouble=pg.s.Passing)

    async def unseen(c, a, face):
        return None

    monkeypatch.setattr(pg, "forks_high", unseen)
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


@pytest.mark.parametrize("until,legs", [("far", 0), ("stand", 0), ("near", 1), ("in", 1), ("lift", 1)])
def test_it_ends_where_it_is_told(go, until, legs):
    go.a.until = until
    assert asyncio.run(go.run()) == {"lift": "in"}.get(until, until) and len(go.did) == legs


@pytest.mark.parametrize("stops,end", [(["m_eff_negative"], "m_eff_negative"), (["gap"], "in")])
def test_a_fork_that_never_fits_is_the_persons_and_the_looks_own_narrow_gap_is_not(go, stops, end):
    go.seen = {"stops": stops}  # the gap is judged by the loop, more strictly
    assert asyncio.run(go.run()) == end


@pytest.fixture
def looks_on(go, monkeypatch):
    """``go`` on a clock of its own, a look 2 s: ``go.at(s)`` gives what is seen at the time, "hidden" for a pallet not read; the
    legs only move the pose."""
    go.t, go.moves, go.behind, go.stop_s = 0.0, [], 9.0, math.inf
    monkeypatch.setattr(pg, "time", SimpleNamespace(**{k: getattr(time, k) for k in ("time", "sleep", "strftime", "localtime", "time_ns", "monotonic_ns")}, monotonic=lambda: go.t))

    async def look():
        go.t += 2.0
        if go.t > go.stop_s:
            raise pg.End("STOP")
        seen = go.at(go.t)
        lens = go.shape.lens(go.pose)
        go.sure = seen != "hidden" and lens <= pg.SURE_LENS_M
        go.seen = {"stops": [] if seen in (None, "hidden") else [seen] if go.sure else ["not_read"]}
        return seen != "hidden"

    async def shift(m, k=0.0):
        m = max(m, -go.behind)
        if abs(m) < pg.ROOM_M:
            return False
        go.moves.append((round(go.t), round(m, 2)))
        go.pose = (go.pose[0] + m, *go.pose[1:])

    async def align():
        go.moves.append((round(go.t), "drive"))
        go.pose = (-(0.28 + go.shape.axle_tip), 0.0, 0.0)
        return "arrived"

    go.look, go.shift, go.align = look, shift, align
    return go


@pytest.mark.parametrize("what", ["blade_way", "opening_blocked"])
def test_someone_who_walks_by_for_2_s_is_waited_for_and_nothing_is_moved(looks_on, what, capsys):
    looks_on.at = lambda t: what if t < 4.0 else None
    assert asyncio.run(looks_on.run()) == "in"
    assert looks_on.moves == [] and looks_on.t == 4.0 and len(looks_on.did) == 1
    assert "치우거나 비키면 스스로 이어 갑니다 (0 s 째 기다립니다)" in capsys.readouterr().out


@pytest.mark.parametrize("hides", [False, True])
def test_someone_who_stands_there_for_30_s_and_goes_is_waited_for(looks_on, hides):
    """Once back after 10 s and up to it again; it goes in by itself when they are gone, whether they hid the pallet whole or not."""
    looks_on.at = lambda t: None if t > 30.0 else "hidden" if hides and t > 2.0 else "blade_way"
    assert asyncio.run(looks_on.run()) == "in"
    assert [m for _, m in looks_on.moves].count(-0.3) == 1 and looks_on.moves[0][0] == 12
    assert len(looks_on.did) == 1 and 30.0 < looks_on.t <= 36.0


@pytest.mark.parametrize("behind", [9.0, 0.0])
def test_a_thing_that_stays_is_never_gone_in_on_and_waited_for_till_the_stop(looks_on, behind):
    looks_on.at, looks_on.stop_s, looks_on.behind = lambda t: "blade_way", 1800.0, behind
    with pytest.raises(pg.End, match="STOP"):
        asyncio.run(looks_on.run())
    assert looks_on.did == [] and looks_on.moves == ([(12, -0.3), (14, 0.23)] if behind else [])  # up to where the last look was sure


def test_a_leg_of_the_pallet_before_the_blades_is_lined_up_for_and_not_waited_for(looks_on):
    """Nudged while it was waited for: the way straight on is blocked by the pallet itself till the truck is lined up again."""
    def at(t):
        if t == 4.0:
            looks_on.pose = (looks_on.pose[0], 0.05, 0.0)
        return "blade_way" if t < 4.0 or looks_on.pose[1] else None

    looks_on.at = at
    assert asyncio.run(looks_on.run()) == "in" and looks_on.moves == [(4, "drive")]


@pytest.mark.parametrize("off", [0.0, 0.05])
def test_gone_back_it_does_not_drive_up_to_a_thing_before_the_stand(looks_on, monkeypatch, off):
    """Nor to line up, off the line (Codex): before the stand it is no leg of the pallet."""
    monkeypatch.setattr(pg, "SURE_LENS_M", 1.2)  # read for sure from there too
    monkeypatch.setattr(looks_on, "nothing_before", lambda p, way: looks_on.t > 40.0)

    def at(t):
        if t == 14.0:
            looks_on.pose = (looks_on.pose[0], off, 0.0)
        return "blade_way" if t < 60.0 else None

    looks_on.at = at
    assert asyncio.run(looks_on.run()) == "in" and looks_on.moves == [(12, -0.3), (42, "drive")]


def test_the_thing_gone_and_the_pallet_not_read_from_farther_back_it_is_not_waited_for_for_good(looks_on):
    """What it does with any pallet not read comes after a minute (Codex)."""
    looks_on.at = lambda t: "blade_way" if t <= 12.0 else "hidden"
    assert asyncio.run(looks_on.run()) == "not_read" and looks_on.did == [] and 74.0 < looks_on.t < 100.0


def test_gone_back_from_farther_off_a_rough_look_brings_it_no_farther_on_than_it_stood(looks_on):
    looks_on.pose = (-(0.42 + looks_on.shape.axle_tip), 0.0, 0.0)
    looks_on.at, looks_on.stop_s = lambda t: "blade_way", 40.0  # Codex: 37 cm on after 30 back
    with pytest.raises(pg.End):
        asyncio.run(looks_on.run())
    assert looks_on.moves[:2] == [(12, -0.3), (14, 0.3)] and looks_on.did == []


def test_a_thing_before_the_stand_is_waited_for_from_the_first_look_on(looks_on, monkeypatch):
    looks_on.pose = (-(0.45 + looks_on.shape.axle_tip), 0.0, 0.0)  # farther than it goes in from: it would drive up (Codex)
    monkeypatch.setattr(looks_on, "nothing_before", lambda p, way: looks_on.t > 6.0)
    looks_on.at = lambda t: "blade_way" if t <= 6.0 else None
    assert asyncio.run(looks_on.run()) == "in" and looks_on.moves[0][0] == 8


def test_each_thing_is_waited_for_from_its_own_beginning(looks_on):
    """Two of 2 s with a drive between: neither is reason to go back."""
    def at(t):
        if t == 4.0:
            looks_on.pose = (looks_on.pose[0], 0.05, 0.0)
        if t == 6.0:
            looks_on.t += 15.0
        return "blade_way" if t in (2.0, 6.0) else None

    looks_on.at = at
    assert asyncio.run(looks_on.run()) == "in" and looks_on.t > 20.0 and not any(m == -0.3 for _, m in looks_on.moves)


def test_a_way_in_that_was_not_begun_is_no_reason_to_go_back_once_more(looks_on):
    ways, into = [], looks_on.go_in

    async def go_in(goal):
        ways.append(goal)
        return "play" if len(ways) == 1 else await into(goal)

    looks_on.go_in, seen = go_in, []
    looks_on.at = lambda t: None if ways and seen.append(t) or len(seen) > 15 or t > 14.0 and not ways else "blade_way"
    assert asyncio.run(looks_on.run()) == "in" and len(ways) == 2
    assert [m for _, m in looks_on.moves].count(-0.3) == 1


def test_it_goes_back_only_so_far_as_the_wall_beside_it_leaves(looks_on):
    looks_on.tight, turned = "BESIDE", math.radians(4.0)
    tail = math.sin(turned) * 0.17 + math.cos(turned) * 0.33  # the rear corner from the axle's middle, to the side
    looks_on.pose = (*looks_on.pose[:2], turned)
    looks_on.bounds = type(looks_on.bounds)(looks_on.bounds.x_min_m, looks_on.bounds.x_max_m, -(tail + 0.02 + 0.010), 3.0)
    assert 0.0 < looks_on.back_beside(0.30) < 0.30
    looks_on.bounds = type(looks_on.bounds)(looks_on.bounds.x_min_m, looks_on.bounds.x_max_m, -tail, 3.0)
    assert looks_on.back_beside(0.30) == 0.0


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


@pytest.mark.parametrize("over, ends", [(0.0006, False), (0.015, False), (0.025, True)])
def test_a_stop_that_rolls_a_little_past_the_cap_is_no_failure(leg, monkeypatch, over, ends):
    """The mock of 2026-12-22: 0.6 mm past 29.0 cm with nothing driven any more, the forks in."""
    monkeypatch.setattr(leg.c, "check", lambda: None, raising=False)

    async def tick(self, want, deg, cmd_max=None):
        self.limits(stopping=want <= 0.0)

    monkeypatch.setattr(pg.ir.Drive, "tick", tick)
    monkeypatch.setattr(leg.c, "made_at", pg.time.monotonic, raising=False)
    monkeypatch.setattr(leg.c, "speed", lambda: 0.0, raising=False)
    monkeypatch.setattr(leg.c, "track", 0.53, raising=False)
    monkeypatch.setattr(leg, "bend", lambda: 0.0)
    leg.t0, leg.rolled[:] = pg.time.monotonic(), [leg.mean_cap + over] * 2
    if ends:
        with pytest.raises(pg.End, match="거리 상한"):
            asyncio.run(leg.tick(0.0, 0.0))
        return
    asyncio.run(leg.tick(0.0, 0.0))
    with pytest.raises(pg.End, match="거리 상한"):  # and still not while it drives
        asyncio.run(leg.tick(0.1, 0.0))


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


def test_a_look_that_keeps_failing_ends_it(go, monkeypatch):
    monkeypatch.setattr(pg, "LOOK_AGAIN_S", -1.0)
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


def test_a_look_with_the_forks_off_the_floor_says_so_and_goes_on(go, monkeypatch):
    import json
    import threading
    import time

    async def teleop(*_, **__):
        pass

    told, looks = [], go.a.looks
    monkeypatch.setattr(pg, "say", lambda text, big=False: told.append(text))
    go.c.check, go.c.q, go.c.teleop, go.c.hold = (lambda: None), (lambda: 0.0), teleop, 0.0
    (looks / "live.jpg").write_text("x")

    def camera():
        while not (looks / "ask.json").exists():
            time.sleep(0.01)
        me = json.loads((looks / "ask.json").read_text())["id"]
        (looks / "latest.json").write_text(json.dumps({"id": me, "stops": ["not_read"], "forks_up": [0.04, 0.374],
                                                       "rough": {"face": [2.28, 0.03, -0.03]}}))
        (looks / "answer.json").write_text(json.dumps({"id": me, "ok": False, "lines": ["x"]}))

    t = threading.Thread(target=camera, daemon=True)
    t.start()
    assert asyncio.run(pg.Go.look(go)) is True
    t.join(5)
    assert len(told) == 1 and "약 4 cm 떠 있음" in told[0] and "lift down" in told[0]


HELD = {"known": True, "ahead_m": 1.28, "left_m": 0.39, "move": "back", "move_m": 0.2}  # goto_drive.by_hand's: a box of the map

HELD_BY_SOMEBODY = {**HELD, "known": False}


class Console:
    """The console's side of the drive over the map: answers each request and moves the goto card on."""

    def __init__(self, *, snap=(0.0, 0.0, 0.0), end="arrived", **goto):
        self.asked, self.sent, self.snap_by, self.end = [], 0, snap, end
        self.state = {"mode": "PAUSED", "control_gen": 7, "goto": {"map_id": "m", "ready": True, **goto}}
        self.other = True
        self.ends, self.at, self.held = [], None, None  # each drive's end, ``end`` once they are used up; where it believes the truck stands
        self.first_gen, self.lease, self.gen, self.epoch = 7, None, None, "e"
        self.put = lambda *a, **k: None

    def check(self):
        pass

    async def send(self, msg):
        self.sent += 1

    async def must(self, kind, **f):
        self.asked.append((kind, f))
        g = self.state["goto"]
        if kind == "goto_set" and not f.get("confirm"):
            pose = None if self.snap_by is None else [v + d for v, d in zip((*f["goal"], f["yaw"]), self.snap_by, strict=True)]
            g["snap"] = {"goal_id": f["goal_id"], "pose": pose, "reason": "no_path", "confirm": pose is not None and max(self.snap_by) > 0.3}
            g["ended"] = {"goal_id": "another", "end": "arrived"}
        if kind == "lease_release":
            self.state["control_gen"] = 14 if self.other else 12  # another screen took the lease and gave it back before this state was read
            gid = [f for k, f in self.asked if k == "goto_set"][-1]["goal_id"]
            end, reason = self.ends.pop(0) if self.ends else (self.end, None)
            g["status"] = {"goal_id": gid, "pose": self.at}
            g["ended"] = {"goal_id": gid, "end": end, "reason": reason, "error_m": 0.04, "control_gen": 12, "held": self.held}
        return {"lease_id": "l", "control_gen": self.state["control_gen"]}


def there(tmp_path, c, **f):
    (tmp_path / "live.jpg").write_text("x")
    a = SimpleNamespace(**{**dict(repo=str(REPO), setup=pg.pl.setup(REPO), looks=tmp_path, kind="go", until="in", lift_cm=6.0, pallet=[4.0, 1.0, 90.0]), **f})
    asyncio.run(pg.goto(c, a))
    return a


def test_a_trailers_walls_go_with_the_pallets_goal_and_the_place_they_turned_is_judged_by_them(tmp_path):
    """Marked 4 deg off, 10 cm farther and 36 cm aside of the place by the walls: by the mark's own angle 0.51 m aside, and it ended there (Codex q108)."""
    c = Console()
    must = c.must

    async def turned(kind, **f):
        r = await must(kind, **f)
        if kind == "goto_set":
            x, y, w = 4.0, 1.0, math.radians(94.0)
            back = pg.BEFORE_M + pg.shape_of(pg.pl.setup(REPO), __import__("forklift_core.survey.pallet_align", fromlist=["x"])).axle_lens + 0.10
            c.at = [x - back * math.cos(w) - 0.36 * -math.sin(w), y - back * math.sin(w) - 0.36 * math.cos(w), w]
            c.state["goto"]["snap"].update(pose=c.at, squared_deg=4.0)
        return r

    c.must = turned
    a = there(tmp_path, c, beside=[0.43, 0.92], near_walls=True)
    assert c.asked[1][1]["beside"] == [0.43, 0.92] and a.start[1] == pytest.approx(-0.36, abs=1e-6) and a.start[2] == pytest.approx(0.0, abs=1e-9)


def test_the_drive_over_the_map_goes_round_the_pallet_and_ends_before_it(tmp_path):
    c = Console()
    a = there(tmp_path, c)
    assert [k for k, _ in c.asked] == ["lease_request", "goto_set", "lease_release"] and c.asked[2][1] == {"handoff": "goto"}
    f, shape = c.asked[1][1], pg.shape_of(a.setup, __import__("forklift_core.survey.pallet_align", fromlist=["x"]))
    assert f["goal"] == pytest.approx([4.0, 1.0 - pg.BEFORE_M - shape.axle_lens]) and f["yaw"] == pytest.approx(math.pi / 2)
    assert f["avoid"][0] == pytest.approx([4.0, 1.0 + shape.depth / 2, math.pi / 2, shape.depth, shape.width])
    assert a.start == pytest.approx((-(pg.BEFORE_M + shape.axle_lens), 0.0, 0.0), abs=1e-9)
    # nothing held, and the lease that follows is judged on the generation the goal ended with, not the state's: whoever
    # came between is found (Codex r1 P1)
    assert c.lease is None and c.gen is None and c.first_gen == 12


@pytest.mark.parametrize("end", ["failed", "stopped", "returned"])
def test_only_an_arrival_goes_on_to_the_align(tmp_path, end, monkeypatch):
    monkeypatch.setattr(pg, "WAY_S", -1.0)
    with pytest.raises(pg.End, match="도착으로 끝나지"):
        there(tmp_path, Console(end=end))


def test_a_long_drive_that_loses_its_place_is_tried_again_too(tmp_path, soon, monkeypatch):
    """Codex 2026-12-31: over 300 s on the way, then lost: ended there, for the time it had driven."""
    class Aged(pg.Way):
        def __init__(self):
            super().__init__()
            self.since -= 10.0

    monkeypatch.setattr(pg, "Way", Aged)
    c = Console()
    c.ends = [("failed", "lost")]
    there(tmp_path, c)
    assert len([1 for k, _ in c.asked if k == "goto_set"]) == 2


def test_a_drive_waiting_to_be_tried_again_is_not_sent_over_a_persons_own_goal(tmp_path, soon):
    """Codex 2026-12-31: the person took the truck, sent it elsewhere and gave it back while this one waited."""
    c = Console()
    c.ends = [("driving", None)]

    def check():
        if (c.state["goto"].get("ended") or {}).get("end") == "driving":
            c.state["goto"]["ended"] = {"goal_id": "the persons", "end": "arrived", "control_gen": 20}

    c.check = check
    with pytest.raises(pg.End, match="다른 곳으로"):
        there(tmp_path, c)
    assert len([1 for k, _ in c.asked if k == "goto_set"]) == 1


def test_the_drive_over_the_map_ends_short_of_a_pallet_put_down_off_its_mark(tmp_path):
    """The lidar does not see it: 0.3 m and 15 deg off its mark, and the drive itself 9 cm and 3 deg off."""
    from forklift_core.planning.geometry import (
        Bounds,
        Footprint,
        FootprintCollisionChecker,
        Rectangle,
    )

    c = Console()
    there(tmp_path, c)
    f = c.asked[1][1]
    x, y, w, long, wide = f["avoid"][0]
    for deg in (-15, 0, 15):
        for at in range(0, 360, 15):
            u, v = w + math.radians(deg), math.radians(at)
            face = x - long / 2 * math.cos(w) + 0.3 * math.cos(v), y - long / 2 * math.sin(w) + 0.3 * math.sin(v)
            box = Rectangle(face[0] + long / 2 * math.cos(u), face[1] + long / 2 * math.sin(u), long, wide, u)
            room = FootprintCollisionChecker([box], Footprint(1.29, 0.17, 0.36), Bounds(-20, 20, -20, 20))
            for off in range(0, 360, 45):
                for turned in (-3, 3):
                    p = f["goal"][0] + 0.09 * math.cos(math.radians(off)), f["goal"][1] + 0.09 * math.sin(math.radians(off))
                    assert room.free((*p, f["yaw"] + math.radians(turned))), (deg, at, off, turned)


def test_a_goal_the_map_moved_is_confirmed_where_it_can_be_aligned_from(tmp_path):
    c = Console(snap=(0.4, 0.1, 0.0))
    a = there(tmp_path, c)
    assert c.asked[2][1]["confirm"] and c.asked[2][1]["snap_pose"] == pytest.approx([4.4, 1.1 - pg.BEFORE_M - 0.959, math.pi / 2], abs=1e-3)
    assert a.start[1] == pytest.approx(-0.4)


@pytest.mark.parametrize("c,why", [
    (dict(snap=(0.7, 0.0, 0.0)), "못 맞춤"), (dict(snap=(0.0, 0.0, 0.5)), "못 맞춤"), (dict(snap=(0.0, -1.2, 0.0)), "못 맞춤"), (dict(snap=(0.0, 0.3, 0.0)), "못 맞춤"),
    (dict(snap=None), "길이 없음"), (dict(map_id=None), "지도 이동")])
def test_nothing_is_handed_over_for_a_spot_it_cannot_align_from(tmp_path, c, why, monkeypatch):
    monkeypatch.setattr(pg, "WAY_S", -1.0)
    c = Console(**c)
    with pytest.raises(pg.End, match=why):
        there(tmp_path, c)
    assert "lease_release" not in [k for k, _ in c.asked]


def test_the_drive_over_the_map_starts_with_the_camera_on_only(tmp_path):
    c = Console()
    (tmp_path / "live.jpg").write_text("x")
    import os

    os.utime(tmp_path / "live.jpg", (1, 1))
    a = SimpleNamespace(looks=tmp_path, kind="go", until="in")
    with pytest.raises(pg.End, match="카메라"):
        asyncio.run(pg.goto(c, a))
    assert not c.asked


def test_a_pallet_straight_ahead_is_marked_from_where_the_truck_stands(tmp_path):
    c = Console(localize={"status": "accepted", "pose": [1.0, -0.5, math.pi / 2]})
    a = there(tmp_path, c, pallet=None, ahead=3.0)
    assert a.pallet == pytest.approx([1.0, -0.5 + 1.29 + 3.0, 90.0], abs=0.005)
    assert c.asked[1][1]["goal"] == pytest.approx([1.0, a.pallet[1] - pg.BEFORE_M - 0.959], abs=0.005)
    assert "3.0 m" in pg.plan(SimpleNamespace(kind="go", pallet=None, ahead=3.0, until="near", lift_cm=6.0))[0]


def test_a_warned_person_is_not_counted_to_again():
    """The steering is held as it stands, as the count's first line does."""
    did = []

    async def neutral(s):
        did.append(s)

    c = SimpleNamespace(q=lambda: 0.1, hold_of=lambda q: q * 2, hold=None, neutral=neutral)
    asyncio.run(pg.warned(c))
    assert c.hold == pytest.approx(0.2) and sum(did) <= 0.2


@pytest.mark.parametrize("argv", [["go"], ["go", "--ahead", "0.5"], ["go", "--ahead", "nan"], ["align", "--ahead", "3"],
                                  ["go", "--ahead", "3", "--pallet", "1", "2", "3"]])
def test_what_names_no_one_pallet_is_refused(monkeypatch, argv):
    monkeypatch.setattr(pg.sys, "argv", ["pallet_go.py", *argv])
    with pytest.raises(SystemExit):
        pg.main()


@pytest.mark.parametrize("past, deg, said", [(0.054, 0.0, "뒤로 5.4 cm"), (0.047, 3.0, "뒤로 5.[12] cm")])
def test_forks_out_behind_the_pallet_do_not_lift_it(go, past, deg, said):
    yaw = pg.math.radians(deg)
    go.pose = (go.shape.depth + past - go.shape.axle_tip * pg.math.cos(yaw), 0.0, yaw)
    with pytest.raises(pg.End, match=said):
        asyncio.run(pg.raise_forks(go.c, None, go.a, go))


@pytest.mark.parametrize("deep,cm,held,said", [(0.27, 6.0, 1.0, None), (0.21, 6.0, 1.0, "들지 않음"), (0.225, 10.0, 1.0, None), (0.27, 6.0, 0.5, None),
                                                (0.27, 18.0, 1.0, None), (0.27, 22.0, 1.0, "승강 끝")])
def test_the_forks_go_up_by_drive_time_once_they_are_in(go, monkeypatch, deep, cm, held, said):
    from forklift_core.plant.lift_timed import load_lift_timed

    t, presses = load_lift_timed(REPO / "config/real/lift_timed.yaml"), []

    async def run_lift(c, st, way, seconds):
        presses.append((way, seconds))
        c.press, c.cut = (0, 0, seconds * held), None

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    go.pose, go.a.lift_cm, go.c.state = (deep - go.shape.axle_tip, 0.0, 0.0), cm, {"battery": {"v": None}}
    run = pg.raise_forks(go.c, None, go.a, go)
    if said:
        with pytest.raises(pg.End, match=said):
            asyncio.run(run)
        return
    asyncio.run(run)
    assert {w for w, _ in presses} == {"up"} and max(s for _, s in presses) <= 2.5
    if held < 1.0:  # gone on with, no more than was asked
        assert len(presses) > 2 and sum(s for _, s in presses) * held < t.floor_delay_s + cm / 100 / t.up_mps + 0.02
        return
    assert sum(s for _, s in presses) == pytest.approx(t.floor_delay_s + cm / 100 / t.up_mps, abs=0.03)


@pytest.mark.parametrize("cut, drove, ends", [(1, 0.0, None), (6, 0.0, None), (6, 0.08, None), (1, None, "시작되지"), (999, 0.0, "안 움직임")])
def test_a_press_that_never_began_is_pressed_again_until_the_lift_stands_too_long(go, monkeypatch, cut, drove, ends):
    """By what the board's own record says it drove, however often; where that says nothing, or it stands too long, the round begins it again."""
    did, asked = [], []

    async def run_lift(c, st, way, seconds):
        did.append("press")
        asked.append(seconds)
        if len(asked) <= cut:
            raise pg.s.NotBegun("누름이 시작되지 않음: release_first")
        c.press = (0, 0, seconds)

    async def neutral(_s):
        did.append("let go")
        await asyncio.sleep(0.01)

    monkeypatch.setattr(pg, "STILL_S", 0.2)
    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    monkeypatch.setattr(pg, "lift_drove", lambda a, since, until, **k: drove)
    monkeypatch.setattr(go.c, "neutral", neutral, raising=False)
    go.pose, go.a.lift_cm, go.c.state = (0.275 - go.shape.axle_tip, 0.0, 0.0), 6.0, {"battery": {"v": None}}
    if ends is None:
        asyncio.run(pg.raise_forks(go.c, None, go.a, go))
        assert asked == pytest.approx([asked[0] - drove * i for i in range(cut + 1)], abs=0.011)
    else:
        with pytest.raises(pg.s.Passing, match=ends):
            asyncio.run(pg.raise_forks(go.c, None, go.a, go))
        assert len(asked) == 1 or cut == 999
    assert "press press" not in " ".join(did)


def test_a_press_cut_before_the_page_showed_it_goes_on_with_the_rest(go, monkeypatch, tmp_path):
    """The mock of 2026-12-24: the board drove the lift for 80 ms, the bridge's late state cut it, and the page, a state
    every 50 ms, had not shown the press begun. The record says how long it drove: the rest is pressed, nobody is asked."""
    asked, drove = [], 0.08
    (tmp_path / "run").mkdir()
    go.a.runs_dir = str(tmp_path)

    def record(t0):
        """The board's states (one per 10 ms) and the bridge's cycles (20 ms): driven from +30 ms, cut at +110 ms."""
        rows = [{"t": "state", "boot_id": 7, "state_slot": i, "host_ns": t0 + (i - 20) * 10_000_000, "mcu_time_us": i * 10_000,
                 "duty_e4": [0, 0, 0, -4000 if 23 <= i < 31 else 0]} for i in range(60)]
        for i in range(30):
            on = 11 <= i < 15
            why = None if on else "state_delay_over_budget" if 15 <= i < 23 else "release_first" if i >= 23 else "no_input"
            rows.append({"now_ns": t0 + (i - 10) * 20_000_000, "cycle_gap_ms": 20.0,
                         "lift": {"mode": "lower" if on else "keep", "dir": 1 if i >= 10 else 0, "lower_why": why}})
        (tmp_path / "run" / "teleop.jsonl").write_text("".join(pg.json.dumps(r) + "\n" for r in rows))

    async def run_lift(c, st, way, seconds):
        asked.append(seconds)
        if len(asked) == 1:
            t0 = pg.time.monotonic_ns()
            pg.time.sleep(0.4)
            record(t0)
            raise pg.s.NotBegun("누름이 시작되지 않음: release_first")
        c.press = (0, 0, seconds)

    async def neutral(_s):
        pass

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    monkeypatch.setattr(go.c, "neutral", neutral, raising=False)
    go.pose, go.a.lift_cm, go.c.state = (0.275 - go.shape.axle_tip, 0.0, 0.0), 6.0, {"battery": {"v": None}}
    asyncio.run(pg.raise_forks(go.c, None, go.a, go))
    assert len(asked) == 2 and asked[1] == pytest.approx(asked[0] - drove, abs=0.015)


@pytest.mark.parametrize("recorded", [True, False])
@pytest.mark.parametrize("why, cuts", [("state_delay_over_budget", 1), ("stand_unconfirmed", 5), (None, 2)])
def test_a_raise_that_was_cut_short_goes_on_with_the_rest_of_its_time(go, monkeypatch, tmp_path, why, cuts, recorded):
    """Whatever cut it and however often: by the time the board drove, 80 ms more than the page saw; where the record does not
    say, by the page's and a state's 0.1 s."""
    asked, put = [], []

    async def run_lift(c, st, way, seconds):
        short = len(asked) < cuts
        asked.append(seconds)
        c.press, c.cut = (0, 0, 0.11 if short else seconds), "release_first" if short else None

    (tmp_path / "run").mkdir()
    (tmp_path / "run" / "teleop.jsonl").write_text("")
    go.a.runs_dir = str(tmp_path)
    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    monkeypatch.setattr(pg.s, "press_cut", lambda rec, since, way: None if why is None else (why, 0.19))
    monkeypatch.setattr(pg, "lift_drove", lambda a, since, until, **k: 0.19 if recorded else None)
    monkeypatch.setattr(go.c, "put", lambda kind, **f: put.append((kind, f)))
    go.pose, go.a.lift_cm, go.c.state = (0.275 - go.shape.axle_tip, 0.0, 0.0), 6.0, {"battery": {"v": None}}
    asyncio.run(pg.raise_forks(go.c, None, go.a, go))
    assert asked == pytest.approx([asked[0] - (0.19 if recorded else 0.21) * i for i in range(cuts + 1)], abs=0.011)
    assert [f["why"] for k, f in put if k == "press_cut"] == [why or "release_first"] * cuts  # told every time


def test_a_press_a_person_or_a_fault_ended_is_not_gone_on_with(go, monkeypatch):
    """STOP, the lease taken, an overcurrent, a driver's fault: the watch (``check``) ends the run at the release."""
    asked = []

    async def run_lift(c, st, way, seconds):
        asked.append(seconds)
        raise pg.s.NotBegun("누름이 시작되지 않음: not_armed")

    async def neutral(_s):
        raise pg.End("결함: OVERCURRENT_H")

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    monkeypatch.setattr(go.c, "neutral", neutral, raising=False)
    go.pose, go.a.lift_cm, go.c.state = (0.275 - go.shape.axle_tip, 0.0, 0.0), 6.0, {"battery": {"v": None}}
    with pytest.raises(pg.End, match="OVERCURRENT_H"):
        asyncio.run(pg.raise_forks(go.c, None, go.a, go))
    assert len(asked) == 1


@pytest.mark.parametrize("hole, last, lost, want", [((), "keep", None, ("state_delay_over_budget", 0.19)), ((60,), "keep", None, None),
                                                    (range(0, 20), "keep", None, None), ((), "lower", None, None), ((), "keep", 21, None)])
def test_what_cut_a_press_and_how_long_it_drove_are_the_bridges_and_the_boards(tmp_path, hole, last, lost, want):
    """The first reason, not the later ones; not without every state or the cycle that ended it, nor while the bridge still raises."""
    t0 = 5_000_000_000
    rows = [{"t": "state", "boot_id": 7, "state_slot": (65500 + i) % 65536, "host_ns": t0 + i * 10_000_000,
             "mcu_time_us": (2**32 - 300_000 + i * 10_000) % 2**32, "duty_e4": [0, 0, 0, 6000 if 25 <= i < 44 else 0]}
            for i in range(101) if i not in hole]
    why = {21: "state_delay_over_budget"}
    rows += [{"now_ns": t0 + i * 20_000_000, "cycle_gap_ms": 20.0, "lift": {"mode": "lower" if 11 <= i < 21 else last if i >= 21 else "keep", "dir": 1,
                                                      "lower_why": None if 11 <= i < 21 else why.get(i, "release_first")}}
             for i in range(50) if i != lost]
    (tmp_path / "teleop.jsonl").write_text("".join(pg.json.dumps(r) + "\n" for r in rows))
    got = pg.s.press_cut(tmp_path / "teleop.jsonl", t0 + 150_000_000)
    assert got == (want if want is None else (want[0], pytest.approx(want[1])))


def test_a_lift_that_cannot_be_is_said_before_anything_moves(tmp_path):
    (tmp_path / "live.jpg").write_text("x")
    a = SimpleNamespace(repo=str(REPO), looks=tmp_path, kind="go", until="lift", lift_cm=22.0)
    with pytest.raises(pg.End, match="승강 끝"):
        asyncio.run(pg.ready(None, a))


@pytest.mark.parametrize("v, gone", [(0.102, 0.052), (0.132, 0.071)])
def test_the_stops_own_way_goes_by_how_long_the_command_takes_down(leg, monkeypatch, v, gone):
    """Two stops of the mock of 2026-12-22, 0.10 m/s wanted: one at it, one 0.03 over it after a stop of the bridge's
    (by v^2 / 2a that one was told to stop 3 cm early)."""
    monkeypatch.setattr(leg.c, "speed", lambda: v, raising=False)
    monkeypatch.setattr(leg.c, "made_at", lambda: pg.time.monotonic(), raising=False)
    leg.v = 0.10
    monkeypatch.setattr(pg.d, "ACC", 0.10)
    monkeypatch.setattr(pg, "LAG_S", 0.0)  # the mock's wheels are not behind
    assert gone - 0.006 < leg.ahead() < gone + 0.002


@pytest.mark.parametrize("v, gone", [(0.10, 0.027), (0.23, 0.11)])
def test_the_stops_own_way_is_the_trucks(leg, monkeypatch, v, gone):
    """The truck's stops with 0.30 m/s2, 2026-12-29 (17 of them; the slow one a single sample)."""
    monkeypatch.setattr(leg.c, "speed", lambda: v, raising=False)
    monkeypatch.setattr(leg.c, "made_at", lambda: pg.time.monotonic(), raising=False)
    leg.v = v
    assert leg.ahead() == pytest.approx(gone, abs=0.01)


@pytest.fixture
def no_wait(monkeypatch):
    async def sleep(_s):
        pass
    monkeypatch.setattr(pg.asyncio, "sleep", sleep)


def test_a_drive_that_missed_is_gone_on_from_where_it_stands(tmp_path, no_wait):
    c = Console()
    c.other, c.ends = False, [("failed", "stalled"), ("arrived", None)]
    there(tmp_path, c)
    assert [k for k, _ in c.asked] == ["lease_request", "goto_set", "lease_release"] * 2
    c = Console()
    c.ends, c.at = [("failed", "goal_missed")], (4.2, 1.0 - 1.4 - 0.959, math.pi / 2 + 0.1)  # the pallet is seen from there
    a = there(tmp_path, c)
    assert len(c.asked) == 3 and a.start == pytest.approx((-(1.4 + 0.959), -0.2, 0.1), abs=0.01)


@pytest.fixture
def soon(monkeypatch):
    """The waits between two drives and the time without getting on, short."""
    monkeypatch.setattr(pg, "WAY_S", 0.6)
    monkeypatch.setattr(pg, "REST_S", (0.01, 0.02))


@pytest.mark.parametrize("end", [("failed", x) for x in ("goal_missed", "lost", "place_ambiguous", "no_path", "arm_refused")]
                         + [("stopped", "goto_watch_lost")])  # a stop that let go of itself: the mode never was STOPPED
def test_a_drive_that_failed_is_tried_again_until_it_gets_nowhere_for_long(tmp_path, soon, monkeypatch, end):
    c, n = Console(), 5
    if end[0] == "stopped":  # looked at for a second each time, for the STOPPED that may still come
        n = 2
        monkeypatch.setattr(pg, "WAY_S", 2.5)
    c.other, c.ends = False, [end] * n + [("arrived", None)]
    there(tmp_path, c)
    assert len(c.asked) == 3 * (n + 1)
    c = Console()
    c.other, c.ends = False, [end] * 999
    with pytest.raises(pg.End, match=f"도착으로 끝나지.*{end[1]}"):
        there(tmp_path, c)
    assert len(c.asked) >= 3 * 3


@pytest.mark.parametrize("ends, moves, drives", [
    (["way_blocked"] * 9, 0.0, 2), (["way_blocked"], 0.0, 2), (["way_blocked", "no_path", "way_blocked"], 0.0, 4), (["way_blocked"] * 4, 0.2, 5)])
def test_a_way_held_twice_at_one_spot_calls_a_person_at_once(tmp_path, soon, ends, moves, drives):
    """Mixed round 35 (mock, 2027-01-01): four drives of two minutes each from one spot beside a box, both gears refused, then a person."""
    c, was, n = Console(), Console.must, []
    c.other, c.ends, c.held = False, [("failed", e) for e in ends] + [("arrived", None)], HELD

    async def must(kind, **f):
        if kind == "lease_release":
            n.append(1)
            c.at = (4.0 + moves * len(n), -9.0, math.pi / 2)
        return await was(c, kind, **f)

    c.must = must
    if len(ends) == 9:
        with pytest.raises(pg.NotThere, match="way_blocked.*2 번.*두 번 막혔습니다. 차의 왼쪽 앞에 있는 지도의 물건에 막힘.*뒤로 0.20 m 쯤"):
            there(tmp_path, c)
    else:
        there(tmp_path, c)
    assert len(n) == drives


def test_held_again_is_at_one_spot_and_heading_on_the_way_to_one_goal():
    """Codex q133: turned 6 deg its tips are 13 cm elsewhere, and a loaded truck's second goal is another way."""
    here, goal = (1.0, 2.0, 0.5), (4.0, 2.0, 0.0)
    for at, to, again in ((here, goal, True), ((1.05, 2.0, 0.52), goal, True), ((1.0, 2.0, 0.6), goal, False), ((1.15, 2.0, 0.5), goal, False),
                          (here, (4.0, 2.0, 0.1), False), (None, goal, False)):
        way = pg.Way()
        assert not way.held_again("way_blocked", here, goal, True) and way.held_again("way_blocked", at, to, True) is again


@pytest.mark.parametrize("held", [None, {**HELD, "known": False}])
def test_what_the_map_does_not_have_is_waited_for_till_it_walks_off(tmp_path, soon, capsys, held):
    """Lead 2027-01-02: a person who stood in the way for four minutes and stepped aside must not find the round ended."""
    c = Console()
    c.at, c.held = (4.0, -9.0, math.pi / 2), held
    c.other, c.ends = False, [("failed", "way_blocked")] * 5 + [("arrived", None)]
    there(tmp_path, c)
    assert len(c.asked) // 3 == 6
    assert ("차의 왼쪽 앞에 있는 지도에 없던 것에 막힘" in capsys.readouterr().out) is (held is not None)


@pytest.mark.parametrize("ahead, left, says", [(1.28, -0.4, "오른쪽 앞"), (0.5, 0.4, "왼쪽 옆"), (-0.2, 0.1, "차의 뒤에"), (1.3, 0.0, "차의 앞에"), (-0.1, 0.4, "왼쪽 뒤")])
def test_where_what_held_the_way_stands_is_told_from_the_truck(ahead, left, says):
    assert says in pg.held_by({**HELD, "ahead_m": ahead, "left_m": left})
    assert pg.move_by(HELD) == "손으로 뒤로 0.20 m 쯤" and "떨어지게" in pg.move_by({**HELD, "move": None, "move_m": None})


def test_somebody_in_the_way_has_as_long_where_the_way_is_given_up_sooner(tmp_path, soon, monkeypatch):
    """Codex q134: the way home that turns on the spot is tried for 30 s, and a person stood there for four minutes."""
    for known, ends in ((False, False), ("once", False), (None, True)):
        monkeypatch.setattr(pg, "WAY_S", 0.0)
        c = Console()
        c.at, c.held = (4.0, -9.0, math.pi / 2), None if known is None else {**HELD, "known": False}
        c.other, c.ends = False, [("failed", "way_blocked")] * 4 + [("arrived", None)]
        if known == "once":  # a look not sent the second time (Codex q135): ended 54 s on
            was, n = c.must, []

            async def must(kind, **f):
                n.extend([1] * (kind == "lease_release"))
                c.held = HELD_BY_SOMEBODY if len(n) == 1 else None
                return await was(kind, **f)

            c.must, c.ends = must, [("failed", "way_blocked"), *[("failed", "fix_not_sent")] * 3, ("arrived", None)]
        if ends:
            with pytest.raises(pg.NotThere):
                there(tmp_path, c)
        else:
            there(tmp_path, c)


@pytest.mark.parametrize("near, drives", [(1.0, 3), (-9.0, 2)])
def test_held_twice_near_the_pallet_it_is_looked_for_from_there_first(tmp_path, soon, monkeypatch, near, drives):
    """Codex q133: near it the camera may have it, and no drive is needed."""
    c, looks, real = Console(), [], pg.within
    c.at = (4.0, -9.0, math.pi / 2)
    c.state["goto"]["localize"] = {"status": "accepted", "pose": list(c.at)}
    c.other, c.ends, c.held = False, [("failed", "way_blocked")] * 2 + [("arrived", None)], HELD
    monkeypatch.setattr(pg, "within", lambda p, shape, zone: near > 0 if zone is pg.NEAR else real(p, shape, zone))

    async def look(c, a, shape, pa, p):
        looks.append(p)

    monkeypatch.setattr(pg, "here_already", look)
    if near > 0:
        there(tmp_path, c)
    else:
        with pytest.raises(pg.NotThere):
            there(tmp_path, c)
    assert len(looks) == drives == len(c.asked) // 3


def test_a_drive_that_comes_nearer_each_time_goes_on_past_that_time(tmp_path, soon, monkeypatch):
    monkeypatch.setattr(pg, "WAY_S", 0.3)
    monkeypatch.setattr(pg, "REST_S", (0.08, 0.08))
    c, was = Console(), Console.must
    c.other, c.ends, n = False, [("failed", "way_blocked")] * 9, []

    async def must(kind, **f):
        if kind == "lease_release":
            n.append(1)
            c.at = (4.0, -9.0 + 0.2 * len(n), math.pi / 2)
        return await was(c, kind, **f)

    c.must = must
    t0 = pg.time.monotonic()
    there(tmp_path, c)
    assert len(n) == 10 and pg.time.monotonic() - t0 > 0.6


@pytest.mark.parametrize("comes", [True, False])
def test_no_way_from_here_is_asked_for_again_with_the_lease_given_back(tmp_path, soon, comes):
    c, was = Console(snap=None), Console.must
    n = []

    async def must(kind, **f):
        if kind == "goto_set":
            n.append(1)
            c.snap_by = (0.0, 0.0, 0.0) if comes and len(n) == 4 else None
        if kind == "lease_release" and "handoff" not in f:  # nothing was driven
            c.asked.append((kind, f))
            return {}
        return await was(c, kind, **f)

    c.must = must
    if comes:
        a = there(tmp_path, c)
        assert a.start is not None and len(n) == 4 and [f for k, f in c.asked if k == "lease_release"] == [{}, {}, {}, {"handoff": "goto"}]
    else:
        with pytest.raises(pg.NoWay):
            there(tmp_path, c)
        assert len(n) > 2  # 0.2 s each for the state to be told, of the 0.6 s here


def test_a_spot_the_truck_cannot_stand_on_is_not_waited_for(tmp_path, soon):
    """The map's own answer to that spot, wherever the truck is."""
    c, was = Console(snap=None), Console.must

    async def must(kind, **f):
        r = await was(c, kind, **f)
        if kind == "goto_set":
            c.state["goto"]["snap"]["reason"] = "no_spot"
        return r

    c.must = must
    with pytest.raises(pg.NoWay, match="no_spot"):
        there(tmp_path, c)
    assert len(c.asked) == 2


@pytest.mark.parametrize("how", ["moved", "stop"])
def test_the_wait_for_a_way_ends_as_the_truck_is_moved_or_stopped(monkeypatch, how):
    c, n = Console(localize={"pose": [0.0, 0.0, 0.0]}), []

    def check():
        n.append(1)
        if len(n) == 3:
            if how == "moved":
                c.state["goto"]["localize"] = {"pose": [0.0, 0.1, 0.0]}
            else:
                c.state["mode"] = "STOPPED"

    c.check = check
    c.state["control_gen"], c.first_gen = 9, 7
    t0 = pg.time.monotonic()
    asyncio.run(pg.rest(c, 30.0))
    assert pg.time.monotonic() - t0 < 1.0 and c.first_gen == (9 if how == "moved" else 7)  # over a STOP nothing goes on


@pytest.mark.parametrize("why", ["lost", "place_ambiguous"])
def test_a_place_picked_and_the_lease_given_back_at_once_is_gone_on_with(tmp_path, no_wait, why):
    c = Console()  # another screen had the lease and gave it back before the next state was read
    c.ends = [("failed", why), ("arrived", None)]
    there(tmp_path, c)
    assert len(c.asked) == 6


class Refusing(Console):
    """The first ``n`` handovers refused; the place is settled again (or not) by the time it is looked at."""

    def __init__(self, n, reason="goto_not_ready", detail="place"):
        super().__init__()
        self.n, self.no, self.closed = n, {"reason": reason, "detail": detail}, False

    async def must(self, kind, **f):
        if kind == "lease_release" and ("handoff" not in f or self.n > 0):
            self.asked.append((kind, f))
            if "handoff" not in f:
                return {}
            self.n -= 1
            self.state["goto"]["ready"] = False
            raise pg.s.Refused(kind, self.no)
        return await super().must(kind, **f)

    def check(self):  # a person picked the place, or the next look settled it
        self.state["goto"]["ready"] = True


def test_a_place_in_doubt_at_the_handover_is_waited_for_and_the_way_asked_again(tmp_path):
    c = Refusing(1)
    a = there(tmp_path, c)
    assert [k for k, _ in c.asked] == ["lease_request", "goto_set", "lease_release", "lease_release", "lease_request", "goto_set", "lease_release"]
    assert [f for k, f in c.asked if k == "lease_release"] == [{"handoff": "goto"}, {}, {"handoff": "goto"}] and a.start is not None


@pytest.mark.parametrize("reason,detail", [("goto_not_ready", None), ("no_lease", None)])
def test_a_handover_refused_for_anything_else_ends_as_ever(tmp_path, reason, detail):
    c = Refusing(1, reason, detail)
    with pytest.raises(pg.End, match=f"lease_release 거부: {reason}"):
        there(tmp_path, c)
    assert [k for k, _ in c.asked] == ["lease_request", "goto_set", "lease_release"]  # no stop sent: the lease is still held


def test_a_place_in_doubt_as_the_goal_is_set_is_waited_for_too(tmp_path):
    c, was, no = Refusing(0), Refusing.must, ["place_undecided"]

    async def must(kind, **f):
        if kind == "goto_set" and no:
            c.asked.append((kind, f))
            raise pg.s.Refused(kind, {"reason": no.pop()})
        return await was(c, kind, **f)

    c.must = must
    assert there(tmp_path, c).start is not None
    assert [k for k, _ in c.asked] == ["lease_request", "goto_set", "lease_release"] * 2


def test_the_look_ahead_refused_for_the_place_alone_waits_for_it_too(tmp_path, monkeypatch):
    import pallet_put as pp

    c, was, no = Refusing(0), Refusing.must, ["place_undecided"]

    async def must(kind, **f):
        if kind == "goto_set" and no:
            raise pg.s.Refused(kind, {"reason": no.pop()})
        return await was(c, kind, **f)

    c.must = must
    monkeypatch.setattr(pp, "on_platform", lambda *a, **k: None)
    assert there(tmp_path, c, then=[1.0, 1.0, 90.0], aisle=None, beside=None).then is None and not no


@pytest.mark.parametrize("waited", [False, True])
def test_the_truck_moved_while_the_look_ahead_waited_is_looked_at_anew(tmp_path, monkeypatch, waited):
    looks, c = [], Console()

    async def here_already(*_):
        looks.append(1)
        return f"stand {len(looks)}"

    async def drop_ahead(c, a, until):
        c.first_gen += 2 * waited  # the lease was given back meanwhile

    monkeypatch.setattr(pg, "here_already", here_already)
    monkeypatch.setattr(pg, "drop_ahead", drop_ahead)
    c.state["goto"]["localize"] = {"status": "accepted", "pose": [0.0, 0.0, 0.0]}
    monkeypatch.setattr(pg, "take", lambda c: asyncio.sleep(0))
    monkeypatch.setattr(pg, "give_back", lambda c: asyncio.sleep(0))
    a = there(tmp_path, c, then=[1.0, 1.0, 90.0])
    assert a.start == f"stand {1 + waited}" and a.then is None


@pytest.mark.parametrize("said", [False, True])
@pytest.mark.parametrize("gone", [{"localize": {"status": "lost"}}, {"localize": {"status": "none"}}, {"child": False}])
@pytest.mark.parametrize("which", [0, 1])
def test_no_answer_comes_from_a_client_that_is_lost_or_begun_again_and_the_lease_is_given_back_for_it(tmp_path, monkeypatch, which, gone, said):
    """A person who can say where the truck is waited 127 s for the lease (whole run 2027-01-01). By itself: the same goal's answer. Said by a
    person: the console ended the goal, which is asked for anew. ``which``: the look ahead at the drop, or the drive's own goal."""
    import pallet_put as pp

    c, was, sets, order = Refusing(0), Refusing.must, [], []

    async def must(kind, **f):
        r = await was(c, kind, **f)
        g = c.state["goto"]
        order.append(kind)
        if kind == "goto_set":
            sets.append(f)
            g["goal"] = {"goal_id": f["goal_id"]}
            if len(sets) == which + 1:
                c.kept, g["snap"] = g["snap"], None
                g.update(ready=False, **gone)
        elif kind == "lease_release" and "handoff" not in f and getattr(c, "kept", None):
            g.update(localize={"status": "accepted", "pose": [0.0, 0.0, 0.0]}, child=True, **({"goal": None} if said else {"snap": c.kept}))
            c.kept = None
        return r

    c.must, began = must, time.monotonic()
    monkeypatch.setattr(pp, "on_platform", lambda *a, **k: None)
    a = there(tmp_path, c, then=[1.0, 1.0, 90.0], aisle=None, beside=None)
    assert a.start is not None and a.then is None and time.monotonic() - began < 10.0
    assert len(sets) == 2 + said and order.count("lease_request") == 2  # a lease taken only to be given back at once was judged from a state not yet told (Codex)
    drops = [f for f in sets if "outline" in f]
    assert len(drops) == 1 + (said and which == 0) and len({f["goal_id"] for f in sets}) == len(sets)


def test_a_place_that_opens_every_time_is_not_asked_for_without_end(tmp_path, soon):
    c = Refusing(10**6)
    c.other = False
    with pytest.raises(pg.NoPlace):
        there(tmp_path, c)
    assert len(c.asked) >= 4 and c.asked[-1] == ("lease_release", {"handoff": "goto"})


def test_a_stop_after_a_lost_place_is_not_driven_on_from(tmp_path, monkeypatch):
    c = Console()
    c.ends = [("failed", "lost")]

    async def sleep(_s):
        if "ended" in c.state["goto"] and c.state["goto"]["ended"].get("reason") == "lost":
            c.state["mode"] = "STOPPED"

    monkeypatch.setattr(pg.asyncio, "sleep", sleep)
    with pytest.raises(pg.End, match="STOP"):
        there(tmp_path, c)
    assert len(c.asked) == 3


class Driving(Console):
    """The drive over the map goes on until ``then`` says so: called at each look at the state."""

    def __init__(self, then, **f):
        super().__init__(**f)
        self.other, self.then, self.gid, self.closed, self.state_at = False, then, None, False, pg.time.monotonic()

    async def must(self, kind, **f):
        r = await super().must(kind, **f)
        if kind == "lease_release":
            g = self.state["goto"]
            self.gid = g["ended"]["goal_id"]
            g["goal"], g["ended"] = {"goal_id": self.gid, "waiting": None}, None
        return r

    async def request(self, kind, **f):
        self.asked.append((kind, f))
        return {"t": "ack"}

    def arrive(self):
        self.state["goto"].update(goal=None, ended={"goal_id": self.gid, "end": "arrived", "reason": None, "error_m": 0.04, "control_gen": 12})

    def check(self):
        if self.gid is not None:
            self.then(self)
        if self.closed:
            raise pg.s.Passing("콘솔 연결이 끊김")


@pytest.mark.parametrize("how", ["ctrl_c", "too_long", "closed"])
def test_a_drive_the_program_lets_go_of_is_cancelled_and_one_its_link_broke_off_is_kept(tmp_path, monkeypatch, how):
    """The console keeps the goal and the truck waits for its page (feat/watch-waits): what is not meant to go on has to say so."""
    t0 = []

    def then(c):
        t0.append(1)
        if how == "ctrl_c" and len(t0) == 3:
            asyncio.current_task().cancel()
        c.closed = how == "closed" and len(t0) >= 3

    monkeypatch.setattr(pg, "GOTO_S", 0.3 if how == "too_long" else 900.0)
    c = Driving(then)
    with pytest.raises({"ctrl_c": asyncio.CancelledError, "too_long": pg.End, "closed": pg.s.Passing}[how]):
        there(tmp_path, c)
    assert [f for k, f in c.asked if k == "stop"] == ([] if how == "closed" else [{"source": "goto_cancel", "wait_s": 1.5}])


def test_the_time_a_goal_waits_for_its_page_does_not_count(tmp_path, monkeypatch):
    monkeypatch.setattr(pg, "GOTO_S", 0.4)
    t0 = pg.time.monotonic()

    def then(c):
        s_ = pg.time.monotonic() - t0
        if c.state["goto"]["goal"] is not None:
            c.state["goto"]["goal"]["waiting"] = {"why": "goto_watch_lost", "press": True} if s_ < 0.9 else None
            if s_ > 1.1:
                c.arrive()

    assert there(tmp_path, Driving(then)).start is not None


def test_a_gap_in_the_state_does_not_end_a_drive_another_program_makes(tmp_path):
    n = []

    def then(c):
        n.append(1)
        if len(n) == 8:
            c.arrive()
        elif len(n) > 2:
            raise pg.s.Passing("상태가 0.7 s 넘게 안 옴")

    assert there(tmp_path, Driving(then)).start is not None


@pytest.mark.parametrize("mine", [True, False])
def test_begun_again_it_watches_the_goal_it_left_waiting(tmp_path, monkeypatch, mine):
    first = Driving(lambda c: setattr(c, "closed", True))
    with pytest.raises(pg.s.Passing):
        there(tmp_path, first)
    f = next(f for k, f in first.asked if k == "goto_set")
    c = Driving(lambda c: c.arrive())
    c.gid = first.gid
    c.state["lease"] = {"holder": "goto", "handoff": "goto"}
    c.state["goto"]["goal"] = {"goal_id": first.gid, "goal": [f["goal"][0] + (0.0 if mine else 1.0), f["goal"][1]], "yaw": f["yaw"], "handed": True,
                               "watcher": pg.s.ME, "waiting": {"why": "goto_page_gone", "press": False}}
    monkeypatch.setattr(pg, "WAIT_S", 0.1)
    if mine:
        assert there(tmp_path, c).start is not None and c.asked == [] and c.first_gen == 12
    else:  # another place's: not this stage's to go on with
        c.then = lambda c: None
        with pytest.raises(pg.End, match="쥐고"):
            there(tmp_path, c)


class Stopped(Console):
    """A STOP on the way: the page has the mode and the lease until ``looks`` more states were read, then the person has
    cleared it and given the lease back (never, with ``looks`` None)."""

    def __init__(self, looks, **f):
        super().__init__(**f)
        self.looks, self.stopped, self.ends = looks, False, [("stopped", "wheel_stalled")]

    async def must(self, kind, **f):
        r = await super().must(kind, **f)
        if kind == "lease_release" and self.state["goto"]["ended"]["end"] == "stopped":
            self.stopped, self.state["mode"], self.state["lease"] = True, "STOPPED", {"holder": None}
        return r

    def check(self):
        if self.stopped and self.looks is not None:
            self.looks -= 1
            if self.looks == 1:  # cleared, the lease still the page's
                self.state.update(mode="PAUSED", lease={"holder": "page"}, control_gen=20)
            if self.looks == 0:
                self.state.update(lease={"holder": None}, control_gen=21)
                self.stopped = self.other = False
                self.state["control_gen"] = self.first_gen_wanted = 21


def test_a_stop_on_the_way_waits_for_a_person_and_goes_to_the_same_place(tmp_path, no_wait, capsys):
    c = Stopped(6)
    a = there(tmp_path, c)
    sets = [f for k, f in c.asked if k == "goto_set"]
    assert len(sets) == 2 and sets[0]["goal"] == sets[1]["goal"] and a.start is not None
    out = capsys.readouterr().out
    assert "정지를 풀고" in out and "반납" in out


def test_a_stop_cleared_at_once_goes_on_all_the_same(tmp_path, no_wait, monkeypatch):
    c = Stopped(None)
    n = []

    async def sleep(_s):
        n.append(1)
        if c.stopped and len(n) > 0:
            c.stopped = c.other = False
            c.state.update(mode="PAUSED", lease={"holder": None}, control_gen=21)
    monkeypatch.setattr(pg.asyncio, "sleep", sleep)
    was = c.must

    async def must(kind, **f):
        r = await was(kind, **f)
        if kind == "lease_release":
            n.clear()
        return r
    c.must = must
    there(tmp_path, c)
    assert len([k for k, _ in c.asked if k == "goto_set"]) == 2


def test_a_pallet_straight_ahead_stays_where_it_was_marked_after_a_stop(tmp_path, no_wait):
    c = Stopped(6)
    c.state["goto"]["localize"] = {"pose": [0.0, 0.0, 0.0]}
    was = c.must

    async def must(kind, **f):
        if kind == "lease_release":
            c.state["goto"]["localize"] = {"pose": [1.0, 0.0, 0.0]}
        return await was(kind, **f)
    c.must = must
    there(tmp_path, c, pallet=None, ahead=3.0)
    sets = [f for k, f in c.asked if k == "goto_set"]
    assert len(sets) == 2 and sets[0]["goal"] == sets[1]["goal"]
    assert json.loads((tmp_path / "pallet.json").read_text())["pallet"][0] == pytest.approx(4.29)


def test_a_stop_nobody_clears_moves_nothing_and_ends(tmp_path, no_wait, monkeypatch):
    monkeypatch.setattr(pg, "CLEAR_S", 0.05)
    c = Stopped(None)
    with pytest.raises(pg.End, match="정지를 풀고"):
        there(tmp_path, c)
    assert len(c.asked) == 3


def test_the_lease_a_page_holds_is_waited_for_and_never_over_a_stop(tmp_path, no_wait, monkeypatch):
    c = Console(lease=None)
    c.state["lease"] = {"holder": "page"}
    monkeypatch.setattr(pg, "WAIT_S", 0.05)
    with pytest.raises(pg.End, match="page 가 쥐고"):
        asyncio.run(pg.free(c))
    c.check = lambda: c.state.update(lease={"holder": None}, control_gen=9)
    asyncio.run(pg.free(c))
    assert c.first_gen == 9
    c.first_gen, c.state["lease"], c.check = 9, {"holder": "page"}, lambda: c.state.update(mode="STOPPED", control_gen=10)
    asyncio.run(pg.free(c))
    assert c.first_gen == 9  # what follows ends on it


@pytest.mark.parametrize("snap, why", [((0.0, 0.0, 0.0), None), ((0.7, 0.0, 0.0), "못 섬"), (None, "길이 없음")])
def test_the_drop_place_is_asked_for_before_anything_moves(tmp_path, snap, why):
    """With the loaded outline and the way back out of it; the pallet's own goal comes after."""
    c, n = Console(), []
    was = c.must

    async def must(kind, **f):
        n.append(kind)
        c.snap_by = snap if n.count("goto_set") == 1 else (0.0, 0.0, 0.0)
        return await was(kind, **f)

    c.must = must
    if why:
        with pytest.raises(pg.End, match=why):
            there(tmp_path, c, then=[2.0, -1.0, -90.0])
        assert "lease_release" not in n
        return
    there(tmp_path, c, then=[2.0, -1.0, -90.0])
    first, second = (f for k, f in c.asked if k == "goto_set")
    assert first["outline"][0] > 1.35 and first["back_m"] > 0.7 and first["avoid"] == [] and second["avoid"] and "outline" not in second


def test_the_drive_goes_round_the_other_pallets_loaded_and_empty(tmp_path):
    """Neither the LiDAR nor the map has them (HIL 2027-01-02: the load went over the next one of a row)."""
    c = Console()
    a = there(tmp_path, c, then=[2.0, -1.0, -90.0], others=[[4.0, 2.0, 90.0]])
    shape = pg.shape_of(a.setup, __import__("forklift_core.survey.pallet_align", fromlist=["x"]))
    first, second = (f for k, f in c.asked if k == "goto_set")
    want = pytest.approx([4.0, 2.0 + shape.depth / 2, math.pi / 2, shape.depth, shape.width])
    assert [first["others"], second["others"]] == [[want], [want]] and first["avoid"] == []


def near(tmp_path, monkeypatch, at, *, seen=None, fails=False, snap=(0.0, 0.0, 0.0), **f):
    """The drive over the map asked for with the truck at ``at`` by the map in the frame of the pallet marked at (0, 0, 0);
    ``seen``: the pose a look there reads (None: nothing)."""
    c, looks = Console(localize={"status": "accepted", "pose": list(at)}, snap=snap), []
    c.counts, c.m_per_count, c.track = lambda: [5, 5], None, None

    async def ask(c, a, expect, wait, on_m=0.0, n=None, taken=None):
        looks.append(expect)
        if fails:
            raise pg.NoLook("x")
        g = {"id": "look-1", "at": pg.time.time()}
        from forklift_core.survey import pallet_align as pa
        return g if seen is None else {**g, "face": list(pa.to_face(seen, -a.setup["rear_x"]))}

    monkeypatch.setattr(pg, "ask", ask)
    return c, looks, there(tmp_path, c, pallet=[0.0, 0.0, 0.0], **f)


@pytest.mark.parametrize("snap", [(0.0, 0.0, 0.0), None])
def test_a_pallet_read_from_where_the_truck_stands_needs_no_drive_over_the_map(tmp_path, monkeypatch, snap):
    """The truck of 2026-12-23: the tips 0.4 m before the pallet turned by 23 deg, and the map had no way to 1.5 m before it."""
    seen = (-1.61, 0.65, -0.39)
    c, looks, a = near(tmp_path, monkeypatch, (-1.74, -0.01, 0.0), seen=seen, snap=snap)  # turned about its face where it stands
    assert len(looks) == 1 and c.asked == [] and c.first_gen == 7
    assert a.start == pytest.approx(seen) and a.look == "look-1"
    kept = lambda: json.loads((tmp_path / "where.json").read_text())["look"]  # noqa: E731
    monkeypatch.setattr(pg, "boot", lambda a: 1)
    pg.keep_where(a, c, a.start)
    assert kept() == "look-1"
    c.counts = lambda: [6, 5]  # rolled since it was taken: not the next stage's any more
    pg.keep_where(a, c, a.start)
    assert kept() is None


def test_where_the_truck_stood_before_the_round_is_kept_once(tmp_path):
    c = Console(localize={"status": "accepted", "pose": [-6.0, 0.5, 0.1]})
    there(tmp_path, c)
    c = Console(localize={"status": "accepted", "pose": [0.0, 0.0, 0.0]})
    home = lambda: json.loads((tmp_path / "home.json").read_text())["pose"]  # noqa: E731
    assert home() == [-6.0, 0.5, 0.1]
    there(tmp_path, c)
    assert home() == [-6.0, 0.5, 0.1]


def test_the_drop_place_is_asked_for_there_too_and_the_lease_given_back(tmp_path, monkeypatch):
    async def drop_ahead(c, a, until):
        c.asked.append(("drop", {}))

    monkeypatch.setattr(pg, "drop_ahead", drop_ahead)
    was = Console.must

    async def must(self, kind, **f):
        if kind != "lease_release":
            return await was(self, kind, **f)
        self.asked.append((kind, f))
        self.state["control_gen"] = 9
        return {}

    monkeypatch.setattr(Console, "must", must)
    c, _, a = near(tmp_path, monkeypatch, (-1.70, 0.1, 0.0), seen=(-1.7, 0.1, 0.0), then=[2.0, -1.0, -90.0])
    assert [k for k, _ in c.asked] == ["lease_request", "drop", "lease_release"] and c.asked[2][1] == {}
    assert c.lease is None and c.gen is None and c.first_gen == 9 and a.start[0] == pytest.approx(-1.7)


@pytest.mark.parametrize("at, seen, fails, looks", [
    ((-4.0, 0.0, 0.0), (-4.0, 0.0, 0.0), False, 0), ((-1.7, 1.2, 0.0), None, False, 0), ((-1.7, 0.1, 1.2), None, False, 0),  # too far, aside, turned
    ((-1.7, 0.1, 0.0), None, False, 1), ((-1.7, 0.1, 0.0), None, True, 1),  # not read
    ((-1.7, 0.1, 0.0), (-2.4, 0.1, 0.0), False, 1), ((-1.6, 0.0, 0.0), (-1.6, 0.125, 0.35), False, 1), ((-1.7, 0.1, 0.0), (-1.2, 0.1, 0.0), False, 1)])  # another one than marked; the forks in it
def test_else_it_drives_over_the_map_as_ever(tmp_path, monkeypatch, at, seen, fails, looks):
    c, did, a = near(tmp_path, monkeypatch, at, seen=seen, fails=fails)
    assert len(did) == looks and [k for k, _ in c.asked] == ["lease_request", "goto_set", "lease_release"]
    assert a.start[0] == pytest.approx(-(pg.BEFORE_M + 0.959), abs=1e-3) and getattr(a, "look", None) is None


@pytest.mark.parametrize("change", [None, "moved", "old", "another"])
def test_a_look_just_taken_there_is_the_aligns_first(go, monkeypatch, change):
    """Not looked twice from one place (8 to 16 s on the truck)."""
    asked = []

    async def ask(c, a, expect, wait, on_m=0.0, n=None, taken=None):
        asked.append(expect)
        return {"id": "new", "at": pg.time.time(), "face": list(go.pa.to_face((-1.6, 0.0, 0.0), go.rear_x))}

    monkeypatch.setattr(pg, "ask", ask)
    monkeypatch.setattr(pg.time, "sleep", lambda s: None)
    del go.look
    go.a.looks.joinpath("latest.json").write_text(json.dumps({"id": "look-1", "at": pg.time.time() - (500 if change == "old" else 5),
                                                              "face": list(go.pa.to_face((-1.57, 0.01, 0.0), go.rear_x))}))
    go.taken = ("another" if change == "another" else "look-1", [900, 1000] if change == "moved" else [1000, 1000])
    assert asyncio.run(go.look()) and go.sure
    assert len(asked) == (change is not None) and go.pose[0] == pytest.approx(-1.6 if change else -1.57)
    assert asyncio.run(go.look()) and len(asked) == (change is not None) + 1  # once


@pytest.mark.parametrize("what", ["failed", "rolled"])
@pytest.mark.parametrize("bad", [2, 999])
def test_a_look_that_failed_or_the_wheels_turned_in_is_taken_again_for_a_while(go, monkeypatch, what, bad):
    asked = []

    async def ask(c, a, expect, wait, on_m=0.0, n=None, taken=None):
        asked.append(expect)
        await asyncio.sleep(0.01)
        if len(asked) <= bad:
            if what == "failed":
                raise pg.NoLook("보기가 실패함")
            go.counts[:] = [go.counts[0] + 200, go.counts[1] + 200]  # 2 cm
        return {"id": "new", "at": pg.time.time(), "face": list(go.pa.to_face((-1.6, 0.0, 0.0), go.rear_x))}

    monkeypatch.setattr(pg, "ask", ask)
    monkeypatch.setattr(pg, "LOOK_AGAIN_S", 0.3)
    del go.look
    if bad == 2:
        assert asyncio.run(go.look()) and len(asked) == 3 and go.pose[0] == pytest.approx(-1.6)
    else:
        with pytest.raises(pg.End, match="실패함" if what == "failed" else "돌았음"):
            asyncio.run(go.look())
        assert len(asked) > 3


@pytest.mark.parametrize("back", [True, False])
def test_a_camera_that_is_away_is_waited_for(go, monkeypatch, back):
    import os

    monkeypatch.setattr(pg, "CAMERA_S", 0.3)
    live, waits = go.a.looks / "live.jpg", []
    live.write_text("x")
    os.utime(live, (1.0, 1.0))
    go.c.check = lambda: None

    async def wait():
        waits.append(1)
        if back and len(waits) == 3:
            os.utime(live)

    if back:
        asyncio.run(pg.camera_on(go.c, go.a, wait))
        assert len(waits) == 3
    else:
        with pytest.raises(pg.s.Passing, match="pallet_cam.py"):  # begun again where it stands: no person for a camera started anew
            asyncio.run(pg.camera_on(go.c, go.a, wait))


@pytest.mark.parametrize("known", [True, False])
@pytest.mark.parametrize("lost", [0, 1, 2])
def test_a_question_a_camera_took_and_forgot_is_asked_again(go, monkeypatch, lost, known):
    """The camera process begun again within 5 s of taking the question: its picture never looked old and nobody asked again; the
    round ended after two minutes (Codex, 2026-12-30)."""
    import json
    import os

    monkeypatch.setattr(pg, "ASK_S", 3.0)
    looks, took, told = go.a.looks, [], []
    (looks / "live.jpg").write_text("x")
    if known:
        (looks / "camera.json").write_text("0")
    go.c.check = lambda: None

    async def wait():
        os.utime(looks / "live.jpg")
        if (looks / "ask.json").exists():
            took.append(json.loads((looks / "ask.json").read_text())["id"])
            (looks / "ask.json").unlink()
            (looks / "taken.json").write_text(json.dumps({"id": took[-1]}))
        elif took and len(told) == len(took):
            if len(took) > lost:
                (looks / "latest.json").write_text(json.dumps({"id": took[-1]}))
                (looks / "answer.json").write_text(json.dumps({"id": took[-1], "ok": True, "lines": []}))
            else:
                (looks / "taken.json").unlink()
                (looks / "camera.json").write_text(str(len(took)))  # begun again

    got = asyncio.run(pg.ask(go.c, go.a, [1.0, 0.0, 0.0], wait, taken=lambda: told.append(1)))
    assert got["id"] == took[-1] and len(took) == lost + 1 == len(told) and len(set(took)) == 1  # the wheels are counted from the last frames


def test_a_slow_camera_is_asked_once(go, monkeypatch):
    """It has the question and reads: asked again it would take a second look with the truck gone on."""
    import json
    import os

    looks, waits, took = go.a.looks, [], []
    (looks / "live.jpg").write_text("x")
    (looks / "camera.json").write_text("0")
    go.c.check = lambda: None

    async def wait():
        waits.append(1)
        if (looks / "ask.json").exists():
            took.append(json.loads((looks / "ask.json").read_text())["id"])
            (looks / "ask.json").unlink()
            os.utime(looks / "live.jpg", (1.0, 1.0))  # its picture stands while it reads
        if len(waits) == 20:
            os.utime(looks / "live.jpg")
        if len(waits) == 30:
            (looks / "latest.json").write_text(json.dumps({"id": took[0]}))
            (looks / "answer.json").write_text(json.dumps({"id": took[0], "ok": True, "lines": []}))

    asyncio.run(pg.ask(go.c, go.a, [1.0, 0.0, 0.0], wait))
    assert len(took) == 1 and not (looks / "ask.json").exists()


@pytest.mark.parametrize("reads, end", [([False, False, True], "far"), ([False] * 9, "not_read")])
def test_a_far_look_that_read_nothing_goes_nearer_and_looks_again(go, reads, end):
    did = []

    async def look():
        return reads.pop(0)

    async def shift(m):
        did.append(m)

    go.look, go.shift, go.a.until, go.sure, go.loop.assumed = look, shift, "far", False, False
    go.pose = (-(1.2 + go.shape.axle_tip), 0.0, 0.0)
    assert asyncio.run(go.run()) == end and did == ([0.3] if end == "far" else [0.3, 0.3])


def test_a_stop_in_the_raise_keeps_what_is_still_to_press(go, monkeypatch):
    async def run_lift(c, st, way, seconds):
        c.press = (0, 0, 0.6)
        raise pg.End("STOP")

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    go.pose, go.a.lift_cm, go.c.state = (0.27 - go.shape.axle_tip, 0.0, 0.0), 10.0, {"battery": {"v": None}}
    with pytest.raises(pg.End, match="STOP"):
        asyncio.run(pg.raise_forks(go.c, None, go.a, go))
    t = pg.lift_table(go.a)
    assert pg.noted(go.a)["left_s"] == pytest.approx(t.floor_delay_s + 0.10 / t.up_mps - 0.6, abs=0.03)


def test_forks_as_deep_as_they_were_to_go_are_in_however_the_leg_ended(go, monkeypatch):
    """The truck's own false failure: the leg's way used up at 29 cm, the forks in."""
    async def roll(self, leg, cmd, way, arrived, watch=None, speed=None):
        self.pose = (go.shape.insert - 0.01 - go.shape.axle_tip, 0.0, 0.0)
        return "over"

    async def straight():
        return 1.2

    go.pose = (-(0.13 + go.shape.axle_tip), 0.0, 0.0)
    go.last = go.c.counts()
    monkeypatch.setattr(pg.Go, "roll", roll)
    monkeypatch.setattr(go, "straight", straight)
    del go.go_in
    assert asyncio.run(go.run()) == "in"


@pytest.mark.parametrize("why, how", [(pg.d.Over("거리 상한"), "over"), (pg.d.Off("조향"), "steer")])
def test_a_leg_whose_way_is_used_up_stands_and_says_so(go, leg, monkeypatch, why, how):
    asked = []

    async def tick(want, deg, cmd_max=None):
        raise why

    async def halt(cmd, s):
        asked.append((leg.mean_cap, leg.steer_at, leg.v))

    leg.tick, leg.halt, leg.ahead, leg.v = tick, halt, lambda: 0.0, 0.1
    monkeypatch.setattr(leg, "begin", lambda: None)
    assert asyncio.run(go.roll(leg, 0.0, 1, lambda p, on: False)) == how and asked == [(math.inf, None, 0.0)]


def test_gone_on_with_the_blades_in_it_comes_out_before_the_first_look(go, monkeypatch):
    did = []

    async def back_out(watched=False):
        assert watched  # it may have been deep in before the restart
        did.append((go.hold_cmd, go.watch.least))
        go.pose = (-(0.28 + go.shape.axle_tip), 0.0, 0.0)
        return True

    go.c.q, go.pose, go.back_out = (lambda: 0.02), (0.10 - go.shape.axle_tip, 0.005, 0.0), back_out
    assert asyncio.run(go.run()) == "in"
    assert did == [(pytest.approx(math.degrees(0.02)), pytest.approx(go.shape.room((0.10 - go.shape.axle_tip, 0.005, 0.0))))]


def test_where_the_truck_stood_is_carried_on_by_the_counts(go, monkeypatch):
    from forklift_core.survey import pallet_align as pa

    monkeypatch.setattr(pg, "boot", lambda a: 7)
    pg.keep_where(go.a, go.c, (-2.0, 0.1, 0.0))
    go.counts[:] = [2000, 2000]  # 0.1 m on
    assert pg.kept_where(go.a, go.c, pa) == (pytest.approx((-1.9, 0.1, 0.0)), False)
    monkeypatch.setattr(pg, "boot", lambda a: 8)
    go.counts[:] = [-1500, -1500]  # the board began to count anew, from 0: rolled 0.15 m back since
    assert pg.kept_where(go.a, go.c, pa)[0] == pytest.approx((-2.15, 0.1, 0.0))
    pg.keep_where(go.a, go.c, (-2.0, 0.1, 0.0), True)
    assert pg.kept_where(go.a, go.c, pa)[1] is True  # still nothing but assumed
    monkeypatch.setattr(pg, "boot", lambda a: None)
    assert pg.kept_where(go.a, go.c, pa) is None


@pytest.mark.parametrize("g, says", [({"wheels_ok": False}, "앞뒤로 조금 굴리고"), ({}, "차 위치를 모름"), ({"localize": {"status": "refused", "reason": "x"}}, "차 자리 찍기로"),
                                     ({"localize": {"status": "refused", "candidates": [1, 2]}}, "고르고"), ({"localize": {"status": "accepted"}}, "구역 밖"),
                                     ({"child": False, "localize": {"status": "accepted", "in_zone": True}}, "다시 켜는 중"),
                                     ({"child": False, "child_gone": {"why": "신호 9", "times": 2, "again_s": 2.0}}, "2번째 꺼짐, 까닭: 신호 9")])
def test_what_keeps_the_drive_from_beginning_says_what_to_do(g, says):
    assert says in pg.not_ready(g)


def test_a_raise_that_was_cut_goes_on_with_what_is_left(go, monkeypatch):
    presses = []

    async def run_lift(c, st, way, seconds):
        presses.append(seconds)
        c.press, c.cut = (0, 0, 0.32 if len(presses) == 1 else seconds), None
        if len(presses) == 1:
            raise pg.End("멈춤 또는 모드 바뀜")

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    pose = (0.275 - go.shape.axle_tip, 0.0, 0.0)
    go.pose, go.a.lift_cm, go.a.kind, go.c.state = pose, 6.0, "lift", {"battery": {"v": None}}
    monkeypatch.setattr(pg, "boot", lambda a: 7)
    pg.note(go.a, pose=list(pose), counts=[1000, 1000], boot=7, left_s=None)
    st = SimpleNamespace(map=SimpleNamespace(wheelbase_m=0.66))
    monkeypatch.setattr(pg, "Go", lambda *_: go)
    with monkeypatch.context() as m, pytest.raises(pg.End, match="멈춤"):
        m.setattr(pg, "lift_drove", lambda a, since, until, **k: 0.4)  # the board drove on for longer than the page saw
        asyncio.run(pg.run(go.c, st, go.a))
    asyncio.run(pg.run(go.c, st, go.a))
    asyncio.run(pg.run(go.c, st, go.a))  # up already: nothing pressed
    assert len(presses) == 2 and presses[1] == pytest.approx(presses[0] - 0.4, abs=0.02)
    # the program itself gone in the press: what the board drove counts, as much of it as the record tells
    for n, (drove, about, left) in enumerate([(0.5, None, 0.4), (None, 0.3, 0.6), (None, None, 0.9)]):
        pg.note(go.a, left_s=0.9, press=[1, 2])
        monkeypatch.setattr(pg, "lift_drove", lambda a, since, until, drove=drove, **k: drove)
        monkeypatch.setattr(pg, "drove_about", lambda a, since, until, about=about: about)
        asyncio.run(pg.run(go.c, st, go.a))
        assert len(presses) == 3 + n and presses[-1] == pytest.approx(left)


@pytest.mark.parametrize("high, left", [(0.04, None), (0.0985, 0.0), (0.12, 0.0), (0.004, 0.9), (None, 0.9)])
def test_a_raise_begun_again_goes_on_from_where_the_camera_has_the_forks(go, monkeypatch, high, left):
    """Lead 2026-12-30: where they are by the camera, and only what is left of it pressed; on the floor or unseen, what the record says."""
    presses = []

    async def run_lift(c, st, way, seconds):
        presses.append(seconds)
        c.press, c.cut = (0, 0, seconds), None

    async def seen(c, a, face):
        return high

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    monkeypatch.setattr(pg, "forks_high", seen)
    go.pose, go.a.lift_cm, go.c.state = (0.275 - go.shape.axle_tip, 0.0, 0.0), 10.0, {"battery": {"v": None}}
    pg.note(go.a, left_s=0.9, press=None)
    asyncio.run(pg.raise_forks(go.c, None, go.a, go))
    t = pg.lift_table(go.a)
    left = t.start_delay_s + 0.06 / t.speed(1, loaded=True, volts=None) if left is None else left
    assert sum(presses) == pytest.approx(left, abs=0.02) and pg.noted(go.a)["left_s"] == pytest.approx(0.0, abs=0.02)


@pytest.mark.parametrize("drove, left", [(0.48, 0.48), (None, 0.0)])
def test_a_raise_a_passing_trouble_ended_leaves_what_the_board_did_not_drive(go, monkeypatch, drove, left):
    """By the board's record; where that does not say yet, it is asked again as the raise is begun again."""
    asked = []

    async def run_lift(c, st, way, seconds):
        asked.append(seconds)
        c.press = (0, 0, 0.4)
        raise pg.s.Passing("상태가 0.7 s 넘게 안 옴")

    monkeypatch.setattr(pg.s, "run_lift", run_lift)
    monkeypatch.setattr(pg, "lift_drove", lambda a, since, until, **k: drove)
    go.pose, go.a.lift_cm, go.c.state = (0.275 - go.shape.axle_tip, 0.0, 0.0), 6.0, {"battery": {"v": None}}
    with pytest.raises(pg.s.Passing):
        asyncio.run(pg.raise_forks(go.c, None, go.a, go))
    assert len(asked) == 1 and pg.noted(go.a)["left_s"] == pytest.approx(asked[0] - left, abs=0.011)
    assert (pg.noted(go.a)["press"] is None) == (drove is not None)
    if drove is None:
        given = []
        monkeypatch.setattr(pg, "lift_drove", lambda a, since, until, **k: given.append((since, until)) or 0.48)
        with pytest.raises(pg.s.Passing):
            asyncio.run(pg.raise_forks(go.c, None, go.a, go))
        assert asked[1] == pytest.approx(asked[0] - 0.48, abs=0.011) and 0 < given[0][1] - given[0][0] < 1e9


def test_a_truck_that_backed_out_of_the_pallet_after_the_board_began_again_does_not_lift(go, monkeypatch):
    go.a.kind, go.a.lift_cm = "lift", 10.0
    monkeypatch.setattr(pg, "Go", lambda *_: go)
    monkeypatch.setattr(pg, "boot", lambda a: 8)
    pg.note(go.a, pose=[0.275 - go.shape.axle_tip, 0.0, 0.0], counts=[90000, 90000], boot=7, left_s=None)
    go.counts[:] = [-1500, -1500]
    with pytest.raises(pg.End, match="12.5 cm 만"):
        asyncio.run(pg.run(go.c, SimpleNamespace(map=SimpleNamespace(wheelbase_m=0.66)), go.a))


@pytest.mark.parametrize("told", [True, False])
def test_the_way_in_keeps_how_high_it_was_and_how_far_back_it_is_off(go, monkeypatch, told):
    """Codex 2027-01-01: marked 30 cm before its platform, and the map without the truck just as it backs off it: 3.5 cm still over it, let down."""
    monkeypatch.setattr(pg, "Go", lambda *_: go)
    monkeypatch.setattr(pg, "boot", lambda a: 7)
    go.on_m, platform = 0.10, [0.25, 0.0, 0.0, 0.5, 0.6, 0.12]
    deep = [0.275 - go.shape.axle_tip, 0.0, 0.0]

    async def run():
        go.pose = tuple(deep)
        return "in"

    go.run, go.c.q, go.set_yet = run, lambda: 0.0, lambda: False
    go.c.state = {"goto": {"child": True, "localize": {"status": "accepted" if told else "lost", "pose": deep, "platforms": [platform]}}}
    go.a.kind, go.a.go_on, go.a.start, go.a.lift_cm = "align", False, (-1.0, 0.0, 0.0), 10.0
    pg.keep_pallet(go.a, on_m=0.12, off_m=0.03)
    asyncio.run(pg.run(go.c, SimpleNamespace(map=SimpleNamespace(wheelbase_m=0.66)), go.a))
    kept = json.loads((go.a.looks / "pallet.json").read_text())
    assert kept["on_m"] == 0.10 and (kept["off_m"] >= go.shape.depth if told else kept["off_m"] == 0.03)


@pytest.mark.parametrize("why", [pg.s.Passing("무장이 풀림: mcu_link"), pg.End("결함: OVERCURRENT_L"), asyncio.CancelledError()])
def test_the_steering_gone_as_an_align_ends_hides_neither_why_nor_where(go, monkeypatch, why):
    """A link gap ended a round with a TypeError in place of the stop that is begun again from (mock, 2026-12-24)."""
    async def run():
        go.pose, go.last = (-2.0, 0.0, 0.0), [1000, 1000]
        go.counts[:] = [2000, 2000]  # 0.1 m on
        raise why

    def none():
        raise AssertionError("asked for the angle")

    monkeypatch.setattr(pg, "Go", lambda *_: go)
    monkeypatch.setattr(pg, "boot", lambda a: 7)
    go.run, go.c.q = run, none
    go.a.kind, go.a.go_on, go.a.pallet, go.a.lift_cm = "align", False, None, 10.0
    with pytest.raises(type(why)) as e:
        asyncio.run(pg.run(go.c, SimpleNamespace(map=SimpleNamespace(wheelbase_m=0.66)), go.a))
    assert e.value is why or isinstance(why, asyncio.CancelledError)
    assert json.loads((go.a.looks / "where.json").read_text())["pose"] == pytest.approx([-1.9, 0.0, 0.0])


@pytest.mark.parametrize("end, read, tip, code", [("rounds", True, 0.3, 3), ("not_read", True, 0.3, 3), ("not_read", False, 0.3, 1), ("no_path:x", True, 0.3, 3),
                                                  ("person", True, -0.1, 1), ("rounds", True, -0.1, 1)])
def test_only_what_the_align_ran_out_of_with_the_forks_out_is_begun_again(go, monkeypatch, end, read, tip, code):
    async def run():
        return end

    monkeypatch.setattr(pg, "Go", lambda *_: go)
    monkeypatch.setattr(pg, "boot", lambda a: 7)
    go.run, go.loop.read, go.pose, go.steer = run, read, (-(tip + go.shape.axle_tip), 0.0, 0.0), SimpleNamespace(observe=lambda q: None)
    go.a.kind, go.a.go_on, go.a.pallet, go.a.lift_cm, go.c.q = "align", False, None, 10.0, lambda: 0.0
    with pytest.raises(pg.End) as e:
        asyncio.run(pg.run(go.c, SimpleNamespace(map=SimpleNamespace(wheelbase_m=0.66)), go.a))
    assert getattr(e.value, "code", 1) == code


@pytest.mark.parametrize("hole, up, down", [((), 0.5, 0.5), ((30,), 0.5, 0.5), (range(65, 75), 0.55, 0.44), (range(15, 25), 0.55, 0.45), (range(80, 90), 0.5, 0.5), (range(25, 60), None, None)])
def test_how_long_the_board_drove_the_lift_in_a_press_nobody_saw_end(tmp_path, hole, up, down):
    """A hole in the record: driven all through it on the way up beside a driven state (it stops short sooner than going higher), only between two states
    that say so on the way down (the floor ends it)."""
    (tmp_path / "one").mkdir()
    rows = [{"t": "state", "host_ns": 10_000_000_000 + i * 10_000_000, "boot_id": 1, "state_slot": i, "mcu_time_us": i * 10_000,
             "duty_e4": [0, 0, 0, 6000 if 20 <= i < 70 else 0]} for i in range(100)]
    (tmp_path / "one" / "teleop.jsonl").write_text("".join(json.dumps(m) + "\n" for i, m in enumerate(rows) if i not in hole))
    a = SimpleNamespace(runs_dir=str(tmp_path))
    for way, want in (("up", up), ("down", down)):
        assert pg.lift_drove(a, 10_100_000_000, 10_900_000_000, way=way) == (want if want is None else pytest.approx(want, abs=0.011))
    if hole:
        return
    assert pg.lift_drove(a, 9_000_000_000, 10_900_000_000) is None  # from before what the record holds
    assert pg.lift_drove(a, 10_705_000_000, 10_990_000_000) == 0.0  # the press just before is not this one's
    assert pg.lift_drove(a, 10_100_000_000, 10_500_000_000) is None  # driven still at its end
    assert pg.lift_drove(a, 10_100_000_000, 11_900_000_000) is None  # and it ends before the time asked for


@pytest.mark.parametrize("hole, about", [(range(40, 90), 0.2 + pg.GONE_S), (range(40, 60), 0.2 + pg.GONE_S + 0.1), (range(40, 43), 0.5), (range(75, 90), 0.5), (range(40, 100), 0.2 + pg.GONE_S)])
def test_a_press_the_link_went_in_is_as_long_as_the_board_drives_without_a_command(tmp_path, hole, about):
    """The states of 0.3 to 12 s gone with the link: the board stopped of its own, soon after the last command it had."""
    (tmp_path / "one").mkdir()
    rows = [{"t": "state", "host_ns": 10_000_000_000 + i * 10_000_000, "boot_id": 1, "state_slot": i, "mcu_time_us": i * 10_000,
             "duty_e4": [0, 0, 0, 6000 if 20 <= i < 70 else 0]} for i in range(100)]
    (tmp_path / "one" / "teleop.jsonl").write_text("".join(json.dumps(m) + "\n" for i, m in enumerate(rows) if i not in hole))
    a = SimpleNamespace(runs_dir=str(tmp_path))
    assert pg.drove_about(a, 10_100_000_000, 30_000_000_000) == pytest.approx(about, abs=0.011)
    assert pg.drove_about(a, 9_000_000_000, 10_900_000_000) is None


def test_forks_with_no_word_of_being_in_a_pallet_are_not_raised(go, monkeypatch):
    go.a.kind = "lift"
    monkeypatch.setattr(pg, "Go", lambda *_: go)
    with pytest.raises(pg.End, match="기록이 없음"):
        asyncio.run(pg.run(go.c, SimpleNamespace(map=SimpleNamespace(wheelbase_m=0.66)), go.a))


# ---------------------------------------------------------------- wheels that stand at the pallet
class Rolling(pg.d.Client):
    """Wheels that follow the command, but for a stretch of the way (m, forward) where they take ``need`` m/s of it; ``turns``: 1/m."""

    turns = 0.0

    def __init__(self, at, need, length=9.0):
        super().__init__(None, None)
        self.at, self.need, self.length, self.x, self.v, self.sent = at, need, length, 0.0, 0.0, []
        self.base, self.m_per_count, self.track = [0, 0], [1e-4, 1e-4], 0.53

    @property
    def state(self):
        now = pg.time.monotonic()
        return {"parts": {"mt": {"wheels": [{"count": round(self.x * (1.0 + side * self.turns * self.track / 2.0) / 1e-4), "state": "ok", "reason": None}
                                                 for side in (-1, 1)]}}, "applied": {"speed_mps": None},
                "steering_rad": [0.0], "limits": {}, "pose": {"source": "slam", "age_s": 0.0, "odom": {"stamp_s": now}}}

    @state.setter
    def state(self, _):
        pass

    state_at = property(lambda self: pg.time.monotonic(), lambda self, _: None)

    def check(self):
        pass

    def q(self):
        return 0.0

    def put(self, *a, **k):
        pass

    async def teleop(self, ratio, *, live, lift=0, speed=0.0):
        self.sent.append((self.x, speed))
        gone = abs(self.x)
        if not self.at <= gone < self.at + self.length or abs(speed) > self.need:
            self.x += speed * pg.d.SEND_S


@pytest.mark.parametrize("tip, way, at, need, ends, most", [
    (0.60, 1, 0.10, 0.13, "arrived", 0.22),  # far from it: pushed on, as from a stand
    (0.13, 1, 0.08, 9.0, "stood", 0.101),  # going in: what the start took once more, then out of it
    (0.35, 1, 0.20, 9.0, "stood", 0.11),  # the leg began farther off: 0.106 broke it loose
    (-0.27, -1, 0.05, 0.13, "arrived", 0.22),  # on the way out: once more
    (-0.27, -1, 0.05, 9.0, "person", 0.22),
])
def test_wheels_that_stand_at_the_pallet_are_not_pushed_into_it(go, monkeypatch, tip, way, at, need, ends, most):
    leg = rolling(go, monkeypatch, tip, way, at, need, 0.05 if need < 1.0 else 9.0)
    c, x1 = go.c, go.pose[0] + way * 0.38

    def run():
        return asyncio.run(go.roll(leg, 0.0, way, (lambda p, on: p[0] + on >= x1) if way > 0 else lambda p, on: p[0] - on <= x1))

    if ends == "person":
        with pytest.raises(pg.End, match="사람이 봅니다") as e:
            run()
        assert not isinstance(e.value, pg.d.Again)
    else:
        assert run() == ends
    held = [abs(v) for x, v in c.sent if abs(x) >= at - 1e-3]
    assert max(held) <= most
    if need > 1.0:
        assert abs(c.x) <= at + 0.003


def rolling(go, monkeypatch, tip, way, at, need, length=9.0, yaw=0.0):
    for k, v in {"SEND_S": 0.01, "ACC": 0.5, "BLIND_START_M": 0.15, "BLIND_ROLL_M": 0.05, "V": 0.10, "CMD_MAX": 0.22}.items():
        monkeypatch.setattr(pg.d, k, v)
    go.c = Rolling(at, need, length)
    go.pose, go.last, go.st = (-(tip + go.shape.axle_tip), 0.0, yaw), go.c.counts(), SimpleNamespace(ratio=lambda deg: 0.0)
    leg = pg.Leg(go, "x", 0.40)
    leg.bend, leg.way = lambda: 0.0, way
    return leg


def test_a_way_out_begun_again_by_itself_has_no_new_push(go, monkeypatch):
    """The push used, then the program ended by a late state: pallet_round.py begins the way out again."""
    for n in (0, 1):
        leg = rolling(go, monkeypatch, -0.27, -1, 0.05, 9.0)
        assert leg.may_push() is (n == 0)
    leg.stands("x")  # a person's from here
    assert rolling(go, monkeypatch, -0.27, -1, 0.05, 9.0).may_push()


@pytest.mark.parametrize("way, tip, at", [(-1, 0.004, "out"), (-1, 0.02, None), (1, 0.205, "in"), (1, 0.22, None)])
def test_the_nearer_blade_says_whether_it_is_at_the_pallet(go, monkeypatch, way, tip, at):
    leg = rolling(go, monkeypatch, 0.0, way, 9.0, 0.0)
    for yaw in (math.radians(5.0), -math.radians(5.0)):
        go.pose = (-tip - go.shape.axle_tip * math.cos(yaw), 0.0, yaw)
        assert leg.at_pallet() == at


@pytest.mark.parametrize("way, tip, on", [(1, 0.15, False), (-1, -0.20, False), (1, 0.65, True), (-1, 0.05, True)])
def test_wheels_in_doubt_are_gone_on_with_only_clear_of_the_pallet(go, monkeypatch, way, tip, on):
    leg = rolling(go, monkeypatch, tip, way, 9.0, 0.0)
    assert [leg.goes_on(why, 1.0) for why in (["both_still"] * 2, ["other_moved"], ["diag"])] == [on, on, False]


def test_a_wheel_in_doubt_again_at_the_pallet_ends_the_leg(go, monkeypatch):
    """The first stand 21 cm before the face, the start after it inside 20: what stands there may be a blade that touches."""
    leg = rolling(go, monkeypatch, 0.21, 1, 9.0, 0.0)
    assert leg.goes_on(["other_moved"], 1.0) and leg.doubted
    go.pose = (-(0.19 + go.shape.axle_tip), 0.0, 0.0)
    assert not leg.goes_on(["other_moved"], 3.0)


@pytest.mark.parametrize("way, tip, most", [(-1, 0.02, (0.35, 0.35, 0.10)), (-1, 0.65, (0.35, 0.35, 0.10)),  # start, crawl, roll
                                            (1, 0.55, (0.20, 0.20, 0.05)), (1, 0.90, (0.35, 0.35, 0.10)), (1, 0.10, (0.20, 0.20, 0.05)), (-1, -0.20, (0.20, 0.20, 0.05))])
def test_wheels_get_longer_to_break_loose_clear_of_the_pallet(go, monkeypatch, way, tip, most):
    leg = rolling(go, monkeypatch, tip, way, 9.0, 0.0)
    leg.started = True
    assert [leg.blind_most(v) for v in (False, True)] == [0.20, 0.05]  # any other leg, the way out too
    leg.started, leg.patient = False, True
    start = leg.blind_most(False)
    leg.started = True
    assert (start, leg.blind_most(False), leg.blind_most(True)) == most


def test_a_start_after_the_bridges_own_stop_is_held_to_the_first_starts_push(go, monkeypatch):
    leg = rolling(go, monkeypatch, 0.13, 1, 0.08, 9.0)

    async def drive():
        leg.begin()
        while go.c.x < 0.075:
            await leg.tick(pg.d.V, 0.0)
        leg.again()  # as drive_run does for a stop the bridge made
        go.c.sent.clear()
        with pytest.raises(pg.Stood):
            while True:
                await leg.tick(pg.d.V, 0.0)
    asyncio.run(drive())
    assert max(v for _, v in go.c.sent) <= max(leg.broke, pg.d.V) + 1e-9 < 0.12


def test_wheels_that_stand_near_the_end_of_the_way_in_are_not_a_way_used_up(go, monkeypatch):
    """25.5 of at most 29 cm in: what is driven on without a count uses the way up before the wheels are said to stand."""
    leg = rolling(go, monkeypatch, 0.13, 1, 0.385, 9.0)
    leg.mean_cap = 0.42
    assert asyncio.run(go.roll(leg, 0.0, 1, lambda p, on: False)) == "stood"


def test_wheels_that_stand_are_said_to_also_where_the_room_had_gone(go, monkeypatch):
    """Where the forks are deep enough one that closed is in; one that stood may touch, and goes back out."""
    leg = rolling(go, monkeypatch, 0.13, 1, 0.385, 9.0)
    leg.mean_cap = 0.42
    watch = SimpleNamespace(step=lambda *a, **k: False, closed=lambda: True)
    assert asyncio.run(go.roll(leg, 0.0, 1, lambda p, on: False, watch)) == "stood"


def test_a_blade_still_in_the_pallet_is_no_way_out_done(go, monkeypatch):
    yaw, did = math.radians(5.0), []

    async def roll(self, leg, cmd, way, arrived, watch=None, speed=None):
        did.append(leg.name)
        self.pose = (-0.004 - go.shape.axle_tip * math.cos(yaw), 0.0, yaw)
        return "steer"

    async def aimed(self, deg, **_):
        return deg, deg

    monkeypatch.setattr(pg.Go, "roll", roll)
    monkeypatch.setattr(pg.Leg, "aimed", aimed)
    go.hold_cmd, go.c.q = 0.0, lambda: 0.0
    pg.pushed_out(go.a)
    assert asyncio.run(go.back_out()) is False and len(did) == pg.JUMPS + 1 and pg.pushed_out(go.a) == 2


def test_a_leg_that_stood_while_the_steering_turned_starts_as_from_a_stand(go, monkeypatch):
    """The mock's first failure: the wheels took 0.08 m/s to break loose the second time, 5 cm of commands were allowed."""
    leg = rolling(go, monkeypatch, 1.0, 1, 9.0, 0.0)

    async def drive():
        leg.begin()
        while go.c.x < 0.10:
            await leg.tick(pg.d.V, 0.0)
        while leg.cmd > 0.0 or abs(go.c.speed()) > 0.0:
            await leg.tick(0.0, 0.0)
        go.c.at, go.c.need, go.c.length, x0 = go.c.x - 1e-6, 0.13, 0.002, go.c.x
        while go.c.x < x0 + 0.05:
            await leg.tick(pg.d.V, 0.0)
    asyncio.run(drive())
    assert leg.pushes == 0


@pytest.mark.parametrize("blind, pushed", [([0.051, 0.03], 1), ([0.051, 0.0], 0)])
def test_both_wheels_that_stand_are_pushed_one_that_does_not_count_is_not(go, monkeypatch, blind, pushed):
    leg = rolling(go, monkeypatch, 1.0, 1, 9.0, 0.0)
    leg.v, leg.started, leg.blind = pg.d.V, True, blind
    leg.begin()
    try:
        asyncio.run(leg.tick(pg.d.V, 0.0))
    except pg.d.Again:
        assert not pushed
    assert leg.pushes == pushed


def test_one_wheel_whose_encoder_is_in_doubt_ends_it_for_a_person(go, monkeypatch):
    leg = rolling(go, monkeypatch, 1.0, 1, 9.0, 0.0)
    leg.v, leg.started, leg.blind, now = pg.d.V, True, [0.051, 0.0], go.c.state
    now["parts"]["mt"]["wheels"] = [{"count": 0, "state": "unconfirmed", "reason": "still"}, {"count": 0, "state": "ok", "reason": None}]
    monkeypatch.setattr(Rolling, "state", now)
    leg.begin()
    with pytest.raises(pg.End, match="엔코더") as e:
        asyncio.run(leg.tick(pg.d.V, 0.0))
    assert not isinstance(e.value, pg.d.Again)


@pytest.mark.parametrize("end, tip, read, assumed, on_m, code", [
    ("not_read", 0.6, False, False, 0.0, 5),  # known to stand off the pallet, not read in this call: the round goes there anew
    ("not_read", 0.6, True, False, 0.0, 3),  # read before, in this call: looked at again from here
    ("not_read", -0.1, False, False, 0.0, 1),  # the blades in the pallet: never driven over the map so
    ("not_read", 0.6, False, True, 0.0, 1),  # only supposed to stand off it: it may be in it
    ("not_read", 0.6, False, False, 0.10, 1),  # the forks raised to a platform
    ("rounds", 0.6, False, False, 0.0, 3), ("play", 0.6, False, False, 0.0, 1), ("person", -0.1, True, False, 0.0, 1)])
def test_how_an_align_that_did_not_get_there_ends(go, end, tip, read, assumed, on_m, code):
    go.pose, go.loop.read, go.loop.assumed, go.on_m = (-tip - go.shape.axle_tip, 0.0, 0.0), read, assumed, on_m
    assert getattr(pg.how_ended(go, end), "code", 1) == code


@pytest.mark.parametrize("tip, lip, turn, room, legs, up", [
    (0.37, 0.05, 0.0, 1.0, [-0.30], True), (0.67, 0.05, 0.0, 1.0, [], True), (0.95, 0.05, 0.0, 1.0, [], True),
    (0.37, 0.05, 0.0, 0.05, [-0.30, -0.25, -0.20, -0.15, -0.10, -0.05], True),  # legs that end short are gone on with while they get on
    (0.67, 0.70, 0.0, 1.0, [-0.11], True), (0.60, 0.70, 0.2, 1.0, [-0.22], True),  # a platform that reaches out farther, and askew
    (0.60, 0.70, 0.0, 0.0, [-0.18], False)])  # no room behind: never let down over it
@pytest.mark.parametrize("told", ["map", "put right", "lost"])
def test_an_unread_pallets_forks_come_off_its_platform_before_it_is_gone_to_again(go, monkeypatch, tip, lip, turn, room, legs, up, told):
    """``told``: the map's place, put right by 6 cm as the truck goes, or not known: then by the pallet's place on it."""
    did, tipped = [], go.shape.axle_tip

    async def shift(m, k=0.0):
        did.append(round(m, 2))
        go.pose = (go.pose[0] + max(m, -room), 0.0, 0.0)
        off = 0.06 if told == "put right" else 0.0
        at["pose"] = [go.pose[0] + off, 0.0, 0.0]
        return room > 0.0

    async def neutral(_s):
        pass

    at = {"status": "lost" if told == "lost" else "accepted", "pose": [-tip - tipped, 0.0, 0.0], "platforms": [[0.5 - lip, 0.0, turn, 1.0, 0.8, 0.1]]}
    (go.a.looks / "pallet.json").write_text('{"pallet": [0, 0, 0]}')
    go.c.state, go.c.neutral = {"goto": {"localize": at}}, neutral
    monkeypatch.setattr(pg, "TOLD_S", 0.0)
    go.loop.assumed, go.shift, go.counted, go.on_m, go.pose = False, shift, lambda: None, 0.10, (-tip - tipped, 0.0, 0.0)
    assert asyncio.run(pg.off_platform(go.c, go.a, go)) is up
    if told != "put right":
        assert len(did) == len(legs) and all(abs(q - w) < 0.03 for q, w in zip(did, legs, strict=True))
    where = go.pose if told == "lost" else at["pose"]
    assert not up or not pg.tips_over(go.c, go.shape, where, 0.0, 0.04)
    assert bool(pg.noted(go.a).get("up")) is up and getattr(pg.how_ended(go, "not_read"), "code", 1) == (5 if up else 1)


def test_a_way_out_begun_deep_keeps_its_watch_to_the_end(go, monkeypatch):
    """The steering left its angle with 2.8 cm still in: the rest is watched as before."""
    seen, tips = [], iter((-0.028, 0.28))

    async def roll(self, leg, cmd, way, arrived, watch=None, speed=None):
        seen.append(watch)
        self.pose = (-next(tips) - go.shape.axle_tip, 0.0, 0.0)
        return "steer"

    async def aimed(self, deg, **_):
        return deg, deg

    monkeypatch.setattr(pg.Go, "roll", roll)
    monkeypatch.setattr(pg.Leg, "aimed", aimed)
    go.hold_cmd, go.c.q, go.pose = 0.0, lambda: 0.0, (0.27 - go.shape.axle_tip, 0.0, 0.0)
    assert asyncio.run(go.back_out()) and len(seen) == 2 and None not in seen


@pytest.mark.parametrize("deep, turns, out", [(0.002, 0.0, True), (0.028, 0.0, True), (0.028, -0.3, True), (0.06, 0.0, True), (0.20, 0.0, True), (0.20, -0.3, False)])
def test_blades_come_back_out_on_their_own_line_whatever_room_the_counts_say(go, monkeypatch, deep, turns, out):
    """The mock's 12-23 end: 1 mm in, 0.3 mm of room by the counts (2 deg off the camera's), a person's. 2026-12-30: farther in too,
    where nothing of the room goes on the way (seven mock rounds stood at 4 to 6 mm); one that turns (``turns`` 1/m) into it stands."""
    leg = rolling(go, monkeypatch, -deep, -1, 9.0, 0.0)
    go.watch.least, go.hold_cmd, go.amps, go.steer.wheel = 0.0003, 0.0, SimpleNamespace(top=0.0, check=lambda: None), 0.0
    go.c.q, go.pose = lambda: 0.0, (deep - go.shape.axle_tip, go.shape.side_room - 0.0003, 0.0)
    monkeypatch.setattr(pg.Leg, "bend", lambda self: 0.0)
    go.c.turns = turns
    assert leg.way == -1 and asyncio.run(go.back_out()) is out
    assert go.loop.backed(out) == (("look",) if out else ("end", "person"))


@pytest.mark.parametrize("comes_back, out", [(True, True), (False, False)])
def test_room_that_went_for_a_moment_only_does_not_end_a_way_out(go, monkeypatch, comes_back, out):
    """One wheel took up its play first and the other after it: the truck stands with the room it began with, and goes on."""
    side, seen, began = go.shape.side_room, [], 0.0045

    async def roll(self, leg, cmd, way, arrived, watch=None, speed=None):
        seen.append(watch)
        if len(seen) == 1:
            self.pose = (self.pose[0] - 0.02, side - (began if comes_back else 0.0025), 0.0)
            return "closing"
        self.pose = (-0.28 - go.shape.axle_tip, self.pose[1], 0.0)
        return "arrived"

    monkeypatch.setattr(pg.Go, "roll", roll)
    go.watch.least, go.hold_cmd, go.c.q, go.pose = began, 0.0, lambda: 0.0, (0.20 - go.shape.axle_tip, side - began, 0.0)
    assert asyncio.run(go.back_out()) is out and len(seen) == 1 + out
    if out:
        assert seen[1].room0 == pytest.approx(began)  # counted from where this way out began, not anew
    else:
        assert "틈" in go.out_why


def test_a_way_out_the_steering_left_again_and_again_does_not_say_the_gap_closed(go, monkeypatch):
    async def roll(self, leg, cmd, way, arrived, watch=None, speed=None):
        return "steer"

    async def aimed(self, deg, **_):
        return deg, deg

    monkeypatch.setattr(pg.Go, "roll", roll)
    monkeypatch.setattr(pg.Leg, "aimed", aimed)
    go.hold_cmd, go.c.q, go.pose = 0.0, lambda: 0.0, (0.27 - go.shape.axle_tip, 0.0, 0.0)
    assert not asyncio.run(go.back_out()) and "조향" in go.out_why and "틈" not in go.out_why


def test_an_align_that_stood_at_the_pallet_goes_off_it_first(go):
    assert go.loop.drove("stood") == ("shift", -go.pa.BACK_M)


@pytest.mark.parametrize("goal, tip", [(0.13, 0.17), (-0.275, -0.08), (-0.275, -0.23)])
def test_a_way_in_that_stood_is_left_and_looked_at_anew(go, goal, tip):
    assert go.loop.went_in("stood", (-(tip + go.shape.axle_tip), 0.0, 0.0), goal) == ("back",) and go.loop.outs == 1
    assert go.loop.backed(True) == ("look",)


def test_a_round_s_stages_are_one_page_to_the_console(tmp_path):
    """A stage begun again goes on with the goal the one before left waiting: the console knows its watcher by this name."""
    code = "import sys; sys.path.insert(0, 'tools/hwday'); import drive_run, steer_lift_run as s, os; print(s.ME, os.getpid())"
    env = {**os.environ, "HWDAY_ME": "hwday-round-7"}
    got = [subprocess.run([sys.executable, "-c", code], cwd=REPO, env=e, capture_output=True, text=True, check=True).stdout.split() for e in (env, env, os.environ)]
    assert got[0][0] == got[1][0] == "hwday-round-7" and got[2][0] == f"hwday-drive-{got[2][1]}"


def test_a_way_shut_near_the_pallet_is_no_arrival(tmp_path, no_wait):
    c = Console()
    c.ends, c.at = [("failed", "way_blocked")], [4.0, 1.0 - 1.4 - 0.33, math.pi / 2]
    assert there(tmp_path, c).start is not None
    assert len([1 for k, _ in c.asked if k == "goto_set"]) == 2


def test_somebody_else_s_goal_is_not_cancelled(tmp_path):
    def then(c):
        c.state["goto"]["goal"] = {"goal_id": "page-1", "waiting": None}

    c = Driving(then)
    with pytest.raises(pg.End, match="다른 곳"):
        there(tmp_path, c)
    assert not [k for k, _ in c.asked if k == "stop"]


def test_the_wait_before_the_next_try_ends_when_somebody_takes_the_lease():
    """Given back, the drive goes on at once; run out by itself, the console keeps it for its holder and refuses this program."""
    c = Console()
    c.state["lease"] = {"holder": "page"}
    t0 = time.monotonic()
    asyncio.run(pg.rest(c, 20.0))
    assert 0.9 < time.monotonic() - t0 < 3.0


def test_the_platforms_of_the_map_are_put_where_the_camera_says_the_pallet_is(go):
    """The truck at (2, 1) looking along +y on the map, 1.5 m before a pallet by the camera and 0.1 m aside: a platform 1 m
    ahead of the axle and 0.5 m to its left."""
    go.pose = (-1.5, 0.1, 0.0)
    go.c.state = {"goto": {"localize": {"status": "accepted", "pose": [2.0, 1.0, math.pi / 2], "platforms": [[1.5, 2.0, math.pi / 2, 0.4, 0.6, 0.12]]}}}
    (o,) = go.platforms()
    assert (o.x_m, o.y_m, o.yaw_rad) == pytest.approx((-0.5, 0.6, 0.0)) and (o.length_m, o.width_m) == pytest.approx((0.5, 0.7))
    go.c.state["goto"]["localize"]["status"] = "lost"  # no place on the map: lined up without, as before
    assert go.platforms() == []
    go.c.state = {}
    assert go.platforms() == [] and go.room(-0.30) == -0.30 and go.room(0.60) == 0.60


def _drawn(at_m):
    """A platform's near edge ``at_m`` before (behind when negative) the rear axle, on the map and by the camera alike."""
    mid = at_m + math.copysign(0.2, at_m)
    return {"goto": {"localize": {"status": "accepted", "pose": [0.0, 0.0, 0.0], "platforms": [[mid, 0.0, 0.0, 0.4, 0.6, 0.12]]}}}


def _behind(free, at=(0.0, 0.0, 0.0, 0), now=(0.0, 0.0, 0.0, 0), seen=1):
    """The state with the word of ``free`` m behind, by the lidar or the map, told with the wheels at ``at``; they are at ``now``."""
    return {"goto": {"localize": {"behind": [free if seen else 9.9, 9.9 if seen else free, *at]}}, "odom_wheel": dict(zip(("x_m", "y_m", "yaw_rad", "restarts"), now, strict=True))}


def test_what_is_free_behind_goes_with_the_truck_until_it_has_turned():
    c = SimpleNamespace(state={})
    assert pg.behind(c) is None
    q = math.pi / 2  # the wheels' own frame lies as it will
    for at, now, want in (((0, 0, 0, 0), (-0.3, 0, 0.01, 0), 0.5), ((0, 0, 0, 0), (0.2, 0, 0, 0), 1.0), ((1, 1, q, 2), (1, 0.7, q, 2), 0.5),
                          ((0, 0, 0, 0), (0, 0, 0.06, 0), None), ((0, 0, 0, 0), (0, 0, 0, 1), None)):
        c.state = _behind(0.8, at, now)
        assert pg.behind(c) == (None if want is None else pytest.approx(want))


def test_the_nearer_of_lidar_and_map_counts_and_in_an_aisle_the_lidar_alone():
    c = SimpleNamespace(state=_behind(0.8))
    c.state["goto"]["localize"]["behind"][1] = 0.5
    assert pg.behind(c) == 0.5 and pg.behind(c, mapped=False) == 0.8
    assert pg.free_behind(c, SimpleNamespace(aisle=2.4)) == pytest.approx(0.8 - pg.AISLE_BEHIND_M)
    c.state = _behind(0.4, seen=0)
    assert pg.free_behind(c, SimpleNamespace(aisle=2.4)) == math.inf and pg.free_behind(c, SimpleNamespace()) == pytest.approx(0.4 - pg.BEHIND_M)


@pytest.mark.parametrize(("goes", "lease"), [(True, None), (False, None), (True, "l")])
def test_room_behind_is_waited_for(monkeypatch, goes, lease):
    asks = []

    async def neutral(_s):
        asks.append("neutral")

    def free(c, a):
        asks.append("free")
        return 1.0 if goes and len(asks) > 4 else 0.0

    monkeypatch.setattr(pg, "OFF_WAIT_S", 0.7)
    monkeypatch.setattr(pg, "free_behind", free)
    c = SimpleNamespace(lease=lease, neutral=neutral, put=lambda *_, **__: None)
    assert asyncio.run(pg.room_comes(c, None)) is goes and ("neutral" in asks) is (lease is not None)


def test_a_way_back_ends_where_a_thing_comes_up_behind_on_the_way(go, monkeypatch):
    went = []

    async def aimed(self, want, **_):
        return want, 0.0

    async def roll(leg, cmd, way, done, watch=None, speed=None):
        for m in np.arange(0.0, 1.0, 0.01):
            if m > 0.1:
                go.c.state = _behind(0.25, seen=1, now=(-(m - 0.1), 0.0, 0.0, 0))
            if done((go.pose[0] - m, 0.0, 0.0), 0.0):
                return went.append(m) or "arrived"

    monkeypatch.setattr(pg.Leg, "aimed", aimed)
    go.roll, go.pose, go.c.state = roll, (-2.0, 0.0, 0.0), _behind(3.0)
    assert asyncio.run(go.shift(-0.60)) and went == [pytest.approx(0.1 + 0.25 - pg.BEHIND_M, abs=0.02)]


@pytest.mark.parametrize(("free", "went"), [(2.0, -0.30), (0.45, -0.30), (0.35, -0.20), (0.16, None), (0.0, None)])
def test_a_shift_back_ends_before_what_the_lidar_sees_and_one_on_does_not_ask(go, monkeypatch, free, went):
    legs = []

    async def aimed(self, want, **_):
        return want, 0.0

    async def roll(leg, cmd, way, done, watch=None, speed=None):
        legs.append(way * next(m for m in np.arange(0.0, 1.0, 0.01) if done(go.pose, m)))
        return "arrived"

    monkeypatch.setattr(pg.Leg, "aimed", aimed)
    go.roll, go.pose, go.c.state = roll, (-2.0, 0.0, 0.0), _behind(free)
    assert asyncio.run(go.shift(-0.30)) is (went is not None)
    assert legs == ([] if went is None else [pytest.approx(went, abs=0.02)])
    legs.clear()
    assert asyncio.run(go.shift(0.30)) and legs == [pytest.approx(0.30, abs=0.02)]
    assert go.can_aim((-2.0, 0.0, 0.0), 0.30, 0.0, 0.0) is (free >= 0.45) and go.can_aim((-2.0, 0.0, 0.0), 0.0, 0.0, 0.0)


@pytest.mark.parametrize("seen", [None, 1.5, 1.0])
def test_a_line_up_is_planned_round_what_the_lidar_sees_behind(go, seen):
    """0.25 m aside at 1.3 m it backs to come onto the line: not into what stands there."""
    if seen is None:
        got = go.pa.plan_to_stand((-(0.35 + go.shape.axle_tip), 0.25, 0.0), True, go.bounds, go.footprint, go.k, go.shape, straights=(0.0,), plan_s=5.0)
        assert min(x for x, *_ in got[0]) < -(0.35 + go.shape.axle_tip) - 0.1
        return
    go.pose, go.c.state = (-(0.35 + go.shape.axle_tip), 0.25, 0.0), _behind(seen)
    box, = go.behind_box()
    assert go.pose[0] - box.x_m - box.length_m / 2 == pytest.approx(go.footprint.rear_m + seen)
    got = go.pa.plan_to_stand(go.pose, True, go.bounds, go.footprint, go.k, go.shape, others=[box], straights=(0.0,), plan_s=5.0)
    assert not isinstance(got, str)
    rear = min(x for x, *_ in got[0]) - go.footprint.rear_m
    assert rear > box.x_m + box.length_m / 2
    go.c.state = _behind(3.0)
    assert go.behind_box() == []
    go.c.state, go.tight, go.a.aisle = _behind(seen), "AISLE", 2.4  # its other side is the ground's end already
    assert go.behind_box() == [] and go.free_behind() == pytest.approx(seen - pg.AISLE_BEHIND_M)


def test_a_platform_shortens_the_way_and_right_beside_it_is_looked_from_where_it_stands(go, monkeypatch):
    legs = []

    async def aimed(self, want, **_):
        return want, 0.0

    async def roll(leg, cmd, way, done, watch=None, speed=None):
        legs.append(way * next(m for m in np.arange(0.0, 1.0, 0.01) if done(go.pose, m)))
        return "arrived"

    monkeypatch.setattr(pg.Leg, "aimed", aimed)
    go.roll, go.pose = roll, (-2.0, 0.0, 0.0)
    fp = go.footprint
    for m, gap, went in ((-0.30, 0.25, -0.14), (-0.30, 0.18, -0.08), (-0.30, 0.10, None), (0.60, 0.40, 0.30), (0.60, 0.08, None)):
        go.c.state = _drawn(-fp.rear_m - gap if m < 0 else fp.front_m + gap)  # planned 5 cm larger, 5 cm more kept from it
        legs.clear()
        assert asyncio.run(go.shift(m)) is (went is not None)
        assert legs == ([] if went is None else [pytest.approx(went, abs=0.03)])
    go.c.state, go.pose = {}, (go.bounds.x_min_m + 0.40, 0.0, 0.0)  # the end of the ground behind: as far as there is
    legs.clear()
    assert asyncio.run(go.shift(-0.30)) and legs == [pytest.approx(-0.15, abs=0.01)]


@pytest.mark.parametrize("beside_m, back", [(0.010, (0.10, 0.16)), (0.0024, (0.03, 0.035)), (0.0, None), (0.05, (0.299, 0.301))])
def test_a_pallet_not_read_is_backed_off_from_only_so_far_as_the_wall_beside_leaves(go, monkeypatch, beside_m, back):
    """Turned by 4 deg in a trailer 30 cm back bring the tail 21 mm nearer to its wall; with no room it is looked at once more from there."""
    turned, legs, looks = math.radians(4.0), [], []
    go.tight, go.pose = "BESIDE", (*go.pose[:2], turned)
    tail = math.sin(turned) * 0.17 + math.cos(turned) * 0.33
    go.bounds = type(go.bounds)(go.bounds.x_min_m, go.bounds.x_max_m, -(tail + 0.02 + beside_m), 3.0)

    class Leg:
        def __init__(self, _go, _what, m, **_):
            self.m = m

        async def aimed(self, cmd):
            return cmd, 0.0

    async def roll(leg, _cmd, way, _there, _watch=None, speed=None):
        legs.append(way * leg.m)
        go.pose = (go.pose[0] + way * leg.m * math.cos(turned), go.pose[1] + way * leg.m * math.sin(turned), turned)

    async def look():
        looks.append(go.pose)
        return False

    monkeypatch.setattr(pg, "Leg", Leg)
    go.roll, go.look = roll, look
    assert asyncio.run(go.run()) == "not_read" and len(looks) == 5  # as often looked at as with room
    if back is None:
        assert legs == [] and len(set(looks)) == 1
    else:
        assert back[0] <= -legs[0] <= back[1]
    worst = max(-(y - math.sin(turned) * 0.17 - math.cos(turned) * 0.33) for _, y, _ in looks)
    assert worst <= tail + beside_m + 1e-6 or beside_m == 0.05


def test_no_room_ahead_is_gone_round_and_none_behind_looked_from_where_it_stands(go):
    loop = go.loop
    assert loop.shut(-0.30) == ("look",) and loop.shut(0.60) == ("end", "platform_ahead")  # nothing read: no way to plan
    loop.read = True
    assert [loop.shut(0.60) for _ in range(loop.rounds + 1)] == [("drive",)] * loop.rounds + [("end", "platform_ahead")]



@pytest.mark.parametrize("tip_m, aside, near", [(0.05, 0.0, True), (0.05, 0.45, True), (0.30, 0.45, False), (1.0, 0.0, False)])
def test_a_pallet_too_near_for_any_way_is_said_at_once(tmp_path, soon, monkeypatch, tip_m, aside, near):
    """Lead 2026-12-27: it asked the same for 300 s, and only driving back helps. Farther off it is asked again as ever."""
    async def unread(*a):
        return None

    monkeypatch.setattr(pg, "here_already", unread)  # the look from where it stands says nothing
    axle = tip_m + 1.29
    c = Console(snap=None, localize={"pose": [4.0 - aside, 1.0 - axle, math.pi / 2]})
    with pytest.raises(pg.NoWay) as e:
        there(tmp_path, c)
    asks = [k for k, _ in c.asked].count("goto_set")
    assert (asks == 1, "뒤로 물러난 뒤" in str(e.value)) == (near, near)


def eyes_of(go, steers=True):
    """The way in's Eyes with no thread and no files."""
    go.c.made_at = time.monotonic
    eyes = pg.Eyes(go, steers)
    eyes.over.set()
    eyes.files.join(2.0)
    go.last = go.c.counts()
    go.eyes = eyes
    return eyes


def deck_read(go, eyes, pose, wall=None):
    eyes.came.append({"id": eyes.id, "wall": time.time() if wall is None else wall, "face": go.pa.to_face(pose, go.rear_x),
                      "tip_m": go.shape.tip(pose), "side_m": -pose[1], "gap_m": 0.03})


def test_the_way_in_is_steered_from_the_third_read_on_and_by_none_as_before(go):
    p = (-(0.13 + go.shape.axle_tip), 0.030, 0.0)
    go.pose, leg, x1 = (p[0], 0.0, 0.0), SimpleNamespace(steer_at=1.2), go.shape.insert - go.shape.axle_tip
    eyes = eyes_of(go)
    go.steer.observe(0.0)
    go.c.q = lambda: 0.0
    for n in range(3):
        assert eyes.cmd(leg, 1.2, x1) == 1.2 and leg.steer_at == 1.2, n
        deck_read(go, eyes, (p[0] + 0.03, *p[1:]))  # the deck's edge says 3 cm nearer: how far off stays the wheels'
        eyes.step()
    assert eyes.seen() == pytest.approx(p) and eyes.cmd(leg, 1.2, x1) < 0.0 and leg.steer_at is None  # to the right
    held = eyes_of(go, steers=False)
    for _ in range(3):
        deck_read(go, held, p)
    held.step()
    assert held.seen() is None and held.cmd(leg, 1.2, x1) == 1.2


def test_a_read_is_of_where_the_truck_was_when_its_frame_was_taken(go):
    x = -(0.13 + go.shape.axle_tip)
    go.pose = (x, 0.0, 0.0)
    eyes = eyes_of(go)
    t = time.time()
    eyes.poses.clear()
    eyes.poses.extend([(t - 1.0, (x, 0.0, 0.0)), (t - 0.5, (x + 0.05, 0.0, 0.0))])
    go.pose = eyes.was = (x + 0.10, 0.0, 0.01)
    for _ in range(3):
        deck_read(go, eyes, (x, 0.004, 0.0), wall=t - 0.8)
    eyes.step()
    assert eyes.seen() == pytest.approx((x + 0.10, 0.004, 0.01), abs=1e-6)


@pytest.mark.parametrize("files, y, on", [(f, *c) for f in ((), ("insert_steer",)) for c in ((0.004, True), (0.060, False), (None, False))] + [(("near_stand",), 0.004, False)])
def test_past_the_near_stand_only_with_room_by_the_camera(go, monkeypatch, files, y, on):
    """``None``: nothing read, it stands there and looks as before. With the steering held it goes on by what was read."""
    begun = []

    async def roll(self, leg, cmd, way, arrived, watch=None, speed=None):
        eyes_of(self, "insert_steer" in files)
        for _ in range(0 if y is None else 3):
            deck_read(self, self.eyes, (self.pose[0], y, 0.0))
        self.eyes.step()
        while not arrived(self.pose, 0.0):
            self.pose = (self.pose[0] + 0.005, *self.pose[1:])
            self.eyes.step()
        begun.append(self.pose[1])
        return "arrived"

    async def straight():
        return 1.2

    go.looks_n = 0

    async def look():
        go.looks_n += 1
        go.pose = (go.pose[0], 0.0, 0.0)
        return True

    for f in files:
        (go.a.looks / f).write_text("")
    go.last, go.look, go.c.q = go.c.counts(), look, lambda: 0.0
    go.c.travel = lambda: [0.0, 0.0]
    monkeypatch.setattr(pg.Go, "roll", roll)
    monkeypatch.setattr(go, "straight", straight)
    del go.go_in
    assert asyncio.run(go.run()) == "in" and go.looks_n == (1 if on else 2)
    assert begun[-1] == pytest.approx(y if on and not files else 0.0, abs=1e-6)


def test_the_end_of_a_way_in_says_what_a_ruler_at_the_face_reads(go, capsys):
    p = (0.27 - go.shape.axle_tip, 0.006, 0.0)  # the truck 6 mm left of the pallet's middle: the pallet to its right
    go.pose = (p[0], 0.001, 0.0)
    eyes = eyes_of(go, steers=False)
    for _ in range(3):
        deck_read(go, eyes, p)
    eyes.step()
    eyes.end()
    assert "카메라로 오른쪽 6 mm, 바퀴로 오른쪽 1 mm" in capsys.readouterr().out


def test_a_frame_put_in_place_twice_counts_once(go):
    go.c.made_at = time.monotonic
    go.pose = (-(0.13 + go.shape.axle_tip), 0.0, 0.0)
    eyes = pg.Eyes(go, True)
    row = {"id": eyes.id, "wall": 5.0, "face": None}
    for n in range(4):
        tmp = go.a.looks / "t.tmp"
        tmp.write_text(json.dumps(row | {"wall": 5.0 + n // 2}))
        os.replace(tmp, eyes.back)
        time.sleep(0.12)
    eyes.over.set()
    eyes.files.join(2.0)
    assert [g["wall"] for g in eyes.came] == [5.0, 6.0]


@pytest.mark.parametrize("files, p, behind, ways", [
    ((), (-1.626, 0.037, -0.074), None, [("on", 0.19)]),  # the truck's sure look of 2026-12-29 that a drive of 18 s followed
    (("always_line_up",), (-1.626, 0.037, -0.074), None, ["drive"]),
    ((), (-1.424, 0.060, -0.02), None, [("back", 0.15), ("on", 0.13)]),  # too near for a bend to do: straight back first
    ((), (-1.424, 0.060, -0.02), 0.10, ["drive"])])  # a platform right behind: as before, planned
def test_the_blades_are_aimed_at_the_pockets_and_the_truck_is_not_lined_up(go, monkeypatch, files, p, behind, ways):
    did, angles, looks = [], [], []

    async def aimed(self, want, **_):
        angles.append(want)
        return want, 0.0

    async def roll(leg, cmd, way, done, watch=None, speed=None):
        k, on = 0.0 if cmd == 0.0 else go.steer_k, 0.0
        while not done(go.pose, 0.0):
            go.pose, on = go.pa.on_bend(go.pose, way * 0.005, k), on + 0.005
        did.append(("on" if way > 0 else "back", pytest.approx(on, abs=0.02)))
        return "arrived"

    async def align():
        did.append("drive")
        go.pose = (-(0.28 + go.shape.axle_tip), 0.0, 0.0)
        return "arrived"

    async def look():
        looks.append(go.pose)
        return True

    motor_for = go.steer.motor_for

    def bent(k):
        go.steer_k = k
        return motor_for(k)

    monkeypatch.setattr(pg.Leg, "aimed", aimed)
    monkeypatch.setattr(go.steer, "motor_for", bent)
    for f in files:
        (go.a.looks / f).write_text("")
    if behind is not None:
        go.c.state = _drawn(-go.footprint.rear_m - behind)
    go.roll, go.align, go.look, go.pose = roll, align, look, p
    assert asyncio.run(go.run()) == "in"
    assert did == ways and len(looks) == 2 and go.shape.way_in_gap(looks[-1]) > 0.02
    assert len(go.did) == 1  # and in, with no more in between


def test_a_bend_is_rolled_only_where_there_is_room_for_it(go):
    p, back, on, k = (-1.44, 0.064, math.radians(-3.1)), 0.15, 0.15, -0.10
    go.pose = p
    assert go.can_aim(p, 0.0, on, k) and go.can_aim(p, back, on, k)
    go.c.state = _drawn(-go.footprint.rear_m - 0.15)
    assert not go.can_aim(p, back, on, k) and go.can_aim(p, 0.0, on, k)
    go.c.state = {}
    go.tight, go.bounds = "BESIDE", type(go.bounds)(go.bounds.x_min_m, go.bounds.x_max_m, -0.97, 0.38)  # a trailer's wall (Codex): its tail
    assert not go.can_aim(p, back, on, k) and go.can_aim((-1.44, 0.0, 0.0), 0.0, on, k)


@pytest.mark.parametrize("y_mm, clear", [(-140, False), (-240, True), (0, True)])
def test_a_low_thing_the_bend_would_reach_and_straight_on_not(go, y_mm, clear):
    """Codex: 15 cm before the tips, 14 cm to the right, straight on clear of the right blade."""
    p, on, k = (-1.64, 0.030, 0.0), 0.20, -0.101
    go.pose = p
    go.seen = {"stops": [], "ahead_mm": [[[1440 + a, y_mm - b] for a in range(0, 12, 3) for b in range(0, 15, 3)]] * 4}
    assert go.can_aim(p, 0.0, on, k) is clear and go.can_aim(p, 0.0, on, 0.0)


@pytest.mark.parametrize(("at", "aside", "file", "frames", "sets"), [
    (0.13, 0.0, False, None, True), (0.40, 0.0, False, None, True), (1.0, 0.0, False, pg.FAR_FRAMES, False),
    (0.13, 0.05, False, None, False), (0.13, 0.0, True, None, False), (1.0, 0.0, True, None, False)])
def test_the_steering_is_set_while_a_look_that_leads_in_is_reckoned(go, monkeypatch, at, aside, file, frames, sets):
    """``at`` m the tips before the face; not where another way than in follows, not with the file that has it as before."""
    did, sent, read = [], [], -(at + go.shape.axle_tip)

    async def teleop(*_, **__):
        sent.append("setting" in did and "set" not in did)

    async def straight():
        did.append("setting")
        await asyncio.sleep(0.05)
        go.counts[:] = [n + 10 for n in go.counts]  # 1 mm: the wheels turned as it was set
        did.append("set")
        go.ready = 1.7

    async def ask(c, a, expect, wait, on_m=0.0, n=None, taken=None):
        did.append(n)
        await wait()
        taken()
        for _ in range(4):
            await asyncio.sleep(0.005)
            await wait()
        did.append("answer")
        return {"id": "new", "at": pg.time.time(), "face": list(go.pa.to_face((read, 0.0, 0.0), go.rear_x))}

    monkeypatch.setattr(pg, "ask", ask)
    go.c.q, go.c.teleop, go.c.hold = (lambda: 0.0), teleop, 0.0
    go.rough = False  # read surely before
    go.straight, go.pose = straight, (-(at + go.shape.axle_tip), aside, 0.0)
    if file:
        go.a.looks.joinpath(pg.LOOKS_FIRST).write_text("")
    del go.look
    assert asyncio.run(go.look())
    assert did == ([None, "setting", "answer", "set"] if sets else [frames, "answer"])
    assert not any(sent) and go.ready == (1.7 if sets else None)
    assert go.pose[0] == pytest.approx(read + (0.001 if sets else 0.0))


@pytest.mark.parametrize("first, sets", [("rough", 0), ("sure", 1), (None, 0)])
def test_a_place_read_roughly_sets_no_steering_ahead(go, monkeypatch, first, sets):
    """Read from afar it is 5 cm and 3 deg off: 56 of 67 looks after such a one led to a bend, a shift or a drive, and the steering
    had been set straight in vain; after a sure one 144 of 161 led in (mock, 2026-12-30)."""
    made, near = [], list(go.pa.to_face((-(0.30 + go.shape.axle_tip), 0.0, 0.0), go.rear_x))

    async def straight():
        made.append(1)
        return 1.7

    async def ask(c, a, expect, wait, on_m=0.0, n=None, taken=None):
        taken()
        await wait()
        rough = first == "rough" and not asked
        asked.append(1)
        return {"id": "new", "at": pg.time.time(), "face": None if rough else near, "rough": {"face": near} if rough else None}

    async def teleop(*_, **__):
        pass

    asked = []
    monkeypatch.setattr(pg, "ask", ask)
    monkeypatch.setattr(go, "set_yet", lambda: False, raising=False)
    go.c.q, go.c.teleop, go.c.hold = (lambda: 0.0), teleop, 0.0
    go.straight, go.pose = straight, (-(0.30 + go.shape.axle_tip), 0.0, 0.0)
    del go.look
    if first == "rough":
        go.pose = (-(1.0 + go.shape.axle_tip), 0.0, 0.0)  # a look from afar
    assert asyncio.run(go.look())
    if first is not None:
        assert asyncio.run(go.look())
    assert len(made) == sets and go.sure


def test_a_steering_that_stands_straight_yet_is_let_stand(go, monkeypatch):
    """The truck, 2026-12-29: set anew before each piece of a way in and before backing off the platform, 3 s each time, from where it stood."""
    at, asked = go.straight_deg(), []

    async def aimed(self, deg, **_):
        asked.append(round(deg - at, 1))
        go.c.q = lambda: math.radians(deg)
        go.steer.observe(math.radians(deg))
        return deg, deg

    monkeypatch.setattr(pg.Leg, "aimed", aimed)
    go.c.q = lambda: math.radians(at)
    assert asyncio.run(go.straight()) == pytest.approx(at) and asked == [6.0, 0.0]
    assert asyncio.run(go.straight()) == pytest.approx(at) and asked == [6.0, 0.0]
    monkeypatch.setattr(go, "moved", lambda: True, raising=False)
    del go.go_in
    assert asyncio.run(go.go_in(0.13)) == "moved" and asked == [6.0, 0.0]
    go.steer.wheel -= math.radians(0.87)  # the play came back meanwhile
    asyncio.run(go.straight())
    assert asked == [6.0, 0.0] * 2
    go.ready = None  # as after any way back
    asyncio.run(go.straight())
    assert asked == [6.0, 0.0] * 3


@pytest.mark.parametrize("other, sprung, stands", [
    ({}, 0.0, True), ({"boot": 8}, 0.0, False), ({"counts": [1000, 1001]}, 0.0, False), ({"straight": None}, 0.0, False),
    ({}, 4.0, False), ({}, None, False)])  # let go it sprang and came back: its play is on the other side; no record of the time between
def test_the_next_program_takes_the_steering_as_the_way_in_left_it(go, monkeypatch, tmp_path, other, sprung, stands):
    at, now = go.straight_deg(), pg.time.monotonic_ns()
    monkeypatch.setattr(pg, "boot", lambda a: 7)
    go.c.q = lambda: math.radians(at)
    if sprung is not None:
        (tmp_path / "one").mkdir()
        (tmp_path / "one" / "teleop.jsonl").write_text("".join(json.dumps(
            {"t": "state", "host_ns": now - 3_000_000_000 + n * 10_000_000, "steering_rad": math.radians(at + (sprung if 100 < n < 120 else 0.05))}) + "\n" for n in range(300)))
    go.stands_straight({"straight": [at, at, now - 2_900_000_000], "counts": [1000, 1000], "boot": 7, **other})
    assert go.set_yet() is stands


def test_a_look_that_breaks_off_leaves_no_steering_under_way(go, monkeypatch):
    left = []

    async def straight():
        try:
            await asyncio.sleep(5.0)
        except asyncio.CancelledError:
            left.append("cancelled")
            raise

    async def ask(c, a, expect, wait, on_m=0.0, n=None, taken=None):
        taken()
        await asyncio.sleep(0.01)
        raise pg.End("조종권이 끊김")

    async def run():
        with pytest.raises(pg.End, match="조종권"):
            await go.look()
        await asyncio.sleep(0.01)

    monkeypatch.setattr(pg, "ask", ask)
    go.rough = False  # read surely before
    go.straight = straight
    del go.look
    asyncio.run(run())
    assert left == ["cancelled"] and go.ready is None


def test_whether_the_steering_set_still_stands_is_told_by_its_play_too(go):
    go.c.q = lambda: math.radians(go.straight_deg())
    go.steer.wheel = go.link.branch(1, math.radians(go.straight_deg()))
    assert not go.set_yet()  # none was set
    go.ready = go.straight_deg()
    assert go.set_yet()
    go.steer.wheel -= math.radians(0.87)  # the motor back where it was, the wheel on the other side of its play
    assert not go.set_yet()


def _asks(go, monkeypatch, faces, before=0, after=0):
    """A camera that reads the pallet at ``faces`` one after the other; the wheels turn ``before`` its frames and ``after``, in counts."""
    asked = []

    async def ask(c, a, expect, wait, on_m=0.0, n=None, taken=None):
        asked.append(n)
        await wait()
        go.counts[:] = [k + before for k in go.counts]
        taken()
        go.counts[:] = [k + after for k in go.counts]
        await asyncio.sleep(0.02)
        await wait()
        return {"id": "new", "at": pg.time.time(), "face": list(go.pa.to_face(faces[min(len(asked), len(faces)) - 1], go.rear_x))}

    async def teleop(*_, **__):
        pass

    monkeypatch.setattr(pg, "ask", ask)
    go.c.q, go.c.teleop, go.c.hold = (lambda: 0.0), teleop, 0.0
    del go.look
    return asked


def test_what_the_wheels_turned_before_the_frames_is_in_them_already(go, monkeypatch):
    at = (-(0.13 + go.shape.axle_tip), 0.0, 0.0)
    _asks(go, monkeypatch, [at], before=30, after=10)

    async def straight():
        return 1.7

    go.straight, go.pose = straight, at
    assert asyncio.run(go.look())
    assert go.pose[0] == pytest.approx(at[0] + 0.001)  # the 10 after them alone


def test_nearer_than_the_wheels_said_it_looks_with_all_frames_before_it_goes_in(go, monkeypatch):
    """Three of six frames that see an opening shut are no majority, five of eight are."""
    near = (-(0.13 + go.shape.axle_tip), 0.0, 0.0)
    asked, sets = _asks(go, monkeypatch, [near]), []

    async def straight():
        sets.append(1)
        return 1.7

    go.straight, go.pose = straight, (-(0.60 + go.shape.axle_tip), 0.0, 0.0)
    assert asyncio.run(go.look())
    assert asked == [pg.FAR_FRAMES, None] and sets == [1] and go.sure


def test_a_steering_that_fails_ends_the_look_with_its_own_reason(go, monkeypatch):
    """Not its last command sent on until the camera answers."""
    sent = []

    async def straight():
        raise pg.s.Passing("상태가 잠깐 늦음")

    async def teleop(*_, **__):
        sent.append(1)

    at = (-(0.13 + go.shape.axle_tip), 0.0, 0.0)
    _asks(go, monkeypatch, [at])
    go.rough = False  # read surely before
    go.straight, go.pose, go.c.teleop = straight, at, teleop
    with pytest.raises(pg.s.Passing, match="늦음"):
        asyncio.run(go.look())
    assert sent == [1]  # the one before the frames were in


def test_a_steering_that_rolls_the_truck_has_it_looked_again_once_and_not_steered_again(go, monkeypatch):
    at = (-(0.13 + go.shape.axle_tip), 0.0, 0.0)
    asked, sets = _asks(go, monkeypatch, [at]), []

    async def straight():
        sets.append(1)
        go.ready = 1.7

    monkeypatch.setattr(go, "moved", lambda: len(asked) == 1, raising=False)
    monkeypatch.setattr(go, "set_yet", lambda: go.ready is not None, raising=False)
    go.rough = False  # read surely before
    go.straight, go.pose = straight, at
    assert asyncio.run(go.look())
    assert asked == [None, None] and sets == [1] and go.ready == 1.7


def _unseen(at_m, sides=("front",)):
    s = _drawn(at_m)
    s["goto"]["localize"]["platforms_unseen"] = [list(sides)]
    return s


def test_a_side_nobody_saw_leaves_less_room_but_never_none(go):
    """Behind the truck a board whose near side (its back) nobody saw: the short way back is shorter by what may be there, and where
    that would leave none the measured size alone is kept off, as before."""
    fp, go.pose = go.footprint, (-2.0, 0.0, 0.0)
    room = lambda gap, sides: -go.room(-0.30) if go.c.__dict__.update(state=_unseen(-fp.rear_m - gap, sides)) is None else None  # noqa: E731
    assert room(1.25, ()) == pytest.approx(0.30) == room(1.25, ("back",)) == room(1.0, ("front",))
    assert room(1.05, ()) == pytest.approx(0.30) and room(1.05, ("back",)) == pytest.approx(0.14, abs=0.03)
    assert room(0.25, ("back",)) == pytest.approx(room(0.25, ())) == pytest.approx(0.14, abs=0.03)


@pytest.mark.parametrize("wider, taken, told", [("way", "wide", 0), ("no_path:x", "measured", 1)])
def test_lining_up_has_its_way_first_and_then_looks_shortly_for_one_past_nothing_unseen(go, monkeypatch, wider, taken, told):
    asked, notes, go.pose = [], [], (-2.0, 0.0, 0.0)
    line = lambda y: (np.array([[-2.0, 0.0, 0.0], [-0.5, y, 0.0]]), np.ones(2), np.zeros(2))  # noqa: E731

    def plan(p, sure, bounds, fp, k, shape, *, others=(), plan_s=20.0):
        asked.append((round(others[0].length_m, 2), plan_s))
        return line(0.0) if len(asked) == 1 else wider if wider != "way" else line(0.1)

    async def follow(plan):
        return "wide" if plan[0][1][1] else "measured"

    async def held(*a, **k):
        return None

    monkeypatch.setattr(go.pa, "plan_to_stand", plan)
    go.follow, go.c.check, go.c.q, go.c.teleop, go.c.hold, go.see = follow, lambda: None, lambda: 0.0, held, None, lambda q: None
    go.c.put = lambda e, **k: notes.append(e)
    go.c.state = _unseen(2.6, ("front",))  # a board ahead, what may be before it on the way
    assert asyncio.run(go.align()) == taken and notes.count("platform_unseen_side") == told
    assert asked == [(0.5, 20.0), (1.3, 0.4)]
    asked.clear()
    go.c.state = _drawn(1.6)  # all of it seen: looked for once, as ever
    asyncio.run(go.align())
    assert asked == [(0.5, 20.0)]


def test_no_aim_with_room_for_what_may_be_there_is_taken_by_the_measured_size(go):
    """Codex: 0.91 m behind the truck a board whose near side nobody saw, the last of the rounds driven: it would have ended there."""
    p = go.pose = (-1.424, 0.060, -0.02)
    go.pa.Loop.__init__(loop := object.__new__(type(go.loop)), go.shape)
    loop.bend, loop.can, loop.can_less, loop.drives = go.pa.PLAN_K * go.k, go.can_aim, go.can_aim_past, loop.rounds
    notes = []
    go.c.put = lambda e, **k: notes.append(e)
    go.c.state = _unseen(-go.footprint.rear_m - 0.91, ("back",))
    do = loop.looked(True, p, True, False)
    assert do[0] == "aim" and do[1] == pytest.approx(0.15) and notes == ["platform_unseen_side"] and go.aims_past
    assert go.room(-0.15) == pytest.approx(-0.15) and notes == ["platform_unseen_side"]  # and rolled whole
    loop.can_less = None
    loop.aims = 0
    assert loop.looked(True, p, True, False) == ("end", "rounds")


def test_a_goals_answer_is_waited_for_longer_than_the_client_looks_for_it():
    """Both 120 s: the tool gave up just before the answer and asked the same again, three times (mock, 2026-12-31)."""
    from tools import goto_drive

    assert 2 * goto_drive.NARROW_PLAN_S + 10.0 <= pg.ANSWER_S < pg.WAY_S / 2  # and still asked three times before the drive over the map is given up


@pytest.mark.parametrize("late, again", [(0.0, False), (0.06, False), (0.20, False), (0.20, True)])
def test_the_maps_place_told_late_is_carried_on_by_the_wheels(go, late, again):
    """The truck 2026-12-30 21:53: no word for 8.1 s as it went in, its last place 6.2 cm behind. ``again``: the wheels counted anew since, no
    telling how far it went; the place as it was told."""
    platform, away = [0.25, 0.0, 0.0, 0.5, 0.6, 0.18], go.shape.axle_tip - 0.27
    go.a.off_cm, go.a.aisle, go.pose, go.on_m = 0.0, None, (-away, 0.0, 0.0), 0.18
    turn = 0.7  # of the wheels' own frame on the map
    at = lambda d: (5.0 + d * math.cos(turn), -3.0 + d * math.sin(turn), turn)  # noqa: E731
    here = {"status": "accepted", "pose": [0.05 - away - late, 0.0, 0.0], "wheel": [*at(0.0), 2.0], "platforms": [platform]}
    x, y, w = at(late)
    go.c.state = {"goto": {"child": True, "localize": here}, "odom_wheel": {"x_m": x, "y_m": y, "yaw_rad": w, "restarts": 3 if again else 2}}
    off, place = pg.by_map_off(go.c, go), pg.on_map(go.c, go.a, go.pose)
    assert place == pytest.approx((0.05 - away - (late if again else 0.0), 0.0, 0.0))
    assert off == pytest.approx(pg.way_off(platform, [0.05 - (late if again else 0.0), 0.0, 0.0], go.shape), abs=0.011)


@pytest.mark.parametrize("stands_m, aisle", [(0.05, None), (-0.10, None), (-0.25, None), (None, None), (None, 1.7), ("gone", None)])
def test_how_far_it_backs_off_a_platform_is_by_where_the_pallet_was_read(go, stands_m, aisle):
    """Marked with its face 10 cm out before the platform's edge, read ``stands_m`` in from it: so far that none of it is over the platform,
    no farther. None: no place on the map, and 15 cm more than the mark asks for but in an aisle. "gone": the client that finds it is, its last place there yet."""
    platform = [0.25, 0.0, 0.0, 0.5, 0.6, 0.18]  # from the map's 0 on
    marked = pg.way_off(platform, [-0.10, 0.0, 0.0], go.shape)
    away = go.shape.axle_tip - 0.27
    go.a.off_cm, go.a.aisle, go.pose, go.on_m = 100.0 * marked, aisle, (-away, 0.0, 0.0), 0.18
    child, stands_m = stands_m != "gone", None if stands_m == "gone" else stands_m
    go.c.state = {"goto": {"child": child, "localize": {"status": "lost" if stands_m is None and child else "accepted", "pose": [(stands_m or 0.0) - away, 0.0, 0.0],
                                                        "platforms": [platform]}}}
    got = pg.off_as_read(go.c, go.a, go)
    if stands_m is None:
        assert got == pytest.approx(marked + (pg.MARKED_M if aisle is None else 0.0))
    else:
        assert stands_m + go.shape.depth - 1e-6 <= got < max(0.0, stands_m + go.shape.depth) + 0.05
