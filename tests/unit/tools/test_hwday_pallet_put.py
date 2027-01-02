"""tools/hwday/pallet_put.py's own decisions: the loaded outline and the drop place it asks the drive for, when a lowering
counts as done, and that every other end leaves the forks alone (the whole on the mock truck is
tests/integration/test_pallet_put_hil.py)."""

import asyncio
import contextlib
import importlib.util
import json
import math
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("websockets")
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "hwday"))
_spec = importlib.util.spec_from_file_location("pallet_put", REPO / "tools" / "hwday" / "pallet_put.py")
pp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pp)
from test_hwday_pallet_go import Console as GoConsole  # noqa: E402

SETUP = pp.pl.setup(REPO)
AT = [4.0, 1.0, 90.0]


def test_the_loaded_outline_is_the_shallowest_pallet_past_the_tips_and_no_wider_than_the_truck():
    sh = pp.shape(SimpleNamespace(setup=SETUP))
    front, rear, half = pp.outline(sh)
    assert (rear, half) == (0.17, 0.36)
    ahead, aside, corners = [], [], [(x, y) for x in (0.0, 0.295) for y in (-0.2275, 0.2275)]
    for deep in (0.22, 0.245, 0.275):  # raise_forks lifts it from the first on
        for deg in range(-16, 17):
            for mm in range(-30, 31, 2):  # the tips off the pockets' middle
                w, y = math.radians(deg), mm / 1000
                at = (deep - 1.29 * math.cos(w), y - 1.29 * math.sin(w), w)
                if sh.room(at) >= 0.015:  # the watch on the way in lets it stand so
                    ahead += [(cx - at[0]) * math.cos(w) + (cy - at[1]) * math.sin(w) for cx, cy in corners]
                    aside += [abs((cy - at[1]) * math.cos(w) - (cx - at[0]) * math.sin(w)) for cx, cy in corners]
    assert front - 0.02 < max(ahead) <= front and max(aside) < half


# ---------------------------------------------------------------- the drive over the map
class Console(GoConsole):
    """The goal's end as GotoSession._end leaves the card: the goal and its snap gone, the goto client's last status kept,
    with where it believes it stands (``at``: off the snap by this much; None: it did not say)."""

    def __init__(self, *, at=(0.0, 0.0, 0.0), **f):
        super().__init__(**f)
        self.at, self.counts, self.m_per_count = at, lambda: [0, 0], [1e-4, 1e-4]

    async def must(self, kind, **f):
        r, g = await super().must(kind, **f), self.state["goto"]
        if kind == "lease_release" and f.get("handoff"):
            pose = None if self.at is None else [v + d for v, d in zip(g["snap"]["pose"], self.at, strict=True)]
            g.update(snap=None, goal=None, status={"goal_id": g["ended"]["goal_id"], "phase": self.end, "pose": pose})
        return r


def there(c, **f):
    with tempfile.TemporaryDirectory() as looks:
        a = SimpleNamespace(**{**dict(repo=str(REPO), setup=SETUP, looks=Path(looks), runs_dir="/nowhere", until="out", lift_cm=6.0, at=AT, kind="put"), **f})
        asyncio.run(pp.goto(c, a))
    return a


def test_it_drives_loaded_round_the_other_pallets():
    c = Console()
    a = there(c, others=[[4.65, 1.0, 90.0]])
    f, sh = c.asked[1][1], pp.shape(a)
    assert f["avoid"] == [] and f["others"] == [pytest.approx([4.65, 1.0 + sh.depth / 2, math.pi / 2, sh.depth, sh.width])]


def test_it_drives_loaded_to_where_the_face_is_to_stand_and_leaves_pallet_go_as_it_was(capsys):
    was, c = {k: getattr(pp.pg, k) for k in ("camera_on", "marked", "SPOT", "say")}, Console()
    a = there(c)
    assert [k for k, _ in c.asked] == ["lease_request", "goto_set", "lease_release"]
    f = c.asked[1][1]
    assert f["goal"] == pytest.approx([4.0, 1.0 - (1.29 - 0.275)], abs=0.01) and f["yaw"] == pytest.approx(math.pi / 2)
    assert f["avoid"] == [] and f["outline"] == pp.outline(pp.shape(a)) and f["back_m"] == pp.BACK_M
    assert a.placed == pytest.approx(AT, abs=0.002)
    assert {k: getattr(pp.pg, k) for k in was} == was and c.must.__func__ is Console.must
    out = capsys.readouterr().out
    assert "놓을 자리에 도착" in out and "계획한" not in out and "렌즈" not in out and "카메라" not in out


def test_the_pallets_place_is_where_the_truck_stands_not_where_it_was_sent():
    """An arrival is one up to 0.15 m and 8 deg off, and the face is 1.015 m ahead of the axle."""
    a = there(Console(at=(0.10, -0.05, math.radians(6.0))))
    w = math.radians(96.0)
    assert a.placed == pytest.approx([4.10 + 1.015 * math.cos(w), 1.0 - 1.015 - 0.05 + 1.015 * math.sin(w), 96.0], abs=0.01)
    assert a.placed_by == "arrived"


def test_the_face_is_where_the_way_in_left_it_and_what_the_drive_fell_short_is_kept(tmp_path, monkeypatch):
    """0.998 m ahead of the axle and 2 cm aside, not 1.015: the truck, 2026-12-23. It is sent where the pallet comes to the mark all the
    same (until 2026-12-30: 2 cm beside it). The drive ended 4 cm short."""
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    a = SimpleNamespace(looks=tmp_path)
    pp.pg.note(a, pose=[-0.998, 0.02, 0.0])
    c = Console(at=(0.0, -0.04, 0.0))
    c.counts = lambda: [70, 80]
    a = there(c, looks=tmp_path)
    assert a.placed == pytest.approx([4.0, 1.0 - 0.04, 90.0], abs=0.002)
    m = pp.pg.noted(a)
    assert m["short"] == dict(pose=[pytest.approx(-0.04, abs=1e-6), 0.0, 0.0], counts=[70, 80], boot=5, face=a.placed) and m["pose"] == [-0.998, 0.02, 0.0]


def test_a_place_only_planned_is_said_to_be(capsys):
    a = there(Console(at=None))
    assert a.placed == pytest.approx(AT, abs=0.002) and a.placed_by == "planned" and "계획한 자리" in capsys.readouterr().out


def test_what_an_earlier_drive_fell_short_is_not_kept_for_the_next(tmp_path):
    pp.pg.note(SimpleNamespace(looks=tmp_path), short=dict(pose=[-0.08, 0.0, 0.0], counts=[0, 0], boot=5, face=AT))
    a = there(Console(at=None), looks=tmp_path)
    assert pp.pg.noted(a)["short"] is None


def test_a_record_that_cannot_be_written_does_not_keep_it_from_putting_down(rig, monkeypatch):
    pp.pg.note(rig.a, pose=[-0.998, 0.0, 0.0], short=dict(pose=[-0.06, 0.0, 0.0], counts=[1000, 1000], boot=5, face=AT))
    note = pp.pg.note

    def full(a, **what):
        if "short" in what:
            raise OSError("no space")
        note(a, **what)

    monkeypatch.setattr(pp.pg, "note", full)
    rig.run()
    assert rig.did[:2] == ["straight", "lower"]


def test_a_place_moved_a_little_is_taken_and_told(capsys):
    a = there(Console(snap=(0.2, 0.1, 0.0)))
    assert a.placed == pytest.approx([4.2, 1.1, 90.0], abs=0.002) and "0.22 m 옮긴 자리" in capsys.readouterr().out


@pytest.mark.parametrize("c,why", [
    (dict(snap=(0.7, 0.0, 0.0)), "놓을 자리에 못 섬"), (dict(snap=None), "길이 없음"), (dict(map_id=None), "지도 이동"), (dict(end="failed"), "도착으로 끝나지"),
    (dict(end="stopped"), "도착으로 끝나지")])
def test_a_place_not_reached_ends_it(c, why, monkeypatch):
    monkeypatch.setattr(pp.pg, "WAY_S", -1.0)
    was, c = pp.pg.marked, Console(**c)
    with pytest.raises(pp.End, match=why):
        there(c)
    assert pp.pg.marked is was
    assert why == "도착으로 끝나지" or "lease_release" not in [k for k, _ in c.asked]


# ---------------------------------------------------------------- the way back to where the round began
HOME = [0.0, 0.0, 0.0]


def home(tmp_path, c, *, away=(-(1.29 + 0.45), 0.0, 0.0), counts=(5, 5), told=None, **f):
    """``home`` asked for with the truck out of the pallet it put down, ``away`` before its face, at (3, 1, 90 deg) on the map."""
    c.state["goto"]["localize"] = {"status": "accepted", "pose": [3.0, 1.0, math.pi / 2], **(told or {})}
    c.counts = lambda: list(counts)
    if away is not None:
        (tmp_path / "on_forks.json").write_text(json.dumps({"at": time.time(), "out": True, "away": {"pose": list(away), "counts": [5, 5]}}))
    a = SimpleNamespace(**{**dict(repo=str(REPO), setup=SETUP, looks=tmp_path, until="home", lift_cm=6.0, at=HOME, pallet=[3.1, 2.8, 90.0], kind="home"), **f})
    asyncio.run(pp.go_home(c, a))
    return a


def test_home_goes_round_the_pallet_it_put_down_unloaded(tmp_path):
    c = Console()
    a = home(tmp_path, c)
    assert [k for k, _ in c.asked] == ["lease_request", "goto_set", "lease_release"]
    f = c.asked[1][1]
    assert f["goal"] == [0.0, 0.0] and f["yaw"] == 0.0 and "outline" not in f and "back_m" not in f
    sh = pp.shape(a)
    x, y, w, long, wide = f["avoid"][0]
    assert (x, y, w) == pytest.approx((3.0, 1.0 + 1.74 + sh.depth / 2, math.pi / 2), abs=1e-6) and (long, wide) == (sh.depth, sh.width)
    assert a.back_m == 0.0


def test_the_pallet_gone_round_is_where_it_stands_though_the_map_told_the_way_out_late(tmp_path):
    """15 cm out since the map's place was told: the box stood 15 cm on, and an aisle leaves 5 (Codex 2027-01-01)."""
    c = Console()
    c.state["odom_wheel"] = {"x_m": -0.15, "y_m": 0.0, "yaw_rad": 0.0, "restarts": 1}
    a = home(tmp_path, c, told=dict(pose=[3.0, 1.15, math.pi / 2], wheel=[0.0, 0.0, 0.0, 1.0]))
    assert c.asked[1][1]["avoid"][0][:2] == pytest.approx([3.0, 1.0 + 1.74 + pp.shape(a).depth / 2], abs=1e-6)


def test_home_out_of_a_trailer_is_not_turned_to_the_walls_beside_the_pallet_put_down(tmp_path):
    """Those walls stand beside the pallet, not beside the place it goes home to: that went onto the pallet's middle line, 1.2 m aside (Codex q108)."""
    c = Console()
    home(tmp_path, c, beside=[0.48, 0.97], near_walls=True)
    f = c.asked[1][1]
    assert f["goal"] == [0.0, 0.0] and f["narrow"] == pp.pg.BESIDE_CLEAR_M and "beside" not in f


@pytest.mark.parametrize("f", [dict(counts=(900, 900)), dict(away=None)])
def test_with_no_word_of_where_the_pallet_stands_its_drop_place_is_gone_round(tmp_path, f):
    c = Console()
    a = home(tmp_path, c, **f)
    assert c.asked[1][1]["avoid"][0][:2] == pytest.approx([3.1, 2.8 + pp.shape(a).depth / 2])


def test_no_way_home_backs_a_little_and_asks_again_from_there_three_times_at_most(tmp_path):
    """The drive ends before anything moved: the lease is given back, this run backs, and pallet_round.py begins the stage again."""
    for n in (1, 2, 3):
        c = GoConsole(snap=None)
        a = home(tmp_path, c, away=(-(1.29 + 0.45), 0.0, 0.0) if n == 1 else None)
        assert a.back_m == pytest.approx(0.30) and [k for k, _ in c.asked] == ["lease_request", "goto_set", "lease_release"]
        assert c.lease is None and c.first_gen == c.state["control_gen"] and (pp.pg.noted(a).get("backed") or 0) == n - 1
        pp.pg.note(a, backed=n)  # as the way back is begun: one that never armed is not counted
    c = GoConsole(snap=None)
    with pytest.raises(pp.End, match="3 번"):
        home(tmp_path, c, away=None)
    assert [f.get("narrow") for k, f in c.asked if k == "goto_set"] == [None] * 2 and [f.get("turns") for k, f in c.asked if k == "goto_set"] == [None, True]  # turning on the spot too, before a person


@pytest.mark.parametrize(("free", "goals", "back"), [(None, 1, 0.30), (2.0, 1, 0.30), (0.55, 1, 0.30), (0.49, 2, 0.30), (0.40, 2, 0.25), (0.25, 2, 0.10), (0.17, 2, None)])
def test_no_way_home_backs_by_what_the_lidar_sees_free_behind(tmp_path, monkeypatch, free, goals, back):
    """HIL 2027-01-01, mixed round 54: three times 0.30 m with 0.84 m behind it, into the wall. Backed to 0.2 m of one not even a turn ahead
    was let go, where from before it there was a way 20 cm off everything: turning on the spot is asked for first there (rounds 99 and 0.8 m)."""
    monkeypatch.setattr(pp.pg, "OFF_WAIT_S", 0.0)
    c = GoConsole(snap=None)
    c.state["odom_wheel"] = {"x_m": -0.1, "y_m": 0.0, "yaw_rad": 0.0, "restarts": 1}
    told = {} if free is None else {"behind": [free + 0.1, 9.9, 0.0, 0.0, 0.0, 1.0]}  # told 10 cm of the way ago
    if back is None:
        with pytest.raises(pp.End, match="길"):
            home(tmp_path, c, told=told)
    else:
        assert home(tmp_path, c, told=told).back_m == pytest.approx(back)
    asked = [f for k, f in c.asked if k == "goto_set"]
    assert [f.get("turns") for f in asked] == [None, True][:goals] and not any(f.get("narrow") for f in asked) and all(len(f["avoid"]) == 1 for f in asked)
    assert asked[0]["avoid"] == asked[-1]["avoid"]  # the pallet put down is gone round both times


def test_the_way_home_that_turns_on_the_spot_is_asked_for_again_for_half_a_minute_not_five(tmp_path, monkeypatch):
    usual, seen = pp.pg.WAY_S, []

    async def goto(c, a, **k):
        seen.append(pp.pg.WAY_S)
        raise pp.pg.NoWay("no_path") if len(seen) == 1 else pp.End("way_blocked")

    monkeypatch.setattr(pp.pg, "goto", goto)
    c = GoConsole(snap=None)
    c.state["odom_wheel"] = {"x_m": -0.1, "y_m": 0.0, "yaw_rad": 0.0, "restarts": 1}
    with pytest.raises(pp.End, match="way_blocked"):
        home(tmp_path, c, told={"behind": [0.45, 9.9, 0.0, 0.0, 0.0, 1.0]})
    assert seen == [usual, pp.BACK_TRY_S] and pp.pg.WAY_S == usual


@pytest.mark.parametrize(("free", "gone"), [(None, 0.30), (1.0, 0.30), (0.35, 0.20)])
def test_the_back_for_a_way_home_ends_before_what_the_lidar_sees(rig, free, gone):
    (rig.tmp / "on_forks.json").write_text(json.dumps({"at": time.time(), "out": True, "away": {"pose": [-1.74, 0.0, 0.0], "counts": [1000, 1000]}}))
    rig.a.kind = rig.a.until = "home"
    rig.a.back_m, rig.a.at, rig.watch = 0.3, HOME, None
    sees(rig.c, free)
    with pytest.raises(pp.d.Again):
        rig.run()
    assert pp.pg.noted(rig.a)["away"]["pose"][0] == pytest.approx(-1.74 - gone, abs=0.01)


@pytest.mark.parametrize(("free", "tip"), [(None, pp.CLEAR_TIP_M), (3.0, pp.CLEAR_TIP_M), (0.0, None)])
def test_out_of_the_pallet_it_goes_on_only_as_far_as_the_lidar_sees_free(rig, free, tip):
    sees(rig.c, free)
    rig.run()
    assert rig.go.shape.tip(rig.go.pose) == pytest.approx(rig.go.pa.STAND_TIP_M if tip is None else tip, abs=0.01)  # the way in, whatever stands there now


@pytest.mark.parametrize(("why", "walls", "turned", "backed", "behind", "backs"), [
    ("way_blocked", True, (0, 0), 0, 0.5, True), ("way_blocked", True, (145, 0), 0, 9.9, True),  # the steering turned them a little
    ("way_blocked", True, (0, 0), 3, 9.9, False),  # backed enough: waited for as ever
    ("way_blocked", True, (3000, 3000), 0, 9.9, False),  # it had got on its way
    ("way_blocked", True, (0, 0), 0, 0.2, False), ("way_blocked", True, (0, 0), 0, None, False),  # somebody behind it (Codex q126); not said
    ("way_blocked", False, (0, 0), 0, 9.9, False), ("goal_missed", True, (0, 0), 0, 9.9, False),
    ("way_blocked", "turns", (0, 0), 0, 0.5, True), ("way_blocked", "turns", (0, 0), 0, 0.2, False)])  # in the open, turning on the spot
def test_a_way_home_held_between_walls_from_where_it_backed_out_backs_straight_first(tmp_path, monkeypatch, why, walls, turned, backed, behind, backs):
    """HIL 2027-01-01, a trailer's door of 1.35 m: seven drives of 50 s held by the wall beside the truck, not one of them moved."""
    class Held(Console):
        async def must(self, kind, **f):
            n = len([1 for k, _ in self.asked if k == "goto_set"])
            r = await super().must(kind, **f)
            if kind == "lease_release" and f.get("handoff") and n < 2:
                self.state["goto"]["ended"].update(end="failed", reason=why)
                self.state["goto"]["status"]["behind_m"] = behind
                self.counts = lambda: [5 + k for k in turned]  # by the drive that ended, not before it
            return r

    monkeypatch.setattr(pp.pg, "REST_S", (0.01, 0.02))
    monkeypatch.setattr(pp.pg, "boot", lambda a: 7)
    c = Held()
    c.track = 0.53
    monkeypatch.setattr(pp.pg, "OFF_WAIT_S", 0.0)
    (tmp_path / "on_forks.json").write_text(json.dumps({"at": time.time(), "out": True, "backed": backed, "squeeze": walls == "turns",
                                                      "away": {"pose": [-1.74, 0.02, 0.0], "counts": [5, 5], "boot": 7}}))
    a = home(tmp_path, c, away=None, near_walls=walls is True)
    assert (a.back_m == pytest.approx(0.30)) is backs and len([1 for k, _ in c.asked if k == "goto_set"]) == (1 if backs else 2)
    assert c.lease is None and pp.pg.BACK_ON is None


def test_backing_goes_straight_and_keeps_where_the_pallet_stands(rig):
    (rig.tmp / "on_forks.json").write_text(json.dumps({"at": time.time(), "out": True, "backed": 1, "away": {"pose": [-1.74, 0.0, 0.0], "counts": [1000, 1000]}}))
    rig.a.kind, rig.a.until, rig.a.back_m = "home", "home", 0.3
    rig.a.at, rig.watch = HOME, None
    with pytest.raises(pp.d.Again):
        rig.run()
    m = pp.pg.noted(rig.a)
    assert rig.did[0] == "straight" and rig.did[1][2] == -1 and m["away"]["pose"][0] == pytest.approx(-2.04, abs=0.01) and m["backed"] == 2


@pytest.mark.parametrize(("boot", "pose"), [(7, [-1.7325, 0.0, math.degrees(0.05)]), (8, None)])
def test_the_way_back_is_measured_from_where_the_wheels_say_it_stands_now(rig, monkeypatch, boot, pose):
    """One wheel 1.5 cm on since the pallet was left is 2.9 deg of the truck on this track: a wall beside it is as much nearer behind (Codex q126)."""
    monkeypatch.setattr(pp.pg, "boot", lambda a: boot)
    rig.c.counts = lambda: [1000, 1150]
    got = pp.stands(rig.c, rig.a, {"pose": [-1.74, 0.0, 0.0], "counts": [1000, 1000], "boot": 7})
    assert got is None if pose is None else [*got[:2], math.degrees(got[2])] == pytest.approx(pose, abs=2e-3)


def sees(c, free):
    """The lidar's word of what is free behind the truck of ``rig``."""
    c.state.update(odom_wheel={"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "restarts": 0}, goto={"localize": {} if free is None else {"behind": [free, 9.9, 0.0, 0.0, 0.0, 0.0]}})


@pytest.mark.parametrize("held", [True, False])
def test_a_steering_that_does_not_come_straight_gives_up_the_way_back_not_the_way_home(rig, held):
    (rig.tmp / "on_forks.json").write_text(json.dumps({"at": time.time(), "out": True, "away": {"pose": [-1.74, 0.0, 0.0], "counts": [1000, 1000]}}))
    rig.a.kind = rig.a.until = "home"
    rig.a.back_m, rig.a.held, rig.a.at, rig.watch, rig.cmd = 0.3, held, HOME, None, None
    with pytest.raises(pp.d.Again, match="기다립니다" if held else "제자리에서 도는 길"):
        rig.run()
    assert bool(pp.pg.noted(rig.a).get("no_room")) is held and rig.did == ["straight"]
    if not held:
        assert pp.pg.noted(rig.a)["squeeze"]
        with pytest.raises(pp.End, match="물러날 수 없음"):  # looked for already
            rig.run()


@pytest.mark.parametrize("held", [True, False])
def test_with_no_room_behind_a_way_that_is_only_held_is_waited_for(rig, held):
    (rig.tmp / "on_forks.json").write_text(json.dumps({"at": time.time(), "out": True, "away": {"pose": [-1.74, 0.0, 0.0], "counts": [1000, 1000]}}))
    rig.a.kind = rig.a.until = "home"
    rig.a.back_m, rig.a.held, rig.a.at, rig.watch = 0.3, held, HOME, None
    with pytest.MonkeyPatch.context() as m:
        m.setattr(pp.pg.Go, "room", lambda self, m, k=0.0: 0.0)
        m.setattr(pp.pg, "OFF_WAIT_S", 0.0)
        with pytest.raises(pp.d.Again, match="기다립니다" if held else "제자리에서 도는 길"):
            rig.run()
        if not held:
            with pytest.raises(pp.End, match="자리도 없음"):  # looked for already
                rig.run()
    assert bool(pp.pg.noted(rig.a).get("no_room")) is held and not rig.did


def test_somebody_going_by_behind_does_not_end_the_way_home(rig, monkeypatch):
    """Codex q129: turned on the spot already, 3 cm free for a moment, and the round was over."""
    (rig.tmp / "on_forks.json").write_text(json.dumps({"at": time.time(), "out": True, "squeeze": True, "away": {"pose": [-1.74, 0.0, 0.0], "counts": [1000, 1000]}}))
    rig.a.kind = rig.a.until = "home"
    rig.a.back_m, rig.a.at, rig.watch = 0.3, HOME, None
    sees(rig.c, 0.16)
    waited = []

    async def sleep(s):
        waited.append(s)
        sees(rig.c, 2.0)

    rig.c.neutral = sleep
    monkeypatch.setattr(pp.pg.asyncio, "sleep", sleep)
    with pytest.raises(pp.d.Again):
        rig.run()
    assert waited and pp.pg.noted(rig.a)["away"]["pose"][0] == pytest.approx(-2.04, abs=0.01)


def test_the_way_out_keeps_where_the_pallet_was_left(rig):
    rig.run()
    m = pp.pg.noted(rig.a)
    assert m["out"] and m["away"]["counts"] == [1000, 1000] and m["away"]["pose"][0] == pytest.approx(-(1.29 + pp.CLEAR_TIP_M), abs=0.02)


def test_backing_for_a_way_home_is_begun_again_and_keeps_where_the_pallet_stands(rig, monkeypatch):
    did = []

    async def back_more(c, go, m):
        did.append(m)

    monkeypatch.setattr(pp, "back_more", back_more)
    rig.a.kind = rig.a.until = "home"
    rig.a.back_m, rig.a.at = 0.3, HOME
    with pytest.raises(pp.d.Again):
        rig.run()
    assert did == [0.3]
    rig.a.back_m = 0.0
    rig.run()
    assert did == [0.3]


def test_no_way_for_the_loaded_truck_is_asked_for_again(monkeypatch):
    monkeypatch.setattr(pp.pg, "REST_S", (0.01, 0.02))
    c = Console(snap=None)
    was, n = c.must, []

    async def must(kind, **f):
        if kind == "goto_set":
            n.append(1)
            c.snap_by = None if len(n) < 3 else (0.0, 0.0, 0.0)
        r = await was(kind, **f)
        c.state["lease"] = {"holder": None}
        return r

    c.must = must
    there(c)
    assert len(n) == 3 and [f for k, f in c.asked if k == "lease_release"] == [{}, {}, {"handoff": "goto"}]


def test_forks_said_higher_than_the_lift_goes_end_it_before_it_drives():
    c = Console()
    with pytest.raises(pp.End, match="승강 끝"):
        there(c, lift_cm=22.0)
    assert not c.asked


# ---------------------------------------------------------------- the lowering
class Lift:
    """The console's press and the board's rows of it: forks ``high`` m up go down at ``mps``, stand at ``floor`` m, and
    draw ``held_ma`` there, ``start_ma`` for the first 0.12 s; ``cut``: the board ends the press after so long; ``mute_at`` s: the record stops there."""

    def __init__(self, tmp_path, *, high=0.06, mps=0.0705, floor=0.0, held_ma=5400, cut=None, cuts=99, faults=(), mute_at=None):
        (tmp_path / "one").mkdir()
        self.path = tmp_path / "one" / "teleop.jsonl"
        self.path.write_text("")
        self.runs, self.h, self.mps, self.floor, self.held_ma, self.cut, self.faults = tmp_path, high, mps, floor, held_ma, cut, list(faults)
        self.us, self.presses, self.sent, self.press, self.dead_s = 0, [], [], None, 0.0  # dead_s: of a press, before they move
        self.hold, self.state, self.put = 0.123, {"battery": {"v": 12.05}}, lambda *a, **k: None
        self.stop_at, self.mute_at, self.cuts = None, mute_at, cuts  # presses the board ends, from the first
        self.stop_as = pp.End
        self.unseen, self.slot = 0, 0  # of them, those the page never showed begun

    def check(self):
        if self.stop_at is not None and self.us >= self.stop_at * 1e6:
            raise self.stop_as("멈춤 또는 모드 바뀜")

    async def teleop(self, ratio, *, live, lift=0, speed=0.0):
        self.sent.append((ratio, live, lift))
        if not lift:  # no press: the board's rows come all the same
            self.row(0, 0)

    def row(self, duty, ma):
        if self.mute_at is not None and self.us >= self.mute_at * 1e6:
            time.sleep(0.005)
            return
        with open(self.path, "a") as f:
            self.slot += 1
            f.write(json.dumps({"t": "state", "host_ns": time.monotonic_ns(), "boot_id": 1, "mcu_time_us": self.us, "arm_gen": 3, "state_slot": self.slot,
                                "duty_e4": [0, 0, 0, duty], "current_ma": [0, 0, 0, ma], "fault_flags": self.faults}) + "\n")

    trouble = staticmethod(pp.s.Passing)

    async def neutral(self, _s):
        await asyncio.sleep(0.02)
        self.us += 10_000
        self.row(0, 0)
        self.check()

    async def run_lift(self, c, st, way, seconds):
        self.presses.append((way, seconds))
        t0 = self.us
        try:
            while self.us - t0 < min(seconds, self.cut if self.cut is not None and len(self.presses) <= self.cuts else 9.0) * 1e6:
                await c.teleop(0.9, live=True, lift=-1)
                self.us += 10_000
                self.h = max(self.floor, self.h - self.mps * 0.01 * (self.us - t0 > self.dead_s * 1e6))
                ma = self.held_ma if self.h <= self.floor else 3700 if self.us - t0 <= 120_000 and self.held_ma > 600 else 600
                self.row(6000, ma)  # reverse: true -- the board raises to bring them down
                c.check()
        finally:
            await c.teleop(0.9, live=False)
            self.us += 10_000
            self.row(0, 0)
            self.press = (0, 0, (self.us - t0) / 1e6)
        if len(self.presses) <= self.unseen:
            self.press = None
            raise pp.s.NotBegun("누름이 시작되지 않음: release_first")


def lowered(monkeypatch, lift, cm=6.0, *, over=None, up=None, **f):
    """``over(lift, on_m)``, ``up(lift)``: what the camera says of the height over the platform, over the floor; None: it never tells."""
    async def up_yet(c, a, face):
        lift.asked_up += 1
        return None if up is None else up(lift)

    lift.asked_up = 0
    monkeypatch.setattr(pp, "up_yet", up_yet)
    monkeypatch.setattr(pp, "LET_GO_S", 0.0)
    async def over_it(c, a, on_m, face):
        lift.looks += 1
        return None if over is None else over(lift, on_m)

    lift.looks = 0
    monkeypatch.setattr(pp, "over_it", over_it)
    monkeypatch.setattr(pp.s, "run_lift", lift.run_lift)
    asyncio.run(pp.lower(lift, None, SimpleNamespace(repo=str(REPO), runs_dir=str(lift.runs), looks=lift.runs, lift_cm=cm), **f))


def test_a_way_down_cut_goes_on_from_where_the_camera_has_the_forks(tmp_path, monkeypatch, capsys):
    """Codex 2026-12-30: held 18 mm up as the link went, counted at 20 and pressed on, 6 mm of it "driven" on a held motor: taken as down."""
    lift = Lift(tmp_path, high=0.05, floor=0.018)
    lift.stop_at, lift.stop_as = 0.5, pp.s.Passing
    with pytest.raises(pp.s.Passing):
        lowered(monkeypatch, lift, 5.0)
    assert pp.pg.noted(SimpleNamespace(looks=tmp_path))["broke"] and not pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"]
    lift.stop_at = None
    with pytest.raises(pp.End, match="걸린"):
        lowered(monkeypatch, lift, 2.0, up=lambda x: x.h)
    assert not pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"]
    lift.floor = lift.h = 0.0
    pp.pg.note(SimpleNamespace(looks=tmp_path), broke=True)
    n = len(lift.presses)
    lowered(monkeypatch, lift, 2.0, up=lambda x: x.h)
    assert len(lift.presses) == n and pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"]


def test_forks_counted_too_low_are_let_down_the_rest_and_only_those_that_stay_up_are_the_persons(tmp_path, monkeypatch):
    lift = Lift(tmp_path, high=0.15)
    lowered(monkeypatch, lift, 6.0, up=lambda x: x.h)
    assert lift.h == 0.0 and pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"]
    lift.h, lift.mps = 0.10, 0.0  # driven, nothing moves
    with pytest.raises(pp.End, match="안 보임"):
        lowered(monkeypatch, lift, 10.0, up=lambda x: x.h)


@pytest.mark.parametrize("cm", [6.0, 20.0])
def test_the_press_ends_where_the_floor_holds_the_motor_with_the_steering_held_all_along(tmp_path, monkeypatch, cm):
    lift = Lift(tmp_path, high=cm / 100)
    teleop, check = lift.teleop, lift.check
    lowered(monkeypatch, lift, cm)
    assert {w for w, _ in lift.presses} == {"down"} and max(s for _, s in lift.presses) <= pp.pg.PRESS_S
    assert lift.us / 1e6 == pytest.approx(cm / 100 / 0.0705 + 0.05, abs=0.03)  # not the time with its margins
    assert all(live and r == 0.123 for r, live, _ in lift.sent)
    assert lift.teleop == teleop and lift.check == check


def test_from_the_very_top_onto_a_high_platform(tmp_path, monkeypatch):
    """Codex: forks put at the top for a platform 0.16 m high or more were refused their way down."""
    lift = Lift(tmp_path, high=0.252, floor=0.20)
    lowered(monkeypatch, lift, 25.2, on_m=0.20)
    assert lift.h == 0.20
    assert pp.parsed(["down", "--lift-cm", "25.2"]).lift_cm == 25.2


@pytest.mark.parametrize("kw,why", [
    (dict(held_ma=600), "끝까지 내려온 전류가 안 보임"),  # the forks never seen to stand
    (dict(faults=["CURRENT_SENSE_INVALID"]), "끝까지 내려온 전류가 안 보임"),
    (dict(floor=0.05), "위에서 걸린")])  # something under the pallet
def test_a_lowering_not_seen_to_the_floor_is_the_persons_and_never_pressed_again(tmp_path, monkeypatch, kw, why):
    lift = Lift(tmp_path, **kw)
    with pytest.raises(pp.End, match=why) as e:
        lowered(monkeypatch, lift)
    assert len(lift.presses) == 1 and "\n" not in str(e.value)
    assert "pallet_put.py out" in str(e.value) and "pallet_put.py down --lift-cm" in str(e.value)  # down already, or still up


@pytest.mark.parametrize("unseen", [False, True])
@pytest.mark.parametrize("why, cuts", [("state_delay_over_budget", 1), ("stand_unconfirmed", 6), (None, 2)])
@pytest.mark.parametrize("floor", [0.0, 0.03])
def test_a_lowering_that_was_cut_short_goes_on_with_the_rest_of_its_time(tmp_path, monkeypatch, why, cuts, floor, unseen):
    """As the raise does, whatever cut it and however often, seen begun by the page or not, and still ended by the floor."""
    lift, asked = Lift(tmp_path, cut=0.25, cuts=cuts, floor=floor, high=0.10), []
    lift.unseen = cuts if unseen else 0
    monkeypatch.setattr(pp.s, "press_cut", lambda rec, since, way: asked.append((rec, way)) or (None if why is None else (why, 0.25)))
    if floor == 0.0:
        lowered(monkeypatch, lift, 10.0)
        assert lift.h == 0.0
    else:
        with pytest.raises(pp.End, match="끊김|위에서 걸린"):  # 7 cm down after 1 s: the person's, in whichever press it was felt
            lowered(monkeypatch, lift, 10.0, up=lambda lift: lift.h)
    assert len(lift.presses) >= min(cuts + 1, 4) and set(asked) == {(lift.path, "down")}
    assert lift.presses[1][1] == pytest.approx(lift.presses[0][1] - 0.25, abs=0.03)


@pytest.mark.parametrize("floor", [0.0, 0.0405])
def test_a_lowering_a_passing_trouble_ended_is_begun_again_the_motor_held_or_not(tmp_path, monkeypatch, floor):
    lift = Lift(tmp_path, floor=floor)
    lift.stop_at, lift.stop_as = 0.3, pp.s.Passing
    with pytest.raises(pp.End) as e:
        lowered(monkeypatch, lift)
    assert e.value.code == 4 and len(lift.presses) == 1
    noted = json.loads((tmp_path / "on_forks.json").read_text())
    assert noted["height_m"] == pytest.approx(lift.h, abs=0.004) and not noted["down"]  # from here on it is lowered
    lift.stop_at = None
    if floor:  # what holds them is still there: that is a person's, as if nothing had come between
        with pytest.raises(pp.End, match="위에서 걸린") as e:
            lowered(monkeypatch, lift, noted["height_m"] * 100, up=lambda lift: lift.h)
        assert getattr(e.value, "code", 1) == 1
    else:
        lowered(monkeypatch, lift, noted["height_m"] * 100)
        assert lift.h == 0.0 and json.loads((tmp_path / "on_forks.json").read_text())["down"]


def test_a_current_just_up_as_the_record_ends_is_a_motor_held(tmp_path):
    from forklift_core.plant.lift_timed import load_lift_timed

    lift = Lift(tmp_path)
    floor = pp.Floor(tmp_path, load_lift_timed(REPO / "config/real/lift_timed.yaml"), 1, 0.06, 12.0)
    for ma, held in (*((3500, None),) * 10, *((600, None),) * 12, (600, False), (5400, True), (5400, True), (600, True), *((600, None),) * 60, (600, False)):  # dropped for one row, not let go
        lift.us += 10_000
        lift.row(6000, ma)
        floor.read()
        assert held is None or floor.standing() is held
    floor.close()


@pytest.mark.parametrize("floor, presses", [(0.03, 2), (0.0, 2)])
def test_a_piece_that_ends_with_the_motor_held_is_gone_on_with_only_near_the_floor(tmp_path, monkeypatch, floor, presses):
    """20 cm take more than one press: held for its last 0.03 s it is either the floor, felt in the next, or something under it: the camera seeing them up,
    pressed on once more."""
    lift = Lift(tmp_path, high=0.20, floor=floor)
    monkeypatch.setattr(pp.pg, "PRESS_S", (0.20 - floor) / lift.mps + 0.03)
    if floor == 0.0:
        lowered(monkeypatch, lift, 20.0)
    else:
        with pytest.raises(pp.End, match="위에서 걸린"):
            lowered(monkeypatch, lift, 20.0, up=lambda lift: lift.h)
    assert len(lift.presses) == presses


def test_a_lowering_not_driven_for_long_is_begun_again_by_the_round(tmp_path, monkeypatch):
    monkeypatch.setattr(pp.pg, "STILL_S", 0.2)
    lift = Lift(tmp_path, cut=0.0)
    lift.unseen = 999
    with pytest.raises(pp.s.Passing, match="끊김"):
        lowered(monkeypatch, lift)
    assert len(lift.presses) > 2 and lift.h == 0.06 and json.loads((tmp_path / "on_forks.json").read_text())["height_m"] == pytest.approx(0.06, abs=1e-3)


@pytest.mark.parametrize("dip", [False, True])
def test_a_lowering_cut_with_the_motor_held_already_is_begun_again_from_there(tmp_path, monkeypatch, dip):
    lift = Lift(tmp_path, cut=0.63, cuts=1, floor=0.018)  # stands after 0.60 s; told as held only 0.04 s later
    monkeypatch.setattr(pp.s, "press_cut", lambda rec, since, way: ("state_delay_over_budget", 0.63))
    row = lift.row
    lift.row = lambda duty, ma: row(duty, 1100 if dip and lift.us == 630_000 else ma)  # its last row under what a held motor draws
    with pytest.raises(pp.s.Passing, match="끊김"):
        lowered(monkeypatch, lift)
    assert len(lift.presses) == 1 and json.loads((tmp_path / "on_forks.json").read_text())["height_m"] == pytest.approx(0.018, abs=0.004)


def test_nothing_is_pressed_while_the_lifts_current_is_not_told(tmp_path, monkeypatch):
    monkeypatch.setattr(pp, "FIRST_ROW_S", 0.1)
    lift = Lift(tmp_path, mute_at=0.0)
    with pytest.raises(pp.s.Passing, match="내리지 않았습니다"):
        lowered(monkeypatch, lift)
    assert not lift.presses


@pytest.mark.parametrize("up", [None, 0.12, 0.004])
def test_a_record_that_stops_ends_the_press_and_the_way_down_goes_on_from_the_height_there_is(tmp_path, monkeypatch, up):
    monkeypatch.setattr(pp, "LATE_S", 0.1)
    lift = Lift(tmp_path, high=0.20, mute_at=0.5)
    with contextlib.nullcontext() if up == 0.004 else pytest.raises(pp.s.Passing, match="기록이 끊김"):
        lowered(monkeypatch, lift, 20.0, up=lambda lift: up)
    assert len(lift.presses) == 1 and lift.us < 1.5e6
    noted = json.loads((tmp_path / "on_forks.json").read_text())
    assert noted["down"] is (up == 0.004) and (up != 0.12 or noted["height_m"] == 0.12) and (up is not None or 0.0 < noted["height_m"] < 0.2)


def test_a_stop_during_the_lowering_ends_it_there(tmp_path, monkeypatch):
    lift = Lift(tmp_path)
    lift.stop_at = 0.3
    with pytest.raises(pp.End, match="멈춤"):
        lowered(monkeypatch, lift)
    assert len(lift.presses) == 1 and lift.h > 0.03


@pytest.mark.parametrize("cm, floor, stuck", [(6.0, 0.0, False), (6.0, 0.030, True), (6.0, 0.018, True), (20.0, 0.030, True), (20.0, 0.0, False), (18.8, 0.020, True)])
def test_forks_held_with_the_pallet_still_up_are_not_backed_out(tmp_path, monkeypatch, cm, floor, stuck):
    """Codex 2026-12-22: the count runs on for the 0.15 s it takes to tell a held motor, by then 1 cm under where it stands.
    From 18.8 cm onto 2 cm the motor is held for the last 0.12 s of the first press. By the camera since 2026-12-30: the count may be so far off."""
    lift = Lift(tmp_path, high=cm / 100, floor=floor)
    if stuck:
        with pytest.raises(pp.End, match="위에서 걸린"):
            lowered(monkeypatch, lift, cm, up=lambda lift: lift.h)
    else:
        lowered(monkeypatch, lift, cm)


@pytest.mark.parametrize("camera", [None, 0.004, -0.009, 0.013])
@pytest.mark.parametrize("cm, mps", [(12.0, 0.0705 * 1.14), (20.0, 0.0705 * 1.2), (20.0, 0.0705 * 1.3)])
def test_a_lift_faster_than_its_table_is_down_with_a_little_left_in_the_count(tmp_path, monkeypatch, cm, mps, camera):
    """The lead 2026-12-30: 10 % faster, the forks at the rail's end had 1 cm left in the count and the round ended there."""
    lift, rows = Lift(tmp_path, high=cm / 100, mps=mps), []
    lift.put = lambda kind, **kw: rows.append((kind, kw))
    lowered(monkeypatch, lift, cm, up=None if camera is None else lambda lift: camera)
    assert lift.asked_up == 1 and pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"]
    near = dict(rows)["near_the_end"]
    assert near["left_m"] > pp.ROOM_ABOVE_M and near["camera_m"] == camera


def test_the_camera_seeing_them_up_has_them_lowered_once_more_and_then_a_person_look(tmp_path, monkeypatch):
    lift = Lift(tmp_path, high=0.188, floor=0.020)
    with pytest.raises(pp.End, match="약 2 cm 위에서 걸린"):
        lowered(monkeypatch, lift, 18.8, up=lambda lift: lift.h)
    assert lift.asked_up == 2 and not pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"]
    n = len(lift.presses)

    def gone_after(lift):  # what they stood on gave way
        up, lift.floor = lift.h, 0.0
        return up

    (tmp_path / "b").mkdir()
    lift = Lift(tmp_path / "b", high=0.188, floor=0.020)
    lowered(monkeypatch, lift, 18.8, up=gone_after)
    assert lift.h == 0.0 and len(lift.presses) <= n


def test_seen_up_and_then_not_seen_is_still_the_persons(tmp_path, monkeypatch):
    lift = Lift(tmp_path, high=0.188, floor=0.020)
    with pytest.raises(pp.End, match="위에서 걸린"):
        lowered(monkeypatch, lift, 18.8, up=lambda lift: 0.02 if lift.asked_up == 1 else None)


def test_pressed_on_a_little_way_and_not_seen_is_still_the_persons(tmp_path, monkeypatch):
    """Codex 2026-12-30: held 4 cm up, and 1.1 cm lower the second time."""
    lift, noted = Lift(tmp_path, high=0.10, floor=0.040), []

    def up(lift):
        noted.append(pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"])
        if lift.asked_up == 1:
            lift.floor = 0.029
            return 0.040
        return None

    with pytest.raises(pp.End, match="위에서 걸린"):
        lowered(monkeypatch, lift, 10.0, up=up)
    assert noted == [False, False]  # broken off at the second look, a restart does not back out


def test_pressed_on_all_the_way_and_not_seen_it_is_down_however_far_the_count_was_off(tmp_path, monkeypatch):
    lift = Lift(tmp_path, high=0.20, floor=0.020, mps=0.0705 * 1.3)

    def up(lift):
        lift.floor = 0.0
        return 0.020 if lift.asked_up == 1 else None

    lowered(monkeypatch, lift, 20.0, up=up)
    assert lift.h == 0.0 and lift.asked_up == 2 and pp.pg.noted(SimpleNamespace(looks=tmp_path))["down"]


def test_far_over_the_counts_error_no_camera_is_asked(tmp_path, monkeypatch):
    lift = Lift(tmp_path, high=0.12, floor=0.07)
    with pytest.raises(pp.End, match="위에서 걸린"):
        lowered(monkeypatch, lift, 12.0, up=lambda lift: 0.0)
    assert lift.asked_up == 0


def test_a_way_down_the_current_was_not_told_in_is_no_floor(tmp_path):
    """Codex 2026-12-23: held 3 cm up with the current not told for 0.4 s, the count alone would have reached the floor."""
    from forklift_core.plant.lift_timed import load_lift_timed

    table = load_lift_timed(REPO / "config/real/lift_timed.yaml")
    for untold in (0, 40):
        floor = pp.Floor(tmp_path, table, 1, 0.03, None)
        for i in range(90):
            floor.row(dict(host_ns=0, boot_id=1, mcu_time_us=i * 10_000, arm_gen=3, duty_e4=[0, 0, 0, 6000], current_ma=[0, 0, 0, 5400 if i > 50 else 600],
                           fault_flags=["CURRENT_SENSE_INVALID"] if 10 <= i < 10 + untold else []))
            if floor.landed:
                break
        assert floor.landed and (floor.short_m() > 0.0) == bool(untold)


def test_a_lowering_broken_off_keeps_what_was_not_told_too(tmp_path, monkeypatch):
    lift = Lift(tmp_path, faults=["CURRENT_SENSE_INVALID"])
    lift.stop_at = 0.5
    with pytest.raises(pp.End, match="멈춤"):
        lowered(monkeypatch, lift)
    assert pp.pg.noted(SimpleNamespace(looks=tmp_path))["height_m"] == pytest.approx(0.06, abs=0.001)


def test_a_hole_in_the_boards_reports_does_not_make_a_held_motor(tmp_path):
    from forklift_core.plant.lift_timed import load_lift_timed

    floor = pp.Floor(tmp_path, load_lift_timed(REPO / "config/real/lift_timed.yaml"), 1, 0.06, None)
    row = lambda us, ma: dict(host_ns=0, boot_id=1, mcu_time_us=us, arm_gen=3, duty_e4=[0, 0, 0, 6000], current_ma=[0, 0, 0, ma], fault_flags=[])  # noqa: E731
    for us in (0, 10_000, 400_000, 410_000):
        floor.row(row(us, 5400))
    assert not floor.landed
    for us in range(420_000, 590_000, 10_000):
        floor.row(row(us, 5400))
    assert not floor.landed  # its start is not over again
    for us in range(590_000, 660_000, 10_000):
        floor.row(row(us, 5400))
    assert floor.landed


# ---------------------------------------------------------------- the whole, and the way out
@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setattr(pp.ir, "Amps", lambda runs: SimpleNamespace(top=0.0, rows=1, check=lambda: None))
    did, c = [], SimpleNamespace(counts=lambda: [1000, 1000], m_per_count=[1e-4, 1e-4], track=0.30, state={}, q=lambda: 0.0, put=lambda *a, **k: None)
    a = SimpleNamespace(repo=str(REPO), setup=SETUP, runs_dir=str(tmp_path), looks=tmp_path, kind="down", until="out", lift_cm=6.0, at=None)
    r = SimpleNamespace(did=did, c=c, a=a, tmp=tmp_path, cmd=1.2, ends="arrived", low=None, aside=0.0, began=None, watch=None, ends_nearer="arrived")

    async def straight(self):
        did.append("straight")
        self.pose = (self.pose[0], self.pose[1] + r.aside, self.pose[2])
        return r.cmd

    async def lower(*_):
        did.append("lower")
        if r.low:
            raise pp.End(r.low)

    async def roll(self, leg, cmd, way, arrived, watch=None, speed=None):
        did.append(("roll", cmd, way, round(leg.mean_cap, 2)))
        r.go, r.watch, x = self, watch or r.watch, self.pose[0]
        r.began = r.began or self.pose
        assert cmd == r.cmd
        if way == 1:
            r.began = None  # what counts is where the way out begins
            while not arrived(self.pose, 0.0):
                self.pose = (self.pose[0] + 0.005, *self.pose[1:])
            return r.ends_nearer
        if getattr(r, "stop", False):
            self.pose = (x - 0.10, *self.pose[1:])
            raise pp.End("STOP")
        while not arrived(self.pose, 0.0):
            x -= 0.005
            self.pose = (x, 0.0, 0.0)
        return r.ends

    monkeypatch.setattr(pp.pg.Go, "straight", straight)
    monkeypatch.setattr(pp.pg.Go, "roll", roll)
    monkeypatch.setattr(pp, "lower", lower)
    r.run = lambda: asyncio.run(pp.run(c, SimpleNamespace(map=SimpleNamespace(wheelbase_m=0.66)), a))
    return r


def test_down_and_straight_out_until_a_turn_is_clear_of_it(rig):
    rig.run()
    assert [x if isinstance(x, str) else x[0] for x in rig.did] == ["straight", "lower", "roll"]  # out of it and on in one
    assert rig.go.shape.tip(rig.go.pose) == pytest.approx(pp.CLEAR_TIP_M, abs=0.01)
    assert json.loads((rig.tmp / "moved.json").read_text())["kind"] == "put"
    sh = rig.go.shape
    inside = lambda y: (sh.insert - sh.axle_tip, y, 0.0)  # noqa: E731
    # drifting aside in the pocket ends it where 6 mm are left, not where there are 20 less than at first (the truck, 2026-12-29)
    assert not rig.watch.step(inside(0.038), 0.0) and rig.watch.step(inside(0.040), 0.0)


@pytest.mark.parametrize("ends", ["arrived", "steer", "stood", "over"])
@pytest.mark.parametrize("short,rolled,goes", [(0.065, 0, True), (0.065, 200, True), (0.065, 500, False), (0.01, 0, False), (-0.05, 0, False), (0.6, 0, False)])
def test_the_little_way_it_fell_short_is_driven_once_before_the_lowering(rig, monkeypatch, short, rolled, goes, ends):
    """``rolled``: counts of 0.1 mm since the drive ended -- 5 cm of the 6.5 are no way worth it any more. However it ends, down it goes."""
    monkeypatch.setattr(pp.pg, "boot", lambda a: 5)
    rig.ends_nearer = ends
    pp.pg.note(rig.a, pose=[-0.998, 0.0, 0.0], short=dict(pose=[-short, 0.0, 0.0], counts=[1000 - rolled] * 2, boot=5, face=[2.0, 1.0, 90.0]))
    rig.run()
    kinds = [x if isinstance(x, str) else x[2] for x in rig.did]
    assert kinds[:3 + goes + (goes and ends == "steer")] == ["straight", *([1] if goes else []), *(["straight"] if goes and ends == "steer" else []), "lower", -1]
    if goes:
        assert rig.did[1][3] == pytest.approx(short - rolled * 1e-4 + 0.05, abs=0.006)  # the way's cap
        assert rig.a.placed == pytest.approx([2.0, 1.0 + short - rolled * 1e-4, 90.0], abs=0.006)  # what is told of it
    assert rig.began == (-0.998, 0.0, 0.0)  # out of the pallet from where the pick left the forks
    assert pp.pg.noted(rig.a).get("short") is None
    rig.did.clear()
    pp.pg.note(rig.a, pose=[-0.998, 0.0, 0.0], down=False, leaving=False)
    rig.run()
    assert 1 not in [x[2] for x in rig.did if not isinstance(x, str)]  # once


@pytest.mark.parametrize("y, deg", [(0.012, 0.0), (0.030, 0.0), (-0.010, 0.8)])
def test_the_way_out_begins_where_the_pick_left_the_forks(rig, y, deg):
    """Codex 2026-12-22: 30 mm aside at the pick, a drift of 18 mm more would have been let into the pallet. Wherever it began, it
    goes on until 6 mm are left."""
    pick = (0.27 - pp.shape(rig.a).axle_tip, y, math.radians(deg))
    pp.pg.on_forks(rig.a, pick)
    rig.run()
    assert rig.began == pytest.approx(pick) and pp.pg.on_forks(rig.a) is None  # out of it: gone
    sh, on = rig.go.shape, math.copysign(0.001, y)
    drift = next(i * 0.001 for i in range(60) if rig.watch.step((pick[0], y + i * on, pick[2]), 0.0))
    left = sh.room((pick[0], y + (drift - 0.001) / 0.001 * on, pick[2]))
    assert 0.0059 <= left <= 0.0071


def test_out_of_the_pallet_in_an_aisle_it_stands_before_what_is_opposite(rig, monkeypatch):
    """1.70 m from the face to it: 28 cm of tips before the face, as where there is room, would be 4 cm into it."""
    monkeypatch.setattr(pp, "CLEAR_TIP_M", pp.AISLE_TIP_M)
    monkeypatch.setattr(pp.pg, "FLOOR", (1.70, 1.5))
    rig.a.aisle = 1.70
    rig.run()
    assert -rig.go.pose[0] + pp.REAR_M <= 1.70 - 0.05 and rig.go.shape.tip(rig.go.pose) >= pp.OUT_TIP_M


def test_an_old_pick_says_nothing_and_a_stop_on_the_way_out_keeps_where_it_stood(rig):
    pose = (0.27 - pp.shape(rig.a).axle_tip, 0.012, 0.0)
    pp.pg.on_forks(rig.a, pose)
    kept = rig.tmp / "on_forks.json"
    m = json.loads(kept.read_text())
    kept.write_text(json.dumps({**m, "at": m["at"] - pp.pg.ON_FORKS_S - 1.0}))
    assert pp.pg.on_forks(rig.a) is None
    kept.write_text(json.dumps(m))
    rig.stop = True
    with pytest.raises(pp.End, match="STOP"):
        rig.run()
    assert pp.pg.on_forks(rig.a) == pytest.approx((pose[0] - 0.10, 0.012, 0.0))


def test_a_way_out_broken_off_past_the_face_is_gone_on_with_as_a_way_out_not_lowered_again(rig):
    """The forks on the floor and the tips out: the round's next command must not press down once more."""
    pp.pg.on_forks(rig.a, (0.27 - pp.shape(rig.a).axle_tip, 0.0, 0.0))
    was, n = pp.pg.Go.roll, []

    async def roll(self, leg, cmd, way, arrived, *a, **k):
        n.append(1)
        if len(n) == 1:  # stopped on the way, 3 cm out of it
            await was(self, leg, cmd, way, lambda p, on: self.shape.tip(p) >= 0.03, *a, **k)
            raise pp.End("STOP")
        return await was(self, leg, cmd, way, arrived, *a, **k)

    pp.pg.Go.roll = roll
    with pytest.raises(pp.End, match="STOP"):
        rig.run()
    m = pp.pg.noted(rig.a)
    assert m["down"] is True and rig.go.shape.tip(m["pose"]) > 0.0
    rig.a.kind = "out"
    rig.run()
    assert pp.pg.noted(rig.a)["out"] and rig.go.shape.tip(rig.go.pose) >= pp.CLEAR_TIP_M - 0.001


@pytest.mark.parametrize("kind,until,did", [("down", "down", ["straight", "lower"]), ("put", "there", []), ("out", "out", ["straight", "roll"])])
def test_it_ends_where_it_is_told(rig, kind, until, did):
    rig.a.kind, rig.a.until, rig.a.at = kind, until, AT if kind == "put" else None
    rig.run()
    assert [x if isinstance(x, str) else x[0] for x in rig.did] == did


@pytest.mark.parametrize("kind,y", [("out", 0.012), ("down", 0.0)])
def test_what_the_turning_wheel_shifted_counts_only_with_the_pallet_on_the_floor(rig, kind, y):
    rig.a.kind, rig.aside = kind, 0.012
    rig.run()
    assert rig.began == pytest.approx((rig.go.shape.insert - rig.go.shape.axle_tip, y, 0.0))


def test_a_steering_that_never_came_straight_ends_it_with_the_pallet_still_up(rig):
    rig.cmd = None
    with pytest.raises(pp.End, match="내리지 않았습니다"):
        rig.run()
    assert rig.did == ["straight"]


def test_a_lowering_that_failed_is_not_backed_out_of(rig):
    rig.low = "바닥"
    with pytest.raises(pp.End, match="바닥"):
        rig.run()
    assert rig.did == ["straight", "lower"]


def test_a_way_out_the_program_was_killed_on_goes_on_from_where_the_wheels_say(rig, monkeypatch):
    at = [1000, 1000]
    rig.c.counts = lambda: list(at)
    monkeypatch.setattr(pp.pg, "boot", lambda a: 7)
    x = 0.27 - pp.shape(rig.a).axle_tip
    pp.pg.note(rig.a, pose=[x, 0.0, 0.0], counts=[1000, 1000], boot=7, down=True, leaving=True)
    at[:] = [-4000, -4000]  # 0.50 m back since
    rig.a.kind = "out"
    rig.run()
    assert rig.began == pytest.approx((x - 0.50, 0.0, 0.0))


def test_a_way_out_says_on_the_way_how_far_it_is(rig, monkeypatch):
    seen = []

    async def roll(self, leg, cmd, way, arrived, watch=None, speed=None):
        self.pose = (self.pose[0] - 0.4, 0.0, 0.0)
        await asyncio.sleep(0.7)
        seen.append((pp.pg.noted(rig.a)["pose"][0], self.pose[0]))
        self.pose = (-(pp.CLEAR_TIP_M + self.shape.axle_tip), 0.0, 0.0)
        return "arrived"

    monkeypatch.setattr(pp.pg.Go, "roll", roll)
    rig.a.kind = "out"
    rig.run()
    assert all(a == pytest.approx(b) for a, b in seen) and pp.pg.noted(rig.a)["out"]


def test_a_way_out_that_never_got_clear_is_begun_again(rig, monkeypatch):
    was, n = pp.pg.Go.roll, []

    async def aimed(self, deg, **k):
        return deg, deg

    async def roll(self, *a, **k):
        n.append(1)
        return "steer"

    monkeypatch.setattr(pp.pg.Go, "roll", roll)
    monkeypatch.setattr(pp.pg.Leg, "aimed", aimed)
    with pytest.raises(pp.End):
        rig.run()
    m = pp.pg.noted(rig.a)
    assert len(n) == 1 + pp.pg.JUMPS and m["down"] and not m.get("out")


def test_a_gap_that_closes_on_the_way_out_is_the_persons(rig):
    rig.ends = "closing"
    with pytest.raises(pp.End, match="사람이 봅니다"):
        rig.run()
    assert len(rig.did) == 3


@pytest.mark.parametrize("argv", [["put"], ["down", "--at", "1", "2", "3"], ["put", "--at", "1", "2", "nan"], ["put", "--at", "1", "2", "3", "--rearm"],
                                  ["down", "--until", "there"], ["out", "--until", "down"], ["down", "--lift-cm", "30"]])
def test_what_makes_no_sense_is_refused(argv):
    with pytest.raises(SystemExit):
        pp.parsed(argv)


def test_forks_said_higher_than_the_lift_goes_end_a_down_before_it_arms():
    a, c = SimpleNamespace(repo=str(REPO), kind="down", lift_cm=25.5), SimpleNamespace(state={"mode": "PAUSED", "lease": {"holder": None}})
    with pytest.raises(pp.End, match="승강 끝"):
        asyncio.run(pp.ready(c, a))
    a.kind = "out"  # no lowering in it
    asyncio.run(pp.ready(c, a))


def test_no_answer_on_the_way_home_is_asked_again_not_backed_for(tmp_path, monkeypatch):
    """That the planner did not say is no way that is not there: nothing moves for it."""
    class Slow(Console):
        async def must(self, kind, **f):
            r = await super().must(kind, **f)
            if kind == "goto_set" and len([1 for k, _ in self.asked if k == "goto_set"]) == 1:
                self.state["goto"]["snap"] = None
            return r

    monkeypatch.setattr(pp.pg, "ANSWER_S", 0.1)
    c = Slow()
    a = home(tmp_path, c)
    assert a.back_m == 0.0 and len([1 for k, _ in c.asked if k == "goto_set"]) == 2


def test_no_answer_to_a_loaded_goal_is_asked_again(monkeypatch):
    class Slow(Console):
        async def must(self, kind, **f):
            r = await super().must(kind, **f)
            if kind == "goto_set" and len([1 for k, _ in self.asked if k == "goto_set"]) == 1:
                self.state["goto"]["snap"] = None
            return r

    monkeypatch.setattr(pp.pg, "ANSWER_S", 0.1)
    c = Slow()
    assert there(c).placed == pytest.approx(AT, abs=0.002) and len([1 for k, _ in c.asked if k == "goto_set"]) == 2


@pytest.mark.parametrize("turned", [False, True])
def test_a_loaded_drive_the_link_cut_is_watched_on_to_the_goal_it_had(tmp_path, turned):
    """The pallet lies 6 deg on the forks and there was no room to stand so: sent straight. Begun again, that goal is this stage's own."""
    pp.pg.note(SimpleNamespace(looks=tmp_path), pose=[-1.0, 0.0, math.radians(6.0)])

    class Cut(Console):
        async def must(self, kind, **f):
            if kind == "goto_set":
                self.snap_by = None if not turned and len([1 for k, _ in self.asked if k == "goto_set"]) == 0 else (0.0, 0.0, 0.0)
            r = await super().must(kind, **f)
            if kind == "goto_set" and self.snap_by is None:
                self.state["goto"]["snap"]["reason"] = "no_spot"
            if kind == "lease_release" and f.get("handoff"):
                self.left = [f for k, f in self.asked if k == "goto_set"][-1]
                raise pp.s.Passing("연결 끊김")
            return r

    c = Cut()
    with pytest.raises(pp.s.Passing):
        there(c, looks=tmp_path)
    left = c.left
    assert (abs(math.degrees(left["yaw"]) - 90.0) > 1.0) == turned
    c = Console()
    spot = [*left["goal"], left["yaw"]]
    c.state["goto"].update(goal=dict(goal_id=left["goal_id"], goal=left["goal"], yaw=left["yaw"], handed=True, watcher=pp.s.ME, setter=pp.s.ME), snap=dict(goal_id=left["goal_id"], pose=spot),
                           status=dict(goal_id=left["goal_id"], phase="arrived", pose=spot), ended=dict(goal_id=left["goal_id"], end="arrived", error_m=0.01, control_gen=9))
    a = there(c, looks=tmp_path)
    assert c.asked == [] and a.at == AT and c.first_gen == 9


def test_no_room_to_stand_as_the_pallet_lies_is_asked_for_straight_without_waiting_for_its_own_lease(tmp_path, monkeypatch):
    """Codex 2026-12-31: the lease of the goal that had no place was kept, and waited for 120 s to be given back."""
    class Held(Console):
        async def must(self, kind, **f):
            if kind == "goto_set":
                self.snap_by = None if len([1 for k, _ in self.asked if k == "goto_set"]) == 0 else (0.0, 0.0, 0.0)
            r = await super().must(kind, **f)
            if kind == "goto_set" and self.snap_by is None:
                self.state["goto"]["snap"]["reason"] = "no_spot"
            if kind in ("lease_request", "lease_release"):
                self.state["lease"] = {"holder": "me" if kind == "lease_request" else None}
            return r

    monkeypatch.setattr(pp.pg, "WAIT_S", 0.3)
    pp.pg.note(SimpleNamespace(looks=tmp_path), pose=[-1.0, 0.0, math.radians(6.0)])
    c = Held()
    there(c, looks=tmp_path)
    assert [round(math.degrees(f["yaw"])) for k, f in c.asked if k == "goto_set"] == [96, 90]


@pytest.mark.parametrize(("why", "walls", "fails", "yaws"), [
    ("way_blocked", True, 2, [96, 90, 90]), ("way_blocked", False, 2, [96, 96, 96]), ("goal_missed", True, 2, [96, 96, 96])])
def test_a_loaded_way_held_by_what_stands_beside_it_is_asked_for_straight(tmp_path, monkeypatch, why, walls, fails, yaws):
    """HIL 2027-01-01: the pallet 2.6 deg on the forks, the truck to stand as crooked 3 cm off the trailer's wall: held at the door,
    and the same place asked for again, 10 minutes long. In the open somebody may have stood there (Codex q124)."""
    class Held(Console):
        async def must(self, kind, **f):
            n = len([1 for k, _ in self.asked if k == "goto_set"])
            r = await super().must(kind, **f)
            if kind == "lease_release" and f.get("handoff") and n <= fails:
                self.state["goto"]["ended"].update(end="failed", reason=why)
            return r

    monkeypatch.setattr(pp.pg, "REST_S", (0.01, 0.02))
    pp.pg.note(SimpleNamespace(looks=tmp_path), pose=[-1.0, 0.02, math.radians(6.0)])
    c = Held()
    there(c, looks=tmp_path, near_walls=walls)
    asked = [f for k, f in c.asked if k == "goto_set"]
    assert [round(math.degrees(f["yaw"])) for f in asked] == yaws
    assert (asked[-1]["goal"][0] == pytest.approx(4.0, abs=1e-6)) == (yaws[-1] == 90)  # and in the middle of the place


@pytest.mark.parametrize(("moved", "beside", "walls", "yaws"), [(0.10, -0.10, True, [96, 90]), (0.10, -0.10, False, [96]), (0.03, -0.10, True, [96]),
                                                                (0.10, 0.02, True, [96])])  # straight, the last is 12 cm off
def test_a_stand_as_crooked_as_the_load_that_is_moved_off_its_place_gives_way_to_a_straight_one(tmp_path, moved, beside, walls, yaws):
    """HIL 2027-01-01, a trailer's inner row: 2.8 deg on the forks, no room for as crooked a truck beside the wall, the place moved
    0.3 m: put down there. Straight in the middle of the place there was room, the pallet the 2.8 deg off."""
    class Moved(Console):
        async def must(self, kind, **f):
            r = await super().must(kind, **f)
            if kind == "goto_set" and abs(f["yaw"] - math.pi / 2) > 0.05:
                x, y, w = self.state["goto"]["snap"]["pose"]
                self.state["goto"]["snap"]["pose"] = [x, y - moved, w]
            return r

    pp.pg.note(SimpleNamespace(looks=tmp_path), pose=[-1.0, beside, math.radians(6.0)])
    c = Moved()
    there(c, looks=tmp_path, near_walls=walls)
    asked = [f for k, f in c.asked if k == "goto_set"]
    assert [round(math.degrees(f["yaw"])) for f in asked] == yaws
    assert [k for k, _ in c.asked].count("lease_request") == [k for k, _ in c.asked].count("lease_release")


@pytest.mark.parametrize(("back", "left", "straight"), [(0.10, 0.0, False), (0.0, 0.10, True)])
def test_a_stand_before_a_platform_moved_back_on_its_own_line_is_kept(tmp_path, monkeypatch, back, left, straight):
    """Codex q124: the rest of the way is straight on there, the forks up: only what is beside the line stays off the place."""
    class Moved(Console):
        async def must(self, kind, **f):
            r = await super().must(kind, **f)
            if kind == "goto_set" and abs(f["yaw"] - math.pi / 2) > 0.05:
                x, y, w = self.state["goto"]["snap"]["pose"]
                self.state["goto"]["snap"]["pose"] = [x - back * math.cos(w) - left * math.sin(w), y - back * math.sin(w) + left * math.cos(w), w]
            return r

    monkeypatch.setattr(pp, "platform_seen", none_seen)
    pp.pg.note(SimpleNamespace(looks=tmp_path), pose=[-1.0, -0.10, math.radians(6.0)])
    c = Moved()
    c.state["goto"]["localize"] = {"platforms": [[4.0, 1.3, math.pi / 2, 0.6, 0.8, 0.05]]}
    with contextlib.suppress(Exception):  # what comes after the arrival is not asked about
        there(c, looks=tmp_path, near_walls=True)
    assert [round(math.degrees(f["yaw"])) for k, f in c.asked if k == "goto_set"] == ([96, 90] if straight else [96])


def test_a_loaded_drive_to_a_platform_goes_on_as_one_where_the_platforms_are_not_told_yet(tmp_path, monkeypatch):
    """Codex 2026-12-31: arrived with none told, it was taken for a place on the floor."""
    monkeypatch.setattr(pp, "platform_seen", none_seen)
    pp.pg.note(SimpleNamespace(looks=tmp_path), pose=[-1.0, 0.0, 0.0])
    platform = [4.0, 1.3, math.pi / 2, 0.6, 0.8, 0.05]

    class Cut(Console):
        async def must(self, kind, **f):
            r = await super().must(kind, **f)
            if kind == "lease_release" and f.get("handoff"):
                raise pp.s.Passing("연결 끊김")
            return r

    c = Cut()
    c.state["goto"]["localize"] = {"platforms": [platform], "platforms_measured": [True]}
    with pytest.raises(pp.s.Passing):
        there(c, looks=tmp_path)
    left = [f for k, f in c.asked if k == "goto_set"][-1]
    spot, c = [*left["goal"], left["yaw"]], Console()
    c.state["goto"].update(goal=dict(goal_id=left["goal_id"], goal=left["goal"], yaw=left["yaw"], handed=True, watcher=pp.s.ME, setter=pp.s.ME), snap=dict(goal_id=left["goal_id"], pose=spot),
                           status=dict(goal_id=left["goal_id"], phase="arrived", pose=spot), ended=dict(goal_id=left["goal_id"], end="arrived", error_m=0.01, control_gen=9))
    there(c, looks=tmp_path)
    kept = pp.pg.noted(SimpleNamespace(looks=tmp_path))
    assert c.asked == [] and kept["put"]["on_m"] == 0.05 and kept["short"]["pose"][0] < -0.3


async def none_seen(*_):
    return None


def test_the_little_way_on_is_the_trucks_way_not_the_pallets(tmp_path, monkeypatch):
    """Codex 2026-12-30: 20 cm on with the pallet 4 deg turned on the forks is 14 mm aside."""
    turn = math.radians(4.0)
    go = SimpleNamespace(a=SimpleNamespace(looks=tmp_path, placed=[1.0, 2.0, 30.0], placed_by="arrived", runs_dir="/nowhere"), pa=pp.pg, pose=(-1.0, 0.0, turn), hold_cmd=0.0)
    go.roll = lambda *q, **f: _on(go)
    pp.pg.note(go.a, short=dict(pose=[-0.08, 0.0, 0.0], counts=[0, 0], boot=5, face=[1.0, 2.0, 30.0]))
    monkeypatch.setattr(pp.pg, "since", lambda a, c, pa, m: (-0.08, 0.0, 0.0))
    monkeypatch.setattr(pp.pg, "Leg", lambda *q, **f: None)
    asyncio.run(pp.nearer(None, go))
    assert go.a.placed == pytest.approx(pp.straight_on([1.0, 2.0, 30.0], 0.08, turn=turn))


async def _on(go):
    go.pose = (go.pose[0] + 0.08 * math.cos(go.pose[2]), go.pose[1] + 0.08 * math.sin(go.pose[2]), go.pose[2])
    return "arrived"
