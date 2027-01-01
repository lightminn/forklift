"""The guards of tools/hwday/drive_run.py and the press summary of steer_lift_run.py, without a console."""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "hwday"))
import drive_run as d  # noqa: E402
import steer_lift_run as s  # noqa: E402


class Map:
    def curvature(self, q):
        return q / 0.66


class Steering:
    map = Map()

    def ratio(self, deg):
        return deg / 23.0


class Truck(d.Client):
    """A client whose state is written by the test: metres per wheel, ``ok`` per wheel, the state's age."""

    def __init__(self):
        super().__init__(None, None)
        self.m, self.ok, self.age, self.sent = [0.0, 0.0], [True, True], 0.0, []
        self.doubt = "still"  # why a wheel is not ok
        self.applied = None  # m/s the bridge says it sends, or None: a state without it
        self.held = 0.0  # s the bridge has kept its odometry from advancing, in the newest state
        self.base, self.m_per_count, self.track = [0, 0], [1e-4, 1e-4], 0.53

    @property
    def state(self):
        now = time.monotonic() - self.age
        wheels = [{"count": round(x / 1e-4), "state": "ok" if ok else "unconfirmed", "reason": None if ok else self.doubt}
                  for x, ok in zip(self.m, self.ok, strict=True)]
        return {"parts": {"mt": {"wheels": wheels}}, "applied": {"speed_mps": self.applied}, "steering_rad": [0.0], "limits": {},
                "pose": {"source": "slam", "age_s": self.held, "odom": {"stamp_s": now - self.held}}}

    @state.setter
    def state(self, _):
        pass

    @property
    def state_at(self):
        return time.monotonic()

    @state_at.setter
    def state_at(self, _):
        pass

    def check(self):
        pass

    def put(self, *a, **k):
        pass

    async def teleop(self, ratio, *, live, lift=0, speed=0.0):
        self.sent.append(speed)


@pytest.fixture
def run(monkeypatch):
    monkeypatch.setattr(d, "SEND_S", 0.01)
    monkeypatch.setattr(d, "ACC", 0.5)
    c = Truck()
    drive = d.Drive(c, Steering(), "t", mean_cap=1.0, side_cap=1.2, time_cap=30.0)
    drive.begin()
    drive.v = d.V
    return c, drive


def ticks(drive, n, want=None, step=None):
    want = d.V if want is None else want  # insert_run, imported by another file's tests, lowers it

    async def go():
        for _ in range(n):
            if step is not None:
                step()
            await drive.tick(want, 0.0)

    asyncio.run(go())


def test_the_distance_cap_counts_what_was_driven_since_the_state(run):
    c, drive = run
    drive.cmd, c.m, c.age = 0.15, [0.98, 0.98], 0.2
    with pytest.raises(s.End, match="거리 상한"):
        drive.limits()


def test_a_stop_is_not_over_the_cap_for_what_no_count_says_it_went(run):
    """12-22: the way into the pallet stood at 36.1 cm of 37.2, 1.1 cm of commands since the last count: no failure."""
    c, drive = run
    drive.started, drive.cmd, drive.v, c.m, drive.moved, drive.blind = True, 0.05, 0.05, [0.99, 0.99], [0.99, 0.99], [0.02, 0.02]
    asyncio.run(drive.halt(0.0, 0.05))
    assert set(c.sent) == {0.0}  # but nothing more is driven


def test_a_stand_is_said_by_states_come_since_not_by_one_read_again(run, monkeypatch):
    """The link silent for 0.55 s as it stops: the same counts read over and over are no standing wheels."""
    c, drive = run
    t0, was = time.monotonic(), type(c)
    held = property(lambda self: t0 if time.monotonic() - t0 < 0.55 else time.monotonic(), lambda self, _: None)
    monkeypatch.setattr(was, "state_at", held)
    asyncio.run(drive.halt(0.0, 0.0))
    assert 0.55 <= time.monotonic() - t0 < 0.75


def test_a_stop_over_the_cap_by_its_counts_is_a_failure(run):
    c, drive = run
    drive.cmd, drive.v, c.m = 0.05, 0.05, [1.01, 1.01]
    with pytest.raises(s.End, match="거리 상한"):
        asyncio.run(drive.halt(0.0, 0.05))


def test_an_old_state_ends_a_rolling_run_whatever_the_pose_source(run):
    c, drive = run
    drive.cmd, c.age = 0.15, 0.4
    with pytest.raises(s.End, match="상태가"):
        drive.limits()


def test_an_odometry_the_bridge_holds_is_no_missing_state(run):
    """The bridge's own short stop (its delay bound over the budget, 0.3 s in the mock of 2026-12-22): the states come,
    the odometry's stamp stands. The counts in them are new; what ends a longer stop is that they do not grow."""
    c, drive = run
    drive.cmd, c.held = 0.15, 0.4
    drive.limits()
    assert time.monotonic() - c.made_at() == pytest.approx(d.HELD_STATE_S, abs=0.02)
    c.held = 0.03  # as ever: the odometry's own stamp
    assert time.monotonic() - c.made_at() == pytest.approx(0.03, abs=0.02)


def test_counts_that_stop_while_rolling_end_it_before_a_tenth_of_a_metre_more(run):
    c, drive = run
    drive.started, c.m, drive.moved = True, [0.5, 0.5], [0.5, 0.5]
    drive.expect, drive.last_s = 0.0, 0.5
    with pytest.raises(s.End, match="카운트가 안 늘음"):
        ticks(drive, 400)
    assert max(c.sent) <= d.V + 0.02  # no push upwards while blind


def test_a_stop_of_the_bridges_own_is_followed_by_a_start_from_a_stand(run, monkeypatch):
    """The bridge sends 0 (its permit) to a rolling truck: the run asks for 0 too, waits, and starts as from a stand --
    neither a blocked wheel nor a push gathered while it stood; and not for ever."""
    c, drive = run
    monkeypatch.setattr(d, "KEPT_S", 0.1)
    drive.started, c.m, drive.moved, drive.trim = True, [0.5, 0.5], [0.5, 0.5], 0.03
    drive.expect, drive.last_s, drive.cmd = 0.0, 0.5, d.V
    c.applied = 0.0
    ticks(drive, 1)
    assert drive.kept == 0  # one state may be over by the time it is read
    c.sent.clear()
    ticks(drive, 5)
    assert c.sent == [0.0] * 5 and drive.kept == 1
    ticks(drive, 60)  # the permit still closed after the wait: asked, never more
    assert 0.0 < max(c.sent) <= d.KEPT_ASK and drive.kept == 1
    c.applied = 0.01
    ticks(drive, 20)
    assert max(c.sent) > d.KEPT_ASK
    c.applied, c.sent[:] = 0.0, []  # closed again before the wheels turned
    ticks(drive, 40)
    assert max(c.sent) <= d.KEPT_ASK and drive.trim <= 0.0
    c.sent.clear()
    c.applied = 0.01
    ticks(drive, 12)
    again = [v for v in c.sent if v > 0.0]
    assert not drive.started and again[0] < 0.03 and again == sorted(again) and drive.kept == 1
    def shut():
        for _ in range(2):  # two states on end
            drive.started, drive.cmd = True, d.V
            ticks(drive, 1)

    drive.mean_cap = drive.side_cap = 9.0  # not what ends it here
    # stops with a way between them: as many as come, the leg's time ends it; back and forth too (the mock of 12-22)
    for on, back in [(0.11, 0.0)] * (d.KEPT_MAX + 1) + [(0.06, -0.06)] * (d.KEPT_MAX + 1):
        c.m, c.applied = [x + on for x in c.m], 0.01
        ticks(drive, 1)
        c.m = [x + back for x in c.m]
        c.applied = 0.0
        shut()
        drive.kept_until = 0.0
        assert drive.kept == 1
    for n in range(d.KEPT_MAX - 1):
        c.applied = 0.0
        shut()
        drive.kept_until = 0.0
        assert drive.kept == n + 2
    with pytest.raises(s.End, match="브리지가"):
        shut()


@pytest.mark.parametrize("want, before, least, most", [(d.V, 0.0, 0.13, 0.17), (d.V, 0.04, 0.13, 0.17), (d.CRAWL, 0.15, 0.18, 0.22)])
def test_the_start_after_the_bridges_own_stop_is_a_start_and_ends_on_a_wheel_that_stands(run, monkeypatch, want, before, least, most):
    """As insert_run and pallet_go set the limits: what was gathered before the stop and during it does not shorten the start
    after it (the mock of 12-23: ended at 0.05 m, three times), and wheels that do not turn still end the run."""
    c, drive = run
    for k, v in (("KEPT_S", 0.05), ("BLIND_ROLL_M", 0.05), ("BLIND_START_M", 0.15)):
        monkeypatch.setattr(d, k, v)
    drive.started, c.m, drive.moved, drive.blind = True, [0.5, 0.5], [0.5, 0.5], [before, before]
    drive.expect, drive.last_s, drive.cmd, c.applied = 0.0, 0.5, want, 0.0
    ticks(drive, 8, want=want)
    assert drive.kept == 1 and not drive.started
    c.applied = 0.1
    with pytest.raises(s.End, match="카운트가 안 늘음") as e:
        ticks(drive, 3000, want=want)
    assert least < float(str(e.value).split("카운트 없이 ")[1].split(" m")[0]) < most


def test_a_start_in_the_crawl_has_the_crawls_own_way(run, monkeypatch):
    """The mock of 12-23: wheels that let go 4 mm at a time in a leg's last cm; two presses together came to the start's 0.15 m."""
    c, drive = run
    monkeypatch.setattr(d, "BLIND_START_M", 0.15)
    with pytest.raises(s.End, match="카운트가 안 늘음") as e:
        ticks(drive, 3000, want=d.CRAWL)
    assert 0.18 < float(str(e.value).split("카운트 없이 ")[1].split(" m")[0]) < 0.22


@pytest.mark.parametrize("want, began", [(0.018, True), (0.018, False), (0.029, True)])
def test_wheels_that_stand_in_a_slow_leg_are_driven_harder_before_the_crawls_way_is_used_up(run, want, began):
    """The truck, 12-23 21:15: asked for 0.018 m/s in front of the pallet, the push grew by that alone, 0.014 m/s each second;
    the wheels, that let go at about 0.10, still stood when the 0.20 m were used up."""
    c, drive = run
    drive.started, drive.v = began, want

    def step():
        if drive.cmd >= 0.10:
            c.m = [x + drive.cmd * d.SEND_S for x in c.m]

    ticks(drive, 300, want=want, step=step)
    assert min(c.m) > 0.004 and max(c.sent) <= want + d.TRIM_HI + 1e-9


def test_wheels_that_turn_slowly_are_not_driven_harder(run):
    c, drive = run
    drive.started, drive.v, c.speed = True, 0.018, lambda: 0.018

    def step():
        c.m = [x + 0.018 * d.SEND_S for x in c.m]

    ticks(drive, 100, want=0.018, step=step)
    assert max(c.sent) == pytest.approx(0.018, abs=2e-3)


def test_wheels_that_turn_faster_than_asked_after_a_push_are_let_down(run):
    """Codex: 4 mm of counts make a wheel moved; one that already turned faster than asked was pushed on until then."""
    c, drive = run
    drive.started, drive.v, drive.trim, c.speed = True, 0.018, 0.087, lambda: 0.024

    def step():
        c.m = [x + 0.024 * d.SEND_S for x in c.m]

    ticks(drive, 100, want=0.018, step=step)
    assert max(c.sent) <= 0.105 + 1e-3 and drive.trim < 0.087


def test_one_wheel_that_never_counts_does_not_start_the_run(run):
    c, drive = run

    def step():
        c.m[1] += 0.0004

    ticks(drive, 60, step=step)
    assert not drive.started


def test_a_doubtful_wheel_in_the_slow_down_drops_the_speed_to_zero(run):
    c, drive = run
    drive.started, c.ok = True, [True, False]
    ticks(drive, 1, want=0.0)
    assert c.sent == [0.0]


@pytest.mark.parametrize("lost", [False, True])
def test_the_press_summary_reads_the_consoles_record(tmp_path, capsys, lost):
    rec = tmp_path / "runs" / "teleop_x" / "teleop.jsonl"
    rec.parent.mkdir(parents=True)
    rows = [{"t": "state", "host_ns": int(i * 1e7), "mcu_time_us": i * 10_000, "duty_e4": [0, 0, 0, 0 if lost or not
             100 <= i < 200 else 5000 if i > 115 else 3500], "current_ma": [0, 0, 0, 2000 + (i == 150) * 1500],
             "battery_adc": 21000 if i == 150 else 22000} for i in range(300)]
    rec.write_text("cut line}\n" + "".join(json.dumps(r) + "\n" for r in rows))
    a = argparse.Namespace(log_dir=str(tmp_path), runs_dir=str(tmp_path / "runs"), repo=str(REPO), which="up", seconds=1)
    s.press_report(a, 1_000_000_000, 2_000_000_000, 1.0)
    s.press_report(a, 1_000_000_000, 2_000_000_000, 1.0)
    out = capsys.readouterr().out
    assert "누름 1 " in out and "누름 2 " in out
    book = (tmp_path / "lift_presses.csv").read_text().splitlines()
    assert len(book) == 3 and len(book[1].split(",")) == len(book[0].split(","))
    if lost:
        assert "못 찾음" in out
    else:
        assert "duty 최고 0.50 · 실제 0.99 s · 전류 중앙 2.00 A 최대 3.50 A · 배터리 최저 11.63 V (누르기 전 12.19 V" in out


def test_a_start_from_a_stand_gets_the_starts_allowance_again(run):
    c, drive = run
    c.m, drive.started = [0.5, 0.5], True
    drive.last_s = 0.5
    drive.again()

    def step():
        c.m = [x + 0.0002 for x in c.m]

    ticks(drive, 20, step=step)
    assert not drive.started  # 4 mm since the stand, whatever was driven before
    assert max(drive.blind) < d.BLIND_START_M


def test_the_steering_leaving_one_degree_between_the_marks_ends_the_run(run, monkeypatch):
    c, drive = run
    drive.band = 1.0
    monkeypatch.setattr(c, "q", lambda: 0.0)
    ticks(drive, 2, want=0.0)
    monkeypatch.setattr(c, "q", lambda: 0.02)  # 1.15 deg
    with pytest.raises(s.End, match="벗어남"):
        ticks(drive, 1, want=0.0)


def test_the_newest_marker_after_the_enter_is_read_back(tmp_path):
    rec = tmp_path / "r.jsonl"
    rec.write_text("".join(json.dumps(r) + "\n" for r in ({"t": "marker", "host_ns": 5, "index": 0, "label": ""},
                                                         {"t": "state", "host_ns": 8},
                                                         {"t": "marker", "host_ns": 9, "index": 1, "label": ""})))
    assert d.last_marker(rec, 6) == 1 and d.last_marker(rec, 10) is None


def test_a_stand_that_keeps_rolling_ends_the_run(run):
    c, drive = run
    drive.v = 0.0
    drive.started = True

    async def go():
        async def creep():
            while True:
                c.m = [x + 0.0005 for x in c.m]
                await asyncio.sleep(0.01)

        task = asyncio.get_running_loop().create_task(creep())
        try:
            await drive.halt(0.0, 1.0)
        finally:
            task.cancel()

    with pytest.raises(s.End, match="계속 구름"):
        asyncio.run(go())


def test_a_drift_over_two_stands_in_a_row_ends_the_run(run):
    """The second halt() keeps the first one's place: 3 cm pushed in between or at its beginning is not a new stand."""
    c, drive = run
    drive.v, drive.started = 0.0, True

    async def go():
        await drive.halt(0.0, 0.1)
        c.m = [x + 0.03 for x in c.m]
        await drive.halt(0.0, 0.1)

    with pytest.raises(s.End, match="서 있어야"):
        asyncio.run(go())


def test_a_steering_that_settles_past_the_crawls_distance_is_refused_without_a_looser_way_out(run, monkeypatch):
    c, drive = run
    drive.started = True
    c.q = lambda: 0.0 if c.m[0] > 0.103 else 0.05 * (1 if len(c.sent) % 2 else -1)

    async def go():
        async def creep():
            while True:
                c.m = [x + 0.0005 for x in c.m]
                await asyncio.sleep(0.01)

        task = asyncio.get_running_loop().create_task(creep())
        try:
            await drive.settle(0.0, 1, tol=0.5, loose=None, least_m=0.05, most_m=0.10)
        finally:
            task.cancel()

    with pytest.raises(s.End, match="안 섬"):
        asyncio.run(go())


def test_a_second_interrupt_does_not_cut_the_way_out_short():
    done = []

    async def way_out():
        await asyncio.sleep(0.1)
        done.append(True)

    async def go():
        task = asyncio.ensure_future(d.to_the_end(way_out()))
        for _ in range(2):
            await asyncio.sleep(0.02)
            task.cancel()
        await task

    with pytest.raises(asyncio.CancelledError):
        asyncio.run(go())
    assert done == [True]


@pytest.mark.parametrize(("part", "deg", "why"), [("ok", 2.0, None), ("ok", -4.0, "zero 1"), ("unknown", 0.0, "모르는")])
def test_the_steering_is_switched_off_only_with_a_read_angle_near_zero(part, deg, why):
    c = argparse.Namespace(state={"parts": {"steering": part}}, q=lambda: deg * 3.14159 / 180.0)
    if why is None:
        return d.k_ready(c)
    with pytest.raises(s.End, match=why):
        d.k_ready(c)


@pytest.mark.parametrize("miss", [1.0, -1.0])
def test_a_curve_moves_its_command_until_the_measured_angle_is_back(run, monkeypatch, miss):
    """held: the angle one degree off the target; the command goes against it, at most BIAS_MAX_DEG from the target."""
    c, drive = run
    drive.started, sent = True, []
    c.q = lambda: (9.0 + miss) * 3.14159 / 180.0

    async def tick(want, cmd, cmd_max=0.0):
        sent.append(cmd)
        await asyncio.sleep(0)
        return 0.0

    async def halt(cmd, seconds):
        pass

    monkeypatch.setattr(d, "HELD_RATE", 1000.0)
    drive.tick, drive.halt = tick, halt
    asyncio.run(drive.roll(9.0, 9.0, 1, seconds=0.05, held=True))
    assert sent[0] == 9.0 and (sent[1] - 9.0) * miss < 0
    assert max(abs(x - 9.0) for x in sent) == pytest.approx(d.BIAS_MAX_DEG)


@pytest.mark.parametrize("turns", [True, False])
def test_a_sweep_whose_steering_does_not_turn_ends_the_run(run, monkeypatch, turns):
    """Codex loop r1 P1: with 25 deg a metre the leg's distance ended it before the stuck rule, and the next leg rolled on."""
    c, drive = run
    drive.mean_cap, drive.side_cap = 4.0, 4.5
    at = {"q": math.radians(-5.0)}
    monkeypatch.setattr(c, "q", lambda: at["q"])

    async def teleop(ratio, *, live, lift=0, speed=0.0):
        c.m = [m + speed * d.SEND_S * 4 for m in c.m]
        if turns:
            at["q"] += max(-0.02, min(0.02, math.radians(ratio * 23.0) - at["q"]))

    monkeypatch.setattr(c, "teleop", teleop)
    if turns:
        gone, _ = asyncio.run(drive.sweep(5.0, 1, 25.0))
        assert gone < 1.0 and math.degrees(at["q"]) > 4.0
    else:
        with pytest.raises(d.End, match="까지 안 감|안 움직임"):
            asyncio.run(drive.sweep(5.0, 1, 25.0))


def test_a_standing_steering_that_stops_short_is_pushed_there_and_kept_where_it_stands(run, monkeypatch):
    """A motor that stops 3 deg short of its command, standing: pushed to the angle; then the command is that angle."""
    c, drive = run
    at, cmds = {"q": 0.0}, []
    monkeypatch.setattr(c, "q", lambda: math.radians(at["q"]))

    async def teleop(ratio, *, live, lift=0, speed=0.0):
        assert speed == 0.0
        cmds.append(ratio * 23.0)
        e = cmds[-1] - at["q"]
        at["q"] += math.copysign(max(0.0, min(0.5, abs(e) - 3.0)), e)

    monkeypatch.setattr(c, "teleop", teleop)
    t0 = time.monotonic()
    _, past = asyncio.run(drive.aimed(6.9))
    cmd, held = asyncio.run(drive.aimed(0.9))
    assert time.monotonic() - t0 < 12.0  # each ends once it stands there, not at its 10 s
    assert abs(past - 6.9) <= 0.7 and abs(held - 0.9) <= 0.7 and cmds[-1] == pytest.approx(cmd, abs=1e-6)


@pytest.mark.parametrize("quick", [False, True])
def test_a_standing_turn_ends_as_soon_as_the_motor_is_there(run, monkeypatch, quick):
    """The pallet tools' (``pallet_go.Leg``): 14 turns a round waited 1.5 s each at the angle, and asked for 7 deg/s at most."""
    c, drive = run
    if quick:
        drive.turn_deg_s, drive.there_s, drive.kept_s = 30.0, 0.2, 0.3
    at = {"q": 0.0}
    monkeypatch.setattr(c, "q", lambda: math.radians(at["q"]))

    async def teleop(ratio, *, live, lift=0, speed=0.0):
        at["q"] += max(-3.0, min(3.0, ratio * 23.0 - at["q"]))  # 60 deg/s

    monkeypatch.setattr(c, "teleop", teleop)
    t0 = time.monotonic()
    asyncio.run(drive.aimed(14.0))
    took = time.monotonic() - t0
    assert took < 1.4 if quick else took > 3.0


@pytest.mark.parametrize("number,rolls", [(0, False), (2, True)])
def test_stand_always_comes_from_the_left_and_rolls_half_a_metre(run, monkeypatch, number, rolls):
    c, drive = run
    went, rolled = [], []

    async def aimed(deg):
        went.append(deg)
        return deg, deg - 0.4  # sprung back a little since: the command stays the one it stood on

    async def roll(deg, cmd, way, *, metres):
        rolled.append((deg, cmd, way, metres))

    async def nothing(*a):
        pass

    monkeypatch.setattr(c, "q", lambda: math.radians(went[-1] if went else 0.0))
    monkeypatch.setattr(drive, "aimed", aimed)
    monkeypatch.setattr(drive, "roll", roll)
    monkeypatch.setattr(d, "still", nothing)
    monkeypatch.setattr(d, "countdown_hold", nothing)
    asyncio.run(d.run_stand(c, drive, argparse.Namespace(number=number, aim=0.9, still=0.0)))
    assert went[-2:] == [6.9, 0.9] and went[0] == (-12.0 if number else 0.0)
    assert rolled == ([(0.9, 0.9, 1, 0.5)] if rolls else [])


@pytest.mark.parametrize("left,at,why", [(2.0, 0.9, "덜 감"), (4.5, 3.3, "만 돌아옴"), (6.9, -2.0, "안 섬")])
def test_stand_does_not_roll_when_the_steering_did_not_come_from_the_left_through_the_play(run, monkeypatch, left, at, why):
    c, drive = run

    async def aimed(deg):
        q = left if deg > 5.0 else at
        return q, q

    async def nothing(*a):
        pass

    monkeypatch.setattr(drive, "aimed", aimed)
    monkeypatch.setattr(d, "still", nothing)
    with pytest.raises(d.End, match=why):
        asyncio.run(d.run_stand(c, drive, argparse.Namespace(number=1, aim=0.9, still=0.0)))


def test_stand_does_not_roll_when_the_steering_sprang_back_over_the_countdown(run, monkeypatch):
    c, drive = run

    async def aimed(deg):
        return deg, deg

    async def nothing(*a):
        pass

    monkeypatch.setattr(drive, "aimed", aimed)
    monkeypatch.setattr(d, "still", nothing)
    monkeypatch.setattr(d, "countdown_hold", nothing)
    monkeypatch.setattr(c, "q", lambda: math.radians(3.2))
    with pytest.raises(d.End, match="만 돌아옴"):
        asyncio.run(d.run_stand(c, drive, argparse.Namespace(number=3, aim=0.9, still=0.0)))


@pytest.mark.parametrize("push_on, need, through", [(0, 0.13, False), (6, 0.13, True), (6, 9.0, False)])
def test_wheels_that_stand_under_the_drive_are_pushed_as_from_a_stand(run, monkeypatch, push_on, need, through):
    """The truck, 2026-12-22: from 0.20 m on for 5 cm they need the duty of ``need`` m/s to turn, 0.10 is asked."""
    monkeypatch.setattr(d, "V", 0.10)
    monkeypatch.setattr(d, "BLIND_ROLL_M", 0.05)
    monkeypatch.setattr(d, "BLIND_START_M", 0.15)
    c, drive = run
    drive.v, drive.push_on, top = 0.10, push_on, []

    def step():
        v = c.sent[-1] if c.sent else 0.0
        top.append(v)
        if not 0.20 <= c.m[0] < 0.25 or v > need:
            c.m = [x + v * 0.01 for x in c.m]

    if through:
        ticks(drive, 700, want=0.10, step=step)
        assert c.m[0] > 0.4 and drive.pushes <= push_on
    else:
        with pytest.raises(d.Again, match="카운트가 안 늘음"):
            ticks(drive, 4000, want=0.10, step=step)
    assert max(top) <= 0.10 + d.TRIM_HI + 1e-9


@pytest.mark.parametrize("reason", ["both_still", "still_under_duty"])
@pytest.mark.parametrize("lag", [0, 10])
def test_wheels_stuck_by_a_slow_down_are_not_an_encoder_in_doubt(run, monkeypatch, lag, reason):
    """The mock, 2026-12-30: the steering's new aim takes the speed nearly to 0, both wheels stick, and the duty back up turns them only after the
    0.5 s the console waits (0.35 s on the truck, 2026-12-29): on, never stood for -- also when one lets go ``lag`` ticks after the other."""
    monkeypatch.setattr(d, "V", 0.10)
    monkeypatch.setattr(d, "BLIND_ROLL_M", 0.05)
    c, drive = run
    drive.v, drive.push_on, since, asked = 0.10, 6, [], []
    judged, goes_on = [], drive.goes_on
    monkeypatch.setattr(drive, "goes_on", lambda bad, now: judged.append((tuple(bad), goes_on(bad, now))) or judged[-1][1])

    def step():
        v = c.sent[-1] if c.sent else 0.0
        if c.m[0] < 0.10:
            c.m = [x + v * 0.01 for x in c.m]
            return
        if not since:
            drive.v = drive.trim = 0.0  # the slow-down
        since.append(1)
        asked.append(v)
        c.doubt = reason
        for w, free in enumerate((53, 53 + lag)):
            if len(since) >= free:
                c.m[w] += v * 0.01
            c.ok[w] = len(since) < 50 or len(since) > free

    ticks(drive, 400, want=0.10, step=step)
    assert min(c.m) > 0.15 and min(asked[2:]) > 0.0
    assert judged and all(on for _, on in judged) and drive.doubts == 0


@pytest.mark.parametrize("back", [True, False])
def test_a_wheel_in_doubt_is_let_stand_and_gone_on_with(run, monkeypatch, back):
    """One wheel stood while the other went on: the truck stands until the console has its trust back (both duties 0 for 1 s) and goes on;
    a wheel that stands again on every start ends the run as one that is begun again by itself, before the wheels are far apart."""
    monkeypatch.setattr(d, "DOUBT_S", 0.10)
    c, drive = run
    drive.push_on, drive.started, zero, lead = 6, True, [], [0.0]

    def step():
        v = c.sent[-1] if c.sent else 0.0
        zero.append(v == 0.0)
        if c.m[1] < 0.10 or back and drive.doubts:
            c.m = [x + v * 0.01 for x in c.m]
        else:
            c.m[0] += v * 0.01  # the other one goes on
            lead[0] += v * 0.01
        if all(zero[-8:]):
            c.ok, lead[0] = [True, True], 0.0
        elif lead[0] > 0.03:
            c.ok, c.doubt = [True, False], "other_moved"

    if back:
        ticks(drive, 200, step=step)
        assert c.m[1] > 0.12 and drive.doubts == 1 and drive.kept == 0
    else:
        with pytest.raises(s.Passing, match="의심"):
            ticks(drive, 3000, step=step)
        assert drive.doubts == d.DOUBTS_MAX and c.m[0] - c.m[1] < drive.apart


def test_a_start_after_a_doubt_asks_no_more_than_a_little_while_the_bridge_sends_nothing(run, monkeypatch):
    monkeypatch.setattr(d, "DOUBT_S", 0.05)
    c, drive = run
    drive.push_on, drive.started, c.ok, c.doubt = 6, True, [True, False], "other_moved"
    ticks(drive, 1)
    c.ok, c.applied = [True, True], 0.0
    c.sent.clear()
    ticks(drive, 60)
    assert 0.0 < max(c.sent) <= d.KEPT_ASK
    c.applied = 0.01
    ticks(drive, 20)
    assert max(c.sent) > d.KEPT_ASK


@pytest.mark.parametrize("why", ["diag", "polarity"])
def test_a_wheel_the_board_doubts_ends_the_run_at_once(run, why):
    c, drive = run
    drive.push_on, drive.started, c.ok, c.doubt = 6, True, [True, False], why
    with pytest.raises(s.Passing, match="의심"):
        ticks(drive, 3)


class Page:
    """The console on the other end of the socket: a state every 10 ms as ``at(seconds)`` says, an ack to every request."""

    def __init__(self, **at):
        self.at, self.asked, self.lease, self.arm, self.mode, self.gen = at, [], None, None, "PAUSED", 7
        self.rolls_s = 0.0  # so long the console has not seen the truck stand

    async def __aenter__(self):
        self.out, self.since = asyncio.Queue(), time.monotonic()
        self.states = asyncio.create_task(self.tell())
        return self

    async def __aexit__(self, *_):
        self.states.cancel()

    def __aiter__(self):
        return self

    async def __anext__(self):
        return json.dumps(await self.out.get())

    async def tell(self):
        await self.out.put({"t": "welcome", "session_epoch": "e", "request_token": "r", "vehicle_id": "real-forklift", "capabilities": {}})
        await self.out.put({"t": "tick", "state_seq": 1, "token": "k"})
        while True:
            now = {k: f(time.monotonic() - self.since) for k, f in self.at.items()}
            wheels = [{"count": 5, "state": now.get("wheel", "ok"), "reason": None}, {"count": 5, "state": "ok", "reason": None}]
            q = now.get("steering", 0.0)
            await self.out.put({"t": "state", "mode": self.mode, "armed": self.arm is not None, "arm_gen": self.arm, "control_gen": now.get("gen", self.gen),
                                "steering_rad": None if q is None else [q], "lease": {"holder": self.lease or now.get("holder")},
                                "limits": {"curvature_inv_m": 1.5}, "parts": {"steering": "ok", "mt": {"wheels": wheels}}})
            await asyncio.sleep(0.01)

    async def send(self, raw):
        m = json.loads(raw)
        if "request_id" not in m:
            return
        self.asked.append((m["t"], time.monotonic() - self.since))
        if m["t"] == "lease_request":
            self.lease = s.ME
        if m["t"] == "lease_release":
            self.lease = None
        if m["t"] == "arm":
            self.arm = 3
        if m["t"] == "mode_request":
            if time.monotonic() - self.since < self.rolls_s:
                await self.out.put({"t": "reject", "request_id": m["request_id"], "reason": "not_stopped"})
                return
            self.mode = m["to"]
        await self.out.put({"t": "ack", "request_id": m["request_id"], "lease_id": "l", "arm_gen": self.arm, "control_gen": self.gen})


@pytest.fixture
def stage(monkeypatch, tmp_path):
    """One stage of a round against ``Page``: (its code, what it asked for, whether ``run`` was armed)."""
    def go(page, *, before=None, arrived=None, kind="align"):
        ran = []

        async def run(c, st, a):
            ran.append(c.arm_gen is not None)

        async def warned(c):
            pass
        for k, v in {"run": run, "before": before, "arrived": arrived}.items():
            monkeypatch.setattr(d, k, v)
        monkeypatch.setattr(s, "countdown", warned)
        monkeypatch.setattr(s, "connect", lambda *a, **k: page)
        with open(tmp_path / "log.jsonl", "w") as log:
            code = asyncio.run(d.main_async(argparse.Namespace(repo=str(REPO), port=1, dry_run=False, rearm=False, kind=kind), log))
        return code, [k for k, _ in page.asked], ran
    return go


def test_a_stage_begins_as_soon_as_the_console_has_told_it_what_it_needs(stage):
    page = Page()
    code, asked, ran = stage(page)
    assert code == 0 and ran == [True] and asked[0] == "lease_request" and page.asked[0][1] < 0.5


def test_what_the_wheels_turn_is_known_before_the_lease(stage):
    """The drive over the map runs before this program arms: 60 ways home ended in a TypeError there (HIL 2027-01-01)."""
    async def before(c, a):
        assert max(c.m_per_count) < 1e-3 < 0.2 < c.track and [n * k for n, k in zip(c.counts(), c.m_per_count, strict=True)]
        return "done"
    assert stage(Page(), before=before) == (0, [], [])


@pytest.mark.parametrize("late", [{"wheel": lambda t: "missing" if t < 1.5 else "ok"}, {"steering": lambda t: None if t < 1.5 else 0.0},
                                  {"holder": lambda t: "page" if t < 0.6 else None}], ids=["wheel", "steering", "lease"])
def test_what_comes_late_is_waited_for_and_not_refused(stage, late):
    page = Page(**late)
    code, asked, ran = stage(page)
    assert code == 0 and ran == [True] and page.asked[0][1] > 0.55


def test_a_wheel_that_is_never_read_ends_it_before_the_lease_to_be_begun_again(stage, monkeypatch):
    monkeypatch.setattr(d, "SETTLE_S", 0.3)
    assert stage(Page(wheel=lambda t: "missing")) == (s.Passing.code, [], [])


def test_the_first_stage_waits_for_the_place_on_the_map_to_be_told_anew(stage):
    """goto_drive tells it once a second: a truck just pushed and given back would mark the pallet from where it stood before."""
    page = Page()
    assert stage(page, kind="go")[0] == 0 and 1.0 < page.asked[0][1] < 1.6


def test_a_stage_whose_drive_the_console_made_ends_without_arming_once_the_truck_stands(stage):
    page = Page()
    page.rolls_s = 0.5

    async def drive(c, a):
        a.there = True
    code, asked, ran = stage(page, before=drive, arrived=lambda a: a.there)
    assert (code, ran) == (0, [False]) and "arm" not in asked and page.asked[-1][0] == "lease_release" and page.lease is None
    assert [t for k, t in page.asked if k == "mode_request"][-2] > 0.5  # asked until it stood, then PAUSED again
    assert page.mode == "PAUSED"


@pytest.mark.parametrize("what", ["stopped", "somebody"])
def test_nor_is_it_an_arrival_when_somebody_stopped_it_or_drove_it_meanwhile(stage, what):
    page = Page()

    async def drive(c, a):  # no state has told it yet when the stage goes on
        page.mode, page.gen = "STOPPED" if what == "stopped" else "PAUSED", 9
    code, asked, ran = stage(page, before=drive, arrived=lambda a: True)
    assert (code, ran) == (1, []) and asked[0] == "lease_request" and "arm" not in asked


# ---------------------------------------------------------------- what passes by itself, and what is a person's
def armed(**over):
    """A client that is driving, its newest state changed by ``over``."""
    c = s.Client(None, None)
    c.gen, c.arm_gen, c.watching, c.lease = 7, 3, True, "l"
    c.state = {"mode": "TELEOP", "armed": True, "arm_gen": 3, "control_gen": 7, "lease": {"holder": s.ME}, "steering_rad": [0.0],
               "parts": {"steering": "ok"}, "why": {}, **over}
    c.state_at = time.monotonic()
    return c


@pytest.mark.parametrize("over", [
    {"armed": False, "control_gen": 8, "stop_latch": "mcu_link"},  # a stop of the bridge's own that lets go of itself
    {"mode": "PAUSED", "armed": False, "control_gen": 8, "lease": {"holder": None}},  # the lease run out: the link was late
    {"stop_latch": "mcu_link"}, {"armed": False, "stop_latch": "mcu_link"}, {"armed": False},  # on the same generation
    {"lease": {"holder": None}},
    {"why": {"faults": ["ENCODER_GAP"]}},
    {"why": {"faults": ["COMMAND_TIMEOUT"]}},
    {"steering_rad": None},
    {"parts": {"steering": "missing"}},
])
def test_a_trouble_that_passes_by_itself_may_be_begun_again(over):
    with pytest.raises(s.Passing) as e:
        armed(**over).check()
    assert e.value.code == 4


@pytest.mark.parametrize("over", [
    {"mode": "STOPPED", "armed": False, "control_gen": 8},
    {"mode": "PAUSED", "armed": False, "control_gen": 8, "lease": {"holder": "tablet"}},  # somebody has taken over
    {"lease": {"holder": "tablet"}},
    {"why": {"faults": ["OVERCURRENT_L"]}},
    {"why": {"faults": ["ENCODER_GAP", "DRIVER_FAULT_M"]}},
    {"why": {"faults": ["ESTOP_INPUT"]}},
    {"why": {"faults": ["STEER_OUT_OF_RANGE"]}},
])
def test_what_a_person_has_to_clear_ends_it(over):
    with pytest.raises(s.End) as e:
        armed(**over).check()
    assert getattr(e.value, "code", 1) == 1


@pytest.mark.parametrize(("then", "ends", "code"), [
    ({"why": {"faults": ["COMMAND_TIMEOUT"]}}, s.Passing, 4), ({"why": {"faults": ["OVERCURRENT_L"]}}, s.End, 1),
    ({"mode": "STOPPED", "armed": False, "control_gen": 8}, s.End, 1), (None, s.Passing, 4)])
def test_the_boards_own_stop_is_judged_by_the_state_that_names_it(then, ends, code):
    """The event came before the state: a late command ended a round for a person to look at (mock, 2026-12-24)."""
    c = armed()
    c.events.append({"kind": "mcu_stopping", "reason": "mcu_stopping", "at": time.monotonic()})
    c.check()  # nothing names it yet
    if then is None:
        c.events[0]["at"] -= s.EVENT_FIRST_S + 0.01
    else:
        c.state.update(then)
    with pytest.raises(ends) as e:
        c.check()
    assert getattr(e.value, "code", 1) == code


@pytest.mark.parametrize("kinds", [("loop_slow",), ("mcu_stopping", "loop_slow"), ("mcu_stopping", "arm_failed"), ("watch_stop",),
                                   ("clock_rate",), ("device_busy",)])
@pytest.mark.parametrize(("then", "ends"), [
    ({"armed": False, "control_gen": 8, "stop_latch": "loop_slow"}, s.Passing),  # the bridge's own, lets go of itself
    ({"mode": "STOPPED", "armed": False, "control_gen": 8}, s.End),  # a person's
    (None, s.Passing)])
def test_a_stop_of_the_bridge_is_judged_by_the_state_whatever_its_event(kinds, then, ends):
    """A gap of the link right after the arming told two events at once: the round ended for a person (mock, 2026-12-30)."""
    c = armed()
    c.events += [{"kind": k, "reason": k, "at": time.monotonic()} for k in kinds]
    c.check()
    if then is None:
        for e in c.events:
            e["at"] -= s.EVENT_FIRST_S + 0.01
    else:
        c.state.update(then)
    with pytest.raises(s.End) as e:
        c.check()
    assert type(e.value) is ends
    if then is None:
        assert all(k in str(e.value) for k in kinds)


@pytest.mark.parametrize("reason, code", [("no_feedback:rear_axle_speed", 4), ("stale_control", 4), ("no_lease", 4), ("goal_blocked", 1), (None, 1)])
@pytest.mark.parametrize("mode", ["PAUSED", "STOPPED"])
def test_a_refusal_of_a_moment_is_begun_again_from(reason, code, mode):
    c = armed(mode=mode)

    async def request(kind, **_):
        return {"t": "reject", "reason": reason}

    c.request = request
    with pytest.raises(s.Refused) as e:
        asyncio.run(c.must("lease_request"))
    assert getattr(e.value, "code", 1) == (code if mode == "PAUSED" else 1)


@pytest.mark.parametrize("reason", ["no_feedback:rear_axle_speed", "not_stopped"])
def test_the_stand_is_waited_for_while_the_boards_states_do_not_come(monkeypatch, reason):
    """12 s without them ended a round with ``no_feedback`` (mock, 2026-12-30)."""
    monkeypatch.setattr(s, "STANDS_S", 1.0)
    c, asked = armed(mode="PAUSED"), []

    async def request(kind, **_):
        asked.append(kind)
        return {"t": "reject", "reason": reason} if len(asked) < 3 else {"t": "ack"}

    c.request = request
    asyncio.run(c.stands())
    assert len(asked) == 3
    c.request = lambda kind, **_: asyncio.sleep(0, {"t": "reject", "reason": reason})
    with pytest.raises(s.Passing, match=reason):
        asyncio.run(c.stands())


@pytest.mark.parametrize("exc", [ConnectionRefusedError("x"), TimeoutError("x")])
def test_a_console_that_is_not_there_for_a_moment_is_a_trouble_that_passes(monkeypatch, exc):
    async def connected(a, log):
        raise exc

    monkeypatch.setattr(d, "connected", connected)
    assert asyncio.run(d.main_async(None, None)) == 4


def test_what_the_console_only_warns_of_is_said_and_driven_on_with(capsys):
    c = d.Client(None, None)
    c.__dict__.update({k: v for k, v in armed().__dict__.items() if k in ("gen", "arm_gen", "watching", "lease", "state", "state_at")})
    c.events += [{"kind": k, "reason": k, "at": time.monotonic()} for k in ("duty_over_cap", "steering_stuck")]
    c.check()
    assert not c.events and "duty_over_cap" in capsys.readouterr().out


@pytest.mark.parametrize("kinds", [("duty_over_cap",), ("mcu_stopping", "steering_stuck")])
def test_a_warning_without_a_stop_ends_the_press_as_before(kinds):
    c = armed()
    c.events += [{"kind": k, "reason": k, "at": time.monotonic()} for k in kinds]
    with pytest.raises(s.End) as e:
        c.check()
    assert type(e.value) is s.End and all(k in str(e.value) for k in kinds)


@pytest.mark.parametrize(("over", "ends"), [
    ({"armed": False, "control_gen": 8, "stop_latch": "mcu_link"}, s.Passing), ({}, s.Passing),
    ({"why": {"faults": ["OVERCURRENT_L"]}}, s.End)])
def test_an_angle_gone_since_the_last_look_ends_it_as_what_took_it_away(over, ends):
    """A link gap between a tick's check and the next step's reading ended a round with a TypeError (mock, 2026-12-24)."""
    c = armed()
    c.check()
    c.state = {**c.state, "steering_rad": None, **over}
    with pytest.raises(ends) as e:
        c.q()
    assert getattr(e.value, "code", 1) == (4 if ends is s.Passing else 1)
    c.watching = False  # not driving: none is an answer
    assert c.q() is None


def test_no_state_for_long_or_no_console_may_be_begun_again():
    c = armed()
    c.check()
    c.state_at -= s.STATE_OLD_S + 0.1
    with pytest.raises(s.Passing, match="상태가"):
        c.check()
    c = armed()
    c.closed = True
    with pytest.raises(s.Passing, match="연결"):
        c.check()


def test_a_wheel_encoder_in_doubt_may_be_begun_again():
    for state, code in (("missing", 4), ("ok", None)):
        c = d.Client(None, None)
        c.gen, c.arm_gen, c.watching = 7, 3, True
        c.state = armed().state | {"parts": {"steering": "ok", "mt": {"wheels": [{"count": 5, "state": state, "reason": "gap"}, {"count": 5, "state": "ok", "reason": None}]}}}
        c.state_at, c.base, c.m_per_count, c.track = time.monotonic(), [5, 5], [1e-4, 1e-4], 0.53
        if code is None:
            c.check()
            continue
        with pytest.raises(s.Passing, match="엔코더") as e:
            c.check()
        assert e.value.code == code


@pytest.mark.parametrize("mps, over, ends", [(0.29, {}, None), (0.31, {}, d.Again), (0.60, {}, d.Again), (-0.31, {}, d.Again),
                                             (0.31, {"mode": "STOPPED", "armed": False, "control_gen": 8}, s.End)])
def test_a_leg_rolled_too_fast_ends_and_may_be_begun_again(monkeypatch, mps, over, ends):
    """Wheels that dragged and came free ran at 0.33 m/s for a moment (mock 2026-12-30): the truck stops, no person is needed for it.
    Somebody's STOP meanwhile is still theirs."""
    monkeypatch.setattr(d, "OVERSPEED", 0.30)  # insert_run.py, once imported, has set its own
    c = d.Client(None, None)
    c.gen, c.arm_gen, c.watching, c.lease = 7, 3, True, "l"
    counts = [round(mps * 0.3 / 1e-4)] * 2
    c.state = armed().state | {"parts": {"steering": "ok", "mt": {"wheels": [{"count": n, "state": "ok", "reason": None} for n in counts]}}} | over
    c.state_at, c.base, c.m_per_count, c.track = time.monotonic(), [0, 0], [1e-4, 1e-4], 0.53
    c.track_s = [(c.state_at - 0.3, 0.0)]
    if ends is None:
        return c.check()
    with pytest.raises(s.End) as e:
        c.check()
    assert type(e.value) is ends and ("한도" in str(e.value)) == (ends is d.Again)


@pytest.mark.parametrize("over, code", [({}, 4), ({"mode": "STOPPED"}, 1), ({"mode": "PAUSED", "lease": {"holder": "tablet"}}, 1)])
@pytest.mark.parametrize("no", ["refused", "unanswered", "late"])
def test_an_arming_that_failed_is_a_persons_when_somebody_stopped_it_or_took_the_lease_meanwhile(monkeypatch, no, over, code):
    c = armed(armed=False, **over)
    c.welcome, c.log, c.watching = {"session_epoch": 1, "request_token": "t"}, type("Log", (), {"write": lambda self, x: None})(), False
    monkeypatch.setattr(s, "ARMS_S", 0.05)

    async def stands():
        pass

    async def send(m):
        if no != "unanswered":
            c.replies[m["request_id"]] = {"t": "ack", "arm_gen": 4, "control_gen": 7} if no == "late" else {"t": "reject", "reason": "invalid"}

    was = c.request
    c.stands, c.send, c.request = stands, send, lambda kind, **f: was(kind, wait_s=0.05, **f)
    with pytest.raises(s.End) as e:
        asyncio.run(c.arm())
    assert getattr(e.value, "code", 1) == code


@pytest.mark.parametrize("ready, before, least, most", [
    (lambda t: None if t < 0.3 else 4, "", 0.3, 0.9), (lambda t: 4, "", 0.0, 0.5),  # as soon as the board has armed for this one
    (lambda t: 3, "", 1.0, 1.6), (None, "", 1.0, 1.6),  # another arming's; a console that does not tell
    (lambda t: 4, "1", 1.0, 1.6)])  # pallet_round.py's as_before
def test_an_arming_is_over_when_the_board_has_armed_and_without_its_word_after_a_second(monkeypatch, ready, before, least, most):
    monkeypatch.setenv("HWDAY_AS_BEFORE", before)
    c = armed(arm_gen=4)
    c.welcome, c.log, c.watching = {"session_epoch": 1, "request_token": "t"}, type("Log", (), {"write": lambda self, x: None})(), False
    c.hold_of = lambda q: 0.0
    t0 = []

    async def stands():
        pass

    async def request(kind, **f):
        t0.append(time.monotonic())
        return {"t": "ack", "arm_gen": 4, "control_gen": 7}

    async def teleop(*a, **k):
        tell()

    def tell():
        c.state_at = time.monotonic()
        if ready is not None:
            c.state["board_ready"] = ready(time.monotonic() - t0[0])

    c.stands, c.request, c.teleop = stands, request, teleop
    asyncio.run(c.arm())
    assert least <= time.monotonic() - t0[0] < most


class Refuses(Page):
    """... that does not arm: ``no`` "arm" -- the ARM refused; "board" -- taken, and the board never armed; "stand" -- it never stands."""

    def __init__(self, no, **at):
        super().__init__(**at)
        self.no, self.rolls_s = no, 99.0 if no == "stand" else 0.0

    async def send(self, raw):
        m = json.loads(raw)
        if m["t"] == "arm":
            self.asked.append(("arm", 0.0))
            await self.out.put({"t": "reject", "request_id": m["request_id"], "reason": "invalid"} if self.no == "arm" else
                               {"t": "ack", "request_id": m["request_id"], "arm_gen": 3, "control_gen": self.gen})
            return
        await super().send(raw)


@pytest.mark.parametrize("no", ["arm", "board", "stand"])
def test_a_truck_that_did_not_arm_may_be_begun_again(stage, no, monkeypatch):
    monkeypatch.setattr(s, "STANDS_S", 0.3)
    monkeypatch.setattr(s, "ARMS_S", 0.3)
    code, asked, ran = stage(Refuses(no))
    assert code == 4 and ran == [] and asked[-1] == "lease_release"


def test_a_stop_while_it_arms_is_the_persons(stage, monkeypatch):
    monkeypatch.setattr(s, "ARMS_S", 0.3)

    class Stopped(Refuses):
        async def send(self, raw):
            if json.loads(raw)["t"] == "arm":
                self.mode = "STOPPED"
            await super().send(raw)
    code, _, ran = stage(Stopped("board"))
    assert code == 1 and ran == []


def test_wheels_not_read_at_the_start_may_be_begun_again(stage, monkeypatch):
    monkeypatch.setattr(d, "SETTLE_S", 0.2)
    code, _, ran = stage(Page(wheel=lambda t: "missing"))
    assert code == 4 and ran == []
