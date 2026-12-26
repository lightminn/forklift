"""The SLAM's answers weighed against the truck's own match (plan 2026-12-27-slam-own-match.md): a jumped answer gives way
to the own one, a good one goes on untouched, and nothing waits for a process that is slow or gone."""

import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live import slam_check as sc
from forklift_core.localization import slam_map
from forklift_core.localization.slam_pose import compose, invert
from forklift_core.localization.start_reloc import base_from_rear
from forklift_core.planning.geometry import Footprint

from test_real_slam_source import Rig, _close_sockets, rl  # noqa: F401 -- the fixture closes the pair

MOUNT, OFF = (0.13, 0.0, 0.0), 0.5
BODY = Footprint(1.29, 0.17, 0.36)
RES = 0.05
BOXES = [(-1.6, 8.0, 3.0, 3.1), (-1.6, 8.0, -3.1, -3.0), (7.9, 8.0, -3.0, 3.0), (-1.6, -1.5, -3.0, 3.0), (4.0, 4.4, 1.0, 3.0)]
ANGLES = np.radians(np.arange(-180.0, 180.0, 1.0))


def grid():
    data = np.zeros((130, 200), np.int8)  # x -2..8, y -3.25..3.25
    ys, xs = np.mgrid[0:130, 0:200]
    x, y = -2.0 + xs * RES, -3.25 + ys * RES  # Karto's cell centres: origin + i * resolution
    for x0, x1, y0, y1 in BOXES:
        near = np.minimum(np.minimum(np.abs(x - x0), np.abs(x - x1)), np.minimum(np.abs(y - y0), np.abs(y - y1))) < 0.026
        inside = (x > x0 - 0.026) & (x < x1 + 0.026) & (y > y0 - 0.026) & (y < y1 + 0.026)
        data[inside & near] = 100
    return slam_map.Grid(data, origin=(-2.0, -3.25, 0.0), resolution_m=RES)


def cast(rear, boxes=(), seed=0):
    x, y, w = compose(rear, MOUNT)
    c, s, r = np.cos(ANGLES + w), np.sin(ANGLES + w), np.full(ANGLES.shape, np.nan)
    for x0, x1, y0, y1 in [*BOXES, *boxes]:
        with np.errstate(divide="ignore", invalid="ignore"):
            t1, t2, t3, t4 = (x0 - x) / c, (x1 - x) / c, (y0 - y) / s, (y1 - y) / s
        lo = np.maximum(np.minimum(t1, t2), np.minimum(t3, t4))
        hi = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
        ok = (hi >= np.maximum(lo, 0.0)) & (lo > 0.0) & ~(lo >= r)
        r = np.where(ok, lo, r)
    return r + np.random.default_rng(seed).normal(0.0, 0.008, r.size)


def off(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(math.remainder(a[2] - b[2], 2 * math.pi))


REAR = (2.0, -0.6, -0.8)
CORR = (0.4, -0.2, 0.15)  # map <- odom
ODOM = base_from_rear(compose(invert(CORR), REAR), OFF)
JUMPED = (0.4, -0.2, 0.15 - 0.35)


@pytest.fixture(scope="module")
def match():
    return lambda m=[sc.OwnMatch(sc.wall_points(grid()), BODY, MOUNT, OFF)]: m[0]  # noqa: B006 -- made once


def ask(m, slam, epoch, boxes=(), seed=0):
    return m.judge(cast(REAR, boxes, seed), float(ANGLES[0]), math.radians(1.0), ODOM, slam, epoch)


def test_a_good_answer_goes_on_as_the_slam_gave_it(match):
    got = ask(match(), CORR, "good")
    assert got["use"] == CORR and not got["own"] and got["share"] > 0.8


@pytest.mark.parametrize("boxes", [(), ((1.2, 1.6, -2.6, -1.7), (3.0, 3.4, -2.4, -1.4))], ids=["bare", "new_boxes"])
def test_an_answer_that_jumped_gives_way_to_the_own_match(match, boxes):
    m = match()
    ask(m, CORR, ("jump", boxes), boxes)
    for seed in range(1, 6):
        got = ask(m, JUMPED, ("jump", boxes), boxes, seed)
        rear = compose(got["use"], (*compose(invert(CORR), REAR),))
        d, w = off(rear, REAR)
        assert got["own"] and d < 0.03 and w < math.radians(0.6), (got, d, w)
    back = ask(m, CORR, ("jump", boxes), boxes, 7)
    assert not back["own"] and back["use"] == CORR


def test_a_match_that_settles_nowhere_leaves_the_place_the_wheels_carry(match, monkeypatch):
    """The replay of 2026-12-27 took one answer 0.23 m off: the own match had not settled on that scan."""
    m = match()
    ask(m, CORR, "unsettled")
    monkeypatch.setattr(m.m, "solve_from", lambda live, start: SimpleNamespace(accepted=False, pose=start, inlier_fraction=0.0))
    got = ask(m, JUMPED, "unsettled")
    assert got["own"] and got["use"] == pytest.approx(CORR) and got["own_share"] > 0.8


@pytest.mark.parametrize("told", [False, True], ids=["first_answer", "later"])
def test_new_things_that_stand_like_the_walls_behind_them_do_not_push_a_right_answer_out(match, told):
    """Codex: a cover 0.2 m before two walls at right angles matched them, 0.27 m off, with 0.96 of the scan."""
    m, epoch = match(), f"cover{told}"
    cover = ((-1.5, 8.0, -2.85, -2.8), (-1.35, -1.3, -2.85, 3.0))
    if told:
        ask(m, CORR, epoch)
    x, y, w = compose(REAR, MOUNT)
    r = cast(REAR, cover)
    px, py = x + r * np.cos(ANGLES + w), y + r * np.sin(ANGLES + w)
    r[~((py < -2.7) | (px < -1.2))] = np.nan  # nothing but the cover seen
    got = m.judge(r, float(ANGLES[0]), math.radians(1.0), ODOM, CORR, epoch)
    assert off(got["use"], CORR)[0] < 0.01, got


def test_a_scan_with_nothing_in_it_changes_nothing(match):
    m, blind = match(), (np.full(360, np.nan), 0.0, math.radians(1.0), ODOM)
    got = m.judge(*blind, CORR, "blind")
    assert got["use"] == CORR and not got["own"] and got["share"] is None
    ask(m, JUMPED, "blind")
    got = m.judge(*blind, JUMPED, "blind")  # lost when last looked at: the own place stays
    assert got["own"] and off(got["use"], CORR)[0] < 0.05


def test_the_log_gives_the_scans_back_and_leaves_out_a_cut_row(tmp_path):
    path, r = tmp_path / "s.bin", cast(REAR)
    log = sc.ScanLog(path)
    for i in range(3):
        log.add(i, 10 + i, ODOM, JUMPED, CORR, float(ANGLES[0]), 0.1, r)
    log._f.close()  # noqa: SLF001
    path.write_bytes(path.read_bytes()[:-5])
    rows = list(sc.read_scans(path))
    assert [(x["scan_id"], x["stamp_ns"]) for x in rows] == [(0, 10), (1, 11)]
    assert rows[1]["odom"] == ODOM and rows[1]["slam"] == JUMPED and rows[1]["use"] == CORR
    np.testing.assert_allclose(rows[1]["ranges"], r, atol=6e-4)


def test_the_process_answers_writes_its_log_and_its_end_stops_nothing(tmp_path):
    path = tmp_path / "slam_scans.bin"
    c = sc.CheckApart(grid(), BODY, MOUNT, OFF, log=str(path))
    try:
        scan = SimpleNamespace(scan_id=5, ranges_m=cast(REAR), angle_min_rad=float(ANGLES[0]),
                               angle_increment_rad=math.radians(1.0), odom_from_base=ODOM)
        assert c.ask(scan, 1, CORR, 1) is False  # not ready: the SLAM's answer goes on
        end = time.monotonic() + 60.0
        while not c.ready and time.monotonic() < end:
            time.sleep(0.05)
            c.take(0)
        assert c.ask(scan, 1, CORR, 1)
        got = None
        while got is None and time.monotonic() < end:
            time.sleep(0.01)
            got = c.take(5)
        assert got["use"] == CORR and not got["own"] and c.take(5) is None
    finally:
        c.close()
    assert [x["scan_id"] for x in sc.read_scans(path)] == [5]
    assert not c.process.is_alive()


class Check:
    """A check that says what it is told to, when it is told to."""

    def __init__(self, wait_s=0.1):
        self.wait_s, self.gone, self.asked, self.say, self.takes = wait_s, False, [], {}, True

    def ask(self, scan, stamp_ns, slam, epoch):
        self.asked.append(scan.scan_id)
        self.epoch = epoch
        return self.takes

    def take(self, scan_id):
        return self.say.pop(scan_id, None)


def said(own, use=(0.1, 0.0, 0.2), share=0.9):
    return {"use": use, "own": own, "slam": (0.0, 0.0, 0.0), "share": 0.1 if own else share, "own_share": 0.92}


def test_an_answer_waits_for_the_check_and_carries_the_own_correction():
    c = Check()
    r = Rig(check=c)
    r.started()
    assert c.asked == []  # the start check's answers never reach the loop
    out, sent = r.one()
    assert out == [] and c.asked == [sent.scan.scan_id]
    c.say[sent.scan.scan_id] = said(True)
    [(reply, *_)] = r.step(20)
    assert reply.map_from_odom == (0.1, 0.0, 0.2) and r.src.counts["slam_own_match"] == 1
    out, sent = r.one()
    c.say[sent.scan.scan_id] = said(False)
    [(reply, *_)] = r.step(20)
    assert reply.map_from_odom == (0.0, 0.0, 0.0)
    out, sent = r.one()
    c.say[sent.scan.scan_id] = said(True)
    r.step(20)
    out, sent = r.one()
    c.say[sent.scan.scan_id] = said(False, share=None)  # nothing seen to weigh
    assert len(r.step(20)) == 1
    assert [row["kind"] for row in r.src.own_rows] == ["slam_own_match", "slam_own_match_over"] * 2


def test_a_check_that_says_nothing_holds_an_answer_no_longer_than_its_wait():
    c = Check()
    r = Rig(check=c)
    r.started()
    out, _ = r.one()
    assert out == [] and r.step(80) == []
    [(reply, *_)] = r.step(40)
    assert reply.map_from_odom == (0.0, 0.0, 0.0) and r.src.counts["slam_check_late"] == 1
    c.gone = True
    out, _ = r.one()
    assert len(out) == 1


def test_a_late_check_after_a_lost_answer_keeps_the_own_correction():
    c = Check()
    r = Rig(check=c)
    r.started()
    _, sent = r.one()
    c.say[sent.scan.scan_id] = said(True)
    r.step(20)
    c.takes = False  # behind: this one is not asked
    [(reply, *_)], _ = r.one()
    assert reply.map_from_odom == (0.1, 0.0, 0.2)
    r.step(1200)  # nothing more was heard of it: a hung process does not hold the truck to what it said
    [(reply, *_)], _ = r.one()
    assert reply.map_from_odom == (0.0, 0.0, 0.0)


def test_what_the_own_match_said_before_is_no_evidence_for_a_place_looked_for_anew():
    """Codex P1: a relocalization's forced request took the correction of the epoch before."""
    c = Check()
    r = Rig(check=c)
    r.started()
    _, sent = r.one()
    before = c.epoch
    c.say[sent.scan.scan_id] = said(True)
    r.step(20)
    c.takes = False
    r.src.relocalize(1)
    r.step(100)  # a scan taken after it
    [(reply, *_)], _ = r.one()
    assert reply.epoch == 1 and reply.map_from_odom == (0.0, 0.0, 0.0)
    assert c.epoch != before  # and the check's own memory starts over (its ``judge``'s epoch)
