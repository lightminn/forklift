"""Where an operating run begins (docs/plans/2026-12-25-operating-start-place.md): found on the map by its own scans,
never assumed."""

import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live import start_place as sp
from forklift_core.survey import goto

sys.path.insert(0, str(Path(__file__).parents[1] / "survey"))
from room_sim import FOOTPRINT, MOUNT, Room  # noqa: E402

START = (0.0, 0.0, 0.0)
M_PER_COUNT = (1e-4, 1e-4)
ODD = Room(-1.0, 7.0, -2.5, 2.5, boxes=[(5.0, 5.4, 1.5, 2.5), (1.5, 2.5, -2.5, -1.7)])
LAB = Room(-1.0, 7.0, -2.5, 2.5, boxes=[(5.0, 5.8, 0.6, 2.5), (1.5, 2.8, -2.5, -1.4), (-1.0, -0.2, 1.0, 2.5), (3.6, 4.6, 1.9, 2.5)])
ALIKE = Room(-4.0, 4.0, -2.5, 2.5, boxes=[(1.5, 2.5, -2.5, -1.7), (-2.5, -1.5, 1.7, 2.5)])  # itself, turned half round


def look(room, truth, *, left=None, now=None, start=START, **kw):
    dmap = goto.DriveMap(np.where(room.occ.T, 100, 0).astype(np.int8), (room.x0, room.y0, 0.0), room.res,
                         (-9.0, 9.0, -9.0, 9.0), "syn")
    return sp.find_place(dmap, FOOTPRINT, MOUNT, [room.scan(truth)[1:] for _ in range(3)], start=start, left=left,
                         rolled_since=sp.rolled(None if left is None else left["board"], now, M_PER_COUNT),
                         yaw_step_rad=math.radians(1.0), **kw)


def board(left=1000, right=2000, boot=7):
    return {"boot_id": boot, "counts": [left, right]}


def place(pose, by="teleop", **kw):
    return {"pose": tuple(pose), "by": by, "board": board(**kw)}


def near(pose, truth):
    return math.dist(pose[:2], truth[:2]) < 0.05 and abs(math.remainder(pose[2] - truth[2], math.tau)) < 0.02


def test_the_truck_is_found_where_it_stands_with_nothing_handed_over():
    truth = (3.0, 0.4, -1.4)
    got = look(LAB, truth)
    assert got["status"] == "found" and near(got["pose"], truth) and got["candidates"] == []


def test_a_bare_room_is_asked_about_at_the_maps_start_too_unless_the_place_was_handed_over():
    """Its twin half a turn round takes nine beams in ten: which of the two is the moved box, no scan can say."""
    truth = (3.0, 0.4, -1.4)
    got = look(ODD, truth)
    assert got["status"] == "choose" and near(got["candidates"][0], truth) and len(got["candidates"]) == 2
    got = look(ODD, truth, left=place(truth), now=board())  # handed over: nothing to ask
    assert got["status"] == "found" and near(got["pose"], truth)
    # that the map was begun here is no word of where the truck is (lead 2026-12-25)
    at = (0.02, 0.01, 0.0)
    got = look(ODD, at)
    assert got["status"] == "choose" and near(got["candidates"][0], at) and len(got["candidates"]) == 2
    got = look(ODD, at, left=place(at), now=board())
    assert got["status"] == "found" and near(got["pose"], at)


def test_the_maps_start_alone_is_taken_without_a_question():
    got = look(LAB, (0.02, 0.01, 0.0))
    assert got["status"] == "found" and near(got["pose"], (0.02, 0.01, 0.0)) and got["candidates"] == []


def test_a_place_left_by_the_driving_page_that_no_longer_holds_is_not_taken():
    """Pushed away by hand after the hand-over: the scans say where it is now."""
    truth = (3.0, 0.4, -1.4)
    for now in (board(left=1400), board(boot=8), None, board()):  # rolled, rebooted, not known, carried over the floor
        got = look(LAB, truth, left=place((4.4, -0.6, 0.3)), now=now)
        assert near(got["pose"], truth), now
        assert got["status"] == ("choose" if now == board() else "found"), now  # stood by its wheels, yet elsewhere: asked


def test_two_places_alike_are_told_apart_by_the_place_left_only_while_the_wheels_stood():
    truth = (1.0, 0.6, 0.3)
    twin = (-1.0, -0.6, 0.3 - math.pi)
    got = look(ALIKE, truth, left=place(truth), now=board())
    assert got["status"] == "found" and near(got["pose"], truth)
    # moved by hand to the other one: the wheels rolled, and the place left is only one of the two again
    got = look(ALIKE, twin, left=place(truth), now=board(left=9000, right=9000))
    assert got["status"] == "choose" and got["why"] == "several_fit" and len(got["candidates"]) == 2
    assert any(near(p, truth) for p in got["candidates"]) and any(near(p, twin) for p in got["candidates"])


@pytest.mark.parametrize("start", [START, (1.0, 0.6, 0.3)])
def test_two_places_alike_and_nothing_left_are_the_persons_to_choose(start):
    """The survey's own start among them too: it is no word of where the truck is."""
    got = look(ALIKE, (1.0, 0.6, 0.3), start=start)
    assert got["status"] == "choose" and len(got["candidates"]) == 2


def test_the_place_the_person_picked_is_taken_up_and_only_there():
    truth = (1.0, 0.6, 0.3)
    got = look(ALIKE, truth, left=place((1.1, 0.5, 0.25), by="person"), now=board())
    assert got["status"] == "found" and got["seed"] == "person" and near(got["pose"], truth)
    # rolled since: no word of where it is now
    assert look(ALIKE, truth, left=place((1.1, 0.5, 0.25), by="person"), now=board(left=5000))["status"] == "choose"


def test_a_map_not_searched_to_its_end_leaves_the_place_to_the_person(monkeypatch):
    monkeypatch.setattr(goto, "SEARCH_S", 0.0)
    got = look(ODD, (0.02, 0.01, 0.0))
    assert got["search"] not in ("ok", "cancelled") and got["status"] == "choose" and near(got["pose"], (0.02, 0.01, 0.0))


def test_scans_that_fit_nowhere_name_no_place():
    got = look(ODD, (3.0, 0.4, -1.4), cancel=lambda: True)  # the start's own surroundings do not fit, the map unasked
    assert got["status"] == "none" and got["pose"] is None


def test_the_place_left_is_kept_whole_and_read_only_for_its_map(tmp_path):
    st = SimpleNamespace(boot_id=7, wheel_count_left=1000, wheel_count_right=2000)
    assert sp.write_place(tmp_path, map_id="m1", pose=[1, 2, 0.5], board=sp.board_of(st), by="teleop")
    got = sp.read_place(tmp_path, "m1")
    assert got["pose"] == (1.0, 2.0, 0.5) and got["board"] == board() and got["by"] == "teleop"
    assert sp.read_place(tmp_path, "m2") is None and [p.name for p in tmp_path.iterdir()] == [sp.NAME]
    assert not sp.write_place(tmp_path, map_id="m1", pose=[1, float("nan"), 0], board=None, by="teleop")
    assert sp.read_place(tmp_path, "m1") is not None  # the last good one stays
    (tmp_path / sp.NAME).write_text(json.dumps({"format": sp.FORMAT, "map_id": "m1", "pose": "x"}))
    assert sp.read_place(tmp_path, "m1") is None
    assert not sp.write_place(tmp_path / "none", map_id="m1", pose=[1, 2, 3], board=None, by="teleop")


def test_the_driving_page_leaves_the_place_only_while_it_knows_it(tmp_path):
    from forklift_core.live.goto_session import GotoSession

    st = SimpleNamespace(boot_id=7, wheel_count_left=1000, wheel_count_right=2000)
    bridge = SimpleNamespace(goto=None, host=SimpleNamespace(state=st))
    assert not sp.leave_drive(tmp_path, bridge)  # a page without a map
    g = bridge.goto = GotoSession(map_id="m1", zone=(-1.0, 7.0, -2.5, 2.5), child_token="t")
    assert not sp.leave_drive(tmp_path, bridge)  # never found
    g.localize = {"status": "accepted", "pose": [1.0, 2.0, 0.5], "candidates": [[4.0, 2.0, 0.5]]}
    assert not sp.leave_drive(tmp_path, bridge)  # which of two is still open
    g.localize = {"status": "refused", "pose": [1.0, 2.0, 0.5]}
    assert not sp.leave_drive(tmp_path, bridge) and not list(tmp_path.iterdir())
    g.localize = {"status": "accepted", "pose": [1.0, 2.0, 0.5]}
    assert sp.leave_drive(tmp_path, bridge)
    got = sp.read_place(tmp_path, "m1")
    assert got["pose"] == (1.0, 2.0, 0.5) and got["board"] == board() and got["by"] == "teleop"


def test_the_odometry_of_an_operating_run_begins_where_the_truck_was_found():
    from forklift_core.live import real_run as rr

    cfg = SimpleNamespace(start_rear=(2.0, 1.0, math.pi / 2), bounds=(-1.0, 7.0, -2.0, 3.0))
    prep = SimpleNamespace(cfg=cfg, paths=SimpleNamespace(hil=False), replay=None)
    assert rr._odom_start(prep) == cfg.start_rear and rr._odom_bounds(cfg, rr._odom_start(prep)) == cfg.bounds
    prep.replay = object()  # its record's odometry is made again from zero
    assert rr._odom_start(prep) == (0.0, 0.0, 0.0)
    assert np.allclose(rr._odom_bounds(cfg, (0.0, 0.0, 0.0)), (-3.0, 2.0, -5.0, 3.0))


def test_a_wheel_that_turned_a_little_is_play_and_a_count_that_wrapped_is_small():
    assert not sp.rolled(board(), board(left=1100, right=1900), M_PER_COUNT)
    assert sp.rolled(board(), board(left=1300), M_PER_COUNT)
    assert not sp.rolled(board(left=2**32 - 10), board(left=10), M_PER_COUNT)
    assert sp.rolled(None, board(), M_PER_COUNT) and sp.rolled(board(), board(boot=8), M_PER_COUNT)


def test_the_matcher_is_the_driving_pages():
    sys.path.insert(0, str(Path(__file__).parents[3] / "tools"))
    import goto_drive

    assert (sp.LOOK_RANGE_M, sp.LOOK_AGREE_M) == (goto_drive.LOOK_RANGE_M, goto_drive.LOOK_AGREE_M)


def test_a_place_that_fits_worse_is_asked_about_too_when_something_was_moved_since_the_survey():
    """Codex start-place P1-2: the box by the truck now stands at the other end -- the wrong end fits every beam, and the
    truck's own only nine in ten."""
    mapped = Room(-4.0, 4.0, -2.5, 2.5, boxes=[(-3.0, -1.0, 1.5, 2.5)])
    now = Room(-4.0, 4.0, -2.5, 2.5, boxes=[(1.0, 3.0, -2.5, -1.5)])
    truth = (1.0, 0.6, 0.3)
    dmap = goto.DriveMap(np.where(mapped.occ.T, 100, 0).astype(np.int8), (mapped.x0, mapped.y0, 0.0), mapped.res,
                         (-9.0, 9.0, -9.0, 9.0), "syn")
    got = sp.find_place(dmap, FOOTPRINT, MOUNT, [now.scan(truth)[1:] for _ in range(3)], start=START, left=None,
                        rolled_since=True, yaw_step_rad=math.radians(1.0))
    assert got["status"] == "choose" and any(near(p, truth) for p in got["candidates"]), got


def test_of_places_alike_beside_each_other_the_one_pointed_at_is_taken():
    """Codex start-place P1-3: a corridor whose posts come every 0.8 m."""
    room = Room(-6.0, 6.0, -1.5, 1.5, boxes=[(x, x + 0.1, side, side + 0.2) for x in np.arange(-5.6, 5.7, 0.8)
                                             for side in (-1.5, 1.3)])
    truth = (1.0, 0.1, 0.05)
    got = look(room, truth, left=place(truth, by="person"), now=board())
    assert got["status"] == "found" and got["seed"] == "person" and near(got["pose"], truth), got


def test_a_search_told_to_stop_finds_nothing():
    truth = (3.0, 0.4, -1.4)
    got = look(ODD, truth, left=place(truth), now=board(), cancel=lambda: True)
    assert got["status"] == "none" and got["why"] == "stopped"


@pytest.mark.parametrize("at, seed, left, known", [
    ((3.0, 0.4, 0.1), "global", (3.6, 1.0, 0.4), True), ((3.0, 0.4, 0.1), "global", (3.6, 1.3, 0.1), False),
    ((3.0, 0.4, 0.1), "global", (3.0, 0.4, 0.5), False), ((3.0, 0.4, math.pi - 0.1), "global", (3.0, 0.4, 0.1 - math.pi), True),
    ((3.0, 0.4, 0.1), "global", None, False), ((3.0, 0.4, 0.1), "person", None, True), ((3.0, 0.4, 0.1), "person_unmatched", None, True)])
def test_a_place_is_known_by_a_persons_word_or_near_where_the_truck_was_left(at, seed, left, known):
    """docs/plans/2026-12-27-start-check-hidden.md: within 1 m and 20 degrees, rolled or not."""
    got = {"status": "found", "pose": at, "seed": seed}
    assert sp.known(got, None if left is None else place(left)) is known
    assert not sp.known({**got, "status": "choose"}, place(at))
