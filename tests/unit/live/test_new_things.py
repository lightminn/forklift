"""docs/plans/2026-12-30-farther-from-the-new.md: what is on no map is stopped before from 45 cm, a thing that stays is passed."""
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.control.drive_permission import Check, StoppingModel
from forklift_core.live import new_things
from forklift_core.live.new_things import NewThings
from forklift_core.planning.grid_collision import OccupancyGrid

R = 0.05
STOP = StoppingModel(latency_s=0.3, decel_mps2=0.25, margin_m=0.05)


def hall():
    taken = np.zeros((200, 100), dtype=bool)
    taken[180, :] = True  # a wall 9 m along x
    return OccupancyGrid(0.0, 0.0, R, taken)


def before(x, left, *, blocked="occupied", y=2.5, driven=0.0):
    """The permission's state with something at (x, y), its way free for ``left`` from the truck on."""
    way = Check(left + driven, blocked, 0.0, blocked is None, ((int(x / R), int(y / R)),) if blocked else ())
    return SimpleNamespace(snapshot=SimpleNamespace(origin_x_m=0.0, origin_y_m=0.0, resolution_m=R), path_check=way,
                           last_estop=Check(left, None, 0.0, True), last_answer={"branch": "path", "value": 0.1},
                           config=SimpleNamespace(stopping=STOP), _driven_since_m=driven)


def asked(things, t, x, left, at=0.0, **kw):
    """``at``: how far the truck has driven."""
    p = before(x, left, **kw)
    return things.speed(t, p, STOP.speed_for(left), "ok", (at, 0.0, 0.0))


def test_something_new_is_stopped_before_sooner_by_so_much():
    things = NewThings(hall())
    for left in (0.24, 0.26):  # 22 cm sooner than the 5 of the margin
        assert STOP.speed_for(left) > 0.0 and asked(things, 0.0, 4.0, left) == (0.0, "occupied")
    v, why = asked(things, 0.0, 4.0, 1.0, driven=0.4)
    assert v == pytest.approx(STOP.speed_for(1.0 - 0.22)) and why == "ok"


@pytest.mark.parametrize("left", [0.271, 0.275, 0.28])
def test_a_speed_the_wheels_cannot_tell_from_standing_is_a_stand_before_it(left):
    """0.016 m/s was allowed at a stand whose encoders may say 0.021: held as a motion over it, not as something on the way, which ends an
    approach after 5 s (Codex)."""
    assert 0.0 < STOP.speed_for(left - 0.22) < 0.03 and asked(NewThings(hall()), 0.0, 4.0, left) == (0.0, "occupied")


def test_the_map_s_corrections_at_a_stand_do_not_begin_the_ten_seconds_anew():
    """Codex: 3.2 cm to and fro every 9 s held it for ever."""
    things, wheels = NewThings(hall()), (0.0, 0.0, 0.0)
    things.place = lambda: wheels
    for k in range(101):
        asked(things, 0.1 * k, 4.0, 0.2, at=0.032 * ((k // 40) % 2))
    assert asked(things, 10.1, 4.0, 0.2)[0] == STOP.speed_for(0.2)


@pytest.mark.parametrize("bad", ["first_answer", "file"])
def test_what_goes_wrong_here_leaves_the_permission_s_own_answer(bad):
    class File:
        def exists(self):
            raise OSError("input/output error")

    things, p = NewThings(hall(), off_file=File() if bad == "file" else None), before(4.0, 0.2)
    if bad == "first_answer":
        del p.last_estop
    for k in range(3):
        assert things.speed(0.1 * k, p, 0.05, "ok", (0.0, 0.0, 0.0)) == (0.05, "ok")
    assert [r["what"] for r in things.rows] == ["error"]


@pytest.mark.parametrize("x", [9.0, 8.7])
def test_a_wall_of_the_map_is_as_before(x):
    assert asked(NewThings(hall()), 0.0, x, 0.2) == (STOP.speed_for(0.2), "ok")


@pytest.mark.parametrize("blocked", [None, "unknown", "edge"])
def test_nothing_is_asked_where_nothing_stands(blocked):
    assert asked(NewThings(hall()), 0.0, 4.0, 0.2, blocked=blocked) == (STOP.speed_for(0.2), "ok")


def test_a_chair_is_passed_after_ten_seconds_of_standing_and_from_then_on():
    things = NewThings(hall())
    assert all(asked(things, 0.1 * k, 4.0, 0.2)[0] == 0.0 for k in range(100))
    assert asked(things, 10.0, 4.0, 0.2)[0] == STOP.speed_for(0.2)
    assert asked(things, 11.0, 4.1, 0.1)[0] == STOP.speed_for(0.1)  # nearer to it: another of its cells
    assert [r["what"] for r in things.rows] == ["stands", "goes_on"]


@pytest.mark.parametrize("stood_s", [2.0, 30.0])
def test_a_chair_gone_up_to_as_near_as_before_is_still_that_chair(stood_s):
    """Stood before by the permission's own stop meanwhile: in the mock it was forgotten after 5 s and the ten began anew, eight times."""
    things = NewThings(hall())
    for k in range(101):
        asked(things, 0.1 * k, 4.0, 0.2)
    for k in range(int(10 * stood_s)):
        assert asked(things, 10.1 + 0.1 * k, 4.0, 0.04)[0] == 0.0
    assert asked(things, 10.1 + stood_s, 4.0, 0.2)[0] == STOP.speed_for(0.2)
    assert [r["what"] for r in things.rows] == ["stands", "goes_on"]


def test_the_permission_s_own_stand_counts():
    things = NewThings(hall())
    for k in range(101):  # put down right before the truck
        assert asked(things, 0.1 * k, 4.0, 0.04)[0] == 0.0
    assert asked(things, 10.1, 4.0, 0.2)[0] == STOP.speed_for(0.2)


def test_the_time_it_was_seen_from_afar_does_not_count():
    things = NewThings(hall())
    for k in range(200):
        assert asked(things, 0.1 * k, 4.0, 3.0 - 0.01 * k, at=0.01 * k)[0] > 0.0
    assert asked(things, 20.0, 4.0, 0.2, at=2.8)[0] == 0.0


def test_somebody_who_walks_is_not_taken_for_a_chair():
    things = NewThings(hall())
    for k in range(300):  # 5 cm/s across the way for 30 s, seen all the while
        assert asked(things, 0.1 * k, 4.0, 0.2, y=1.0 + 0.1 * k * 0.1)[0] == 0.0, k


@pytest.mark.parametrize("gap_s, again", [(0.1, False), (4.0, False), (6.0, True)])
def test_a_gap_in_what_is_seen(gap_s, again):
    """One scan or four seconds without it: still the same; longer: it went, the next one is new."""
    things = NewThings(hall())
    for k in range(80):
        asked(things, 0.1 * k, 4.0, 0.2)
    t = 7.9 + gap_s
    asked(things, t, 4.0, 0.2)
    assert (asked(things, max(t, 10.0), 4.0, 0.2)[0] == 0.0) == again


@pytest.mark.parametrize("left", [0.28, 0.285])
def test_a_stand_at_whatever_speed_is_allowed_counts(left):
    """The wheels stay at rest below some speed (Codex): the ten seconds are the truck's stand's, not those of an allowed 0."""
    things, slow = NewThings(hall()), STOP.speed_for(left - 0.22)
    slow = slow if slow >= 0.03 else 0.0  # 0 and 3.9 cm/s
    assert all(asked(things, 0.1 * k, 4.0, left)[0] == slow for k in range(100))
    assert asked(things, 10.0, 4.0, left)[0] == STOP.speed_for(left)


def test_two_chairs_blocking_by_turns_do_not_hold_it_for_ever():
    """Whichever is the first cell in the way: six seconds the one, six the other (Codex)."""
    things = NewThings(hall())
    went = [asked(things, 0.1 * k, 4.0, 0.2, y=2.2 if (k // 60) % 2 else 2.9)[0] > 0.0 for k in range(240)]
    assert not any(went[:100]) and all(went[160:])


def test_nothing_is_asked_while_the_forks_go_in():
    """Five seconds of a stop end an insert; its way is the pallet's own, at 0.06 m/s, and stops 22 cm before a person as ever."""
    things = NewThings(hall(), asks=lambda: False)
    assert asked(things, 0.0, 4.0, 0.2) == (STOP.speed_for(0.2), "ok")


def test_the_file_turns_it_off(tmp_path):
    f = tmp_path / "near_the_new"
    things = NewThings(hall(), off_file=f)
    assert asked(things, 0.0, 4.0, 0.2)[0] == 0.0
    f.write_text("")
    assert asked(things, 1.0, 4.0, 0.2)[0] == STOP.speed_for(0.2)


def test_off_the_map_and_a_map_without_a_wall():
    assert asked(NewThings(hall()), 0.0, 40.0, 0.2)[0] == STOP.speed_for(0.2)
    assert asked(NewThings(OccupancyGrid(0.0, 0.0, R, np.zeros((200, 100), dtype=bool))), 0.0, 4.0, 0.2)[0] == 0.0



def test_the_layer_asks_it_of_the_permission_s_answer(monkeypatch):
    from test_real_layer import ask, layer, wall

    lay = layer()
    lay.add_scan(wall(1.0), 1.0)
    ask(lay, 1.1)
    lay.worker.step()
    assert lay.install_ready(1.15) == 1
    monkeypatch.setattr(lay.permission, "allowed_speed", lambda *a, **kw: (0.1, "ok"))
    kw = dict(current_pose=(0.0, 0.0, 0.0), curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=0.2)
    assert lay.limit(1.16, **kw) == (0.1, "ok")
    lay.new_things = NewThings(hall())
    monkeypatch.setattr(lay.new_things, "speed", lambda now, perm, v, why, pose: (v / 2, f"{why}, {perm is lay.permission}"))
    lay.new_things.rows.append({"t": "new_thing"})
    assert lay.limit(1.16, **kw) == (0.05, "ok, True")
    assert lay.limit(1.16, stop_arc_only=True, **kw) == (0.1, "ok")  # whether what is there can be stopped before at all
    assert lay.take_compute_rows()[-1] == {"t": "new_thing"} and {"t": "new_thing"} not in lay.take_compute_rows()


@pytest.mark.parametrize("cells", [1.0, 9.0, 4.5])
def test_the_cells_near_the_maps_own_are_the_distances_without_scipy(cells):
    from scipy.ndimage import distance_transform_edt

    taken = np.random.default_rng(3).random((70, 45)) < 0.004
    taken[0, 0] = taken[69, 44] = True
    assert np.array_equal(new_things._within(taken, cells), distance_transform_edt(~taken) <= cells + 1e-6)  # noqa: SLF001
    assert not new_things._within(np.zeros((5, 5), dtype=bool), cells).any()  # noqa: SLF001
