"""Plan 2026-12-22-pallet-align-insert D2-D7: the pose out of a look, what to do next, the watches in and back out."""

import math

import numpy as np
import pytest

from forklift_core.planning.geometry import (
    Bounds,
    Footprint,
    FootprintCollisionChecker,
    Rectangle,
)
from forklift_core.survey import pallet_align as pa

S = pa.Shape()
FP = Footprint(1.29, 0.17, 0.36)


def at(tip, y=0.0, deg=0.0):
    """The axle's pose with the tips' mean ``tip`` before the face, ``y`` and the turn at the axle."""
    w = math.radians(deg)
    return -tip - S.axle_tip * math.cos(w), y, w


def test_the_pose_out_of_a_look_puts_the_face_back_where_it_was_seen():
    face, rear = (1.45, 0.06, math.radians(4.0)), -0.3
    x, y, w = pa.from_face(face, rear)
    # the face's centre seen from the axle, turned back
    c, s = math.cos(w), math.sin(w)
    assert (-x * c - y * s + rear, x * s - y * c, -w) == pytest.approx(face)


def test_the_gap_is_the_look_tools_own():
    from tools.hwday import pallet_look as pl

    s = pl.setup()
    shape = pa.Shape(axle_tip=s["axle_to_tip"], axle_lens=s["lens_x"] + s["rear_x"], insert=s["insert_m"], side_room=s["fit"].m_eff_m)
    from forklift_core.live import fork_trial as ft
    for face in ((1.4, 0.01, 0.02), (1.3, -0.015, -0.01), (1.5, 0.0, 0.05)):
        want = ft.insert_gap_m(s["fit"], offset_m=-face[1] / math.cos(face[2]), yaw_rad=face[2], depth_m=s["insert_m"])
        assert shape.way_in_gap(pa.from_face(face, -s["rear_x"])) == pytest.approx(want, abs=5e-4)
    assert shape.axle_tip == pytest.approx(S.axle_tip, abs=0.01) and shape.side_room == pytest.approx(S.side_room, abs=0.002)
    assert shape.axle_lens == pytest.approx(S.axle_lens, abs=0.01) and shape.insert == pytest.approx(S.insert, abs=0.001)


def test_the_pose_is_carried_by_the_two_wheels():
    p = (-2.0, 0.1, 0.0)
    for _ in range(100):
        p = pa.carried(p, 0.0095, 0.0105, 0.30)  # 1 m on a bend of 1/3 per metre
    assert p[2] == pytest.approx(1 / 3) and p[0] == pytest.approx(-2.0 + 3 * math.sin(1 / 3), abs=1e-4)
    assert p[1] == pytest.approx(0.1 + 3 * (1 - math.cos(1 / 3)), abs=1e-4)
    assert pa.carried((0.0, 0.0, 0.0), -0.1, -0.1, 0.30)[0] == pytest.approx(-0.1)


def test_a_sure_look_square_before_the_face_goes_in_by_the_near_stand():
    loop = pa.Loop()
    assert loop.looked(True, at(0.28), True) == ("in", pa.NEAR_TIP_M)
    assert loop.went_in("arrived", at(0.13), pa.NEAR_TIP_M) == ("look",)
    assert loop.looked(True, at(0.13), True) == ("in", -S.insert)
    assert loop.went_in("arrived", at(-0.27), -S.insert) == ("end", "in")
    assert pa.Loop().went_in("wheels", at(-0.1), -S.insert) == ("end", "short:wheels")


@pytest.mark.parametrize("p,sure", [(at(0.28), False), (at(0.45), True), (at(0.28, y=0.036), True), (at(0.13, y=0.034), True)])
def test_a_rough_far_or_narrow_look_goes_to_the_stand_first(p, sure):
    assert pa.Loop().looked(True, p, sure) == ("drive",)


def test_the_near_stand_asks_for_more_room_than_the_start():
    assert pa.Loop().looked(True, at(0.28, y=0.034), True)[0] == "in"  # 11 mm
    assert pa.Loop().looked(True, at(0.13, y=0.034), True)[0] == "drive"


def test_not_read_goes_nearer_twice_and_then_to_the_person():
    far, loop = at(1.2), pa.Loop()
    assert [loop.looked(False, far, False) for _ in range(5)] == [("look",), ("shift", 0.3), ("look",), ("shift", 0.3), ("end", "not_read")]
    loop = pa.Loop()
    loop.looked(True, at(0.28, y=0.1), True)
    assert [loop.looked(False, at(0.13), True) for _ in range(2)] == [("look",), ("shift", -0.3)]  # near: back


def test_from_farther_off_than_it_is_read_it_goes_on_without_counting_a_miss():
    """The mock of 2026-12-23: a leg backwards broken off at 2.16 m, five looks there and on the way, and the end at 1.63 m."""
    p, loop, did = at(2.16 - 0.331), pa.Loop(), []
    while (do := loop.looked(False, p, False))[0] == "shift":
        did.append(round(do[1], 2))
        p = (p[0] + do[1], 0.0, 0.0)
    assert did == [0.6] and 1.4 < S.lens(p) < 1.75 and loop.missed == 1


def test_a_truck_that_does_not_get_nearer_is_not_sent_on_for_ever():
    loop, p, did = pa.Loop(), (-(1.9 + pa.BUNDLED.axle_lens), 0.0, 0.0), []
    while (do := loop.looked(False, p, False))[0] != "end" and len(did) < 60:
        did.append(do)
    assert do == ("end", "not_read") and len(did) == 6


def test_a_place_only_assumed_is_never_driven_on_by():
    """Forks at or in the pallet with nothing kept of it: two unread looks took it 0.3 m on, into the pallet."""
    loop = pa.Loop(assumed=True)
    assert [loop.looked(False, at(1.2), False) for _ in range(5)] == [("look",), ("shift", -0.3), ("look",), ("shift", -0.3), ("end", "not_read")]
    loop = pa.Loop(assumed=True)
    loop.looked(True, at(1.2), False)
    assert [loop.looked(False, at(1.2), False) for _ in range(2)][1] == ("shift", 0.3)  # read once: known


def test_drives_and_ways_in_left_are_counted():
    loop = pa.Loop()
    assert [loop.looked(True, at(0.6), True)[0] for _ in range(pa.ROUNDS + 1)] == ["drive"] * pa.ROUNDS + ["end"]
    loop = pa.Loop()
    ends = []
    for _ in range(pa.ROUNDS + 1):
        assert loop.went_in("closing", at(-0.1), -S.insert) == ("back",)
        ends.append(loop.backed(True))
    assert ends == [("look",)] * pa.ROUNDS + [("end", "rounds")]
    assert pa.Loop().backed(False) == ("end", "person") and pa.Loop().drove("short") == ("look",)
    loop = pa.Loop()
    assert [loop.went_in("play", at(0.28), 0.13) for _ in range(pa.ROUNDS + 1)] == [("look",)] * pa.ROUNDS + [("end", "play")]
    loop = pa.Loop()
    assert [loop.drove("no_path:timeout") for _ in range(3)] == [("shift", -0.3)] * 2 + [("end", "no_path:timeout")]


@pytest.mark.parametrize("how", ["over", "steer", "wheels"])
def test_forks_in_as_deep_as_they_were_to_go_are_in_whatever_ended_the_leg(how):
    loop = pa.Loop()
    assert loop.went_in(how, at(-0.26), -S.insert) == ("end", "in") and loop.went_in(how, at(-0.221), -S.insert) == ("end", "in")
    assert loop.went_in(how, at(-0.10), -S.insert) == (("end", "short:wheels") if how == "wheels" else ("back",))


def test_a_rough_look_at_its_own_stand_goes_a_little_nearer_and_no_nearer_than_the_sure_ones():
    assert pa.Loop().looked(True, at(0.37), False) == ("shift", pytest.approx(0.09)) and pa.Loop().looked(True, at(0.27), False) == ("drive",)
    assert pa.Loop().looked(True, at(0.38, y=0.06), False) == ("drive",)
    assert pa.Loop().looked(True, at(0.38), True) == ("in", pa.NEAR_TIP_M)  # sure from there: no drive between


def test_the_face_out_of_a_pose_is_the_pose_out_of_the_face_backwards():
    face = (1.45, 0.06, math.radians(24.0))
    assert pa.to_face(pa.from_face(face, -0.3), -0.3) == pytest.approx(face)


def test_the_way_in_is_left_before_a_blade_is_there():
    watch, p, left = pa.WayIn(S), at(0.13), None
    for i in range(400):
        if watch.step(p, i * 0.001):
            left = p
            break
        p = pa.carried(p, 0.001 - 0.00001, 0.001 + 0.00001, 0.30)  # bending 0.07 per metre (2.5 deg of the wheel)
    assert left is not None and S.room(left) > pa.GAP_WATCH_M and watch.least >= S.room(left)
    straight = pa.WayIn(S)
    assert not any(straight.step(at(0.13 - i * 0.01), i * 0.01) for i in range(41))


def test_backing_out_on_a_bend_stands_while_there_is_room_left():
    def back(bend):
        p, watch = at(-0.10, y=0.01), pa.WayOut(S, S.room(at(-0.10, y=0.01)))
        for i in range(300):
            if watch.step(p, i * 0.001):
                return p
            p = pa.carried(p, -0.001 + bend, -0.001 - bend, 0.30)
        return None
    assert back(0.0) is None
    stood = max((back(b) for b in (0.0001, -0.0001)), key=lambda p: p is not None)
    assert stood is not None and S.room(stood) > 0.0


# the counts (mm) of the rear wheels on the truck's way out of 2026-12-29 22:03, off the pallet put down: the right one first by 6 mm
WHEELS_FIRST = [(0.7, 1.0), (0.9, 6.9), (4.1, 11.1), (9.9, 16.7), (17.2, 24.2), (29.6, 37.5), (41.8, 48.5), (51.9, 58.9), (64.2, 71.2),
                (74.8, 81.1), (91.4, 97.9), (101.4, 107.8), (113.7, 119.6), (126.6, 132.5), (137.7, 145.0), (146.9, 154.2), (156.7, 163.0)]


def test_wheels_that_begin_unevenly_do_not_stand_a_way_out_with_centimetres_left():
    """It stood with 27 mm beside the blades: the 0.7 deg of the first centimetre reckoned on as a turn that went on, 21 mm were
    to be left 5 cm on, 20 less than it had begun with. The person's only answer was to let it go on, and it came out."""
    shape, p0 = pa.BUNDLED, (-1.0130, -0.0062, 0.0031)
    watch = pa.WayOut(shape, shape.room(p0))
    for left, right in WHEELS_FIRST:
        p = pa.carried(p0, -left / 1000, -right / 1000, 0.53)
        assert not watch.step(p, (left + right) / 2000), (left, shape.room(p))
        assert shape.room(p) > 0.020


# ... and of 2026-12-30 21:54, off the pallet put down again: the right one first by 9 mm, at 3 cm it was made to stand
WHEELS_FIRST_AGAIN = [(0.7, 0.1), (3.5, 5.0), (9.2, 16.9), (16.0, 24.8), (26.4, 35.3), (34.8, 44.0)]


@pytest.mark.parametrize("room", [0.0256, 0.045])
def test_a_wheel_that_takes_up_its_play_first_does_not_turn_the_blades(room):
    """The steering stood 1.7 deg off straight: 4 cm turn the truck by 0.1 deg, the counts said 1.0, and of the room beside the blades
    5 mm were reckoned left. A person had it go on, and it came straight out."""
    shape = pa.BUNDLED
    y = shape.side_room - room
    p0 = (-(shape.axle_tip - 0.26), y, 0.0)
    watch, p, last = pa.WayOut(shape, shape.room(p0)), p0, (0.0, 0.0)
    on = [(a, a + 9.0) for a in range(45, 260, 10)]
    for left, right in [(0.0, 0.0), *WHEELS_FIRST_AGAIN, *on]:
        p = pa.carried(p, (last[0] - left) / 1000, (last[1] - right) / 1000, 0.53)
        last, rolled = (left, right), (left + right) / 2000
        p = watch.held(p, rolled)
        assert not watch.step(p, rolled), (left, shape.room(p))
        assert (shape.room(p) or room) > room - 0.004, (left, shape.room(p))
    assert abs(math.degrees(p[2])) < 0.3


def way_out(watch, p0, bend, stop, play=0.0, step=0.015, held=True):
    """A truck that turns by ``bend`` all the way, the watch told it by the counts alone, one wheel ahead of them by ``play`` first.
    -> (where it was called to stand, the least room there truly was until it stood)."""
    true = said = p0
    called, least, last = None, 9.0, (0.0, 0.0)
    watch.step(watch.held(p0, 0.0), 0.0)
    for i in range(1, 400):
        true = pa._on(true, -0.001, -bend)
        room = S.room(true)
        if room is None or called is not None and i * 0.001 > called + stop:
            return called, least
        least = min(least, room)
        if i % round(step * 1000) == 0 and called is None:
            now = (i * 0.001 * (1 + bend * 0.265) + min(play, i * 0.001), i * 0.001 * (1 - bend * 0.265))
            said = pa.carried(said, last[0] - now[0], last[1] - now[1], 0.53)
            last, rolled = now, sum(now) / 2
            said = watch.held(said, rolled) if held else said
            called = rolled if watch.step(said, rolled) else None
    return called, least


@pytest.mark.parametrize("deep, room, stop", [(0.20, 0.010, 0.055), (0.26, 0.0043, 0.037), (0.26, 0.008, 0.055), (0.20, 0.006, 0.037),
                                              (0.275, 0.015, 0.055)])
@pytest.mark.parametrize("bend", [-0.05, -0.04, -0.03, 0.03, 0.04, 0.05])
def test_a_truck_that_truly_turns_is_stood_where_it_was_without_the_play(deep, room, stop, bend):
    """18 ways out of the records turned by 0.037 /m at most. The pose the watch reckons with and the truck's own are two here."""
    y = next(v / 10000 for v in range(450) if (S.room(at(-deep, y=v / 10000)) or 9.0) <= room)
    p0 = at(-deep, y=y)
    before = way_out(pa.WayOut(S, S.room(p0)), p0, bend, stop, held=False)
    assert way_out(pa.WayOut(S, S.room(p0)), p0, bend, stop) == before


@pytest.mark.parametrize("bend", [-0.065, 0.065])
def test_a_turn_the_steering_does_not_explain_is_followed_once_the_play_is_past(bend):
    p0 = at(-0.275)
    watch = pa.WayOut(S, S.room(p0))
    said = watch.held(p0, 0.0)
    for i in range(1, 21):
        said = watch.held(pa._on(said, -0.01, -bend), i * 0.01)
        assert abs(said[2] - p0[2]) >= 0.04 * i * 0.01 - 1e-9
    assert said[2] - p0[2] == pytest.approx(bend * 0.2, abs=1e-6)


@pytest.mark.parametrize("bend", [0.0, 0.037, -0.037])
@pytest.mark.parametrize("play", [(2, 2, 1, 0), (-2, -2, -1, 0), (4, 6, 3, 0), (-4, -6, -3, 0)])
def test_play_that_comes_back_is_no_turn_the_other_way(bend, play):
    """Codex q106: one wheel ahead by 2 mm for 2 cm and then not; at 8 cm the blades were reckoned turned the other way than they were."""
    p0 = at(-0.26)
    watch, said, last = pa.WayOut(S, S.room(p0)), p0, (0.0, 0.0)
    watch.held(p0, 0.0)
    for i in range(1, 21):
        d, ahead = i * 0.01, play[i - 1] / 1000 if i <= len(play) else 0.0
        now = (d * (1 + bend * 0.265) + ahead / 2, d * (1 - bend * 0.265) - ahead / 2)
        said, last = pa.carried(said, last[0] - now[0], last[1] - now[1], 0.53), now
        said = watch.held(said, d)
        if i >= len(play):
            assert said[2] - p0[2] == pytest.approx(bend * d, abs=1e-4), i


def test_a_way_out_gone_on_with_does_not_lose_the_turn_again():
    """Stood and gone on with, the watch is a new one: what the truck turns by is kept in both."""
    p, bend = at(-0.275), 0.04
    for _ in range(3):
        watch, p0 = pa.WayOut(S, S.room(p)), p
        p = watch.held(p, 0.0)
        for i in range(1, 30):
            p = watch.held(pa._on(p, -0.001, -bend), i * 0.001)
        assert p[2] - p0[2] == pytest.approx(bend * 0.029, abs=1e-6)


def test_a_way_out_on_a_bend_is_not_held_straight():
    watch, p = pa.WayOut(S, 0.02, 0.06), at(-0.20)
    watch.step(p, 0.0)
    q = pa._on(p, -0.01, 0.06)
    assert watch.held(q, 0.01) == q


@pytest.mark.parametrize("least", [0.012, 0.015, 0.020])
def test_backing_out_of_a_tight_way_in_stands_before_the_blades_would_touch(least):
    y = next(y / 10000 for y in range(450) if S.room(at(-0.10, y=y / 10000)) <= least)
    watch, i = pa.WayOut(S, least), 0
    assert not watch.step(at(-0.10, y=y), 0.0)
    while not watch.step(at(-0.10 + i * 1e-4, y=y + i * 1e-4), i * 1e-4):
        i += 1
    assert S.room(at(-0.10 + i * 1e-4, y=y + i * 1e-4)) > 0.0025


@pytest.mark.parametrize("deep", [0.03, 0.10, 0.21])
@pytest.mark.parametrize("least", [0.0015, 0.0041, 0.0046, 0.0059])
def test_a_way_in_left_with_little_room_is_backed_out_of_while_no_more_of_it_goes(deep, least):
    """Seven rounds of 2026-12-30 (mock): the way in was left with 4.1 to 5.9 mm beside the blades and the way out stood before its first
    millimetre, under the 6 mm it asked for, for a person with the forks in. Straight back the blades keep to their own line."""
    y = next(y / 10000 for y in range(450) if S.room(at(-deep, y=y / 10000)) <= least)
    p, watch = at(-deep, y=y), pa.WayOut(S, least)
    for i in range(300):
        assert not watch.step(p, i * 0.001), (i, S.room(p))
        p = pa._on(p, -0.001, 0.0)
    assert S.room(p) is None  # out


@pytest.mark.parametrize("least", [0.0041, 0.0059])
def test_little_room_that_goes_on_the_way_out_still_stands_it(least):
    y = next(y / 10000 for y in range(450) if S.room(at(-0.20, y=y / 10000)) <= least)
    p, watch, i = at(-0.20, y=y), pa.WayOut(S, least), 0
    while not watch.step(p, i * 0.001):
        p, i = (p[0] - 0.001, p[1] + 0.0001, p[2]), i + 1
        assert i < 100
    assert 0.0 < S.room(p) < least


@pytest.mark.parametrize("bend", [-0.02, 0.02])
def test_a_steered_way_in_left_with_little_room_is_a_persons(bend):
    """Out on the bend it came in by: not on the blades' own line, so nothing says that the room stays (20 of 16656 simulated rounds
    touched so, all with the camera's reads wrong on a way in steered by them)."""
    y = next(y / 10000 for y in range(450) if S.room(at(-0.20, y=y / 10000)) <= 0.0045)
    assert pa.WayOut(S, 0.0045, bend).step(at(-0.20, y=y), 0.0) and not pa.WayOut(S, 0.0045).step(at(-0.20, y=y), 0.0)


@pytest.mark.parametrize("least", [0.010, 0.012, 0.015, 0.020, 0.030, 0.040])
@pytest.mark.parametrize("bend", [-0.065, -0.04, 0.04, 0.065])
def test_backing_out_on_a_bend_it_cannot_know_yet_stops_clear_of_the_blades(least, bend):
    """The most the truck turned there in the records, the counts seen every 15 mm (their usual step), 5.5 cm more after the
    call (the longest stop): the blades have not touched by then, wherever the steps fall."""
    deep = -0.20 if least <= 0.020 else -0.275  # the more room, the deeper the bend shows
    y = next(y / 10000 for y in range(450) if S.room(at(deep, y=y / 10000)) <= least)
    for phase in range(0, 15, 2):
        p = at(deep, y=y)
        watch, called = pa.WayOut(S, S.room(p)), None
        for i in range(400):
            if called is None and i % 15 == phase and watch.step(p, i * 0.001):
                called = i
            room = S.room(p)
            assert room is None or room >= 0.0, (phase, i, called, room)
            if room is None or called is not None and i > called + 55:
                break
            p = pa._on(p, -0.001, -bend)


@pytest.mark.parametrize("first", [0, 1])
def test_one_wheel_taking_up_its_play_as_it_backs_out_is_no_closing_gap(first):
    """The truck of 12-22: one wheel counts up to 7 mm before the other does (0.8 deg), and then it rolls straight."""
    p, least = at(-0.10, y=0.0), S.room(at(-0.10))
    watch = pa.WayOut(S, least)
    lag = [(0.0, -0.001), (-0.001, 0.0)][first]
    for i in range(300):
        assert not watch.step(p, i * 0.001), (i, S.room(p))
        p = pa.carried(p, *(lag if i < 7 else (-0.001, -0.001)), 0.53)


@pytest.mark.parametrize("sure", [True, False])
def test_the_plan_ends_straight_before_the_face_and_clear_of_the_pallet(sure):
    got = pa.plan_to_stand((-(1.5 + S.axle_lens), 0.12, math.radians(6)), sure, Bounds(-4.2, 0.8, -1.5, 1.5), FP, 0.45)
    poses, dirs, _ = got
    assert poses[-1] == pytest.approx([-(pa.STAND_TIP_M + (0.0 if sure else pa.FAR_MORE_M) + S.axle_tip), 0.0, 0.0]) and dirs[-1] == 1
    assert abs(poses[-4:, 1:]).max() < 1e-9
    pad = 0.0 if sure else pa.FAR_PAD_M
    free = FootprintCollisionChecker([Rectangle(S.depth / 2, 0.0, S.depth + 2 * pad, S.width + 2 * pad, 0.0)], FP, Bounds(-9, 9, -9, 9))
    assert all(free.free(tuple(p)) for p in poses)


def test_no_plan_says_why():
    why = pa.plan_to_stand((-2.4, 0.0, 0.0), True, Bounds(-2.5, 0.8, -0.2, 0.2), FP, 0.45, plan_s=1.0)
    assert isinstance(why, str) and why.startswith("no_path")


def test_a_way_in_that_closed_on_its_stop_is_not_an_arrival():
    watch = pa.WayIn(S)
    for tip in (0.05, -0.10):
        watch.step(at(tip), 0.05 - tip)
    assert not watch.closed()
    watch.step(at(-0.12, y=S.side_room), 0.17)  # the blade at the side of its opening
    assert watch.closed()


def test_a_way_in_that_closed_is_not_gone_in_by_again_from_the_same_place():
    """The mock with the truck's wheels, 2026-12-29: 5 cm aside with 34 mm straight in by the look, it bent as it went, was left at
    7 mm and backed out, eight times over, and never once lined up."""
    aside, loop = at(0.142, y=0.008), pa.Loop(S)
    assert loop.looked(True, aside, True)[0] == "in"
    assert pa.Loop().went_in("closing", at(-0.25), -S.insert) == ("end", "in")  # as deep as it goes and nothing touched (the truck, 2026-12-29: 28 s for 2 cm)
    assert pa.Loop().went_in("stood", at(-0.25), -S.insert) == ("back",)  # a blade may touch
    assert loop.went_in("closing", at(-0.2), -S.insert) == ("back",) and loop.backed(True) == ("look",)
    assert loop.looked(True, aside, True) == ("drive",) and loop.drives == 1
    assert loop.drove("arrived") == ("look",) and loop.looked(True, aside, True)[0] == "in"  # lined up: as good as it gets
    # no room to line up there: in from where it stands
    loop.went_in("stood", at(-0.1), -S.insert)
    assert loop.looked(True, aside, True) == ("drive",) and loop.drove("no_path:x") == ("look",)
    assert loop.looked(True, aside, True)[0] == "in" and loop.no_paths == 0
    # a thing seen before the blades: looked at once more (pallet_go.py), no driving there first
    loop.went_in("stood", at(-0.1), -S.insert)
    assert loop.looked(True, aside, True, True)[0] == "in" and loop.looked(True, aside, True) == ("drive",) and loop.drove("arrived") == ("look",)
    # read clearly nearer to the middle than it was: no line-up needed
    loop.went_in("closing", at(-0.2), -S.insert)
    assert loop.looked(True, at(0.142, y=0.002), True)[0] == "in"
    # and once the drives are used up it still goes in
    loop.drives = loop.rounds
    loop.went_in("closing", at(-0.2), -S.insert)
    assert loop.looked(True, aside, True)[0] == "in"
    # the steering that jumped says nothing of the place
    loop.drives = 0
    loop.went_in("steer", at(-0.2), -S.insert)
    assert loop.looked(True, aside, True)[0] == "in"


def test_backing_out_with_nothing_to_compare_with_is_the_persons():
    assert pa.WayOut(S, None).step(at(-0.10), 0.0)  # the blades in
    assert not pa.WayOut(S, None).step(at(0.10), 0.0)  # not in: nothing to touch


def test_the_gate_holds_again_once_the_steering_is_set():
    loop = pa.Loop(S)
    assert loop.still_go(at(0.28), 0.13) and loop.still_go(at(0.13), -0.275)
    near = next(at(0.13, y=y / 1000) for y in range(100) if pa.GAP_GO_M < S.way_in_gap(at(0.13, y=y / 1000)) < pa.GAP_NEAR_M)
    assert not loop.still_go(near, -0.275)
    back = at(pa.NEAR_TIP_M + pa.NEAR_BAND_M + 0.002, y=near[1])  # rolled back out of the near stand's band by 2 mm
    assert loop.still_go(back, 0.13) and not loop.still_go(back, -0.275)
    assert loop.went_in("moved", near, -0.275) == ("look",) and loop.outs == 1


def test_a_rough_look_goes_straight_on_to_where_it_is_read_surely():
    """The truck of 2026-12-23: a drive on a rough read from 1.5 m ended 6-12 cm aside, and a second one followed in all four rounds."""
    loop = pa.Loop(S)
    far = at(1.16, y=-0.08, deg=5.0)
    how, m = loop.looked(True, far, False)
    assert how == "shift" and S.lens(far) - m == pytest.approx(pa.SURE_TO_M) and loop.drives == 0
    assert loop.looked(True, at(0.60), False)[0] == "shift" and loop.looked(True, at(0.60), False) == ("drive",)  # twice at most
    for p in (at(1.16, y=0.45), at(1.16, deg=20.0), at(0.39, y=0.06)):  # out of the lens's sight from there; near enough already
        assert pa.Loop(S).looked(True, p, False) == ("drive",)
    assert pa.Loop(S).looked(True, far, True) == ("drive",)
    assert pa.Loop(S).looked(True, far, False, blocked=True) == ("drive",)  # a thing before the forks: planned, not straight at it


def test_never_read_from_where_the_map_drive_ends_it_looks_from_farther_off_first():
    """0.53 m aside with the lens 1.02 m off the pallet is out of the picture: nearer it only goes farther out."""
    loop = pa.Loop(S)
    p = at(1.023 - (S.axle_tip - S.axle_lens), y=0.53)
    assert loop.looked(False, p, False) == ("look",) and loop.looked(False, p, False) == ("shift", -pa.BACK_M)


def test_the_drive_to_line_up_is_faster_until_the_tips_are_near():
    straight = np.column_stack((np.linspace(-3.0, -1.44, 40), np.zeros((40, 2))))
    seen = {}
    for way in (1, -1):
        go = pa.Follow(straight[::way], np.full(40, way), np.zeros(40), 0.35, lambda k: 0.0, speed=pa.FAST_MPS, accel=0.10, tip=S.tip)
        p, v, seen[way] = tuple(straight[::way][0]), 0.0, []
        for _ in range(2000):
            how, want, _ = go.step(p, v, 0.0, False, 0.05)
            if how is not None:
                break
            v += max(-0.005, min(0.005, want - v))
            p = (p[0] + v * 0.05, 0.0, 0.0)
            seen[way].append((S.tip(p), abs(v)))
        assert how == "arrived"
        assert max(v for _, v in seen[way]) == pytest.approx(pa.FAST_MPS, abs=0.01)
        assert max(v for t, v in seen[way] if t < pa.SLOW_TIP_M - 0.01) < pa.V_MPS + 0.01


def test_the_path_is_followed_to_its_end():
    poses, dirs, ks = pa.plan_to_stand(at(1.0, y=0.10), True, Bounds(-4.2, 1.0, -1.5, 1.5), FP, 0.35, S)
    go, p, v, q, dt = pa.Follow(poses, dirs, ks, 0.35, lambda k: math.atan(0.66 * k)), tuple(poses[0]), 0.0, 0.0, 0.05
    for _ in range(4000):
        how, v, q = go.step(p, v, q, False, dt)
        if how is not None:
            break
        p = pa._on(p, v * dt, math.tan(q) / 0.66)
    assert how == "arrived"
    assert p[:2] == pytest.approx(tuple(poses[-1][:2]), abs=0.03) and p[2] == pytest.approx(poses[-1][2], abs=math.radians(1.5))


def test_the_line_up_goes_round_a_platform_and_off_one_it_stands_at():
    b, start = Bounds(-4.2, 0.8, -1.5, 1.5), (-(1.7 + S.axle_lens), 0.5, 0.0)
    beside = Rectangle(-3.3, 0.45, 0.4, 0.3, 0.0)  # where the way without it backs to
    without = pa.plan_to_stand(start, True, b, FP, 0.45)
    got = pa.plan_to_stand(start, True, b, FP, 0.45, others=[beside])
    free = FootprintCollisionChecker([beside], FP, Bounds(-9, 9, -9, 9))
    assert not all(free.free(tuple(p)) for p in without[0]) and all(free.free(tuple(p)) for p in got[0])
    ahead = (start[0], 0.0, 0.0)
    at = Rectangle(start[0] - FP.rear_m - 0.20, 0.0, 0.4, 0.6, 0.0)  # it stands with its back to it
    assert not FootprintCollisionChecker([at], FP, Bounds(-9, 9, -9, 9)).free(ahead, 0.08)
    assert not isinstance(pa.plan_to_stand(ahead, True, b, FP, 0.45, others=[at]), str)


@pytest.mark.parametrize("m", [-0.30, 0.60])
@pytest.mark.parametrize("gap", [None, 1.0, 0.20, 0.02, -0.10])
def test_the_way_straight_on_or_back_ends_before_a_platform(gap, m):
    """However thin it is, and one the truck stands on already is gone no farther onto; away from it is free."""
    p, way, far = (-2.0, 0.1, 0.0), math.copysign(1.0, m), Bounds(-9, 9, -9, 9)
    for deep in (0.10, 0.60):
        edge = (p[0] + FP.front_m if m > 0 else p[0] - FP.rear_m) + way * (gap or 0.0)
        others = [] if gap is None else [Rectangle(edge + way * deep / 2, 0.1, deep, 0.8, 0.0)]
        room = abs(m) if gap is None else min(abs(m), max(0.0, gap - pa.STRAIGHT_CLEAR_M))
        if gap is not None and gap < 0.0 and deep < 0.2:
            continue  # it stands over the whole of it
        assert pa.straight_room(p, m, others, FP) == pytest.approx(room, abs=0.021)
        if gap is not None and gap > 0.0:
            assert pa.straight_room(p, -m, others, FP) == pytest.approx(abs(m))
            on = way * pa.straight_room(p, m, others, FP)
            assert FootprintCollisionChecker(others, FP, far).free((p[0] + on, p[1], 0.0))


def test_only_what_the_truck_stands_on_is_left_out_of_a_platform():
    p, big = (0.0, 0.0, 0.3), Rectangle(-FP.rear_m - 0.8, 0.0, 2.0, 3.0, 0.2)
    left = pa.clear_of(p, [big], FP, 0.08)
    assert FootprintCollisionChecker(left, FP, Bounds(-9, 9, -9, 9)).free(p, 0.08)
    assert 0.0 < 6.0 - sum(o.length_m * o.width_m for o in left) < 1.2 and 2 <= len(left) <= 4


def test_the_straight_end_of_the_line_up_keeps_off_a_platform_too():
    """The last 0.8 m are none of the planner's (Codex, 2026-12-24): a small platform beside the blades there."""
    b, start = Bounds(-5.2, 0.8, -1.5, 1.5), (-(3.0 + S.axle_lens), 0.0, 0.0)
    stand = -(pa.STAND_TIP_M + S.axle_tip)
    o = Rectangle(stand - FP.rear_m - 0.25, FP.half_width_m, 0.10, 0.10, 0.0)  # beside where it stands before the last 0.4 m
    free = FootprintCollisionChecker([o], FP, Bounds(-9, 9, -9, 9))
    assert not all(free.free(tuple(p)) for p in pa.plan_to_stand(start, True, b, FP, 0.45)[0])
    got = pa.plan_to_stand(start, True, b, FP, 0.45, others=[o])
    assert isinstance(got, str) or all(free.free(tuple(p)) for p in got[0])


def test_the_cameras_place_is_the_middle_of_its_reads_carried_on_by_the_wheels():
    sight = pa.Sight(pa.BUNDLED.axle_tip)
    for y in (0.010, 0.012):
        sight.took((-1.5, y, 0.0))
    assert sight.pose is None
    sight.took((-1.5, 0.150, 0.1))  # one read far off moves it by nothing
    assert sight.pose == pytest.approx((-1.5, 0.012, 0.0))
    sight.rolled((0.0, 0.0, 0.0), (0.10, 0.0, 0.02))
    assert sight.pose[0] == pytest.approx(-1.40) and sight.pose[2] == pytest.approx(0.02)


@pytest.mark.parametrize("wrong", [2, 3])
def test_wrong_reads_in_a_row_leave_it_with_the_ones_before_them(wrong):
    sight = pa.Sight(1.29)
    for _ in range(4):
        sight.took((-1.5, 0.010, 0.0))
    for _ in range(wrong):
        sight.took((-1.5, 0.050, 0.1))
        assert sight.pose == pytest.approx((-1.5, 0.010, 0.0))


@pytest.mark.parametrize("y, yaw", [(0.015, 0.0), (-0.010, 0.01), (0.0, -0.02)])
def test_the_bend_ends_with_the_tips_in_the_middle(y, yaw):
    shape, p = pa.BUNDLED, (-(0.13 + pa.BUNDLED.axle_tip), y, yaw)
    x1 = shape.insert - shape.axle_tip
    k = pa.bend_in(shape, p, x1, 5.0)
    q = p
    while q[0] < x1:
        q = pa._on(q, 0.001, k)
    assert abs(q[1] + shape.axle_tip * math.sin(q[2])) < 0.0015
    assert pa.room_in(shape, p, x1, k) > pa.room_in(shape, p, x1, 0.0)
    assert abs(pa.bend_in(shape, p, x1, 0.01)) <= 0.01


def test_a_steered_way_in_is_backed_out_of_on_the_bend_it_came_in_by():
    shape, k = pa.BUNDLED, 0.2
    p, way = (-shape.axle_tip - 0.05, 0.0, 0.0), pa.WayIn(pa.BUNDLED, None)
    for n in range(16):
        way.step(p, 0.01 * n)
        p = pa._on(p, 0.01, k if n >= 5 else -k)  # the other way round before the face
    assert way.bend() == pytest.approx(k, abs=1e-6)
    assert pa.WayIn(shape).bend() == 0.0  # never in
    # 7 mm of room, the truck beside the middle: the last correction's bend would take the tips to the wall as it backs
    at = (0.10 - shape.axle_tip, 0.038, 0.0)
    assert not pa.WayOut(shape, 0.007).step(at, 0.0) and pa.WayOut(shape, 0.007, -0.2).step(at, 0.0)
    assert not pa.WayOut(shape, 0.007, 0.2).step(at, 0.0)


def test_a_wrong_read_does_not_put_the_tips_where_two_good_ones_do_not():
    """Two reads with the tips in the middle, the pallet turned a degree either way, and one 46 mm off (Codex): the middles of
    the axle's side and of the heading, each for itself, were the wrong one's."""
    tip, sight = 1.29, pa.Sight(1.29)
    for y, yaw in ((0.024, -0.0186), (-0.024, 0.0186), (0.023, 0.0180)):
        sight.took((-1.4, y, yaw))
    _, y, yaw = sight.pose
    assert abs(y + tip * math.sin(yaw)) < 0.001


def deck_read(p, wrong_deg=0.0, aside=0.0, rear=-0.34):
    """The face as the camera has it with the axle at ``p``: the middle of the deck ``aside`` of where it is, the turn wrong about it."""
    x, y, w = pa.to_face(p, rear)
    mid = x + S.depth / 2 * math.cos(w), y + S.depth / 2 * math.sin(w) + aside
    w += math.radians(wrong_deg)
    return mid[0] - S.depth / 2 * math.cos(w), mid[1] - S.depth / 2 * math.sin(w), w


@pytest.mark.parametrize("wrong_deg", [0.0, 1.5, -1.5])
@pytest.mark.parametrize("off_deg", [0.0, 1.0])
def test_the_decks_middle_says_the_side_whatever_turn_the_camera_has(wrong_deg, off_deg):
    """1.5 degrees wrong is 30 mm at the axle and 10 at the tips a quarter of a metre out; by the deck's middle, under 1."""
    sight, p, off = pa.DeckSide(S.depth), at(0.25, 0.012, off_deg), math.radians(off_deg)
    for _ in range(3):
        assert sight.side(off, (0.0, 0.0, 0.0)) is None  # not before three
        sight.took(deck_read(p, wrong_deg), -0.34, (0.0, 0.0, 0.0))
    assert sight.side(off, (0.0, 0.0, 0.0)) == pytest.approx(0.012, abs=0.001)


def test_the_decks_side_goes_on_by_the_wheels_when_no_read_comes_any_more():
    """The deck is not read with the tips 20 cm in: the last 7 cm go by the wheels, along the map's heading."""
    sight, p, off = pa.DeckSide(S.depth), at(-0.18, 0.004, 1.0), math.radians(1.0)
    turned = 0.7  # the wheels' frame lies as it likes
    for _ in range(4):
        sight.took(deck_read(p, 1.0), -0.34, (2.0, 1.0, turned))
    d, more = 0.07, math.radians(0.5)
    now = 2.0 + d * math.cos(turned), 1.0 + d * math.sin(turned), turned + more
    assert sight.side(off + more, now) == pytest.approx(0.004 + d * math.sin(off), abs=0.0005)


def test_one_wrong_read_leaves_the_decks_side_with_the_others():
    sight, p = pa.DeckSide(S.depth), at(0.10, -0.006)
    for aside in (0.0, 0.0, 0.05, 0.0):
        sight.took(deck_read(p, 0.0, aside), -0.34, (0.0, 0.0, 0.0))
    assert sight.side(0.0, (0.0, 0.0, 0.0)) == pytest.approx(-0.006, abs=1e-6)


def rolled(p, do):
    """``p`` after the ways of a ("shift", on[, bend]) or an ("aim", back, on, bend)."""
    if do[0] == "shift":
        return pa.on_bend(p, do[1], do[2] if len(do) > 2 else 0.0)
    return pa.on_bend(pa.on_bend(p, -do[1], 0.0), do[2], do[3])


# as the truck stood before its two drives to line up of 2026-12-29 that took 18 s each: rough, and sure 0.3 m on
@pytest.mark.parametrize("p", [(-1.953, 0.130, -0.040), (-2.002, 0.097, -0.093)])
def test_a_rough_look_goes_on_bent_so_that_the_blades_point_into_the_pockets(p):
    loop = pa.Loop(S, bend=0.25)
    do = loop.looked(True, p, False)
    assert do[0] == "shift" and do[1] == pytest.approx(S.lens(p) - pa.SURE_TO_M) and S.way_in_gap(p) < 0.005
    assert loop.looked(True, rolled(p, do), True)[0] == "in" and S.way_in_gap(rolled(p, do)) > 2 * pa.GAP_GO_M
    assert pa.Loop(S).looked(True, p, False) == ("shift", do[1])  # with no bend to go by: straight on, as before


@pytest.mark.parametrize("p, back", [((-1.642, 0.069, -0.017), False), ((-1.626, 0.037, -0.074), False), ((-1.424, 0.060, -0.02), True)])
def test_a_sure_look_aims_the_blades_before_it_lines_the_truck_up(p, back):
    loop = pa.Loop(S, bend=0.25)
    do = loop.looked(True, p, True)
    assert do[0] == "aim" and (do[1] > 0.0) is back, do
    end = rolled(p, do)
    assert S.tip(end) >= pa.NEAR_TIP_M and loop.drives == 0
    assert loop.looked(True, end, True) == ("in", -S.insert)
    assert pa.Loop(S).looked(True, p, True) == ("drive",)


def test_aimed_twice_and_still_beside_it_is_lined_up():
    loop, p = pa.Loop(S, bend=0.25), (-1.642, 0.069, -0.017)
    assert [loop.looked(True, p, True)[0] for _ in range(3)] == ["aim", "aim", "drive"]
    assert loop.drove("arrived") == ("look",) and loop.looked(True, p, True)[0] == "aim"  # after a drive anew


@pytest.mark.parametrize("p, blocked", [(at(0.35, y=0.30), False), (at(0.35, y=0.30, deg=-20.0), False), ((-1.642, 0.069, -0.017), True)])
def test_what_no_bend_brings_in_or_a_thing_stands_before_is_lined_up_or_gone_round(p, blocked):
    assert pa.Loop(S, bend=0.25).looked(True, p, True, blocked=blocked) == ("drive",)


def test_with_room_enough_it_does_not_bend():
    p = at(0.66, y=0.005)
    assert pa.Loop(S, bend=0.25).looked(True, p, False) == ("shift", pytest.approx(S.lens(p) - pa.SURE_TO_M))


def test_a_bent_way_on_ends_before_a_platform_the_straight_one_passes():
    side = Rectangle(0.0, 0.47, 0.30, 0.10, 0.0)  # left of the truck's nose, 6 cm beside its straight way
    p = (-1.6, 0.0, 0.0)
    assert pa.straight_room(p, 0.30, [side], FP) == pytest.approx(0.30)
    assert pa.straight_room(p, 0.30, [side], FP, 0.25) < 0.25


def test_where_there_is_no_room_to_aim_it_goes_on_as_without():
    enough, narrow, far = at(0.15, y=0.030), (-1.642, 0.069, -0.017), (-1.953, 0.130, -0.040)  # 15 mm; 0 mm; seen roughly
    for p, sure, then in ((enough, True, ("in", -S.insert)), (narrow, True, ("drive",)), (far, False, ("shift", pytest.approx(S.lens(far) - pa.SURE_TO_M)))):
        loop = pa.Loop(S, bend=0.25, can=lambda *_a: False)
        assert loop.looked(True, p, sure) == then and loop.aims == 0
    asked = []
    loop = pa.Loop(S, bend=0.25, can=lambda _p, back, _on, _k: asked.append(back) or back > 0.0)
    do = loop.looked(True, narrow, True)
    assert do[0] == "aim" and do[1] == asked[-1] > 0.0 and asked[0] == 0.0  # the next that has room


def test_a_way_in_left_is_aimed_better_or_lined_up():
    loop, p = pa.Loop(S, bend=0.25), at(0.35, y=0.024)
    assert loop.looked(True, p, True)[0] == "in" and loop.went_in("closing", at(-0.05, y=0.024), -S.insert) == ("back",)
    do = loop.looked(True, p, True)
    assert do[0] == "aim" and S.way_in_gap(rolled(p, do)) > S.way_in_gap(p) + pa.BETTER_M


def test_a_little_nearer_and_back_again_is_not_for_ever():
    """Codex: read roughly at 35 cm, not at 28, back by the 7 cm there were behind it, and so on."""
    loop, rough, did = pa.Loop(S), at(0.35), []
    while len(did) < 40 and "drive" not in did:
        did += [loop.looked(True, rough, False)[0], *(loop.looked(False, at(0.28), False)[0] for _ in range(2))]
    assert did.count("drive") and len(did) <= 12


def test_ways_not_found_are_counted_since_the_last_one_driven():
    loop = pa.Loop(S)
    for _ in range(3):
        assert loop.drove("no_path:x")[0] == loop.drove("no_path:x")[0] == "shift" and loop.drove("arrived") == ("look",)
    assert [loop.drove("no_path:x")[0] for _ in range(3)] == ["shift", "shift", "end"]
