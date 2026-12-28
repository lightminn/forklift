"""perception/blade_way.py: what stands where the blades will pass (plan 2026-12-21 2.2)."""
import dataclasses
from pathlib import Path

import numpy as np
import pytest

from forklift_core.live import recognition_worker as rw
from forklift_core.perception import blade_way as bw
from forklift_core.perception import bundled_decision as bd
from forklift_core.perception import bundled_recognition as br
from tools import recognition_margin as m

BLADES = ((0.095, 0.055), (-0.095, 0.055))
TIP = 1.29


def _block(x, y, n=20, size=0.008):
    return np.random.default_rng(0).uniform(-size / 2, size / 2, (n, 2)) + (x, y)


def _way(frames, rears):
    return bw.in_the_way(frames, rears, blades=BLADES, tip_m=TIP)


AHEAD = [(0.0, 0.0, 0.0), (0.4, 0.0, 0.0)]


@pytest.mark.parametrize("x, y, hit", [
    (1.45, 0.095, True), (1.45, -0.095, True),
    (1.45, 0.0, False),      # between the blades
    (1.45, 0.15, False),     # beside them
    (1.75, 0.095, False),    # past where the path ends
    (1.28, 0.095, False),    # the blades themselves where the truck stands
    (1.30, 0.095, True),     # a centimetre ahead of the tips: met at once (Codex P1)
])
def test_only_what_the_blades_sweep_counts(x, y, hit):
    assert (_way([_block(x, y)], AHEAD)[0] >= bw.POINTS) is hit


def test_a_thing_beside_a_blade_that_the_turn_sweeps_is_counted():
    """Codex round 2: 1 cm beside the left blade where the truck stands; a slight left turn sweeps it."""
    s = np.linspace(0.0, 0.08, 9)
    turn = np.column_stack((s, s * s * 0.25 / 2, s * 0.25))
    thing = _block(0.94 + 0.34, 0.133, 40, 0.008)
    assert _way([thing], turn)[0] >= bw.POINTS


def test_each_frame_is_counted_on_its_own_and_an_empty_one_is_zero():
    got = _way([_block(1.45, 0.095, 20), np.zeros((0, 2)), _block(1.45, 0.095, 5), _block(1.45, 0.095, 30)], AHEAD)
    assert got == [20, 0, 5, 30]  # under a centimetre wide: whole in one 2 x 2 cm block wherever the grid lies
    assert _way([], AHEAD) == [] and _way([_block(1.45, 0.095)], [(0.0, 0.0, 0.0)]) == [0]


def test_scattered_returns_are_no_thing():
    p = np.random.default_rng(1).uniform((1.35, 0.07), (1.65, 0.12), (60, 2))
    assert _way([p], AHEAD)[0] < bw.POINTS


def _evening(n=15):
    """The truck's looks of 2026-12-28 19:06 and 19:20, empty: returns thinly over the pockets' mouths and, in one frame in
    three, 18 in one block, each time at another place."""
    rng = np.random.default_rng(3)
    out = []
    for k in range(n):
        q = [rng.uniform((1.33, side - 0.03), (1.41, side + 0.03), (15, 2)) for side in (0.095, -0.095)]
        if k % 3 == 0:
            q.append(_block(1.34 + 0.015 * (k // 3), 0.08 + 0.025 * (k % 2) if k % 4 else -0.10, 18))
        out.append(np.vstack(q))
    return out


def test_what_lies_elsewhere_in_each_frame_is_no_thing_and_one_among_it_is():
    """m19 and m22 ended ``blade_way_blocked`` before empty pockets: four and three of 15 frames, no two at one place."""
    frames = _evening()
    assert sum(_way([f], AHEAD)[0] >= bw.POINTS for f in frames) >= bw.FRAMES  # each frame on its own: blocked before
    assert bw.judge(_way(frames, AHEAD), seen=15)["why"] is None
    there = [np.vstack((f, np.random.default_rng(k).uniform(-0.004, 0.004, (20, 2)) + (1.36, -0.095))) for k, f in enumerate(frames)]
    assert bw.judge(_way(there, AHEAD), seen=15)["why"] == "blade_way_blocked"


def test_a_frame_the_camera_read_nothing_in_says_nothing_of_the_way():
    """Codex 2026-12-28: a thing in 7 frames of 15, the other 8 with no return at all, was outvoted by the 8."""
    legs = np.random.default_rng(2).uniform(-0.01, 0.01, (bw.SAW_POINTS, 2)) + (1.45, 0.0)
    thing, none = np.vstack((legs, _block(1.45, 0.095))), np.zeros((0, 2))
    for blind, why in ((none, "blade_way_blocked"), (legs, None)):
        frames = [thing] * 7 + [blind] * 8
        assert bw.judge(_way(frames, AHEAD), seen=7, looked=bw.looked(frames))["why"] == why


def test_a_thing_in_one_frame_is_told_whichever_place_most_frames_share():
    """What asks for five frames more: the fullest block of any frame, not the one the frames agree on (Codex 2026-12-28)."""
    thin = [_block(1.60, -0.095, 10) for _ in range(5)]
    frames = [np.vstack((thin[0], _block(1.45, 0.095, 30))), *thin[1:]]
    assert max(_way(frames, AHEAD)) == 10
    assert bw.fullest(frames, AHEAD, blades=BLADES, tip_m=TIP) == 30


LOOKS = Path(__file__).parents[2] / "fixtures" / "blade_way"


@pytest.mark.parametrize("look", ["evening_1906", "evening_1920", "afternoon"])
def test_the_truck_s_looks_into_empty_pockets_pass_and_a_thing_drawn_into_them_does_not(look):
    """Truck 2026-12-28, 15 frames each: the returns at the blades' height, from the rear axle (0.1 mm). The first two ended
    missions. Drawn into every depth picture and read again: a bar 1 cm wide and 5 cm high against a leg, and one 3 cm wide
    8 cm in. Past 9 cm the deck hides the floor: no return comes from there, whatever the rule."""
    with np.load(LOOKS / f"{look}.npz") as z:
        got = {k: np.split(z[k] / 1e4, np.cumsum(z[f"{k}_n"])[:-1]) for k in
               ("empty", "beside_middle_leg", "beside_outer_leg", "8cm_in")}
        path = [(0.0, 0.0, 0.0), (float(z["go_m"]), 0.0, 0.0)]
    said = {k: bw.judge(_way(frames, path), seen=15) for k, frames in got.items()}
    assert said.pop("empty")["why"] is None
    assert {k: (v["why"], v["over"]) for k, v in said.items()} == {k: ("blade_way_blocked", 15) for k in said}


def test_the_way_follows_the_path_not_the_truck_s_nose():
    """A thing straight ahead that the adopted path turns away from is not in the way, and the one it turns to is."""
    s = np.linspace(0.0, 0.6, 30)
    turn = np.column_stack((s, s * s / (2 * 0.8), s / 0.8))  # a left turn
    straight = [(0.0, 0.0, 0.0), (0.6, 0.0, 0.0)]
    ahead = _block(1.80, 0.095)
    tip = turn[20][:2] + TIP * np.array([np.cos(turn[20][2]), np.sin(turn[20][2])])
    side = _block(*(tip + 0.095 * np.array([-np.sin(turn[20][2]), np.cos(turn[20][2])])))
    assert _way([ahead], straight)[0] >= bw.POINTS > _way([ahead], turn)[0]
    assert _way([side], turn)[0] >= bw.POINTS > _way([side], straight)[0]


def test_the_way_is_the_same_in_any_frame():
    pose = (3.0, -2.0, 2.0)
    pts = _block(1.45, 0.095)
    assert _way([bw.moved(pts, pose)], [rw.compose(pose, q) for q in AHEAD])[0] == 20


@pytest.mark.parametrize("counts, seen, why, warning", [
    ([0] * 15, 15, None, None),
    ([0] * 13 + [16, 40], 15, None, None),                       # two frames are not three
    ([0] * 8 + [16] * 7, 15, None, None), ([0] * 7 + [16] * 7 + [40], 15, "blade_way_blocked", None),  # half of them
    ([0, 0, 16, 16, 40], 5, "blade_way_blocked", None), ([0, 0, 0, 16, 40], 5, None, None),
    ([16, 16, 16], 0, "blade_way_blocked", None),                # seen things count however little else was seen
    ([0, 0], 2, None, "blade_way_unseen"), ([], 0, None, "blade_way_unseen"),
])
def test_half_of_the_frames_refuse_and_too_few_seen_are_told(counts, seen, why, warning):
    got = bw.judge(counts, seen=seen)
    assert (got["why"], got["warning"]) == (why, warning)


# --- the truck day's frames ------------------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def frames():
    return m.load()


REAR = 0.34   # base_link ahead of the rear axle here only: the blades' tips at 0.95 m in base_link


def _read(z, frames, stage="C", params=None):
    d = m.metres(z, frames.scale)
    sp, cfg = m._setup()  # noqa: SLF001
    ref = m.reference_mount(d, frames.k)
    return bd.read_frame(m.scene(d, frames.k, *ref), sp, stage=stage, params=params or cfg["params"],
                         b_openings_through=True), ref


def _straight(low, face_x):
    return bw.in_the_way([low], [(0.0, 0.0, 0.0), (face_x - 0.95 + 0.177, 0.0, 0.0)], blades=BLADES, tip_m=0.95)[0]


@pytest.mark.parametrize("stand", ["look1", "fail", "look2"])
def test_an_empty_pocket_is_not_blocked_and_its_way_is_clear(frames, stand):
    """``look1`` and ``fail`` stood where C refused ``opening_blocked`` on the legs' edges with the pockets empty."""
    n = 0
    for z in frames.sets[stand]:
        r, _ = _read(z, frames)
        near = [e for e in r.entries if not e.evidence_only and abs(e.y) < 0.3]
        assert not any(e.blocked for e in near)
        assert _straight(r.low, 1.42) == 0
        n += any(e.identity == "confirmed_shape" for e in near)
        assert np.array_equal(_read(z, frames, "W")[0].low, r.low)
    assert n >= 3


def test_a_thing_drawn_in_the_pocket_is_in_the_way(frames):
    """1 cm wide and 5 cm high, 5 cm into the right pocket (the plan's 1.2)."""
    for z in frames.sets["look1"]:
        r, (rot, t) = _read(z, frames)
        sure = [e for e in r.entries if e.identity == "confirmed_shape"]
        if sure:
            break
    z, face = z.copy(), sure[0]
    k = frames.k
    v, u = np.mgrid[:480, :640]
    ray = np.stack([(u - k[2]) / k[0], (v - k[3]) / k[1], np.ones(u.shape)], -1) @ rot.T
    q = (face.x + 0.05 - t[0]) / ray[..., 0]
    y, h = t[1] + q * ray[..., 1], t[2] + q * ray[..., 2]
    on = (np.abs(y - (face.y - 0.095)) < 0.005) & (h > 0) & (h < 0.05) & (z * frames.scale > q)
    z[on] = np.round(q[on] / frames.scale)
    assert _straight(_read(z, frames)[0].low, face.x) >= bw.POINTS


def test_the_dense_rule_stays_at_b_and_without_the_blades_way():
    ev = {"openings": [{"observed": 200, "blocked": 0.02, "lane": [], "blocked_cluster": 5}] * 2}
    p = br.BundledParams()
    assert br.registration_blocked(ev, p, stage="B") and not br.registration_blocked(ev, p, stage="C")
    assert br.registration_blocked(ev, dataclasses.replace(p, blade_way=False), stage="C")


# --- the nearest surface ahead (docs/plans/2026-12-23-c-near-read.md 3) -----------------------------------------------
def _cells(x=None, *, n=10, valid=10):
    c = np.zeros((3, bw.AHEAD_X, bw.AHEAD_Y), int)
    c[1], c[2] = 10, valid
    if x is not None:
        c[0, int(round(x / bw.CELL_M))] = n
    return c


def _hole(across):
    """No depth over 8 x 10 cm of one side: what stands there (Codex: the rest of the lane had enough of it)."""
    c = _cells()
    k = bw.AHEAD_Y // 2 + across
    c[2, 110:120, k:k + 4] = 0
    return c


def _edge(floor_m, dense_m):
    """The floor in the picture from ``floor_m`` on, with little depth up to ``dense_m``."""
    c = _cells()
    c[:, :int(round(floor_m / bw.CELL_M))] = 0
    c[2, :int(round(dense_m / bw.CELL_M))] = np.minimum(c[2, :int(round(dense_m / bw.CELL_M))], 3)
    return c


@pytest.mark.parametrize("cells, says", [
    ([_cells(1.5)] * 3, (1.5, 3)), ([_cells()] * 3, (None, 3)),
    ([_cells(1.5)] * 2 + [_cells()], (None, 3)),            # in two frames only: noise
    ([_cells(1.5, n=1)] * 3, (None, 3)),                    # 14 returns in the way: fewer than a surface has
    ([_cells(1.5, valid=4)] * 3, (None, 0)), ([_hole(-6)] * 3, (None, 0)), ([_hole(2)] * 3, (None, 0)),  # one blade's lane
    ([None] * 3, (None, 0)),  # no depth there: it saw nothing
    ([_edge(1.0, 1.03)] * 3, (None, 3)), ([_edge(1.0, 1.1)] * 3, (None, 0)), ([_edge(1.35, 1.35)] * 3, (None, 0)),
    ([_cells(0.8)] * 3, (None, 3)),                         # behind the tips: the forks themselves
])
def test_the_nearest_surface_past_the_tips(cells, says):
    x, saw = bw.nearest_ahead(cells, tip_x_m=0.95, to_x_m=1.4, half_y_m=0.1225)
    assert (None if x is None else pytest.approx(x, abs=0.021), saw) == says


@pytest.mark.parametrize("stand", ["look1", "fail", "look2"])
def test_on_the_trucks_frames_the_surface_is_the_pallets_face_or_a_little_nearer(frames, stand):
    reads = [_read(z, frames)[0] for z in frames.sets[stand]]
    face = np.median([e.x for r in reads for e in r.entries if not e.evidence_only and abs(e.y) < 0.3])
    x, saw = bw.nearest_ahead([r.ahead for r in reads], tip_x_m=0.95, to_x_m=1.4, half_y_m=0.1225)
    assert saw == len(reads) and -0.05 < x - face < 0.01, (x, face)
    blind = [np.where(z > 0, 0, z) for z in frames.sets[stand][:3]]
    cells = [bw.ahead_cells(m.scene(m.metres(z, frames.scale), frames.k, *m.reference_mount(
        m.metres(frames.sets[stand][0], frames.scale), frames.k))) for z in blind]
    assert bw.nearest_ahead(cells, tip_x_m=0.95, to_x_m=1.4, half_y_m=0.1225) == (None, 0)
