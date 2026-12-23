"""10b-3a-ii (docs/plans/2026-12-06-recognition-bc-open.md): the C registration's frozen ``c_region`` (the pallet outline
under the face pose's uncertainty plus the rasterizer's own margin) and the nominal fork budget (``d7_budget``, a
warning only)."""

import math
from dataclasses import dataclass

import numpy as np
import pytest

from forklift_core.live import c_region as cr
from forklift_core.live import fork_trial as ft
from forklift_core.live.real_layer import exempt_region
from forklift_core.live.c_region import raster_margin_m
from forklift_core.perception.obstacle_grid import OCCUPIED, AgeErrorTable, GridConfig, ObstacleGrid, _reach_offsets

DEPTH, WIDTH = 0.30, 0.42
WALLS = ft.estimated_walls_m(WIDTH, 0.19, 0.045)


# --- walls and the nominal fit ---------------------------------------------------------------------------------------
def test_estimated_walls_are_the_tools_in_metres():
    import importlib.util
    import pathlib

    path = pathlib.Path(__file__).resolve().parents[3] / "tools" / "bundled_pallet_model.py"
    spec = importlib.util.spec_from_file_location("bpm_for_walls", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert [v / 100 for v in mod.estimated_walls_cm(42.0, 19.0, 4.5)] == pytest.approx(WALLS)
    assert WALLS == pytest.approx([0.0425, 0.1875, 0.2325, 0.3775])


def nominal_fit(reach=0.2):
    return ft.nominal_result(WALLS, deck_width_m=WIDTH, blades=ft.NOMINAL_REAL_FORK["blades"], reach_m=reach,
                             walls_provenance="estimate", fork_provenance="nominal", row_grid=(0.19, 0.045))


def test_the_nominal_fork_has_45_mm_a_side_on_the_estimated_walls():
    fit = nominal_fit()
    assert fit.ready and fit.m_eff_m == pytest.approx(0.0450)
    assert ft.fit_warnings(fit) == ["fork_trial_nominal", "fork_fit_estimated", "fork_config_unmeasured"]


# --- the recognition and drift terms ---------------------------------------------------------------------------------
def test_recognition_term_is_the_spread_or_the_decision_limit_whichever_is_wider():
    dec = {"c_spread_lateral_m": 0.010, "c_spread_along_m": 0.015, "c_spread_deg": 1.5}
    lat, along, yaw = cr.recognition_term((0.004, 0.030, 0.5), dec, axes_turn_rad=0.0)
    assert (lat, along) == pytest.approx((0.010, 0.030)) and yaw == pytest.approx(math.radians(1.5))
    # no spread known: the limits
    assert cr.recognition_term(None, dec, axes_turn_rad=0.0)[:2] == pytest.approx((0.010, 0.015))


def test_recognition_term_carried_into_the_face_axes_is_never_smaller():
    dec = {"c_spread_lateral_m": 0.010, "c_spread_along_m": 0.015, "c_spread_deg": 1.5}
    t = math.radians(10)
    lat, along, _ = cr.recognition_term(None, dec, axes_turn_rad=t)
    assert lat == pytest.approx(0.010 * math.cos(t) + 0.015 * math.sin(t))
    assert along == pytest.approx(0.015 * math.cos(t) + 0.010 * math.sin(t))


def test_drift_components_are_in_the_registered_face_axes():
    face = (2.0, 0.0, 0.0)
    a = (0.0, 0.0, 0.0)
    b = (0.003, 0.007, math.radians(0.2))  # map <- odom moved
    lat, along, yaw = cr.drift_term(face, a, b)
    fa = cr.compose(a, face)
    fb = cr.compose(b, face)
    c, s = math.cos(fb[2]), math.sin(fb[2])
    dx, dy = fb[0] - fa[0], fb[1] - fa[1]
    assert yaw == pytest.approx(math.radians(0.2))
    assert along == pytest.approx(abs(c * dx + s * dy))
    assert lat == pytest.approx(abs(-s * dx + c * dy))


def test_drift_is_projected_signed_onto_the_registration_axes():
    """Codex 3a-ii impl round 1 P2: 80 mm along the observed face's axis under a 10 deg correction is 13.9 mm lateral
    in the registered face's axes, where the region is drawn -- not the 0 mm of the observation's axes."""
    lat, along, yaw = cr.drift_term((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.08, 0.0, math.radians(10.0)))
    assert lat == pytest.approx(0.08 * math.sin(math.radians(10.0)))
    assert lat == pytest.approx(0.0139, abs=5e-5)
    assert along == pytest.approx(0.08 * math.cos(math.radians(10.0)))
    assert yaw == pytest.approx(math.radians(10.0))


# --- the pose part of the region -------------------------------------------------------------------------------------
def corners_of(face, depth=DEPTH, width=WIDTH):
    x, y, yaw = face
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * v, y + s * u + c * v) for u in (0.0, depth) for v in (-width / 2, width / 2)]


def inside(rect, p, tol=1e-9):
    cx, cy, length, width, yaw = rect
    c, s = math.cos(yaw), math.sin(yaw)
    u = (p[0] - cx) * c + (p[1] - cy) * s
    v = -(p[0] - cx) * s + (p[1] - cy) * c
    return abs(u) <= length / 2 + tol and abs(v) <= width / 2 + tol


@pytest.mark.parametrize("face", [(2.0, 1.0, 0.0), (1.0, -2.0, 0.7), (0.0, 0.0, -2.9)])
def test_pose_rect_holds_every_corner_of_every_face_pose_within_the_error(face):
    err = (0.012, 0.020, math.radians(3.0))  # lateral, along, yaw
    rect = cr.pose_rect(face, DEPTH, WIDTH, lateral_m=err[0], along_m=err[1], yaw_rad=err[2])
    rng = np.random.default_rng(3)
    x, y, yaw = face
    c, s = math.cos(yaw), math.sin(yaw)
    for _ in range(400):
        da, dl = rng.uniform(-err[1], err[1]), rng.uniform(-err[0], err[0])
        dpsi = rng.uniform(-err[2], err[2])
        f = (x + c * da - s * dl, y + s * da + c * dl, yaw + dpsi)
        assert all(inside(rect, p) for p in corners_of(f))
    # the face-pivoted yaw: 3 deg about the face moves the far corner past the half-diagonal bound (Codex plan P2)
    far = corners_of((x, y, yaw + err[2]))
    assert all(inside(rect, p) for p in far)
    assert rect[4] == pytest.approx(yaw)


def test_pose_rect_without_error_is_the_outline():
    rect = cr.pose_rect((1.0, 2.0, 0.3), DEPTH, WIDTH, lateral_m=0.0, along_m=0.0, yaw_rad=0.0, pad_m=0.0)
    cx, cy, _ = (1.0 + math.cos(0.3) * DEPTH / 2, 2.0 + math.sin(0.3) * DEPTH / 2, 0.3)
    assert rect == pytest.approx((cx, cy, DEPTH, WIDTH, 0.3))


def test_pose_error_floors_the_drift_at_the_design_allowance():
    lat, along, yaw = cr.pose_error((0.010, 0.015, math.radians(1.5)), (0.0, 0.0, 0.0))
    assert (lat, along) == pytest.approx((0.020, 0.025)) and yaw == pytest.approx(math.radians(2.0))
    lat, along, yaw = cr.pose_error((0.010, 0.015, math.radians(1.5)), (0.030, 0.002, math.radians(0.8)))
    assert (lat, along) == pytest.approx((0.040, 0.025)) and yaw == pytest.approx(math.radians(2.3))


# --- the raster margin -----------------------------------------------------------------------------------------------
def grid_config(res=0.05, model="const", *, tiny=False, wide=False, max_mark_m=6.0, sensor_bound_m=0.010):
    # tiny: odometry errors small enough that the radius found from the truth stays short of an A2 step;
    # wide: a large heading error, so a hit's distance from the rear axle weighs in its radius
    if tiny:
        table = AgeErrorTable((0.0, 1.0, 3.0), (0.0002, 0.0003, 0.0005), (0.00001, 0.00001, 0.00002))
    elif wide:
        table = AgeErrorTable((0.0, 1.0, 3.0), (0.005, 0.010, 0.020), (0.02, 0.05, 0.10))
    else:
        table = AgeErrorTable((0.0, 1.0, 3.0), (0.005, 0.010, 0.020), (0.001, 0.002, 0.004))
    return GridConfig(-4.0, 4.0, -4.0, 4.0, table, resolution_m=res, max_mark_m=max_mark_m, max_clear_m=6.0,
                      occupied_max_age_s=3.0, sensor_bound_m=sensor_bound_m, range_bound_model=model)


def test_raster_margin_is_the_hits_displacement_plus_the_farthest_marked_corner():
    cfg = grid_config()
    g = ObstacleGrid(cfg)
    r0 = g.radius_m(3.0, 1.5, sensor=False) + float(cfg.sensor_bound_at(np.array(1.8)))
    m = raster_margin_m(cfg, rho_m=1.5, range_m=1.8, lidar_m=0.3)
    # evaluated at the measured hit, which is r farther out (Codex plan round 2 P2): never smaller than at the truth
    r = g.radius_m(3.0, 1.5 + m["radius_m"], sensor=False) + float(cfg.sensor_bound_at(np.array(1.8 + m["radius_m"])))
    # const: the fixed point itself, to the search's tolerance (impl round 3 P2)
    assert m["radius_m"] >= r0 and m["radius_m"] == pytest.approx(r, abs=1e-8)
    level = math.ceil(m["radius_m"] / (cfg.resolution_m / 4)) * (cfg.resolution_m / 4)
    assert m["level_m"] == pytest.approx(level)
    assert m["margin_m"] == pytest.approx(m["radius_m"] + m["far_m"])
    assert m["far_m"] >= level + math.sqrt(2) * cfg.resolution_m - 1e-12


def test_raster_margin_takes_the_farthest_measured_hit_the_bound_allows():
    """Codex 3a-ii impl round 1 P2: under a2_spec a hit of a 2.83 m outline may be read at 2.92 m (0.09 m long is within
    the bound ``_marks`` gives a 2.92 m hit), whose radius is a step larger than the fixed point found from the truth.
    The margin bounds the largest radius of every measured range the grid's own bound is consistent with."""
    cfg = grid_config(model="a2_spec", tiny=True)
    rho, rng = 2.63, 2.83
    e, psi = cfg.error.at(cfg.occupied_max_age_s)

    def radius(x):
        return e + 2 * (rho + x) * math.sin(psi / 2) + float(cfg.sensor_bound_at(np.array(rng + x)))

    assert 0.09 <= float(cfg.sensor_bound_at(np.array(2.92)))
    r = radius(0.0)
    for _ in range(20):
        r = radius(r)
    assert r < 0.05 < radius(0.09)  # the fixed point from the truth stays on the short side of the step
    m = raster_margin_m(cfg, rho_m=rho, range_m=rng, lidar_m=0.2)
    assert m["radius_m"] >= radius(0.09)
    xs = np.arange(0.0, 1.0, 1e-4)
    worst = max(radius(x) for x in xs if x <= radius(x))
    assert m["radius_m"] >= worst - 1e-12
    assert m["radius_m"] <= worst + 1e-4  # this scan's own step
    level = math.ceil(m["radius_m"] / (cfg.resolution_m / 4)) * (cfg.resolution_m / 4)
    assert m["level_m"] == pytest.approx(level) and m["margin_m"] == pytest.approx(m["radius_m"] + m["far_m"])


def test_the_marking_range_caps_the_range_bound_not_the_hits_displacement():
    """Codex 3a-ii impl round 2 P2: a hit read at ``max_mark_m`` may be a nearer point read long, its displacement and
    its distance from the rear axle not capped by ``max_mark_m - range``. Only the measured range given to
    ``sensor_bound_at`` is: the radius is the largest of every consistent read with the bound taken at
    ``min(range + x, max_mark_m)``."""
    cfg = grid_config(model="a2_spec", wide=True, max_mark_m=2.0)
    e, psi = cfg.error.at(cfg.occupied_max_age_s)
    rho, rng, lid = 1.9, 1.99, 0.09  # the outline's far corner just inside the marking range

    def radius(x):
        return (e + 2 * min(rho + x, 2.0 + lid) * math.sin(psi / 2)
                + float(cfg.sensor_bound_at(np.array(min(rng + x, 2.0)))))

    xs = np.arange(0.0, 2.0, 1e-4)
    worst = max(radius(x) for x in xs if x <= radius(x))
    assert worst > radius(0.0) + 0.01  # the read's own displacement grows the rho term past max_mark_m - range
    m = raster_margin_m(cfg, rho_m=rho, range_m=rng, lidar_m=lid)
    assert worst - 1e-12 <= m["radius_m"] <= worst + 1e-4


def test_a_heading_bound_near_90_degrees_gives_a_finite_radius():
    """Codex 3a-ii impl round 3 P2: a marked hit lies within ``max_mark_m`` of its laser and the laser within the
    largest LiDAR offset of the axle, so the radius is bounded there whatever the heading bound (59.9 deg here) --
    no search or offset table past it."""
    table = AgeErrorTable((0.0, 3.0), (0.005, 0.020), (math.radians(59.9), math.radians(59.9)))
    cfg = GridConfig(-4.0, 4.0, -4.0, 4.0, table, resolution_m=0.05, max_mark_m=2.0, max_clear_m=2.0,
                     occupied_max_age_s=3.0, sensor_bound_m=0.010)
    m = raster_margin_m(cfg, rho_m=2.2, range_m=2.22, lidar_m=0.02)
    top = 0.020 + 2 * math.sin(math.radians(59.9) / 2) * 2.02 + 0.010
    assert m["radius_m"] <= top + 1e-9 and m["margin_m"] < 5.0


def bound_for_fixed_point(target):
    """The const range bound whose fixed point (the largest consistent radius at rho 2.0 m) is ``target``, nudged
    down until the radius at ``target`` is not above it in floating point (an exact tie, not one an ulp over)."""
    cfg = grid_config()
    e, psi = cfg.error.at(3.0)
    s2 = 2 * math.sin(psi / 2)
    b = target * (1 - s2) - e - s2 * 2.0
    while e + s2 * (2.0 + target) + b > target:
        b = float(np.nextafter(b, 0.0))
    return b, (e + s2 * 2.0 + b) / (1 - s2)


Q = 0.05 / 4  # the grid's quarter cell, as _mark_disks computes it


def production_level(r):
    return math.ceil(r / Q) * Q


def test_level_top_is_the_largest_float_the_quantizer_keeps_on_the_level():
    for n in range(1, 40):
        top = cr.level_top(n, Q)
        assert math.ceil(top / Q) == n and math.ceil(math.nextafter(top, math.inf) / Q) == n + 1
    assert 3 * Q > cr.level_top(3, Q)  # 0.037500000000000006 already rounds to level 4


@pytest.mark.parametrize("target,n", [(0.0624, 5), (0.0625 - 1e-11, 5), (0.0375 - 1e-11, 3)])
def test_the_radius_is_exact_so_its_quarter_cell_is_not_rounded_up(target, n):
    """Codex 3a-ii impl rounds 3-5 P2: a radius just under a quarter-cell level (62.4 mm, 1e-11 m under 62.5 mm or
    37.5 mm) stays on it. A 1 mm search returned 63 mm and a 1e-9 m bound 62.500000007 mm, both level 75 mm; snapping
    to ``3 * 0.0125`` gave 0.037500000000000006, level 50 mm. Each is a rectangle about 13 mm wider a side that
    cleared the next cell, which the exact one keeps OCCUPIED. (A tie within ``ROUNDOFF_M`` of the top counts on the
    level above: ``test_a_tie_within_the_roundoff_counts_on_the_level_above``.)"""
    bound, exact = bound_for_fixed_point(target)
    cfg = grid_config(sensor_bound_m=bound)
    assert exact == pytest.approx(target, abs=1e-12)
    m = raster_margin_m(cfg, rho_m=2.0, range_m=2.2, lidar_m=0.2)
    assert m["radius_m"] == pytest.approx(exact, abs=1e-8) and m["level_m"] == pytest.approx(n * Q)
    assert math.ceil(m["radius_m"] / Q) == n
    # whatever the search grid's alignment with the boundary (its top end moves the points; the helper alone, no
    # roundoff allowance, at the exact tops too)
    e, psi = cfg.error.at(3.0)
    s2 = 2 * math.sin(psi / 2)

    def radii(x):
        return e + s2 * (2.0 + x) + bound

    for top in [t for t in (1.0, 0.7, 0.3, 0.125, 0.0626, 0.0376) if t > exact]:
        r = cr._largest_consistent_radius(radii, top, Q)  # noqa: SLF001
        assert exact - 1e-12 <= r <= exact + 1e-8 and math.ceil(r / Q) == n, top
    # an outline whose grown edge stops 5 mm short of the far edge of the cell [1.00, 1.05] x [0.00, 0.05]
    length, width = 0.30, 0.42
    cx = 1.045 - m["margin_m"] - length / 2
    region = cr.grow((cx, 0.025, length, width, 0.0), m["margin_m"])
    state = np.zeros(cfg.shape, dtype=np.uint8)
    i, j = round((1.0 - cfg.x_min_m) / cfg.resolution_m), round((0.0 - cfg.y_min_m) / cfg.resolution_m)
    state[i, j] = OCCUPIED
    snap = Snap(cfg.resolution_m, cfg.x_min_m, cfg.y_min_m, state, np.zeros(cfg.shape), 0.0)
    assert exempt_region(snap, region).state[i, j] == OCCUPIED
    # a radius a hair over, at the next level, reaches past it
    offsets = _reach_offsets((n + 1) * Q / cfg.resolution_m)
    far_old = float(np.max(np.hypot((np.abs(offsets[:, 0]) + 1) * cfg.resolution_m,
                                    (np.abs(offsets[:, 1]) + 1) * cfg.resolution_m)))
    wider = cr.grow((cx, 0.025, length, width, 0.0), exact + far_old)
    assert exempt_region(snap, wider).state[i, j] != OCCUPIED


@dataclass
class Snap:  # what exempt_region reads of a snapshot
    resolution_m: float
    origin_x_m: float
    origin_y_m: float
    state: np.ndarray
    free_stamp: np.ndarray
    stamp_s: float


def outline_points(face, n_depth=13, n_width=17):
    x, y, fy = face
    c, s = math.cos(fy), math.sin(fy)
    pts = [(u, v) for u in np.linspace(0.0, DEPTH, n_depth) for v in (-WIDTH / 2, WIDTH / 2)]
    pts += [(u, v) for v in np.linspace(-WIDTH / 2, WIDTH / 2, n_width) for u in (0.0, DEPTH)]
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in pts]


def longest_read(cfg, true_r, step=1e-4):
    """The longest range a hit at ``true_r`` may be read at that the grid's bound at the read range still covers
    (Codex 3a-ii impl round 1 P2: not the fixed point reached from the truth, which stops on the short side of an A2
    step), and still marked (``max_mark_m``; impl round 2 P2). None: every read of it is past the marking range."""
    xs = np.arange(0.0, 0.5, step)
    ok = xs[(xs <= cfg.sensor_bound_at(true_r + xs)) & (true_r + xs <= cfg.max_mark_m)]
    return None if ok.size == 0 else true_r + float(ok.max())


def marked_by_production(cfg, rear, laser_in_rear, truths, rs, age, *, longest=False):
    """The grid's own ``_marks`` and ``_mark_disks`` for hits of ``truths`` seen from ``rear`` with the worst errors the
    radius allows: the odometry placing the laser off by ``e + 2 rho sin(psi/2)`` across the beam and the range read
    long by the bound at the measured range (both push the hit outward); ``longest``: read as long as that bound
    allows across its steps."""
    g = ObstacleGrid(cfg)
    e, psi = cfg.error.at(age)
    lx, ly, lyaw = cr.compose(rear, laser_in_rear)
    state = np.zeros(cfg.shape, dtype=np.uint8)
    for tx, ty in truths:
        beam = math.atan2(ty - ly, tx - lx)
        true_r = math.hypot(tx - lx, ty - ly)
        meas = true_r
        for _ in range(20):  # the bound at the measured range (it steps with range under a2_spec)
            meas = true_r + float(cfg.sensor_bound_at(np.array(meas)))
        if longest:
            meas = longest_read(cfg, true_r)
            if meas is None:
                continue
        rho = math.hypot(tx - rear[0], ty - rear[1]) + (meas - true_r)
        odo = e + 2 * rho * math.sin(psi / 2)
        side = rs.choice((-1.0, 1.0))
        ox, oy = -math.sin(beam) * odo * side, math.cos(beam) * odo * side  # across the beam, the beam angle kept
        geo = ((rear[0] + ox, rear[1] + oy, rear[2]), (lx + ox, ly + oy, lyaw), np.array([meas]),
               np.array([math.cos(beam)]), np.array([math.sin(beam)]), np.array([True]), np.array([np.inf]))
        marks = g._marks(None, age, geo)  # noqa: SLF001 -- the production disks
        if marks is None:
            assert meas > cfg.max_mark_m  # only a read past the marking range marks nothing
            continue
        g._mark_disks(state, *marks)  # noqa: SLF001
    return state


@pytest.mark.parametrize("longest", [False, True])
@pytest.mark.parametrize("model,true_range,tiny", [("const", 2.2, False), ("a2_spec", 2.6, False),
                                                   ("a2_spec", 2.88, False), ("a2_spec", 4.9, False),
                                                   ("a2_spec", 2.53, True), ("a2_spec", 2.83, True)])
@pytest.mark.parametrize("yaw", [0.0, 0.37, 0.785])
def test_every_cell_the_grid_marks_for_the_outline_lies_inside_the_region(model, true_range, tiny, yaw, longest):
    """The production marker on hits of the true outline pushed outward by the worst range and odometry errors, at the
    oldest kept age, across the A2 bound's range steps (Codex plan round 2 P2): every OCCUPIED cell is wholly inside
    the region under ``exempt_region``'s four-corner rule."""
    cfg = grid_config(model=model, tiny=tiny)
    face = (0.013, -0.024, yaw)  # off the cell grid
    rear = (-true_range * math.cos(yaw) - 0.2, -true_range * math.sin(yaw), yaw)  # looking at the face
    laser_in_rear = (0.2, 0.0, 0.0)
    truths = outline_points(face)
    far = max(math.hypot(tx - rear[0], ty - rear[1]) for tx, ty in truths)
    lx, ly, _ = cr.compose(rear, laser_in_rear)
    far_range = max(math.hypot(tx - lx, ty - ly) for tx, ty in truths)
    m = raster_margin_m(cfg, rho_m=far, range_m=far_range, lidar_m=0.2)
    outline = cr.pose_rect(face, DEPTH, WIDTH, lateral_m=0.0, along_m=0.0, yaw_rad=0.0, pad_m=0.0)
    region = cr.grow(outline, m["margin_m"])
    state = marked_by_production(cfg, rear, laser_in_rear, truths, np.random.default_rng(7), cfg.occupied_max_age_s,
                                 longest=longest)
    assert (state == OCCUPIED).any()
    out = exempt_region(Snap(cfg.resolution_m, cfg.x_min_m, cfg.y_min_m, state, np.zeros(cfg.shape), 0.0), region)
    assert not (out.state == OCCUPIED).any()


@pytest.mark.parametrize("model,bound", [("const", 0.06), ("a2_spec", None)])
@pytest.mark.parametrize("yaw", [0.0, 0.37])
def test_cells_marked_by_nearer_points_read_at_the_marking_range_lie_inside_the_region(model, bound, yaw):
    """Codex 3a-ii impl round 2 P2: the marking range set between the outline's near face and its far corner, the
    LiDAR 20 mm ahead of the axle; the nearer points read as long as the grid's bound allows up to it."""
    face = (0.013, -0.024, yaw)
    true_range = 1.96
    rear = (-true_range * math.cos(yaw) - 0.02, -true_range * math.sin(yaw), yaw)
    laser_in_rear = (0.02, 0.0, 0.0)
    truths = outline_points(face)
    lx, ly, _ = cr.compose(rear, laser_in_rear)
    far = max(math.hypot(tx - rear[0], ty - rear[1]) for tx, ty in truths)
    far_range = max(math.hypot(tx - lx, ty - ly) for tx, ty in truths)
    kw = {} if bound is None else {"sensor_bound_m": bound}
    cfg = grid_config(model=model, wide=True, max_mark_m=2.0, **kw)
    assert far_range > cfg.max_mark_m
    m = raster_margin_m(cfg, rho_m=far, range_m=far_range, lidar_m=0.02)
    region = cr.grow(cr.pose_rect(face, DEPTH, WIDTH, lateral_m=0.0, along_m=0.0, yaw_rad=0.0, pad_m=0.0),
                     m["margin_m"])
    state = marked_by_production(cfg, rear, laser_in_rear, truths, np.random.default_rng(11), cfg.occupied_max_age_s,
                                 longest=True)
    assert (state == OCCUPIED).any()
    out = exempt_region(Snap(cfg.resolution_m, cfg.x_min_m, cfg.y_min_m, state, np.zeros(cfg.shape), 0.0), region)
    assert not (out.state == OCCUPIED).any()


@pytest.mark.parametrize("n", [3, 5])
def test_a_tie_within_the_roundoff_counts_on_the_level_above(n):
    """The stated rule (Codex 3a-ii impl round 7): ``_marks`` computes a hit's rear distance from map coordinates, so a
    radius within ``ROUNDOFF_M`` of a level top is not known to stay under it; the region takes the level above."""
    bound, exact = bound_for_fixed_point(cr.level_top(n, Q))
    m = raster_margin_m(grid_config(sensor_bound_m=bound), rho_m=2.0, range_m=2.2, lidar_m=0.2)
    assert math.ceil(m["radius_m"] / Q) == n + 1


def test_a_return_at_the_marking_cap_from_a_translated_pose_is_held():
    """Codex 3a-ii impl round 7 P2: a 2.0 m return (the cap), the LiDAR 20 mm ahead of the axle, the truck at
    (-55.5, 81.25, -2.2): ``_marks``' map-coordinate rear distance is 2.0200000000000005 m, over the 2.02 m cap, and its
    radius rounds to level 6 where the clamped one stays on level 5. The margin covers it."""
    rx, ry, yaw = -55.5, 81.25, -2.2
    bound = 0.03442000538666559  # found by search: the clamped radius on level 5, _marks' on level 6
    cfg = grid_config(sensor_bound_m=bound, max_mark_m=2.0)
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = rx + c * 0.02, ry + s * 0.02
    geo = ((rx, ry, yaw), (lx, ly, yaw), np.array([2.0]), np.array([c]), np.array([s]), np.array([True]),
           np.array([np.inf]))
    marks = ObstacleGrid(cfg)._marks(None, cfg.occupied_max_age_s, geo)  # noqa: SLF001
    produced = float(marks[2][0])
    assert math.hypot(marks[0][0] - rx, marks[1][0] - ry) > 2.02 and math.ceil(produced / Q) == 6
    m = raster_margin_m(cfg, rho_m=2.02, range_m=2.0, lidar_m=0.02)
    assert m["radius_m"] >= produced and math.ceil(m["radius_m"] / Q) >= 6


def test_a_read_one_float_above_a_level_top_that_is_still_consistent_keeps_the_higher_level():
    """Codex 3a-ii impl round 6 P2: in ``_marks``' own float arithmetic the level top b = 150 mm and the next float are
    both consistent (x <= radii(x)); the next float rounds to 162.5 mm in ``_mark_disks``, so the radius must not
    snap to 150 mm."""
    q = 0.05 / 4
    rho, bound = 0.9299999999999999, 0.022044994375334814  # found by search: radii(b) == b, radii(b+) >= b+
    cfg = grid_config(wide=True, sensor_bound_m=bound)
    e, psi = cfg.error.at(cfg.occupied_max_age_s)

    def production(x):  # ObstacleGrid._marks: r_odo + bound + 2 * rho * np.sin(psi / 2)
        return e + bound + 2 * (rho + x) * np.sin(psi / 2)

    b = cr.level_top(12, q)
    succ = math.nextafter(b, math.inf)
    assert production(b) <= b and b <= production(b) and succ <= production(succ)
    assert math.ceil(succ / q) == 13
    m = raster_margin_m(cfg, rho_m=rho, range_m=rho + 0.02, lidar_m=0.02)
    assert math.ceil(m["radius_m"] / q) >= 13 and m["level_m"] >= 13 * q - 1e-12


def test_raster_margin_refuses_an_age_past_the_table():
    import dataclasses

    cfg = dataclasses.replace(grid_config(), occupied_max_age_s=5.0)  # the table ends at 3 s
    with pytest.raises(ValueError, match="past the age table"):
        raster_margin_m(cfg, rho_m=1.0, range_m=1.2, lidar_m=0.2)


def test_raster_margin_refuses_a_negative_distance():
    with pytest.raises(ValueError, match="finite and >= 0"):
        raster_margin_m(grid_config(), rho_m=-1.0, range_m=1.0, lidar_m=0.0)


# --- the nominal budget ----------------------------------------------------------------------------------------------
TRACK = {"lateral_m": 0.008, "yaw_rad": 0.02, "stop_m": 0.03}


def test_budget_carries_the_trackers_yaw_to_the_face_and_warns_past_m_eff():
    fit = nominal_fit()
    got = cr.c_budget(fit, recog=(0.010, 0.015, math.radians(1.5)), drift=(0.0, 0.0, 0.0), tracker=TRACK,
                      axle_to_fork_tip_m=1.29, target_m=0.18, blades=ft.NOMINAL_REAL_FORK["blades"])
    d_start = 1.29 + 0.10 + 0.015
    assert got["terms_m"]["tracker_yaw_at_face_m"] == pytest.approx(d_start * math.tan(0.02))
    assert got["budget_m"] == pytest.approx(0.010 + 0.0 + 0.008 + d_start * math.tan(0.02))
    assert got["yaw_deg"] == pytest.approx(math.degrees(0.02) + 1.5)
    reach = ft.max_reach_m(0.18, along_error_m=0.015 + 0.03, yaw_max_deg=got["yaw_deg"],
                           blades=ft.NOMINAL_REAL_FORK["blades"], lateral_offset_m=got["budget_m"])
    assert got["reach_m"] == pytest.approx(reach)
    need = got["budget_m"] + math.tan(math.radians(got["yaw_deg"])) * reach
    assert got["need_m"] == pytest.approx(need) and got["m_eff_m"] == pytest.approx(0.045)
    assert got["fits"] is (need <= 0.045) and got["warnings"] == ([] if need <= 0.045 else ["d7_budget"])


def test_budget_warns_when_the_drift_eats_the_room_and_never_refuses():
    got = cr.c_budget(nominal_fit(), recog=(0.010, 0.015, 0.0), drift=(0.030, 0.0, 0.0), tracker=TRACK,
                      axle_to_fork_tip_m=1.29, target_m=0.18, blades=ft.NOMINAL_REAL_FORK["blades"])
    assert got["fits"] is False and got["warnings"] == ["d7_budget"]


def test_budget_with_a_term_missing_warns_with_what_is_missing():
    got = cr.c_budget(nominal_fit(), recog=(0.010, 0.015, 0.0), drift=None, tracker=TRACK, axle_to_fork_tip_m=1.29,
                      target_m=0.18, blades=ft.NOMINAL_REAL_FORK["blades"])
    assert got["fits"] is None and got["missing"] == ["drift"] and got["warnings"] == ["d7_budget"]
    got = cr.c_budget(None, recog=(0.010, 0.015, 0.0), drift=(0, 0, 0), tracker=TRACK, axle_to_fork_tip_m=1.29,
                      target_m=0.18, blades=ft.NOMINAL_REAL_FORK["blades"])
    assert got["missing"] == ["fork_fit"] and got["warnings"] == ["d7_budget"]


def test_budget_small_errors_fit():
    got = cr.c_budget(nominal_fit(), recog=(0.002, 0.002, 0.0), drift=(0.0, 0.0, 0.0),
                      tracker={"lateral_m": 0.002, "yaw_rad": 0.002, "stop_m": 0.01}, axle_to_fork_tip_m=1.29,
                      target_m=0.18, blades=ft.NOMINAL_REAL_FORK["blades"])
    assert got["fits"] is True and got["warnings"] == []


# --- 10b-3b-2: the transition check ----------------------------------------------------------------------------------
FACE_ODOM = (1.5, 0.0, 0.0)


def frozen_region(cfg, *, recog=(0.01, 0.02, math.radians(1.0)), rho=2.0, age=3.0):
    """A registration's region record as ``RealLoop._c_region_of`` freezes it, at the identity correction."""
    drift = (0.0, 0.0, 0.0)
    err = cr.pose_error(recog, drift)
    pr = cr.pose_rect(FACE_ODOM, DEPTH, WIDTH, lateral_m=err[0], along_m=err[1], yaw_rad=err[2])
    margin = cr.raster_margin_m(cfg, rho_m=rho, range_m=rho + 0.3, lidar_m=0.3)["margin_m"]
    allowance = (max(drift[0], cr.DRIFT_FLOOR_M), max(drift[1], cr.DRIFT_FLOOR_M), max(drift[2], cr.DRIFT_FLOOR_RAD))
    return {"rect": list(cr.grow(pr, margin)), "pose_rect": list(pr), "recognition": list(recog),
            "allowance": list(allowance), "correction": [0.0, 0.0, 0.0],
            "sized_for": {"rho_m": rho, "age_s": age}}


def check(fz, cfg, *, correction=(0.0, 0.0, 0.0), placed=((0.4, 0.0, 0.0, 0.5),)):
    return cr.transition_check(fz, face_odom=FACE_ODOM, correction=correction, placed=placed, config=cfg,
                               lidar_m=0.3, depth_m=DEPTH, width_m=WIDTH)


def test_the_transition_check_passes_the_registration_unchanged():
    cfg = grid_config()
    fz = frozen_region(cfg)
    got = check(fz, cfg)
    assert got["why"] is None and cr.inside(fz["rect"], got["footprint"])


def test_a_correction_moving_the_face_past_the_allowance_is_exceeded():
    """The face moved 12 mm sideways by the correction since the registration (allowance 10 mm)."""
    cfg = grid_config()
    fz = frozen_region(cfg)
    assert check(fz, cfg, correction=(0.0, 0.008, 0.0))["why"] is None
    got = check(fz, cfg, correction=(0.0, 0.012, 0.0))
    assert (got["why"], got["detail"]) == ("c_region_exceeded", "allowance")


def test_a_scan_past_what_the_region_was_sized_for_is_exceeded():
    cfg = grid_config()
    fz = frozen_region(cfg, rho=1.5)
    far = ((-0.5, 0.0, 0.0, 0.5),)  # about 2.3 m from the outline's far corner
    got = check(fz, cfg, placed=far)
    assert (got["why"], got["detail"]) == ("c_region_exceeded", "sized_for")
    old = ((0.4, 0.0, 0.0, 3.5),)
    assert check(fz, cfg, placed=old)["detail"] == "sized_for"


def test_a_footprint_grown_past_the_frozen_rectangle_is_exceeded():
    cfg = grid_config()
    fz = frozen_region(cfg)
    fz["rect"] = list(cr.grow(fz["pose_rect"], 0.01))  # a region drawn for a far smaller margin than the scans need
    got = check(fz, cfg)
    assert (got["why"], got["detail"]) == ("c_region_exceeded", "outside")


def test_without_the_placed_scans_the_region_is_unknown_never_clear():
    cfg = grid_config()
    assert check(frozen_region(cfg), cfg, placed=None)["why"] == "c_region_unknown"


def test_no_placed_scan_needs_no_raster_margin():
    cfg = grid_config()
    got = check(frozen_region(cfg), cfg, placed=())
    assert got["why"] is None and got["margin_m"] == 0.0


# --- 10b-3b-2: the measured fit at the transition and on every insert write ------------------------------------------
FACE_MAP = (2.0, 0.5, 0.3)


def stand(along, lateral, yaw):
    """A rear-axle pose ``along`` / ``lateral`` in the face's axes and ``yaw`` off its heading."""
    fx, fy, fyaw = FACE_MAP
    c, s = math.cos(fyaw), math.sin(fyaw)
    return (fx + c * along - s * lateral, fy + s * along + c * lateral, fyaw + yaw)


def test_relative_pose_is_the_rear_in_the_face_axes():
    a, lat, yaw = cr.relative_pose(stand(-1.4, 0.02, 0.01), FACE_MAP)
    assert (a, lat, yaw) == (pytest.approx(-1.4), pytest.approx(0.02), pytest.approx(0.01))


def test_a_centred_stand_fits_and_an_offset_past_m_eff_is_lateral():
    fit = nominal_fit()
    recog = (0.005, 0.01, math.radians(0.5))
    assert cr.fit_check(fit, rear=stand(-1.4, 0.0, 0.0), face=FACE_MAP, recog=recog)["why"] is None
    got = cr.fit_check(fit, rear=stand(-1.4, fit.m_eff_m + 0.01, 0.0), face=FACE_MAP, recog=recog)
    assert got["why"] == "lateral" and got["offset_m"] == pytest.approx(fit.m_eff_m + 0.01)


def test_a_yaw_whose_end_of_interval_swings_the_blades_out_is_yaw():
    """Centred at the face plane but turned: the straight check passes, an end of the yaw interval does not."""
    fit = nominal_fit()
    recog = (0.0, 0.0, math.radians(1.0))
    reach = 1.4
    yaw = 0.21  # tan(0.21 + 1 deg) x the 0.2 m depth line passes the 45 mm m_eff; tan(0.21 - 1 deg) does not
    rear = stand(-reach, -math.tan(yaw) * reach, yaw)  # the centre line meets the face plane on the pallet's
    got = cr.fit_check(fit, rear=rear, face=FACE_MAP, recog=recog)
    assert got["why"] == "yaw" and got["yaw_interval_rad"][1] == pytest.approx(yaw + math.radians(1.0))


def test_the_envelope_widens_the_budget_and_the_interval():
    fit = nominal_fit()
    recog = (0.005, 0.0, 0.0)
    off = fit.m_eff_m - 0.010
    assert cr.fit_check(fit, rear=stand(-1.4, off, 0.0), face=FACE_MAP, recog=recog)["why"] is None
    got = cr.fit_check(fit, rear=stand(-1.4, off, 0.0), face=FACE_MAP, recog=recog, envelope=(0.008, 0.0))
    assert got["why"] == "lateral" and got["budget_m"] == pytest.approx(0.013)


def test_the_faces_along_error_is_carried_sideways_by_the_measured_yaw():
    """Codex 3b-1 impl r3 note: the face plane off by the recognition's along error moves where the centre line meets
    it by tan|yaw| x that error -- part of the lateral budget."""
    got = cr.fit_check(nominal_fit(), rear=stand(-1.4, 0.0, 0.03), face=FACE_MAP, recog=(0.005, 0.020, 0.0))
    assert got["budget_m"] == pytest.approx(0.005 + math.tan(0.03) * 0.020)


def test_no_fit_is_never_a_pass():
    assert cr.fit_check(None, rear=stand(-1.4, 0.0, 0.0), face=FACE_MAP, recog=(0, 0, 0))["why"] == "lateral"



def test_the_fit_budget_covers_the_crossing_from_the_stop_pose_with_the_plane_moved_by_the_along_error():
    """Codex 3b-2 r1 P1: a stop of 24 mm on an arc of 0.7 /m in front of a face whose along error is 55 mm -- the
    budget beyond the recognition's lateral covers where the centre line from the stop pose crosses the plane at
    its farthest (the old one, tan|yaw now| x along error, did not)."""
    s, k, e_along, reach = 0.024, 0.7, 0.055, 1.30
    psi = k * s
    env = ((1.0 - math.cos(psi)) / k, psi)
    got = cr.fit_check(None, rear=(0.0, 0.0, 0.0), face=(reach, 0.0, 0.0), recog=(0.0, e_along, 0.0), envelope=env)
    xr, yr = math.sin(psi) / k, (1.0 - math.cos(psi)) / k  # the stop pose on the arc
    crossing = yr + math.tan(psi) * (reach + e_along - xr)  # the plane at its farthest
    assert got["budget_m"] >= crossing
    old = env[0] + math.tan(psi) * reach
    assert old < crossing  # the counterexample the old budget missed


@pytest.mark.parametrize("lens_m, short_m", [(0.4, 0.022), (0.5, 0.022), (0.75, 0.0295), (1.0, 0.037), (1.1, 0.045)])
def test_the_approach_keeps_off_a_face_nearer_than_it_was_read(lens_m, short_m):
    """The camera reads the face farther than it stands, the more the farther off (README of 2026-12-23): the outline
    the approach keeps clear of comes nearer by what the reading's own along term does not hold, and by nothing else."""
    face, err = (2.0, 1.0, 0.4), (0.02, 0.025, 0.035)
    rect = cr.pose_rect(face, 0.295, 0.455, lateral_m=err[0], along_m=err[1], yaw_rad=err[2])
    got = cr.approach_rect(rect, lens_m, 0.015)
    more = short_m - 0.015
    c, s = math.cos(0.4), math.sin(0.4)
    assert got[2] == pytest.approx(rect[2] + more) and (got[3], got[4]) == (rect[3], rect[4])
    assert (got[0] - rect[0]) * c + (got[1] - rect[1]) * s == pytest.approx(-more / 2)  # the back edge where it was
    assert -(got[0] - rect[0]) * s + (got[1] - rect[1]) * c == pytest.approx(0.0, abs=1e-12)


def test_a_wide_along_spread_already_holds_the_nearer_face():
    rect = (0.0, 0.0, 0.4, 0.5, 0.0)
    assert cr.approach_rect(rect, 1.0, 0.05) == rect


def test_the_lens_to_face_distance_is_the_lens_s_own_for_a_turned_pallet():
    """Codex PR 1109 round 1: the axle's distance less the camera's place on it is short of a turned face."""
    face = (2.009, 0.0, math.radians(9.0))
    assert cr.lens_to_face_m((0.0, 0.0, 0.0), (0.959, 0.0), face) == pytest.approx(1.05 * math.cos(face[2]), abs=1e-9)
    assert cr.lens_to_face_m((0.0, 0.0, 0.0), (0.959, 0.1), face) == pytest.approx(
        1.05 * math.cos(face[2]) - 0.1 * math.sin(face[2]), abs=1e-9)
