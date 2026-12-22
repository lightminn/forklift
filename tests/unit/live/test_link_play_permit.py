"""The stop arc's outline and the scan placement's yaw bound with the measured play table
(docs/plans/2026-12-22-operating-link-play.md 2b)."""

import dataclasses
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from forklift_core import kernels
from forklift_core.control.drive_permission import DrivePermission, arc_poses, in_shape
from forklift_core.live import real_run as rr
from forklift_core.perception.obstacle_grid import OCCUPIED
from forklift_core.plant import steer_link as sl

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plant"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "control"))
from test_drive_permission import BODY, CONFIG, FOOT, STRAIGHT, set_cell, snapshot  # noqa: E402
from test_real_layer import ask, layer, wall  # noqa: E402
from test_real_run import InlineJobs, RealChannels, base_prep  # noqa: E402,F401
from test_real_run_play import _assemble  # noqa: E402
from test_real_run_steer_link import _linked  # noqa: E402

R = math.hypot(FOOT.front_m, FOOT.half_width_m)
NARROW = dataclasses.replace(CONFIG, envelope_offset_m=0.0)


def _swept(cell_xy, k, slack, cap=0.15):
    """Whether any arc within ``slack`` of ``k`` puts the outline on the point inside the stop."""
    length = CONFIG.stopping.distance_m(cap)
    for dk in np.linspace(-slack, slack, 9):
        poses, _ = arc_poses((0.0, 0.0, 0.0), k + dk, 1, length, 0.01)
        if any(in_shape(*cell_xy, tuple(p), FOOT) for p in poses):
            return True
    return False


@pytest.fixture(params=("reference", "numpy", "numba"))
def mode(request):
    if request.param == "numba":
        pytest.importorskip("numba")
    previous = kernels.set_mode(request.param)
    yield request.param
    kernels.set_mode(previous)


def test_the_stop_arc_covers_every_arc_within_the_slack(mode):
    """A point the outline reaches only on an arc the wheels may really hold blocks; without the slack it does not."""
    slack, hit = 0.15, 0
    for k in np.arange(-0.3, 0.31, 0.05):
        for x, y in ((x, y) for x in (0.925, 1.125, 1.225, 1.275) for y in (-0.425, -0.375, 0.375, 0.425)):
            # the cell's nearest point to the outline: ``_swept`` is of points, the walk of cells
            if not _swept((x, y - math.copysign(0.025, y)), k, slack):
                continue
            snap = snapshot()
            set_cell(snap, x, y, OCCUPIED)
            perm = DrivePermission(NARROW)
            hit += perm.check_arc(snap, (0, 0, 0), k, 1, FOOT, BODY, 0.15).blocked is None
            assert perm.check_arc(snap, (0, 0, 0), k, 1, FOOT, BODY, 0.15,
                                  curvature_slack_inv_m=slack).blocked == "occupied", (k, x, y)
    assert hit > 3  # the slack found cells the bare arc passes


def test_the_slack_widens_nothing_where_the_truck_stands():
    """A cell beside the outline at the start does not hold a standing truck: the widening grows with the arc."""
    perm = DrivePermission(NARROW)
    length = NARROW.stopping.distance_m(0.15) + NARROW.step_m
    assert perm._margin(0.0, 0.0, *perm.arc_slack(length, FOOT, 0.15)) == 0.0
    assert perm._margin(length, 0.0, *perm.arc_slack(length, FOOT, 0.15)) == pytest.approx(
        (length ** 2 / 2 + R * length) * 0.15)


def test_a_faster_ask_and_a_longer_outline_are_widened_more():
    perm = DrivePermission(NARROW)
    longer = dataclasses.replace(FOOT, front_m=FOOT.front_m + 0.17)
    assert perm.arc_slack(0.10, FOOT, 0.1)[0] < perm.arc_slack(0.15, FOOT, 0.1)[0] < perm.arc_slack(0.15, longer, 0.1)[0]


def test_allowed_speed_hands_the_slack_to_the_stop_arc_and_not_to_the_path():
    snap, perm = snapshot(), DrivePermission(NARROW)
    seen = []
    perm.check_arc = lambda *a, **kw: seen.append(kw) or DrivePermission.check_arc(perm, *a, **kw)
    perm.update(snap, STRAIGHT, FOOT, BODY, current_pose=(0.0, 0.0, 0.0))
    kw = dict(current_pose=(0.0, 0.0, 0.0), curvature_inv_m=0.0, direction=1, footprint=FOOT, own_footprint=BODY,
              speed_cap_mps=0.15)
    perm.allowed_speed(0.05, {"low": 0.05}, **kw)
    assert "arc_extra_m" not in perm.last_answer
    perm.allowed_speed(0.05, {"low": 0.05}, curvature_slack_inv_m=0.1, **kw)
    assert seen == [{}, {"curvature_slack_inv_m": 0.1}]
    length = NARROW.stopping.distance_m(0.15) + NARROW.step_m
    assert perm.last_answer["arc_extra_m"] == pytest.approx((length ** 2 / 2 + R * length) * 0.1)


def test_the_layer_asks_with_how_far_the_wheels_may_be_from_the_arc():
    lay = layer()
    seen = []
    lay.permission.allowed_speed = lambda *a, **kw: seen.append(kw.get("curvature_slack_inv_m")) or (0.1, "ok")
    lay.add_scan(wall(0.0), 0.12)
    lay.place_pending(0.15)
    ask(lay, 0.15)
    lay.flush(0.15)
    lay.worker.step()
    lay.install_ready(0.17)

    def limit(k):
        return lay.limit(0.18, current_pose=(0.0, 0.0, 0.0), curvature_inv_m=k, direction=1, loaded=False, cap_mps=0.1)

    assert limit(0.1) == (0.1, "ok")
    lay.wheel_band = lambda: (-0.05, 0.30)
    for k in (0.1, 0.4):
        limit(k)
    assert seen == [None, pytest.approx(0.20), pytest.approx(0.45)]


# --- the assembly ---------------------------------------------------------------------------------------------------
def test_with_the_table_the_run_reads_the_band_and_the_strong_trucks_yaw(base_prep):
    prep = _linked(base_prep)
    run, events = _assemble(prep)
    play, lay = prep.kin.play, run.loop.real_layer
    q = run.loop._measured_steering()
    assert lay.wheel_band() == play.curvature_band(math.nan if q is None else q)
    assert run.loop.kappa_max == pytest.approx(play.curvature_max(0.3616)) and run.loop.kappa_max > 0.5
    row, = [e for e in events if e.get("t") == "steer_link"]
    assert row["scan_curvature_inv_m"] == pytest.approx(run.loop.kappa_max)
    assert 0.010 < row["permit_extra_m"]["empty"] < row["permit_extra_m"]["loaded"] < 0.060
    assert "permit_wider" in row["warnings"]
    # the age table takes the same yaw bound the scans are held to
    plain, _ = _assemble(dataclasses.replace(base_prep, channels=RealChannels(), jobs=InlineJobs()))
    assert plain.loop.kappa_max == pytest.approx(0.3616) and plain.loop.real_layer.wheel_band is None
    wide = lay.grid_config.error.yaw_rad[0] - plain.loop.real_layer.grid_config.error.yaw_rad[0]
    assert wide > 0.0 and wide / plain.loop.v_scan_mps == pytest.approx(
        (run.loop.kappa_max - 0.3616) * (2 * 0.1 + run.loop.state_delay_s), rel=1e-3)


def test_a_strong_trucks_scans_are_placed_at_the_operating_speed():
    """docs/plans 2b: at AUTO's range and a table 15 % and 1 deg strong the old bound refused every scan from 0.115 m/s
    on; with the table's they are placed up to the operating 0.12 m/s."""
    from test_real_play_loop import CFG, _yaw_oks

    link = sl.load()
    from forklift_core.plant.link_play import LinkPlay

    p = LinkPlay(link, CFG.steering)
    strong = p.curvature_max(0.3616)
    est = CFG.steering.angle(0.3616)
    args = dict(dt=0.01, n=50, steering_rad=est, curvature=strong)
    assert not any(y for _, y in _yaw_oks(est, 0.12, 0.225, 0.3616, **args))
    assert all(y for _, y in _yaw_oks(est, 0.12, 0.225, strong, **args))
