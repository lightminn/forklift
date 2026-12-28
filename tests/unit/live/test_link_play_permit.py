"""The stop arc's outline and the scan placement's yaw bound with the measured play table
(docs/plans/2026-12-22-operating-link-play.md 2b)."""

import dataclasses
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from forklift_core import kernels
from forklift_core.control.drive_permission import DrivePermission, arc_poses, in_shape
from forklift_core.hostclock import mono_budget_s
from forklift_core.live import real_run as rr
from forklift_core.live.output_book import Frame
from forklift_core.live.real_layer import (
    RHO_BANDS_M,
    V_SCAN_SHARE,
    V_SCAN_SHARE_PLAIN,
    free_reach_m,
    real_layer_configs,
    scan_motion_s,
)
from forklift_core.mcu_link.messages import FaultFlag
from forklift_core.perception.obstacle_grid import OCCUPIED, AgeErrorTable
from forklift_core.plant import steer_link as sl
from forklift_core.plant.link_play import LinkPlay

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plant"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "control"))
from test_drive_permission import BODY, CONFIG, FOOT, STRAIGHT, set_cell, snapshot  # noqa: E402
from test_real_layer import ask, layer, wall  # noqa: E402
from test_real_play_loop import CFG  # noqa: E402
from test_real_run import InlineJobs, RealChannels, base_prep  # noqa: E402,F401
from test_real_run_play import _assemble  # noqa: E402
from test_real_run_steer_link import _linked  # noqa: E402

R = math.hypot(FOOT.front_m, FOOT.half_width_m)
NARROW = dataclasses.replace(CONFIG, envelope_offset_m=0.0)


def _swept(cell_xy, k, slack, cap=0.15, direction=1):
    """Whether any arc within ``slack`` of ``k`` puts the outline on the point inside the stop."""
    length = CONFIG.stopping.distance_m(cap)
    for dk in np.linspace(-slack, slack, 9):
        poses, _ = arc_poses((0.0, 0.0, 0.0), k + dk, direction, length, 0.01)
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


def test_a_reverse_stop_arc_covers_the_slack_too():
    """Backing, the nose swings: the cells beside it."""
    slack, hit = 0.15, 0
    for k in np.arange(-0.3, 0.31, 0.1):
        for x, y in ((x, y) for x in (1.025, 1.125, 1.225) for y in (-0.425, -0.375, 0.375, 0.425)):
            if not _swept((x, y - math.copysign(0.025, y)), k, slack, direction=-1):
                continue
            snap = snapshot()
            set_cell(snap, x, y, OCCUPIED)
            perm = DrivePermission(NARROW)
            hit += perm.check_arc(snap, (0, 0, 0), k, -1, FOOT, BODY, 0.15).blocked is None
            assert perm.check_arc(snap, (0, 0, 0), k, -1, FOOT, BODY, 0.15,
                                  curvature_slack_inv_m=slack).blocked == "occupied", (k, x, y)
    assert hit > 1


def test_a_wheel_pushed_across_the_play_is_inside_the_speed_allowed():
    """Codex 2b r1 P1's case: the motor held at -9 deg, the estimate -0.090 1/m on the branch it came down on; pushed to
    the other branch the nose's corner enters the cell within the stop of 0.12 m/s."""
    play = LinkPlay(sl.load(), CFG.steering)
    for q in range(0, -10, -1):
        play.measured(math.radians(q))
    q = math.radians(-9.0)
    k = CFG.steering.curvature(play.wheel(q))
    stop = dataclasses.replace(CONFIG.stopping, latency_s=0.50, decel_mps2=0.5)
    snap = snapshot()
    set_cell(snap, 1.370, -0.4302, OCCUPIED)

    def allowed(slack):
        perm = DrivePermission(dataclasses.replace(CONFIG, stopping=stop, envelope_offset_m=0.01, step_m=0.02))
        perm.update(snap, STRAIGHT, FOOT, BODY, current_pose=(0.0, 0.0, 0.0))
        return perm.allowed_speed(0.05, {"low": 0.05}, current_pose=(0.0, 0.0, 0.0), curvature_inv_m=k, direction=1,
                                  footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.12,
                                  curvature_slack_inv_m=slack)[0]

    low, high = play.curvature_band(q)
    assert allowed(0.0401) > 0.10 and allowed(max(high - k, k - low)) < 0.03  # 0.0401: the one branch's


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

    def band(*angles):  # the motor may be 0.02 rad past any of them, as in B's and C's bounds, within its own range
        if not all(map(math.isfinite, angles)):
            return play.curvature_band(math.nan)
        return play.curvature_band(max(min(angles) - 0.02, -play.q_max), min(max(angles) + 0.02, play.q_max))

    assert lay.wheel_band() == band(math.nan)  # nothing read yet: any angle
    step = 0.02  # rad: what this tick may turn (Codex 2b r2 P2-2)
    run.loop.host = SimpleNamespace(state=SimpleNamespace(steering_rad=math.radians(12.5), fault_flags=0))
    assert lay.wheel_band() == band(math.radians(12.5) - step, math.radians(12.5) + step)
    run.loop.steering_command = np.array([math.radians(14.2)])  # still being turned to (Codex 2b r1 P2)
    assert lay.wheel_band() == band(math.radians(12.5), math.radians(14.2) + step)
    # a DRIVE back to +12.5 deg written, the one to +14.2 still the MCU's (r2 P2-1); then its time is over
    run.loop.steering_command = np.array([math.radians(12.5)])
    now = int(run.loop.clock())
    run.loop.book.confirmed = Frame(7, None, None, now + 10**9, 0.0, 0.0, (math.radians(14.2),), 0.0, True)
    assert lay.wheel_band() == band(math.radians(12.5) - step, math.radians(14.2))
    run.loop.book.confirmed.expires_ns = now - 1
    assert lay.wheel_band() == band(math.radians(12.5) - step, math.radians(12.5) + step)
    run.loop.book.frames = [Frame(8, None, None, now + 10**9, 0.0, 0.0, (math.radians(-9.0),), 0.0, True)]
    assert lay.wheel_band() == band(math.radians(-9.0), math.radians(12.5) + step)
    run.loop.book.frames = [Frame(8, None, None, now + 10**9, 0.0, 0.0, (math.radians(-9.0),), 0.0, False)]
    assert lay.wheel_band()[0] == band(math.radians(-9.0))[0]  # a standing DRIVE turns the motor too
    run.loop.book.frames = []
    # the path's request known: only that way, and not at all where the wheels already are (Codex 2b r3)
    run.loop._steer_wanted = 0.3
    assert lay.wheel_band() == band(math.radians(12.5), math.radians(12.5) + step)
    run.loop._steer_wanted = prep.kin.cfg.steering.curvature(play.wheel(math.radians(12.5)))
    assert lay.wheel_band() == band(math.radians(12.5))
    run.loop._steer_wanted = None
    run.loop.steering_command = np.array([math.radians(30.0)])  # no new target goes past the cut
    assert lay.wheel_band() == band(math.radians(12.5), math.radians(30.0))
    run.loop.host.state.fault_flags = int(FaultFlag.STEER_SENSOR_INVALID)
    assert lay.wheel_band() == band(math.nan)
    assert run.loop.kappa_max == pytest.approx(play.curvature_max(0.3616)) and run.loop.kappa_max > 0.5
    row, = [e for e in events if e.get("t") == "steer_link"]
    assert row["scan_curvature_inv_m"] == pytest.approx(run.loop.kappa_max)
    assert 0.010 < row["permit_extra_m"]["empty"] < row["permit_extra_m"]["loaded"] < 0.075  # the stop's length at 0.20 m/s: 0.053 at 0.15, 2 cm longer with the 0.20 s budget
    assert "permit_wider" in row["warnings"]
    # the age table takes the same yaw bound the scans are held to
    plain, _ = _assemble(dataclasses.replace(base_prep, channels=RealChannels(), jobs=InlineJobs()))
    assert plain.loop.kappa_max == pytest.approx(0.3616) and plain.loop.real_layer.wheel_band is None
    wide = lay.grid_config.error.yaw_rad[0] - plain.loop.real_layer.grid_config.error.yaw_rad[0]
    assert run.loop.v_scan_mps == pytest.approx(V_SCAN_SHARE * run.loop.max_speed_mps)
    assert plain.loop.v_scan_mps == pytest.approx(V_SCAN_SHARE_PLAIN * plain.loop.max_speed_mps)
    assert wide > 0.0 and wide == pytest.approx(
        (run.loop.kappa_max * run.loop.v_scan_mps - 0.3616 * plain.loop.v_scan_mps)
        * scan_motion_s(run.loop.real_layer.scan_period_s, run.loop.state_delay_s), rel=1e-3)


CAP_MPS = yaml.safe_load((rr.REPO / "config/real/s10a.yaml").read_text())["max_speed_mps"]  # the registration's


def _operating_grid(prep, play, budget_s=None):
    """The layer's grid and stop at the operating run's own numbers: the budget file's latency (or ``budget_s``),
    lidar.yaml's scan period, the converted STATE delay, the scans' speed bound at the registration's cap and the table's
    yaw bound."""
    if budget_s is None:
        budget_s = yaml.safe_load((rr.REPO / "config/real/obstacle_layer.yaml").read_text())["latency_budget"]["seconds"]
    layer_ = yaml.safe_load((rr.REPO / "config/real/obstacle_layer_real.yaml").read_text())
    age = json.loads((rr.REPO / layer_["odometry_age"]).read_text())
    period = float(yaml.safe_load((rr.REPO / "config/real/lidar.yaml").read_text())["timing"]["scan_period_s"])
    table = AgeErrorTable(tuple(age["ages_s"]), tuple(age["cumulative_position_m"]), tuple(age["cumulative_yaw_rad"]))
    hall = SimpleNamespace(x_min_m=-2.0, x_max_m=8.0, y_min_m=-3.5, y_max_m=3.5)
    grid, perm = real_layer_configs(layer_, error_table=table, budget_s=float(budget_s),
                                    scan_period_s=period, state_delay_s=mono_budget_s(rr.RUN_STATE_DELAY_S),
                                    v_scan_mps=V_SCAN_SHARE * CAP_MPS, kappa_max_inv_m=play.curvature_max(0.3616), hall=hall)
    load = prep.geometry.loaded_footprint
    ahead = perm.stopping.distance_m(CAP_MPS) + perm.step_m  # what a leg's entry asks (RealLayer.next_leg_blocked)
    return grid, math.hypot(load.front_m + ahead, load.half_width_m) + grid.half_diagonal_m


@pytest.mark.parametrize("budget_s", [None, 0.20])  # the file's, and the bridge's: a slower Jetson keeps it
def test_with_the_table_a_loaded_truck_still_sees_free_ground_past_its_load(base_prep, budget_s):
    """Mock day 31888 (2026-12-23): the table's wider yaw bound put the 1.5-2.5 m band's shrink over the cap, nothing past
    1.5 m of the rear axle was FREE, and a loaded truck (front 1.56 m) held ``unknown`` for ever. The band is split, the
    shrink still each part's own outer edge's and the cap as it was."""
    grid, need = _operating_grid(base_prep, _linked(base_prep).kin.play, budget_s)
    assert free_reach_m(grid) >= need and grid.free_r_cap_m == 0.20
    one = dataclasses.replace(grid, rho_bands_m=(1.5, 2.5, 3.25, 4.0))
    assert free_reach_m(one) < need  # one band: too short


def test_a_use_age_past_the_error_table_has_no_free_reach(base_prep):
    grid, _ = _operating_grid(base_prep, _linked(base_prep).kin.play)
    short = AgeErrorTable((0.0, 0.4), (0.0, 0.0), (0.0, 0.0))
    assert short.at(grid.use_age_s) is None and free_reach_m(dataclasses.replace(grid, error=short)) == 0.0


def test_every_run_splits_the_band_and_one_with_the_table_says_its_reach(base_prep):
    run, events = _assemble(_linked(base_prep))
    grid = run.loop.real_layer.grid_config
    row, = [r for r in events if r.get("t") == "steer_link"]
    assert grid.rho_bands_m == RHO_BANDS_M and row["free_reach_m"] == free_reach_m(grid)
    assert "free_reach_short" not in row["warnings"]
    plain, _ = _assemble(dataclasses.replace(base_prep, channels=RealChannels(), jobs=InlineJobs()))
    assert plain.loop.real_layer.grid_config.rho_bands_m == RHO_BANDS_M


def test_a_strong_trucks_scans_are_placed_at_the_operating_speed():
    """docs/plans 2b: at AUTO's range and a table 15 % and 1 deg strong the old bound refused every scan from 0.115 m/s
    on; with the table's they are placed up to the operating 0.12 m/s."""
    from test_real_play_loop import _yaw_oks

    p = LinkPlay(sl.load(), CFG.steering)
    strong = p.curvature_max(0.3616)
    est = CFG.steering.angle(0.3616)
    args = dict(dt=0.01, n=50, steering_rad=est, curvature=strong)
    assert not any(y for _, y in _yaw_oks(est, 0.12, 0.225, 0.3616, **args))
    assert all(y for _, y in _yaw_oks(est, 0.12, 0.225, strong, **args))


def test_scans_are_placed_on_the_sharpest_curve_at_the_speed_cap():
    """Codex 2026-12-24 P2-3: at 0.20 m/s the encoders' yaw rate with its error (0.163 rad/s on the strong side) was over
    the bound at 1.5 x the cap: every scan of a held curve dropped, the map old, the truck stopped."""
    from test_real_play_loop import _yaw_oks

    strong = LinkPlay(sl.load(), CFG.steering).curvature_max(0.3616)
    est = CFG.steering.angle(0.3616)
    for kappa, share in ((strong, V_SCAN_SHARE), (0.3616, V_SCAN_SHARE_PLAIN)):
        args = dict(dt=0.01, n=50, steering_rad=est, curvature=kappa)
        assert all(y for _, y in _yaw_oks(est, CAP_MPS, share * CAP_MPS, kappa, **args))
        assert not all(y for _, y in _yaw_oks(est, CAP_MPS, 1.5 * CAP_MPS, kappa, **args))


def test_the_ticks_own_steering_is_inside_what_the_permit_was_asked_with(base_prep):
    """Real slews from the last angle written, over the motor's range and the path's curvatures: the frame's angle is
    one of ``steer_reach``'s or between them."""
    prep = _linked(base_prep)
    run, _ = _assemble(prep)
    kin, loop = prep.kin, run.loop
    for q in np.radians([-28.0, -9.0, -0.7, 2.2, 12.5, 29.5]):
        for k in (-0.36, -0.1, 0.0, 0.05, 0.36):
            loop.host = SimpleNamespace(state=SimpleNamespace(steering_rad=float(q), fault_flags=0))
            loop.steering_command, loop._steer_wanted = np.array([float(q)]), k
            reach, sent = loop.steer_reach(), np.array([float(q)])
            kin.slew_steering(sent, np.array([kin.play.motor_target(kin.steering_targets(k)[0], float(q))]), 0.02)
            assert min(reach) - 1e-12 <= sent[0] <= max(reach) + 1e-12


def test_past_the_angles_known_the_motor_may_be_its_response_further_within_its_range(base_prep):
    play = _linked(base_prep).kin.play
    q, end = math.radians(12.5), play.q_max
    low, high = play.curvature_band(q)
    wide = play.curvature_band(q, past=0.02)
    assert wide[0] < low and wide[1] > high
    assert wide == play.curvature_band(q - 0.02, q + 0.02)
    assert play.curvature_band(end, past=0.02) == play.curvature_band(end - 0.02, end)  # no farther than it goes
    assert play.curvature_band(math.nan, past=0.02) == play.curvature_band(math.nan)


def test_a_wall_near_by_is_drawn_as_far_off_as_the_page_says(base_prep):
    """console/web/js/moves.js ``WALLS``: how far off a wall may be from where a scan of the operating run shows it, the
    planner's (the table's error, at the cap) and the drive permission's, from 1.5 m."""
    import re

    text = (rr.REPO / "console/web/js/moves.js").read_text(encoding="utf-8")
    beside = float(re.search(r"beside: FRONT\.near\.half \+ ([0-9.]+),", text).group(1))
    grid, _ = _operating_grid(base_prep, _linked(base_prep).kin.play)
    from forklift_core.perception.obstacle_grid import ObstacleGrid

    drawn = ObstacleGrid(grid).radius_m(grid.free_max_age_s, 1.5)
    assert beside - 0.04 <= drawn <= beside + 0.01, drawn
