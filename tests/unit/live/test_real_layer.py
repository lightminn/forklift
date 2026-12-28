"""docs/design/2026-11-19-real-safety-wiring.md 1-2 (stage 5a): the real obstacle layer -- configs with B and the
scan timing error, scans placed or dropped, a refresh as a request, installs keyed on the whole request, the
watchdog's deadlines, the exemption, the planning grid's pallet split."""

import math
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from forklift_core.live.inside_free_gate import CleanScanGate
from forklift_core.live.real_layer import FIRST_MAP_MAX_S, LayerKey, ManualWorker, RealLayer, RealScan, real_layer_configs
from forklift_core.perception.obstacle_grid import OCCUPIED, AgeErrorTable, compose
from forklift_core.planning.geometry import Footprint

from test_teleop_bridge_cycle import MS  # noqa: F401 -- the shared test conventions

ROOT = __import__("pathlib").Path(__file__).resolve().parents[3]
LAYER = yaml.safe_load((ROOT / "config/real/obstacle_layer_real.yaml").read_text())
OFF = {**LAYER, "grid": {**LAYER["grid"], "inside_free_observed": False}}
TABLE = AgeErrorTable((0.1, 0.2, 0.3, 1.0, 3.0), (0.024, 0.030, 0.039, 0.091, 0.141),
                      (0.014, 0.022, 0.026, 0.039, 0.059))
HALL = SimpleNamespace(x_min_m=-2.0, x_max_m=6.0, y_min_m=-3.0, y_max_m=3.0)
ANGLES = np.linspace(-math.pi, math.pi, 720, endpoint=False)
B, PERIOD = 0.10, 0.10
BODY = Footprint(0.30, 0.20, 0.25)


def configs(**kw):
    args = dict(error_table=TABLE, budget_s=B, scan_period_s=PERIOD, state_delay_s=0.03, v_scan_mps=0.225,
                kappa_max_inv_m=0.5, hall=HALL)
    args.update(kw)
    return real_layer_configs(LAYER, **args)


def layer(placer=None):
    grid, perm = configs()
    return RealLayer(grid, perm, sensors={"lidar": ((0.0, 0.0, 0.0), True, {"measured": False})}, unloaded=BODY,
                     loaded=BODY, body=BODY,
                     placer=placer or (lambda a, b: (0.0, 0.0, 0.0)), budget_s=B, overdue_end_s=1.0,
                     scan_period_s=PERIOD, scan_max_age_s=0.35, worker=ManualWorker())


def wall(first_s, x=3.0, valid=None):
    r = np.full(len(ANGLES), np.inf)
    front = np.abs(ANGLES) < math.radians(40)
    r[front] = x / np.cos(ANGLES[front])
    v = np.ones(len(ANGLES), bool) if valid is None else valid
    return RealScan("lidar", first_s, first_s + PERIOD, ANGLES, r, v, np.zeros(len(ANGLES), bool),
                    np.full(len(ANGLES), np.inf))


def ask(lay, t, version=0, path=None):
    lay.refresh(t, (0.0, 0.0, 0.0), version, current_pose=(0.0, 0.0, 0.0),
                path_ahead=np.array([[0.0, 0.0, 0.0], [0.5, 0.0, 0.0]]) if path is None else path, loaded=False)


def test_the_configs_take_b_and_the_scan_timing_error():
    grid, perm = configs()
    assert math.isclose(grid.use_age_s, LAYER["grid"]["free_max_age_s"] + B)
    assert perm.evidence_max_age_s == grid.use_age_s
    assert math.isclose(perm.stopping.latency_s, LAYER["permission"]["latency_s"] + PERIOD + B)
    dt = PERIOD + 0.03  # one revolution (both ends' error in it) and a STATE's delay
    assert math.isclose(grid.error.position_m[0], TABLE.position_m[0] + 0.225 * dt)
    assert math.isclose(grid.error.yaw_rad[0], TABLE.yaw_rad[0] + 0.225 * 0.5 * dt)


def test_the_inside_rule_is_clean_scan_in_the_real_file_and_read_strictly():
    # the real layer file frees the inside for clean bare-fork scans only (2026-12-24), never run-wide; the key takes a
    # real boolean, the 4b mapping or that one word (a quoted "false" would read True through bool()) and the grid's
    # positional fields keep their order
    assert LAYER["grid"]["inside_free_observed"] == "clean_scan"
    assert configs()[0].inside_free_observed is False
    args = dict(error_table=TABLE, budget_s=B, scan_period_s=PERIOD, state_delay_s=0.03, v_scan_mps=0.225,
                kappa_max_inv_m=0.5, hall=HALL)
    on = {**LAYER, "grid": {**LAYER["grid"], "inside_free_observed": True}}
    assert real_layer_configs(on, **args)[0].inside_free_observed is True
    for bad in ("false", "true", 1, None):
        with pytest.raises(ValueError, match="inside_free_observed"):
            real_layer_configs({**LAYER, "grid": {**LAYER["grid"], "inside_free_observed": bad}}, **args)
    from forklift_core.perception.obstacle_grid import GridConfig
    names = [f.name for f in __import__("dataclasses").fields(GridConfig)]
    assert names[-1] == "inside_free_observed" and names[-2] == "range_bound_model"


def test_the_hil_run_turns_the_inside_rule_on_and_the_real_run_keeps_the_file():
    # the synthetic HIL run's scans have no self mask to confirm, so it runs the rule; the operating REAL run and a
    # replay take the file's value (off until the real-scan check on the hardware day)
    from forklift_core.live.real_run import layer_grid_for
    from forklift_core.mcu_link.build_policy import Client

    grid, _ = configs()
    assert layer_grid_for(grid, Client.HIL, replay=False).inside_free_observed is True
    assert layer_grid_for(grid, Client.REAL, replay=False) is grid
    # a replay of recorded real scans runs on a HIL client and keeps the file's value, off or on
    assert layer_grid_for(grid, Client.HIL, replay=True) is grid
    on = __import__("dataclasses").replace(grid, inside_free_observed=True)
    assert layer_grid_for(on, Client.HIL, replay=True) is on


def test_refresh_is_a_request_and_a_result_installs_only_on_the_current_key():
    lay = layer()
    lay.add_scan(wall(1.0), 1.0)
    assert lay.refresh(1.1, (0.0, 0.0, 0.0), 0, current_pose=(0, 0, 0), path_ahead=None, loaded=False) is None
    assert lay.limit(1.15, current_pose=(0, 0, 0), curvature_inv_m=0.0, direction=1, loaded=False,
                     cap_mps=0.1)[1] == "snapshot_installing"
    lay.worker.step()
    lay.exempt = (2.9, 0.0, 0.2, 0.4, 0.0)  # the key moves on before the result is installed
    lay.install_ready(1.2)
    assert lay.counts["stale_results"] == 1 and lay.installing()
    ask(lay, 1.2)
    lay.worker.step()
    assert lay.install_ready(1.21) == 1 and not lay.installing()
    assert lay.installed_key() == LayerKey(0, 1, None, (), False)


def test_the_first_scan_asks_for_the_first_snapshot_itself():
    lay = layer()
    assert lay.current_key() is None
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    assert lay.install_ready(1.15) == 1 and lay.snapshot is not None


def test_a_scan_not_placed_is_dropped_and_a_sparse_one_is_taken():
    lay = layer(placer=lambda a, b: None)
    assert lay.add_scan(wall(1.0), 1.0) is None  # waiting for the odometry to reach past its last beam
    lay.install_ready(1.05)
    assert lay.counts["scans_dropped"] == 0
    lay.install_ready(1.2)  # waited over place_wait_s: dropped
    assert lay.counts["scans_dropped"] == 1 and not lay.grid.scans
    lay = layer()  # a sparse scan is taken (bundle 5a, user 2026-12-06: warned and recorded, not dropped)
    valid = np.zeros(len(ANGLES), bool)
    valid[np.abs(ANGLES) < math.radians(20)] = True
    assert lay.add_scan(wall(1.0, valid=valid), 1.0) is None
    assert lay.counts["scans_dropped"] == 0 and lay.counts["scans_sparse"] == 1 and lay.grid.scans


def test_invalid_beams_neither_mark_nor_clear():
    lay = layer()
    valid = np.ones(len(ANGLES), bool)
    valid[np.abs(ANGLES) < math.radians(20)] = False  # the beams straight ahead read nothing (wider than closing)
    lay.add_scan(wall(1.0, valid=valid), 1.0)
    lay.worker.step()
    lay.install_ready(1.15)
    snap = lay.snapshot
    i = int((3.0 - snap.origin_x_m) / snap.resolution_m)
    j = int((0.0 - snap.origin_y_m) / snap.resolution_m)
    assert snap.state[i, j] != OCCUPIED


def test_a_dropped_scan_keeps_its_deadline_until_a_newer_result_is_installed():
    calls = {"n": 0}

    def placer(a, b):
        calls["n"] += 1
        return None if calls["n"] == 2 else (0.0, 0.0, 0.0)

    lay = layer(placer)
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    assert lay.watchdog(1.12) is None
    lay.add_scan(wall(1.1), 1.2)  # dropped: its deadline 1.2 + 0.1
    assert lay.watchdog(1.31) == "layer_overdue"
    lay.add_scan(wall(1.2), 1.32)
    lay.worker.step()
    lay.install_ready(1.33)
    assert lay.watchdog(1.34) is None


def test_a_scan_that_never_arrives_holds_the_wait_until_a_later_result_is_installed():
    lay = layer()
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    assert lay.watchdog(1.25) is None
    assert lay.watchdog(1.31) == "layer_overdue"  # expected by 1.1 + 0.1 + 0.1
    lay.add_scan(wall(1.2), 1.33)  # a late receipt alone does not release it
    assert lay.watchdog(1.34) == "layer_overdue"
    lay.worker.step()
    lay.install_ready(1.35)
    assert lay.watchdog(1.36) is None


def test_a_result_first_used_late_waits_and_the_next_timely_one_releases():
    lay = layer()
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.25)
    assert lay.watchdog(1.25) == "layer_overdue"  # first used 0.25 s after its first beam (> period + B)
    lay.add_scan(wall(1.2), 1.3)
    lay.worker.step()
    lay.install_ready(1.31)
    assert lay.watchdog(1.32) is None


def test_an_overdue_held_too_long_is_the_end():
    lay = layer()
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    assert lay.watchdog(1.31) == "layer_overdue"
    assert lay.watchdog(2.4) == "layer_latency_exceeded"


@pytest.mark.parametrize("first_map_s", [1.54, 2.54])
def test_the_one_second_end_counts_from_the_first_map(first_map_s):
    """The scans queued while the run starts are past their deadlines as they come in, and the first computation is a
    cold one (mock day 2026-12-17: 0.92 s and 1.02 s overdue from the first tick; a slower computer takes longer)."""
    lay = layer()
    t0 = 1.3
    for k in range(13):
        lay.add_scan(wall(0.1 * k), t0)  # waiting since before the first tick
    t = t0
    while t < t0 + first_map_s - 1e-9:
        lay.install_ready(t)
        assert lay.watchdog(t) in (None, "layer_overdue") and not lay.ok(t) and lay.installing(), t
        t = round(t + 0.02, 6)
        if round(t * 100) % 10 == 0:
            lay.add_scan(wall(t - PERIOD), t)
    lay.worker.step()
    assert lay.install_ready(t + 0.1) == 1
    t += 0.1
    assert lay.counts["first_map_s"] == pytest.approx(t - t0, abs=1e-3)
    assert lay.watchdog(t) == "layer_overdue"  # the first map is late itself: a wait, its clock from here
    assert lay.watchdog(t + 0.98) == "layer_overdue"
    assert lay.watchdog(t + 1.02) == "layer_latency_exceeded"  # the driving end as before


def test_an_empty_grid_is_no_first_map():
    """Codex: the loop asks before any scan is placed; that result holds no scan and comes at once."""
    lay = layer(placer=lambda a, b: None if b < 1.3 else (0.0, 0.0, 0.0))
    lay.add_scan(wall(1.0), 1.3)  # waits for the odometry: not placed
    ask(lay, 1.3)
    lay.worker.step()
    assert lay.install_ready(1.32) == 1 and not lay.ok(1.32) and "first_map_s" not in lay.counts
    for k in range(5):
        lay.add_scan(wall(1.3 + 0.3 * k), 1.4 + 0.3 * k)
    lay.install_ready(2.7)
    assert lay.watchdog(2.7) == "layer_overdue"  # 1.4 s: no latch, the first computation still runs
    lay.worker.step()
    assert lay.install_ready(2.71) == 1 and lay.ok(2.71) and lay.counts["first_map_s"] == pytest.approx(1.41)


@pytest.mark.parametrize("bypass", [False, True])
def test_a_result_whose_scans_were_all_too_old_is_no_first_map(bypass):
    """Codex: the scans went in the computation itself (past the OCCUPIED age), so its grid holds none."""
    lay = layer()
    lay.timing_bypassed = bypass
    t = 1.0
    while t < 4.0:
        lay.add_scan(wall(t - 0.4), t)
        lay.worker.step()
        assert lay.install_ready(t) == 1 and lay.snapshot.scans_used == 0
        assert lay.watchdog(t) in (None, "layer_overdue") and not lay.ok(t), t
        t = round(t + 0.1, 6)
    lay.add_scan(wall(t - 0.1), t)
    lay.worker.step()
    lay.install_ready(t)
    assert lay.ok(t) and lay.snapshot.scans_used > 0


def test_a_new_generations_first_scan_keeps_its_own_clock():
    """Codex: the boundary and the new generation's first scan come in one tick, the loop's latch after both."""
    lay = layer(placer=lambda a, b: None)
    lay.add_scan(wall(1.0), 1.1)
    lay.evidence_boundary()
    lay.add_scan(wall(5.0), 5.1)
    assert lay.watchdog(5.1) == "scan_generation_changed"
    lay.end_taken()
    assert lay.watchdog(5.1 + FIRST_MAP_MAX_S - 0.02) == "layer_overdue"
    assert lay.watchdog(5.1 + FIRST_MAP_MAX_S + 0.02) == "layer_first_map_missing"


def test_a_first_map_that_never_comes_ends_with_its_own_reason():
    lay = layer()
    assert lay.watchdog(1.0) is None and lay.watchdog(60.0) is None and not lay.ok(60.0)  # no scan yet: not ok alone
    lay.add_scan(wall(60.0), 60.1)
    assert lay.watchdog(60.1 + FIRST_MAP_MAX_S - 0.02) == "layer_overdue"
    assert lay.watchdog(60.1 + FIRST_MAP_MAX_S + 0.02) == "layer_first_map_missing"
    lay.worker.step()
    lay.install_ready(80.0)
    assert lay.watchdog(80.0) == "layer_first_map_missing"  # sticky until the loop latched on it
    lay.end_taken()
    lay.add_scan(wall(80.0), 80.1)
    lay.worker.step()
    lay.install_ready(80.12)
    assert lay.watchdog(80.12) is None and lay.ok(80.12)


def test_a_dead_worker_is_the_end_at_once():
    lay = layer()
    lay.worker.alive = False
    assert lay.watchdog(1.0) == "layer_worker_dead"


def test_the_exemption_frees_its_region_and_a_narrowing_waits():
    lay = layer()
    lay.exempt = (3.0, 0.0, 0.4, 0.6, 0.0)
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    snap = lay.snapshot
    i = int((3.0 - snap.origin_x_m) / snap.resolution_m)
    j = int((0.0 - snap.origin_y_m) / snap.resolution_m)
    assert snap.state[i, j] != OCCUPIED
    lay.exempt = None  # the D5 region goes: the installed result no longer answers
    assert lay.installing() and lay.ok(1.13)  # a wait, not a fault


def test_the_planning_grid_drops_the_frozen_pallet_and_the_driving_snapshot_keeps_it():
    lay = layer()
    # a face wide enough that the grid's gap closing (0.25 m) does not fill it from the wall either side
    rect = (3.0, 0.0, 0.0, 0.3, 1.5)
    lay.planning_pallet = (rect, ("P1", 0))
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    occ = lay.planning_grid(("P1", 0))
    assert occ is not None and lay.planning_grid(("P1", 1)) is None
    snap = lay.snapshot
    i = int((3.0 - snap.origin_x_m) / snap.resolution_m)
    j = int((0.0 - snap.origin_y_m) / snap.resolution_m)
    assert snap.state[i, j] == OCCUPIED  # the driving grid keeps the pallet
    i2, j2 = occ.cell_of(3.0, 0.0)
    assert not occ.occupied[i2, j2]


def test_the_install_counts_the_path_driven_since_the_request():
    """Codex 5a impl P2-3: the path length (a there-and-back counts both ways), not the straight line."""
    lay = layer()
    lay.odom_now = lambda: 1.00
    lay.add_scan(wall(1.0), 1.0)
    ask(lay, 1.05)
    lay.worker.step()
    lay.install_ready(1.12, odom_travel=1.08)
    assert math.isclose(lay.permission._driven_since_m, 0.08)  # noqa: SLF001
    lay.advance(0.01)
    assert math.isclose(lay.permission._driven_since_m, 0.09)  # noqa: SLF001


def test_the_path_check_runs_in_the_worker():
    """Codex 5a impl P2-5: the control thread installs the worker's check; it does not walk the path itself."""
    lay = layer()
    calls = {"n": 0}
    lay.permission.check_path = lambda *a, **k: calls.__setitem__("n", calls["n"] + 1)
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    assert calls["n"] == 0 and lay.permission.path_check is not None


def test_the_original_grid_keeps_only_what_a_snapshot_may_use():
    lay = layer()
    for k in range(30):
        lay.add_scan(wall(1.0 + 0.1 * k), 1.1 + 0.1 * k)
    assert len(lay.grid.scans) <= 5  # occupied_max_age_s 0.35 at 10 Hz


def test_a_late_receipt_does_not_erase_the_missed_expectation():
    """Codex 5a impl P1-2: the expectation passed before this receipt is held until its result is installed."""
    lay = layer()
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    assert lay.watchdog(1.29) is None
    lay.add_scan(wall(1.2), 1.31)  # expected by 1.1 + 0.1 + 0.1 = 1.30; no watchdog call in between
    assert lay.watchdog(1.311) == "layer_overdue"
    lay.worker.step()
    lay.install_ready(1.32)
    assert lay.watchdog(1.33) is None


def test_first_use_is_late_from_the_last_beam():
    """Design 9 / Codex 5a impl P1-2: a short revolution (last beam 1.05) first used 0.12 s after it is late (B 0.10),
    though it is within a nominal period + B of the first beam."""
    lay = layer()
    scan = wall(1.0)
    scan.last_s = 1.05
    lay.add_scan(scan, 1.05)
    lay.worker.step()
    lay.install_ready(1.17)
    assert lay.watchdog(1.17) == "layer_overdue"


def test_nan_and_zero_ranges_are_not_valid_beams_whatever_the_flag():
    """Codex 5a impl P2-6: a NaN never counts toward the valid fraction; a zero range never marks."""
    lay = layer()
    scan = wall(1.0)
    scan.ranges_m = np.full(len(ANGLES), np.nan)
    assert lay.add_scan(scan, 1.0) == "empty_scan"  # no beam leaves any evidence (bundle 5a)
    lay = layer()
    scan = wall(1.0)
    scan.ranges_m = scan.ranges_m.copy()
    scan.ranges_m[np.abs(ANGLES) < math.radians(5)] = 0.0
    lay.add_scan(scan, 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    snap = lay.snapshot
    i = int((0.0 - snap.origin_x_m) / snap.resolution_m)
    j = int((0.0 - snap.origin_y_m) / snap.resolution_m)
    assert snap.state[i, j] != OCCUPIED


def test_a_clearing_sensor_needs_its_beam_limit_and_a_sensor_needs_its_provenance():
    """Design 1.1 / Codex 5a impl P2-6."""
    lay = layer()
    scan = wall(1.0)
    scan.limit_m = None
    assert lay.add_scan(scan, 1.0) == "no_beam_limit"
    grid, perm = configs()
    for bad in ({}, {"lidar": ((0.0, 0.0, 0.0), True)}, {"lidar": ((0.0, 0.0, 0.0), True, {})},
                {"lidar": ((0.0, 0.0, float("nan")), True, {"measured": False})}):
        try:
            RealLayer(grid, perm, sensors=bad, unloaded=BODY, loaded=BODY, body=BODY, placer=lambda a, b: None,
                      budget_s=B, overdue_end_s=1.0, scan_period_s=PERIOD, scan_max_age_s=0.35, worker=ManualWorker())
        except ValueError as exc:
            assert str(exc).startswith("sensor_")
        else:
            raise AssertionError(bad)


def test_a_scan_waiting_past_its_limit_is_dropped_even_if_now_placeable():
    """Codex 5a impl P3: the wait's expiry is read before the placement."""
    reached = {"ok": False}
    lay = layer(placer=lambda a, b: (0.0, 0.0, 0.0) if reached["ok"] else None)
    lay.add_scan(wall(1.0), 1.1)
    reached["ok"] = True
    lay.install_ready(1.25)
    assert lay.counts["scans_dropped"] == 1 and not lay.grid.scans


def test_placements_wait_for_flush_when_deferred():
    """Codex 5a impl P2-1: in the loop a placement only marks; the computation goes out after this tick's track()."""
    lay = layer()
    lay.defer_submit = True
    lay.add_scan(wall(1.0), 1.0)
    assert lay.worker.pending is None
    lay.track((0.2, 0.0, 0.0), np.array([[0.2, 0.0, 0.0], [0.7, 0.0, 0.0]]))
    lay.flush(1.01)
    assert lay.worker.pending is not None and lay.worker.pending[0]["current_pose"] == (0.2, 0.0, 0.0)


def test_a_scan_waits_for_the_odometry_past_its_last_beam_then_is_placed():
    """Design 1.1: the history must reach past the last beam -- the placement happens at a later tick head."""
    reached = {"t": 0.0}
    lay = layer(placer=lambda a, b: (0.0, 0.0, 0.0) if reached["t"] >= b else None)
    lay.add_scan(wall(1.0), 1.1)
    assert not lay.grid.scans
    reached["t"] = 1.12
    lay.install_ready(1.12)
    assert len(lay.grid.scans) == 1 and lay.counts["scans_dropped"] == 0


def test_a_too_close_return_marks():
    """Codex 5a impl round 2 P1-1: REP-117 -inf (too close) is a valid reading the shared grid marks."""
    lay = layer()
    scan = wall(1.0)
    scan.ranges_m = scan.ranges_m.copy()
    scan.ranges_m[np.argmin(np.abs(ANGLES))] = -np.inf
    lay.add_scan(scan, 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    ref = layer()
    ref.add_scan(wall(1.0), 1.0)
    ref.worker.step()
    ref.install_ready(1.12)
    assert np.count_nonzero(lay.snapshot.state == OCCUPIED) > np.count_nonzero(ref.snapshot.state == OCCUPIED)


def test_an_end_reached_at_the_tick_a_timely_result_arrives_is_still_the_end():
    """Codex 5a impl round 2 P1-2: the deadlines are read before the install; the end is sticky until taken."""
    lay = layer()
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    assert lay.watchdog(1.31) == "layer_overdue"  # the next scan expected by 1.30
    t = 1.31
    while t < 2.31:  # scans keep coming, the results are held back
        t = round(t + 0.1, 6)
        lay.add_scan(wall(t - 0.1), t)
        lay.watchdog(t)
    lay.worker.step()
    lay.install_ready(2.32)  # past the 1.0 s end at this very tick
    assert lay.watchdog(2.32) == "layer_latency_exceeded"
    assert lay.watchdog(2.40) == "layer_latency_exceeded"
    lay.end_taken()
    lay.add_scan(wall(2.31), 2.41)
    lay.worker.step()
    lay.install_ready(2.42)
    assert lay.watchdog(2.42) is None


def test_a_re_projection_of_a_scan_first_used_in_time_is_not_late():
    """Codex 5a impl round 2 P2-2: first use is judged once per scan."""
    lay = layer()
    lay.add_scan(wall(1.0), 1.1)
    lay.worker.step()
    lay.install_ready(1.12)
    corrected(lay, 1.24, (0.2, 0.0, 0.0))  # a large correction re-projects the same scan
    lay.worker.step()
    assert lay.install_ready(1.24) == 1
    assert lay.watchdog(1.24) is None


def test_a_late_scan_within_the_end_keeps_the_layer_ok():
    """Codex 5a impl round 2 P2-1: readiness reads a late source as the watchdog's wait, not a missing layer."""
    lay = layer()
    lay.add_scan(wall(1.0), 1.1)
    lay.worker.step()
    lay.install_ready(1.12)
    assert lay.watchdog(1.46) == "layer_overdue" and lay.ok(1.46)
    assert lay.watchdog(2.5) == "layer_latency_exceeded" and not lay.ok(2.5)


def test_the_configs_take_the_configured_range_model():
    """Codex 5a impl round 5 P2-2: the real YAML's a2_spec range bound, not the constant."""
    grid, _ = configs()
    assert LAYER["range_noise"]["model"] == grid.range_bound_model == "a2_spec"
    assert float(grid.sensor_bound_at(np.array([5.0]))[0]) > float(grid.sensor_bound_at(np.array([1.0]))[0])


def test_an_older_waiting_scan_expires_after_a_newer_one_was_installed():
    """Codex 5a impl round 5 P2-1: its deadline already held by the newer result -- dropped without an error."""
    lay = layer(placer=lambda a, b: None if a < 1.05 else (0.0, 0.0, 0.0))
    lay.add_scan(wall(1.0), 1.1)  # waits (not placeable)
    lay.add_scan(wall(1.1), 1.2)  # placed
    lay.worker.step()
    lay.install_ready(1.21)
    lay.install_ready(1.25)  # the first one's wait ran out
    assert lay.counts["scans_dropped"] == 1 and lay.watchdog(1.25) is None


def test_the_timing_bypass_skips_the_deadlines_and_the_scan_age_but_not_the_worker_or_the_source():
    """Real safety wiring design 5 (5c-1): layer_timing bypassed."""
    lay = layer()
    lay.add_scan(wall(1.0), 1.1)
    lay.worker.step()
    lay.install_ready(1.12)
    assert lay.watchdog(1.5) == "layer_overdue"
    lay.timing_bypassed = True
    assert lay.watchdog(1.5) is None and lay.ok(5.0)
    assert lay.limit(5.0, current_pose=(0, 0, 0), curvature_inv_m=0.0, direction=1, loaded=False,
                     cap_mps=0.1)[1] != "scan_stale"
    lay.source_lost("lidar")
    assert lay.watchdog(5.1) == "scan_source_lost" and not lay.ok(5.1)
    lay = layer()
    lay.timing_bypassed = True
    lay.worker.alive = False
    assert lay.watchdog(1.0) == "layer_worker_dead"


def test_installing_may_ignore_only_the_correction_generation():
    """5c-1 r2 P2-3: the snapshot bypass waits for no correction-only install, but still for another key's."""
    lay = layer()
    lay.add_scan(wall(1.0), 1.1)
    lay.worker.step()
    lay.install_ready(1.12)
    ask(lay, 1.13, version=1)  # a new correction generation with the same values, not installed
    assert lay.installing(ignore_correction=False) and not lay.installing(ignore_correction=True)
    lay.exempt = (2.0, 0.0, 0.4, 0.6, 0.0)  # another exemption too
    assert lay.installing(ignore_correction=True)
    lay2 = layer()
    lay2.add_scan(wall(1.0), 1.1)
    lay2.worker.step()
    lay2.install_ready(1.12)
    lay2.refresh(1.13, (0.0, 0.25, 0.0), 1, current_pose=(0, 0, 0), path_ahead=None, loaded=False)
    assert lay2.installing(ignore_correction=True)  # 5c-1 r3 P1: other correction values -- still waited for


def corrected(lay, t, correction, version=1, pose=None):
    """The same truck under another SLAM correction: its pose in the map is the correction of its own odometry."""
    pose = compose(correction, (0.0, 0.0, 0.0)) if pose is None else pose
    path = [compose(correction, (x, 0.0, 0.0)) for x in (0.0, 0.5, 1.0, 1.5, 2.0)]
    lay.refresh(t, correction, version, current_pose=pose, path_ahead=np.array(path), loaded=False)
    lay.track(pose, np.array(path))  # the loop's, each tick, after the tick's corrections
    return pose


def seen():
    """A layer with the map of one scan installed."""
    lay = layer()
    lay.add_scan(wall(1.0), 1.1)
    corrected(lay, 1.11, (0.0, 0.0, 0.0), 0)
    lay.worker.step()
    lay.install_ready(1.12)
    return lay


def asked(lay, t, pose):
    return lay.limit(t, current_pose=pose, curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=1.0)


def test_a_small_correction_goes_on_until_the_next_scans_map():
    lay = seen()
    corrected(lay, 1.13, (0.05, -0.03, math.radians(1.5)))
    assert lay.carried() and not lay.installing() and lay.counts["corrections_carried"] == 1
    lay.worker.step()
    assert lay.install_ready(1.14) == 0  # no computation of its own
    lay.add_scan(wall(1.1), 1.2)
    lay.worker.step()
    assert lay.install_ready(1.21) == 1 and not lay.carried() and not lay.installing(ignore_correction=False)


@pytest.mark.parametrize("correction", ((0.11, 0.0, 0.0), (0.0, 0.0, math.radians(2.1))))
def test_a_large_correction_waits_for_its_own_map(correction):
    lay = seen()
    pose = corrected(lay, 1.13, correction)
    assert not lay.carried() and lay.installing()
    assert asked(lay, 1.13, pose) == (0.0, "snapshot_installing")
    lay.worker.step()  # computed at once, on the scan at hand
    assert lay.install_ready(1.14) == 1 and not lay.installing()


def test_the_shift_is_judged_where_the_truck_is_not_at_the_maps_origin():
    """20 m from the origin a turn of 1 deg taken back by the correction's own x, y moves the truck by nothing."""
    lay = layer(placer=lambda a, b: (20.0, 0.0, 0.0))
    turn = math.radians(1.0)
    still = (20.0 - 20.0 * math.cos(turn), -20.0 * math.sin(turn), turn)
    lay.refresh(1.11, (0.0, 0.0, 0.0), 0, current_pose=(20.0, 0.0, 0.0), path_ahead=None, loaded=False)
    lay.add_scan(wall(1.0), 1.12)
    lay.worker.step()
    lay.install_ready(1.13)
    lay.refresh(1.14, still, 1, current_pose=compose(still, (20.0, 0.0, 0.0)), path_ahead=None, loaded=False)
    lay.track(compose(still, (20.0, 0.0, 0.0)), None)
    assert math.hypot(*still[:2]) > 0.3 and lay.carried()
    lay.refresh(1.14, (0.0, 0.0, turn), 2, current_pose=compose((0.0, 0.0, turn), (20.0, 0.0, 0.0)), path_ahead=None,
                loaded=False)
    assert not lay.carried()  # the same turn about the origin alone: 0.35 m here


def test_a_small_correction_carries_nothing_else_over():
    for change in (lambda lay: setattr(lay, "exempt", (2.0, 0.0, 0.4, 0.6, 0.0)),
                   lambda lay: setattr(lay, "context", (7, ("other",)))):
        lay = seen()
        change(lay)
        corrected(lay, 1.13, (0.02, 0.0, 0.0))
        assert not lay.carried() and lay.installing()


def test_a_correction_let_in_after_the_ticks_pose_was_read_stands_that_tick():
    """Codex 2026-12-24 P1-1: the follower lets one in at the start of a drive; the permission of the same tick is still
    asked with the pose read before it, and taken back by the correction it would stand where the truck is not."""
    lay = seen()
    lay.refresh(1.13, (0.02, 0.0, 0.0), 1, current_pose=(0.02, 0.0, 0.0), path_ahead=None, loaded=False)
    assert asked(lay, 1.13, (0.0, 0.0, 0.0)) == (0.0, "snapshot_installing") and lay.installing()
    assert lay.next_leg_blocked([(0.0, 0.0, 0.0), (0.5, 0.0, 0.0)], current_pose=(0.0, 0.0, 0.0), direction=1,
                                loaded=False, speed_mps=0.1) == "no_snapshot"
    lay.track((0.02, 0.0, 0.0), None)  # the next tick reads its pose anew
    assert not lay.installing() and lay.carried()


@pytest.mark.parametrize("shift, carried", (((0.015, 0.0, 0.0), True), ((0.03, 0.0, 0.0), False),
                                            ((0.0, 0.0, math.radians(0.4)), True), ((0.0, 0.0, math.radians(0.8)), False)))
def test_with_a_box_exempted_only_a_centimetre_or_two_is_carried(shift, carried):
    """Codex 2026-12-24 P1-3: the box stands in the map and what the scans saw moves with the correction. Within 2 cm at
    the truck and at the box, as far as SLAM's own corrections come and go there, the map in use is as right as the next."""
    lay = layer()
    lay.exempt = (2.0, 0.0, 0.4, 0.6, 0.0)
    lay.add_scan(wall(1.0), 1.1)
    corrected(lay, 1.11, (0.0, 0.0, 0.0), 0)
    lay.worker.step()
    lay.install_ready(1.12)
    assert not lay.installing()
    corrected(lay, 1.13, shift)
    assert lay.carried() is carried and lay.installing() is not carried


def test_who_needs_the_corrections_own_map_has_it_drawn_at_once():
    """Codex 2026-12-24 P2-4: a plan and the word on where the truck stands take no carried map; with a correction for
    every scan they waited for ever for one that was always a correction old."""
    lay = seen()
    for k, x in enumerate((0.02, 0.04, 0.02)):
        t = 1.13 + 0.04 * k
        corrected(lay, t, (x, 0.0, 0.0), 1 + k)
        assert lay.carried() and lay.installing(ignore_correction=False)
        lay.flush(t)
        lay.worker.step()
        assert lay.install_ready(t + 0.01) == 1 and not lay.installing(ignore_correction=False)


def test_a_result_begun_before_a_small_correction_is_used():
    """On the Jetson a computation takes about as long as the corrections are apart: thrown away, none would be left."""
    lay = seen()
    lay.add_scan(wall(1.1), 1.2)
    pose = corrected(lay, 1.21, (0.02, 0.0, 0.0))
    lay.worker.step()  # the scan's own, asked before the correction
    assert lay.install_ready(1.25) == 1 and lay.counts["stale_results"] == 0 and lay.carried()
    assert lay.watchdog(1.25) is None and asked(lay, 1.25, pose)[1] not in ("snapshot_installing", "scan_stale")
    assert lay.installed_newest_s() == 1.1
    # its scans keep their age: no map is gone on with past it
    assert asked(lay, 1.1 + lay.scan_max_age_s + 0.01, pose) == (0.0, "scan_stale")


def test_the_path_end_slack_reaches_the_permission_after_the_layers_own_checks():
    """U3e-1b (docs/plans/2026-11-27-real-path-end-hold.md 3): ``path_end_slack_m`` goes to ``allowed_speed`` only when
    given, and only after the layer's own refusals -- an old scan at the evidence instant is still ``scan_stale``."""
    lay = layer()
    seen = []
    lay.permission.allowed_speed = lambda *a, **k: seen.append(k) or (0.3, "ok")
    lay.installing = lambda ignore_correction=None: False
    lay._installed = {"newest_scan_s": 1.0, "key": lay.current_key()}
    lay.watchdog = lambda now_s: None
    kw = dict(current_pose=(0.0, 0.0, 0.0), curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=0.05)
    assert lay.limit(1.0, evidence_s=1.035, **kw) == (0.3, "ok") and "path_end_slack_m" not in seen[-1]
    assert lay.limit(1.0, evidence_s=1.035, path_end_slack_m=0.008, **kw) == (0.3, "ok")
    assert seen[-1]["path_end_slack_m"] == 0.008 and "path_end_ahead_m" not in seen[-1]
    lay.limit(1.0, evidence_s=1.035, path_end_slack_m=0.008, path_end_ahead_m=0.005, **kw)
    assert seen[-1]["path_end_ahead_m"] == 0.005
    n = len(seen)
    assert lay.limit(1.0, evidence_s=1.0 + lay.scan_max_age_s + 0.01, path_end_slack_m=0.008, **kw)[1] == "scan_stale"
    assert len(seen) == n


def test_the_intake_check_is_the_layers_own_refusal():
    """Real survey plan 2.7-4: the offline L4 start check takes the layer's immediate intake through the same function
    the layer calls, so a scan the operating layer would refuse (and SLAM then never sees) is not sent there either."""
    from forklift_core.live.real_layer import intake_refusal

    lay = layer()
    few = np.zeros(len(ANGLES), bool)
    few[:100] = True
    no_limit = wall(1.0)
    no_limit.limit_m = None
    other = wall(1.0)
    other.sensor = "front"
    bad_shape = wall(1.0)
    bad_shape.ranges_m = bad_shape.ranges_m.reshape(-1, 1)
    cases = [(wall(1.0), None), (wall(1.0, valid=few), None), (no_limit, "no_beam_limit"),
             (other, "unknown_sensor"), (bad_shape, "beam_shape")]
    for scan, why in cases:
        assert intake_refusal(scan, lay.sensors) == why  # structure only: a sparse scan is taken (bundle 5a)
        assert layer().add_scan(scan, 1.0) == why


# --- bundle 5a (user 2026-12-06; Codex plan r1-r7): sparse scans warned and taken, empty scans never placed ---------
def _sparse(first_s, deg=20):
    valid = np.zeros(len(ANGLES), bool)
    valid[np.abs(ANGLES) < math.radians(deg)] = True
    return wall(first_s, valid=valid)


def test_a_sparse_episode_is_told_once_at_its_start_and_once_at_its_end():
    from forklift_core.live.real_layer import valid_fraction

    lay = layer()
    lay.add_scan(_sparse(1.0), 1.0)
    lay.add_scan(_sparse(1.1, deg=30), 1.1)
    ev = lay.take_sparse_events()
    assert [e[0] for e in ev] == ["scan_sparse"]
    kind, sensor, episode, values = ev[0]
    assert sensor == "lidar" and episode == 1 and values["reason"] == "sparse"
    assert math.isclose(values["fraction"], valid_fraction(_sparse(1.0)))
    assert lay.sparse["lidar"]["min_fraction"] == values["fraction"]
    lay.add_scan(wall(1.2), 1.2)
    ev = lay.take_sparse_events()
    assert [e[0] for e in ev] == ["scan_sparse_end"] and ev[0][2] == 1
    assert ev[0][3]["scans"] == 2 and math.isclose(ev[0][3]["min_fraction"], valid_fraction(_sparse(1.0)))
    assert "lidar" not in lay.sparse
    lay.add_scan(_sparse(1.3), 1.3)  # a second episode is its own (its own warning key)
    assert [(e[0], e[2]) for e in lay.take_sparse_events()] == [("scan_sparse", 2)]
    lay.close_sparse(1.4)  # the run's end closes the open episode once
    assert [e[0] for e in lay.take_sparse_events()] == ["scan_sparse_end"]
    lay.close_sparse(1.5)
    assert lay.take_sparse_events() == []


def test_an_empty_scan_is_never_placed_and_its_deadline_stays_unmet():
    """Codex 5a r2 P1: a scan that leaves no evidence does not refresh the drive evidence -- the last good scan's
    deadline (a revolution + B) still stops the truck."""
    lay = layer()
    lay.add_scan(wall(1.0), 1.0)
    lay.worker.step()
    lay.install_ready(1.12)
    assert lay.watchdog(1.12) is None
    empty = wall(1.1)
    empty.ranges_m = np.full(len(ANGLES), np.nan)
    assert lay.add_scan(empty, 1.2) == "empty_scan"
    assert lay.counts["scans_empty"] == 1 and lay.counts["scans_dropped"] == 1
    assert lay.last_scan_s["lidar"] == 1.0 and len(lay.grid.scans) == 1
    ev = lay.take_sparse_events()
    assert ev[0][0] == "scan_sparse" and ev[0][3]["reason"] == "empty_scan"
    assert lay.watchdog(1.21 + B) == "layer_overdue"  # the empty scan's own deadline passed unmet
    lay.add_scan(wall(1.3), 1.3)  # a good scan's result installed releases it (the rule as before)
    lay.worker.step()
    lay.install_ready(1.35)
    assert lay.watchdog(1.36) is None


def test_a_scan_wholly_self_hit_is_empty():
    lay = layer()
    scan = wall(1.0)
    scan.self_hit = np.ones(len(ANGLES), bool)
    assert lay.add_scan(scan, 1.0) == "empty_scan"
    ev = lay.take_sparse_events()
    assert ev[0][3]["reason"] == "empty_scan" and ev[0][3]["usable_fraction"] == 0.0
    assert ev[0][3]["fraction"] == 1.0  # every beam valid, every one the truck's own


def test_beams_whose_limit_leaves_no_evidence_make_an_empty_scan_but_near_returns_do_not():
    """Codex 5a r4-r5: a zero or tiny positive height-band limit stops both the mark and the clearing of an ordinary
    return; a return nearer than the grid's range_min (or -inf) still marks."""
    for lim in (0.0, 0.04):
        lay = layer()
        scan = wall(1.0, valid=np.abs(ANGLES) < math.radians(40))  # the wall's returns 3 m ahead only
        scan.limit_m = np.full(len(ANGLES), lim)
        assert lay.add_scan(scan, 1.0) == "empty_scan", lim
    lay = layer()
    scan = wall(1.0)
    r = np.full(len(ANGLES), np.nan)
    ahead = np.abs(ANGLES) < math.radians(3)
    r[ahead] = 0.10  # nearer than the grid's range_min (0.20)
    scan.ranges_m, scan.valid, scan.limit_m = r, ahead.copy(), np.zeros(len(ANGLES))
    assert lay.add_scan(scan, 1.0) is None
    lay.worker.step()
    lay.install_ready(1.12)
    assert (lay.snapshot.state == OCCUPIED).any()


def test_a_beam_array_of_another_shape_is_a_structural_refusal():
    lay = layer()
    scan = wall(1.0)
    scan.limit_m = np.full(len(ANGLES) - 1, np.inf)
    assert lay.add_scan(scan, 1.0) == "beam_shape"
    scan = wall(1.0)
    scan.angles_rad, scan.ranges_m, scan.valid = np.zeros(0), np.zeros(0), np.zeros(0, bool)
    scan.self_hit, scan.limit_m = np.zeros(0, bool), np.zeros(0)
    assert layer().add_scan(scan, 1.0) == "beam_shape"


def test_beam_evidence_agrees_with_the_grids_own_marks_and_ray_lengths():
    """Codex 5a r6-r7: the helper is compared where the grid decides -- its mark candidates and each beam's ray length
    before the body and the erosion -- on single-beam scans (boundary values and random ones)."""
    from forklift_core.live.real_layer import beam_evidence
    from forklift_core.perception import obstacle_grid as og

    grid_cfg, _ = configs()
    rng = np.random.default_rng(7)
    cases = [(r, lim) for r in (0.10, 0.19, 0.20, 0.30, 1.0, 4.9, 6.0, np.inf, -np.inf)
             for lim in (0.0, 0.04, 0.05, 0.10, 1.0, np.inf)]
    cases += [(float(rng.uniform(0.05, 6.0)), float(rng.choice([rng.uniform(0.0, 0.3), rng.uniform(0.3, 6.0)])))
              for _ in range(200)]
    for r, lim in cases:
        grid = og.ObstacleGrid(grid_cfg)
        rays = []
        orig = grid._ray_mask  # noqa: SLF001

        def ray_mask(laser, cos_a, sin_a, clear_to, _orig=orig):
            rays.append(float(np.max(clear_to)))
            return _orig(laser, cos_a, sin_a, clear_to)

        grid._ray_mask = ray_mask  # noqa: SLF001
        scan = og.ObstacleScan(1.0, "lidar", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), np.array([0.0]), np.array([r]),
                               np.array([False]), True, None, np.array([lim]))
        grid.add_scan(scan)
        grid_ev = grid._marks(scan, 0.0, grid._geometry(scan, (0.0, 0.0, 0.0))) is not None  # noqa: SLF001
        grid.snapshot(1.0, (0.0, 0.0, 0.0), 0)
        grid_ev = grid_ev or any(v > 0.0 for v in rays)
        lscan = RealScan("lidar", 1.0, 1.1, np.array([0.0]), np.array([r]), np.array([True]), np.array([False]),
                         np.array([lim]))
        assert bool(beam_evidence(lscan, grid_cfg, True)[0]) == grid_ev, (r, lim)


def test_beam_evidence_leaves_the_grid_unchanged_where_it_finds_none():
    """Codex 5a r7: the final grid only in fixed cases -- no body, no earlier scan, one long ray outside any body."""
    from forklift_core.perception import obstacle_grid as og

    # no odometry error, so the free shrink is small enough to leave FREE at all (the test table's radius at the use
    # age passes free_r_cap); a full revolution of beams
    grid_cfg, _ = configs(error_table=AgeErrorTable((0.1, 1.0, 3.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                          v_scan_mps=0.0)

    def state_after(r, lim):
        grid = og.ObstacleGrid(grid_cfg)
        n = len(ANGLES)
        grid.add_scan(og.ObstacleScan(1.0, "lidar", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), ANGLES, np.full(n, r),
                                      np.zeros(n, bool), True, None, np.full(n, lim)))
        return grid.snapshot(1.0, (0.0, 0.0, 0.0), 0).state

    blank = og.ObstacleGrid(grid_cfg).snapshot(1.0, (0.0, 0.0, 0.0), 0).state
    assert np.array_equal(state_after(1.0, 0.04), blank)
    assert (state_after(np.inf, 1.0) == og.FREE).any()


BIND4B = {"vehicle_calibration": 7, "boot_id": 11, "lift_origin_count": 1000, "lift_epoch": 2, "lidar_sha256": "aa"}
APPROVED = {"lift_speed_bound_mps": 0.02, "reading_error_m": 0.001,
            "loaded": {"lift_m": [0.19, 0.21], "binding": BIND4B}}


def test_the_layer_file_names_the_checked_ranges_per_cargo_state():
    """PR-c1 C5: ``inside_free_observed`` takes the 4b mapping (per cargo state: the checked physical range and the
    identifiers it was checked under, plus the reading error and the measured axis speed bound) -- the run-wide grid
    flag stays off and the gate is built from it; a malformed mapping is refused."""
    from forklift_core.live.real_layer import inside_free_gate_from

    args = dict(error_table=TABLE, budget_s=B, scan_period_s=PERIOD, state_delay_s=0.03, v_scan_mps=0.225,
                kappa_max_inv_m=0.5, hall=HALL)
    lay = {**LAYER, "grid": {**LAYER["grid"], "inside_free_observed": APPROVED}}
    assert real_layer_configs(lay, **args)[0].inside_free_observed is False
    g = inside_free_gate_from(lay, counts_per_m=16384.0, lidar_sha256="aa")
    assert g is not None and set(g.approvals) == {"loaded"} and g.approvals["loaded"].lift_m == (0.19, 0.21)
    assert g.speed_bound_mps == 0.02 and g.reading_error_m == 0.001
    assert inside_free_gate_from(OFF, counts_per_m=16384.0, lidar_sha256="aa") is None  # plain false: no gate
    unmeasured = {**APPROVED, "lift_speed_bound_mps": None}
    g = inside_free_gate_from({**LAYER, "grid": {**LAYER["grid"], "inside_free_observed": unmeasured}},
                              counts_per_m=16384.0, lidar_sha256="aa")
    assert g.speed_bound_mps is None  # unmeasured: every verdict is off
    for bad in ({**APPROVED, "loaded": {"lift_m": [0.21, 0.19], "binding": BIND4B}},
                {**APPROVED, "loaded": {"lift_m": [0.19, 0.21], "binding": {"boot_id": 11}}},
                {**APPROVED, "carried": APPROVED["loaded"]},
                {"loaded": APPROVED["loaded"]}):
        with pytest.raises(ValueError, match="inside_free_observed"):
            inside_free_gate_from({**LAYER, "grid": {**LAYER["grid"], "inside_free_observed": bad}},
                                  counts_per_m=16384.0, lidar_sha256="aa")


def test_each_placed_scan_takes_the_gates_verdict_and_records_it():
    """PR-c1 C5: with a gate, each placed scan carries its own verdict into the grid (``inside_free``) over its whole
    beam span (the last beam's range widening the start too), and the verdict is kept for the record."""
    lay = layer()
    asked = []

    def gate(first_s, last_s, margin_s):
        asked.append((first_s, last_s, margin_s))
        return "on" if first_s < 1.05 else "off:height"
    lay.inside_free_gate = gate
    added = []
    orig = lay.grid.add_scan
    lay.grid.add_scan = lambda s: (added.append(s.inside_free), orig(s))[1]
    s = wall(1.0)
    lay.add_scan(RealScan(s.sensor, s.first_s, s.last_s, s.angles_rad, s.ranges_m, s.valid, s.self_hit, s.limit_m,
                          deadline_last_s=s.last_s - 0.004), 1.0)
    lay.add_scan(wall(1.1), 1.1)
    lay.place_pending(1.3)
    assert added == [True, False]
    assert math.isclose(asked[0][2], 0.004) and asked[1][2] == 0.0
    ev = lay.take_inside_free_events()
    assert [e["verdict"] for e in ev] == ["on", "off:height"] and ev[0]["first_s"] == 1.0
    assert lay.take_inside_free_events() == []


def test_a_scan_with_a_return_from_inside_the_outline_frees_nothing():
    """2026-12-24: with ``clean_scan`` the scan itself must be clean -- a return inside the truck's outline, or one too
    close to read, leaves that scan as before; one just outside it, a beam marked invalid and the 4b gate do not."""
    def verdict(change, clean_only=True):
        lay = layer()
        lay.inside_free_gate, lay.inside_free_clean_only = (lambda *a: "on"), clean_only
        s = wall(1.0)
        change(s)
        lay.add_scan(s, 1.0)
        lay.place_pending(1.3)
        (row,) = lay.take_inside_free_events()
        return row["verdict"]

    def beam(r, valid=True):
        def change(s):
            s.ranges_m[360], s.valid[360] = r, valid  # straight ahead; the outline's front is 0.30 m
        return change
    assert verdict(lambda s: None) == "on"
    assert verdict(beam(0.25)) == "off:returns"
    assert verdict(beam(-np.inf)) == "off:returns"
    assert verdict(beam(0.35)) == "on"
    assert verdict(beam(0.25, valid=False)) == "on"
    assert verdict(beam(0.25), clean_only=False) == "on"


def test_the_operating_client_refuses_a_plain_true_and_builds_the_gate_from_the_mapping():
    """PR-c1 C5: a plain ``true`` is the synthetic HIL's form only -- the operating client refuses it; the 4b mapping
    builds the gate (counts per metre only from a measured ``turns_per_m``)."""
    from forklift_core.live.real_run import AssemblyRefused, inside_free_for_run
    from forklift_core.mcu_link.build_policy import Client

    on = {**LAYER, "grid": {**LAYER["grid"], "inside_free_observed": True}}
    with pytest.raises(AssemblyRefused, match="inside_free_observed_true_operating"):
        inside_free_for_run(on, Client.REAL, counts_per_m=None, lidar_sha256="aa")
    assert inside_free_for_run(on, Client.HIL, counts_per_m=None, lidar_sha256="aa") is None
    assert inside_free_for_run(OFF, Client.REAL, counts_per_m=None, lidar_sha256="aa") is None
    bare = inside_free_for_run(LAYER, Client.REAL, counts_per_m=None, lidar_sha256="aa")
    assert isinstance(bare, CleanScanGate)  # the file as it is: no approval, no count needed
    assert bare.transition_margin_s > 0.0 and set(bare.start_issues(None)) == {"loaded", "unloaded"}
    m = {**LAYER, "grid": {**LAYER["grid"], "inside_free_observed": APPROVED}}
    g = inside_free_for_run(m, Client.REAL, counts_per_m=16384.0, lidar_sha256="aa")
    assert g is not None and g.counts_per_m == 16384.0 and g.lidar_sha256 == "aa"
    from forklift_core.live.real_loop import LATE_START_S
    assert g.transition_margin_s == LATE_START_S
    # the synthetic HIL keeps its own rule unless the flag or a replay asks for the file's (Codex impl round 1 P2-4)
    assert inside_free_for_run(m, Client.HIL, counts_per_m=16384.0, lidar_sha256="aa") is None
    assert inside_free_for_run(m, Client.HIL, counts_per_m=16384.0, lidar_sha256="aa", keep_file=True) is not None
    assert inside_free_for_run(m, Client.HIL, counts_per_m=16384.0, lidar_sha256="aa", replay=True) is not None


def test_the_hil_flag_keeps_the_layer_files_value():
    """PR-c1 C5 (Cx2-P2-2): ``--layer-file-inside-free`` keeps the synthetic HIL run on the layer file's value."""
    from forklift_core.live.real_run import layer_grid_for
    from forklift_core.mcu_link.build_policy import Client

    grid, _ = configs()
    assert layer_grid_for(grid, Client.HIL, replay=False, keep_file=True) is grid
    assert grid.inside_free_observed is False


def test_a_scan_across_the_loading_transition_frees_nothing_inside_and_the_next_one_does():
    """PR-c1 C5 stop test (the loading transition): with the real gate, a scan whose beams span the extract ->
    transport change (first beam before it, last after) is placed with no inside-body FREE; the next scan, wholly in
    the transport one late tick after the change, at the carry height, is placed with it."""
    from forklift_core.live.inside_free_gate import COUNT_VALID, Approval, InsideFreeGate, LiftSample

    cpm = 16384.0
    gate = InsideFreeGate(approvals={"loaded": Approval((0.19, 0.21), BIND4B)}, counts_per_m=cpm,
                          reading_error_m=0.001, speed_bound_mps=0.02, lidar_sha256="aa", transition_margin_s=0.06)
    for i in range(200):  # a STATE every 10 ms at 0.200 m
        rx = 0.9 + 0.01 * i
        gate.note_sample(LiftSample(rx_s=rx, delay_s=0.005, boot_id=11, vehicle_calibration=7,
                                    count=1000 + round(0.2 * cpm), origin=1000, epoch=2, status=COUNT_VALID,
                                    age_us=800, mcu_time_us=round(rx * 1e6)))
    gate.note_segment(0.9, "extract", True, False)
    gate.note_segment(1.05, "transport", True, False)
    gate.confirm(1.5)  # the placing tick's head: every earlier tick's segment noted
    lay = layer()
    lay.inside_free_gate = gate.verdict
    added = []
    orig = lay.grid.add_scan
    lay.grid.add_scan = lambda s: (added.append(s.inside_free), orig(s))[1]
    lay.add_scan(wall(1.0), 1.0)  # beams 1.00-1.10: across the change at 1.05
    lay.add_scan(wall(1.2), 1.2)  # beams 1.20-1.30: transport since 1.05 + 0.06
    lay.place_pending(1.5)
    assert added == [False, True]
    assert [e["verdict"] for e in lay.take_inside_free_events()] == ["off:segment", "on"]


def test_the_layer_gathers_the_valid_share_at_acceptance_and_summarises_on_request():
    """Plan 2026-12-07 D2a: the accepted scans' share and finite count, the refused ones counted apart, a lost source
    ending the sparse stretch; the summary is computed only when asked (after the closing)."""
    from forklift_core.live import real_layer as rl

    lay = layer()
    sparse = np.zeros(len(ANGLES), bool)
    sparse[np.abs(ANGLES) < math.radians(20)] = True
    for i in range(3):
        assert lay.add_scan(wall(1.0 + i * PERIOD, valid=sparse), 1.0 + i * PERIOD) is None
    lay.source_lost("lidar")
    for i in range(2):
        t = 1.0 + (3 + i) * PERIOD
        assert lay.add_scan(wall(t, valid=sparse), t) is None
    assert lay.add_scan(wall(1.6, valid=np.zeros(len(ANGLES), bool)), 1.6) == "empty_scan"
    s = lay.valid_summary()["lidar"]
    assert s["accepted"] == 5 and s["sparse"] == 5 and s["refused"] == {"empty_scan": 1}
    assert s["longest_sparse"]["scans"] == 3 and s["below_min_share"] == 1.0
    assert s["fraction"]["p50"] == rl.slam_fraction(wall(1.0, valid=sparse))


def test_a_next_leg_from_a_stand_is_asked_without_touching_the_permission():
    lay = layer()
    way = np.column_stack((np.linspace(0.0, 1.0, 51), np.zeros(51), np.zeros(51)))
    how = dict(current_pose=(0.0, 0.0, 0.0), direction=1, loaded=False, speed_mps=0.15)
    assert lay.next_leg_blocked(way, **how) == "no_snapshot"
    for k in range(3):  # a wall 1.2 m ahead
        lay.add_scan(wall(1.0 + 0.1 * k, x=1.2), 1.0 + 0.1 * k)
        ask(lay, 1.05 + 0.1 * k)
        lay.worker.step()
        lay.install_ready(1.12 + 0.1 * k)
    before = lay.permission.path_check
    assert lay.next_leg_blocked(way, **how) == "occupied"
    assert lay.next_leg_blocked(way[:11], **how) in (None, "unknown")  # 0.2 m on: clear of the wall
    assert lay.permission.path_check is before


def test_a_scan_the_gate_cannot_judge_yet_waits_a_tick():
    """The truck, 2026-12-28: a scan taken in within 26 ms of its last beam was asked about before the tick that had
    decided those beams, and freed nothing under the truck -- 37 % of the scans of the third operating run."""
    lay = layer()
    gate = CleanScanGate(**({"transition_margin_s": 0.06}))
    gate.note_segment(0.0, "approach", False, False)
    lay.inside_free_gate, lay.inside_free_decided, lay.inside_free_clean_only = gate.verdict, gate.decided, True
    s = wall(1.0)
    late = SimpleNamespace(rx_s=s.last_s + 0.2, lift_duty_e4=0)
    gate.note_sample(late)
    gate.confirm(s.last_s - 0.001)
    lay.add_scan(s, s.last_s + 0.01)
    assert not lay.grid.scans and lay.take_inside_free_events() == []
    gate.confirm(s.last_s + 0.02)
    lay.place_pending(s.last_s + 0.03)
    assert len(lay.grid.scans) == 1 and [e["verdict"] for e in lay.take_inside_free_events()] == ["on"]
    gate.broken, gate.confirmed_s = True, None  # nothing is confirmed again: no scan waits for it
    assert gate.decided(99.0)
