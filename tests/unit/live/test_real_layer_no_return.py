"""Bundle 5b plan 3 (Codex plan r7-r9): the real layer's flicker guard. The worker computes a baseline snapshot with the
promoted no-return beams off (as before 5b), keeps its final OCCUPIED in the driving snapshot
(``snapshot(keep_occupied=)``) and builds the planning snapshot from the baseline alone; a promoted beam frees only what
the baseline did not hold occupied."""

import math

import numpy as np

from forklift_core.live.real_layer import ManualWorker, RealLayer, RealScan
from forklift_core.perception.obstacle_grid import FREE, OCCUPIED

from test_real_layer import ANGLES, B, BODY, PERIOD, ask, configs


def layer():
    """test_real_layer's layer with a slow scan-timing error (0.05 m/s): at 0.225 m/s every band's free radius is over
    the 0.2 m cap, so that layer never shows FREE."""
    grid, perm = configs(v_scan_mps=0.05)
    return RealLayer(grid, perm, sensors={"lidar": ((0.0, 0.0, 0.0), True, {"measured": False})}, unloaded=BODY,
                     loaded=BODY, body=BODY, placer=lambda a, b: (0.0, 0.0, 0.0), budget_s=B, overdue_end_s=1.0,
                     scan_period_s=PERIOD, scan_max_age_s=0.35, worker=ManualWorker())

FRONT = np.abs(ANGLES) < math.radians(60)  # wide enough for the free minimum width (0.5 m) at 1 m


def ring(first_s, *, front=None, no_return=False):
    """A ring of returns at 3 m; ``front``: the range straight ahead (None: the ring), np.inf with ``no_return`` the
    promoted beams (valid +inf, limit 1.5 m as ``to_layer_scan`` gives them)."""
    r = np.full(len(ANGLES), 3.0)
    limit = np.full(len(ANGLES), np.inf)
    valid = np.ones(len(ANGLES), bool)
    nr = None
    if front is not None:
        r[FRONT] = front
    if no_return:
        nr = np.isinf(r) & FRONT
        limit[nr] = 1.5
    elif front is not None and np.isnan(front):
        valid[FRONT] = False
    return RealScan("lidar", first_s, first_s + PERIOD, ANGLES, r, valid, np.zeros(len(ANGLES), bool), limit,
                    origin="real", no_return=nr)


def run(*scans, t_end):
    lay = layer()
    for s in scans:
        lay.add_scan(s, s.last_s + 0.01)
    ask(lay, t_end)
    lay.worker.step()
    lay.install_ready(t_end + 0.02)
    return lay


def at(snap, x, y=0.0):
    return snap.state[int((x - snap.origin_x_m) / snap.resolution_m), int((y - snap.origin_y_m) / snap.resolution_m)]


def test_a_promoted_beam_frees_the_unknown_ahead_to_its_limit():
    snap = run(ring(1.0, front=np.inf, no_return=True), t_end=1.15).snapshot
    assert at(snap, 1.0) == FREE
    assert at(snap, 2.0) != FREE  # past the 1.5 m limit nothing is said


def test_a_promoted_beam_never_frees_what_the_baseline_holds_occupied():
    """The flicker case: a return at 1 m, then the same direction reads no return in the next revolution."""
    snap = run(ring(1.0, front=1.0), ring(1.1, front=np.inf, no_return=True), t_end=1.25).snapshot
    assert at(snap, 1.0) == OCCUPIED


def test_the_same_infinite_beam_not_promoted_does_free_it():
    """The control: a synthetic +inf (not marked as a real no-return) clears as it always did."""
    snap = run(ring(1.0, front=1.0), ring(1.1, front=np.inf), t_end=1.25).snapshot
    assert at(snap, 1.0) != OCCUPIED


def test_the_driving_snapshot_holds_every_baseline_occupied_cell():
    promoted = run(ring(1.0, front=1.0), ring(1.1, front=np.inf, no_return=True), t_end=1.25).snapshot
    baseline = run(ring(1.0, front=1.0), ring(1.1, front=np.nan), t_end=1.25).snapshot
    keep = baseline.state == OCCUPIED
    assert keep.any() and (promoted.state[keep] == OCCUPIED).all()


def test_the_planning_grid_is_the_baseline_alone():
    rect = (3.0, 0.0, 0.0, 0.3, 1.5)
    lays = []
    for second in (ring(1.1, front=np.inf, no_return=True), ring(1.1, front=np.nan)):
        lay = layer()
        lay.planning_pallet = (rect, ("P1", 0))
        for s in (ring(1.0, front=1.0), second):
            lay.add_scan(s, s.last_s + 0.01)
        ask(lay, 1.25)
        lay.worker.step()
        lay.install_ready(1.27)
        lays.append(lay.planning_grid(("P1", 0)))
    assert lays[0] is not None and np.array_equal(lays[0].occupied, lays[1].occupied)


def test_a_layer_without_promoted_beams_computes_no_baseline(monkeypatch):
    """No promoted beam in the copy: one snapshot as before (the computation and its bytes unchanged)."""
    from forklift_core.perception import obstacle_grid as og

    calls = []
    orig = og.ObstacleGrid.snapshot

    def spy(self, *a, **k):
        calls.append(k.get("keep_occupied"))
        return orig(self, *a, **k)

    monkeypatch.setattr(og.ObstacleGrid, "snapshot", spy)
    run(ring(1.0, front=1.0), ring(1.1, front=np.inf), t_end=1.25)
    assert calls == [None]


def test_two_scans_with_one_first_beam_time_keep_their_own_masks():
    """Codex 5b impl r1 P1: the mask belongs to its own placed scan, not to its (first beam, sensor) -- a later scan
    with the same first beam time and other promoted beams does not take the earlier one's mask away from it."""
    rear = np.abs(ANGLES) > math.radians(120)
    r = np.full(len(ANGLES), 3.0)
    r[rear] = np.inf
    limit = np.where(rear, 1.5, np.inf)
    # its other beams are no readings, so only the promoted rear beams speak (none of them crosses the front cell)
    back = RealScan("lidar", 1.1, 1.1 + PERIOD, ANGLES, r, rear.copy(), np.zeros(len(ANGLES), bool), limit,
                    origin="real", no_return=rear)
    snap = run(ring(1.0, front=1.0), ring(1.1, front=np.inf, no_return=True), back, t_end=1.3).snapshot
    assert at(snap, 1.0) == OCCUPIED


def test_the_promoted_masks_leave_with_their_scans():
    lay = run(ring(1.0, front=np.inf, no_return=True), t_end=1.15)
    assert len(lay._promoted) == 1  # noqa: SLF001
    for k in range(2, 8):
        s = ring(1.0 + k * 0.1)
        lay.add_scan(s, s.last_s + 0.01)
    assert lay._promoted == {}  # noqa: SLF001 -- pruned with the grid's own scans


# ------------------------------------------------------------------ warnings and status (plan 3-4)

def test_closed_sectors_and_an_unmarked_format_are_told_when_they_change():
    lay = layer()
    lay.no_return_static = {"sector_deg": 20.0, "sector_base_deg": -180.0}
    s = ring(1.0, front=np.inf, no_return=True)
    s.no_return_mode, s.no_return_closed = "nr1", (9, 0)
    lay.add_scan(s, 1.11)
    s2 = ring(1.1, front=np.inf, no_return=True)
    s2.no_return_mode, s2.no_return_closed = "nr1", (0, 9)  # the same set: not told again
    lay.add_scan(s2, 1.21)
    s3 = ring(1.2)
    s3.no_return_mode = "nan0"
    lay.add_scan(s3, 1.31)
    ev = [(k, sensor, ep, {x: v for x, v in values.items() if x != "at_s"})
          for k, sensor, ep, values in lay.take_sparse_events()]
    assert ev == [("no_return_sector_closed", "lidar", 0,
                   {"sectors": [0, 9], "sector_deg": 20.0, "sector_base_deg": -180.0}),
                  ("no_return_unsupported", "lidar", 0, {"ranges": "nan0"})]
    assert lay.no_return_state["lidar"]["mode"] == "nan0" and lay.no_return_state["lidar"]["closed"] == ()


def test_a_layer_without_a_policy_tells_nothing():
    lay = layer()
    lay.add_scan(ring(1.0), 1.11)  # no_return_mode None: no policy
    assert lay.take_sparse_events() == [] and lay.no_return_state == {}


def test_the_start_warnings_name_an_unmeasured_mount_and_ring_off_directions():
    from dataclasses import replace
    from types import SimpleNamespace

    from forklift_core.live import real_run as rr
    from forklift_core.sensors import lidar_cfg as lc

    body = (-0.17, 0.84, 0.315)
    base = lc.LidarConfig(mount=(0.22, 0.0, 1.05, 0.0), mount_measured=False, mask_rad=(), limit_m=5.7,
                          scan_period_s=0.12, first_beam_err_s=None, no_return_clear_m=1.5,
                          no_return_ring_margin_m=0.05)
    nominal = lc.with_no_return_policy(base, body=body, range_min_m=0.2)
    assert rr.no_return_static(nominal) == {"clear_m": 1.5, "mount_measured": False, "sector_deg": 20.0,
                                            "sector_base_deg": -180.0, "ring_off_deg": 0}
    assert [w["what"] for w in rr.no_return_warnings(SimpleNamespace(lidar=nominal))] == ["lidar_mount_unmeasured"]
    near_rear = lc.with_no_return_policy(replace(base, mount=(-0.05, 0.0, 1.05, 0.0), mount_measured=True),
                                         body=body, range_min_m=0.2)
    warns = rr.no_return_warnings(SimpleNamespace(lidar=near_rear))
    assert [w["what"] for w in warns] == ["no_return_ring_off"] and warns[0]["directions_deg"] > 0
    assert rr.no_return_warnings(SimpleNamespace(lidar=None)) == []
    assert rr.no_return_static(base) is None  # no policy built: nothing to show


def test_a_replay_reports_the_policy_its_scan_source_promotes_by():
    """Codex 5b impl r1 P2-4: a replay has no ``prep.lidar``; its header, warnings and status read the replay's own
    lidar config, the one its ``ReplayScan`` promotes by."""
    from types import SimpleNamespace

    from forklift_core.live import real_run as rr
    from forklift_core.sensors import lidar_cfg as lc

    base = lc.LidarConfig(mount=(0.22, 0.0, 1.05, 0.0), mount_measured=False, mask_rad=(), limit_m=5.7,
                          scan_period_s=0.12, first_beam_err_s=None, no_return_clear_m=1.5,
                          no_return_ring_margin_m=0.05)
    cfg = lc.with_no_return_policy(base, body=(-0.17, 0.84, 0.315), range_min_m=0.2)
    replay = SimpleNamespace(lidar=None, replay=SimpleNamespace(lidar_cfg=cfg))
    assert rr.scan_lidar(replay) is cfg
    assert [w["what"] for w in rr.no_return_warnings(replay)] == ["lidar_mount_unmeasured"]
    assert rr.scan_lidar(SimpleNamespace(lidar=None, replay=None)) is None  # HIL: no scan source config
