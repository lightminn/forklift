"""7b: the teleop bridge's scan permit (docs/design/2026-11-16-bridge-scan-permit.md) -- real scans (scan/1) and MCU
odometry into the existing obstacle layer and BundlePermit, pinned without the A2M12 by synthetic scans of boxes."""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from forklift_core.mcu_link.messages import (
    FaultFlag,
    McuState,
    Mode,
    RejectReason,
    StateFlag,
)
from forklift_core.perception.obstacle_grid import FREE, OCCUPIED
from forklift_core.plant.bringup import Sample
from forklift_core.plant.real_vehicle import load_real_vehicle
from forklift_core.sensors import scan_feed as sf

REPO = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("bridge_scan", REPO / "tools" / "bridge_scan.py")
bs = importlib.util.module_from_spec(spec)
sys.modules["bridge_scan"] = bs
spec.loader.exec_module(bs)

VEH = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
CONFIG = REPO / "config" / "real" / "obstacle_layer_real.yaml"
MS = 1_000_000
T0 = 50_000 * MS  # host monotonic start
MOUNT = (0.9, 0.0, 1.05, 0.0)  # rear-axle frame x, y, z, yaw (rad) -- a stand-in until S7 measures it
WALLS = [(-6.0, 7.0, 5.0, 5.4), (-6.0, 7.0, -5.4, -5.0), (6.6, 7.0, -5.0, 5.0), (-6.4, -6.0, -5.0, 5.0)]
BOX_AHEAD = (1.55, 1.85, -0.2, 0.2)  # 0.26 m ahead of the 1.29 m front face (rear-axle frame at the origin)
BOX_BEHIND = (-0.7, -0.4, -0.2, 0.2)
N_BEAMS = 720
CURVS = [-0.05, 0.0, 0.05]


def cast(pose, mount, boxes, n=N_BEAMS, rmax=12.0):
    """Ranges of a planar scan from ``mount`` on a truck at rear-axle ``pose`` against axis-aligned boxes."""
    x, y, th = pose
    mx, my, _mz, myaw = mount
    ox, oy = x + mx * math.cos(th) - my * math.sin(th), y + mx * math.sin(th) + my * math.cos(th)
    angles = -math.pi + np.arange(n) * (2 * math.pi / n)
    world = th + myaw + angles
    dx, dy = np.cos(world), np.sin(world)
    best = np.full(n, np.inf)
    for x0, x1, y0, y1 in boxes:
        with np.errstate(divide="ignore", invalid="ignore"):
            tx0, tx1 = (x0 - ox) / dx, (x1 - ox) / dx
            ty0, ty1 = (y0 - oy) / dy, (y1 - oy) / dy
        tmin = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
        tmax = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
        hit = (tmax >= np.maximum(tmin, 0.0)) & (tmin > 0)
        best = np.where(hit & (tmin < best), tmin, best)
    ranges = np.where(best <= rmax, best, np.nan)
    return angles, ranges


def scan(k, host_ns, ranges, angles=None, *, lag_ms=20, n=None):
    n = len(ranges) if n is None else n
    angles = -math.pi + np.arange(n) * (2 * math.pi / n) if angles is None else angles
    stamp = host_ns - lag_ms * MS
    return sf.RealScan(k, stamp, host_ns, host_ns - stamp, np.asarray(angles, float), np.asarray(ranges, float), None,
                       {"frame_id": "laser", "scan_time": 0.1, "time_increment": 0.1 / n, "range_min": 0.2,
                        "range_max": 12.0, "sys_minus_mono_ns": 0})


class Feed:
    def __init__(self):
        self.queue = []

    def poll(self):
        out, self.queue = self.queue, []
        return out


def state(t_us, counts=(0, 0), *, boot=1, steer=0.0, faults=None, mode=Mode.ARMED):
    faults = FaultFlag(0) if faults is None else faults
    return McuState(t_us, boot, 1, 0, mode, RejectReason.NONE, faults, int(counts[0]), int(counts[1]), 0.0, 0.0,
                    steer, 0.0, (0,) * 4, (0,) * 4, (0xC0,) * 4, 0, 0, StateFlag.DRIVERS_READY)


class World:
    """The permit, a synthetic feed and a synthetic MCU: STATE every 20 ms, a scan every 100 ms."""

    def __init__(self, boxes=(), *, mount=MOUNT, mask=None, config=CONFIG, worker=None, **kw):
        self.feed = Feed()
        self.permit = bs.ScanPermit(self.feed, mount=mount, config_path=config, vehicle=VEH, v_max_mps=0.2,
                                    mask_deg=mask, worker=bs.InlineLayer() if worker is None else worker, **kw)
        self.boxes, self.mount = list(boxes), mount
        self.host, self.t_us, self.k, self.counts, self.boot, self.pose_x = T0, 1_000_000, 0, [0.0, 0.0], 1, 0.0
        self.override = None  # ranges to send instead of the cast

    def step(self, n=1, *, scans=True, speed=0.0):
        for _ in range(n):
            self.host += 20 * MS
            self.t_us += 20_000
            if speed:
                self.pose_x += speed * 0.02
                for i in (0, 1):
                    self.counts[i] += speed * 0.02 / VEH.wheel_radius_m[i] * VEH.counts_per_wheel_rev[i] / (2 * math.pi)
            self.permit.on_state(Sample(self.host, state(self.t_us, [round(c) for c in self.counts], boot=self.boot)),
                                 delay_s=0.03)
            if scans and (self.host - T0) % (100 * MS) == 0:
                angles, ranges = cast((self.pose_x, 0.0, 0.0), self.mount, WALLS + self.boxes)
                if self.override is not None:
                    ranges = self.override(angles, ranges)
                self.feed.queue.append(scan(self.k, self.host, ranges, angles))
                self.k += 1
            self.permit.poll(self.host)

    def ask(self, direction=1, check=0.13):
        return self.permit(CURVS, direction, check)


def test_open_floor_gives_a_nonzero_permit_and_takes_each_scans_own_angles():
    w = World()
    assert w.ask()[0] == 0.0  # nothing seen yet
    w.step(35)  # the yaw-rate gate needs STATEs over a scan's whole timing window first (about 0.35 s; Codex #869 r4 P2)
    lim, why = w.ask()
    assert lim > 0.0, why
    assert w.permit.status()["scans_used"] >= 4
    # a scan with another beam count goes in with its own angles
    angles, ranges = cast((0.0, 0.0, 0.0), MOUNT, WALLS, n=500)
    w.feed.queue.append(scan(99, w.host + 20 * MS, ranges, angles))
    w.step(1, scans=False)
    assert w.ask()[0] > 0.0


def test_a_box_ahead_stops_forward_not_reverse_and_clearing_it_reopens():
    w = World([BOX_AHEAD])
    w.step(25)
    assert w.ask(1)[0] == 0.0
    assert w.ask(-1)[0] > 0.0
    w.boxes = []
    w.step(25)
    assert w.ask(1)[0] > 0.0


def test_a_box_behind_stops_reverse_only():
    w = World([BOX_BEHIND])
    w.step(25)
    assert w.ask(1)[0] > 0.0 and w.ask(-1)[0] == 0.0


def test_a_backward_mount_keeps_the_world_where_it_is():
    back = (0.9, 0.0, 1.05, math.pi)
    w = World([BOX_AHEAD], mount=back)
    w.step(25)
    assert w.ask(1)[0] == 0.0 and w.ask(-1)[0] > 0.0


def cell_state(snap, x, y):
    i = int(math.floor((x - snap.origin_x_m) / snap.resolution_m))
    j = int(math.floor((y - snap.origin_y_m) / snap.resolution_m))
    return int(snap.state[i, j])


def test_masked_beams_are_not_used_and_unknown_ahead_blocks():
    # the mount's own body hides the forward sector: the box there is not marked and what it hides stays unknown --
    # forward is closed, and so is reversing, since the hull's fork part (ahead of the body) is unseen
    w = World([BOX_AHEAD], mask=[(-30.0, 30.0)])
    w.step(25)
    snap = w.permit.layer.snapshot
    assert cell_state(snap, 1.6, 0.0) != OCCUPIED and cell_state(snap, 1.6, 0.0) != FREE
    assert w.ask(1)[0] == 0.0 and w.ask(-1)[0] == 0.0
    # a narrow mask straight behind leaves forward open and closes reversing (what it hides is in the reverse path);
    # a mask over the band beside the hull closes both -- the permission needs the truck's surroundings seen
    w2 = World(mask=[(170.0, 180.0)])
    w2.step(25)
    assert w2.ask(1)[0] > 0.0 and w2.ask(-1)[0] == 0.0
    w3 = World(mask=[(130.0, 150.0)])
    w3.step(25)
    assert w3.ask(1)[0] == 0.0


def test_unknown_ranges_ahead_block():
    w = World()
    w.override = lambda a, r: np.where(np.abs(a) < math.radians(40), np.nan, r)
    w.step(25)
    # unknown ahead closes forward; reversing too, since the hull's fork part ahead of the body is not seen free
    assert w.ask(1)[0] == 0.0 and w.ask(-1)[0] == 0.0
    w.override = None
    w.step(25)
    assert w.ask(1)[0] > 0.0


def test_a_recorded_scan_frame_replays_to_the_same_permit():
    w = World([BOX_AHEAD])
    feed = sf.ScanFeed()
    off = 1_700_000_000_000 * MS
    frames = []
    for k in range(sf.ESTABLISH_COUNT + 20):
        host = T0 + (k + 1) * 100 * MS
        angles, ranges = cast((0.0, 0.0, 0.0), MOUNT, WALLS + [BOX_AHEAD])
        head = {"scan_id": k, "ros_stamp_ns": host - 20 * MS + off, "recv_mono_ns": host, "sys_minus_mono_ns": off,
                "angle_min": float(angles[0]), "angle_increment": float(angles[1] - angles[0]),
                "time_increment": 0.1 / len(angles), "scan_time": 0.1, "range_min": 0.2, "range_max": 12.0,
                "frame_id": "laser", "n": len(angles)}
        frames.append((host, sf.encode_frame(head, np.nan_to_num(ranges, nan=0.0), None)))
    judged = {host: feed.judge(data, host)[0] for host, data in frames}
    for _ in range(5 * (sf.ESTABLISH_COUNT + 20)):
        w.host += 20 * MS
        w.t_us += 20_000
        w.permit.on_state(Sample(w.host, state(w.t_us)), delay_s=0.03)
        got = judged.get(w.host)
        if got is not None:
            w.feed.queue.append(got)
        w.permit.poll(w.host)
    assert w.permit.status()["scans_used"] >= 15
    assert w.ask(1)[0] == 0.0 and w.ask(-1)[0] > 0.0


def test_silence_closes_after_the_timeout_and_not_before():
    w = World()
    w.step(25)
    last = w.permit.status()["last_scan_s"]
    timeout = w.permit.layer.permission.config.sensor_timeout_s
    while w.host / 1e9 < last + timeout - 0.03:
        w.step(1, scans=False)
    assert w.ask()[0] > 0.0
    while w.host / 1e9 <= last + timeout + 0.02:
        w.step(1, scans=False)
    assert w.ask()[0] == 0.0


def test_late_and_early_scans_are_dropped():
    w = World()
    w.step(25)
    used = w.permit.status()["scans_used"]
    angles, ranges = cast((0.0, 0.0, 0.0), MOUNT, WALLS)
    w.feed.queue.append(scan(500, w.host + 20 * MS, ranges, angles, lag_ms=160))  # stamp -> receipt over 0.15 s
    w.step(1, scans=False)
    st = w.permit.status()
    assert st["scans_used"] == used and st["dropped"].get("late", 0) == 1
    w2 = World()
    w2.feed.queue.append(scan(0, T0 + 10 * MS, ranges, angles))  # before any STATE
    w2.permit.poll(T0 + 10 * MS)
    assert w2.permit.status()["dropped"].get("before_states", 0) == 1


def test_the_error_table_carries_the_timing_uncertainty_on_both_sides():
    w = World()
    p = w.permit
    dt = p.timing["dt_s"]
    kappa = max(abs(k) for k in VEH.auto_command_curvature_range)  # the table's yaw: AUTO's range (2026-12-09)
    assert p.timing["d_e_m"] == pytest.approx(0.2 * dt) and p.timing["d_psi_rad"] == pytest.approx(0.2 * kappa * dt)
    assert p.timing["yaw_rate_max_rad_s"] == pytest.approx(0.2 * kappa)
    assert p.timing["kappa_map_inv_m"] == pytest.approx(max(abs(k) for k in VEH.steering.curvatures_inv_m))
    base = p.base_table
    grid = p.layer.grid
    for age, rho in ((0.1, 1.0), (0.3, 4.0)):
        e0, psi0 = base.at(age)
        want = e0 + p.timing["d_e_m"] + 2 * rho * math.sin((psi0 + p.timing["d_psi_rad"]) / 2)
        assert grid.radius_m(age, rho, sensor=False) == pytest.approx(want)


def test_a_table_shorter_than_the_use_age_is_refused(tmp_path):
    import json

    import yaml

    cfg = yaml.safe_load(CONFIG.read_text())
    short = tmp_path / "age.json"
    short.write_text(json.dumps({"ages_s": [0.1, 0.2], "cumulative_position_m": [0.01, 0.02],
                                 "cumulative_yaw_rad": [0.001, 0.002]}))
    cfg["odometry_age"] = str(short)
    path = tmp_path / "layer.yaml"
    path.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="age table"):
        bs.ScanPermit(Feed(), mount=MOUNT, config_path=path, vehicle=VEH, v_max_mps=0.2, worker=bs.InlineLayer())


def test_an_odometry_break_closes_at_once_and_reopens_on_new_scans():
    w = World()
    w.step(25)
    assert w.ask()[0] > 0.0
    w.boot = 2  # the MCU rebooted
    w.step(1, scans=False)
    lim, why = w.ask()
    assert lim == 0.0 and w.permit.status()["breaks"] == 1
    w.step(25)
    assert w.ask()[0] > 0.0


def test_driving_advances_the_bundle_cache():
    w = World()
    w.step(25)
    w.ask()
    w.step(5, speed=0.1)
    w.ask()
    since = [e["since_m"] for e in w.permit.bundle._cache.values()]
    assert since and max(since) > 0.0 or w.permit.status()["driven_m"] > 0.0
    assert w.permit.status()["driven_m"] == pytest.approx(0.1 * 0.02 * 5, rel=0.05)


def test_bad_config_or_mount_is_refused():
    with pytest.raises(ValueError):
        bs.ScanPermit(Feed(), mount=(0.9, 0.0, float("nan"), 0.0), config_path=CONFIG, vehicle=VEH, v_max_mps=0.2,
                      worker=bs.InlineLayer())
    with pytest.raises(ValueError):
        bs.parse_mount("0.9,0.0,1.05")
    assert bs.parse_mount("0.9,0,1.05,180") == pytest.approx((0.9, 0.0, 1.05, math.pi))


def test_a_state_delay_over_the_budget_or_unknown_closes():
    w = World()
    w.step(25)
    assert w.ask()[0] > 0.0
    w.host += 20 * MS
    w.t_us += 20_000
    w.permit.on_state(Sample(w.host, state(w.t_us)), delay_s=0.05)  # over the 0.03 s the timing budget assumed
    assert w.ask() == (0.0, "state_delay_over_budget")
    w.host += 20 * MS
    w.t_us += 20_000
    w.permit.on_state(Sample(w.host, state(w.t_us)), delay_s=None)
    assert w.ask() == (0.0, "state_delay_over_budget")
    w.step(1)  # the next STATE back inside the budget
    assert w.ask()[0] > 0.0


def test_on_the_raw_clock_the_budget_judges_the_raw_bound():
    """hostclock v3: the teleop CLI's bounds are RAW bounds converted by ``mono_span_ns``; the file's 0.03 s still
    judges the RAW bound, so a RAW bound of exactly 30 ms passes and one a microsecond over does not."""
    from forklift_core.hostclock import mono_span_ns
    w = World(raw_link=True)
    w.step(25)
    for raw_ns, open_ in ((30_000_000, True), (30_001_000, False)):
        w.host += 20 * MS
        w.t_us += 20_000
        w.permit.on_state(Sample(w.host, state(w.t_us)), delay_s=mono_span_ns(raw_ns) / 1e9)
        assert (w.ask()[0] > 0.0) is open_, raw_ns
    assert w.ask() == (0.0, "state_delay_over_budget")


def test_synthetic_scan_frames_never_open_a_real_bridge():
    w = World()
    w.step(25)
    w.feed.synthetic_frames = 1
    assert w.ask() == (0.0, "synthetic_scan")
    w.permit.allow_synthetic = True
    assert w.ask()[0] > 0.0


def test_parse_mask():
    assert bs.parse_mask("170:180,-180:-170") == [(170.0, 180.0), (-180.0, -170.0)]
    assert bs.parse_mask(None) == [] and bs.parse_mask("") == []
    with pytest.raises(ValueError):
        bs.parse_mask("10:5")


def test_a_scan_newer_than_the_newest_state_is_dropped_not_pinned():
    w = World()
    w.step(25)
    angles, ranges = cast((0.0, 0.0, 0.0), MOUNT, WALLS)
    future = w.host + 400 * MS
    w.feed.queue.append(scan(700, future, ranges, angles))  # its time is past every STATE so far
    w.permit.poll(w.host)
    assert w.permit.status()["dropped"].get("after_states", 0) == 1


def test_a_slow_scan_period_closes_and_a_normal_one_reopens():
    w = World()
    w.step(25)
    assert w.ask()[0] > 0.0
    angles, ranges = cast((0.0, 0.0, 0.0), MOUNT, WALLS)
    for _ in range(12):  # scans every 200 ms: past 1.5 x the nominal 100 ms
        w.step(10, scans=False)
        w.feed.queue.append(scan(w.k, w.host, ranges, angles))
        w.k += 1
        w.permit.poll(w.host)
    assert w.ask() == (0.0, "scan_period")
    w.step(60)
    assert w.ask()[0] > 0.0


def test_first_sample_stamped_scans_are_dropped_before_they_touch_the_period():
    """Codex 7a-2 rounds 1-2: the bridge places scans at (stamp - period), call-start stamps only; scans stamped at the
    SDK's first sample are dropped before the stamp history, so the period the permit checks stays as it was."""
    w = World()
    w.step(30)
    period_before = w.permit.period_s()
    for k in range(8):
        s = scan(1000 + k, w.host + k * 60 * MS, np.full(16, 2.0))
        s.meta["stamp_kind"] = "sdk_first_sample"
        w.feed.queue.append(s)
    w.permit.poll(w.host)
    assert w.permit.dropped.get("stamp_kind") == 8
    assert w.permit.period_s() == period_before


def test_the_console_anchor_follows_a_restart_until_the_first_arm_and_every_history_clear_counts():
    """Teleop console (c): the survey map placement reads ``anchor``/``anchor_restarts`` against ``restarts``. Before
    the first arm (``anchor_frozen``) a history restart takes the anchor again (the Jetson check 2026-12-07: a restart
    at the second STATE); once frozen it stays where it was."""
    w = World()
    assert w.permit.anchor is None and w.permit.restarts == 0 and not w.permit.anchor_frozen
    w.step(5)
    anchor = w.permit.anchor
    assert anchor is not None and w.permit.anchor_restarts == 0 and w.permit.restarts == 0
    w.step(5, speed=0.2)
    assert w.permit.anchor == anchor  # the anchor stays where the history began
    w.boot = 2  # an odometry break clears the history: not armed yet, so the anchor goes with it
    w.step(1, scans=False)
    assert w.permit.restarts == 1 and w.permit.anchor_restarts == 1
    assert w.permit.anchor == w.permit.hist[0][1] and w.permit.anchor != anchor
    retaken = w.permit.anchor
    w.permit.anchor_frozen = True  # the bridge's first arm
    w.boot = 3
    w.step(1, scans=False)
    assert w.permit.restarts == 2 and w.permit.anchor == retaken and w.permit.anchor_restarts == 1


def turning(q, speed, *, steer_ok=True, n=25, **kw):
    """A World whose STATEs carry steering ``q`` while the wheels roll at ``speed`` (straight-line counts: only the
    speed and the steering matter to the yaw-rate gate)."""
    w = World(**kw)
    w.step(30)  # past the first STATE's window (it has no earlier STATE: its speed bound is v_max)
    used = w.permit.status()["scans_used"]
    for _ in range(n):
        w.host += 20 * MS
        w.t_us += 20_000
        for i in (0, 1):
            w.counts[i] += speed * 0.02 / VEH.wheel_radius_m[i] * VEH.counts_per_wheel_rev[i] / (2 * math.pi)
        w.permit.on_state(Sample(w.host, state(w.t_us, [round(c) for c in w.counts], steer=q if steer_ok else math.nan)),
                          delay_s=0.03)
        if (w.host - T0) % (100 * MS) == 0:
            angles, ranges = cast((0.0, 0.0, 0.0), w.mount, WALLS)
            w.feed.queue.append(scan(w.k, w.host, ranges, angles))
            w.k += 1
        w.permit.poll(w.host)
    return w, w.permit.status()["scans_used"] - used


def test_a_scan_is_placed_unless_the_truck_turns_faster_than_the_table_allows():
    """Lead 2026-12-09: the timing yaw rests on the measured steering (widened by the backlash and the steering rate
    over the tail after the newest STATE) and the measured speed, not on the +-45 deg map's largest curvature --
    straight, or standing at full lock, the scans go in, a hard turn at speed is dropped as turning_fast."""
    q_end = VEH.steering.angle_range[1]
    for q, v, placed in ((0.0, 0.15, True), (q_end, 0.0, True), (q_end, 0.15, False), (0.1, 0.10, True),
                         (0.25, 0.12, False)):
        w, used = turning(q, v)
        assert (used > 0) == placed, (q, v, used, w.permit.status()["dropped"])
        assert (w.permit.status()["dropped"].get("turning_fast", 0) > 0) == (not placed), (q, v)


def test_a_survey_driven_by_hand_places_the_scans_of_a_full_lock_turn():
    """Codex survey-advisory r1 P2-5: refused, they ended in sensor_silent and a stop within half a second. The
    command cap stays the judging permit's."""
    w, used = turning(VEH.steering.angle_range[1], 0.15, by_hand=True)
    assert used > 0 and not w.permit.status()["dropped"].get("turning_fast")
    assert not str(w.ask()[1]).startswith("sensor_silent")
    assert w.permit.command_cap_mps() == pytest.approx(World().permit.command_cap_mps())


def test_the_yaw_rate_is_bounded_only_over_continuous_readable_states():
    """Codex #869 r4 P2: no STATE at or before the window's start, a gap or a steering that cannot be read leaves
    the rate unbounded (the scan dropped as motion_uncovered); a covered window takes the backlash and the rate over
    the tail after the newest STATE, the speed plus the acceleration over it."""
    from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD

    p = World().permit
    dt = p.timing["dt_s"]
    p._motion.clear()  # noqa: SLF001
    covered = [(1.0 - dt + 0.02 * i, (0.0,), 0.1, True) for i in range(int(2 * dt / 0.02) + 1)]
    p._motion.extend(covered)  # noqa: SLF001
    t_last = covered[-1][0]
    tail = max(0.0, 1.0 + dt - t_last)
    k = VEH.steering.curvature_bound([0.0], STEERING_BACKLASH_RAD + p.steer_rate * max(0.02, tail))
    want = (0.1 + p.accel * tail) * k
    assert p._yaw_rate_bound(1.0)[1] == pytest.approx(want) and want < p.timing["yaw_rate_max_rad_s"]  # noqa: SLF001
    # the window ends at the receipt: no tail past it
    k_r = VEH.steering.curvature_bound([0.0], STEERING_BACKLASH_RAD + p.steer_rate * 0.02)
    assert p._yaw_rate_bound(1.0, t_last) == pytest.approx((0.1, 0.1 * k_r))  # noqa: SLF001
    p._motion.clear()  # noqa: SLF001
    p._motion.extend(covered[3:])  # noqa: SLF001
    assert p._yaw_rate_bound(1.0) is None  # the history starts inside the window  # noqa: SLF001
    p._motion.clear()  # noqa: SLF001
    p._motion.extend(covered[:5] + covered[9:])  # noqa: SLF001
    assert p._yaw_rate_bound(1.0) is None  # a 0.1 s gap  # noqa: SLF001
    p._motion.clear()  # noqa: SLF001
    p._motion.extend(covered[:5] + [(covered[5][0], (math.nan,), 0.1, True)] + covered[6:])  # noqa: SLF001
    assert p._yaw_rate_bound(1.0) is None  # a steering that cannot be read  # noqa: SLF001
    p._motion.clear()  # noqa: SLF001
    p._motion.extend(covered[:5] + [(covered[5][0], (0.0,), 0.1, False)] + covered[6:])  # noqa: SLF001
    assert p._yaw_rate_bound(1.0) is None  # a STATE whose time is not proven (no delay bound)  # noqa: SLF001
    p._motion.clear()  # noqa: SLF001
    p._motion.extend([(t, (0.0,), 5.0, True) for t, *_ in covered])  # noqa: SLF001
    assert p._yaw_rate_bound(1.0)[0] >= 5.0  # never cut at v_max (Codex #869 r5 P1)  # noqa: SLF001


def test_untimed_states_carry_their_speed_and_steering_into_the_next_proven_one():
    """Codex #869 r6 P1-2: a STATE whose time is not proven stays out of the gate's history, but its speed bound and
    its steering ride on the next proven STATE -- a peak inside an untimed run is not lost."""

    class S:
        def __init__(self, us, c):
            self.boot_id, self.mcu_time_us, self.wheel_count_left, self.wheel_count_right = 1, us, c, c

    p = World().permit
    p._motion.clear()  # noqa: SLF001
    p._mprev = None  # noqa: SLF001
    p._motion_step(S(0, 0), 0.00, 0.0)  # noqa: SLF001
    p._motion_step(S(10_000, 20_000), 0.01, 0.3, timed=False)  # noqa: SLF001 -- a fast, untimed interval
    p._motion_step(S(20_000, 20_000), 0.02, 0.0)  # noqa: SLF001 -- standing, proven
    entry = p._motion[-1]  # noqa: SLF001
    assert len(p._motion) == 2 and entry[1] == (0.0, 0.3) and entry[2] > 1.0  # noqa: SLF001


@pytest.mark.parametrize("bit", [FaultFlag.STEER_SENSOR_INVALID])
def test_a_cut_steering_breaks_the_odometry(bit):
    """Codex impl r1 #3 (plan 2026-12-11-fw-minimal-stops 2): a cut steering's angle is not integrated -- the same NaN
    steering as the shared odometry."""
    w = World()
    w.step(25)
    assert w.ask()[0] > 0.0
    w.host += 20 * MS
    w.t_us += 20_000
    w.permit.on_state(Sample(w.host, state(w.t_us, [round(c) for c in w.counts], faults=bit)), delay_s=0.03)
    lim, _why = w.ask()
    assert lim == 0.0 and w.permit.status()["breaks"] == 1


@pytest.mark.parametrize("bit", [FaultFlag.ENCODER_STUCK_L, FaultFlag.ENCODER_POLARITY_R, FaultFlag.ENCODER_JUMP_L])
def test_a_wheel_report_held_for_the_arming_does_not_restart_the_layer_each_state(bit):
    """#914, fw-minimal-stops: a stuck or wrong-way wheel is reported for its whole arming on the newer image (the wheel
    open loop); as a continuity cut at every STATE the layer never builds. The wheel is taken out instead: the
    odometry runs on the other one and the layer goes on."""
    w = World()
    w.step(25)
    for _ in range(20):
        w.host += 20 * MS
        w.t_us += 20_000
        w.permit.on_state(Sample(w.host, state(w.t_us, [round(c) for c in w.counts], faults=bit)), delay_s=0.03)
    good = 1 if bit in (FaultFlag.ENCODER_STUCK_L, FaultFlag.ENCODER_POLARITY_L, FaultFlag.ENCODER_JUMP_L) else 0
    # a stuck or wrong-way report was judged over a window the counts were wrong over: one break where it rises (Codex
    # fw r3 P2-1); a jump's own interval is already left out
    late = bit in (FaultFlag.ENCODER_STUCK_L, FaultFlag.ENCODER_POLARITY_R)
    assert w.permit.status()["breaks"] == (1 if late else 0) and w.permit.used_wheels == (good,)


def test_an_old_state_after_a_reconnect_does_not_change_the_wheels_the_next_interval_rests_on():
    """Codex fw r3 P2-2: a STATE older than the last one (a reconnect's) is dropped by the odometry; the wheels
    trusted at the previous STATE stay those of the last accepted one, so the next interval keeps its motion."""
    w = World()
    w.step(25, speed=0.2)
    old = state(w.t_us - 40_000, [round(c) for c in w.counts], faults=FaultFlag.ENCODER_GAP)
    w.permit.on_state(Sample(w.host + 1 * MS, old), delay_s=0.03)
    assert w.permit.status()["breaks"] == 0 and w.permit.used_wheels == (0, 1)
    x = w.permit.pose[0]
    w.step(1, speed=0.2)
    assert w.permit.pose[0] - x > 0.003 and w.permit.used_wheels == (0, 1)


@pytest.mark.parametrize("bit", [FaultFlag.ENCODER_STUCK_L, FaultFlag.ENCODER_POLARITY_R])
def test_a_wheel_fault_an_older_image_latched_leaves_no_layer_after_its_clear(bit):
    """Codex #914 r1 P2: an older image latches FAULT on these bits. The counts and scans of the faulted stand go into
    no layer: every STATE of the FAULT cuts, and after the CLEAR the permit waits for scans of its own."""
    w = World()
    w.step(25)
    assert w.ask()[0] > 0.0
    for _ in range(10):
        w.host += 20 * MS
        w.t_us += 20_000
        w.permit.on_state(Sample(w.host, state(w.t_us, [round(c) for c in w.counts], faults=bit, mode=Mode.FAULT)),
                          delay_s=0.03)
    assert w.permit.status()["breaks"] == 10
    w.host += 20 * MS
    w.t_us += 20_000
    w.permit.on_state(Sample(w.host, state(w.t_us, [round(c) for c in w.counts])), delay_s=0.03)
    assert w.ask()[0] == 0.0


def test_the_cycle_record_carries_each_install_once_with_its_arc_count():
    # plan 2026-12-11-teleop-permit-cycle 4.1: the record says what a cycle's install cost and how many arcs it took
    w = World()
    w.step(35)
    w.permit.record_view()  # whatever the warm-up installed
    assert w.ask()[0] > 0.0
    inst = w.permit.record_view()["install"]
    assert inst["n"] >= 1 and set(inst["arcs"]) == {len(CURVS)} and inst["dirs"][0] == 1
    assert inst["wall_ms"] > 0.0 and inst["cpu_ms"] >= 0.0
    w.ask()  # the same layer: the arcs are reused, nothing installed
    assert "install" not in w.permit.record_view()


def test_the_permit_block_is_the_deciding_answers_and_is_logged_once_per_block():
    """Autonomous survey v6 PR-4a (the #918 follow-up): among this cycle's answers the smallest limit decides, a tie
    to the lower direction (TeleopDrive's min over the sorted directions); its block record counts only when it
    blocked for the arbiter's published reason, is new once per block and is cleared by the next poll."""
    from types import SimpleNamespace

    def rec(blocked, cell, direction):
        return {"blocked": blocked, "check": "stop_arc", "first_cell_xy_m": cell, "direction": direction}

    ns = SimpleNamespace(answers={}, _block_key=None)
    pb = lambda reason: bs.ScanPermit.permit_block(ns, reason)  # noqa: E731
    ns.permit_block = pb
    log = lambda reason, limit=0.0: bs.ScanPermit.log_permit_block(ns, reason, limit)  # noqa: E731
    fwd, rev = rec("occupied", [1.0, 0.0], 1), rec("unknown", [-1.0, 0.0], -1)
    ns.answers = {1: (5, 0.0, fwd), -1: (5, 0.0, rev)}
    assert pb("unknown") is rev and pb("occupied") is None  # the tie goes to -1, whose reason is unknown
    ns.answers = {1: (5, 0.0, fwd), -1: (5, 0.3, None)}
    assert pb("occupied") is fwd and pb(None) is None
    assert log("occupied") == (fwd, True) and log("occupied") == (fwd, False)  # held: written once
    ns.answers = {1: (6, 0.0, rec("occupied", [1.05, 0.0], 1))}
    block, new = log("occupied")
    assert new and block["first_cell_xy_m"] == [1.05, 0.0]  # a new nearest cell is a new block
    ns.answers = {1: (7, 0.4, None)}
    assert log("ok", 0.4) == (None, False) and ns._block_key is None
    ns.answers = {1: (8, 0.0, fwd)}
    assert log("occupied") == (fwd, True)  # the same block again after it cleared
    # a cycle held at 0 for another reason (a late scan, a late STATE) between two of one block: never let go, not new
    for why in ("layer_pending", "state_delay_over_budget"):
        ns.answers = {1: (9, 0.0, None)}
        assert log(why) == (None, False)
        ns.answers = {1: (10, 0.0, fwd)}
        assert log("occupied") == (fwd, False)
    ns.answers = {1: (10, 0.0, None)}
    assert log("scan_stale", 0.1) == (None, False)  # the DEGRADE cap: the truck may go, the block after it is new
    ns.answers = {1: (10, 0.0, fwd)}
    assert log("occupied") == (fwd, True)
    ns.answers = {}
    assert log(None) == (None, False)  # nothing asked (the stick let go): asked again, it is told again
    ns.answers = {1: (11, 0.0, fwd)}
    assert log("occupied") == (fwd, True)


def test_a_poll_clears_the_cycles_permit_answers():
    import inspect

    src = inspect.getsource(bs.ScanPermit.poll)
    assert src.index("self.answers = {}") < src.index("self._take()")
