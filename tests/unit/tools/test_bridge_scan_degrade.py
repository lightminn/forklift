"""The scan permit in a DEGRADE session (docs/plans/2026-12-04-teleop-degraded-parts.md 2.6, 3.3, 3.5): the odometry
follows the parts (no position from a missing MT or an unknown steering), the session-long scan hold while a driven
wheel's counts stand, and the reasons a permit cannot be judged."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pytest

from test_bridge_scan import BOX_AHEAD, CONFIG, CURVS, MOUNT, MS, T0, VEH, WALLS, World, bs, cast, scan

from forklift_core.mcu_link.messages import FaultFlag, McuState, Mode, RejectReason, StateFlag
from forklift_core.plant.bringup import Sample


def dstate(t_us, counts, duty, *, boot=1, steer=0.0):
    return McuState(t_us, boot, 1, 0, Mode.ARMED, RejectReason.NONE, FaultFlag(0), int(counts[0]), int(counts[1]),
                    0.0, 0.0, steer, 0.0, (0,) * 4, (int(duty[0]), int(duty[1]), 0, 0), (0xC0,) * 4, 0, 0,
                    StateFlag.DRIVERS_READY)


class DWorld(World):
    """World with a DEGRADE permit: each STATE carries the applied duty; ``frozen`` wheels' counts stand while the
    truck (and the scan's pose) moves; ``parts`` is what the bridge says of the steering and the MTs."""

    def __init__(self, boxes=(), **kw):
        super().__init__(boxes, **kw)
        self.permit = bs.ScanPermit(self.feed, mount=MOUNT, config_path=CONFIG, vehicle=VEH,
                                    v_max_mps=0.2, degrade=True, worker=bs.InlineLayer())
        self.frozen: set[int] = set()
        self.parts = {"steering_unknown": False, "mt_missing": (False, False)}

    def dstep(self, n=1, *, scans=True, speed=0.0, duty=(0, 0)):
        for _ in range(n):
            self.host += 20 * MS
            self.t_us += 20_000
            if speed:
                self.pose_x += speed * 0.02
                for i in (0, 1):
                    if i not in self.frozen:
                        self.counts[i] += speed * 0.02 / VEH.wheel_radius_m[i] * VEH.counts_per_wheel_rev[i] / (
                            2 * math.pi)
            st = dstate(self.t_us, [round(c) for c in self.counts], duty, boot=self.boot)
            self.permit.on_state(Sample(self.host, st), delay_s=0.03, parts=self.parts)
            if scans and (self.host - T0) % (100 * MS) == 0:
                angles, ranges = cast((self.pose_x, 0.0, 0.0), self.mount, WALLS + self.boxes)
                if self.override is not None:
                    ranges = self.override(angles, ranges)
                self.feed.queue.append(scan(self.k, self.host, ranges, angles))
                self.k += 1
            self.permit.poll(self.host)


def test_the_unjudgeable_reasons_are_named():
    w = DWorld()
    assert w.ask() == (0.0, "no_scan_yet")
    w.dstep(25)
    assert w.ask()[0] > 0.0
    timeout = w.permit.layer.permission.config.sensor_timeout_s
    last = w.permit.status()["last_scan_s"]
    while w.host / 1e9 <= last + timeout + 0.02:
        w.dstep(1, scans=False)
    assert w.ask() == (0.0, "scan_stale")


def test_without_degrade_the_reasons_stay_as_they_were():
    w = World()
    assert w.ask() == (0.0, "no_snapshot")


def test_an_unknown_steering_or_both_mts_missing_makes_the_odometry_invalid():
    for parts in ({"steering_unknown": True, "mt_missing": (False, False)},
                  {"steering_unknown": False, "mt_missing": (True, True)},
                  {"steering_unknown": True, "mt_missing": (False, True)}):
        w = DWorld()
        w.dstep(30)  # the yaw-rate gate needs STATEs over a scan's whole timing window first (about 0.35 s; Codex #869 r4 P2)
        w.parts = parts
        w.dstep(10)
        lim, why = w.ask()
        assert lim == 0.0 and why.startswith("odometry_invalid:"), why
        assert w.permit.status()["scans_used"] >= 3  # scans arrive, nothing holds them: each STATE breaks the layer


def test_a_standing_truck_with_unobserved_encoders_keeps_its_layer():
    """Duty 0 and counts still is a stand, not a break: the box ahead's zero permit stays (r7)."""
    w = DWorld([BOX_AHEAD])
    w.dstep(50)
    assert w.ask(1)[0] == 0.0 and w.permit.status()["breaks"] == 0
    assert w.ask(1)[1] != "no_snapshot"


def test_frozen_counts_under_duty_hold_the_scans_until_t_coast_then_a_new_layer():
    w = DWorld()
    w.dstep(25)
    used, gen = w.permit.status()["scans_used"], w.permit.status()["generation"]
    w.frozen = {0, 1}
    w.dstep(25, speed=0.1, duty=(400, 400))  # the truck moves, the counts do not
    s = w.permit.status()
    assert s["scans_used"] == used and s["hold"] is True and s["generation"] == gen
    assert s["dropped"].get("hold", 0) >= 4  # the scans that came meanwhile, dropped as held
    w.dstep(45, duty=(0, 0))  # 0.9 s of zero duty: still held
    assert w.permit.status()["hold"] is True and w.permit.status()["generation"] == gen
    w.dstep(10, duty=(0, 0))  # past 1.0 s: the motion meanwhile is unknown -- a new layer
    s = w.permit.status()
    assert s["hold"] is False and s["generation"] == gen + 1


def test_short_pulses_under_t_coast_keep_the_hold():
    w = DWorld()
    w.dstep(25)
    used = w.permit.status()["scans_used"]
    w.frozen = {0, 1}
    for _ in range(4):
        w.dstep(20, speed=0.05, duty=(400, 400))
        w.dstep(20, duty=(0, 0))
    assert w.permit.status()["hold"] is True and w.permit.status()["scans_used"] == used


def test_counts_moving_again_release_the_hold_keep_the_layer_and_restart_the_history():
    """A sound MT standing in stiction at the start: the counts move again, the layer (and its zero permit ahead)
    stays, the scans of the hold are dropped."""
    w = DWorld([BOX_AHEAD])
    w.dstep(25)
    gen = w.permit.status()["generation"]
    w.dstep(10, duty=(400, 400))  # driven, nothing moves (stiction)
    assert w.permit.status()["hold"] is True
    used = w.permit.status()["scans_used"]
    w.dstep(1, speed=0.01, duty=(450, 450))  # the counts move
    s = w.permit.status()
    assert s["hold"] is False and s["generation"] == gen and s["scans_used"] == used
    dropped = s["dropped"].get("before_states", 0) + s["dropped"].get("hold", 0)
    assert dropped >= 1
    w.dstep(1, speed=0.01, duty=(0, 0))  # the wheels coast through the interval the duty goes to 0
    w.dstep(20, duty=(0, 0))  # the yaw-rate gate needs STATEs over a scan's whole timing window first (about 0.35 s; Codex #869 r4 P2)
    assert w.permit.status()["hold"] is False
    assert w.permit.status()["scans_used"] > used and w.ask(1)[0] == 0.0


def test_one_wheel_frozen_under_duty_holds_too():
    w = DWorld()
    w.dstep(25)
    used = w.permit.status()["scans_used"]
    w.frozen = {1}
    w.dstep(10, speed=0.1, duty=(400, 400))
    assert w.permit.status()["hold"] is True and w.permit.status()["scans_used"] == used


def test_the_permit_without_degrade_ignores_the_parts():
    w = World()
    w.step(25)
    assert "hold" not in w.permit.status() or w.permit.status()["hold"] is False
    assert w.permit(CURVS, 1, 0.13)[0] > 0.0


def test_a_scan_of_the_held_time_arriving_after_the_release_is_not_placed():
    """The history restarts at the pose the counts came back at: a scan stamped inside the hold is never
    interpolated between the pose before it and the pose after it."""
    w = DWorld()
    w.dstep(25)
    w.dstep(10, duty=(400, 400))
    assert w.permit.status()["hold"] is True
    held_host = w.host - 60 * MS  # a time inside the hold
    w.dstep(1, speed=0.01, duty=(450, 450))
    assert w.permit.status()["hold"] is False
    used = w.permit.status()["scans_used"]
    angles, ranges = cast((w.pose_x, 0.0, 0.0), MOUNT, WALLS)
    w.feed.queue.append(scan(999, held_host + 120 * MS, ranges, angles, lag_ms=0))  # t_scan = stamp - period
    w.permit.poll(w.host)
    assert w.permit.status()["scans_used"] == used
    assert w.permit.status()["dropped"].get("before_states", 0) >= 1


def test_a_wheel_frozen_as_its_duty_goes_to_zero_holds():
    """The interval's duty is either end's: counts that stop in the interval the duty went to 0 hold too."""
    w = DWorld()
    w.dstep(25)
    w.dstep(10, speed=0.1, duty=(800, 800))
    assert w.permit.status()["hold"] is False
    w.frozen = {0}
    w.dstep(1, speed=0.1, duty=(0, 0))
    assert w.permit.status()["hold"] is True


def test_the_other_wheels_coasting_does_not_release_a_hold():
    """Codex impl review P2-1: R stands under duty (frozen), the duty goes to 0 and L coasts on -- the hold stays
    until R counts again or t_coast; the layer is not kept on L alone."""
    w = DWorld()
    w.dstep(25)
    gen = w.permit.status()["generation"]
    w.frozen = {1}
    w.dstep(10, speed=0.1, duty=(400, 400))
    assert w.permit.status()["hold"] is True
    w.dstep(5, speed=0.05, duty=(0, 0))  # L's counts keep coming, R's do not
    assert w.permit.status()["hold"] is True and w.permit.status()["generation"] == gen
    w.dstep(50, duty=(0, 0))
    assert w.permit.status()["generation"] == gen + 1  # t_coast: the motion meanwhile is unknown


def test_no_scan_is_placed_on_an_invalid_odometry_step():
    """P2-2: the position of an invalid step never goes into the history, so a scan of that time is not placed."""
    w = DWorld()
    w.dstep(25)
    w.parts = {"steering_unknown": True, "mt_missing": (False, False)}
    w.dstep(5, scans=False)
    used = w.permit.status()["scans_used"]
    angles, ranges = cast((w.pose_x, 0.0, 0.0), MOUNT, WALLS)
    # t_scan = stamp - period (0.1 s) lands on the last invalid step's own time (receipt - the 0.03 s delay)
    w.feed.queue.append(scan(999, w.host - 30 * MS + 100 * MS, ranges, angles, lag_ms=0))
    w.permit.poll(w.host)
    w.dstep(1, scans=False)
    assert w.permit.status()["scans_used"] == used


def test_a_stale_lidar_stays_stale_across_a_layer_restart():
    """P2-2: the newest scan used is kept when the layer starts again, so a lidar gone quiet reads scan_stale, not
    no_snapshot."""
    w = DWorld()
    w.dstep(25)
    w.parts = {"steering_unknown": True, "mt_missing": (False, False)}
    w.dstep(5, scans=False)
    w.parts = {"steering_unknown": False, "mt_missing": (False, False)}
    timeout = w.permit.layer.permission.config.sensor_timeout_s
    while w.host / 1e9 <= w.permit.last_used_s + timeout + 0.02:
        w.dstep(1, scans=False)
    assert w.ask() == (0.0, "scan_stale")


def test_wheels_that_count_again_in_turn_release_the_hold():
    """Codex impl review round 2 P2-2: both wheels stood; L counts in one interval and R in the next -- both came
    back, the hold is released ('moved') and the layer kept."""
    w = DWorld()
    w.dstep(25)
    gen = w.permit.status()["generation"]
    w.frozen = {0, 1}
    w.dstep(5, speed=0.1, duty=(400, 400))
    assert w.permit.status()["hold"] is True
    w.frozen = {1}
    w.dstep(1, speed=0.05, duty=(0, 0))  # L counts, R still
    assert w.permit.status()["hold"] is True
    w.frozen = {0}
    w.dstep(1, speed=0.05, duty=(0, 0))  # R counts, L still (coasting out)
    s = w.permit.status()
    assert s["hold"] is False and s["generation"] == gen


def test_a_reboot_drops_the_count_evidence_and_the_hold_stays():
    """Codex impl review round 3 P2-7: both wheels stood; L counts, the MCU reboots, then R alone counts -- the
    old boot's L evidence is not joined to the new boot's R: the hold stays until both count in the new boot (or
    t_coast, timed from the new boot's own clock)."""
    w = DWorld()
    w.dstep(25)
    w.frozen = {0, 1}
    w.dstep(5, speed=0.1, duty=(400, 400))
    assert w.permit.status()["hold"] is True
    w.frozen = {1}
    w.dstep(1, speed=0.05, duty=(0, 0))  # L counts, R still
    assert w.permit.status()["hold"] is True
    w.boot += 1
    w.t_us = 2_000_000
    w.frozen = {0}
    w.dstep(3, speed=0.05, duty=(0, 0))  # the new boot: R counts, L still
    assert w.permit.status()["hold"] is True
    w.frozen = set()
    w.dstep(1, speed=0.05, duty=(0, 0))  # both count in the new boot
    assert w.permit.status()["hold"] is False


def test_the_history_does_not_grow_while_held():
    """Codex impl review round 13 P2-4 (plan 2.6): while the scans are held, no new position goes into the history
    either."""
    w = DWorld()
    w.dstep(25)
    w.frozen = {0, 1}
    w.dstep(3, speed=0.1, duty=(400, 400))
    assert w.permit.status()["hold"] is True
    n = len(w.permit.hist)
    w.dstep(10, speed=0.1, duty=(400, 400))
    assert w.permit.status()["hold"] is True and len(w.permit.hist) == n



def drive_single(missing, *, frozen, flags=FaultFlag(0)):
    """A truck driving straight at 0.1 m/s for 1 s with one MT missing (its counts stand under duty)."""
    w = DWorld()
    w.dstep(25)
    w.parts = {"steering_unknown": False, "mt_missing": missing}
    w.frozen = set(frozen)
    x0 = w.permit.shown_pose(w.host / 1e9)["x_m"]
    w.dstep(50, speed=0.1, duty=(400, 400))
    return w, x0


def test_one_missing_mt_runs_the_odometry_on_the_other_wheel_with_the_steering():
    """Lead 2026-12-09: the truck's R MT read 0 or noise; the teleop local map keeps going on L and the steering
    angle -- no odometry_invalid, no scan hold for the missing wheel, the pose advances, the mode is named."""
    for missing, frozen, mode in (((False, True), {1}, "single_wheel_L"), ((True, False), {0}, "single_wheel_R")):
        w, x0 = drive_single(missing, frozen=frozen)
        st = w.permit.status()
        assert st["odometry"] == mode and st["odometry_invalid"] is None and st["hold"] is False, st
        assert w.permit.health() is None
        assert w.permit.shown_pose(w.host / 1e9)["x_m"] - x0 == pytest.approx(0.1, abs=0.005)
        assert w.permit.record_view()["odometry"] == mode


def test_both_wheels_present_keep_the_two_wheel_odometry_and_records_as_they_were():
    w = DWorld()
    w.dstep(25, speed=0.1, duty=(400, 400))
    assert w.permit.status()["odometry"] == "both"
    assert "odometry" not in w.permit.record_view()


def test_a_wheels_own_jump_fault_moves_the_odometry_to_the_other_wheel():
    w = DWorld()
    w.dstep(25)
    w.dstep(1, speed=0.1, duty=(400, 400))
    st = replace(dstate(w.t_us + 20_000, [round(c) for c in w.counts], (400, 400), boot=w.boot),
                 fault_flags=FaultFlag.ENCODER_JUMP_R)
    w.t_us += 20_000
    w.host += 20 * MS
    w.permit.on_state(Sample(w.host, st), delay_s=0.03, parts=w.parts)
    assert w.permit.status()["odometry"] == "single_wheel_L" and w.permit.odo_reason is None


def test_the_single_wheel_odometry_is_teleop_only():
    """Lead 2026-12-09: AUTO never runs on it -- only the teleop bridge's scan permit asks RealOdometry for one wheel."""
    repo = Path(__file__).resolve().parents[3]
    users = sorted(str(p.relative_to(repo)) for root in ("src", "tools", "deploy")
                   for p in (repo / root).rglob("*.py") if "use_wheel=" in p.read_text(encoding="utf-8"))
    assert users == ["tools/bridge_scan.py"], users


def test_scans_dropped_for_turning_fast_are_a_stop_not_a_stale_lidar():
    """Codex #869 r4 P2: in DEGRADE, scans that keep arriving but are dropped as turning_fast never read as
    scan_stale (whose operator cap would let an --obstacle-stop session drive on): the permit holds at 0."""
    w = DWorld()
    w.dstep(30)
    q_end = VEH.steering.angle_range[1]
    for _ in range(40):  # a hard turn at speed for 0.8 s
        w.host += 20 * MS
        w.t_us += 20_000
        for i in (0, 1):
            w.counts[i] += 0.15 * 0.02 / VEH.wheel_radius_m[i] * VEH.counts_per_wheel_rev[i] / (2 * math.pi)
        st = dstate(w.t_us, [round(c) for c in w.counts], (400, 400), boot=w.boot, steer=q_end)
        w.permit.on_state(Sample(w.host, st), delay_s=0.03, parts=w.parts)
        if (w.host - T0) % (100 * MS) == 0:
            angles, ranges = cast((w.pose_x, 0.0, 0.0), w.mount, WALLS)
            w.feed.queue.append(scan(w.k, w.host, ranges, angles))
            w.k += 1
        w.permit.poll(w.host)
    assert w.permit.status()["dropped"].get("turning_fast", 0) >= 5
    assert w.ask() == (0.0, "turning_fast")


def test_a_refusal_reads_as_a_stop_only_while_the_lidar_keeps_delivering():
    """Codex #869 r5 P2: before any scan is placed a refused one is a stop (not no_snapshot's operator cap), and once
    the lidar falls silent past the sensor timeout a stale lidar reads as scan_stale again, whatever was refused."""
    w = DWorld()
    w.dstep(15)  # the first scans: no STATE at the start of their timing window yet
    assert w.permit.status()["scans_used"] == 0
    assert w.ask() == (0.0, "motion_uncovered")
    w.dstep(30)
    assert w.permit.status()["scans_used"] > 0 and w.ask()[1] != "motion_uncovered"
    w.permit.refused = (w.host / 1e9, "turning_fast")  # a refused scan, then silence
    w.dstep(int(w.permit.layer.permission.config.sensor_timeout_s / 0.02) + 10, scans=False)
    assert w.ask() == (0.0, "scan_stale")


def test_one_wheels_scan_motion_speed_is_not_halved_by_the_missing_count():
    """The scan gate's speed (#869) with one MT missing: the frozen count is no speed -- the wheel in use, bounded at
    the largest curvature as the inner wheel, never under the true 0.1 m/s."""
    w, _ = drive_single((False, True), frozen={1})
    k_b2 = VEH.steering.curvature_bound([0.0], 0.117 + w.permit.steer_rate * 0.02) * VEH.track_m / 2.0
    v = w.permit._motion[-1][2]
    both = DWorld()
    both.dstep(25)
    both.dstep(50, speed=0.1, duty=(400, 400))
    assert v >= 0.1 and v == pytest.approx(both.permit._motion[-1][2] / (1 - k_b2), rel=0.1), v


def test_a_wheel_coming_back_counts_from_its_next_interval_not_with_what_it_gathered():
    """Codex odo r1 P2-1: R missing (frozen) then back with a jump of counts in one STATE -- that interval stays on L,
    the pose does not take R's catch-up, and both wheels are used from the interval after."""
    w, x0 = drive_single((False, True), frozen={1})
    w.counts[1] = w.counts[0]  # R catches up all at once
    w.parts = {"steering_unknown": False, "mt_missing": (False, False)}
    w.frozen = set()
    w.dstep(1, speed=0.1, duty=(400, 400))
    assert w.permit.used_wheels == (0,)
    w.dstep(1, speed=0.1, duty=(400, 400))
    assert w.permit.used_wheels == (0, 1)
    assert w.permit.shown_pose(w.host / 1e9)["x_m"] - x0 == pytest.approx(0.104, abs=0.006)


def test_a_wheel_going_missing_neither_keeps_nor_releases_the_hold():
    """Codex odo r1 P2-2: R stood under duty and held the scans; once R is marked missing the hold ends ("moved",
    the history starting again) as L drives on, and noise on the missing R does not release a hold L keeps."""
    w = DWorld()
    w.dstep(25)
    w.frozen = {1}
    w.dstep(3, speed=0.1, duty=(400, 400))
    assert w.permit.hold
    w.parts = {"steering_unknown": False, "mt_missing": (False, True)}
    w.dstep(2, speed=0.1, duty=(400, 400))
    assert not w.permit.hold
    w2 = DWorld()
    w2.dstep(25)
    w2.parts = {"steering_unknown": False, "mt_missing": (False, True)}
    w2.frozen = {0, 1}
    w2.dstep(3, speed=0.1, duty=(400, 400))
    assert w2.permit.hold
    w2.counts[1] += 1  # noise on the missing wheel
    w2.dstep(1, duty=(400, 400))
    assert w2.permit.hold


def test_an_interval_with_no_wheel_trusted_at_both_ends_neither_holds_nor_releases():
    """Codex odo r2 P2-1: on R (L missing), R stands under duty and holds; then L is trusted and R missing in one
    STATE (no wheel trusted at both ends of that interval) -- the hold stays, and no count of that interval starts or
    ends one."""
    w = DWorld()
    w.dstep(25)
    w.parts = {"steering_unknown": False, "mt_missing": (True, False)}
    w.frozen = {1}
    w.dstep(3, speed=0.1, duty=(400, 400))
    assert w.permit.hold and w.permit.used_wheels == (1,)
    w.parts = {"steering_unknown": False, "mt_missing": (False, True)}
    w.frozen = set()
    w.dstep(1, speed=0.1, duty=(400, 400))
    assert w.permit.used_wheels == () and w.permit.hold


def test_a_wheel_back_after_both_were_missing_references_and_integrates_the_next_interval():
    """Codex odo r2 P2-2: both MTs missing (odometry cut), then L back: that STATE is the reference, the next
    interval integrates (no second cut, no lost interval)."""
    w = DWorld()
    w.dstep(25)
    w.parts = {"steering_unknown": False, "mt_missing": (True, True)}
    w.dstep(5, speed=0.1, duty=(400, 400))
    breaks = w.permit.breaks
    w.parts = {"steering_unknown": False, "mt_missing": (False, True)}
    w.frozen = {1}
    w.dstep(1, speed=0.1, duty=(400, 400))
    x0 = w.permit.pose[0]
    w.dstep(1, speed=0.1, duty=(400, 400))
    assert w.permit.breaks == breaks and w.permit.odo_reason is None
    assert w.permit.pose[0] - x0 == pytest.approx(0.002, abs=0.0015)


def test_the_wheel_pose_follows_both_encoders_and_restarts_when_one_goes():
    """Drive-to-spot plan D2: ``odom_wheel`` from the rear encoders alone (the steering's reading does not enter it);
    one MT missing ends it (restart) while the steering odometry goes on on the other wheel."""
    w = DWorld()
    w.dstep(25, speed=0.1, duty=(400, 400))
    v0 = w.permit.wheel_pose.view()
    assert v0 is not None and v0["yaw_rad"] == pytest.approx(0.0, abs=1e-9)
    w.parts = {"steering_unknown": True, "mt_missing": (False, False)}
    w.dstep(25, speed=0.1, duty=(400, 400))
    v1 = w.permit.wheel_pose.view()
    assert v1["restarts"] == v0["restarts"] and v1["x_m"] - v0["x_m"] == pytest.approx(0.05, abs=0.003)
    w.parts = {"steering_unknown": False, "mt_missing": (False, True)}
    w.frozen = {1}
    w.dstep(5, speed=0.1, duty=(400, 400))
    assert w.permit.wheel_pose.view() is None and w.permit.wheel_pose.restarts == v0["restarts"] + 1


def test_with_the_link_the_odometry_turns_on_the_wheel_the_table_holds():
    """Drive-to-spot plan D3/D6: ``set_link`` feeds the odometry the steering-map angle of the wheel the loose link's
    play operator holds at the measured motor angle -- inside the band the wheel stays where it was; an unreadable
    steering stays unreadable."""
    import math

    from forklift_core.plant import steer_link as sl

    w = DWorld()
    p = w.permit
    link = sl.load(use="loose")
    p.set_link(link, 0.66)
    curv = p.odo.cfg.steering.curvature

    def wheel_of(q_eff):
        return math.atan(curv(q_eff) * 0.66)

    def through(q):  # as on_state uses it: the wheel committed once the odometry took the STATE
        out, p._link_wheel = p._through_link(q)
        return out

    assert wheel_of(through(0.0)) == pytest.approx(sl.middle(link, 0.0), abs=1e-6)  # unknown side: the band's middle
    up = through(0.3)
    assert wheel_of(up) == pytest.approx(link.branch(0, 0.3), abs=1e-6)  # turned up: the up branch
    held = p._link_wheel
    q_old, w_old = p._through_link(-0.3)  # a STATE the odometry refuses: nothing committed
    assert p._link_wheel == held and w_old != held
    back = through(0.25)  # a step back: the play operator's wheel (held inside the band)
    assert wheel_of(back) == pytest.approx(link.step(link.branch(0, 0.3), 0.25), abs=1e-6)
    assert math.isnan(through(math.nan)) and p._link_wheel is not None  # unreadable: the history kept
    p.set_link(None, 0.66)
    assert p._through_link(0.2) == (0.2, None)
