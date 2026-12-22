"""B3-1 (docs/plans/2026-12-11-real-insert-depth-observe.md): the real truck's insert-depth observer -- standing scans
on the STATE history, P0 / end / during-lift selection decided late by acquisition time, the tilt from the IMU, the
worker's life cycle and the rows owned by their insertion. Synthetic layer scans ray-cast in a rack; time in core
seconds."""
import json
import math
import sys
import threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pytest

from forklift_core.live import insert_depth_real as idr
from forklift_core.localization.insert_depth import observe_insertion

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "localization"))
from test_insert_depth import RACK  # noqa: E402

MOUNT = (1.0, 0.0, 0.0)
GOAL = (0.40, 0.0, 0.0)
GENS = (0, 0, 0)  # odometry generation, scan boundary counter, IMU generation


def laser(rear, mount=MOUNT):
    x, y, t = rear
    ax, ay, my = mount
    return (x + ax * math.cos(t) - ay * math.sin(t), y + ax * math.sin(t) + ay * math.cos(t), t + my)


def ray_scan(world, pose, beams=1440, max_range=8.0):
    x, y, yaw = pose
    angles = np.linspace(-math.pi, math.pi, beams, endpoint=False)
    ranges = np.full(beams, np.inf)
    for i, a in enumerate(angles):
        dx, dy = math.cos(yaw + a), math.sin(yaw + a)
        best = max_range
        for (ax, ay), (bx, by) in world:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((ax - x) * ey - (ay - y) * ex) / den
            u = ((ax - x) * dy - (ay - y) * dx) / den
            if 0.05 < t < best and 0.0 <= u <= 1.0:
                best = t
        if best < max_range:
            ranges[i] = best
    return angles, ranges


def layer(rear, first_s, last_s, boundary=0, scan_id=0):
    angles, ranges = ray_scan(RACK, laser(rear))
    return idr.RealScan(first_s=first_s, last_s=last_s, angles=angles, ranges=ranges,
                        valid=np.isfinite(ranges), self_hit=np.zeros(len(ranges), bool), limit_m=8.0,
                        range_min=0.05, boundary=boundary, scan_id=scan_id)


def entry(lo, pose, *, lift=0.0, settled=True, continuous=True, included=True, gens=GENS, dt=0.01):
    return idr.StateEntry(lo=lo, hi=lo + dt, pose=tuple(pose), continuous=continuous, included=included,
                          lift_m=lift, settled=settled, gens=gens)


def history(t0, t1, pose_at, **kw):
    """One STATE every 10 ms from t0 to t1; ``pose_at(t)`` the odometry pose, ``kw`` per entry or callables of t."""
    out = []
    t = t0
    while t < t1 - 1e-9:
        args = {k: (v(t) if callable(v) else v) for k, v in kw.items()}
        out.append(entry(t, pose_at(t), **args))
        t += 0.01
    return out


# --- the stand over a scan -------------------------------------------------------------------------------------------

def still(t):
    return (0.0, 0.0, 0.0)


def test_a_settled_still_history_makes_a_scan_standing():
    h = history(0.0, 2.0, still)
    assert idr.stand_through(h, 0.5, 0.6, 0.6) == GENS


def test_a_creep_within_the_tolerances_is_not_a_stand_without_the_settled_evidence():
    """Codex plan review 3 P2: 0.8 mm over the window passes 1 mm; the commands not settled refuse it."""
    h = history(0.0, 2.0, lambda t: (0.0008 * t, 0.0, 0.0), settled=False)
    assert idr.stand_through(h, 0.5, 0.6, 0.6) is None


def test_a_pose_two_millimetres_off_inside_the_window_refuses_it():
    h = history(0.0, 2.0, lambda t: (0.002 if 0.55 <= t < 0.56 else 0.0, 0.0, 0.0))
    assert idr.stand_through(h, 0.5, 0.6, 0.6) is None


def test_the_lift_moving_inside_the_window_refuses_it():
    """Codex plan review 2 P2-1: a held rear axle does not hold the forks."""
    h = history(0.0, 2.0, still, lift=lambda t: 0.01 * t)
    assert idr.stand_through(h, 0.2, 0.6, 0.6) is None


def test_a_generation_change_inside_the_span_refuses_it():
    h = history(0.0, 2.0, still, gens=lambda t: (1, 0, 0) if t >= 0.58 else GENS)
    assert idr.stand_through(h, 0.5, 0.6, 0.6) is None


def test_a_window_without_a_state_after_it_is_not_decided():
    h = history(0.0, 0.6, still)
    assert idr.stand_through(h, 0.5, 0.6, 0.6) is None


def test_the_stand_must_run_to_the_transition():
    """P0's stand runs to the transition: a move after the scan but before the transition refuses it."""
    h = history(0.0, 2.0, lambda t: (0.01 if t >= 0.8 else 0.0, 0.0, 0.0))
    assert idr.stand_through(h, 0.5, 0.6, 0.6) == GENS
    assert idr.stand_through(h, 0.5, 0.6, 1.0) is None


def test_the_pose_is_interpolated_at_the_scan_middle():
    """Codex plan review 2 P2-3: each scan's own pose, not a reference pose."""
    h = history(0.0, 2.0, lambda t: (0.001 * t, 0.0, 0.0))
    x = idr.pose_at(h, 1.0)[0]
    assert x == pytest.approx(0.001, abs=2e-5)


def test_points_keep_only_valid_unblocked_beams_in_range():
    s = idr.RealScan(first_s=0, last_s=0.1, angles=np.array([0.0, math.pi / 2, 0.0, 0.0, 0.0]),
                     ranges=np.array([1.0, 2.0, 0.01, 9.0, 1.5]), valid=np.array([1, 1, 1, 1, 0], bool),
                     self_hit=np.array([0, 1, 0, 0, 0], bool), limit_m=8.0, range_min=0.05, boundary=0, scan_id=0)
    p = idr.scan_points(s)
    assert p.shape == (1, 2) and p[0] == pytest.approx((1.0, 0.0))


def test_the_tilt_is_the_angle_between_the_mean_accels():
    imu = [idr.ImuSample(gen=0, lo_s=0.5 + i * 0.01, hi_s=0.505 + i * 0.01, accel=(0.0, 0.0, 9.81)) for i in range(10)]
    t = math.radians(0.3)
    imu += [idr.ImuSample(gen=0, lo_s=1.5 + i * 0.01, hi_s=1.505 + i * 0.01,
                          accel=(9.81 * math.sin(t), 0.0, 9.81 * math.cos(t))) for i in range(10)]
    a = idr.mean_accel(imu, 0.5, 0.6, 0)
    b = idr.mean_accel(imu, 1.5, 1.6, 0)
    assert idr.tilt_between(a, b) == pytest.approx(t, abs=1e-9)
    assert idr.mean_accel(imu, 0.5, 0.55, 0) is None  # 5 samples, fewer than ten
    assert idr.mean_accel(imu, 0.5, 0.6, 1) is None  # another generation


# --- the observer ----------------------------------------------------------------------------------------------------

class Sync:
    """A worker stand-in that runs each job in the calling thread when polled (or never, ``hold``)."""

    def __init__(self, *, ready=True, hold=False, raise_=None):
        self.state = "ready" if ready else "starting"
        self.hold, self.raise_ = hold, raise_
        self.jobs, self.pending, self.closed = [], None, False
        self.warm_info = {"scipy": "/x/scipy", "s": 0.1}

    def start(self):
        pass

    @property
    def busy(self):
        return self.pending is not None

    def submit(self, job):
        self.jobs.append(job)
        self.pending = job
        return True

    def poll(self, now):
        if self.pending is None or self.hold:
            return None
        job, self.pending = self.pending, None
        if self.raise_ is not None:
            return ("error", f"error: {self.raise_}")  # MatchWorker's form
        return ("done", idr.run_job(job))

    def close(self, bound_s=2.0):
        self.closed = True
        running, self.pending = self.pending, None
        return running


class SyncSaver:
    """The saver run at once (or held)."""

    def __init__(self, hold=False):
        self.hold, self.jobs, self.done = hold, [], []

    def submit(self, tag, job):
        self.jobs.append(job)
        if not self.hold:
            self.done.append((tag, idr.save_npz(job)))

    def poll(self):
        out, self.done = self.done, []
        return out

    def close(self, bound_s=2.0):
        return self.poll()


def observer(tmp_path, worker=None, saver=None, **kw):
    return idr.InsertDepthObserver(mount=MOUNT, run_id="R", out_dir=tmp_path, worker=worker or Sync(),
                                   saver=saver or SyncSaver(), **kw)


def feed_insertion(ob, *, true_end=(0.40, 0.0, 0.0), odom_end=None, p0_still=True, end_scan=True, imu=True,
                   lift_from=None, mission=("m1", 1), gens=lambda t: GENS, limit=8.0, before_end=None,
                   on_tick=None):
    """C-like: standing 0-1 s at the origin (scans every 0.1 s), insert 1.0-3.0 s to ``odom_end`` in odometry
    (``true_end`` in the world), standing 3.0-4.0 s, the lift from 4.0 s (``lift_from``)."""
    odom_end = true_end if odom_end is None else odom_end
    lift_from = 4.0 if lift_from is None else lift_from

    def odom(t):
        f = min(max((t - 1.0) / 2.0, 0.0), 1.0)
        return (odom_end[0] * f, 0.0, 0.0)

    def true(t):
        f = min(max((t - 1.0) / 2.0, 0.0), 1.0)
        return (true_end[0] * f, 0.0, 0.0)

    def settled(t):
        return (t < 1.0 and p0_still) or 3.0 <= t < lift_from

    def lift(t):
        return 0.0 if t < lift_from else 0.05 * (t - lift_from)

    out = []
    t = 0.0
    k = 0
    while t < 7.0 - 1e-9:
        g = gens(t)
        ob.offer_state(entry(t, odom(t), lift=lift(t), settled=settled(t), gens=g))
        if imu:
            for d in (0.001, 0.005):
                ob.offer_imu(idr.ImuSample(gen=g[2], lo_s=t + d, hi_s=t + d + 0.003, accel=(0.0, 0.0, 9.81)))
        if abs(t / 0.1 - round(t / 0.1)) < 1e-6 and t >= 0.1:
            first = t - 0.1
            if end_scan or first < 2.5:
                sc = layer(true(first + 0.05), first, t - 0.001, boundary=g[1], scan_id=k)
                if limit != 8.0:
                    sc = sc._replace(limit_m=np.full(len(sc.ranges), limit))
                ob.offer_scan(sc)
            k += 1
        if on_tick is not None:
            on_tick(ob, t)
        if abs(t - 1.0) < 1e-6:
            ob.insert_started(t, odom=odom(t), rear=true(t), goal=GOAL, mission_id=mission[0], mission_gen=mission[1])
        if abs(t - 3.5) < 1e-6:
            ob.insert_ended(t, lifted=True, odom=odom(t), reason="path_end", candidate=True)
        out += ob.poll(t, mission_id=mission[0], mission_gen=mission[1])
        t = round(t + 0.01, 6)
    return out


def rows(events):
    return [e for e in events if e["kind"] == "row"]


def warnings(events):
    return [e["key"] for e in events if e["kind"] == "warning"]


def test_a_standing_pair_gives_one_row_with_the_matched_travel(tmp_path):
    ev = feed_insertion(observer(tmp_path))
    (r,) = rows(ev)
    assert r["verdict"] == "ok" and r["remaining_m"] == pytest.approx(0.0, abs=0.006)
    assert r["serial"] == 1 and r["mission_id"] == "m1" and r["final"]
    (f,) = [e for e in ev if e["kind"] == "file" and e.get("npz") == r["npz"]]
    assert (tmp_path / r["npz"]).exists() and len(f["npz_sha256"]) == 64
    assert warnings(ev) == []


def test_an_over_counting_odometry_warns_would_redrive(tmp_path):
    ev = feed_insertion(observer(tmp_path), true_end=(0.36, 0.0, 0.0), odom_end=(0.40, 0.0, 0.0))
    (r,) = rows(ev)
    assert r["verdict"] == "would_redrive" and r["remaining_m"] == pytest.approx(0.04, abs=0.006)
    assert warnings(ev) == ["insert_depth_would_redrive"]


def test_no_stand_before_the_insert_is_no_p0(tmp_path):
    """A's approach: no settled stand before the transition."""
    ev = feed_insertion(observer(tmp_path), p0_still=False)
    (r,) = rows(ev)
    assert r["verdict"] == "unmeasured" and r["reason"] == "no_p0"
    assert warnings(ev) == ["insert_depth_unmeasured"]


def test_a_scan_reaching_into_the_lift_is_never_the_verdicts(tmp_path):
    """Codex plan review 1 P2-1: no scan wholly between the stand's start and the lift -- unmeasured; the scan during
    the lift is kept for the offline match only."""
    ob = observer(tmp_path)
    ev = feed_insertion(ob, end_scan=False)
    (r,) = rows(ev)
    assert r["verdict"] == "unmeasured" and r["reason"] == "no_end_scan_before_lift"


def test_the_during_lift_scan_is_kept_never_matched(tmp_path):
    ob = observer(tmp_path)
    ev = feed_insertion(ob, lift_from=3.5)  # the lift starts at the transition: its scans move with the forks
    (r,) = rows(ev)
    assert r["during_lift_kept"] is True
    kept = [j for j in ob.saver.jobs if j["meta"]["kind"] == "during_lift"]
    assert kept and len(ob.worker.jobs) == 1  # the worker ran the verdict alone
    assert (tmp_path / "insert_depth" / "R_1_lift.npz").exists()


def test_no_imu_matches_but_is_tilt_unknown(tmp_path):
    ev = feed_insertion(observer(tmp_path), imu=False)
    (r,) = rows(ev)
    assert r["verdict"] == "unmeasured" and r["reason"] == "tilt_unknown" and r["verdict_if_level"] == "ok"
    assert r["remaining_m"] == pytest.approx(0.0, abs=0.006)


def test_a_late_result_goes_to_its_own_row_without_a_warning(tmp_path):
    """Codex plan review 1 P2-5: the result arrives after the next mission began."""
    w = Sync(hold=True)
    ob = observer(tmp_path, worker=w)
    feed_insertion(ob, true_end=(0.36, 0.0, 0.0), odom_end=(0.40, 0.0, 0.0))
    w.hold = False
    ev = ob.poll(8.0, mission_id="m2", mission_gen=2)
    (r,) = rows(ev)
    assert r["mission_id"] == "m1" and r["verdict"] == "would_redrive" and warnings(ev) == []


def test_a_wall_time_turns_observe_off_for_the_run(tmp_path):
    clock = [0.0]
    w = idr.MatchWorker(executor_factory=lambda: ThreadPoolExecutor(1), clock=lambda: clock[0], wall_s=30.0)
    gate = threading.Event()
    w._fn = lambda job: (gate.wait(5), {})[1]  # noqa: SLF001 -- a job that does not come back
    w.start()
    ob = observer(tmp_path, worker=w)
    w.await_warm(5.0)  # noqa: SLF001
    feed_insertion(ob)
    clock[0] = 100.0
    ev = ob.poll(8.0, mission_id="m1", mission_gen=1)
    gate.set()
    (r,) = rows(ev)
    assert r["verdict"] == "unmeasured" and r["reason"] == "wall_time" and ob.off == "wall_time"
    ev2 = feed_insertion(ob, mission=("m3", 3))
    assert rows(ev2)[0]["reason"] == "observe_off"


def test_a_raising_job_is_the_checks_error(tmp_path):
    ob = observer(tmp_path, worker=Sync(raise_="ValueError"))
    (r,) = rows(feed_insertion(ob))
    assert r["verdict"] == "unmeasured" and r["reason"] == "error: ValueError"


def test_a_worker_not_ready_turns_observe_off_once(tmp_path):
    ob = observer(tmp_path, worker=Sync(ready=False))
    ev = feed_insertion(ob)
    assert rows(ev)[0]["reason"] == "observe_off" and warnings(ev).count("insert_depth_worker_not_ready") == 1


def test_readiness_is_fixed_at_the_insertions_start(tmp_path):
    """Codex B3-1 impl review 1 P2-6: the warm-up ending during the first insertion does not switch it on."""
    w = Sync(ready=False)
    ob = observer(tmp_path, worker=w)

    def ready_later(ob_, t):
        if abs(t - 2.0) < 1e-6:
            w.state = "ready"
    ev = feed_insertion(ob, on_tick=ready_later)
    (warn,) = [e for e in ev if e.get("key") == "insert_depth_worker_not_ready"]
    assert warn["mission_id"] == "m1" and rows(ev)[0]["reason"] == "observe_off" and w.jobs == []


def _thread_worker(fn, wall_s, clock):
    w = idr.MatchWorker(executor_factory=lambda: ThreadPoolExecutor(1), clock=clock, wall_s=wall_s)
    w._fn = fn  # noqa: SLF001
    w.start()
    assert w.await_warm(60.0) == "ready"
    return w


def _wait_done(w):
    for _ in range(500):
        if w._job[0].done():  # noqa: SLF001
            return
        threading.Event().wait(0.01)


def test_a_job_that_took_past_the_wall_time_is_wall_time():
    """The worker's own measure of the job: 0.2 s against a 0.05 s bound, looked at before the caller's bound."""
    w = _thread_worker(lambda j: (threading.Event().wait(0.2), {"verdict": "ok"})[1], 0.05, lambda: 0.0)
    assert w.submit({})
    _wait_done(w)
    assert w.poll() == ("wall_time",)
    w.close()


def test_a_job_back_within_the_bound_is_done_however_late_it_is_looked_at():
    """Codex B3-1 impl review 3: a result made within the bound and looked at long after (the clock only forward)."""
    clock = [0.0]
    w = _thread_worker(lambda j: {"verdict": "ok"}, 30.0, lambda: clock[0])
    assert w.submit({})
    _wait_done(w)
    clock[0] = 30.1
    assert w.poll() == ("done", {"verdict": "ok"})
    w.close()


def test_close_takes_a_result_made_in_time_and_looked_at_late(tmp_path):
    clock = [0.0]
    w = _thread_worker(idr.run_job, 30.0, lambda: clock[0])
    ob = observer(tmp_path, worker=w)
    real_poll = w.poll
    w.poll = lambda now=None: None  # not looked at during the run
    feed_insertion(ob, on_tick=lambda ob_, t: _wait_done(w) if w.busy else None)
    w.poll = real_poll
    clock[0] = 31.0
    (r,) = rows(ob.close(8.0))
    assert r["verdict"] == "ok"


def test_close_takes_a_result_already_back(tmp_path):
    w = Sync(hold=True)
    ob = observer(tmp_path, worker=w)
    feed_insertion(ob)
    w.hold = False
    (r,) = rows(ob.close(8.0))
    assert r["verdict"] == "ok"


def test_a_per_beam_limit_is_read(tmp_path):
    """Codex B3-1 impl review 1 P2-1: the real converter gives one limit per beam."""
    (r,) = rows(feed_insertion(observer(tmp_path), limit=7.5))
    assert r["verdict"] == "ok"
    again = idr.rerun(tmp_path / r["npz"])
    assert again["remaining_m"] == r["remaining_m"]


def test_an_odometry_restart_between_p0_and_the_end_refuses_the_pair(tmp_path):
    (r,) = rows(feed_insertion(observer(tmp_path), gens=lambda t: (1, 0, 0) if t >= 2.0 else GENS))
    assert r["reason"] == "generation_change"


def test_a_scan_source_restart_between_p0_and_the_end_refuses_the_pair(tmp_path):
    (r,) = rows(feed_insertion(observer(tmp_path), gens=lambda t: (0, 1, 0) if t >= 2.0 else GENS))
    assert r["reason"] == "generation_change"


def test_an_imu_restart_between_p0_and_the_end_makes_the_tilt_unknown(tmp_path):
    (r,) = rows(feed_insertion(observer(tmp_path), gens=lambda t: (0, 0, 1) if t >= 2.0 else GENS))
    assert r["reason"] == "tilt_unknown" and r["verdict_if_level"] == "ok"


def test_the_newest_scan_by_acquisition_wins_over_arrival_order(tmp_path):
    """Codex B3-1 impl review 1 P2-4: an older scan arriving later is not chosen."""
    ob = observer(tmp_path)
    late = []

    def hold_one(ob_, t):
        if abs(t - 3.3) < 1e-6:  # the scan [3.2, 3.299] held back and offered after the newer ones
            late.append(ob_.scans.pop())
        if abs(t - 3.6) < 1e-6:
            ob_.offer_scan(late[0])
    (r,) = rows(feed_insertion(ob, on_tick=hold_one))
    assert r["end_last_s"] == pytest.approx(3.499, abs=1e-6)


def test_a_held_save_does_not_hold_the_verdict(tmp_path):
    """Codex B3-1 impl review 1 P2-5: files go to the saver, the worker runs only verdicts."""
    sv = SyncSaver(hold=True)
    ob = observer(tmp_path, saver=sv)
    (r,) = rows(feed_insertion(ob))
    assert r["verdict"] == "ok" and sv.jobs  # the during-lift file waits, the verdict did not


def test_a_failed_file_is_a_field_not_the_verdict(tmp_path):
    (tmp_path / "insert_depth").write_text("a file where the folder should be")
    ev = feed_insertion(observer(tmp_path))
    (r,) = rows(ev)
    assert r["verdict"] == "ok" and any("npz_error" in e for e in ev if e["kind"] == "file")


def test_tilt_unknown_keeps_the_matchers_reason(tmp_path, monkeypatch):
    import forklift_core.localization.insert_depth as core_check

    monkeypatch.setattr(core_check, "observe_insertion", lambda *a, **k: {"verdict": "unmeasured", "reason": "one_face"})
    (r,) = rows(feed_insertion(observer(tmp_path), imu=False))
    assert r["reason"] == "tilt_unknown" and r["match_reason"] == "one_face"


def test_imu_samples_reaching_past_the_window_are_left_out():
    imu = [idr.ImuSample(gen=0, lo_s=0.5 + i * 0.01, hi_s=0.505 + i * 0.01, accel=(0.0, 0.0, 9.81)) for i in range(9)]
    imu.append(idr.ImuSample(gen=0, lo_s=0.595, hi_s=0.62, accel=(0.0, 0.0, 9.81)))  # middle inside, end past it
    assert idr.mean_accel(imu, 0.5, 0.6, 0) is None


def test_no_end_scan_keeps_p0_for_the_during_lift_rerun(tmp_path):
    """Codex B3-1 impl review 1 P3: the during-lift file carries P0 and reruns on its own."""
    ob = observer(tmp_path)

    def drop_pre_lift(ob_, t):
        if 3.0 <= t < 3.6 and ob_.scans and ob_.scans[-1].first_s >= 2.9 and ob_.scans[-1].last_s <= 3.5:
            ob_.scans.pop()
    (r,) = rows(feed_insertion(ob, on_tick=drop_pre_lift))
    assert r["reason"] == "no_end_scan_before_lift"
    assert (tmp_path / "insert_depth" / "R_1.npz").exists()
    out = idr.rerun(tmp_path / "insert_depth" / "R_1_lift.npz")
    assert out["verdict"] == "ok" and out["remaining_m"] == pytest.approx(0.0, abs=0.006)


def test_a_second_insertion_while_one_runs_is_busy(tmp_path):
    w = Sync(hold=True)
    ob = observer(tmp_path, worker=w)
    feed_insertion(ob)
    ev = feed_insertion(ob, mission=("m2", 2))
    assert rows(ev)[0]["reason"] == "busy" and rows(ev)[0]["serial"] == 2


def test_close_with_a_job_running_is_pending_at_close(tmp_path):
    ob = observer(tmp_path, worker=Sync(hold=True))
    feed_insertion(ob)
    (r,) = rows(ob.close(8.0))
    assert r["reason"] == "pending_at_close" and r["serial"] == 1 and ob.worker.closed


def test_an_insert_left_without_a_lift_is_one_row_with_its_reason(tmp_path):
    ob = observer(tmp_path)
    ob.insert_started(1.0, odom=(0, 0, 0), rear=(0, 0, 0), goal=GOAL, mission_id="m1", mission_gen=1)
    ob.insert_ended(1.5, lifted=False, odom=(0.1, 0, 0), reason="insert_end:fit", candidate=False)
    (r,) = rows(ob.poll(1.6, mission_id="m1", mission_gen=1))
    assert r["verdict"] == "unmeasured" and r["reason"] == "insert_end:fit" and r["final"]


def test_a_lift_off_the_path_end_is_matched_but_not_candidate(tmp_path):
    ob = observer(tmp_path)
    orig = ob.insert_ended
    ob.insert_ended = lambda t, **k: orig(t, **{**k, "reason": "insert_end_off_target", "candidate": False})
    (r,) = rows(feed_insertion(ob))
    assert r["verdict"] == "not_candidate" and r["end_reason"] == "insert_end_off_target"


def test_the_rerun_tool_reproduces_the_row(tmp_path):
    (r,) = rows(feed_insertion(observer(tmp_path)))
    again = idr.rerun(tmp_path / r["npz"])
    for k in ("verdict", "remaining_m", "remaining_least_m", "rear_travel_m", "odom_travel_m"):
        assert again[k] == r[k], k


def test_the_job_equals_the_cores_function(tmp_path):
    """The module's job runs ``observe_insertion`` itself: its numbers are the core's, time fields aside."""
    (r,) = rows(feed_insertion(observer(tmp_path)))
    with np.load(tmp_path / r["npz"], allow_pickle=False) as d:
        meta = json.loads(str(d["meta"]))
        p0 = idr.scan_points(idr.scan_from_npz(d, "p0"))
        end = idr.scan_from_npz(d, "end")
    direct = observe_insertion(p0, idr.scan_points(end), **{k: (tuple(v) if isinstance(v, list) else v)
                                                              for k, v in meta["kw"].items()})
    for k, v in direct.items():
        if k not in ("cpu_s",):
            assert r[k] == v, k


def test_the_spawn_worker_warms_and_runs_a_job(tmp_path):
    w = idr.MatchWorker()
    w.start()
    try:
        assert w.await_warm(120.0) == "ready", w.warm_info  # noqa: SLF001
        assert w.warm_info["search"] in ("tree", "numba", "brute") and "scipy" in w.warm_info
    finally:
        assert w.close(2.0) is None


def test_the_rerun_cli_compares_with_the_recorded_row(tmp_path, capsys):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import insert_depth_rerun as cli

    (r,) = rows(feed_insertion(observer(tmp_path)))
    row = tmp_path / "row.json"
    row.write_text(json.dumps(r, default=float))
    assert cli.main([str(tmp_path / r["npz"]), "--compare", str(row)]) == 0
    r["remaining_m"] += 0.001
    row.write_text(json.dumps(r, default=float))
    assert cli.main([str(tmp_path / r["npz"]), "--compare", str(row)]) == 1
    assert "DIFFERS: remaining_m" in capsys.readouterr().out


def test_the_during_lift_scan_reruns_offline(tmp_path):
    ob = observer(tmp_path)
    (r,) = rows(feed_insertion(ob))
    out = idr.rerun(tmp_path / "insert_depth" / "R_1_lift.npz")
    assert out["verdict"] == "ok" and out["remaining_m"] == pytest.approx(0.0, abs=0.006)


def test_a_refused_save_keeps_the_verdicts_reason(tmp_path):
    """Codex B3-1 impl review 2 P2-4."""
    class Refusing(SyncSaver):
        def submit(self, tag, job):
            raise RuntimeError("no thread")
    ob = observer(tmp_path, saver=Refusing())
    ev = feed_insertion(ob, end_scan=False)
    (r,) = rows(ev)
    assert r["reason"] == "no_end_scan_before_lift"
    assert any(e.get("npz_error", "").startswith("not submitted") for e in ev if e["kind"] == "file")


def test_a_pool_dead_at_submission_turns_observe_off_without_a_warm_up_warning(tmp_path):
    """Codex B3-1 impl review 2 P2-5."""
    w = Sync()
    w.submit = lambda job: (setattr(w, "state", "failed"), False)[1]
    ob = observer(tmp_path, worker=w)
    assert rows(feed_insertion(ob))[0]["reason"] == "worker"
    ev = feed_insertion(ob, mission=("m2", 2))
    assert rows(ev)[0]["reason"] == "observe_off" and "insert_depth_worker_not_ready" not in warnings(ev)


def test_selection_on_a_full_ring_without_a_stand_is_quick(tmp_path):
    """Codex B3-1 impl review 2 P2-2: one selection within a fraction of the 20 ms tick on a full ring."""
    import time as _t

    ob = observer(tmp_path)
    for i in range(idr.STATE_KEEP):
        ob.offer_state(entry(i * 0.01, (0.0, 0.0, 0.0), settled=False))
    angles, ranges = ray_scan(RACK, laser((0, 0, 0)), beams=360)
    for k in range(idr.SCAN_KEEP):
        ob.offer_scan(idr.RealScan(first_s=k * 0.1 + 1.0, last_s=k * 0.1 + 1.099, angles=angles, ranges=ranges,
                                   valid=np.isfinite(ranges), self_hit=np.zeros(360, bool), limit_m=8.0,
                                   range_min=0.05, boundary=0, scan_id=k))
    times = []
    for _ in range(5):
        t0 = _t.perf_counter()
        assert ob._newest_standing(11.0) is None  # noqa: SLF001
        times.append(_t.perf_counter() - t0)
    assert min(times) < 0.010, times
