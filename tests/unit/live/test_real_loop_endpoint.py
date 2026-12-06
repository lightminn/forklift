"""Transport plan PR-b 1 (docs/plans/2026-12-03-real-full-pipeline.md): with ``real_transport_core`` a final goal the
truck stops short of -- outside the follower's tolerance, on the path's end, not at a cusp and not off the path --
is a warning and a record (``endpoint_off_tolerance``), and the mission goes on from where the truck stands: the
return arrives there, the transport lowers there. No synchronous stall replan (the user's 2026-12-05 rule)."""

from real_loop_rig import Rig
from test_real_loop_withdrawn_close import run_until

CORE = {"real_transport_core": True}


def rig_missing(phase, monkeypatch, core_options=CORE, yaw_off=0.04, keep=False, start=True, **rig_kw):
    """A full transport whose measured heading turns ``yaw_off`` in the last 5 cm of ``phase``'s path: the follower
    stops on the path's end with a heading miss (``failed/endpoint_heading``) it has no room to correct."""
    import numpy as np

    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=core_options, **rig_kw)
    tick = r.core.hooks._base._tick
    orig = tick.slam_rear
    box = {"on": False}

    def slam_rear(t):
        rear = np.asarray(orig(t), dtype=float).copy()
        tr = r.core.trackers.get(phase)
        if r.core.ms.phase == phase and tr is not None and tr.remaining_to_goal_m() < 0.05:
            box["on"] = True
        if box["on"] and (keep or r.core.ms.phase == phase):  # keep: the heading stays off after the stop
            rear[2] += yaw_off
        return rear
    monkeypatch.setattr(tick, "slam_rear", slam_rear)
    if start:
        r.start()
        r.submit()
    return r


def ended(r):
    return r.core.commands.status in ("done", "failed", "cancelled", "recovery_required")


def warned(r, kind):
    return [w for w in r.loop.warnings if w["kind"] == kind]


def test_a_return_stopping_short_of_its_goal_warns_and_arrives_where_it_stands(monkeypatch):
    r = rig_missing("return_home", monkeypatch)
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    rows = warned(r, "endpoint_off_tolerance")
    assert len(rows) == 1 and rows[0]["phase"] == "return_home"
    assert {"position_error_m", "yaw_error_rad"} <= set(rows[0])
    assert not r.core.state["stall_replans"]


def test_a_transport_stopping_short_of_its_goal_warns_and_lowers_where_it_stands(monkeypatch):
    r = rig_missing("transport", monkeypatch)
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    rows = warned(r, "endpoint_off_tolerance")
    assert len(rows) == 1 and rows[0]["phase"] == "transport"
    assert not r.core.state["stall_replans"]


def test_the_withdraw_backs_out_along_the_heading_the_truck_stopped_on(monkeypatch):
    """PR-b 1: the planned withdraw straight starts at the planned goal on its heading; from a stop 0.04 rad off it
    would steer the forks inside the pallet. It is made again from the stop: back along the stop's own heading, the
    planned length."""
    import math

    import numpy as np

    r = rig_missing("transport", monkeypatch, keep=True)
    run_until(r, lambda rec: r.core.ms.phase == "lower")
    stop = np.asarray(r.core.hooks.rear(), dtype=float)
    planned = float(r.core.paths["withdraw"].length_m)
    run_until(r, lambda rec: r.core.ms.phase == "withdraw")
    poses = np.asarray(r.core.paths["withdraw"].poses, dtype=float)
    assert np.allclose(poses[0], stop, atol=1e-9)
    assert np.allclose(poses[:, 2], stop[2], atol=1e-12)
    back = poses[-1, :2] - poses[0, :2]
    assert math.isclose(float(np.hypot(*back)), planned, rel_tol=1e-9)
    assert np.allclose(back / np.hypot(*back), (-math.cos(stop[2]), -math.sin(stop[2])), atol=1e-9)
    assert set(np.asarray(r.core.paths["withdraw"].directions).tolist()) == {-1}
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_withdraw_stopping_short_of_its_end_warns_and_settles_where_it_stands(monkeypatch):
    """PR-b 1: the withdraw's end is a final goal like the legs': its miss is warned and taken where the truck stands
    (the forks are out by then), not a tracking timeout."""
    r = rig_missing("withdraw", monkeypatch)
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    rows = warned(r, "endpoint_off_tolerance")
    assert [row["phase"] for row in rows] == ["withdraw"]
    assert not r.core.state["stall_replans"]


def rig_watching_miss(phase, monkeypatch, **rig_kw):
    """``rig_missing`` and the first tick the follower itself reports ``failed/endpoint_heading`` in ``phase``."""
    from forklift_core.control.path_tracking import RearAxlePathTracker

    r = rig_missing(phase, monkeypatch, start=False, **rig_kw)
    seen = {"tick": None}
    orig = RearAxlePathTracker.update

    def update(self, *a, **k):
        out = orig(self, *a, **k)
        if (seen["tick"] is None and r.core.ms.phase == phase and self is r.core.trackers.get(phase)
                and out.status == "failed" and out.failure == "endpoint_heading"):
            seen["tick"] = r.now
        return out
    monkeypatch.setattr(RearAxlePathTracker, "update", update)
    r.start()
    r.submit()
    return r, seen


def test_the_tick_a_miss_is_seen_marks_the_wheels_stop(monkeypatch):
    """Codex PR-b round 3 P1-2: the tick whose follower reports the miss is the core's step stop tick (its assembled
    wheels 0 under the obstacle slew: tests/unit/mission/test_core_endpoint_stop.py)."""
    r, seen = rig_watching_miss("transport", monkeypatch)
    hit = {}

    def watch(rec):
        if seen["tick"] is not None and "t" not in hit:
            hit["t"], hit["stop"] = (seen["tick"] - r.loop.start_ns) / 1e9, r.core.endpoint_stop_t
        return "t" in hit
    run_until(r, watch)
    assert hit["stop"] is not None and abs(hit["stop"] - hit["t"]) < 1e-9


def test_a_heading_miss_is_taken_after_a_whole_second_standing(monkeypatch):
    """Codex PR-b round 3 P2-1: the old counter pull took the miss on the first stopped tick."""
    r, seen = rig_watching_miss("transport", monkeypatch)
    run_until(r, lambda rec: warned(r, "endpoint_off_tolerance"))
    row = warned(r, "endpoint_off_tolerance")[0]
    assert row["time_s"] - (seen["tick"] - r.loop.start_ns) / 1e9 >= 1.0 - 1e-6
    # Codex PR-b round 4 P3: a whole second from the first measured stand, taken on the first tick past it
    assert row["stand_since_s"] is not None
    assert 1.0 - 1e-9 <= row["time_s"] - row["stand_since_s"] < 1.0 + 0.02 + 1e-9


def test_each_stage_missing_its_end_is_warned_once(monkeypatch):
    """Codex PR-b round 3 P2-2: the warning's once-per-mission key took only the first stage's."""
    import numpy as np

    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE)
    tick = r.core.hooks._base._tick
    orig = tick.slam_rear
    box = {"phase": None}

    def slam_rear(t):
        rear = np.asarray(orig(t), dtype=float).copy()
        phase = r.core.ms.phase
        tr = r.core.trackers.get(phase)
        if phase in ("transport", "withdraw", "return_home") and tr is not None and tr.remaining_to_goal_m() < 0.05:
            box["phase"] = phase
        if box["phase"] is not None and box["phase"] == phase:
            rear[2] += 0.04
        return rear
    monkeypatch.setattr(tick, "slam_rear", slam_rear)
    r.start()
    r.submit()
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [row["phase"] for row in warned(r, "endpoint_off_tolerance")] == ["transport", "withdraw", "return_home"]
