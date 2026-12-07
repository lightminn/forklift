"""8.1 follow-up (docs/plans/2026-12-07-real-blocked-replan.md): on the real transport core a transport or return_home
whose output the obstacle permission holds at zero for an occupied cell for 1 s (accumulated per tracker and leg
direction) asks a plan from the measured pose to the stage's final goal (a blocked need, ``real_blocked_replans`` per
mission). A different path is installed; the same path, no path, the grid wait's limit and three adoption drops close
the need without ending the mission, and the next opens after 5 s and a fresh 1 s of hold. With the budget spent the
loop warns ``obstacle_replans_spent`` once and the truck stands under the permission. Inside the final goal hold (and
on the delivery straight's C1 cap) an occupied hold is warned ``obstacle_at_goal`` and asks nothing."""

import math
from types import SimpleNamespace

import numpy as np
import pytest
from real_loop_rig import Path_, Rig
from test_real_loop_stop_replan import ENDED, no_path, run_until

from forklift_core.mcu_link.messages import Drive
from forklift_core.mission.core import MissionCore
from forklift_core.planning.path_compare import same_path

ON = {"real_transport_core": True, "real_stop_replans": 2, "real_blocked_replans": 5,
      "cusp_heading_pending_phases": ("transport", "return_home"), "cusp_heading_pending_rad": 0.08,
      "real_cusp_release_rad": 0.070, "real_cusp_release_phases": ("return_home",)}


def other_path(pend):
    """A path from the asking pose that differs from the current one (its end 3 cm further: the lengths differ by more
    than 2 cm)."""
    return Path_(float(pend.rear[0]), -0.03, -1)


def blocked_return(options=None, where=lambda x: x < 0.9, phase="return_home"):
    """The full transport on the fake truck; in ``phase`` the layer answers ``occupied`` where ``where(x)`` holds of the
    asking pose, while ``block['on']`` and no blocked replan has been installed."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options={**ON, **(options or {})})
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    block = {"on": True}
    run_until(r, lambda rec: r.core.ms.phase == phase)
    obstacle = r.core.obstacle
    obstacle["dumps"] = 99  # the fake layer has no snapshot to dump
    obstacle.setdefault("dumped_phases", set()).update({"transport", "return_home"})

    def limit(*a, **k):
        installed = any(row.get("status") == "success" for row in r.core.state.get("blocked_replans", []))
        if block["on"] and not installed and r.core.ms.phase == phase and where(float(k["current_pose"][0])):
            return 0.0, "occupied"
        return math.inf, "ok"
    obstacle["layer"].limit = limit
    return r, block


def warnings(r, kind):
    return [e for e in r.events if e.get("t") == "warning" and e.get("kind") == kind]


def rows(r):
    return r.core.state.get("blocked_replans", [])


def now(r):
    return r.loop._t(r.now)  # noqa: SLF001


def first_hold(r):
    rec = run_until(r, lambda rec: rec.reason == "hold:occupied")
    return now(r)


def drives_since(r, k):
    return [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)]


def test_an_occupied_return_is_replanned_after_one_second_and_completes():
    r, _ = blocked_return()
    r.stop_answers = [other_path]
    t0 = first_hold(r)
    k = len(r.transport.sent)
    old = r.core.trackers["return_home"]
    run_until(r, lambda rec: rows(r))
    assert 1.0 - 0.03 <= rows(r)[0]["time_s"] - t0 <= 1.2
    run_until(r, lambda rec: r.core.trackers["return_home"] is not old or r.core.commands.status in ENDED)
    assert r.core.commands.status == "running"
    held = drives_since(r, k)
    assert held and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in held)  # wheels 0 to the new path
    row = rows(r)[0]
    assert row["status"] == "success" and row["phase"] == "return_home" and row["count"] == 1
    assert r.core.blocked_replans_used == 1 and r.core.stop_replans_used == 0
    assert r.core.state.get("stop_replans", []) == []
    asked = warnings(r, "obstacle_replan")
    assert [w["stage"] for w in asked] == ["asked", "answered"] and asked[1]["installed"] is True
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    result = r.loop.session.results[-1]
    assert [x["status"] for x in result["blocked_replans"]] == ["success"]


def test_a_blocked_need_never_opens_beside_a_live_leg_ask():
    """Codex impl r1 P2-1: the first return leg answered no path, its retry and the blocked need fell on one tick; the
    need's close then took the live leg's wait and grid anchor and the mission was cancelled. The need opened in the
    permission makes its tick a plan wait (no live leg asked beside it), and a close leaves another plan's wait."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    fails = {"n": 2}

    def leg(rear):
        if fails["n"] > 0:
            fails["n"] -= 1
            return no_path(None)
        return Path_(float(rear[0]), 0.0, -1)
    r.live_legs = {"return_home": leg}
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "return_home")
    obstacle = r.core.obstacle
    obstacle["dumps"] = 99
    obstacle.setdefault("dumped_phases", set()).update({"return_home"})
    obstacle["layer"].limit = lambda *a, **k: ((0.0, "occupied") if r.core.ms.phase == "return_home"
                                               else (math.inf, "ok"))
    core, both = r.core, 0
    for _ in range(2500):
        r.tick()
        live_ = ((core.grid_need is not None and core.grid_need.site == "live_leg")
                 or (core.pending is not None and core.pending.site == "live_leg"))
        both += core.stop_need is not None and live_
        assert core.commands.status not in ENDED, core.commands.end_reason
    assert both == 0 and rows(r)


def test_without_a_budget_the_hold_asks_nothing():
    r, _ = blocked_return({"real_blocked_replans": 0})
    t0 = first_hold(r)
    run_until(r, lambda rec: now(r) - t0 > 4.0)
    assert rows(r) == [] and r.core.stop_need is None and not warnings(r, "obstacle_replan")
    assert r.core.commands.status == "running"


def test_held_time_accumulates_across_single_released_ticks():
    """A hold that one control tick in twelve releases (a moving DRIVE goes out and the stop detector loses its stand)
    still opens the need on its accumulated second (Codex plan r2 P2-1, impl r1 P2-4: released per tick, the motion
    and the lost stand checked)."""
    r, block = blocked_return()
    r.stop_answers = [other_path]
    t0 = first_hold(r)
    k = len(r.transport.sent)
    lost_stand = 0
    for i in range(1, 400):
        block["on"] = i % 12 != 0
        r.tick()
        lost_stand += not r.core.slam["stop_now"]
        if rows(r):
            break
    block["on"] = True
    assert rows(r) and rows(r)[0]["time_s"] - t0 >= 1.0 - 0.03
    moving = [m for m in drives_since(r, k) if m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0]
    assert moving and lost_stand > 0  # the released ticks moved the truck and broke the stand


def test_a_hold_that_lifts_for_two_seconds_starts_again():
    r, block = blocked_return(where=lambda x: x < 0.9)
    t0 = first_hold(r)
    run_until(r, lambda rec: now(r) - t0 >= 0.8)
    block["on"] = False
    t1 = now(r)
    run_until(r, lambda rec: now(r) - t1 >= 2.1)
    assert rows(r) == []
    block["on"] = True
    t2 = first_hold(r)
    run_until(r, lambda rec: now(r) - t2 >= 0.6)
    assert rows(r) == []  # 0.8 s + 0.6 s across the release: not one second of the new hold
    run_until(r, lambda rec: rows(r) or now(r) - t2 > 2.0)
    assert rows(r) and rows(r)[0]["time_s"] - t2 >= 1.0 - 0.03


def test_the_same_path_closes_the_need_and_the_next_opens_after_five_seconds():
    """The worker's default answer is the straight from the measured pose to the stage's end: the path the truck is on.
    Nothing installed, the need, its job and its wait closed, the mission running; the next need 5 s later."""
    r, _ = blocked_return()
    first_hold(r)
    old = r.core.trackers["return_home"]
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked")
    t_close = now(r)
    assert rows(r)[0]["status"] == "same_path" and r.core.trackers["return_home"] is old
    assert r.core.stop_need is None and r.core.pending is None and r.core.grid_need is None
    assert not r.core._wait_open()  # noqa: SLF001 -- the work clock runs again
    assert r.core.blocked_replans_used == 1 and r.core.commands.status == "running"
    run_until(r, lambda rec: len(rows(r)) == 2 or now(r) - t_close > 8.0)
    # 5 s, then a fresh second of hold counted from there (Codex impl r1 P2-3)
    gap = rows(r)[1]["time_s"] - t_close if len(rows(r)) == 2 else None
    assert gap is not None and gap >= MissionCore.BLOCKED_RETRY_S + MissionCore.BLOCKED_REPLAN_S - 0.03, gap


def test_no_path_closes_the_need_without_ending_the_mission():
    r, _ = blocked_return()
    r.stop_answers = [no_path]
    first_hold(r)
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked")
    assert rows(r)[0]["status"] == "no_path" and r.core.commands.status == "running"
    assert len(r.stop_asked) == 1  # no retry on a newer grid, no clearance-0 retry
    assert r.jobs.submitted[-1][1]["retry_on"] == ()


def test_with_the_budget_spent_the_hold_is_warned_once_and_nothing_ends():
    r, block = blocked_return()
    r.stop_answers = [no_path] * 5
    first_hold(r)
    run_until(r, lambda rec: warnings(r, "obstacle_replans_spent") or now(r) > 200.0, limit=40000)
    assert len(rows(r)) == 5 and r.core.blocked_replans_used == 5
    t_spent = now(r)
    run_until(r, lambda rec: now(r) - t_spent > 15.0)
    spent = warnings(r, "obstacle_replans_spent")
    assert len(spent) == 1 and spent[0]["phase"] == "return_home" and spent[0]["last_status"] == "no_path"
    assert len(rows(r)) == 5 and r.core.commands.status == "running"
    block["on"] = False
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_the_grid_wait_limit_closes_a_blocked_need_without_ending():
    r, _ = blocked_return()
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: rows(r))
    t_open = rows(r)[0]["time_s"]
    run_until(r, lambda rec: rows(r)[0]["status"] != "asked" or r.core.commands.status in ENDED)
    assert rows(r)[0]["status"] == "timeout" and r.core.commands.status == "running"
    assert MissionCore.GRID_WAIT_S <= now(r) - t_open <= MissionCore.GRID_WAIT_S + 0.1
    assert r.core.pending is None and not r.core._wait_open()  # noqa: SLF001


@pytest.mark.parametrize("why", ["drift", "moving", "slam_mode"])
def test_three_adoption_drops_close_it_without_the_stop_drop_count(monkeypatch, why):
    r, _ = blocked_return()
    core = r.core
    orig = core._job_invalid  # noqa: SLF001
    monkeypatch.setattr(core, "_job_invalid", lambda p, t, rear: why if p.site == "stop_replan" else orig(p, t, rear))
    first_hold(r)
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked" or core.commands.status in ENDED)
    assert rows(r)[0]["status"] == "dropped" and core.commands.status == "running"
    assert rows(r)[0]["drops"] == 3
    assert core.state.get("async_plan_drops", {}).get("stop_replan", 0) == 0


def test_a_correction_drop_is_asked_again_inside_the_need_uncharged(monkeypatch):
    r, _ = blocked_return()
    core = r.core
    r.stop_answers = [other_path] * 3
    orig = core._job_invalid  # noqa: SLF001
    left = {"n": 2}

    def invalid(p, t, rear):
        if p.site == "stop_replan" and left["n"] > 0:
            left["n"] -= 1
            return "correction"
        return orig(p, t, rear)
    monkeypatch.setattr(core, "_job_invalid", invalid)
    first_hold(r)
    old = core.trackers["return_home"]
    run_until(r, lambda rec: core.trackers["return_home"] is not old or core.commands.status in ENDED)
    assert rows(r)[0]["status"] == "success" and core.blocked_replans_used == 1
    assert len(r.stop_asked) == 3 and len(rows(r)) == 1


def test_repeated_correction_drops_end_only_in_the_needs_timeout(monkeypatch):
    r, _ = blocked_return()
    core = r.core
    orig = core._job_invalid  # noqa: SLF001
    monkeypatch.setattr(core, "_job_invalid",
                        lambda p, t, rear: "correction" if p.site == "stop_replan" else orig(p, t, rear))
    first_hold(r)
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked" or core.commands.status in ENDED)
    assert rows(r)[0]["status"] == "timeout" and core.commands.status == "running"
    assert core.blocked_replans_used == 1


def test_no_blocked_need_while_the_slam_tracker_holds_or_a_monitor_stop_holds():
    r, _ = blocked_return()
    core = r.core
    first_hold(r)
    assert core._blocked_refusal() is None  # noqa: SLF001
    core.slam["tracker"].mode = "holding"
    assert core._blocked_refusal() == "slam_hold"  # noqa: SLF001
    core.slam["tracker"].mode = "tracking"
    core.slam["pending_release"] = {"x": 1}
    assert core._blocked_refusal() == "slam_hold"  # noqa: SLF001
    core.slam["pending_release"] = None
    mon = core.hooks.cusp_monitor()
    mon.stop = {"reason": "stalled"}
    assert core._blocked_refusal() == "cusp_stop"  # noqa: SLF001
    mon.stop = None


def test_a_blocked_need_never_releases_the_slam_hold():
    r, _ = blocked_return()
    core = r.core
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: rows(r))
    core.slam["tracker"].mode = "holding"
    run_until(r, lambda rec: rows(r)[0]["status"] != "asked" or core.commands.status in ENDED)
    assert not any(h.get("reason") == "stop_replan" for h in core.slam["holds"])
    assert rows(r)[0]["status"] == "timeout"


def test_a_held_stop_takes_over_an_open_blocked_need():
    r, _ = blocked_return()
    core = r.core
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: core.stop_need is not None)
    assert core.stop_need["kind"] == "blocked"
    assert core.stop_replan(now(r), "stalled", {"leg": 0}) is True
    assert rows(r)[0]["status"] == "superseded" and core.stop_need["kind"] == "stop"
    assert core.state["stop_replans"][0]["status"] == "asked"


def test_a_stop_need_keeps_its_retries():
    """The stop replan's own submit is unchanged: its no-path answers are retried on a newer grid and at clearance 0."""
    from test_real_loop_stop_replan import transport_cusp
    r = transport_cusp()
    run_until(r, lambda rec: r.core.pending is not None and r.core.pending.site == "stop_replan")
    assert r.jobs.submitted[-1][1]["retry_on"] == ("invalid_start", "no_path")
    assert r.core.stop_need["kind"] == "stop"


def test_an_occupied_hold_inside_the_final_goal_hold_is_warned_and_asks_nothing():
    r, _ = blocked_return(where=lambda x: x < 0.3)
    first_hold(r)
    assert r.core.slam["tracker"].mode == "holding"  # the last half metre: the goal's SLAM hold
    t0 = now(r)
    run_until(r, lambda rec: now(r) - t0 > 4.0)
    at_goal = warnings(r, "obstacle_at_goal")
    assert len(at_goal) == 1 and at_goal[0]["phase"] == "return_home"
    assert rows(r) == [] and r.core.stop_need is None and r.core.commands.status == "running"


def test_a_zero_c1_cap_on_the_delivery_straight_is_warned_at_the_goal():
    """The transport's delivery straight: the permission does not act, the loop's C1 cap holds the truck at zero for
    the occupied cell (Codex plan r3 P2) -- warned once, no plan asked."""
    r, _ = blocked_return(phase="transport", where=lambda x: True)
    assert not r.core.permission_acting()[0]
    t0 = now(r)
    run_until(r, lambda rec: now(r) - t0 > 3.0)
    at_goal = warnings(r, "obstacle_at_goal")
    assert len(at_goal) == 1 and at_goal[0]["phase"] == "transport"
    assert rows(r) == [] and r.core.stop_need is None


def test_same_path_is_the_cores_own():
    """The real hooks have no same-path hook: the core's pure function judges (a real-assembly hooks object adopts)."""
    from forklift_core.planning.path_compare import same_path
    assert MissionCore._same_path is same_path or MissionCore._same_path.__func__ is same_path  # noqa: SLF001


def _brute_same_path(new, current, remaining_m, tol_m=0.01, yaw_tol_rad=0.02):
    """The Isaac runner's all-against-all rule (sim/isaac/run_transport.py same_path), for comparison."""
    a, b = np.asarray(new.poses, dtype=float), np.asarray(current.poses, dtype=float)
    seg = np.hypot(*np.diff(b[:, :2], axis=0).T)
    from_end = np.concatenate((np.cumsum(seg[::-1])[::-1], [0.0]))
    b = b[max(int(np.argmax(from_end <= remaining_m + 2 * tol_m)) - 1, 0):]
    length = float(np.sum(np.hypot(*np.diff(a[:, :2], axis=0).T)))
    if len(b) < 2 or abs(length - remaining_m) > 2 * tol_m:
        return False
    p0, v = b[:-1, :2], b[1:, :2] - b[:-1, :2]
    u = np.clip(np.sum((a[:, None, :2] - p0[None]) * v[None], axis=2) / np.maximum(np.sum(v * v, axis=1), 1e-12)[None],
                0.0, 1.0)
    d = np.hypot(*(a[:, None, :2] - (p0[None] + u[..., None] * v[None])).transpose(2, 0, 1))
    k = np.argmin(d, axis=1)
    dyaw = np.abs(np.arctan2(np.sin(a[:, 2] - b[:-1, 2][k]), np.cos(a[:, 2] - b[:-1, 2][k])))
    return bool(np.all(d[np.arange(len(a)), k] <= tol_m) and np.all(dyaw <= yaw_tol_rad))


def _arc(n, length, bend, start=0.0):
    s = np.linspace(start, length, n)
    yaw = bend * s
    x = np.concatenate(([0.0], np.cumsum(np.cos(yaw[:-1]) * np.diff(s))))
    y = np.concatenate(([0.0], np.cumsum(np.sin(yaw[:-1]) * np.diff(s))))
    return SimpleNamespace(poses=np.column_stack((x, y, yaw)))


def test_same_path_agrees_with_the_isaac_rule_on_curved_paths():
    rng = np.random.default_rng(7)
    cur = _arc(400, 8.0, 0.15)
    agree = 0
    for _ in range(40):
        cut = int(rng.integers(0, 300))
        rest = cur.poses[cut:]
        n = int(rng.integers(50, 600))
        s_ = np.linspace(0.0, 1.0, n)
        base = np.array([np.interp(s_, np.linspace(0, 1, len(rest)), rest[:, j]) for j in range(3)]).T
        noise = rng.normal(0.0, float(rng.choice([0.0, 0.003, 0.02])), size=(n, 2))
        new = SimpleNamespace(poses=np.column_stack((base[:, :2] + noise, base[:, 2])))
        remaining = float(np.sum(np.hypot(*np.diff(rest[:, :2], axis=0).T)))
        agree += same_path(new, cur, remaining) == _brute_same_path(new, cur, remaining)
    assert agree == 40


def test_same_path_is_bounded_on_long_paths():
    """Codex impl r1 P2-2: two 1000-point paths compared in the control tick."""
    import time
    cur = _arc(1000, 60.0, 0.02)
    best = math.inf
    for _ in range(3):
        t0 = time.perf_counter()
        assert same_path(cur, cur, 60.0)
        best = min(best, time.perf_counter() - t0)
    assert best < 0.02, best


def test_same_path_rules():
    cur = SimpleNamespace(poses=np.column_stack((np.linspace(2.0, 0.0, 101), np.zeros(101), np.zeros(101))))
    rest = SimpleNamespace(poses=np.column_stack((np.linspace(1.0, 0.0, 37), np.zeros(37), np.zeros(37))))
    assert same_path(rest, cur, 1.0)
    shifted = SimpleNamespace(poses=rest.poses + np.array([0.0, 0.02, 0.0]))
    assert not same_path(shifted, cur, 1.0)
    longer = SimpleNamespace(poses=np.column_stack((np.linspace(1.0, -0.03, 37), np.zeros(37), np.zeros(37))))
    assert not same_path(longer, cur, 1.0)
    turned = SimpleNamespace(poses=rest.poses + np.array([0.0, 0.0, 0.03]))
    assert not same_path(turned, cur, 1.0)
