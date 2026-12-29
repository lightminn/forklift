"""A gear change stood just outside the tracker's 8 mm window (HIL 31606: 8.0-8.5 mm left, 5.4 s of stand and replan
each; lead 2026-12-23): in transport and return_home, within the cusp's own 3 cm / 0.05 rad, the next leg starts from
where the truck stands once that leg passes its checks from there; otherwise the stand is replanned as before."""

import pytest
from real_loop_rig import CuspPath, Rig
from test_real_loop_stop_replan import ENDED, ON, drives_since, inject, run_until, warnings

from forklift_core.live import real_run

STAND = {**ON, "real_cusp_stand_release": True}


def cusp_run(monkeypatch, phase="return_home", options=STAND, layer=None, path=None):
    """``phase`` with a cusp the truck reaches on its path; the monitor's ``no_progress`` within 2 cm of it."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=options)
    r.live_legs = {"return_home": lambda rear: path or CuspPath(float(rear[0]), -0.6, 0.0, -1),
                   "transport": lambda rear: CuspPath(float(rear[0]), 1.2, 1.5, -1)}
    if phase != "transport":
        del r.live_legs["transport"]
    if layer is not None:
        r.core.obstacle["layer"].next_leg_blocked = layer
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    done = inject(r, monkeypatch, "no_progress", phase=phase,
                  when=lambda r_: int(r_.core.trackers[phase].leg_index) == 0
                  and r_.core.trackers[phase].leg_remaining_m() <= 0.02)
    return r, done


def test_the_real_run_turns_it_on():
    assert real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)["real_cusp_stand_release"] is True


@pytest.mark.parametrize("phase", ["transport", "return_home"])
def test_a_stand_within_the_cusps_acceptance_goes_on_to_the_next_leg_without_a_replan(monkeypatch, phase):
    r, done = cusp_run(monkeypatch, phase)
    run_until(r, lambda rec: done)
    k, t0 = len(r.transport.sent), done[0]
    leg = r.core.trackers[phase]
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    t_rel = r.loop._t(r.now)  # noqa: SLF001
    assert 0.5 <= t_rel - t0 <= 2.5
    assert all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in drives_since(r, k))
    row = r.core.state["cusp_releases"][0]
    assert (row["decision"], row["reason"], row["why"], row["phase"], row["leg"]) == (
        "released", "no_progress", None, phase, 0)
    assert 0.0 < row["remaining_m"] <= 0.02 and row["decided_position_error_m"] <= 0.03
    assert r.core.trackers[phase] is leg and int(leg.leg_index) == 1  # the same path goes on
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert not [p for p, _, _ in r.stop_asked if p == phase]  # no plan asked for it
    w = warnings(r, "cusp_off_tolerance")
    assert len(w) == 1 and w[0]["continued"] is True and w[0]["reason"] == "no_progress"
    assert r.loop.session.results[-1]["cusp_releases"][0]["remaining_m"] == row["remaining_m"]


def test_the_check_is_spread_over_the_ticks(monkeypatch):
    r, done = cusp_run(monkeypatch)
    run_until(r, lambda rec: getattr(r.core, "real_cusp_ready", None) is not None)
    n = 0
    while not r.core.state.get("cusp_releases"):
        r.tick()
        n += 1
        assert n < 100
    assert n >= 3


@pytest.mark.parametrize("why", ["occupied", "unknown", "no_snapshot"])
def test_an_obstacle_on_the_next_leg_is_a_replan_as_before(monkeypatch, why):
    asked = []

    def blocked(way, **k):
        asked.append((way[0], k["direction"], k["loaded"]))
        return why
    r, done = cusp_run(monkeypatch, layer=blocked)
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    row = r.core.state["cusp_releases"][0]
    assert (row["decision"], row["why"]) == ("refused", f"obstacle:{why}")
    assert len(asked) == 1 and asked[0][1:] == (1, False)  # the next leg's way, forwards, empty
    assert abs(asked[0][0][0] - row["rear"][0]) < 1e-9  # from where it stands
    run_until(r, lambda rec: any(p == "return_home" for p, _, _ in r.stop_asked))
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_the_other_pallets_and_the_field_are_checked_along_the_next_leg(monkeypatch):
    from types import SimpleNamespace

    r, done = cusp_run(monkeypatch)
    r.core.cusp_leg_checker = lambda: SimpleNamespace(free=lambda pose, pad: pose[0] < -0.4)
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.core.state["cusp_releases"][0]["why"] == "collision"
    run_until(r, lambda rec: any(p == "return_home" for p, _, _ in r.stop_asked))


@pytest.mark.parametrize("phase, y, why", [
    ("return_home", 0.0, "other_pallet:P9"), ("return_home", 3.0, None), ("transport", 0.0, "other_pallet:P9"),
    # beside the empty truck (0.2 m wide of its middle), under the carried pallet's side alone
    ("transport", 0.5, "other_pallet:P9"), ("return_home", 0.5, None)])
def test_a_pallet_the_lidar_passes_over_is_checked_along_the_next_leg(monkeypatch, phase, y, why):
    """Codex r1 P1: the grid world keeps the registered pallets and the supports beside the props."""
    from dataclasses import replace

    from forklift_core.planning.other_pallets import OtherPallet, OthersOnRoute, load_part

    r, done = cusp_run(monkeypatch, phase)
    world, empty = r.core.hooks.grid_world, (0.6, 0.2, 0.2, 0.0)
    front = load_part(r.core.geometry)[0] if phase == "transport" else empty[0]
    asked = []

    def with_pallet(scenario):
        # its near edge 0.1 m before the truck's (or the load's) front at the cusp: the next leg drives 0.3-0.6 m to it
        cusp = {"return_home": -0.6, "transport": 1.2}[phase]
        asked.append(scenario)
        other = OtherPallet("P9", cusp + front + 0.1 + 0.2, y, 0.0, 0.4, 0.4)
        return replace(world(scenario), others=OthersOnRoute((other,), (empty,)))

    run_until(r, lambda rec: done)
    monkeypatch.setattr(r.core.hooks, "grid_world", with_pallet)
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert asked and r.core.state["cusp_releases"][0]["why"] == why


@pytest.mark.parametrize("dy, blocked, replans", [(0.001, None, 0), (0.009, None, 0), (0.009, "occupied", 1)])
def test_a_pose_corrected_before_the_next_leg_starts_is_checked_from_there(monkeypatch, dy, blocked, replans):
    """Codex r2 P1: the leg was checked from where the stand was measured, so that place has to hold until it starts, or it is
    checked from the new one; a replan where it is not to be driven from there."""
    r, done = cusp_run(monkeypatch)
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.core.state["cusp_releases"][0]["decision"] == "released"
    if blocked:
        r.core.obstacle["layer"].next_leg_blocked = lambda way, **k: blocked
    follow = r.core.follow
    r.core.follow = lambda t, rear, *a: follow(t, (rear[0], rear[1] + dy, rear[2]), *a)
    if dy > 0.002 and not blocked:  # stays there, and is driven from there
        run_until(r, lambda rec: r.core.state["cusp_releases"][0].get("checked_again") == [None], 200)
        run_until(r, lambda rec: r.core.state["command_speed"] != 0.0, 100)
    r.tick(3)
    assert len([p for p, _, _ in r.stop_asked if p == "return_home"]) + bool(r.core.stop_need) == replans \
        or run_until(r, lambda rec: len(r.stop_asked) == replans, 400)
    row = r.core.state["cusp_releases"][0]
    assert (row.get("moved_m") is not None) is (dy > 0.002)
    if blocked:
        assert row["checked_again"] == [f"obstacle:{blocked}"]
        del r.core.obstacle["layer"].next_leg_blocked
    r.core.follow = follow
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert len([p for p, _, _ in r.stop_asked if p == "return_home"]) == replans


def let_go_and_moved(r, by):
    """Let go at the gear change, the pose then read ``by(tick)`` m aside; the release's row."""
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    follow, n = r.core.follow, iter(range(10**9))
    r.core.follow = lambda t, rear, *a: follow(t, (rear[0], rear[1] + by(next(n)), rear[2]), *a)
    return r.core.state["cusp_releases"][0]


def test_a_pose_that_swings_about_a_little_is_driven_from(monkeypatch):
    """Codex: read 3 mm and 6 mm aside in turn, the check began anew at each and the truck stood for good."""
    r, done = cusp_run(monkeypatch)
    row = let_go_and_moved(r, lambda n: 0.003 if n % 2 else 0.006)
    run_until(r, lambda rec: r.core.state["command_speed"] != 0.0, 300)
    assert row["checked_again"] == [None] and not r.stop_asked


def test_a_pose_that_never_rests_is_a_replan_in_time(monkeypatch):
    r, done = cusp_run(monkeypatch)
    row = let_go_and_moved(r, lambda n: 0.004 if n % 2 else 0.016)
    began = r.now
    run_until(r, lambda rec: any(p == "return_home" for p, _, _ in r.stop_asked), 600)
    assert row["checked_again"] == ["pose_moves"] and 4.0e9 < r.now - began < 7.0e9


def test_what_stood_on_the_next_leg_for_a_moment_is_asked_again(monkeypatch):
    """Codex: one tick without a snapshot, or somebody going past, was a way driven anew."""
    r, done = cusp_run(monkeypatch)
    row = let_go_and_moved(r, lambda n: 0.009)
    layer, clear = r.core.obstacle["layer"], r.now + int(2.0e9)
    real = layer.next_leg_blocked
    layer.next_leg_blocked = lambda way, **k: "occupied" if r.now < clear else real(way, **k)
    run_until(r, lambda rec: r.core.state["command_speed"] != 0.0, 400)
    assert r.now >= clear and row["checked_again"] == [None] and not r.stop_asked


def test_a_pallet_found_on_the_next_leg_is_never_driven_into_with_the_replans_used_up(monkeypatch):
    """Codex P1: the LiDAR passes over it, and nothing after this check would have stopped the truck."""
    r, done = cusp_run(monkeypatch)
    row = let_go_and_moved(r, lambda n: 0.009)
    r.core.stop_replan = lambda *a, **k: False

    def on_it(way):
        yield
        return "P9"

    r.core._others_on = on_it  # noqa: SLF001
    x = r.odo.pose[0]
    run_until(r, lambda rec: r.core.commands.status in ENDED, 600)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
    assert row["checked_again"] == ["other_pallet:P9"] and r.odo.pose[0] == pytest.approx(x, abs=0.002)


def test_a_miss_beyond_the_cusps_acceptance_is_a_replan(monkeypatch):
    from dataclasses import replace

    r, done = cusp_run(monkeypatch)
    run_until(r, lambda rec: done)
    trk = r.core.trackers["return_home"]
    update = trk.update
    trk.update = lambda *a, **k: replace(update(*a, **k), position_error_m=0.031)
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.core.state["cusp_releases"][0]["why"] == "errors"
    run_until(r, lambda rec: any(p == "return_home" for p, _, _ in r.stop_asked))


def test_without_the_option_the_stand_is_replanned(monkeypatch):
    r, done = cusp_run(monkeypatch, options=ON)
    run_until(r, lambda rec: any(p == "return_home" for p, _, _ in r.stop_asked))
    assert not r.core.state.get("cusp_releases")


def test_never_in_the_approach_or_the_insert(monkeypatch):
    # A's approach with a cusp, the replan open as in the real run: the stand is replanned, never released
    # with ``real_approach_stand_release`` off, as here (on: test_real_loop_approach_stand_release.py), nor in the insert
    r = Rig(frames=True, operator="confirm_all", full_transport=True,
            core_options={**STAND, "real_approach_stop_replan": True})
    r.plan.approach = CuspPath(0.0, -0.6, 2.0, -1)
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    done = inject(r, monkeypatch, "no_progress", phase="approach",
                  when=lambda r_: int(r_.core.trackers["approach"].leg_index) == 0
                  and r_.core.trackers["approach"].leg_remaining_m() <= 0.02)
    run_until(r, lambda rec: done)
    stop = dict(r.core.hooks.cusp_monitor().stop)
    r.core.real_cusp_ready = {"stop": stop, "tracker": id(r.core.trackers["approach"])}  # asked all the same
    run_until(r, lambda rec: any(p == "approach" for p, _, _ in r.stop_asked) or r.core.commands.status in ENDED)
    assert not r.core.state.get("cusp_releases")
