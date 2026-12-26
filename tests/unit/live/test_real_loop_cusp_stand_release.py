"""A gear change stood just outside the tracker's 8 mm window (HIL 31606: 8.0-8.5 mm left, 5.4 s of stand and replan
each; lead 2026-12-23): in transport and return_home, within the cusp's own 3 cm / 0.05 rad, the next leg starts from
where the truck stands once that leg passes its checks from there; otherwise the stand is replanned as before."""

import pytest
from real_loop_rig import CuspPath, Rig
from test_real_loop_stop_replan import ENDED, ON, drives_since, inject, run_until, warnings

from forklift_core.live import real_run

STAND = {**ON, "real_cusp_stand_release": True}


def cusp_run(monkeypatch, phase="return_home", options=STAND, layer=None, path=None, stop_m=0.02):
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
                  and r_.core.trackers[phase].leg_remaining_m() <= stop_m)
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


@pytest.mark.parametrize("dy, replans", [(0.001, 0), (0.009, 1)])
def test_a_pose_corrected_before_the_next_leg_starts_is_a_replan(monkeypatch, dy, replans):
    """Codex r2 P1: the leg was checked from where the stand was measured, so that place has to hold until it starts."""
    r, done = cusp_run(monkeypatch)
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    assert r.core.state["cusp_releases"][0]["decision"] == "released"
    follow = r.core.follow
    r.core.follow = lambda t, rear, *a: follow(t, (rear[0], rear[1] + dy, rear[2]), *a)
    r.tick(3)
    assert len([p for p, _, _ in r.stop_asked if p == "return_home"]) + bool(r.core.stop_need) == replans \
        or run_until(r, lambda rec: len(r.stop_asked) == replans, 100)
    assert (r.core.state["cusp_releases"][0].get("moved_m") is not None) is bool(replans)
    r.core.follow = follow
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert len([p for p, _, _ in r.stop_asked if p == "return_home"]) == replans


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


# --- docs/plans/2026-12-26-stand-at-a-legs-end.md --------------------------------------------------------------------
def test_wheels_seen_standing_go_on_without_the_settle(monkeypatch):
    took = {}
    for stood in (False, True):
        r, done = cusp_run(monkeypatch)
        run_until(r, lambda rec: done)
        r.core.hooks.cusp_monitor().stop["stood"] = stood
        run_until(r, lambda rec: r.core.state.get("cusp_releases"))
        took[stood] = r.loop._t(r.now) - done[0]  # noqa: SLF001
        row = r.core.state["cusp_releases"][0]
        assert row["decision"] == "released" and row["stood"] is stood
    assert took[True] <= took[False] - 0.45
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_refused_stand_is_replanned_at_once(monkeypatch):
    r, done = cusp_run(monkeypatch, layer=lambda way, **k: "occupied")
    run_until(r, lambda rec: r.core.state.get("cusp_releases"))
    t = r.loop._t(r.now)  # noqa: SLF001
    assert r.core.state["cusp_releases"][0]["decision"] == "refused"
    run_until(r, lambda rec: any(p == "return_home" for p, _, _ in r.stop_asked))
    assert r.loop._t(r.now) - t <= 0.5  # noqa: SLF001
    w = warnings(r, "cusp_off_tolerance")
    assert len(w) == 1 and w[0]["replan_asked"] is True
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_refused_stand_with_no_replan_left_stands_out_as_before(monkeypatch):
    r, done = cusp_run(monkeypatch, layer=lambda way, **k: "occupied", options={**STAND, "real_stop_replans": 0})
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert r.core.commands.status == "failed" and r.core.commands.end_reason == "cusp_off_tolerance"
    assert r.loop._t(r.now) - done[0] >= 5.0  # noqa: SLF001


def test_the_next_leg_is_checked_while_the_wheels_still_try(monkeypatch):
    """The wheels stand 2 cm short: the stop is called once the check is done, and the release takes it over."""
    r, done = cusp_run(monkeypatch, stop_m=-1.0)  # none made
    m, core = r.core.hooks.cusp_monitor(), r.core
    run_until(r, lambda rec: core.ms.phase == "return_home" and int(core.trackers["return_home"].leg_index) == 0
              and core.trackers["return_home"].leg_remaining_m() <= 0.02)
    monkeypatch.setattr(type(m), "standing", property(lambda self: self.stop is None))
    monkeypatch.setattr(core, "STAND_MOVED", 0.05)  # (the rig's wheels do turn)
    n = 0
    while not core.stand_checked():
        r.tick()
        n += 1
        assert m.stop is None and core._stand_check is not None  # noqa: SLF001
        assert n < 100
    assert n >= 3  # spread over the ticks
    way = core._stand_check["way"]  # noqa: SLF001
    monkeypatch.undo()
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert way is not None and (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert core.stand_checked() is False  # the next leg's stand is looked at anew


def test_wheels_that_finish_the_leg_after_such_a_stand_drive_on(monkeypatch):
    """They stood on the last tick and reach the leg's end on this one: the tracker is on the next leg, here the last, and
    there is no leg after it to look at (operating mock 2026-12-26: "no further leg to start" ended the approach)."""
    r, _ = cusp_run(monkeypatch, stop_m=-1.0)  # none made
    m, core = r.core.hooks.cusp_monitor(), r.core
    leg = lambda: int(core.trackers["return_home"].leg_index)  # noqa: E731
    run_until(r, lambda rec: core.ms.phase == "return_home" and leg() == 0 and core.trackers["return_home"].leg_remaining_m() <= 0.02)
    monkeypatch.setattr(type(m), "standing", property(lambda self: self.stop is None and self._at_cusp))
    run_until(r, lambda rec: leg() == 1)
    monkeypatch.undo()
    assert core._stand_check is None  # noqa: SLF001
    run_until(r, lambda rec: core.commands.status in ENDED)
    assert (core.commands.status, core.commands.end_reason) == ("done", "complete")
