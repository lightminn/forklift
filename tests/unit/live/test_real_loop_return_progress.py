"""#23 (docs/plans/2026-12-07-real-return-progress.md): on the real transport core the no-progress watch keeps one
baseline per installed tracker (C1), and in transport and return_home a missing progress or an overrun tracking time
is a warning, not the mission's end (C2)."""

from test_real_loop_stop_replan import ENDED, ON, return_cusp, run_until


def test_a_stop_replan_starts_the_no_progress_watch_again_on_the_new_path():
    """C1: the stop replan installs a new return tracker; the watch's baseline is that tracker's remaining distance,
    taken on the first evaluated tick after the install -- not the old path's best (HIL 25688: the 7.3 m new path
    judged against the old near-zero best ended the return 34-47 s later)."""
    r = return_cusp(0.15)
    run_until(r, lambda rec: r.core.hooks.cusp_monitor().stop is not None)
    old = r.core.trackers["return_home"]
    before = dict(r.core.obstacle["progress"])
    run_until(r, lambda rec: r.core.trackers["return_home"] is not old)
    new = r.core.trackers["return_home"]
    # main kept {best 1.415, since 62.48} for at least 3 ticks after the install (the rig reproduction in the plan)
    run_until(r, lambda rec: r.core.obstacle["progress"].get("since_s") != before["since_s"], limit=5)
    watch = r.core.obstacle["progress"]
    assert watch["phase"] == "return_home" and r.core.trackers["return_home"] is new
    assert abs(watch["best_m"] - new.remaining_to_goal_m()) < 0.05
    assert watch["since_s"] > before["since_s"]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def _swap_in_return(options):
    """A return tracker swapped mid-phase for a copy (the same path and position: no progress, no phase change), as
    any install would; the watch read three ticks later."""
    import copy

    from real_loop_rig import CuspPath, Rig
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=options)
    r.live_legs = {"return_home": lambda rear: CuspPath(float(rear[0]), -0.6, 0.0, -1, yaw_c=0.0)}
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "return_home" and r.core.obstacle is not None
              and r.core.obstacle.get("progress", {}).get("phase") == "return_home")
    for _ in range(20):
        r.tick()
    before = dict(r.core.obstacle["progress"])
    r.core.trackers["return_home"] = copy.copy(r.core.trackers["return_home"])
    for _ in range(3):
        r.tick()
    return before, dict(r.core.obstacle["progress"])


def test_off_the_real_core_a_tracker_swap_keeps_the_watch_as_before():
    """C1 is the real core's only: the Isaac path's watch restarts only where a site clears it (runs29)."""
    before, after = _swap_in_return({})
    assert after["since_s"] == before["since_s"] and after["best_m"] == before["best_m"]


def test_on_the_real_core_any_tracker_swap_restarts_the_watch():
    before, after = _swap_in_return(ON)
    assert after["since_s"] > before["since_s"]


def test_warnings_are_counted_per_mission_kind_and_phase_past_the_dedup():
    """C2/C3: the status keeps the last few warning rows of all kinds; the count shown and the return's stall
    evidence come from the loop's own counter (Codex plan r3 P3)."""
    from real_loop_rig import Rig
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    r.start()
    r.submit()
    loop, mid = r.loop, r.core.commands.mission_id
    loop.warn(1.0, "progress_stalled", {"phase": "return_home"}, key=("return_home", 0.0))
    loop.warn(1.0, "progress_stalled", {"phase": "return_home"}, key=("return_home", 0.0))  # deduped: not counted
    loop.warn(61.0, "progress_stalled", {"phase": "return_home"}, key=("return_home", 1.0))
    loop.warn(70.0, "tracking_slow", {"phase": "return_home"}, key=("return_home", 5.0, 1))
    loop.warn(80.0, "progress_stalled", {"phase": "transport"}, key=("transport", 2.0))
    for i in range(10):
        loop.warn(90.0 + i, "other_kind", {}, key=i)  # pushes the stalls out of the kept rows
    assert loop.mission_warning_counts() == {"progress_stalled": 3, "tracking_slow": 1, "other_kind": 10}
    assert loop.stall_warnings(mid) == 3  # return_home only
    assert loop.stall_warnings("another") == 0
    assert loop.real_status(int(loop.clock()))["warning_counts"]["progress_stalled"] == 3
