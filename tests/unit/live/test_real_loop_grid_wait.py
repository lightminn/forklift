"""Transport plan PR-b 3 (docs/plans/2026-12-03-real-full-pipeline.md): with ``real_transport_core`` a plan the
real truck asks the worker for is asked on the planning grid of the correction applied now -- until that grid is
installed the plan waits (wheels 0, the plan wait open), at most ``GRID_WAIT_S`` from the first need, then
``grid_wait_timeout``. One wait spans the grid wait, the submit and any correction drop and re-ask; a correction drop
inside the limit does not count towards the drop limit."""

from real_loop_rig import Rig
from test_real_loop_withdrawn_close import run_until

from forklift_core.mission.core import MissionCore

CORE = {"real_transport_core": True}


def gated(ready_after_s=None):
    """A rig whose planning grid is withheld from the transport's start for ``ready_after_s`` (None: never)."""
    box = {"since": None}

    def grid_ready(newer_than_s=None):  # the hook contract: a floor for check (2)
        r = box["rig"]
        if r.core.ms.phase not in ("transport", "return_home"):
            return True
        if r.core.ms.phase == "transport" and box["since"] is None:
            box["since"] = r.now
        return ready_after_s is not None and r.now - box["since"] >= ready_after_s * 1e9
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE, grid_ready=grid_ready)
    box["rig"] = r
    r.start()
    r.submit()
    return r, box


def legs(r):
    return [payload for name, payload in r.jobs.submitted if name == "leg"]


def test_the_first_transport_leg_waits_for_its_grid_and_the_transport_completes():
    r, box = gated(ready_after_s=2.0)
    run_until(r, lambda rec: r.core.grid_need is not None)  # the first transport leg asked, its grid not there
    assert r.core.ms.phase == "transport"
    n = len(legs(r))
    for _ in range(40):  # 0.8 s more: the grid still not installed
        r.tick()
        assert len(legs(r)) == n and r.core.job_pending()
        assert r.core.commands.waits and r.core.commands.waits[-1][1] is None
    run_until(r, lambda rec: r.core.commands.status in ("done", "failed", "cancelled", "recovery_required"))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_grid_never_installed_ends_as_grid_wait_timeout_after_its_limit():
    r, box = gated(ready_after_s=None)
    run_until(r, lambda rec: r.core.ms.phase == "transport")
    t0 = r.now
    run_until(r, lambda rec: r.core.commands.status != "running")
    assert r.core.commands.end_reason is not None and "grid_wait_timeout" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 >= MissionCore.GRID_WAIT_S


def test_without_the_option_nothing_waits_for_the_grid():
    calls = []
    r = Rig(frames=True, operator="confirm_all", full_transport=True,
            grid_ready=lambda: calls.append(1) or False)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.commands.status in ("done", "failed", "cancelled", "recovery_required"))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete") and calls == []


def test_four_correction_drops_inside_the_limit_keep_one_wait_and_the_fifth_plan_is_taken(monkeypatch):
    """15th round P2: a correction drop counted towards ASYNC_MAX_DISCARDS ended the mission at the fourth; on the
    transport core it is bounded by the grid wait's limit instead, and the wait stays one span through the drops."""
    r, box = gated(ready_after_s=0.0)
    core = r.core
    orig = MissionCore._job_invalid
    dropped = []

    def invalid(self, p, t, rear):
        if p.site == "live_leg" and p.phase == "transport" and len(dropped) < 4:
            dropped.append((len(self.commands.waits), self.commands.waits[-1][1] is None))
            return "correction"
        return orig(self, p, t, rear)
    monkeypatch.setattr(MissionCore, "_job_invalid", invalid)
    run_until(r, lambda rec: core.ms.phase == "transport")
    run_until(r, lambda rec: len(dropped) == 4)
    run_until(r, lambda rec: core.commands.status in ("done", "failed", "cancelled", "recovery_required"))
    assert (core.commands.status, core.commands.end_reason) == ("done", "complete")
    assert len([p for p in legs(r)]) >= 5
    assert not core.state.get("async_plan_drops", {}).get("live_leg")
    assert len({n for n, _ in dropped}) == 1 and all(open_ for _, open_ in dropped)  # one wait, open throughout


def test_the_first_release_replan_is_asked_on_the_released_corrections_grid(monkeypatch):
    """Codex PR-b round 1 P1: the release's first replan went to the worker right at the release -- the new pose with
    the old correction's grid (the re-projection came later in the tick). On the transport core it waits until the
    obstacle block carries the released correction, and starts from where the truck stands then."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE)
    released = {}

    def release(odom_from_base=None):
        r.tracker.mode = "tracking"
        r.tracker.applied = ((0.03, 0.0, 0.0), 1)  # a 3 cm correction at the release
        released["t"] = r.now
        return 0.03, 0.0
    monkeypatch.setattr(r.tracker, "release", release)
    seen = []
    orig = r.core._request

    def request(site, name, payload, t, rear, applied, ctx):
        if site == "release":
            seen.append((tuple(r.core.obstacle["applied"]), applied))
        return orig(site, name, payload, t, rear, applied, ctx)
    monkeypatch.setattr(r.core, "_request", request)
    r.start()
    r.submit()
    run_until(r, lambda rec: bool(seen) or r.core.commands.status not in ("running", "preparing", "idle"))
    assert seen and released
    assert seen[0] == ((0.03, 0.0, 0.0), (0.03, 0.0, 0.0))  # the grid's correction is the released one


def test_the_tick_that_asks_the_leg_already_sends_the_plan_wait():
    """Codex PR-b round 1 P2-2: the need is born after the tick's plan-wait verdict; that tick goes out as a wait
    frame too, not as the tracker's command."""
    r, box = gated(ready_after_s=1.0)
    run_until(r, lambda rec: r.core.grid_need is not None)
    assert r.loop._wait_reason == "plan_wait"


def test_a_correction_drop_is_asked_again_in_the_same_tick_so_the_plan_wait_never_lapses(monkeypatch):
    r, box = gated(ready_after_s=0.0)
    core = r.core
    orig = MissionCore._job_invalid
    dropped = []

    def invalid(self, p, t, rear):
        if p.site == "live_leg" and p.phase == "transport" and not dropped:
            dropped.append(t)
            return "correction"
        return orig(self, p, t, rear)
    monkeypatch.setattr(MissionCore, "_job_invalid", invalid)
    run_until(r, lambda rec: bool(dropped))
    assert core.job_pending()  # asked again at once (on the new grid) -- no tick of the tracker in between


def test_a_grid_ready_only_past_the_limit_still_ends_the_wait():
    """Codex PR-b round 1 P2-3: the limit is judged before the readiness -- a late grid does not submit."""
    from types import SimpleNamespace

    import pytest

    from forklift_core.live.real_assembly import RealRequireFailed

    r, box = gated(ready_after_s=0.0)
    run_until(r, lambda rec: r.core.ms.phase == "transport")
    asked = []
    r.core.grid_since = 0.0
    r.core.grid_need = SimpleNamespace(site="live_leg", submit=lambda t, rear: asked.append(t), undo=lambda: None)
    with pytest.raises(RealRequireFailed, match="grid_wait_timeout"):
        r.core._grid_try(MissionCore.GRID_WAIT_S + 0.01, (0.0, 0.0, 0.0))
    assert asked == []


def test_a_pause_after_the_submit_clears_the_waits_limit():
    """Codex PR-b round 1 P2-5: the dropped plan's closed wait leaves no first-need time for the next ask."""
    r, box = gated(ready_after_s=0.0)
    run_until(r, lambda rec: r.core.pending is not None and r.core.pending.site == "live_leg")
    assert r.core.grid_since is not None
    r.core.job_hold(r.core.pending.t + 0.02, r.core.pending.rear, 0.0, True)
    assert r.core.pending is None and r.core.grid_since is None


def test_the_planning_grid_is_ready_only_when_the_layers_result_is_the_current_keys(monkeypatch):
    """Codex PR-b round 1 P2-4: the planning grid's own key has the pallet and the correction generation only; a
    changed exemption, mission, path or load leaves the installed result not the current key's -- not ready."""
    r = Rig(frames=True, real_layer=True)
    monkeypatch.setattr(r.loop, "_planning_ready", lambda: True)
    monkeypatch.setattr(r.loop.real_layer, "installing", lambda *a, **k: True)
    assert r.loop.planning_ready() is False
    monkeypatch.setattr(r.loop.real_layer, "installing", lambda *a, **k: False)
    assert r.loop.planning_ready() is True


def test_a_plan_asked_on_an_older_grid_generation_is_dropped_even_when_the_correction_returns(monkeypatch):
    """Codex PR-b round 2 P2: a correction A -> B -> A while the worker computes leaves the applied correction equal to
    the asked one, but the grid it was asked on is two generations old. On the transport core the plan is dropped as a
    correction and asked again on the grid installed now."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE)
    core = r.core
    orig = core._request
    bumped = []

    def request(site, name, payload, t, rear, applied, ctx):
        orig(site, name, payload, t, rear, applied, ctx)
        if site == "live_leg" and core.ms.phase == "transport" and not bumped:
            core.obstacle["version"] += 2  # A -> B -> A: two re-projections, the same correction in the end
            bumped.append((core.pending.job, core.state["async_plans"]))  # its rows (the run's end clears the state)
    monkeypatch.setattr(core, "_request", request)
    r.start()
    r.submit()
    run_until(r, lambda rec: core.commands.status in ("done", "failed", "cancelled", "recovery_required"))
    assert (core.commands.status, core.commands.end_reason) == ("done", "complete")
    job, plans = bumped[0]
    assert {row["job"]: row for row in plans}[job].get("dropped") == "correction"


def test_a_plan_with_steering_room_dropped_for_a_correction_is_asked_again_without_it_on_a_fresh_limit(monkeypatch):
    """Codex curvature room round 2 P2-1: the try with room (PlannerConfig.margin_ratio) can take longer than the grid
    wait's limit on the truck's computer; a correction landing in it then dropped the answer and ended the mission on
    the limit. That first drop starts the limit again, once, and the leg is asked as before the room existed."""
    from dataclasses import replace

    r, box = gated(ready_after_s=0.0)
    core = r.core
    roomy = replace(core.options.planner_config, margin_ratio=0.9)
    monkeypatch.setattr(core.options, "planner_config", roomy)
    monkeypatch.setattr(core.options, "travel_config", roomy)
    orig, plain, dropped, asked = MissionCore._job_invalid, core.jobs.submit, [], []

    def submit(name, payload):
        if name == "leg" and core.ms.phase == "transport":
            asked.append([c.margin_ratio for c in (*payload["args"], payload["kwargs"].get("travel_config"),
                                                   *payload["tight_args"], payload["tight_kwargs"].get("travel_config"))
                          if hasattr(c, "margin_ratio")])
        return plain(name, payload)

    def invalid(self, p, t, rear):
        if p.site == "live_leg" and p.phase == "transport" and len(dropped) < 2:
            dropped.append(t)
            if len(dropped) == 1:
                self.grid_since = t - self.GRID_WAIT_S - 2.0  # the search with room took that long
            return "correction"
        return orig(self, p, t, rear)
    monkeypatch.setattr(core.jobs, "submit", submit)
    monkeypatch.setattr(MissionCore, "_job_invalid", invalid)
    run_until(r, lambda rec: len(dropped) == 2)
    assert core.grid_since == dropped[0]  # once: the second drop goes on inside the same limit
    run_until(r, lambda rec: core.commands.status in ("done", "failed", "cancelled", "recovery_required"))
    assert (core.commands.status, core.commands.end_reason) == ("done", "complete")
    assert set(asked[0]) == {0.9} and asked[1:] and all(set(a) == {None} for a in asked[1:]), asked
