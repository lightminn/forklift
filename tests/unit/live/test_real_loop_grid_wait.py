"""Transport plan PR-b 3 (docs/plans/2026-12-03-real-full-pipeline.md): with ``real_transport_core`` a plan the
real truck asks the worker for is asked on the planning grid of the correction applied now -- until that grid is
installed the plan waits (wheels 0, the plan wait open), at most ``GRID_WAIT_S`` from the first need, then
``grid_wait_timeout``. One wait spans the grid wait, the submit and any correction drop and re-ask; a correction drop
inside the limit does not count towards the drop limit."""

from forklift_core.mission.core import MissionCore

from real_loop_rig import Rig
from test_real_loop_withdrawn_close import run_until

CORE = {"real_transport_core": True}


def gated(ready_after_s=None):
    """A rig whose planning grid is withheld from the transport's start for ``ready_after_s`` (None: never)."""
    box = {"since": None}

    def grid_ready():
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
