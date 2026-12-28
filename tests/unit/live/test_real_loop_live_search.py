"""Mock day 30125 (docs/plans/2026-12-17-far-growth-replan.md): after the live transport plan failed once, the console
is told the truck is still looking for the way to the drop, and for how long (display only; the retries are the core's
own). Gone once a live plan has a path, and outside a running mission."""

import pytest
from test_real_loop_stop_replan import ENDED, CuspPath, no_path, run_until, transport_cusp


def test_after_a_failed_live_plan_the_status_says_the_search_goes_on_until_a_path_is_taken():
    r = transport_cusp()
    asked = []

    def leg(rear):
        asked.append(rear)
        return no_path(None) if len(asked) == 1 else CuspPath(float(rear[0]), 1.4, 1.5, -1, yaw_c=0.0)

    r.live_legs = {"transport": leg}
    assert r.loop.real_status(r.now)["live_search"] is None
    run_until(r, lambda rec: any(lp["status"] == "no_path" for lp in r.core.obstacle.get("live_plans", ())))
    r.live_leg_hold_ticks = int(6.0 / 0.02)  # the second answer takes its time
    first = r.core.obstacle["live_plans"][0]["time_s"]
    run_until(r, lambda rec: r.loop._t(r.now) - first >= 5.0)  # noqa: SLF001
    got = r.loop.real_status(r.now)["live_search"]
    assert got == {"phase": "transport", "failed": 1, "since_s": pytest.approx(5.0, abs=0.1)}
    run_until(r, lambda rec: len(r.core.obstacle["live_plans"]) == 2)
    assert r.loop.real_status(r.now)["live_search"] is None
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert r.loop.real_status(r.now)["live_search"] is None


def test_the_first_search_is_told_too_while_no_answer_has_come():
    """Lead 2026-12-29: where there is no way the first answer takes 40 s, and the page says it looks for one, and how long."""
    r = transport_cusp()
    r.live_legs = {"transport": lambda rear: CuspPath(float(rear[0]), 1.4, 1.5, -1, yaw_c=0.0)}
    r.live_leg_hold_ticks = int(8.0 / 0.02)
    run_until(r, lambda rec: getattr(r.core.pending, "site", None) == "live_leg")
    asked = r.core.pending.t
    assert r.loop.real_status(r.now)["live_search"] is None
    run_until(r, lambda rec: r.loop._t(r.now) - asked >= 6.0)  # noqa: SLF001
    assert r.loop.real_status(r.now)["live_search"] == {"phase": "transport", "failed": 0, "since_s": pytest.approx(6.0, abs=0.1)}
    run_until(r, lambda rec: len(r.core.obstacle.get("live_plans", ())) == 1)
    assert r.loop.real_status(r.now)["live_search"] is None


@pytest.mark.parametrize("pending, grid_need, replanned, shown", [
    (None, None, False, True),  # to be asked again after the failure
    ("live_leg", None, True, True),  # asked now
    (None, "live_leg", True, True),  # its grid awaited
    (None, None, True, False),  # a blocked replan's path took the stage (Codex PR-1027 round 1 P2)
    ("stop_replan", None, True, False),
])
def test_the_search_is_told_only_while_the_live_leg_is_still_to_be_had(pending, grid_need, replanned, shown):
    from types import SimpleNamespace

    from forklift_core.live.real_loop import RealLoop

    core = SimpleNamespace(
        commands=SimpleNamespace(status="running"), ms=SimpleNamespace(phase="transport"),
        obstacle={"live_plans": [{"phase": "transport", "time_s": 10.0, "status": "invalid_goal"}],
                  "live_replanned": {"transport": replanned}},
        pending=None if pending is None else SimpleNamespace(site=pending),
        grid_need=None if grid_need is None else SimpleNamespace(site=grid_need))
    got = RealLoop._live_search_view(SimpleNamespace(core=core, placement=None), 40.0)
    assert (got == {"phase": "transport", "failed": 1, "since_s": 30.0}) if shown else got is None
