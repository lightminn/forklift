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
