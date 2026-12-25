"""A camera mission whose own approach misses a cusp draws the way anew, as a map mission's (lead 2026-12-25): to the same end,
under the hold it reads its pallet by, its first plan's grids and outline kept. On its last straight it ends as before."""

import numpy as np
from real_loop_rig import CuspPath
from test_real_loop_b_mission import ended, run_until, stages
from test_real_loop_c_mission import c_open, c_rig, c_submitted  # noqa: F401 -- c_open is a fixture
from test_real_loop_stop_replan import ON

assert c_open


def missed(back_m=0.6, yaw_c=0.12, **options):
    """Back first, the heading ``yaw_c`` off where it turns forward again."""
    r = c_rig(rig_kw={"core_options": {**ON, "real_approach_stop_replan": True, **options}})
    r.events = []
    r.loop.events = r.events.append
    here, end = float(r.loop.odom_pose[0]), float(r.plan.approach.poses[-1][0])
    r.plan.approach = CuspPath(here, here - back_m, end, -1, yaw_c=yaw_c)
    c_submitted(r)
    return r


def test_the_way_is_drawn_anew_and_the_forks_go_in(c_open):
    r = missed()
    run_until(r, lambda: r.core.ms.phase == "approach" and r.core.stop_need is not None or ended(r), limit=8000)
    assert not ended(r), r.core.commands.end_reason
    holds = len(r.core.slam["holds"])
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", (r.core.commands.end_reason, stages(r))
    rows = r.core.state["stop_replans"]
    assert [(x["phase"], x["status"]) for x in rows] == [("approach", "success")]
    assert not any(h.get("reason") == "stop_replan" for h in r.core.slam["holds"][holds:])  # never off the camera's pallet


def test_it_plans_round_its_own_outline(c_open):
    r = missed()
    run_until(r, lambda: r.core.stop_need is not None or ended(r), limit=8000)
    from forklift_core.planning.geometry import Pose2D
    kw = r.core._approach_payload(None, Pose2D(0.0, 0.0, 0.0))["kwargs"]  # noqa: SLF001
    o = kw["pickup_obstacle"]
    assert np.allclose((o.x_m, o.y_m, o.length_m, o.width_m, o.yaw_rad), r.core.c_plan["approach_rect"])


def test_its_request_is_one_the_worker_takes(c_open):
    """The first plan's grids name one for each later stage, which the approach's own search does not take."""
    import inspect

    from forklift_core.planning.pallet_mission import plan_approach_leg
    from forklift_core.planning.geometry import Pose2D
    r = missed()
    run_until(r, lambda: r.core.stop_need is not None or ended(r), limit=8000)
    r.core.hooks.c_grid_kwargs = lambda c: {"occupancy": "raw", "stage_occupancy": {"insert": "cleared"}}
    job = r.core._approach_payload(None, Pose2D(0.0, 0.0, 0.0))  # noqa: SLF001
    assert job["kwargs"]["occupancy"] == "raw"
    inspect.signature(plan_approach_leg).bind(*job["args"], **job["kwargs"])


def test_a_way_the_camera_saw_blocked_is_not_taken(c_open):
    r = missed()
    run_until(r, lambda: r.core.stop_need is not None or ended(r), limit=8000)
    asked = []
    r.core.c_plan["judge"] = lambda plan, c: (asked.append(plan), ("blade_way_blocked", [], {}))[1]
    run_until(r, lambda: ended(r) or r.core.ms.phase == "lift", limit=12000)
    assert ended(r) and asked and all(len(p.approach.poses) and len(p.insert.poses) for p in asked)
    (res,) = r.loop.session.results
    assert res["c_mission"]["approach_again"]["why"] == "blade_way_blocked", res
    assert not any(a["status"] == "success" for x in res.get("stop_replans", ()) for a in x.get("answers", ()))


def test_with_the_option_off_it_ends_as_before(c_open):
    r = missed(real_approach_stop_replan=False)
    run_until(r, lambda: ended(r), limit=8000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
