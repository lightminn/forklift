"""Real-time plan V8-2 (docs/plans/2026-10-17-realtime-sim.md, D8a): the planning worker.

In process: each job name reaches its planner with the arguments given, the trace comes back filled, and a leg is
asked again with the tight arguments exactly when its first status is a retry status. As a process: a real
transport plan and its objects both ways, a job's failure as text, the control thread's calls never wait (a slow
job, a discard that restarts the worker), a dead worker fails the job it had, and close ends it."""

import os
import threading
import time
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.planning import plan_worker as pw
from forklift_core.planning.grid_collision import OccupancyGrid
from forklift_core.planning.pallet_mission import AssetSpec, make_scenario, plan_transport

ASSETS = (AssetSpec("test://crate.usd", 0.450, 0.662, 0.188),)


def wait_for(worker, job_id, timeout_s=60.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        out = worker.poll(job_id)
        if out is not None:
            return out
        time.sleep(0.01)
    raise AssertionError("no answer")


# --- in process: the dispatch ------------------------------------------------------------------------------------
def test_plan_transport_job_passes_its_arguments_and_returns_the_filled_trace(monkeypatch):
    seen = {}

    def fake(*args, **kwargs):
        seen.update(args=args, kwargs=kwargs)
        kwargs["trace"].append("searched")
        return "plan"

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport", fake)
    out = pw._run("plan_transport", {"args": ("scenario", "config"), "kwargs": {"trace": [], "deadline": 7.0}})
    assert out == {"result": "plan", "trace": ["searched"]}
    assert seen["args"] == ("scenario", "config") and seen["kwargs"]["deadline"] == 7.0


@pytest.mark.parametrize("kind,planner", [("transport", "plan_transport_leg"), ("return", "plan_return_leg")])
@pytest.mark.parametrize("first,retried", [("invalid_start", True), ("no_path", False), ("success", False)])
def test_a_leg_is_asked_again_tight_only_on_a_retry_status(monkeypatch, kind, planner, first, retried):
    calls = []

    def fake(*args, **kwargs):
        calls.append((args, kwargs))
        return SimpleNamespace(status=first if len(calls) == 1 else "tight_ok")

    monkeypatch.setattr(f"forklift_core.planning.pallet_mission.{planner}", fake)
    payload = {"kind": kind, "args": ("sc", "start"), "kwargs": {"deadline": 5.0, "occupancy": "grid"},
               "retry_on": ("invalid_start",), "tight_args": ("sc", "start", "tight"),
               "tight_kwargs": {"deadline": 5.0, "occupancy": "grid"}}
    out = pw._run("leg", payload)
    assert out["tight"] is retried and len(calls) == (2 if retried else 1)
    if retried:
        assert calls[1][0] == ("sc", "start", "tight") and calls[1][1]["deadline"] == calls[0][1]["deadline"]
        assert out["result"].status == "tight_ok"


@pytest.mark.parametrize("own, permit, none, taken", [
    ("no_path", "success", None, "permit"), ("invalid_start", "success", None, "permit"),
    ("no_path", "no_path", "success", "tight"), ("success", None, None, "own"), ("timeout", None, None, "own")])
def test_between_its_own_clearance_and_none_a_leg_is_asked_at_the_permissions(monkeypatch, own, permit, none, taken):
    """docs/plans/2026-12-25-return-in-narrow.md 1: a way with no clearance is one the permission then stops."""
    says, calls = {"own": own, "permit": permit, "tight": none}, []

    def fake(which, **kwargs):
        calls.append(which)
        return SimpleNamespace(status=says[which], success=says[which] == "success")

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_return_leg", fake)
    out = pw._run("leg", {"kind": "return", "args": ("own",), "kwargs": {}, "permit_args": ("permit",),
                          "permit_kwargs": {}, "retry_on": ("invalid_start", "no_path"), "tight_args": ("tight",),
                          "tight_kwargs": {}})
    order = ["own", "permit", "tight"]
    assert calls == order[:order.index(taken) + 1] and out["result"].status == says[taken]
    assert out["tight"] is (taken == "tight") and out.get("permit_clearance", False) is (taken == "permit")


def test_a_search_at_the_permissions_clearance_short_of_time_is_told(monkeypatch):
    """Codex 2026-12-25: with no way at its own clearance and no time at the permission's, more time may help."""
    says = {"own": "no_path", "permit": "timeout"}
    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_return_leg",
                        lambda which, **kw: SimpleNamespace(status=says[which], success=False))
    out = pw._run("leg", {"kind": "return", "args": ("own",), "kwargs": {}, "permit_args": ("permit",),
                          "permit_kwargs": {}, "retry_on": ()})
    assert out["result"].status == "no_path" and out["late"] is True


def test_the_search_at_the_permissions_clearance_has_half_of_what_the_first_one_left(monkeypatch):
    clock, seen = [100.0], []
    monkeypatch.setattr(pw.time, "monotonic", lambda: clock[0])

    def fake(which, **kwargs):
        seen.append((which, kwargs.get("deadline")))
        clock[0] += 5.0 if which == "own" else 1.0
        return SimpleNamespace(status="no_path", success=False)

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", fake)
    pw._run("leg", {"kind": "transport", "args": ("own",), "kwargs": {}, "permit_args": ("permit",), "permit_kwargs": {},
                    "permit_until": 109.0, "retry_on": ("no_path",), "tight_args": ("tight",), "tight_kwargs": {}})
    assert seen == [("own", None), ("permit", 107.0), ("tight", None)]


def _far_and_near():
    far, near = np.ones((4, 4), bool), np.zeros((4, 4), bool)
    return OccupancyGrid(0.0, 0.0, 0.05, far, near=near)


@pytest.mark.parametrize("status,near_on,asked", [("invalid_goal", None, True), ("straight_collision", None, True),
                                                  ("no_path", None, False), ("invalid_start", None, False),
                                                  ("no_path", ("invalid_goal", "no_path"), True)])
@pytest.mark.parametrize("helps", [True, False])
def test_a_leg_a_far_walls_growth_blocks_is_asked_once_on_the_near_grid(monkeypatch, status, near_on, asked, helps):
    """docs/plans/2026-12-17-far-growth-replan.md: the second try's grid has far hits grown as from near; its path is
    taken and named, and without one the first answer stands."""
    grid, calls = _far_and_near(), []

    def fake(*args, **kwargs):
        calls.append(kwargs)
        ok = helps and not kwargs["occupancy"].occupied.any()
        return SimpleNamespace(status="success" if ok else status, success=ok)

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", fake)
    out = pw._run("leg", {"kind": "transport", "args": ("sc", "start"), "kwargs": {"occupancy": grid, "deadline": 5.0},
                          **({} if near_on is None else {"near_on": near_on})})
    assert len(calls) == (2 if asked else 1)
    if asked:
        assert not calls[1]["occupancy"].occupied.any() and calls[1]["occupancy"].near is None and calls[1]["deadline"] == 5.0
    assert out["result"].success is (asked and helps)
    assert out.get("near_growth") == (status if asked and helps else None)


def test_the_near_grid_has_the_callers_tight_retry_too(monkeypatch):
    """A wall beside the start and a far one by the goal (Codex review): only the near grid at the tight clearance fits."""
    calls = []

    def fake(*args, **kwargs):
        near = not kwargs["occupancy"].occupied.any()
        calls.append((near, args[0]))
        status = {(False, "cfg"): "invalid_start", (False, "tight"): "straight_collision",
                  (True, "cfg"): "invalid_start", (True, "tight"): "success"}[near, args[0]]
        return SimpleNamespace(status=status, success=status == "success")

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", fake)
    kwargs = {"occupancy": _far_and_near()}
    out = pw._run("leg", {"kind": "transport", "args": ("cfg",), "kwargs": kwargs, "tight_args": ("tight",),
                          "tight_kwargs": kwargs, "retry_on": ("invalid_start", "no_path")})
    assert calls == [(False, "cfg"), (False, "tight"), (True, "cfg"), (True, "tight")]
    assert out["result"].success and out["tight"] is True and out["near_growth"] == "invalid_start"


@pytest.mark.parametrize("near_end", [{"status": "timeout"},
                                      {"status": "no_path", "other_pallets": {"out_of_time": True}}])
def test_a_near_try_out_of_time_keeps_the_first_answer_and_says_late(monkeypatch, near_end):
    def fake(*args, **kwargs):
        if kwargs["occupancy"].occupied.any():
            return SimpleNamespace(status="invalid_goal", success=False)
        return SimpleNamespace(success=False, **near_end)

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", fake)
    out = pw._run("leg", {"kind": "transport", "args": (), "kwargs": {"occupancy": _far_and_near()}})
    assert out["result"].status == "invalid_goal" and out["late"] is True and "near_growth" not in out


def test_the_near_grids_tight_retry_keeps_the_time_the_one_before_ran_out_of(monkeypatch):
    def fake(*args, **kwargs):
        if kwargs["occupancy"].occupied.any():
            return SimpleNamespace(status="invalid_goal", success=False)
        if args[0] == "tight":
            return SimpleNamespace(status="path_collision", success=False)
        return SimpleNamespace(status="no_path", success=False, other_pallets={"out_of_time": True})

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", fake)
    kwargs = {"occupancy": _far_and_near()}
    out = pw._run("leg", {"kind": "transport", "args": ("cfg",), "kwargs": kwargs, "tight_args": ("tight",),
                          "tight_kwargs": kwargs, "retry_on": ("no_path",)})
    assert out["result"].status == "invalid_goal" and out["late"] is True


def test_a_near_grid_with_the_same_cells_is_not_searched_again(monkeypatch):
    calls, cells = [], np.ones((4, 4), bool)
    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg",
                        lambda *a, **k: calls.append(k) or SimpleNamespace(status="invalid_goal", success=False))
    pw._run("leg", {"kind": "transport", "args": (),
                    "kwargs": {"occupancy": OccupancyGrid(0.0, 0.0, 0.05, cells, near=cells.copy())}})
    assert len(calls) == 1


def test_a_grid_without_its_near_one_is_recorded_as_before():
    """A record of before the field compares equal (the replay gate)."""
    from forklift_core.mission.replay_codec import recorded_fields

    names = lambda g: [f.name for f in recorded_fields(g)]  # noqa: E731
    cells = np.ones((2, 2), bool)
    assert "near" not in names(OccupancyGrid(0.0, 0.0, 0.05, cells))
    assert "near" in names(OccupancyGrid(0.0, 0.0, 0.05, cells, near=cells))


def test_a_leg_on_a_grid_without_its_near_one_is_as_before(monkeypatch):
    calls = []
    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg",
                        lambda *a, **k: calls.append(k) or SimpleNamespace(status="invalid_goal", success=False))
    out = pw._run("leg", {"kind": "transport", "args": (), "kwargs": {"occupancy": OccupancyGrid(
        0.0, 0.0, 0.05, np.ones((4, 4), bool))}})
    assert len(calls) == 1 and set(out) == {"result", "tight"}


def test_a_mission_plan_a_far_walls_growth_blocks_is_asked_once_on_the_near_grids(monkeypatch):
    grid, calls = _far_and_near(), []

    def fake(*args, **kwargs):
        calls.append(kwargs)
        kwargs["trace"].append(len(calls))
        ok = not kwargs["occupancy"].occupied.any()
        return SimpleNamespace(status="success" if ok else "transport:invalid_goal", success=ok)

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport", fake)
    out = pw._run("plan_transport", {"args": (), "kwargs": {
        "trace": [], "occupancy": grid, "docking_occupancy": grid, "stage_occupancy": {"later": grid, "insert": None}}})
    assert out["result"].success and out["near_growth"] == "transport:invalid_goal" and out["trace"] == [2]
    assert not calls[1]["docking_occupancy"].occupied.any()
    assert not calls[1]["stage_occupancy"]["later"].occupied.any() and calls[1]["stage_occupancy"]["insert"] is None


def test_a_mission_with_no_way_on_either_grid_names_both_and_answers_the_later(monkeypatch):
    """Mock stp1 (2026-12-25): the far marks closed the put-down, the near ones only the way home; the record said the first."""
    grid = _far_and_near()

    def fake(*args, **kwargs):
        far = kwargs["occupancy"].occupied.any()
        stage, status = ("transport_search", "invalid_goal") if far else ("return_home", "no_path")
        kwargs["trace"] += [{"stage": "insert", "status": "success"}, {"stage": stage, "status": status, "clearance_m": 0.1}]
        return SimpleNamespace(status=f"{stage}:{status}", success=False)

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport", fake)
    out = pw._run("plan_transport", {"args": (), "kwargs": {"trace": [], "occupancy": grid}})
    assert out["result"].status == "return_home:no_path" and "near_growth" not in out
    assert [(r["stage"], r.get("near", False)) for r in out["trace"] if r["status"] != "success"] == [
        ("transport_search", False), ("return_home", True)]


def test_an_unknown_job_is_refused():
    with pytest.raises(ValueError):
        pw._run("plan_everything", {})


# --- as a process ---------------------------------------------------------------------------------------------------
@pytest.fixture
def worker():
    w = pw.PlanWorker()
    yield w
    w.close()


def test_a_real_transport_plan_and_its_objects_go_both_ways(worker):
    scenario = make_scenario(0, ASSETS)
    trace: list = []
    expected = plan_transport(scenario, trace=trace)
    ok, value = wait_for(worker, worker.submit("plan_transport", {"args": (scenario,), "kwargs": {"trace": []}}))
    assert ok and value["result"].success == expected.success
    np.testing.assert_array_equal(value["result"].transport.poses, expected.transport.poses)
    assert len(value["trace"]) == len(trace)
    grid = OccupancyGrid(-1.0, -2.0, 0.05, np.eye(4, dtype=bool), version=3)
    ok, value = wait_for(worker, worker.submit("echo", {"value": grid}))
    assert ok and value["result"].version == 3 and np.array_equal(value["result"].occupied, grid.occupied)


def test_a_next_pick_job_answers_what_the_rule_gives(worker):
    # CT-2 D2/D5: the snapshot goes through the pipe and the worker calls the module-level rule
    from forklift_core.mission.next_pick import PickSnapshot, recommend
    from forklift_core.mission.targets import Pose, TargetsBook
    from forklift_core.planning import Pose2D
    from forklift_core.planning.geometry import Bounds
    from forklift_core.planning.pallet_mission import PalletSite, SyntheticMissionGeometry, TransportScenario

    tb = TargetsBook()
    tb.add_pallet("P-1", "epal6", Pose(0.8, 0.0, 0.0), depth_m=0.6, width_m=0.8)
    tb.add_destination("D-1", Pose(3.0, -9.0, 0.0))
    sc = TransportScenario(seed=0, start_rear=Pose2D(-3.0, 0.0, 0.0), pickup=PalletSite(0, 0, 0),
                           destination=PalletSite(0, 0, 0), props=(), bounds=Bounds(-6, 6, -12, 6))
    snap = PickSnapshot(tb, (-3.0, 0.0, 0.0), (-3.0, 0.0, 0.0), sc, SyntheticMissionGeometry(), 0.10, {},
                        (0.6, 0.8, 0.144), 0.20)
    ok, value = wait_for(worker, worker.submit("next_pick", {"snapshot": snap}))
    assert ok and value["result"] == recommend(snap) and value["wall_s"] >= 0.0


def test_a_failing_job_comes_back_as_text(worker):
    ok, value = wait_for(worker, worker.submit("echo", {"raise": "no path"}))
    assert not ok and "ValueError: no path" in value
    ok, _ = wait_for(worker, worker.submit("echo", {"value": 1}))  # the worker goes on
    assert ok


def test_the_control_threads_calls_never_wait(worker):
    slow = worker.submit("echo", {"sleep_s": 30.0, "value": "late"})
    behind = worker.submit("echo", {"value": "queued", "pad": b"x" * (4 << 20)})  # a big request behind it
    time.sleep(0.3)
    started = time.monotonic()
    assert worker.poll(slow) is None
    worker.discard(slow)  # the computing job: the I/O thread restarts the worker
    assert time.monotonic() - started < 0.05
    ok, value = wait_for(worker, behind)  # written again to the new process
    assert ok and value["result"] == "queued"
    ok, value = wait_for(worker, worker.submit("echo", {"value": "after"}))
    assert ok and value["result"] == "after" and worker.restarts == 1
    assert worker.poll(slow) is None  # a discarded job never answers


def test_a_big_answer_and_a_big_request_do_not_block_each_other(worker):
    """Codex real-time D8 implementation P1: a 1 MiB answer while a 4 MiB request waits to be written."""
    first = worker.submit("echo", {"sleep_s": 0.5, "value": b"a" * (1 << 20)})
    second = worker.submit("echo", {"value": "second", "pad": b"x" * (4 << 20)})
    ok1, v1 = wait_for(worker, first, 30.0)
    ok2, v2 = wait_for(worker, second, 30.0)
    assert ok1 and len(v1["result"]) == 1 << 20 and ok2 and v2["result"] == "second"


def test_a_dead_worker_fails_the_job_it_had_and_comes_back(worker):
    job = worker.submit("echo", {"sleep_s": 30.0})
    time.sleep(0.3)
    worker.proc.kill()
    ok, value = wait_for(worker, job)
    assert not ok and "exited" in value
    ok, _ = wait_for(worker, worker.submit("echo", {"value": 2}))
    assert ok


def test_a_request_made_right_after_a_discard_is_answered_by_the_new_process(worker):
    """Codex real-time D8 implementation round 6 P1: discard, submit at once -- the new request is not lost."""
    slow = worker.submit("echo", {"sleep_s": 30.0})
    time.sleep(0.3)
    worker.discard(slow)
    fresh = worker.submit("echo", {"value": "fresh"})
    ok, value = wait_for(worker, fresh)
    assert ok and value["result"] == "fresh"


def test_after_a_failed_restart_every_job_fails_at_once(worker, monkeypatch):
    """Codex real-time D8 implementation round 7 P2: no worker any more -- a new job is answered, not kept."""
    slow = worker.submit("echo", {"sleep_s": 30.0})
    time.sleep(0.3)

    def broken():
        raise pw.WorkerFailure("injected")

    monkeypatch.setattr(worker, "_start_process", broken)
    worker.discard(slow)
    time.sleep(0.5)
    ok, value = wait_for(worker, worker.submit("echo", {"value": "fresh"}), 5.0)
    assert not ok and "restart failed" in value


def test_a_worker_that_cannot_even_be_spawned_fails_every_later_job(worker, monkeypatch):
    """Codex real-time D8 implementation round 8 P2: Popen itself failing on a restart."""
    slow = worker.submit("echo", {"sleep_s": 30.0})
    time.sleep(0.3)

    def no_process(*a, **k):
        raise OSError(11, "Resource temporarily unavailable")

    monkeypatch.setattr(pw.subprocess, "Popen", no_process)
    worker.discard(slow)
    time.sleep(0.5)
    ok, value = wait_for(worker, worker.submit("echo", {"value": "fresh"}), 5.0)
    assert not ok and ("could not start" in value or "restart failed" in value)


def test_close_during_a_restart_leaves_no_process():
    w = pw.PlanWorker()
    slow = w.submit("echo", {"sleep_s": 30.0})
    time.sleep(0.3)
    w.discard(slow)
    w.close()
    time.sleep(0.5)
    assert w.proc is None or w.proc.poll() is not None


def test_close_ends_the_process():
    w = pw.PlanWorker()
    proc = w.proc
    w.close()
    assert proc.poll() is not None


# --- observe_ladder: a live mission's first leg (persistent console plan D2, agreed with the main session) ---------
def ladder_payload(waypoints, deadline=None):
    return {"world": SimpleNamespace(start_rear=SimpleNamespace(x_m=1.0, y_m=2.0, yaw_rad=0.5)),
            "waypoints": waypoints, "config": "CFG", "geometry": "GEO", "pickup_bounds": None,
            "grid_kwargs": {"occupancy": "GRID"}, "deadline": deadline}


def fake_leg(monkeypatch, succeed_on=(), sleep_s=0.0):
    calls = []

    def fake(world, waypoint, config, **kwargs):
        calls.append(((waypoint.x_m, waypoint.y_m, waypoint.yaw_rad), kwargs["extended"], kwargs))
        if sleep_s:
            time.sleep(sleep_s)
        ok = (len(calls) - 1) in succeed_on
        return SimpleNamespace(success=ok, status="success" if ok else "no_path", analytic_expansion_interval=4,
                               search_attempts=[("base", 10)])

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_observation_leg", fake)
    return calls


def test_the_ladder_runs_every_waypoint_plain_then_every_one_extended_as_the_setup_does(monkeypatch):
    calls = fake_leg(monkeypatch)
    out = pw._run("observe_ladder", ladder_payload([(1, 0, 0), (2, 0, 0), (3, 0, 0)]))
    assert [(c[0][0], c[1]) for c in calls] == [(1, False), (2, False), (3, False), (1, True), (2, True), (3, True)]
    assert calls[0][2]["geometry"] == "GEO" and calls[0][2]["pickup_bounds"] is None
    assert calls[0][2]["occupancy"] == "GRID" and calls[0][2]["deadline"] is None
    # the setup's own order (run_transport, "initial_candidates"): every candidate plain first, then extended
    from pathlib import Path

    source = (Path(__file__).resolve().parents[3] / "sim/isaac/run_transport.py").read_text()
    assert ("for extended in (False, True)\n            for index, coordinates in enumerate(args.observation_waypoints)"
            in source)
    assert out["result"] is None and out["selected"] is None and not out["timed_out"]
    assert len(out["candidates"]) == 6 and "wall_s" in out


def test_the_ladder_stops_at_the_first_success_with_the_setups_candidate_records(monkeypatch):
    calls = fake_leg(monkeypatch, succeed_on=(4,))  # the second waypoint, extended
    out = pw._run("observe_ladder", ladder_payload([(1, 0, 0), (2, 0, 0.3), (3, 0, 0)]))
    assert len(calls) == 5 and out["result"].success and out["selected"] == 1
    assert out["candidates"][-1] == {"candidate_index": 1, "pose": [2.0, 0.0, 0.3], "success": True,
                                     "status": "success", "analytic_expansion_interval": 4,
                                     "search_attempts": [["base", 10]], "start_rear": [1.0, 2.0, 0.5],
                                     "extended_ladder": True}
    assert [c["status"] for c in out["candidates"][:4]] == ["no_path"] * 4


def test_the_ladder_stops_between_candidates_at_its_deadline(monkeypatch):
    calls = fake_leg(monkeypatch, sleep_s=0.05)
    out = pw._run("observe_ladder", ladder_payload([(1, 0, 0), (2, 0, 0), (3, 0, 0)],
                                                   deadline=time.monotonic() + 0.08))
    assert out["timed_out"] and out["result"] is None and 1 <= len(calls) < 6
    assert len(out["candidates"]) == len(calls)
    assert all(c[2]["deadline"] == calls[0][2]["deadline"] for c in calls)  # the one deadline, to every call


@pytest.mark.parametrize("own, grid, sent", [(5.0, 9.0, 5.0), (None, 9.0, 9.0), (5.0, None, 5.0)])
def test_the_ladders_deadline_is_passed_once_even_when_the_grid_arguments_carry_one(monkeypatch, own, grid, sent):
    """Codex stage 2 review P2: grid_kwargs("observe") returns a deadline while obstacle["deadline"] is set."""
    calls = fake_leg(monkeypatch)
    payload = ladder_payload([(1, 0, 0)], deadline=None)
    payload["deadline"] = own
    payload["grid_kwargs"] = {"occupancy": "GRID", **({} if grid is None else {"deadline": grid})}
    monkeypatch.setattr(pw.time, "monotonic", lambda: 0.0)
    pw._run("observe_ladder", payload)
    assert calls and all(c[2]["deadline"] == sent for c in calls)


def test_a_worker_takes_the_kernels_it_is_given_and_says_so():
    """Persistent console plan D11 (Codex design round 1 P2-2): a new interpreter starts on the reference kernels;
    the live runner passes its own mode in the environment, and the worker reports what it runs."""
    import os

    from forklift_core import kernels

    w = pw.PlanWorker(env={**os.environ, "FORKLIFT_KERNELS": "numpy"})
    try:
        assert w.kernels == "numpy"
    finally:
        w.close()
    plain = pw.PlanWorker(env={k: v for k, v in os.environ.items() if k != "FORKLIFT_KERNELS"})
    try:
        assert plain.kernels == "reference" and plain.route_search == "python"
    finally:
        plain.close()
    assert pw.worker_env("numba")["FORKLIFT_KERNELS"] == "numba" and kernels.mode() in kernels.MODES


def test_the_test_death_kills_the_worker_once_as_it_starts_that_job(tmp_path):
    """Persistent console plan section 4 (U23): the worker dies inside the job, so the job fails without racing its
    answer (Codex injection review round 2 P2); the marker keeps the restarted worker alive."""
    marker = tmp_path / "died"
    w = pw.PlanWorker(env={**os.environ, "FORKLIFT_TEST_WORKER_DIE_ONCE": f"echo:{marker}"})
    try:
        ok, value = wait_for(w, w.submit("echo", {"value": 1}))
        assert not ok and marker.exists()
        ok, value = wait_for(w, w.submit("echo", {"value": 2}))  # on the restarted worker, which stays up
        assert ok and value["result"] == 2 and w.restarts == 1
    finally:
        w.close()


def test_a_re_observation_ladder_runs_the_near_ladder_only(monkeypatch):
    """Plan 2026-10-22-live-far-recognition task 10: a live observe failure's remaining candidates, as the
    synchronous re-observation plans them (extended=False)."""
    calls = fake_leg(monkeypatch)
    payload = {**ladder_payload([(1, 0, 0), (2, 0, 0)]), "ladders": (False,)}
    out = pw._run("observe_ladder", payload)
    assert [(c[0][0], c[1]) for c in calls] == [(1, False), (2, False)] and out["result"] is None


def test_an_answer_carries_its_arrival_and_reading_it_takes_nothing(worker):
    """Latency test B (docs/plans/2026-11-11-latency-tolerance.md 2.4): the hold counts from the arrival."""
    job = worker.submit("echo", {"value": 5, "sleep_s": 0.05})
    assert worker.arrival(job) is None
    deadline = time.monotonic() + 60
    while worker.arrival(job) is None and time.monotonic() < deadline:
        time.sleep(0.005)
    arrived = worker.arrival(job)
    assert arrived is not None and arrived <= time.monotonic()
    assert worker.arrival(job) == arrived  # still there
    assert worker.poll(job) == (True, {"result": 5})
    assert worker.arrival(job) is None and worker.poll(job) is None


def test_a_failed_answer_has_an_arrival_too():
    done = pw._StampedDone()
    done.setdefault(3, (False, "dead"))
    assert 3 in done.arrived and done.pop(3) == (False, "dead") and 3 not in done.arrived


def test_a_dead_process_is_not_alive_until_its_replacement_is_ready(worker):
    """6a-2b (Codex impl rounds 2-4): from the broken pipe on -- already while the dead child is being reaped -- to the
    replacement's ready the worker says it is not alive (the real run's readiness)."""
    assert worker.alive
    job = worker.submit("echo", {"sleep_s": 30.0})
    time.sleep(0.3)
    proc = worker.proc
    entered, release = threading.Event(), threading.Event()
    real_wait = proc.wait

    def held_wait(timeout=None):
        entered.set()
        release.wait(10)
        return real_wait(timeout)

    proc.wait = held_wait
    proc.kill()
    assert entered.wait(10)
    assert not worker.alive  # inside the reaping, before any replacement started
    release.set()
    seen, end = [], time.monotonic() + 30
    while time.monotonic() < end and not (seen and seen[-1]):
        seen.append(worker.alive)
        time.sleep(0.002)
    assert seen and seen[-1] is True
    wait_for(worker, job)


def test_a_withdraw_job_backs_straight_out_along_the_stop_heading_and_names_what_blocks_it():
    """Transport plan PR-b 1: the withdraw from where the truck stands -- back along its own heading, the asked length,
    checked as the mission plan's withdraw; blocked, the samples the footprint hits and the first of them (no cause:
    the grid keeps no source of a return)."""
    import math

    from forklift_core.planning.geometry import Bounds, Footprint, Pose2D, Rectangle

    start = Pose2D(1.0, 2.0, 0.3)
    payload = {"start": start, "length_m": 0.4, "obstacles": [], "footprint": Footprint(1.29, 0.17, 0.36),
               "bounds": Bounds(-5.0, 5.0, -5.0, 6.0), "clearance_m": 0.02, "occupancy": None}
    out = pw._run("withdraw", payload)
    plan = out["result"]
    assert plan.success and out["evidence"] == {}
    assert np.allclose(plan.poses[0], (1.0, 2.0, 0.3)) and np.allclose(plan.poses[:, 2], 0.3)
    end = plan.poses[-1]
    assert math.isclose(math.hypot(end[0] - 1.0, end[1] - 2.0), 0.4, rel_tol=1e-9)
    assert np.allclose((end[0] - 1.0, end[1] - 2.0), (-0.4 * math.cos(0.3), -0.4 * math.sin(0.3)))
    assert set(plan.directions.tolist()) == {-1}
    behind = Rectangle(1.0 - 0.6 * math.cos(0.3), 2.0 - 0.6 * math.sin(0.3), 0.1, 0.1, 0.3)  # in the back's sweep
    out = pw._run("withdraw", {**payload, "obstacles": [behind]})
    assert not out["result"].success and out["result"].status == "straight_collision"
    ev = out["evidence"]
    assert ev["blocked_samples"] >= 1 and ev["first_blocked"] is not None and ev["first_blocked_m"] > 0.0


def test_a_withdraw_job_before_the_lower_also_checks_the_expected_pallet_outline():
    """Transport plan PR-b 1 (1) (Codex PR-b round 4 P1): before the lower the pallet will sit at the stop composed with
    the carried pallet's pose -- an obstacle inside that outline, ahead of the fork tips where the backing body never
    goes, blocks the check (the pallet would be put down on it)."""
    import math

    from forklift_core.planning.geometry import Bounds, Footprint, Pose2D, Rectangle

    start = Pose2D(1.0, 2.0, 0.0)
    pallet = {"pose": (2.2, 2.0, 0.0), "length_m": 0.6, "width_m": 0.8}  # 1.2 m ahead: its far edge 1.5 m
    payload = {"start": start, "length_m": 0.4, "obstacles": [], "footprint": Footprint(1.29, 0.17, 0.36),
               "bounds": Bounds(-5.0, 5.0, -5.0, 6.0), "clearance_m": 0.02, "occupancy": None}
    under = Rectangle(2.45, 2.0, 0.05, 0.05, 0.0)  # 1.45 m ahead: past the 1.29 m fork tips, inside the outline
    assert pw._run("withdraw", {**payload, "obstacles": [under]})["result"].success  # the body alone backs away
    out = pw._run("withdraw", {**payload, "obstacles": [under], "pallet": pallet})
    assert not out["result"].success and out["result"].status == "pallet_outline_collision"
    assert out["evidence"]["pallet_outline_blocked"] is True
    assert pw._run("withdraw", {**payload, "pallet": pallet})["result"].success
    assert math.isfinite(pallet["pose"][0])


def test_a_near_try_that_fails_says_what_each_try_ended_with(monkeypatch):
    """Mock day 30125: the far grid said invalid_goal, the near search ran out of expansions, and only invalid_goal was
    told. The answer keeps the first status; ``near_try`` tells the rest, each ladder step's status and expansions."""
    def fake(*args, **kwargs):
        if kwargs["occupancy"].occupied.any():
            return SimpleNamespace(status="invalid_goal", success=False)
        return SimpleNamespace(status="expansion_limit", success=False,
                               search_attempts=((4, "expansion_limit", 12000, 0.1, 0.1, 0.1, 0.5, 12000, 0, 0),
                                                (1, "expansion_limit", 48000, 0.1, 0.1, 0.1, 0.5, 48000, 0, 0)))

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", fake)
    out = pw._run("leg", {"kind": "transport", "args": (), "kwargs": {"occupancy": _far_and_near()}})
    assert out["result"].status == "invalid_goal" and "near_growth" not in out and "late" not in out
    assert out["near_try"] == {"far": "invalid_goal", "far_tight": None, "near": "expansion_limit", "near_tight": None,
                               "late": False, "ladder": [["expansion_limit", 12000, 12000],
                                                         ["expansion_limit", 48000, 48000]]}


def test_an_answer_without_a_near_try_or_with_a_taken_one_has_no_near_record(monkeypatch):
    def fake(*args, **kwargs):
        if kwargs["occupancy"].occupied.any():
            return SimpleNamespace(status="invalid_goal", success=False)
        return SimpleNamespace(status="success", success=True)

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", fake)
    taken = pw._run("leg", {"kind": "transport", "args": (), "kwargs": {"occupancy": _far_and_near()}})
    assert taken["result"].success and "near_try" not in taken
    plain = pw._run("leg", {"kind": "transport", "args": (),
                            "kwargs": {"occupancy": replace(_far_and_near(), near=None)}})
    assert not plain["result"].success and "near_try" not in plain


def test_a_near_tight_retry_that_fails_keeps_both_ladders(monkeypatch):
    """Codex PR-1025 round 1 P3: the near try's own ladder is not replaced by its tight retry's."""
    def fake(*args, **kwargs):
        if kwargs["occupancy"].occupied.any():
            return SimpleNamespace(status="invalid_goal", success=False)
        if args == ("tight",):
            return SimpleNamespace(status="no_path", success=False,
                                   search_attempts=((4, "no_path", 300, 0, 0, 0, 0, 12000, 0, 0),))
        return SimpleNamespace(status="invalid_start", success=False, search_attempts=())

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", fake)
    out = pw._run("leg", {"kind": "transport", "args": (), "kwargs": {"occupancy": _far_and_near()},
                          "tight_args": ("tight",), "tight_kwargs": {"occupancy": _far_and_near()},
                          "retry_on": ("invalid_start",)})
    assert out["result"].status == "invalid_goal"
    assert out["near_try"]["near"] == "invalid_start" and out["near_try"]["near_tight"] == "no_path"
    assert out["near_try"]["ladder"] == [] and out["near_try"]["tight_ladder"] == [["no_path", 300, 12000]]


def _b_answer(status, *, late=False):
    from types import SimpleNamespace

    plan = SimpleNamespace(success=status == "approach_only", status=status, approach=None)
    return SimpleNamespace(plan=plan, straight_m=0.3, warnings=(), d_now_m=1.0, other_gaps=None, blocking_pallets=(),
                           out_of_time=late)


def test_a_b_answer_out_of_time_in_its_near_retry_is_late(monkeypatch):
    # 3b-1 (Codex impl r2 P2-1): the first answer no way, the near retry's ran out of time -- the stop replan's one
    # longer try is opened by "late"
    import time

    from forklift_core.planning import b_approach as ba
    from forklift_core.planning import plan_worker as pw

    answers = [_b_answer("approach:invalid_goal"), _b_answer("approach:timeout")]
    monkeypatch.setattr(ba, "plan_approach", lambda *a, **k: answers.pop(0))
    monkeypatch.setattr(pw, "near_kwargs", lambda kw: dict(kw))
    got = pw._run("plan_approach", {"args": (), "kwargs": {}})
    assert got["late"] is True and got["result"].status == "approach:invalid_goal"
    answers[:] = [_b_answer("approach:invalid_goal")]
    monkeypatch.setattr(pw, "near_kwargs", lambda kw: None)
    assert "late" not in pw._run("plan_approach", {"args": (), "kwargs": {}})
    answers[:] = [_b_answer("approach:invalid_goal")]
    assert pw._run("plan_approach", {"args": (), "kwargs": {"deadline": time.monotonic() - 1.0}})["late"] is True


@pytest.mark.parametrize("answers, asked, status, near", [
    (["no_path", "ok"], [(0, 0), (1, 0)], "approach_only", True),
    (["no_path", "no_path", "ok"], [(0, 0), (1, 0), (0, 1)], "approach_only", False),
    (["no_path"] * 3 + ["ok"], [(0, 0), (1, 0), (0, 1), (1, 1)], "approach_only", True),
    (["no_path"] * 4, [(0, 0), (1, 0), (0, 1), (1, 1)], "approach:no_path", False),
    (["no_path", "timeout"], [(0, 0), (1, 0)], "approach:no_path", False),
    (["timeout", "no_path"], [(0, 0), (1, 0)], "approach:timeout", False)])
def test_b_is_asked_at_the_permissions_clearance_after_both_grids_had_no_way(monkeypatch, answers, asked, status, near):
    """A way 6 cm by something on the grown grid, outside the area, was answered before the 10 cm one on the near grid
    was looked for (Codex 2026-12-25). A search out of its time is asked again, longer, before it is asked nearer."""
    from forklift_core.planning import b_approach as ba
    from forklift_core.planning import plan_worker as pw

    left, seen = [_b_answer("approach_only" if a == "ok" else f"approach:{a}") for a in answers], []

    def fake(*a, **k):
        seen.append((int(k.get("near", 0)), int(k.get("permit_clearance_m", 0) == 0.06)))
        return left.pop(0)

    monkeypatch.setattr(ba, "plan_approach", fake)
    monkeypatch.setattr(pw, "near_kwargs", lambda kw: {**kw, "near": 1})
    out = pw._run("plan_approach", {"args": (), "kwargs": {"permit_clearance_m": 0.06}})
    assert seen == asked and out["result"].status == status and ("near_growth" in out) is near
    assert ("late" in out) is ("timeout" in answers)


@pytest.mark.parametrize("more", [{"read_half_rad": 0.66}, {"turns_s": 8.0}])
def test_b_tries_what_is_left_after_every_search_had_no_way(monkeypatch, more):
    """Late or not: back to where the camera has the pallet, or short turns, are for when the searches gave nothing."""
    from forklift_core.planning import b_approach as ba
    from forklift_core.planning import plan_worker as pw

    (key, value), seen = *more.items(), []
    for first in ("no_path", "timeout"):
        seen.clear()

        def fake(*a, **k):
            seen.append((key in k, int(k.get("near", 0)), int("permit_clearance_m" in k)))
            return _b_answer("approach_only" if k.get(key) == value and k.get("near") else f"approach:{first}")

        monkeypatch.setattr(ba, "plan_approach", fake)
        monkeypatch.setattr(pw, "near_kwargs", lambda kw: {**kw, "near": 1})
        out = pw._run("plan_approach", {"args": (), "kwargs": {"permit_clearance_m": 0.06, **more}})
        usual = [(False, 0, 0), (False, 1, 0)] + ([(False, 0, 1), (False, 1, 1)] if first == "no_path" else [])
        # short turns stay by the truck: only on the grid as seen from near, at the permission's clearance
        assert seen == [*usual, *([(True, 0, 0), (True, 1, 0)] if key == "read_half_rad" else [(True, 1, 1)])] and out["result"].success
        monkeypatch.setattr(ba, "plan_approach", lambda *a, **k: seen.append(k) or _b_answer("approach_only"))
        seen.clear()
        assert pw._run("plan_approach", {"args": (), "kwargs": dict(more)})["result"].success and seen == [{}]


def test_short_turns_out_of_their_own_time_are_not_late(monkeypatch):
    """Codex: a held stop's replan would ask for the same two minutes again and again; more time for the usual searches is what
    "late" asks for, and the short turns' own does not grow with it."""
    import time

    from forklift_core.planning import b_approach as ba
    from forklift_core.planning import plan_worker as pw

    until = time.monotonic() + 0.05

    def fake(*a, **k):
        if "turns_s" in k:
            time.sleep(0.06)  # past the asker's deadline too
        return _b_answer("approach:invalid_goal", late="turns_s" in k)

    monkeypatch.setattr(ba, "plan_approach", fake)
    monkeypatch.setattr(pw, "near_kwargs", lambda kw: {**kw, "near": 1})
    out = pw._run("plan_approach", {"args": (), "kwargs": {"permit_clearance_m": 0.06, "turns_s": 60.0, "deadline": until}})
    assert out["result"].status == "approach:invalid_goal" and "late" not in out


# --- docs/plans/2026-12-24-carry-ahead.md: the carry planned as the forks go in -----------------------------------
def _carry_job(occupied=(), start=(0.0, 0.0), drop=(3.0, 1.0), others=None, clearance_m=None):
    """A carry in an empty 8 m hall on a 5 cm grid, as the core asks it; ``occupied``: (x, y) of 20 cm blocks."""
    from forklift_core.planning.geometry import Bounds, Pose2D
    from forklift_core.planning.pallet_mission import (
        PalletSite, SyntheticMissionGeometry, TransportScenario, make_transport_planner_config)

    grid = np.zeros((160, 160), bool)
    for x, y in occupied:
        i, j = round((x + 4.0) / 0.05), round((y + 4.0) / 0.05)
        grid[i - 2:i + 2, j - 2:j + 2] = True
    world = TransportScenario(0, Pose2D(0.0, 0.0, 0.0), PalletSite(1.5, 0.0, 0.0), PalletSite(*drop, 0.0), (),
                              Bounds(-4.0, 4.0, -4.0, 4.0), others)
    config = make_transport_planner_config(**({} if clearance_m is None else {"clearance_m": clearance_m}))
    tight = replace(config, clearance_m=0.0)
    kwargs = {"geometry": SyntheticMissionGeometry(), "travel_config": config,
              "occupancy": OccupancyGrid(-4.0, -4.0, 0.05, grid)}
    here = Pose2D(start[0], start[1], 0.0)
    return {"kind": "transport", "args": (world, here, config), "kwargs": kwargs, "retry_on": ("invalid_start", "no_path"),
            "tight_args": (world, here, tight), "tight_kwargs": {**kwargs, "travel_config": tight}}


def _plan_ahead(**job):
    pw._ahead.clear()
    said = pw._run("leg_ahead", {"tag": 7, "leg": _carry_job(**job)})
    assert said["status"] == "success" and said["wall_s"] > 0.0
    return pw._ahead["transport"]["answer"]


@pytest.fixture
def ahead():
    yield _plan_ahead()["result"]
    pw._ahead.clear()


@pytest.mark.parametrize("start", [(0.0, 0.0), (0.015, -0.01)])
def test_the_carry_planned_ahead_is_the_answer_where_it_still_holds(ahead, monkeypatch, start):
    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", None)  # nothing is searched
    out = pw._run("leg", {**_carry_job(start=start), "ahead": 7})
    assert out["ahead"] == "taken" and out["result"] is ahead


def test_the_carry_is_searched_where_the_one_planned_ahead_does_not_hold(ahead):
    on_it = ahead.poses[len(ahead.poses) // 2]
    # the block stands on the path itself, 5 cm more than the drift aside, another drop, another mission's path
    for why, by, job, tag in (("blocked", "marks", _carry_job(occupied=[on_it[:2]]), 7),
                              ("start", None, _carry_job(start=(0.0, 0.05)), 7),
                              ("blocked", "goal", _carry_job(drop=(3.0, 1.2)), 7), ("none", None, _carry_job(), 8)):
        out = pw._run("leg", {**job, "ahead": tag})
        assert out["ahead"] == why and out.get("ahead_by") == by and out["result"] is not ahead


def test_a_carry_no_longer_clear_at_the_full_clearance_is_taken_at_the_permissions(ahead):
    """Slowed camera mocks: searched again it came to that clearance too, with the pallet up for 79 s (cam3slow, ws1 32814)
    and 74 s (dbgS, UBAI 1176741)."""
    from dataclasses import replace

    from forklift_core.planning import pallet_mission as pm

    x, y, yaw = ahead.poses[len(ahead.poses) // 2]

    def beside(d):
        job = _carry_job(occupied=[(x - d * np.sin(yaw), y + d * np.cos(yaw))], clearance_m=0.20)
        permit = replace(job["args"][-1], clearance_m=0.06)
        return {**job, "permit_args": (*job["args"][:-1], permit), "permit_kwargs": {**job["kwargs"], "travel_config": permit}}

    def clear(job, which):
        return pm.leg_dropped_by(ahead, *job[which + "args"], **job[which + "kwargs"]) is None

    job = next(j for j in map(beside, np.arange(0.2, 1.2, 0.05)) if clear(j, "permit_") and not clear(j, ""))
    for found in ({}, {"permit_clearance": True}):
        pw._ahead["transport"] = {"tag": 7, "answer": {"result": ahead, "tight": False, **found}}
        out = pw._run("leg", {**job, "ahead": 7})
        assert out["ahead"] == "taken" and out["result"] is ahead and out["permit_clearance"]
        assert out.get("ahead_by") == (None if found else "marks")  # what the first look met, for the record


def test_a_carry_the_far_marks_grew_into_is_taken_on_the_near_ones(ahead):
    """dbgS (UBAI 1176741): found on the far marks, a wall's grown one came over it, 18 cm clear as seen from near."""
    x, y, _ = ahead.poses[len(ahead.poses) // 2]
    job = _carry_job(occupied=[(x, y)])
    grid = job["kwargs"]["occupancy"]
    kwargs = {**job["kwargs"], "occupancy": replace(grid, near=np.zeros_like(grid.occupied))}
    out = pw._run("leg", {**job, "kwargs": kwargs, "ahead": 7})
    assert out["ahead"] == "taken" and out["result"] is ahead and out["near_growth"] and "permit_clearance" not in out
    in_both = {**job["kwargs"], "occupancy": replace(grid, near=grid.occupied | (np.arange(160) == 0))}
    assert pw._run("leg", {**job, "kwargs": in_both, "ahead": 7})["ahead"] == "blocked"


def test_a_carry_not_found_ahead_leaves_nothing_behind(ahead):
    said = pw._run("leg_ahead", {"tag": 8, "leg": _carry_job(drop=(9.0, 0.0))})
    assert said["status"] != "success" and not pw._ahead


def test_a_way_sent_along_is_taken_by_a_worker_that_never_saw_it(ahead):
    kept = pw._ahead.pop("transport")["answer"]
    assert pw._run("leg", {**_carry_job(), "ahead": 7, "ahead_answer": kept})["ahead"] == "taken"
    assert pw._run("leg", {**_carry_job(start=(0.0, 0.05)), "ahead": 7, "ahead_answer": kept})["ahead"] == "start"


@pytest.mark.parametrize("start", [(0.0, 0.0), (0.0, 0.08), (-0.09, 0.0)])
def test_a_way_thrown_away_for_a_changed_place_is_only_looked_at_again(ahead, monkeypatch, start):
    """Lead 2026-12-26: whatever keeps changing the place, the truck does not stand there searching for ever."""
    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_transport_leg", None)  # nothing is searched
    out = pw._run("leg", {**_carry_job(start=start), "again": {"result": ahead, "tight": False}})
    assert out["again"] == {"again": "taken"} and out["result"] is ahead


def test_a_way_thrown_away_is_searched_anew_where_it_no_longer_holds(ahead):
    on_it, kept = ahead.poses[len(ahead.poses) // 2], {"result": ahead, "tight": False}
    for told, job in (({"again": "blocked", "by": "marks"}, _carry_job(occupied=[on_it[:2]])),
                      ({"again": "blocked", "by": "goal"}, _carry_job(drop=(3.0, 1.2))),
                      ({"again": "start"}, _carry_job(start=(0.0, 0.13)))):  # its beginning is too far off
        out = pw._run("leg", {**job, "again": kept})
        assert out["again"] == told and out["result"] is not ahead and out["result"].success


@pytest.mark.parametrize("ahead_m, offset, told", [(0.012, 0.055, "start"), (0.45, 0.0, "start"), (0.62, 0.08, "taken"),
                                                   (0.52, 0.08, "start"), (0.45, -0.08, "taken")])
def test_a_way_the_new_place_is_nearly_or_already_past_is_searched_anew(monkeypatch, ahead_m, offset, told):
    """Codex 2026-12-26: a way 12 mm on to the end, taken from 55 mm further on, never backed up to it."""
    from forklift_core.planning.geometry import Pose2D

    poses = np.c_[np.linspace(0.0, ahead_m, 20), np.zeros(20), np.zeros(20)]
    way = SimpleNamespace(poses=poses, directions=np.ones(20, int), success=True)
    monkeypatch.setattr(pw, "_clear_now", lambda pm, payload, way_, answer: ({"result": way_}, []))
    got, said = pw._take_again(None, {"again": {"result": way}, "args": (None, Pose2D(offset, 0.0, 0.0))})
    assert said["again"] == told and (got is None) is (told == "start")


def test_the_way_back_looked_for_ahead_leaves_the_carry_where_it_is(ahead, monkeypatch):
    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_return_leg", lambda *a, **k: _way())
    assert pw._run("leg_ahead", {"tag": 8, "leg": _back_job()})["status"] == "success"
    assert set(pw._ahead) == {"transport", "return"}
    out = pw._run("leg", {**_carry_job(), "ahead": 7})
    assert out["ahead"] == "taken" and out["result"] is ahead


def test_a_pallet_the_load_stood_against_is_judged_from_where_the_truck_stands():
    """Codex: the way out of a pallet met at the first pose is let through; 15 mm aside the load comes into it."""
    from forklift_core.planning import other_pallets as op
    from forklift_core.planning.pallet_mission import SyntheticMissionGeometry

    front, rear, half, _ = op.load_part(SyntheticMissionGeometry())
    beside = op.OtherPallet("P-2", (front - rear) / 2, half + 0.2 - 0.003, 0.0, 0.4, 0.4)
    others = op.OthersOnRoute((beside,), ((0.5, 0.5, 0.2, 0.0),))
    way = _plan_ahead(others=others, drop=(3.0, -1.0))["result"]
    assert way.other_pallets == {"at_start": ["P-2"]}
    out = pw._run("leg", {**_carry_job(others=others, drop=(3.0, -1.0), start=(0.0, -0.015)), "ahead": 7})
    assert out["ahead"] == "blocked"
    pw._ahead.clear()


def test_a_carry_found_ahead_with_less_room_is_held_to_the_first_clearance():
    """Codex: ``tight`` was for the grid it was planned on; on this one the asker's own first check decides."""
    from forklift_core.planning.pallet_mission import SyntheticMissionGeometry

    half = SyntheticMissionGeometry().loaded_footprint.half_width_m
    beside = 0.05 * np.ceil((half + 0.01) / 0.05) + 0.1  # the block's near side 1-6 cm from the straight load
    assert _plan_ahead(occupied=[(0.0, beside)], clearance_m=0.10)["tight"] is True
    out = pw._run("leg", {**_carry_job(occupied=[(3.0, 1.0 + beside)], clearance_m=0.10), "ahead": 7})
    assert out["ahead"] == "blocked"
    pw._ahead.clear()


# ---------------------------------------------------------------- docs/plans/2026-12-25-confirmed-way.md: a way over cells
# nobody has seen empty is asked once more round them
def _way(*points, ok=True, length_m=None):
    poses = np.array([(x, y, 0.0) for x, y in points], dtype=float) if ok else np.empty((0, 3))
    return SimpleNamespace(status="success" if ok else "no_path", success=ok, poses=poses,
                           length_m=3.0 + len(points) if length_m is None else length_m)


def _leg_over(monkeypatch, unseen, round_=None, permit=True, first=None, **more):
    from forklift_core.planning.geometry import Footprint
    from forklift_core.planning.hybrid_astar import PlannerConfig

    grid = OccupancyGrid(-1.0, -2.0, 0.05, np.zeros((120, 80), bool)).with_near(None, unseen)
    geo, calls = SimpleNamespace(unloaded_footprint=Footprint(0.3, 0.2, 0.2), loaded_footprint=Footprint(0.6, 0.2, 0.3)), []

    def fake(*args, **kw):
        calls.append((args[-1].clearance_m, int(kw["occupancy"].occupied.sum())))
        return (first or _way((0, 0), (4, 0))) if len(calls) == 1 else round_ if round_ is not None else _way(ok=False)

    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_return_leg", fake)
    config = PlannerConfig(1.5, clearance_m=0.2)
    kw = {"geometry": geo, "occupancy": grid}
    got = pw._run("leg", {"kind": "return", "args": (config,), "kwargs": kw, "retry_on": (), **more, **(
        {"permit_args": (replace(config, clearance_m=0.06),), "permit_kwargs": dict(kw)} if permit else {})})
    return got, calls


def _dark(x0, x1, y0=-2.0, y1=2.0):
    u = np.zeros((120, 80), bool)
    u[round((x0 + 1) / 0.05):round((x1 + 1) / 0.05), round((y0 + 2) / 0.05):round((y1 + 2) / 0.05)] = True
    return u


def test_a_way_over_cells_not_seen_empty_gives_way_to_one_round_them(monkeypatch):
    dark = _dark(1.5, 2.0, -0.3, 0.3)
    got, calls = _leg_over(monkeypatch, dark, _way((0, 0), (1, 1), (4, 0)))
    assert len(got["result"].poses) == 3 and got["confirmed"]["taken"] is True
    assert calls == [(0.2, 0), (0.06, int(dark.sum()))]


@pytest.mark.parametrize("first_m, round_m, held, taken", [
    (10.3, 18.6, False, False), (10.3, 12.2, False, True), (10.3, 12.5, False, False), (20.0, 23.9, False, True),
    (20.0, 24.1, False, False), (10.3, 18.6, True, True)])
def test_a_much_longer_way_round_them_is_not_taken_before_the_truck_is_held(monkeypatch, first_m, round_m, held, taken):
    """Mock sgN, third way home (2026-12-26): 18.6 m driven where 10.3 m was found. What is not seen yet is seen on the way
    there, and a truck held before it asks again (``same_as``) -- then any way round is better than standing."""
    short, long = _way((0, 0), (4, 0), length_m=first_m), _way((0, 0), (1, 1), (4, 0), length_m=round_m)
    more = {"same_as": {"poses": short.poses, "remaining_m": first_m}} if held else {}
    got, _ = _leg_over(monkeypatch, _dark(1.5, 2.0, -0.3, 0.3), long, first=short, **more)
    assert got["result"] is (long if taken else short)
    told = got["confirmed"]
    assert told["taken"] is taken and told["why"] == ("success" if taken else "longer")
    assert told["length_m"] == [first_m, round_m]


@pytest.mark.parametrize("ahead_m", [0.12, 0.17, 0.25])
def test_a_truck_held_right_before_them_is_given_the_way_round(ahead_m):
    """The cells that hold it are the nearest of all: only those it could not stand beside are left out (Codex)."""
    from forklift_core.planning.pallet_mission import SyntheticMissionGeometry

    front = SyntheticMissionGeometry().loaded_footprint.front_m
    job = _carry_job(drop=(3.0, 0.0), start=(-2.8, 0.0))
    grid = job["kwargs"]["occupancy"]
    dark = np.zeros((160, 160), bool)
    dark[int(np.ceil((front - 2.8 + ahead_m + 4.0) / 0.05 - 0.5)), 76:84] = True
    job["kwargs"]["occupancy"] = grid.with_near(None, dark)
    world, here, config = job["args"]
    permit = replace(config, clearance_m=0.06)
    job.update(permit_args=(world, here, permit), permit_kwargs={**job["kwargs"], "travel_config": permit})
    first = pw._run("leg", dict(job))["result"]
    held = pw._run("leg", {**job, "same_as": {"poses": first.poses, "remaining_m": float(first.length_m)}})
    assert held["confirmed"]["taken"] is True and held["same_path"] is False


def test_with_no_way_round_them_the_first_one_is_taken(monkeypatch):
    got, calls = _leg_over(monkeypatch, _dark(1.5, 2.0))
    assert len(got["result"].poses) == 2 and got["result"].success and len(calls) == 2
    assert got["confirmed"]["taken"] is False


@pytest.mark.parametrize("dark, permit", [(_dark(1.5, 2.0, 0.6, 2.0), True), (_dark(-0.3, 0.3, 0.22, 0.4), True),
                                          (_dark(3.8, 4.6), True), (_dark(1.5, 2.0), False)],
                         ids=["beside the way", "beside the truck where it stands", "at the goal", "the simulation"])
def test_a_second_search_is_made_only_where_it_can_help(monkeypatch, dark, permit):
    got, calls = _leg_over(monkeypatch, dark, permit=permit)
    assert len(calls) == 1 and got["result"].success
    assert got.get("confirmed", {}).get("why") == ("goal" if dark[100, 40] else None)


def _line(*xs):
    from forklift_core.planning.hybrid_astar import PlanResult

    poses = np.array([(x, 0.0, 0.0) for x in xs], dtype=float)
    return PlanResult(True, "success", poses, np.ones(len(xs), np.int8), np.zeros(len(xs)), float(abs(xs[-1] - xs[0])), 1)


def _short_leg(monkeypatch, *, marks=None, kind="return", direct=None, on=True, same=False, others=None, late=False, **ask):
    """A blocked leg job with ``short``; ``direct`` the answer from where the truck stands, ``on`` whether one is found from
    the short move's end."""
    from forklift_core.planning.geometry import Bounds, Footprint, Pose2D
    from forklift_core.planning.hybrid_astar import PlannerConfig

    grid = OccupancyGrid(-2.0, -2.0, 0.05, np.zeros((140, 80), bool) if marks is None else marks)
    geo = SimpleNamespace(unloaded_footprint=Footprint(0.6, 0.2, 0.3), loaded_footprint=Footprint(0.6, 0.2, 0.3),
                          pallet_depth_m=0.3, pallet_width_m=0.45)
    here, asked = Pose2D(0.0, 0.0, 0.0), []

    def fake(world, start, *rest, **kw):
        asked.append((start.x_m, start.y_m))
        if start is not here and kw["deadline"] <= time.monotonic():
            return _way(ok=False)
        if start is here:
            return direct if direct is not None else _way(ok=False)
        return _line(start.x_m, 4.0) if on else _way(ok=False)

    monkeypatch.setattr(f"forklift_core.planning.pallet_mission.plan_{kind}_leg", fake)
    monkeypatch.setattr("forklift_core.planning.pallet_mission.leg_obstacles",
                        lambda *a: ([], geo.loaded_footprint, Bounds(-2.0, 5.0, -2.0, 2.0)))
    config = PlannerConfig(0.3, clearance_m=0.1)
    kw = {"geometry": geo, "occupancy": grid, **({"deadline": time.monotonic()} if late else {})}
    world = SimpleNamespace(others=others)
    current = direct if same else _way((0, 0), (0, 3))
    job = {"kind": kind, "args": (world, here, config), "kwargs": kw, "retry_on": (),
           "permit_args": (world, here, replace(config, clearance_m=0.06)), "permit_kwargs": dict(kw),
           "same_as": {"poses": current.poses, "remaining_m": float(current.length_m)},
           "short": {"held": (1, 0), "first": False, "tried": [], "until": time.monotonic() + 30.0, **ask}}
    return pw._run("leg", job), asked


def test_a_way_round_what_holds_the_truck_needs_no_short_move(monkeypatch):
    got, _ = _short_leg(monkeypatch, direct=_way((0, 0), (1, 1), (4, 0)))
    assert "short_move" not in got and got["same_path"] is False and len(got["result"].poses) == 3


@pytest.mark.parametrize("why", ["no way", "the way it stands on", "one like it tried already"])
def test_without_one_the_truck_moves_a_little_and_goes_on_from_there(monkeypatch, why):
    """docs/plans/2026-12-25-confirmed-way.md 2."""
    direct = None if why == "no way" else _line(*np.linspace(0.0, 4.0, 101))
    got, asked = _short_leg(monkeypatch, direct=direct, same=why == "the way it stands on",
                            first=why == "one like it tried already")
    way = got["result"]
    # held on the straight ahead, that straight is no other place to look from
    move = [1, 1, 0.4] if why == "the way it stands on" else [1, 0, 0.4]
    assert got["short_move"] == move and got["same_path"] is False and way.success
    assert way.start_backoff["status"] == "prefix" and way.start_backoff["short_move"] == move
    assert asked[-1] == pytest.approx((0.4, 0.024 * move[1]), abs=2e-3) and way.poses[-1][0] == pytest.approx(4)


def test_a_support_or_another_pallet_is_not_driven_into_by_the_short_move(monkeypatch):
    """Codex: a platform lower than the LiDAR stood in the way of the arc and nothing said so."""
    from forklift_core.planning import other_pallets as op

    def seen(**where):
        beside = op.OtherPallet("P-2", 1.0, 0.0, 0.0, 0.3, 0.45)  # its face 0.25 m before the forks
        return SimpleNamespace(on=lambda leg: (beside,), parts=((0.6, 0.2, 0.3, 0.0),), pallets=(), load=None, **where)
    monkeypatch.setattr("forklift_core.planning.other_pallets.load_part", lambda g, load=None: (0.6, 0.2, 0.3, 0.0))
    assert _short_leg(monkeypatch, others=seen())[0]["short_move"] == [-1, 0, 0.4]


def test_the_search_from_the_short_moves_end_has_its_own_time(monkeypatch):
    way = _short_leg(monkeypatch, late=True, direct=_line(0.0, 2.0, 4.0), first=True)[0]["result"]
    assert way.length_m == pytest.approx(4.0)  # on from its end, not back along it


def test_what_was_tried_here_and_what_is_in_the_way_are_not_made(monkeypatch):
    marks = np.zeros((140, 80), bool)
    marks[round((0.8 + 2) / 0.05), :] = True  # a wall 0.2 m before the forks
    got, _ = _short_leg(monkeypatch, marks=marks, tried=[[-1, 0, 0.4]])
    assert got["short_move"][0] == -1 and got["short_move"][1] != 0


def test_a_loaded_truck_goes_back_first_and_the_shorter_way(monkeypatch):
    assert _short_leg(monkeypatch, kind="transport")[0]["short_move"] == [-1, 0, 0.2]


def test_with_no_way_from_its_end_the_truck_comes_back_to_the_one_it_has(monkeypatch):
    direct = _line(*np.linspace(0.0, 4.0, 101))
    way = _short_leg(monkeypatch, direct=direct, same=True, on=False)[0]["result"]
    assert way.success and way.length_m == pytest.approx(4.8) and way.poses[-1][:2] == pytest.approx((4, 0))
    assert set(np.sign(way.directions)) == {1, -1}
    assert _short_leg(monkeypatch, on=False)[0]["result"].success is False


def test_with_no_way_at_all_it_moves_and_goes_on_the_way_it_was_held_on(monkeypatch):
    """Mock unk1 (ws1 32693): four searches of 6 s each ran out, and the truck stood where it was."""
    held = _line(*np.linspace(0.0, 4.0, 101))
    got = _short_leg(monkeypatch, on=False, way=(held.poses, held.directions, held.curvatures_inv_m))[0]
    way = got["result"]
    assert got["short_move"] == [1, 0, 0.4] and way.success and way.length_m == pytest.approx(4.8)
    assert way.start_backoff["status"] == "prefix" and set(np.sign(way.directions)) == {1, -1}


# --- docs/plans/2026-12-25-return-ahead.md -----------------------------------------------------------------------------
def _back_job(*, start=(-1.0, 0.0), goal=(2.5, 0.0), wall=(), near_wall=None, drop=(-2.5, 0.0)):
    """A way back from ``start`` past ``wall`` ((x, y0, y1), ...), at 0.20 m and once more at the permission's 0.06."""
    from forklift_core.planning.geometry import Bounds, Pose2D
    from forklift_core.planning.pallet_mission import (PalletSite, SyntheticMissionGeometry, TransportScenario,
                                                       make_transport_planner_config)

    def grid(walls):
        out = np.zeros((160, 160), dtype=bool)
        for x, y0, y1 in walls:
            i = round((x + 4.0) / 0.05)
            out[i:i + 2, round((y0 + 4.0) / 0.05):round((y1 + 4.0) / 0.05)] = True
        return out
    world = TransportScenario(0, Pose2D(0.0, 0.0, 0.0), PalletSite(1.5, 3.0, 0.0), PalletSite(*drop, 0.0), (),
                              Bounds(-4.0, 4.0, -4.0, 4.0), None)
    config = make_transport_planner_config(clearance_m=0.20)
    permit, tight = replace(config, clearance_m=0.06), replace(config, clearance_m=0.0)
    kwargs = {"geometry": SyntheticMissionGeometry(), "travel_config": config,
              "occupancy": OccupancyGrid(-4.0, -4.0, 0.05, grid(wall),
                                         near=None if near_wall is None else grid(near_wall))}
    here, home = Pose2D(*start, 0.0), Pose2D(*goal, 0.0)
    return {"kind": "return", "args": (world, here, home, config), "kwargs": kwargs, "retry_on": (),
            "near_on": ("invalid_goal", "no_path"),
            "permit_args": (world, here, home, permit), "permit_kwargs": {**kwargs, "travel_config": permit},
            "tight_args": (world, here, home, tight), "tight_kwargs": {**kwargs, "travel_config": tight}}


def _gate(half):
    return ((1.0, -4.0, -half), (1.0, half, 4.0))  # an opening 2 ``half`` wide


def _found_back(monkeypatch, **found):
    """The straight from the job's start to its goal as what was planned ahead, tag 3; nothing is searched but in ``searched``."""
    way, searched = _line(*np.linspace(-1.0, 2.5, 80)), []
    pw._ahead.clear()
    pw._ahead["return"] = {"tag": 3, "answer": {"result": way, "tight": False, **found}}
    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_return_leg",
                        lambda *a, **k: searched.append(1) or _way(ok=False))
    return way, searched


@pytest.mark.parametrize("wall, near, found", [((), None, {}), (_gate(0.45), None, {"permit_clearance": True}),
                                               (_gate(0.20), (), {"near_growth": "no_path"})])
def test_the_way_back_planned_ahead_is_taken_as_it_was_found(monkeypatch, wall, near, found):
    way, searched = _found_back(monkeypatch, **found)
    job = _back_job(wall=wall, near_wall=near)
    out = pw._run("leg", {**job, "ahead": 3})
    assert out["ahead"] == "taken" and out["result"] is way and not searched
    assert {k: out[k] for k in found} == found
    if found:  # the same where it had more room when it was found: the search would come to this in its turn
        way, searched = _found_back(monkeypatch)
        out = pw._run("leg", {**job, "ahead": 3})
        assert out["ahead"] == "taken" and out["result"] is way and not searched and all(out[k] for k in found)
    pw._ahead.clear()


def test_the_way_back_is_searched_where_the_one_planned_ahead_does_not_hold(monkeypatch):
    for why, by, job, tag in (("blocked", "marks", _back_job(wall=((1.0, -0.6, 0.6),)), 3),
                              ("start", None, _back_job(start=(-1.0, 0.05)), 3),
                              ("blocked", "goal", _back_job(goal=(2.5, 0.5)), 3),
                              ("blocked", "marks", _back_job(drop=(0.9, 0.0)), 3), ("none", None, _back_job(), 4)):
        way, searched = _found_back(monkeypatch)
        out = pw._run("leg", {**job, "ahead": tag})
        assert out["ahead"] == why and out.get("ahead_by") == by and out["result"] is not way and searched, why
    pw._ahead.clear()


def test_what_the_search_ahead_found_is_what_the_way_backs_own_request_gets(monkeypatch):
    way, calls = _line(*np.linspace(-1.0, 2.5, 80)), []
    monkeypatch.setattr("forklift_core.planning.pallet_mission.plan_return_leg",
                        lambda *a, **k: calls.append(a[-1].clearance_m) or (way if a[-1].clearance_m == 0.06 else _way(ok=False)))
    pw._ahead.clear()
    job = _back_job(wall=_gate(0.45))
    assert pw._run("leg_ahead", {"tag": 5, "leg": job})["status"] == "success" and calls == [0.20, 0.06]
    out = pw._run("leg", {**job, "ahead": 5})
    assert out["ahead"] == "taken" and out["result"] is way and out["permit_clearance"] and len(calls) == 2
    pw._ahead.clear()


def test_a_way_back_confirmed_at_the_permissions_clearance_is_taken_at_it(monkeypatch):
    way, searched = _found_back(monkeypatch, confirmed={"taken": True, "why": "success"})
    out = pw._run("leg", {**_back_job(wall=_gate(0.45)), "ahead": 3})
    assert out["ahead"] == "taken" and out["result"] is way and not searched
    pw._ahead.clear()


def test_a_way_back_found_on_the_near_marks_is_looked_at_again_on_them(monkeypatch):
    seen = []
    monkeypatch.setattr(pw, "_confirmed", lambda fn, payload, result, near: seen.append(near) or (result, None))
    for found in ({}, {"near_growth": "no_path"}):
        _found_back(monkeypatch, **found)
        pw._run("leg", {**_back_job(wall=() if not found else _gate(0.2), near_wall=()), "ahead": 3})
    assert seen == [False, True]
    pw._ahead.clear()


@pytest.mark.parametrize("beside", [False, True])
def test_a_way_back_another_pallet_has_come_near_to_is_searched(monkeypatch, beside):
    """Taken only where it was found beside that pallet: round one, the search looks for a way first."""
    way, _ = _found_back(monkeypatch)
    if beside:
        pw._ahead["return"]["answer"]["result"] = way = replace(way, other_pallets={"close": ["P2"]})
    monkeypatch.setattr("forklift_core.planning.other_pallets.judged", lambda *a: {"close": ["P2"]})
    assert pw._run("leg", {**_back_job(), "ahead": 3})["ahead"] == ("taken" if beside else "blocked")
    # come into the way since (Codex): never, however it was found beside it
    monkeypatch.setattr("forklift_core.planning.other_pallets.judged", lambda *a: {"blocking": ["P2"]})
    out = pw._run("leg", {**_back_job(), "ahead": 3})
    assert (out["ahead"], out["ahead_by"]) == ("blocked", "pallet")
    pw._ahead.clear()


@pytest.mark.parametrize("near_on, taken", [(("no_path",), False), (("no_path", "invalid_start"), True)])
def test_a_way_back_from_under_a_far_mark_is_taken_only_where_the_search_would_look_near(monkeypatch, near_on, taken):
    """Codex: the leg asks for the near marks by how its searches on the far ones ended; a start under one is such an end."""
    way, searched = _found_back(monkeypatch)
    job = {**_back_job(wall=((-1.0, -0.6, 0.6),), near_wall=()), "near_on": near_on}
    out = pw._run("leg", {**job, "ahead": 3})
    assert (out["ahead"] == "taken" and out["result"] is way) is taken and bool(searched) is not taken
    pw._ahead.clear()


@pytest.mark.parametrize("gear", [1, -1])
def test_a_way_planned_ahead_is_begun_where_the_truck_stopped_short_of_its_start_or_past_it(monkeypatch, gear):
    """Mock rah1 (ws1 32700): the truck stood 2.1 cm past the place reckoned and the way was searched again."""
    from forklift_core.planning.geometry import Pose2D

    x = np.linspace(0.0, gear * 1.0, 51)
    way = replace(_line(*x), directions=np.full(51, gear, np.int8), curvatures_inv_m=np.full(51, 0.0))
    for off in (-0.03, 0.03):  # behind the start along the way, and on it already
        got = pw._from_here(way, Pose2D(gear * off, 0.015, 0.0))
        assert np.hypot(got.poses[0][0] - gear * off, got.poses[0][1]) <= 0.011
        assert set(got.directions) == {gear} and len(got.poses) == len(got.directions) == len(got.curvatures_inv_m)
        assert got.length_m == pytest.approx(1.0 - off, abs=0.011) and got.poses[-1][0] == pytest.approx(gear * 1.0)
    assert pw._from_here(way, Pose2D(0.01, 0.0, 0.0)) is way
    for x_m, y_m, yaw in ((0.03, 0.025, 0.0), (0.03, 0.0, 0.03), (0.12, 0.0, 0.0)):
        assert pw._from_here(way, Pose2D(x_m, y_m, yaw)) is None
    gears = np.r_[np.full(2, gear, np.int8), np.full(49, -gear, np.int8)]  # its first straight is 2 cm: past the turn
    assert pw._from_here(replace(way, directions=gears), Pose2D(gear * 0.05, 0.0, 0.0)) is None


def _home_beside_a_wall(gap_m, cell_m=0.02, **kw):
    """The way home to a place ``gap_m`` beside a wall's marks, as the core asks it: the planner's own clearance, the
    permission's, and none for the start alone."""
    import dataclasses

    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning.geometry import Bounds, Pose2D, Rectangle
    from forklift_core.planning.grid_collision import rasterize

    g = pm.SyntheticMissionGeometry()
    home, start = Pose2D(0.0, 0.0, 0.0), Pose2D(3.3, 0.0, 0.0)
    walls = [Rectangle(0.0, g.unloaded_footprint.half_width_m + gap_m + 0.10, 1.6, 0.20, 0.0)]
    sc = pm.TransportScenario(seed=0, start_rear=home, pickup=pm.PalletSite(5.0, 0.0, 0.0), destination=pm.PalletSite(5.0, 0.0, 0.0),
                              props=(), bounds=Bounds(-4.0, 8.0, -4.0, 4.0))
    grid, cfg = rasterize(walls, sc.bounds, cell_m), pm.make_transport_planner_config()

    def ask(clearance_m):
        return (sc, start, home, dataclasses.replace(cfg, clearance_m=clearance_m))
    kwargs = {"geometry": g, "occupancy": grid, "deadline": time.monotonic() + 3.0}
    return walls, {"kind": "return", "args": ask(cfg.clearance_m), "kwargs": kwargs, "permit_args": ask(0.06), "permit_kwargs": kwargs,
                   "tight_args": ask(0.0), "tight_kwargs": kwargs, "retry_on": ("invalid_start", "no_path"), **kw}


@pytest.mark.parametrize("gap_m, less, goes", [(0.15, True, True), (0.05, True, True), (0.04, True, True), (0.0, True, False),
                                               (0.04, 0.02, False), (0.05, 0.0, False)])
def test_the_way_home_ends_beside_a_wall_as_near_as_a_mission_begins_there(gap_m, less, goes):
    """Scenario round of 2026-12-30: the truck set off 30 cm beside a wall, and on its way home the search was refused at that place 26
    times over 22 min: the planner's marks reach 5 cm farther than those the permission judges by."""
    from forklift_core.planning import b_approach as ba
    from forklift_core.planning.pallet_mission import SyntheticMissionGeometry

    walls, job = _home_beside_a_wall(gap_m, begins=less)
    got = pw._run("leg", job)
    if not goes:
        assert got["result"].status == "invalid_goal" and "ends_near" not in got
        return
    assert got["result"].success, got["result"].status
    assert got.get("ends_near", False) is (gap_m < 0.10) and got["tight"] is False
    hull = SyntheticMissionGeometry().unloaded_footprint
    assert min(ba.fork_clearance(p, hull, w) for p in np.asarray(got["result"].poses) for w in walls) >= 0.01 - 1e-6


def test_the_way_home_beside_a_wall_in_a_narrow_aisle_too():
    """Its planner's own clearance is the permission's, 6 cm: the core then sends no try at the permission's, and the last one was never made
    (Codex)."""
    import dataclasses

    _, job = _home_beside_a_wall(0.055, 0.01, begins=pw.AISLE_LESS_M)
    job["args"] = (*job["args"][:-1], dataclasses.replace(job["args"][-1], clearance_m=0.06))
    del job["permit_args"], job["permit_kwargs"]
    got = pw._run("leg", job)
    assert got["result"].success and got["ends_near"] is True and got["tight"] is False
    assert pw._run("leg", {**job, "begins": None})["result"].status == "invalid_goal"


@pytest.mark.parametrize("gap_m, goes", [(0.045, False), (0.065, True)])
def test_the_way_home_beside_a_wall_keeps_its_distance_to_what_is_known_by_its_place(gap_m, goes):
    """The nearer last try is for the grid's marks: past a pallet put down it keeps the permission's 6 cm, seen by the LiDAR or not (Codex)."""
    import dataclasses

    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning.geometry import Bounds

    _, job = _home_beside_a_wall(0.04, begins=True)
    g, sc = pm.SyntheticMissionGeometry(), job["args"][0]
    beside = pm.PalletSite(1.8, -(g.unloaded_footprint.half_width_m + gap_m + g.pallet_width_m / 2), 0.0)
    shut = Bounds(-4.0, 8.0, -(g.unloaded_footprint.half_width_m + 0.10), g.unloaded_footprint.half_width_m + 0.10)  # no way round it
    sc = dataclasses.replace(sc, destination=beside, bounds=shut)
    job.update({k: (sc, *job[k][1:]) for k in ("args", "permit_args", "tight_args")})
    got = pw._run("leg", job)
    assert got["result"].success is goes, got["result"].status
    assert got.get("ends_near", False) is goes


def test_a_last_try_home_that_ran_out_of_its_time_is_asked_again_longer(monkeypatch):
    """Not no way: with the ten seconds it always had, a way that takes eleven was never found (Codex)."""
    from types import SimpleNamespace

    _, job = _home_beside_a_wall(0.04, begins=True)
    seen, told = [], pw.time.monotonic()

    def leg(*args, deadline=None, **kw):
        if args[-1].clearance_m < 0.02 and args[-1].clearance_m > 0.0:
            seen.append(deadline - told)
            return SimpleNamespace(success=False, status="timeout")
        return SimpleNamespace(success=False, status="invalid_goal")
    monkeypatch.setattr(pw, "_leg_fn", lambda pm, payload: leg)
    for k in ("kwargs", "permit_kwargs", "tight_kwargs"):
        job[k] = {**job[k], "deadline": None}
    assert pw._run("leg", job)["late"] is True
    pw._run("leg", {**job, "home_s": 60.0})
    assert seen == pytest.approx([pw.HOME_LAST_S, 60.0], abs=1.0)


def test_a_short_time_left_is_mostly_the_usual_tries(monkeypatch):
    from types import SimpleNamespace

    _, job = _home_beside_a_wall(0.04, begins=True)
    grid, seen, began = job["kwargs"]["occupancy"], [], pw.time.monotonic()
    monkeypatch.setattr(pw, "near_kwargs", lambda kw: dict(kw))

    def leg(*args, deadline=None, **kw):
        seen.append((args[-1].clearance_m, deadline - began))
        return SimpleNamespace(success=False, status="invalid_goal")
    monkeypatch.setattr(pw, "_leg_fn", lambda pm, payload: leg)
    for k in ("kwargs", "permit_kwargs", "tight_kwargs"):
        job[k] = {**job[k], "occupancy": grid, "deadline": began + 8.0}
    pw._run("leg", job)
    assert [round(s) for _, s in seen[1:4]] == [2, 2, 4] and seen[3][0] == pytest.approx(0.01), seen


@pytest.mark.parametrize("aside_m", [0.0, 0.01, 0.02])
def test_the_way_home_comes_to_where_the_truck_can_stand(aside_m):
    """Judged between samples 6 cm apart a way kept 3 cm more than the stand at its end: home could be stood at, and never come to."""
    from forklift_core.planning.geometry import Pose2D

    _, job = _home_beside_a_wall(0.06, 0.05, begins=True)
    for k in ("args", "permit_args", "tight_args"):
        job[k] = (job[k][0], Pose2D(3.3, aside_m, 0.0), Pose2D(0.0, aside_m, 0.0), job[k][-1])
    got = pw._run("leg", job)
    assert got["result"].success and got["ends_near"] is True


@pytest.mark.parametrize("begins", [True, pw.AISLE_LESS_M])
def test_home_is_come_to_no_nearer_than_a_mission_may_begin(monkeypatch, begins):
    """One allowance for both, taken from the permission's clearance."""
    from types import SimpleNamespace

    _, job = _home_beside_a_wall(0.0, begins=begins)
    asked = []

    def leg(*args, **kw):
        asked.append(args[-1].clearance_m)
        return SimpleNamespace(success=False, status="invalid_goal")
    monkeypatch.setattr(pw, "_leg_fn", lambda pm, payload: leg)
    pw._run("leg", job)
    home = min(c for c in asked if c > 0.0)
    begun = []
    monkeypatch.setattr(pw, "_mission", lambda pm, payload: begun.append(payload["kwargs"]["permit_clearance_m"]) or {
        "result": SimpleNamespace(success=True, status="success"), "trace": []})
    pw._to_begin(None, {"kwargs": {"permit_clearance_m": 0.06}, "begins": begins}, {"result": SimpleNamespace(success=False, status="approach:invalid_start")})
    assert home == pytest.approx(begun[0]) and home == pytest.approx(0.06 - pw.begins_less({"begins": begins}))


def test_the_way_home_along_the_wall_the_truck_stands_beside_too():
    """Both ends beside the wall: the search says the start is refused, and home's last try was then never made (Codex)."""
    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning.geometry import Rectangle
    from forklift_core.planning.grid_collision import rasterize

    _, job = _home_beside_a_wall(0.04, begins=True)
    sc, g = job["args"][0], pm.SyntheticMissionGeometry()
    grid = rasterize([Rectangle(2.0, g.unloaded_footprint.half_width_m + 0.14, 8.0, 0.20, 0.0)], sc.bounds, 0.02)
    for k in ("kwargs", "permit_kwargs", "tight_kwargs"):
        job[k] = {**job[k], "occupancy": grid}
    job["retry_on"] = ()  # a blocked way's asking: no try at no clearance
    got = pw._run("leg", job)
    assert got["result"].success and got["ends_near"] is True


def test_a_way_that_ends_beside_a_wall_goes_round_unseen_cells_with_the_same_allowance(monkeypatch):
    """Asked at the permission's clearance the way round them was refused at home, and the truck stood before them (Codex)."""
    import dataclasses

    from forklift_core.planning import pallet_mission as pm

    _, job = _home_beside_a_wall(0.04, begins=True)
    grid = job["kwargs"]["occupancy"]
    unseen = np.zeros_like(grid.occupied)
    i, j = int((1.9 - grid.origin_x_m) / grid.resolution_m), int((-0.15 - grid.origin_y_m) / grid.resolution_m)
    unseen[i:i + 3, j:j + 3] = True
    start, far = dataclasses.replace(job["args"][1], x_m=4.6), pm.PalletSite(7.0, 0.0, 0.0)
    sc = dataclasses.replace(job["args"][0], pickup=far, destination=far)
    for k in ("kwargs", "permit_kwargs", "tight_kwargs"):
        job[k] = {**job[k], "occupancy": dataclasses.replace(grid, unseen=unseen), "deadline": time.monotonic() + 12.0}
    for k in ("args", "permit_args", "tight_args"):
        job[k] = (sc, start, *job[k][2:])
    got = pw._run("leg", job)
    assert got["result"].success and got["ends_near"] is True and got["confirmed"]["why"] != "invalid_goal", got.get("confirmed")
