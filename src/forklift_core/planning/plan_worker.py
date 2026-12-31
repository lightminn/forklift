"""The real-time runner's planning worker (real-time plan D8a, docs/plans/2026-10-17-realtime-sim.md).

A real-time run asks for its long plans here instead of computing them in its control loop: one worker process,
started with ``python -m forklift_core.planning.plan_worker`` (not multiprocessing's spawn, which would import the
Isaac runner's main module again), talking over two inherited pipes, so whatever a planner prints does not mix
with the messages. A batch run never starts one.

Jobs (each a module-level planner and a copy of its arguments):

- ``plan_transport``: ``pallet_mission.plan_transport(*args, **kwargs)``; a ``trace`` list in the keyword
  arguments comes back filled.
- ``leg``: ``plan_transport_leg``, ``plan_return_leg`` or ``plan_approach_leg``, then once more with the tight arguments when the first
  status is one of ``retry_on`` -- the caller's own fallback, run here so both share one deadline.
  These and ``plan_approach``, when they plan nothing on the obstacle grid, are asked once more on the
  grid's ``near`` one when it carries it (the real layer's: a far wall grown as from near); a path from it is named
  (``near_growth``: the first status).
- ``dock``: ``scan_docking.dock(*args, **kwargs)`` and its wall time (real-time plan D9b).
- ``next_pick``: ``next_pick.recommend(payload["snapshot"])`` and its wall time (CT-2 D2).
- ``placement_check``: ``placement_check.judge(**payload)``, what is placed on the operating console's map judged and the
  route previewed (map placement PR-4); its worker has no other job, and gives way to everything else.
- ``withdraw``: ``pallet_mission.withdraw_from_stop`` -- the withdraw straight from the stop and its blocking evidence
  (transport plan PR-b 1).
- ``observe_ladder``: a live mission's first leg (persistent console plan D2, agreed with the main session
  2026-10-18): the setup's candidate ladder -- every waypoint with ``extended=False``, then, only if none plans,
  every one with ``extended=True`` -- stopping at the first success or, between candidates, at the payload's
  absolute ``deadline`` (this host's monotonic clock), which every call also gets. The batch setup keeps its own
  loop: the replay gate records each ``plan_observation_leg`` call, so this is an intended duplicate.

``PlanWorker`` is the runner's side. The control thread never waits on the worker (Codex real-time D8 round 4
P1): ``submit`` pickles the request at once (its inputs are fixed from that moment) and queues the bytes;
``poll`` only looks at finished answers; ``discard`` only marks. One daemon thread sends, receives whole messages and
restart the worker -- when the job it has is discarded (so a new request does not wait behind it) or when it
died (the jobs it had and nobody discarded are written to the new one).
"""

from __future__ import annotations

import dataclasses
import functools
import math
import os
import pickle
import queue
import subprocess
import sys
import threading
import time
import traceback
from multiprocessing.connection import Connection, wait

import numpy as np

from forklift_core import determinism, own_cores


def worker_env(mode: str) -> dict:
    """The environment for a worker that runs the kernels ``mode`` (persistent console plan D11)."""
    # the parent's deterministic switch too (curvature ladder, Codex impl review 1 P2): a worker's wall budgets then
    # become the cap and reaching it ends the run, as in the parent
    return {**os.environ, "FORKLIFT_KERNELS": str(mode), determinism.ENV: "1" if determinism.enabled() else "0"}


class WorkerFailure(RuntimeError):
    """The worker could not be started."""


def _test_death(name: str) -> None:
    """Tests only (persistent console plan section 4, U23): ``FORKLIFT_TEST_WORKER_DIE_ONCE=<job>:<marker path>``
    -- the worker exits as it starts that job, once (the marker it leaves keeps the next worker alive), so the job
    fails with no answer to race."""
    spec = os.environ.get("FORKLIFT_TEST_WORKER_DIE_ONCE")
    if not spec:
        return
    job, _, marker = spec.partition(":")
    if job == name and marker and not os.path.exists(marker):
        with open(marker, "w") as f:
            f.write(str(os.getpid()))
        os._exit(9)


def _found_failed(kwargs: dict, plan) -> bool:
    """The approach found before does not do, its search's part or its final straight: planned without it."""
    return (kwargs.get("found") or {}).get("approach") is not None and not plan.success \
        and str(plan.status).startswith("approach:")


def _mission_plan(pm, args, kwargs: dict, legs_of=None) -> tuple:
    """(plan, its trace, None): ``plan_transport`` -- and where it plans nothing on grids that carry their ``near``
    ones, once more on those; a plan from them comes with the first failure (plan 2026-12-17-far-growth-replan).
    ``legs_of``: ``plan_transport``'s, a plan on the grids of ``kwargs`` (the near ones are planned whole)."""
    kwargs = dict(kwargs)
    result = pm.plan_transport(*args, **kwargs, **({} if legs_of is None else {"legs_of": legs_of}))
    near = None if getattr(result, "success", True) or _found_failed(kwargs, result) else near_kwargs(kwargs)
    if near is not None:
        if kwargs.get("trace") is not None:
            near["trace"] = []
        again = pm.plan_transport(*args, **near)
        if again.success:
            return again, near.get("trace"), result.status
        if kwargs.get("trace") is not None:  # both plans' stages, for who asks where no way was found
            kwargs["trace"].extend({**row, "near": True} for row in near["trace"])
        if not _out_of_time(again):
            # the one with less in its way says what is still missing -- not the way the first had no time for
            result = dataclasses.replace(again, out_of_time=True) if _out_of_time(result) else again
        elif not _out_of_time(result):
            result = dataclasses.replace(result, out_of_time=True)  # more time may find the one near
    return result, kwargs.get("trace"), None


def _mission(pm, payload: dict) -> dict:
    """The mission plan of a start. ``found`` (docs/plans/2026-12-25-start-with-found-way.md): the ways the map's check
    found for the same spots, {approach, transport, straight_m}, looked at first -- on the grids of now, not the near ones --
    with the final straight they were planned with; ``found`` in the answer: which of them the plan was made from."""
    ways = payload.get("found")
    if ways is None:
        return lead_retry(pm, payload, *_mission_plan(pm, payload["args"], payload["kwargs"]))
    kwargs = dict(payload["kwargs"])
    kwargs["geometry"] = dataclasses.replace(kwargs["geometry"], alignment_straight_m=float(ways["straight_m"]))
    if kwargs.get("trace") is not None:
        kwargs["trace"] = []
    legs = {k: ways[k] for k in ("approach", "transport") if ways.get(k) is not None}
    kwargs["found"] = legs
    first = _mission_plan(pm, payload["args"], kwargs)
    if not _found_failed(kwargs, first[0]):
        return {**lead_retry(pm, payload, *first), "found": "taken"}
    again = {**payload, "kwargs": {**payload["kwargs"], "found": {k: v for k, v in legs.items() if k != "approach"}}}
    return {**lead_retry(pm, again, *_mission_plan(pm, again["args"], again["kwargs"])), "found": "blocked"}


def lead_retry(pm, payload: dict, first, trace, near_from=None) -> dict:
    """The mission plan's answer. With ``lead_retry`` ({lead_m, straight_m}, the real truck's registered approach) a
    plan whose last reverse ends within ``lead_m`` of the approach's end is planned once more with the final straight
    ``straight_m`` long, so that the reverse is done before the stand for the pocket (mock day 2026-12-17). Taken only
    when that clears the lead; else the first plan stays the answer, for the adoption to refuse. ``near_from``: the
    failure before ``first`` came from the near grid (``_mission_plan``). The straight enters no leg after the approach,
    so the second try plans the approach alone and keeps the first plan's other legs (28.9 + 33.1 s whole on a laptop
    for a start 25 cm before the pallet, 2026-12-22) -- unless the first plan's grid failed at the approach itself:
    with the longer one that grid may do, so it is planned whole."""
    from forklift_core.planning.path_compare import reverse_within_end

    def answer_(result, trace_, from_):
        return {"result": result, "trace": trace_, **({} if from_ is None else {"near_growth": from_})}

    ask, answer = payload.get("lead_retry"), answer_(first, trace, near_from)
    if ask is None or not first.success or not reverse_within_end(first.approach, ask["lead_m"]):
        return answer
    kwargs = dict(payload["kwargs"])
    kwargs["geometry"] = dataclasses.replace(kwargs["geometry"], alignment_straight_m=float(ask["straight_m"]))
    if trace is not None:
        kwargs["trace"] = []
    if near_from is not None and str(near_from).startswith("approach"):
        second, trace_, from_ = _mission_plan(pm, payload["args"], kwargs)
    else:
        if near_from is not None:  # a later leg failed on the first grids: it would again
            kwargs = near_kwargs(kwargs)
        second, trace_, from_ = _mission_plan(pm, payload["args"], kwargs, legs_of=first)
        if trace_ is not None and second.success and from_ is None:
            trace_ = [*trace_, *(row for row in trace or () if not str(row.get("stage")).startswith("approach"))]
        from_ = near_from if from_ is None else from_
    taken = bool(second.success) and not reverse_within_end(second.approach, ask["lead_m"])
    if taken:
        answer = answer_(second, trace_, from_)
    on_ = () if taken else tuple(getattr(second, "blocking_pallets", ()))  # the other pallets in the longer way
    return {**answer, "lead_retry": {**ask, "status": str(second.status), "taken": taken,
                                     **({"late": True} if not taken and _out_of_time(second) else {}),
                                     **({"blocking_pallets": list(on_)} if on_ else {})}}


@functools.lru_cache(maxsize=1)
def _scene(path: str) -> dict:
    """The placement check's survey map, read once a process (its own run wrote it)."""
    with open(path, "rb") as handle:
        return pickle.load(handle)


# the failures a far wall's growth makes (plan 2026-12-17-far-growth-replan); ``no_path`` only where the caller says so
# (``near_on``): its search costs its time twice
NEAR_ON = ("invalid_goal", "straight_collision")
# The search for the nearest drop place that works goes along with the carry's own, a slice in each try: the place it is on ends
# by the second time (of two places as near, one's way took 4 s to find and the other's none). So the carry itself is asked again
# soon, and a grid wait (``GRID_WAIT_S``) is not used up by it.
DROP_SLICE_S, DROP_WAY_S = 1.0, 3.0


def near_kwargs(kwargs: dict) -> dict | None:
    """``kwargs`` with every grid that carries its ``near`` one replaced by it; None when that changes no cell (none
    carries one, or no far hit is grown past it): the same search again would answer the same."""
    def differs(grid):
        near = getattr(grid, "near", None)
        return near is not None and bool((np.asarray(grid.occupied) != near).any())

    out = {key: kwargs[key].near_grid() for key in ("occupancy", "docking_occupancy") if differs(kwargs.get(key))}
    stages = kwargs.get("stage_occupancy")
    if stages and any(differs(g) for g in stages.values()):
        out["stage_occupancy"] = {k: g.near_grid() if differs(g) else g for k, g in stages.items()}
    return {**kwargs, **out} if out else None


def _ladder(result) -> list:
    """[status, expanded, max_expansions] of each plain ladder step a search took (``near_try``)."""
    return [[str(a[1]), int(a[2]), int(a[7])] for a in (getattr(result, "search_attempts", None) or ())]


def _no_way(result) -> bool:
    """A search that ended with no way, not with its time."""
    return not getattr(result, "success", True) and not _out_of_time(result)


def _out_of_time(result) -> bool:
    return result.status == "timeout" or bool(getattr(result, "out_of_time", False)) \
        or bool((getattr(result, "other_pallets", None) or {}).get("out_of_time"))


# the last leg of each kind planned ahead (``leg_ahead``) in this process: its tag and its answer
_ahead: dict = {}
AHEAD_START_M, AHEAD_START_RAD = 0.02, math.radians(1.0)  # the core's own drift between asking and taking a plan
AHEAD_ALONG_M = 0.10  # but this along its heading: a truck stops a few centimetres short of or past the place reckoned


def _leg_ahead(payload: dict) -> dict:
    """The carry planned while the forks still go in (docs/plans/2026-12-24-carry-ahead.md), or the way back planned
    while the truck goes and carries (docs/plans/2026-12-25-return-ahead.md), kept here for the ``leg`` job that names its
    tag."""
    kind = payload["leg"]["kind"]
    _ahead.pop(kind, None)
    started = time.monotonic()
    got = _run("leg", payload["leg"])
    if getattr(got["result"], "success", False):
        _ahead[kind] = {"tag": payload["tag"], "answer": got}
    return {"status": got["result"].status, "wall_s": time.monotonic() - started,
            **{k: got[k] for k in ("permit_clearance", "near_growth", "confirmed") if got.get(k)},
            **({"answer": got} if getattr(got["result"], "success", False) else {})}


def _from_here(way, start):
    """``way`` begun where the truck stands: a few centimetres ahead on it, that much is cut off; behind, a straight of that
    much leads to it. None: beside it or turned, or past its first change of gear."""
    x, y, yaw = (float(v) for v in way.poses[0])
    dx, dy = start.x_m - x, start.y_m - y
    along, aside = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
    turned = abs(math.remainder(start.yaw_rad - yaw, math.tau))
    if math.hypot(along, aside) <= AHEAD_START_M:
        return way if turned <= AHEAD_START_RAD else None
    if abs(aside) > AHEAD_START_M or turned > AHEAD_START_RAD or abs(along) > AHEAD_ALONG_M:
        return None
    poses, gears, bends = np.asarray(way.poses, float), np.asarray(way.directions), np.asarray(way.curvatures_inv_m)
    if along * gears[0] < 0:
        lead = poses[:1] + [[along * math.cos(yaw), along * math.sin(yaw), 0.0]]
        poses, gears, bends = np.vstack((lead, poses)), np.r_[gears[:1], gears], np.r_[0.0, 0.0, bends[1:]]
    else:
        leg = len(gears) if (gears == gears[0]).all() else int(np.argmax(gears != gears[0]))
        k = int(np.argmin(np.hypot(poses[:leg, 0] - start.x_m, poses[:leg, 1] - start.y_m)))
        if (k >= len(poses) - 1 or math.hypot(poses[k, 0] - start.x_m, poses[k, 1] - start.y_m) > AHEAD_START_M
                or abs(math.remainder(start.yaw_rad - poses[k, 2], math.tau)) > AHEAD_START_RAD):
            return None
        poses, gears, bends = poses[k:].copy(), gears[k:].copy(), bends[k:].copy()
        gears[0], bends[0] = gears[1], bends[1]
    return dataclasses.replace(way, poses=poses, directions=gears, curvatures_inv_m=bends,
                               length_m=float(np.hypot(*np.diff(poses[:, :2], axis=0).T).sum()))


def _near_asked(pm, payload: dict) -> bool:
    """Whether the leg would look at the near marks at all: not where the far ones cover the truck's own place and
    ``near_on`` leaves that end (``invalid_start``) out."""
    from forklift_core.planning.geometry import collision_free_path

    if "invalid_start" in payload.get("near_on", NEAR_ON):
        return True
    world, start, kwargs = payload["tight_args"][0], payload["tight_args"][1], payload["tight_kwargs"]
    props, footprint, bounds = pm.leg_obstacles(payload["kind"], world, kwargs["geometry"])
    return collision_free_path(np.array([[start.x_m, start.y_m, start.yaw_rad]]), props, footprint, bounds, margin_m=0.0,
                               occupancy=kwargs.get("occupancy"))


def _take_ahead(pm, payload: dict) -> tuple:
    """(the answer of the leg planned ahead or None, what is told of it): taken where the truck stands where it was planned
    from and the way is still clear on this job's grids, as it was found or as a later one of the leg's own searches would take
    it; otherwise the leg is searched as ever."""
    kept = _ahead.get(payload["kind"], {})
    answer = payload.get("ahead_answer") or (kept["answer"] if kept.get("tag") == payload["ahead"] else None)
    if answer is None:
        return None, {"ahead": "none"}
    way = _from_here(answer["result"], payload["args"][1])
    if way is None:
        return None, {"ahead": "start"}
    got, met = _clear_now(pm, payload, way, answer)
    if got is None:
        return None, {"ahead": "blocked", "ahead_by": met[0]}
    return got, {"ahead": "taken", **({"ahead_by": met[0]} if met else {})}


AGAIN_M, AGAIN_RAD = 0.10, math.radians(2.0)  # a way is driven on over a SLAM correction of this size too
AGAIN_LEG_M = 0.50  # its first stretch in one gear is at least this much from there: room to come back onto it


def _take_again(pm, payload: dict) -> tuple:
    """(the way this leg was answered with a moment ago or None, what is told of it): thrown away because the truck's place
    changed while it was searched for (``payload["again"]``: that answer). From a place near its beginning, and well before its
    first change of gear or its end, it is looked at on this job's grids and not searched for again
    (docs/plans/2026-12-26-search-at-a-stand.md)."""
    answer, start = payload["again"], payload["args"][1]
    poses, gears = np.asarray(answer["result"].poses, float), np.asarray(answer["result"].directions)
    (x, y, yaw), dx, dy = poses[0], start.x_m - poses[0, 0], start.y_m - poses[0, 1]
    # the gear of a step is its end's (``PlanResult.directions``: the first pose's is the first step's)
    leg = len(gears) if (gears == gears[0]).all() else int(np.argmax(gears != gears[0]))
    length = float(np.hypot(*np.diff(poses[:leg, :2], axis=0).T).sum())
    if (math.hypot(dx, dy) > AGAIN_M or abs(math.remainder(start.yaw_rad - yaw, math.tau)) > AGAIN_RAD
            or length - (dx * math.cos(yaw) + dy * math.sin(yaw)) * gears[0] < AGAIN_LEG_M):
        return None, {"again": "start"}
    got, met = _clear_now(pm, payload, answer["result"], answer)
    return got, {"again": "blocked" if got is None else "taken", **({"by": met[0]} if met else {})}


def _clear_now(pm, payload: dict, way, answer: dict) -> tuple:
    """(``way``, found by ``answer``, as the answer to this job or None, what each look that turned it down met)."""
    # judged as it was found, then as the searches after that one would judge it (``_run``: the asker's clearance, the
    # permission's, then the near marks at both): searched anew it came to one of those too, with the pallet up for a
    # minute and more (slowed mocks, 2026-12-26). The searches before it were gone through when it was found
    permit = "permit_clearance" in answer or bool((answer.get("confirmed") or {}).get("taken"))  # ``_confirmed`` looks there
    rooms = ("", "permit_") if "permit_args" in payload else ("",)
    if "near_growth" in answer:
        marks = (answer["near_growth"],)
    else:
        marks = (None, "ahead") if near_kwargs(payload["kwargs"]) is not None and _near_asked(pm, payload) else (None,)
    looks = [(room, near) for near in marks for room in rooms][1 if permit and len(rooms) > 1 else 0:]
    dropped_by, met = pm.return_dropped_by if payload["kind"] == "return" else pm.leg_dropped_by, []
    for room, near in looks:
        kwargs = payload[room + "kwargs"]
        by = dropped_by(way, *payload[room + "args"], **(kwargs if near is None else near_kwargs(kwargs) or kwargs))
        if by is None:
            return {"result": way, "tight": False, **({"permit_clearance": True} if room else {}),
                    **({} if near is None else {"near_growth": near})}, met
        met.append(by)
        if by == "goal":
            break
    return None, met


CONFIRM_S = 5.0  # the longest the second look at a way over cells nobody has seen empty may take


LONGER_M, LONGER_PART = 2.0, 0.20  # a way round cells not seen empty may be this much longer (the larger), before a hold


def _confirmed(fn, payload: dict, result, near: bool) -> tuple:
    """docs/plans/2026-12-25-confirmed-way.md: a way found with the cells not seen empty as free, asked once more with them as
    obstacles at the drive permission's own clearance, for that is where the truck would stand. (the way to take, what is told
    of it; None: the way crosses none, or nothing says which cells they are)."""
    from forklift_core.planning.geometry import Bounds, Footprint, collision_free_path

    grid, geometry = payload["kwargs"].get("occupancy"), payload["kwargs"].get("geometry")
    unseen = getattr(grid, "unseen", None)
    if "permit_args" not in payload or geometry is None or unseen is None or not unseen.any():
        return result, None
    body = geometry.loaded_footprint if payload["kind"] == "transport" else geometry.unloaded_footprint
    config = payload["permit_args"][-1]
    # around the truck where it stands nothing is asked: it is there. Held before such cells, only of those no plan could start
    # beside: what holds it is among the nearest
    x, y, yaw = (float(v) for v in result.poses[0])
    res = grid.resolution_m
    grow = config.clearance_m + (grid.half_diagonal_m if payload.get("same_as") is not None else 2 * grid.half_diagonal_m + res)
    dx = grid.origin_x_m + (np.arange(unseen.shape[0]) + 0.5) * res - x
    dy = grid.origin_y_m + (np.arange(unseen.shape[1]) + 0.5) * res - y
    along = dx[:, None] * math.cos(yaw) + dy[None, :] * math.sin(yaw)
    aside = -dx[:, None] * math.sin(yaw) + dy[None, :] * math.cos(yaw)
    unseen = unseen & ~((along <= body.front_m + grow) & (along >= -body.rear_m - grow) & (np.abs(aside) <= body.half_width_m + grow))
    dark = dataclasses.replace(grid, occupied=unseen, near=None, unseen=None)

    def crosses(poses) -> bool:
        return not collision_free_path(poses, (), Footprint(body.front_m, body.rear_m, body.half_width_m),
                                       Bounds(-1e4, 1e4, -1e4, 1e4), margin_m=max(0.0, config.clearance_m - 0.02),
                                       max_step_m=0.04, occupancy=dark)
    if not crosses(result.poses):
        return result, None
    if crosses(result.poses[-1:]):
        return result, {"taken": False, "why": "goal"}  # no way there avoids them
    marks = grid.near if near and grid.near is not None else grid.occupied
    now, kwargs = time.monotonic(), dict(payload["permit_kwargs"])
    left = kwargs.get("deadline")
    kwargs["occupancy"] = dataclasses.replace(grid, occupied=marks | unseen, near=None, unseen=None)
    kwargs["deadline"] = now + (CONFIRM_S if left is None else min(CONFIRM_S, max(0.0, left - now) / 2))
    args = payload["permit_args"]
    if payload.get("round"):  # a way that ends beside a wall: round the cells it ends there too
        args, more = payload["round"]
        kwargs = {**more, "occupancy": kwargs["occupancy"], "deadline": kwargs["deadline"]}
    again = fn(*args, **kwargs)
    short = float(result.length_m)
    # held before such cells already (``same_as``): any way round them is better than standing
    longer = bool(again.success) and payload.get("same_as") is None \
        and float(again.length_m) > short + max(LONGER_M, LONGER_PART * short)
    take = bool(again.success) and not longer
    told = {"taken": take, "why": "longer" if longer else again.status, "wall_s": time.monotonic() - now,
            "length_m": [short, float(again.length_m) if again.success else None]}
    return (again if take else result), told


SHORT_ROOM_M = 0.02  # a short move ends this much farther off than the plan from there has to keep


def _short_first(pm, fn, payload: dict, result, near: bool, same: bool) -> tuple:
    """docs/plans/2026-12-25-confirmed-way.md 2: the truck stands before cells it may not drive into. With no way round them,
    the way it stands on again (``same``) or one like it already tried here (``short["first"]``), a short arc is driven first
    and the way goes on from its end -- back along it and on, where none is found from there: what holds the truck is judged
    from where it stands, and a little off that place it is mostly another answer. (the way, the arc's (gear, turn, length))
    or (``result``, None)."""
    from forklift_core.planning import other_pallets as op
    from forklift_core.planning.geometry import Pose2D
    from forklift_core.planning.hybrid_astar import PlanResult
    from forklift_core.planning.short_move import SHORT_M, short_move

    ask, ok = payload["short"], bool(getattr(result, "success", False))
    if ok and not same and not ask["first"]:
        return result, None
    args, kwargs = payload["args"], dict(payload["kwargs"])
    grid, geometry, config = kwargs.get("occupancy"), kwargs["geometry"], args[-1]
    if near and grid is not None and grid.near is not None:
        grid = grid.near_grid()
    rects, footprint, bounds = pm.leg_obstacles(payload["kind"], args[0], geometry)
    low = [(r.x_m, r.y_m, r.yaw_rad, r.length_m, r.width_m) for r in rects]
    others, empty, loaded = pm._others_of(args[0], geometry)
    parts = loaded if payload["kind"] == "transport" else empty
    current = np.zeros((0, 3))
    if payload.get("same_as") is not None:  # the next half metre of the way it is held on
        current, left = np.asarray(payload["same_as"]["poses"], float), float(payload["same_as"]["remaining_m"])
        steps = np.hypot(*np.diff(current[:, :2], axis=0).T)
        to_end = np.concatenate((np.cumsum(steps[::-1])[::-1], [0.0]))
        current = current[(to_end <= left) & (to_end >= left - 0.5)]

    def clear(poses) -> bool:
        """No other pallet nor support in the arc, as the plans judge them; and not the very way the truck is held on."""
        if "blocking" in op.judged(poses, parts, others(payload["kind"])):
            return False
        if not len(current):
            return True
        off = current - poses[-1]
        return not np.any((np.hypot(off[:, 0], off[:, 1]) <= 0.03)
                          & (np.abs(np.arctan2(np.sin(off[:, 2]), np.cos(off[:, 2]))) <= 0.02))
    start = args[1]
    rear, held, tried = (start.x_m, start.y_m, start.yaw_rad), tuple(ask["held"]), {tuple(m) for m in ask["tried"]}
    longer = {(g, t, m) for m in SHORT_M[:-1] for g in (1, -1) for t in (0, 1, -1)}
    rooms = [config.clearance_m] + ([payload["permit_args"][-1].clearance_m] if "permit_args" in payload else [])
    # with a pallet on the forks the shorter ones first, and back before on
    turns = ((-1, held[1]), tried | longer), ((-1, held[1]), tried)
    got = None
    for how, barred in turns if payload["kind"] == "transport" else ((held, tried),):
        for room in rooms:
            got = got or short_move(rear, how, barred, grid, footprint, bounds, config.curvature_limit_inv_m,
                                    clearance_m=room + SHORT_ROOM_M, platforms=low, clear=clear)
    if got is None:
        return result, None
    short, move = got
    end = Pose2D(*(float(v) for v in short.poses[-1]))
    record = {"status": "prefix", "length_m": float(short.length_m), "short_move": [move[0], move[1], float(move[2])]}
    for which in ("", "permit_"):
        if which + "args" not in payload or time.monotonic() >= ask["until"]:
            continue
        a, kw = payload[which + "args"], dict(payload[which + "kwargs"])
        kw.update(occupancy=grid, deadline=ask["until"])  # not the searches' own before it: theirs may be over
        if "return_start_backoff_m" in kw:
            kw["return_start_backoff_m"] = 0.0  # the short move is what it would be
        on = fn(a[0], end, *a[2:], **kw)
        if on.success:
            return pm._join_prefix(short, on, record, "start_backoff"), move
    if not ok:  # what was left of the way it is held on: from there the marks and what is seen are others
        if ask.get("way") is None or len(ask["way"][0]) < 2:
            return result, None
        poses, directions, curvatures = (np.array(v) for v in ask["way"])
        steps = np.hypot(*np.diff(poses[:, :2], axis=0).T)
        result = PlanResult(True, "held_way", poses, directions, curvatures, float(steps.sum()), 0)
    back = dataclasses.replace(short, poses=short.poses[::-1].copy(), directions=-short.directions[::-1],
                               curvatures_inv_m=short.curvatures_inv_m[::-1].copy())
    return pm._join_prefix(short, pm._join_prefix(back, result, record, "start_backoff"), record, "start_backoff"), move


def _short_approach(ba, payload: dict, kwargs: dict, permit: float, got) -> tuple:
    """``_short_first`` for the approach to the camera: the truck stands so near something that no way may begin there, or only
    the one it is held on (mocks lkrep4 and dm_rb, 2026-12-27: beside a pillar, ``approach:invalid_start`` every 30 s for 20
    min, a metre free ahead). A short arc first, then a way from its end; none from there: back along it and on along the way
    it was held on. (the answer, the arc) or (``got``, None). ``from_any``: it stands off its way, with nothing to go back
    to: one short arc after the other until a way leads on from its end, at the least clearance the asker begins with too."""
    from forklift_core.planning import other_pallets as op
    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning.geometry import Pose2D
    from forklift_core.planning.hybrid_astar import PlanResult
    from forklift_core.planning.short_move import short_move

    ask, (world, config) = payload["short"], payload["args"]
    kwargs = near_kwargs(kwargs) or kwargs
    geometry, start, pallet = kwargs["geometry"], kwargs["start_rear"], kwargs.get("pickup_obstacle")
    others, parts, more = tuple(kwargs.get("others") or ()), kwargs.get("truck_parts"), getattr(world, "others", None)
    if more is not None:
        names = {o.name for o in others}  # as ``plan_approach``: the one seen before the map's
        others, parts = (*others, *(o for o in more.on("approach") if o.name not in names)), parts or more.parts
    held = np.asarray(ask["way"][0], float)
    ahead = held[np.cumsum(np.r_[0.0, np.hypot(*np.diff(held[:, :2], axis=0).T)]) <= 0.5]

    any_, keeps_off = bool(ask.get("from_any")), False

    def clear(poses) -> bool:
        if others and (op.near(poses, parts, others) if keeps_off else op.touched(op.gaps(poses, parts, others))):
            return False
        off = ahead - poses[-1]  # the way the truck is held on is no other place to look from
        return not np.any((np.hypot(off[:, 0], off[:, 1]) <= 0.03) & (np.abs(np.arctan2(np.sin(off[:, 2]), np.cos(off[:, 2]))) <= 0.02))
    low = [(r.x_m, r.y_m, r.yaw_rad, r.length_m, r.width_m) for r in (*pm.scenario_props(world), *(() if pallet is None else (pallet,)))]
    bounds = kwargs.get("pickup_bounds") or world.bounds
    tried, looked = {tuple(m) for m in ask["tried"]}, {tuple(m) for m in ask.get("looked", ())}
    less = begins_less(payload) if any_ or payload.get("least_first") else 0.0
    lesser = permit > less > 0.0
    # off its way, a move that keeps off the pallets by their observation's error goes before one that only does not touch them
    asks = [(off_, room) for off_ in ((True, False) if any_ and others else (False,))
            for room in (config.clearance_m, *((permit,) if permit > 0.0 else ()), *((permit - less,) if lesser else ()))]
    until, over, own = ask["until"], False, set()  # ``own``: this request's
    while True:
        short = move = None
        for keeps_off, room in asks:
            found = short_move((start.x_m, start.y_m, start.yaw_rad), tuple(ask["held"]), tried | looked | own,
                               kwargs.get("occupancy"), geometry.unloaded_footprint, bounds, config.curvature_limit_inv_m,
                               clearance_m=room + SHORT_ROOM_M, platforms=low, clear=clear)
            if found is not None:
                short, move = found
                break
        if short is None and looked and not over and own <= looked:
            looked.clear()  # every one was looked from: those of the requests before again
            ask["looked"], over = [], True
            continue
        if short is None:
            return got, None
        if any_:  # half of what is left for each: a long search from one leaves the others theirs, or the next request
            until = time.monotonic() + max(ask["until"] - time.monotonic(), 0.0) / 2
        record = {"status": "prefix", "length_m": float(short.length_m), "short_move": [move[0], move[1], float(move[2])]}
        end = Pose2D(*(float(v) for v in short.poses[-1]))
        for more_ in ({}, *([{"permit_clearance_m": permit}] if permit > 0.0 else []),
                      *([{"permit_clearance_m": permit - less, "stop_clearance_m": permit}] if lesser else [])):
            if time.monotonic() >= until:
                break
            on = ba.plan_approach(*payload["args"], **{**kwargs, "start_rear": end, "deadline": until, "trace": [], **more_})
            if on.plan.success:
                return dataclasses.replace(on, plan=dataclasses.replace(
                    on.plan, approach=pm._join_prefix(short, on.plan.approach, record, "start_backoff"))), move
        if not any_:
            break
        if not own or time.monotonic() < until:  # one cut off in less than the first's time is not looked from yet
            looked.add(tuple(move))
        own.add(tuple(move))
        ask["looked"] = sorted(looked)
        if ask["until"] - time.monotonic() < 1.0:
            break
    if any_ or len(held) < 2:
        return got, None
    poses, directions, curvatures = (np.array(v) for v in ask["way"])
    way = PlanResult(True, "held_way", poses, directions, curvatures, float(np.hypot(*np.diff(poses[:, :2], axis=0).T).sum()), 0)
    back = dataclasses.replace(short, poses=short.poses[::-1].copy(), directions=-short.directions[::-1],
                               curvatures_inv_m=short.curvatures_inv_m[::-1].copy())
    way = pm._join_prefix(short, pm._join_prefix(back, way, record, "start_backoff"), record, "start_backoff")
    return dataclasses.replace(got, plan=pm.MissionPlan(True, "approach_only", approach=way)), move


# the planner's marks count the truck at 0.34 m/s while the scan is taken, the permission's at the speed it had: a wall's reach
# 5 cm less far at the operating 0.20 m/s (docs/plans/2026-12-25-scan-own-speed.md, 25.8 and 20.8 cm)
TABLE_MORE_M = 0.05
# in a narrow aisle the marks are the points themselves and nothing reaches too far: a truck that stands with no way at 6 cm looks for
# one at 4, what the permission asks beside a creeping truck: 1 cm, and the 2 to 3 the steering's play can turn it aside in the stop
# (docs/plans/2026-12-29-short-last-straight.md)
AISLE_LESS_M = 0.02


def begins_less(payload: dict) -> float:
    """How much nearer than the permission's clearance the last try of all goes, m; 0: there is none (``begins``: True, or that much)."""
    asked = payload.get("begins") or 0.0
    return TABLE_MORE_M if asked is True else float(asked)


def _to_begin(pm, payload: dict, answer: dict) -> dict:
    """A mission's first plan with no way where the truck stands, or in the last straight, for the marks of a wall: once more
    with what they reach too far (``TABLE_MORE_M``; docs/plans/2026-12-29-leaves-a-wall.md)."""
    result, permit = answer["result"], float(payload["kwargs"].get("permit_clearance_m") or 0.0)
    less = begins_less(payload)
    if (not less or permit <= less or _out_of_time(result)
            or str(result.status) not in [f"{leg}:{why}" for leg in ("approach", "insert") for why in ("invalid_start", *NEAR_ON)]):
        return answer
    kwargs = {**payload["kwargs"], "permit_clearance_m": permit - less, "stop_clearance_m": permit}
    if kwargs.get("trace") is not None:
        kwargs["trace"] = []
    again = _mission(pm, {**payload, "kwargs": kwargs})
    if again["result"].success:
        return again
    if _out_of_time(again["result"]):  # not no way: asked again, longer
        answer = {**answer, "result": dataclasses.replace(result, out_of_time=True)}
    return {**answer, "trace": [*(answer.get("trace") or ()), *({**row, "begins": True} for row in again.get("trace") or ())]}


# a way there takes under 1 s where there is one; at a clearance that lets the truck stand there and not come there the search went
# on for 50 s (2026-12-30)
HOME_NEAR_S, HOME_LAST_S = 4.0, 10.0
# a way is judged between its samples, half their spacing nearer than a stand is: 3 cm at the planner's 6. Home could be stood at and not
# come to in between
HOME_STEP_M = 0.02


def _home_by_a_wall(fn, payload: dict) -> dict:
    """The way home where home itself is refused: as it looks from near, a moment each at the planner's clearance and the
    permission's, and then as near to the wall as a mission may begin there (``_to_begin``) -- to what the grid marks alone: a
    pallet put down keeps the permission's. ``way``: found, with whether it is at the permission's clearance (``permit``), on
    the near grid (``near``), ends nearer than that (``ends_near``, ``last``: the search's own arguments); none: the usual tries,
    with all their time, and ``late``: the last one ran out of its own (``home_s``: what the asking plan has for it,
    ``HOME_LAST_S`` at least)."""
    from forklift_core.planning.other_pallets import sooner

    def until(kw, most_s, share=1.0):
        now = time.monotonic()
        end = sooner(kw.get("deadline"), now + most_s)
        return min(end, now + max(sooner(kw["deadline"], math.inf) - now, 0.0) * share) if kw.get("deadline") is not None else end

    alone = "permit_args" not in payload  # the planner's own clearance is the permission's: a narrow aisle's
    permit_args, permit_kw = (payload["args"], payload["kwargs"]) if alone else (payload["permit_args"], payload["permit_kwargs"])
    near = near_kwargs(permit_kw)
    tries = [] if near is None else [(payload["args"], near_kwargs(payload["kwargs"]) or payload["kwargs"], False)]
    if not alone:
        tries.append((permit_args, near or permit_kw, True))
    for args, kw, permit in tries:
        got = fn(*args, **{**kw, "deadline": until(kw, HOME_NEAR_S, 0.25)})  # most of a short time is the others'
        if got.success:
            return {"way": got, "permit": permit, "near": near is not None}
    travel, config, less = permit_kw.get("travel_config"), permit_args[-1], begins_less(payload)
    room = float((travel or config).clearance_m) - less
    if room <= 0.0:
        return {}
    config, travel = (None if c is None else dataclasses.replace(c, clearance_m=room, collision_step_m=HOME_STEP_M) for c in (config, travel))
    args, kw = (*permit_args[:-1], config), {**(near or permit_kw), "travel_config": travel, "known_more_m": less}
    got = fn(*args, **{**kw, "deadline": until(permit_kw, max(HOME_LAST_S, float(payload.get("home_s") or 0.0)), 0.5)})
    return {"way": got, "near": near is not None, "ends_near": True, "last": (args, kw)} if got.success else {"late": _out_of_time(got)}


def _leg_fn(pm, payload: dict):
    return {"transport": pm.plan_transport_leg, "return": pm.plan_return_leg,
            "approach": pm.plan_approach_leg}[payload["kind"]]  # 2026-12-18: the real approach's stop replan


def _run(name: str, payload: dict):
    from forklift_core.planning import pallet_mission as pm

    _test_death(name)

    if name == "plan_transport":
        return _to_begin(pm, payload, _mission(pm, payload))
    if name == "plan_approach":  # 10b-2: B's approach alone
        from forklift_core.planning import b_approach as ba
        from forklift_core.planning.path_compare import same_as_answer

        kwargs = dict(payload["kwargs"])
        permit = kwargs.pop("permit_clearance_m", 0.0)  # asked for after both grids had no way at the planner's own
        # both for after every search had no way (docs/plans/2026-12-27-too-close-read-first.md): back to where the camera has
        # the pallet, or, that read, a way of short turns
        half, turns = kwargs.pop("read_half_rad", None), float(kwargs.pop("turns_s", 0.0))
        if payload.get("short") is not None:  # a quarter of what is left in all: the short move's search comes after them
            left = max(payload["short"]["until"] - time.monotonic(), 0.0)
            turns = min(turns, left / 4 / len(ba.BACK_OFF_STRAIGHTS_M))
        trace = kwargs.get("trace")
        got, less = None, begins_less(payload)
        if payload.get("rejoin") is not None:
            # missed by a few cm: what is left of the way it had, before a whole new search (docs/plans/2026-12-31-rejoin-the-way.md)
            for more in ({}, *([{"permit_clearance_m": permit}] if permit > 0.0 else []),
                         *([{"permit_clearance_m": permit - less, "stop_clearance_m": permit}] if permit > less > 0.0 else [])):
                if time.monotonic() >= payload["rejoin"]["until"]:
                    break
                on = ba.plan_approach(*payload["args"], **{**kwargs, "on_way": payload["rejoin"]["way"], "budget_s": 0.0, "trace": [],
                                                           "deadline": payload["rejoin"]["until"], **more})
                if on.plan.success:
                    return {"result": on.plan, "trace": trace, "rejoined": True,
                            "b": {"straight_m": on.straight_m, "warnings": list(on.warnings), "d_now_m": on.d_now_m,
                                  **({} if on.other_gaps is None else {"other_gaps": dict(on.other_gaps)})}}
        if payload.get("least_first") and permit > less > 0.0:
            # asked again from the same spot: what the time ended before, last time, comes first
            got = ba.plan_approach(*payload["args"], **{**kwargs, "permit_clearance_m": permit - less, "stop_clearance_m": permit,
                                                        **({} if trace is None else {"trace": []})})
        # the very way it is held on is no answer: a wider way round is looked for as before (Codex 2026-12-31)
        if got is None or not got.plan.success or same_as_answer(got.plan.approach, payload.get("same_as")).get("same_path"):
            got = ba.plan_approach(*payload["args"], **kwargs)
        shut = {} if getattr(got, "shut", None) is None else {"shut": dict(got.shut)}
        if payload.get("tells") and shut:  # told at once; asked for again without ``tells``, for all that is tried below
            return {"result": got.plan, "trace": trace, "more": True, "b": {"straight_m": got.straight_m, **shut}}
        near = None if getattr(got.plan, "success", True) else near_kwargs(kwargs)
        near_from = None

        def late_(x) -> bool:  # its search ended with its time, not with no way
            return bool(getattr(x, "out_of_time", False)) or str(x.plan.status).endswith(":timeout")
        late, short_late = late_(got), bool(getattr(got, "short_late", False))
        tries = [] if near is None else [(near, True)]
        if permit > 0.0:
            tries += [({**k, "permit_clearance_m": permit}, n) for k, n in [(kwargs, False), *tries]]
        if kwargs.get("relook_m") is None and (half is not None or turns > 0.0):
            asks = [{"read_half_rad": half}] if half is not None else [
                {"turns_s": turns, "turns_straight_m": m} for m in ba.BACK_OFF_STRAIGHTS_M]
            # short turns stay by the truck: only on what is seen from near, at the permission's clearance
            tries += [({**k, **more}, n) for more in asks for k, n in ([(kwargs, False), *tries] if half is not None else [*tries][-1:] or [(kwargs, False)])]
        if less and permit > less:
            # no other way for a mission that is to begin (docs/plans/2026-12-29-leaves-a-wall.md); before the stop the
            # permission's own all the same: it would stand the truck short of it (Codex)
            tries += [({**k, "permit_clearance_m": permit - less, "stop_clearance_m": permit}, n)
                      for k, n in [(kwargs, False), *([] if near is None else [(near, True)])][-1:]]
        deadline = kwargs.get("deadline")

        def spent() -> bool:  # 3b-1 (Codex impl r2 P2-1): the near retry's time, and the asker's deadline passed, count too
            return isinstance(deadline, (int, float)) and time.monotonic() >= float(deadline)
        for ask, nearer in tries:
            if got.plan.success:
                break
            late = late or spent()
            if late and "permit_clearance_m" in ask and not {"read_half_rad", "turns_s"} & set(ask):
                continue  # out of time: asked again, longer, first
            if trace is not None:
                ask = {**ask, "trace": []}
            again = ba.plan_approach(*payload["args"], **ask)
            if "turns_s" in ask:  # their own time, which a longer search does not lengthen (Codex)
                deadline = None
            else:
                late, short_late = late or late_(again), short_late or bool(getattr(again, "short_late", False))
            if again.plan.success:
                near_from = got.plan.status if nearer else None
                got, trace = again, ask.get("trace")
        late = late or spent() or short_late
        same = same_as_answer(getattr(got.plan, "approach", None), payload.get("same_as")) if got.plan.success else {}
        ask_ = payload.get("short")
        if ask_ is not None and (not got.plan.success or same.get("same_path") or ask_["first"]):
            got, short = _short_approach(ba, payload, kwargs, permit, got)
            if short is not None:
                same, late = {"same_path": False, "short_move": list(short)}, False
        return {"result": got.plan, "trace": trace, **same, **({} if near_from is None else {"near_growth": near_from}),
                **({"short_looked": ask_["looked"]} if (ask_ or {}).get("from_any") and not got.plan.success else {}),
                # 3b-1: a B stop replan that ran out of its time round the other pallets is asked once more, longer
                **({"late": True} if late and not got.plan.success else {}),
                "b": {"straight_m": got.straight_m, "warnings": list(got.warnings), "d_now_m": got.d_now_m,
                      **({} if got.plan.success else shut),
                      # plan 2026-12-17: only with other pallets seen, so an answer without them is as before
                      **({} if getattr(got, "back_off", None) is None else {"back_off": dict(got.back_off)}),
                      **({} if got.other_gaps is None else {"other_gaps": dict(got.other_gaps)}),
                      **({} if not got.blocking_pallets else {"blocking_pallets": list(got.blocking_pallets)})}}
    if name == "leg_ahead":
        return _leg_ahead(payload)
    if name == "leg" and payload.get("again") is not None:
        got, told = _take_again(pm, payload)
        if got is None:
            got = _run("leg", {k: v for k, v in payload.items() if k != "again"})
        else:
            from forklift_core.planning.path_compare import same_as_answer

            way, confirmed = _confirmed(_leg_fn(pm, payload), payload, got["result"], "near_growth" in got)
            got = {**got, "result": way, **({} if confirmed is None else {"confirmed": confirmed}),
                   **same_as_answer(way, payload.get("same_as"))}
        return {**got, "again": told}
    if name == "leg" and payload.get("ahead") is not None:
        got, told = _take_ahead(pm, payload)
        if got is None:
            got = _run("leg", {k: v for k, v in payload.items() if k not in ("ahead", "ahead_answer")})
        else:  # planned before the truck could look this way
            way, confirmed = _confirmed(_leg_fn(pm, payload), payload, got["result"], "near_growth" in got)
            got = {**got, "result": way, **({} if confirmed is None else {"confirmed": confirmed})}
        return {**got, **told}
    if name == "leg":
        fn = _leg_fn(pm, payload)
        result = fn(*payload["args"], **payload["kwargs"])
        tight, first = False, result.status
        first_backoff, permit, permit_late = None, False, False
        home, home_asked = {}, payload["kind"] == "return" and begins_less(payload) > 0.0
        if home_asked and first == "invalid_goal":  # ahead of the usual tries: they may take all the time there is
            home = _home_by_a_wall(fn, payload)
            if "way" in home:
                result, permit = home["way"], home.get("permit", False)
        if "permit_args" in payload and _no_way(result):
            kw, until = dict(payload["permit_kwargs"]), payload.get("permit_until")
            if until is not None:
                now = time.monotonic()
                kw["deadline"] = min(kw.get("deadline", math.inf), now + max(until - now, 0.0) / 2)
            again = fn(*payload["permit_args"], **kw)
            permit_late = _out_of_time(again)
            if again.success:
                result, permit = again, True
        if not permit and result.status in payload.get("retry_on", ()):
            first_backoff = getattr(result, "start_backoff", None)
            result = fn(*payload["tight_args"], **payload["tight_kwargs"])
            tight = True
        if home_asked and not home and result.status in ("invalid_start", "invalid_goal"):  # it stands beside a wall as well
            home = _home_by_a_wall(fn, payload)
            if "way" in home:
                result, tight, permit = home["way"], False, home.get("permit", False)
        near_from, near_late, near_try = first if home.get("near") else None, False, None
        near = (near_kwargs(payload["kwargs"]) if not getattr(result, "success", True)
                and {first, result.status} & set(payload.get("near_on", NEAR_ON)) else None)
        if near is not None:  # a far wall grown for its range is in the way: once more as it looks from near
            again, near_tight = fn(*payload["args"], **near), False
            near_first, near_ladder = again.status, _ladder(again)
            near_late = _out_of_time(again)  # kept when the first answer stands: more time may help
            if "permit_args" in payload and _no_way(again):
                closer = fn(*payload["permit_args"], **(near_kwargs(payload["permit_kwargs"]) or payload["permit_kwargs"]))
                near_late = near_late or _out_of_time(closer)
                if closer.success:
                    again, permit = closer, True
            if again.status in payload.get("retry_on", ()):
                again = fn(*payload["tight_args"], **(near_kwargs(payload["tight_kwargs"]) or payload["tight_kwargs"]))
                near_tight, near_late = True, near_late or _out_of_time(again)
            if again.success:
                result, tight, near_from = again, near_tight, first
            else:  # mock day 30125: what each try ended with, the answer's own status kept (only where a near grid is)
                # ``late``: the near searches' own time ran out (the request's whole deadline is the answer's)
                near_try = {"far": first, "far_tight": result.status if tight else None, "near": near_first,
                            "near_tight": again.status if near_tight else None, "late": bool(near_late),
                            "ladder": near_ladder, **({"tight_ladder": _ladder(again)} if near_tight else {})}
        confirmed = None
        if getattr(result, "success", False) and not tight:  # none: not even the permission's clearance had a way
            result, confirmed = _confirmed(fn, {**payload, "round": home.get("last")}, result, near_from is not None)
        # the first try's return-start backoff, replaced by the tight retry (plan 2026-10-27-return-start R6): only when
        # there was one, so an answer without the backoff is as before
        from forklift_core.planning.path_compare import same_as_answer

        # plan 2026-12-17-standing-detour-second-try: no way by the job's own deadline -- whatever the status says
        until = payload["kwargs"].get("deadline")
        late = (near_late or permit_late or home.get("late") or isinstance(until, float) and time.monotonic() >= until) \
            and not getattr(result, "success", True)
        # 8.1 follow-up: a blocked replan's job carries the current path (``same_as``); others' answers are as before
        same, short = same_as_answer(result, payload.get("same_as")), None
        if payload.get("short") is not None:
            result, short = _short_first(pm, fn, payload, result, near_from is not None, bool(same.get("same_path")))
            if short is not None:
                same, late = {"same_path": False, "short_move": list(short)}, False
        moved = {}
        if payload.get("drop_moves") is not None and result.status in NEAR_ON:  # refused at the drop itself, not on the way
            from forklift_core.planning.placement_check import nearest_drop

            ask = payload.get("permit_args", payload["args"])
            kw = payload.get("permit_kwargs", payload["kwargs"])
            told, more = nearest_drop(*ask, so_far=payload["drop_moves"].get("so_far"), slice_s=DROP_SLICE_S, way_s=DROP_WAY_S,
                                      **(near_kwargs(kw) or kw))
            moved = {"drop_move": told} if more is None else {"drop_more": more}
        return {"result": result, "tight": tight, **moved, **({"permit_clearance": True} if permit else {}),
                **({} if confirmed is None else {"confirmed": confirmed}),
                **({} if near_from is None else {"near_growth": near_from}), **{k: True for k, q in (("ends_near", "ends_near"), ("home_late", "late")) if home.get(q)},
                **({} if near_try is None else {"near_try": near_try}),
                **({} if first_backoff is None else {"first_backoff": first_backoff}), **({"late": True} if late else {}),
                **same}
    if name == "placement_check":
        from forklift_core.planning.placement_check import judge

        os.setpriority(os.PRIO_PROCESS, 0, 10)
        return {"result": judge(**{**payload, "scene": _scene(payload["scene"])})}
    if name == "dock":  # real-time plan D9b: the delivery docking match
        from forklift_core.localization.scan_docking import dock

        started = time.monotonic()
        result = dock(*payload["args"], **payload["kwargs"])
        return {"result": result, "wall_s": time.monotonic() - started}
    if name == "observe_ladder":
        return _observe_ladder(pm, payload)
    if name == "loaded_delivery":  # persistent console plan D5 6c: a pallet already on the forks, to its destination
        started = time.monotonic()
        kwargs = dict(payload["kwargs"])
        trace = None
        if kwargs.get("return_start_backoff_m", 0.0) > 0.0 and kwargs.get("trace") is None:
            trace = kwargs["trace"] = []  # the return-start backoff's attempts, failed ones too (plan 2026-10-27 R6)
        result = pm.plan_loaded_delivery(*payload["args"], **kwargs)
        backoffs = [e["start_backoff"] for e in (trace or ())
                    if e.get("stage") == "return_home" and "start_backoff" in e]
        if result.success and pm.final_straight_prefix(result.transport, payload["keep_m"]) is None:
            # no delivery straight left to arm the docking on (arm_docking's own rule, Codex 6c round 2 P2-1)
            result = pm.MissionPlan(False, "transport:no_final_straight")
        return {"result": result, "wall_s": time.monotonic() - started,
                **({"return_backoffs": backoffs} if backoffs else {})}
    if name == "next_pick":  # CT-2 D2: the next pallet and destination from a snapshot (plan 2026-10-24-ct2-next-pick)
        from forklift_core.mission.next_pick import recommend

        started = time.monotonic()
        result = recommend(payload["snapshot"])
        return {"result": result, "wall_s": time.monotonic() - started}
    if name == "withdraw":  # transport plan PR-b 1: the withdraw from where the truck stands, checked
        result, evidence = pm.withdraw_from_stop(payload["start"], payload["length_m"], payload["obstacles"],
                                                 payload["footprint"], payload["bounds"], payload["clearance_m"],
                                                 payload.get("occupancy"), payload.get("pallet"),
                                                 others=payload.get("others"))
        return {"result": result, "evidence": evidence}
    if name == "echo":  # the tests' job
        if payload.get("sleep_s"):
            time.sleep(payload["sleep_s"])
        if payload.get("raise"):
            raise ValueError(payload["raise"])
        return {"result": payload.get("value")}
    raise ValueError(f"unknown job {name!r}")


def _observe_ladder(pm, payload: dict) -> dict:
    """The setup's ladder (run_transport, ``initial_candidates``), each candidate recorded with the keys of
    ``state["observation_candidates"]``; every candidate tried comes back, failed or not."""
    from forklift_core.planning.geometry import Pose2D

    started = time.monotonic()
    world = payload["world"]
    kwargs = dict(payload["grid_kwargs"])
    # One deadline for every call: the payload's whole-ladder one, else what the grid arguments carried (Codex P2:
    # grid_kwargs("observe") returns obstacle["deadline"] when one is set, so passing both raised a TypeError).
    deadline = payload.get("deadline") if payload.get("deadline") is not None else kwargs.get("deadline")
    kwargs["deadline"] = deadline
    start = world.start_rear
    candidates, result, selected, timed_out = [], None, None, False
    for extended in tuple(payload.get("ladders", (False, True))):  # a re-observation: the near ladder only
        for index, coordinates in enumerate(payload["waypoints"]):
            if deadline is not None and time.monotonic() >= deadline:
                determinism.timed_out("observe_ladder")
                timed_out = True
                break
            waypoint = Pose2D(*coordinates)
            plan = pm.plan_observation_leg(world, waypoint, payload["config"], geometry=payload["geometry"],
                                           pickup_bounds=payload["pickup_bounds"], extended=extended, **kwargs)
            candidates.append({"candidate_index": index, "pose": [waypoint.x_m, waypoint.y_m, waypoint.yaw_rad],
                               "success": plan.success, "status": plan.status,
                               "analytic_expansion_interval": plan.analytic_expansion_interval,
                               "search_attempts": [list(entry) for entry in plan.search_attempts],
                               "start_rear": [start.x_m, start.y_m, start.yaw_rad], "extended_ladder": extended})
            if plan.success:
                result, selected = plan, index
                break
        if result is not None or timed_out:
            break
    out = {"result": result, "selected": selected, "candidates": candidates, "timed_out": timed_out}
    if result is None and not timed_out and candidates and all(c["status"] == "invalid_start" for c in candidates):
        # Persistent console plan D13 item 6: how far straight back the start check passes -- the planner's own
        # check, built from this job's own frozen inputs, within the same deadline (Codex D13 rounds 1-2).
        free, clearance = pm.observation_start_checker(world, payload["config"], geometry=payload["geometry"],
                                                       pickup_bounds=payload["pickup_bounds"], **kwargs)
        out["advice"] = pm.backoff_advice(free, clearance, start, deadline=deadline)
    out["wall_s"] = time.monotonic() - started
    return out


def main(argv: list[str]) -> int:
    """The worker: a reader thread takes every request off the pipe at once (so the runner's writes never wait for
    a computation), the main thread computes them in order and writes the answers."""
    conn_in, conn_out = Connection(int(argv[0]), writable=False), Connection(int(argv[1]), readable=False)
    inbox: queue.Queue = queue.Queue()

    def read() -> None:
        while True:
            try:
                inbox.put(pickle.loads(conn_in.recv_bytes()))
            except (EOFError, OSError):
                inbox.put(None)
                return

    threading.Thread(target=read, name="plan-worker-read", daemon=True).start()
    determinism.configure_from_env()  # the parent's switch (worker_env)
    # Persistent console plan D11: the kernels the environment names (the live runner passes its own), compiled
    # before the first job -- a new interpreter would otherwise plan on the reference kernels, slower than the live
    # one and so judged differently against the candidates' wall-clock deadline.
    from forklift_core import kernels

    if kernels.mode() != "reference":
        kernels.warm_up()
    conn_out.send_bytes(pickle.dumps(("ready", os.getpid(), kernels.mode(), kernels.route_search())))
    while True:
        message = inbox.get()
        if message is None:
            return 0
        job_id, name, payload = message
        try:
            answer = (job_id, True, _run(name, payload))
            out = pickle.dumps(answer, protocol=pickle.HIGHEST_PROTOCOL)
        except Exception as exc:  # noqa: BLE001 -- the job's failure (or an unpicklable answer) goes back as text
            out = pickle.dumps((job_id, False, f"{type(exc).__name__}: {exc}\n{traceback.format_exc()}"))
        conn_out.send_bytes(out)


class _StampedDone(dict):
    """The finished answers, each with the ``time.monotonic`` it was stored at (the latency test's arrival)."""

    def __init__(self):
        super().__init__()
        self.arrived: dict[int, float] = {}

    def __setitem__(self, key, value):
        self.arrived[key] = time.monotonic()
        super().__setitem__(key, value)

    def setdefault(self, key, default=None):
        if key not in self:
            self[key] = default
        return self[key]

    def pop(self, key, *default):
        self.arrived.pop(key, None)
        return super().pop(key, *default)


class PlanWorker:
    """The runner's handle on the worker: one job computes at a time, later ones wait in order.

    One daemon I/O thread owns the pipes and the process: it writes the queued requests (the worker's reader takes
    them at once, so a write does not wait for a computation), reads whole answers, and restarts the worker when the
    job it is computing is discarded (so a new request does not wait behind it) or when it died. Jobs the old
    process had and nobody discarded are written again to the new one. (Codex real-time D8 implementation rounds
    5-6: two threads sharing the pipes raced on their lifetime.)"""

    def __init__(self, *, ready_timeout_s: float = 120.0, env: dict | None = None):
        self.ready_timeout_s = ready_timeout_s
        self.env = env
        self.kernels: str | None = None  # what the process said it runs (plan D11)
        self.route_search: str | None = None  # and what it checks a motion with (``kernels.route_search``)
        self.restarts = 0
        self._lock = threading.Lock()  # guards the bookkeeping below, never held across pipe or process work
        self._outbox: queue.Queue = queue.Queue()  # (job_id, bytes)
        self._blobs: dict[int, bytes] = {}  # every job not yet answered nor discarded, to write again after a restart
        self._done: _StampedDone = _StampedDone()  # each answer with its arrival time (latency test B)
        self._discarded: set[int] = set()
        self._sent: list[int] = []  # written to the current process, unanswered, in order
        self._restart = threading.Event()
        self._stopping = threading.Event()
        self._dead: str | None = None  # why there is no worker any more: every job from then on fails at once
        self._replacing = False  # a died process's replacement not ready yet (not alive meanwhile; 6a-2b round 2)
        self._next = 0
        self.proc: subprocess.Popen | None = None
        self._send = self._recv = None
        self._start_process()
        self._thread = threading.Thread(target=self._io, name="plan-worker-io", daemon=True)
        self._thread.start()

    # --- the control thread's side: none of these waits on the worker ---------------------------------------------
    @property
    def alive(self) -> bool:
        """The worker can still answer: no permanent failure recorded, its I/O thread running, not closed (the real
        run's readiness evidence, 6a-2b impl round 1 P1-2)."""
        with self._lock:
            dead = self._dead
        return (dead is None and not self._replacing and self._thread.is_alive()
                and not self._stopping.is_set())

    def submit(self, name: str, payload: dict) -> int:
        """Queue a job; its inputs are pickled now, so later changes to them do not reach the job."""
        with self._lock:
            self._next += 1
            job_id = self._next
        blob = pickle.dumps((job_id, name, payload), protocol=pickle.HIGHEST_PROTOCOL)
        with self._lock:
            if self._dead is not None:  # no worker to run it (Codex real-time D8 implementation round 7 P2)
                self._done[job_id] = (False, self._dead)
                return job_id
            self._blobs[job_id] = blob
        self._outbox.put(job_id)
        return job_id

    def arrival(self, job_id: int):
        """When the answer of ``job_id`` came in (``time.monotonic``), or None while it has not (latency test B,
        docs/plans/2026-11-11-latency-tolerance.md 2.4); reading it takes nothing."""
        with self._lock:
            return self._done.arrived.get(job_id)

    def poll(self, job_id: int):
        """None while the job runs (or waits); else ``(ok, value)`` -- the job's dict, or the failure text."""
        with self._lock:
            return self._done.pop(job_id, None)

    def discard(self, job_id: int) -> None:
        """Forget a job; if the worker is computing it, the I/O thread restarts the worker."""
        with self._lock:
            self._done.pop(job_id, None)
            self._blobs.pop(job_id, None)
            self._discarded.add(job_id)
            if self._sent and self._sent[0] == job_id:
                self._restart.set()

    def close(self) -> None:
        self._stopping.set()
        self._thread.join(timeout=self.ready_timeout_s + 15)
        self._stop_process()

    # --- the I/O thread only ---------------------------------------------------------------------------------------
    def _start_process(self) -> None:
        fds: list[int] = []
        try:
            to_child_r, to_child_w = os.pipe()
            fds += [to_child_r, to_child_w]
            from_child_r, from_child_w = os.pipe()
            fds += [from_child_r, from_child_w]
            with own_cores.elsewhere():  # off the control loop's cores
                proc = subprocess.Popen(
                    [sys.executable, "-m", "forklift_core.planning.plan_worker", str(to_child_r), str(from_child_w)],
                    pass_fds=(to_child_r, from_child_w), env=self.env, stdin=subprocess.DEVNULL)
        except Exception as exc:  # noqa: BLE001 -- no process: its pipes closed, the same failure as not ready
            for fd in fds:
                os.close(fd)
            raise WorkerFailure(f"plan worker could not start: {exc}") from exc
        os.close(to_child_r)
        os.close(from_child_w)
        self.proc = proc
        self._send, self._recv = Connection(to_child_w, readable=False), Connection(from_child_r, writable=False)
        deadline = time.monotonic() + self.ready_timeout_s
        while not wait([self._recv], timeout=0.1):
            if self._stopping.is_set() or time.monotonic() > deadline:
                self._stop_process()
                raise WorkerFailure("plan worker not ready")
        try:
            tag, _pid, *rest = pickle.loads(self._recv.recv_bytes())
            self.kernels, self.route_search = (*rest, None, None)[:2]
        except (OSError, EOFError) as exc:
            self._stop_process()
            raise WorkerFailure(f"plan worker gone before ready: {exc}") from exc
        if tag != "ready":
            self._stop_process()
            raise WorkerFailure(f"plan worker said {tag!r} first")

    def _stop_process(self) -> None:
        if self.proc is not None and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait(timeout=10)
        for conn in (self._send, self._recv):
            if conn is not None:
                conn.close()
        self._send = self._recv = None

    def _restart_process(self, died: str | None = None) -> None:
        """A new process; the jobs the old one had and nobody discarded are written to it again, first -- except,
        when it died (``died``), the one it was computing, which fails (it may be what killed it)."""
        with self._lock:
            again = [j for j in self._sent if j not in self._discarded]
            self._sent = []
            if died is not None and again:
                culprit = again.pop(0)
                self._blobs.pop(culprit, None)
                self._done[culprit] = (False, died)
        self._stop_process()
        if died is not None:
            self._replacing = True  # a death: not alive until the replacement says ready (a discard's restart is)
        try:
            self._start_process()
        except WorkerFailure as exc:
            with self._lock:
                self._dead = f"plan worker restart failed: {exc}"
                for job_id in again + list(self._blobs):
                    self._done.setdefault(job_id, (False, self._dead))
                self._blobs.clear()
            raise
        self._replacing = False
        self.restarts += 1
        for job_id in again:
            self._write(job_id)

    def _write(self, job_id: int) -> None:
        with self._lock:
            blob = self._blobs.get(job_id)
            if blob is None:  # discarded meanwhile
                return
            self._sent.append(job_id)
        self._send.send_bytes(blob)  # the worker's reader takes it at once

    def _io(self) -> None:
        try:
            while not self._stopping.is_set():
                if self._restart.is_set():
                    self._restart.clear()
                    self._restart_process()
                    continue
                try:
                    job_id = self._outbox.get_nowait()
                except queue.Empty:
                    job_id = None
                try:
                    if job_id is not None:
                        self._write(job_id)
                    if self._recv.poll(0.005 if job_id is None else 0):
                        got, ok, value = pickle.loads(self._recv.recv_bytes())
                        with self._lock:
                            if got in self._sent:
                                self._sent.remove(got)
                            self._blobs.pop(got, None)
                            if got not in self._discarded:
                                self._done[got] = (ok, value)
                    elif self.proc.poll() is not None:
                        raise EOFError("exited")
                except (OSError, EOFError):
                    if not self._stopping.is_set():
                        self._replacing = True  # not alive from the break on, before its reaping (round 3 P2-5)
                        code = self.proc.wait(timeout=10) if self.proc is not None else None
                        self._restart_process(died=f"plan worker exited with {code}")
        except Exception as exc:  # noqa: BLE001 -- whatever ended this thread, no job may wait for it any more
            with self._lock:
                if self._dead is None:
                    self._dead = f"plan worker I/O ended: {type(exc).__name__}: {exc}"
                for job_id in list(self._sent) + list(self._blobs):
                    self._done.setdefault(job_id, (False, self._dead))
                self._sent, self._blobs = [], {}
            return
        finally:
            if self._stopping.is_set() and self._send is not None:
                try:
                    self._send.send_bytes(pickle.dumps(None))
                except OSError:
                    pass


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
