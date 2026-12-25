"""How long the real run's mission plan takes on this computer: the planner at the steering range's end alone, and with
the try 0.02 rad inside it first on every leg, as the run does (real_run.planning_settings). An empty 8 x 5 m zone, the
bundled pallet; an easy place, and one near the zone's edge whose carry is searched twice (``searched_twice``: the first
try finds no way, the range's end is searched after it; a laptop's 29 s). A measurement only: no pass or fail -- these
plans have no time limit of their own (docs/plans/2026-12-18-stop-replans-by-place.md). ``close``: the pallet's front
25 cm before the fork tips, as the run's own plan job answers it -- its first plan backs up inside the lead and the
approach is planned once more (tests/integration/test_real_run_operating_bundle2.py).

    python tools/hwday/plan_time_bench.py [--json OUT] [--places easy,edge,close]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from forklift_core import kernels  # noqa: E402
from forklift_core.live import real_run as rr  # noqa: E402
from forklift_core.mission.core import MissionCore  # noqa: E402
from forklift_core.planning import placement_check as pc, plan_worker  # noqa: E402
from forklift_core.planning.geometry import Bounds, Pose2D  # noqa: E402
from forklift_core.planning.grid_collision import OccupancyGrid  # noqa: E402
from forklift_core.planning.pallet_mission import (  # noqa: E402
    PalletSite,
    TransportScenario,
    make_transport_planner_config,
    margin_record,
)
from forklift_core.plant.real_vehicle import chassis_model_path, load_real_vehicle  # noqa: E402

DEPTH_M, WIDTH_M = 0.295, 0.455
BOUNDS = Bounds(-1.0, 7.0, -2.5, 2.5)
# that test's zone and pallet: its carry is searched four times before a way is found, a laptop's 29 s
CLOSE_BOUNDS, CLOSE_TEST_M = Bounds(-1.5, 6.0, -2.5, 2.5), (0.6, 0.4)
DOWN = -math.pi / 2
PLACES = {"easy": ((3.6, 0.0, 0.0), (4.0, -1.5, DOWN)),
          "edge": ((5.4, -1.7, 0.0), (4.0, -1.5, DOWN)),
          # its pallet stands by its size: the front CLOSE_FRONT_M before the tips. The heading as the site file gives it:
          # at -pi/2 itself, 4e-6 rad off, the carry is found two searches earlier
          "close": (None, (4.0, -1.5, -1.5708))}
CLOSE_FRONT_M = 0.25


def plan(pallet, drop, geometry, occupancy, cap, margin):
    config = make_transport_planner_config(curvature_limit_inv_m=cap, **({} if margin is None else {"margin_ratio": margin}))
    begun = time.monotonic()
    _, got = pc.check_route(pallet, drop, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), geometry=geometry, bounds=BOUNDS,
                            occupancy=occupancy, planner=config)
    wall = time.monotonic() - begun
    legs = {n: margin_record(getattr(got, n)) for n in ("approach", "transport", "return_home")
            if getattr(got, n, None) is not None}
    return {"s": round(wall, 2), "found": bool(got.success), "why": str(got.status),
            "first_try_s": round(sum((v.get("margin_attempt") or {}).get("wall_s", 0.0) for v in legs.values()), 2),
            "kept": {n: v.get("path_source") for n, v in legs.items() if v},
            "searched_twice": sorted(n for n, v in legs.items() if v and not v["margin_attempt"]["adopted"])}


def empty_grid(bounds):
    shape = (round((bounds.x_max_m - bounds.x_min_m) / 0.05), round((bounds.y_max_m - bounds.y_min_m) / 0.05))
    return OccupancyGrid(bounds.x_min_m, bounds.y_min_m, 0.05, np.zeros(shape, bool))


def close(drop, geometry, cap, margin):
    """The run's plan job for a start this close: ``plan_transport`` and, inside the lead, the approach once more."""
    pallet = (geometry.axle_to_fork_tip_m + CLOSE_FRONT_M + geometry.pallet_depth_m / 2, 0.0, 0.0)
    start, lead = Pose2D(0.0, 0.0, 0.0), geometry.alignment_straight_m + MissionCore.KNOWN_FRAME_LEAD_M
    world = TransportScenario(0, start, PalletSite(*pallet), PalletSite(*drop), (), CLOSE_BOUNDS)
    config = make_transport_planner_config(curvature_limit_inv_m=cap, margin_ratio=margin)
    begun = time.monotonic()
    got = plan_worker._run("plan_transport", {  # noqa: SLF001 -- the worker's own job, in this process
        "args": (world, config), "kwargs": {"geometry": geometry, "return_to": start, "occupancy": empty_grid(CLOSE_BOUNDS),
                                       "trace": []},
        "lead_retry": {"lead_m": lead, "straight_m": lead + MissionCore.LEAD_RETRY_MARGIN_M}})
    return {"s": round(time.monotonic() - begun, 2), "found": bool(got["result"].success),
            "why": str(got["result"].status), "approach_again": got.get("lead_retry", {}).get("taken")}


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--json", type=Path)
    p.add_argument("--places", default="easy,edge")
    a = p.parse_args(argv)
    before = kernels.mode()
    kernels.prefer_fast()  # as the operating run searches (FORKLIFT_KERNELS names another)
    kernels.warm_up()
    try:
        return bench(a, {"route_search": kernels.route_search()})
    finally:
        kernels.set_mode(before)


def bench(a, how: dict) -> int:
    vehicle_yaml = ROOT / "config" / "real" / "vehicle.yaml"
    vehicle = load_real_vehicle(vehicle_yaml)
    geometry = rr.mission_geometry(chassis_model_path(vehicle_yaml).parent / "forklift.urdf", DEPTH_M, WIDTH_M)
    low, high = vehicle.auto_command_curvature_range
    cap = min(-float(low), float(high))
    empty = empty_grid(BOUNDS)
    share, rows = rr.planning_margin_ratio(vehicle.steering, cap), []
    for name in a.places.split(","):
        if name == "close":
            for size in ((DEPTH_M, WIDTH_M), CLOSE_TEST_M):
                sized = rr.mission_geometry(chassis_model_path(vehicle_yaml).parent / "forklift.urdf", *size)
                rows.append({"place": name, "pallet_m": size, "margin_ratio": share, **close(PLACES[name][1], sized, cap, share), **how})
                print(json.dumps(rows[-1]), flush=True)
            continue
        for margin in (None, share):  # no room; the run's own
            rows.append({"place": name, "margin_ratio": margin, **plan(*PLACES[name], geometry, empty, cap, margin), **how})
            print(json.dumps(rows[-1]), flush=True)
    if a.json:
        a.json.write_text(json.dumps({"cap_inv_m": cap, "rows": rows}, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
