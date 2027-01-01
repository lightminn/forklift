"""How long the map drive's and the look round's searches for a way take on this computer, each made ready as its program
makes it ready, and whether the compiled search finds the very way the Python one does. It opens no camera, no board and no
bridge: the truck stands.

    PYTHONPATH=src:. .venv/bin/python tools/hwday/way_search_time.py
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

from forklift_core import kernels  # noqa: E402
from forklift_core.planning.geometry import Bounds, Footprint, Pose2D, Rectangle  # noqa: E402
from forklift_core.planning.grid_collision import rasterize  # noqa: E402
from forklift_core.survey import goto as G  # noqa: E402

EMPTY, LOADED = Footprint(1.29, 0.17, 0.36), Footprint(1.42, 0.17, 0.36)  # m from the rear axle
ROOMS = (6, 20, 26, 13)  # ways of 12-15 m found after 300 to 2800 nodes
Q_MAX_DEG = 30.0  # goto_drive.py --q-max-deg


def planner_of():
    from forklift_core.plant import steer_link
    from forklift_core.plant.real_vehicle import load_real_vehicle

    real = ROOT / "config" / "real"
    wheelbase_m = float(load_real_vehicle(real / "vehicle.yaml").steering.wheelbase_m)
    return G.goto_planner(steer_link.load(real / "steer_link.yaml"), math.radians(Q_MAX_DEG), wheelbase_m=wheelbase_m)[0]


def asked_of(seed: int, planner):
    """A room with a wall across it, a door in that and boxes about, the start on one side and the goal on the other."""
    g = np.random.default_rng(seed)
    length, width = g.uniform(8.0, 13.0), g.uniform(5.0, 8.0)
    bounds = Bounds(-1.5, length - 1.5, -width / 2, width / 2)
    wall, door = g.uniform(3.0, length - 5.0), g.uniform(-width / 2 + 1.0, width / 2 - 1.0)
    half = g.uniform(0.6, 1.1)
    things = [Rectangle(wall, (bounds.y_min_m + door - half) / 2, 0.1, max(door - half - bounds.y_min_m, 0.05), 0.0),
              Rectangle(wall, (bounds.y_max_m + door + half) / 2, 0.1, max(bounds.y_max_m - door - half, 0.05), 0.0)]
    for _ in range(int(g.integers(2, 7))):
        things.append(Rectangle(g.uniform(1.8, length - 2.0), g.uniform(-width / 2, width / 2), *g.uniform(0.2, 0.9, 2), g.uniform(-3.1, 3.1)))
    goal = Pose2D(g.uniform(wall + 1.2, length - 2.7), g.uniform(-width / 2 + 0.9, width / 2 - 0.9), g.uniform(-3.1, 3.1))
    return (Pose2D(0.0, 0.0, 0.0), goal, [], LOADED if seed % 3 == 2 else EMPTY, bounds, planner), rasterize(things, bounds, 0.05)


def searched(asked, grid):
    """(the search's answer, s); no time limit, so that it ends the same wherever it runs."""
    import goto_drive

    begun = time.monotonic()
    got = goto_drive.way_search({})(*asked, occupancy=grid)
    return got, time.monotonic() - begun


def same(a, b) -> bool:
    return (a.status, a.expanded_nodes) == (b.status, b.expanded_nodes) and np.array_equal(a.poses, b.poses) and np.array_equal(a.directions, b.directions)


def timed(rooms, planner) -> tuple[str, list]:
    asks = [asked_of(k, planner) for k in rooms]
    return kernels.route_search(), [searched(*a) for a in (*asks[:1], *asks)]


class Asked:
    """What the look round's own process is asked here in place of a decision (decide_apart)."""

    def __init__(self):
        self.events = []

    def decide(self, rooms, planner):
        return timed(rooms, planner)


def told(name, ready_s, how, got) -> None:
    print(f"{name}: {'빠른 길 찾기' if how == 'compiled' else '느린 길 찾기(python)'}, 준비 {ready_s:.1f} s, 첫 찾기 {got[0][1]:.2f} s, 그다음 "
          + ", ".join(f"{s:.2f}" for _, s in got[1:]) + " s", flush=True)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--rooms", type=int, nargs="+", default=ROOMS)
    a = p.parse_args(argv)
    import goto_drive
    from forklift_core.survey.decide_apart import DecideApart

    rooms, planner = a.rooms, planner_of()
    begun = time.monotonic()
    apart = DecideApart()
    try:
        apart.decide(Asked(), (), planner)  # its first answer comes once it is ready
        ready = time.monotonic() - begun
        how, got = apart.decide(Asked(), rooms, planner)
    finally:
        apart.close()
    told("자동 지도", ready, how, got)
    kernels.prefer_fast()
    begun = time.monotonic()
    goto_drive.get_ready()
    ready = time.monotonic() - begun
    how, fast = timed(rooms, planner)
    told("지도 이동", ready, how, fast)
    kernels.set_mode("reference")
    _, slow = timed(rooms, planner)
    told("견줄 것", 0.0, "python", slow)
    alike = all(same(x[0], y[0]) and same(x[0], z[0]) for x, y, z in zip(fast, slow, got, strict=True))
    print("길 같음" if alike else "길 다름! 이 출력을 그대로 남기세요", flush=True)
    return 0 if alike else 1


if __name__ == "__main__":
    sys.exit(main())
