"""What the depth camera sees of low boards on a bare floor, drawn: for perception/platform_map.py's tests and the scan's HIL."""
import math

import numpy as np

F, CX, CY, W, H, LENS_X = 388.8, 318.7, 238.6, 640, 480, 0.8
BOARD = [(0.0, 0.0, 0.9, 0.81), (0.655, 0.2, 0.41, 0.41)]  # 2026-12-29's: 0.81 m wide, 0.90 deep, its left half 0.41 more


def turned(x, y, w):
    return x * math.cos(w) - y * math.sin(w), x * math.sin(w) + y * math.cos(w)


def look(stand, boards, at, top=0.03, lens=0.33, seed=0, lens_x=LENS_X):
    """The points a truck at ``stand`` sees, from its own rear axle: ``boards`` (x, y, depth, width) in the platform's frame ``at``."""
    v, u = np.mgrid[:H:2, :W:2]
    ray = np.stack((np.ones(v.shape), -(u - CX) / F, -(v - CY) / F), -1)[v > CY + 20]
    r = np.random.default_rng(seed)
    c = (stand[0] + lens_x * math.cos(stand[2]), stand[1] + lens_x * math.sin(stand[2]))

    def inside(t):
        x, y = turned(ray[:, 0] * t, ray[:, 1] * t, stand[2])
        x, y = turned(x + c[0] - at[0], y + c[1] - at[1], -at[2])
        return np.any([(abs(x - b[0]) < b[2] / 2) & (abs(y - b[1]) < b[3] / 2) for b in boards], axis=0)

    floor, high = lens / -ray[:, 2], (lens - top) / -ray[:, 2]
    on = inside(high)
    t = np.where(on, high, floor)
    ok = (on | ~inside(floor)) & (t < 2.6)  # else its upright front is before the floor
    t = t + r.normal(0, 0.0015, t.shape) * t**2
    return (ray * t[:, None] + (lens_x, 0.0, lens))[ok]


def stand(at, way_deg, dist):
    """A truck whose lens is ``dist`` before the middle of the platform, looking at it along ``way_deg`` of its frame."""
    w = at[2] + math.radians(way_deg)
    return at[0] - (dist + LENS_X) * math.cos(w), at[1] - (dist + LENS_X) * math.sin(w), w
