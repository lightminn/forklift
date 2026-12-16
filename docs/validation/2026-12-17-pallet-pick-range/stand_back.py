"""How far B's stand moves back when the approach keeps clear of a hull over a search range (plan 2026-12-17, 1).

Run from the repository root with PYTHONPATH=src. Geometry of ``dls08_measured``, the real stop model's numbers
(latency 0.35 s, 0.3 m/s2, margin 0.05 m) at the B cap plus the possible-motion slack; a calculation, not a drive.
"""
import math
from pathlib import Path

import yaml

from forklift_core.live import real_run as rr
from forklift_core.planning import b_approach as ba
from forklift_core.planning.geometry import Pose2D

BOUNDS = yaml.safe_load(Path("config/real/recognition_bundled.yaml").read_text())["b_bounds"]
URDF = next(Path("sim/models/dls08_measured").rglob("*.urdf"))
DEPTH, WIDTH = 0.295, 0.455  # the bundled pallet
CAMERA_X, STOP = 0.619, 0.80  # the lens ahead of the axle; C's stop, lens to face
HULLS = ((0.12, 15), (0.15, 15), (0.30, 30), (0.50, 30), (0.50, 45), (0.60, 45))


def main():
    g = rr.mission_geometry(URDF, DEPTH, WIDTH)
    _, rear, _ = rr.chassis_reference(URDF)
    lens_to_tip = g.axle_to_fork_tip_m - CAMERA_X - rear
    along, lateral = ba.b_clearance(BOUNDS, axle_to_fork_tip_m=g.axle_to_fork_tip_m)
    reach = ba.sweep_reach(g.unloaded_footprint, speed_mps=0.12, latency_s=0.35, decel_mps2=0.3, margin_m=0.05,
                           kappa_max_inv_m=1.0)
    need = max(BOUNDS["stop_error_m"] + 0.05, reach + 0.005)

    def stop(half_m, half_deg, off=(0.0, 0.0, 0.0)):
        hull = ba.range_rectangle((0.0, 0.0, 0.0), half_m, half_deg, DEPTH, WIDTH, grow_m=along,
                                  grow_lateral_m=lateral)
        back = g.axle_to_fork_tip_m + DEPTH / 2 + STOP - lens_to_tip
        x, y, yaw = off
        moved = 0.0
        for _ in range(12):
            at = Pose2D(x - (back + moved) * math.cos(yaw), y - (back + moved) * math.sin(yaw), yaw)
            short = need - ba.fork_clearance(at, g.unloaded_footprint, hull)
            if short <= 1e-6:
                break
            moved += short
        return STOP + moved

    print(f"clearance needed {need:.3f} m; lens-to-face stop (m): pallet read at the hull's centre / at its worst corner")
    for m, deg in HULLS:
        corners = [stop(m, deg, (a * m, b * m, math.radians(c * deg)))
                   for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)]
        print(f"  +-{m:.2f} m +-{deg:2d} deg: {stop(m, deg):.2f} / {max(corners):.2f}")


if __name__ == "__main__":
    main()
