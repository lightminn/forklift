"""Hall scene results for the preliminary C's survey seeds on the CPU (gyro plan v5 9.4 C-a; V-G2 2nd/3rd tries' way,
docs/plans/2026-10-21-gyro-heading-odometry.md 4.3): bay_planning_sweep.factory_scene with V-G2 2nd try's steering
SEED 0 run's arguments and the seed, on this snapshot's code. survey_tour.py plan reads the output.

    PYTHONPATH=src:tools python scenes.py BASE_RESULT OUT_DIR SEED...

BASE_RESULT: vg2b/steer_s0/epoch_1/run/result.json (restored from gdrive ws1-cleanup-20261022/live_vg2b.tar.zst). Its
repository paths (into the old snapshot vg2b_b5f3831, no longer on ws1) are read from this snapshot (run from its root).
The geometry is this snapshot's, not the old run's: the keys that differ from the old run are printed, not refused --
the survey report's tour_scene_matches (the run's scene hash against the tour file's) is the check (C0).
"""
import json
import sys
from dataclasses import asdict
from pathlib import Path

import bay_planning_sweep as B

base = json.loads(Path(sys.argv[1]).read_text())
out_dir = Path(sys.argv[2])
OLD = "/home/projects/forklift/snapshots/vg2b_b5f3831/"  # the old run's snapshot (gone): its repository files from here
a = {k: str(Path.cwd() / v[len(OLD):]) if isinstance(v, str) and v.startswith(OLD) else v
     for k, v in base["arguments"].items()}
print("arguments moved to this snapshot:", sorted(k for k, v in base["arguments"].items()
                                                  if isinstance(v, str) and v.startswith(OLD)))
assert not any(OLD in json.dumps(v) for v in a.values()), "an old snapshot path left in the arguments"
for S in map(int, sys.argv[3:]):
    job = {"seed": S, "pallet_geometry": a["pallet_geometry"], "forklift_urdf": a["forklift_urdf"],
           "reserve_m": a["insertion_reserve_m"], "alignment_straight_m": a["alignment_straight_m"],
           "delivery_straight_m": a["delivery_straight_m"], "withdrawal_m": a["withdrawal_m"],
           "obstacles": a["obstacles"], "factory_layout": a["factory_layout"], "min_top_m": a["min_obstacle_height_m"]}
    scenario, factory, geometry, removed = B.factory_scene(job)
    out = {"scenario": json.loads(json.dumps(asdict(scenario))), "geometry": json.loads(json.dumps(asdict(geometry))),
           "travel_planner_config": base["travel_planner_config"], "arguments": {**a, "seed": S},
           "scene_source": {"tool": "bay_planning_sweep.factory_scene", "base_result": "vg2b/steer_s0", "seed": S}}
    differ = sorted(k for k in set(out["geometry"]) | set(base["geometry"])
                    if out["geometry"].get(k) != base["geometry"].get(k))
    (out_dir / f"scene_s{S}.json").write_text(json.dumps(out))
    print(S, "ok", "geometry keys differing from the old run:", differ or "none", "removed", removed)
