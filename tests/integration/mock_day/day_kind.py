"""TEST ONLY: the mock world's pallet kind for a day folder, from the pallet size its registration wrote
(deploy/slurm/mock_day.sbatch: 0.6 x 0.8 m by default, 0.295 x 0.455 m with MOCK_KIND=bundled). Prints the MOCK_KIND
value ("bundled" or nothing); a size that is neither, or no registration, exits 2. mock_ops.sbatch runs the world and the
judgement with it, so the pallet they simulate is the one the planner was given (2026-12-19: a day registered bundled
run without it judged a 0.6 x 0.8 m pallet the planner never knew).
usage: day_kind.py BUNDLE_ROOT"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import yaml

KINDS = {(0.6, 0.8): "", (0.295, 0.455): "bundled"}


def day_kind(bundle_root: Path) -> str:
    site = json.loads((Path(bundle_root) / "current_site.json").read_text())
    pallet = (yaml.safe_load(Path(site["s10a"]).read_text()) or {}).get("pallet") or {}
    size = (round(float(pallet["depth_m"]), 3), round(float(pallet["width_m"]), 3))
    if size not in KINDS:
        raise ValueError(f"a registered pallet of {size[0]} x {size[1]} m is no mock world's")
    return KINDS[size]


def main() -> int:
    try:
        print(day_kind(Path(sys.argv[1])))
    except (OSError, KeyError, TypeError, ValueError) as e:
        print(f"no pallet kind for {sys.argv[1]}: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
