"""The registration's tour table (docs/plans/2026-12-03-gyro-c-prelim.md 5) from tours.sbatch's outputs.

    python tour_table.py TOURS_DIR SEED...
"""
import hashlib
import json
import sys
from pathlib import Path

T = Path(sys.argv[1])
print("| SEED | 장면 해시 | 순회 파일 sha256 | 길이 | waypoint | 전환점 / 후진 | 판정 칸 | 계획 경로의 가장 먼 칸 | F2 |")
print("|---|---|---|---|---|---|---|---|---|")
for s in sys.argv[2:]:
    rep = json.loads((T / f"tour_s{s}.stdout").read_text().strip().splitlines()[-1])
    sha = hashlib.sha256((T / f"tour_s{s}.npz").read_bytes()).hexdigest()
    m = rep["judged_margin"]
    print(f"| {s} | `{rep['scenario_sha256'][:8]}…` | `{sha[:8]}…` | {rep['length_m']:.1f} m | {rep['waypoints']} | "
          f"{rep['cusps']} / {rep['reverse_m']:.1f} m | {m['cells']} | {m['farthest_m']:.4f} m | "
          f"{'ok' if rep['status'] == 'success' and m['ok'] and m['uncovered'] == 0 else 'NOT READY'} |")
