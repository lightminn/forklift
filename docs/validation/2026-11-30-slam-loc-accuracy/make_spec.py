#!/usr/bin/env python3
"""The summary input of the N + O batch (tools/slam_loc_accuracy.py summary SPEC): one entry per run of the list, with
its epoch run folder, the bundle's status for it (the last result line of any of the bundle folders; "missing" when
none has one) and, for O, its boxes file.

    python make_spec.py RUNS_NO.jsonl BOXES_DIR BUNDLE_DIR [BUNDLE_DIR ...] > SPEC.json
"""

import json
import sys
from pathlib import Path


def main(argv) -> None:
    runs, boxes = Path(argv[0]), Path(argv[1])
    status = {}
    for folder in argv[2:]:
        path = Path(folder) / "results.jsonl"
        if path.exists():
            for line in path.read_text().splitlines():
                if line.strip():
                    r = json.loads(line)
                    status[r["name"]] = r.get("status")  # the last line wins (a retry follows its first try)
    sessions = []
    for line in runs.read_text().splitlines():
        row = json.loads(line)
        arm, rest = row["name"].split("_", 1)
        scene, seed = rest.rsplit("_s", 1)
        out = row["argv"][-1]
        entry = {"arm": arm, "scene": scene, "seed": int(seed), "run": f"{out}/live/epoch_1/run",
                 "status": status.get(row["name"], "missing")}
        if arm == "O":
            entry["boxes"] = str(boxes / f"boxes_{scene}.json")
        sessions.append(entry)
    print(json.dumps({"sessions": sessions}, indent=1))


if __name__ == "__main__":
    main(sys.argv[1:])
