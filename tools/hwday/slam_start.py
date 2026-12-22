#!/usr/bin/env python3
"""When SLAM came up in an operating run (seconds from the node's start), from the bridges' events.json under a folder.

    python3 tools/hwday/slam_start.py RUN_FOLDER
"""

import json
import sys
from pathlib import Path


def main(folder) -> int:
    found = sorted(Path(folder).rglob("slam/bridge/events.json"))
    if not found:
        print("SLAM start: no SLAM bridge record")
    for path in found:
        d = json.loads(path.read_text())
        at = [f"#{e.get('k')} {e.get('transition') or e['event']} "
              + (f"{e['t_s']} s" if "t_s" in e else "") + ("" if e.get("ok", True) else f" FAILED {e.get('text')}")
              for e in d.get("events", ()) if e.get("event") in ("node_up", "lifecycle", "ready")]
        print("SLAM start:", ", ".join(at) or "nothing came up", *(f"failed: {f.get('why')}" for f in d.get("failures", ())))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
