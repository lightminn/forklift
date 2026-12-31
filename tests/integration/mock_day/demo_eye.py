"""TEST ONLY: the mock demo's camera (deploy/slurm/mock_demo.sbatch): test_pallet_go_map_hil.py's Eye, its own process, on the
world's true pose and the pallet where the world has it -- put down, on the forks, set down (OUT/events.jsonl).

    python demo_eye.py OUT LOOKS"""

from __future__ import annotations

import json
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for p in ("src", "tools", "tools/hwday", "tests/integration", "tests/integration/mock_day"):
    sys.path.insert(0, str(REPO / p))

from test_pallet_go_map_hil import Eye  # noqa: E402
from world import HALF_DEPTH, TRUTH  # noqa: E402


class Truth:
    def __init__(self, out: Path) -> None:
        self.fd = os.open(out / "truth_now", os.O_RDONLY)

    def now(self):
        return TRUTH.unpack(os.pread(self.fd, TRUTH.size, 0))[1:4]

    def forks(self):
        return TRUTH.unpack(os.pread(self.fd, TRUTH.size, 0))[5]


def face(pallet):
    x, y, w = pallet
    return x - HALF_DEPTH * math.cos(w), y - HALF_DEPTH * math.sin(w), w


def main() -> None:
    out, looks = Path(sys.argv[1]), Path(sys.argv[2])
    looks.mkdir(parents=True, exist_ok=True)
    truth = Truth(out)
    eye = Eye(looks, truth, None, near=(0.0, 0.0, 0.0), noise=1.0, drawn=False, seed=int(os.environ.get("MOCK_SEED", "0")))
    eye.forks = truth.forks  # over a platform they are measured
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *_: eye.ends.set())

    def follow():
        with open(out / "events.jsonl") as f:
            while not eye.ends.is_set():
                if not (line := f.readline()):
                    time.sleep(0.02)
                    continue
                e = json.loads(line)
                if e["event"] in ("put", "lowered"):
                    eye.place(face(e["pallet"]))
                elif e["event"] == "lifted" and e["taken"]:
                    eye.place(None)
    threading.Thread(target=follow, daemon=True).start()
    eye.loop()
    print(json.dumps({"looks": eye.asked, "worst_room_m": eye.worst}))


if __name__ == "__main__":
    main()
