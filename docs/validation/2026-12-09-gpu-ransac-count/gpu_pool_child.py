"""The read-pool children's read target for ``gpu_table.py pool``: ``bundled_decision.read_frame`` as the pool's own
default, plus one JSON line per read in ``$GPU_TABLE_STATS/<pid>.jsonl`` -- the read's time, the GPU counter's totals
of that read and its status (the children's counters are not the parent's)."""
import json
import os
import time


def read(scene, *a, **k):
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import ransac_gpu as rg

    before = dict(rg.STATS)
    t = time.perf_counter()
    out = bd.read_frame(scene, *a, **k)
    line = {"pid": os.getpid(), "s": time.perf_counter() - t, "gpu": {x: rg.STATS[x] - before[x] for x in rg.STATS},
            "status": rg.status(), "stage": k.get("stage")}
    with open(os.path.join(os.environ["GPU_TABLE_STATS"], f"{os.getpid()}.jsonl"), "a") as f:
        f.write(json.dumps(line) + "\n")
    return out
