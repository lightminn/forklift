"""Hardware-day review item 10 (2026-12-08): the operating CLI and the SLAM bridge start numpy with one BLAS thread
(docs/plans/2026-12-07-read-frame-speed.md 8.1) -- the environment each tool holds when numpy is first imported."""

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
VARS = ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS")
PROBE = """
import importlib.abc, json, os, sys
seen = {}
class Hook(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path=None, target=None):
        if name == "numpy" and not seen:
            seen.update({v: os.environ.get(v) for v in %r})
        return None
sys.meta_path.insert(0, Hook())
sys.path.insert(0, %r)
import %s
print(json.dumps(seen))
"""


@pytest.mark.parametrize("tool", ["real_autonomy", "real_slam_bridge"])
def test_numpy_starts_with_one_blas_thread(tool):
    env = {k: v for k, v in os.environ.items() if k not in VARS}
    env["OPENBLAS_NUM_THREADS"] = "24"  # an inherited value (the 2026-11-11 rv4 finding) is overridden too
    out = subprocess.run([sys.executable, "-c", PROBE % (VARS, str(REPO / "tools"), tool)], env=env, cwd=REPO,
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stderr[-2000:]
    seen = json.loads(out.stdout.strip().splitlines()[-1])
    assert seen == {v: "1" for v in VARS}, seen
