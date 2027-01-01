"""What the map drive's client gets ready as it starts."""

import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]


def test_its_ways_are_searched_compiled():
    pytest.importorskip("numba")
    said = subprocess.run([sys.executable, "-c", "import goto_drive\nfrom forklift_core import kernels\n"
                           "kernels.prefer_fast()\ngoto_drive.get_ready(); print(kernels.route_search())"],
                          cwd=ROOT / "tools", capture_output=True, text=True, timeout=300,
                          env={**os.environ, "PYTHONPATH": str(ROOT / "src")})
    assert said.stdout.split() == ["compiled"], said.stderr[-2000:]
