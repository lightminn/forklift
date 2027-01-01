"""What the map drive's client gets ready as it starts."""

import os
import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))

ROOT = Path(__file__).resolve().parents[3]


def test_its_ways_are_searched_compiled():
    pytest.importorskip("numba")
    said = subprocess.run([sys.executable, "-c", "import goto_drive\nfrom forklift_core import kernels\n"
                           "kernels.prefer_fast()\ngoto_drive.get_ready(); print(kernels.route_search())"],
                          cwd=ROOT / "tools", capture_output=True, text=True, timeout=300,
                          env={**{k: v for k, v in os.environ.items() if k not in ("FORKLIFT_KERNELS", "NUMBA_DISABLE_JIT")},
                               "PYTHONPATH": str(ROOT / "src")})
    assert said.stdout.split() == ["compiled"], said.stderr[-2000:]


def test_a_search_through_with_its_nodes_is_not_a_no(monkeypatch):
    """Ended by its 8 s until the searches were compiled, it was looked for again with the pallet on the forks; "no_path" ends the round."""
    import goto_drive

    from forklift_core.planning import hybrid_astar

    for status, told in (("expansion_limit", "timeout"), ("timeout", "timeout"), ("no_path", "no_path"), ("invalid_goal", "invalid_goal")):
        monkeypatch.setattr(hybrid_astar, "plan_hybrid_astar", lambda *a, status=status, **kw: hybrid_astar._failure(status))
        assert goto_drive.way_search({})().status == told
