"""tools/insert_depth_bench.py (docs/plans/2026-12-11-jetson-compute-cost.md 2.1): the insert-depth check timed on a
recorded scan pair, the search path and every draw's result written."""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TOOL = ROOT / "tools/insert_depth_bench.py"
FIX = ROOT / "tests/fixtures/insert_depth/b2a_s3_s40.npz"


def bench(tmp_path, *extra):
    out = tmp_path / "bench.json"
    p = subprocess.run([sys.executable, str(TOOL), str(FIX), "--draws", "2", "--json", str(out), *extra],
                       capture_output=True, text=True, cwd=ROOT, timeout=300)
    return p, (json.loads(out.read_text()) if out.exists() else None)


def test_the_draws_are_timed_and_match_the_fixtures_reference(tmp_path):
    p, r = bench(tmp_path)
    assert p.returncode == 0, p.stdout + p.stderr
    assert r["search"] == "tree" and r["scipy"]["version"]
    assert len(r["draws"]) == 2 and r["first_call_wall_s"] > 0
    for d in r["draws"]:
        assert {"seed", "verdict", "reason", "matched_m", "wall_s", "cpu_s", "time_limited", "differs"} <= set(d)
        assert d["differs"] is False
    assert r["time_limit_s"] == 15.0 and r["fixture_sha256"]


def test_without_scipy_the_compiled_search_gives_the_references_draws(tmp_path):
    p, r = bench(tmp_path, "--block-scipy")
    assert p.returncode == 0, p.stdout + p.stderr
    assert r["search"] == "numba" and r["scipy"]["version"] is None and r["scipy"]["error"]
    assert [d["differs"] for d in r["draws"]] == [False, False]


def test_without_numba_either_it_says_brute_force(tmp_path):
    p, r = bench(tmp_path, "--block-scipy", "--block-numba", "--draws", "1")
    assert p.returncode == 0, p.stdout + p.stderr
    assert r["search"] == "brute" and r["scipy"]["version"] is None and r["scipy"]["error"]


def test_a_time_limited_draw_is_a_result(tmp_path):
    p, r = bench(tmp_path, "--draws", "1", "--time-limit-s", "0.0")
    assert p.returncode == 0, p.stdout + p.stderr
    assert r["draws"][0]["time_limited"] is True and r["draws"][0]["reason"] == "time_limit"
