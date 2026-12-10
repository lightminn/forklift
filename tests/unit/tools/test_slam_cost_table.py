"""tools/slam_cost_table.py (docs/plans/2026-12-11-jetson-compute-cost.md 2.2): the replays' keyframe cost, whether
they processed the same scans, and the ratios against a reference."""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TOOL = ROOT / "tools/slam_cost_table.py"


def replay(d: Path, window: str, walls, ids=None):
    d.mkdir()
    ids = list(range(len(walls))) if ids is None else ids
    with (d / "drive.jsonl").open("w") as fh:
        for k, (i, w) in enumerate(zip(ids, walls)):
            fh.write(json.dumps({"scan_id": i, "slam_wall_s": w}) + "\n")
            fh.write(json.dumps({"scan_id": 1000 + k, "slam_wall_s": None}) + "\n")  # a skipped scan
    (d / "summary.json").write_text(json.dumps({"cost": {"keyframes": len(walls), "max_s": max(walls),
                                                         "unit_mean_s": [sum(walls) / len(walls)],
                                                         "last_tenth_mean_s": walls[-1]}}))
    (d / "env.txt").write_text(f"job=1 run=x sets=[{'correlation_search_space_dimension=0.8' if window == '0.8' else ''}]"
                               " sparse_min_returns=150 args=[]\n")
    return d


def table(*args):
    p = subprocess.run([sys.executable, str(TOOL), *map(str, args)], capture_output=True, text=True, cwd=ROOT)
    return p


def test_the_windows_and_the_same_scans(tmp_path):
    a = replay(tmp_path / "r1", "0.5", [0.03, 0.04])
    b = replay(tmp_path / "r2", "0.8", [0.06, 0.08])
    out = tmp_path / "t.json"
    p = table(a, b, "--json", out)
    assert p.returncode == 0, p.stdout + p.stderr
    r = json.loads(out.read_text())
    assert [x["window"] for x in r["replays"]] == ["0.5", "0.8"]
    assert r["same_scans"] is True and r["by_window"]["0.8"]["mean_s"] == 0.07
    assert r["ratio_08_over_05"]["mean"] == 0.07 / 0.035


def test_different_scans_are_said(tmp_path):
    a = replay(tmp_path / "r1", "0.5", [0.03, 0.04])
    b = replay(tmp_path / "r2", "0.8", [0.06, 0.08], ids=[0, 7])
    p = table(a, b)
    assert p.returncode == 1 and "DIFFERENT SCANS" in p.stdout


def test_against_a_reference(tmp_path):
    a = replay(tmp_path / "r1", "0.5", [0.03, 0.04])
    b = replay(tmp_path / "r2", "0.8", [0.06, 0.08])
    ref = tmp_path / "ref.json"
    assert table(a, b, "--json", ref).returncode == 0
    c = replay(tmp_path / "j1", "0.5", [0.09, 0.12])
    d = replay(tmp_path / "j2", "0.8", [0.18, 0.24])
    out = tmp_path / "t.json"
    p = table(c, d, "--reference", ref, "--json", out)
    assert p.returncode == 0, p.stdout + p.stderr
    r = json.loads(out.read_text())
    assert r["against_reference"]["same_scans"] is True
    assert abs(r["against_reference"]["0.5"]["mean"] - 3.0) < 1e-9
