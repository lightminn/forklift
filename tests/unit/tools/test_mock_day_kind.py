"""The mock day's pallet kind is read from the day's registration (tests/integration/mock_day/day_kind.py), and
mock_ops.sbatch runs the world and the judgement with it (2026-12-19: a bundled day run as the default world)."""
import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests/integration/mock_day"))
from day_kind import day_kind  # noqa: E402


def day(tmp_path, depth, width):
    s10a = tmp_path / "s10a.yaml"
    s10a.write_text(f"pallet:\n  id: P1\n  depth_m: {depth}\n  width_m: {width}\n")
    (tmp_path / "current_site.json").write_text(json.dumps({"s10a": str(s10a)}))
    return tmp_path


@pytest.mark.parametrize(("depth", "width", "kind"), [(0.6, 0.8, ""), (0.295, 0.455, "bundled")])
def test_the_registered_size_names_the_world(tmp_path, depth, width, kind):
    assert day_kind(day(tmp_path, depth, width)) == kind


def test_a_size_no_world_has_and_a_missing_registration_exit_2(tmp_path):
    script = REPO / "tests/integration/mock_day/day_kind.py"
    other = subprocess.run([sys.executable, str(script), str(day(tmp_path, 1.2, 0.8))], capture_output=True, text=True)
    assert other.returncode == 2 and "1.2 x 0.8" in other.stderr
    (tmp_path / "current_site.json").unlink()
    assert subprocess.run([sys.executable, str(script), str(tmp_path)], capture_output=True).returncode == 2


def test_mock_ops_takes_the_kind_from_the_day_and_refuses_another(tmp_path):
    ops = (REPO / "deploy/slurm/mock_ops.sbatch").read_text()
    lines = [x for x in ops.splitlines() if "DAY_KIND" in x]
    assert lines and 'day_kind.py" "$J/home/maps"' in lines[0]
    assert "export MOCK_KIND=$DAY_KIND" in ops
    # the check itself, as the script has it, with a given value that differs and one that agrees
    check = "\n".join(lines[1:3])
    for given, code in (("bundled", 2), ("", 0)):
        r = subprocess.run(["bash", "-c", f"set -u; DAY_KIND=; MOCK_KIND={given}; {check}\nexit 0"], capture_output=True)
        assert r.returncode == code, (given, r)
    r = subprocess.run(["bash", "-c", f"set -u; DAY_KIND=bundled; unset MOCK_KIND; {check}\nexit 0"], capture_output=True)
    assert r.returncode == 0
