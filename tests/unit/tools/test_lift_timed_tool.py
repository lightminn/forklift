"""tools/hwday/lift_timed.py: presses of a teleop record and tape heights -> config/real/lift_timed.yaml."""

import importlib.util
import json
import sys
from pathlib import Path

import pytest

from forklift_core.plant.lift_timed import LIFT_TIMED_YAML, parse_lift_timed

REPO = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("lift_timed_tool", REPO / "tools" / "hwday" / "lift_timed.py")
tool = importlib.util.module_from_spec(spec)
sys.modules["lift_timed_tool"] = tool
spec.loader.exec_module(tool)

UP, DOWN, DELAY = 0.02, 0.03, 0.2


@pytest.fixture
def site(tmp_path):
    """A record of 1, 2, 3 s up and 1, 2 s down, its true heights, and a copy of the repository's file."""
    rows, t, h, heights = [], 5_000_000, 0.0, [0.0]

    def run(duty, seconds):
        nonlocal t
        for _ in range(round(seconds * 100)):
            t += 10_000
            rows.append({"t": "state", "boot_id": 3, "mcu_time_us": t, "duty_e4": [0, 0, 0, duty],
                         "current_ma": [0, 0, 0, 900 if duty else 0], "battery_adc": None})

    run(0, 1)
    for duty, seconds in ((2000, 1), (2000, 2), (2000, 3), (-600, 1), (-600, 2)):
        run(duty, seconds + 0.01)
        run(0, 1)
        h += (UP if duty > 0 else -DOWN) * (seconds - DELAY)
        heights.append(h * 100)
    rec = tmp_path / "teleop.jsonl"
    rec.write_text("\n".join(json.dumps(r) for r in rows) + '\n{"t": "state", "boo')
    out = tmp_path / "lift_timed.yaml"
    out.write_text(LIFT_TIMED_YAML.read_text(encoding="utf-8"), encoding="utf-8")
    return rec, ",".join(f"{x:.2f}" for x in heights), out


def test_the_presses_are_listed(site, capsys):
    rec, _, out = site
    assert tool.main([str(rec), "--yaml", str(out)]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 5 and "올림" in lines[0] and "duty 0.20" in lines[0] and "900 mA" in lines[0]


def test_the_speeds_and_the_delay_go_into_the_file_with_its_comments(site):
    rec, heights, out = site
    args = [str(rec), "--yaml", str(out), "--pick", "0-4", "--height-cm", heights, "--load"]
    assert tool.main([*args, "empty", "--write"]) == 0
    assert parse_lift_timed(out.read_text()) is None  # no top yet
    assert tool.main(["--yaml", str(out), "--top-cm", "27.5", "--sink-cm-per-min", "0.2", "--write"]) == 0
    table = parse_lift_timed(out.read_text())
    assert table.up_mps == pytest.approx(UP, rel=0.02) and table.down_mps == pytest.approx(DOWN, rel=0.02)
    assert table.start_delay_s == pytest.approx(DELAY, abs=0.02)
    assert (table.up_duty, table.down_duty, table.top_m, table.sink_m_per_min) == (0.2, 0.06, 0.275, 0.002)
    assert tool.main([*args, "loaded", "--write"]) == 0
    assert parse_lift_timed(out.read_text()).loaded_up_mps == pytest.approx(UP, rel=0.02)
    assert out.read_text().count("#") == LIFT_TIMED_YAML.read_text(encoding="utf-8").count("#")


def test_another_duty_drops_the_speeds_measured_before(site, capsys):
    rec, heights, out = site
    assert tool.main([str(rec), "--yaml", str(out), "--pick", "0-4", "--height-cm", heights, "--load", "empty",
                      "--top-cm", "27.5", "--write"]) == 0
    assert tool.main(["--yaml", str(out), "--up-duty", "0.25", "--write"]) == 0
    assert parse_lift_timed(out.read_text()) is None and "up_duty: 0.25" in out.read_text()


def test_a_reversed_motor_reads_the_presses_the_other_way(site, capsys):
    rec, _, out = site
    assert tool.main(["--yaml", str(out), "--reverse", "yes", "--write"]) == 0
    assert "reverse: true" in out.read_text()
    capsys.readouterr()
    tool.main([str(rec), "--yaml", str(out)])
    assert "내림" in capsys.readouterr().out.splitlines()[0]


def test_without_write_the_file_stays(site):
    rec, heights, out = site
    before = out.read_text()
    assert tool.main([str(rec), "--yaml", str(out), "--pick", "0-4", "--height-cm", heights, "--load", "empty"]) == 0
    assert out.read_text() == before


@pytest.mark.parametrize("pick,heights", (("0-4", "0,1,2"), ("0-9", "0,1,2"), ("0-2", "0,1,2,3"),
                                          ("0-4", "0,4,3,2,1,0")))
def test_what_does_not_settle_it_is_refused(site, pick, heights):
    rec, _, out = site
    before = out.read_text()
    assert tool.main([str(rec), "--yaml", str(out), "--pick", pick, "--height-cm", heights, "--load", "empty",
                      "--write"]) == 2
    assert out.read_text() == before
