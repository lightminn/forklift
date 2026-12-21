"""tools/hwday/lift_timed.py: presses of a teleop record and tape heights -> config/real/lift_timed.yaml."""

import importlib.util
import json
import re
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
    # as before any measurement: the repository's file holds the truck's own values since 2026-12-21
    assert tool.main(["--yaml", str(out), "--reverse", "no", "--up-duty", "0.15", "--down-duty", "0.06", "--write"]) == 0
    out.write_text(re.sub(r"(?m)^top_m: \S+", "top_m: null", out.read_text()), encoding="utf-8")
    assert parse_lift_timed(out.read_text()) is None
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


def test_a_press_that_hit_an_end_keeps_its_height_but_not_its_say(site, capsys):
    """Codex PR 2 r1 P2-3: left out of the list, its travel went into the next press at a residual of 0."""
    rec, heights, out = site
    hs = heights.split(",")
    hs[3] = f"{float(hs[3]) - 1.5:.2f}"  # the third press met the top 1.5 cm early; the rest started lower
    hs[4:] = [f"{float(x) - 1.5:.2f}" for x in hs[4:]]
    args = [str(rec), "--yaml", str(out), "--load", "empty", "--write"]
    assert tool.main([*args, "--pick", "0,1,3,4", "--height-cm", ",".join(hs[:3] + hs[4:])]) == 2
    assert "--skip" in capsys.readouterr().err
    assert tool.main([*args, "--pick", "0-4", "--skip", "2", "--height-cm", ",".join(hs), "--top-cm", "27"]) == 0
    table = parse_lift_timed(out.read_text())
    assert table.up_mps == pytest.approx(UP, rel=0.02) and table.down_mps == pytest.approx(DOWN, rel=0.02)


def test_the_misfit_shown_is_the_stored_models():
    """Codex PR 2 r1 P2-4: one delay is stored for both ways, so one is judged."""
    def press(way, s):
        return tool.Press(index=0, t_s=0.0, way=way, driven_s=s, duty=0.2, current_ma=None, battery_v=None)

    got = tool.fit([press(1, 1), press(1, 2), press(1, 3), press(-1, 1), press(-1, 2)], [0, 1, 4, 9, 7, 3])
    d = got["start_delay_s"]
    worst = max(abs(h - got[k] * 100 * (s - d)) for k, s, h in (
        ("up_mps", 1, 1), ("up_mps", 2, 3), ("up_mps", 3, 5), ("down_mps", 1, 2), ("down_mps", 2, 4)))
    assert got["residual_cm"] == pytest.approx(worst) and worst > 0.1


def test_the_second_load_keeps_the_firsts_delay_and_battery():
    def press(way, s, v):
        return tool.Press(index=0, t_s=0.0, way=way, driven_s=s, duty=0.2, current_ma=None, battery_v=v)

    runs = [(1, 1), (1, 2), (-1, 1), (-1, 2)]
    got = tool.fit([press(w, s, 11.0) for w, s in runs], [0, 1.6, 5.2, 3.4, -0.4], delay_s=0.1, ref_v=12.0)
    assert got["start_delay_s"] == 0.1 and got["battery_v"] == 12.0
    assert got["up_mps"] == pytest.approx(0.0187 * 12 / 11, rel=0.03)  # the speed it would have at 12 V


def test_a_skip_outside_the_pick_is_refused(site, capsys):
    """Codex PR 2 r2 P2-1: ignored, the press that met the top stayed in at 21 % too slow a speed."""
    rec, heights, out = site
    before = out.read_text()
    assert tool.main([str(rec), "--yaml", str(out), "--pick", "0-4", "--skip", "7", "--height-cm", heights, "--load",
                      "empty", "--write"]) == 2
    assert "--skip" in capsys.readouterr().err and out.read_text() == before


def test_every_press_is_fitted_at_its_own_battery():
    """Codex PR 2 r2 P2-2: as the estimator drives it -- the misfit shown is the stored model's at each voltage."""
    def press(i, way, s, v):
        return tool.Press(index=i, t_s=0.0, way=way, driven_s=s, duty=0.2, current_ma=None, battery_v=v)

    runs = [(1, 1, 10.0), (1, 2, 10.0), (1, 3, 10.0), (-1, 1, 12.0), (-1, 2, 12.0), (-1, 3, 12.0)]
    heights = [0, 4, 12, 24, 21, 15, 6]
    got = tool.fit([press(i, *r) for i, r in enumerate(runs)], heights)
    v = {1: got["up_mps"], -1: got["down_mps"]}
    worst = max(abs(abs(b - a) - v[w] * 100 * s * u / got["battery_v"])
                for (w, s, u), a, b in zip(runs, heights, heights[1:]))
    assert got["residual_cm"] == pytest.approx(worst, abs=1e-6) and worst < 0.01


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


def test_a_press_with_the_soft_start_has_the_duty_it_reached(tmp_path):
    rows = [{"t": "state", "boot_id": 3, "mcu_time_us": 10_000 * i, "battery_adc": None, "current_ma": None,
             "duty_e4": [0, 0, 0, min(8000, 3500 + 100 * i)]} for i in range(60)]
    rec = tmp_path / "teleop.jsonl"
    rec.write_text("\n".join(json.dumps(r) for r in rows))
    assert [p.duty for p in tool.load_presses([rec])] == [0.8]
    rec.write_text("\n".join(json.dumps(r) for r in rows[:46]))  # let go just after it got there
    assert [p.duty for p in tool.load_presses([rec])] == [0.8]


def test_a_press_from_the_floor_gives_its_own_delay_and_not_the_speed(site, capsys):
    """Truck 2026-12-21: the first press up rose 1.2 cm less than the speed of the others."""
    rec, heights, out = site
    hs = [float(x) for x in heights.split(",")]
    hs = [hs[0]] + [x - 0.6 for x in hs[1:]]  # 0.3 s of the up speed (2 cm/s) lost by the first press
    args = [str(rec), "--yaml", str(out), "--pick", "0-4", "--height-cm", ",".join(f"{x:.2f}" for x in hs), "--load",
            "empty", "--top-cm", "27", "--write"]
    assert tool.main([*args, "--from-floor", "3"]) == 2  # a press down
    out.write_text(re.sub(r"(?m)^floor_delay_s: \S+", "floor_delay_s: 0.9", out.read_text()))  # of duty 0.15
    assert tool.main(args) == 0 and parse_lift_timed(out.read_text()).floor_delay_s == 0.0
    assert tool.main([*args, "--from-floor", "0"]) == 0
    table = parse_lift_timed(out.read_text())
    assert table.floor_delay_s == pytest.approx(0.3, abs=0.03) and table.up_mps == pytest.approx(UP, rel=0.02)
    old = "\n".join(x for x in out.read_text().splitlines() if not x.startswith("floor_delay_s")) + "\n"
    out.write_text(old)  # a file from before the key: written in, not dropped
    assert tool.main([*args, "--from-floor", "0"]) == 0
    assert parse_lift_timed(out.read_text()).floor_delay_s == table.floor_delay_s
    assert tool.main(["--yaml", str(out), "--up-duty", "0.3", "--write"]) == 0
    assert "floor_delay_s: 0.0" in out.read_text()


def test_the_press_from_the_floor_is_at_the_others_duty():
    def press(i, way, s, duty=0.2):
        return tool.Press(index=i, t_s=0.0, way=way, driven_s=s, duty=duty, current_ma=None, battery_v=None)

    runs = [press(0, 1, 1, 0.4), press(1, 1, 1), press(2, 1, 2), press(3, -1, 1), press(4, -1, 2)]
    with pytest.raises(ValueError, match="duty"):
        tool.fit(runs, [0, 1, 3, 7, 5, 1], from_floor=0)
