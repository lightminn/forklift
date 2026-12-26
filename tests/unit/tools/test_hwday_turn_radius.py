"""tools/hwday/turn_radius.py on a made drive: the curvature put in comes out, and a roll without places on the map is left out."""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "hwday"))
import turn_radius as tr  # noqa: E402

PER_M = tr.COUNTS_PER_REV / (2 * math.pi * tr.RADIUS_M)


def drive(folder, legs, seen):
    """``legs``: [(motor deg, way m, curvature)], 0.1 m/s; ``seen``: the legs the scans were matched on."""
    t, way, yaw, lines, looks = 100.0, 0.0, 1.0, [], []
    for n, (q, length, k) in enumerate(legs):
        for i in range(int(abs(length) / 0.002)):
            step = math.copysign(0.002, length)
            t, way, yaw = t + 0.02, way + step, yaw + k * step
            c = int(way * PER_M)
            lines.append(f'{{"t": "state", "wheel_count_left": {c + 7}, "wheel_count_right": {c - 9}, "x": 1, '
                         f'"steering_rad": {math.radians(q)}, "host_ns": {int(t * 1e9)}}}\n')
            if n in seen and i % 10 == 0:
                looks.append({"stamp_s": t, "rear": [0.0, 0.0, math.remainder(yaw, 2 * math.pi)], "inlier_fraction": 0.9,
                              "taken": "yes"})
        t += 1.0
    (folder / "teleop.jsonl").write_text("".join(lines))
    (folder / "goto_drive.json").write_text(json.dumps({"goto": {"live": looks}}))


def test_the_curvature_of_each_roll(tmp_path, capsys):
    drive(tmp_path, [(29.0, 1.5, 0.42), (29.0, -1.5, 0.40), (-29.0, 1.5, -0.55), (10.0, 1.0, 0.1)], seen=(0, 1, 2))
    with (tmp_path / "teleop.jsonl").open("rb") as f:
        s = tr.states(f)
    got = tr.rolls(s, json.loads((tmp_path / "goto_drive.json").read_text())["goto"]["live"])
    assert [round(r["motor_deg"]) for r in got] == [29, 29, -29]
    assert [r["curvature_inv_m"] for r in got] == pytest.approx([0.42, 0.40, -0.55], abs=0.005)
    assert [r["way_m"] > 0 for r in got] == [True, False, True]
    assert tr.main([str(tmp_path)]) == 0 and "2.38" in capsys.readouterr().out


def test_it_says_so_when_no_roll_has_two_places(tmp_path, capsys):
    drive(tmp_path, [(29.0, 1.5, 0.42)], seen=())
    assert tr.main([str(tmp_path)]) == 0 and "1초씩" in capsys.readouterr().out


def test_places_too_near_each_other_say_nothing_of_the_radius(tmp_path):
    """0.7 degrees over 0.2 m makes 0.36 of 0.30: a short roll is not printed, a longer one with how sure it is."""
    drive(tmp_path, [(29.0, 0.4, 0.42), (-29.0, 1.5, -0.42)], seen=(0, 1))
    with (tmp_path / "teleop.jsonl").open("rb") as f:
        s = tr.states(f)
    got = tr.rolls(s, json.loads((tmp_path / "goto_drive.json").read_text())["goto"]["live"])
    assert [round(r["motor_deg"]) for r in got] == [-29]
    assert got[0]["pm_inv_m"] == pytest.approx(math.radians(1.0) / got[0]["way_m"]) and got[0]["pm_inv_m"] < 0.013
