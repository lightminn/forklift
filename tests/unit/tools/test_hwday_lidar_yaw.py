"""tools/hwday/lidar_yaw.py: the LiDAR's direction on the truck from its scans at two stands and a ruler to one line."""
import base64
import importlib.util
import json
import math
import struct
from pathlib import Path

import numpy as np
import pytest

SPEC = importlib.util.spec_from_file_location("lidar_yaw", Path(__file__).parents[3] / "tools/hwday/lidar_yaw.py")
ly = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ly)

WALLS = [((-4, -3), (5, -3)), ((5, -3), (5, 2)), ((5, 2), (2, 2)), ((2, 2), (2, 4)), ((2, 4), (-4, 4)), ((-4, 4), (-4, -3))]
X0 = 0.21


def scan(body, mount_deg, rng):
    """The ranges the LiDAR reads with the rear axle at ``body`` (the line is y = 0) and its mount at ``mount_deg``."""
    x, y, h = body
    lx, ly_, a0 = x + X0 * math.cos(h), y + X0 * math.sin(h), h + math.radians(mount_deg)
    a = -math.pi + 2 * math.pi / 720 * np.arange(720)
    dx, dy, best = np.cos(a + a0), np.sin(a + a0), np.full(720, np.inf)
    for (px, py), (qx, qy) in WALLS:
        ex, ey = qx - px, qy - py
        den = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((px - lx) * ey - (py - ly_) * ex) / den
            u = ((px - lx) * dy - (py - ly_) * dx) / den
        best = np.where((t > 0) & (u >= 0) & (u <= 1), np.minimum(best, t), best)
    return best + rng.normal(0, 0.004, 720)


def record(path, bodies, mount_deg):
    rng, t, k = np.random.default_rng(3), 1.0, 0
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps({"t": "header"}) + "\n")
        for i, b in enumerate(bodies):
            way = [] if i == 0 else [tuple(np.array(bodies[i - 1]) + (np.array(b) - bodies[i - 1]) * s)
                                     for s in np.linspace(0, 1, 60)[1:-1]]
            for body in [*way, *[b] * 40]:
                h = json.dumps({"scan_id": k, "angle_min": -math.pi, "angle_increment": 2 * math.pi / 720, "n": 720,
                                "first_beam_mono_ns": int(t * 1e9)}).encode()
                data = b"SCN1" + struct.pack("<I", len(h)) + h + scan(body, mount_deg, rng).astype("<f4").tobytes()
                f.write(json.dumps({"t": "survey_scan", "host_recv_ns": 0, "frame": base64.b64encode(data).decode()}) + "\n")
                t, k = t + 0.1, k + 1


@pytest.mark.parametrize("mount", [178.8, 180.0])
def test_the_mount_comes_out_of_two_stands_and_the_ruler(tmp_path, mount):
    a, b = (0.0, 0.60, math.radians(1.5)), (2.0, 0.66, math.radians(2.1))  # neither parallel to the line
    record(tmp_path / "s.jsonl", [a, b, a], mount)
    ruler = [(y + 0.5 * math.sin(h), y) for _x, y, h in (a, b, a)]  # front point 0.5 m ahead of the rear one
    got = ly.measure(tmp_path / "s.jsonl", ruler, base_m=0.5)
    assert len(got["legs"]) == 2
    assert got["mount_yaw_deg"] == pytest.approx(mount, abs=0.15)


def test_a_line_on_the_right_reads_the_same(tmp_path):
    a, b = (0.0, 0.60, 0.02), (2.0, 0.63, 0.01)
    record(tmp_path / "s.jsonl", [a, b], 178.8)
    # the line on the truck's left is seen mirrored: the same truck, a line at y = 1.5
    ruler = [(1.5 - y - 0.5 * math.sin(h), 1.5 - y) for _x, y, h in (a, b)]
    assert ly.measure(tmp_path / "s.jsonl", ruler, base_m=0.5, line="left")["mount_yaw_deg"] == pytest.approx(178.8, abs=0.15)


def test_the_stands_found_must_be_as_many_as_were_measured(tmp_path):
    record(tmp_path / "s.jsonl", [(0.0, 0.6, 0.0), (2.0, 0.6, 0.0)], 180.0)
    with pytest.raises(ValueError, match="2 stands"):
        ly.measure(tmp_path / "s.jsonl", [(0.6, 0.6)] * 3, base_m=0.5)
