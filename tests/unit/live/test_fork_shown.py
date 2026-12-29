"""The forks' height on the console's page (live/fork_shown.py): the camera's word, the lift's drive time between two, and who has the camera."""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "tools"), str(REPO / "tools" / "hwday")]

from forklift_core.live.fork_shown import ForkShown  # noqa: E402
from forklift_core.perception import fork_height as fh  # noqa: E402
from forklift_core.plant.lift_timed import load_lift_timed  # noqa: E402

TABLE = load_lift_timed(REPO / "config/real/lift_timed.yaml")
SETTINGS = fh.Settings(0.3373, (0.0, -1.0, 0.0), 1.0, 0.2)
K, S = (194.4, 194.4, 159.5, 119.5), 1_000_000_000


def picture(high_m, blocked=False):
    """z16 (mm) of a level camera so high over its lowest, on a bare floor."""
    v = np.arange(240)[:, None] * np.ones((1, 320))
    fall = (v - K[3]) / K[1]
    with np.errstate(divide="ignore"):
        z = np.where(fall > 0.0, (SETTINGS.lens_down_m + high_m) / fall, 0.0)
    return np.where(blocked | (z > 4.0), 0, np.rint(1000 * z)).astype(np.uint16)


class Bench:
    def __init__(self, tmp_path, **k):
        self.shown, self.ns, self.us, self.high = ForkShown(TABLE, looks=tmp_path, settings=SETTINGS, **k), 100 * S, 0, 0.0

    def run(self, s, way=0, sees=True, speed=1.0, driving=False):
        """``s`` seconds of STATEs, the lift driven ``way``; five pictures a second. The last view."""
        duty = int(1e4 * (TABLE.up_duty if way > 0 else TABLE.down_duty)) * way * self.shown.est.duty_sign
        for i in range(round(100 * s)):
            self.ns, self.us = self.ns + S // 100, self.us + 10_000
            if way and i * 0.01 > TABLE.start_delay_s + (TABLE.floor_delay_s if way > 0 and self.high <= 0.0 else 0.0):
                self.high = max(0.0, self.high + way * speed * 0.01 * TABLE.speed(way, loaded=False, volts=None))
            self.shown.state(SimpleNamespace(duty_e4=(0, 0, 0, duty), boot_id=1, mcu_time_us=self.us, arm_gen=1), self.ns)
            if i % 20 == 19:
                self.shown.frame(picture(self.high, not sees), 0.001, K, self.ns, self.ns)
            if i % 50 == 0:
                self.shown.files(self.ns)
            view = self.shown.view(self.ns, driving=driving)
        return view


def test_the_height_is_the_cameras_and_goes_on_by_the_drive_time_where_it_does_not_see(tmp_path):
    b = Bench(tmp_path)
    assert b.shown.view(b.ns) is None  # nothing told yet: nothing shown
    assert b.run(1.5) == {"height_m": pytest.approx(0.0, abs=0.003), "source": "camera", "camera_age_s": pytest.approx(0.0, abs=1.1)}
    up = b.run(2.0, way=1)
    up = b.run(1.5)
    assert up["source"] == "camera" and up["height_m"] == pytest.approx(b.high, abs=0.004) and b.high > 0.04
    was = b.high
    blind = b.run(1.0, way=1, sees=False)
    blind = b.run(2.0, sees=False)
    assert blind["source"] == "time" and blind["camera_age_s"] > 1.5 and b.high > was + 0.01
    assert blind["height_m"] == pytest.approx(b.high, abs=0.012)


def test_fewer_pictures_are_read_while_it_drives(tmp_path, monkeypatch):
    b, read = Bench(tmp_path), []
    monkeypatch.setattr("forklift_core.live.fork_shown.floor_under", lambda *a, **k: read.append(1) or fh.FloorSeen(None, "x"))
    b.run(5.0)
    stood, _ = len(read), read.clear()
    b.run(10.0, driving=True)
    assert stood == 5 and len(read) == 2


def test_the_rounds_camera_program_tells_it_while_it_has_the_camera(tmp_path):
    import pallet_cam as pc
    import pallet_look as pl

    class Now:
        """The reading process: here and at once."""

        def submit(self, f, task):
            assert f is pl.fork
            z, scale, k = task[1:]
            got = fh.floor_under(z * scale, k, SETTINGS.up).lens_m
            return SimpleNamespace(done=lambda: True, result=lambda: None if got is None else got - pc_forks.settings.lens_down_m)

    pc_forks = pc.Forks(SimpleNamespace(out=tmp_path, repo=REPO))
    dev = {"depth_scale_m": 0.001, "intrinsics": dict(zip(("fx", "fy", "ppx", "ppy"), K, strict=True))}
    b = Bench(tmp_path)
    b.run(0.2, sees=False)
    for i in range(3):
        pc_forks.frame(picture(0.10), dev, 10.0 + 1.1 * i, time.time(), Now())
    assert json.loads((tmp_path / fh.NOTE_FILE).read_text())["lens_m"] == pytest.approx(0.4373, abs=0.003)
    b.shown.files(b.ns)
    got = b.shown.view(b.ns)
    assert got["source"] == "camera" and got["height_m"] == pytest.approx(0.10, abs=0.003)
    for torn in ("{", "[]", json.dumps({"at": time.time(), "lens_m": "x"}), '{"at": 1e999, "lens_m": NaN}'):  # one reading missing
        (tmp_path / fh.NOTE_FILE).write_text(torn)
        b.ns += S
        b.shown.files(b.ns)
        assert b.shown.view(b.ns)["height_m"] == pytest.approx(0.10, abs=0.003)


def test_put_off_nothing_is_read_or_shown(tmp_path):
    (tmp_path / fh.OFF_FILE).touch()
    b = Bench(tmp_path)
    assert b.run(2.0) is None and b.shown._new is None
    (tmp_path / fh.OFF_FILE).unlink()  # and on again without a restart
    assert b.run(2.5)["source"] == "camera"


def test_a_height_that_cannot_be_read_leaves_the_picture_on(tmp_path):
    import teleop_depth as td
    from console.live.server import MediaStore

    d = td.DepthDisplay(MediaStore(), epoch=1)
    d.forks, d.intrinsics = SimpleNamespace(frame=lambda *a: 1 / 0), lambda: dict(zip(("fx", "fy", "ppx", "ppy"), K, strict=True))
    for i in range(3):
        d.tap(S * (i + 1), picture(0.0), i + 1, 500.0 * i, 0.001)
        d.step(S * (i + 1) + 1)
    assert d.off is None and d.counts["put"] == 3 and [e["t"] for e in d.take_events()] == ["fork_height_off"]


def test_two_layers_that_do_not_agree_with_the_floor_say_nothing_of_the_platform(monkeypatch):
    """Truck 2026-12-29, the forks at 25 cm over the bare floor: read as 2 cm over a 10 cm platform."""
    from forklift_core.perception import raised_level as rl

    monkeypatch.setattr(rl, "raised", lambda scene, on_m, down_m: (scene, rl.Level(down_m + 0.022, True, True, down_m + 0.128)))
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception.scene_dataset import SceneInput
    from forklift_core.sensors.rgbd import PinholeIntrinsics

    def read(high):
        z = picture(high) * 0.001
        z[z == 0] = np.nan
        return fh.read_forks(SceneInput(np.zeros((240, 320, 3), np.uint8), z, PinholeIntrinsics(320, 240, *K, "camera_optical_frame"),
                                        RigidTransform("camera_optical_frame", "base_link", np.eye(3), np.zeros(3)), 0, "device", "replay"),
                             0.10, SETTINGS.lens_down_m, SETTINGS.up)
    assert read(0.25).over_m is None and read(0.25).lens_m == pytest.approx(0.5873, abs=0.003)
    assert read(0.13).over_m == pytest.approx(0.022, abs=1e-6)
