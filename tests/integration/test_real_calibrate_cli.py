"""tools/real_calibrate.py from the command line on a fake D435i (P3 design 2.4, 5a): one device lock over the take
and the configuration write, the remount order on the shipped files, invalidate-mount busy while the camera streams,
and lidar-mount from a survey record's scan frames."""

from __future__ import annotations

import base64
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "station"))
import real_calibrate as rc  # noqa: E402
from test_calibration import _floor_depth  # noqa: E402
from test_d435i_owner import (  # noqa: E402
    DepthFrame,
    FloorProfile,
    G,
    MotionFrame,
    StreamingMotion,
    StreamingStereo,
    _Streamer,
)
from test_depth_device import Profile, _busy, fake_rs  # noqa: E402

from forklift_core.sensors import scan_feed as sf  # noqa: E402
from forklift_core.sensors.device_lock import DeviceLock  # noqa: E402


def _paths(tmp_path):
    d = tmp_path / "config" / "real"
    d.mkdir(parents=True)
    for name in ("depth.yaml", "safety_watch.yaml", "lidar.yaml", "vehicle.yaml", "s10_preconditions.yaml"):
        shutil.copyfile(REPO / "config/real" / name, d / name)
    text = (d / "depth.yaml").read_text()
    text = text.replace("  width: 640\n  height: 480\n", "  width: 64\n  height: 48\n")  # the fake floor's profile
    (d / "depth.yaml").write_text(text)
    # vehicle.yaml names its chassis model relative to itself (camera-mount reads base_link's offset from it)
    (d / "vehicle.yaml").write_text((d / "vehicle.yaml").read_text().replace("../../sim/", str(REPO / "sim") + "/"))
    return rc.Paths(depth=d / "depth.yaml", watch=d / "safety_watch.yaml", lidar=d / "lidar.yaml",
                    vehicle=d / "vehicle.yaml", s10=d / "s10_preconditions.yaml", records=tmp_path / "records")


def _rs(height=0.30, depth_kw=None):
    floor = _floor_depth(height, 20.0)
    stereo = StreamingStereo([FloorProfile("stream.depth", w=64, h=48, fps=15)],
                             _Streamer(lambda n: DepthFrame(n, floor), 0.01, **(depth_kw or {})))
    motion = StreamingMotion([Profile("stream.gyro", "format.motion_xyz32f", fps=200),
                              Profile("stream.accel", "format.motion_xyz32f", fps=200)],
                             _Streamer(MotionFrame, MotionFrame.step_ms / 1000.0))  # at the device time's pace
    return fake_rs(stereo, motion)


def _load(p):
    return yaml.safe_load(Path(p).read_text())


CAMERA = ["camera-mount", "--xy", "0.1", "0", "--yaw-deg", "0", "--nominal-pitch-deg", "20", "--rides-lift", "no"]


def test_camera_mount_then_imu_level_then_check_on_the_shipped_files(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(rc, "IMU_LEVEL_S", 0.5)  # the fake streams for half a second, not five
    paths = _paths(tmp_path)
    assert rc.main(CAMERA, paths=paths, rs=_rs()) == 0
    assert not _busy()  # released after the write
    mount = _load(paths.depth)["mount"]
    assert mount["measured"] is True and mount["record"]["serial"] == "SN1"
    assert rc.main(["imu-level", "--deck-level-deg", "0.1"], paths=paths, rs=_rs()) == 0
    imu = _load(paths.watch)["imu"]
    assert imu["level_ref_for"] == {"serial": "SN1", "mount_record": mount["record"]["sha12"]}
    assert np.allclose(imu["level_ref"], np.array(G) / np.linalg.norm(G), atol=1e-4)
    assert rc.main(["check"], paths=paths, rs=_rs()) == 0
    assert rc.main(["check"], paths=paths, rs=_rs(height=0.33)) == 1  # the camera sits 3 cm higher
    out = capsys.readouterr().out
    assert "voids: IMU level reference" in out and "differs" in out


def test_the_take_and_the_write_run_under_one_lock(tmp_path, monkeypatch):
    paths = _paths(tmp_path)
    seen = []
    orig = rc.run_camera_mount
    monkeypatch.setattr(rc, "run_camera_mount", lambda *a, **k: (seen.append(_busy()), orig(*a, **k))[1])
    assert rc.main(CAMERA, paths=paths, rs=_rs()) == 0
    assert seen == [True]


def test_a_camera_held_elsewhere_refuses_with_nothing_written(tmp_path, capsys):
    paths = _paths(tmp_path)
    before = paths.depth.read_bytes()
    lock = DeviceLock("SN1").acquire()
    try:
        assert rc.main(CAMERA, paths=paths, rs=_rs()) == 2
        assert rc.main(["invalidate-mount", "--serial", "SN1"], paths=paths) == 2
    finally:
        lock.release()
    assert paths.depth.read_bytes() == before
    assert "camera_busy" in capsys.readouterr().err


def test_invalidate_mount_takes_the_serial_from_the_mount_record(tmp_path, capsys):
    paths = _paths(tmp_path)
    assert rc.main(["invalidate-mount"], paths=paths) == 2  # nothing measured: no serial to lock
    assert "no_serial" in capsys.readouterr().err
    assert rc.main(CAMERA, paths=paths, rs=_rs()) == 0
    assert rc.main(["invalidate-mount"], paths=paths) == 0
    assert _load(paths.depth)["mount"]["record"] == {"serial": None, "sha12": None}


def _wall_frame(k, theta_s_deg=-5.0, dist=1.5, n=720):
    from test_scan_feed import head  # noqa: PLC0415

    h = head(k, n=n)
    ang = h["angle_min"] + h["angle_increment"] * np.arange(n)
    c = np.cos(ang - math.radians(theta_s_deg))
    r = np.where(c > 0.3, dist / np.where(c > 0.3, c, 1.0), np.nan).astype(np.float32)
    return sf.encode_frame(h, r, None), h["recv_mono_ns"]


def test_lidar_mount_from_a_survey_records_scans(tmp_path):
    sys.path.insert(0, str(REPO / "tests" / "unit" / "sensors"))
    paths = _paths(tmp_path)
    rec = tmp_path / "survey.jsonl"
    rows = [{"t": "header"}]
    for k in range(sf.ESTABLISH_COUNT + 4):
        data, recv = _wall_frame(k)
        rows.append({"t": "survey_scan", "host_recv_ns": recv, "frame": base64.b64encode(data).decode()})
    rec.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    argv = ["lidar-mount", "--scans-from", str(rec), "--xyz", "0.2", "0", "0.25", "--yaw-deg", "4",
            "--wall-side", "front", "--wall-dist-m", "1.0", "1.0", "--corner-span-m", "0.4", "--wall-sector", "-35", "25"]
    assert rc.main(argv, paths=paths) == 0
    assert _load(paths.lidar)["mount"]["yaw_deg"] == pytest_approx(5.0)


def test_a_lidar_mount_write_names_c14_when_the_policy_moves(tmp_path, capsys):
    """Codex implementation r1 P2-5: C14 binds the no-return policy; the mount write shapes it."""
    from forklift_core.live.real_preconditions import no_return_policy_sha256_of

    sys.path.insert(0, str(REPO / "tests" / "unit" / "sensors"))
    paths = _paths(tmp_path)
    before = no_return_policy_sha256_of(paths.lidar.read_bytes(), paths.vehicle, paths.layer)
    assert before is not None
    s10 = _load(paths.s10)
    s10["items"]["jetson_load"] = {"status": "pass", "evidence": "docs/x.md", "date": "2026-12-07",
                                   "binds": {"no_return_policy_sha256": before}}
    paths.s10.write_text(yaml.safe_dump(s10, sort_keys=False))
    rec = tmp_path / "survey.jsonl"
    rows = [{"t": "header"}]
    for k in range(sf.ESTABLISH_COUNT + 4):
        data, recv = _wall_frame(k)
        rows.append({"t": "survey_scan", "host_recv_ns": recv, "frame": base64.b64encode(data).decode()})
    rec.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    argv = ["lidar-mount", "--scans-from", str(rec), "--xyz", "0.2", "0", "0.25", "--yaw-deg", "4",
            "--wall-side", "front", "--wall-dist-m", "1.0", "1.0", "--corner-span-m", "0.4", "--wall-sector", "-35", "25"]
    assert rc.main(argv, paths=paths) == 0
    after = no_return_policy_sha256_of(paths.lidar.read_bytes(), paths.vehicle, paths.layer)
    assert after != before
    assert "C14 jetson_load: bound to the old no-return policy" in capsys.readouterr().out


def test_the_calibration_takes_the_operating_layer(tmp_path):
    """Codex implementation r2 P2-4: an approval taken with another --layer is compared with that layer."""
    other = tmp_path / "layer.yaml"
    other.write_text((REPO / "config/real/obstacle_layer_real.yaml").read_text())
    a = rc._parser().parse_args(["--layer", str(other), "invalidate-mount"])
    assert a.layer == other
    assert rc._parser().parse_args(["invalidate-mount"]).layer is None
    assert rc.default_paths().layer == REPO / "config/real/obstacle_layer_real.yaml"


def pytest_approx(v):
    import pytest

    return pytest.approx(v, abs=0.05)


# --- Codex round 1 P2-1: the lock follows whether the device really stopped ----------------------------------------------
def test_a_failed_take_with_a_clean_close_releases_the_lock(tmp_path, capsys):
    paths = _paths(tmp_path)
    before = paths.depth.read_bytes()
    assert rc.main(CAMERA, paths=paths, rs=_rs(depth_kw={"pause_at": 3, "pause_s": 0.6})) == 2
    assert "receive_gap" in capsys.readouterr().err
    assert not _busy() and paths.depth.read_bytes() == before


def test_a_close_that_fails_keeps_the_lock(tmp_path, monkeypatch):
    import d435i_owner

    paths = _paths(tmp_path)
    real_close = d435i_owner.D435iOwner.close

    def failing_close(self):
        real_close(self)
        raise RuntimeError("stop failed")

    monkeypatch.setattr(d435i_owner.D435iOwner, "close", failing_close)
    before = paths.depth.read_bytes()
    assert rc.main(CAMERA, paths=paths, rs=_rs()) == 2
    assert _busy() and paths.depth.read_bytes() == before  # something may still stream: kept until the process ends


def test_an_owner_that_cannot_be_made_releases_the_lock(tmp_path, monkeypatch):
    import d435i_owner

    def broken(self, **kw):
        raise RuntimeError("no motion module")

    monkeypatch.setattr(d435i_owner.D435iOwner, "__init__", broken)
    assert rc.main(CAMERA, paths=_paths(tmp_path), rs=_rs()) == 2
    assert not _busy()


# --- Codex round 1 P2-5: imu-level takes an unbroken span of device time ----------------------------------------------
def test_imu_level_records_the_span_and_the_opened_rate(tmp_path, monkeypatch):
    monkeypatch.setattr(rc, "IMU_LEVEL_S", 0.5)
    paths = _paths(tmp_path)
    assert rc.main(CAMERA, paths=paths, rs=_rs()) == 0
    assert rc.main(["imu-level", "--deck-level-deg", "0.1"], paths=paths, rs=_rs()) == 0
    sha12 = _load(paths.watch)["imu"]["provenance"]["source"].split(":")[2]
    [rec] = [json.loads(f.read_text()) for f in paths.records.glob("calib_imu-level_*.json")]
    assert rec["window"]["accel_hz"] == 200 and rec["window"]["span_s"] >= 0.5
    assert rec["window"]["samples"] >= 0.9 * 0.5 * 200 and sha12
