"""tools/real_calibrate.py from the command line on a fake D435i (P3 design 2.4, 5a): one device lock over the take
and the configuration write, the remount order on the shipped files, invalidate-mount busy while the camera streams,
and lidar-mount from a survey record's scan frames."""

from __future__ import annotations

import base64
import json
import math
import re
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
from test_depth_device import Profile, _busy, _Enum, fake_rs  # noqa: E402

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
    paths = _stand_paths(tmp_path)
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


# --- imu-stand: the tilt watch from a short stand, to C7 ----------------------------------------------------------------
def _stand_paths(tmp_path):
    paths = _paths(tmp_path)
    d = paths.watch.parent
    for name in ("imu.yaml", "camera_owner.yaml", "s10a.yaml"):
        shutil.copyfile(REPO / "config/real" / name, d / name)
    # as before any stand, whatever the truck's own left in the shipped files; line by line, as the tool writes them
    for path, keys in ((d / "imu.yaml", {"delay_bound_s": "null", "basis": "null", "decision_id": "null", "basis_doc": "null",
                                         "applies_to": "{profile_sha256: null}"}),
                       (paths.watch, {"level_ref_for": "{serial: null, mount_record: null}"})):
        text = path.read_text()
        for key, value in keys.items():
            text, n = re.subn(rf"(?m)^(  {key}:) .*$", rf"\1 {value}", text)
            assert n == 1, (key, n)
        path.write_text(text)
    return paths._replace(imu=d / "imu.yaml", camera_owner=d / "camera_owner.yaml", s10a=d / "s10a.yaml")


def _c7(paths, *, serial="SN1", profile=None):
    """C7 on the files as an operating run judges them, the opened owner a stand-in."""
    import hashlib
    from types import SimpleNamespace

    from forklift_core.live.real_run import _owner_imu
    from forklift_core.live.real_sources import start_real_imu
    from forklift_core.safety.real_watch import load_imu_config

    files = {"depth": paths.depth.read_bytes(), "camera_owner": paths.camera_owner.read_bytes(),
             "watch": paths.watch.read_bytes(), "imu": paths.imu.read_bytes()}
    profile = profile or (_load(paths.imu)["timing"]["applies_to"] or {}).get("profile_sha256")
    face = SimpleNamespace(
        profile_info=lambda: {"actual": {"accel_hz": 200}, "owner": {"serial": serial, "approvable": True,
                                                                     "profile_sha256": profile}},
        start=lambda cb, on_lost=None: None, stop=lambda: None, loss_probe=lambda: None)
    prep = SimpleNamespace(owner_files=files, hashes={"watch": hashlib.sha256(files["watch"]).hexdigest()},
                           paths=SimpleNamespace(watch=paths.watch),
                           watches=SimpleNamespace(imu=SimpleNamespace(cfg=load_imu_config(paths.watch))))
    ok, _source, why = _owner_imu(prep, face, [], start_real_imu)
    return ok, why


def _named_rs(**kw):
    """The stand-in with the port the SDK names on the truck (without it the capture is never approvable)."""
    rs = _rs(**kw)
    rs.camera_info = _Enum("camera_info", ["name", "serial_number", "firmware_version", "usb_type_descriptor",
                                           "physical_port"])
    return rs


def _short_stand(monkeypatch):
    monkeypatch.setattr(rc.imu_stand, "SPAN_S", 1.2)  # the stand-in streams at the device time's pace
    monkeypatch.setattr(rc, "STAND_POLL_S", 0.1)
    # the stand-in's receipts are this machine's wall clock: whether the watch holds over them is its load (the
    # recorded stands judge that, tests/unit/station/test_imu_stand.py)
    monkeypatch.setattr(rc.imu_stand, "why_stopped", lambda *a, **k: None)


def test_imu_stand_alone_qualifies_the_tilt_watch(tmp_path, monkeypatch, capsys):
    _short_stand(monkeypatch)
    paths = _stand_paths(tmp_path)
    assert _c7(paths) == (False, "imu_delay_bound_unapproved")  # as shipped: imu:unqualified
    before = {k: _load(getattr(paths, k)) for k in ("imu", "watch", "depth")}
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 0, capsys.readouterr()
    assert not _busy()
    imu, watch = _load(paths.imu), _load(paths.watch)
    [rec] = paths.records.glob("calib_imu-stand_*.json")
    import hashlib

    source = "real_calibrate:imu-stand:" + hashlib.sha256(rec.read_bytes()).hexdigest()[:12]
    body = json.loads(rec.read_text())
    t = imu["timing"]
    assert (t["basis"], t["decision_id"], t["measured"], t["delay_bound_s"]) == ("stand", source, False, 0.04)
    assert t["applies_to"]["profile_sha256"] == body["profile_sha256"] and (REPO / t["basis_doc"]).exists()
    w = watch["imu"]
    assert w["provenance"] == {"source": source, "measured": True, "until": None}
    assert w["level_ref_for"] == {"serial": "SN1", "mount_record": "unmeasured"}
    assert np.allclose(w["level_ref"], np.array(G) / np.linalg.norm(G), atol=1e-4)
    assert _c7(paths) == (True, None)  # no imu bypass from here on
    # nothing else of the three files moved
    for key in ("delay_bound_s", "basis", "decision_id", "basis_doc", "applies_to"):
        before["imu"]["timing"][key] = t[key]
    for key in ("level_ref", "level_ref_for", "provenance"):
        before["watch"]["imu"][key] = w[key]
    assert before == {"imu": imu, "watch": watch, "depth": _load(paths.depth)}
    assert body["result"]["mount"] == "nominal"
    raw = np.load(rec.with_name(body["raw"]["file"]))
    assert len(raw["accel_xyz"]) == body["result"]["level"]["n"] and len(raw["head_host_ns"]) > 0
    assert body["inputs"]["motion_open_host_ns"] < raw["head_host_ns"][0]
    out = capsys.readouterr().out
    assert "차 기준 중력 방향" in out and "voids: C7" in out


def test_another_camera_or_capture_or_a_later_camera_mount_closes_c7_again(tmp_path, monkeypatch):
    _short_stand(monkeypatch)
    paths = _stand_paths(tmp_path)
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 0
    assert _c7(paths, serial="SN2") == (False, "imu_level_ref_not_for_device")
    assert _c7(paths, profile="cd" * 32) == (False, "imu_delay_bound_not_for_profile")
    assert rc.main(CAMERA, paths=paths, rs=_rs()) == 0
    assert _c7(paths) == (False, "imu_level_ref_not_for_device")
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 0  # again, now on the measured mount
    level_for = _load(paths.watch)["imu"]["level_ref_for"]
    assert level_for == {"serial": "SN1", "mount_record": _load(paths.depth)["mount"]["record"]["sha12"]}
    assert _c7(paths) == (True, None)


def test_a_camera_whose_port_is_unknown_is_refused_with_nothing_written(tmp_path, monkeypatch, capsys):
    """The operating run never approves such a capture (``approvable``): a stand could not qualify it."""
    _short_stand(monkeypatch)
    paths = _stand_paths(tmp_path)
    before = (paths.imu.read_bytes(), paths.watch.read_bytes())
    assert rc.main(["imu-stand"], paths=paths, rs=_rs()) == 2
    assert "capture_unknown" in capsys.readouterr().err
    assert (paths.imu.read_bytes(), paths.watch.read_bytes()) == before


def test_a_planned_remount_clears_a_stand_taken_without_a_mount(tmp_path, monkeypatch, capsys):
    _short_stand(monkeypatch)
    paths = _stand_paths(tmp_path)
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 0
    assert rc.main(["invalidate-mount", "--serial", "OTHER"], paths=paths) == 2
    assert _c7(paths) == (True, None)
    capsys.readouterr()
    assert rc.main(["invalidate-mount"], paths=paths) == 0  # the serial taken from the stand
    out = capsys.readouterr().out
    assert "voids: C7" in out  # what hangs on the watch file, which was written too
    assert _load(paths.watch)["imu"]["level_ref_for"] == {"serial": None, "mount_record": None}
    assert _c7(paths) == (False, "imu_level_ref_not_for_device")


def test_a_stand_on_which_the_watch_stopped_is_looked_past(tmp_path, monkeypatch, capsys):
    _short_stand(monkeypatch)
    said, seen = ["clock_mismatch", None], []
    monkeypatch.setattr(rc.imu_stand, "why_stopped",
                        lambda accel, *a, **k: (seen.append((accel[0][0], accel[-1][0])), said[len(seen) - 1])[1])
    paths = _stand_paths(tmp_path)
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 0
    assert len(seen) == 2 and seen[1][0] > seen[0][1]  # another stand, not the first one's samples again
    [rec] = paths.records.glob("calib_imu-stand_*.json")
    raw = np.load(rec.with_name(json.loads(rec.read_text())["raw"]["file"]))
    assert (raw["accel_host_ns"][0], raw["accel_host_ns"][-1]) == seen[1]
    assert "한 번 더 봅니다 (clock_mismatch)" in capsys.readouterr().out


def test_the_last_stand_is_written_with_a_warning_when_the_watch_never_holds(tmp_path, monkeypatch, capsys):
    """An uneven receipt is a shortfall: told, not refused."""
    _short_stand(monkeypatch)
    monkeypatch.setattr(rc, "STAND_WAIT_S", 4.0)
    monkeypatch.setattr(rc.imu_stand, "why_stopped", lambda *a, **k: "clock_mismatch")
    monkeypatch.setattr(rc.imu_stand, "_run_source", lambda *a, **k: (0.045, "clock_mismatch"))
    paths = _stand_paths(tmp_path)
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 0
    out = capsys.readouterr().out
    assert "warning: watch_stopped: clock_mismatch" in out and "기울기 감시가 끊겼습니다" in out
    assert _c7(paths) == (True, None)


def test_neither_file_is_written_when_one_of_them_cannot_be(tmp_path, monkeypatch, capsys):
    _short_stand(monkeypatch)
    paths = _stand_paths(tmp_path)
    text = paths.watch.read_text()
    line = "  level_ref_for: {serial: null, mount_record: null}"
    assert line in text
    paths.watch.write_text(text.replace(line, "  level_ref_for:\n    serial: null\n    mount_record: null"))
    before = (paths.imu.read_bytes(), paths.watch.read_bytes())
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 2
    assert "not_a_line_value" in capsys.readouterr().err
    assert (paths.imu.read_bytes(), paths.watch.read_bytes()) == before
    assert not paths.records.exists() or not list(paths.records.glob("*imu-stand*"))


def test_a_watch_file_written_between_the_two_is_named(tmp_path, monkeypatch, capsys):
    _short_stand(monkeypatch)
    paths = _stand_paths(tmp_path)
    orig = rc.patch_config

    def patch(path, *a, **k):
        out = orig(path, *a, **k)
        if path == paths.imu:
            paths.watch.write_text(paths.watch.read_text() + "# edited\n")
        return out

    monkeypatch.setattr(rc, "patch_config", patch)
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 2
    err = capsys.readouterr().err
    assert "half_written" in err and "imu.yaml was written" in err
    assert _c7(paths) == (False, "imu_level_ref_not_for_device")  # closed until it is run again


def test_a_stand_that_got_only_its_bound_written_does_not_open_c7_on_the_older_reference(tmp_path, monkeypatch, capsys):
    """Codex 2026-12-22 P2-2: run again for another capture, the second file not writable."""
    _short_stand(monkeypatch)
    paths = _stand_paths(tmp_path)
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 0 and _c7(paths) == (True, None)
    orig = rc.patch_config

    def patch(path, *a, **k):
        if path == paths.watch:
            raise PermissionError("safety_watch.yaml.lock")
        return orig(path, *a, **k)

    monkeypatch.setattr(rc, "patch_config", patch)
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 2
    assert "half_written" in capsys.readouterr().err
    assert _c7(paths) == (False, "imu_level_ref_not_for_device")
    monkeypatch.setattr(rc, "patch_config", orig)
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 0 and _c7(paths) == (True, None)


def test_a_camera_lost_while_the_stand_is_judged_writes_nothing(tmp_path, monkeypatch, capsys):
    _short_stand(monkeypatch)
    paths = _stand_paths(tmp_path)
    before = (paths.imu.read_bytes(), paths.watch.read_bytes())
    import d435i_owner

    owners = []
    init = d435i_owner.D435iOwner.__init__
    monkeypatch.setattr(d435i_owner.D435iOwner, "__init__", lambda self, *a, **k: (owners.append(self), init(self, *a, **k))[1])
    monkeypatch.setattr(rc.imu_stand, "why_stopped", lambda *a, **k: owners[0]._on_lost("usb gone"))  # noqa: SLF001
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 2
    assert "device_lost" in capsys.readouterr().err
    assert (paths.imu.read_bytes(), paths.watch.read_bytes()) == before


def test_the_stand_is_taken_on_the_capture_the_operating_run_opens(tmp_path, monkeypatch):
    """The fingerprint the operating entry point gives on the same device and files is the one imu-stand writes."""
    import d435i_owner

    from forklift_core.sensors.camera_owner_cfg import load_camera_owner
    from forklift_core.sensors.depth_cfg import load_depth_config
    from forklift_core.sensors.imu_source import load_imu_source_config

    _short_stand(monkeypatch)
    paths = _stand_paths(tmp_path)
    assert rc.main(["imu-stand"], paths=paths, rs=_named_rs()) == 0
    imu = load_imu_source_config(paths.imu)
    held = d435i_owner.hold_d435i(load_depth_config(paths.depth), load_camera_owner(paths.camera_owner),  # as
                                  accel_hz=imu.accel_hz, gyro_hz=imu.gyro_hz, accel_gap_s=0.1,  # _hold_d435i_owner
                                  provisional_ring=True, rs=_named_rs())
    held.start()
    try:
        assert held.owner.approvable
        assert held.owner.profile_sha256 == _load(paths.imu)["timing"]["applies_to"]["profile_sha256"]
    finally:
        held.close()


def test_a_truck_that_never_stands_writes_nothing(tmp_path, monkeypatch, capsys):
    _short_stand(monkeypatch)
    monkeypatch.setattr(rc, "STAND_WAIT_S", 1.8)

    class Shaken(MotionFrame):
        def get_motion_data(self):
            s = 3.0 if self.n % 2 else -3.0
            return type("v", (), {"x": G[0] + s, "y": G[1], "z": G[2]})

    paths = _stand_paths(tmp_path)
    before = (paths.imu.read_bytes(), paths.watch.read_bytes())
    rs = _named_rs()
    rs.dev.query_sensors()[1].streamer.make = Shaken
    assert rc.main(["imu-stand"], paths=paths, rs=rs) == 2
    assert "no_stand" in capsys.readouterr().err and not _busy()
    assert (paths.imu.read_bytes(), paths.watch.read_bytes()) == before
    assert not paths.records.exists() or not list(paths.records.glob("*imu-stand*"))
