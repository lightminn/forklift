"""tools/real_calibrate.py (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.4): measurement record, one-token
config write with three-key provenance, the operating loader's check, and the mount -> level order on the shipped
files."""

import hashlib
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import real_calibrate as rc  # noqa: E402

from forklift_core.station.calibration import CalibrationRefused  # noqa: E402

sys.path.insert(0, str(REPO / "tests" / "unit" / "station"))
from test_calibration import INTR, _accel, _floor_depth, _wall_scan  # noqa: E402
from test_calibration_wheel import _trial  # noqa: E402


@pytest.fixture
def cfg(tmp_path):
    d = tmp_path / "config" / "real"
    d.mkdir(parents=True)
    for name in ("depth.yaml", "safety_watch.yaml", "lidar.yaml", "vehicle.yaml", "s10_preconditions.yaml"):
        shutil.copyfile(REPO / "config/real" / name, d / name)
    # vehicle.yaml names its chassis model relative to itself
    text = (d / "vehicle.yaml").read_text().replace("../../sim/", str(REPO / "sim") + "/")
    (d / "vehicle.yaml").write_text(text)
    rec = tmp_path / "records"
    return rc.Paths(depth=d / "depth.yaml", watch=d / "safety_watch.yaml", lidar=d / "lidar.yaml",
                    vehicle=d / "vehicle.yaml", s10=d / "s10_preconditions.yaml", records=rec)


def _load(p):
    return yaml.safe_load(Path(p).read_text())


def _record_of(paths, prov):
    cmd, sha12 = prov["source"].split(":")[1:]
    [f] = [p for p in paths.records.iterdir() if p.name.startswith(f"calib_{cmd}_") and p.suffix == ".json"]
    assert hashlib.sha256(f.read_bytes()).hexdigest()[:12] == sha12
    return json.loads(f.read_text())


def test_camera_mount_then_imu_level_on_the_shipped_files(cfg):
    frames = [_floor_depth(0.30, 20.0, seed=i) for i in range(15)]
    out = rc.run_camera_mount(cfg, frames=frames, intr=INTR, depth_scale=0.001, serial="SN9", xy=(0.10, 0.0),
                              yaw_deg=0.0, nominal_pitch_deg=20.0, rides_lift=True, lift_at_bottom=True)
    mount = _load(cfg.depth)["mount"]
    assert mount["measured"] is True and mount["rides_lift"] is True and len(mount["base_from_optical"]) == 16
    assert mount["record"] == {"serial": "SN9", "sha12": out.sha12}
    rec = _record_of(cfg, {"source": f"real_calibrate:camera-mount:{out.sha12}"})
    assert rec["command"] == "camera-mount" and rec["serial"] == "SN9"
    assert (cfg.records / rec["raw"]["file"]).exists()  # the depth frames themselves, hashed in the record

    want = np.array([0.0, -0.94, 0.34])
    rc.run_imu_level(cfg, samples=_accel(want), serial="SN9", deck_level_deg=0.2)
    imu = _load(cfg.watch)["imu"]
    assert imu["level_ref_for"] == {"serial": "SN9", "mount_record": out.sha12}
    assert imu["provenance"]["measured"] is True and set(imu["provenance"]) == {"source", "measured", "until"}
    assert np.allclose(imu["level_ref"], want / np.linalg.norm(want), atol=1e-3)


def test_imu_level_needs_the_mount_of_the_same_device(cfg):
    with pytest.raises(CalibrationRefused) as e:  # no camera-mount yet
        rc.run_imu_level(cfg, samples=_accel([0, 0, 1]), serial="SN9", deck_level_deg=0.1)
    assert e.value.code == "mount_not_measured"
    rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                        depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                        rides_lift=False, lift_at_bottom=False)
    with pytest.raises(CalibrationRefused) as e:
        rc.run_imu_level(cfg, samples=_accel([0, 0, 1]), serial="OTHER", deck_level_deg=0.1)
    assert e.value.code == "mount_other_device"


def test_camera_mount_riding_the_lift_needs_it_at_the_bottom(cfg):
    with pytest.raises(CalibrationRefused) as e:
        rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0)] * 15, intr=INTR, depth_scale=0.001, serial="SN9",
                            xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0, rides_lift=True, lift_at_bottom=False)
    assert e.value.code == "lift_not_at_bottom"


def test_invalidate_mount_clears_the_record_and_leaves_the_level_reference_stale(cfg):
    out = rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                              depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                              rides_lift=False, lift_at_bottom=False)
    rc.run_imu_level(cfg, samples=_accel([0, 0, 1]), serial="SN9", deck_level_deg=0.1)
    rc.run_invalidate_mount(cfg)
    mount = _load(cfg.depth)["mount"]
    assert mount["measured"] is False and mount["record"] == {"serial": None, "sha12": None}
    assert _load(cfg.watch)["imu"]["level_ref_for"]["mount_record"] == out.sha12  # now matches no mount record


def test_lidar_mount_writes_scan_yaw(cfg):
    scans = [_wall_scan(-5.0, 1.5, seed=i) for i in range(3)]
    rc.run_lidar_mount(cfg, scans=scans, xyz=(0.2, 0.0, 0.25), tape_yaw_deg=4.0, wall_side="front",
                       wall_dist_m=(1.0, 1.0), corner_span_m=0.4, wall_sector_deg=(-35.0, 25.0))
    mount = _load(cfg.lidar)["mount"]
    assert mount["measured"] is True and mount["xyz"] == [0.2, 0.0, 0.25]
    assert mount["yaw_deg"] == pytest.approx(5.0, abs=1e-6)


def _write_record(path, trial, *, synthetic=None, vehicle_sha="v" * 64, marks=True):
    rows = [{"t": "header", "synthetic": synthetic, "config": {"vehicle": {"sha256": vehicle_sha}}}]
    rows += [{"t": "state", **s} for s in trial.states]
    if marks:
        rows += [{"t": "marker", "host_ns": trial.start_ns, "index": 1, "label": ""},
                 {"t": "marker", "host_ns": trial.end_ns, "index": 2, "label": ""}]
    path.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    return path


def _measure_cpr(vehicle: Path, form: str):
    """wheel_counts as an S2 measurement (327680 counts per wheel revolution, as test_calibration_wheel.CPR)."""
    text = vehicle.read_text()
    a, b = text.index("wheel_counts:"), text.index("wheel_radius:")
    side = ("    counts_per_wheel_rev: 327680\n" if form == "direct"
            else "    motor_counts_per_rev: 4096\n    gear_ratio: 80.0\n")
    prov = "    provenance: {source: s2_bench, measured: true, until: null}\n"
    vehicle.write_text(text[:a] + "wheel_counts:\n  left:\n" + side + prov + "  right:\n" + side + prov + "\n"
                       + text[b:])


@pytest.mark.parametrize("form", ["direct", "product"])
def test_wheel_radius_from_record_files(cfg, tmp_path, form):
    _measure_cpr(cfg.vehicle, form)
    vsha = hashlib.sha256(cfg.vehicle.read_bytes()).hexdigest()
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(), vehicle_sha=vsha) for i in range(3)]
    old_id = rc.load_real_vehicle(cfg.vehicle).calibration_id
    out = rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs],
                              vehicle_at_record=cfg.vehicle)
    wr = _load(cfg.vehicle)["wheel_radius"]
    assert wr["left"] == pytest.approx(0.0635, rel=1e-3) and wr["right"] == pytest.approx(0.0640, rel=1e-3)
    assert wr["provenance"] == {"source": f"real_calibrate:wheel-radius:{out.sha12}", "measured": True, "until": None}
    assert any(old_id in line for line in out.invalidated)  # the calibration id moved: C12 and maps named


def test_wheel_radius_needs_measured_counts(cfg, tmp_path):
    vsha = hashlib.sha256(cfg.vehicle.read_bytes()).hexdigest()  # shipped: counts estimated (until S2)
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(), vehicle_sha=vsha) for i in range(3)]
    with pytest.raises(CalibrationRefused) as e:
        rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs], vehicle_at_record=cfg.vehicle)
    assert e.value.code == "cpr_not_measured"


@pytest.mark.parametrize("synthetic", [{"bench": "x"}, True])
def test_wheel_radius_refuses_a_record_that_is_not_plainly_real(cfg, tmp_path, synthetic):
    _measure_cpr(cfg.vehicle, "direct")
    vsha = hashlib.sha256(cfg.vehicle.read_bytes()).hexdigest()
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(), vehicle_sha=vsha, synthetic=synthetic if i == 0 else None)
            for i in range(3)]
    with pytest.raises(CalibrationRefused) as e:
        rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs], vehicle_at_record=cfg.vehicle)
    assert e.value.code == "record_not_real"


def test_wheel_radius_refuses_another_vehicle_file(cfg, tmp_path):
    _measure_cpr(cfg.vehicle, "direct")
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(), vehicle_sha="0" * 64) for i in range(3)]
    with pytest.raises(CalibrationRefused) as e:
        rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs], vehicle_at_record=cfg.vehicle)
    assert e.value.code == "vehicle_not_the_recorded_one"


def test_a_header_without_the_synthetic_key_is_refused(cfg, tmp_path):
    p = tmp_path / "r.jsonl"
    p.write_text(json.dumps({"t": "header", "config": {"vehicle": {"sha256": "x"}}}) + "\n")
    with pytest.raises(CalibrationRefused) as e:
        rc._read_record(p)
    assert e.value.code == "record_not_real"


def test_check_exit_codes(cfg):
    rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                        depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                        rides_lift=False, lift_at_bottom=False)
    g = np.array([0.0, -math.cos(math.radians(20)), -math.sin(math.radians(20))])
    rc.run_imu_level(cfg, samples=_accel(g), serial="SN9", deck_level_deg=0.1)
    same = rc.run_check(cfg, samples=_accel(g, n=300), frames=[_floor_depth(0.30, 20.0)] * 3, intr=INTR,
                        depth_scale=0.001, serial="SN9")
    assert same.code == 0
    moved = rc.run_check(cfg, samples=_accel(g, n=300), frames=[_floor_depth(0.33, 20.0)] * 3, intr=INTR,
                         depth_scale=0.001, serial="SN9")
    assert moved.code == 1
    other = rc.run_check(cfg, samples=_accel(g, n=300), frames=[_floor_depth(0.30, 20.0)] * 3, intr=INTR,
                         depth_scale=0.001, serial="OTHER")
    assert other.code == 3
