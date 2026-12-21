"""tools/real_calibrate.py (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.4): measurement record, one-token
config write with three-key provenance, the operating loader's check, and the mount -> level order on the shipped
files."""

import hashlib
import json
import math
import os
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

# near the chassis model's team-measured 0.125 m (the tool holds both radii within 10 % of it)
RADII = (0.1245, 0.1255)
# the chassis model the repository's vehicle.yaml names, as teleop_bridge writes it into a record header
CHASSIS_SHA = hashlib.sha256(
    (REPO / "config/real" / yaml.safe_load((REPO / "config/real/vehicle.yaml").read_text())["chassis_model"])
    .resolve().read_bytes()).hexdigest()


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
    # measured at the lift's lower stop, which is below the homed origin by the homing backoff: the reading there is
    # resolved at run time from the measured turns_per_m, never written as a number before S3 (plan 2026-12-07)
    assert mount["lift_at_measure"] == "lower_stop"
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


def test_camera_mount_on_a_depth_file_without_the_lift_reference_key_still_writes_the_mount(cfg):
    """Codex lower-stop round 1 P2-2: an older depth.yaml (no mount.lift_at_measure) is not refused."""
    text = cfg.depth.read_text()
    lines = [ln for ln in text.splitlines(keepends=True) if not ln.lstrip().startswith("lift_at_measure:")]
    assert len(lines) == len(text.splitlines(keepends=True)) - 1
    cfg.depth.write_text("".join(lines))
    out = rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                              depth_scale=0.001, serial="SN9", xy=(0.10, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                              rides_lift=True, lift_at_bottom=True)
    mount = _load(cfg.depth)["mount"]
    assert mount["measured"] is True and mount["record"]["sha12"] == out.sha12 and "lift_at_measure" not in mount
    rc.run_invalidate_mount(cfg)
    assert _load(cfg.depth)["mount"]["measured"] is False


def test_camera_mount_riding_the_lift_needs_it_at_the_bottom(cfg):
    with pytest.raises(CalibrationRefused) as e:
        rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0)] * 15, intr=INTR, depth_scale=0.001, serial="SN9",
                            xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0, rides_lift=True, lift_at_bottom=False)
    assert e.value.code == "lift_not_at_bottom"


def test_invalidate_mount_clears_the_record_and_leaves_the_level_reference_stale(cfg):
    out = rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                              depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                              rides_lift=False, lift_at_bottom=False)
    assert _load(cfg.depth)["mount"]["lift_at_measure"] is None  # a fixed camera has no lift reference
    rc.run_imu_level(cfg, samples=_accel([0, 0, 1]), serial="SN9", deck_level_deg=0.1)
    rc.run_invalidate_mount(cfg)
    mount = _load(cfg.depth)["mount"]
    assert mount["measured"] is False and mount["record"] == {"serial": None, "sha12": None}
    assert mount["lift_at_measure"] is None
    assert _load(cfg.watch)["imu"]["level_ref_for"]["mount_record"] == out.sha12  # now matches no mount record


def test_lidar_mount_writes_scan_yaw(cfg):
    scans = [_wall_scan(-5.0, 1.5, seed=i) for i in range(3)]
    rc.run_lidar_mount(cfg, scans=scans, xyz=(0.2, 0.0, 0.25), tape_yaw_deg=4.0, wall_side="front",
                       wall_dist_m=(1.0, 1.0), corner_span_m=0.4, wall_sector_deg=(-35.0, 25.0))
    mount = _load(cfg.lidar)["mount"]
    assert mount["measured"] is True and mount["xyz"] == [0.2, 0.0, 0.25]
    assert mount["yaw_deg"] == pytest.approx(5.0, abs=1e-6)


def _write_record(path, trial, *, synthetic=None, vehicle_sha="v" * 64, marks=True, footer=None, tag=0,
                  chassis_sha=CHASSIS_SHA):
    vehicle = {"sha256": vehicle_sha}
    if chassis_sha is not None:
        vehicle["chassis_model"] = {"path": "sim/models/dls08_measured/parameters.yaml", "sha256": chassis_sha}
    rows = [{"t": "header", "synthetic": synthetic, "config": {"vehicle": vehicle}, "tag": tag}]
    rows += [{"t": "state", **s} for s in trial.states]
    if marks:
        rows += [{"t": "marker", "host_ns": trial.start_ns, "index": 1, "label": ""},
                 {"t": "marker", "host_ns": trial.end_ns, "index": 2, "label": ""}]
    if footer is not False:
        rows.append({"t": "footer", "dropped": 0, "write_errors": 0, **(footer or {})})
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
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(radii=RADII), vehicle_sha=vsha, tag=i) for i in range(3)]
    old_id = rc.load_real_vehicle(cfg.vehicle).calibration_id
    out = rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs],
                              vehicle_at_record=cfg.vehicle)
    wr = _load(cfg.vehicle)["wheel_radius"]
    assert wr["left"] == pytest.approx(RADII[0], rel=1e-3) and wr["right"] == pytest.approx(RADII[1], rel=1e-3)
    assert wr["provenance"] == {"source": f"real_calibrate:wheel-radius:{out.sha12}", "measured": True, "until": None}
    assert any(old_id in line for line in out.invalidated)  # the calibration id moved: C12 and maps named


def test_wheel_radius_writes_with_warnings_and_records_other_faults(cfg, tmp_path, capsys):
    """Lead 2026-12-08: the left/right 3 % rule warns and the radius is written; a lift KTH's fault bits are recorded,
    not refused; both are printed and kept in the record."""
    _measure_cpr(cfg.vehicle, "product")
    vsha = hashlib.sha256(cfg.vehicle.read_bytes()).hexdigest()
    radii = (0.125, 0.125 * 1.05)
    recs = []
    for i in range(3):
        t = _trial(radii=radii)
        states = [{**s, "fault_flags": ["LIFT_SENSOR_INVALID"]} for s in t.states]
        t = type(t)(record=t.record, states=states, start_ns=t.start_ns, end_ns=t.end_ns, distance_m=t.distance_m)
        recs.append(_write_record(tmp_path / f"r{i}.jsonl", t, vehicle_sha=vsha, tag=i))
    out = rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs],
                              vehicle_at_record=cfg.vehicle)
    assert _load(cfg.vehicle)["wheel_radius"]["right"] == pytest.approx(radii[1], rel=1e-3)
    assert [w[0] for w in out.warnings] == ["left_right_ratio", "faults_recorded"]
    result = json.loads(out.record.read_text())["result"]
    assert [w[0] for w in result["warnings"]] == ["left_right_ratio"]
    assert result["faults_seen"] == ["LIFT_SENSOR_INVALID"]
    assert rc._print_outcome(out) == 0
    printed = capsys.readouterr().out
    assert "warning: left_right_ratio" in printed and "warning: faults_recorded: LIFT_SENSOR_INVALID" in printed


def test_wheel_radius_needs_measured_counts(cfg, tmp_path):
    v = _load(cfg.vehicle)
    v["wheel_counts"]["right"]["provenance"]["measured"] = False
    cfg.vehicle.write_text(yaml.safe_dump(v))
    vsha = hashlib.sha256(cfg.vehicle.read_bytes()).hexdigest()
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(radii=RADII), vehicle_sha=vsha, tag=i) for i in range(3)]
    with pytest.raises(CalibrationRefused) as e:
        rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs], vehicle_at_record=cfg.vehicle)
    assert e.value.code == "cpr_not_measured"


@pytest.mark.parametrize("synthetic", [{"bench": "x"}, True])
def test_wheel_radius_refuses_a_record_that_is_not_plainly_real(cfg, tmp_path, synthetic):
    _measure_cpr(cfg.vehicle, "direct")
    vsha = hashlib.sha256(cfg.vehicle.read_bytes()).hexdigest()
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(radii=RADII), vehicle_sha=vsha, synthetic=synthetic if i == 0 else None,
                          tag=i) for i in range(3)]
    with pytest.raises(CalibrationRefused) as e:
        rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs], vehicle_at_record=cfg.vehicle)
    assert e.value.code == "record_not_real"


def test_wheel_radius_refuses_another_vehicle_file(cfg, tmp_path):
    _measure_cpr(cfg.vehicle, "direct")
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(radii=RADII), vehicle_sha="0" * 64, tag=i) for i in range(3)]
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


def _wheel_ready(cfg, tmp_path, **kw):
    _measure_cpr(cfg.vehicle, "direct")
    vsha = hashlib.sha256(cfg.vehicle.read_bytes()).hexdigest()
    return [_write_record(tmp_path / f"r{i}.jsonl", _trial(radii=RADII), vehicle_sha=vsha, tag=i, **(kw if i == 0 else {}))
            for i in range(3)]


@pytest.mark.parametrize(("footer", "code"), [(False, "record_unclosed"), ({"dropped": 1}, "record_lossy"),
                                              ({"write_errors": 2}, "record_lossy")])
def test_wheel_radius_needs_a_clean_footer(cfg, tmp_path, footer, code):
    recs = _wheel_ready(cfg, tmp_path, footer=footer)
    with pytest.raises(CalibrationRefused) as e:
        rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs], vehicle_at_record=cfg.vehicle)
    assert e.value.code == code


def test_the_same_record_under_three_names_is_one_run(cfg, tmp_path):
    [r0, _r1, _r2] = _wheel_ready(cfg, tmp_path)
    copies = [r0] + [shutil.copyfile(r0, tmp_path / f"copy{i}.jsonl") for i in range(2)]
    with pytest.raises(CalibrationRefused) as e:
        rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in copies],
                            vehicle_at_record=cfg.vehicle)
    assert e.value.code == "duplicate_segment"


def _frame_of(cfg):
    from forklift_core.live.real_depth import base_z_from_urdf
    from forklift_core.live.real_run import chassis_reference
    from forklift_core.plant.real_vehicle import chassis_model_path

    urdf = chassis_model_path(cfg.vehicle).parent / "forklift.urdf"
    return chassis_reference(urdf)[1], base_z_from_urdf(urdf)


def test_camera_mount_stores_base_link_from_the_taped_rear_axle_position(cfg):
    out = rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                              depth_scale=0.001, serial="SN9", xy=(0.10, 0.02), yaw_deg=0.0, nominal_pitch_deg=20.0,
                              rides_lift=False, lift_at_bottom=False)
    offset, base_z = _frame_of(cfg)
    assert offset > 0.2 and 0.0 <= base_z < 0.3  # the shipped chassis model: base_link ahead of the rear axle
    m = np.array(_load(cfg.depth)["mount"]["base_from_optical"]).reshape(4, 4)
    assert m[0, 3] == pytest.approx(0.10 - offset, abs=1e-6) and m[1, 3] == pytest.approx(0.02, abs=1e-6)
    assert m[2, 3] == pytest.approx(0.30 - base_z, abs=0.003)
    rec = _record_of(cfg, {"source": f"real_calibrate:camera-mount:{out.sha12}"})
    assert rec["frame"]["rear_axle_offset_m"] == pytest.approx(offset)
    assert rec["frame"]["base_z_m"] == pytest.approx(base_z) and len(rec["frame"]["urdf_sha256"]) == 64


def _mounted_and_level(cfg):
    rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                        depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                        rides_lift=False, lift_at_bottom=False)
    g = np.array([0.0, -math.cos(math.radians(20)), -math.sin(math.radians(20))])
    rc.run_imu_level(cfg, samples=_accel(g), serial="SN9", deck_level_deg=0.1)
    return g


@pytest.mark.parametrize("bad", ["zero", "nan", "half"])
def test_check_with_a_broken_accel_sample_is_unknown(cfg, bad):
    g = _mounted_and_level(cfg)
    a = np.array(_accel(g, n=300))
    a[17] = {"zero": [0.0, 0.0, 0.0], "nan": [np.nan, 0.0, 0.0], "half": a[17] * 0.5}[bad]
    out = rc.run_check(cfg, samples=a, frames=[_floor_depth(0.30, 20.0)] * 3, intr=INTR, depth_scale=0.001,
                       serial="SN9")
    assert out.code == 3


def test_invalidate_mount_refuses_another_camera_than_the_mount_record(cfg):
    _mounted_and_level(cfg)
    before = cfg.depth.read_bytes()
    with pytest.raises(CalibrationRefused) as e:
        rc.run_invalidate_mount(cfg, serial="OTHER")
    assert e.value.code == "mount_other_device"
    assert cfg.depth.read_bytes() == before
    rc.run_invalidate_mount(cfg, serial="SN9")
    assert _load(cfg.depth)["mount"]["record"] == {"serial": None, "sha12": None}


def test_a_report_failure_after_the_write_is_told_apart(cfg, monkeypatch, capsys):
    def boom(*a, **k):
        raise OSError("s10 unreadable")

    monkeypatch.setattr(rc, "invalidated_by", boom)
    out = rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                              depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                              rides_lift=False, lift_at_bottom=False)
    assert out.status == "written" and "s10 unreadable" in out.report_error
    assert _load(cfg.depth)["mount"]["record"]["sha12"] == out.sha12
    assert rc._print_outcome(out) == 5
    assert "written" in capsys.readouterr().out


def test_voids_are_computed_from_the_bytes_replaced(cfg, monkeypatch):
    """The S10 lines name items bound to the hash of the bytes the write replaced, read under the file lock."""
    seen = {}

    def spy(kind, *, old_sha, new_sha, **kw):
        seen.update(kind=kind, old=old_sha, new=new_sha)
        return []

    before = hashlib.sha256(cfg.lidar.read_bytes()).hexdigest()
    monkeypatch.setattr(rc, "invalidated_by", spy)
    rc.run_lidar_mount(cfg, scans=[_wall_scan(-5.0, 1.5, seed=i) for i in range(3)], xyz=(0.2, 0.0, 0.25),
                       tape_yaw_deg=4.0, wall_side="front", wall_dist_m=(1.0, 1.0), corner_span_m=0.4,
                       wall_sector_deg=(-35.0, 25.0))
    assert seen == {"kind": "lidar", "old": before, "new": hashlib.sha256(cfg.lidar.read_bytes()).hexdigest()}


# --- Codex 5a round 2 P2-5: the bytes hashed are the bytes used ----------------------------------------------------------
def test_wheel_radius_reads_the_vehicle_file_and_each_record_once(cfg, tmp_path, monkeypatch):
    """Each input is read once and hashed, parsed and loaded from that one read: a file replaced after it was read
    (a second open finds other bytes) changes nothing -- the result and the recorded hashes are the first bytes'."""
    import builtins
    import io

    _measure_cpr(cfg.vehicle, "direct")
    at = cfg.vehicle.parent / "vehicle_at.yaml"  # beside it: relative references resolve alike
    shutil.copyfile(cfg.vehicle, at)
    vsha = hashlib.sha256(at.read_bytes()).hexdigest()
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(radii=RADII), vehicle_sha=vsha, tag=i) for i in range(3)]
    rec_sha = {str(r): hashlib.sha256(r.read_bytes()).hexdigest() for r in recs}
    # what a second open would find: twice the counts per revolution, records of another radius
    swaps = {str(at): at.read_text().replace("counts_per_wheel_rev: 327680", "counts_per_wheel_rev: 655360").encode()}
    for i, r in enumerate(recs):
        other = _write_record(tmp_path / f"other{i}.jsonl", _trial(radii=(0.11, 0.11)), vehicle_sha=vsha, tag=i)
        swaps[str(r)] = other.read_bytes()
    opens = {}
    real_open = io.open

    def racing_open(file, mode="r", *a, **kw):
        key = str(file)
        if key in swaps and "w" not in mode and "a" not in mode:
            opens[key] = opens.get(key, 0) + 1
            if opens[key] == 2:
                with real_open(key, "wb") as f:
                    f.write(swaps[key])
        return real_open(file, mode, *a, **kw)

    monkeypatch.setattr(io, "open", racing_open)
    monkeypatch.setattr(builtins, "open", racing_open)
    out = rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs], vehicle_at_record=at)
    monkeypatch.undo()
    assert all(n == 1 for n in opens.values()), opens
    wr = _load(cfg.vehicle)["wheel_radius"]
    assert wr["left"] == pytest.approx(RADII[0], rel=1e-3) and wr["right"] == pytest.approx(RADII[1], rel=1e-3)
    body = json.loads(out.record.read_text())
    assert body["inputs"]["records_sha256"] == rec_sha and body["inputs"]["vehicle_at_record"]["sha256"] == vsha


def test_invalidate_mount_does_not_clear_a_record_written_while_it_ran(cfg, monkeypatch):
    """Codex 5a round 2 P2-6: another camera's camera-mount (under its own lock) writes its record after this
    invalidate-mount read depth.yaml: the patch is refused under the file lock instead of clearing that record."""
    from forklift_core.station.config_patch import ConfigPatchRefused, patch_config

    _mounted_and_level(cfg)
    real = rc._write_record

    def and_meanwhile(paths, command, body, raw):
        out = real(paths, command, body, raw)
        if command == "invalidate-mount":
            patch_config(cfg.depth, {("mount", "record"): {"serial": "SN7", "sha12": "a" * 12}})
        return out

    monkeypatch.setattr(rc, "_write_record", and_meanwhile)
    with pytest.raises((ConfigPatchRefused, CalibrationRefused)) as e:
        rc.run_invalidate_mount(cfg, serial="SN9")
    assert e.value.code == "changed_since_read"
    assert _load(cfg.depth)["mount"]["record"] == {"serial": "SN7", "sha12": "a" * 12}


def test_a_new_records_folder_is_synced_into_its_parent(cfg, monkeypatch):
    """Codex 5a round 2 P2-7: a records folder made by this write is synced into its parent (and any folder made
    above it into its own), so the evidence survives a crash before the configuration names it."""
    assert not cfg.records.exists()
    cfg_new = cfg._replace(records=cfg.records / "a" / "b")
    synced = []
    real = rc._fsync_path
    monkeypatch.setattr(rc, "_fsync_path", lambda path: (synced.append(Path(path)), real(path))[1])
    rc.run_camera_mount(cfg_new, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                        depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                        rides_lift=False, lift_at_bottom=False)
    for folder in (cfg.records.parent, cfg.records, cfg.records / "a", cfg.records / "a" / "b"):
        assert folder in synced, (folder, synced)


@pytest.mark.parametrize("ref", [[0.0, 0.0, 0.0], [0.0, 0.0, ".nan"]])
def test_check_with_a_stored_level_reference_the_watch_would_refuse_is_unknown(cfg, ref):
    """Codex 5a round 2 P3: the stored imu settings are read as the watch reads them (imu_config_from)."""
    g = _mounted_and_level(cfg)
    text = cfg.watch.read_text()
    a = text.index("level_ref: [")
    b = text.index("]", a)
    cfg.watch.write_text(text[:a] + "level_ref: [" + ", ".join(str(v) for v in ref) + text[b:])
    out = rc.run_check(cfg, samples=np.array(_accel(g, n=300)), frames=[_floor_depth(0.30, 20.0)] * 3, intr=INTR,
                       depth_scale=0.001, serial="SN9")
    assert out.code == 3 and any("level_ref" in line for line in out.lines)



def test_a_records_folder_another_process_made_is_still_synced_into_its_parents(cfg, monkeypatch):
    """Codex 5a round 3 P2-4: another calibration made the folder and stopped before syncing its parent; this one
    sees it exist and still syncs every folder's entry above the records it writes."""
    (cfg.records / "a" / "b").mkdir(parents=True)
    cfg_new = cfg._replace(records=cfg.records / "a" / "b")
    synced = []
    real = rc._fsync_path
    monkeypatch.setattr(rc, "_fsync_path", lambda path: (synced.append(Path(path)), real(path))[1])
    rc.run_camera_mount(cfg_new, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                        depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                        rides_lift=False, lift_at_bottom=False)
    for folder in (cfg.records.parent, cfg.records, cfg.records / "a", cfg.records / "a" / "b"):
        assert folder in synced, (folder, synced)


def test_imu_level_patches_only_the_bytes_it_judged_with(cfg, monkeypatch):
    """Codex 5a round 3 P2-2: level_tol_deg read, then the file changed before the hash -- refused, not written."""
    from forklift_core.station.config_patch import ConfigPatchRefused

    rc.run_camera_mount(cfg, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                        depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                        rides_lift=False, lift_at_bottom=False)
    real = rc.cal.level_reference

    def meanwhile(*a, **kw):
        text = cfg.watch.read_text()
        cfg.watch.write_text(text.replace("level_tol_deg: 5.0", "level_tol_deg: 2.5"))
        return real(*a, **kw)

    monkeypatch.setattr(rc.cal, "level_reference", meanwhile)
    assert "level_tol_deg: 5.0" in cfg.watch.read_text()
    with pytest.raises((ConfigPatchRefused, CalibrationRefused)) as e:
        rc.run_imu_level(cfg, samples=_accel([0, 0, 1]), serial="SN9", deck_level_deg=0.1)
    assert e.value.code == "changed_since_read"


def test_wheel_radius_resolves_the_chassis_model_from_the_vehicle_files_real_place(cfg, tmp_path):
    """Codex 5a round 3 P2-3: --vehicle-at-record given as a link elsewhere: its chassis_model still resolves from the
    file it points at, as the loader does."""
    _measure_cpr(cfg.vehicle, "direct")
    # relative to the vehicle file, as in the repository (the fixture made it absolute): resolved beside the link it
    # would miss, so only the target's folder finds it (Codex 5a round 4 P3)
    models = tmp_path / "models"
    models.mkdir()
    shutil.copyfile(REPO / "sim/models/dls08_measured/parameters.yaml", models / "parameters.yaml")
    text = cfg.vehicle.read_text()
    line = next(x for x in text.splitlines() if x.startswith("chassis_model:"))
    cfg.vehicle.write_text(text.replace(line, "chassis_model: ../../models/parameters.yaml"))
    vsha = hashlib.sha256(cfg.vehicle.read_bytes()).hexdigest()
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    assert not (elsewhere / "../../models/parameters.yaml").resolve().exists()
    link = elsewhere / "vehicle_at.yaml"
    link.symlink_to(cfg.vehicle)
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(radii=RADII), vehicle_sha=vsha, tag=i) for i in range(3)]
    out = rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs], vehicle_at_record=link)
    assert out.status == "written"


@pytest.mark.parametrize("chassis_sha", ["c" * 64, None])
def test_wheel_radius_refuses_records_made_with_another_chassis_model(cfg, tmp_path, chassis_sha):
    """Codex 5a round 4 P2-1: vehicle.yaml unchanged but the chassis model it names changed (its radius is the 10 %
    band's centre) -- the records' header names the model they were made with; another or none is refused."""
    _measure_cpr(cfg.vehicle, "direct")
    vsha = hashlib.sha256(cfg.vehicle.read_bytes()).hexdigest()
    before = cfg.vehicle.read_bytes()
    recs = [_write_record(tmp_path / f"r{i}.jsonl", _trial(radii=RADII), vehicle_sha=vsha, tag=i,
                          chassis_sha=chassis_sha) for i in range(3)]
    with pytest.raises(CalibrationRefused) as e:
        rc.run_wheel_radius(cfg, trials=[rc.TrialArg(str(r), 1, 2, 2.0) for r in recs], vehicle_at_record=cfg.vehicle)
    assert e.value.code == "chassis_model_not_the_recorded_one"
    assert cfg.vehicle.read_bytes() == before


def _camera_mount(paths):
    return rc.run_camera_mount(paths, frames=[_floor_depth(0.30, 20.0, seed=i) for i in range(15)], intr=INTR,
                               depth_scale=0.001, serial="SN9", xy=(0.1, 0.0), yaw_deg=0.0, nominal_pitch_deg=20.0,
                               rides_lift=False, lift_at_bottom=False)


def test_records_sync_stops_at_the_first_folder_another_user_owns(cfg, monkeypatch, tmp_path):
    """Codex 5a round 4 P2-2, round 5 P2: the walk is bounded -- a folder another user owns (/home, a container's
    root) was made by its owner before this tool; the entries of the folders this user owns (which this user's tools
    may have made) are synced into their parents, whoever owns the parent (a group-writable shared folder)."""
    cfg_new = cfg._replace(records=cfg.records / "a" / "b")
    synced = []
    real = rc._fsync_path
    monkeypatch.setattr(rc, "_fsync_path", lambda path: (synced.append(Path(path)), real(path))[1])
    monkeypatch.setattr(rc, "_owned", lambda path: tmp_path in Path(path).parents)
    _camera_mount(cfg_new)
    assert cfg.records / "a" in synced and cfg.records in synced and tmp_path in synced
    assert not any(p in tmp_path.parents for p in synced), synced


def test_a_records_folder_made_in_another_users_shared_folder_is_synced_into_it(cfg, monkeypatch, tmp_path):
    """Codex 5a round 5 P2: /shared owned by root:robot, the calibration user makes /shared/calibration by group
    permission -- that new folder's entry in /shared is synced (not skipped because /shared is not this user's); the
    walk ends at /shared, which this call did not make."""
    (cfg.records / "a").mkdir(parents=True)
    cfg_new = cfg._replace(records=cfg.records / "a" / "b")
    synced = []
    real = rc._fsync_path
    monkeypatch.setattr(rc, "_fsync_path", lambda path: (synced.append(Path(path)), real(path))[1])
    monkeypatch.setattr(rc, "_owned", lambda path: Path(path) == cfg.records / "a" / "b")
    _camera_mount(cfg_new)
    assert cfg.records / "a" in synced
    assert cfg.records not in synced, synced


@pytest.mark.parametrize("err", [OSError(5, "Input/output error"), PermissionError(13, "Permission denied")])
def test_a_records_folder_entry_that_cannot_be_synced_refuses_before_anything_is_written(cfg, monkeypatch, err):
    """Codex 5a round 4 P2-2: below the bound every folder entry must reach the disk; a sync that fails (EACCES on
    a write-only parent included) refuses before the record or the configuration is written."""
    cfg_new = cfg._replace(records=cfg.records / "a" / "b")
    before = cfg.depth.read_bytes()
    real = rc._fsync_path

    def failing(path):
        if Path(path) == cfg.records:
            raise err
        return real(path)

    monkeypatch.setattr(rc, "_fsync_path", failing)
    with pytest.raises(CalibrationRefused) as e:
        _camera_mount(cfg_new)
    assert e.value.code == "records_not_durable"
    assert cfg.depth.read_bytes() == before
    assert not any((cfg.records / "a" / "b").iterdir())


def test_records_sync_never_climbs_out_of_a_mount_root(cfg, monkeypatch, tmp_path):
    """Codex 5a round 6 P2: a prepared mount root (the container's bind-mounted /workspace, /vault/session under a
    0711 /vault) is where the walk ends: its own entry lives on the filesystem above, which this tool may not even
    open -- syncing it there would refuse a calibration whose records are durable inside the mount."""
    (cfg.records / "a").mkdir(parents=True)
    cfg_new = cfg._replace(records=cfg.records / "a" / "b")
    synced = []
    real = rc._fsync_path

    def fsync(path):
        if Path(path) == tmp_path:
            raise PermissionError(13, "Permission denied")
        synced.append(Path(path))
        return real(path)

    monkeypatch.setattr(rc, "_fsync_path", fsync)
    monkeypatch.setattr(rc, "_is_mount", lambda path, points=None: Path(path) == cfg.records.resolve())
    _camera_mount(cfg_new)
    assert cfg.records / "a" in synced and cfg.records in synced
    assert tmp_path not in synced


def test_mount_points_come_from_mountinfo_with_escapes():
    """Codex 5a round 7 P2: the kernel's mount table, octal escapes undone (a space is \\040)."""
    data = (b"22 1 259:2 / / rw,relatime shared:1 - ext4 /dev/nvme0n1p2 rw\n"
            b"61 22 259:2 /home/u/sess /vault/my\\040session rw,relatime - ext4 /dev/nvme0n1p2 rw\n"
            # round 8 P2-2: a no-break space is not a separator, and a byte that is not UTF-8 is still a path
            b"62 22 259:2 /x /vault/nb\xc2\xa0sp rw - ext4 /dev/nvme0n1p2 rw\n"
            b"63 22 259:2 /y /vault/raw\xff rw - ext4 /dev/nvme0n1p2 rw\n")
    assert rc._parse_mountinfo(data) == {"/", "/vault/my session", "/vault/nb\u00a0sp",
                                         os.fsdecode(b"/vault/raw\xff")}


def test_a_bind_mount_inside_the_same_filesystem_ends_the_walk(cfg, monkeypatch, tmp_path):
    """Codex 5a round 7 P2: os.path.ismount() misses a bind mount of a folder from the same filesystem (same device
    number); the mount table names it, and the walk ends there."""
    (cfg.records / "a").mkdir(parents=True)
    cfg_new = cfg._replace(records=cfg.records / "a" / "b")
    synced = []
    real = rc._fsync_path

    def fsync(path):
        if Path(path) == tmp_path:
            raise PermissionError(13, "Permission denied")
        synced.append(Path(path))
        return real(path)

    monkeypatch.setattr(rc, "_fsync_path", fsync)
    monkeypatch.setattr(rc, "_mount_points", lambda: {str(cfg.records.resolve())})
    _camera_mount(cfg_new)
    assert cfg.records.resolve() in synced and tmp_path.resolve() not in synced


def test_a_mount_reached_through_a_link_still_ends_the_walk(cfg, monkeypatch, tmp_path):
    """Codex 5a round 8 P2-1: the mount table records real paths; the records folder named through a link (or ..)
    is walked by its real path, so the same mount ends the walk."""
    (cfg.records / "a").mkdir(parents=True)
    alias = tmp_path / "alias"
    alias.symlink_to(cfg.records)
    cfg_new = cfg._replace(records=alias / "a" / "b")
    synced = []
    real = rc._fsync_path

    def fsync(path):
        if Path(path).resolve() == tmp_path.resolve():
            raise PermissionError(13, "Permission denied")
        synced.append(Path(path))
        return real(path)

    monkeypatch.setattr(rc, "_fsync_path", fsync)
    monkeypatch.setattr(rc, "_mount_points", lambda: {str(cfg.records.resolve())})
    _camera_mount(cfg_new)
    assert cfg.records.resolve() in synced


def test_os_path_ismount_only_stands_in_when_the_table_cannot_be_read(monkeypatch, tmp_path):
    """Codex 5a round 8 P3: a table read is the answer; ismount only when it is None (unreadable)."""
    monkeypatch.setattr(rc.os.path, "ismount", lambda path: True)
    assert rc._is_mount(tmp_path, set()) is False
    assert rc._is_mount(tmp_path, None) is True


def test_the_records_folder_is_made_and_written_at_the_same_real_path(cfg, tmp_path):
    """Codex 5a round 9 P2: --records pending/../calibration with pending missing -- the folder is made at its real
    path, and the record is written there too (not through the missing pending)."""
    cfg_new = cfg._replace(records=tmp_path / "pending" / ".." / "calibration")
    out = _camera_mount(cfg_new)
    assert out.status == "written"
    assert list((tmp_path / "calibration").glob("calib_camera-mount_*.json"))

