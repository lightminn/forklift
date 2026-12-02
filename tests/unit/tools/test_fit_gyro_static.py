import math

import numpy as np
import pytest
import yaml

from tools import fit_gyro_static as fit

FS = 400.0


def test_white_noise_density_is_recovered():
    rng = np.random.default_rng(1)
    density = 0.01  # deg/s/sqrt(Hz)
    rate = rng.normal(0.0, density * math.sqrt(FS), 400 * 1800)
    taus, adev = fit.allan_deviation(rate, FS)
    assert fit.noise_density(taus, adev) == pytest.approx(density, rel=0.1)


def test_a_constant_bias_does_not_change_the_allan_deviation_and_is_its_mean():
    rng = np.random.default_rng(2)
    rate = rng.normal(0.0, 0.2, 400 * 600)
    taus, a = fit.allan_deviation(rate, FS)
    _, b = fit.allan_deviation(rate + 0.21, FS)
    assert np.allclose(a, b)
    assert fit.segment_bias(rate + 0.21) == pytest.approx(0.21, abs=0.002)


def test_the_random_walk_bound_covers_a_true_random_walk():
    rng = np.random.default_rng(3)
    k = 0.002  # deg/s/sqrt(s)
    n = 400 * 3600
    walk = np.cumsum(rng.normal(0.0, k / math.sqrt(FS), n))
    rate = walk + rng.normal(0.0, 0.01 * math.sqrt(FS), n)
    taus, adev = fit.allan_deviation(rate, FS)
    bound = fit.random_walk_bound(taus, adev)
    assert bound >= k * 0.9  # conservative: not under the true walk
    assert bound <= k * 3.0  # and not a loose one when the walk dominates long tau


def test_the_lsb_is_the_smallest_step():
    rate = np.array([0.0, 0.1, 0.2, -0.1, 0.3, 0.1]) + 0.0
    assert fit.lsb(rate) == pytest.approx(0.1)


def test_a_warm_up_ramp_is_measured_against_the_settled_mean():
    t = np.arange(0, 3600, 1 / 50.0)
    drift = 0.013 * np.clip(1 - t / 1800.0, 0, None)  # 0.013 deg/s settling linearly over 30 min
    rate = 0.2 + drift
    out = fit.warm_up(t, rate, settled_from_s=1800.0, minute_s=60.0, tolerance_dps=0.002)
    assert out["change_dps"] == pytest.approx(0.013, abs=0.001)
    assert 1500.0 <= out["settle_s"] <= 1800.0


def test_device_timestamps_are_unwrapped_at_2_to_the_32_microseconds():
    us = np.arange(0, 6000e6, 2500.0)  # 6000 s at 400 Hz, microseconds
    wrapped = np.mod(us, 2.0**32)
    t = fit.device_seconds(wrapped)
    assert t[-1] == pytest.approx(us[-1] * 1e-6)
    assert np.all(np.diff(t) > 0)


def test_a_bias_that_never_settles_reports_the_record_end():
    t = np.arange(0, 3600, 1 / 50.0)
    rate = 0.2 + 0.02 * (t / 3600.0)  # still drifting at the end
    out = fit.warm_up(t, rate, settled_from_s=1800.0, minute_s=60.0, tolerance_dps=0.002)
    assert out["settled"] is False
    assert out["settle_s"] == pytest.approx(3600.0, abs=60.0)


def test_an_exponential_warm_up_is_fitted():
    rng = np.random.default_rng(4)
    t = np.arange(0, 7200, 1 / 20.0)
    rate = -0.19 - 0.03 * np.exp(-t / 900.0) + rng.normal(0, 0.05, len(t))
    out = fit.warm_up_exponential(t, rate)
    assert out["amplitude_dps"] == pytest.approx(-0.03, abs=0.003)
    assert out["tau_s"] == pytest.approx(900.0, rel=0.2)
    assert out["settled_dps"] == pytest.approx(-0.19, abs=0.002)


def test_the_model_file_is_a_gyro_model_with_provenance():
    values = {"scale": 0.01, "initial_bias_dps": 0.25, "temperature_dps": 0.013, "temperature_s": 1800.0,
              "random_walk_dps_rts": 0.0003, "noise_dps_rthz": 0.0115, "lsb_dps": 0.1, "range_dps": 1000.0,
              "mount_error_deg": 1.0, "zupt_s": 0.5, "zupt_k": 4.0, "gap_s": 0.05}
    text = fit.model_text(values, {k: "test" for k in values}, header="a header")
    data = yaml.safe_load(text)
    assert data["format"] == "gyro_model/1"
    assert {k: data[k] for k in values} == values
    assert text.startswith("# a header")


# --- gyro plan v5 (G4): a recorder file, a short record, temperature, the up axis, the turns' scale ----------------------

FOOTER = {"t": "footer", "stop": "seconds", "dropped": 0, "write_errors": 0, "unwritten": 0, "depth_frames": 9000}


def _record(path, t, gyro_rad_s, *, accel=None, temps=(), dev_us=True, footer=FOOTER):
    """An imu_record/1 file: gyro rows at times ``t`` (s), optional accel rows at the same times, temperature rows
    [(t_s, value)]; host time = device time + 7 s."""
    import json

    lines = [{"t": "header", "schema": "imu_record/1", "host_clock": "monotonic", "host_boot_id": "b",
              "device": "RealSense D435I", "serial": "S1", "firmware": "5.15.1.55", "sdk": "2.59.2",
              "start_wall": 1795346867.5}]
    for k, (ti, g) in enumerate(zip(t, gyro_rad_s, strict=True)):
        us = int(round(ti * 1e6))
        host = (us + 7_000_000) * 1000
        lines.append({"t": "imu", "s": "g", "dev_us": us % (1 << 32) if dev_us else None, "ts_ms": us / 1000.0,
                      "dom": "hardware_clock", "host_ns": host, "x": g[0], "y": g[1], "z": g[2]})
        if accel is not None:
            a = accel[k]
            lines.append({"t": "imu", "s": "a", "dev_us": (us + 100) % (1 << 32) if dev_us else None,
                          "ts_ms": (us + 100) / 1000.0, "dom": "hardware_clock", "host_ns": host + 100_000,
                          "x": a[0], "y": a[1], "z": a[2]})
    for ti, v in temps:
        lines.append({"t": "temp", "host_ns": int(round((ti + 7.0) * 1e9)), "asic_temperature": v})
    if footer is not None:
        lines.append(footer)
    path.write_text("".join(json.dumps(r) + "\n" for r in lines))
    return path


def test_the_detrended_allan_of_a_short_record_does_not_read_the_warm_up_as_a_walk():
    rng = np.random.default_rng(5)
    fs, density = 100.0, 0.012
    t = np.arange(0, 1800, 1 / fs)
    rate = 0.2 + 0.03 * np.exp(-t / 450.0) + rng.normal(0, density * math.sqrt(fs), len(t))
    plain = fit.analyse(t, np.column_stack([rate] * 3), settled_from_s=0.0)["axes"]["x"]
    detr = fit.analyse(t, np.column_stack([rate] * 3), settled_from_s=0.0, detrend=True)["axes"]["x"]
    assert detr["noise_density_dps_rthz"] == pytest.approx(density, rel=0.1)
    # white noise alone leaves a bound near density x sqrt(3) / tau_max (tau_max = 200 s here, 1.0e-4): a 30-minute
    # record cannot resolve a walk below about that; the warm-up left in more than doubles it
    assert detr["random_walk_bound_dps_rts"] < 2.0e-4
    assert detr["random_walk_bound_dps_rts"] < plain["random_walk_bound_dps_rts"] / 2
    assert detr["settled_bias_dps"] == pytest.approx(0.2, abs=0.003)  # the fitted asymptote, not the record mean
    assert detr["allan_on"] == "detrended" and plain["allan_on"] == "settled"


def test_the_bias_against_temperature_is_a_slope_per_kelvin():
    rng = np.random.default_rng(6)
    t = np.arange(0, 1800, 0.05)
    temp_t = np.arange(0, 1800, 60.0)
    temp = 30.0 + 8.0 * (1 - np.exp(-temp_t / 500.0))
    rate = 0.2 + 0.015 * (np.interp(t, temp_t, temp) - 30.0) + rng.normal(0, 0.05, len(t))
    out = fit.temperature_fit(t, rate, temp_t, temp)
    assert out["slope_dps_per_k"] == pytest.approx(0.015, rel=0.1)
    assert out["span_k"] == pytest.approx(temp.max() - temp.min())


def test_the_up_axis_from_gravity_against_the_nominal_mount():
    pitch = 0.10
    up = np.array([math.sin(math.radians(0.5)), -math.cos(pitch), -math.sin(pitch)])
    up /= np.linalg.norm(up)
    rng = np.random.default_rng(7)
    accel = 9.80665 * up + rng.normal(0, 0.02, (2000, 3))
    out = fit.up_axis(np.arange(2000) / 200.0, accel, nominal_pitch_rad=pitch)
    assert out["angle_to_nominal_deg"] == pytest.approx(0.5, abs=0.05)
    assert np.allclose(fit.nominal_up(pitch), [0.0, -math.cos(pitch), -math.sin(pitch)])


def test_the_mount_needs_the_accelerometer_sign_settled_and_a_plausible_angle():
    pitch = 0.10
    t = np.arange(4000) / 200.0
    rng = np.random.default_rng(9)
    reading_down = fit.up_axis(t, -9.80665 * fit.nominal_up(pitch) + rng.normal(0, 0.02, (4000, 3)))
    assert reading_down["angle_to_nominal_deg"] > 179.0  # like the 10-23 desk record's 177 deg
    with pytest.raises(ValueError, match="give the table turns"):
        fit.resolve_mount(reading_down, None)
    plain = fit.up_axis(t, 9.80665 * fit.nominal_up(pitch) + rng.normal(0, 0.02, (4000, 3)))
    with pytest.raises(ValueError, match="not settled"):  # near the nominal is no proof of the sign either
        fit.resolve_mount(plain, None)
    settled = fit.resolve_mount(reading_down, {"accel_reversed": True})
    assert settled["angle_to_nominal_deg"] < 1.0 and settled["accel_reversed"] is True
    assert settled["sign_from"] == "the table turns"
    assert fit.resolve_mount(plain, {"accel_reversed": False})["angle_to_nominal_deg"] < 1.0
    with pytest.raises(ValueError, match="more than 20"):
        fit.resolve_mount(plain, {"accel_reversed": True})  # the turns say reversed: this one is then upside down
    tilted = fit.up_axis(t, 9.80665 * fit.nominal_up(pitch + math.radians(30)) + rng.normal(0, 0.02, (4000, 3)))
    with pytest.raises(ValueError, match="more than 20"):
        fit.resolve_mount(tilted, {"accel_reversed": False})


def test_the_nominal_up_is_the_runners_vertical_rate_axis():
    """gyro.vertical_rate(R, w) = (R w)_z with R = vehicle <- IMU: the IMU-frame axis it reads is R^T e_z, and for the
    camera pitched down by p (optical x right, y down, z forward) that is (0, -cos p, -sin p)."""
    from forklift_core.localization.gyro import rot_y, vertical_rate

    p = 0.10
    level = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])  # vehicle <- optical, looking ahead
    r = rot_y(p) @ level
    for w in np.eye(3):
        assert vertical_rate(r, w) == pytest.approx(float(fit.nominal_up(p) @ w), abs=1e-12)


def test_a_recorder_file_runs_end_to_end_into_a_loadable_model(tmp_path):
    from forklift_core.localization.gyro import GyroModel

    rng = np.random.default_rng(8)
    fs, n = 100.0, 100 * 1200
    t = np.arange(n) / fs
    up = fit.nominal_up(0.10)
    gyro = np.radians(np.round((np.array([-0.19, -0.25, 0.09]) + 0.02 * np.exp(-t / 300.0)[:, None]
                                + np.outer(0.03 * np.exp(-t / 40.0), [1.0, 0.0, 0.0])  # a fast x transient
                                + rng.normal(0, 0.012 * math.sqrt(fs), (n, 3))) / 0.1) * 0.1)  # 0.1 deg/s LSB
    accel = 9.80665 * up + rng.normal(0, 0.02, (n, 3))
    rec = _record(tmp_path / "s.jsonl", t, gyro, accel=accel, temps=[(s, 30.0 + s / 120.0) for s in range(0, 1200, 60)],
                  dev_us=False)
    rt = np.arange(0, 60, 0.01)
    remount = _record(tmp_path / "re.jsonl", rt, np.radians(0.2 + rng.normal(0, 0.1, (len(rt), 3))),
                      accel=9.80665 * up + rng.normal(0, 0.02, (len(rt), 3)))
    turns = tmp_path / "turns.json"
    turns.write_text('{"scale": 0.0123, "scale_sigma": 0.0004, "record": "turns.jsonl", "turns": 6, '
                     '"consistent": true, "accel_reversed": false, "header": {"serial": "S1"}, "closed": true, '
                     '"per_turn": [{"scale": 0.0123, "sign_matches_operator": true}]}')
    out_json, out_model = tmp_path / "fit.json", tmp_path / "m.yaml"
    assert fit.main([str(rec), "--out-json", str(out_json), "--out-model", str(out_model), "--detrend-warmup",
                     "--settled-from-s", "0", "--turns", str(turns), "--mount-from-record",
                     "--nominal-pitch-rad", "0.10", "--min-seconds", "1000", "--remount", str(remount)]) == 0
    model, _ = GyroModel.load(out_model)
    assert model.scale == pytest.approx(0.0123)
    assert model.noise_dps_rthz == pytest.approx(0.012, rel=0.15)
    # the vehicle-yaw axis' bias (the projection on the up), not the largest axis' 0.25
    assert model.initial_bias_dps == pytest.approx(abs(float(up @ [-0.19, -0.25, 0.09])), abs=0.003)
    assert model.mount_error_deg < 0.2  # recorded on the nominal mount
    # the ramp is the vehicle-yaw axis' warm-up (x is level here), not the steeper x transient
    assert 150.0 < model.temperature_s < 600.0
    assert model.temperature_dps == pytest.approx(0.02 * (math.cos(0.1) + math.sin(0.1)), rel=0.3)
    text = out_model.read_text()
    assert "turns.jsonl" in text and "S1" in text and "ts_ms:hardware_clock" in text
    import json

    a = json.loads(out_json.read_text())
    assert a["axes"]["up"]["noise_density_dps_rthz"] > 0  # the vehicle-yaw axis reported beside x, y, z
    assert "asic_temperature" in a["temperature"]


def _short(tmp_path, name, *, seconds=120.0, footer=FOOTER):
    rng = np.random.default_rng(11)
    t = np.arange(0, seconds, 0.01)
    gyro = np.radians(0.2 + rng.normal(0, 0.1, (len(t), 3)))
    accel = 9.80665 * fit.nominal_up(0.10) + rng.normal(0, 0.02, (len(t), 3))
    return _record(tmp_path / name, t, gyro, accel=accel, footer=footer)


def test_a_record_that_is_not_a_g4_static_record_is_named_and_refused(tmp_path):
    _, _, meta, extras = fit.load_record(_short(tmp_path, "ok.jsonl"))
    assert fit.check_record(meta, extras, min_seconds=100.0) == []
    _, _, meta, extras = fit.load_record(_short(tmp_path, "open.jsonl", footer=None))
    assert any("no footer" in r for r in fit.check_record(meta, extras, min_seconds=100.0))
    bad = {**FOOTER, "stop": "stalled", "dropped": 3, "depth_frames": 0}
    _, _, meta, extras = fit.load_record(_short(tmp_path, "bad.jsonl", footer=bad))
    reasons = " | ".join(fit.check_record(meta, extras))
    for word in ("stalled", "dropped 3", "depth frames 0", "under 1800 s"):
        assert word in reasons
    out = [str(tmp_path / "bad.jsonl"), "--out-json", str(tmp_path / "f.json"), "--out-model", str(tmp_path / "m.yaml"),
           "--detrend-warmup", "--settled-from-s", "0"]
    with pytest.raises(SystemExit):
        fit.main(out)
    assert fit.main([*out, "--waive"]) == 0
    assert "RECORD CHECK WAIVED" in (tmp_path / "m.yaml").read_text()


def test_turns_that_disagree_miscount_or_come_from_another_camera_fall_back_alone():
    good = {"scale": 0.011, "consistent": True, "per_turn": [{"scale": 0.011, "sign_matches_operator": True}],
            "header": {"serial": "S1"}, "accel_reversed": False, "closed": True}
    assert fit.check_turns(good, "S1") == []
    bad = {"scale": -0.333, "consistent": False,
           "per_turn": [{"scale": -0.333, "sign_matches_operator": False}], "header": {"serial": "S2"}}
    reasons = " | ".join(fit.check_turns(bad, "S1"))
    for word in ("consistent false", "not the operator's", "miscounted", "camera S2"):
        assert word in reasons


def test_a_warm_up_with_no_time_constant_in_the_record_falls_back_to_its_straight_slope():
    rng = np.random.default_rng(12)
    t = np.arange(0, 1800, 0.05)
    rate = 0.1 + 1.0e-4 * t + rng.normal(0, 0.05, len(t))  # a drift straight through: tau pins at the record length
    exp = fit.warm_up_exponential(t, rate)
    assert exp["tau_at_edge"] and exp["linear_slope_dps_per_s"] == pytest.approx(1.0e-4, rel=0.05)
    analysis = fit.analyse(t, np.column_stack([rate] * 3), settled_from_s=0.0, detrend=True)
    values, prov = fit.model_from(analysis, "r")
    assert values["temperature_s"] == pytest.approx(analysis["duration_s"], abs=0.1)
    assert values["temperature_dps"] / values["temperature_s"] == pytest.approx(1.0e-4, rel=0.05)
    assert "grid's edge" in prov["temperature_dps"]
    assert values["warm_up"] == "linear" and values["rate_source"] == "pose_delta"  # gyro plan v5 A1, A2


def test_a_camera_remounted_off_its_marks_refuses_the_mount_alone(tmp_path):
    rng = np.random.default_rng(13)
    t = np.arange(0, 60, 0.01)
    still = np.radians(0.2 + rng.normal(0, 0.1, (len(t), 3)))
    up = fit.up_axis(t, 9.80665 * fit.nominal_up(0.10) + rng.normal(0, 0.02, (len(t), 3)))
    mount = fit.resolve_mount(up, {"accel_reversed": False})
    same = _record(tmp_path / "same.jsonl", t, still,
                   accel=9.80665 * fit.nominal_up(0.10) + rng.normal(0, 0.02, (len(t), 3)))
    assert fit.check_remount(up, same, mount)["remount_angle_deg"] < 0.2
    moved = _record(tmp_path / "moved.jsonl", t, still,
                    accel=9.80665 * fit.nominal_up(0.10 + math.radians(2.0)) + rng.normal(0, 0.02, (len(t), 3)))
    with pytest.raises(ValueError, match="remounted camera"):
        fit.check_remount(up, moved, mount)



def _cli_case(tmp_path, *, remount_tilt_deg=None, turns=True):
    rng = np.random.default_rng(14)
    t = np.arange(0, 400, 0.01)
    up = fit.nominal_up(0.10 + math.radians(6.0))  # a 6 deg mount
    gyro = np.radians(0.2 + rng.normal(0, 0.1, (len(t), 3)))
    rec = _record(tmp_path / "s.jsonl", t, gyro, accel=9.80665 * up + rng.normal(0, 0.02, (len(t), 3)))
    args = [str(rec), "--out-json", str(tmp_path / "f.json"), "--out-model", str(tmp_path / "m.yaml"),
            "--detrend-warmup", "--settled-from-s", "0", "--min-seconds", "300", "--mount-from-record",
            "--turns", str(tmp_path / "turns.json")]
    if turns:
        (tmp_path / "turns.json").write_text(
            '{"scale": 0.0123, "consistent": true, "accel_reversed": false, "header": {"serial": "S1"}, '
            '"closed": true, "per_turn": [{"scale": 0.0123, "sign_matches_operator": true}]}')
    if remount_tilt_deg is not None:
        rt = np.arange(0, 60, 0.01)
        _record(tmp_path / "re.jsonl", rt, np.radians(0.2 + rng.normal(0, 0.1, (len(rt), 3))),
                accel=9.80665 * fit.nominal_up(0.10 + math.radians(remount_tilt_deg)) + rng.normal(0, 0.02, (len(rt), 3)))
    args += ["--remount", str(tmp_path / "re.jsonl")]
    return args


def test_a_refused_remount_falls_back_the_mount_alone_and_keeps_the_scale(tmp_path):
    from forklift_core.localization.gyro import GyroModel

    assert fit.main(_cli_case(tmp_path, remount_tilt_deg=8.0)) == 0
    model, _ = GyroModel.load(tmp_path / "m.yaml")
    assert model.mount_error_deg == 1.0 and model.scale == pytest.approx(0.0123)
    assert "remounted camera" in (tmp_path / "m.yaml").read_text()
    (tmp_path / "b").mkdir()
    assert fit.main(_cli_case(tmp_path / "b", remount_tilt_deg=6.0)) == 0  # back on its marks: the mount counts
    assert GyroModel.load(tmp_path / "b" / "m.yaml")[0].mount_error_deg == pytest.approx(6.0, abs=0.3)


def test_a_missing_remount_or_turns_result_falls_back_instead_of_stopping(tmp_path):
    from forklift_core.localization.gyro import GyroModel

    assert fit.main(_cli_case(tmp_path, remount_tilt_deg=None, turns=False)) == 0
    model, _ = GyroModel.load(tmp_path / "m.yaml")
    assert model.scale == 0.01 and model.mount_error_deg == 1.0
    assert "no turns result" in (tmp_path / "m.yaml").read_text()


def test_a_fast_warm_up_on_the_grids_lower_end_is_fitted_again_on_finer_means():
    rng = np.random.default_rng(15)
    t = np.arange(0, 3600, 0.05)
    rate = 0.1 + 0.15 * np.exp(-t / 30.0) + rng.normal(0, 0.05, len(t))
    exp = fit.warm_up_exponential(t, rate)
    assert exp["kind"] == "exponential_fine" and not exp["tau_at_edge"]
    assert exp["tau_s"] == pytest.approx(30.0, rel=0.2) and exp["amplitude_dps"] == pytest.approx(0.15, rel=0.2)


def test_a_record_that_lost_samples_evenly_or_carries_rows_after_its_footer_is_refused(tmp_path):
    rng = np.random.default_rng(16)
    t = np.arange(0, 200, 0.0025)
    t = t[(np.arange(len(t)) % 50) >= 20]  # 20 of every 50 lost: holes of 52.5 ms, about 240 Hz left
    gyro = np.radians(0.2 + rng.normal(0, 0.1, (len(t), 3)))
    _, _, meta, extras = fit.load_record(_record(tmp_path / "a.jsonl", t, gyro))
    assert any("of the gyro samples" in r for r in fit.check_record(meta, extras, min_seconds=100.0))
    rec = _short(tmp_path, "b.jsonl")
    with open(rec, "a") as fh:
        fh.write('{"t": "temp", "host_ns": 1, "asic_temperature": 30.0}\n')
    _, _, meta, extras = fit.load_record(rec)
    assert any("after the footer" in r for r in fit.check_record(meta, extras, min_seconds=100.0))



def test_the_mount_needs_a_cleanly_closed_remount_record(tmp_path):
    from forklift_core.localization.gyro import GyroModel

    args = _cli_case(tmp_path, remount_tilt_deg=6.0)
    assert fit.main([a for a in args if a not in ("--remount", str(tmp_path / "re.jsonl"))]) == 0
    assert GyroModel.load(tmp_path / "m.yaml")[0].mount_error_deg == 1.0  # no remount record: not checked
    lines = (tmp_path / "re.jsonl").read_text().splitlines()
    (tmp_path / "re.jsonl").write_text("\n".join(lines[:-1] + ['{"t": "footer", "stop": "stalled", "dropped": 3}']) + "\n")
    assert fit.main(args) == 0
    assert GyroModel.load(tmp_path / "m.yaml")[0].mount_error_deg == 1.0
    assert "stalled" in (tmp_path / "m.yaml").read_text()


def test_a_stream_kept_at_half_its_started_rate_is_refused_against_the_profile(tmp_path):
    rng = np.random.default_rng(17)
    t = np.arange(0, 200, 0.005)  # every second sample of a 400 Hz stream
    rec = _record(tmp_path / "a.jsonl", t, np.radians(0.2 + rng.normal(0, 0.1, (len(t), 3))))
    lines = rec.read_text().splitlines()
    lines.insert(1, '{"t": "profile", "actual": {"gyro_hz": 400, "accel_hz": 200}}')
    rec.write_text("\n".join(lines) + "\n")
    _, _, meta, extras = fit.load_record(rec)
    assert any("of the gyro samples at 400 Hz" in r for r in fit.check_record(meta, extras, min_seconds=100.0))


def test_a_warm_up_faster_than_the_refit_resolves_falls_back_to_the_desk_models():
    rng = np.random.default_rng(18)
    t = np.arange(0, 1800, 0.05)
    rate = 0.1 + 0.2 * np.exp(-t / 1.5) + rng.normal(0, 0.05, len(t))
    analysis = fit.analyse(t, np.column_stack([rate] * 3), settled_from_s=0.0, detrend=True)
    assert analysis["axes"]["x"]["warm_up_exponential"]["tau_at_edge"]
    assert analysis["axes"]["x"]["warm_up_exponential"]["residual_from_s"] == 60.0
    assert abs(analysis["axes"]["x"]["settled_bias_dps"] - 0.1) < 0.002  # the record after the transient, as is
    values, prov = fit.model_from(analysis, "r")
    assert (values["temperature_dps"], values["temperature_s"]) == (0.0318, 451.4)
    assert "2026-10-27 desk model" in prov["temperature_dps"]
    assert values["warm_up"] == "exponential" and values["bias_estimator"] == "E0"  # the desk A, tau saturate



def test_a_profile_row_after_the_footer_counts_as_a_row_after_it(tmp_path):
    rng = np.random.default_rng(19)
    t = np.arange(0, 200, 0.005)
    rec = _record(tmp_path / "a.jsonl", t, np.radians(0.2 + rng.normal(0, 0.1, (len(t), 3))))
    lines = rec.read_text().splitlines()
    lines.insert(1, '{"t": "profile", "actual": {"gyro_hz": 400, "accel_hz": 200}}')
    lines.append('{"t": "profile", "actual": {"gyro_hz": 200, "accel_hz": 200}}')
    rec.write_text("\n".join(lines) + "\n")
    _, _, meta, extras = fit.load_record(rec)
    assert any("rows after the footer" in r for r in fit.check_record(meta, extras, min_seconds=100.0))
