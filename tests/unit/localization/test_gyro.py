"""Gyro-heading plan G2 (A) (docs/plans/2026-10-21-gyro-g2-runtime-safety.md): the simulated gyro, the standstill bias,
the faults and the heading odometry (V-G1 items 1-3, 6)."""

import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from forklift_core.localization import gyro as G
from forklift_core.localization.slam_pose import IncrementalWheelOdometry
from forklift_core.localization.wheel_odometry import AckermannOdometryGeometry

ROOT = Path(__file__).resolve().parents[3]
MODEL, _ = G.GyroModel.load(ROOT / "config" / "gyro_model_spec_typical.yaml")
QUIET = replace(MODEL, scale=0.0, initial_bias_dps=0.0, temperature_dps=0.0, random_walk_dps_rts=0.0, noise_dps_rthz=0.0,
                lsb_dps=1e-9, mount_error_deg=0.0)
# the carriage camera (perception mount carriage_low_measured): base_link <- optical, tilted 0.10 rad down
OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
TILT = np.array([[math.cos(0.1), 0.0, math.sin(0.1)], [0.0, 1.0, 0.0], [-math.sin(0.1), 0.0, math.cos(0.1)]])
MOUNT = TILT @ OPTICAL


def test_the_model_file_loads_and_a_bad_one_is_refused(tmp_path):
    assert MODEL.noise_dps_rthz == 0.014 and abs(MODEL.lsb_dps - 1 / 32.8) < 1e-15 and MODEL.gap_s == 0.05
    (tmp_path / "bad.yaml").write_text("format: other/1\n")
    with pytest.raises(ValueError, match="not a gyro_model/1"):
        G.GyroModel.load(tmp_path / "bad.yaml")


def test_a_yaw_rate_reads_on_the_imu_axes_and_comes_back_vertical_through_the_known_mount():
    sampler = G.GyroSampler(QUIET, MOUNT, seed=0)
    stamp, w_imu, seq = sampler.sample(1 / 120, [0.0, 0.0, 0.2], [1.0, 0.0, 0.0, 0.0])
    assert seq == 1 and stamp == 1 / 120
    assert abs(G.vertical_rate(MOUNT, w_imu) - 0.2) < 1e-9
    assert abs(w_imu[1] + 0.2 * math.cos(0.1)) < 1e-9  # mostly on the sensor's -y (the camera looks ahead, tilted)


def test_the_samples_carry_the_model_s_noise_scale_and_quantisation():
    model = replace(MODEL, initial_bias_dps=0.0, temperature_dps=0.0, random_walk_dps_rts=0.0, mount_error_deg=0.0)
    sampler = G.GyroSampler(model, MOUNT, seed=1)
    rates = []
    for i in range(1, 12_001):
        _, w, _ = sampler.sample(i / 120, [0.0, 0.0, 0.3], [1.0, 0.0, 0.0, 0.0])
        rates.append(G.vertical_rate(MOUNT, w))
    rates = np.asarray(rates)
    _, w, _ = sampler.sample(12_001 / 120, [0.0, 0.0, 0.3], [1.0, 0.0, 0.0, 0.0])
    lsb = model.lsb_dps * math.pi / 180
    assert np.allclose(np.asarray(w) / lsb, np.round(np.asarray(w) / lsb), atol=1e-9)  # every axis on the LSB grid
    assert abs(rates.mean() / 0.3 - 1.01) < 2e-3
    assert abs(rates.std() * math.sqrt(1 / 120) * 180 / math.pi / 0.014 - 1) < 0.05


def test_a_fault_injection_turns_samples_nan_from_its_time_on():
    sampler = G.GyroSampler(MODEL, MOUNT, seed=0, fault_at_s=0.5)
    assert all(math.isfinite(v) for v in sampler.sample(0.4, [0, 0, 0], [1, 0, 0, 0])[1])
    assert all(math.isnan(v) for v in sampler.sample(0.5, [0, 0, 0], [1, 0, 0, 0])[1])


def _step(state, *, stamp, seq, rate, still=True, zero=True, model=MODEL):
    return G.heading_step(state, model, stamp_s=stamp, seq=seq, raw_rate=rate, wheels_still=still, command_zero=zero,
                          dt=1 / 120)


def test_a_standstill_block_sets_the_bias_and_motion_or_a_command_or_a_varying_rate_does_not():
    noise = np.random.default_rng(2).normal(0, MODEL.noise_dps_rthz * math.pi / 180 * math.sqrt(120), 240)
    bias = math.radians(0.8)
    state = G.new_heading_state()
    out = [_step(state, stamp=(i + 1) / 120, seq=i + 1, rate=bias + noise[i]) for i in range(240)]
    assert out[58] is None and out[59] is not None  # the first block ends at the 60th tick
    assert state["updates"] == 4 and abs(state["bias"] - bias) < math.radians(0.05)
    summary = G.heading_summary(state)
    assert [h[0] for h in summary["history"]] == pytest.approx([0.5, 1.0, 1.5, 2.0]) and summary["bias_rad_s"] == state["bias"]
    for still, zero in ((False, True), (True, False)):
        state = G.new_heading_state()
        for i in range(240):
            _step(state, stamp=(i + 1) / 120, seq=i + 1, rate=bias, still=still, zero=zero)
        assert state["updates"] == 0 and state["bias"] is None
    state = G.new_heading_state()
    for i in range(240):  # a turn starting inside the block: not white noise
        _step(state, stamp=(i + 1) / 120, seq=i + 1, rate=bias + 0.002 * i)
    assert state["updates"] == 0


def test_the_heading_increment_is_the_rate_less_its_bias():
    state = G.new_heading_state()
    for i in range(60):
        _step(state, stamp=(i + 1) / 120, seq=i + 1, rate=0.002, model=QUIET)
    assert _step(state, stamp=61 / 120, seq=61, rate=0.102, still=False, zero=False, model=QUIET) == pytest.approx(0.1 / 120)


def test_an_out_of_range_axis_the_vertical_projection_hides_is_a_gyro_fault():
    state = G.new_heading_state()
    w = [math.radians(1001), 0.0, 0.0]  # the sensor x axis (right): no vertical component in this mount
    assert abs(G.vertical_rate(MOUNT, w)) < 1e-12
    with pytest.raises(G.GyroFault, match="axes"):
        G.heading_step(state, MODEL, stamp_s=0.1, seq=1, raw_rate=0.0, wheels_still=True, command_zero=True, dt=1 / 120,
                       w_imu=w)


@pytest.mark.parametrize("stamps, seqs, rate, match", [
    ((0.1, 0.2), (1, 2), 0.0, "without a sample"),  # 100 ms gap
    ((0.1, 0.1), (1, 2), 0.0, "does not advance"),
    ((0.1, 0.11), (1, 1), 0.0, "does not advance"),  # the same sample twice
    ((0.1,), (1,), float("nan"), "rate nan"),
    ((0.1,), (1,), math.radians(1001), "rate"),
])
def test_a_gap_a_repeat_a_nan_or_an_out_of_range_rate_is_a_gyro_fault(stamps, seqs, rate, match):
    state = G.new_heading_state()
    with pytest.raises(G.GyroFault, match=f"slam_gyro_fault: .*{match}"):
        for stamp, seq in zip(stamps, seqs):
            _step(state, stamp=stamp, seq=seq, rate=rate if seq == seqs[-1] and stamp == stamps[-1] else 0.0)


def test_the_heading_odometry_moves_by_the_wheels_along_the_gyro_heading():
    odo = IncrementalWheelOdometry(AckermannOdometryGeometry(0.66, 0.53, 0.125), initial_pose=(0.0, 0.0, 0.0))
    odo.update_increments(0.0, (0.0, 0.0), (0.0, 0.0))  # standing before the bias (the steering path)
    pose = odo.update_increments_heading(1 / 120, (0.08, 0.08), 0.01)
    assert pose[2] == pytest.approx(0.01)
    assert pose[0] == pytest.approx(0.01 * math.cos(0.005)) and pose[1] == pytest.approx(0.01 * math.sin(0.005))


def test_an_age_table_from_another_heading_is_refused():
    from forklift_core.localization.encoders import odometry_table_problem

    steering = {"noise": {"encoder_model": "team_spec_quantized"}, "odometry_wheel_radius_m": 0.125}
    gyro = {"noise": {"encoder_model": "team_spec_quantized", "odometry_heading": "gyro", "gyro_model_sha256": "a",
                      "gyro_mount": "carriage_low_measured"}, "odometry_wheel_radius_m": 0.125}
    kw = dict(encoder_model="team_spec_quantized", wheel_radius_m=0.125, geometric_radius=True)
    assert odometry_table_problem(steering, **kw) is None
    assert "steering heading" in odometry_table_problem(steering, **kw, odometry_heading="gyro")
    assert odometry_table_problem(gyro, **kw, odometry_heading="gyro", gyro_model_sha256="a",
                                  gyro_mount="carriage_low_measured") is None
    assert "gyro model" in odometry_table_problem(gyro, **kw, odometry_heading="gyro", gyro_model_sha256="b",
                                                  gyro_mount="carriage_low_measured")


def test_no_drive_before_the_first_bias():
    from types import SimpleNamespace

    from forklift_core.mission.core import slam_may_drive

    tracker = SimpleNamespace(may_drive=lambda: True)
    assert slam_may_drive({"tracker": tracker})  # steering: as before
    assert not slam_may_drive({"tracker": tracker, "gyro": G.new_heading_state()})
    assert slam_may_drive({"tracker": tracker, "gyro": {**G.new_heading_state(), "bias": 0.001}})


# --- gyro plan v5 9.3 A1-A3 -----------------------------------------------------------------------------------------

D1027, _ = G.GyroModel.load(ROOT / "config" / "gyro_model_d435i_static_20261023.yaml")
POSE = replace(QUIET, rate_source="pose_delta")


def _yaw_q(yaw, roll=0.0):
    """world <- body: yaw about z, then roll about the body's x."""
    cz, sz, cx, sx = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(roll / 2), math.sin(roll / 2)
    return [cz * cx, cz * sx, sz * sx, sz * cx]


def test_an_old_model_file_samples_as_before_and_records_no_new_field():
    # the digest of main's gyro.py (b460aed6) on this input, the samples on the LSB grid: an old file is the old model
    import hashlib

    assert D1027.rate_source == "reported" and D1027.warm_up is None and D1027.bias_estimator == "E0"
    assert set(D1027.record()) == {"format", *[k for k in G.GyroModel.__dataclass_fields__ if k not in G.OPTIONAL]}
    sampler = G.GyroSampler(D1027, MOUNT, seed=7)
    h = hashlib.sha256()
    for i in range(1, 2401):
        t = i / 120
        yaw = 0.3 * math.sin(0.5 * t)
        _, w, _ = sampler.sample(t, [0.01, -0.02, 0.15 * math.cos(0.5 * t)], [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
        h.update(np.round(np.asarray(w, float) / (D1027.lsb_dps * math.pi / 180)).astype(np.int64).tobytes())
    assert h.hexdigest() == "d134f6d69ae78799c7a69854960b19f2ecc36137718df2e137830c32aced20b3"
    assert "warm_up_sign" not in sampler.record()


def test_a_bad_optional_field_is_refused(tmp_path):
    text = (ROOT / "config" / "gyro_model_d435i_static_20261023.yaml").read_text()
    for extra, match in (("rate_source: imu\n", "rate_source"), ("warm_up: step\n", "warm_up"),
                         ("bias_estimator: E9\n", "bias_estimator"), ("warm_up_powered_s: -1\n", "negative"),
                         ("warm_up_powered_s: .nan\n", "not finite")):
        (tmp_path / "m.yaml").write_text(text + extra)
        with pytest.raises(ValueError, match=match):
            G.GyroModel.load(tmp_path / "m.yaml")
    (tmp_path / "m.yaml").write_text(text + "rate_source: pose_delta\nwarm_up: exponential\nbias_estimator: E2\n")
    model, _ = G.GyroModel.load(tmp_path / "m.yaml")
    assert model.record()["rate_source"] == "pose_delta" and model.record()["bias_estimator"] == "E2"
    assert "warm_up_powered_s" not in model.record()  # at its default


def test_pose_delta_integrates_to_the_attitude_s_yaw_across_the_wrap():
    sampler = G.GyroSampler(POSE, MOUNT, seed=0)
    total, yaw = 0.0, 3.0
    for i in range(1, 1201):
        yaw_next = yaw + 0.004 * (1 + math.sin(i / 50))  # crosses +pi and keeps going
        _, w, _ = sampler.sample(i / 120, [9.0, 9.0, 9.0], _yaw_q(yaw_next))  # the reported rate is not read
        if i > 1:
            total += G.vertical_rate(MOUNT, w) / 120
        yaw = yaw_next
    first_yaw = 3.0 + 0.004 * (1 + math.sin(1 / 50))
    assert abs(total - (yaw - first_yaw)) < 1e-9
    assert sampler.first_pose_ticks == 1


def test_pose_delta_reads_no_rotation_on_the_first_tick_and_ignores_the_quaternion_sign():
    sampler = G.GyroSampler(POSE, MOUNT, seed=0)
    assert sampler.sample(1 / 120, [0, 0, 1.0], _yaw_q(0.5))[1] == [0.0, 0.0, 0.0]
    q = [-v for v in _yaw_q(0.51)]  # the same attitude, the other sign
    _, w, _ = sampler.sample(2 / 120, [0, 0, 0], q)
    assert abs(G.vertical_rate(MOUNT, w) - 0.01 * 120) < 1e-9


def test_pose_delta_on_a_rolled_body_is_the_body_vertical_not_the_euler_yaw_step():
    roll = 0.3
    a, b = _yaw_q(0.0, roll), _yaw_q(0.02, roll)  # a yaw step about the world z with the body rolled
    body = G.quat_rate(a, b, 1.0)
    assert abs(np.linalg.norm(body) - 0.02) < 1e-9  # the rotation's size
    assert abs(body[2] - 0.02 * math.cos(roll)) < 1e-6  # its body-vertical part, not the Euler yaw step 0.02
    assert abs(body[2] - 0.02) > 5e-4  # 0.02 (1 - cos 0.3) = 0.9 mrad


@pytest.mark.parametrize("kind", ["exponential", "linear"])
def test_the_warm_up_is_on_the_vertical_with_one_sign_and_the_fit_s_shape(kind):
    model = replace(QUIET, warm_up=kind, temperature_dps=0.04, temperature_s=300.0, warm_up_powered_s=60.0)
    sampler = G.GyroSampler(model, MOUNT, seed=3)
    s = sampler.record()["warm_up_sign"]
    t = 300.0
    _, w, _ = sampler.sample(t, [0, 0, 0], [1, 0, 0, 0])
    a = 0.04 * math.pi / 180
    want = a * (math.exp(-60 / 300) - math.exp(-(t + 60) / 300)) if kind == "exponential" else a * t / 300
    assert abs(G.vertical_rate(MOUNT, w) - s * want) < 1e-10  # QUIET quantises on a 1e-9 deg/s grid
    horizontal = (MOUNT @ np.asarray(w))[:2]
    assert np.allclose(horizontal, 0.0, atol=1e-10)  # nothing on the vehicle's x, y


def test_e1_takes_a_block_only_after_the_steering_settled():
    model = replace(MODEL, bias_estimator="E1")
    state = G.new_heading_state()
    i = 0
    for k in range(60):  # 0.5 s still, the steering moving one count at 0.3 s
        i += 1
        _step_s(state, model, stamp=i / 120, seq=i, rate=0.01, steering=0.0 if i < 36 else 0.0015)
    assert state["bias"] is None and state["blocks_tried"] == 1  # the block saw the change
    for k in range(60):  # next block: steering held since 0.3 s, but not 0.5 s before the block's start (0.508 s)
        i += 1
        _step_s(state, model, stamp=i / 120, seq=i, rate=0.01, steering=0.0015)
    assert state["bias"] is None
    for k in range(60):  # held 0.5 s before this block
        i += 1
        _step_s(state, model, stamp=i / 120, seq=i, rate=0.01, steering=0.0015)
    assert state["bias"] == pytest.approx(0.01) and state["first_bias_s"] == pytest.approx(180 / 120)
    assert G.heading_summary(state)["blocks_tried"] == 3
    with pytest.raises(ValueError, match="needs the measured steering"):
        _step_s(G.new_heading_state(), model, stamp=1.0, seq=1, rate=0.0, steering=None)


def test_e2_weighs_each_block_mean_by_the_variance_grown_since_the_last():
    quiet = replace(MODEL, bias_estimator="E2", random_walk_dps_rts=0.0, temperature_dps=0.0)
    state = G.new_heading_state()
    i = 0
    for mean in (0.01, 0.02):
        for k in range(60):
            i += 1
            _step_s(state, quiet, stamp=i / 120, seq=i, rate=mean)
    assert state["bias"] == pytest.approx(0.015)  # no growth between: two equal measurements, K = 1/2
    grown = replace(quiet, random_walk_dps_rts=1.0)  # a large walk: the second block takes over
    state = G.new_heading_state()
    i = 0
    for mean in (0.01, 0.02):
        for k in range(60):
            i += 1
            _step_s(state, grown, stamp=i / 120, seq=i, rate=mean)
    assert abs(state["bias"] - 0.02) < 1e-4 and state["updates"] == 2


def _step_s(state, model, *, stamp, seq, rate, steering=0.0):
    return G.heading_step(state, model, stamp_s=stamp, seq=seq, raw_rate=rate, wheels_still=True, command_zero=True,
                          dt=1 / 120, steering=steering)


def test_the_first_bias_timeout_has_its_own_session_reason():
    from forklift_core.mission.failures import SESSION, classify

    assert classify("gyro_first_bias_timeout", strict=True) == SESSION


def test_a_zero_time_constant_or_a_non_finite_value_is_refused(tmp_path):
    text = (ROOT / "config" / "gyro_model_d435i_static_20261023.yaml").read_text()
    (tmp_path / "m.yaml").write_text(text.replace("temperature_s: 451.4", "temperature_s: 0"))
    with pytest.raises(ValueError, match="temperature_s must be positive"):
        G.GyroModel.load(tmp_path / "m.yaml")
    (tmp_path / "m.yaml").write_text(text.replace("noise_dps_rthz: 0.01177", "noise_dps_rthz: .inf"))
    with pytest.raises(ValueError, match="not finite: noise_dps_rthz"):
        G.GyroModel.load(tmp_path / "m.yaml")


def test_a_noiseless_constant_block_is_accepted():
    model = replace(QUIET, bias_estimator="E2")
    state = G.new_heading_state()
    for i in range(1, 61):
        _step_s(state, model, stamp=i / 120, seq=i, rate=5.9)  # a large constant: its variance must be 0, not ~1e-29
    assert state["bias"] == pytest.approx(5.9)


def test_the_prewarm_record_is_taken_when_the_tracker_and_the_first_bias_are_both_ready():
    state = G.new_heading_state()
    i = 0
    for k in range(150):  # two blocks accepted, 30 ticks of a third; the tracker still warming up
        i += 1
        _step_s(state, MODEL, stamp=i / 120, seq=i, rate=0.01)
        assert not G.mark_prewarm(state, i / 120, tracker_ready=False)
    assert state["prewarm"] is None and state["updates"] == 2
    assert G.mark_prewarm(state, i / 120, tracker_ready=True)
    want = {"blocks_tried": 2, "blocks_accepted": 2, "first_bias_s": 60 / 120, "ready_s": i / 120}
    assert state["prewarm"] == pytest.approx(want)
    for k in range(600):  # waiting for a mission, still: more blocks, the record stays
        i += 1
        _step_s(state, MODEL, stamp=i / 120, seq=i, rate=0.01)
        assert not G.mark_prewarm(state, i / 120, tracker_ready=True)
    i += 1
    G.heading_step(state, MODEL, stamp_s=i / 120, seq=i, raw_rate=0.01, wheels_still=False, command_zero=False,
                   dt=1 / 120)
    summary = G.heading_summary(state)
    assert summary["prewarm"] == pytest.approx(want) and summary["first_command_s"] == pytest.approx(i / 120)
    assert summary["updates"] > 2 and summary["blocks_tried"] == summary["updates"]


def test_no_prewarm_record_before_a_first_bias_and_a_count_step_is_not_a_command():
    state = G.new_heading_state()
    assert not G.mark_prewarm(state, 0.1, tracker_ready=True)  # no bias yet
    for i in range(1, 62):
        _step_s(state, MODEL, stamp=i / 120, seq=i, rate=0.01)
    G.heading_step(state, MODEL, stamp_s=62 / 120, seq=62, raw_rate=0.01, wheels_still=False, command_zero=True,
                   dt=1 / 120)  # a count step while held
    assert state["first_command_s"] is None


def test_a_first_bias_after_the_limit_is_late_as_none_is():
    state = G.new_heading_state()
    assert not G.first_bias_late(state, 60.0)
    assert G.first_bias_late(state, 60.0 + 1 / 120)
    state.update(bias=0.01, first_bias_s=60.0 + 1 / 120)
    assert G.first_bias_late(state, 60.0 + 1 / 120)  # taken on the tick past the limit
    state.update(first_bias_s=60.0)
    assert not G.first_bias_late(state, 75.0)


def test_the_launcher_record_hashes_the_model_as_the_runner_does_and_reads_the_layer_as_yaml(tmp_path):
    """Gyro plan v5 A5 (Codex P2/P3): a CRLF model file keeps the runner's hash; a quoted age path still reads."""
    import hashlib
    from pathlib import Path as P

    root = P(__file__).resolve().parents[3]
    model = (root / "config/gyro_model_d435i_static_20261023.yaml").read_text()
    (tmp_path / "m.yaml").write_bytes(model.replace("\n", "\r\n").encode())
    (tmp_path / "age.json").write_text("{}")
    (tmp_path / "layer.yaml").write_text('grid: {}\nodometry_age : "age.json"\n')
    rec = G.launcher_record(tmp_path, "m.yaml", "layer.yaml")
    assert rec["GYRO_MODEL_SHA256"] == G.GyroModel.load(tmp_path / "m.yaml")[1]
    assert rec["GYRO_MODEL_SHA256"] != hashlib.sha256((tmp_path / "m.yaml").read_bytes()).hexdigest()
    assert rec["GYRO_AGE"] == "age.json"
    assert rec["GYRO_AGE_SHA256"] == hashlib.sha256(b"{}").hexdigest()
    assert rec["GYRO_LAYER_SHA256"] == hashlib.sha256((tmp_path / "layer.yaml").read_bytes()).hexdigest()
    (tmp_path / "bare.yaml").write_text("grid: {}\n")
    (tmp_path / "gone.yaml").write_text("odometry_age: nowhere.json\n")
    for bad in ("bare.yaml", "gone.yaml"):
        with pytest.raises(ValueError, match="odometry_age"):
            G.launcher_record(tmp_path, "m.yaml", bad)
