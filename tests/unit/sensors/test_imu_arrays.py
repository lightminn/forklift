"""``load_imu_arrays``: a whole ``imu_record/1`` file as device-time arrays for the gyro model fit (gyro plan v5, G4).
Device time from ``dev_us`` when every sample has it, else from ``ts_ms`` in the hardware clock domain (the Jetson's
librealsense gives no frame metadata, data/jetson_check/2026-11-22); a mixed or host-clock stream is refused."""

from __future__ import annotations

import json

import numpy as np
import pytest

from forklift_core.sensors import imu_record as ir


def write(path, rows):
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    return path


def header(**kw):
    return {"t": "header", "schema": ir.SCHEMA, "host_clock": "monotonic", "host_boot_id": "b", "serial": "S1",
            "firmware": "5.15.1.55", "start_wall": 1.8e9, **kw}


def sample(s, dev_us, ts_ms, host_ns, xyz, dom="hardware_clock"):
    return {"t": "imu", "s": s, "dev_us": dev_us, "ts_ms": ts_ms, "dom": dom, "host_ns": host_ns,
            "x": xyz[0], "y": xyz[1], "z": xyz[2]}


def test_device_time_from_dev_us_unwrapped_across_the_wrap(tmp_path):
    start = (1 << 32) - 5000
    rows = [header()]
    for i in range(10):
        rows.append(sample("g", (start + 2500 * i) % (1 << 32), 9e9, 10**9 + 2_500_000 * i, (0.01, 0.0, 0.0)))
    rows.append({"t": "footer", "stop": "seconds"})
    a = ir.load_imu_arrays(write(tmp_path / "r.jsonl", rows))
    assert a.time_source["g"] == "dev_us"
    assert np.allclose(a.gyro_t_s, np.arange(10) * 0.0025)
    assert a.gyro.shape == (10, 3) and a.footer["stop"] == "seconds" and a.header["serial"] == "S1"


def test_device_time_from_ts_ms_when_the_metadata_is_missing(tmp_path):
    rows = [header()]
    for i in range(8):
        rows.append(sample("g", None, 67142.592 + 2.5 * i, 10**9 + 2_500_000 * i, (0.0, 0.02, 0.0)))
        if i % 2 == 0:
            rows.append(sample("a", None, 67142.592 + 2.5 * i + 0.1, 10**9 + 2_500_000 * i, (0.0, -9.8, 0.0)))
    a = ir.load_imu_arrays(write(tmp_path / "r.jsonl", rows))
    assert a.time_source == {"g": "ts_ms:hardware_clock", "a": "ts_ms:hardware_clock"}
    assert np.allclose(a.gyro_t_s, np.arange(8) * 0.0025)
    assert np.allclose(a.accel_t_s, np.arange(0, 8, 2) * 0.0025 + 0.0001)  # one origin: the first gyro sample
    assert a.accel.shape == (4, 3)


def test_a_host_clock_domain_or_a_mixed_stream_is_refused(tmp_path):
    rows = [header()] + [sample("g", None, 1.0 + i, 10**9 + i, (0, 0, 0), dom="system_time") for i in range(5)]
    with pytest.raises(ValueError, match="device time"):
        ir.load_imu_arrays(write(tmp_path / "a.jsonl", rows))
    rows = [header(), sample("g", 1000, 1.0, 1, (0, 0, 0)), sample("g", None, 1.0025, 2, (0, 0, 0))]
    with pytest.raises(ValueError, match="device time"):
        ir.load_imu_arrays(write(tmp_path / "b.jsonl", rows))


def test_late_samples_are_sorted_and_repeats_dropped_but_a_restart_is_refused(tmp_path):
    rows = [header()]
    for dev in (1000, 3500, 6000, 4900, 6000, 8500):  # one late (4900) and one repeat (6000)
        rows.append(sample("g", dev, 0.0, dev * 1000, (0, 0, 0)))
    a = ir.load_imu_arrays(write(tmp_path / "a.jsonl", rows))
    assert np.allclose(a.gyro_t_s * 1e6, [0, 2500, 3900, 5000, 7500])
    assert a.repeats["g"] == 1
    rows = [header()] + [sample("g", d, 0.0, i, (0, 0, 0)) for i, d in enumerate((900_000, 902_500, 1000, 3500))]
    with pytest.raises(ValueError, match="restart"):
        ir.load_imu_arrays(write(tmp_path / "b.jsonl", rows))


def test_temperature_rows_land_on_the_device_time_axis(tmp_path):
    rows = [header()]
    offset_ns = 5 * 10**9  # host = device + 5 s
    for i in range(400):
        rows.append(sample("g", 2500 * i, 0.0, offset_ns + 2_500_000 * i, (0, 0, 0)))
    rows.insert(3, {"t": "temp", "host_ns": offset_ns + 10**8, "asic_temperature": 31.0})
    rows.append({"t": "temp", "host_ns": offset_ns + 9 * 10**8, "asic_temperature": 33.5, "projector_temperature": 30.0})
    a = ir.load_imu_arrays(write(tmp_path / "a.jsonl", rows))
    assert np.allclose(a.temp_t_s, [0.1, 0.9], atol=1e-6)
    assert np.allclose(a.temps["asic_temperature"], [31.0, 33.5])
    assert np.isnan(a.temps["projector_temperature"][0]) and a.temps["projector_temperature"][1] == 30.0


def test_a_file_without_gyro_samples_or_with_two_boots_is_refused(tmp_path):
    with pytest.raises(ValueError, match="no gyro"):
        ir.load_imu_arrays(write(tmp_path / "a.jsonl", [header()]))
    rows = [header(), header(host_boot_id="c"), sample("g", 1, 0.0, 1, (0, 0, 0))]
    with pytest.raises(ValueError, match="host boot"):
        ir.load_imu_arrays(write(tmp_path / "b.jsonl", rows))


def test_an_accel_stream_unwrapped_a_turn_away_from_the_gyro_is_put_back_on_its_clock(tmp_path):
    wrap = 1 << 32
    rows = [header()]
    for i in range(10):  # true times: gyro from just after the wrap, accel from 500 us before it
        tg, ta = wrap + 1000 + 2500 * i, wrap - 500 + 5000 * i
        rows.append(sample("g", tg % wrap, 0.0, (tg - wrap + 10**7) * 1000, (0, 0, 0)))
        rows.append(sample("a", ta % wrap, 0.0, (ta - wrap + 10**7) * 1000, (0, -9.8, 0)))
    a = ir.load_imu_arrays(write(tmp_path / "r.jsonl", rows))
    assert a.accel_t_s[0] == pytest.approx(-0.0015) and a.accel_t_s[1] == pytest.approx(0.0035)
    assert a.segments == {"g": 1, "a": 1}


def test_a_host_delay_jump_splits_the_clock_and_a_hole_is_measured(tmp_path):
    rows = [header()]
    for i in range(20):
        host = 10**9 + 2_500_000 * i + (2 * 10**9 if i >= 10 else 0)  # the host jumps 2 s, the device does not
        rows.append(sample("g", 2500 * i, 0.0, host, (0, 0, 0)))
    assert ir.load_imu_arrays(write(tmp_path / "a.jsonl", rows)).segments["g"] == 2
    rows = [header()]
    for i in range(20):
        dev = 2500 * i + (300_000 if i >= 10 else 0)  # both clocks skip 0.3 s: one segment, one hole
        rows.append(sample("g", dev, 0.0, 10**9 + dev * 1000, (0, 0, 0)))
    a = ir.load_imu_arrays(write(tmp_path / "b.jsonl", rows))
    assert a.segments["g"] == 1 and a.max_gap_s["g"] == pytest.approx(0.3025)
