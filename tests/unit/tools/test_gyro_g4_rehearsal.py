"""``tools/gyro_g4_rehearsal.py`` (gyro plan v5, G4 rehearsal): a desk-run directory's first N seconds written as an
``imu_record/1`` file and fitted give exactly what the same seconds fitted from the arrays give."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
import gyro_g4_rehearsal as reh  # noqa: E402


def _fake_run(root: Path, *, seconds=2400.0, fs=50.0, chunk=30000) -> Path:
    rng = np.random.default_rng(3)
    n = int(seconds * fs)
    t = np.arange(n) / fs
    rate = (np.array([-0.19, -0.25, 0.09]) + 0.03 * np.exp(-t / 400.0)[:, None]
            + rng.normal(0, 0.012 * math.sqrt(fs), (n, 3)))
    rate = np.radians(np.round(rate / 0.1) * 0.1)
    dev_us = 1_000_000 + np.round(t * 1e6)
    gyro = np.column_stack((dev_us / 1e3, dev_us, 1.7e9 + t, rate))
    ta = t[::2]
    accel = np.column_stack(((dev_us[::2] + 40) / 1e3, dev_us[::2] + 40, 1.7e9 + ta,
                             np.tile([0.0, 9.6, 0.8], (len(ta), 1)) + rng.normal(0, 0.02, (len(ta), 3))))
    run = root / "run1"
    run.mkdir()
    for k, s in enumerate(range(0, n, chunk)):
        sel_a = (accel[:, 1] >= gyro[s, 1]) & (accel[:, 1] < gyro[min(s + chunk, n) - 1, 1] + 1)
        np.savez(run / f"chunk_{k:05d}.npz", gyro=gyro[s:s + chunk], accel=accel[sel_a])
    (run / "meta.json").write_text(json.dumps({"serial_number": "S1", "firmware_version": "5.16"}))
    return run


def test_the_file_path_fit_equals_the_array_fit(tmp_path):
    run = _fake_run(tmp_path)
    out = tmp_path / "out"
    assert reh.main([str(run), "--out-dir", str(out), "--first-s", "1300", "--committed", str(tmp_path / "none")]) == 0
    s = json.loads((out / "summary.json").read_text())
    assert all(s["first_1300"]["file_path_equals_arrays"].values())
    assert not (out / "first_1300.jsonl").exists()  # the written file is removed; the run directory is the raw data
    assert s["full_up_warm_up"]["tau_s"] > 0 and "first_1300" in s["file_up_warm_up"]
