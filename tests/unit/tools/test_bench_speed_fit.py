"""tools/bench_speed_fit.py: the first-order fit of a wheel's speed response and its PI suggestion (2026-12-02)."""

import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import bench_speed_fit as fit  # noqa: E402


def record(tmp_path, k=300.0, tau=0.15, axis="L"):
    """A duty step's STATE rows from a first-order motor (rev/s = k x duty, time constant tau), 4096 counts a turn."""
    rows = [{"t": "request", "msg": {"axis": axis}}]
    v, pos, t = 0.0, 0.0, 0.0
    for i in range(400):  # 4 s at 100 Hz, 1 ms inner steps
        duty = 0.0 if i < 20 else 0.1 if i < 200 else 0.15
        for _ in range(10):
            v += (k * duty - v) * 0.001 / tau
            pos += v * 0.001 * 4096
        t += 0.01
        idx = 0 if axis == "L" else 1
        d = [0, 0, 0, 0]
        d[idx] = int(duty * 10000)
        rows.append({"t": "state", "mcu_time_us": int(t * 1e6), "duty_e4": d,
                     "wheel_count_left": int(pos) if axis == "L" else 0,
                     "wheel_count_right": int(pos) if axis == "R" else 0})
    p = tmp_path / "run.jsonl"
    p.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    return tmp_path


def test_the_fit_finds_the_gain_and_the_time_constant(tmp_path):
    rows = fit.load(record(tmp_path), 0)
    m = fit.fit(rows, 4096)
    assert abs(m["K_rps_per_duty"] - 300.0) < 15 and abs(m["tau_s"] - 0.15) < 0.02, m
    s = fit.suggest(m, None)
    assert s["lambda_s"] == 0.3 and abs(s["kp"] - 0.15 / (300 * 0.3)) < 2e-4 and abs(s["ki"] - 1 / 90) < 1e-3


def test_main_reads_the_axis_from_the_request_and_prints_a_suggestion(tmp_path, capsys):
    assert fit.main([str(record(tmp_path, axis="R"))]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["axis"] == "R" and "suggest" in out


def test_too_few_driven_samples_is_no_fit(tmp_path):
    (tmp_path / "run.jsonl").write_text(json.dumps({"t": "request", "msg": {"axis": "L"}}) + "\n")
    assert fit.main([str(tmp_path)]) == 1
