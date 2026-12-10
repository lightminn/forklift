"""tools/steer_play_learn_replay.py (docs/plans/2026-12-11-play-learner-record-only.md): the play learner run offline over
a teleop console record and a D435i IMU record, on a synthetic session with a known per-side play."""

import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from forklift_core.plant.real_vehicle import load_real_vehicle

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import steer_play_learn_replay as rep  # noqa: E402

VEH = load_real_vehicle(ROOT / "config/real/vehicle.yaml")
MPC = 2 * math.pi * VEH.wheel_radius_m[0] / VEH.counts_per_wheel_rev[0]
UP = np.array([0.0, -math.cos(0.1), math.sin(0.1)])  # SDK y down, camera pitched 0.1 rad
G = 9.80665
TOOL = ROOT / "tools/steer_play_learn_replay.py"
HOST0 = 5_000_000_000_000  # the host clock at the MCU's 0, plus the transport delay below


def order_sheet_legs(n_each=3, past=0.3):
    """Row 4a: up (from past the play on the right back to the centre), down (from the left), in turn."""
    return [(-past, 0.0), (past, 0.0)] * n_each


def session(tmp: Path, *, half_up=0.030, half_down=0.020, legs=None, leg_m=2.0, v=0.15, seed=1, commands=True,
            port="queued", gyro_gap=None, lost=None, boots=("b", "b"), batch=True, overshoot=0.0, prefix_legs=()):
    """Records written to ``tmp``: still 12 s, each leg (turn-to, then hold) turned standing for 2 s each and rolled
    ``leg_m`` at the hold, still 12 s. The motor follows the command at 0.5 rad/s, the wheel trails it by ``half_up``
    pushed up and ``half_down`` pushed down, the yaw rate is v x the table's curvature at the wheel. STATE every 10 ms
    of MCU time, read by the console in pairs (``batch``) under one receipt time; gyro 200 Hz. ``gyro_gap`` (t0, t1)
    s: no gyro there; ``lost`` (t0, t1) s: the left lost-count flag there. ``overshoot``: each hold approached past
    itself by this much first. ``prefix_legs``: driven (with a 12 s stand after) before the IMU record starts -- an
    earlier part in the same console session."""
    legs = order_sheet_legs() if legs is None else legs
    rng = np.random.default_rng(seed)
    dt = 0.01
    t, q, w, s_left = 0.0, 0.0, 0.0, 0.0
    state, cycles, yaw = [], [], []

    def step(cmd, speed):
        nonlocal t, q, w, s_left
        t += dt
        q += float(np.clip(cmd - q, -0.5 * dt, 0.5 * dt))
        w = min(max(w, q - half_up), q + half_down)
        k = VEH.steering.curvature(w) if speed else 0.0
        s_left += speed * (1 - k * VEH.track_m / 2) * dt
        flags = ["ENCODER_JUMP_L"] if lost and lost[0] <= t <= lost[1] else []
        delay = 3_000_000 + int(rng.integers(0, 2_000_000))
        state.append({"t": "state", "mcu_time_us": int(round(t * 1e6)), "boot_id": 7, "host_ns": HOST0 + int(t * 1e9)
                      + delay, "steering_rad": q + rng.normal(0, 0.0003),
                      "wheel_count_left": math.floor(s_left / MPC), "fault_flags": flags})
        cycles.append({"now_ns": HOST0 + int(t * 1e9) + 1_000_000, "armed": True, "port": port,
                       "applied": {"speed_mps": speed, "steering_rad": [cmd]}})
        yaw.append((t, speed * k))

    def leg(turn_to, hold):
        for _ in range(200):
            step(turn_to, 0.0)
        if overshoot:
            for _ in range(150):
                step(hold + math.copysign(overshoot, hold - turn_to), 0.0)
        for _ in range(200):
            step(hold, 0.0)
        for _ in range(int(round(leg_m / v / dt))):
            step(hold, v)

    for turn_to, hold in prefix_legs:
        leg(turn_to, hold)
    imu_from = t if prefix_legs else 0.0
    for _ in range(1200):
        step(0.0, 0.0)
    for turn_to, hold in legs:
        leg(turn_to, hold)
    for _ in range(1200):
        step(0.0, 0.0)
    if batch:  # the console's 50 Hz read: two STATEs under the later one's receipt time
        for k in range(0, len(state) - 1, 2):
            state[k]["host_ns"] = state[k + 1]["host_ns"]
    tg = np.arange(0.0, t, 0.005)
    om = np.interp(tg, [r[0] for r in yaw], [r[1] for r in yaw])
    bias = np.column_stack([0.003 + 2e-5 * tg, -0.002 + 1e-5 * tg, 0.001 - 1.5e-5 * tg])
    gyro = om[:, None] * UP + bias + rng.normal(0, 0.002, (len(tg), 3))
    keep = np.ones(len(tg), bool) if gyro_gap is None else ~((tg >= gyro_gap[0]) & (tg <= gyro_gap[1]))
    keep &= tg >= imu_from
    ta = np.arange(0.0, t, 0.01)
    accel = G * UP + rng.normal(0, 0.02, (len(ta), 3))
    imu_host = lambda x: HOST0 + int(x * 1e9) + 4_000_000  # noqa: E731  the callback, a few ms late
    tele, imu = tmp / "teleop.jsonl", tmp / "imu.jsonl"
    with tele.open("w") as fh:
        fh.write(json.dumps({"t": "header", "host_boot_id": boots[0]}) + "\n")
        for k, s in enumerate(state):
            fh.write(json.dumps(s) + "\n")
            if commands:
                fh.write(json.dumps(cycles[k]) + "\n")
    with imu.open("w") as fh:
        fh.write(json.dumps({"t": "header", "schema": "imu_record/1", "host_boot_id": boots[1]}) + "\n")
        for tt, (x, y, z) in zip(tg[keep], gyro[keep]):
            fh.write(json.dumps({"t": "imu", "s": "g", "host_ns": imu_host(tt), "x": x, "y": y, "z": z}) + "\n")
        for tt, (x, y, z) in zip(ta[ta >= imu_from], accel[ta >= imu_from]):
            fh.write(json.dumps({"t": "imu", "s": "a", "host_ns": imu_host(tt), "x": x, "y": y, "z": z}) + "\n")
    return tele, imu


def run(tele, imu, out=None, *extra):
    args = [sys.executable, str(TOOL), "--teleop", str(tele), "--imu", str(imu), *extra]
    if out is not None:
        args += ["--out", str(out)]
    return subprocess.run(args, capture_output=True, text=True, cwd=ROOT)


def test_the_learned_play_is_the_sessions_per_side(tmp_path):
    tele, imu = session(tmp_path)
    p = run(tele, imu, tmp_path / "learn.json")
    assert p.returncode == 0, p.stdout + p.stderr
    r = json.loads((tmp_path / "learn.json").read_text())
    assert r["learner"]["half_up_rad"] == pytest.approx(0.030, abs=0.003)
    assert r["learner"]["half_down_rad"] == pytest.approx(0.020, abs=0.003)
    assert r["full_play_rad"] == pytest.approx(0.050, abs=0.005)
    for side in ("up", "down"):
        assert r["sides"][side]["verdict"] == "complete" and not r["sides"][side]["at_cap"]
        assert r["sides"][side]["uncrossed_m"] == 0.0 and r["sides"][side]["mismatch_m"] == 0.0
    assert r["problems"] == [] and r["crossing"]["verdict"] == "not_checked"
    assert "NOTE: the crossing" in p.stdout
    assert len(r["inputs"]["teleop_sha256"]) == 64 and len(r["inputs"]["imu_sha256"]) == 64


def test_the_receipt_batches_do_not_move_the_result(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    a = rep.replay(*session(tmp_path / "a", batch=False), VEH)
    b = rep.replay(*session(tmp_path / "b", batch=True), VEH)
    assert b["learner"]["half_up_rad"] == pytest.approx(a["learner"]["half_up_rad"], abs=0.001)
    assert b["learner"]["half_down_rad"] == pytest.approx(a["learner"]["half_down_rad"], abs=0.001)


def test_no_play_learns_about_zero(tmp_path):
    r = rep.replay(*session(tmp_path, half_up=0.0, half_down=0.0), VEH)
    assert r["learner"]["half_up_rad"] < 0.003 and r["learner"]["half_down_rad"] < 0.003


def test_a_weave_inside_the_play_is_counted_uncrossed(tmp_path):
    # +-0.04 rad legs inside a 0.117 rad play: the wheel never moves, yet the learner fills its metres
    legs = [(-0.04, -0.04), (0.04, 0.04)] * 3
    tele, imu = session(tmp_path, half_up=0.0585, half_down=0.0585, legs=legs)
    p = run(tele, imu, tmp_path / "learn.json")
    assert p.returncode == 1
    r = json.loads((tmp_path / "learn.json").read_text())
    assert r["sides"]["up"]["uncrossed_m"] > 0 and r["sides"]["down"]["uncrossed_m"] > 0


def test_a_play_past_the_cap_is_counted_capped(tmp_path):
    tele, imu = session(tmp_path, half_up=0.08, half_down=0.08, legs=order_sheet_legs(past=0.35))
    p = run(tele, imu, tmp_path / "learn.json")
    assert p.returncode == 1
    r = json.loads((tmp_path / "learn.json").read_text())
    assert r["sides"]["up"]["at_cap"] and r["sides"]["up"]["median_gap_rad"] > 0.0585


def test_without_an_armed_queued_command_nothing_is_learned(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    for d, kw in ((tmp_path / "a", {"commands": False}), (tmp_path / "b", {"port": "held"})):
        r = rep.replay(*session(d, **kw), VEH)
        assert r["learner"]["learned_m_up"] == 0.0 and r["learner"]["learned_m_down"] == 0.0
        assert r["intervals"]["not_commanded"] > 0 and r["intervals"]["observed"] == 0


def test_a_gyro_gap_and_lost_counts_are_not_observed(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    clean = rep.replay(*session(tmp_path / "a"), VEH)
    r = rep.replay(*session(tmp_path / "b", gyro_gap=(20.0, 23.0), lost=(50.0, 52.0)), VEH)
    assert r["intervals"]["gyro_gap"] > 0 and r["intervals"]["lost_count"] > 0
    assert r["intervals"]["observed"] < clean["intervals"]["observed"]


def test_two_host_boots_are_refused(tmp_path):
    tele, imu = session(tmp_path, boots=("b1", "b2"))
    p = run(tele, imu)
    assert p.returncode == 2 and "REFUSED" in p.stderr


def test_the_table_turn_is_the_yaw_to_the_interpolation():
    ds, dpsi = 0.01, 0.01 * 0.05  # 0.05 1/m
    assert rep.wheel_yaw(VEH, ds, dpsi) == pytest.approx(dpsi, rel=0.02)
    assert rep.wheel_yaw(VEH, -ds, -dpsi) == pytest.approx(-dpsi, rel=0.02)
    assert rep.wheel_yaw(VEH, ds, 0.0) == 0.0
    assert rep.wheel_yaw(VEH, ds, ds * 5.0) is None  # past the table's curvature range


def test_mcu_times_keep_the_mcu_spacing_when_the_batches_change():
    # 10 ms STATEs read every 20 ms, then every 30 ms (two, then three under one receipt), over 60 s with 30 ppm drift
    mcu = np.arange(0, 60_000_000, 10_000, dtype=np.int64)  # us
    host = np.empty_like(mcu)
    for k in range(len(mcu)):
        size = 2 if mcu[k] < 30_000_000 else 3
        last = min(len(mcu) - 1, (k // size) * size + size - 1)
        host[k] = int(mcu[last] * 1000 * (1 + 30e-6)) + 2_000_000
    t = rep.state_times(mcu, host, np.zeros(len(mcu), dtype=np.int64))
    d = np.diff(t)
    assert np.all(d > 0) and np.abs(d - 10_000_000).max() < 2_000  # within 2 us of the MCU's 10 ms
    assert np.all(t <= host + 1)


def test_an_overshoot_past_the_centre_is_a_mismatch(tmp_path):
    # each leg's hold approached 15 mrad past itself and back: the last approach is the other way, a short one
    tele, imu = session(tmp_path, overshoot=0.015)
    p = run(tele, imu, tmp_path / "learn.json")
    assert p.returncode == 1
    r = json.loads((tmp_path / "learn.json").read_text())
    assert any(r["sides"][s]["mismatch_m"] > 0 or r["sides"][s]["uncrossed_m"] > 0 for s in ("up", "down"))


def test_a_play_larger_than_the_approach_is_not_passed(tmp_path):
    # Codex impl review 1: a 0.200 rad play with legs from +-0.151 rad read 0.100 rad and passed
    tele, imu = session(tmp_path, half_up=0.1, half_down=0.1, legs=order_sheet_legs(past=0.151))
    p = run(tele, imu, tmp_path / "learn.json")
    assert p.returncode == 1
    r = json.loads((tmp_path / "learn.json").read_text())
    assert r["problems"]


def test_a_retry_in_the_same_console_session_starts_afresh(tmp_path):
    # an earlier 12 m part before this part's IMU record: the learner's 13 m count starts at this record
    tele, imu = session(tmp_path, prefix_legs=order_sheet_legs())
    p = run(tele, imu, tmp_path / "learn.json")
    assert p.returncode == 0, p.stdout + p.stderr
    r = json.loads((tmp_path / "learn.json").read_text())
    assert r["learner"]["half_up_rad"] == pytest.approx(0.030, abs=0.003)


def test_a_play_just_under_the_cap_passes(tmp_path):
    tele, imu = session(tmp_path, half_up=0.055, half_down=0.055, legs=order_sheet_legs(past=0.35))
    p = run(tele, imu, tmp_path / "learn.json")
    r = json.loads((tmp_path / "learn.json").read_text())
    assert not r["sides"]["up"]["at_cap"] and not r["sides"]["down"]["at_cap"], p.stdout
    assert p.returncode == 0, p.stdout


def test_the_floor_play_proves_the_crossing(tmp_path):
    tele, imu = session(tmp_path)
    p = run(tele, imu, tmp_path / "learn.json", "--floor-play-rad", "0.05")
    assert p.returncode == 0, p.stdout
    r = json.loads((tmp_path / "learn.json").read_text())
    assert r["crossing"]["verdict"] == "crossed" and r["crossing"]["least_span_rad"] >= 0.08


def test_a_play_past_the_approach_fails_with_the_floor_play(tmp_path):
    # Codex impl review 2: a 0.52 rad play approached from +-0.30 rad read 0.079 rad; the halves alone cannot show it
    tele, imu = session(tmp_path, half_up=0.26, half_down=0.26, legs=order_sheet_legs(past=0.3))
    p = run(tele, imu, tmp_path / "learn.json", "--floor-play-rad", "0.52")
    assert p.returncode == 1
    r = json.loads((tmp_path / "learn.json").read_text())
    assert r["crossing"]["verdict"] == "short"


def test_breaks_are_judged_on_the_mcu_clock():
    mcu = np.array([0, 50_000, 100_001, 110_001], dtype=np.int64)  # us: exactly 50 ms, then 50.001 ms
    boot = np.array([1, 1, 1, 2])
    q = np.array([0.0, 0.0, 0.0, 0.0])
    assert rep.record_breaks(mcu, boot, q).tolist() == [False, True, True]
    q[1] = np.nan
    assert rep.record_breaks(mcu, boot, q).tolist() == [True, True, True]


def test_a_still_window_holding_a_lost_count_is_dropped():
    from forklift_core.plant import steer_yaw as sy

    t = np.arange(0, 12_000_000_000, 20_000_000, dtype=np.int64)  # 12 s of standing STATEs at 50 Hz (min 10 s)
    series = sy.StateSeries(t, np.zeros(len(t)), np.zeros(len(t), dtype=np.int64), np.ones(len(t), dtype=np.int64))
    speed = np.zeros(len(t))
    assert len(rep.trusted_windows(series, speed, np.array([], dtype=np.int64))) == 1
    assert rep.trusted_windows(series, speed, t[[300]]) == []


def test_a_floor_play_of_zero_is_taken(tmp_path):
    tele, imu = session(tmp_path)
    p = run(tele, imu, tmp_path / "learn.json", "--floor-play-rad", "0")
    assert p.returncode == 0, p.stdout + p.stderr
    assert json.loads((tmp_path / "learn.json").read_text())["crossing"]["verdict"] == "crossed"
