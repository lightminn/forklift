"""steer_yaw (steering plan 2026-12-09 section 3): a synthetic session with a known straight-ahead angle, rolling
backlash, curvature, drifting gyro bias and tilted camera is read back."""

import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from forklift_core.plant import steer_yaw as sy
from forklift_core.plant.real_vehicle import load_real_vehicle

ROOT = Path(__file__).resolve().parents[3]
VEH = load_real_vehicle(ROOT / "config/real/vehicle.yaml")
MPC = 2 * math.pi * VEH.wheel_radius_m[0] / VEH.counts_per_wheel_rev[0]
Q0, BACKLASH, L_EFF = 0.02, 0.06, 0.66 / 0.9  # the truck turns 10 % less than the ideal map
UP = np.array([0.0, -math.cos(0.1), math.sin(0.1)])  # SDK y down, camera pitched 0.1 rad
G = 9.80665
RUNS = [(0.0, "above"), (0.0, "below"), (0.0, "above"), (0.0, "below"), (0.15, "above"), (0.15, "below"),
        (-0.15, "above"), (-0.15, "below"), (0.30, "below"), (-0.30, "above"), (0.45, "below"), (-0.45, "above")]


def kappa_true(q, side):
    """The wheels lag the KTH by half the backlash, behind the way the steering came from."""
    qw = q + (BACKLASH / 2 if side == "above" else -BACKLASH / 2)
    return math.tan(qw - Q0) / L_EFF


def session(*, runs=RUNS, seed=1, still_s=12.0, drive_s=6.0, v=0.15):
    """State rows at 100 Hz, gyro at 200 Hz, accel at 100 Hz, on one host clock."""
    rng = np.random.default_rng(seed)
    dt = 0.01
    q_now, s_left, t = 0.0, 0.0, 0.0
    state, yaw_rate = [], []  # (t, q, count), (t, yaw rate)

    def hold(seconds, q, omega=0.0, speed=0.0, kappa=0.0):
        nonlocal t, s_left
        for _ in range(int(round(seconds / dt))):
            t += dt
            s_left += speed * (1 - kappa * VEH.track_m / 2) * dt
            state.append((t, q + rng.normal(0, 0.0003), math.floor(s_left / MPC)))
            yaw_rate.append((t, omega))

    hold(still_s, q_now)
    for q, side in runs:
        q_side = q + (0.1 if side == "above" else -0.1)
        hold(1.0, q_side)
        hold(still_s, q)
        k = kappa_true(q, side)
        hold(drive_s, q, omega=k * v, speed=v, kappa=k)
        hold(0.5, q)
    hold(still_s, q)
    st = sy.StateSeries(np.array([int(r[0] * 1e9) for r in state]), np.array([r[1] for r in state]),
                        np.array([r[2] for r in state], dtype=np.int64), np.full(len(state), 7))
    tg = np.arange(0.0, t, 0.005)
    om = np.interp(tg, [r[0] for r in yaw_rate], [r[1] for r in yaw_rate])
    bias = np.column_stack([0.003 + 2e-5 * tg, -0.002 + 1e-5 * tg, 0.001 - 1.5e-5 * tg])
    gyro = om[:, None] * UP + bias + rng.normal(0, 0.002, (len(tg), 3))
    ta = np.arange(0.0, t, 0.01)
    accel = G * UP + rng.normal(0, 0.02, (len(ta), 3))
    imu = sy.ImuSeries((tg * 1e9).astype(np.int64), gyro, (ta * 1e9).astype(np.int64), accel)
    return st, imu


def run_fit(st, imu):
    v = sy.left_speed(st, MPC)
    biases, up = sy.bias_and_up(imu, sy.still_windows(st, v))
    rows, skipped = sy.segment_rows(st, imu, biases, up, metres_per_count=MPC, track_m=VEH.track_m)
    assert skipped == []
    return rows, up, sy.fit(rows, end_q=(-0.7854, 0.7854))


def test_the_session_is_read_back():
    st, imu = session()
    rows, up, res = run_fit(st, imu)
    assert abs(float(up @ UP)) > 0.9999
    assert len(rows) == len(RUNS)
    for r, (q, side) in zip(rows, RUNS):
        assert r["approach"] == side and r["q_rad"] == pytest.approx(q, abs=0.001)
        assert r["kappa_inv_m"] == pytest.approx(kappa_true(q, side), abs=0.01 + 0.02 * abs(kappa_true(q, side)))
    assert res["q0_rad"] == pytest.approx(Q0, abs=0.003)
    assert res["b_roll_rad"] == pytest.approx(BACKLASH, abs=0.006)
    assert res["problems"] == []
    qs, ks = np.asarray(res["table"]).T
    assert qs[0] == -0.7854 and qs[-1] == 0.7854 and ks[0] == -ks[-1]
    assert np.all(np.diff(qs) > 0) and np.all(np.diff(ks) > 0)
    assert (res["q0_rad"], 0.0) in res["table"]
    half = {round(r["q_rad"], 2): r["half_difference_inv_m"] for r in res["kappa_residual"]}
    assert set(half) == {0.0, 0.15, -0.15}  # the angles measured from both sides
    assert half[0.15] == pytest.approx(abs(kappa_true(0.15, "above") - kappa_true(0.15, "below")) / 2, rel=0.1)


def test_without_a_still_window_there_is_no_bias():
    st, imu = session(still_s=5.0)
    with pytest.raises(ValueError, match="no still window"):
        sy.bias_and_up(imu, sy.still_windows(st, sy.left_speed(st, MPC)))


def test_one_side_only_gives_no_q0():
    st, imu = session(runs=[(0.15, "above"), (0.30, "below")])
    _rows, _up, res = run_fit(st, imu)
    assert res["q0_rad"] is None and res["problems"]


def test_one_approach_alone_proposes_no_q0_nor_table():
    """Codex yaw review P2-4: the straight runs and arcs from one side give that side's crossing only."""
    st, imu = session(runs=[(0.0, "above"), (0.15, "above"), (-0.15, "above"), (0.30, "below")])
    _rows, _up, res = run_fit(st, imu)
    assert res["q0_by_approach_rad"]["above"] is not None and res["q0_by_approach_rad"]["below"] is None
    assert res["q0_rad"] is None and res["table"] is None and any("both approaches" in p for p in res["problems"])


def test_repeats_at_one_angle_on_both_sides_of_zero_are_not_a_crossing():
    assert sy.zero_crossing([(0.0, -0.01), (0.0, 0.01)]) is None


def test_a_gyro_gap_inside_a_run_skips_it_and_says_why():
    """Codex yaw review P2-3: a run the gyro covers only partly is not read with the whole wheel distance."""
    st, imu = session()
    t_run = 13.0 + 1.0 + 12.0 + 2.0  # inside the first run's drive
    keep = (imu.gyro_t_ns < t_run * 1e9) | (imu.gyro_t_ns > (t_run + 3.0) * 1e9)
    cut = sy.ImuSeries(imu.gyro_t_ns[keep], imu.gyro[keep], imu.accel_t_ns, imu.accel)
    v = sy.left_speed(st, MPC)
    biases, up = sy.bias_and_up(cut, sy.still_windows(st, v))
    rows, skipped = sy.segment_rows(st, cut, biases, up, metres_per_count=MPC, track_m=VEH.track_m)
    assert len(rows) == len(RUNS) - 1 and [s["reason"] for s in skipped] == ["the gyro does not cover the segment"]


def test_a_still_window_running_past_the_imu_record_is_cut_to_it():
    """Codex yaw r2 P2-4: the console keeps recording after the IMU stops; the last still window's overlap (>= 10 s)
    still gives the last run its bias."""
    st, imu = session()
    end = int(st.t_ns[-1]) - int(1.5e9)  # the IMU stops 1.5 s before the console's last still window ends
    g, a = imu.gyro_t_ns <= end, imu.accel_t_ns <= end
    imu = sy.ImuSeries(imu.gyro_t_ns[g], imu.gyro[g], imu.accel_t_ns[a], imu.accel[a])
    rows, _up, res = run_fit(st, imu)
    assert len(rows) == len(RUNS) and res["problems"] == []


def test_the_gyro_is_integrated_over_the_wheel_distances_own_ends():
    """Codex yaw r2 P2-5: a gyro whose samples start and end ~90 ms inside a run (allowed by the coverage rule) still
    gives that run's yaw over the whole run."""
    st, imu = session()
    v = sy.left_speed(st, MPC)
    biases, up = sy.bias_and_up(imu, sy.still_windows(st, v))
    segs = sy.steady_segments(st, v)
    keep = np.ones(len(imu.gyro_t_ns), bool)
    for i, j in segs:
        t0, t1 = int(st.t_ns[i]), int(st.t_ns[j - 1])
        # the samples inside each end dropped for 90 ms: the step across each end stays under 0.1 s (allowed)
        keep &= ~(((imu.gyro_t_ns > t0) & (imu.gyro_t_ns < t0 + int(0.090e9)))
                  | ((imu.gyro_t_ns > t1 - int(0.090e9)) & (imu.gyro_t_ns < t1)))
    cut = sy.ImuSeries(imu.gyro_t_ns[keep], imu.gyro[keep], imu.accel_t_ns, imu.accel)
    full, _ = sy.segment_rows(st, imu, biases, up, metres_per_count=MPC, track_m=VEH.track_m)
    rows, skipped = sy.segment_rows(st, cut, biases, up, metres_per_count=MPC, track_m=VEH.track_m)
    assert skipped == [] and len(rows) == len(full)
    for a, b in zip(rows, full):
        assert a["kappa_inv_m"] == pytest.approx(b["kappa_inv_m"], abs=0.002 + 0.003 * abs(b["kappa_inv_m"]))


def test_a_gyro_gap_across_a_runs_end_skips_it():
    """Codex yaw r3 P2-2: a 195 ms gap straddling a run's start is not bridged by the end interpolation."""
    st, imu = session()
    v = sy.left_speed(st, MPC)
    biases, up = sy.bias_and_up(imu, sy.still_windows(st, v))
    i, _j = sy.steady_segments(st, v)[4]
    t0 = int(st.t_ns[i])
    keep = ~((imu.gyro_t_ns > t0 - int(0.1e9)) & (imu.gyro_t_ns < t0 + int(0.095e9)))
    cut = sy.ImuSeries(imu.gyro_t_ns[keep], imu.gyro[keep], imu.accel_t_ns, imu.accel)
    rows, skipped = sy.segment_rows(st, cut, biases, up, metres_per_count=MPC, track_m=VEH.track_m)
    assert len(rows) == len(RUNS) - 1 and len(skipped) == 1 and "gyro" in skipped[0]["reason"]


def test_a_state_gap_breaks_a_still_window():
    st, imu = session()
    i = int(np.searchsorted(st.t_ns, int(5e9)))
    gap = sy.StateSeries(np.concatenate((st.t_ns[:i], st.t_ns[i + 60:])), np.concatenate((st.q[:i], st.q[i + 60:])),
                         np.concatenate((st.count_l[:i], st.count_l[i + 60:])), np.concatenate((st.boot[:i], st.boot[i + 60:])))
    windows = sy.still_windows(gap, sy.left_speed(gap, MPC))
    assert all(not (w[0] < 5e9 < w[1]) for w in windows)


def test_two_host_boots_are_refused():
    st, imu = session(runs=RUNS[:2])
    st2 = sy.StateSeries(st.t_ns, st.q, st.count_l, st.boot, host_boot="a")
    imu2 = sy.ImuSeries(imu.gyro_t_ns, imu.gyro, imu.accel_t_ns, imu.accel, host_boot="b")
    with pytest.raises(ValueError, match="host boots"):
        sy.check_together(st2, imu2)


def test_a_cut_last_line_is_dropped(tmp_path):
    st, imu = session(runs=RUNS[:2])
    tele, imu_p = write_records(st, imu, tmp_path)
    tele.write_text(tele.read_text() + '{"t": "state", "host_n')
    assert len(sy.load_state(tele).t_ns) == len(st.t_ns)


def test_zero_crossing_needs_both_sides():
    assert sy.zero_crossing([(0.0, -0.1), (0.1, 0.1)]) == pytest.approx(0.05)
    assert sy.zero_crossing([(0.0, 0.1), (0.1, 0.2)]) is None


def write_records(st, imu, d: Path):
    tele, imu_p = d / "teleop.jsonl", d / "imu.jsonl"
    with tele.open("w") as fh:
        fh.write(json.dumps({"t": "header", "schema": "teleop_bridge_record/1"}) + "\n")
        for t, q, c, b in zip(st.t_ns, st.q, st.count_l, st.boot):
            fh.write(json.dumps({"mcu_time_us": 0, "boot_id": int(b), "steering_rad": float(q),
                                 "wheel_count_left": int(c), "t": "state", "host_ns": int(t)}) + "\n")
    with imu_p.open("w") as fh:
        fh.write(json.dumps({"t": "header", "schema": "imu_record/1"}) + "\n")
        for s, ts, xyz in (("g", imu.gyro_t_ns, imu.gyro), ("a", imu.accel_t_ns, imu.accel)):
            for t, (x, y, z) in zip(ts, xyz):
                fh.write(json.dumps({"t": "imu", "s": s, "dev_us": None, "host_ns": int(t), "x": x, "y": y,
                                     "z": z}) + "\n")
    return tele, imu_p


def test_the_tool_reads_the_two_records(tmp_path):
    st, imu = session()
    tele, imu_p = write_records(st, imu, tmp_path)
    out = tmp_path / "fit.json"
    p = subprocess.run([sys.executable, str(ROOT / "tools/steer_yaw_fit.py"), "--teleop", str(tele), "--imu",
                        str(imu_p), "--out", str(out)], capture_output=True, text=True, cwd=ROOT)
    assert p.returncode == 0, p.stdout + p.stderr
    assert "proposed steering_map" in p.stdout
    rep = json.loads(out.read_text())
    assert rep["q0_rad"] == pytest.approx(Q0, abs=0.003) and len(rep["segments"]) == len(RUNS)


def test_the_tool_refuses_records_that_were_not_taken_together(tmp_path):
    st, imu = session()
    shifted = sy.ImuSeries(imu.gyro_t_ns + int(1e12), imu.gyro, imu.accel_t_ns + int(1e12), imu.accel)
    tele, imu_p = write_records(st, shifted, tmp_path)
    p = subprocess.run([sys.executable, str(ROOT / "tools/steer_yaw_fit.py"), "--teleop", str(tele), "--imu",
                        str(imu_p)], capture_output=True, text=True, cwd=ROOT)
    assert p.returncode == 2 and "REFUSED" in p.stderr


def test_angles_beyond_the_maps_ends_are_named():
    st, imu = session()
    rows, _skipped = sy.segment_rows(st, imu, *sy.bias_and_up(imu, sy.still_windows(st, sy.left_speed(st, MPC))),
                                     metres_per_count=MPC, track_m=VEH.track_m)
    res = sy.fit(rows, end_q=(-0.2374, 0.2374))  # the map before 2026-12-08
    assert any("outside the steering map's ends" in p for p in res["problems"])


def test_zero_crossing_reads_the_sign_changing_neighbours_in_q_order():
    """Codex yaw r4 P2-3: (-0.15, -0.18) and (0, +0.08) are the neighbours that change sign, not (-0.30, -0.06)."""
    assert sy.zero_crossing([(-0.30, -0.06), (-0.15, -0.18), (0.0, 0.08)]) == pytest.approx(-0.15 + 0.15 * 0.18 / 0.26)
    assert sy.zero_crossing([(-0.2, -0.1), (-0.1, 0.05), (0.0, -0.02), (0.1, 0.1)]) is None  # crosses three times


def test_a_run_over_a_left_encoder_jump_is_skipped_and_says_why():
    """Codex yaw r4 P2-2: the firmware drops a jumped increment and DEGRADE drives on -- that run's distance is short,
    so it is skipped (the state row's fault_flags)."""
    st, imu = session()
    v = sy.left_speed(st, MPC)
    seg = sy.steady_segments(st, v)[2]
    bad = np.zeros(len(st.t_ns), bool)
    bad[(seg[0] + seg[1]) // 2] = True
    st2 = sy.StateSeries(st.t_ns, st.q, st.count_l, st.boot, enc_bad=bad)
    biases, up = sy.bias_and_up(imu, sy.still_windows(st2, v))
    rows, skipped = sy.segment_rows(st2, imu, biases, up, metres_per_count=MPC, track_m=VEH.track_m)
    assert len(skipped) == 1 and "ENCODER_JUMP_L" in skipped[0]["reason"]
    assert skipped[0]["t0_ns"] == st.t_ns[seg[0]] and len(rows) == len(sy.steady_segments(st, v)) - 1
    # the tape check's drives flag that roll (Codex yaw r5 P2-1)
    flagged = [d for d in sy.drives(st2, v, MPC) if d["left_counts_lost"]]
    assert len(flagged) == 1 and flagged[0]["t0_ns"] <= st.t_ns[seg[0]] <= flagged[0]["t1_ns"]


def test_the_state_rows_fault_flags_mark_a_lost_left_count(tmp_path):
    p = tmp_path / "rec.jsonl"
    rows = [{"t": "state", "host_ns": k * 10_000_000, "steering_rad": 0.0, "wheel_count_left": k, "boot_id": 1,
             "fault_flags": ["ENCODER_JUMP_L"] if k == 3 else ["ENCODER_JUMP_R"] if k == 4 else []} for k in range(6)]
    p.write_text("".join(json.dumps(r) + "\n" for r in rows))
    assert sy.load_state(p).enc_bad.tolist() == [False, False, False, True, False, False]


def test_an_exact_zero_is_a_touch_unless_the_signs_either_side_differ():
    """Codex yaw r5 P2-2."""
    assert sy.zero_crossing([(-0.3, -0.2), (-0.2, 0.0), (-0.1, -0.1), (0.0, 0.1)]) == pytest.approx(-0.05)
    assert sy.zero_crossing([(-0.1, -0.1), (0.0, 0.0), (0.1, 0.1)]) == pytest.approx(0.0)


def test_a_full_turn_between_still_windows_is_reported_whole():
    """Codex yaw r5 P2-3: the circle check reads the yaw between the stills, start and stop included."""
    st, imu = session()
    t_end = int(imu.gyro_t_ns[-1])
    tg = np.arange(t_end + 5_000_000, t_end + 100_000_000_000, 5_000_000)
    rate = np.where((tg > t_end + 20e9) & (tg < t_end + 80e9), 2 * math.pi / 60e9 * 1e9, 0.0)
    gyro = np.vstack((imu.gyro, rate[:, None] * UP + imu.gyro[-1] * 0))
    accel_t = np.concatenate((imu.accel_t_ns, tg[::2]))
    accel = np.vstack((imu.accel, np.outer(np.ones(len(tg[::2])), G * UP)))
    imu2 = sy.ImuSeries(np.concatenate((imu.gyro_t_ns, tg)), gyro, accel_t, accel)
    biases, up = sy.bias_and_up(imu2, [(int(imu.gyro_t_ns[0]), int(imu.gyro_t_ns[0] + 11e9)),
                                       (t_end + 1_000_000_000, t_end + 19_000_000_000),
                                       (t_end + 81_000_000_000, t_end + 99_000_000_000)])
    spins = sy.turns(imu2, biases, up)
    assert len(spins) == 1 and spins[0]["dpsi_deg"] == pytest.approx(360.0, abs=1.0)
