"""Real play PR-2b (docs/plans/2026-12-12-real-play-compensation.md section 6): the closed loop once with a fixed
steering dead band in the model's plant and the LiDAR cast from the wheel-side truth -- the full transport (its
transport leg turns to the destination at (4.0, -1.5, -90 deg)) with a matching ``play_compensation`` entry here, and
with the compensation absent in test_real_run_hil_play_absent.py (two files, so that the realtime shards, dealt by
file, can run them side by side). The wheel starts in the middle of its play, so the straight approach is the
same in both; on the turns the wheel lags the motor by the half play, which the loop's odometry (on the motor) does not
see without the compensation, and does see (and the inverse closes) with it. The end row's ``hil_wheel_truth`` is the
gap between the loop's pose and the truth. Either run may end at its own deadline in return_home: the HIL transport's
known stall there (docs/plans/2026-12-11-real-blocked-escape.md section 1) comes with or without play. Synthetic: the play and the plant are not truck values.
CPU: 4 or more, as test_real_run_hil.py."""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

pytest.importorskip("websockets")

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "plant"))
import rt_evidence  # noqa: E402
import test_real_run_hil as base  # noqa: E402
import test_real_run_hil_transport as tp  # noqa: E402
from test_real_play import entry  # noqa: E402

# each run's own deadline: every turning leg is driven within about 220 s and a run completes in about 360-400 s (kept
# records of 2026-12-17); a run standing in return_home waits for this deadline and nothing else
PLAY_DURATION_S = 600
# The two runs are judged apart, each on its own side of one bound: absent above GAP_M and 2 * GAP_YAW_RAD, fixed below
# GAP_M and GAP_YAW_RAD. Both holding implies the direct comparison the one test made (the fixed run's yaw gap under half
# of the absent run's, its position gap under the absent run's). Seen: absent 0.26-0.47 m / 0.25-0.27 rad, fixed < 1e-6.
GAP_M, GAP_YAW_RAD = 0.01, 0.01
PLAY = "0.04:0.03:0.0"  # the plant: half up 0.04, half down 0.03, the wheel starting on the motor
CONDITIONS = ["unloaded_forward", "unloaded_reverse", "loaded_forward", "loaded_reverse"]


@pytest.fixture(scope="module")
def mcu_model(tmp_path_factory) -> Path:
    if shutil.which("cmake") is None or (shutil.which("cc") is None and shutil.which("gcc") is None):
        pytest.skip("cmake or a C compiler missing")
    build = tmp_path_factory.mktemp("mcu_model_build")
    env = {**os.environ, "PYTHONPATH": str(REPO / "src")}
    for cmd in (["cmake", "-S", str(REPO / "firmware"), "-B", str(build), "-DFW_MCU_MODEL=ON",
                 f"-DFW_PYTHON={sys.executable}"], ["cmake", "--build", str(build), "--target", "mcu_model", "-j2"]):
        r = subprocess.run(cmd, capture_output=True, text=True, env=env)
        assert r.returncode == 0, r.stdout + r.stderr
    return build / "mcu_model"


def vehicle_with_entry(tmp: Path) -> Path:
    src = REPO / "config/real/vehicle.yaml"
    data = yaml.safe_load(src.read_text())
    data["chassis_model"] = str((src.parent / data["chassis_model"]).resolve())
    ev = {**entry()["evidence"], "e_up_rad": 0.005, "e_down_rad": 0.005}  # the plant's play is exact
    data["steering_control"]["play_compensation"] = entry(half_up_rad=0.04, half_down_rad=0.03, evidence=ev,
                                                          conditions=CONDITIONS)
    out = tmp / "vehicle_play.yaml"
    out.write_text(yaml.safe_dump(data, sort_keys=False))
    return out


def transport_with_play(mcu_model, tmp: Path, name: str, extra=()):
    out, state = tmp / name, tmp / f"{name}_state"
    out.mkdir()
    tp.closed_record(state)
    run = base.Runner(mcu_model, out, duration_s=PLAY_DURATION_S, mode="default",
                      extra_args=[*tp.args_for(state), "--hil-steer-play", PLAY, *extra])
    code, forced = None, False
    with tp.session(run) as c, base.explained(run):
        base.start_s10(c, answer=False)
        outer = time.monotonic() + PLAY_DURATION_S + 180
        tp.answer_until_ended(c, run, outer - time.monotonic())
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            forced = True  # ended by the test: not a valid run of either kind (Codex PR-2b r2 P2)
            code = run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    ends = base.events(rows, "end")
    rt_evidence.run_end(f"play_{name}", ends[-1] if ends else {"reason": "no end row"}, rows, out)
    assert not forced, "the run did not end by itself"
    axis = [line.split() for line in (out / "axis.log").read_text().splitlines()]
    trace = [line.split() for line in (out / "hil_truth.log").read_text().splitlines()]
    return base.end_of(rows), rows, axis, code, trace


def mirror_error(axis, trace) -> float:
    """The largest |mirrored wheel - the plant's wheel| over the STATEs, each against the model's axis row of the same
    MCU time (the STATE and the row carry the same tick's d.time_us; a STATE with no row fails -- Codex PR-2b r1-r2)."""
    wheel = {int(r[0]): float(r[9]) for r in axis}
    worst = 0.0
    for r in trace:
        t = int(r[0])
        assert t in wheel, f"no axis row at MCU {t} us"
        worst = max(worst, abs(float(r[2]) - wheel[t]))
    return worst


def judged_gap(mcu_model, tmp: Path, name: str, extra=()):
    """One transport with the play, judged complete and its mirror true; its ``hil_wheel_truth`` and rows."""
    end, rows, axis, rc, trace = transport_with_play(mcu_model, tmp, name, extra)
    tr = end["hil_wheel_truth"]
    worst = mirror_error(axis, trace)
    print(f"\nHIL play {name} ({end['reason']}): {tr}, mirror error {worst:.5f}")
    # the record complete (the uncompensated run's too: its gap is read from it -- Codex PR-2b r1 P2)
    assert end["record_incomplete"] is None and "hil_truth_log" not in end, end
    base.model_complete(end)
    # ended by itself: done, or its own deadline (the uncompensated run may not finish) -- with its closing
    assert end["reason"] in ("mission_done", "deadline_before_done", "deadline"), end["reason"]
    assert end["closing"] == "confirmed", end
    # the claim released and the exit code the end reason gives: 0 done, 1 its deadline (Codex PR-2b r3 P2)
    assert end.get("claim_released") is True, end
    assert rc == (0 if end["reason"] == "mission_done" else 1), (rc, end["reason"])
    assert tr["steer_play"] == [0.04, 0.03, 0.0] and tr["states"] > 100 and len(trace) == tr["states"]
    assert tr["steer_missing"] == 0, tr  # every STATE's truth checkable
    # the mirror is the plant's wheel on every STATE, driving included (the KTH's counts and the STATE rate apart)
    assert all(len(r) == 10 for r in axis)
    assert worst < 0.004
    return tr, rows


def test_the_compensation_keeps_the_loop_on_the_wheel_side_truth(mcu_model, tmp_path):
    f, rows = judged_gap(mcu_model, tmp_path, "fixed", ["--vehicle", str(vehicle_with_entry(tmp_path))])
    # the compensated run drives every turning leg on the truth: transport and withdraw with moving DRIVEs, then done
    # or the HIL's own return_home stall by the obstacle at (2.6, 1.4) (docs/plans/2026-12-11-real-blocked-escape.md
    # section 1: 5 of 6 transport runs on 2026-12-10, with no play) -- that stall is no verdict on the compensation
    moved = {ph for ph, q in tp.stage_of_frames(rows).values() if q["speed_mps"] != 0.0}
    assert {"extract", "transport", "withdraw"} <= moved, sorted(moved)
    assert any(r.get("t") == "play_compensation" for r in rows)
    # with it the loop stays on the truth (without it the turns part them: test_real_run_hil_play_absent.py)
    assert f["max_gap_yaw_rad"] < GAP_YAW_RAD and f["max_gap_m"] < GAP_M, f
