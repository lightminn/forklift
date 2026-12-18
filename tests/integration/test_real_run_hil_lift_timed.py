"""docs/plans/2026-12-17-lift-by-drive-time.md 4: the full transport on the MCU model without its lift encoder, by drive
time alone. Judged by where the model's forks really are (the axis log), never by the estimate: off the floor all the
way with the pallet, down before they are pulled out -- with the real speeds 15 % off the measured ones either way and
slow both ways (a low battery), and with the encoder lost on the way.

As test_real_run_hil_transport.py: the synthetic LiDAR and SLAM prove nothing of position or contact. CPU: 4 or more."""

from __future__ import annotations

import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
import rt_evidence  # noqa: E402
from test_real_run_hil import (  # noqa: E402,F401 -- mcu_model is the module's fixture
    Runner, axis_rows, complete, events, explained, mcu_model, start_s10)
from test_real_run_hil_transport import (  # noqa: E402
    FULL_DURATION_S, answer_until_ended, args_for, closed_record, last_end, session, stage_of_frames, transport_story)

UP, DOWN, DELAY_S = 0.04, 0.05, 0.1  # what the table says was measured
OUT_M = 0.012  # under this the bundled pallet stands on the floor and the forks come out (the settled check's height)


def table(tmp_path, up=UP, down=DOWN) -> Path:
    p = tmp_path / "lift_timed.yaml"
    p.write_text(f"schema: lift_timed/1\nmeasured: true\nup_duty: 0.15\ndown_duty: 0.06\nreverse: false\n"
                 f"empty: {{up_mps: {up}, down_mps: {down}}}\nloaded: null\nstart_delay_s: {DELAY_S}\ntop_m: 0.28\n"
                 "battery_v: null\nsink_m_per_min: null\n")
    return p


def transport(mcu_model, tmp_path, model_args, timed):
    """One full transport, every question confirmed: its rows, the model's ticks and the answers."""
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S, mode="default", model_args=model_args,
                 extra_args=[*args_for(state), "--lift-timed", str(timed)])
    shown = []
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        shown.append(c.status.get("lift_estimate"))
        outer = time.monotonic() + FULL_DURATION_S + 180
        answered = answer_until_ended(c, run, outer - time.monotonic())
        shown.append((c.status or {}).get("lift_estimate"))
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            code = run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    rt_evidence.run_end("transport_lift_timed", last_end(rows), rows, out)
    try:
        end = complete(rows, code)
        assert end["reason"] == "mission_done", end["reason"]
        assert [(e["outcome"], e["reason"]) for e in end["results"]][-1:] == [("done", "complete")], end["results"]
        assert {"lifted", "settled", "withdrawn"} <= set(answered), answered
    except AssertionError as exc:
        raise AssertionError(f"{exc}\n-- the transport: {transport_story(rows)}") from exc
    return rows, axis_rows(out / "axis.log"), shown


def heights(rows, axis, since_us=0) -> dict:
    """The forks' true height above their start at every written moving DRIVE, by stage (``since_us``: from that tick of
    the board on)."""
    floor, out, i = axis[0][3], {}, 0
    stages = stage_of_frames(rows)
    for w in events(rows, "frame_written"):
        if w["kind"] != "DRIVE":  # the run's first write, a DISARM, carries a seq a later DRIVE reaches (ws1 30166)
            continue
        ph, q = stages.get(w["seq"], (None, None))
        if q is None or q["speed_mps"] == 0.0:
            continue
        while i + 1 < len(axis) and axis[i + 1][7] <= w["written_ns"]:
            i += 1
        if axis[i][0] < since_us:
            continue
        out.setdefault(ph, []).append(axis[i][3] - floor)
    return out


def judge(rows, axis, since_us=0, legs=("extract", "transport")) -> None:
    h = heights(rows, axis, since_us)
    for leg in legs:
        assert h[leg] and min(h[leg]) > 0.05, (leg, min(h[leg]))
        assert max(h[leg]) - min(h[leg]) < 0.002, (leg, min(h[leg]), max(h[leg]))  # nothing ran while driving
    assert max(h["withdraw"]) < OUT_M, max(h["withdraw"])
    assert max(h["return_home"]) < OUT_M, max(h["return_home"])


@pytest.mark.parametrize("up,down", [(1.15, 0.85), (0.85, 0.85)], ids=["up_fast_down_slow", "slow_both"])
def test_the_transport_ends_without_the_lift_encoder(mcu_model, tmp_path, up, down):
    rows, axis, shown = transport(
        mcu_model, tmp_path, ("--kth-invalid-at-ms", "H:0", "--lift-open",
                              f"{UP * up}:{DOWN * down}:{round(DELAY_S * 1000)}"), table(tmp_path))
    judge(rows, axis)
    assert shown[0] is not None and shown[0]["lost"] is False and shown[-1]["height_m"] == 0.0, shown


def rises(rows, axis) -> tuple:
    """How many separate presses raised the forks (a stand of 50 ms or more between two), and the height they reached."""
    floor, n, last, up_at = axis[0][3], 0, axis[0][3], None
    for r in axis:
        if r[3] > last + 1e-9:
            n += up_at is None or r[0] - up_at > 50_000
            up_at = r[0]
        last = r[3]
    return n, max(r[3] for r in axis) - floor


@pytest.mark.parametrize("up,presses", [(0.1, 1), (0.025, 3)], ids=["one_press", "three_presses"])
def test_one_press_and_three_presses_raise_the_same_height(mcu_model, tmp_path, up, presses):
    """Lead, 2026-12-17: every press starts late (0.1 s here), and that is taken off each time. The forks' true height
    against the target, at the speed measured."""
    rows, axis, _shown = transport(
        mcu_model, tmp_path, ("--kth-invalid-at-ms", "H:0", "--lift-open", f"{up}:{DOWN}:{round(DELAY_S * 1000)}"),
        table(tmp_path, up=up))
    judge(rows, axis)
    n, top = rises(rows, axis)
    assert n == presses and abs(top - 0.20) < 0.006, (n, top)  # lift_target_m


def test_the_encoder_lost_while_carrying_goes_on_by_drive_time(mcu_model, tmp_path):
    """The plant's own speeds (0.1 m/s a unit duty); the encoder goes once the pallet is up and on
    its way, and reads again 5 s later: the board keeps the lift cut for that arming, so the estimate stays."""
    rows, axis, shown = transport(mcu_model, tmp_path, ("--kth-invalid-at-ms", "H:75000:5000"),
                                  table(tmp_path, up=0.015, down=0.006))
    src = events(rows, "lift_source")
    assert [s["source"] for s in src] == ["drive_time"] and src[0]["lost"] and src[0]["height_m"] > 0.05, src
    # from the loss on: before it the encoder's own control is still closing its last millimetres as the truck starts out
    lost_us = src[0]["mcu_us"]
    at = next(r for r in axis if r[0] >= lost_us)[3] - axis[0][3]
    later = heights(rows, axis, lost_us)
    print("lost at", lost_us, at, {k: (min(v), max(v)) for k, v in later.items()})
    judge(rows, axis, lost_us, legs=("transport",))
    assert all(abs(v - at) < 0.002 for leg in ("extract", "transport") for v in later.get(leg, ())), at
    assert shown[0] is None and shown[-1]["lost"] is True, shown
