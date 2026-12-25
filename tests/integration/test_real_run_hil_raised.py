"""17-a (docs/plans/2026-12-08-real-raised-surface-17a.md 2): a raised pick through the HIL command line -- the S10-A's
pallet on a 0.13 m support (a conveyor), put on the floor. One transport from the start to the delivery on the MCU
model: the stand-and-lift on wheels 0 up to the pick height before any moving insert frame, the first moving insert
frame at the pick height, the lift to the plan's carry height (0.24 m, above the floor job's 0.20), the lifted
question naming the support, the raised-surface warning, and the delivery withdrawn and closed as on the floor. The
run is stopped once the insert record is closed ``withdrawn``: the return is the floor job's, unchanged by 17-a and
judged by test_real_run_hil_transport.py (ws1 job 26198: this scene's return held on the HIL return's own stop-arc
stall, plan 8.1, which is not this test's subject).

The HIL model's lift sensor does not wrap, so the C11 carry proof (an operating judgement) is not exercised here; the
synthetic LiDAR and SLAM are as test_real_run_hil_transport.py's and prove nothing of position or contact.
CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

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
import rt_evidence  # noqa: E402
from test_real_run_hil import Runner, events, explained, mcu_model, start_s10  # noqa: E402,F401
from test_real_run_hil_transport import (  # noqa: E402
    FULL_DURATION_S, args_for, closed_record, record_status, session, stage_of_frames, transport_story)

from forklift_core.live import recovery_record as rec  # noqa: E402

PICK_M = 0.13
# behind and beside the conveyor: the S10-A's own destination (4.0, -1.5, -90 deg) is reached only by driving on over the
# spot the pallet was taken from, where the conveyor stands and the body cannot pass (raised drop 5; ws1 job 30117)
DESTINATION = [1.0, -1.5, -1.5708]


def raised_s10a(tmp: Path, surface_m: float = PICK_M) -> Path:
    data = yaml.safe_load((REPO / "config/real/s10a_hil.yaml").read_text())
    data["pallet"]["surface_m"] = surface_m
    data["destination"]["pose"] = list(DESTINATION)
    out = tmp / "s10a_raised_hil.yaml"
    out.write_text(yaml.safe_dump(data, sort_keys=False))
    return out


def answer_all(c, run, state, timeout_s):
    """Every operator request confirmed until the insert record, once opened, is closed again (the ``withdrawn``
    answer taken) or the runner ends by itself; the requests as the console showed them."""
    asked, seen, opened = [], set(), False
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if run.proc.poll() is not None:
            return asked
        status_ = record_status(state)
        opened = opened or status_ == "open"
        if opened and status_ == "closed":
            return asked
        s = c.status
        if s is not None and s["permit"]["state"] == "LATCHED":
            return asked
        op = None if s is None else s.get("operator_request")
        if op is not None and op["serial"] not in seen:
            seen.add(op["serial"])
            try:
                r = c.ask("operator_answer", kind=op["kind"], serial=op["serial"],
                          verdict=rt_evidence.looked_at(run.out / "axis.log", op))
            except AssertionError:
                if run.proc.poll() is not None:
                    return asked
                raise
            if r["t"] == "reject" and r.get("reason") in ("stale_operator_request", "no_operator_request"):
                continue
            assert r["t"] == "ack", r
            asked.append(dict(op))
        time.sleep(0.05)
    raise AssertionError(f"not ended in {timeout_s} s; asked {asked}; status {c.status}")


@pytest.mark.parametrize("chosen", ["in the job file", "during the run"])
def test_a_conveyor_pick_is_put_on_the_floor(mcu_model, tmp_path, chosen):
    """``during the run`` (map placement D9): the job file says the floor, the operator gives the height on the page."""
    live = chosen == "during the run"
    job = raised_s10a(tmp_path, 0.0 if live else PICK_M)
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S,
                 extra_args=[*args_for(state), "--s10a", str(job)], mode="default")
    code, forced = None, False
    outer = time.monotonic() + FULL_DURATION_S + 180
    with session(run) as c, explained(run):
        start_s10(c, answer=False, surface_m=PICK_M if live else None)
        asked = answer_all(c, run, state, outer - time.monotonic())
        try:
            code = run.finish(signal.SIGTERM, timeout=60)  # the delivery is closed: the return is not judged here
        except subprocess.TimeoutExpired:
            forced = True
            run.kill()
    rows = run.rows()
    story = f"{transport_story(rows)}; runner exit {code}"
    assert not forced, story
    # asked as the truck comes to a stand, it may be dropped for a wheel's last turn and asked again: one answer is taken
    taken = [q["kind"] for q in events(rows, "operator_check") if q["event"] == "confirm"]
    assert taken.count("withdrawn") == 1, (asked, story)
    final = rec.read_record(rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME))
    assert final.status == "closed" and final.closed["how"] == "withdrawn", (final, story)
    # the plan's warning at the start and the lifted question naming the support
    warned = [w for w in events(rows, "warning") if w.get("kind") == "raised_surface_real"]
    assert warned and abs(float(warned[0]["pick_m"]) - PICK_M) < 1e-9, story
    lifted = [q for q in asked if q["kind"] == "lifted"]
    assert lifted and abs(float(lifted[0]["pick_surface_m"]) - PICK_M) < 1e-9, (asked, story)
    # what was written: the stand-and-lift on wheels 0 reaching the pick height, the insert moving at it, the carry
    by_stage: dict = {}
    order = []
    stages = stage_of_frames(rows)
    # in the order written (the 16-bit seq wraps from a random start; Codex 17-a impl r1 P3)
    for w in events(rows, "frame_written"):
        if w["kind"] != "DRIVE" or w["seq"] not in stages:
            continue
        ph, q = stages[w["seq"]]
        by_stage.setdefault(ph, []).append(q)
        order.append((ph, q))
    raise_ = by_stage.get("raise_pick", [])
    assert raise_ and all(q["speed_mps"] == 0.0 for q in raise_), story
    assert max(q["lift_m"] for q in raise_) == pytest.approx(PICK_M, abs=0.006), story
    first_insert = next(q for ph, q in order if ph == "insert" and q["speed_mps"] != 0.0)
    assert first_insert["lift_m"] == pytest.approx(PICK_M, abs=0.006), story
    assert not any(ph == "insert" for ph, _q in order[:order.index(("raise_pick", raise_[0]))]), story
    assert max(q["lift_m"] for q in by_stage.get("lift", [])) == pytest.approx(0.24, abs=0.006), story
    assert all(q["speed_mps"] == 0.0 for q in by_stage.get("lift", [])), story
