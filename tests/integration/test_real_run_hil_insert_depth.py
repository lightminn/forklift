"""B3-2 (docs/plans/2026-12-11-real-insert-depth-observe.md): the insert-depth check observed through the HIL command
line -- ``--insert-depth-check observe`` against the same S10-A run with it off: the same phases and the same end
(``s10_lifted``, the closing confirmed), the tick intervals within the off run's spread, exactly one final row for the
one insertion and the header naming the mode. The synthetic scan and SLAM prove nothing of the verdict itself (the
observer's own judgement is test_insert_depth_real.py's); this is the wiring and the tick under the real worker
process. CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import signal
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("websockets")

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
from test_real_run_hil import Console, Runner, complete, events, mcu_model, start_s10  # noqa: E402,F401


def _s10(model, out: Path, extra=()):
    out.mkdir()
    run = Runner(model, out, duration_s=120, extra_args=extra)
    c = Console(run.port)
    try:
        start_s10(c, run)
        c.wait(lambda s: s["permit"]["state"] == "LATCHED", 60)
    finally:
        c.close()
        code = run.finish(signal.SIGTERM)
    rows = run.rows()
    end = complete(rows, code)
    assert [e["reason"] for e in end["results"]] == ["s10_lifted"], end
    assert end["closing"] == "confirmed"
    return rows


def _phases(rows):
    seq = []
    for t in events(rows, "tick"):
        if t["phase"] and (not seq or seq[-1] != t["phase"]):
            seq.append(t["phase"])
    return seq


def _p95(rows):
    return float(np.percentile([t["interval_s"] for t in events(rows, "tick") if t["interval_s"] is not None], 95))


def test_observe_runs_the_same_s10_with_one_row_for_its_insertion(mcu_model, tmp_path):
    off = _s10(mcu_model, tmp_path / "off")
    on = _s10(mcu_model, tmp_path / "on", extra=("--insert-depth-check", "observe"))
    assert events(off, "head")[0]["insert_depth_check"] == "off"
    assert events(on, "head")[0]["insert_depth_check"] == "observe"
    assert _phases(on) == _phases(off)
    assert not events(off, "insert_depth_real")
    got = events(on, "insert_depth_real")
    assert not [e for e in got if str(e.get("reason", "")).startswith("exception")], got
    finals = [e for e in got if e.get("final")]
    assert len(finals) == 1 and finals[0]["serial"] == 1, got
    if finals[0].get("npz"):
        assert (tmp_path / "on" / finals[0]["npz"]).is_file(), finals[0]
    print("insert_depth_real final:", finals[0])  # the run's evidence (pytest -rP)
    p_off, p_on = _p95(off), _p95(on)
    print("tick interval p95 off / observe:", p_off, p_on)
    assert p_on <= max(1.5 * p_off, 0.025), (p_on, p_off)  # 20 ms ticks: the observer adds no tick time
