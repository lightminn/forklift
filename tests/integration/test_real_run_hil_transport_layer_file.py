"""The full transport of test_real_run_hil_transport.py once more, on the layer file's inside-free value. A file of its
own, so that the realtime shards, dealt by file, can run the two long transports side by side.
CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import json
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rt_evidence  # noqa: E402
from test_real_run_hil import (  # noqa: E402,F401 -- mcu_model is the module's fixture
    Runner, end_of, events, explained, mcu_model, model_complete, start_s10)
from test_real_run_hil_transport import (  # noqa: E402
    FULL_DURATION_S, answer_until_ended, args_for, closed_record, last_end, session, transport_story)

from forklift_core.live import recovery_record as rec  # noqa: E402


def test_the_layer_files_inside_free_value_runs_the_full_transport(mcu_model, tmp_path):
    """PR-c1 C5 (Cx2-P2-2): ``--layer-file-inside-free`` keeps the synthetic HIL run on the layer file's value -- the
    assembled grid frees nothing inside the body by itself, the file's ``clean_scan`` gate judges each scan -- and one
    full transport runs on it and is recorded (plan: "runs one full transport and records it").

    #23 (docs/plans/2026-12-07-real-return-progress.md): ws1 jobs 25551/25688/25691/25693 delivered the pallet and
    then ended the return on ``obstacle_no_progress`` 34-47 s after a stop replan (the watch kept the old path's
    baseline), 25657 on the tracking timeout. On the real core neither judgement ends a return now (C2) and the watch
    restarts on every installed tracker (C1), so the test holds the completion: the delivery with its ``withdrawn``
    answer taken, the record closed ``withdrawn``, ``mission_done``, no progress judgement ending anything, and no
    ``progress_stalled`` within 60 s after a stop replan's install (C1 in the run; its proof is the unit test). A run
    that still reaches its own deadline is a finding to diagnose (plan 8.1), not a pass. The process's deadline
    (900 s) is well past the recorded completes (463 s) and the waits below outlast it."""
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S,
                 extra_args=[*args_for(state), "--layer-file-inside-free"], mode="default")
    code, forced = None, False
    # one outer limit for the answers and the process (Codex #23 impl round 1 P2-2): the run's own deadline counts
    # from its session start (after the preparation), its closing then needs its seconds -- the test never signals the
    # run before that; a forced end after it is a failure of its own
    outer = time.monotonic() + FULL_DURATION_S + 180
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        answered = answer_until_ended(c, run, outer - time.monotonic())
        try:
            code = run.finish(timeout=max(1.0, outer - time.monotonic()))
        except subprocess.TimeoutExpired:
            forced = True
            code = run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    rt_evidence.run_end("transport_layer_file", last_end(rows), rows, out)
    assert not forced, "the run did not end by itself within its own deadline and closing"
    cfg = events(rows, "inside_free_config")
    assert cfg == [{"t": "inside_free_config", "grid": False, "per_scan_gate": True, "keep_file": True}], cfg
    story = f"{transport_story(rows)}; runner exit {code}"
    print(f"-- the transport on the layer file's value: {story}")
    assert {"lifted", "settled", "withdrawn"} <= set(answered), (answered, story)  # delivered and withdrawn
    final = rec.read_record(rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME))
    assert final.status == "closed" and final.closed["how"] == "withdrawn", (final, story)
    end = end_of(rows)
    assert end["record_incomplete"] is None, f"inconclusive: host record {end['record_incomplete']}"
    model_complete(end)
    assert end.get("closing") == "confirmed", story
    assert end.get("claim_released") is True, story
    text = json.dumps(rows)
    assert "obstacle_no_progress" not in text and "Tracking timeout" not in text, story  # no progress judgement ended it
    results = end.get("results") or []
    last = results[-1] if results else {}
    assert (last.get("outcome"), last.get("reason")) == ("done", "complete"), story
    assert code == 0 and end["reason"] == "mission_done", story
    stalls = [w for w in events(rows, "warning") if w.get("kind") == "progress_stalled"]
    for r_ in results:
        for sr in r_.get("stop_replans") or []:
            if sr.get("status") != "success":
                continue
            near = [w for w in stalls if w.get("mission_id") == r_.get("mission_id") and w.get("phase") == sr.get("phase")
                    and 0.0 <= float(w["time_s"]) - float(sr["taken_s"]) < 60.0]
            assert not near, (sr, near, story)  # the new path's own baseline (C1)
