"""A realtime test's unintended retry, written to the run's evidence file (tests/conftest.py prints it in the summary).

The realtime harnesses re-run what wall-clock load spoiled -- a HIL scenario whose model ticked late (observed_only), a
profile trial a live gate voided, a bridge stall the scheduler overshot -- and pass on the retry, so a pass alone does
not show how often the load reached them. Each retry leaves one line here, keyed by its test, so a run can be compared
with another by its retries and not only by its failures (lead 2026-11-30, the realtime-stage sharding trial)."""

from __future__ import annotations

import json
import os

ENV = "FORKLIFT_LOOP_EVIDENCE"  # the same file as the teleop harness's to_ready evidence


def retry(kind: str, *, final: bool, **fields) -> None:
    """One spoiled attempt. ``final`` marks the last allowed attempt (no retry follows it: the test then fails), so a
    run's retries are the lines with ``final`` false. Call it outside a timed window: the write takes time."""
    path = os.environ.get(ENV)
    if not path:
        return
    test = os.environ.get("PYTEST_CURRENT_TEST", "").rsplit(" (", 1)[0]
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps({"retry": kind, "final": final, "test": test, **fields}, default=str) + "\n")
