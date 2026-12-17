"""A realtime test's unintended retry, written to the run's evidence file (tests/conftest.py prints it in the summary).

The realtime harnesses re-run what wall-clock load spoiled -- a HIL scenario whose model ticked late (observed_only), a
profile trial a live gate voided, a bridge stall the scheduler overshot -- and pass on the retry, so a pass alone does
not show how often the load reached them. Each retry leaves one line here, keyed by its test, so a run can be compared
with another by its retries and not only by its failures (lead 2026-11-30, the realtime-stage sharding trial)."""

from __future__ import annotations

import gzip
import json
import os
import shutil
import tempfile
from pathlib import Path

ENV = "FORKLIFT_LOOP_EVIDENCE"  # the same file as the teleop harness's to_ready evidence
KEEP_ENV = "FORKLIFT_KEEP_RECORDS"  # a folder for the records of runs that stopped short of done (the ws1 wrapper sets it)
KEEP_N = 5  # the newest ones stay (about 5-6 MB each)
KEPT = "kept_by_rt_evidence.json"  # marks a folder this module made: only those are ever removed


def retry(kind: str, *, final: bool, **fields) -> None:
    """One spoiled attempt. ``final`` marks the last allowed attempt (no retry follows it: the test then fails), so a
    run's retries are the lines with ``final`` false. Call it outside a timed window: the write takes time."""
    _line({"retry": kind, "final": final}, fields)


def _line(head: dict, fields: dict) -> None:
    path = os.environ.get(ENV)
    if not path:
        return
    test = os.environ.get("PYTEST_CURRENT_TEST", "").rsplit(" (", 1)[0]
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps({**head, "test": test, **fields}, default=str) + "\n")


def run_end(name: str, end: dict, rows: list[dict], folder: Path) -> str | None:
    """How a run ended, on one line whatever the test's verdict: ``mission_done``, or the last phase it reached and why
    it stopped there. A run that stopped short can still pass its test (the play comparison), and then nothing else
    would show it (lead 2026-12-17: a return_home stand had doubled a test's time unseen). Its record is kept under
    ``KEEP_ENV`` (the path is in the line and returned), the newest ``KEEP_N`` of them."""
    done = end.get("reason") == "mission_done"
    phases = [r["phase"] for r in rows if r.get("t") == "tick" and r.get("phase")]
    warned: dict[str, int] = {}
    for r in rows:
        if r.get("t") == "warning":
            warned[str(r.get("kind"))] = warned.get(str(r.get("kind")), 0) + 1
    latch = next((r for r in rows if r.get("t") == "permit" and r.get("event") == "latched"), {})
    short = {} if done else {"last_phase": phases[-1] if phases else None, "latched": latch.get("reason"),
                             "results": end.get("results"), "warnings": warned}
    kept = None
    if not done:
        try:
            kept = _keep(name, folder)
        except OSError as err:
            kept = f"not kept: {err}"  # the record is a help for the diagnosis, never the test's verdict
    try:
        _line({"run_end": name, "reason": end.get("reason")}, {**short, **({} if done else {"record": kept})})
    except OSError as err:
        print(f"run_end {name} {end.get('reason')}: no evidence line ({err})")
    return kept


def _keep(name: str, folder: Path) -> str:
    root = os.environ.get(KEEP_ENV)
    if not root:
        return str(folder)  # no keeping place (a local run): where pytest left it
    Path(root).mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix=f"{os.environ.get('SLURM_JOB_ID', os.getpid())}_{name}_", dir=root))
    out.chmod(0o755)
    (out / KEPT).write_text(json.dumps({"name": name, "from": str(folder)}) + "\n")
    for f in sorted(folder.iterdir()):
        if not f.is_file() or f.name == "axis.log":  # the plant's row per MCU millisecond: large, and only the mirror's
            continue
        if f.suffix == ".jsonl":
            with open(f, "rb") as a, gzip.open(out / (f.name + ".gz"), "wb") as b:
                shutil.copyfileobj(a, b)
        else:
            shutil.copy2(f, out / f.name)
    ours = sorted(Path(root).glob(f"*/{KEPT}"), key=lambda m: m.stat().st_mtime)
    for mark in ours[:-KEEP_N]:
        shutil.rmtree(mark.parent, ignore_errors=True)
    return str(out)
