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
import time
from pathlib import Path

ENV = "FORKLIFT_LOOP_EVIDENCE"  # the same file as the teleop harness's to_ready evidence
# a folder for the records of runs that stopped short of done (the ws1 wrapper sets it)
KEEP_ENV = "FORKLIFT_KEEP_RECORDS"
KEEP_N = 5  # the newest ones stay (about 5-6 MB each)
KEPT = "kept_by_rt_evidence.json"  # marks a folder this module made: only those are ever removed


MEMORY = Path("/dev/shm")
_IN_MEMORY = "forklift_hil_"


def memory_folder(folder: Path) -> Path:
    """Where a run's per-frame test logs are written while it drives: in memory, so a busy disk never holds the loop's
    own process or the model (ws1 job 29978: one such line took 221 ms); ``folder`` itself on a host without it."""
    try:
        for old in MEMORY.glob(f"{_IN_MEMORY}*"):  # a killed job brings nothing back: its logs go after a day
            if time.time() - old.stat().st_mtime > 86400:
                shutil.rmtree(old, ignore_errors=True)
        return Path(tempfile.mkdtemp(prefix=_IN_MEMORY, dir=MEMORY))
    except OSError:
        return Path(folder)


def bring_back(logs: Path, folder: Path) -> None:
    """The logs of ``memory_folder`` moved into the run's own folder, once nothing writes them any more."""
    if logs == folder or not logs.exists():
        return
    for f in sorted(logs.iterdir()):
        shutil.move(f, folder / f.name)
    logs.rmdir()



def axis_lines(path: Path) -> list[list[str]]:
    """The MCU model's ``--axis-log`` rows, split. The model writes it as it runs, so what follows the last newline is a
    row still being written and is left out; any other row that is not a whole one (9 fields, 10 with the wheel's own
    angle) fails."""
    rows = [line.split() for line in Path(path).read_text().split("\n")[:-1]]
    for i, r in enumerate(rows):
        assert len(r) in (9, 10), f"inconclusive: malformed axis-log row {i}: {r!r}"
    return rows


OFF_SURFACE_M = 0.012  # the model's forks this far over the floor or the support: the bundled pallet is off it


def answer_at(op: dict, forks_m: float) -> str:
    """The person's answer with the model's forks really ``forks_m`` over the floor, never the run's own count: a pallet
    that is not off what it was picked from (``lifted``), or not down on what it is put on (``settled``; HIL 1166799: the
    forks 12 cm up, answered yes), is a ``reject``. Any other question is a ``confirm``."""
    if op["kind"] not in ("lifted", "settled"):
        return "confirm"
    surface = float(op.get("pick_surface_m" if op["kind"] == "lifted" else "drop_surface_m") or 0.0)
    return "confirm" if (forks_m > surface + OFF_SURFACE_M) == (op["kind"] == "lifted") else "reject"


def looked_at(axis: Path, op: dict) -> str:
    """``answer_at`` the forks' height in ``axis``, the log of the model that runs now, once it has got to this moment."""
    if op["kind"] not in ("lifted", "settled"):
        return "confirm"
    asked, end = time.monotonic_ns(), time.monotonic() + 5.0
    while True:
        with open(axis, "rb") as f:
            first = f.readline().split()
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 4096))
            last = f.read().split(b"\n")[-2].split()  # the last whole line
        if int(last[7]) >= asked:  # its own host clock: the model writes its rows in blocks
            break
        assert time.monotonic() < end, f"the model's axis log stands still at {last}"
        time.sleep(0.02)
    return answer_at(op, float(last[3]) - float(first[3]))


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
    it stopped there: the first latch, whether it ever moved, how long it stood and what it last waited for.
    A run that stopped short can still pass its test (the play comparison), and then nothing else
    would show it (lead 2026-12-17: a return_home stand had doubled a test's time unseen). Its record is kept under
    ``KEEP_ENV`` (the path is in the line and returned), the newest ``KEEP_N`` of them."""
    done = end.get("reason") == "mission_done"
    ticks = [r for r in rows if r.get("t") == "tick"]
    phases = [r["phase"] for r in ticks if r.get("phase")]
    warned: dict[str, int] = {}
    for r in rows:
        if r.get("t") == "warning":
            warned[str(r.get("kind"))] = warned.get(str(r.get("kind")), 0) + 1
    latch = next((r for r in rows if r.get("t") == "permit" and r.get("event") == "latched"), {})
    short = {} if done else {"last_phase": phases[-1] if phases else None, "latched": latch.get("reason"),
                             "results": end.get("results"), "warnings": warned, **_standing(rows, ticks)}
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


def _standing(rows: list[dict], ticks: list[dict]) -> dict:
    """Whether the run ever moved, how long it stood at its end and what it last waited for. A run that never left its
    start (the model stalled 55 ms while it prepared, ws1 job 29594) and one that stood on its
    way both wait out the deadline."""
    poses = [(r["ns"], r["odom"]) for r in ticks if r.get("odom") and r.get("ns") is not None]
    moves = [b[0] for a, b in zip(poses, poses[1:], strict=False) if a[1] != b[1]]
    since = moves[-1] if moves else (poses[0][0] if poses else None)
    reasons = [r["reason"] for r in ticks if r.get("reason")]
    ready = [r.get("why") for r in rows if r.get("t") == "cause" and r.get("where") == "ready"]
    return {"moved": bool(moves), "last_pose": poses[-1][1] if poses else None,
            "stood_s": None if since is None else round((poses[-1][0] - since) / 1e9, 1),
            "last_wait": reasons[-1] if reasons else None, "not_ready": ready[-1] if ready else None}


_KEPT_FROM: set[str] = set()  # the run folders this process already kept


def keep_failed(test: str, tmp: Path) -> list[str]:
    """A failed test's run records under its ``tmp`` folder (tests/conftest.py calls it on every failure), with the
    files the harness wrote beside them: pytest leaves only its last three runs (lead 2026-12-17, ws1 job 29835)."""
    if not os.environ.get(KEEP_ENV):
        return []
    name = "".join(ch if ch.isalnum() else "_" for ch in test)[:60]
    found = [p.parent for p in sorted(Path(tmp).glob("**/run.jsonl")) if str(p.parent) not in _KEPT_FROM]
    return [_keep(name, folder, *([Path(tmp)] if folder != Path(tmp) else [])) for folder in found]


def _keep(name: str, folder: Path, *beside: Path) -> str:
    root = os.environ.get(KEEP_ENV)
    if not root:
        return str(folder)  # no keeping place (a local run): where pytest left it
    _KEPT_FROM.add(str(folder))
    Path(root).mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix=f"{os.environ.get('SLURM_JOB_ID', os.getpid())}_{name}_", dir=root))
    out.chmod(0o755)
    (out / KEPT).write_text(json.dumps({"name": name, "from": str(folder)}) + "\n")
    for f in (f for d in (*beside, folder) for f in sorted(d.iterdir())):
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
