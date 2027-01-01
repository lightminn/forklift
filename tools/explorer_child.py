"""The autonomous survey's explorer beside the teleop bridge (``teleop_bridge.py --survey-explore --start-explorer``).

The bridge starts ``live_console_probe.py --scenario explore --explore-handoff`` with the field sheet's arguments
(docs/plans/2026-12-03-real-survey-field-sheet.md 4b) as its own child, as a drive session starts ``goto_drive.py``:
the console hub's survey mode with [자동 탐사] needs no second terminal. The child stays in the bridge's process group
(the hub's stop reaches it) and ends with the bridge.

What the child says comes over a pipe (``--status-fd``), one JSON line a step: ``attached`` (it saw the survey before
its start), ``waiting`` (the start T is fixed; it waits for the handover), ``driving`` (it has the lease), ``ended``
with why. ``poll`` never blocks: it runs in the bridge's 20 ms cycle.
"""

from __future__ import annotations

import contextlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

PROBE = Path(__file__).resolve().parent / "live_console_probe.py"
# [조사 시작] waits for the explorer (attached later it cannot fix the start T); past this the survey goes on by hand
ATTACH_LIMIT_S = 60.0
WAIT_S = 28800  # for the start and for the handover: a recording session's length (TELEOP_ROTATE_S)
STATES = ("starting", "attached", "waiting", "driving", "ended")
LINE_MAX = 16384  # the last line names the places left out (live_console_probe.LEFT_TOLD)


def report_path(record, survey_folder) -> Path:
    """Beside the session's record and named by it; without one beside the survey folder, never in it (the build reads
    that one). A name no file has yet: the explorer writes over what it finds."""
    if record:
        record = Path(record).resolve()
        folder, name = record.parent, record.stem
    else:
        survey_folder = Path(survey_folder).resolve()
        folder, name = survey_folder.parent, survey_folder.name
    path, k = folder / f"{name}_explore.json", 1
    while path.exists():
        k += 1
        path = folder / f"{name}_explore_{k}.json"
    return path


def unseen_path(survey_folder) -> Path:
    folder = Path(survey_folder).resolve()
    return folder.parent / f"{folder.name}_unseen.json"


def explorer_argv(port: int, report: Path) -> list[str]:
    """The field sheet's command (4b, 4-1), with no zone: the walls it finds, up to 18 m from the start (the whole of the
    room of 2026-12-22 is within it, a corridor behind an open door goes on past it). It ends when no place worth the
    way is left, not at a time or a path driven (lead 2026-12-24): those here are far past any room's.
    """
    return [sys.executable, str(PROBE), "--port", str(int(port)), "--scenario", "explore", "--explore-handoff",
            "--explore-inset-per-m", "0.05", "--explore-inset-max-m", "0.6", "--explore-path-m", "1000",
            "--explore-time-s", "7200", "--explore-reach-m", "18",
            "--explore-handoff-wait-s", str(WAIT_S), "--report", str(report)]


class ExplorerChild:
    def __init__(self, argv: list[str], *, report: Path | None = None, unseen: Path | None = None, ahead_m: float = 0.0,
                 record=None, clock=time.monotonic_ns,
                 attach_limit_s: float = ATTACH_LIMIT_S) -> None:
        self.argv, self.report, self.record, self.clock = list(argv), report, record, clock
        self.attach_limit_ns = int(attach_limit_s * 1e9)
        self.state, self.end, self.code = "starting", None, None
        self.handed_back: bool | None = None  # the explorer no longer holds the lease, by the console's answer
        self.left: list | None = None  # the places it left out, about the start's rear axle; None: not told
        self.ended_by: str | None = None  # what ended its exploring (``Explorer.ended_by``); None: not told
        self.unseen, self.ahead_m = unseen, float(ahead_m)  # where they are kept for the map, about the start's base_link
        self.waits: str | None = None  # what it stands and waits for (scans, pose, lease)
        self.late = False  # not attached within the limit: [조사 시작] no longer waits for it
        self.proc = None
        self._fd = -1
        self._buf = b""
        self._since_ns = 0

    def start(self) -> None:
        """A child that cannot be started is an ended one: the survey goes on by hand."""
        self._since_ns = self.clock()
        r, w = os.pipe()
        os.set_blocking(r, False)
        self._fd = r
        try:
            self.proc = subprocess.Popen([*self.argv, "--status-fd", str(w)], stdin=subprocess.DEVNULL, pass_fds=(w,))
        except OSError as exc:
            print(f"teleop_bridge: the explorer did not start: {exc}", file=sys.stderr, flush=True)
            self._ended("not_started")
        finally:
            os.close(w)
        if self.proc is not None:
            self._row(pid=self.proc.pid, report=None if self.report is None else str(self.report))

    @property
    def holds_start(self) -> bool:
        return self.state == "starting" and not self.late

    def poll(self, now_ns: int) -> None:
        """What the child said since the last cycle, and whether it still runs."""
        if self._fd >= 0:
            code = None if self.proc is None else self.proc.poll()  # before the read: its last lines are in the pipe
            self._read()
            if code is not None:
                self._close_fd()
                self.code = code
                if self.state != "ended":
                    self._ended("exited")
        if self.holds_start and now_ns - self._since_ns > self.attach_limit_ns:
            self.late = True
            self._row(late=True)

    def view(self) -> dict:
        """The survey card's (state.survey.explorer)."""
        return {"state": self.state, "end": self.end, "code": self.code, "handed_back": self.handed_back,
                "holds_start": self.holds_start, "late": self.late, "waits": self.waits, "left": self.left,
                "ended_by": self.ended_by}

    def stop(self, wait_s: float = 5.0) -> None:
        """With the bridge: asked first (its report is still written), killed after ``wait_s``."""
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(wait_s)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        if self._fd >= 0:
            self._read()
            self._close_fd()
            self.code = None if self.proc is None else self.proc.returncode
            if self.state != "ended":
                self._ended("console_closed")

    def _read(self) -> None:
        with contextlib.suppress(OSError):  # BlockingIOError: nothing more now
            while chunk := os.read(self._fd, 65536):
                self._buf += chunk
        *lines, self._buf = self._buf.split(b"\n")
        self._buf = self._buf[-LINE_MAX:]
        for raw in lines:
            try:
                msg = json.loads(raw)
            except ValueError:
                continue
            if not isinstance(msg, dict) or msg.get("explorer") not in STATES or self.state == "ended":
                continue
            if msg["explorer"] == "ended":
                self.handed_back = msg.get("handed_back") if isinstance(msg.get("handed_back"), bool) else None
                self.ended_by = msg["ended_by"] if isinstance(msg.get("ended_by"), str) else None
                self._keep_left(msg.get("left"), str(msg.get("end")), msg.get("at"))
                self._ended(str(msg.get("end")))
            elif (msg["explorer"], msg.get("waits")) != (self.state, self.waits):
                self.state, self.waits = msg["explorer"], msg.get("waits") if isinstance(msg.get("waits"), str) else None
                self._row(**({} if self.waits is None and self.state != "driving" else {"waits": self.waits}))

    def _keep_left(self, left, end: str, at) -> None:
        """``ROOT/<survey folder>_unseen.json`` beside the folder, never in it: the hub shows them on the map made of it
        (``hub_maps``), and where the truck stands when it did not come home (``at``)."""
        if not isinstance(left, list):
            return
        self.left = left
        if self.unseen is None:
            return
        rows = [{**u, "at": [round(u["at"][0] - self.ahead_m, 2), u["at"][1]]} for u in left]
        stood = {}
        if isinstance(at, list) and len(at) == 2 and all(isinstance(v, (int, float)) for v in at):
            stood = {"stood": [round(at[0] - self.ahead_m, 2), at[1]]}
        tmp = self.unseen.with_suffix(".tmp")
        with contextlib.suppress(OSError):  # a map without them is still a map
            tmp.write_text(json.dumps({"about": "start_base", "unseen": rows, "end": end, **stood,
                                       **({} if self.ended_by is None else {"ended_by": self.ended_by})}), encoding="utf-8")
            os.replace(tmp, self.unseen)

    def driven_on(self) -> None:
        """A person drives the survey on after the explorer's end: what it left out and where it stood no longer hold for
        the map to be made, and nobody counts them anew. The card keeps ``left``, the places the person goes to look at."""
        if self.unseen is None:
            return
        path, self.unseen = self.unseen, None
        with contextlib.suppress(OSError):  # none was told
            path.unlink()
        self._row(driven_on=True)

    def _ended(self, end: str) -> None:
        self.state, self.end, self.waits = "ended", end, None
        told = {} if self.ended_by is None else {"ended_by": self.ended_by}
        self._row(end=end, code=self.code, handed_back=self.handed_back, **told,
                  **({} if self.left is None else {"left": self.left}))

    def _row(self, **fields) -> None:
        if self.record is not None:
            self.record.put_row({"t": "explorer", "host_ns": self.clock(), "state": self.state, **fields})

    def _close_fd(self) -> None:
        with contextlib.suppress(OSError):
            os.close(self._fd)
        self._fd = -1
