"""One row of the run's record for each time the LiDAR's scans stayed away and came back (docs/plans/2026-12-29-new-scans.md).

The truck's record of 2026-12-28 14:46 has nine of them, 0.42 to 3.48 s, with the scans' own acquisition times apart as much and
no slow tick: not this program, but whether the LiDAR, its USB, or its container could not be told. The scan service's
adapters write what tells it once a second beside their sockets (``status_*.json``): the plain scans (``raw``) with no gap and
the timed ones (``sdk``) with one is the driver dropping scans whose arrival time it does not trust; both with one is the device or
its container (``cpu_waits_pct``: the host's share of time something waited for a CPU, over 10 s and over 60 s); neither is
between the container and here. Nothing is decided on it, and nothing of it is read in the control loop: a thread of its own does,
and whatever that meets costs the row its adapters, never the run (Codex)."""

from __future__ import annotations

import json
import threading
from collections import deque
from pathlib import Path

SILENT_NS = 350_000_000  # 3.5 scans
READ_AFTER_NS = 1_500_000_000  # the adapters write once a second
MOST_BYTES = 65536  # of a status file: a few hundred as written
KEPT = ("driver_msgs", "passed", "gap_max_ms_5s", "last_msg_mono_ns", "seq")


def _cpu_waits() -> list | None:
    try:
        some = Path("/proc/pressure/cpu").read_text().split("\n", 1)[0].split()
        return [float(q.partition("=")[2]) for q in some if q.startswith(("avg10=", "avg60="))]
    except (OSError, ValueError):
        return None


def _status(folder: Path) -> dict:
    out = {}
    for p in sorted(folder.glob("status_*.json")):
        try:
            if not p.is_file():
                continue
            with open(p) as f:
                d = json.loads(f.read(MOST_BYTES))
            out[p.name[len("status_"):-len(".json")]] = {**{k: d.get(k) for k in KEPT}, "source": d.get("source"),
                                                         "dropped": [q.get("dropped") for q in d.get("senders") or ()]}
        except Exception:  # noqa: BLE001, S112 -- whatever stands there, the row goes without it
            continue
    return out


class ScanSilences:
    def __init__(self, sock, emit) -> None:
        try:
            name = sock.getsockname()
        except (OSError, AttributeError):
            name = ""
        self.folder = Path(name).parent if isinstance(name, str) and name else None
        self.emit = emit
        self._last: int | None = None
        self._due: list = []  # (when to read, from, to)
        self._read: deque = deque()  # rows read, for the next tick to write
        self._reader: threading.Thread | None = None

    def _reads(self, row: dict) -> None:
        self._read.append({**row, "adapters": {} if self.folder is None else _status(self.folder), "cpu_waits_pct": _cpu_waits()})

    def tick(self, now_ns: int, last_rx_ns: int | None) -> None:
        """Each tick, with the receipt of the newest scan."""
        if last_rx_ns is not None and last_rx_ns != self._last:
            if self._last is not None and last_rx_ns - self._last >= SILENT_NS:
                self._due.append((last_rx_ns + READ_AFTER_NS, self._last, last_rx_ns))
            self._last = last_rx_ns
        while self._read:
            self.emit(self._read.popleft())
        if self._due and now_ns >= self._due[0][0] and (self._reader is None or not self._reader.is_alive()):
            _, a, b = self._due.pop(0)
            row = {"t": "scan_silence", "ns": int(b), "from_ns": int(a), "gap_s": round((b - a) / 1e9, 3), "read_ns": int(now_ns)}
            self._reader = threading.Thread(target=self._reads, args=(row,), name="scan-silence", daemon=True)
            self._reader.start()
