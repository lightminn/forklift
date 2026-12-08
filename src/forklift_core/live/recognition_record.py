"""The operating run's recognition inputs kept for an offline replay of the real gates (lead 2026-12-08: the 2 x 2
proposal reduction waits for a tool that replays the live registration and insertion gates offline; this keeps what
that tool needs from the hardware day). Off unless ``real_autonomy --record-recognition``.

Each ``recognition_worker.compute`` hands its whole input (``Frozen``: the window's ring frames with their depth,
the stand pose, the correction, the range, the decision values, ``frames_wanted``) and its result to
``ObservationRecorder``, which only queues them; one writer thread writes ``obs_<seq>_<stage>.pkl`` into the run's
``recognition/`` folder with the feed's mount. The result is kept as a small summary only (status, counts, the
candidates' poses): the whole result is recomputed offline from the ``Frozen`` and the mount
(``real_recognition_feed.make_read(mount)``), and its Python-object parts (the oversize outlines) would hold the GIL
the control loop shares while they pickle (Codex review round 1 P2-2).

Nothing waits on the writer: a full queue drops the observation (counted), a failed write is counted, below
``min_free_bytes`` free on that disk the recorder stops for the rest of the run, and ``close`` gives up after one
deadline. Its warnings go to ``events.jsonl`` in its own folder and to stderr -- never into the run record's queue,
whose overflow would fail the run (round 1 P2-4); the run's end row carries ``status()``.

The file is pickle protocol 5 with the arrays out of band: a small header pickle, then each buffer written straight
from its memory (the write releases the GIL). ``load`` reads one back with its ``Frozen`` rebuilt.
"""
from __future__ import annotations

import dataclasses
import json
import os
import pickle
import queue
import shutil
import struct
import sys
import threading
import time
from pathlib import Path

SCHEMA = "recognition_obs/1"
MIN_FREE_BYTES = 5 * 1024 ** 3  # lead 2026-12-08: stop recording below 5 GB free, the run goes on
QUEUE_MAX = 4
CLOSE_S = 3.0
_MAGIC = b"FKRO1\n"


def frozen_fields(fz) -> dict:
    """A ``Frozen`` as plain fields (its decision is a read-only mapping, which does not pickle)."""
    out = {f.name: getattr(fz, f.name) for f in dataclasses.fields(fz)}
    out["decision"] = dict(out["decision"])
    return out


def _plain(v):
    return v if isinstance(v, (str, int, float, bool, type(None))) else repr(v)


def result_summary(res) -> dict | None:
    """The result's small part: status, counts, dropped, warnings' names, frames (got, wanted) and each candidate's
    id, face and votes. The rest is recomputed offline from the inputs."""
    if res is None:
        return None
    cands = []
    for c in getattr(res, "candidates", ()) or ():
        cands.append({"candidate_id": _plain(getattr(c, "candidate_id", None)),
                      "face_odom": [float(v) for v in getattr(c, "face_odom", ()) or ()],
                      "votes": _plain(getattr(c, "votes", None)), "blocked": _plain(getattr(c, "blocked", None)),
                      "flags": [_plain(f) for f in getattr(c, "flags", ()) or ()]})
    return {"status": _plain(getattr(res, "status", None)),
            "counts": {str(k): _plain(v) for k, v in dict(getattr(res, "counts", {}) or {}).items()},
            "dropped": {str(k): _plain(v) for k, v in dict(getattr(res, "dropped", {}) or {}).items()},
            "warnings": sorted(str(k) for k in dict(getattr(res, "warnings", {}) or {})),
            "frames": [_plain(v) for v in getattr(res, "frames", ()) or ()],
            "candidates": cands}


class ObservationRecorder:
    """``__call__(fz, res)`` from the worker thread queues one observation; ``close()`` stops the writer within one
    deadline (the writer writes ``summary.json`` on its way out)."""

    def __init__(self, folder, *, mount=None, min_free_bytes: int = MIN_FREE_BYTES, queue_max: int = QUEUE_MAX,
                 disk_free=None, clock=time.time_ns) -> None:
        self.folder = Path(folder)
        self.mount = mount
        self.min_free = int(min_free_bytes)
        self._disk_free = disk_free or (lambda p: shutil.disk_usage(p).free)
        self._clock = clock
        self._q: queue.Queue = queue.Queue(maxsize=int(queue_max))
        self.queued = self.written = self.dropped = self.failed = 0
        self.bytes = 0
        self.stopped: str | None = None
        self.close_late = False
        self._seq = 0
        self._closing = threading.Event()
        self._deadline = None
        self._thread = threading.Thread(target=self._run, name="recognition-record", daemon=True)
        self._thread.start()

    # the worker thread's side: never blocks, never raises
    def __call__(self, fz, res) -> None:
        if self._closing.is_set() or self.stopped is not None:
            return
        self._seq += 1
        try:
            self._q.put_nowait((self._seq, fz, result_summary(res)))
            self.queued += 1
        except queue.Full:
            self.dropped += 1
        except Exception:  # noqa: BLE001 -- a summary that does not build: counted
            self.failed += 1

    def status(self) -> dict:
        return {"folder": str(self.folder), "queued": self.queued, "written": self.written, "dropped": self.dropped,
                "failed": self.failed, "bytes": self.bytes, "stopped": self.stopped, "close_late": self.close_late}

    def close(self, timeout: float = CLOSE_S) -> dict:
        """One deadline for the whole close: what is still queued past it is dropped; a write still under way is
        left to its daemon thread (``close_late``)."""
        if not self._closing.is_set():
            self._deadline = time.monotonic() + float(timeout)
            self._closing.set()
            self._thread.join(timeout=max(0.0, float(timeout)))
            self.close_late = self._thread.is_alive()
        return self.status()

    # the writer thread
    def _run(self) -> None:
        try:
            while True:
                try:
                    item = self._q.get(timeout=0.05)
                except queue.Empty:
                    if self._closing.is_set():
                        return
                    continue
                if self.stopped is not None or (self._deadline is not None and time.monotonic() > self._deadline):
                    self.dropped += 1
                    continue
                self._one(*item)
        finally:
            self._note("summary.json", self.status(), mode="w")
            self._event({"event": "closed", **self.status()})

    def _one(self, seq, fz, summary) -> None:
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            free = int(self._disk_free(self.folder))
            if free < self.min_free:
                self.stopped = "disk_low"
                self.dropped += 1
                self._event({"event": "stopped", "why": "disk_low", "free_bytes": free,
                             "min_free_bytes": self.min_free}, loud=True)
                return
            self.bytes += self._write(seq, fz, summary)
            self.written += 1
        except Exception as err:  # noqa: BLE001 -- counted; the run goes on
            self.failed += 1
            if self.failed == 1:
                self._event({"event": "write_failed", "error": f"{type(err).__name__}: {err}"}, loud=True)

    def _event(self, row: dict, loud: bool = False) -> None:
        row = {"t": "recognition_record", "wall_ns": int(self._clock()), **row}
        if loud:
            print(f"recognition record: {json.dumps(row)}", file=sys.stderr, flush=True)
        self._note("events.jsonl", row, mode="a")

    def _note(self, name: str, row: dict, mode: str) -> None:
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            with open(self.folder / name, mode) as f:
                f.write(json.dumps(row) + ("\n" if mode == "a" else ""))
        except Exception:  # noqa: BLE001 -- the record is a convenience
            pass

    def _write(self, seq: int, fz, summary) -> int:
        payload = {"schema": SCHEMA, "seq": int(seq), "written_ns": int(self._clock()), "frozen": frozen_fields(fz),
                   "mount": self.mount, "result": summary}
        buffers: list = []
        header = pickle.dumps(payload, protocol=5, buffer_callback=buffers.append)
        stage = str(getattr(fz, "stage", "x"))
        final = self.folder / f"obs_{seq:04d}_{stage}.pkl"
        tmp = final.with_suffix(".pkl.tmp")
        with open(tmp, "xb") as f:
            raws = [_raw(b) for b in buffers]
            f.write(_MAGIC)
            f.write(struct.pack("<QI", len(header), len(raws)))
            f.write(header)
            for r in raws:
                f.write(struct.pack("<Q", r.nbytes))
            for r in raws:
                f.write(r)  # straight from the array's memory; the write releases the GIL
            total = f.tell()
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, final)
        return total


def _raw(buf):
    try:
        return buf.raw()
    except BufferError:  # a non-contiguous array: copied once
        return memoryview(memoryview(buf).tobytes())


def load(path) -> dict:
    """One observation: the payload with ``frozen`` rebuilt as ``recognition_worker.Frozen``."""
    from forklift_core.live import recognition_worker as rw

    with open(path, "rb") as f:
        if f.read(len(_MAGIC)) != _MAGIC:
            raise ValueError(f"{path}: not a recognition record")
        n_header, n_buf = struct.unpack("<QI", f.read(12))
        header = f.read(n_header)
        sizes = [struct.unpack("<Q", f.read(8))[0] for _ in range(n_buf)]
        buffers = [bytearray(f.read(n)) for n in sizes]
    payload = pickle.loads(header, buffers=buffers)
    payload["frozen"] = rw.Frozen(**payload["frozen"])
    return payload


__all__ = ["CLOSE_S", "MIN_FREE_BYTES", "ObservationRecorder", "SCHEMA", "frozen_fields", "load", "result_summary"]
