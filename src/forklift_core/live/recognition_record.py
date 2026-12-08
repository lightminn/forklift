"""The operating run's recognition inputs kept for an offline replay of the real gates (lead 2026-12-08: the 2 x 2
proposal reduction waits for a tool that replays the live registration and insertion gates offline; this keeps what
that tool needs from the hardware day). Off unless ``real_autonomy --record-recognition``.

Each ``recognition_worker.compute`` hands its whole input (``Frozen``: the window's ring frames with their depth,
the stand pose, the correction, the range, the decision values, ``frames_wanted``), the feed's mount and the result
to ``ObservationRecorder``, which only queues them; one writer thread writes ``obs_<seq>_<stage>.pkl`` into the
run's ``recognition/`` folder. Nothing waits on the writer: a full queue drops the observation (counted), a failed
write is counted, and below ``min_free_bytes`` free on that disk the recorder stops for the rest of the run with one
``recognition_record`` warning row -- the run goes on either way.

The file is pickle protocol 5 with the arrays out of band: a small header pickle, then each buffer written straight
from its memory (the write releases the GIL; the control loop shares this process), so the pickling itself holds the
GIL only for the small structure. ``load`` reads one back with its ``Frozen`` rebuilt.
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
_MAGIC = b"FKRO1\n"


def result_fields(res) -> dict | None:
    """A ``Result`` as plain fields without its ``frozen`` (kept once, beside it)."""
    if res is None:
        return None
    if not dataclasses.is_dataclass(res):
        return {"value": res}
    return {f.name: getattr(res, f.name) for f in dataclasses.fields(res) if f.name != "frozen"}


def frozen_fields(fz) -> dict:
    """A ``Frozen`` as plain fields (its decision is a read-only mapping, which does not pickle)."""
    out = {f.name: getattr(fz, f.name) for f in dataclasses.fields(fz)}
    out["decision"] = dict(out["decision"])
    return out


class ObservationRecorder:
    """``__call__(fz, res)`` from the worker thread queues one observation; ``close()`` drains, stops the writer and
    writes ``summary.json``. ``events``: the run log's sink (``Feed.events``), read when a warning is due."""

    def __init__(self, folder, *, mount=None, min_free_bytes: int = MIN_FREE_BYTES, queue_max: int = QUEUE_MAX,
                 events=None, disk_free=None, clock=time.time_ns) -> None:
        self.folder = Path(folder)
        self.mount = mount
        self.min_free = int(min_free_bytes)
        self.events = events
        self._disk_free = disk_free or (lambda p: shutil.disk_usage(p).free)
        self._clock = clock
        self._q: queue.Queue = queue.Queue(maxsize=int(queue_max))
        self.queued = self.written = self.dropped = self.failed = 0
        self.bytes = 0
        self.stopped: str | None = None
        self._seq = 0
        self._closed = False
        self._thread = threading.Thread(target=self._run, name="recognition-record", daemon=True)
        self._thread.start()

    # the worker thread's side: never blocks, never raises
    def __call__(self, fz, res) -> None:
        if self._closed or self.stopped is not None:
            return
        self._seq += 1
        try:
            self._q.put_nowait((self._seq, fz, res))
            self.queued += 1
        except queue.Full:
            self.dropped += 1

    def status(self) -> dict:
        return {"folder": str(self.folder), "queued": self.queued, "written": self.written, "dropped": self.dropped,
                "failed": self.failed, "bytes": self.bytes, "stopped": self.stopped}

    def close(self, timeout: float = 10.0) -> dict:
        if not self._closed:
            self._closed = True
            self._q.put(None)
            self._thread.join(timeout=timeout)
            try:
                self.folder.mkdir(parents=True, exist_ok=True)
                (self.folder / "summary.json").write_text(json.dumps(self.status()))
            except OSError:
                pass
            self._event({"t": "recognition_record", "event": "closed", **self.status()})
        return self.status()

    # the writer thread
    def _run(self) -> None:
        while True:
            item = self._q.get()
            if item is None:
                return
            if self.stopped is not None:
                continue
            seq, fz, res = item
            try:
                self.folder.mkdir(parents=True, exist_ok=True)
                free = int(self._disk_free(self.folder))
                if free < self.min_free:
                    self._stop("disk_low", free_bytes=free, min_free_bytes=self.min_free)
                    continue
                self.bytes += self._write(seq, fz, res)
                self.written += 1
            except Exception as err:  # noqa: BLE001 -- counted; the run goes on
                self.failed += 1
                if self.failed == 1:
                    self._event({"t": "recognition_record", "event": "write_failed",
                                 "error": f"{type(err).__name__}: {err}"})

    def _stop(self, why: str, **values) -> None:
        self.stopped = why
        row = {"t": "recognition_record", "event": "stopped", "why": why, **values}
        print(f"recognition record stopped: {why} {values}", file=sys.stderr, flush=True)
        self._event(row)

    def _event(self, row: dict) -> None:
        sink = self.events
        if sink is None:
            return
        try:
            sink(row)
        except Exception:  # noqa: BLE001 -- the record is a convenience
            pass

    def _write(self, seq: int, fz, res) -> int:
        payload = {"schema": SCHEMA, "seq": int(seq), "written_ns": int(self._clock()), "frozen": frozen_fields(fz),
                   "mount": self.mount, "result": None, "result_error": None}
        buffers: list = []
        try:
            header = pickle.dumps({**payload, "result": result_fields(res)}, protocol=5,
                                  buffer_callback=buffers.append)
        except Exception as err:  # noqa: BLE001 -- the inputs matter most: keep them without the result
            buffers = []
            payload["result_error"] = f"{type(err).__name__}: {err}"
            header = pickle.dumps(payload, protocol=5, buffer_callback=buffers.append)
        stage = str(getattr(fz, "stage", "x"))
        final = self.folder / f"obs_{seq:04d}_{stage}.pkl"
        tmp = final.with_suffix(".pkl.tmp")
        total = 0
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


__all__ = ["MIN_FREE_BYTES", "ObservationRecorder", "SCHEMA", "frozen_fields", "load", "result_fields"]
