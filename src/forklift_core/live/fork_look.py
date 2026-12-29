"""The forks' height read by the camera while an operating run goes on (docs/plans/2026-12-30-fork-height-used.md): a frame now and
then, ``perception.fork_height.read_forks`` on it in the child process the pallet's deck is read in, and what it said to the loop's
next tick. A read that fails is one missing: the height goes on by the lift's drive time."""
from __future__ import annotations

import threading
from pathlib import Path

from forklift_core.perception.fork_height import load_settings, read_forks


class ForkLook:
    FRESH_NS = 250_000_000  # the newest frame, no older
    HURRY_NS = 100_000_000  # between two reads when the lift waits for one

    def __init__(self, adapter, mount, pool, *, off_file: Path | None = None, settings=None) -> None:
        self._adapter, self._mount, self._pool, self._off_file = adapter, mount, pool, off_file
        self.settings = load_settings() if settings is None else settings
        self.on = off_file is None or not off_file.exists()  # looked for again with every read, on its thread
        self._begun, self._box = 0, None

    def step(self, now_ns: int, *, since_ns: int = 0, hurry: bool = False, driving: bool = False, on_m: float = 0.0) -> dict | None:
        """``since_ns``: no frame begun before it will do. ``hurry``: the lift waits for this read. ``on_m``: the platform looked for too.
        A new read's row (``at_ns``: when its frame was taken), else None."""
        row, box = None, self._box
        if box is not None and "row" in box:
            self._box, row = None, box["row"]
            if row is not None:
                row["took_ms"] = round((now_ns - row["at_ns"]) / 1e6)
        rate = self.settings.driving_reads_per_s if driving else self.settings.reads_per_s
        every = self.HURRY_NS if hurry else 1e9 / rate if rate > 0.0 else None
        if self._box is None and every is not None and now_ns - self._begun >= every and (self._pool is None or self._pool.state == "ready"):
            self._begun, self._box = now_ns, {}
            threading.Thread(target=self._read, args=(self._box, now_ns, max(int(since_ns), now_ns - self.FRESH_NS), float(on_m)),
                             name="fork-look", daemon=True).start()
        return row

    def _read(self, box: dict, now_ns: int, since_ns: int, on_m: float) -> None:
        from forklift_core.live.real_recognition_feed import scene_from_frame

        row = None
        try:
            self.on = self._off_file is None or not self._off_file.exists()
            w = self._adapter.window(since_ns, now_ns, 1) if self.on else None
            if w is not None:
                scene, at = scene_from_frame(w.frames[-1], self._mount)[0], int(w.t_last_ns)
                ask = on_m, self.settings.lens_down_m, self.settings.up
                got = read_forks(scene, *ask) if self._pool is None else self._pool.read([scene], None, "forks", None, ask)[0]
                row = {"at_ns": at, "lens_m": got.lens_m, "why": got.why, "on_m": on_m, "over_m": got.over_m, "step_m": got.step_m}
        except Exception as exc:  # noqa: BLE001 -- a read missing
            row = {"at_ns": now_ns, "lens_m": None, "why": f"failed:{type(exc).__name__}", "on_m": on_m, "over_m": None, "step_m": None}
        box["row"] = row


__all__ = ["ForkLook"]
