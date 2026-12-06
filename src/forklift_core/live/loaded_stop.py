"""The loaded stop record (transport plan PR-c1 C2b, docs/plans/2026-12-03-real-full-pipeline.md PR-c rows).

A record, not a gate: Codex holds that the first real transport needs evidence that the loaded stop distance stays
inside the layer's checked distance; the lead decided (2026-12-07, under the user's 2026-12-03 rule) to attempt it with
this record instead. While loaded and moving, each zero cap, motion hold or STOP gives one ``loaded_stop`` row: the
decision time, the frame actually sent (``wheel0`` / ``drive0`` / ``stop`` / ``disarm``), the speed, the continuous odometry to
standstill, the model's stop distance for that speed and ``within`` / ``over`` / ``undetermined``. A planned loaded
leg end records its achieved deceleration (record only). Pure logic: the loop feeds it one step per tick.
"""

from __future__ import annotations

from collections import deque

STILL_MPS = 0.005  # standstill: the measured speed below this
MOVING_MPS = 0.01  # a stop is measured only from a truck moving faster than this
TRACE_S = 2.0  # the speed trace kept for the leg-end deceleration
RECENT_S = 0.2  # a valid speed this recent stands for a decision tick whose own reading is invalid


def sent_of(written: list, *, wait: bool) -> str:
    """The stop frame this tick actually wrote whole (Codex PR-c1 impl rounds 2-3 P2-3), from ``(kind, speed)`` per
    frame (a DRIVE: its booked kind in lower case and booked speed; another frame: ``DISARM`` / ``ARM`` / ``STOP`` and
    None): a DISARM among them; else a STOP frame; else a DRIVE whose booked speed is zero and none moving (the wait
    frame's zero wheels or a zero DRIVE); else ``none`` (nothing written, an ARM alone, an unbooked or moving DRIVE)."""
    kinds = [k for k, _v in written]
    if "DISARM" in kinds:
        return "disarm"
    if "STOP" in kinds:
        return "stop"
    drives = [v for k, v in written if k not in ("ARM", "STOP", "DISARM")]
    if not drives or any(v is None or v != 0.0 for v in drives):
        return "none"
    return "wheel0" if wait else "drive0"


def stop_model_m(v: float, model: dict | None) -> float | None:
    """The operating permission's stop distance for ``v``: latency travel, braking and margin."""
    if model is None:
        return None
    v = abs(float(v))
    return v * float(model["latency_s"]) + v * v / (2.0 * float(model["decel_mps2"])) + float(model["margin_m"])


class LoadedStopWatch:
    """One stop measured at a time; further triggers inside it are part of the same stop."""

    def __init__(self) -> None:
        self.active: dict | None = None
        self.trace: deque = deque()

    def _row(self, a: dict, verdict: str, reason: str | None, distance: float | None, t_end: float) -> dict:
        return {"t": "loaded_stop", "time": a["t0"], "end_time": float(t_end), "sent": a["sent"],
                "speed_mps": a["v0"], "distance_m": distance, "model_m": a["model_m"], "verdict": verdict,
                "reason": reason}

    def step(self, t: float, *, speed: float, odom: float, loaded: bool, trigger: bool, sent: str, fresh: bool,
             resumed: bool, link_lost: bool, model: dict | None, odom_broken: bool = False,
             speed_valid: bool = True) -> list[dict]:
        """One tick. ``sent``: the frame this tick actually wrote (``sent_of``: ``wheel0`` / ``drive0`` / ``stop`` /
        ``disarm``; ``none`` when nothing was written); ``odom_broken``: the odometry's continuity broke this tick (its
        travel is not in ``odom``); ``speed_valid``: this tick's speed is a reading (an invalid one reads 0.0 and is no
        standstill -- Codex PR-c1 impl round 4 P2)."""
        t, v = float(t), abs(float(speed))
        if loaded:
            if speed_valid:
                self.trace.append((t, v))
            while self.trace and t - self.trace[0][0] > TRACE_S:
                self.trace.popleft()
        else:
            self.trace.clear()
        a = self.active
        if a is None:
            if not (loaded and trigger):
                return []
            if not speed_valid:
                # no reading on the decision tick: a truck seen moving just before is a stop that cannot be measured
                recent = self.trace[-1] if self.trace else None
                if recent is None or t - recent[0] > RECENT_S or recent[1] <= MOVING_MPS:
                    return []
                a = {"t0": t, "v0": recent[1], "sent": str(sent), "odom0": float(odom),
                     "model_m": stop_model_m(recent[1], model)}
                return self._closed(a, "no_valid_speed", t)
            if v <= MOVING_MPS:
                return []
            a = {"t0": t, "v0": v, "sent": str(sent), "odom0": float(odom), "model_m": stop_model_m(v, model)}
            if not fresh:
                return self._closed(a, "no_fresh_reading", t)
            if sent == "none":
                return self._closed(a, "no_frame_sent", t)
            if odom_broken:
                return self._closed(a, "odometry_break", t)
            self.active = a
            return []
        if a.get("closed"):
            # a stop already recorded as undetermined stays that one stop until the truck stands (a valid reading) or
            # moves on again -- never measured afresh from a later tick (Codex PR-c1 impl round 5 P2)
            if resumed or (speed_valid and v < STILL_MPS):
                self.active = None
            return []
        if odom_broken:
            self.active = None
            return [self._row(a, "undetermined", "odometry_break", None, t)]
        if link_lost:
            self.active = None
            return [self._row(a, "undetermined", "link_loss", None, t)]
        if resumed:
            self.active = None
            return [self._row(a, "undetermined", "resumed", None, t)]
        if not speed_valid or v >= STILL_MPS:
            return []  # standstill only on a valid reading
        self.active = None
        distance = abs(float(odom) - a["odom0"])
        if a["model_m"] is None:
            return [self._row(a, "undetermined", "no_model", distance, t)]
        return [self._row(a, "within" if distance <= a["model_m"] else "over", None, distance, t)]

    def _closed(self, a: dict, reason: str, t: float) -> list[dict]:
        """The stop's one row, undetermined at its decision; the stop stays open (``closed``) so it is not measured
        again from a later tick."""
        self.active = {**a, "closed": True}
        return [self._row(a, "undetermined", reason, None, t)]

    def close(self, t: float) -> list[dict]:
        """The run closes with a stop still being measured: too few samples to judge."""
        a, self.active = self.active, None
        return [] if a is None or a.get("closed") else [self._row(a, "undetermined", "shutdown", None, t)]

    def leg_end(self, t: float, speed: float) -> dict | None:
        """A planned loaded leg end: the mean deceleration from the trace's last fastest point to now (record only)."""
        if not self.trace:
            return None
        t_max, v_max = self.trace[0]
        for ts, vs in self.trace:  # the last fastest point: the braking starts after it
            if vs >= v_max:
                t_max, v_max = ts, vs
        dt = float(t) - t_max
        if dt <= 0.0 or v_max <= MOVING_MPS:
            return None
        return {"t": "loaded_leg_end", "time": float(t), "speed_mps": v_max,
                "decel_mps2": (v_max - abs(float(speed))) / dt}
