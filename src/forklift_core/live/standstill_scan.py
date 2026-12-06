"""PR-c2 C-hw (transport plan PR-c, Cx4-P2-2; replaces the hardware day's row 14c): one recorded scan at each
``lifted`` and ``settled`` confirmation -- the newest raw scan whose whole beam span lies inside the still span up to
the confirmation, with its beams, the lift samples over that span and the settings in effect (the layer and LiDAR
files' hashes). No such scan gives a row with the reason. A record, never a gate: the transport goes on either way."""

from __future__ import annotations

import collections

KEEP = 30  # about 3 s of one LiDAR at 10 Hz: the still span before a confirmation


def _list(a, nd=None):
    if a is None:
        return None
    out = a.tolist() if hasattr(a, "tolist") else list(a)
    return out if nd is None else [round(float(v), nd) for v in out]


class StandstillScans:
    def __init__(self, settings: dict, keep: int = KEEP) -> None:
        self.settings = dict(settings)
        self.scans: collections.deque = collections.deque(maxlen=int(keep))

    def offer(self, scan) -> None:
        """A raw scan as the source gave it (core-second beam times), before the layer."""
        self.scans.append(scan)

    def confirm(self, kind: str, serial, *, t_s: float, still_since_s: float | None, lift_samples) -> dict:
        """The row for a confirmation at ``t_s`` (core seconds): the newest scan inside ``[still_since_s, t_s]``,
        ``lift_samples`` the ``(t_s, lift_m)`` STATE readings to pick the span's from."""
        head = {"t": "standstill_scan", "kind": str(kind), "serial": serial, "time_s": float(t_s),
                "still_since_s": None if still_since_s is None else float(still_since_s)}
        if still_since_s is None:
            return {**head, "reason": "not_still", "settings": dict(self.settings)}
        inside = [s for s in self.scans if float(s.first_s) >= float(still_since_s) and float(s.last_s) <= float(t_s)]
        if not inside:
            return {**head, "reason": "no_scan_inside_still_span", "settings": dict(self.settings)}
        s = max(inside, key=lambda x: float(x.last_s))
        lo, hi = float(s.first_s), float(s.last_s)
        return {**head, "sensor": s.sensor, "first_s": lo, "last_s": hi,
                "angles_rad": _list(s.angles_rad, 6), "ranges_m": _list(s.ranges_m, 4),
                "valid": [bool(v) for v in s.valid], "self_hit": [bool(v) for v in s.self_hit],
                "limit_m": _list(s.limit_m, 4),
                "lift": [[float(t), float(v)] for t, v in lift_samples if lo <= float(t) <= hi],
                "settings": dict(self.settings)}


__all__ = ["KEEP", "StandstillScans"]
