"""What stands on the way and is of nothing on the registered map -- a person, first of all -- is stopped before from farther
off than a wall is (lead 2026-12-29: 45 cm for the 22 of the permission's own margin). docs/plans/2026-12-30-farther-from-the-new.md.

Asked of the drive permission's answer (``RealLayer.limit``), on what already blocked its way or its stop's own arc: it only
stands sooner there, never where the way is clear. What stays where it is for ``SAME_S`` while the truck stands before it (a
chair somebody put down) is then passed or gone up to as before, at the speed the permission gives there."""

from __future__ import annotations

import math

import numpy as np

MORE_M = 0.22  # added to the stop's margin: a person 47-48 cm from the forks' tips in the mock instead of 22-23
# a mark within this of the map's own is that one's: a mark's growth (some 26 cm for a far point), a cell and the map's error.
# On the truck's eight runs of 2026-12-28 no point of 15958 scans taken moving lay on the way 10 cm or more off the map's walls
NEAR_M = 0.45
SAME_S, SAME_M = 10.0, 0.5  # stood before for so long, its mark no farther than this from where it was first: a thing, passed
STOOD_M = 0.03  # the truck has not moved
# a lower speed than this is a stand: standing encoders may say 0.021 m/s, and a stand over the speed allowed counts as one of the
# truck's own making, which ends an approach after 5 s where one before something on the way does not (Codex, 2026-12-29)
LEAST_MPS = 0.03
GONE_S = 5.0  # nothing of the kind on the way for so long: forgotten


def _within(taken: np.ndarray, cells: float) -> np.ndarray:
    """The cells no farther than ``cells`` from a taken one (the Jetson has no scipy)."""
    n = int(cells + 1e-6)
    nx, ny = taken.shape
    out = np.zeros((nx + 2 * n, ny + 2 * n), dtype=bool)
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            if math.hypot(i, j) <= cells + 1e-6:
                out[n + i:n + i + nx, n + j:n + j + ny] |= taken
    return out[n:n + nx, n:n + ny]


class NewThings:
    """``occupancy``: the registered map's. ``off_file``: with that file there nothing here asks (looked at once a second).
    ``asks``: whether it does now (not while the forks go in, which a stop of five seconds ends)."""

    def __init__(self, occupancy, off_file=None, more_m: float = MORE_M, asks=lambda: True) -> None:
        self._map, self._file, self.more_m, self.asks = occupancy, off_file, float(more_m), asks
        self._known = _within(np.asarray(occupancy.occupied, dtype=bool), NEAR_M / occupancy.resolution_m)
        self._off = (-math.inf, False)
        self.held: list[dict] = []  # x, y (where it was first), since_s (the truck stands before it), told, passed
        self._last_s = -math.inf  # something of the kind was on the way
        self.place = None  # () -> the truck's (x, y, ..) by its wheels (real_run), which the map's corrections do not move
        self._stood = (math.inf, math.inf)  # where the truck stands
        self._error = False  # told
        self.rows: list[dict] = []  # begun and over, for the record

    def _is_off(self, now_s: float) -> bool:
        if self._file is None:
            return False
        if now_s - self._off[0] >= 1.0:
            self._off = (now_s, self._file.exists())
        return self._off[1]

    def of_nothing(self, xy) -> np.ndarray:
        """Which of the points (map frame, n x 2) are of nothing on the map; off the map they are not judged: False."""
        m = self._map
        i = np.floor((xy[:, 0] - m.origin_x_m) / m.resolution_m).astype(int)
        j = np.floor((xy[:, 1] - m.origin_y_m) / m.resolution_m).astype(int)
        there = (i >= 0) & (j >= 0) & (i < self._known.shape[0]) & (j < self._known.shape[1])
        out = np.zeros(len(xy), dtype=bool)
        out[there] = ~self._known[i[there], j[there]]
        return out

    def speed(self, now_s: float, permission, speed: float, why: str, pose) -> tuple[float, str]:
        """The permission's answer, or a lower one before something new; what goes wrong here leaves the permission's. ``pose``:
        the truck's, now."""
        try:
            return self._speed(now_s, permission, speed, why, pose if self.place is None else self.place())
        except Exception as e:  # noqa: BLE001
            if not self._error:
                self._error = True
                self.rows.append({"t": "new_thing", "what": "error", "error": f"{type(e).__name__}: {e}"[:200]})
            return speed, why

    def _speed(self, now_s: float, permission, speed: float, why: str, pose) -> tuple[float, str]:
        snap, path, arc = permission.snapshot, permission.path_check, permission.last_estop
        if snap is None or path is None or arc is None or self._is_off(now_s) or not self.asks():
            return speed, why
        asked, at = speed, None
        for check, left in ((path, path.verified_m - permission._driven_since_m), (arc, arc.verified_m)):  # noqa: SLF001
            if check.blocked != "occupied" or not len(check.blocked_cells):
                continue
            ij = np.asarray(check.blocked_cells, dtype=float)[:, :2] + 0.5
            xy = np.array([snap.origin_x_m, snap.origin_y_m]) + ij * snap.resolution_m
            new = xy[self.of_nothing(xy)]
            if not len(new):
                continue
            to = permission.config.stopping.speed_for(left - self.more_m)
            to = to if to >= LEAST_MPS else 0.0
            # by the permission's own stand as well: gone up to as near as before, it is still that thing
            if (to < speed or speed <= 0.0) and not self._stays(now_s, new.mean(axis=0), pose) and to < asked:
                asked, at = to, new.mean(axis=0)
        if at is None:
            return speed, why
        if isinstance(permission.last_answer, dict):
            permission.last_answer.update(new_thing=[round(float(v), 2) for v in at], value=float(asked))
        return asked, "occupied" if asked <= 0.0 else why

    def _stays(self, now_s: float, at, pose) -> bool:
        """Whether the truck has stood before what is there for ``SAME_S``. Things that block the way by turns are each
        remembered while the truck stands: a clock begun anew with every turn would hold it for ever."""
        if now_s - self._last_s > GONE_S:
            self.held = []
        self._last_s = now_s
        if math.hypot(pose[0] - self._stood[0], pose[1] - self._stood[1]) > STOOD_M:
            self._stood = (float(pose[0]), float(pose[1]))
            for h in self.held:
                h["since_s"] = now_s
        h = next((h for h in self.held if math.hypot(h["x"] - at[0], h["y"] - at[1]) <= SAME_M), None)
        if h is None:
            h = {"x": float(at[0]), "y": float(at[1]), "since_s": now_s, "told": False, "passed": False}
            self.held.append(h)
        stood_s = now_s - h["since_s"]
        if not h["told"] and stood_s >= 1.0:
            h["told"] = True
            self._row(now_s, h, "stands")
        if not h["passed"] and stood_s >= SAME_S:
            h["passed"] = True
            self._row(now_s, h, "goes_on")
        return h["passed"]

    def _row(self, now_s: float, h: dict, what: str) -> None:
        self.rows.append({"t": "new_thing", "what": what, "at": [round(h["x"], 2), round(h["y"], 2)],
                          "after_s": round(now_s - h["since_s"], 2)})
        del self.rows[:-20]
