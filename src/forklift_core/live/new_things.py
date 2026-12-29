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
GONE_S = 5.0  # not on the way for so long: forgotten


class NewThings:
    """``occupancy``: the registered map's. ``off_file``: with that file there nothing here asks (looked at once a second)."""

    def __init__(self, occupancy, off_file=None, more_m: float = MORE_M) -> None:
        from scipy.ndimage import distance_transform_edt

        self._map, self._file, self.more_m = occupancy, off_file, float(more_m)
        taken = np.asarray(occupancy.occupied, dtype=bool)
        self._far = (distance_transform_edt(~taken) * occupancy.resolution_m if taken.any()
                     else np.full(taken.shape, np.inf))
        self._off = (-math.inf, False)
        self.held: list[dict] = []  # x, y (where it was first), since_s (the truck stood before it), last_s (on the way)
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
        there = (i >= 0) & (j >= 0) & (i < self._far.shape[0]) & (j < self._far.shape[1])
        out = np.zeros(len(xy), dtype=bool)
        out[there] = self._far[i[there], j[there]] > NEAR_M
        return out

    def speed(self, now_s: float, permission, speed: float, why: str) -> tuple[float, str]:
        """The permission's answer, or a lower one before something new."""
        snap, path, arc = permission.snapshot, permission.path_check, permission.last_estop
        if snap is None or path is None or arc is None or self._is_off(now_s):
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
            stays = (to < asked or speed <= 0.0) and self._stays(now_s, new.mean(axis=0), to <= 0.0)  # its own stand counts as well
            if to < asked and not stays:
                asked, at = to, new.mean(axis=0)
        if at is None:
            return speed, why
        if isinstance(permission.last_answer, dict):
            permission.last_answer.update(new_thing=[round(float(v), 2) for v in at], value=float(asked))
        return asked, "occupied" if asked <= 0.0 else why

    def _stays(self, now_s: float, at, stands: bool) -> bool:
        """Whether what is there has stood before the truck for ``SAME_S``; the clock runs from the first stand."""
        self.held = [h for h in self.held if now_s - h["last_s"] <= GONE_S]
        mine = [h for h in self.held if math.hypot(h["x"] - at[0], h["y"] - at[1]) <= SAME_M]
        if mine:
            h = mine[0]
        elif not stands:
            return False
        else:
            h = {"x": float(at[0]), "y": float(at[1]), "since_s": now_s, "last_s": now_s, "passed": False}
            self.held.append(h)
            self._row(now_s, h, "stands")
        h["last_s"] = now_s
        if not h["passed"] and now_s - h["since_s"] >= SAME_S:
            h["passed"] = True
            self._row(now_s, h, "goes_on")
        return h["passed"]

    def _row(self, now_s: float, h: dict, what: str) -> None:
        self.rows.append({"t": "new_thing", "what": what, "at": [round(h["x"], 2), round(h["y"], 2)],
                          "after_s": round(now_s - h["since_s"], 2)})
        del self.rows[:-20]
