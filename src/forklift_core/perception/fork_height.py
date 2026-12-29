"""How high the forks stand, from one depth frame: the camera rides on them, so the lens over the room's floor less what it is with
the forks down is their height. Works with a pallet on the forks too, whose deck lies over the floor in the picture: the floor
ahead of it shows.

Nothing is remembered here but ``ForkHeight``, which puts the camera's readings and the height counted from the lift's drive time
together: where the floor is not seen the count goes on from the last reading, and what each value rests on is said with it."""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

LENS_RANGE_M = (0.30, 0.66)  # over the floor: the forks down to the top of the lift, and room for the tilt
AHEAD_M, HALF_Y_M = (0.30, 2.2), 0.8  # of the lens
GRAZE = 0.21  # tan 12 deg: a floor seen flatter than this lies 2 cm too low in patches (truck 2026-12-29)
TILT_MAX_DEG = 5.0  # off the normal handed over
STEP_PX, TRIALS, MOST, SCORED = 3, 80, 6000, 1200  # SCORED: of the points the planes tried are judged by
OFF_M, OFF_PER_M = 0.004, 0.004  # a point is the plane's so near it, the more the farther
UNDER_M, UNDER_SHARE = 0.006, 0.03  # nothing lies under the floor
MIN_POINTS, MIN_SHARE = 300, 0.25  # of what lies as low as a floor may


@dataclass(frozen=True)
class FloorSeen:
    """The room's floor in one frame. ``lens_m`` None: not found, ``why``."""

    lens_m: float | None
    why: str = ""
    up: tuple[float, float, float] | None = None  # its normal in the camera's axes
    share: float = 0.0  # of the points as low as a floor may lie
    spread_m: float = 0.0


def floor_under(depth_m, k, up, *, lens_range_m=LENS_RANGE_M, tilt_max_deg=TILT_MAX_DEG) -> FloorSeen:
    """``depth_m`` along the optical axis (nan or 0: none), ``k`` (fx, fy, cx, cy), ``up``: the floor's normal in the camera's axes as
    far as it is known, within ``tilt_max_deg``. Deterministic."""
    fx, fy, cx, cy = k
    d = np.asarray(depth_m, float)[::STEP_PX, ::STEP_PX]
    v, u = np.nonzero(np.isfinite(d) & (d > 0))
    z = d[v, u]
    p = np.column_stack(((u * STEP_PX - cx) / fx * z, (v * STEP_PX - cy) / fy * z, z))
    up = np.asarray(up, float) / np.linalg.norm(up)
    ahead = np.array([0.0, 0.0, 1.0]) - up[2] * up
    ahead /= np.linalg.norm(ahead)
    lo, hi = lens_range_m
    far = p @ ahead
    slack = np.tan(math.radians(tilt_max_deg)) * np.abs(far)
    under = -(p @ up)
    q = p[(far > AHEAD_M[0]) & (far < AHEAD_M[1]) & (np.abs(p @ np.cross(up, ahead)) < HALF_Y_M) & (under > lo - slack) & (under < hi + slack + 0.1)
          & (under > GRAZE * far)]
    if len(q) < MIN_POINTS:
        return FloorSeen(None, "too_few_points")
    rng = np.random.default_rng(0)
    q = q[rng.choice(len(q), min(len(q), MOST), replace=False)]
    near = OFF_M + OFF_PER_M * np.linalg.norm(q, axis=1)
    tri = q[rng.integers(0, len(q), (TRIALS, 3))]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    size = np.linalg.norm(n, axis=1)
    n = n[size > 1e-6] / size[size > 1e-6, None]
    n *= np.where(n @ up > 0, 1.0, -1.0)[:, None]
    n = np.vstack((up, n[n @ up > math.cos(math.radians(tilt_max_deg))]))
    few, tol = q[:SCORED], near[:SCORED]  # in no order of their own: ``rng.choice``
    best = 0, None, None
    for a in n:
        s = -(few @ a)
        hs = np.array(_layers(s, lo, hi))
        off = s[None, :] - hs[:, None]
        counts = (np.abs(off) < tol).sum(1)
        counts[(off > UNDER_M + tol).mean(1) >= UNDER_SHARE] = 0
        i = int(np.argmax(counts))
        if counts[i] > best[0]:
            best = int(counts[i]), a, float(hs[i])
    if best[1] is None or best[0] < MIN_SHARE * len(few):
        return FloorSeen(None, "no_floor")
    a, h = best[1:]
    for _ in range(4):
        on = np.abs(-(q @ a) - h) < near
        w = 1.0 / near[on] ** 2
        mid = (q[on] * w[:, None]).sum(0) / w.sum()
        e = (q[on] - mid) * np.sqrt(w)[:, None]
        b = np.linalg.eigh(e.T @ e)[1][:, 0]
        a = b if b @ up > 0 else -b
        h = -float(a @ mid)
    on = np.abs(-(q @ a) - h) < near
    if not lo <= h <= hi or a @ up < math.cos(math.radians(tilt_max_deg)):
        return FloorSeen(None, "no_floor")
    return FloorSeen(h, "", tuple(float(x) for x in a), float(on.mean()), float((-(q[on] @ a) - h).std()))


def _layers(s, lo, hi, bin_m=0.004):
    """The three fullest layers of the heights ``s``."""
    n = np.bincount(np.clip(((s - lo) / bin_m).astype(int), -1, int((hi - lo) / bin_m)) + 1, minlength=int((hi - lo) / bin_m) + 2)[1:-1]
    return [lo + (int(i) + 0.5) * bin_m for i in np.argsort(np.convolve(n, np.ones(3), mode="same"))[-3:]]


HELD_S = 1.5  # a reading so old is the camera's word yet, the drive time since counted on
PLACE_M = 0.010  # from place to place the floor alone changes a reading by so much, the forks still (truck 2026-12-29: -13 to +8 mm)
COAST_S = 0.7  # after the lift's drive the forks may move on so long
COUNT_SHARE = 0.2  # the count is no further off than this of the way driven (it was 15 % at most)
JUMP_M, JUMP_SHARE = 0.020, 0.25  # what a reading may differ from the height told: the place, and so much of the way driven since
AGREE, AGREE_M, AGREE_S = 4, 0.006, 3.0  # so many readings alike against it, none older, are right: it is wrong


@dataclass(frozen=True)
class Height:
    m: float | None  # of the forks over their lowest, the end of the lift's rail
    source: str  # "camera", "time", or "none"
    camera_age_s: float | None = None  # since the last reading taken


class ForkHeight:
    """The camera's readings and the lift's drive time as one height. While the lift is driven the truck stands and the readings' change is
    good to a millimetre: the height goes by it. Else it stays as it was and only follows a reading further off than one place's floor is
    from another's. ``down_m``: the lens over the floor with the forks at their lowest; ``top_m``: the lift's top.

    ``driven_m``, at each moment and at each frame: the way the lift was driven by its time, up less down, on past either end -- a count
    that stops at 0 hides what the forks still do (Codex 2026-12-29: 6 cm for 2 s)."""

    def __init__(self, down_m: float, top_m: float, platforms_m=()):
        self.down_m, self.top_m, self.platforms = float(down_m), float(top_m), tuple(platforms_m)
        self.off = 0.0  # the height told less the way driven
        self.at = self.driven_at = self.camera_at = None  # of the last reading taken: s, the way driven, the height it gave
        self.known_at = None  # the way driven when the height was last known otherwise
        self.moved_s = None  # when the way driven last changed
        self.against: list[tuple[float, float]] = []

    def stands_at(self, height_m: float, driven_m: float) -> None:
        """The height known otherwise: the rail's end that held the motor, the start of a run."""
        self.off, self.against, self.known_at = float(height_m) - float(driven_m), [], float(driven_m)

    def _told(self, driven_m: float) -> float:
        """The height by the way driven since; what was driven on against an end was no way."""
        told = min(self.top_m, max(0.0, driven_m + self.off))
        self.off = told - driven_m
        return told

    def seen(self, at_s: float, driven_m: float, lens_m: float | None) -> bool:
        """A frame's reading (None: no floor in it). True: taken. One that has the forks lower by the height of a platform there is (
        ``platforms_m``) has its top for the floor, and says nothing."""
        if lens_m is None:
            return False
        since = 0.0 if self.driven_at is None else abs(driven_m - self.driven_at)
        if since > 0.0005:
            self.moved_s = float(at_s)
        lifting = self.camera_at is not None and self.moved_s is not None and at_s - self.moved_s <= COAST_S
        before = None if self.driven_at is None else self.driven_at + self.off  # before the way since is taken to an end
        told, high = self._told(driven_m), lens_m - self.down_m
        room = JUMP_M + JUMP_SHARE * since
        last = self.known_at if self.driven_at is None else self.driven_at
        likely = PLACE_M + COUNT_SHARE * (0.0 if last is None else abs(driven_m - last))
        if abs(high - told) > likely and any(abs(high + p - told) < abs(high - told) / 2 for p in self.platforms):
            return False  # the first reading too: the platform's top alone in sight has the forks lower by its height
        if self.at is not None and abs(high - told) > room:
            self.against = [(t, h) for t, h in self.against if at_s - t <= AGREE_S and abs(h - high) < AGREE_M][-AGREE:] + [(at_s, high)]
            if len(self.against) < AGREE:
                return False
            told = high
        elif lifting:
            told = before + high - self.camera_at
        told = min(high + PLACE_M, max(high - PLACE_M, told))
        self.off, self.at, self.driven_at, self.camera_at, self.against = told - driven_m, float(at_s), float(driven_m), high, []
        self._told(driven_m)
        return True

    def now(self, at_s: float, driven_m: float | None) -> Height:
        if driven_m is None:
            return Height(None, "none")
        age = None if self.at is None else max(0.0, at_s - self.at)
        return Height(self._told(driven_m), "camera" if age is not None and age <= HELD_S else "time", age)


CONFIG = Path(__file__).resolve().parents[3] / "config" / "real" / "fork_camera.yaml"
OFF_FILE = "fork_camera_off"  # in ~/hwday_looks: the height by the lift's drive time alone, as before


@dataclass(frozen=True)
class Settings:
    lens_down_m: float
    up: tuple[float, float, float]
    reads_per_s: float
    driving_reads_per_s: float


def load_settings(path: Path | str = CONFIG) -> Settings:
    import yaml

    data = dict(yaml.safe_load(Path(path).read_text(encoding="utf-8")))
    if data.pop("schema", None) != "fork_camera/1":
        raise ValueError("fork_camera: not a fork_camera/1 file")
    got = Settings(up=tuple(float(v) for v in data.pop("up")), **{k: float(v) for k, v in data.items()})
    if not all(math.isfinite(v) and v >= 0.0 for v in (got.lens_down_m, got.reads_per_s, got.driving_reads_per_s)) \
            or len(got.up) != 3 or not abs(math.hypot(*got.up) - 1.0) < 0.01:
        raise ValueError("fork_camera: not a number")
    return got


@dataclass(frozen=True)
class ForksSeen:
    """One frame: the lens over the room's floor, and by a platform's top seen beside that floor how high over it the forks stand."""

    lens_m: float | None
    why: str = ""
    over_m: float | None = None
    step_m: float | None = None  # the platform's own height as seen


def read_forks(scene, on_m: float, down_m: float, up) -> ForksSeen:
    """``scene``: a ``SceneInput``; its pose is not used, ``up`` is. ``on_m`` > 0: the platform's height as drawn, looked for too; its top
    alone, or the floor alone, says nothing of it (a lower one than drawn would leave the pallet in the air), nor do two layers that have the
    forks elsewhere than the floor itself has them (the forks at 25 cm over a floor, taken for 2 cm over a 10 cm platform: truck 2026-12-29)."""
    k = scene.intrinsics
    floor = floor_under(scene.depth_m, (k.fx, k.fy, k.cx, k.cy), up)
    over = step = None
    if on_m > 0.0:
        from forklift_core.perception.raised_level import raised

        up = np.asarray(up, float) / np.linalg.norm(up)
        fwd = np.array([0.0, 0.0, 1.0]) - up[2] * up
        fwd /= np.linalg.norm(fwd)
        tf = replace(scene.base_from_optical, rotation=np.stack((fwd, np.cross(up, fwd), up)))
        level = raised(replace(scene, base_from_optical=tf), on_m, down_m)[1]
        if level.surface and level.room:
            over, step = float(level.lens_m) - down_m, float(level.room_m) - float(level.lens_m)
            if floor.lens_m is not None and min(abs(floor.lens_m - down_m - m) for m in (over, over + step)) > JUMP_M:
                over = step = None
    return ForksSeen(floor.lens_m, floor.why, over, step)


NOTE_FILE = "fork_height.json"  # in ~/hwday_looks, by whoever has the camera: {"at": wall clock s of the frame, "lens_m"}


def note(folder: Path, at_s: float, lens_m: float | None) -> None:
    """For the console, which has no camera then."""
    import json
    import os

    part = Path(folder) / (NOTE_FILE + ".part")
    part.write_text(json.dumps({"at": at_s, "lens_m": lens_m}))
    os.replace(part, Path(folder) / NOTE_FILE)


__all__ = ["FloorSeen", "ForkHeight", "ForksSeen", "Height", "Settings", "floor_under", "load_settings", "note", "read_forks"]
