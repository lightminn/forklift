"""Teleop console (f): the live SLAM pose under the teleop console (docs/plans/2026-12-07-teleop-console-site-map.md
§(f)). f-1 here: the session's ``state.slam_pose`` -- ``{"state", "why"}`` -- and why it is off at the start.

``state.slam_pose`` is its own field: ``state.slam`` is the Isaac console's (mode, map_id, reloc) and keeps that
meaning. ``state`` is one of ``STATES``; ``why`` names the reason when it is ``off`` or ``lost`` (codes below, words on
the page). The field is sent only in a session with a scan permit (SLAM's scans and the map view need one).

The start's reasons, first match wins:

- ``surveying``: a survey drive records the map; nothing localizes on it;
- ``no_site_map``: ``--no-site-map``;
- ``check_map``: ``--map-bundle`` is a format/display check, not a registered site -- SLAM runs only on the operating
  site's registered bundle (the start check, the bridge's parameters);
- ``no_site``: no bundle root (``--bundle-root`` / ``$SLAM_BUNDLE_ROOT``), so no operating site;
- ``lidar_unreadable``: ``config/real/lidar.yaml`` could not be read;
- ``lidar_timing_unmeasured``: its first-beam time bound is not usable (``LidarConfig.bound_usable``: 7a-3's bench
  measures ``first_beam_err_s``; until then operating mode sends no scan, so no SLAM pose can come out -- plan f.5);
- ``live_path_pending``: everything above holds, but the live path (f-2) is not in this build.

A SLAM pose that is off never stops the truck or the console: it is a row in the health panel and one record row.
"""

from __future__ import annotations

STATES = ("starting", "localizing", "localized", "lost", "off")
WHY = ("surveying", "no_site_map", "check_map", "no_site", "lidar_unreadable", "lidar_timing_unmeasured",
       "live_path_pending")


def start_status(*, surveying: bool, no_site_map: bool, check_map: bool, bundle_root, load_lidar=None) -> dict:
    """``{"state": "off", "why": <code>}`` for the session's start (the module text's order). ``load_lidar``: the
    LiDAR config's reader (default ``lidar_cfg.load_lidar_config``); read only when the earlier reasons do not hold."""
    def off(why: str) -> dict:
        return {"state": "off", "why": why}

    if surveying:
        return off("surveying")
    if no_site_map:
        return off("no_site_map")
    if check_map:
        return off("check_map")
    if not bundle_root:
        return off("no_site")
    if load_lidar is None:
        from forklift_core.sensors.lidar_cfg import load_lidar_config as load_lidar
    try:
        lidar = load_lidar()
    except Exception:  # noqa: BLE001 -- any unreadable file (YAML, values) is this reason, never a stop
        return off("lidar_unreadable")
    if not lidar.bound_usable:
        return off("lidar_timing_unmeasured")
    return off("live_path_pending")



# --- f-2: the live path's pure parts (plan 2026-12-07-teleop-console-site-map, f-2 4-7) ---------------------------
import collections  # noqa: E402
import math  # noqa: E402
from dataclasses import dataclass  # noqa: E402


def hello_pose(place, permit_rear, rear_offset_m: float) -> tuple:
    """The start check's ``start_pose`` (map <- base_link): (c)'s start placement of the newest permit rear pose."""
    from forklift_core.localization.slam_pose import compose
    from forklift_core.localization.start_reloc import base_from_rear

    return base_from_rear(compose(place, permit_rear), rear_offset_m)


def slam_place(map_from_odom, slam_rear, permit_rear) -> tuple:
    """map <- permit odometry from one STATE ``k`` both odometries placed: ``map_from_odom o slam_rear_k o
    inverse(permit_rear_k)`` -- the SLAM correction carried into the frame the console's pose and scan are in."""
    from forklift_core.localization.slam_pose import compose, invert

    return compose(compose(tuple(map_from_odom), tuple(slam_rear)), invert(tuple(permit_rear)))


class StillWatch:
    """Still for ``window_s``: every continuous pose since the window's first within the seed limits of it
    (``real_slam_source.SEED_STILL_M`` / ``SEED_STILL_RAD``); a pose past them or a break starts it again."""

    def __init__(self, window_s: float = 1.0) -> None:
        from forklift_core.live.real_slam_source import SEED_STILL_M, SEED_STILL_RAD

        self.window_s, self.lim_m, self.lim_rad = float(window_s), SEED_STILL_M, SEED_STILL_RAD
        self._first: tuple | None = None  # (t, pose)
        self._last_t: float | None = None

    def add(self, t_s: float, pose, continuous: bool) -> None:
        pose = tuple(float(v) for v in pose)
        if not continuous or self._first is None or self.moved(pose):
            self._first = None if not continuous else (float(t_s), pose)
        self._last_t = float(t_s)

    def moved(self, pose) -> bool:
        if self._first is None:
            return True
        x, y, yaw = (float(v) for v in pose)
        fx, fy, fyaw = self._first[1]
        dyaw = abs(math.atan2(math.sin(yaw - fyaw), math.cos(yaw - fyaw)))
        return math.hypot(x - fx, y - fy) > self.lim_m or dyaw > self.lim_rad

    def still(self) -> bool:
        return (self._first is not None and self._last_t is not None
                and self._last_t - self._first[0] >= self.window_s - 1e-9)


@dataclass(frozen=True)
class Item:
    seq: int
    kind: str  # "state" or "break"
    sample: object = None
    delay_b: float | None = None
    conn: object = None
    permit_rear: tuple | None = None
    restarts: int = 0
    why: str | None = None


class SlamInputs:
    """The control cycle's hand-over to the SLAM thread (plan f.1): immutable items on a bounded deque, appended only
    (no lock, no wait on the cycle); a dropped item shows as a ``seq`` gap, which the thread takes as a break."""

    def __init__(self, maxlen: int = 512) -> None:
        self._q: collections.deque = collections.deque(maxlen=int(maxlen))
        self._seq = 0

    def _put(self, **kw) -> None:
        self._q.append(Item(seq=self._seq, **kw))
        self._seq += 1

    def put_state(self, sample, *, delay_b, conn, permit_rear, restarts: int) -> None:
        self._put(kind="state", sample=sample, delay_b=delay_b, conn=conn,
                  permit_rear=None if permit_rear is None else tuple(float(v) for v in permit_rear),
                  restarts=int(restarts))

    def put_break(self, why: str) -> None:
        self._put(kind="break", why=str(why))

    def take(self) -> list:
        out = []
        while True:
            try:
                out.append(self._q.popleft())
            except IndexError:
                return out

    @staticmethod
    def gap(prev_seq, items) -> bool:
        """Whether ``items`` (one ``take``) do not follow ``prev_seq`` (None: nothing taken yet) without a hole."""
        want = 0 if prev_seq is None else int(prev_seq) + 1
        for it in items:
            if it.seq != want:
                return True
            want += 1
        return False


__all__ = ["STATES", "WHY", "Item", "SlamInputs", "StillWatch", "hello_pose", "slam_place", "start_status"]
