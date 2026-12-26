"""The SLAM's answers measured by the truck's own match to the same map (plan 2026-12-27-slam-own-match.md).

slam_toolbox's localization lost its place in an operating mock: from standing it said 20 degrees more within two seconds,
where the map took 11 % of the scan and the true place 92 %. Each answer is therefore weighed against the match driving to
a spot uses (``StandingMatcher``: 126 standing pairs of the truck, none off by more than 0.33 degrees), from where the
wheels carry the last answer taken: the share of the scan's points on the map's walls at the one place and at the other.
Where the own match is clearly better the own answer goes on in the SLAM's stead; in every other case the SLAM's does,
as before. Things that hide the walls lower both shares alike.

The match runs in a process of its own (``CheckApart``), as the driving page's does; an answer waits for it ``WAIT_S`` and
no longer. The process also writes the scans it was given (``ScanLog``), so that a run's SLAM can be run again.
"""

from __future__ import annotations

import math
import multiprocessing
import signal
import struct
import time
from pathlib import Path

import numpy as np

from forklift_core.localization.slam_pose import compose, invert
from forklift_core.localization.start_reloc import rear_from_base

RIVAL_SHARE = 0.75  # the SLAM's place with less than this of the own match's share gives way (StandingMatchConfig.rival_share)
WAIT_S = 0.10  # an answer goes on as the SLAM gave it when nothing was heard of it for this long (a turn of the LiDAR)
SAID_S = 1.0  # what it said last stands in for an answer it is late with no longer than this
BEHIND = 2  # scans still being looked at, and no more are asked about: a slow computer weighs every other one
RANGE_M = 14.0  # as driving to a spot (start_place.LOOK_RANGE_M)
HEAD = struct.Struct("<qqdddddddddddI")  # scan id, stamp ns, odom <- base, SLAM's map <- odom, the one taken, a0, da, n


def wall_points(grid) -> np.ndarray:
    """The map's occupied cells where Karto has them: centred on origin + i * resolution, half a cell below
    ``Grid.cell_centres`` (``real_bridge_core.karto_cells``), or the own answers stand 2.5 cm beside the SLAM's."""
    c, s, h = math.cos(grid.origin[2]), math.sin(grid.origin[2]), 0.5 * grid.resolution_m
    return grid.cell_centres(grid.occupied()) - np.array([c * h - s * h, s * h + c * h])


class OwnMatch:
    """What the own match says of one answer; ``kept``: the last correction taken."""

    def __init__(self, points, footprint, mount, rear_offset_m: float) -> None:
        from forklift_core.survey.standing_match import StandingMatchConfig, StandingMatcher

        self.m = StandingMatcher(footprint, mount, StandingMatchConfig(range_max_m=RANGE_M, count_by_wall=True,
                                                                             max_iterations=80))
        self.m.preset(points)
        self.m.fit()
        self.off, self.kept, self.epoch, self.lost = float(rear_offset_m), None, None, False

    def judge(self, ranges, a0: float, da: float, odom_base, slam, epoch=0) -> dict:
        """``{"use", "own", "share", "own_share"}`` for a scan taken with base_link at ``odom_base`` in the odometry's
        frame and the SLAM's correction ``slam``; ``use``: the correction to take."""
        slam = tuple(float(v) for v in slam)
        if self.epoch != epoch:  # another instance: a place given anew
            self.epoch, self.kept, self.lost = epoch, None, False
        rear = rear_from_base(tuple(odom_base), self.off)
        out = {"use": slam, "own": False, "slam": slam, "share": None, "own_share": None}
        live = self.m.look_points([(ranges, a0, da)])
        if len(live) >= 10 and len(self.m.reference) >= 10:
            carried = compose(self.kept or slam, rear)
            got = self.m.solve_from(live, carried)
            # a match that settled nowhere, or farther than a look's own bound: new things may stand like the walls
            # behind them (Codex). Then where the wheels carry the last answer taken, on its own share
            cfg = self.m.cfg
            near = got.accepted and math.dist(got.pose[:2], carried[:2]) <= cfg.bound_m and \
                abs(math.remainder(got.pose[2] - carried[2], 2 * math.pi)) <= cfg.bound_rad
            at, own = (got.pose, got.inlier_fraction) if near else (carried, self.m.share_at(live, carried))
            out["share"], out["own_share"] = self.m.share_at(live, compose(slam, rear)), own
            if out["share"] < RIVAL_SHARE * own:
                out["use"], out["own"] = tuple(float(v) for v in compose(at, invert(rear))), True
        elif self.lost and self.kept is not None:  # too little seen to weigh anything: as it was last found
            out["use"], out["own"] = self.kept, True
        self.kept, self.lost = out["use"], out["own"]
        return out


class ScanLog:
    """The scans and what was said of them, one after another: ``HEAD``, then the ranges in mm (0: no reading)."""

    def __init__(self, path) -> None:
        self._f = None if path is None else open(path, "ab", buffering=1 << 16)  # noqa: SIM115 -- the process's life

    def add(self, scan_id, stamp_ns, odom_base, slam, use, a0, da, ranges) -> None:
        if self._f is None:
            return
        r = np.asarray(ranges, dtype=float)
        mm = np.where(np.isfinite(r) & (r > 0.0) & (r < 65.0), np.rint(r * 1000.0), 0.0).astype("<u2")
        try:
            self._f.write(HEAD.pack(int(scan_id), int(stamp_ns), *odom_base, *slam, *use, a0, da, mm.size) + mm.tobytes())
        except OSError:  # a full disk costs the log, not the check
            self._f = None


def read_scans(path):
    """``ScanLog``'s rows as dicts; a last one cut short is left out."""
    data, at = Path(path).read_bytes(), 0
    while at + HEAD.size <= len(data):
        sid, ns, *v, n = HEAD.unpack_from(data, at)
        at += HEAD.size
        if at + 2 * n > len(data):
            return
        r = np.frombuffer(data, "<u2", n, at).astype(float) / 1000.0
        at += 2 * n
        yield {"scan_id": sid, "stamp_ns": ns, "odom": tuple(v[:3]), "slam": tuple(v[3:6]), "use": tuple(v[6:9]),
               "a0": v[9], "da": v[10], "ranges": np.where(r > 0.0, r, np.nan)}


def _serve(conn, points, footprint, mount, rear_offset_m, log) -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # the run's to answer
    import os

    os.nice(5)  # the loop and the SLAM come first
    m = OwnMatch(points, footprint, mount, rear_offset_m)
    m.judge(np.full(360, 3.0), 0.0, 2 * math.pi / 360, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), epoch=object())
    try:
        out = ScanLog(log)
    except OSError:
        out = ScanLog(None)
    conn.send("ready")
    while True:
        try:
            tag, stamp_ns, ranges, a0, da, odom, slam, epoch = conn.recv()
        except EOFError:
            return
        t0 = time.perf_counter()
        got = m.judge(ranges, a0, da, odom, slam, epoch)
        try:
            conn.send((tag, {**got, "ms": round(1e3 * (time.perf_counter() - t0), 1)}))
        except OSError:
            return
        out.add(tag, stamp_ns, odom, slam, got["use"], a0, da, ranges)


class CheckApart:
    """``ask`` and ``take`` never wait. A process that is not ready yet, or gone, is asked nothing."""

    def __init__(self, grid, footprint, mount, rear_offset_m: float, *, log=None, wait_s: float = WAIT_S) -> None:
        spawn = multiprocessing.get_context("spawn")  # a fork of a process with threads may hold their locks for good
        self._conn, theirs = spawn.Pipe()
        self.process = spawn.Process(target=_serve, args=(theirs, wall_points(grid), footprint, tuple(mount),
                                                          float(rear_offset_m), log), daemon=True)
        self.process.start()
        theirs.close()
        self.wait_s, self.ready, self.gone = float(wait_s), False, False
        self._got: dict = {}  # scan id -> what was said of it
        self._out: list = []  # the scans asked about and not answered yet

    def ask(self, scan, stamp_ns: int, slam, epoch) -> bool:
        self._read()
        if not self.ready or self.gone or len(self._out) >= BEHIND:
            return False
        try:
            self._conn.send((int(scan.scan_id), int(stamp_ns), np.asarray(scan.ranges_m, dtype=np.float32),
                             float(scan.angle_min_rad), float(scan.angle_increment_rad), tuple(scan.odom_from_base),
                             tuple(slam), epoch))
        except OSError:
            self.gone = True
            return False
        self._out.append(int(scan.scan_id))
        return True

    def take(self, scan_id: int) -> dict | None:
        """What it said of that scan, once."""
        self._read()
        return self._got.pop(int(scan_id), None)

    def _read(self) -> None:
        try:
            while not self.gone and self._conn.poll():
                got = self._conn.recv()
                if got == "ready":
                    self.ready = True
                else:
                    self._out = [i for i in self._out if i > got[0]]
                    self._got = {i: g for i, g in self._got.items() if i > got[0] - 2 * BEHIND}
                    self._got[got[0]] = got[1]
        except (OSError, EOFError):
            self.gone = True

    def close(self) -> None:
        self._conn.close()  # its end of the scans: the log is written out as it goes
        self.process.join(timeout=2.0)
        if self.process.is_alive():
            self.process.kill()
            self.process.join(timeout=2.0)


__all__ = ["BEHIND", "CheckApart", "OwnMatch", "RIVAL_SHARE", "SAID_S", "ScanLog", "WAIT_S", "read_scans", "wall_points"]
