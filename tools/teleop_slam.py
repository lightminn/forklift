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
- ``no_record``: the session has no record folder (the child bridge's ``--out`` lives in it);
- ``mount_unmeasured``: ``lidar.yaml``'s mount is not measured (S7) -- the bridge's laser and the hello's
  ``base_from_laser`` are ``lidar.yaml``'s (f-2 plan 3);
- ``mount_override``: ``--lidar-mount`` differs from ``lidar.yaml``'s mount (the display keeps the override).

With none of them the live path (f-2, ``LiveSlam``) starts: ``{"state": "starting"}``. Its own reasons, set on the way
(``WHY``'s rest): the child bridge's refusal (``site_changed``, or ``launch:<its reason>``), ``no_sdk_socket`` /
``bridge_connect`` (a socket that cannot be bound / reached), ``waiting_for_placement`` / ``hold_still`` while starting,
``start_not_localized`` / ``moved_during_start`` / ``no_state_at_ready`` at the start check, ``stale`` (lost: no fresh
processed reply for ``FRESH_S``), ``input_break``, ``source_fatal`` and ``internal``.

A SLAM pose that is off never stops the truck or the console: it is a row in the health panel and one record row.
"""

from __future__ import annotations

STATES = ("starting", "localizing", "localized", "lost", "off")
WHY = ("surveying", "no_site_map", "check_map", "no_site", "no_record", "lidar_unreadable", "lidar_timing_unmeasured",
       "mount_unmeasured", "mount_override",
       # the live path's own (f-2)
       "site_changed", "no_sdk_socket", "bridge_connect", "waiting_for_placement", "hold_still", "start_not_localized",
       "moved_during_start", "no_state_at_ready", "stale", "input_break", "source_fatal", "internal")
MOUNT_TOL = 1e-9  # an override equal to lidar.yaml's mount (parsed from the same numbers) is no override


def start_status(*, surveying: bool, no_site_map: bool, check_map: bool, bundle_root, record: bool = True,
                 lidar_mount=None, load_lidar=None) -> dict:
    """``{"state": "off", "why": <code>}`` for the session's start (the module text's order), or ``{"state":
    "starting", "why": None}`` when the live path may start. ``record``: the session has a record folder;
    ``lidar_mount``: the parsed ``--lidar-mount`` (x, y, z, yaw rad) or None. ``load_lidar``: the LiDAR config's reader
    (default ``lidar_cfg.load_lidar_config``); read only when the earlier reasons do not hold."""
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
    if not record:
        return off("no_record")
    if load_lidar is None:
        from forklift_core.sensors.lidar_cfg import load_lidar_config as load_lidar
    try:
        lidar = load_lidar()
    except Exception:  # noqa: BLE001 -- any unreadable file (YAML, values) is this reason, never a stop
        return off("lidar_unreadable")
    if not lidar.bound_usable:
        return off("lidar_timing_unmeasured")
    if not lidar.mount_measured:
        return off("mount_unmeasured")
    if lidar_mount is not None:
        off_by = [float(a) - float(b) for a, b in zip(lidar_mount, lidar.mount, strict=True)]
        off_by[3] = math.remainder(off_by[3], math.tau)  # -180 deg given is the file's 180
        if any(abs(d) > MOUNT_TOL for d in off_by):
            return off("mount_override")
    return {"state": "starting", "why": None}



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
    (``real_slam_source.SEED_STILL_M`` / ``SEED_STILL_RAD``), none more than ``max_gap_s`` after the one before (a
    receipt gap is unmeasured time -- f-2 plan review r2 P2-1); a pose past them, a gap or a break starts it again."""

    def __init__(self, window_s: float = 1.0, max_gap_s: float = 0.2) -> None:
        from forklift_core.live.real_slam_source import SEED_STILL_M, SEED_STILL_RAD

        self.window_s, self.lim_m, self.lim_rad = float(window_s), SEED_STILL_M, SEED_STILL_RAD
        self.max_gap_s = float(max_gap_s)
        self._first: tuple | None = None  # (t, pose)
        self._last_t: float | None = None

    def add(self, t_s: float, pose, continuous: bool) -> None:
        pose = tuple(float(v) for v in pose)
        gap = self._last_t is not None and float(t_s) - self._last_t > self.max_gap_s
        if not continuous or gap or self._first is None or self.moved(pose):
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
        # raised by ``put_break`` in the cycle's own thread, at once: the state message leaves a SLAM place on that
        # same cycle, before this thread has read the break (f-2 impl review r3 P2-1); cleared when the start is judged
        self.broken = False
        self._seq = 0

    def _put(self, **kw) -> None:
        self._q.append(Item(seq=self._seq, **kw))
        self._seq += 1

    def put_state(self, sample, *, delay_b, conn, permit_rear, restarts: int) -> None:
        self._put(kind="state", sample=sample, delay_b=delay_b, conn=conn,
                  permit_rear=None if permit_rear is None else tuple(float(v) for v in permit_rear),
                  restarts=int(restarts))

    def put_break(self, why: str) -> None:
        self.broken = True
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


# --- f-2: the live path (plan f-2 1-10) ----------------------------------------------------------------------------
import json  # noqa: E402
import os  # noqa: E402
import select  # noqa: E402
import signal  # noqa: E402
import socket  # noqa: E402
import subprocess  # noqa: E402
import sys  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402
from pathlib import Path  # noqa: E402

FRESH_S = 1.0  # a handed-over reply's view lasts this long (plan f.3)
CHILD_READY_S = 120.0  # the child's ready line: prepare_run + the docker start (its own --timeout-s 60) and margin
CHILD_CLOSE_S = 45.0  # the child's close after SIGTERM once up (real_slam_launch.close's budget 40 s and margin)
# a child still starting when it is stopped: a docker create / start in progress (up to 30 s) and the failed start's
# own cleanup (up to 30 s) before it exits (f-2 plan review r2 P2-3); the service's TimeoutStopSec covers both
CHILD_START_CLOSE_S = 75.0
NEWEST_STATE_S = 0.2  # the stillness that starts the check is read on STATEs at most this old
REPO = Path(__file__).resolve().parents[1]


class ChildBridge:
    """``tools/real_slam_bridge.py`` as a child process: its ready line read without blocking (``poll_ready``), its
    close by SIGTERM with a bounded wait (``close``). stderr goes to ``stderr_path``."""

    def __init__(self, argv, *, stderr_path, popen=subprocess.Popen, clock=time.monotonic) -> None:
        self.argv, self.clock = list(argv), clock
        self._err = open(stderr_path, "wb")  # noqa: SIM115 -- closed in close()
        self.proc = popen(self.argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=self._err)
        self._buf = b""
        self.lines: list = []
        self._t0 = clock()

    def _read(self, timeout_s: float = 0.0) -> None:
        out = self.proc.stdout
        while True:
            r, _, _ = select.select([out], [], [], timeout_s)
            if not r:
                return
            chunk = os.read(out.fileno(), 65536)
            if not chunk:
                return
            self._buf += chunk
            while b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                try:
                    self.lines.append(json.loads(line))
                except ValueError:
                    self.lines.append({"unparsed": line.decode("utf-8", "replace")[:500]})
            timeout_s = 0.0

    def poll_ready(self):
        """None while the child is still starting; its first line (a dict) once it has one; a refusal of ours when it
        exited without one or took longer than ``CHILD_READY_S``."""
        self._read()
        if self.lines:
            return self.lines[0]
        rc = self.proc.poll()
        if rc is not None:
            self._read()
            return self.lines[0] if self.lines else {"ok": False, "reason": f"slam_launch:child_exited:{rc}"}
        if self.clock() - self._t0 > CHILD_READY_S:
            return {"ok": False, "reason": "slam_launch:child_not_ready"}
        return None

    def close(self, wait_s: float | None = None) -> dict:
        """SIGTERM, then up to ``wait_s`` (default: ``CHILD_CLOSE_S`` once it printed its ready line, else
        ``CHILD_START_CLOSE_S``) for it to exit; killed past it. ``{"rc", "close", "timeout"}``."""
        if wait_s is None:
            self._read()
            wait_s = CHILD_CLOSE_S if self.lines else CHILD_START_CLOSE_S
        timeout = False
        if self.proc.poll() is None:
            try:
                self.proc.send_signal(signal.SIGTERM)
            except ProcessLookupError:
                pass
        end = self.clock() + float(wait_s)
        while self.proc.poll() is None and self.clock() < end:
            self._read(0.2)
        if self.proc.poll() is None:
            timeout = True
            self.proc.kill()
            self.proc.wait(timeout=5)
        self._read()
        self._err.close()
        if self.proc.stdout is not None:
            self.proc.stdout.close()
        close = next((ln.get("close") for ln in reversed(self.lines) if isinstance(ln, dict) and "close" in ln), None)
        return {"rc": self.proc.returncode, "close": close, "timeout": timeout}


def child_argv(*, bundle_root, out_dir, map_id, registration_id, python=sys.executable) -> list:
    argv = [python, str(REPO / "tools" / "real_slam_bridge.py"), "--bundle-root", str(bundle_root),
            "--out", str(out_dir), "--timeout-s", "60", "--expect-map-id", str(map_id)]
    if registration_id is not None:
        argv += ["--expect-registration-id", str(registration_id)]
    return argv


def connect_unix(path, timeout_s: float = 5.0):
    """The bridge's stream socket (``real_run``'s connect: at most ``timeout_s``); ``RealSlamLink`` makes it
    non-blocking."""
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        sock.settimeout(max(0.001, float(timeout_s)))
        sock.connect(str(path))
    except OSError:
        sock.close()
        raise
    return sock


class SdkFeed:
    """The SDK adapter's socket (``scan_sdk.sock``) bound here: ``poll`` -> the accepted scans as ``SlamScanIn``
    (``slam_real_scan.from_feed`` with ``lidar.yaml``'s timing and mount); ``close`` in a ``finally``."""

    def __init__(self, path, lidar_cfg) -> None:
        from forklift_core.sensors.scan_feed import ScanFeed, bind_socket

        self.sock = bind_socket(path)
        self.feed = ScanFeed(sock=self.sock)
        self.cfg = lidar_cfg
        self.diagnostic = 0

    def poll(self) -> list:
        from forklift_core.localization.slam_real_scan import from_feed

        out = []
        for scan in self.feed.poll():
            s, _why = from_feed(scan, self.cfg)
            if s is not None:
                out.append(s)
                self.diagnostic += 0 if s.measured else 1
        return out

    def close(self) -> None:
        self.sock.close()


class LiveSlam:
    """The SLAM thread (plan f-2). ``step(now_ns)`` is one pass -- the cycle's items into its own odometry, the child,
    the start check, the scans and the replies -- and the thread runs it every ``period_s`` at nice 10. ``status`` and
    ``published`` (``(place, received_ns, restarts)``: map <- permit odometry) are replaced whole, never mutated, so the
    control cycle and the media worker read them without a lock. Nothing here raises into the console."""

    def __init__(self, *, inputs: SlamInputs, media, steps, start_ns: int, launch, connect, feed_open,
                 rear_offset_m: float | None = None, lidar_mount=None, base_from_laser=None, record=None,
                 clock=time.monotonic_ns, still_s: float = 1.0) -> None:
        """``rear_offset_m`` None: the loaded site's (``media.rear_offset_m``, the loader child's chassis read -- never
        on the console's start path), taken at the launch; ``lidar_mount`` (``lidar.yaml``'s, rear-axle frame) gives
        the hello's ``base_from_laser`` with it there unless one is given."""
        self.inputs, self.media, self.steps = inputs, media, steps
        self.rear_offset_m = None if rear_offset_m is None else float(rear_offset_m)
        self.lidar_mount, self.start_ns = lidar_mount, int(start_ns)
        self._launch, self._connect, self._feed_open = launch, connect, feed_open
        self.base_from_laser, self.record, self.clock = base_from_laser, record, clock
        self.status: dict = {"state": "starting", "why": None}
        self.published: tuple | None = None
        self.history: collections.deque = collections.deque(maxlen=256)
        self.still = StillWatch(still_s)
        self.gen = 0  # its own odometry generation: raised at every entry that is not continuous
        self.boot = None
        self.newest = None  # (host_ns, slam rear, permit rear, permit restarts) of the newest STATE
        self.replies = 0
        self._prev_seq = None
        self._child = None
        self._bundle = None  # the folder of the map the bridge runs on, as its ready line says
        self._sock = None
        self._feed = None
        self.source = None
        self._snap = None  # (boot, gen, slam rear) fixed with the hello
        self._moved = False
        self._restarts = None  # the permit's restarts the hello was placed under
        self._stop = threading.Event()
        self._thread = None
        self.closed: dict | None = None

    # ------------------------------------------------------------------ status
    def _set(self, state: str, why: str | None = None) -> None:
        if self.status.get("state") == "off":
            return  # off is the session's last word
        new = {"state": state, "why": why}
        if new != self.status:
            self.status = new
            self._row({"t": "slam_pose", **new, "host_ns": int(self.clock())})

    def _row(self, row: dict) -> None:
        if self.record is not None:
            try:
                self.record(row)
            except Exception:  # noqa: BLE001 -- a record row never ends the SLAM path
                pass

    def off(self, why: str) -> None:
        self._set("off", why)
        self.published = None

    # ------------------------------------------------------------------ one pass
    def step(self, now_ns: int) -> None:
        if self.status["state"] == "off":
            return
        try:
            self._step(int(now_ns))
        except Exception as exc:  # noqa: BLE001 -- SlamSourceFatal and anything else: SLAM off, teleop goes on
            self._row({"t": "slam_error", "error": f"{type(exc).__name__}: {exc}"[:500]})
            self.off("source_fatal" if type(exc).__name__ == "SlamSourceFatal" else "internal")

    def _step(self, now: int) -> None:
        self._take_inputs()
        if self.status["state"] == "off":
            return
        if self._child is None:
            site = getattr(self.media, "site", None)
            if site is None:
                return  # (c)'s map not loaded yet
            if self.rear_offset_m is None:
                offset = float(self.media.rear_offset_m)
                if not math.isfinite(offset):
                    raise ValueError(f"the site's rear offset {offset!r} is not finite")
                self.rear_offset_m = offset
            if self.base_from_laser is None and self.lidar_mount is not None:
                from forklift_core.localization.slam_real_scan import base_from_laser

                self.base_from_laser = base_from_laser(self.lidar_mount, self.rear_offset_m)
            self._child = self._launch(site)
            self._set("starting")
        if self._sock is None:
            ready = self._child.poll_ready()
            if ready is None:
                return
            self._row({"t": "slam_bridge_ready", **{k: ready.get(k) for k in (
                "ok", "reason", "detail", "socket", "map_id", "registration_id", "container", "warnings")}})
            if not ready.get("ok"):
                reason = str(ready.get("reason") or "")
                return self.off("site_changed" if reason.endswith(":site_changed") else f"launch:{reason}")
            self._bundle = ready.get("bundle")
            try:
                self._sock = self._connect(ready["socket"])
            except OSError as exc:
                self._row({"t": "slam_error", "error": f"connect: {exc}"[:500]})
                return self.off("bridge_connect")
            try:
                self._feed = self._feed_open()
            except OSError as exc:
                self._row({"t": "slam_error", "error": f"sdk socket: {exc}"[:500]})
                return self.off("no_sdk_socket")
        if self.source is None:
            self._maybe_start(now)
            if self.source is None:
                return
        for s in self._feed.poll():
            self.source.offer(s)
        handed = self.source.replies(now)
        t = self.source.target
        if self._snap is not None and t is not None and t["kind"] == "start" and t["state"] == "ready":
            self._take_inputs()  # every STATE in before the start is judged (plan review r2 P2-1)
            if self.status["state"] == "off":
                return
            if self.newest is None or self.clock() - self.newest[0] > NEWEST_STATE_S * 1e9:
                return self.off("no_state_at_ready")
        if self._snap is not None and t is not None and t["kind"] == "start":
            if t["state"] == "not_localized":
                return self.off("start_not_localized")
            if t["state"] == "ready":
                if self._moved:
                    return self.off("moved_during_start")
                self._snap = None  # the start is judged: from here a break ends the session (f.3)
                self.inputs.broken = False  # every break before it is drained and judged (the queue read at ready)
        processed = [it[0] for it in handed if it[0].status == "processed"]
        if processed:
            self._take_inputs()  # a break that came in while the replies were read ends it before any place goes out
            if self.status["state"] == "off":
                return
        if processed and self.newest is not None:
            r = processed[-1]
            _, slam_rear, permit_rear, restarts = self.newest
            if permit_rear is not None:
                self.published = (slam_place(r.map_from_odom, slam_rear, permit_rear), now, restarts)
                self.replies += len(processed)
                self._set("localized")
        if self.status["state"] == "localized" and (self.published is None
                                                     or now - self.published[1] > FRESH_S * 1e9):
            self._set("lost", "stale")
        elif self.status["state"] == "lost" and self.published is not None \
                and now - self.published[1] <= FRESH_S * 1e9:
            self._set("localized")

    def _take_inputs(self) -> None:
        items = self.inputs.take()
        if not items:
            return
        gap = SlamInputs.gap(self._prev_seq, items)
        self._prev_seq = items[-1].seq
        started = self.source is not None
        if gap and started:
            return self.off("input_break")
        for it in items:
            if it.kind == "break":
                if started:
                    return self.off("input_break")
                self.still = StillWatch(self.still.window_s)
                continue
            self._on_state(it, started)
            if self.status["state"] == "off":
                return

    def _on_state(self, it: Item, started: bool) -> None:
        sample = it.sample
        step, continuous, _event = self.steps.advance(sample, it.conn)
        hi_s = (int(sample.host_ns) - self.start_ns) / 1e9
        entry = self.steps.entry(sample.state, step, hi_s, it.delay_b, continuous)
        if not entry[3]:
            self.gen += 1
        self.boot = int(sample.state.boot_id)
        self.history.append(entry)
        rear = tuple(float(v) for v in entry[2])
        self.newest = (int(sample.host_ns), rear, it.permit_rear, it.restarts)
        self.still.add(hi_s, rear, bool(entry[3]))
        if self.source is not None:
            self.source.odom_step(entry)
        if self._snap is not None:  # the start check in progress: f-2 judges it itself (plan review r1 P2-2)
            boot, gen, pose = self._snap
            if self.boot != boot or self.gen != gen or not entry[3] or self._past(rear, pose):
                self._moved = True
        if started and (not entry[3] or it.restarts != self._restarts):
            self.off("input_break")

    def _past(self, rear, pose) -> bool:
        from forklift_core.live.real_slam_source import SEED_STILL_M, SEED_STILL_RAD

        dyaw = abs(math.atan2(math.sin(rear[2] - pose[2]), math.cos(rear[2] - pose[2])))
        return math.hypot(rear[0] - pose[0], rear[1] - pose[1]) > SEED_STILL_M or dyaw > SEED_STILL_RAD

    def _maybe_start(self, now: int) -> None:
        """The hello once (c)'s placement holds for the newest STATE and the truck has stood still for the window."""
        view = getattr(self.media, "view", None)
        if self.newest is None or view is None or view[1] != "start_odometry" or view[3] is None:
            self._set("starting", "waiting_for_placement")
            return
        host_ns, rear, permit_rear, restarts = self.newest
        if permit_rear is None or restarts != view[4] or now - host_ns > NEWEST_STATE_S * 1e9 \
                or not self.still.still():
            self._set("starting", "hold_still")
            return
        from forklift_core.live.real_site import map_laser
        from forklift_core.live.real_slam_source import RealSlamLink, RealSlamSource
        from forklift_core.localization.start_reloc import base_from_rear

        site = self.media.site
        hello = hello_pose(view[3], permit_rear, self.rear_offset_m)
        self._snap, self._restarts = (self.boot, self.gen, rear), restarts
        self.source = RealSlamSource(
            RealSlamLink(self._sock), mode="operating", map_id=site.map_id, start_ns=self.start_ns, start_pose=hello,
            odom_history=lambda: self.history,
            odom_base=lambda: base_from_rear(self.newest[1], self.rear_offset_m),
            odom_gen=lambda: self.gen, boot=lambda: self.boot, rear_offset_m=self.rear_offset_m, session_epoch=0,
            base_from_laser=self.base_from_laser, map_laser=map_laser(self._bundle))
        self._row({"t": "slam_hello", "start_pose": list(hello), "permit_rear": list(permit_rear),
                   "slam_rear": list(rear)})
        self._set("localizing")

    # ------------------------------------------------------------------ the thread
    def start(self, period_s: float = 0.02) -> None:
        def loop() -> None:
            try:
                os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 10)  # this thread only (Linux)
            except (OSError, AttributeError):
                pass
            try:
                while not self._stop.wait(period_s):
                    self.step(self.clock())
            finally:
                self._close()

        self._thread = threading.Thread(target=loop, name="teleop-live-slam", daemon=True)
        self._thread.start()

    def stop(self, join_s: float = CHILD_START_CLOSE_S + 10.0) -> dict | None:
        """After the DISARM: the sockets close, then the child (its container) -- all in the thread's ``finally``."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=join_s)
        else:
            self._close()
        return self.closed

    def _close(self) -> None:
        for what in (self._sock, self._feed):
            if what is not None:
                try:
                    what.close()
                except Exception:  # noqa: BLE001 -- every close is tried
                    pass
        res = None
        if self._child is not None:
            try:
                res = self._child.close()
            except Exception as exc:  # noqa: BLE001
                res = {"error": f"{type(exc).__name__}: {exc}"}
        self.closed = {"replies": self.replies, "status": dict(self.status), "child": res}
        self._row({"t": "slam_close", **self.closed})


__all__ = ["STATES", "WHY", "ChildBridge", "Item", "LiveSlam", "SdkFeed", "SlamInputs", "StillWatch", "child_argv",
           "connect_unix", "hello_pose", "slam_place", "start_status"]
