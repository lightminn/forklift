#!/usr/bin/env python3
"""The console hub: one console port, the mode chosen on it (docs/plans/2026-12-10-console-hub.md, PR-1b).

The hub owns the console's port (127.0.0.1:8765) and runs one backend at a time as its child: the teleop console, the
bench console or (PR-3) the operating autonomy console. Each child is started from its own start script with two extra
settings, ``CONSOLE_HUB_PORT`` (the loopback port it serves on, 8770) and ``CONSOLE_HUB_ARGS`` (``--handover-gate
--hub-fd N``: the shared hand-over gate of PR-1a and the pipe its closing verdict goes to).

- **Proxy.** Every page request and WebSocket (control, media, any path, binary frames) goes to the active child. A
  browser's Origin must be the hub's own (``http://<host>:<port>`` for the allowed hosts); upstream it is replaced by
  the child's own loopback origin, so the children keep their checks. A media relay to a slow browser keeps a few
  frames and drops the oldest (the children's latest-only rule continued past the hop).
- **Mode switch** (one press, no dialog -- bench rule). The child gets SIGTERM (its own close DISARMs and releases the
  board) and the hub waits for it and its process group, up to the mode's stop limit, then SIGKILL. Then the device's
  executor lock must be free (read from ``/proc/locks``, the device never opened here). Then the new child starts. The
  closing child's verdict line (``hub_close``) tells whether its stop was confirmed; an unconfirmed one is shown and the
  next child starts anyway, behind its own hand-over gate (lead decision 2026-12-10).
- **A failed switch** (the board still held, the new child exiting before it listens, or not listening within its
  start limit) is shown with its step, the child's last lines and exit code, and the holder of the board if it is not
  the hub's; "revert" starts the previous mode through the same hand-over.
- **A child that ends by itself.** teleop and bench start again after 3 s, at most 10 times in 120 s (as their units
  did); operating never (an operating run's end is its result).
- **A child that is stuck** (teleop: its loop has not turned for 3 s though its page answers). Shown at once
  (``child.stuck``); 2 s later its main thread's stack goes to the log (SIGUSR1), it is ended (SIGTERM, 3 s, SIGKILL) and the
  same mode starts again behind its hand-over gate, inside the same restart limit. A mode switch asked meanwhile ends
  it as fast.
- ``GET /hub/status`` answers the hub's state as JSON. The WebSocket ``/hub/api`` pushes it on every change and takes
  ``{"t":"mode","to":...,"epoch":N,"client_id":...}`` and ``{"t":"revert","epoch":N,...}``. A switch needs the current
  epoch (an older one is refused) and the lease holder's client id, or no lease held (Codex plan r1 P2-4). The mode
  request goes over a WebSocket rather than a POST: the hub's HTTP side (websockets) takes GET only, and a WebSocket
  handshake always carries the Origin the check needs.
- **Maps** (``--survey-root``; hub_maps.py). The state's ``survey.maps`` lists every map there is to drive on (folder,
  build, report hash, title, picture), ``GET /hub/map/<map id>.png`` is its picture, ``{"t":"drive_map",...}`` takes any of
  them and ``{"t":"map_title","folder","title"}`` names one. ``survey.platforms`` holds what was drawn on each (by map id), changed by
  ``{"t":"platform_put","map_id","platform":{id, pose, surface_m, depth_m, width_m}}`` and ``{"t":"platform_del","map_id","id"}``. ``{"t":"platform_measure"}`` answers with ``got``, the platform
  before the standing truck as the round's camera sees it (hub_round.py ``measure``). ``{"t":"platform_scan","map_id","id","at":[x,y]}`` drives round the one touched
  there and keeps what it saw as ``id`` (docs/plans/2026-12-30-platform-scan.md); ``round_stop`` ends it. A survey started with ``finish`` is built once its record ends.
- **Flashing** (``--state-dir``; plan 7, ③a-2). ``GET /hub/firmware`` lists the images under ``--firmware-root`` with
  what would refuse a flash; ``{"t":"flash","label","sha256",...}`` stops the console and waits for the board in ROM DFU
  (BOOT0 held at power-on, which restarts the Jetson and the hub too); ``flash_retry`` / ``flash_cancel`` take the job
  id. While a job is open no console runs and the boot mode is not started. ``--register-board`` /
  ``--replace-board`` / ``--end-maintenance`` are CLIs for the Jetson with the service stopped. Without
  ``--state-dir`` none of this exists and the hub is as before.
"""

from __future__ import annotations

import argparse
import asyncio
import collections
import contextlib
import fcntl
import json
import os
import shutil
import signal
import socket
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "src"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import websockets  # noqa: E402
from websockets.asyncio.client import connect  # noqa: E402
from websockets.asyncio.server import ServerConnection, serve  # noqa: E402
from websockets.datastructures import Headers  # noqa: E402
from websockets.exceptions import ConnectionClosed, InvalidStatus  # noqa: E402
from websockets.http11 import Request, Response  # noqa: E402

from console import wire  # noqa: E402
from forklift_core.live import firmware_flash as ff  # noqa: E402
from forklift_core.live import flash_state as fs  # noqa: E402
from forklift_core.live import site_platforms  # noqa: E402
from forklift_core.live.executor_lock import path_holder  # noqa: E402
from forklift_core.live.handover_gate import (  # noqa: E402
    read_close_verdict,
    read_end_reason,
)

sys.path.insert(0, str(REPO / "tools"))
import hub_maps  # noqa: E402
import hub_round  # noqa: E402
import hub_survey  # noqa: E402

MODES = ("teleop", "bench", "operating")
# per-mode stop limits (Codex plan r1 P2-3): teleop's SLAM bridge child and its container (its unit's 90 s), bench's
# 15 s, operating's SLAM budget
STOP_LIMIT_S = {"teleop": 90.0, "bench": 15.0, "operating": 90.0}  # operating: its closing, then the bridge's 40 s
START_LIMIT_S = 60.0  # listening within this, or the switch is reported failed (the child is left running)
LOCK_WAIT_S = 10.0  # after the child's group ended, the board's lock must be free within this
RESTART_DELAY_S, RESTART_BURST, RESTART_WINDOW_S = 3.0, 10, 120.0  # as the units: RestartSec, StartLimit*
RESTARTS = ("teleop", "bench")  # operating never starts again by itself
# a console whose main loop stopped turning while its page still answers (2026-12-22: the truck's teleop console waited
# on its own lock; no STOP, no disarm and no SIGTERM reached it). Its server answers GET /api/v1/alive with the loop's
# age; the longest gap in 80 000 cycles of that day's records was 47 ms
ALIVE_PATH = "/api/v1/alive"
STUCK_POLL_S, STUCK_AGE_S = 1.0, 3.0
STUCK_SILENT_S = 5.0  # a server that answered before and says nothing for this long is stuck too
STUCK_KILL_S = 2.0  # stuck this long after it was seen: ended and started again
STUCK_STOP_S = 3.0  # a stuck console's time to answer SIGTERM, in place of the mode's stop limit
TAIL_LINES = 30
MEDIA_KEEP = 4  # frames a media relay holds for a slow browser; older ones are dropped
FINISH_POLL_S = 1.0  # how often a survey begun with ``finish`` is looked at for its end
OK_WAIT_S = 180.0  # for the .ok once the last row is written (a long record is hashed whole first); past it: no clean end
HUB_STATUS, HUB_API = "/hub/status", "/hub/api"
UPSTREAM_MAX = 1 << 24
# proxy= exists from websockets 15 (it reads the environment's proxy then); the repository allows 13 and 14, which never
# use a proxy (Codex PR-1b r1 P2-8)
NO_PROXY = {"proxy": None} if int(websockets.version.version.split(".")[0]) >= 15 else {}
HTTP_TIMEOUT_S = 5.0
HUB_FIRMWARE = "/hub/firmware"
BOOT0_PROMPT = "BOOT0 를 누른 채 전원을 껐다 켜세요 (Jetson 도 다시 켜집니다). 켜진 뒤 BOOT0 를 떼세요"


def lift_max_m(puts=False) -> float | None:
    """The highest platform a pallet is picked up from (pallet_go.py goto's own rule), or, ``puts``, put down on; None: the
    lift was not measured."""
    from forklift_core.plant.lift_timed import load_lift_timed
    from forklift_core.plant.put_down import put_limit_m

    try:
        t = load_lift_timed(REPO / "config" / "real" / "lift_timed.yaml")
    except (OSError, ValueError):
        return None
    return None if t is None else round(put_limit_m(t) if puts else t.raise_limit_m - 0.02, 3)


LIFT_MAX_M, PUT_MAX_M = lift_max_m(), lift_max_m(puts=True)


@dataclass
class FlashConfig:
    """Where the hub keeps its flash job and finds images, and the system it reads (tests point these elsewhere)."""
    state_dir: Path
    firmware_root: Path
    installed_rule: Path = Path("/etc/udev/rules.d/99-forklift-dfu.rules")
    repo_rule: Path = REPO / "deploy" / "udev" / "99-forklift-dfu.rules"
    sys_root: Path = Path("/sys")
    dev_root: Path = Path("/dev")
    dfu_util: str | None = field(default_factory=lambda: shutil.which("dfu-util"))
    groups: object = ff.process_groups
    run: object = ff.run_process
    poll_s: float = 0.5
    app_wait_s: float = 30.0


def log(msg: str) -> None:
    print(f"{time.strftime('%F %T')} console_hub: {msg}", flush=True)


class Child:
    def __init__(self, mode: str, proc, fd_r: int, port: int) -> None:
        self.mode, self.proc, self.fd_r, self.port = mode, proc, fd_r, port
        self.pid = proc.pid
        self.since = time.time()
        self.listening = False
        self.stopping = False
        self.tail: collections.deque[str] = collections.deque(maxlen=TAIL_LINES)
        self.code: int | None = None
        self.verdict_text = ""
        self.stuck: dict | None = None  # {"since", "age_s", "why"} while its main loop does not turn
        self.stacks = False  # it writes its main thread's stack on SIGUSR1
        self.board: dict | None = None  # the last board state its loop took in, by its own word
        self.survey_folder: str | None = None  # the folder a survey child records into (its start line; PR-E)

    def read_verdict(self) -> dict | None:
        """Whatever the child wrote on its hub fd, its last ``hub_close`` line."""
        chunks = []
        with contextlib.suppress(OSError):
            while True:
                b = os.read(self.fd_r, 65536)
                if not b:
                    break
                chunks.append(b)
        self.verdict_text += b"".join(chunks).decode(errors="replace")
        return read_close_verdict(self.verdict_text)

    def end_why(self) -> list[str] | None:
        """Why the child ended, in its own words (its ``hub_end`` line: the operating run's refusal list), or None."""
        if self.fd_r >= 0:
            self.read_verdict()
        return read_end_reason(self.verdict_text)

    def close_fd(self) -> None:
        with contextlib.suppress(OSError):
            os.close(self.fd_r)
        self.fd_r = -1


async def exited(proc, timeout_s: float | None = None) -> bool:
    """True once the process has exited. Not ``proc.wait()``: asyncio's wait returns only after every pipe of the
    process closed, and a grandchild that outlives it (the teleop SLAM bridge) keeps its stdout open."""
    end = None if timeout_s is None else time.monotonic() + timeout_s
    while proc.returncode is None:
        if end is not None and time.monotonic() >= end:
            return False
        await asyncio.sleep(0.05)
    return True


async def finish(proc) -> None:
    """Once the group is gone its pipes close: let asyncio finish the process (its transport closed, no leak)."""
    with contextlib.suppress(asyncio.TimeoutError, ProcessLookupError):
        await asyncio.wait_for(proc.wait(), 2.0)


def listener_in_group(port: int, pgid: int) -> bool | None:
    """Whether a process of the group ``pgid`` holds the listening TCP socket on ``port`` (/proc/net/tcp{,6} inodes
    against the group's fds); None when /proc cannot be read. Another process that took the port while the child
    waited for the board must not pass for the child (Codex PR-1b r2 P2-5)."""
    inodes = set()
    read = 0
    for name in ("/proc/net/tcp", "/proc/net/tcp6"):  # tcp6 is absent on a kernel without IPv6 (Codex r3 P2-3)
        try:
            with open(name, encoding="ascii") as f:
                next(f, None)
                for line in f:
                    parts = line.split()
                    if len(parts) > 9 and parts[3] == "0A" and int(parts[1].rsplit(":", 1)[1], 16) == port:
                        inodes.add(parts[9])
            read += 1
        except (OSError, ValueError):
            continue
    if not read:
        return None
    if not inodes:
        return False
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            if os.getpgid(int(pid)) != pgid:
                continue
            for fd in os.listdir(f"/proc/{pid}/fd"):
                link = os.readlink(f"/proc/{pid}/fd/{fd}")
                if link.startswith("socket:[") and link[8:-1] in inodes:
                    return True
        except OSError:
            continue
    return False


def group_alive(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


class Hub:
    def __init__(self, runners: dict[str, list[str]], *, device: str, child_port: int, web_root: Path | None,
                 origins: frozenset, default_mode: str = "off", env: dict | None = None,
                 stop_limits: dict | None = None, start_limit_s: float = START_LIMIT_S,
                 lock_wait_s: float = LOCK_WAIT_S, restart_delay_s: float = RESTART_DELAY_S,
                 flash: FlashConfig | None = None, surveys: hub_survey.SurveyConfig | None = None,
                 read_bundle=None, stuck_poll_s: float = STUCK_POLL_S, rounds: hub_round.RoundConfig | None = None) -> None:
        self.stuck_poll_s = stuck_poll_s
        self.finish_poll_s = FINISH_POLL_S
        self.runners = {m: list(a) for m, a in runners.items() if a}
        self.device, self.child_port, self.web_root, self.origins = device, child_port, web_root, origins
        self.default_mode = default_mode
        self.env = dict(os.environ if env is None else env)
        self.stop_limits = dict(STOP_LIMIT_S, **(stop_limits or {}))
        self.start_limit_s, self.lock_wait_s, self.restart_delay_s = start_limit_s, lock_wait_s, restart_delay_s
        self.mode = "off"  # the mode asked for (what runs, or what failed to)
        self.previous_mode: str | None = None
        self.narrow_aisle = False  # the operating run's --narrow-aisle, as the page last asked for it
        self.move_by = "round"  # what moves a pallet marked on the page: a new hub begins with the round again
        self.child: Child | None = None
        self.epoch = 0
        self.switching: dict | None = None
        self.failed: dict | None = None
        self.last_exit: dict | None = None
        self.last_stop: dict | None = None
        self.stuck_restart: dict | None = None  # the last forced restart of a stuck console, until a mode is chosen
        self.lease_holder: str | None = None
        # each page's lease id, from the backend's ack on that page's own connection (keyed by its hello's client id)
        self.lease_ids: dict[str, str] = {}
        self._controls: set = set()  # the open control relays
        self._started: list = []  # every child process, for the pipes closed at shutdown
        self._open_pages: collections.Counter = collections.Counter()  # client id -> its open control relays
        self.restarts: collections.deque[float] = collections.deque()
        self._lock = asyncio.Lock()
        self._api: set = set()
        self._relays: set = set()
        self._tasks: set = set()
        self._closing = False
        self.flash_cfg = flash
        self.store = fs.Store(flash.state_dir) if flash is not None else None
        self.job: fs.Job | None = None
        self.dfu_seen: dict | None = None  # ROM DFU devices the watcher sees that it does not write (shown)
        self._flash_task: asyncio.Task | None = None
        # drive to a spot PR-E (hub_survey.py): the teleop variant running (survey / drive / none), the one before it,
        # the child's extra arguments, and the background build
        self.survey_cfg = surveys
        self.builder = hub_survey.Builder(surveys, self.changed, read_bundle) if surveys is not None else None
        self.maps: hub_maps.Maps | None = None  # every map there is to drive on, with its name and picture
        if surveys is not None:
            self.maps = hub_maps.Maps(surveys.bundle_root, hub_survey.FOLDER, self.builder.read_bundle, self.changed)
            self.builder.on_end = lambda: self._spawn(self.maps.refresh())
        self.variant: dict | None = None
        self.previous_variant: dict | None = None
        self.teleop_args: list = []
        self._platform_lock = asyncio.Lock()
        self._platforms: dict = {}  # map id -> (its file as it was read, the platforms)
        self.round = hub_round.Round(rounds, self.changed, log) if rounds is not None else None  # the pallet round

    # --- status ------------------------------------------------------------------------------------------------------
    def status(self) -> dict:
        c = self.child
        return {
            "t": "hub_status", "mode": self.mode, "default_mode": self.default_mode, "epoch": self.epoch,
            "modes": [m for m in MODES if m in self.runners], "previous_mode": self.previous_mode,
            "child": None if c is None else {"mode": c.mode, "pid": c.pid, "port": c.port, "since": c.since,
                                             "listening": c.listening, "stopping": c.stopping, "stuck": c.stuck},
            "switching": self.switching, "failed": self.failed, "last_exit": self.last_exit,
            "last_stop": self.last_stop, "stuck_restart": self.stuck_restart, "lease_holder": self.lease_holder,
            "flash": None if self.store is None else {"job": None if self.job is None else self.job.public(),
                                                      "dfu_seen": self.dfu_seen},
            "teleop_variant": self.variant, "previous_variant": self.previous_variant,
            "survey": self._survey_status(), "round": None if self.round is None else self.round.status(),
            "move_by": self.move_by, "narrow_aisle": self.narrow_aisle,
        }

    def _survey_status(self) -> dict | None:
        cfg = self.survey_cfg
        if cfg is None:
            return None
        problem = hub_survey.drive_map_problem(cfg, cached=True)
        st = {"problem": cfg.survey_problem(), "site": cfg.site(),
              "drive_map": {"ready": problem is None, "problem": problem, **hub_survey.drive_map_names(cfg)},
              "registered": hub_survey.registered(cfg), "maps": self.maps.status(), **self.builder.status()}
        st["platforms"] = {m: self.platforms_of(m) for m in self._map_ids()}
        st["lift_max_m"], st["put_max_m"] = LIFT_MAX_M, PUT_MAX_M
        if st["build"] is not None:
            st["build"]["title"] = self.maps.title(st["build"]["folder"])
        return st

    def _spawn(self, coro) -> None:
        t = asyncio.get_running_loop().create_task(coro)
        self._tasks.add(t)
        t.add_done_callback(self._tasks.discard)

    def changed(self) -> None:
        msg = json.dumps(self.status(), separators=(",", ":"))
        for ws in list(self._api):
            self._spawn(self._send_quiet(ws, msg))

    @staticmethod
    async def _send_quiet(ws, msg) -> None:
        with contextlib.suppress(Exception):
            await asyncio.wait_for(ws.send(msg), 2.0)

    # --- children ----------------------------------------------------------------------------------------------------
    async def _start_child(self, mode: str) -> Child:
        r, w = os.pipe()
        os.set_blocking(r, False)
        env = dict(self.env, CONSOLE_HUB_PORT=str(self.child_port), CONSOLE_HUB_DEVICE=self.device,
                   CONSOLE_HUB_ARGS=f"--handover-gate --hub-fd {w}", PYTHONUNBUFFERED="1")
        if mode == "operating" and self.narrow_aisle:
            env["CONSOLE_HUB_ARGS"] += " --narrow-aisle on"
        env.pop("CONSOLE_HUB_TELEOP_ARGS", None)
        if mode == "teleop" and self.teleop_args:  # the variant's arguments, one JSON list (PR-E)
            env["CONSOLE_HUB_TELEOP_ARGS"] = json.dumps(self.teleop_args)
        # the page the hub serves comes from the child while it listens: the hub's own web root, absolute and in its
        # own value (the start scripts pass it as one argument, whatever directory they run in), so a bench tools copy
        # synced from an older commit still draws the mode bar (Codex PR-2 r1 P2-5, r2 P2-3)
        if self.web_root is not None:
            env["CONSOLE_HUB_WEB_ROOT"] = str(Path(self.web_root).resolve())
        try:
            proc = await asyncio.create_subprocess_exec(
                *self.runners[mode], stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT, env=env, pass_fds=(w,), start_new_session=True)
        finally:
            os.close(w)
        c = Child(mode, proc, r, self.child_port)
        self._started.append(proc)  # a few per switch or restart over a session
        self.lease_holder = None
        self.lease_ids.clear()
        log(f"{mode} started, pid {c.pid}, port {c.port}")
        self._spawn(self._pump_output(c))
        self._spawn(self._watch(c))
        self._spawn(self._watch_loop(c))
        if mode == "teleop" and (self.variant or {}).get("finish") is True:
            self._spawn(self._finish_loop(c))
        return c

    async def _pump_output(self, c: Child) -> None:
        while True:
            line = await c.proc.stdout.readline()
            if not line:
                return
            text = line.decode(errors="replace").rstrip("\n")
            c.tail.append(text)
            if c.survey_folder is None and text.startswith('{"survey": '):  # teleop_bridge's own start line
                with contextlib.suppress(ValueError, TypeError, AttributeError):
                    c.survey_folder = Path(json.loads(text)["survey"]).parent.name
                    if self.maps is not None:  # none given: one left from a survey opened and never begun goes
                        self.maps.set_title(c.survey_folder, (self.variant or {}).get("title") or "")
            print(f"[{c.mode}] {text}", flush=True)

    async def _listening(self, port: int, c: Child | None = None) -> bool:
        """Any HTTP answer to a GET of the page (a bare connect-and-close would be logged by the backend as a broken
        request), from a socket the child's own process group holds."""
        if await self._http_get(port, "/", timeout_s=1.0) is None:
            return False
        return c is None or listener_in_group(port, c.pid) is not False

    async def _await_listen(self, c: Child) -> str | None:
        """None: listening. Else why not: the child exited first, or the start limit passed."""
        end = time.monotonic() + self.start_limit_s
        while time.monotonic() < end:
            if c.proc.returncode is not None:
                return "exited"
            if self._closing:
                return "closing"
            if await self._listening(c.port, c):
                c.listening = True
                return None
            await asyncio.sleep(0.2)
        return "start_limit"

    async def _late_listen(self, c: Child) -> None:
        """A child past its start limit is left running (its start script may be waiting for the board): once it
        answers, it is the running console and the failure goes (Codex PR-1b r1 P2-3)."""
        while self.child is c and c.proc.returncode is None and not self._closing:
            if await self._listening(c.port, c):
                c.listening = True
                if (self.failed or {}).get("step") == "start" and self.failed.get("mode") == c.mode:
                    self.failed = None
                log(f"{c.mode} listening on {c.port} after its start limit")
                self.changed()
                return
            await asyncio.sleep(1.0)

    async def _reap_group(self, c: Child) -> None:
        """What a child that ended by itself left in its process group (the teleop SLAM bridge holding its lock): SIGTERM,
        the mode's stop limit, then SIGKILL (Codex PR-1b r1 P2-2)."""
        if not group_alive(c.pid):
            return
        log(f"{c.mode} ended but its process group lives: SIGTERM to the group")
        with contextlib.suppress(ProcessLookupError, PermissionError):
            os.killpg(c.pid, signal.SIGTERM)
        end = time.monotonic() + self.stop_limits.get(c.mode, 15.0)
        while group_alive(c.pid) and time.monotonic() < end:
            await asyncio.sleep(0.1)
        if group_alive(c.pid):
            log(f"{c.mode}'s process group outlived the stop limit: SIGKILL")
            with contextlib.suppress(ProcessLookupError, PermissionError):
                os.killpg(c.pid, signal.SIGKILL)

    def _port_free(self) -> bool:
        with socket.socket() as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)  # as the backends bind (a TIME_WAIT is no holder)
            try:
                s.bind(("127.0.0.1", self.child_port))
            except OSError:
                return False
        return True

    @property
    def lease_id(self) -> str | None:
        """The holder's lease id (None while nobody holds the lease or its ack has not been seen)."""
        return None if self.lease_holder is None else self.lease_ids.get(self.lease_holder)

    async def _watch(self, c: Child) -> None:
        await exited(c.proc)
        code = c.proc.returncode
        c.code = code
        if c.stopping or self._closing:
            return  # the hub's own stop: the switch reads the verdict
        verdict = c.read_verdict()
        why = c.end_why()
        c.close_fd()
        self.last_exit = {"mode": c.mode, "pid": c.pid, "code": code, "tail": list(c.tail)[-8:], "at": time.time(),
                          "verdict": verdict, **({"why": why} if why else {})}
        if c.listening:
            # a console that ran and ended by itself is the last stop too: a later switch keeps its verdict and the
            # warning when it was not confirmed (Codex PR-3 r3 P2-3); one that never listened had no session to stop
            self.last_stop = self._stop_record(c, code, verdict, False)
        log(f"{c.mode} ended by itself, exit {code}")
        # under the switch lock: no switch or service stop starts a console beside what the group still holds (its
        # SLAM bridge's lock; Codex PR-1b r2 P2-2) -- a switch asked meanwhile is "switching"
        async with self._lock:
            if self.child is c:
                self.child = None
                self.lease_holder = None  # its lease ended with it: no page holds the next child
                self.lease_ids.clear()
                self._close_relays(1012, "console ended")
            if group_alive(c.pid):
                self.switching = {"from": c.mode, "to": None, "step": "reaping", "why": "exited"}
                self.changed()
                await self._reap_group(c)
                self.switching = None
            self.changed()
        await finish(c.proc)
        if c.mode in RESTARTS:
            if not self._restart_allowed(c, code):
                return
            await asyncio.sleep(self.restart_delay_s)
            async with self._lock:
                if self.child is None and self.mode == c.mode and not self._closing and self.job is None:
                    await self._bring_up(c.mode, previous=self.previous_mode)

    def _restart_allowed(self, c: Child, code) -> bool:
        """One more start by itself, inside the limit; past it the failure is shown."""
        now = time.monotonic()
        while self.restarts and now - self.restarts[0] > RESTART_WINDOW_S:
            self.restarts.popleft()
        if len(self.restarts) >= RESTART_BURST:
            self.failed = {"step": "restart_limit", "mode": c.mode, "code": code, "tail": list(c.tail)[-8:],
                           "reason": f"{RESTART_BURST} restarts in {int(RESTART_WINDOW_S)} s"}
            self.changed()
            return False
        self.restarts.append(now)
        return True

    async def _watch_loop(self, c: Child) -> None:
        """The child's own word on its main loop, every STUCK_POLL_S. A child that never gives one (bench, operating,
        a loop not started or already closing) is never judged."""
        heard: float | None = None  # when it last said its loop's age
        since: float | None = None
        while self.child in (None, c) and c.proc.returncode is None and not c.stopping and not self._closing:
            await asyncio.sleep(self.stuck_poll_s)
            if not c.listening or c.stopping:
                continue
            r = await self._http_get(c.port, ALIVE_PATH, timeout_s=1.0)
            now = time.monotonic()
            said = None
            if r is not None:
                with contextlib.suppress(ValueError, AttributeError):
                    said = json.loads(r.body)
                    c.stacks, c.board = said.get("stacks") is True, said.get("board")
            age = said.get("loop_age_s") if isinstance(said, dict) else None
            if isinstance(age, (int, float)):
                heard, why = now, "loop"
                stuck = age > STUCK_AGE_S
            elif r is not None:
                heard, stuck, why = None, False, None  # it answers and has no loop to judge
            else:
                stuck, why = heard is not None and now - heard > STUCK_SILENT_S, "silent"
                age = None if heard is None else now - heard
            if c.stopping or self.child is not c:
                continue
            if not stuck:
                if c.stuck is not None:
                    log(f"{c.mode}'s loop turns again")
                    c.stuck, since = None, None
                    self.changed()
                continue
            if c.stuck is None:
                since = now
                log(f"{c.mode} is stuck ({why}, {age:.1f} s): pid {c.pid}")
            c.stuck = {"since": time.time() - float(age), "age_s": round(float(age), 1), "why": why}
            self.changed()
            if c.mode in RESTARTS and now - since >= STUCK_KILL_S and not self._lock.locked():
                await self._replace_stuck(c)
                return

    async def _replace_stuck(self, c: Child) -> None:
        """A stuck console ended by force and the same mode started again; the new one arms nothing by itself."""
        async with self._lock:
            if self.child is not c or c.stuck is None or c.stopping or self._closing or self.job is not None:
                return
            self.switching = {"from": c.mode, "to": c.mode, "step": "stopping", "why": "stuck"}
            self.changed()
            self._close_relays(1012, "console stuck")
            self.last_stop = await self._stop_child(c)
            self.child = None
            self.lease_holder = None
            self.lease_ids.clear()
            # a survey record without its [조사 끝]: said, with its folder -- the page offers the map up to there
            lost = (self.variant or {}).get("kind") == "survey" and not (
                c.survey_folder and self.builder is not None and await self.builder.complete(c.survey_folder))
            self.stuck_restart = {"mode": c.mode, "stopped_at": c.stuck["since"], "at": time.time(), "survey_lost": lost,
                                  "folder": c.survey_folder if lost else None}
            if self._closing or not self._restart_allowed(c, c.proc.returncode):
                self.switching = None
                self.changed()
                return
            await self._bring_up(c.mode, previous=self.previous_mode)

    async def _end_stuck(self, c: Child) -> bool:
        """The stuck child's stacks to the log, then SIGTERM and soon SIGKILL to it alone: what it leaves (the SLAM
        bridge and its container) is then stopped in its own order. True when it had to be killed."""
        log(f"{c.mode} ended by force: pid {c.pid}, its loop stopped at "
            f"{time.strftime('%F %T', time.localtime(c.stuck['since']))} ({c.stuck['why']}), last board state "
            f"{json.dumps(c.board)}")
        if c.stacks and c.proc.returncode is None:
            with contextlib.suppress(ProcessLookupError, PermissionError):
                c.proc.send_signal(signal.SIGUSR1)
            await asyncio.sleep(0.5)  # its lines, through _pump_output
        with contextlib.suppress(ProcessLookupError, PermissionError):
            c.proc.send_signal(signal.SIGTERM)
        if await exited(c.proc, STUCK_STOP_S):
            return False
        with contextlib.suppress(ProcessLookupError, PermissionError):
            c.proc.kill()
        await exited(c.proc, 5.0)
        return True

    async def _stop_child(self, c: Child) -> dict:
        """SIGTERM to the child alone (its close DISARMs and ends its own children), its group waited for up to the
        mode's limit, then SIGKILL to the group. Returns the stop record with the closing verdict."""
        c.stopping = True
        killed = await self._end_stuck(c) if c.stuck is not None else False
        limit = self.stop_limits.get(c.mode, 15.0)
        end = time.monotonic() + limit
        with contextlib.suppress(ProcessLookupError, PermissionError):
            if c.proc.returncode is None:
                c.proc.send_signal(signal.SIGTERM)  # the child alone: its own close ends its children in order
            else:
                os.killpg(c.pid, signal.SIGTERM)  # already gone: what it left (the SLAM bridge) gets its own stop
        await exited(c.proc, max(0.0, end - time.monotonic()))
        while group_alive(c.pid) and time.monotonic() < end:
            await asyncio.sleep(0.1)
        if c.proc.returncode is None or group_alive(c.pid):
            killed = True
            with contextlib.suppress(ProcessLookupError, PermissionError):
                os.killpg(c.pid, signal.SIGKILL)
            await exited(c.proc, 5.0)
        verdict = c.read_verdict()
        c.close_fd()
        await finish(c.proc)
        stop = self._stop_record(c, c.proc.returncode, verdict, killed)
        log(f"{c.mode} stopped: {json.dumps(stop, ensure_ascii=False)}")
        return stop

    @staticmethod
    def _stop_record(c: Child, code, verdict, killed: bool) -> dict:
        stop = {"mode": c.mode, "code": code, "killed": killed, "verdict": verdict,
                "confirmed": bool(verdict and verdict.get("stop") == "confirmed" and not killed)}
        if not stop["confirmed"]:
            why = "멈춘 프로그램을 강제로 끔" if killed and c.stuck is not None else "killed after the stop limit" if killed else (
                "no closing verdict" if verdict is None else f"{verdict.get('reason')}")
            stop["warning"] = f"이전 모드의 정지 확인 없음: {why}"
        return stop

    async def _lock_free(self) -> dict | None:
        """None when the board's executor lock is free (or no device node); else its holder after the wait."""
        end = time.monotonic() + self.lock_wait_s
        while True:
            h = path_holder(self.device)
            if h is None:
                return None
            if time.monotonic() >= end:
                return h
            await asyncio.sleep(0.2)

    async def _bring_up(self, mode: str, *, previous: str | None) -> bool:
        """Lock wait, start, listen (under the switch lock). False: the switch failed, ``self.failed`` says why."""
        self.switching = dict(self.switching or {}, to=mode, step="lock")
        self.changed()
        held = await self._lock_free()
        if self._closing:
            self.switching = None
            return False
        if held is not None:
            self.failed = {"step": "lock", "mode": mode, "holder": held,
                           "reason": f"보드를 다른 프로세스가 잡고 있음: pid {held['pid']} ({held['tool']})"}
            self.switching = None
            self.changed()
            return False
        end = time.monotonic() + self.lock_wait_s
        while not self._port_free() and time.monotonic() < end:
            await asyncio.sleep(0.2)
        if self._closing:
            self.switching = None
            return False
        if not self._port_free():  # another listener would answer the start probe and the relays (Codex r1 P2-4)
            self.failed = {"step": "port", "mode": mode,
                           "reason": f"백엔드 포트 {self.child_port} 을 다른 프로세스가 잡고 있음"}
            self.switching = None
            self.changed()
            return False
        self.switching = dict(self.switching, step="starting")
        self.changed()
        try:
            c = await self._start_child(mode)
        except OSError as exc:
            self.failed = {"step": "start", "mode": mode, "reason": f"시작 못 함: {exc}"}
            self.switching = None
            self.changed()
            return False
        self.child = c
        self.changed()
        why = await self._await_listen(c)
        self.switching = None
        if why is None:
            self.failed = None
            log(f"{mode} listening on {c.port}")
        elif why == "exited":
            await exited(c.proc, 1.0)
            await asyncio.sleep(0.05)  # the last output lines
            said = c.end_why()  # the operating run's refusal list in its own words (PR-3), not its JSON's last line
            self.failed = {"step": "start", "mode": mode, "code": c.proc.returncode, "tail": list(c.tail)[-8:],
                           "reason": (f"{mode} 시작 거부: " + " · ".join(said)) if said else
                                     (f"{mode} 콘솔이 켜지기 전에 종료됨 (exit {c.proc.returncode})"
                                      + (f": {c.tail[-1]}" if c.tail else ""))}
            if said:
                self.failed["why"] = said
        elif why == "start_limit":
            self.failed = {"step": "start", "mode": mode, "pid": c.pid, "tail": list(c.tail)[-8:],
                           "reason": f"{mode} 콘솔이 {int(self.start_limit_s)} s 안에 열리지 않음"
                                     + (f": {c.tail[-1]}" if c.tail else "")}
            self._spawn(self._late_listen(c))
        self.changed()
        if why is None:
            return True
        return False

    async def switch(self, to: str, *, client_id=None, lease_id=None, epoch=None, why: str = "request",
                     teleop=None, narrow_aisle=None, prepare=None) -> tuple[bool, str | None]:
        """``teleop``: the teleop variant (hub_survey.variant_args); ``narrow_aisle``: the operating run's, None the one that runs or none; ``prepare()`` runs under the lock once every
        check passed and before anything changes, its refusal string ending the switch (the drive map's write)."""
        if to not in ("off",) + MODES:
            return False, f"unknown_mode:{to}"
        if to != "off" and to not in self.runners:
            return False, f"mode_not_configured:{to}"
        if teleop is not None and to != "teleop":
            return False, "variant_not_teleop"
        if self.builder is not None and self.builder.busy and why != "survey_build":
            return False, "building"
        if self._maintenance_refusal(why):
            return False, "maintenance"
        if self._lock.locked():
            return False, "switching"
        if epoch is not None and epoch != self.epoch:
            return False, "stale_epoch"
        # a held lease is the holder's to give up: the request carries the lease id the backend gave that page's own
        # connection (never shown to the others), not just a client id anyone can read off /hub/status (Codex r1 P2-6)
        if self.lease_holder is not None and (lease_id is None or lease_id != self.lease_id
                                              or client_id not in (None, self.lease_holder)):
            return False, "lease_held_by_another"
        async with self._lock:
            if self._maintenance_refusal(why):  # a flash began while this waited
                return False, "maintenance"
            if self._closing:  # nothing ends, nothing starts (r1 P2)
                return False, "closing"
            if prepare is not None and (refused := prepare()) is not None:
                return False, refused
            args, refused = hub_survey.variant_args(self.survey_cfg, teleop) if to == "teleop" else ([], None)
            if refused is not None:
                return False, refused
            new_variant = hub_survey.clean_variant(teleop) if to == "teleop" else None
            if self.job is not None:  # done / ended: the page's explicit choice ends the maintenance (plan 7.9)
                self.store.archive()
                self.job, self.dfu_seen = None, None
            self.epoch += 1
            old = self.child
            frm = self.mode
            self.switching = {"from": frm, "to": to, "step": "stopping" if old is not None else "lock", "why": why}
            self.failed, self.stuck_restart = None, None
            self.changed()
            if self.round is not None and self.round.running:
                await self.round.stop()
            if old is not None:
                self._close_relays(1012, "mode switch")
                self.last_stop = await self._stop_child(old)
                if self.child is old:
                    self.child = None
                self.lease_holder = None
                self.lease_ids.clear()  # the stopped child's lease ended with it
            if self.round is not None:
                await self.round.camera_off()
            if self._closing:  # the service stopped meanwhile: nothing new starts (Codex r1 P2-1)
                self.switching = None
                self.changed()
                return False, "closing"
            if frm != "off" and (frm, self.variant) != (to, new_variant):  # a variant counts (Codex E r1 P2-6)
                self.previous_mode, self.previous_variant = frm, self.variant
            self.mode = to
            self.variant, self.teleop_args = new_variant, args
            if to == "operating" and (narrow_aisle is not None or frm != to and why != "revert"):  # started anew it stays what it was
                self.narrow_aisle = narrow_aisle is True
            self.restarts.clear()
            if to == "off":
                self.switching = None
                self.changed()
                return True, None
            ok = await self._bring_up(to, previous=frm)
            return ok, None if ok else (self.failed or {}).get("step")

    async def revert(self, **kw) -> tuple[bool, str | None]:
        if self.previous_mode is None:
            return False, "no_previous_mode"
        variant = self.previous_variant if self.previous_mode == "teleop" else None
        return await self.switch(self.previous_mode, why="revert", teleop=variant, **kw)

    # --- survey -> map -> drive (PR-E, hub_survey.py) ------------------------------------------------------------------
    def _quick_refusal(self, client_id, lease_id, epoch) -> str | None:
        """The switch's own cheap checks, before any file is read (Codex E r2 P1-1)."""
        if self.job is not None and self.job.stage in fs.ACTIVE:
            return "maintenance"
        if self._lock.locked():
            return "switching"
        if epoch is not None and epoch != self.epoch:
            return "stale_epoch"
        return self._lease_refusal(client_id, lease_id)

    def _current_survey(self) -> str | None:
        """The folder the running survey child records into ("" while its start line has not come), None when no
        survey runs (Codex E r3 P1-3: the recorder takes the first free number, not the largest)."""
        v = self.variant if self.mode == "teleop" else None
        if not (v and v.get("kind") == "survey"):
            return None
        c = self.child
        return (c.survey_folder if c is not None else None) or ""

    def _build_refusal(self, folder) -> str | None:
        """``folder_refusal``; the record of a console that got stuck may be built while its successor runs."""
        r = self.stuck_restart
        cut = r is not None and r["survey_lost"] and folder == r.get("folder")
        return self.builder.folder_refusal(folder, None if cut else self._current_survey())

    async def survey_build(self, folder, *, client_id=None, lease_id=None, epoch=None) -> tuple[bool, str | None]:
        """[지도 만들기]: the survey folder checked complete while its console still runs (only the folder the running
        survey records into, or any when no survey runs), the console stopped, the build started in the background
        (one at a time; no switch or flash while it runs). A record nobody writes any more is built though it did not
        end cleanly: the build ends it where it stopped."""
        if self.builder is None:
            return False, "survey_not_configured"
        if (refused := self._quick_refusal(client_id, lease_id, epoch)) is not None:
            return False, refused
        if (refused := self._build_refusal(folder)) is not None:
            return False, refused
        self.builder.reserved = True
        try:
            complete = await self.builder.complete(folder)  # off the event loop: the relays go on meanwhile
            if not complete and folder == self._current_survey() and not await self.builder.closed(folder):
                return False, "survey_not_ended"
            # what ran when the record was read must still run (a restart opens a new folder)
            if (refused := self._build_refusal(folder)) not in (None, "building"):
                return False, refused
            ok, refused = await self.switch("off", client_id=client_id, lease_id=lease_id, epoch=epoch,
                                            why="survey_build")
            if ok and not self._closing:
                self.builder.start(folder)
                return True, None
            return False, refused or "closing"
        finally:
            self.builder.reserved = False

    async def _finish_loop(self, c: Child) -> None:
        """A survey begun with ``finish``: its record once ended is built, with or without a page open. While somebody holds
        the lease the truck is theirs, and the build (it ends the console) waits."""
        ended: float | None = None
        while self.child in (None, c) and c.proc.returncode is None and not c.stopping and not self._closing:
            await asyncio.sleep(self.finish_poll_s)
            folder = c.survey_folder
            if folder is None or not await self.builder.closed(folder):
                continue
            ended = ended or time.monotonic()
            if not self.builder.ok_written(folder) and time.monotonic() - ended < OK_WAIT_S:
                continue  # its last row is there, its .ok (a hash of the whole record) not yet
            if self.lease_holder is not None or self._lock.locked() or self.child is not c or c.stopping:
                continue
            ok, why = await self.survey_build(folder)
            log(f"{folder} ended: {'its map is being built' if ok else f'its map is not built yet ({why})'}")
            if ok:
                return

    async def map_title(self, folder, title) -> tuple[bool, str | None]:
        """A map's name for people; it changes no file of the map."""
        if self.maps is None:
            return False, "survey_not_configured"
        why = self.maps.set_title(folder, title)
        return why is None, why

    # --- the platforms drawn on a map (live/site_platforms.py) ---------------------------------------------------------
    def _map_ids(self) -> list[str]:
        ids = [hub_survey.drive_map_names(self.survey_cfg).get("map_id"), *(e["map_id"] for e in self.maps.entries)]
        return list(dict.fromkeys(m for m in ids if isinstance(m, str)))

    def platforms_of(self, map_id: str) -> list[dict]:
        """As the file has them, read again when it changed: the state is pushed far more often than one is drawn."""
        try:
            st = site_platforms.platforms_path(self.survey_cfg.bundle_root, map_id).stat()
            key = (st.st_ino, st.st_size, st.st_mtime_ns)
        except (OSError, ValueError):
            return []
        if self._platforms.get(map_id, (None,))[0] != key:
            got, warning = site_platforms.read_platforms(self.survey_cfg.bundle_root, map_id)
            if warning is not None:
                log(f"{map_id}: {warning}")
            self._platforms[map_id] = (key, got)
        return self._platforms[map_id][1]

    async def platform_change(self, map_id, *, put=None, remove=None) -> tuple[bool, str | None]:
        """One drawn or changed (``put``), or taken away. Only its shape is judged: where it lies and how high it is is the
        person's word. Nothing of the truck is asked, so it needs no lease."""
        if self.survey_cfg is None:
            return False, "survey_not_configured"
        if map_id not in self._map_ids():
            return False, "no_map"
        root = self.survey_cfg.bundle_root
        change = (site_platforms.remove, remove) if remove is not None else (site_platforms.put, put)
        try:
            async with self._platform_lock:  # one after another, off the loop: a slow disk must not hold a STOP being relayed
                await asyncio.to_thread(change[0], root, map_id, change[1])
        except ValueError as exc:
            return False, f"bad_platform:{exc}"
        except OSError as exc:
            return False, f"platform_not_written:{exc}"
        self.changed()
        return True, None

    async def drive_mode(self, *, folder=None, build=None, report_sha256=None, client_id=None, lease_id=None,
                         epoch=None) -> tuple[bool, str | None]:
        """[이 지도로 이동 모드]: only a drivable build the page showed -- the last one built or one of ``maps`` -- (its
        folder, number and report hash; Codex E r2 P2-8), judged again off the event loop, written as the drive map under
        the switch lock, and the teleop console started on it. [이동 모드] on the drive map already there is a plain mode request with the drive
        variant."""
        if self.builder is None:
            return False, "survey_not_configured"
        b = self.builder
        res = b.result
        if b.busy:
            return False, "building"
        known = self.maps.find(folder, build, report_sha256)
        if known is None:
            if not res or not res.get("drivable") or res.get("build") is None:
                return False, "no_drivable_build"
            if (folder, build, report_sha256) != (res.get("folder"), res.get("build"), res.get("report_sha256")):
                return False, "build_changed"
            known = res
        if (refused := self._quick_refusal(client_id, lease_id, epoch)) is not None:
            return False, refused
        r = await asyncio.to_thread(hub_survey.dmf.judge_build, Path(self.survey_cfg.bundle_root) / folder, build,
                                    b.read_bundle)
        if not r["drivable"] or r["report_sha256"] != report_sha256 or r["map_id"] != known.get("map_id"):
            return False, "build_not_drivable"

        def prepare():
            try:
                hub_survey.dmf.write_drive_map(r, self.survey_cfg.drive_map)
            except OSError as exc:
                return f"drive_map_not_written:{exc}"
            return None
        return await self.switch("teleop", client_id=client_id, lease_id=lease_id, epoch=epoch,
                                 teleop={"kind": "drive"}, prepare=prepare)

    # --- the pallet round (hub_round.py) -----------------------------------------------------------------------------
    async def round_start(self, msg: dict) -> tuple[bool, str | None]:
        """The round begun. No lease is asked for here: the round's scripts wait for it and say whose it is."""
        if (why := self._no_round()) is not None:
            return False, why
        return await self.round.start(msg.get("pallet"), msg.get("drop"), home=msg.get("home"), lift_cm=msg.get("lift_cm"),
                                      **{k: msg.get(k) for k in ("aisle", "beside", "drop_beside")})

    async def round_next(self, msg: dict) -> tuple[bool, str | None]:
        if (why := self._no_round()) is not None:
            return False, why
        return await self.round.next(msg.get("drop"), msg.get("home"))

    async def platform_measure(self) -> tuple[bool, str | None, dict | None]:
        """The platform before the truck, measured by the round's camera, for the page to put on the map. The truck stands and nothing is
        driven: no lease."""
        return (False, why, None) if (why := self._no_round()) is not None else await self.round.measure()

    async def platform_scan(self, msg: dict) -> tuple[bool, str | None]:
        """The platform touched at ``at`` on the map driven on, gone round and measured from all sides. While it goes, what it keeps off
        stands on the map in place of ``id`` (one drawn there already, else a new one); at the end what it saw, or, that being nothing,
        what was there before."""
        if (why := self._no_round()) is not None:
            return False, why
        map_id, one = msg.get("map_id"), msg.get("id")
        if self.survey_cfg is None or map_id not in self._map_ids() or map_id != self.round.map_now():
            return False, "round_other_map"
        root = self.survey_cfg.bundle_root
        if not isinstance(one, str) or not 0 < len(one) <= 60:
            return False, "bad_platform:id"
        ids = site_platforms.scan_ids(one)
        was = [p for p in self.platforms_of(map_id) if p["id"] in ids]

        async def keep(said, last, ended=True):  # ``ended``: by itself
            try:
                part = last and was and not ended and said is not None and any(r[5] for r in said["seen"])  # measured anew and broken off
                items = was if said is None or part or last and not said["seen"] else site_platforms.scanned(one, said, last)
                async with self._platform_lock:
                    await asyncio.to_thread(site_platforms.swap, root, map_id, ids, items)
                return items is not was
            except (OSError, ValueError, LookupError, TypeError) as exc:  # the round goes on: only the map is not the newest
                log(f"platform_scan: {map_id}: {exc}")
                return None
            finally:
                self.changed()
        return await self.round.scan_start(msg.get("at"), keep)

    async def round_stop(self) -> tuple[bool, str | None]:
        return (False, "round_not_configured") if self.round is None else await self.round.stop()

    async def set_move_by(self, by, client_id=None, lease_id=None) -> tuple[bool, str | None]:
        """The pallets marked on the page moved by the round or by the operating run; not changed during a round, nor while
        another page has the operating run's truck (a job of the asking page's own is for that page to see: console/web)."""
        if by not in ("round", "operating") or by == "operating" and by not in self.runners:
            return False, "move_by_unknown"
        if self._lock.locked() or self._closing:
            return False, "switching"
        if self.round is not None and self.round.running or (
                self.mode == "operating" and self._lease_refusal(client_id, lease_id) is not None):
            return False, "move_by_busy"
        if by != self.move_by:
            self.move_by = by
            self.changed()
        return True, None

    def _no_round(self) -> str | None:
        if self.round is None:
            return "round_not_configured"
        if self._lock.locked() or self._closing:
            return "switching"
        if self.mode != "teleop" or (self.variant or {}).get("kind") != "drive":
            return "round_not_drive_mode"
        return None

    def request_close(self) -> None:
        """The service's stop, from the signal handler: a switch under way (the boot one too) starts nothing more."""
        self._closing = True

    async def shutdown(self) -> None:
        self._closing = True
        if self.round is not None:  # while its page's connection still is: it disarms and gives the lease back
            await self.round.close()
        self._close_relays(1001, "hub stopping")
        if self.builder is not None:  # the build's group too (its runner's EXIT trap removes its containers)
            await self.builder.stop()
        t = self._flash_task
        if t is not None and not t.done():  # a dfu-util step is killed; the job's stage on disk says where it was
            t.cancel()
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await t
        async with self._lock:  # a switch under way ends first (it starts nothing once closing), then one stop
            c = self.child
            if c is not None:
                self.last_stop = await self._stop_child(c)
                self.child = None
        for proc in self._started:  # the pipes of every child the hub started, closed with it
            if proc.returncode is not None:
                await finish(proc)
                transport = getattr(proc, "_transport", None)
                if transport is not None:
                    transport.close()

    # --- flashing (plan 7, 7.9) --------------------------------------------------------------------------------------
    def _maintenance_refusal(self, why: str) -> bool:
        """An open job runs no console: refused while it is active, and the boot mode while it is done / ended too."""
        j = self.job
        return j is not None and (j.stage in fs.ACTIVE or why == "boot")

    def _lease_refusal(self, client_id, lease_id) -> str | None:
        if self.lease_holder is not None and (lease_id is None or lease_id != self.lease_id
                                              or client_id not in (None, self.lease_holder)):
            return "lease_held_by_another"
        return None

    def _flash_ready(self) -> str | None:
        cfg = self.flash_cfg
        return ff.udev_ready(cfg.installed_rule, cfg.repo_rule, cfg.groups(), cfg.dfu_util)

    def firmware_info(self) -> dict:
        """``GET /hub/firmware``: the images, the site board and what would refuse a new flash now."""
        if self.store is None:
            return {"t": "hub_firmware", "configured": False}
        cfg = self.flash_cfg
        board, board_problem = fs.site_board(self.store, self.env)
        apps = ff.app_boards(cfg.sys_root, cfg.dev_root)
        return {"t": "hub_firmware", "configured": True,
                "images": [i.public() for i in ff.images(cfg.firmware_root)],
                "ready": self._flash_ready(), "board_problem": board_problem,
                "board": None if board is None else {"serial": board[0], "location": board[1].public()},
                "apps": [{"serial": a.serial, "product": a.product, "location": a.location.public(), "tty": a.tty}
                         for a in apps],
                "entry": self._entry_problem(board, board_problem, apps)}

    def _entry_problem(self, board, board_problem, apps) -> str | None:
        """Why a new flash from the page is refused now (no image checks): a board registered, exactly one app and
        that one the registered board (Codex 3a r2 P1-1)."""
        if (why := self._flash_ready()) is not None:
            return why
        if board is None:
            return board_problem
        if len(apps) != 1:
            return "보드 없음 (앱이 보이지 않음)" if not apps else f"앱 보드가 {len(apps)} 개"
        a = apps[0]
        if (a.serial, a.location) != board:
            return f"보이는 보드가 등록된 보드가 아님 ({a.serial} {a.location.chain})"
        return None

    def _image(self, label: str, sha256: str) -> tuple[ff.Image | None, str | None]:
        for img in ff.images(self.flash_cfg.firmware_root):
            if img.label == label:
                if img.problem is not None:
                    return None, f"flash_refused:{img.problem}"
                if img.sha256 != sha256:
                    return None, "image_changed"
                return img, None
        return None, "image_missing"

    def _save_job(self) -> None:
        self.store.save(self.job)
        self.changed()

    async def flash_start(self, label: str, sha256: str, *, client_id=None, lease_id=None,
                          epoch=None) -> tuple[bool, str | None]:
        if self.store is None:
            return False, "flash_not_configured"
        if self.job is not None and self.job.stage in fs.ACTIVE:
            return False, "maintenance"
        if self.builder is not None and self.builder.busy:  # the build would be cut by the board's restart (PR-E)
            return False, "building"
        if self._lock.locked():
            return False, "switching"
        if epoch is not None and epoch != self.epoch:
            return False, "stale_epoch"
        if (why := self._lease_refusal(client_id, lease_id)) is not None:
            return False, why
        async with self._lock:
            if self.job is not None and self.job.stage in fs.ACTIVE:
                return False, "maintenance"
            if self._closing:
                return False, "closing"
            img, why = self._image(label, sha256)
            if img is None:
                return False, why
            board, board_problem = fs.site_board(self.store, self.env)
            cfg = self.flash_cfg
            if (why := self._entry_problem(board, board_problem, ff.app_boards(cfg.sys_root, cfg.dev_root))):
                return False, f"flash_refused:{why}"
            incoming = self.store.root / ".incoming"
            try:  # pinned before anything changes: a refused pin leaves a done / ended job as it was (r1 P2)
                shutil.rmtree(incoming, ignore_errors=True)
                ff.pin(img, incoming)
            except (ff.FlashError, OSError) as exc:
                shutil.rmtree(incoming, ignore_errors=True)
                return False, f"flash_refused:{exc}"
            job = fs.Job(job_id=fs.new_job_id(), stage="waiting_dfu", label=img.label, identity=img.identity,
                         sha256=img.sha256, size=img.size, serial=board[0], location=board[1].public())
            # the new job replaces a closed one with a state file on disk at every step (r2 P2): a crash now still
            # blocks the boot mode
            try:
                self.store.replace(job, incoming / "fw.bin")
            except Exception as exc:  # the hub follows what is on disk, whichever job that is (r3 P2)
                shutil.rmtree(incoming, ignore_errors=True)
                self.job = self.store.load()
                self.changed()
                return False, f"flash_refused:상태 파일 쓰기 실패: {exc}"
            shutil.rmtree(incoming, ignore_errors=True)
            self.job = job
            if self.round is not None and self.round.running:
                await self.round.stop()
            self.epoch += 1
            frm = self.mode
            if frm != "off":
                self.previous_mode, self.previous_variant = frm, self.variant
            self.mode = "off"
            self.variant, self.teleop_args = None, []
            self.restarts.clear()
            self.failed = None
            old = self.child
            self.switching = {"from": frm, "to": "flash", "step": "stopping" if old else "lock", "why": "flash"}
            self.changed()
            if old is not None:
                self._close_relays(1012, "firmware flash")
                self.last_stop = await self._stop_child(old)
                if self.child is old:
                    self.child = None
            self.lease_holder = None
            self.lease_ids.clear()
            self.switching = dict(self.switching, step="lock")
            self.changed()
            held = await self._lock_free()
            self.switching = None
            if held is not None:
                self.job.stage, self.job.step = "failed", "lock"
                self.job.reason = f"보드를 다른 프로세스가 잡고 있음: pid {held['pid']} ({held['tool']})"
            else:
                self.job.prompt = True  # the console is closed and the board free: BOOT0 now
            self._save_job()
        self._start_flash_watch()
        return True, None

    async def flash_retry(self, job_id: str, label: str, sha256: str, *, client_id=None, lease_id=None,
                          epoch=None) -> tuple[bool, str | None]:
        """A failed job (or a verified one whose app has not come back) again, with any listed image: a new pin and job
        id, the same target, write_started kept. The app need not be there (the board may be half written) -- except
        after another board's app was seen at the place: then the registered board's app must be back first (Codex
        3a-2 r1 P1). The BOOT0 prompt waits for the board's lock to be free (the watcher)."""
        if self.store is None:
            return False, "flash_not_configured"
        if (why := self._lease_refusal(client_id, lease_id)) is not None:
            return False, why
        if self._lock.locked():
            return False, "switching"
        async with self._lock:
            if self._closing:  # nothing changes after the service's stop (r2 P2)
                return False, "closing"
            j = self.job
            if j is None or j.job_id != job_id:
                return False, "stale_job"
            if not (j.stage == "failed" or (j.stage == "verified" and j.reason)):
                return False, f"flash_refused:{j.stage} 단계에서는 다시 시도할 수 없음"
            if (why := self._flash_ready()) is not None:
                return False, f"flash_refused:{why}"
            img, why = self._image(label, sha256)
            if img is None:
                return False, why
            if not j.serial:  # a state file that did not read: the site board is the target
                board, problem = fs.site_board(self.store, self.env)
                if board is None:
                    return False, f"flash_refused:{problem}"
                j.serial, j.location = board[0], board[1].public()
            cfg = self.flash_cfg
            # the job's own UID, never the current registration (r2 P1): another UID at its place refuses and is
            # kept on the job, whatever its stage (r3 P1) ...
            if (why := ff.board_at(j.target, j.serial, sys_root=cfg.sys_root, dev_root=cfg.dev_root)) is not None:
                j.mismatch = why
                if j.stage == "verified":  # ... and decides a verified job before its app wait does
                    j.stage, j.step, j.reason = "failed", "app", why
                self._save_job()
                return False, f"flash_refused:{why}"
            if j.mismatch:  # another board was seen here: the job's board must be back before any BOOT0
                apps = ff.app_boards(cfg.sys_root, cfg.dev_root)
                if not (len(apps) == 1 and apps[0].serial == j.serial and apps[0].location == j.target):
                    return False, f"flash_refused:작업 대상 보드({j.serial})의 앱이 보이지 않음 ({j.mismatch})"
                j.mismatch = None
            try:
                ff.pin(img, self.store.dir)
            except (ff.FlashError, OSError) as exc:
                return False, f"flash_refused:{exc}"
            j.history.append(j.job_id)
            j.job_id, j.stage, j.step, j.reason, j.prompt = fs.new_job_id(), "waiting_dfu", None, None, False
            j.label, j.identity, j.sha256, j.size = img.label, img.identity, img.sha256, img.size
            self.epoch += 1
            self._save_job()
        self._start_flash_watch()
        return True, None

    async def flash_cancel(self, job_id: str, *, client_id=None, lease_id=None, epoch=None) -> tuple[bool, str | None]:
        """Only while nothing was written: the job is archived and the hub stays off."""
        if self.store is None:
            return False, "flash_not_configured"
        if (why := self._lease_refusal(client_id, lease_id)) is not None:
            return False, why
        if self._lock.locked():
            return False, "switching"
        async with self._lock:
            if self._closing:
                return False, "closing"
            j = self.job
            if j is None or j.job_id != job_id:
                return False, "stale_job"
            if j.write_started or j.stage not in ("waiting_dfu", "failed"):
                return False, "write_started"
            j.why = f"cancelled at {j.stage}"
            self.store.save(j)
            self.store.archive()
            self.job, self.dfu_seen = None, None
            self.epoch += 1
            self.changed()
        return True, None

    def resume_flash(self) -> fs.Job | None:
        """At start, before the boot mode: the job on disk, resumed (plan 7.4 restart table)."""
        if self.store is None:
            return None
        j = self.store.load()
        if j is None:
            return None
        self.job = fs.on_restart(j)
        if j.job_id != "corrupt":
            self.store.save(j)
        log(f"flash job {j.job_id} at {j.stage}: no console until it ends")
        self._start_flash_watch()
        return j

    def _start_flash_watch(self) -> None:
        if self._flash_task is None or self._flash_task.done():
            self._flash_task = asyncio.get_running_loop().create_task(self._flash_watch())

    def _set_dfu_seen(self, seen: dict | None) -> None:
        if seen != self.dfu_seen:
            self.dfu_seen = seen
            self.changed()

    async def _flash_watch(self) -> None:
        cfg = self.flash_cfg
        while not self._closing:
            j = self.job
            if j is None or j.stage not in ("waiting_dfu", "verified"):
                return
            if j.stage == "verified":
                why = await ff.app_back(j.target, j.serial, j.identity, wait_s=cfg.app_wait_s, poll_s=cfg.poll_s,
                                        sys_root=cfg.sys_root, dev_root=cfg.dev_root)
                async with self._lock:  # a retry or the escape meanwhile wins
                    if self.job is j and j.stage == "verified":
                        self._flash_app_result(j, why)
                continue
            if not j.prompt:  # BOOT0 only once no console runs and the board's lock is free (r1 P2, r2 P2)
                if self.child is None and not self._lock.locked() and path_holder(self.device) is None:
                    async with self._lock:
                        if self.job is j and j.stage == "waiting_dfu" and self.child is None:
                            j.prompt = True
                            self._save_job()
                    continue
                await asyncio.sleep(cfg.poll_s)
                continue
            if (other := ff.board_at(j.target, j.serial, sys_root=cfg.sys_root, dev_root=cfg.dev_root)) is not None:
                async with self._lock:  # another UID showed at the place while waiting: nothing is written (r3 P1)
                    if self.job is j and j.stage == "waiting_dfu":
                        j.stage, j.step, j.reason, j.mismatch = "failed", "app", other, other
                        self._save_job()
                continue
            if j.prompt and not j.mismatch:
                devs = ff.dfu_devices(cfg.sys_root, cfg.dev_root)
                at = [d for d in devs if d.location == j.target]
                self._set_dfu_seen(None if not devs else {"count": len(devs), "at_board": len(at)})
                if len(devs) == 1 and at and not self._lock.locked():
                    async with self._lock:
                        if self.job is j and j.stage == "waiting_dfu" and not self._closing and not j.mismatch:
                            try:
                                await self._flash_write(j)
                            except asyncio.CancelledError:
                                raise
                            except Exception as exc:  # never a watcher gone with the job stuck (r2 P2)
                                j.stage, j.step, j.reason = "failed", "error", f"{type(exc).__name__}: {exc}"
                                self._save_job()
                    continue
            await asyncio.sleep(cfg.poll_s)

    async def _flash_write(self, j: fs.Job) -> None:
        """Under the switch lock: the three dfu-util steps on the pinned copy, then the app's return."""
        cfg = self.flash_cfg
        j.attempts += 1
        j.stage, j.step, j.reason = "writing", None, None
        self._save_job()

        def started() -> None:  # on disk before the first byte (cancel is gone from here on)
            j.write_started = True
            self.store.save(j)

        try:
            res = await ff.flash(self.store.pin, j.sha256, j.target, self.store.attempt_dir(j), run=cfg.run,
                                 sys_root=cfg.sys_root, dev_root=cfg.dev_root, dfu_util=cfg.dfu_util or ff.DFU_UTIL,
                                 before_write=started)
        except asyncio.CancelledError:
            raise
        except Exception as exc:  # a lost pin, dfu-util not runnable: failed, never stuck in writing (r1 P2)
            j.stage, j.step, j.reason = "failed", "error", f"{type(exc).__name__}: {exc}"
            self._save_job()
            return
        self.dfu_seen = None
        if res.verified:
            j.stage, j.step = "verified", "leave"
            j.reason = None if res.ok else f"{res.reason}: 전원을 껐다 켜세요 (BOOT0 없이)"
            self._save_job()  # the watcher waits for the app, outside the switch lock
        else:
            j.stage, j.step, j.reason = "failed", res.step, res.reason
            self._save_job()

    def _flash_app_result(self, j: fs.Job, why: str | None) -> None:
        if why is None:
            j.stage, j.step, j.reason = "done", None, None
        elif ff.app_mismatch(why):  # another board: a retry needs the job's board back first (Codex 3a r2 P2-1)
            j.stage, j.step, j.reason, j.mismatch = "failed", "app", why, why
        elif why.startswith("제품 문자열"):  # this board, another image running: retry needs no confirmation
            j.stage, j.step, j.reason = "failed", "product", why
        else:  # no app yet, two apps, no access: still verified, the board may need a plain power cycle
            j.reason = f"{why}: 전원을 껐다 켜세요 (BOOT0 없이)"
        self._save_job()

    # --- proxy -------------------------------------------------------------------------------------------------------
    def _close_relays(self, code: int, reason: str) -> None:
        for ws, up in list(self._relays):
            self._spawn(self._close_pair(ws, up, code, reason))

    @staticmethod
    async def _close_pair(ws, up, code, reason) -> None:
        # behind a page that reads nothing (a sleeping tab, a lost radio) the backend's answer is not read either, and a close cut
        # short leaves its socket open: it goes now, not some 20 s later
        try:
            await asyncio.wait_for(up.close(), 1.0)
        except Exception:  # noqa: BLE001 -- timed out, or lost meanwhile
            up.transport.abort()
        with contextlib.suppress(Exception):
            await asyncio.wait_for(ws.close(code, reason), 1.0)

    def _origin_ok(self, request: Request, *, required: bool) -> bool:
        o = request.headers.get("Origin")
        if o is None:
            return not required
        return o in self.origins

    async def process_request(self, connection: ServerConnection, request: Request) -> Response | None:
        path = request.path.split("?", 1)[0]
        if path == HUB_STATUS:
            body = json.dumps(self.status(), ensure_ascii=False).encode()
            return Response(200, "OK", Headers([("Content-Type", "application/json; charset=utf-8"),
                                                ("Content-Length", str(len(body))), ("Cache-Control", "no-store")]),
                            body)
        if path == HUB_FIRMWARE:
            body = json.dumps(self.firmware_info(), ensure_ascii=False).encode()
            return Response(200, "OK", Headers([("Content-Type", "application/json; charset=utf-8"),
                                                ("Content-Length", str(len(body))), ("Cache-Control", "no-store")]),
                            body)
        if path.startswith(hub_maps.URL_PREFIX):
            body = None if self.maps is None else self.maps.picture(path)
            if body is None:
                return connection.respond(404, "no such map\n")
            return Response(200, "OK", Headers([("Content-Type", "image/png"), ("Content-Length", str(len(body))),
                                                ("Cache-Control", "max-age=86400")]), body)
        if path == hub_round.PICTURE:
            got = None if self.round is None else await asyncio.to_thread(self.round.picture)
            if got is None:
                return Response(204, "No Content", Headers([("Content-Length", "0"), ("Cache-Control", "no-store")]), b"")
            return Response(200, "OK", Headers([("Content-Type", "image/jpeg"), ("Content-Length", str(len(got[0]))),
                                                ("Cache-Control", "no-store"), ("Picture-Age", f"{got[1]:.2f}")]), got[0])
        upgrade = request.headers.get("Upgrade", "").lower() == "websocket"
        if path == HUB_API:
            return None if self._origin_ok(request, required=True) else connection.respond(403, "origin not allowed\n")
        if upgrade:
            # a page the hub did not serve is refused here; no Origin (a tool) goes on to the child's own rule
            return None if self._origin_ok(request, required=False) else connection.respond(403, "origin not allowed\n")
        if self.web_root is not None and request.path.split("?", 1)[0] == "/" and (self.web_root / "page.html").is_file():
            request.path = "/new"  # the page is the hub's, whatever runs under it
            return wire.static_response(connection, request, self.web_root)
        c = self.child
        if c is not None and c.listening and self.switching is None:
            resp = await self._http_get(c.port, request.path)
            if resp is not None:
                return resp
        if self.web_root is not None:
            return wire.static_response(connection, request, self.web_root)
        return connection.respond(503, "console switching\n")

    async def _http_get(self, port: int, target: str, timeout_s: float = HTTP_TIMEOUT_S) -> Response | None:
        try:
            r, w = await asyncio.wait_for(asyncio.open_connection("127.0.0.1", port), timeout_s)
        except (OSError, asyncio.TimeoutError):
            return None
        try:
            w.write(f"GET {target} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nConnection: close\r\n\r\n".encode())
            await w.drain()
            raw = b""
            end = time.monotonic() + timeout_s
            while len(raw) <= UPSTREAM_MAX:  # Connection: close -- the body ends at EOF (read(n) gives what came so far)
                part = await asyncio.wait_for(r.read(65536), max(0.0, end - time.monotonic()))
                if not part:
                    break
                raw += part
            else:
                return None  # larger than the hub relays
        except (OSError, asyncio.TimeoutError):
            return None
        finally:
            w.close()
        head, sep, body = raw.partition(b"\r\n\r\n")
        if not sep:
            return None
        lines = head.decode("latin-1").split("\r\n")
        try:
            _, code, *reason = lines[0].split(" ", 2)
            status = int(code)
        except (ValueError, IndexError):
            return None
        headers = []
        for line in lines[1:]:
            k, _, v = line.partition(":")
            if k.strip().lower() in ("connection", "content-length", "transfer-encoding", "keep-alive"):
                continue
            headers.append((k.strip(), v.strip()))
        headers.append(("Content-Length", str(len(body))))
        return Response(status, reason[0] if reason else "", Headers(headers), body)

    async def handler(self, ws: ServerConnection) -> None:
        if ws.request.path.split("?", 1)[0] == HUB_API:
            await self._serve_api(ws)
        else:
            await self._relay(ws)

    async def _relay(self, ws: ServerConnection) -> None:
        c = self.child
        if c is None or not c.listening or self.switching is not None:
            await ws.close(1013, "console switching")
            return
        path = ws.request.path
        origin = f"http://127.0.0.1:{c.port}" if ws.request.headers.get("Origin") is not None else None
        try:
            up = await connect(f"ws://127.0.0.1:{c.port}{path}", origin=origin, compression=None,
                               max_size=UPSTREAM_MAX, open_timeout=5, close_timeout=1, **NO_PROXY)
        except InvalidStatus as exc:
            await ws.close(1008, f"backend refused ({exc.response.status_code})")
            return
        except (OSError, asyncio.TimeoutError, Exception):  # noqa: BLE001 -- the backend went away meanwhile
            await ws.close(1011, "backend unavailable")
            return
        pair = (ws, up)
        self._relays.add(pair)
        media = path.split("?", 1)[0] == wire.MEDIA_PATH
        control = path.split("?", 1)[0] == wire.CONTROL_PATH and self.child is c
        info = {"client": None}  # the page's client id, from its hello
        if control:
            self._controls.add(pair)
        try:
            await self._pump_pair(ws, up, media=media, control=control, info=info)
        finally:
            self._relays.discard(pair)
            if info["client"] is not None:
                self._open_pages[info["client"]] -= 1
                if self._open_pages[info["client"]] <= 0:
                    del self._open_pages[info["client"]]
            if control:
                self._controls.discard(pair)
                if not self._controls and self.child is c and self.lease_holder is not None:
                    # the backend takes the lease back when its last page goes; the hub cannot hear that any more
                    # (no relay left), so nobody holds it here either (Codex PR-1b r2 P2-3)
                    self.lease_holder = None
                    self.lease_ids.clear()
                    self.changed()

    async def _pump_pair(self, ws, up, *, media: bool, control: bool, info: dict | None = None) -> None:
        info = {} if info is None else info

        async def down_to_up():
            async for m in ws:
                if control and info.get("client") is None and isinstance(m, str) and '"hello"' in m:
                    with contextlib.suppress(ValueError, AttributeError):
                        hello = json.loads(m)
                        if hello.get("t") == "hello" and isinstance(hello.get("client_id"), str):
                            info["client"] = hello["client_id"]
                            self._open_pages[info["client"]] += 1
                await up.send(m)

        async def up_to_down():
            if not media:
                async for m in up:
                    if control and isinstance(m, str) and '"lease' in m:
                        self._snoop_lease(m, info.get("client"))
                    await ws.send(m)
                return
            q: collections.deque = collections.deque(maxlen=MEDIA_KEEP)  # older frames drop for a slow browser
            ready = asyncio.Event()

            async def sender():
                while True:
                    await ready.wait()
                    ready.clear()
                    while q:
                        await ws.send(q.popleft())

            st = asyncio.create_task(sender())
            try:
                async for m in up:
                    q.append(m)
                    ready.set()
            finally:
                st.cancel()

        tasks = [asyncio.create_task(down_to_up()), asyncio.create_task(up_to_down())]
        done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for t in pending:
            t.cancel()
        for t in done:
            with contextlib.suppress(Exception):
                t.result()
        uc = up.protocol.close_code  # the protocol's: the connection's own close_code is websockets 14.1+ (Codex r2 P2-6)
        # the backend's own close code passes through; one that cannot be sent (no status, abnormal) becomes 1011
        code = 1000 if uc is None else (uc if 1000 <= uc <= 4999 and uc not in (1005, 1006, 1015) else 1011)
        await self._close_pair(ws, up, code, up.protocol.close_reason or "")

    def _snoop_lease(self, text: str, client: str | None = None) -> None:
        """The lease holder as the backend tells the page: ``lease.holder`` (teleop, operating) or ``lease.client_id``
        (bench)."""
        try:
            msg = json.loads(text)
        except ValueError:
            return
        if not isinstance(msg, dict):
            return
        if msg.get("t") == "ack" and isinstance(msg.get("lease_id"), str) and msg["lease_id"] and client is not None:
            # an ack goes to the asking connection only: this page's lease id. Kept per page, so an older page's ack
            # arriving late never overwrites the holder's; the holder itself comes from the states, except that a
            # lease just given to a page counts before the next state says so (Codex PR-1b r2 P2-4)
            self.lease_ids[client] = msg["lease_id"]
            if self.lease_holder is None:
                self.lease_holder = client
                self.changed()
            return
        if msg.get("t") not in ("state", "bench_state", "real_status") or "lease" not in msg:
            return
        if self.lease_holder is not None and self._open_pages.get(self.lease_holder) and client != self.lease_holder:
            # while the holder's page is connected, only its own connection (in order after its ack) changes the
            # holder: another page's relay may deliver a state made before the grant late (Codex PR-1b r3 P2-1)
            return
        lease = msg["lease"]  # null: nobody holds it (bench, a closed tab or an expired lease; Codex r1 P2-5)
        holder = lease.get("holder", lease.get("client_id")) if isinstance(lease, dict) else None
        holder = holder if isinstance(holder, str) and holder else None
        if holder != self.lease_holder:
            self.lease_holder = holder
            self.changed()

    async def _serve_api(self, ws: ServerConnection) -> None:
        self._api.add(ws)
        if self.maps is not None:  # a map copied in by hand is there for the next page (a judged one is not read again)
            self._spawn(self.maps.refresh())
        try:
            await ws.send(json.dumps(self.status(), separators=(",", ":")))
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except (ValueError, TypeError):
                    continue
                if not isinstance(msg, dict):
                    continue
                kw = {"client_id": msg.get("client_id"), "lease_id": msg.get("lease_id"), "epoch": msg.get("epoch")}
                t = msg.get("t")
                if t == "mode":
                    fn = self.switch(str(msg.get("to")), teleop=msg.get("teleop"), narrow_aisle=msg.get("narrow_aisle"), **kw)
                elif t == "survey_build":
                    fn = self.survey_build(msg.get("folder"), **kw)
                elif t == "drive_map":
                    fn = self.drive_mode(folder=msg.get("folder"), build=msg.get("build"),
                                         report_sha256=msg.get("report_sha256"), **kw)
                elif t == "map_title":
                    fn = self.map_title(msg.get("folder"), msg.get("title"))
                elif t == "platform_put":
                    fn = self.platform_change(msg.get("map_id"), put=msg.get("platform"))
                elif t == "platform_del":
                    fn = self.platform_change(msg.get("map_id"), remove=str(msg.get("id")))
                elif t == "platform_measure":
                    fn = self.platform_measure()
                elif t == "platform_scan":
                    fn = self.platform_scan(msg)
                elif t == "round_start":
                    fn = self.round_start(msg)
                elif t == "round_next":
                    fn = self.round_next(msg)
                elif t == "round_stop":
                    fn = self.round_stop()
                elif t == "move_by":
                    fn = self.set_move_by(msg.get("by"), kw["client_id"], kw["lease_id"])
                elif t == "revert":
                    fn = self.revert(**kw)
                elif t == "flash":
                    fn = self.flash_start(str(msg.get("label")), str(msg.get("sha256")), **kw)
                elif t == "flash_retry":
                    fn = self.flash_retry(str(msg.get("job_id")), str(msg.get("label")), str(msg.get("sha256")), **kw)
                elif t == "flash_cancel":
                    fn = self.flash_cancel(str(msg.get("job_id")), **kw)
                else:
                    continue
                req = msg.get("request_id")
                self._spawn(self._answer(ws, req, fn))
        except ConnectionClosed:
            pass
        finally:
            self._api.discard(ws)

    async def _answer(self, ws, req, fn) -> None:
        ok, why, *got = await fn
        await self._send_quiet(ws, json.dumps({"t": "hub_reply", "request_id": req, "ok": ok, "why": why, **({"got": got[0]} if got else {})}))


def parse_runner(text: str) -> tuple[str, list[str]]:
    mode, sep, cmd = text.partition("=")
    if not sep or mode not in MODES or not cmd.strip():
        raise argparse.ArgumentTypeError(f"--child wants MODE=COMMAND with MODE one of {', '.join(MODES)}")
    return mode, cmd.split()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--child-port", type=int, default=8770)
    p.add_argument("--device", default="/dev/forklift-mcu", help="the board whose lock a switch waits on")
    p.add_argument("--child", action="append", type=parse_runner, default=[],
                   help="MODE=COMMAND: the start command of a mode's backend (split on spaces), repeatable")
    p.add_argument("--mode", default="off", choices=("off",) + MODES, help="the mode at start")
    p.add_argument("--web-root", default=str(REPO / "console" / "web"),
                   help="the page served while no backend listens")
    p.add_argument("--origin-host", action="append", default=[],
                   help="another host a page may come from, besides 127.0.0.1 and localhost")
    p.add_argument("--state-dir", help="turns flashing on: the flash job, board.json and hub.lock live here")
    p.add_argument("--firmware-root", default=str(Path.home() / "hwday" / "firmware"),
                   help="the image folders (tools/hwday/firmware_push.sh)")
    cli = p.add_mutually_exclusive_group()
    cli.add_argument("--register-board", action="store_true",
                     help="record the one forklift-mcu app present as the site's board (service stopped)")
    cli.add_argument("--replace-board", action="store_true", help="as --register-board, over an existing record")
    cli.add_argument("--end-maintenance", action="store_true",
                     help="end the open flash job as 'ended' (service stopped; needs --why)")
    p.add_argument("--why", help="why --end-maintenance (kept in the job)")
    sv = p.add_argument_group("survey -> map -> drive (docs/plans/2026-12-22-drive-to-spot.md D7)")
    sv.add_argument("--bundle-root", default=os.environ.get("SLAM_BUNDLE_ROOT"),
                    help="turns the flow on: survey folders, builds and drive_map.json live here "
                         "(default $SLAM_BUNDLE_ROOT)")
    sv.add_argument("--survey-site-record", help="the site record a survey copies (site_record/1 YAML)")
    sv.add_argument("--survey-socket", help="the second scan adapter's socket the survey binds")
    sv.add_argument("--site-layout", help="the site layout the build reads (site_layout YAML)")
    sv.add_argument("--survey-build", help="the build command (split on spaces; default: this Python and "
                                           "tools/real_survey_build.py)")
    return p


def take_hub_lock(store: fs.Store) -> int | None:
    """The hub's flock on <state-dir>/hub.lock (the CLIs take it too, so they never run beside the service)."""
    store.root.mkdir(parents=True, exist_ok=True)
    fd = os.open(store.lock_file, os.O_RDWR | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        return None
    return fd


def run_cli(args, *, sys_root: Path = Path("/sys"), dev_root: Path = Path("/dev"), out=print) -> int:
    """--register-board / --replace-board / --end-maintenance (plan 7.9): with the service stopped."""
    if not args.state_dir:
        out("--state-dir is needed")
        return 2
    store = fs.Store(Path(args.state_dir).expanduser())
    fd = take_hub_lock(store)
    if fd is None:
        out("콘솔 서비스를 먼저 멈추세요 (systemctl --user stop forklift-console)")
        return 2
    try:
        if args.end_maintenance:
            if not args.why:
                out("--end-maintenance needs --why")
                return 2
            j = store.load()
            if j is None or j.stage in fs.CLOSED:
                out("no open flash job")
                return 1
            j.why, j.step, j.stage = args.why, j.stage, "ended"
            store.save(j)
            out(f"job {j.job_id} ended ({args.why}); the hub stays off until a mode is picked on the page")
            return 0
        j = store.load()
        if j is not None and j.stage in fs.ACTIVE:  # a job's target never changes under it (r2 P1)
            out(f"flash job {j.job_id} is open ({j.stage}): end it first (--end-maintenance)")
            return 2
        apps = ff.app_boards(sys_root, dev_root)
        if len(apps) != 1:
            out(f"{len(apps)} forklift-mcu apps: exactly one must be plugged in")
            return 2
        a = apps[0]
        try:
            rec = store.write_board(a.serial, a.location, replace=args.replace_board)
        except (FileExistsError, ValueError) as exc:
            out(str(exc))
            return 2
        out(json.dumps(rec, ensure_ascii=False))
        return 0
    finally:
        os.close(fd)


async def amain(args) -> int:
    hosts = ("127.0.0.1", "localhost") + tuple(args.origin_host)
    origins = frozenset(f"http://{h}:{args.port}" for h in hosts)
    web_root = Path(args.web_root) if args.web_root else None
    flash = None
    if args.state_dir:
        flash = FlashConfig(Path(args.state_dir).expanduser(), Path(args.firmware_root).expanduser())
        if take_hub_lock(fs.Store(flash.state_dir)) is None:  # held for the process's life
            log(f"another hub holds {flash.state_dir}/hub.lock")
            return 2
    surveys = None
    if args.bundle_root:
        surveys = hub_survey.SurveyConfig(
            Path(args.bundle_root).expanduser(),
            site_record=Path(args.survey_site_record).expanduser() if args.survey_site_record else None,
            survey_socket=args.survey_socket,
            site_layout=Path(args.site_layout).expanduser() if args.site_layout else None,
            **({"build_cmd": args.survey_build.split()} if args.survey_build else {}))
    hub = Hub(dict(args.child), device=args.device, child_port=args.child_port, web_root=web_root, origins=origins,
              default_mode=args.mode, flash=flash, surveys=surveys,
              rounds=hub_round.RoundConfig(args.port, map_id=lambda: hub_survey.drive_map_id(surveys)) if surveys is not None else None)
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, lambda: (hub.request_close(), stop.set()))
    async with serve(hub.handler, args.host, args.port, process_request=hub.process_request, compression=None,
                     close_timeout=1.0, max_size=64 * 1024):
        log(f"listening on {args.host}:{args.port}, modes {sorted(hub.runners)}, start mode {args.mode}")
        if hub.resume_flash() is not None:
            log("a flash job is open: the start mode is not started")
        elif args.mode != "off":
            ok, why = await hub.switch(args.mode, why="boot")
            if not ok:
                log(f"start mode {args.mode} failed: {why}")
        await stop.wait()
        log("stopping")
        await hub.shutdown()
    return 0


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if args.register_board or args.replace_board or args.end_maintenance:
        return run_cli(args)
    return asyncio.run(amain(args))


if __name__ == "__main__":
    raise SystemExit(main())
