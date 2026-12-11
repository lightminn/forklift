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
- ``GET /hub/status`` answers the hub's state as JSON. The WebSocket ``/hub/api`` pushes it on every change and takes
  ``{"t":"mode","to":...,"epoch":N,"client_id":...}`` and ``{"t":"revert","epoch":N,...}``. A switch needs the current
  epoch (an older one is refused) and the lease holder's client id, or no lease held (Codex plan r1 P2-4). The mode
  request goes over a WebSocket rather than a POST: the hub's HTTP side (websockets) takes GET only, and a WebSocket
  handshake always carries the Origin the check needs.
"""

from __future__ import annotations

import argparse
import asyncio
import collections
import contextlib
import json
import os
import signal
import socket
import sys
import time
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
from forklift_core.live.executor_lock import path_holder  # noqa: E402
from forklift_core.live.handover_gate import read_close_verdict, read_end_reason  # noqa: E402

MODES = ("teleop", "bench", "operating")
# per-mode stop limits (Codex plan r1 P2-3): teleop's SLAM bridge child and its container (its unit's 90 s), bench's
# 15 s, operating's SLAM budget
STOP_LIMIT_S = {"teleop": 90.0, "bench": 15.0, "operating": 90.0}  # operating: its closing, then the bridge's 40 s
START_LIMIT_S = 60.0  # listening within this, or the switch is reported failed (the child is left running)
LOCK_WAIT_S = 10.0  # after the child's group ended, the board's lock must be free within this
RESTART_DELAY_S, RESTART_BURST, RESTART_WINDOW_S = 3.0, 10, 120.0  # as the units: RestartSec, StartLimit*
RESTARTS = ("teleop", "bench")  # operating never starts again by itself
TAIL_LINES = 30
MEDIA_KEEP = 4  # frames a media relay holds for a slow browser; older ones are dropped
HUB_STATUS, HUB_API = "/hub/status", "/hub/api"
UPSTREAM_MAX = 1 << 24
# proxy= exists from websockets 15 (it reads the environment's proxy then); the repository allows 13 and 14, which never
# use a proxy (Codex PR-1b r1 P2-8)
NO_PROXY = {"proxy": None} if int(websockets.version.version.split(".")[0]) >= 15 else {}
HTTP_TIMEOUT_S = 5.0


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
                 lock_wait_s: float = LOCK_WAIT_S, restart_delay_s: float = RESTART_DELAY_S) -> None:
        self.runners = {m: list(a) for m, a in runners.items() if a}
        self.device, self.child_port, self.web_root, self.origins = device, child_port, web_root, origins
        self.default_mode = default_mode
        self.env = dict(os.environ if env is None else env)
        self.stop_limits = dict(STOP_LIMIT_S, **(stop_limits or {}))
        self.start_limit_s, self.lock_wait_s, self.restart_delay_s = start_limit_s, lock_wait_s, restart_delay_s
        self.mode = "off"  # the mode asked for (what runs, or what failed to)
        self.previous_mode: str | None = None
        self.child: Child | None = None
        self.epoch = 0
        self.switching: dict | None = None
        self.failed: dict | None = None
        self.last_exit: dict | None = None
        self.last_stop: dict | None = None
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

    # --- status ------------------------------------------------------------------------------------------------------
    def status(self) -> dict:
        c = self.child
        return {
            "t": "hub_status", "mode": self.mode, "default_mode": self.default_mode, "epoch": self.epoch,
            "modes": [m for m in MODES if m in self.runners], "previous_mode": self.previous_mode,
            "child": None if c is None else {"mode": c.mode, "pid": c.pid, "port": c.port, "since": c.since,
                                             "listening": c.listening, "stopping": c.stopping},
            "switching": self.switching, "failed": self.failed, "last_exit": self.last_exit,
            "last_stop": self.last_stop, "lease_holder": self.lease_holder,
        }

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
        return c

    async def _pump_output(self, c: Child) -> None:
        while True:
            line = await c.proc.stdout.readline()
            if not line:
                return
            text = line.decode(errors="replace").rstrip("\n")
            c.tail.append(text)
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
            now = time.monotonic()
            while self.restarts and now - self.restarts[0] > RESTART_WINDOW_S:
                self.restarts.popleft()
            if len(self.restarts) >= RESTART_BURST:
                self.failed = {"step": "restart_limit", "mode": c.mode, "code": code, "tail": list(c.tail)[-8:],
                               "reason": f"{RESTART_BURST} restarts in {int(RESTART_WINDOW_S)} s"}
                self.changed()
                return
            self.restarts.append(now)
            await asyncio.sleep(self.restart_delay_s)
            async with self._lock:
                if self.child is None and self.mode == c.mode and not self._closing:
                    await self._bring_up(c.mode, previous=self.previous_mode)

    async def _stop_child(self, c: Child) -> dict:
        """SIGTERM to the child alone (its close DISARMs and ends its own children), its group waited for up to the
        mode's limit, then SIGKILL to the group. Returns the stop record with the closing verdict."""
        c.stopping = True
        limit = self.stop_limits.get(c.mode, 15.0)
        end = time.monotonic() + limit
        killed = False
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
            why = "killed after the stop limit" if killed else (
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

    async def switch(self, to: str, *, client_id=None, lease_id=None, epoch=None,
                     why: str = "request") -> tuple[bool, str | None]:
        if to not in ("off",) + MODES:
            return False, f"unknown_mode:{to}"
        if to != "off" and to not in self.runners:
            return False, f"mode_not_configured:{to}"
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
            self.epoch += 1
            old = self.child
            frm = self.mode
            self.switching = {"from": frm, "to": to, "step": "stopping" if old is not None else "lock", "why": why}
            self.failed = None
            self.changed()
            if old is not None:
                self._close_relays(1012, "mode switch")
                self.last_stop = await self._stop_child(old)
                if self.child is old:
                    self.child = None
                self.lease_holder = None
                self.lease_ids.clear()  # the stopped child's lease ended with it
            if self._closing:  # the service stopped meanwhile: nothing new starts (Codex r1 P2-1)
                self.switching = None
                self.changed()
                return False, "closing"
            if frm not in (to, "off"):
                self.previous_mode = frm
            self.mode = to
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
        return await self.switch(self.previous_mode, why="revert", **kw)

    def request_close(self) -> None:
        """The service's stop, from the signal handler: a switch under way (the boot one too) starts nothing more."""
        self._closing = True

    async def shutdown(self) -> None:
        self._closing = True
        self._close_relays(1001, "hub stopping")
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

    # --- proxy -------------------------------------------------------------------------------------------------------
    def _close_relays(self, code: int, reason: str) -> None:
        for ws, up in list(self._relays):
            self._spawn(self._close_pair(ws, up, code, reason))

    @staticmethod
    async def _close_pair(ws, up, code, reason) -> None:
        with contextlib.suppress(Exception):
            await asyncio.wait_for(up.close(), 1.0)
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
        upgrade = request.headers.get("Upgrade", "").lower() == "websocket"
        if path == HUB_API:
            return None if self._origin_ok(request, required=True) else connection.respond(403, "origin not allowed\n")
        if upgrade:
            # a page the hub did not serve is refused here; no Origin (a tool) goes on to the child's own rule
            return None if self._origin_ok(request, required=False) else connection.respond(403, "origin not allowed\n")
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
                if msg.get("t") == "mode":
                    fn = self.switch(str(msg.get("to")), **kw)
                elif msg.get("t") == "revert":
                    fn = self.revert(**kw)
                else:
                    continue
                req = msg.get("request_id")
                self._spawn(self._answer(ws, req, fn))
        except ConnectionClosed:
            pass
        finally:
            self._api.discard(ws)

    async def _answer(self, ws, req, fn) -> None:
        ok, why = await fn
        await self._send_quiet(ws, json.dumps({"t": "hub_reply", "request_id": req, "ok": ok, "why": why}))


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
    return p


async def amain(args) -> int:
    hosts = ("127.0.0.1", "localhost") + tuple(args.origin_host)
    origins = frozenset(f"http://{h}:{args.port}" for h in hosts)
    web_root = Path(args.web_root) if args.web_root else None
    hub = Hub(dict(args.child), device=args.device, child_port=args.child_port, web_root=web_root, origins=origins,
              default_mode=args.mode)
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, lambda: (hub.request_close(), stop.set()))
    async with serve(hub.handler, args.host, args.port, process_request=hub.process_request, compression=None,
                     close_timeout=1.0, max_size=64 * 1024):
        log(f"listening on {args.host}:{args.port}, modes {sorted(hub.runners)}, start mode {args.mode}")
        if args.mode != "off":
            ok, why = await hub.switch(args.mode, why="boot")
            if not ok:
                log(f"start mode {args.mode} failed: {why}")
        await stop.wait()
        log("stopping")
        await hub.shutdown()
    return 0


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    return asyncio.run(amain(args))


if __name__ == "__main__":
    raise SystemExit(main())
