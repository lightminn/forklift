#!/usr/bin/env python3
"""I/O for the mcu-link host core (sim-to-real plan P0-7): a raw, non-blocking tty (USB CDC, UART or a
pty) feeding ``forklift_core.plant.mcu_host.McuLinkHost``.

Writes go one whole frame at a time: a frame started is finished before the next is taken (partial
writes and EAGAIN keep the rest for the next service call); a frame the device loss interrupted is
logged as abandoned and never replayed. A lost device (EIO, ENODEV, EOF) tells the host it is
disconnected -- which drops everything queued and revokes operator authorization -- and the link is
reopened every ``retry_s``. Nothing here sends ARM or CLEAR_FAULTS; the monitor CLI only listens.

usage: real_mcu_link.py --device /dev/forklift-mcu [--baud 460800] [--seconds 10]
"""

from __future__ import annotations

import argparse
import contextlib
import errno
import fcntl
import os
import select
import stat
import sys
import termios
import threading
import time
from pathlib import Path

from forklift_core.live import recovery_record as _rec
from forklift_core.live.executor_lock import DeviceBusy, lock_fd
from forklift_core.mcu_link.messages import Disarm, encode
from forklift_core.plant.mcu_host import HostConfig, HostEvent, McuLinkHost, Outgoing

_LOST = {errno.EIO, errno.ENODEV, errno.ENXIO, errno.EBADF}
_BAUDS = {9600: termios.B9600, 115200: termios.B115200, 230400: termios.B230400, 460800: termios.B460800,
          921600: termios.B921600}


class LinkLost(Exception):
    pass


class OwnerLost(LinkLost):
    """The durable recovery record is no longer this link's claim (P4b-1 1-4): the link ends for good."""


class _Discarded(Exception):
    """A write reached a discarded link (closed, or abandoned meanwhile): the pump stops, nothing is written."""


class WrongThread(RuntimeError):
    """A ReconnectingLink is driven from one thread -- every tool's control loop (Codex P4b-1 round 12): a call from
    another is refused before anything changes, so no swap, release or close of one thread interleaves another's."""


class CloseInsideGuard(RuntimeError):
    """A link closed from inside a send guard on this thread (a gate callback): the release would take the state lock
    again, which is not reentrant. Refused before anything changes (Codex P4b-1 round 9 P3)."""


class ClaimFailed(Exception):
    """An OS error while claiming (the state lock unopenable, say): told apart from a device that did not open."""


_CLAIM_ERRORS = (_rec.NotOwner, _rec.LockTimeout, _rec.RecordWriteError, ClaimFailed)


def run_all(*steps) -> None:
    """A tool's cleanup (P4b-1 1-5, Codex round 4 P2-3): every step runs whatever the earlier ones raised; the first
    error goes on after the last step."""
    first = None
    for step in steps:
        try:
            step()
        except BaseException as exc:  # noqa: BLE001 -- kept and raised after the remaining steps
            if first is None:
                first = exc
    if first is not None:
        raise first


GUARDED_KINDS = ("ARM", "BENCH_ARM", "DRIVE", "COMMISSION", "BENCH_HOLD")  # what arms or moves an axis


def motion_guard(actor: str):
    """A link's ``guard_args`` (P4b-1 1-4): ``actor`` for every frame that arms or moves an axis, None (outside the
    guard) for DISARM, STOP, CLEAR_FAULTS and a BENCH_SET (the next BENCH_ARM's setting). A tool with more than one
    actor (the bench's ``home``, a load test's ``scope``) passes its own function."""
    def guard_args(frame):
        return (actor, {}) if getattr(frame, "kind", None) in GUARDED_KINDS else None
    return guard_args


def release_twice(own, timeout_s: float = 1.0) -> bool:
    """``Ownership.release`` with one retry (P4b-1 1-5): True once released. A timeout -- or a release that could not
    even be tried, the state lock unopenable (Codex round 3 P2-4) -- is not a release: False, and the caller keeps the
    fd and ends the link."""
    for _ in range(2):
        try:
            own.release(timeout_s)
            return True
        except (_rec.LockTimeout, OSError):
            continue
    return False


_UNMAPPED = object()  # a motion frame a claimed link's mapping left out: refused, never written unguarded


def open_raw(path: str, baud: int | None = None, *, before_config=None, strict: bool = False,
             before_close=None) -> int:
    """Open the link raw. The USB CDC firmware drops every STATE while the host's DTR is low (firmware board design
    5): Linux cdc_acm raises DTR on open, and nothing here lowers it -- no zero speed (it hangs the line up) and no
    clearing of the modem bits; DTR (and RTS) are asked high once more in case a previous user left them low. A
    device without modem bits (a pty, a UART adapter that refuses) is fine as it is."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    if before_config is not None:
        # run on the opened fd before anything is set on the port (the executor lock: a refused opening changes
        # nothing on a device another executor holds); if it raises, the fd is closed and the error passes on
        try:
            before_config(fd)
        except BaseException:
            os.close(fd)
            raise
    try:
        _configure(fd, baud, strict)
    except BaseException:
        # ``before_close`` (P4b-1 1-1): what ``before_config`` took on this fd is handed back first (a recovery claim
        # released before its fd closes); False keeps the fd open -- it could not be handed back safely
        if before_close is None or before_close(fd) is not False:
            os.close(fd)  # nothing configured is left open (Codex unlock U1 review P2)
        raise
    return fd


def _configure(fd: int, baud: int | None, strict: bool = False) -> None:
    """Raw mode, the speed, VMIN/VTIME 0, DTR/RTS high. ``strict`` (the operating REAL link): a tty whose raw setting
    fails is refused instead of left as it was (an echo left on would send received bytes back)."""
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[1] = attrs[3] = 0  # iflag, oflag, lflag: raw
        attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)) | termios.CS8 | termios.CREAD | termios.CLOCAL
        if baud is not None:
            attrs[4] = attrs[5] = _BAUDS[baud]
        attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 0, 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    except termios.error:
        if strict:
            raise OSError("raw tty setting failed") from None
        # not every endpoint is a tty with settable attributes (a pty master is fine raw already)
    try:
        bits = (termios.TIOCM_DTR | termios.TIOCM_RTS).to_bytes(4, sys.byteorder)
        fcntl.ioctl(fd, termios.TIOCMBIS, bits)
    except OSError:
        pass  # no modem control on this endpoint


def usb_product_for_rdev(rdev: int, *, sys_root="/sys") -> str | None:
    return usb_attr_for_rdev(rdev, "product", sys_root=sys_root)


def usb_attr_for_rdev(rdev: int, attr: str, *, sys_root="/sys") -> str | None:
    """The USB product string of the device a character node belongs to: from ``/sys/dev/char/<major>:<minor>`` up
    the device tree to the nearest USB device (the directory with ``idVendor``) and its own ``product`` -- never a
    hub's above it (Linux omits ``product`` when the device has no string, Codex P2). None for a node with no USB
    device above it (a UART such as ttyS or ttyTHS, a pty), a device without the string, or one that cannot be
    read."""
    root = Path(sys_root)
    try:
        node = (root / "dev" / "char" / f"{os.major(rdev)}:{os.minor(rdev)}").resolve(strict=True)
    except OSError:
        return None
    top = root.resolve()
    for d in (node, *node.parents):
        if d == top or top not in d.parents:
            break
        if (d / "idVendor").is_file():  # the nearest USB device: its own string or none
            try:
                return (d / attr).read_text(encoding="ascii", errors="replace").strip()
            except OSError:
                return None
    return None


def usb_serial_of_fd(fd: int) -> str | None:
    """The USB serial number (the board's 96-bit UID on the WeAct H743 firmware) of the device ``fd`` is open on --
    as ``usb_product_of_fd``, from the opened node itself (operating unlock plan 2.4: the record binds the board)."""
    try:
        st = os.fstat(fd)
    except OSError:
        return None
    if not stat.S_ISCHR(st.st_mode):
        return None
    return usb_attr_for_rdev(st.st_rdev, "serial")


def usb_product_of_fd(fd: int) -> str | None:
    """The USB product string of the device ``fd`` is open on (the opened tty itself, never the path looked up again:
    a reconnect or a swapped board must not lend another device's string; plan v1 e-stop waiver 3, Codex)."""
    try:
        st = os.fstat(fd)
    except OSError:
        return None
    if not stat.S_ISCHR(st.st_mode):
        return None
    return usb_product_for_rdev(st.st_rdev)


DELIMITER = b"\x00"
# 6a's poison (docs/design/2026-11-20-real-hil-6a.md 3, real_loop_transport.POISON): more nonzero bytes than either
# decoder's ENCODED_MAX (91) before the delimiter, so whatever half frame the MCU holds is dropped as too long -- a
# half frame missing only its final delimiter would otherwise be completed by a lone 0x00 and act late
POISON = bytes([0x01]) * 96 + DELIMITER


class TtyLink:
    """One open endpoint and the frame being written. On every opening the poison goes out right before the first
    frame (real safety wiring design 8.1): the MCU's receive buffer may hold half a frame from the last connection,
    another executor's included, and the poison drops it instead of completing it. An opening that never sends a
    frame (a listener) writes nothing at all, so the MCU counts no receive error for it.

    ``ownership`` / ``guard_args`` (P4b-1 1-4, set by ``ReconnectingLink`` at each opening): with a recovery claim, a
    frame ``guard_args(frame)`` names an actor for is written piece by piece, each inside the claim's ``send_guard``
    and only when it is ``ok``; without a claim (None) nothing is asked."""

    ownership = None
    guard_args = None
    discarded = False  # closed, or abandoned by its ReconnectingLink: nothing written or read through it again

    def __init__(self, fd: int) -> None:
        self.fd = fd
        # the fd's I/O and its close, one at a time (Codex round 4 P2-1): a close from another thread waits for the
        # pump in progress, so no byte goes to a number another file took after the close
        self._io = threading.RLock()
        # ``discarded`` set once (round 9 P2): the one ``detach`` that sets it owns the fd's close; never held while
        # waiting on anything
        self._flag = threading.Lock()
        self._cur: Outgoing | None = None
        self._off = 0
        self._cur_t = 0  # the current frame's write time (taken before its first byte)
        self._poison_at: int | None = 0  # the poison's next byte on this opening (None: out)

    def read_available(self) -> bytes:
        if self.discarded:
            return b""  # at once, never behind a stuck pump's lock (Codex round 5 P2-1)
        with self._io:
            if self.discarded:
                return b""  # its fd number may belong to the next opening (Codex P4b-1 round 2 P2-3)
            return self._read_available()

    def _fd_write(self, data: bytes) -> int:
        """Every byte this link writes goes through here (Codex round 5): a link discarded meanwhile -- closed from a
        host callback on this very thread, or abandoned from another -- writes nothing more."""
        if self.discarded:
            raise _Discarded
        return os.write(self.fd, data)

    def _read_available(self) -> bytes:
        """Whatever is waiting. An empty read is "nothing yet" on a raw tty (VMIN=0), not end of file;
        a hangup shows as POLLHUP/POLLERR or as EIO/ENODEV on read (Codex P0-7 round 2 P1)."""
        poller = select.poll()
        poller.register(self.fd, select.POLLIN | select.POLLHUP | select.POLLERR)
        hung = 0
        for _fd, revents in poller.poll(0):
            hung |= revents & (select.POLLHUP | select.POLLERR | select.POLLNVAL)
        chunks = []
        while True:
            try:
                data = os.read(self.fd, 4096)
            except BlockingIOError:
                break
            except InterruptedError:
                continue
            except OSError as exc:
                if exc.errno in _LOST:
                    raise LinkLost(str(exc)) from exc
                raise
            if not data:
                break
            chunks.append(data)
        if hung and not chunks:  # a hung-up tty also reports POLLIN and reads empty: deliver data first
            raise LinkLost(f"hangup (poll 0x{hung:x})")
        return b"".join(chunks)

    def pump_writes(self, host: McuLinkHost, now_ns: int, clock=None) -> None:
        if self.discarded:
            return  # at once, never behind a stuck pump's lock (Codex round 5 P2-1)
        with self._io:
            if self.discarded:
                return  # not one byte -- frame, continuation or poison (Codex P4b-1 round 2 P2-3)
            try:
                self._pump(host, now_ns, clock)
            except _Discarded:
                # discarded part-way: the piece already written stays, nothing after it; the frame in hand is settled
                # with the host here -- back unsent before its first byte (e.g. a bench gate that saw the close, Codex
                # round 10 P3-2), abandoned after it
                frame, off, self._cur = self._cur, self._off, None
                if frame is not None:
                    if off == 0:
                        host.unsent(frame, now_ns)
                    else:
                        host.frame_abandoned(frame, off, now_ns)

    def _pump(self, host: McuLinkHost, now_ns: int, clock=None) -> None:
        """``clock``: the D5 write time (design 3.3b) -- each frame's time is taken just before its first byte is
        written (earlier than the send: a round trip from it is never under-estimated); None: ``now_ns``."""
        while True:
            if self._cur is None:
                self._cur, self._off = host.next_frame(now_ns), 0
                if self._cur is None:
                    return
                self._handed_back_if_discarded(host, now_ns)
                if not self._allowed(self._cur):
                    # refused before its first byte -- and before the opening's poison (ObserveTtyLink)
                    host.frame_refused(self._cur, now_ns, "not_allowed_on_this_link")
                    self._cur = None
                    continue
            if self._off > 0 and getattr(host, "voided", None) is not None and host.voided(self._cur):
                # the host voided this DRIVE mid-write (the DEGRADE latch): never finished -- abandoned, and the
                # poison makes the board drop the piece it has (teleop degraded parts Codex impl review round 6 P1-2)
                host.frame_abandoned(self._cur, self._off, now_ns)
                self._cur, self._off, self._poison_at = None, 0, 0
                continue
            if self._poison_at is not None:
                # the opening's poison, right before its first frame; until it is all out the frame is handed back
                # untouched, so a DISARM, a revoke or its expiry can still drop it before the next attempt
                try:
                    n = self._fd_write(POISON[self._poison_at:])
                except (BlockingIOError, InterruptedError):
                    n = 0
                except OSError as exc:
                    if exc.errno in _LOST:
                        raise LinkLost(str(exc)) from exc
                    raise
                self._poison_at += n
                if self._poison_at < len(POISON):
                    host.unsent(self._cur, now_ns)
                    self._cur = None
                    return
                self._poison_at = None
            if self._off == 0:
                self._cur_t = now_ns if clock is None else clock()
            got = {}
            try:
                reason = self._under_guard(self._cur,
                                           lambda: got.__setitem__("n", self._fd_write(self._cur.data[self._off:])))
            except BlockingIOError:
                if self._off == 0:
                    # Nothing of it is out yet: hand it back so a DISARM, a revoke or its expiry can still
                    # drop it before the next attempt (Codex P0-7 round 2 P1).
                    host.unsent(self._cur, now_ns)
                    self._cur = None
                return
            except InterruptedError:
                continue
            except OSError as exc:
                if exc.errno in _LOST:
                    raise LinkLost(str(exc)) from exc
                raise
            if reason != "ok":
                if self._refused_by_record(host, now_ns, reason):
                    return
                continue
            self._off += got["n"]
            if self._off == len(self._cur.data):
                host.frame_written(self._cur, self._cur_t)
                self._done(self._cur)
                self._cur = None

    def _guard_of(self, out: Outgoing):
        """(actor, kwargs) when ``out`` goes under the recovery record's guard, else None (no claim, or not a frame
        the tool's ``guard_args`` covers -- a DISARM never is)."""
        if self.ownership is None or getattr(out, "kind", None) not in GUARDED_KINDS:
            # DISARM, STOP and every frame that neither arms nor moves stay outside the guard, whatever a tool's
            # mapping says (Codex round 4 P2-2)
            return None
        args = None if self.guard_args is None else self.guard_args(out)
        return _UNMAPPED if args is None else args  # round 3 P1: never written unguarded

    def _under_guard(self, out: Outgoing, write) -> str:
        """``"ok"`` once ``write`` ran -- inside the claim's guard for a covered frame (the record's lock held over
        the one write); otherwise the guard's reason, and nothing was written."""
        args = self._guard_of(out)
        if args is None:
            write()
            return "ok"
        if args is _UNMAPPED:
            return "guard_unmapped"
        if len(args) > 2:
            # a verify hook belongs to the autonomy gate only (P4b design 22nd edition §2, Codex P4b round 14 P1):
            # a tool link refuses the frame before its lock rather than writing it without the check
            return "verify_unsupported"
        with self.ownership.send_guard(args[0], **args[1]) as g:
            if g.reason != "ok":
                return str(g.reason)
            write()
            return "ok"

    def _refused_by_record(self, host: McuLinkHost, now_ns: int, reason: str) -> bool:
        """A piece the record's guard did not pass (P4b-1 1-4, the loop gate's meaning): a first piece busy goes back
        untouched (True: judged again on the next pass), any other first piece is refused with its reason; a later
        piece is abandoned and the poison goes before the next frame (never a lone delimiter). ``not_owner`` then
        ends the link (``OwnerLost``)."""
        out, busy = self._cur, reason == "busy"
        if self._off == 0:
            if busy:
                host.unsent(out, now_ns)
            else:
                host.frame_refused(out, now_ns, "recovery_owner_lost" if reason == "not_owner" else
                                   f"recovery:{reason}")
        else:
            host.frame_abandoned(out, self._off, now_ns)
            self._poison_at = 0
        self._cur, self._off = None, 0
        if reason == "not_owner":
            raise OwnerLost("recovery_owner_lost")
        return busy

    def _allowed(self, out: Outgoing) -> bool:
        """Whether a frame taken from the host may be written on this link (every frame, here)."""
        return True

    def _done(self, out: Outgoing) -> None:
        """Called right after the frame's last byte was written (the host's ``written`` carries its first-byte
        time; an acknowledgement must come after this one -- Codex 7a-1 round 2 P2-1)."""

    def abandon(self, host: McuLinkHost, now_ns: int) -> None:
        if self._cur is not None:
            host.frame_abandoned(self._cur, self._off, now_ns)
            self._cur = None

    def _handed_back_if_discarded(self, host: McuLinkHost, now_ns: int) -> None:
        """Right after ``next_frame``: a host callback may have closed the link (Codex round 6 P2). The frame goes back
        untouched and the pump ends before any guard is opened on a released claim."""
        if self.discarded:
            frame, self._cur = self._cur, None
            host.unsent(frame, now_ns)
            raise _Discarded

    def detach(self) -> bool:
        """Stop every read and write through this link at once, without waiting on its I/O lock (a pump in progress
        ends at its next check). True for the one call that set it: that caller owns the fd's close (``close_fd``);
        False when already discarded -- closed, or abandoned with its fd kept for a guard that may still hold it."""
        with self._flag:
            if self.discarded:
                return False
            self.discarded = True
            return True

    def close_fd(self) -> None:
        """After a ``detach`` that returned True: close the fd once the pump in progress (if any) has let go of it, so
        no byte goes to a number another file took (Codex round 4 P2-1)."""
        with self._io:
            try:
                os.close(self.fd)
            except OSError:
                pass

    def close(self) -> None:
        """Close the fd once. A link already discarded closes nothing (its number may be another file's now; Codex
        round 3 P2-5) and returns before the lock a stuck pump may hold (round 6 P3)."""
        if self.detach():
            self.close_fd()


class ObserveTtyLink(TtyLink):
    """The observe run's link (PR 7 design 1.1): a DISARM-only write boundary. A frame is written only if its kind
    is DISARM and its bytes are that seq's canonical encoding; anything else is refused before its first byte -- and
    before the opening's poison, which therefore goes out only ahead of the first allowed DISARM. All that can reach
    the device on one fd is the poison followed by canonical DISARMs, whatever any code queued on the host."""

    def __init__(self, fd: int, on_done=None) -> None:
        super().__init__(fd)
        self.refused = 0
        self.on_done = on_done  # (seq, last-byte ns): the observe run's acknowledgement needs the completion

    def _allowed(self, out: Outgoing) -> bool:
        if out.kind == "DISARM" and bytes(out.data) == encode(Disarm(), out.seq):
            return True
        self.refused += 1
        return False

    def _done(self, out: Outgoing) -> None:
        if self.on_done is not None:
            self.on_done(int(out.seq) & 0xFFFF, time.monotonic_ns())


class BenchTtyLink(TtyLink):
    """The bench console's link (docs/plans/2026-11-27-bench-console.md 3, partial writes; 3.1 B1). Every frame's first
    byte and every continuation pass ``gate(frame, write)`` (the console's send boundary: ``write`` is called under it
    only when no cancellation came in and the frame's own conditions hold; False = refused). A first byte refused goes back to the host untouched (``unsent``);
    a continuation refused, or one not finished within ``CONTINUE_S``, is abandoned on this fd and the poison goes out
    at once -- never a lone delimiter, which would complete the cancelled frame. A poison not out within
    ``POISON_DEADLINE_S`` loses the link (``LinkLost``: the port is closed and the MCU stops by its command expiry).
    The base ``TtyLink`` (every other tool) is unchanged."""

    CONTINUE_S = 0.020
    POISON_DEADLINE_S = 0.050

    def __init__(self, fd: int, *, gate, clock=time.monotonic_ns, writer=os.write) -> None:
        """``gate`` is required (Codex B1 design round 2 P1-4): a factory binds it at every opening, a reopening too."""
        super().__init__(fd)
        if not callable(gate):
            raise TypeError("BenchTtyLink needs its gate")
        self.gate = gate
        self.clock, self._write = clock, writer
        self._partial_since: int | None = None
        self._poison_due = False  # an abandonment's poison: written at once, before anything else
        self._poison_since: int | None = None
        self.abandoned = 0
        self.on_event = None  # (dict) -> None: the run record's sink
        self._record_reason = "ok"

    def _event(self, ev: dict) -> None:
        if self.on_event is not None:
            self.on_event(ev)

    def _os_write(self, data: bytes) -> int | None:
        """Bytes written, None on EAGAIN; a lost device raises LinkLost; a link discarded meanwhile writes nothing
        (``_Discarded``, Codex round 5)."""
        while True:
            if self.discarded:
                raise _Discarded
            try:
                return self._write(self.fd, data)
            except BlockingIOError:
                return None
            except InterruptedError:
                continue
            except OSError as exc:
                if exc.errno in _LOST:
                    raise LinkLost(str(exc)) from exc
                raise

    def _passes(self, frame, write) -> bool:
        """The console's gate, under the recovery record's guard for a covered frame (the record's lock first, then
        the gate's; P4b-1 1-4). ``_record_reason`` keeps the guard's refusal (``"ok"`` otherwise)."""
        self._record_reason = "ok"
        args = self._guard_of(frame)
        if args is None:
            return bool(self.gate(frame, write))
        if args is _UNMAPPED:
            self._record_reason = "guard_unmapped"
            return False
        if len(args) > 2:
            self._record_reason = "verify_unsupported"  # the autonomy gate's alone (design 22nd edition §2)
            return False
        with self.ownership.send_guard(args[0], **args[1]) as g:
            if g.reason != "ok":
                self._record_reason = str(g.reason)
                return False
            return bool(self.gate(frame, write))

    def _poison(self, deadline_ns: int | None = None) -> bool:
        """The rest of the poison; True once it is all out. Past ``deadline_ns`` (an abandonment's 50 ms) the link is
        lost before another byte is tried."""
        while self._poison_at is not None:
            if deadline_ns is not None and int(self.clock()) > deadline_ns:
                raise LinkLost("poison_deadline")
            n = self._os_write(POISON[self._poison_at:])
            if not n:
                return False
            self._poison_at += n
            if self._poison_at >= len(POISON):
                self._poison_at = None
        return True

    def _abandon(self, host: McuLinkHost, now_ns: int, why: str) -> None:
        host.frame_abandoned(self._cur, self._off, now_ns)
        self._event({"t": "tx_abandoned", "kind": self._cur.kind, "seq": int(self._cur.seq) & 0xFFFF,
                     "bytes": int(self._off), "why": why})
        self._cur, self._off, self._partial_since = None, 0, None
        self._poison_at, self._poison_due, self._poison_since = 0, True, int(self.clock())
        self.abandoned += 1

    def _pump(self, host: McuLinkHost, now_ns: int, clock=None) -> None:  # noqa: ARG002 -- own clock
        while True:
            if self._poison_due:
                if not self._poison(self._poison_since + int(self.POISON_DEADLINE_S * 1e9)):
                    return
                self._poison_due, self._poison_since = False, None
                self._event({"t": "tx_poison_done"})
            if self._cur is not None and self._off > 0:
                if int(self.clock()) - self._partial_since > self.CONTINUE_S * 1e9:
                    self._abandon(host, now_ns, "continue_overdue")
                    continue
                got = {}

                def rest():
                    # judged again right before the write, under the boundary (round 2 P2-1)
                    if int(self.clock()) - self._partial_since > self.CONTINUE_S * 1e9:
                        got["overdue"] = True
                        return
                    got["n"] = self._os_write(self._cur.data[self._off:])

                if not self._passes(self._cur, rest) or got.get("overdue"):
                    reason = self._record_reason
                    self._abandon(host, now_ns, "continue_overdue" if got.get("overdue") else
                                  "cancelled" if reason == "ok" else f"recovery:{reason}")
                    if reason == "not_owner":
                        raise OwnerLost("recovery_owner_lost")
                    continue
                if not got.get("n"):
                    return  # EAGAIN: the next pass, within CONTINUE_S
                self._off += got["n"]
                if self._off == len(self._cur.data):
                    host.frame_written(self._cur, self._cur_t)
                    self._done(self._cur)
                    self._cur, self._off, self._partial_since = None, 0, None
                continue
            if self._cur is None:
                self._cur, self._off = host.next_frame(now_ns), 0
                if self._cur is None:
                    return
                self._handed_back_if_discarded(host, now_ns)
            if self._poison_at is not None:
                # the opening's poison, right before its first frame; the frame goes back untouched meanwhile
                if not self._poison():
                    host.unsent(self._cur, now_ns)
                    self._cur = None
                    return
            got = {}

            def first():
                self._cur_t = int(self.clock())
                got["n"] = self._os_write(self._cur.data)

            if not self._passes(self._cur, first) or not got.get("n"):
                if self._record_reason != "ok":
                    if self._refused_by_record(host, now_ns, self._record_reason):
                        return
                    continue
                host.unsent(self._cur, now_ns)  # not one byte out: judged again next time
                self._cur = None
                return
            self._off = got["n"]
            if self._off == len(self._cur.data):
                host.frame_written(self._cur, self._cur_t)
                self._done(self._cur)
                self._cur, self._off = None, 0
                continue
            self._partial_since = int(self.clock())
            self._event({"t": "tx_partial", "kind": self._cur.kind, "seq": int(self._cur.seq) & 0xFFFF,
                         "bytes": int(self._off)})


class ReconnectingLink:
    """A device path reopened after loss; ``service`` is called every control cycle.

    Single-threaded: ``open_first``, ``service``, ``receive``, ``transmit`` and ``close`` must come from the thread that
    made the first of these calls (every tool drives the link from its one loop); another thread gets ``WrongThread``.
    Re-entry on that thread -- a host callback inside a pump or an opening that closes the link -- is allowed."""

    def __init__(self, path: str, *, baud: int | None = None, retry_s: float = 0.5, opener=open_raw,
                 clock=None, product_reader=usb_product_of_fd, exclusive: bool = False,
                 link_factory=None, claim: str | None = None, recovery_paths=None, guard_args=None) -> None:
        """``clock``: the teleop bridge's D5 times (docs/design/2026-11-15-d5-link-gap-mcu-time.md 3.3b) -- the host is
        given the time a read returned (later than the bytes' arrival: validity shorter, gaps longer) and each frame's
        write time is taken before its write; None keeps the cycle time for both (every other tool)."""
        self.path, self.baud, self.retry_ns, self.opener = path, baud, int(retry_s * 1e9), opener
        # P4b-1 1-1 / 1-4: the claim policy is kept from construction, so the first opening and every reopening take
        # it the same way -- a claim (the run id) right after the executor lock, before the port is configured -- and
        # every opened link carries ``guard_args`` (the tool's actor per frame). None: no claim, nothing asked.
        if claim is not None and not exclusive:
            raise ValueError("a recovery claim is taken right after the executor lock: exclusive=True")
        if claim is not None and guard_args is None:
            # Codex P4b-1 round 2 P1: a claimed link without its actor mapping would write every frame unguarded
            raise ValueError("a recovery claim needs guard_args (the tool's actor per frame)")
        self.claim, self.recovery_paths, self.guard_args = claim, recovery_paths, guard_args
        # terminal states: ``ended`` (``recovery_owner_lost`` -- the record is another claim's; ``release_timeout``)
        # stops every reading, writing and reopening; ``abandoned`` keeps the fd (a guard already passed may still be
        # writing through it)
        self.ended: str | None = None
        self.abandoned = False
        # Codex P4b-1 round 8: opening, closing and a loss's handling are one at a time -- a close or a loss judged on
        # one inner link never releases, closes or forgets another opened meanwhile. Reentrant: a host callback inside
        # one of them (on the same thread) may close.
        self._life = threading.RLock()
        # inner links detached under ``_life`` whose fd is still being closed outside it (round 9 P2): no reopening
        # meanwhile -- the old fd still holds the executor lock and its pump may still be finishing
        self._closing = 0
        self._to_close: list[TtyLink] = []  # detached, their fds closed when the outermost lifecycle hold ends
        self._depth = 0  # the lifecycle lock's hold count (only its owner changes it)
        # a link detached by ``close`` whose connection the host has not yet been told is over (Codex round 11 P3):
        # before the next opening its frame in hand is settled and the host disconnected
        self._unsettled: TtyLink | None = None
        self._thread: threading.Thread | None = None  # the one thread that drives this link (set by the first call)
        self._owner_lock = threading.Lock()  # two first calls at once: one registers, the other is refused (round 16)
        # inside an inner link's pump or a settling's host callbacks: no settling or reopening from a callback until
        # they end (round 13 P2-3, round 14 P2)
        self._pumping = 0
        # One executor per device (docs/design/2026-11-19-real-safety-wiring.md 8): an exclusive flock on every fd this
        # link opens, a reconnect included; held elsewhere, the opening is refused (a ``device_busy`` event naming the
        # holder) and tried again later. Off by default (tests and rigs open one pty more than once); every tool that
        # opens the MCU device passes True (design 8.1, pinned by tests/unit/tools/test_executor_lock_tools.py).
        # Held at the very first opening, the link ends refused (design 8.1): the DeviceBusy is raised once and the
        # link never opens nor writes again -- a tool's cleanup cannot reopen it after the holder lets go.
        self.exclusive = bool(exclusive)
        self.busy: DeviceBusy | None = None  # the last refusal (None once an opening succeeded)
        self.ever_connected = False
        self.refused: DeviceBusy | None = None
        self._pending: list[HostEvent] = []  # an early opening's events (open_first), handed out by the next service
        # the link class every opening -- the first and each reopening -- is wrapped in (the observe run's
        # ObserveTtyLink, PR 7 design 1.1); TtyLink otherwise
        self.link_factory = TtyLink if link_factory is None else link_factory
        self.product_reader = product_reader  # the opened device's USB product string, read at each opening
        self.clock = clock
        self.link: TtyLink | None = None
        self._next_try = 0
        # Bring-up tx_cut (docs/design/2026-11-12-bringup-host-tools.md 2): False stops writing to the MCU while
        # its STATE is still read -- the MCU's command-expiry path with the stop kept in view.
        self.tx_enabled = True
        # when the last read returned (monotonic ns): the read time a record keeps beside the cycle time the host
        # is given (teleop record design 3) -- it never feeds a control decision
        self.last_read_ns: int | None = None
        # every successful opening counted: a record's ``conn`` (the survey's STATE rows; observe's Openings)
        self.openings = 0

    @property
    def ownership(self):
        """The open link's recovery claim (None: no claim or no link); read again for every use (P4b-1 1-2)."""
        return None if self.link is None else self.link.ownership

    def _on_own_thread(self) -> None:
        # the Thread object, not its ident -- a later thread may be given the same number (round 13 P3)
        me = threading.current_thread()
        if self._thread is None:
            with self._owner_lock:
                if self._thread is None:
                    self._thread = me
        if self._thread is not me:
            raise WrongThread(f"{self.path}: driven from {self._thread.name}, called from {me.name}")

    def open_first(self, host: McuLinkHost, now_ns: int) -> None:
        """Try the first opening now, before a tool starts anything else (the teleop bridge: before its console), so a
        device held by another executor is refused first (design 8.1). Its events come out of the next ``service``."""
        self._on_own_thread()
        if self.link is None and self.refused is None:
            got = self._open(host, now_ns)  # the settling inside hands out the pending events (round 14 P3-1)
            self._pending += got

    @contextlib.contextmanager
    def _lifecycle(self):
        """The lifecycle lock (round 8). The fds detached under it are closed only after the outermost hold of this
        thread ends -- a close from a callback inside the opening is nested (round 10 P2-1) -- and also when the body
        raises (a host callback's exception, round 10 P2-2): the close waits for the inner link's I/O lock, which a
        pump may hold while it calls back into ``close``."""
        pending: list[TtyLink] = []
        try:
            with self._life:
                self._depth += 1
                try:
                    yield
                finally:
                    self._depth -= 1
                    if self._depth == 0:
                        pending, self._to_close = self._to_close, []
        finally:
            for lk in pending:
                try:
                    lk.close_fd()
                finally:
                    with self._life:
                        self._closing -= 1

    def _open(self, host: McuLinkHost, now_ns: int) -> list[HostEvent]:
        """The one opening path (``service`` and ``open_first``). A connection a ``close`` ended is settled with the
        host first (round 11 P3, round 13 P2-2); from inside a pump (a host callback) nothing is settled or reopened
        until that pump has ended and handed back what it held (round 13 P2-3)."""
        with self._lifecycle():
            if self._pumping:
                return []
            events: list[HostEvent] = []
            if self._unsettled is not None:
                lk, self._unsettled = self._unsettled, None
                events += self._settled(host, now_ns, lk)
            return events + self._open_locked(host, now_ns)

    def _pump(self, lk: TtyLink, host: McuLinkHost, now_ns: int) -> None:
        self._pumping += 1
        try:
            lk.pump_writes(host, now_ns, self.clock)
        finally:
            self._pumping -= 1

    def _open_locked(self, host: McuLinkHost, now_ns: int) -> list[HostEvent]:
        events: list[HostEvent] = []
        if self.link is None and self.ended is None and not self._closing and now_ns >= self._next_try:
            held = {}

            def give_back(_fd=None) -> bool:
                own = held.pop("own", None)
                if own is None or release_twice(own, 1.0):
                    return True
                held["release_timeout"] = True
                return False

            def before_config(fd_):
                held["fd"] = fd_
                lock_fd(fd_, self.path)
                if self.claim is not None:  # P4b-1 1-1: right after the lock, before anything is set on the port
                    try:
                        held["own"] = _rec.claim_ownership(self.claim, _rec.mcu_lock_of(fd_, self.path),
                                                           self.recovery_paths)
                    except OSError as exc:  # the state lock or record unreachable: a claim failure (round 4 P3)
                        raise ClaimFailed(f"{type(exc).__name__}: {exc}") from exc

            try:
                if self.exclusive and self.claim is not None:
                    fd = self.opener(self.path, self.baud, before_config=before_config, before_close=give_back)
                elif self.exclusive:  # locked on the opened fd before the port is configured (real safety design 8)
                    fd = self.opener(self.path, self.baud, before_config=before_config)
                else:
                    fd = self.opener(self.path, self.baud)
                try:
                    link = self.link_factory(fd)
                    # with a claim the identity read is part of the opening (Codex P4b-1 round 2 P2-1): nothing is
                    # published -- nor written -- before it succeeded
                    product = self.product_reader(fd) if self.claim is not None else None
                except BaseException:
                    if give_back():
                        os.close(fd)
                    raise
                # published only once the link is built (P4b-1 1-1)
                link.ownership, link.guard_args = held.pop("own", None), self.guard_args
                self.busy = None
                self.ever_connected = True
                self.link = link
                self.openings += 1
                if self.claim is None:
                    product = self.product_reader(self.link.fd)
                events.append(HostEvent("connected", {"path": self.path, "product": product,
                                                      "serial": usb_serial_of_fd(self.link.fd)}))
                events += host.link_identity(product)
            except DeviceBusy as busy:
                if not self.ever_connected:
                    self.refused = busy
                    raise
                if self.busy is None or str(self.busy) != str(busy):
                    events.append(HostEvent("device_busy", {"path": self.path, "holder": busy.holder}))
                self.busy = busy
                self._next_try = now_ns + self.retry_ns
            except _CLAIM_ERRORS as exc:  # a failed claim fails the opening (P4b-1 1-1); tried again later
                events.append(HostEvent("claim_failed", {"path": self.path, "why": f"{type(exc).__name__}: {exc}"}))
                self._next_try = now_ns + self.retry_ns
            except OSError:
                self._next_try = now_ns + self.retry_ns
            finally:
                if held.get("release_timeout"):
                    # the claim could not be handed back after a failed opening: its fd stays open (a guard may
                    # still hold it) and the link ends -- a retry would only meet its own lock (round 2 P2-1)
                    self.ended, self.abandoned = "release_timeout", True
                    self._kept_fd = held.get("fd")
                    events.append(HostEvent("release_timeout", {"path": self.path, "why": "open_failed"}))
        return events

    def close(self, why: str = "exit") -> bool:
        """The one release path (P4b-1 1-5): the claim released (one retry on a timeout) before the fd is closed.
        False when it timed out twice: the terminal ``abandoned`` (``ended = "release_timeout"``), the fd kept and
        nothing read, written or reopened after it; the tool ends with a failure. Without a claim it closes at once,
        as before. Once closed (or abandoned) another call does nothing more.

        The release and the detaching happen under the lifecycle lock; the fd's close waits for the inner link's I/O
        lock outside it (Codex round 9 P2: a pump holding that lock may itself call ``close`` from a host callback,
        which then finds the link already detached and returns at once). Raises ``CloseInsideGuard`` when called from
        inside a send guard on this thread, before anything changes -- checked before the lifecycle lock too, which
        another thread's release waiting for that very guard may hold (round 10 P3-1)."""
        self._on_own_thread()
        self._refuse_inside_guard(self.link, why)
        with self._lifecycle():
            return self._detach_locked(why)

    def _refuse_inside_guard(self, lk: TtyLink | None, why: str) -> None:
        held_here = getattr(getattr(lk, "ownership", None), "held_here", None)
        if held_here is not None and held_here():
            raise CloseInsideGuard(f"{self.path}: close called inside a send guard ({why})")

    def _detach_locked(self, why: str) -> bool:
        """Under the lifecycle lock: the claim released and the link detached; its fd is queued for the close at the
        end of the outermost hold."""
        if self.abandoned:
            return False
        lk = self.link
        if lk is None:
            return True
        self._refuse_inside_guard(lk, why)
        own = lk.ownership
        if own is not None and not release_twice(own, 1.0):
            self.ended, self.abandoned = "release_timeout", True
            lk.detach()  # the fd kept, nothing more through it (round 2 P2-3)
            self._pending.append(HostEvent("release_timeout", {"path": self.path, "why": str(why)}))
            return False
        owns = lk.detach()
        self.link = None
        self._unsettled = lk
        if owns:
            self._closing += 1
            self._to_close.append(lk)
        return True

    def _lost(self, host: McuLinkHost, now_ns: int, exc: LinkLost, lk: TtyLink) -> list[HostEvent]:
        """The device lost (or the record's claim lost) on ``lk``, the inner link the read or write ran on: its frame in
        hand abandoned, the claim released and the fd closed; reopened after ``retry_s`` unless the link ended. ``lk``
        may already be closed by a host callback or another thread (Codex round 6 P2); if a new link has replaced it
        meanwhile, that one is left alone -- the old loss is over (round 7 P2); the whole handling holds the lifecycle
        lock, so no swap lands between that check and the close (round 8 P2-1)."""
        with self._lifecycle():
            return self._lost_locked(host, now_ns, exc, lk)

    def _lost_locked(self, host: McuLinkHost, now_ns: int, exc: LinkLost, lk: TtyLink) -> list[HostEvent]:
        if (self.link is not None and self.link is not lk) or (self._unsettled is not None and self._unsettled is not lk):
            # an older link's loss after another was opened -- still open, or closed and waiting to be settled (round
            # 12 P2-3): only the old link's own frame; the other is left alone
            lk.abandon(host, now_ns)
            return []
        # the claim released and the fd queued for its close before any host callback, which may raise (round 11 P2-2)
        closed = self._detach_locked("recovery_owner_lost" if isinstance(exc, OwnerLost) else "lost")
        self._unsettled = None  # settled right here
        self._next_try = now_ns + self.retry_ns
        ended = closed and isinstance(exc, OwnerLost)
        if ended:
            self.ended = "recovery_owner_lost"  # settled before the host's callback, which may raise (round 10 P2-2)
        events = self._settled(host, now_ns, lk)
        if ended:
            events.append(HostEvent("link_ended", {"path": self.path, "why": self.ended}))
        return events

    def _settled(self, host: McuLinkHost, now_ns: int, lk: TtyLink) -> list[HostEvent]:
        """The host told the connection on ``lk`` is over: its frame in hand abandoned, then ``disconnected`` (the
        host forgets its queue and receive state). If either callback raises, the host may still hold the old
        connection's frames: the link ends (``disconnect_failed``) rather than reopen into it (round 11 P2-1). The
        callbacks count like a pump: a ``service`` re-entered from them neither settles nor reopens -- for a close's
        settling and a loss's alike (rounds 14-15 P2)."""
        self._pumping += 1
        try:
            lk.abandon(host, now_ns)
            events, self._pending = self._pending, []
            return events + host.disconnected(now_ns)
        except BaseException:
            if self.ended is None:
                self.ended = "disconnect_failed"
            raise
        finally:
            self._pumping -= 1


    def service(self, host: McuLinkHost, now_ns: int) -> list[HostEvent]:
        self._on_own_thread()
        events, self._pending = self._pending, []
        if self.refused is not None or self.ended is not None:
            return events + host.tick(now_ns)
        events += self._open(host, now_ns)
        lk = self.link
        if lk is not None:
            try:
                data = lk.read_available()
                if data:
                    self.last_read_ns = time.monotonic_ns() if self.clock is None else self.clock()
                    events += host.on_bytes(data, now_ns if self.clock is None else self.last_read_ns)
                t = now_ns if self.clock is None else self.clock()
                events += host.tick(t)
                if self.tx_enabled and self.link is lk:  # a callback may have closed it (round 7 P2)
                    self._pump(lk, host, now_ns)
                return events
            except LinkLost as exc:
                return events + self._lost(host, now_ns, exc, lk)
        events += host.tick(now_ns)
        return events

    # The teleop bridge's cycle (docs/design/2026-11-12-teleop-bridge.md 5): receive, decide, then transmit -- a
    # STOP or an expiry judged in between drops what was queued before anything is written.
    def receive(self, host: McuLinkHost, now_ns: int) -> list[HostEvent]:
        """``service`` without the writes."""
        self._on_own_thread()  # before any state is touched (round 13 P2-1)
        saved, self.tx_enabled = self.tx_enabled, False
        try:
            return self.service(host, now_ns)
        finally:
            self.tx_enabled = saved

    def transmit(self, host: McuLinkHost, now_ns: int) -> list[HostEvent]:
        """The writes only (a lost device is handled as in ``service``)."""
        self._on_own_thread()
        lk = self.link
        if lk is None or not self.tx_enabled or self.ended is not None:
            return []
        try:
            self._pump(lk, host, now_ns)
            return []
        except LinkLost as exc:
            return self._lost(host, now_ns, exc, lk)


def service_fd(link: TtyLink, host: McuLinkHost, now_ns: int, *, tx_enabled: bool = True) -> list[HostEvent]:
    """One cycle on an endpoint that is not reopened (a pty master in tests)."""
    events = []
    data = link.read_available()
    if data:
        events += host.on_bytes(data, now_ns)
    events += host.tick(now_ns)
    if tx_enabled:
        link.pump_writes(host, now_ns)
    return events


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Listen to an MCU over mcu-link/2 and print link events (never arms).")
    ap.add_argument("--device", required=True)
    ap.add_argument("--baud", type=int, choices=sorted(_BAUDS))
    ap.add_argument("--seconds", type=float, default=10.0)
    args = ap.parse_args(argv)
    host = McuLinkHost(HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=100,
                                  outbox_max=16))
    # a listener takes the lock too: two readers of one tty split its bytes (real safety wiring design 8.1)
    link = ReconnectingLink(args.device, baud=args.baud, exclusive=True)
    end = time.monotonic_ns() + int(args.seconds * 1e9)
    while (now := time.monotonic_ns()) < end:
        try:
            events = link.service(host, now)
        except DeviceBusy as busy:
            print(f"refused: {busy}", file=sys.stderr, flush=True)
            return 2
        for e in events:
            print(f"{now / 1e9:.3f} {e.kind} {e.detail}", flush=True)
        time.sleep(0.005)
    h = host.health(time.monotonic_ns())
    print(f"final: fresh={h.fresh} boot={h.boot_id} mode={h.mode} faults=0x{h.fault_flags:x} "
          f"decode_errors={h.decode_errors}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
