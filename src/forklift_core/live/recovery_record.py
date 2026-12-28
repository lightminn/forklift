"""The durable recovery record: "a recovery is open, the forks may be caught" kept across reboots.

docs/design/2026-12-03-p4-recovery-record.md (P4a). One JSON file and a separate lock file in one state directory
per vehicle. An executor claims the record right after it locks the MCU link; from then on only that claim writes,
and every piece it sends is judged against the record under the same lock (`Ownership.send_guard`).

The record, schema 1:
    {"schema": 1, "status": "open" | "closed", "generation": "<run_id of the last claim>",
     "claim": "<token of that claim>" (absent in a record written by hand), "recovery_id": "<32 hex>" | null,
     "opened": {"time_unix", "reason", "unconfirmed", ...} | null,
     "closed": {"time_unix", "how", "by", ...} | null,
     "grant": null | {"kind": "s9a" | "c11_load" | "bench_load", "run": "<run_id>", "consumed": bool, "detail": {}}}
"""

from __future__ import annotations

import contextlib
import errno
import fcntl
import json
import math
import os
import stat
import threading
import time
import uuid
from collections.abc import Iterator
from dataclasses import dataclass, replace
from pathlib import Path

SCHEMA = 1
ACTORS = frozenset({"autonomy", "teleop", "home", "bench", "s9a", "c11"})
GRANT_HOLDER = {"s9a": "s9a", "c11_load": "c11", "bench_load": "bench"}
SELF_GRANTS = frozenset({"c11_load", "bench_load"})  # open_record(reason) gives its own run this grant
SCOPED_GRANTS = frozenset({"bench_load"})  # also bound to one test inside the run (a bench service runs many)
CLOSE_HOW = frozenset({"field_recovery", "withdrawn"})
LOCK_RETRY_S = 0.005
STATE_DIR_ENV = "FORKLIFT_STATE_DIR"
DEFAULT_STATE_DIR = "~/.local/state/forklift"
RECORD_NAME = "recovery_record.json"
LOCK_NAME = "state.lock"
# beside files (P4b-2a, design 22nd edition §2): the only names a claim writes next to the record, so no write can
# replace the record or the lock; lift_origin.json = L3's approved lift origin, b_handoff.json = the B -> C handoff
BESIDE_NAMES = frozenset({"lift_origin.json", "b_handoff.json"})
BESIDE_MAX_BYTES = 4096  # read in full under the state lock on a send: bounded (Codex P4b round 12 P2-1)


class LockTimeout(Exception):
    """The state lock was not obtained in time."""


class NotOwner(Exception):
    """This ownership is no longer the record's current claim (or its durability became uncertain)."""


class StaleRecovery(Exception):
    """The recovery id given is not the open one."""


class AlreadyClosed(Exception):
    """This recovery was already closed (a resent close of the same id is a success for the caller)."""


class RecordWriteError(Exception):
    """The record could not be written durably."""


class RecordUncertain(RecordWriteError):
    """The new record became visible but its directory entry could not be made durable: the handle is void, and a
    loosening write (a close) has already tried to show the stricter record again."""


@dataclass(frozen=True)
class RecordPaths:
    record: Path
    lock: Path


def default_paths() -> RecordPaths:
    """The vehicle's one state directory, read at call time: `$FORKLIFT_STATE_DIR` (tests only) or the default.

    Every arming path of a vehicle must resolve the same directory; it is deliberately not the runs (log) directory,
    so moving the logs never moves the record."""
    base = Path(os.environ.get(STATE_DIR_ENV) or DEFAULT_STATE_DIR).expanduser().absolute()
    return RecordPaths(record=base / RECORD_NAME, lock=base / LOCK_NAME)


@dataclass(frozen=True)
class RecoveryRecord:
    status: str  # open | closed | missing | broken
    generation: str | None = None
    recovery_id: str | None = None
    opened: dict | None = None
    closed: dict | None = None
    grant: dict | None = None
    error: str | None = None
    claim: str | None = None


@dataclass(frozen=True)
class McuLock:
    """The link fd executor_lock locked and the device node it was opened on."""

    path: str
    fd: int
    dev: int
    ino: int
    rdev: int


def mcu_lock_of(fd: int, path: str) -> McuLock:
    st = os.fstat(fd)
    return McuLock(path=str(path), fd=fd, dev=st.st_dev, ino=st.st_ino, rdev=st.st_rdev)


@dataclass(frozen=True)
class GuardResult:
    """What `send_guard` found: `ok`, or why not -- `busy` (lock held elsewhere: retry, nothing is lost),
    `not_owner` (this claim ended or the link changed), or a refusal code of `motion_refusal`."""

    reason: str
    record: RecoveryRecord | None = None  # read under the lock (also on not_owner); None only when busy
    current: bool = False  # this claim still holds the record and the link (whatever the actor's refusal)
    beside: dict | None = None  # the beside file asked for, read under the same lock (None: absent, broken or busy)
    beside_error: str | None = None  # why a present beside file was not read (not_regular, too_large, not_json, ...)

    @property
    def ok(self) -> bool:
        return self.reason == "ok"

    def __bool__(self) -> bool:
        return self.ok


# --- lock ----------------------------------------------------------------------------------------------------------

_held = threading.local()  # lock paths this thread holds: flock is per open file, so a nested take would self-block


def _held_set() -> set:
    if not hasattr(_held, "paths"):
        _held.paths = set()
    return _held.paths


def _acquire(paths: RecordPaths, timeout_s: float) -> int:
    key = str(paths.lock)
    if key in _held_set():
        raise RuntimeError(f"the state lock {key} is already held by this thread (it is not reentrant)")
    try:
        fd = os.open(paths.lock, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC, 0o600)
    except FileNotFoundError:  # its folder: made at the first lock, not tried anew at every write
        paths.lock.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(paths.lock, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC, 0o600)
    deadline = time.monotonic() + max(0.0, timeout_s)
    try:
        while True:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    raise LockTimeout(f"state lock {key} not obtained in {timeout_s} s") from None
                time.sleep(LOCK_RETRY_S)
    except BaseException:
        os.close(fd)
        raise
    _held_set().add(key)
    return fd


def _release(paths: RecordPaths, fd: int) -> None:
    _held_set().discard(str(paths.lock))
    try:
        fcntl.flock(fd, fcntl.LOCK_UN)
    finally:
        os.close(fd)


class HeldState:
    """Inside `state_lock`: read the record without taking the lock again."""

    def __init__(self, paths: RecordPaths) -> None:
        self.paths = paths

    def read(self) -> RecoveryRecord:
        return _read_unlocked(self.paths)


@contextlib.contextmanager
def state_lock(paths: RecordPaths | None = None, timeout_s: float = 1.0) -> Iterator[HeldState]:
    paths = paths or default_paths()
    fd = _acquire(paths, timeout_s)
    try:
        yield HeldState(paths)
    finally:
        _release(paths, fd)


# --- reading -------------------------------------------------------------------------------------------------------

def _broken(why: str) -> RecoveryRecord:
    return RecoveryRecord(status="broken", error=why)


def _is_rid(value) -> bool:
    return isinstance(value, str) and len(value) == 32 and all(c in "0123456789abcdef" for c in value)


def _is_time(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _opened_error(opened) -> str | None:
    if not isinstance(opened, dict):
        return "opened is not an object"
    if not _is_time(opened.get("time_unix")):
        return "opened.time_unix is not a time"
    if not isinstance(opened.get("reason"), str) or not opened["reason"]:
        return "opened.reason is not a non-empty string"
    if not isinstance(opened.get("unconfirmed"), bool):
        return "opened.unconfirmed is not a bool"
    return None


def _closed_error(closed) -> str | None:
    if not isinstance(closed, dict):
        return "closed is not an object"
    if not _is_time(closed.get("time_unix")):
        return "closed.time_unix is not a time"
    if not isinstance(closed.get("how"), str) or closed["how"] not in CLOSE_HOW:
        return f"closed.how {closed.get('how')!r}"
    if not isinstance(closed.get("by"), str) or not closed["by"]:
        return "closed.by is not a non-empty string"
    rid = closed.get("recovery_id")
    if rid is not None and not _is_rid(rid):
        return "closed.recovery_id is not 32 hex"
    return None


def _grant_error(grant) -> str | None:
    if not isinstance(grant, dict):
        return "grant is not an object"
    if not isinstance(grant.get("kind"), str) or grant["kind"] not in GRANT_HOLDER:
        return f"grant kind {grant.get('kind')!r}"
    if not isinstance(grant.get("run"), str) or not grant["run"]:
        return "grant without a run"
    if not isinstance(grant.get("consumed"), bool):
        return "grant without consumed"
    if not isinstance(grant.get("detail"), dict):
        return "grant without detail"
    if grant["kind"] in SCOPED_GRANTS:
        for key in ("scope", "claim"):
            value = grant["detail"].get(key)
            if not isinstance(value, str) or not value:
                return f"{grant['kind']} grant without a {key}"
    return None


def _parse(text: str) -> RecoveryRecord:
    try:
        return _parse_body(json.loads(text))
    except ValueError as exc:
        return _broken(f"not JSON: {exc}")
    except Exception as exc:  # noqa: BLE001 -- any shape the checks did not foresee reads broken, never raises
        return _broken(f"unreadable shape: {type(exc).__name__}: {exc}")


def _is_str(value) -> bool:
    return isinstance(value, str) and bool(value)


def _parse_body(body) -> RecoveryRecord:
    if not isinstance(body, dict):
        return _broken("not an object")
    if type(body.get("schema")) is not int or body["schema"] != SCHEMA:
        return _broken(f"schema {body.get('schema')!r}, expected {SCHEMA}")
    for key in ("status", "generation", "recovery_id", "opened", "closed", "grant"):
        if key not in body:
            return _broken(f"no {key}")
    status, gen, rid = body["status"], body["generation"], body["recovery_id"]
    opened, closed, grant = body["opened"], body["closed"], body["grant"]
    claim = body.get("claim")
    if not isinstance(gen, str) or not gen:
        return _broken("generation is not a non-empty string")
    if claim is not None and not isinstance(claim, str):
        return _broken("claim is not a string")
    if not isinstance(status, str):
        why = "status is not a string"
    elif status == "open":
        why = ("open record without a 32-hex recovery_id" if not _is_rid(rid) else
               _opened_error(opened) or ("open record with closed" if closed is not None else None) or
               (_grant_error(grant) if grant is not None else None))
    elif status == "closed":
        why = ("closed record with a recovery_id" if rid is not None else
               "closed record with opened" if opened is not None else
               "closed record with a grant" if grant is not None else _closed_error(closed))
    else:
        why = f"status {status!r}"
    if why:
        return _broken(why)
    return RecoveryRecord(status=status, generation=gen, recovery_id=rid, opened=opened, closed=closed, grant=grant,
                          claim=claim)


def _read_unlocked(paths: RecordPaths) -> RecoveryRecord:
    try:
        text = paths.record.read_text()
    except FileNotFoundError:
        return RecoveryRecord(status="missing")
    except (OSError, UnicodeDecodeError) as exc:
        return _broken(f"unreadable: {exc}")
    return _parse(text)


def read_record(paths: RecordPaths | None = None, *, timeout_s: float = 1.0) -> RecoveryRecord:
    with state_lock(paths, timeout_s) as held:
        return held.read()


def peek_record(paths: RecordPaths | None = None) -> RecoveryRecord:
    """The record as it is now, without the state lock and without making the directory or the lock file: a look for
    a display (the teleop bridge's start warning), never the ground for a send -- the writes replace the file whole,
    so a peek sees the record before or after a write."""
    return _read_unlocked(paths or default_paths())


# --- refusal -------------------------------------------------------------------------------------------------------

def motion_refusal(record: RecoveryRecord, actor: str, *, run_id: str | None = None,
                   scope: str | None = None) -> str | None:
    """None when `actor` may move under `record`, else the reason code (plan 3.8)."""
    if actor not in ACTORS:
        raise ValueError(f"unknown actor {actor!r}")
    if record.status == "closed":
        return None
    if record.status == "missing":
        return "recovery_record_missing"
    if record.status != "open":
        return "recovery_record_broken"
    grant = record.grant
    if (grant is not None and run_id is not None and GRANT_HOLDER.get(grant["kind"]) == actor
            and grant["run"] == run_id and (grant["kind"] != "s9a" or grant["consumed"])
            and ("scope" not in grant["detail"] or (scope is not None and grant["detail"]["scope"] == scope))
            and ("claim" not in grant["detail"] or grant["detail"]["claim"] == record.claim)):
        # a scoped grant also dies with the claim that opened it: after a link loss and a new claim (even of the same
        # run) the test it was for is over
        # an s9a handover moves nothing until the S9a run consumed it (P6c rewrites it to its own run, consumed);
        # the consumed grant is that run's test grant, its approval range enforced by the S9a mode's final gate
        return None
    return "recovery_open"


# --- writing -------------------------------------------------------------------------------------------------------

def _write_unlocked(paths: RecordPaths, body: dict, *, target: Path | None = None, mode: int | None = None,
                    before_rename=None, data: bytes | None = None) -> None:
    """tmp -> fsync -> rename -> directory fsync. Before the rename a failure leaves the old file (RecordWriteError);
    after it the new file is visible but not known durable (RecordUncertain).

    ``target`` is the file replaced (default the record), ``mode`` a permission set on the temporary file whatever the
    umask, and ``before_rename()`` is called with the temporary file written and synced, right before the rename:
    whatever it raises leaves the old file and no temporary one (P4b-2a, design §1-6 / §2). ``data``, when given, is
    written as it is instead of encoding ``body`` again (the bytes a caller already checked)."""
    target = paths.record if target is None else target
    if data is None:
        data = json.dumps(body, sort_keys=True, separators=(",", ":")).encode()
    directory = target.parent
    tmp = directory / f"{target.name}.tmp-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    try:
        directory.mkdir(parents=True, exist_ok=True)
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_CLOEXEC, 0o600)
        try:
            if mode is not None:
                os.fchmod(fd, mode)
            view = memoryview(data)
            while view:
                view = view[os.write(fd, view):]
            os.fsync(fd)
        finally:
            os.close(fd)
        if before_rename is not None:
            try:
                before_rename()
            except BaseException:
                with contextlib.suppress(OSError):
                    os.unlink(tmp)
                raise
        os.replace(tmp, target)
    except OSError as exc:
        with contextlib.suppress(OSError):
            os.unlink(tmp)
        raise RecordWriteError(f"recovery state {target}: {exc}") from exc
    try:
        dfd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC)
        try:
            os.fsync(dfd)
        finally:
            os.close(dfd)
    except OSError as exc:
        raise RecordUncertain(f"recovery state {target}: visible, durability unknown: {exc}") from exc


def _beside_path(paths: RecordPaths, name) -> Path:
    if name not in BESIDE_NAMES:
        raise ValueError(f"beside file {name!r} is not one of {sorted(BESIDE_NAMES)}")
    path = paths.record.parent / name
    if path in (paths.record, paths.lock):  # custom RecordPaths: never replace the record or the lock's inode
        raise ValueError(f"beside file {path} is the recovery record or its lock")
    return path


def _read_beside_locked(path: Path) -> tuple[dict | None, str | None]:
    """(body, None), (None, None) when absent, or (None, why). Never blocks: opened non-blocking (a FIFO in the name's
    place returns at once) and read only as a regular file of at most ``BESIDE_MAX_BYTES`` (Codex P4b rounds 12-13)."""
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_CLOEXEC)
    except FileNotFoundError:
        return None, None
    except OSError as exc:
        return None, "not_regular" if exc.errno == errno.ELOOP else f"unreadable:{exc.errno}"
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            return None, "not_regular"
        chunks, size = [], 0
        while size <= BESIDE_MAX_BYTES:
            chunk = os.read(fd, BESIDE_MAX_BYTES + 1 - size)
            if not chunk:
                break
            chunks.append(chunk)
            size += len(chunk)
        if size > BESIDE_MAX_BYTES:
            return None, "too_large"
        try:
            body = json.loads(b"".join(chunks).decode())
        except (UnicodeDecodeError, ValueError, RecursionError):  # deep nesting fits in 4 KiB (P4b-2a round 1 P2-2)
            return None, "not_json"
        if not isinstance(body, dict):
            return None, "not_object"
        return body, None
    except OSError as exc:
        return None, f"unreadable:{exc.errno}"
    finally:
        os.close(fd)


def read_beside(paths: RecordPaths, name: str) -> dict | None:
    """A beside file's body, or None when absent or not a readable JSON object (P4b-2a). Read with the same
    ``RecordPaths`` the claim used, after the claim (design §2); the file is replaced only by rename, so no lock."""
    return _read_beside_locked(_beside_path(paths, name))[0]


class _NotCurrent(Exception):
    """A write_beside whose claim ended before the rename: nothing replaced."""


def _body(rec: RecoveryRecord, **change) -> dict:
    body = {"schema": SCHEMA, "status": rec.status, "generation": rec.generation, "claim": rec.claim,
            "recovery_id": rec.recovery_id, "opened": rec.opened, "closed": rec.closed, "grant": rec.grant}
    body.update(change)
    return body


def _keep_broken(paths: RecordPaths) -> None:
    """Keep a broken record's bytes beside it before a claim replaces it."""
    with contextlib.suppress(OSError):
        os.replace(paths.record, paths.record.with_name(f"{paths.record.name}.broken-{int(time.time())}"))


def _device_matches(lk: McuLock) -> bool:
    """The fd and the path are still the node the lock was taken on (a re-enumerated node fails)."""
    try:
        by_fd = os.fstat(lk.fd)
        by_path = os.stat(lk.path)
    except OSError:
        return False
    claimed = (lk.dev, lk.ino, lk.rdev)
    return (by_fd.st_dev, by_fd.st_ino, by_fd.st_rdev) == claimed == (by_path.st_dev, by_path.st_ino, by_path.st_rdev)


# --- ownership -----------------------------------------------------------------------------------------------------

class Ownership:
    """One executor's claim on the record. Read-only: run_id, generation, recovery_id, mcu_lock, record."""

    __slots__ = ("_run_id", "_mcu_lock", "_paths", "_record", "_last", "_void", "_opened_here")

    def __init__(self, run_id: str, mcu_lock: McuLock, paths: RecordPaths, record: RecoveryRecord) -> None:
        self._run_id = run_id
        self._mcu_lock = mcu_lock
        self._paths = paths
        self._record = record
        self._last = (record.generation, record.claim, record.status, record.recovery_id)
        self._void = False  # released, or a write's durability became uncertain: no more motion on this handle
        self._opened_here: set[str] = set()  # insert records this claim opened itself (the autonomy exception)

    run_id = property(lambda self: self._run_id)
    generation = property(lambda self: self._last[0])
    recovery_id = property(lambda self: self._last[3])
    mcu_lock = property(lambda self: self._mcu_lock)
    record = property(lambda self: self._record, doc="the record as this claim wrote it")

    def _device_ok(self) -> bool:
        return _device_matches(self._mcu_lock)

    def _judge_locked(self) -> tuple[bool, RecoveryRecord]:
        rec = _read_unlocked(self._paths)
        current = (not self._void and (rec.generation, rec.claim, rec.status, rec.recovery_id) == self._last
                   and self._device_ok() and not self._void)  # the mark again after the device I/O: a release()
        return current, rec                                    # landing during it counts (Codex P4b-2a round 1 P2-1)

    def _current_locked(self) -> RecoveryRecord | None:
        current, rec = self._judge_locked()
        return rec if current else None

    def held_here(self) -> bool:
        """This thread holds the state lock (inside a ``send_guard``): a release here would self-block, so a link's
        close refuses it (Codex P4b-1 round 9 P3)."""
        return str(self._paths.lock) in _held_set()

    def release(self, timeout_s: float = 1.0) -> None:
        """End this handle before its link fd is closed (link swap, reconnect, boot change, exit).

        After it returns no `send_guard` of this handle is `ok` and no write of it lands, so a later fd that reuses
        the number and the inode (before its own claim) is never written through this handle. It waits (up to
        `timeout_s`) for a piece already inside a guard on another thread; the caller closes the fd afterwards.

        Raises `LockTimeout` when that piece has not ended in time: a guard already `ok` cannot be taken back, so the
        caller must not close or reopen the fd then (retry, or end the process, which takes the stuck thread too)."""
        self._void = True
        fd = _acquire(self._paths, timeout_s)
        _release(self._paths, fd)

    def still_current(self, timeout_s: float = 0.05) -> bool:
        try:
            fd = _acquire(self._paths, timeout_s)
        except LockTimeout:
            return False
        try:
            return self._current_locked() is not None
        finally:
            _release(self._paths, fd)

    def motion_refusal(self, actor: str, *, scope: str | None = None, timeout_s: float = 0.05) -> str | None:
        """What this claim's guard would answer for ``actor`` now, for an operator's display only (P4b-1 1-4: the
        bench queue, the teleop preview) -- the write boundary's guard is what refuses. None = may move; else the
        refusal code, ``recovery_owner_lost`` when the record is no longer this claim's, ``recovery_busy`` when the
        lock was not had within ``timeout_s``."""
        if actor not in ACTORS:
            raise ValueError(f"unknown actor {actor!r}")
        try:
            fd = _acquire(self._paths, timeout_s)
        except LockTimeout:
            return "recovery_busy"
        try:
            current, rec = self._judge_locked()
            if not current:
                return "recovery_owner_lost"
            return motion_refusal(rec, actor, run_id=self._run_id, scope=scope)
        finally:
            _release(self._paths, fd)

    @contextlib.contextmanager
    def send_guard(self, actor: str, *, run_id: str | None = None, recovery_id: str | None = None,
                   mission_id: str | None = None, scope: str | None = None,
                   timeout_s: float = 0.0, beside: str | None = None) -> Iterator[GuardResult]:
        """Hold the state lock over one piece's single write, judged on the record read under it.

        `ok` when this claim is current and `actor` may move under that record -- or, with `recovery_id`, when the
        record is open for exactly that recovery and `mission_id`, a confirmed insert this same claim opened (the
        same armed mission's DRIVE going on under its own record -- insert, lift, stop; the caller passes them
        for an ARM only when the same running mission arms anew after the board let go; a record
        taken over at claim, another mission's or an unconfirmed one never passes). A grant
        is judged for this claim's own run (`run_id`, if given, must be it) and, for a scoped grant, the `scope` (the
        one test it was opened for). The caller writes the piece only on `ok`;
        a refused later piece leaves a half frame the link's resync drops. Not waiting by default: a held lock gives
        `busy`.

        `beside` (P4b-2a): that beside file is read under the same lock into `beside` / `beside_error` -- the value
        on disk at this write, never a copy (a busy guard reads nothing)."""
        if actor not in ACTORS:
            raise ValueError(f"unknown actor {actor!r}")
        beside_path = None if beside is None else _beside_path(self._paths, beside)
        if run_id is not None and run_id != self._run_id:
            raise ValueError(f"run_id {run_id!r} is not this claim's run {self._run_id!r}")
        try:
            fd = _acquire(self._paths, timeout_s)
        except LockTimeout:
            yield GuardResult("busy")
            return
        try:
            current, rec = self._judge_locked()
            if not current:
                result = GuardResult("not_owner", rec, False)
            elif (recovery_id is not None and actor == "autonomy" and rec.status == "open"
                  and rec.recovery_id == recovery_id and recovery_id in self._opened_here
                  and mission_id is not None and rec.opened.get("mission_id") == mission_id
                  and rec.opened["reason"] == "insert" and not rec.opened["unconfirmed"]):
                result = GuardResult("ok", rec, True)
            else:
                result = GuardResult(motion_refusal(rec, actor, run_id=self._run_id, scope=scope) or "ok", rec,
                                     True)
            if beside_path is not None:
                got, why = _read_beside_locked(beside_path)
                result = replace(result, beside=got, beside_error=why)
            yield result
        finally:
            _release(self._paths, fd)

    def _owned(self) -> RecoveryRecord:
        rec = self._current_locked()
        if rec is None:
            raise NotOwner(f"run {self._run_id}: the record is no longer this claim's")
        return rec

    def _recheck(self, still_valid, lost) -> None:
        """The check right before a rename (design §1-6 / §2): the claim, then the caller's boot."""
        if self._current_locked() is None:
            raise lost(f"run {self._run_id}: the record is no longer this claim's")
        if still_valid is not None and not still_valid():
            raise StaleRecovery("boot_changed")

    def write_beside(self, name: str, body: dict, *, still_valid=None, timeout_s: float = 1.0) -> bool:
        """Replace a beside file (``BESIDE_NAMES``) under the state lock while this claim is current (P4b-2a, design
        22nd edition §2): tmp (mode 0660 whatever the umask) -> fsync -> the claim judged again and ``still_valid()``
        asked right before the rename -> rename -> directory fsync. False with nothing changed when the claim is not
        current (also when it ended before the rename); ``StaleRecovery("boot_changed")`` when ``still_valid()`` is
        false (the old file kept); ``ValueError`` before the lock for a body that is not a JSON object, JSON cannot
        encode or is over ``BESIDE_MAX_BYTES`` encoded; ``RecordWriteError`` for a failure opening the state lock or
        before the rename (the old file kept);
        ``LockTimeout``; ``RecordUncertain`` when the directory entry could not be made durable -- the handle is then
        void. There is no delete: a row is invalidated by writing an invalid body over it."""
        path = _beside_path(self._paths, name)
        if not isinstance(body, dict):
            raise ValueError("a beside body is a JSON object")
        try:
            data = json.dumps(body, sort_keys=True, separators=(",", ":")).encode()
        except (TypeError, ValueError, RecursionError) as exc:
            raise ValueError(f"a beside body JSON cannot encode: {exc}") from exc
        size = len(data)  # these very bytes are written: a body changed meanwhile changes nothing (round 2 P2)
        if size > BESIDE_MAX_BYTES:  # what is written must read back under the guard's bound (P4b-2a round 1 P2-3)
            raise ValueError(f"a beside body of {size} bytes is over {BESIDE_MAX_BYTES} bytes")
        try:
            fd = _acquire(self._paths, timeout_s)  # LockTimeout passes through as it is
        except OSError as exc:
            raise RecordWriteError(f"state lock {self._paths.lock}: {exc}") from exc
        try:
            if self._current_locked() is None:
                return False
            try:
                _write_unlocked(self._paths, body, target=path, mode=0o660, data=data,
                                before_rename=lambda: self._recheck(still_valid, _NotCurrent))
            except _NotCurrent:
                return False
            except RecordUncertain:
                self._void = True
                raise
            return True
        finally:
            _release(self._paths, fd)

    def _commit(self, before: RecoveryRecord, body: dict, *, loosens: bool, before_rename=None) -> None:
        try:
            _write_unlocked(self._paths, body, before_rename=before_rename)
        except RecordUncertain:
            self._void = True  # durability unknown: this run stops moving; the next run reads the disk afresh
            if loosens:
                with contextlib.suppress(RecordWriteError):
                    _write_unlocked(self._paths, _body(before))  # show the stricter record again
            raise
        self._last = (body["generation"], body["claim"], body["status"], body["recovery_id"])

    def open_record(self, reason: str, *, recovery_id: str | None = None, context: dict | None = None,
                    grant_scope: str | None = None) -> str:
        if not isinstance(reason, str) or not reason:
            raise ValueError("reason must be a non-empty string")
        if reason in SCOPED_GRANTS and (not isinstance(grant_scope, str) or not grant_scope):
            raise ValueError(f"{reason} needs grant_scope: the one test it is opened for")
        with state_lock(self._paths, 1.0):
            rec = self._owned()
            if rec.status == "open":
                if recovery_id is not None and recovery_id != rec.recovery_id:
                    raise StaleRecovery(f"{recovery_id} is not the open recovery {rec.recovery_id}")
                held_scope = (rec.grant or {}).get("detail", {}).get("scope")
                if (rec.opened["reason"] != reason
                        or rec.opened.get("mission_id") != (context or {}).get("mission_id")
                        or (reason in SCOPED_GRANTS and held_scope != grant_scope)):
                    raise StaleRecovery(f"recovery {rec.recovery_id} is open for {rec.opened['reason']} "
                                        f"{rec.opened.get('mission_id')!r}, not {reason} "
                                        f"{(context or {}).get('mission_id')!r}")
                if reason in SELF_GRANTS and motion_refusal(rec, GRANT_HOLDER[reason], run_id=self._run_id,
                                                            scope=grant_scope) is not None:
                    raise StaleRecovery(f"recovery {rec.recovery_id}: its {reason} grant is not this claim's "
                                        "(another run, or a test a link loss ended)")
                return rec.recovery_id
            if recovery_id is not None:
                raise StaleRecovery(f"{recovery_id}: no recovery is open")
            rid = uuid.uuid4().hex
            opened = {**(context or {}), "time_unix": time.time(), "reason": reason, "unconfirmed": False}
            detail = {"scope": grant_scope, "claim": rec.claim} if reason in SCOPED_GRANTS else {}
            grant = ({"kind": reason, "run": self._run_id, "consumed": False, "detail": detail}
                     if reason in SELF_GRANTS else None)
            body = _body(rec, status="open", recovery_id=rid, opened=opened, closed=None, grant=grant)
            self._commit(rec, body, loosens=False)
            self._opened_here.add(rid)
            return rid

    def close_record(self, recovery_id: str, how: str, *, still_valid=None) -> None:
        """Close the open recovery. Right before the rename (the closed record written and synced) the claim is judged
        again -- this handle not void, the record still this claim's, the fd and the path still the node (``NotOwner``)
        -- and then ``still_valid()`` (the requesting link's boot unchanged and not revoked): False raises
        ``StaleRecovery("boot_changed")`` with the record left open (P4b design §1-6)."""
        if how not in CLOSE_HOW:
            raise ValueError(f"close how {how!r}, expected one of {sorted(CLOSE_HOW)}")
        with state_lock(self._paths, 1.0):
            rec = self._owned()
            if rec.status == "closed":
                if rec.closed.get("recovery_id") == recovery_id:
                    raise AlreadyClosed(recovery_id)
                raise StaleRecovery(f"{recovery_id}: no recovery is open")
            if recovery_id != rec.recovery_id:
                raise StaleRecovery(f"{recovery_id} is not the open recovery {rec.recovery_id}")
            if how == "withdrawn" and (rec.opened["unconfirmed"] or rec.opened["reason"] != "insert"
                                       or recovery_id not in self._opened_here):
                raise ValueError("only a confirmed insert record this claim opened closes as withdrawn; "
                                 "this one needs '복구 끝'")
            closed = {"time_unix": time.time(), "how": how, "by": self._run_id, "recovery_id": recovery_id,
                      "opened": rec.opened}
            body = _body(rec, status="closed", recovery_id=None, opened=None, closed=closed, grant=None)
            self._commit(rec, body, loosens=True, before_rename=lambda: self._recheck(still_valid, NotOwner))


def claim_ownership(run_id: str, mcu_lock: McuLock, paths: RecordPaths | None = None, *,
                    timeout_s: float = 1.0) -> Ownership:
    """Take the record's generation right after the MCU link lock, with a token of this claim; a missing or broken
    record opens unconfirmed."""
    if not isinstance(run_id, str) or not run_id:
        raise ValueError("run_id must be a non-empty string")
    paths = paths or default_paths()
    with state_lock(paths, timeout_s) as held:
        if not _device_matches(mcu_lock):
            raise NotOwner(f"run {run_id}: the link {mcu_lock.path} is not the node its fd was opened on")
        rec = held.read()
        token = uuid.uuid4().hex
        if rec.status in ("open", "closed"):
            body = _body(rec, generation=run_id, claim=token)
        else:
            if rec.status == "broken":
                _keep_broken(paths)
            body = {"schema": SCHEMA, "status": "open", "generation": run_id, "claim": token,
                    "recovery_id": uuid.uuid4().hex, "closed": None, "grant": None,
                    "opened": {"time_unix": time.time(), "reason": "unknown_state", "unconfirmed": True,
                               "previous": rec.status, "previous_error": rec.error}}
        _write_unlocked(paths, body)
        return Ownership(run_id, mcu_lock, paths, _parse(json.dumps(body)))
