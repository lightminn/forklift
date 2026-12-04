"""P4a: the durable recovery record (docs/design/2026-12-03-p4-recovery-record.md)."""

from __future__ import annotations

import fcntl
import json
import multiprocessing
import os
import stat
import threading
import time

import pytest

from forklift_core.live import recovery_record as rr

ACTORS = ("autonomy", "teleop", "home", "bench", "s9a", "c11")
FORK = multiprocessing.get_context("fork")


@pytest.fixture
def paths(tmp_path):
    return rr.RecordPaths(record=tmp_path / "recovery_record.json", lock=tmp_path / "state.lock")


@pytest.fixture
def device(tmp_path):
    """A stand-in device node: a file opened the way the link opens its tty."""
    path = tmp_path / "ttyACM0"
    path.write_bytes(b"")
    fd = os.open(path, os.O_RDWR)
    yield str(path), fd
    try:
        os.close(fd)
    except OSError:
        pass


def _write(paths, body) -> None:
    paths.record.write_text(body if isinstance(body, str) else json.dumps(body))


def _closed(generation="run-0"):
    return {"schema": 1, "status": "closed", "generation": generation, "recovery_id": None, "opened": None,
            "closed": {"time_unix": 1.0, "how": "field_recovery", "by": generation}, "grant": None}


def _open(rid="a" * 32, grant=None, **opened):
    return {"schema": 1, "status": "open", "generation": "run-0", "recovery_id": rid,
            "opened": {"time_unix": 1.0, "reason": "insert", "unconfirmed": False, "mission_id": "m1",
                       "pallet_id": "p1", "phase": "insert", "pose": [0.0, 0.0, 0.0], "boot_id": 7,
                       "board_serial": "X", **opened},
            "closed": None, "grant": grant}


def _own(paths, device, run_id="run-1"):
    return rr.claim_ownership(run_id, rr.mcu_lock_of(device[1], device[0]), paths)


def _guard(own, actor="home", **kw):
    with own.send_guard(actor, **kw) as got:
        return got


# --- reading -------------------------------------------------------------------------------------------------------

def test_missing_and_closed_and_open_read_back(paths):
    assert rr.read_record(paths).status == "missing"
    _write(paths, _closed())
    rec = rr.read_record(paths)
    assert (rec.status, rec.generation, rec.recovery_id, rec.grant) == ("closed", "run-0", None, None)
    _write(paths, _open())
    rec = rr.read_record(paths)
    assert (rec.status, rec.recovery_id, rec.opened["pallet_id"]) == ("open", "a" * 32, "p1")


@pytest.mark.parametrize("body", [
    "{not json",
    "[]",
    json.dumps({**_closed(), "schema": 2}),
    json.dumps({k: v for k, v in _closed().items() if k != "generation"}),
    json.dumps({**_closed(), "status": "half"}),
    json.dumps({**_open(), "recovery_id": None}),
    json.dumps({**_open(), "recovery_id": "A" * 32}),
    json.dumps({**_closed(), "closed": None}),
    json.dumps({**_closed(), "closed": True}),
    json.dumps({**_closed(), "closed": {"time_unix": 1.0, "how": "install", "by": "x"}}),
    json.dumps({**_closed(), "closed": {"how": "field_recovery", "by": "x"}}),
    json.dumps({**_closed(), "opened": _open()["opened"]}),
    json.dumps({**_closed(), "grant": {"kind": "s9a", "run": "r", "consumed": False, "detail": {}}}),
    json.dumps({**_open(), "opened": True}),
    json.dumps({**_open(), "opened": {"time_unix": 1.0, "reason": "insert"}}),
    json.dumps({**_open(), "grant": {"kind": "anything", "run": "r", "consumed": False, "detail": {}}}),
    json.dumps({**_closed(), "schema": True}),
    json.dumps({**_closed(), "status": ["closed"]}),
    json.dumps({**_closed(), "closed": {"time_unix": 1.0, "how": [], "by": "x"}}),
    json.dumps({**_open(), "grant": {"kind": {}, "run": "r", "consumed": False, "detail": {}}}),
    json.dumps({**_open(), "grant": {"kind": "s9a", "run": "r", "consumed": "no", "detail": {}}}),
])
def test_a_broken_record_reads_broken_with_its_reason(paths, body):
    _write(paths, body)
    rec = rr.read_record(paths)
    assert rec.status == "broken" and rec.error
    assert all(rr.motion_refusal(rec, actor) == "recovery_record_broken" for actor in ACTORS)


def test_a_leftover_temporary_file_leaves_the_record_as_it_was(paths):
    _write(paths, _closed())
    (paths.record.parent / (paths.record.name + ".tmp-dead")).write_text("{half")
    assert rr.read_record(paths).status == "closed"


# --- refusal table -------------------------------------------------------------------------------------------------

def _grant(kind, run="r-1", consumed=False):
    detail = {"scope": "t-1", "claim": "c" * 32} if kind == "bench_load" else {}
    return {"kind": kind, "run": run, "consumed": consumed, "detail": detail}


@pytest.mark.parametrize("actor", ACTORS)
def test_the_refusal_table(paths, actor):
    def refusal(body, **kw):
        if body is None:
            if paths.record.exists():
                paths.record.unlink()
        else:
            _write(paths, body)
        return rr.motion_refusal(rr.read_record(paths), actor, **kw)

    assert refusal(_closed()) is None
    assert refusal(_open()) == "recovery_open"
    assert refusal(None) == "recovery_record_missing"
    assert refusal("{") == "recovery_record_broken"
    for kind, holder, consumed in (("s9a", "s9a", True), ("c11_load", "c11", False), ("bench_load", "bench", False)):
        allowed = refusal({**_open(grant=_grant(kind, consumed=consumed)), "claim": "c" * 32}, run_id="r-1", scope="t-1")
        assert allowed == (None if actor == holder else "recovery_open")  # home refused even with a grant
        assert refusal({**_open(grant=_grant(kind, consumed=consumed)), "claim": "c" * 32}, run_id="r-2", scope="t-1") == "recovery_open"
        assert refusal({**_open(grant=_grant(kind, consumed=consumed)), "claim": "c" * 32},
                       run_id=None) == "recovery_open"
    assert refusal(_open(grant=_grant("s9a", consumed=False)), run_id="r-1") == "recovery_open"  # not yet consumed
    stale = {**_open(grant=_grant("bench_load")), "claim": "d" * 32}  # opened under an earlier claim
    assert refusal(stale, run_id="r-1", scope="t-1") == "recovery_open"


def test_an_unknown_actor_is_refused(paths, device):
    with pytest.raises(ValueError):
        rr.motion_refusal(rr.read_record(paths), "anyone")
    _write(paths, _closed())
    with pytest.raises(ValueError):
        _guard(_own(paths, device), "anyone")


# --- ownership -----------------------------------------------------------------------------------------------------

def test_claim_takes_the_generation_and_keeps_an_open_record(paths, device):
    _write(paths, _open())
    own = _own(paths, device)
    rec = rr.read_record(paths)
    assert (rec.generation, rec.status, rec.recovery_id) == ("run-1", "open", "a" * 32)
    assert (own.run_id, own.generation, own.recovery_id) == ("run-1", "run-1", "a" * 32)
    assert own.record.status == "open" and own.mcu_lock.path == device[0]
    assert own.still_current() is True
    with pytest.raises(AttributeError):
        own.run_id = "other"  # read-only


@pytest.mark.parametrize("body", [None, "{"])
def test_claim_on_a_missing_or_broken_record_opens_an_unconfirmed_one(paths, device, body):
    if body is not None:
        _write(paths, body)
    own = _own(paths, device)
    rec = rr.read_record(paths)
    assert rec.status == "open" and rec.opened["reason"] == "unknown_state" and rec.opened["unconfirmed"] is True
    assert len(rec.recovery_id) == 32 and own.recovery_id == rec.recovery_id and rec.generation == "run-1"
    assert rr.motion_refusal(rec, "home") == "recovery_open"  # only '복구 끝' closes it
    if body is not None:
        assert list(paths.record.parent.glob("recovery_record.json.broken-*"))  # the broken bytes are kept


def test_a_later_claim_ends_the_earlier_ownership(paths, device):
    _write(paths, _closed())
    first = _own(paths, device, "run-1")
    second = _own(paths, device, "run-2")
    assert first.still_current() is False and second.still_current() is True


def test_a_reclaim_by_the_same_run_on_the_same_node_ends_the_old_handle(paths, device):
    """The same run reopening the same inode (even the same fd number) is still a new claim."""
    _write(paths, _closed())
    old = _own(paths, device, "run-1")
    rid = old.open_record("insert")
    new = _own(paths, device, "run-1")
    assert (new.generation, new.recovery_id) == ("run-1", rid)
    assert old.still_current() is False and new.still_current() is True
    got = _guard(old, "autonomy", recovery_id=rid)
    assert (got.reason, got.current, got.record.recovery_id) == ("not_owner", False, rid)  # read even when not ok
    with pytest.raises(rr.NotOwner):
        old.close_record(rid, "field_recovery")  # a late close from the old link's thread
    with pytest.raises(rr.NotOwner):
        old.open_record("insert")
    assert rr.read_record(paths).status == "open"


def test_a_reenumerated_device_node_ends_the_ownership(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    os.unlink(device[0])
    assert own.still_current() is False  # the node is gone
    with open(device[0], "wb"):
        pass  # the same name made again: a new inode, the open fd still on the old one
    assert own.still_current() is False
    assert _guard(own).reason == "not_owner"


def test_a_closed_link_fd_ends_the_ownership(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    os.close(device[1])
    assert own.still_current() is False


def _hold_lock(path, ready, release):
    fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o600)
    fcntl.flock(fd, fcntl.LOCK_EX)
    ready.set()
    release.wait(5)


def test_a_held_state_lock_fails_closed_within_the_bound(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    ready, release = FORK.Event(), FORK.Event()
    holder = FORK.Process(target=_hold_lock, args=(str(paths.lock), ready, release))
    holder.start()
    try:
        assert ready.wait(5)
        t0 = time.monotonic()
        assert own.still_current(timeout_s=0.05) is False
        assert time.monotonic() - t0 < 0.2
        t0 = time.monotonic()
        got = _guard(own)
        assert (got.ok, got.reason, got.record) == (False, "busy", None) and time.monotonic() - t0 < 0.05
        with pytest.raises(rr.LockTimeout):
            rr.read_record(paths, timeout_s=0.05)
    finally:
        release.set()
        holder.join(5)
    assert own.still_current() is True  # the holder gone: the lock is free again


# --- open / close --------------------------------------------------------------------------------------------------

def test_open_then_close_by_the_owner(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    rid = own.open_record("insert", context={"mission_id": "m1", "pallet_id": "p1", "phase": "insert",
                                             "pose": [1.0, 2.0, 0.1], "boot_id": 7})
    rec = rr.read_record(paths)
    assert rec.status == "open" and rec.recovery_id == rid and rec.opened["pallet_id"] == "p1"
    assert rec.opened["unconfirmed"] is False and rec.grant is None and own.still_current() is True
    assert own.open_record("insert", context={"mission_id": "m1"}) == rid  # a resumed insert is the same recovery
    with pytest.raises(rr.StaleRecovery):
        own.open_record("insert", context={"mission_id": "m2"})  # another mission's insert is not this one
    with pytest.raises(rr.StaleRecovery):
        own.open_record("c11_load")  # nor a load test
    with pytest.raises(rr.StaleRecovery):
        own.open_record("insert", recovery_id="b" * 32)
    with pytest.raises(rr.StaleRecovery):
        own.close_record("b" * 32, "field_recovery")
    own.close_record(rid, "field_recovery")
    rec = rr.read_record(paths)
    assert rec.status == "closed" and rec.closed["how"] == "field_recovery" and rec.closed["by"] == "run-1"
    assert own.still_current() is True
    with pytest.raises(rr.AlreadyClosed):
        own.close_record(rid, "field_recovery")  # the same id again: the caller treats it as done
    with pytest.raises(rr.StaleRecovery):
        own.close_record("c" * 32, "field_recovery")  # another id on a closed record is not "already closed"


def test_withdrawn_closes_a_confirmed_insert_only(paths, device):
    own = _own(paths, device)  # no record: an unconfirmed one
    with pytest.raises(ValueError):
        own.close_record(own.recovery_id, "withdrawn")
    own.close_record(own.recovery_id, "field_recovery")
    rid = own.open_record("c11_load")
    with pytest.raises(ValueError):
        own.close_record(rid, "withdrawn")
    own.close_record(rid, "field_recovery")
    rid = own.open_record("insert")
    own.close_record(rid, "withdrawn")
    assert rr.read_record(paths).closed["how"] == "withdrawn"


def test_c11_load_grants_its_own_run_only(paths, device):
    _write(paths, _closed())
    own = _own(paths, device, "run-1")
    own.open_record("c11_load")
    rec = rr.read_record(paths)
    assert rec.grant == {"kind": "c11_load", "run": "run-1", "consumed": False, "detail": {}}
    assert rr.motion_refusal(rec, "c11", run_id="run-1") is None
    assert _guard(own, "c11", run_id="run-1").ok
    assert _guard(own, "home", run_id="run-1").reason == "recovery_open"
    new = _own(paths, device, "run-2")  # a reboot or a new run
    assert rr.motion_refusal(rr.read_record(paths), "c11", run_id="run-2") == "recovery_open"
    assert _guard(new, "c11", run_id="run-2").reason == "recovery_open"


def test_closing_drops_the_grant(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    rid = own.open_record("c11_load")
    own.close_record(rid, "field_recovery")
    assert rr.read_record(paths).grant is None


def test_only_the_current_owner_writes(paths, device):
    _write(paths, _closed())
    old = _own(paths, device, "run-1")
    _own(paths, device, "run-2")
    with pytest.raises(rr.NotOwner):
        old.open_record("insert")  # a late write from the old run's thread is dropped
    assert rr.read_record(paths).status == "closed"


def test_close_how_is_checked(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    rid = own.open_record("insert")
    with pytest.raises(ValueError):
        own.close_record(rid, "install")


def test_a_failed_write_before_the_rename_leaves_the_record(paths, device, monkeypatch):
    _write(paths, _closed())
    own = _own(paths, device)

    def boom(*_a, **_k):
        raise OSError("disk full")

    monkeypatch.setattr(rr.os, "fsync", boom)
    with pytest.raises(rr.RecordWriteError):
        own.open_record("insert")
    monkeypatch.undo()
    assert rr.read_record(paths).status == "closed"
    assert own.still_current() is True  # nothing became visible: the owner is unchanged


def test_a_close_whose_directory_entry_cannot_be_made_durable_shows_the_open_record_and_stops_the_run(
        paths, device, monkeypatch):
    _write(paths, _closed())
    own = _own(paths, device)
    rid = own.open_record("insert")
    real_fsync = os.fsync

    def dir_fails(fd):
        if stat.S_ISDIR(os.fstat(fd).st_mode):
            raise OSError("EIO on the directory")
        return real_fsync(fd)

    monkeypatch.setattr(rr.os, "fsync", dir_fails)
    with pytest.raises(rr.RecordWriteError):
        own.close_record(rid, "field_recovery")
    monkeypatch.undo()
    rec = rr.read_record(paths)
    assert (rec.status, rec.recovery_id) == ("open", rid)  # the stricter record is shown again
    assert own.still_current() is False and _guard(own, "autonomy", recovery_id=rid).reason == "not_owner"
    nxt = _own(paths, device, "run-2")  # the next run reads the disk afresh
    assert nxt.recovery_id == rid and rr.motion_refusal(rr.read_record(paths), "autonomy") == "recovery_open"


def test_paths_follow_the_state_dir_at_call_time_not_the_runs_dir(monkeypatch, tmp_path):
    monkeypatch.delenv(rr.STATE_DIR_ENV, raising=False)
    monkeypatch.setenv("FORKLIFT_RUNS_DIR", str(tmp_path / "runs"))
    got = rr.default_paths()
    assert got.record.parent == got.lock.parent and "runs" not in got.record.parts
    assert got.record.is_absolute()
    monkeypatch.setenv(rr.STATE_DIR_ENV, str(tmp_path))
    got = rr.default_paths()
    assert got.record == tmp_path / "recovery_record.json" and got.lock == tmp_path / "state.lock"


# --- reentrancy ----------------------------------------------------------------------------------------------------

def test_the_lock_is_not_reentrant_on_one_thread(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    with rr.state_lock(paths) as held:
        assert held.read().status == "closed"  # read under the lock without taking it again
        for call in (lambda: rr.read_record(paths), lambda: rr.state_lock(paths).__enter__(), own.still_current,
                     lambda: _own(paths, device, "run-9")):
            with pytest.raises(RuntimeError):
                call()
    with own.send_guard("home") as ok:
        assert ok
        for call in (own.still_current, lambda: _guard(own), lambda: own.open_record("insert"),
                     lambda: own.close_record("a" * 32, "field_recovery"), lambda: rr.read_record(paths)):
            with pytest.raises(RuntimeError):
                call()
    assert own.still_current() is True


# --- send guard: one piece's single write, judged on the record under the lock -------------------------------------

def _claim_on_go(paths, fd, path, go, out):
    go.wait(5)
    rr.claim_ownership("run-2", rr.mcu_lock_of(fd, path), paths, timeout_s=2.0)
    out.put(time.monotonic())


def test_a_claim_during_a_piece_waits_for_it(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    go, out = FORK.Event(), FORK.Queue()
    child = FORK.Process(target=_claim_on_go, args=(paths, device[1], device[0], go, out))
    child.start()  # started before the guard: it holds no copy of the guard's lock
    with own.send_guard("home") as ok:
        assert ok
        go.set()
        time.sleep(0.2)  # the child is now waiting on the lock
        os.write(device[1], b"HOME_ST")  # this piece's one write
        piece_end = time.monotonic()
    claimed_at = out.get(timeout=5)
    child.join(5)
    assert claimed_at >= piece_end  # the record moved only after the piece
    assert _guard(own).reason == "not_owner"  # and the rest of the frame is not written


def test_a_claim_between_pieces_stops_the_next_piece(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    with own.send_guard("home") as ok:
        assert ok
        os.write(device[1], b"HOME_ST")
    go, out = FORK.Event(), FORK.Queue()
    child = FORK.Process(target=_claim_on_go, args=(paths, device[1], device[0], go, out))
    child.start()
    go.set()
    out.get(timeout=5)
    child.join(5)
    assert _guard(own).reason == "not_owner"  # the half frame is dropped by the link's resync


def test_the_owner_s_own_open_between_pieces_stops_a_home_frame(paths, device):
    """The same claim opening the record (its writer thread) must stop a HOME_START that is half sent."""
    _write(paths, _closed())
    own = _own(paths, device)
    done = {}

    def writer():
        done["rid"] = own.open_record("insert", context={"mission_id": "m1"})
        done["at"] = time.monotonic()

    with own.send_guard("home") as ok:
        assert ok
        t = threading.Thread(target=writer)
        t.start()
        time.sleep(0.1)
        assert "rid" not in done  # the other thread waits for this piece only
        os.write(device[1], b"HOME_ST")
        piece_end = time.monotonic()
    t.join(5)
    assert done["at"] >= piece_end and rr.read_record(paths).recovery_id == done["rid"]
    got = _guard(own, "home")
    assert (got.ok, got.current, got.reason, got.record.recovery_id) == (False, True, "recovery_open", done["rid"])
    assert _guard(own, "autonomy").reason == "recovery_open"
    assert _guard(own, "autonomy", recovery_id=done["rid"], mission_id="m1").ok  # the insert under its own record
    assert _guard(own, "autonomy", recovery_id=done["rid"]).reason == "recovery_open"  # no mission given
    assert _guard(own, "autonomy", recovery_id=done["rid"], mission_id="m2").reason == "recovery_open"
    assert _guard(own, "autonomy", recovery_id="b" * 32, mission_id="m1").reason == "recovery_open"
    assert _guard(own, "teleop", recovery_id=done["rid"], mission_id="m1").reason == "recovery_open"  # autonomy only


# --- Codex round 2 ---------------------------------------------------------------------------------------------------

def test_the_autonomy_exception_is_only_for_an_insert_this_claim_opened(paths, device):
    own = _own(paths, device)  # no record: an unconfirmed one
    assert _guard(own, "autonomy", recovery_id=own.recovery_id).reason == "recovery_open"
    own.close_record(own.recovery_id, "field_recovery")
    rid = own.open_record("insert", context={"mission_id": "m1"})
    assert _guard(own, "autonomy", recovery_id=rid, mission_id="m1").ok
    new = _own(paths, device, "run-2")  # the next run takes the insert record over
    assert new.recovery_id == rid and new.open_record("insert", context={"mission_id": "m1"}) == rid  # not opened
    assert _guard(new, "autonomy", recovery_id=rid, mission_id="m1").reason == "recovery_open"
    with pytest.raises(ValueError):
        new.close_record(rid, "withdrawn")  # forks may still be in the pockets: only '복구 끝' closes it
    new.close_record(rid, "field_recovery")
    c11 = new.open_record("c11_load")
    assert _guard(new, "autonomy", recovery_id=c11).reason == "recovery_open"  # not an insert


def test_a_grant_is_judged_for_the_claim_s_own_run(paths, device):
    _write(paths, _closed())
    old = _own(paths, device, "run-1")
    old.open_record("c11_load")
    new = _own(paths, device, "run-2")
    with pytest.raises(ValueError):
        _guard(new, "c11", run_id="run-1")  # another run's id is not accepted
    assert _guard(new, "c11").reason == "recovery_open"


def test_a_released_handle_never_writes_through_a_reused_fd(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    own.release()
    os.close(device[1])
    fd = os.open(device[0], os.O_RDWR)  # the same node, very likely the same fd number, before any new claim
    try:
        assert own.still_current() is False and _guard(own).reason == "not_owner"
        with pytest.raises(rr.NotOwner):
            own.open_record("insert")
    finally:
        os.close(fd)


def test_release_waits_for_a_piece_in_flight(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    out = {}

    def releaser():
        own.release()
        out["at"] = time.monotonic()

    with own.send_guard("home") as ok:
        assert ok
        t = threading.Thread(target=releaser)
        t.start()
        time.sleep(0.1)
        assert "at" not in out
        piece_end = time.monotonic()
    t.join(5)
    assert out["at"] >= piece_end and _guard(own).reason == "not_owner"


def test_a_claim_on_a_node_that_changed_under_its_fd_is_refused(paths, device):
    _write(paths, _closed())
    lock = rr.mcu_lock_of(device[1], device[0])
    os.unlink(device[0])
    with open(device[0], "wb"):
        pass
    with pytest.raises(rr.NotOwner):
        rr.claim_ownership("run-1", lock, paths)
    assert rr.read_record(paths).generation == "run-0"


def test_a_close_whose_restore_also_fails_leaves_a_closed_record_visible(paths, device, monkeypatch):
    """Accepted residual (design §1): close is only tried after the core accepted it (DISARM confirmed, no mission,
    no pending command), so a closed record that survives describes a finished recovery. The handle is void."""
    _write(paths, _closed())
    own = _own(paths, device)
    rid = own.open_record("insert")
    real_fsync, real_replace = os.fsync, os.replace
    calls = {"replace": 0}

    def dir_fails(fd):
        if stat.S_ISDIR(os.fstat(fd).st_mode):
            raise OSError("EIO on the directory")
        return real_fsync(fd)

    def second_replace_fails(a, b):
        calls["replace"] += 1
        if calls["replace"] > 1:
            raise OSError("EIO on the restore")
        return real_replace(a, b)

    monkeypatch.setattr(rr.os, "fsync", dir_fails)
    monkeypatch.setattr(rr.os, "replace", second_replace_fails)
    with pytest.raises(rr.RecordUncertain):
        own.close_record(rid, "field_recovery")
    monkeypatch.undo()
    assert rr.read_record(paths).status == "closed" and own.still_current() is False


# --- Codex round 3 ---------------------------------------------------------------------------------------------------

def test_release_raises_when_a_piece_in_flight_does_not_end(paths, device):
    """A guard already ok cannot be taken back: the caller must learn that the fd is not yet safe to close."""
    _write(paths, _closed())
    own = _own(paths, device)
    out = {}

    def releaser():
        try:
            own.release(timeout_s=0.05)
            out["r"] = "returned"
        except rr.LockTimeout:
            out["r"] = "timeout"

    with own.send_guard("home") as ok:
        assert ok
        t = threading.Thread(target=releaser)
        t.start()
        t.join(5)
        assert out["r"] == "timeout"
    assert _guard(own).reason == "not_owner"
    own.release()  # once the piece ended it returns


def test_bench_load_grants_its_own_run_bench_output_but_not_homing(paths, device):
    _write(paths, _closed())
    own = _own(paths, device, "run-1")
    with pytest.raises(ValueError):
        own.open_record("bench_load")  # it needs the one test it is for
    rid = own.open_record("bench_load", grant_scope="burst-7")
    rec = rr.read_record(paths)
    assert rec.grant == {"kind": "bench_load", "run": "run-1", "consumed": False,
                         "detail": {"scope": "burst-7", "claim": rec.claim}}
    with pytest.raises(rr.StaleRecovery):
        own.open_record("bench_load", grant_scope="burst-8")  # another test is not told its record is ready
    assert own.open_record("bench_load", grant_scope="burst-7") == rid
    assert _guard(own, "bench", scope="burst-7").ok
    assert _guard(own, "bench").reason == "recovery_open"
    assert _guard(own, "bench", scope="burst-8").reason == "recovery_open"  # the service's next test
    assert _guard(own, "home").reason == "recovery_open"  # bench homing goes as `home`: refused under a load
    with pytest.raises(ValueError):
        own.close_record(rid, "withdrawn")
    again = _own(paths, device, "run-1")  # the same service re-claiming after a link loss
    assert _guard(again, "bench", scope="burst-8").reason == "recovery_open"
    assert _guard(again, "bench", scope="burst-7").reason == "recovery_open"  # the test the link loss ended
    with pytest.raises(rr.StaleRecovery):
        again.open_record("bench_load", grant_scope="burst-7")  # a late "ready?" is not told the dead grant is ready
    new = _own(paths, device, "run-2")
    assert _guard(new, "bench", scope="burst-7").reason == "recovery_open"


# --- Codex round 4 ---------------------------------------------------------------------------------------------------

def test_the_same_mission_s_lift_drive_goes_on_under_its_insert_record(paths, device):
    """After the insert the record stays open through the lift; the mission's own DRIVE (not ARM) still passes."""
    _write(paths, _closed())
    own = _own(paths, device)
    rid = own.open_record("insert", context={"mission_id": "m1"})
    assert _guard(own, "autonomy", recovery_id=rid, mission_id="m1").ok  # insert or lift DRIVE alike
    assert _guard(own, "autonomy").reason == "recovery_open"  # an ARM is never given the ids


def test_a_bench_load_record_without_a_scope_reads_broken(paths):
    _write(paths, {**_open(), "grant": {"kind": "bench_load", "run": "r", "consumed": False, "detail": {}}})
    assert rr.read_record(paths).status == "broken"
    _write(paths, {**_open(), "grant": {"kind": "bench_load", "run": "r", "consumed": False,
                                        "detail": {"scope": "t"}}})
    assert rr.read_record(paths).status == "broken"  # nor without the claim it was opened under


# --- the preview (P4b-1 1-4): what this claim's guard would answer, for an operator's display -----------------------

def test_the_preview_reads_the_claim_s_own_view(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    assert own.motion_refusal("teleop") is None
    rid = own.open_record("insert")
    assert own.motion_refusal("teleop") == "recovery_open"
    own.close_record(rid, "field_recovery")
    assert own.motion_refusal("bench") is None
    _own(paths, device, "run-2")  # another claim took the record
    assert own.motion_refusal("teleop") == "recovery_owner_lost"


def test_the_preview_with_the_lock_held_says_busy(paths, device):
    _write(paths, _closed())
    own = _own(paths, device)
    ready, release = FORK.Event(), FORK.Event()
    holder = FORK.Process(target=_hold_lock, args=(str(paths.lock), ready, release))
    holder.start()
    try:
        assert ready.wait(5)
        assert own.motion_refusal("teleop", timeout_s=0.01) == "recovery_busy"
    finally:
        release.set()
        holder.join(5)


def test_held_here_is_true_only_inside_this_thread_s_guard(paths, device):
    """Codex P4b-1 round 9 P3: a link refuses a close from inside a guard (the state lock is not reentrant)."""
    _write(paths, _closed())
    own = _own(paths, device)
    assert not own.held_here()
    with own.send_guard("home"):
        assert own.held_here()
        seen = {}
        t = threading.Thread(target=lambda: seen.setdefault("other", own.held_here()))
        t.start()
        t.join(2)
        assert seen["other"] is False
    assert not own.held_here()
