"""P4b-2a: beside files of the recovery record (docs/design/2026-12-04-p4b-executor-wiring.md 22nd edition, §2).

``Ownership.write_beside`` / ``read_beside`` (the L3 lift-origin handoff, the B -> C handoff row), the beside read in
``send_guard``, and ``close_record``'s check right before the rename."""

from __future__ import annotations

import json
import multiprocessing
import os
import stat
import threading
import time

import pytest

from forklift_core.live import recovery_record as rr

FORK = multiprocessing.get_context("fork")


@pytest.fixture
def paths(tmp_path):
    return rr.RecordPaths(record=tmp_path / "recovery_record.json", lock=tmp_path / "state.lock")


@pytest.fixture
def device(tmp_path):
    path = tmp_path / "ttyACM0"
    path.write_bytes(b"")
    fd = os.open(path, os.O_RDWR)
    yield str(path), fd
    try:
        os.close(fd)
    except OSError:
        pass


def _closed(generation="run-0"):
    return {"schema": 1, "status": "closed", "generation": generation, "recovery_id": None, "opened": None,
            "closed": {"time_unix": 1.0, "how": "field_recovery", "by": generation}, "grant": None}


def _own(paths, device, run_id="run-1"):
    paths.record.write_text(json.dumps(_closed()))
    return rr.claim_ownership(run_id, rr.mcu_lock_of(device[1], device[0]), paths)


def _beside(paths, name):
    return paths.record.parent / name


def _guard(own, actor="home", **kw):
    with own.send_guard(actor, **kw) as got:
        return got


def _leftovers(paths):
    return sorted(p.name for p in paths.record.parent.iterdir() if ".tmp-" in p.name)


ROW = {"run_id": "run-1", "pallet_id": "p1", "b_register_serial": 4, "handoff_gen": 2, "t": 1.0}


# --- write_beside / read_beside ------------------------------------------------------------------------------------

@pytest.mark.parametrize("name", ["lift_origin.json", "b_handoff.json"])
def test_the_owner_writes_a_beside_file_and_reads_it_back(paths, device, name):
    own = _own(paths, device)
    old = os.umask(0o077)
    try:
        assert own.write_beside(name, ROW) is True
    finally:
        os.umask(old)
    assert rr.read_beside(paths, name) == ROW
    assert stat.S_IMODE(os.stat(_beside(paths, name)).st_mode) == 0o660  # whatever the umask (§0)
    assert _leftovers(paths) == []


@pytest.mark.parametrize("name", ["recovery_record.json", "state.lock", "other.json", "../lift_origin.json",
                                  "sub/lift_origin.json", ""])
def test_a_name_outside_the_allowed_set_is_refused(paths, device, name):
    own = _own(paths, device)
    with pytest.raises(ValueError):
        own.write_beside(name, ROW)
    with pytest.raises(ValueError):
        rr.read_beside(paths, name)
    with pytest.raises(ValueError):
        _guard(own, beside=name)


def test_a_handle_that_is_no_longer_current_writes_nothing(paths, device):
    own = _own(paths, device)
    assert own.write_beside("lift_origin.json", {"v": 1}) is True
    rr.claim_ownership("run-2", rr.mcu_lock_of(device[1], device[0]), paths)  # a later claim
    assert own.write_beside("lift_origin.json", {"v": 2}) is False
    assert rr.read_beside(paths, "lift_origin.json") == {"v": 1}


def test_a_released_handle_writes_nothing(paths, device):
    own = _own(paths, device)
    own.release()
    assert own.write_beside("b_handoff.json", ROW) is False
    assert rr.read_beside(paths, "b_handoff.json") is None


def test_the_check_right_before_the_rename_stops_a_handle_that_ended_meanwhile(paths, device, monkeypatch):
    """The node re-enumerated after the first check (during the temporary file's fsync): nothing replaced."""
    own = _own(paths, device)
    assert own.write_beside("lift_origin.json", {"v": 1}) is True
    calls = {"n": 0}
    real = rr._device_matches

    def flaky(lk):
        calls["n"] += 1
        return calls["n"] == 1 and real(lk)  # the first check passes, the one before the rename does not

    monkeypatch.setattr(rr, "_device_matches", flaky)
    assert own.write_beside("lift_origin.json", {"v": 2}) is False
    assert calls["n"] >= 2
    assert rr.read_beside(paths, "lift_origin.json") == {"v": 1} and _leftovers(paths) == []


def test_a_boot_withdrawn_before_the_rename_raises_and_keeps_the_old_file(paths, device):
    own = _own(paths, device)
    assert own.write_beside("lift_origin.json", {"v": 1}) is True
    seen = []

    def still_valid():
        seen.append(_leftovers(paths))  # called with the temporary file already written: right before the rename
        return False

    with pytest.raises(rr.StaleRecovery, match="boot_changed"):
        own.write_beside("lift_origin.json", {"v": 2}, still_valid=still_valid)
    assert seen and seen[0] != []
    assert rr.read_beside(paths, "lift_origin.json") == {"v": 1} and _leftovers(paths) == []


def test_a_cleared_row_is_written_without_still_valid(paths, device):
    own = _own(paths, device)
    assert own.write_beside("b_handoff.json", ROW) is True
    cleared = {"cleared": True, "why": "a_transition", "t": 2.0}
    assert own.write_beside("b_handoff.json", cleared) is True
    assert rr.read_beside(paths, "b_handoff.json") == cleared


def test_a_failure_before_the_rename_keeps_the_old_file(paths, device, monkeypatch):
    own = _own(paths, device)
    assert own.write_beside("lift_origin.json", {"v": 1}) is True

    def boom(src, dst):
        raise OSError("disk")

    monkeypatch.setattr(rr.os, "replace", boom)
    with pytest.raises(rr.RecordWriteError):
        own.write_beside("lift_origin.json", {"v": 2})
    monkeypatch.undo()
    assert rr.read_beside(paths, "lift_origin.json") == {"v": 1} and _leftovers(paths) == []
    assert _guard(own).ok  # the handle is still good


def test_a_directory_fsync_failure_after_the_rename_voids_the_handle(paths, device, monkeypatch):
    own = _own(paths, device)
    real_fsync = rr.os.fsync

    def fsync(fd):
        if stat.S_ISDIR(os.fstat(fd).st_mode):
            raise OSError("dir fsync")
        return real_fsync(fd)

    monkeypatch.setattr(rr.os, "fsync", fsync)
    with pytest.raises(rr.RecordUncertain):
        own.write_beside("lift_origin.json", {"v": 1})
    monkeypatch.undo()
    assert rr.read_beside(paths, "lift_origin.json") == {"v": 1}  # visible, durability unknown
    assert _guard(own).reason == "not_owner"  # no more motion on this handle
    assert own.write_beside("lift_origin.json", {"v": 2}) is False


def _hold_lock(path, ready, release):
    import fcntl
    fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o600)
    fcntl.flock(fd, fcntl.LOCK_EX)
    ready.set()
    release.wait(5)


def test_a_held_state_lock_times_out(paths, device):
    own = _own(paths, device)
    ready, release = FORK.Event(), FORK.Event()
    holder = FORK.Process(target=_hold_lock, args=(str(paths.lock), ready, release))
    holder.start()
    try:
        assert ready.wait(5)
        with pytest.raises(rr.LockTimeout):
            own.write_beside("lift_origin.json", {"v": 1}, timeout_s=0.05)
    finally:
        release.set()
        holder.join(5)
    assert rr.read_beside(paths, "lift_origin.json") is None


@pytest.mark.parametrize("content, error", [
    (b"{not json", "not_json"),
    (b"[1, 2]", "not_object"),
    (b"\xff\xfe", "not_json"),
    (b"{" + b'"k": "' + b"x" * 5000 + b'"}', "too_large"),
])
def test_a_broken_beside_file_reads_none_with_its_reason(paths, device, content, error):
    own = _own(paths, device)
    _beside(paths, "b_handoff.json").write_bytes(content)
    assert rr.read_beside(paths, "b_handoff.json") is None
    got = _guard(own, beside="b_handoff.json")
    assert (got.ok, got.beside, got.beside_error) == (True, None, error)


def test_a_missing_beside_file_reads_none_without_an_error(paths, device):
    own = _own(paths, device)
    assert rr.read_beside(paths, "b_handoff.json") is None
    got = _guard(own, beside="b_handoff.json")
    assert (got.ok, got.beside, got.beside_error) == (True, None, None)


@pytest.mark.parametrize("kind", ["fifo", "directory", "symlink"])
def test_a_beside_name_that_is_not_a_regular_file_never_blocks(paths, device, kind):
    """Codex P4b round 13 P2: a FIFO in the name's place must not stop the sender with the state lock held."""
    own = _own(paths, device)
    target = _beside(paths, "b_handoff.json")
    if kind == "fifo":
        os.mkfifo(target)
    elif kind == "directory":
        target.mkdir()
    else:
        real = paths.record.parent / "real.json"
        real.write_text(json.dumps(ROW))
        target.symlink_to(real)
    out = {}
    t = threading.Thread(target=lambda: out.update(g=_guard(own, beside="b_handoff.json"),
                                                   r=rr.read_beside(paths, "b_handoff.json")), daemon=True)
    t.start()
    t.join(2)
    assert not t.is_alive(), "the beside read blocked"
    assert out["r"] is None and out["g"].beside is None and out["g"].beside_error is not None


# --- send_guard(beside=) -------------------------------------------------------------------------------------------

def test_the_guard_reads_the_beside_file_under_its_lock(paths, device):
    own = _own(paths, device)
    own.write_beside("b_handoff.json", ROW)
    got = _guard(own, beside="b_handoff.json")
    assert (got.ok, got.beside, got.beside_error) == (True, ROW, None)


def test_a_cleared_row_is_passed_through_not_filtered(paths, device):
    own = _own(paths, device)
    cleared = {"cleared": True, "why": "field_recovery", "t": 3.0}
    own.write_beside("b_handoff.json", cleared)
    assert _guard(own, beside="b_handoff.json").beside == cleared


def test_the_guard_right_after_an_invalidation_reads_the_new_row(paths, device):
    """No cache (Codex P4b round 12 P2-1): the row a guard returns is the one on disk at that moment."""
    own = _own(paths, device)
    own.write_beside("b_handoff.json", ROW)
    assert _guard(own, beside="b_handoff.json").beside == ROW
    for i in range(20):  # same size, same second: a cache keyed on stat fields could miss these
        body = {**ROW, "handoff_gen": 10 + i % 2}
        own.write_beside("b_handoff.json", body)
        assert _guard(own, beside="b_handoff.json").beside == body


def test_without_beside_the_guard_opens_no_file(paths, device, monkeypatch):
    own = _own(paths, device)
    own.write_beside("b_handoff.json", ROW)

    def fail(*a, **k):
        raise AssertionError("beside read without beside=")

    monkeypatch.setattr(rr, "_read_beside_locked", fail)
    got = _guard(own)
    assert (got.ok, got.beside, got.beside_error) == (True, None, None)


def test_a_busy_guard_reads_no_beside_file(paths, device):
    own = _own(paths, device)
    own.write_beside("b_handoff.json", ROW)
    ready, release = FORK.Event(), FORK.Event()
    holder = FORK.Process(target=_hold_lock, args=(str(paths.lock), ready, release))
    holder.start()
    try:
        assert ready.wait(5)
        got = _guard(own, beside="b_handoff.json")
    finally:
        release.set()
        holder.join(5)
    assert (got.reason, got.beside, got.beside_error) == ("busy", None, None)


def test_a_not_owner_guard_still_reads_nothing_it_could_act_on(paths, device):
    """A guard that is not ok never lets a frame out; its beside value is the disk's, for the log only."""
    own = _own(paths, device)
    own.write_beside("b_handoff.json", ROW)
    rr.claim_ownership("run-2", rr.mcu_lock_of(device[1], device[0]), paths)
    got = _guard(own, beside="b_handoff.json")
    assert got.reason == "not_owner" and not got.ok


# --- close_record: the check right before the rename (§1-6) ----------------------------------------------------------

def _opened(own):
    return own.open_record("insert", context={"mission_id": "m1", "pallet_id": "p1", "boot_id": 7})


def test_a_close_whose_boot_was_withdrawn_before_the_rename_keeps_the_record_open(paths, device):
    own = _own(paths, device)
    rid = _opened(own)
    with pytest.raises(rr.StaleRecovery, match="boot_changed"):
        own.close_record(rid, "field_recovery", still_valid=lambda: False)
    rec = rr.read_record(paths)
    assert (rec.status, rec.recovery_id) == ("open", rid) and _leftovers(paths) == []


def test_a_close_whose_node_changed_before_the_rename_is_not_owner(paths, device, monkeypatch):
    own = _own(paths, device)
    rid = _opened(own)
    calls = {"n": 0}
    real = rr._device_matches

    def flaky(lk):
        calls["n"] += 1
        return calls["n"] == 1 and real(lk)

    monkeypatch.setattr(rr, "_device_matches", flaky)
    with pytest.raises(rr.NotOwner):
        own.close_record(rid, "field_recovery", still_valid=lambda: True)
    monkeypatch.undo()
    assert rr.read_record(paths).status == "open" and _leftovers(paths) == []


def test_a_close_with_a_valid_boot_closes(paths, device):
    own = _own(paths, device)
    rid = _opened(own)
    own.close_record(rid, "field_recovery", still_valid=lambda: True)
    assert rr.read_record(paths).status == "closed"


def test_still_valid_is_asked_once_with_the_temporary_file_written(paths, device):
    own = _own(paths, device)
    rid = _opened(own)
    seen = []
    own.close_record(rid, "field_recovery", still_valid=lambda: seen.append(_leftovers(paths)) or True)
    assert len(seen) == 1 and seen[0] != []


def test_the_beside_read_bound_holds_for_a_normal_row(paths, device):
    """§5 (P4b-2): the lock held over a guard with the beside read stays small next to a 20 ms tick."""
    own = _own(paths, device)
    own.write_beside("b_handoff.json", ROW)
    spent = []
    for _ in range(200):
        t0 = time.perf_counter()
        _guard(own, beside="b_handoff.json")
        spent.append(time.perf_counter() - t0)
    spent.sort()
    assert spent[100] < 0.002, spent[100]  # the median: a loaded test host's outliers are not the bound measured here


# --- Codex P4b-2a round 1 -------------------------------------------------------------------------------------------

def _releasing_on_second_check(own, monkeypatch):
    calls = {"n": 0}
    real = rr._device_matches

    def releasing(lk):
        calls["n"] += 1
        ok = real(lk)
        if calls["n"] == 2:
            own._void = True  # what release() sets from another thread, while this check runs
        return ok

    monkeypatch.setattr(rr, "_device_matches", releasing)


def test_a_release_during_the_last_device_check_stops_the_write(paths, device, monkeypatch):
    """P2-1: the void mark read after the device I/O, so a release() that lands during it replaces nothing."""
    own = _own(paths, device)
    assert own.write_beside("lift_origin.json", {"v": 1}) is True
    _releasing_on_second_check(own, monkeypatch)
    assert own.write_beside("lift_origin.json", {"v": 2}) is False
    assert rr.read_beside(paths, "lift_origin.json") == {"v": 1} and _leftovers(paths) == []


def test_a_release_during_the_last_device_check_stops_a_close(paths, device, monkeypatch):
    own = _own(paths, device)
    rid = _opened(own)
    _releasing_on_second_check(own, monkeypatch)
    with pytest.raises(rr.NotOwner):
        own.close_record(rid, "field_recovery", still_valid=lambda: True)
    monkeypatch.undo()
    assert rr.read_record(paths).status == "open" and _leftovers(paths) == []


def test_a_deeply_nested_beside_file_reads_none_with_its_reason(paths, device):
    """P2-2: a small file json cannot parse within the recursion limit is not_json, never an exception."""
    own = _own(paths, device)
    _beside(paths, "b_handoff.json").write_bytes(b'{"k":' + b"[" * 1200 + b"]" * 1200 + b"}")
    assert rr.read_beside(paths, "b_handoff.json") is None
    got = _guard(own, beside="b_handoff.json")
    assert (got.ok, got.beside, got.beside_error) == (True, None, "not_json")


def test_a_body_larger_than_the_read_bound_is_refused_before_anything_changes(paths, device):
    """P2-3: what write_beside writes, a guard can read back."""
    own = _own(paths, device)
    assert own.write_beside("b_handoff.json", ROW) is True
    with pytest.raises(ValueError, match="bytes"):
        own.write_beside("b_handoff.json", {"k": "x" * rr.BESIDE_MAX_BYTES})
    assert rr.read_beside(paths, "b_handoff.json") == ROW and _leftovers(paths) == []


def test_a_body_json_cannot_encode_is_refused_before_anything_changes(paths, device):
    own = _own(paths, device)
    assert own.write_beside("b_handoff.json", ROW) is True
    with pytest.raises(ValueError):
        own.write_beside("b_handoff.json", {"k": object()})
    assert rr.read_beside(paths, "b_handoff.json") == ROW and _leftovers(paths) == []


@pytest.mark.parametrize("change", ["grow", "unencodable"])
def test_the_bytes_checked_are_the_bytes_written(paths, device, monkeypatch, change):
    """Codex P4b-2a round 2 P2: a body changed while the lock is taken does not change what is written."""
    own = _own(paths, device)
    body = dict(ROW)
    real = rr._acquire

    def mutating(*a, **k):
        fd = real(*a, **k)
        body["k"] = "x" * rr.BESIDE_MAX_BYTES if change == "grow" else {1, 2}
        return fd

    monkeypatch.setattr(rr, "_acquire", mutating)
    assert own.write_beside("b_handoff.json", body) is True
    assert rr.read_beside(paths, "b_handoff.json") == ROW


def test_a_state_lock_that_cannot_be_opened_is_a_write_error(paths, device, monkeypatch):
    own = _own(paths, device)

    def denied(*a, **k):
        raise PermissionError(13, "denied")

    monkeypatch.setattr(rr, "_acquire", denied)
    with pytest.raises(rr.RecordWriteError):
        own.write_beside("b_handoff.json", ROW)


@pytest.mark.parametrize("which", ["record", "lock"])
def test_a_beside_name_that_is_the_record_or_the_lock_is_refused(tmp_path, device, which):
    """P3: custom RecordPaths whose record or lock carries a beside name never has it replaced."""
    kw = {"record": tmp_path / "recovery_record.json", "lock": tmp_path / "state.lock"}
    kw[which] = tmp_path / "b_handoff.json"
    paths = rr.RecordPaths(**kw)
    own = _own(paths, device)
    with pytest.raises(ValueError):
        own.write_beside("b_handoff.json", ROW)
    with pytest.raises(ValueError):
        rr.read_beside(paths, "b_handoff.json")


def test_the_beside_read_runs_with_the_state_lock_held(paths, device, monkeypatch):
    """P3: the guard's beside read happens inside its lock, not after it."""
    own = _own(paths, device)
    own.write_beside("b_handoff.json", ROW)
    real = rr._read_beside_locked
    held = []

    def watched(path):
        held.append(own.held_here())
        return real(path)

    monkeypatch.setattr(rr, "_read_beside_locked", watched)
    assert _guard(own, beside="b_handoff.json").beside == ROW
    assert held == [True]


def test_a_busy_guard_never_calls_the_beside_read(paths, device, monkeypatch):
    own = _own(paths, device)
    own.write_beside("b_handoff.json", ROW)

    def fail(*a, **k):
        raise AssertionError("beside read on a busy guard")

    monkeypatch.setattr(rr, "_read_beside_locked", fail)
    ready, release = FORK.Event(), FORK.Event()
    holder = FORK.Process(target=_hold_lock, args=(str(paths.lock), ready, release))
    holder.start()
    try:
        assert ready.wait(5)
        got = _guard(own, beside="b_handoff.json")
    finally:
        release.set()
        holder.join(5)
    assert got.reason == "busy"
