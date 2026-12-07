"""The per-serial D435i lock (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1): one path for every entry point,
host and container, whatever ``$XDG_RUNTIME_DIR`` says."""

import os
import subprocess
import sys
import textwrap

import pytest

from forklift_core.sensors import device_lock as dl


@pytest.fixture
def run_user(tmp_path, monkeypatch):
    root = tmp_path / "run_user"
    (root / str(os.getuid())).mkdir(parents=True)
    monkeypatch.setattr(dl, "RUN_USER_ROOT", str(root))
    monkeypatch.setattr(dl, "in_container", lambda: False)
    monkeypatch.setattr(dl, "host_id", lambda: "machine-a/boot-1")
    monkeypatch.delenv("FORKLIFT_HOST_ID", raising=False)
    return root


def test_one_path_whatever_xdg_runtime_dir_says(run_user, monkeypatch):
    monkeypatch.setenv("XDG_RUNTIME_DIR", "/somewhere/else")
    want = run_user / str(os.getuid()) / "forklift-locks" / "forklift-d435i-123456.lock"
    assert dl.d435i_lock_path("123456") == want
    monkeypatch.delenv("XDG_RUNTIME_DIR")
    assert dl.d435i_lock_path("123456") == want


def test_second_holder_is_refused_with_the_first_pid(run_user):
    first = dl.DeviceLock("123456").acquire()
    with pytest.raises(dl.CameraBusy) as e:
        dl.DeviceLock("123456").acquire()
    assert e.value.code == "camera_busy"
    assert e.value.holder_pid == os.getpid()
    first.release()
    dl.DeviceLock("123456").acquire().release()  # free again


def test_a_pid_that_cannot_be_written_lets_the_lock_go(run_user, monkeypatch):
    real = os.pwrite

    def full(*_a):
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(dl.os, "pwrite", full)
    with pytest.raises(dl.CameraLockRefused):
        dl.DeviceLock("123456").acquire()
    monkeypatch.setattr(dl.os, "pwrite", real)
    dl.DeviceLock("123456").acquire().release()  # not left held by the failed attempt


def test_another_serial_is_not_blocked(run_user):
    a = dl.DeviceLock("111").acquire()
    b = dl.DeviceLock("222").acquire()
    a.release()
    b.release()


def test_another_process_with_another_xdg_runtime_dir_collides(run_user, tmp_path):
    held = dl.DeviceLock("123456").acquire()
    script = textwrap.dedent(f"""
        import sys
        from forklift_core.sensors import device_lock as dl
        dl.RUN_USER_ROOT = {str(run_user)!r}
        dl.in_container = lambda: False
        dl.host_id = lambda: "machine-a/boot-1"
        try:
            dl.DeviceLock("123456").acquire()
        except dl.CameraBusy as e:
            print("busy", e.holder_pid)
            sys.exit(0)
        sys.exit(3)
    """)
    env = {**os.environ, "XDG_RUNTIME_DIR": str(tmp_path / "other"), "PYTHONPATH": os.pathsep.join(sys.path)}
    out = subprocess.run([sys.executable, "-c", script], env=env, capture_output=True, text=True, timeout=30)
    held.release()
    assert out.returncode == 0, out.stderr
    assert out.stdout.split() == ["busy", str(os.getpid())]


def test_missing_run_user_dir_is_refused(run_user):
    (run_user / str(os.getuid())).rmdir()
    with pytest.raises(dl.CameraLockRefused) as e:
        dl.DeviceLock("123456").acquire()
    assert e.value.code == "camera_lock_dir_unavailable"


def test_host_marks_the_lock_dir(run_user):
    lock = dl.DeviceLock("123456").acquire()
    lock.release()
    assert (run_user / str(os.getuid()) / "forklift-locks" / ".host").read_text() == "machine-a/boot-1"


def test_container_without_the_bound_dir_is_refused(run_user, monkeypatch):
    monkeypatch.setattr(dl, "in_container", lambda: True)
    monkeypatch.setenv("FORKLIFT_HOST_ID", "machine-a/boot-1")
    with pytest.raises(dl.CameraLockRefused) as e:  # no forklift-locks/ yet: the host never made it, nothing bound
        dl.DeviceLock("123456").acquire()
    assert e.value.code == "camera_lock_dir_unbound"


def test_container_without_the_host_id_is_refused(run_user, monkeypatch):
    dl.DeviceLock("1").acquire().release()  # the host made the dir and its marker
    monkeypatch.setattr(dl, "in_container", lambda: True)
    with pytest.raises(dl.CameraLockRefused) as e:
        dl.DeviceLock("123456").acquire()
    assert e.value.code == "camera_lock_dir_unbound"


def test_container_with_its_own_dir_is_refused(run_user, monkeypatch):
    locks = run_user / str(os.getuid()) / "forklift-locks"
    locks.mkdir()
    (locks / ".host").write_text("container-x/boot-9")  # a directory of the container's own, not the host's
    monkeypatch.setattr(dl, "in_container", lambda: True)
    monkeypatch.setenv("FORKLIFT_HOST_ID", "machine-a/boot-1")
    with pytest.raises(dl.CameraLockRefused) as e:
        dl.DeviceLock("123456").acquire()
    assert e.value.code == "camera_lock_dir_unbound"


def test_bound_container_and_host_collide(run_user, monkeypatch):
    host = dl.DeviceLock("123456").acquire()  # the host's entry point holds it
    monkeypatch.setattr(dl, "in_container", lambda: True)
    monkeypatch.setenv("FORKLIFT_HOST_ID", "machine-a/boot-1")  # the launcher passed the host's id, dir bound
    with pytest.raises(dl.CameraBusy):
        dl.DeviceLock("123456").acquire()
    host.release()


def test_release_is_idempotent_and_held_reports(run_user):
    lock = dl.DeviceLock("123456")
    assert not lock.held
    lock.acquire()
    assert lock.held
    lock.release()
    lock.release()
    assert not lock.held


def test_bad_serial_is_refused(run_user):
    for serial in ("", "../x", "a/b", None):
        with pytest.raises(dl.CameraLockRefused) as e:
            dl.DeviceLock(serial).acquire()
        assert e.value.code == "camera_serial_invalid"


def test_the_host_publishes_a_whole_marker_and_checks_one_another_published_first(run_user, monkeypatch):
    """Codex 5a round 2 P2-2: the marker appears complete or not at all (written aside, then linked), and one that
    another writer published first is checked against this host, never taken as written."""
    locks = run_user / str(os.getuid()) / "forklift-locks"
    real_link = os.link
    seen = []

    def racing_link(src, dst, *a, **kw):
        with open(src) as f:  # what is about to be published is already whole
            seen.append(f.read())
        with open(dst, "w") as f:  # another host's entry point got there first
            f.write("machine-b/boot-2")
        return real_link(src, dst, *a, **kw)

    monkeypatch.setattr(os, "link", racing_link)
    with pytest.raises(dl.CameraLockRefused) as e:
        dl.DeviceLock("123456").acquire()
    assert e.value.code == "camera_lock_dir_unbound" and seen == ["machine-a/boot-1"]
    assert sorted(p.name for p in locks.iterdir()) == [".host"]  # nothing left aside


def test_an_empty_marker_is_refused_on_the_host(run_user):
    locks = run_user / str(os.getuid()) / "forklift-locks"
    locks.mkdir()
    (locks / ".host").write_text("")
    with pytest.raises(dl.CameraLockRefused) as e:
        dl.DeviceLock("123456").acquire()
    assert e.value.code == "camera_lock_dir_unbound"
